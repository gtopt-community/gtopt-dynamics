// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      dae_solver.cpp
 * @brief     Linear-solver wrapper, re-initialisation, root location
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 */

#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <format>
#include <fstream>
#include <functional>
#include <limits>
#include <map>
#include <numeric>
#include <optional>
#include <ranges>
#include <string>
#include <string_view>
#include <system_error>
#include <vector>

#include <gtopt_stability/bdf_solver.hpp>
#include <gtopt_stability/chebyshev_solver.hpp>
#include <gtopt_stability/dae_solver.hpp>
#include <gtopt_stability/trapezoidal_solver.hpp>
#include <spdlog/spdlog.h>

namespace gtopt::stab
{

namespace
{
/// The hint appended to every gtopt-lu failure: pivoting backends run
/// only when named.
constexpr std::string_view k_lu_hint =
    "; gtopt-lu keeps the problem's static pivot order: a pivoting "
    "backend runs only on request (--lu klu|eigen|superlu, "
    "DaeOptions::linear_solver)";

// ---- opt-in LU dump (GTOPT_LU_DUMP_DIR) --------------------------------
// One dump per factor() call while the env var names a directory: the
// raw and the scaled values (MatrixMarket coordinate, 1-based) and the
// row/column scale vectors of that factor.  Off by default; a cap keeps
// a long run from filling the disk (GTOPT_LU_DUMP_MAX, default 100000).
struct LuDump
{
  std::filesystem::path dir {};
  long max {100000};
  bool enabled {false};
};

/// The dump counter (one process, one factor stream).
[[nodiscard]] long& lu_dump_seq()
{
  static long s = 0;
  return s;
}

[[nodiscard]] const LuDump& lu_dump_state()
{
  // read per call, not cached: the tests (and a user's scripts) toggle
  // GTOPT_LU_DUMP_DIR within one process; getenv per factor is nothing
  // against a factorization
  // fast path: unset env, no state built (this runs per factor; the
  // scaling tests count allocations)
  static const LuDump disabled {};
  const char* const env = std::getenv("GTOPT_LU_DUMP_DIR");
  if (env == nullptr || *env == '\0') {
    return disabled;
  }
  static thread_local LuDump d;
  d = LuDump {};
  const char* const dir = env;
  std::error_code ec;
  std::filesystem::create_directories(dir, ec);
  if (ec || !std::filesystem::is_directory(dir)) {
    return d;
  }
  d.dir = dir;
  d.enabled = true;
  if (const char* const mx = std::getenv("GTOPT_LU_DUMP_MAX")) {
    // not a number, or not a positive one: the default stays
    const std::string_view text {mx};
    long v = 0;
    const auto [end, err] =
        std::from_chars(text.data(), text.data() + text.size(), v);
    if (err == std::errc {} && end == text.data() + text.size() && v > 0) {
      d.max = v;
    }
  }
  return d;
}

void dump_csc(const std::filesystem::path& file,
              const sparse_lu::Pattern& p,
              std::span<const double> values)
{
  std::ofstream out(file);
  if (!out) {
    return;
  }
  const auto nnz = static_cast<std::size_t>(p.col_ptr[p.n]);
  out << "%%MatrixMarket matrix coordinate real general\n";
  out << p.n << ' ' << p.n << ' ' << nnz << '\n';
  for (Index c = 0; c < p.n; ++c) {
    for (Index q = p.col_ptr[c]; q < p.col_ptr[c + 1]; ++q) {
      out << (p.row_idx[q] + 1) << ' ' << (c + 1) << ' '
          << std::format("{:.17e}", values[static_cast<std::size_t>(q)])
          << '\n';
    }
  }
}

void dump_vec(const std::filesystem::path& file, std::span<const double> v)
{
  std::ofstream out(file);
  if (!out) {
    return;
  }
  for (double x : v) {
    out << std::format("{:.17e}", x) << '\n';
  }
}

/// The four files of one dump; `label` names the matrix, `seq` keeps
/// the files of one run ordered and unique.
void dump_factor(const sparse_lu::Pattern& p,
                 std::span<const double> raw,
                 std::span<const double> scaled,
                 std::span<const double> dr,
                 std::span<const double> dc,
                 std::string_view label)
{
  const auto& st = lu_dump_state();
  if (!st.enabled || lu_dump_seq() >= st.max) {
    return;
  }
  const auto base = std::format(
      "{}/{}_{:06d}_{}", st.dir.string(), "dump", lu_dump_seq(), label);
  ++lu_dump_seq();
  dump_csc(base + ".raw.mtx", p, raw);
  dump_csc(base + ".scaled.mtx", p, scaled);
  // always the four files (empty scales: an empty file)
  dump_vec(base + ".dr.txt", dr);
  dump_vec(base + ".dc.txt", dc);
}
}  // namespace

std::expected<sparse_lu::Backend, std::string> resolve_lu_backend(
    std::string_view name)
{
  if (name.empty() || name == "auto") {
    return sparse_lu::Backend::builtin;
  }
  // "gtopt-lu" (and its spellings) is the gtopt sparse LU library,
  // Backend::builtin; "builtin" is the legacy name of the same backend.
  if (name == "gtopt-lu" || name == "gtopt_lu" || name == "gtoptlu"
      || name == "builtin")
  {
    return sparse_lu::Backend::builtin;
  }
  const auto b = sparse_lu::parse_backend(name);
  if (!b) {
    return std::unexpected(std::format(
        "unknown LU backend '{}' (gtopt-lu, klu, eigen, superlu; auto = "
        "gtopt-lu)",
        name));
  }
  if (!sparse_lu::is_available(*b)) {
    return std::unexpected(std::format("LU backend '{}' unavailable: {}",
                                       name,
                                       sparse_lu::backend_info(*b).note));
  }
  return *b;
}

sparse_lu::Options DaeLinearSolver::lu_options(
    sparse_lu::Backend b) const noexcept
{
  sparse_lu::Options o;
  o.threshold_fallback =
      b == sparse_lu::Backend::builtin && m_threshold_fallback_;
  // the stabilized-LU extras (all off: Options {}, the analysis of before)
  const auto& c = m_conditioning_;
  o.refine_max_iter = c.refine;
  o.pivot_perturbation = c.pivot_perturbation;
  o.caller_refines = c.caller_refines;
  o.profile = c.profile;
  if (c.block_pivots) {
    o.block_pivot_starts = m_block_starts_;
  }
  if (o.threshold_fallback && c.growth_trigger > 0.0) {
    // a large-growth factor is a repairable failure: re-pivot it with
    // threshold pivoting instead of losing the margin
    o.growth_limit = c.growth_trigger;
  }
  return o;
}

std::expected<void, std::string> DaeLinearSolver::analyze(sparse_lu::Backend b)
{
  const auto opts = lu_options(b);
  auto sym = m_cache_ != nullptr ? m_cache_->get(b, m_pattern_, opts)
                                 : sparse_lu::analyze(b, m_pattern_, opts);
  ++m_analyzes_;
  if (!sym) {
    return std::unexpected(std::format(
        "sparse LU analyze ({}): {}{}",
        lu_backend_display_name(b),
        sym.error().message,
        b == sparse_lu::Backend::builtin ? k_lu_hint : std::string_view {}));
  }
  m_backend_ = b;
  m_symbolic_ = std::move(*sym);
  m_numeric_.emplace(m_symbolic_);
  return {};
}

std::expected<void, std::string> DaeLinearSolver::setup(
    const sparse_lu::Pattern& pattern,
    std::string_view backend,
    sparse_lu::SymbolicCache* cache)
{
  m_pattern_ = pattern;
  m_cache_ = cache;
  m_numeric_.reset();
  m_rescue_numeric_.reset();
  m_rescue_symbolic_ = {};
  m_rescue_active_ = false;
  m_rescues_ = 0;
  m_factored_ok_ = false;
  m_norm1_ = -1.0;
  m_seen_factor_s_ = 0.0;
  m_seen_solve_s_ = 0.0;
  if (m_conditioning_.scaling != LuScaling::none || m_conditioning_.var_scaling)
  {
    const auto n = static_cast<std::size_t>(pattern.n);
    m_dr_.assign(n, 1.0);
    m_dc_.assign(n, 1.0);
    m_dc_next_.assign(n, 1.0);
    m_scaled_.assign(static_cast<std::size_t>(pattern.nnz()), 0.0);
  } else {
    m_dr_.clear();
    m_dc_.clear();
    m_dc_next_.clear();
    m_scaled_.clear();
  }
  if (m_conditioning_.var_scaling) {
    m_dc_var_.assign(static_cast<std::size_t>(pattern.n), 1.0);
  } else {
    m_dc_var_.clear();
  }
  if (m_conditioning_.refine > 0) {
    m_ref_values_.assign(static_cast<std::size_t>(pattern.nnz()), 0.0);
  } else {
    m_ref_values_.clear();
  }
  const auto b = resolve_lu_backend(backend);
  if (!b) {
    return std::unexpected(b.error());
  }
  return analyze(*b);
}

std::expected<void, std::string> DaeLinearSolver::factor(
    std::span<const double> values, std::string_view dump_label)
{
  // S = D_r·M·D_c (M itself without scaling)
  const std::span<const double> fv = scale_values(values);
  if (!m_numeric_) {
    return std::unexpected(std::string {"LU not set up"});
  }
  if (lu_dump_state().enabled) {
    dump_factor(
        m_pattern_,
        values,
        fv,
        m_dr_,
        m_dc_,
        dump_label.empty() ? std::string_view {"dae_newton"} : dump_label);
  }
  const bool refactor = m_numeric_->factored();
  auto r = refactor ? m_numeric_->refactor(fv) : m_numeric_->factor(fv);
  m_rescue_active_ = false;
  m_factored_ok_ = false;
  m_norm1_ = -1.0;
  if (!r && refactor && m_backend_ != sparse_lu::Backend::builtin) {
    // re-pivot (the gtopt-lu's pivot order is static: factor would repeat
    // the refactor)
    r = m_numeric_->factor(fv);
  }
  if (!r && m_backend_ != sparse_lu::Backend::builtin && rescue(fv)) {
    m_factored_ok_ = true;
    note_norm1(fv);
    return {};
  }
  if (r) {
    tally_factor();
    if (!m_ref_values_.empty()) {
      std::ranges::copy(fv, m_ref_values_.begin());
    }
  }
  if (!r) {
    const auto& e = r.error();  // names the backend and the column
    return std::unexpected(std::format(
        "{}{}{}",
        e.message,
        m_conditioning_.scaling == LuScaling::none
                && !m_conditioning_.var_scaling
            ? std::string {}
            : std::format(
                  " (lu_scaling {}{})",
                  lu_scaling_name(m_conditioning_.scaling),
                  m_conditioning_.var_scaling ? ", var_scaling nominal" : ""),
        m_backend_ == sparse_lu::Backend::builtin ? k_lu_hint
                                                  : std::string_view {}));
  }
  m_factored_ok_ = true;
  note_norm1(fv);
  return {};
}

void DaeLinearSolver::note_norm1(std::span<const double> values) noexcept
{
  if (!m_conditioning_.condest
      || values.size() != static_cast<std::size_t>(m_pattern_.nnz()))
  {
    return;
  }
  // ||M||_1: the largest column sum of |m_ij| (condest only, O(nnz))
  double norm = 0.0;
  for (Index c = 0; c < m_pattern_.n; ++c) {
    double col = 0.0;
    for (Index q = m_pattern_.col_ptr[c]; q < m_pattern_.col_ptr[c + 1]; ++q) {
      col += std::abs(values[static_cast<std::size_t>(q)]);
    }
    norm = std::max(norm, col);
  }
  m_norm1_ = norm;
}

bool DaeLinearSolver::rescue(std::span<const double> values)
{
  // Only for an explicitly requested pivoting backend (KLU: its block
  // triangular form is fixed at analyze, so the consistent-reinit matrix
  // can read as singular): that one matrix goes to gtopt-lu,
  // the next factor goes back to the requested backend.  Never the other
  // way round: a gtopt-lu failure is reported, not hidden.
  if (m_rescue_numeric_ && m_rescue_numeric_->factor(values)) {
    m_rescue_active_ = true;
    ++m_rescues_;
    return true;
  }
  auto sym = sparse_lu::analyze(sparse_lu::Backend::builtin,
                                m_pattern_,
                                lu_options(sparse_lu::Backend::builtin));
  if (!sym) {
    return false;
  }
  m_rescue_symbolic_ = std::move(*sym);
  m_rescue_numeric_.emplace(m_rescue_symbolic_);
  if (m_rescue_numeric_->factor(values)) {
    m_rescue_active_ = true;
    ++m_rescues_;
    return true;
  }
  m_rescue_numeric_.reset();
  m_rescue_symbolic_ = {};
  return false;
}

namespace
{
/// 2^-e with x = m·2^e, m in [0.5, 1): x·2^-e in [0.5, 1); 1 for a
/// zero, negative or non-finite x (an empty row: no scaling).
double pow2_inverse(double x) noexcept
{
  if (!(x > 0.0) || !std::isfinite(x)) {
    return 1.0;
  }
  int e = 0;
  (void)std::frexp(x, &e);
  return std::ldexp(1.0, -e);
}
}  // namespace

std::span<const double> DaeLinearSolver::scale_values(
    std::span<const double> values)
{
  const auto mode = m_conditioning_.scaling;
  if ((mode == LuScaling::none && !m_conditioning_.var_scaling)
      || m_scaled_.size() != values.size())
  {
    return values;
  }
  if (mode == LuScaling::weights) {
    std::ranges::copy(m_dc_next_, m_dc_.begin());
  } else if (m_conditioning_.var_scaling) {
    // VarScaling::nominal: D_c = S (the columns of z̃ = z/s)
    std::ranges::copy(m_dc_var_, m_dc_.begin());
  }
  // D_r: the row maxima of M·D_c, inverted to a power of two
  std::ranges::fill(m_dr_, 0.0);
  const Index n = m_pattern_.n;
  for (Index c = 0; c < n; ++c) {
    const double dc = m_dc_[static_cast<std::size_t>(c)];
    for (Index q = m_pattern_.col_ptr[c]; q < m_pattern_.col_ptr[c + 1]; ++q) {
      auto& mx = m_dr_[static_cast<std::size_t>(m_pattern_.row_idx[q])];
      mx = std::max(mx, std::abs(values[static_cast<std::size_t>(q)] * dc));
    }
  }
  for (auto& d : m_dr_) {
    d = pow2_inverse(d);
  }
  for (Index c = 0; c < n; ++c) {
    const double dc = m_dc_[static_cast<std::size_t>(c)];
    for (Index q = m_pattern_.col_ptr[c]; q < m_pattern_.col_ptr[c + 1]; ++q) {
      const auto uq = static_cast<std::size_t>(q);
      m_scaled_[uq] = values[uq]
          * m_dr_[static_cast<std::size_t>(m_pattern_.row_idx[q])] * dc;
    }
  }
  return m_scaled_;
}

void DaeLinearSolver::set_column_weights(std::span<const double> w_lu) noexcept
{
  if (m_dc_next_.size() != w_lu.size()) {
    return;
  }
  for (std::size_t i = 0; i < w_lu.size(); ++i) {
    // 1/w to a power of two: pow2_inverse(w) = 2^-e, w = m·2^e
    m_dc_next_[i] = pow2_inverse(w_lu[i]);
  }
}

void DaeLinearSolver::set_variable_scales(std::span<const double> s_lu) noexcept
{
  if (m_dc_var_.size() != s_lu.size()) {
    return;
  }
  for (std::size_t i = 0; i < s_lu.size(); ++i) {
    m_dc_var_[i] = scale_pow2(s_lu[i]);  // DaeProblem's scales stay as they are
  }
}

std::string_view DaeLinearSolver::factored_matrix() const noexcept
{
  switch (m_conditioning_.scaling) {
    case LuScaling::weights:
      return "Dr*M*W";
    case LuScaling::row:
      return m_conditioning_.var_scaling ? "R*M*S" : "Dr*M";
    case LuScaling::none:
      break;
  }
  return m_conditioning_.var_scaling ? "R*M*S" : "M";
}

bool DaeLinearSolver::column_scaled() const noexcept
{
  return m_conditioning_.scaling == LuScaling::weights
      || m_conditioning_.var_scaling;
}

std::expected<void, std::string> DaeLinearSolver::solve(std::span<double> rhs)
{
  return solve_scaled(rhs, /*refine=*/false);
}

std::expected<void, std::string> DaeLinearSolver::solve_step(
    std::span<double> rhs)
{
  return solve_scaled(rhs, /*refine=*/true);
}

std::expected<void, std::string> DaeLinearSolver::solve_scaled(
    std::span<double> rhs, bool refine)
{
  const auto mode = m_conditioning_.scaling;
  if ((mode == LuScaling::none && !m_conditioning_.var_scaling)
      || m_dr_.size() != rhs.size())
  {
    return solve_factored(rhs, refine);
  }
  // S (D_c^-1 dz) = D_r r
  for (std::size_t i = 0; i < rhs.size(); ++i) {
    rhs[i] *= m_dr_[i];
  }
  if (auto r = solve_factored(rhs, refine); !r) {
    return r;
  }
  if (column_scaled()) {
    for (std::size_t i = 0; i < rhs.size(); ++i) {
      rhs[i] *= m_dc_[i];
    }
  }
  return {};
}

std::expected<void, std::string> DaeLinearSolver::solve_factored(
    std::span<double> rhs, bool refine_step)
{
  sparse_lu::Numeric* num = nullptr;
  if (m_rescue_active_ && m_rescue_numeric_) {
    num = &*m_rescue_numeric_;
  } else if (m_numeric_) {
    num = &*m_numeric_;
  } else {
    return std::unexpected(std::string {"LU not set up"});
  }
  // refinement of the Newton step only (`solve_step`), on the main
  // factors only (a rescue factors other values)
  const bool refine = refine_step && !m_ref_values_.empty() && m_numeric_
      && num == &*m_numeric_;
  if (auto r = refine ? num->solve(m_ref_values_, rhs) : num->solve(rhs); !r) {
    return std::unexpected(
        std::format("sparse LU solve: {}", r.error().message));
  }
  if (refine) {
    tally_solve();
  }
  return {};
}

void DaeLinearSolver::tally_factor() noexcept
{
  if (m_tally_ == nullptr || !m_numeric_) {
    return;
  }
  const auto st = m_numeric_->stats();
  auto& t = *m_tally_;
  ++t.factors;
  if (st.last_growth >= 0.0) {
    t.growth_last = st.last_growth;
    t.growth_max = std::max(t.growth_max, st.last_growth);
  }
  t.perturbations += st.last_perturbations;
  if (st.last_perturbations > 0) {
    ++t.perturbed_factors;
  }
  t.block_pivots += st.last_block_pivots;
  if (st.last_threshold_fallback > 0) {
    ++t.fallback_factors;
  }
  t.fallbacks += st.last_threshold_fallback;
  if (m_conditioning_.profile) {
    if (t.ms_factor < 0.0) {
      t.ms_factor = 0.0;
      t.ms_solve = 0.0;
    }
    t.ms_factor += 1e3 * (st.factor_seconds - m_seen_factor_s_);
    t.ms_solve += 1e3 * (st.solve_seconds - m_seen_solve_s_);
    m_seen_factor_s_ = st.factor_seconds;
    m_seen_solve_s_ = st.solve_seconds;
  }
}

void DaeLinearSolver::tally_solve() noexcept
{
  if (m_tally_ == nullptr || !m_numeric_) {
    return;
  }
  const auto st = m_numeric_->stats();
  auto& t = *m_tally_;
  ++t.refined_solves;
  t.refine_steps += st.last_refine_steps;
  t.refine_steps_max = std::max(t.refine_steps_max, st.last_refine_steps);
  t.berr_initial_max = std::max(t.berr_initial_max, st.last_berr_initial);
  t.berr_max = std::max(t.berr_max, st.last_berr);
}

std::size_t DaeLinearSolver::fill_nnz() const noexcept
{
  return m_numeric_ ? m_numeric_->fill_nnz() : 0;
}

std::expected<void, std::string> DaeLinearSolver::solve_transpose(
    std::span<double> rhs)
{
  const auto mode = m_conditioning_.scaling;
  if ((mode == LuScaling::none && !m_conditioning_.var_scaling)
      || m_dr_.size() != rhs.size())
  {
    return solve_transpose_factored(rhs);
  }
  // M^T x = b with S = D_r M D_c:  S^T (D_r^-1 x) = D_c b
  if (column_scaled()) {
    for (std::size_t i = 0; i < rhs.size(); ++i) {
      rhs[i] *= m_dc_[i];
    }
  }
  if (auto r = solve_transpose_factored(rhs); !r) {
    return r;
  }
  for (std::size_t i = 0; i < rhs.size(); ++i) {
    rhs[i] *= m_dr_[i];
  }
  return {};
}

std::expected<void, std::string> DaeLinearSolver::solve_transpose_factored(
    std::span<double> rhs)
{
  if (!m_factored_ok_) {
    return std::unexpected(
        std::string {"transpose solve: the last factor failed or none"});
  }
  sparse_lu::Numeric* num = nullptr;
  if (m_rescue_active_ && m_rescue_numeric_) {
    num = &*m_rescue_numeric_;
  } else if (m_numeric_) {
    num = &*m_numeric_;
  } else {
    return std::unexpected(std::string {"LU not set up"});
  }
  if (auto r = num->solve_transpose(rhs); !r) {
    return std::unexpected(
        std::format("sparse LU transpose solve: {}", r.error().message));
  }
  return {};
}

std::expected<CondEstimate, std::string> DaeLinearSolver::condest()
{
  if (!m_factored_ok_ || m_norm1_ < 0.0) {
    return std::unexpected(std::string {
        "condest: nothing factored (LuConditioning::condest off, or the "
        "last factor failed)"});
  }
  const auto n = static_cast<std::size_t>(m_pattern_.n);
  if (n == 0) {
    return CondEstimate {};
  }
  if (m_cx_.size() != n) {
    m_cx_.assign(n, 0.0);
    m_cxi_.assign(n, 0.0);
  }
  std::string error;
  const std::function<bool(std::span<double>)> apply =
      [this, &error](std::span<double> x)
  {
    auto r = solve_factored(x);
    if (!r) {
      error = std::move(r.error());
    }
    return r.has_value();
  };
  const std::function<bool(std::span<double>)> apply_t =
      [this, &error](std::span<double> x)
  {
    auto r = solve_transpose_factored(x);
    if (!r) {
      error = std::move(r.error());
    }
    return r.has_value();
  };
  const auto est = estimate_norm1(m_cx_, m_cxi_, apply, apply_t);
  if (!est) {
    return std::unexpected(std::format("condest: {}", error));
  }
  const double norm = m_norm1_;  // of S, taken at the factor
  return CondEstimate {
      .kappa = norm * est->norm,
      .norm = norm,
      .inv_norm = est->norm,
      .solves = est->products,
  };
}

std::optional<NormEstimate> estimate_norm1(
    std::span<double> x,
    std::span<double> xi,
    const std::function<bool(std::span<double>)>& apply,
    const std::function<bool(std::span<double>)>& apply_t)
{
  // Higham (1988), Algorithm 4.1 / LAPACK dlacn2, real case
  const std::size_t n = x.size();
  NormEstimate out;
  if (n == 0) {
    return out;
  }
  const auto sign = [](double v) { return v >= 0.0 ? 1.0 : -1.0; };
  const auto norm1 = [&x]
  {
    double s = 0.0;
    for (const double v : x) {
      s += std::abs(v);
    }
    return s;
  };
  const auto argmax_abs = [&x]
  {
    std::size_t j = 0;
    for (std::size_t i = 1; i < x.size(); ++i) {
      if (std::abs(x[i]) > std::abs(x[j])) {
        j = i;
      }
    }
    return j;
  };
  const auto product = [&out](const std::function<bool(std::span<double>)>& f,
                              std::span<double> v)
  {
    ++out.products;
    return f(v);
  };
  std::ranges::fill(x, 1.0 / static_cast<double>(n));
  if (!product(apply, x)) {
    return std::nullopt;
  }
  if (n == 1) {
    out.norm = std::abs(x[0]);
    return out;
  }
  double est = norm1();
  for (std::size_t i = 0; i < n; ++i) {
    xi[i] = sign(x[i]);
    x[i] = xi[i];
  }
  if (!product(apply_t, x)) {
    return std::nullopt;
  }
  std::size_t j = argmax_abs();
  constexpr int k_itmax = 5;
  for (int iter = 2;; ++iter) {
    std::ranges::fill(x, 0.0);
    x[j] = 1.0;
    if (!product(apply, x)) {
      return std::nullopt;
    }
    const double est_old = est;
    est = norm1();
    bool same = true;
    for (std::size_t i = 0; i < n && same; ++i) {
      same = sign(x[i]) == xi[i];
    }
    if (same || est <= est_old) {
      est = std::max(est, est_old);
      break;  // repeated sign vector or no growth: converged
    }
    for (std::size_t i = 0; i < n; ++i) {
      xi[i] = sign(x[i]);
      x[i] = xi[i];
    }
    if (!product(apply_t, x)) {
      return std::nullopt;
    }
    const std::size_t j_last = j;
    j = argmax_abs();
    if (std::abs(x[j_last]) == std::abs(x[j]) || iter >= k_itmax) {
      break;
    }
  }
  // the alternative estimate (Higham's safeguard against the
  // counter-examples of Hager's method): x_i = ±(1 + i/(n-1))
  double alt = 1.0;
  for (std::size_t i = 0; i < n; ++i) {
    x[i] = alt * (1.0 + (static_cast<double>(i) / static_cast<double>(n - 1)));
    alt = -alt;
  }
  if (!product(apply, x)) {
    return std::nullopt;
  }
  out.norm = std::max(est, 2.0 * norm1() / (3.0 * static_cast<double>(n)));
  return out;
}

void ConditionStats::add(double kappa,
                         double t,
                         std::string_view event) noexcept
{
  if (std::isnan(kappa)) {
    kappa = std::numeric_limits<double>::infinity();
  }
  const double lg = kappa > 1.0 ? std::log10(kappa) : 0.0;
  const double b = std::floor(lg * k_bins_per_decade);
  const auto bin = b >= static_cast<double>(k_bins - 1)
      ? k_bins - 1
      : static_cast<std::size_t>(std::max(0.0, b));
  ++bins[bin];
  if (count == 0 || kappa > max) {
    max = kappa;
    t_max = t;
    event_max = event;
  }
  min = count == 0 ? kappa : std::min(min, kappa);
  ++count;
}

double ConditionStats::quantile(double q) const noexcept
{
  if (count == 0) {
    return 0.0;
  }
  const auto rank = std::max(
      1L, static_cast<long>(std::ceil(q * static_cast<double>(count))));
  long seen = 0;
  for (std::size_t b = 0; b < k_bins; ++b) {
    seen += bins[b];
    if (seen >= rank) {
      const double centre =
          std::pow(10.0, (static_cast<double>(b) + 0.5) / k_bins_per_decade);
      return std::clamp(centre, min, max);
    }
  }
  return max;
}

void record_condition(DaeLinearSolver& lu,
                      SolverStats& stats,
                      double t,
                      std::string_view event)
{
  if (!lu.conditioning().condest) {
    return;
  }
  auto& c = stats.condition;
  const auto e = lu.condest();
  if (!e) {
    ++c.failures;
    return;
  }
  c.matrix = lu.factored_matrix();
  c.solves += e->solves;
  c.add(e->kappa, t, event);
}

double wrms_norm(std::span<const double> v,
                 std::span<const double> w,
                 std::span<const std::uint8_t> mask)
{
  double s = 0.0;
  std::size_t n = 0;
  for (std::size_t i = 0; i < v.size(); ++i) {
    // a mask shorter than v only excludes the components it covers; the
    // rest stays in the norm (as with no mask), never an out-of-bounds read
    if (i < mask.size() && mask[i] == 0) {
      continue;
    }
    const double x = v[i] * w[i];
    s += x * x;
    ++n;
  }
  return n == 0 ? 0.0 : std::sqrt(s / static_cast<double>(n));
}

bool is_no_algebraic_solution(std::string_view error) noexcept
{
  return error.contains(k_no_algebraic_solution);
}

std::string_view lu_scaling_name(LuScaling s) noexcept
{
  switch (s) {
    case LuScaling::none:
      return "none";
    case LuScaling::row:
      return "row";
    case LuScaling::weights:
      return "weights";
  }
  return "none";
}

std::optional<LuScaling> parse_lu_scaling(std::string_view name) noexcept
{
  for (const auto s : {LuScaling::none, LuScaling::row, LuScaling::weights}) {
    if (name == lu_scaling_name(s)) {
      return s;
    }
  }
  return std::nullopt;
}

std::string_view collapse_kind_name(CollapseKind k) noexcept
{
  switch (k) {
    case CollapseKind::voltage_collapse:
      return "voltage_collapse";
    case CollapseKind::ibr_terminal_zero:
      return "ibr_terminal_zero";
    case CollapseKind::islanded_bus:
      return "islanded_bus";
  }
  return "voltage_collapse";
}

bool is_converter_model(std::string_view model) noexcept
{
  constexpr std::array<std::string_view, 7> k_converters {
      "regca",
      "regcb",
      "regcc",
      "regfma1",
      "regfmb1",
      "dvoc",
      "vsc_hvdc",
  };
  return std::ranges::contains(k_converters, model);
}

std::string_view collapse_evidence_name(CollapseEvidence e) noexcept
{
  switch (e) {
    case CollapseEvidence::unknown:
      return "unknown";
    case CollapseEvidence::near_singular:
      return "near_singular";
    case CollapseEvidence::regular:
      return "regular";
  }
  return "unknown";
}

std::expected<void, std::string> SigmaMinEstimator::setup(
    const DaeProblem& problem, sparse_lu::SymbolicCache* cache)
{
  m_problem_ = &problem;
  const auto n = static_cast<std::size_t>(problem.size());
  // unscaled (the transpose solves of the inverse iteration on g^T g
  // run on the same factors: sparse_lu::Numeric::solve_transpose)
  m_lu_.set_conditioning({});
  if (auto r = m_lu_.setup(problem.pattern(), "gtopt-lu", cache); !r) {
    return r;
  }
  m_values_.assign(static_cast<std::size_t>(problem.pattern().nnz()), 0.0);
  m_v_.assign(n, 0.0);
  m_w_.assign(n, 0.0);
  m_y_.assign(n, 0.0);
  m_alg_lu_.assign(n, 0);
  m_bus_lu_.assign(n, 0);
  m_var_of_lu_.assign(n, 0);
  const auto lu_of_var = problem.lu_of_var();
  const auto mask = problem.differential_mask();
  const auto& vars = problem.vars();
  for (std::size_t i = 0; i < n; ++i) {
    const auto p = static_cast<std::size_t>(lu_of_var[i]);
    m_var_of_lu_[p] = i;
    m_alg_lu_[p] = mask[i] == 0 ? 1 : 0;
    const std::string_view name = vars[i].name;
    m_bus_lu_[p] =
        (mask[i] == 0 && (name.ends_with(".vr") || name.ends_with(".vi"))) ? 1
                                                                           : 0;
  }
  return {};
}

std::expected<SigmaMinResult, std::string> SigmaMinEstimator::estimate(
    double t, std::span<const double> z, const SigmaMinOptions& opts)
{
  if (m_problem_ == nullptr) {
    return std::unexpected(std::string {"sigma_min: not set up"});
  }
  const auto& pat = m_problem_->pattern();
  const std::size_t n = m_v_.size();
  // the differential components are 0 in every vector: the identity rows
  // of the reinit matrix then give exactly g_y^-1 and g_y^-T
  const auto keep_algebraic = [this](std::vector<double>& v)
  {
    double sq = 0.0;
    for (std::size_t p = 0; p < v.size(); ++p) {
      if (m_alg_lu_[p] == 0) {
        v[p] = 0.0;
      }
      sq += v[p] * v[p];
    }
    return std::sqrt(sq);
  };
  const auto scale = [](std::vector<double>& v, double f)
  {
    for (auto& x : v) {
      x *= f;
    }
  };
  // a deterministic start with every algebraic component nonzero
  const auto start = [&](std::vector<double>& v)
  {
    for (std::size_t p = 0; p < n; ++p) {
      v[p] = 1.0 + (0.1 * static_cast<double>(p % 7));
    }
    const double nv = keep_algebraic(v);
    if (nv > 0.0) {
      scale(v, 1.0 / nv);
    }
    return nv;
  };
  if (start(m_v_) == 0.0) {
    return std::unexpected(std::string {"sigma_min: no algebraic unknown"});
  }
  m_problem_->assemble(AssemblyMode::algebraic_reinit, t, z, 0.0, m_values_);
  SigmaMinResult out;
  // σ_max: power iteration on g^T g with products in CSC (no LU)
  {
    double lambda = 0.0;
    for (int it = 0; it < opts.power_iter; ++it) {
      std::ranges::fill(m_y_, 0.0);
      for (Index c = 0; c < pat.n; ++c) {
        const double xc = m_v_[static_cast<std::size_t>(c)];
        for (Index q = pat.col_ptr[c]; q < pat.col_ptr[c + 1]; ++q) {
          m_y_[static_cast<std::size_t>(pat.row_idx[q])] +=
              m_values_[static_cast<std::size_t>(q)] * xc;
        }
      }
      const double ny = keep_algebraic(m_y_);
      lambda = ny;
      for (Index c = 0; c < pat.n; ++c) {
        double acc = 0.0;
        for (Index q = pat.col_ptr[c]; q < pat.col_ptr[c + 1]; ++q) {
          acc += m_values_[static_cast<std::size_t>(q)]
              * m_y_[static_cast<std::size_t>(pat.row_idx[q])];
        }
        m_w_[static_cast<std::size_t>(c)] = acc;
      }
      const double nw = keep_algebraic(m_w_);
      if (!(nw > 0.0) || !std::isfinite(nw)) {
        break;
      }
      std::ranges::copy(m_w_, m_v_.begin());
      scale(m_v_, 1.0 / nw);
    }
    out.sigma_max = lambda;  // ||g x|| with ||x|| = 1, x -> v_max
  }
  // σ_min: inverse iteration on (g^T g)^-1 = g^-1 g^-T
  if (const auto f = m_lu_.factor(m_values_, "dae_sigma_min"); !f) {
    out.singular = true;  // a zero / tiny pivot: singular to the LU
    return out;
  }
  start(m_v_);
  double sigma = std::numeric_limits<double>::infinity();
  for (int it = 0; it < opts.max_iter; ++it) {
    std::ranges::copy(m_v_, m_w_.begin());
    if (auto r = m_lu_.solve_transpose(m_w_); !r) {
      return std::unexpected(std::format("sigma_min: {}", r.error()));
    }
    ++out.solves;
    const double nw = keep_algebraic(m_w_);  // ||g^-T v|| -> 1 / σ_min
    if (!(nw > 0.0) || !std::isfinite(nw)) {
      out.singular = true;
      sigma = 0.0;
      break;
    }
    const double prev = sigma;
    sigma = 1.0 / nw;
    std::ranges::copy(m_w_, m_y_.begin());
    if (auto r = m_lu_.solve(m_y_); !r) {
      return std::unexpected(std::format("sigma_min: {}", r.error()));
    }
    ++out.solves;
    ++out.iterations;
    const double ny = keep_algebraic(m_y_);
    if (!(ny > 0.0) || !std::isfinite(ny)) {
      break;
    }
    std::ranges::copy(m_y_, m_v_.begin());
    scale(m_v_, 1.0 / ny);
    if (std::abs(sigma - prev) <= opts.rel_tol * sigma) {
      out.converged = true;
      break;
    }
  }
  out.sigma_min = std::isfinite(sigma) ? sigma : 0.0;
  // the critical unknown and the network share of the singular vector
  double total = 0.0;
  double bus = 0.0;
  std::size_t arg = 0;
  for (std::size_t p = 0; p < n; ++p) {
    const double v2 = m_v_[p] * m_v_[p];
    total += v2;
    if (m_bus_lu_[p] != 0) {
      bus += v2;
    }
    if (std::abs(m_v_[p]) > std::abs(m_v_[arg])) {
      arg = p;
    }
  }
  if (total > 0.0) {
    out.bus_share = bus / total;
    out.var = m_var_of_lu_[arg];
  }
  return out;
}

std::expected<SigmaMinResult, std::string> algebraic_sigma_min(
    const DaeProblem& problem,
    double t,
    std::span<const double> z,
    const SigmaMinOptions& opts)
{
  SigmaMinEstimator est;
  if (auto r = est.setup(problem); !r) {
    return std::unexpected(r.error());
  }
  return est.estimate(t, z, opts);
}

std::string AlgebraicCollapse::message(std::string_view context) const
{
  std::string head;
  switch (kind) {
    case CollapseKind::ibr_terminal_zero:
      head = std::format(
          "converter terminal at zero voltage at t = {:.6f} s, bus {} "
          "(|V| = {:.4f} p.u.) of {}, not a voltage collapse of the "
          "system: {}",
          t,
          vmin_bus,
          vmin,
          device,
          k_no_algebraic_solution);
      break;
    case CollapseKind::islanded_bus:
      head = std::format(
          "islanded bus at t = {:.6f} s, bus {} (|V| = {:.4f} p.u.) in an "
          "island of {} bus(es), not a voltage collapse of the system: {}",
          t,
          vmin_bus,
          vmin,
          island_buses,
          k_no_algebraic_solution);
      break;
    case CollapseKind::voltage_collapse:
      head = bus.empty()
          ? std::format("{} at t = {:.6f} s", k_no_algebraic_solution, t)
          : std::format(
                "voltage collapse at t = {:.6f} s, bus {} (|V| = {:.4f} "
                "p.u.): {}",
                t,
                bus,
                vm,
                k_no_algebraic_solution);
      break;
  }
  const std::string lowest = vmin_bus.empty()
      ? std::string {}
      : std::format("; lowest bus |V|: {} {:.4f} p.u.", vmin_bus, vmin);
  std::string sigma;
  if (evidence != CollapseEvidence::unknown) {
    sigma = std::format(
        "; sigma_min(dg/dy) = {:.3e} p.u. (sigma_max {:.3e}) on '{}', bus "
        "share {:.2f}: {}",
        sigma_min,
        sigma_max,
        sigma_var,
        sigma_bus_share,
        evidence == CollapseEvidence::near_singular
            ? "near-singular, a fold of the algebraic equations (physical)"
            : "regular, a non-smooth fold or a numerical failure");
  }
  return std::format(
      "{} near the trajectory ({}: Newton with a line search stalls at max "
      "|phi_alg| = {:.3e} on '{}'{}{})",
      head,
      context,
      residual,
      row,
      lowest,
      sigma);
}

namespace
{
/// Union-find root of `i` (path halving).
std::size_t collapse_island_root(std::vector<std::size_t>& parent,
                                 std::size_t i)
{
  while (parent[i] != i) {
    parent[i] = parent[parent[i]];
    i = parent[i];
  }
  return i;
}

/// `c.kind`, `c.device`, `c.island_buses` from dphi/dz at (t, z): the
/// islands are the groups of buses coupled by nonzero entries, the
/// converter at `c.vmin_bus` a device whose unknowns couple to the bus's.
void classify_collapse(const DaeProblem& problem,
                       double t,
                       std::span<const double> z,
                       AlgebraicCollapse& c)
{
  const auto n = static_cast<std::size_t>(problem.size());
  const auto& vars = problem.vars();
  const auto mask = problem.differential_mask();
  // the bus of each unknown "<bus>.vr" / "<bus>.vi" (npos: not a bus)
  constexpr auto k_none = std::numeric_limits<std::size_t>::max();
  std::vector<std::size_t> bus_of(n, k_none);
  std::map<std::string, std::size_t, std::less<>> bus_id;
  for (std::size_t i = 0; i < n; ++i) {
    const std::string_view name = vars[i].name;
    if (mask[i] == 0 && (name.ends_with(".vr") || name.ends_with(".vi"))) {
      bus_of[i] =
          bus_id
              .try_emplace(std::string {name.substr(0, name.size() - 3)},
                           bus_id.size())
              .first->second;
    }
  }
  const auto lowest = bus_id.find(c.vmin_bus);
  if (lowest == bus_id.end()) {
    return;
  }
  const std::size_t target = lowest->second;
  // the owner device of each unknown
  const auto devices = problem.devices();
  std::vector<std::size_t> device_of(n, k_none);
  for (std::size_t d = 0; d < devices.size(); ++d) {
    const auto [first, last] =
        problem.device_vars(DeviceIdx {static_cast<Index>(d)});
    for (auto v = first.pos(); v < last.pos(); ++v) {
      device_of[v] = d;
    }
  }
  const auto& pat = problem.pattern();
  std::vector<double> jac(static_cast<std::size_t>(pat.nnz()));
  problem.jacobian_phi(t, z, jac);
  const auto lu_of_var = problem.lu_of_var();
  std::vector<std::size_t> var_of_lu(n);
  for (std::size_t i = 0; i < n; ++i) {
    var_of_lu[static_cast<std::size_t>(lu_of_var[i])] = i;
  }
  std::vector<std::size_t> parent(bus_id.size());
  std::ranges::iota(parent, std::size_t {0});
  std::vector<std::uint8_t> device_at_target(devices.size(), 0);
  for (Index col = 0; col < pat.n; ++col) {
    const auto cv = var_of_lu[static_cast<std::size_t>(col)];
    for (Index q = pat.col_ptr[col]; q < pat.col_ptr[col + 1]; ++q) {
      if (jac[static_cast<std::size_t>(q)] == 0.0) {
        continue;
      }
      const auto rv = var_of_lu[static_cast<std::size_t>(pat.row_idx[q])];
      const auto br = bus_of[rv];
      const auto bc = bus_of[cv];
      if (br != k_none && bc != k_none) {
        const auto a = collapse_island_root(parent, br);
        const auto b = collapse_island_root(parent, bc);
        if (a != b) {
          parent[a] = b;
        }
      } else if (br == target && device_of[cv] != k_none) {
        device_at_target[device_of[cv]] = 1;
      } else if (bc == target && device_of[rv] != k_none) {
        device_at_target[device_of[rv]] = 1;
      }
    }
  }
  std::vector<int> size(bus_id.size(), 0);
  for (std::size_t b = 0; b < bus_id.size(); ++b) {
    ++size[collapse_island_root(parent, b)];
  }
  const auto own = collapse_island_root(parent, target);
  c.island_buses = size[own];
  const int largest = std::ranges::max(size);
  for (std::size_t d = 0; d < devices.size(); ++d) {
    if (device_at_target[d] != 0 && is_converter_model(devices[d]->model())) {
      c.device =
          std::format("{} '{}'", devices[d]->model(), devices[d]->name());
      break;
    }
  }
  if (c.vmin < k_ibr_terminal_zero_pu && !c.device.empty()) {
    c.kind = CollapseKind::ibr_terminal_zero;
  } else if (size[own] < largest) {
    c.kind = CollapseKind::islanded_bus;
  }
}
}  // namespace

AlgebraicCollapse describe_algebraic_collapse(const DaeProblem& problem,
                                              double t,
                                              std::span<const double> z)
{
  const auto n = static_cast<std::size_t>(problem.size());
  const auto mask = problem.differential_mask();
  std::vector<double> phi(n);
  problem.phi(t, z, phi);
  AlgebraicCollapse c {.t = t};
  std::optional<std::size_t> worst;
  for (std::size_t i = 0; i < n; ++i) {
    if (mask[i] == 0 && std::abs(phi[i]) > c.residual) {
      c.residual = std::abs(phi[i]);
      worst = i;
    }
  }
  // the buses: algebraic unknown pairs "<bus>.vr", "<bus>.vi"
  const auto& vars = problem.vars();
  std::map<std::string, std::size_t, std::less<>> alg;
  for (std::size_t i = 0; i < n; ++i) {
    if (mask[i] == 0) {
      alg.emplace(vars[i].name, i);
    }
  }
  const auto bus_vm = [&](std::string_view base) -> std::optional<double>
  {
    const auto r = alg.find(std::string {base} + ".vr");
    const auto m = alg.find(std::string {base} + ".vi");
    if (r == alg.end() || m == alg.end()) {
      return std::nullopt;
    }
    return std::hypot(z[r->second], z[m->second]);
  };
  const auto base_of = [](std::string_view name) -> std::string_view
  {
    return name.ends_with(".vr") || name.ends_with(".vi")
        ? name.substr(0, name.size() - 3)
        : std::string_view {};
  };
  double vmin = std::numeric_limits<double>::infinity();
  for (const auto& [name, i] : alg) {
    if (!name.ends_with(".vr")) {
      continue;
    }
    const auto base = base_of(name);
    if (const auto vm = bus_vm(base); vm && *vm < vmin) {
      vmin = *vm;
      c.vmin_bus = std::string {base};
      c.vmin = *vm;
    }
  }
  if (worst) {
    c.row = vars[*worst].name;
    const auto base = base_of(c.row);
    if (const auto vm = base.empty() ? std::nullopt : bus_vm(base); vm) {
      c.bus = std::string {base};
      c.vm = *vm;
    }
  }
  if (!c.vmin_bus.empty()) {
    classify_collapse(problem, t, z, c);
  }
  // σ_min(∂g/∂y) at the stall: physical near-singularity or not (one LU
  // and a few solves, only on this failure path)
  if (const auto sm = algebraic_sigma_min(problem, t, z); sm) {
    c.sigma_min = sm->sigma_min;
    c.sigma_max = sm->sigma_max;
    c.sigma_bus_share = sm->bus_share;
    if (sm->var < n) {
      c.sigma_var = vars[sm->var].name;
    }
    c.evidence = sm->sigma_min <= k_sigma_near_singular_pu
        ? CollapseEvidence::near_singular
        : CollapseEvidence::regular;
  }
  return c;
}

namespace
{
/// phi over the algebraic rows (the differential ones zeroed); returns
/// max |phi_alg| and writes sum phi_alg^2 to `sq`.
double algebraic_phi(const DaeProblem& problem,
                     double t,
                     std::span<const double> z,
                     std::span<double> phi,
                     double& sq)
{
  problem.phi(t, z, phi);
  const auto mask = problem.differential_mask();
  double res = 0.0;
  sq = 0.0;
  for (std::size_t i = 0; i < phi.size(); ++i) {
    if (mask[i] != 0) {
      phi[i] = 0.0;
    } else {
      res = std::max(res, std::abs(phi[i]));
      sq += phi[i] * phi[i];
    }
  }
  return res;
}
}  // namespace

std::expected<RobustNewtonResult, std::string> robust_algebraic_newton(
    const DaeProblem& problem,
    double t,
    std::span<double> z,
    DaeLinearSolver& lu,
    SolverStats* stats,
    const RobustNewtonOptions& opts)
{
  const auto n = static_cast<std::size_t>(problem.size());
  const auto mask = problem.differential_mask();
  std::vector<double> phi(n);
  std::vector<double> rhs(n);
  std::vector<double> dz(n);
  std::vector<double> trial(n);
  std::vector<double> values(static_cast<std::size_t>(problem.pattern().nnz()));
  RobustNewtonResult out;
  double merit = 0.0;  // sum phi_alg^2
  double res = algebraic_phi(problem, t, z, phi, merit);
  std::vector<double> best(z.begin(), z.end());
  double best_merit = merit;
  // the Newton direction at z (phi = phi(z)), a fresh Jacobian
  const auto direction = [&] -> std::expected<void, std::string>
  {
    problem.assemble(AssemblyMode::algebraic_reinit, t, z, 0.0, values);
    if (stats != nullptr) {
      ++stats->jac_evals;
      ++stats->factorizations;
      ++stats->solves;
      ++stats->newton_iters;
    }
    if (auto r = lu.factor(values, "dae_reinit"); !r) {
      return std::unexpected(r.error());
    }
    for (auto& v : phi) {
      v = -v;
    }
    problem.to_lu(phi, rhs);
    if (auto r = lu.solve(rhs); !r) {
      return std::unexpected(r.error());
    }
    problem.from_lu(rhs, dz);
    ++out.iterations;
    return {};
  };
  // full steps
  for (int it = 0; it < opts.full_iter && res > opts.tol; ++it) {
    if (auto d = direction(); !d) {
      return std::unexpected(d.error());
    }
    for (std::size_t i = 0; i < n; ++i) {
      if (mask[i] == 0) {
        z[i] += dz[i];
      }
    }
    res = algebraic_phi(problem, t, z, phi, merit);
    if (!std::isfinite(merit)) {
      break;
    }
    if (merit < best_merit) {
      best_merit = merit;
      std::ranges::copy(z, best.begin());
    }
  }
  if (std::isfinite(merit) && res <= opts.tol) {
    out.converged = true;
    out.residual = res;
    return out;
  }
  // damped steps from the least-residual iterate
  std::ranges::copy(best, z.begin());
  res = algebraic_phi(problem, t, z, phi, merit);
  // merit at the half-way iteration: the progress test at the end
  double merit_half = merit;
  for (int it = 0; it < opts.damped_iter && res > opts.tol; ++it) {
    if (it == opts.damped_iter / 2) {
      merit_half = merit;
    }
    if (auto d = direction(); !d) {
      return std::unexpected(d.error());
    }
    bool accepted = false;
    for (int halvings = 0;; ++halvings) {
      const double alpha = std::ldexp(1.0, -halvings);
      if (alpha < opts.alpha_min) {
        break;
      }
      for (std::size_t i = 0; i < n; ++i) {
        trial[i] = mask[i] == 0 ? z[i] + (alpha * dz[i]) : z[i];
      }
      double m_try = 0.0;
      const double r_try = algebraic_phi(problem, t, trial, phi, m_try);
      // Armijo on sum phi^2 along the Newton direction (slope -2 merit)
      if (std::isfinite(m_try) && m_try <= (1.0 - (1e-4 * alpha)) * merit) {
        std::ranges::copy(trial, z.begin());
        merit = m_try;
        res = r_try;
        accepted = true;
        break;
      }
    }
    if (!accepted) {
      res = algebraic_phi(problem, t, z, phi, merit);
      out.stalled = res > opts.stall_factor * opts.tol;
      out.residual = res;
      return out;
    }
  }
  out.converged = res <= opts.tol;
  out.residual = res;
  // every step accepted but |phi_alg|_2 not even halved over the second
  // half: crawling along a kink towards a local minimum of the residual
  // (Newton near a solution converges quadratically), a stall as well
  out.stalled = !out.converged && res > opts.stall_factor * opts.tol
      && merit > 0.25 * merit_half;
  return out;
}

namespace
{
/// Every algebraic residual at (t, z) is within c·eps times the sum of
/// the magnitudes of its row's terms, sum_j |J_ij z_j|: no Newton step
/// can lower it.
bool algebraic_residual_is_roundoff(const DaeProblem& problem,
                                    double t,
                                    std::span<const double> z,
                                    double c)
{
  const auto n = static_cast<std::size_t>(problem.size());
  const auto& pat = problem.pattern();
  std::vector<double> jac(static_cast<std::size_t>(pat.nnz()));
  problem.jacobian_phi(t, z, jac);
  const auto lu_of_var = problem.lu_of_var();
  std::vector<std::size_t> var_of_lu(n);
  for (std::size_t i = 0; i < n; ++i) {
    var_of_lu[static_cast<std::size_t>(lu_of_var[i])] = i;
  }
  std::vector<double> terms(n, 0.0);
  for (Index col = 0; col < pat.n; ++col) {
    const double zj = z[var_of_lu[static_cast<std::size_t>(col)]];
    for (Index q = pat.col_ptr[col]; q < pat.col_ptr[col + 1]; ++q) {
      terms[var_of_lu[static_cast<std::size_t>(pat.row_idx[q])]] +=
          std::abs(jac[static_cast<std::size_t>(q)] * zj);
    }
  }
  std::vector<double> phi(n);
  problem.phi(t, z, phi);
  const double ceps =
      roundoff_factor_or_default(c) * std::numeric_limits<double>::epsilon();
  const auto mask = problem.differential_mask();
  // written so that a NaN is not roundoff
  return std::ranges::all_of(
      std::views::iota(std::size_t {0}, n),
      [&](std::size_t i)
      { return mask[i] != 0 || std::abs(phi[i]) <= ceps * terms[i]; });
}

/// One round of `reinit_algebraic` on kept factors: Newton iterations
/// done, or nullopt when it did not converge (z is then not usable).
std::optional<int> reinit_on_kept_factors(const DaeProblem& problem,
                                          double t,
                                          std::span<double> z,
                                          DaeLinearSolver& lu,
                                          SolverStats* stats,
                                          const ReinitOptions& opts,
                                          bool first_round,
                                          ReinitFactors& kept)
{
  constexpr int k_max_iter = 10;
  constexpr double k_contraction = 0.1;
  const auto n = static_cast<std::size_t>(problem.size());
  const auto mask = problem.differential_mask();
  std::vector<double> phi(n);
  std::vector<double> rhs(n);
  std::vector<double> dz(n);
  std::vector<double> values;
  double old = 0.0;
  for (int it = 0; it <= k_max_iter; ++it) {
    double sq = 0.0;
    const double res = algebraic_phi(problem, t, z, phi, sq);
    if (!std::isfinite(sq)) {
      return std::nullopt;
    }
    if (res < opts.tol || (first_round && it == 0 && res <= opts.accept_tol)) {
      return it;
    }
    if (it == k_max_iter) {
      break;
    }
    if (!kept.valid || (it > 0 && res > k_contraction * old)) {
      values.resize(static_cast<std::size_t>(problem.pattern().nnz()));
      problem.assemble(AssemblyMode::algebraic_reinit, t, z, 0.0, values);
      if (stats != nullptr) {
        ++stats->jac_evals;
        ++stats->factorizations;
      }
      kept.valid = lu.factor(values, "dae_reinit_kept").has_value();
      if (!kept.valid) {
        return std::nullopt;
      }
    }
    old = res;
    for (auto& v : phi) {
      v = -v;
    }
    problem.to_lu(phi, rhs);
    if (stats != nullptr) {
      ++stats->solves;
      ++stats->newton_iters;
    }
    if (!lu.solve(rhs)) {
      return std::nullopt;
    }
    problem.from_lu(rhs, dz);
    double step = 0.0;
    for (std::size_t i = 0; i < n; ++i) {
      if (mask[i] == 0) {
        z[i] += dz[i];
        step = std::max(step, std::abs(dz[i]) / (1.0 + std::abs(z[i])));
      }
    }
    if (step < opts.step_tol) {
      return it + 1;
    }
  }
  return std::nullopt;
}
}  // namespace

std::expected<int, std::string> reinit_algebraic(DaeProblem& problem,
                                                 double t,
                                                 std::span<double> z,
                                                 std::span<double> zdot,
                                                 DaeLinearSolver& lu,
                                                 SolverStats* stats,
                                                 const ReinitOptions& opts,
                                                 AlgebraicCollapse* collapse,
                                                 ReinitFactors* kept)
{
  const auto n = static_cast<std::size_t>(problem.size());
  std::vector<double> phi(n);
  std::vector<double> rhs(n);
  std::vector<double> dz(n);
  std::vector<double> values(static_cast<std::size_t>(problem.pattern().nnz()));
  int total = 0;
  bool settled = false;
  // When Newton fails in the modes of a round (e.g. a constant-power law
  // past its nose after a deep voltage step, whose low-voltage mode is
  // not active yet), the modes are re-evaluated at the first Newton
  // iterate (the linearised post-event point), else at the iterate of
  // least residual, and the next round starts from the first of them
  // whose modes differ.
  std::vector<double> best(n);
  std::vector<double> first(n);
  std::vector<double> start;
  for (int round = 0; round < opts.max_rounds; ++round) {
    bool converged = false;
    if (kept != nullptr) {
      start.assign(z.begin(), z.end());
      if (const auto it = reinit_on_kept_factors(
              problem, t, z, lu, stats, opts, round == 0, *kept))
      {
        total += *it;
        converged = true;
      } else {
        // the round again from its first point, a Jacobian per iteration
        ++kept->fallbacks;
        kept->invalidate();
        std::ranges::copy(start, z.begin());
      }
    }
    std::string lu_error;
    bool have_first = false;
    double best_res = std::numeric_limits<double>::infinity();
    for (int it = 0; !converged && it < opts.max_iter; ++it) {
      problem.phi(t, z, phi);
      double res = 0.0;
      for (std::size_t i = 0; i < n; ++i) {
        if (problem.differential_mask()[i] != 0) {
          phi[i] = 0.0;
        } else {
          res = std::max(res, std::abs(phi[i]));
        }
      }
      if (res < opts.tol || (round == 0 && it == 0 && res <= opts.accept_tol)) {
        converged = true;
        break;
      }
      if (res < best_res) {
        best_res = res;
        std::ranges::copy(z, best.begin());
      }
      problem.assemble(AssemblyMode::algebraic_reinit, t, z, 0.0, values);
      if (stats != nullptr) {
        ++stats->jac_evals;
        ++stats->factorizations;
        ++stats->solves;
        ++stats->newton_iters;
      }
      if (auto r = lu.factor(values, "dae_robust_newton"); !r) {
        lu_error = r.error();
        break;
      }
      for (std::size_t i = 0; i < n; ++i) {
        phi[i] = -phi[i];
      }
      problem.to_lu(phi, rhs);
      if (auto r = lu.solve(rhs); !r) {
        lu_error = r.error();
        break;
      }
      problem.from_lu(rhs, dz);
      double step = 0.0;
      for (std::size_t i = 0; i < n; ++i) {
        z[i] += dz[i];
        step = std::max(step, std::abs(dz[i]) / (1.0 + std::abs(z[i])));
      }
      ++total;
      if (it == 0) {
        std::ranges::copy(z, first.begin());
        have_first = true;
      }
      if (step < opts.step_tol) {
        converged = true;
        break;
      }
    }
    if (!converged) {
      bool retry = false;
      const auto finite = [](std::span<const double> v)
      {
        return std::ranges::all_of(v,
                                   [](double x) { return std::isfinite(x); });
      };
      for (const auto* cand : {&first, &best}) {
        if (retry || (cand == &best && !std::isfinite(best_res))
            || (cand == &first && !have_first) || !finite(*cand))
        {
          continue;
        }
        std::ranges::copy(*cand, z.begin());
        retry = problem.update_modes(t, z);
      }
      if (retry) {
        continue;
      }
      if (!lu_error.empty()) {
        return std::unexpected(lu_error);
      }
      // every mode set Newton saw failed (e.g. a 2-cycle across a load's
      // constant-power / constant-impedance break): damped Newton from
      // the least-residual iterate; a stall there is no solution near
      if (std::isfinite(best_res) && finite(best)) {
        std::ranges::copy(best, z.begin());
        const RobustNewtonOptions ro {.tol = opts.tol, .full_iter = 0};
        auto rr = robust_algebraic_newton(problem, t, z, lu, stats, ro);
        if (!rr) {
          return std::unexpected(rr.error());
        }
        total += rr->iterations;
        converged = rr->converged
            || algebraic_residual_is_roundoff(
                        problem, t, z, opts.roundoff_factor);
        if (!converged && rr->stalled) {
          auto c = describe_algebraic_collapse(problem, t, z);
          auto msg = c.message("algebraic re-initialisation");
          if (collapse != nullptr) {
            *collapse = std::move(c);
          }
          return std::unexpected(std::move(msg));
        }
      }
      if (!converged) {
        return std::unexpected(std::format(
            "algebraic re-initialisation did not converge at t = {}", t));
      }
    }
    if (!problem.update_modes(t, z)) {
      settled = true;
      break;
    }
  }
  if (!settled) {
    return std::unexpected(std::format(
        "algebraic re-initialisation at t = {}: the device modes still "
        "change after {} rounds (limiter chatter)",
        t,
        opts.max_rounds));
  }
  problem.derivatives(t, z, zdot);
  return total;
}

double algebraic_residual(const DaeProblem& problem,
                          double t,
                          std::span<const double> z)
{
  std::vector<double> phi(static_cast<std::size_t>(problem.size()));
  problem.phi(t, z, phi);
  double res = 0.0;
  for (std::size_t i = 0; i < phi.size(); ++i) {
    if (problem.differential_mask()[i] == 0) {
      res = std::max(res, std::abs(phi[i]));
    }
  }
  return res;
}

std::expected<void, std::string> AlgebraicProjector::setup(
    DaeProblem& problem,
    std::string_view backend,
    double tol,
    sparse_lu::SymbolicCache* cache)
{
  m_problem_ = &problem;
  m_tol_ = tol;
  m_factored_ = false;
  m_stats_ = {};
  m_rescues_ = 0;
  m_collapse_.reset();
  const auto n = static_cast<std::size_t>(problem.size());
  m_phi_.assign(n, 0.0);
  m_rhs_.assign(n, 0.0);
  m_dz_.assign(n, 0.0);
  m_values_.assign(static_cast<std::size_t>(problem.pattern().nnz()), 0.0);
  return m_lu_.setup(problem.pattern(), backend, cache);
}

std::expected<int, std::string> AlgebraicProjector::project(double t,
                                                            std::span<double> z)
{
  if (m_problem_ == nullptr) {
    return std::unexpected(std::string {"AlgebraicProjector not set up"});
  }
  const auto& problem = *m_problem_;
  const std::size_t n = m_phi_.size();
  m_start_.assign(z.begin(), z.end());
  bool fresh = false;  // factored at this sample
  double old = 0.0;
  constexpr int k_max_iter = 10;
  for (int it = 0; it < k_max_iter; ++it) {
    problem.phi(t, z, m_phi_);
    double res = 0.0;
    for (std::size_t i = 0; i < n; ++i) {
      if (problem.differential_mask()[i] != 0) {
        m_phi_[i] = 0.0;
      } else {
        res = std::max(res, std::abs(m_phi_[i]));
      }
    }
    if (res <= m_tol_) {
      return it;
    }
    // a stale matrix that converges slowly is refreshed once per sample
    const bool slow = it > 0 && res > 0.1 * old;
    if (!m_factored_ || (slow && !fresh)) {
      problem.assemble(AssemblyMode::algebraic_reinit, t, z, 0.0, m_values_);
      ++m_stats_.jac_evals;
      ++m_stats_.factorizations;
      if (auto r = m_lu_.factor(m_values_, "dae_projection"); !r) {
        return std::unexpected(r.error());
      }
      m_factored_ = true;
      fresh = true;
    }
    old = res;
    for (auto& v : m_phi_) {
      v = -v;
    }
    problem.to_lu(m_phi_, m_rhs_);
    if (auto r = m_lu_.solve(m_rhs_); !r) {
      return std::unexpected(r.error());
    }
    ++m_stats_.solves;
    ++m_stats_.newton_iters;
    problem.from_lu(m_rhs_, m_dz_);
    for (std::size_t i = 0; i < n; ++i) {
      if (problem.differential_mask()[i] == 0) {
        z[i] += m_dz_[i];
      }
    }
  }
  // the simplified Newton missed (a matrix from the far side of a kink
  // of phi, e.g. a load's constant-power / constant-impedance break):
  // Newton with a fresh Jacobian at every iterate from the sample
  std::ranges::copy(m_start_, z.begin());
  const RobustNewtonOptions ro {.tol = m_tol_};
  auto rr = robust_algebraic_newton(problem, t, z, m_lu_, &m_stats_, ro);
  if (!rr) {
    return std::unexpected(rr.error());
  }
  m_factored_ = rr->iterations > 0 || m_factored_;
  if (rr->converged) {
    ++m_rescues_;
    return k_max_iter + rr->iterations;
  }
  if (rr->stalled) {
    m_collapse_ = describe_algebraic_collapse(problem, t, z);
    return std::unexpected(
        m_collapse_->message(std::format("output projection at t = {}", t)));
  }
  return std::unexpected(std::format(
      "output projection at t = {}: the algebraic residual did not fall "
      "below {} in {} iterations (then {} of Newton with a fresh Jacobian "
      "and a line search: {:.3e})",
      t,
      m_tol_,
      k_max_iter,
      rr->iterations,
      rr->residual));
}

std::optional<RootHit> locate_root(const DaeProblem& problem,
                                   const Interpolant& interp,
                                   double t0,
                                   std::span<const double> g0,
                                   double t1,
                                   std::span<const double> g1,
                                   double ttol)
{
  RootScratch scratch;
  return locate_root(problem, interp, t0, g0, t1, g1, ttol, scratch);
}

std::optional<RootHit> locate_root(const DaeProblem& problem,
                                   const Interpolant& interp,
                                   double t0,
                                   std::span<const double> g0,
                                   double t1,
                                   std::span<const double> g1,
                                   double ttol,
                                   RootScratch& scratch)
{
  const int nr = problem.num_roots();
  if (nr == 0) {
    return std::nullopt;
  }
  auto& zt = scratch.z;
  auto& g = scratch.g;
  zt.resize(static_cast<std::size_t>(problem.size()));
  g.resize(static_cast<std::size_t>(nr));
  std::optional<RootHit> best;
  for (int k = 0; k < nr; ++k) {
    const auto uk = static_cast<std::size_t>(k);
    // a g that lands exactly on 0 at the step end crosses there (the
    // next step starts at 0 and is not counted again)
    const bool crosses =
        (g0[uk] > 0.0 && g1[uk] <= 0.0) || (g0[uk] < 0.0 && g1[uk] >= 0.0);
    if (!crosses) {
      continue;
    }
    const double off = scratch.offset.empty() ? 0.0 : scratch.offset[uk];
    const auto eval = [&](double t)
    {
      interp(t, zt);
      problem.roots_of_owner(RootIdx {k}, t, zt, g);
      return g[uk] + off;
    };
    // bracket [a, b]: fa has g0's sign, fb has g1's sign
    double a = t0;
    double fa = g0[uk];
    double b = t1;
    double fb = g1[uk];
    if (best) {
      const double fbest = eval(best->t);
      if (fbest * fa > 0.0) {
        continue;  // crosses after the best root found so far
      }
      b = best->t;
      fb = fbest;
    }
    int side = 0;
    for (int it = 0; it < 200 && (b - a) > ttol && fb != 0.0; ++it) {
      double c = b - (fb * (b - a) / (fb - fa));
      // a secant iterate can overflow to NaN/Inf (huge fa/fb): fall back
      // to bisection instead of evaluating the interpolant at a garbage
      // time (a NaN c would escape the bracket and poison the search)
      if (!std::isfinite(c) || c <= a || c >= b) {
        c = 0.5 * (a + b);
      }
      const double fc = eval(c);
      if (!std::isfinite(fc)) {
        // the interpolant or the device is singular at c (a zero
        // tracking time, a kink): the crossing was real (a finite sign
        // change at the entry), so keep the bracket and shrink toward
        // the finite side instead of dropping the crossing — an
        // unhandled device re-fires the root at every step (the pi_vl
        // t_track = 0 chatter, test_block_pivl_track).  fb = NaN makes
        // the next secant degenerate to the bisection fallback above.
        spdlog::warn(
            "locate_root: non-finite g({:.6g}) = {:.6g} inside the bracket "
            "[{:.6g}, {:.6g}] of root {}: shrinking the bracket",
            c,
            fc,
            a,
            b,
            k);
        b = c;
        fb = std::numeric_limits<double>::quiet_NaN();
        continue;
      }
      if (fc * fa > 0.0) {
        a = c;
        fa = fc;
        if (side == -1) {
          fb *= 0.5;
        }
        side = -1;
      } else {
        b = c;
        fb = fc;
        if (side == 1) {
          fa *= 0.5;
        }
        side = 1;
      }
    }
    const double tr = b;  // far side of the crossing
    if (!best || tr < best->t) {
      best = RootHit {.t = tr, .index = RootIdx {k}};
    }
  }
  if (best) {
    // every other root that has changed sign by the located time crossed
    // there too (within ttol); without this, the next step starts on
    // its far side and its crossing is never reported
    interp(best->t, zt);
    problem.roots(best->t, zt, g);  // raw: the caller's RootRearm reads it
    for (int k = 0; k < nr; ++k) {
      const auto uk = static_cast<std::size_t>(k);
      const double gk =
          g[uk] + (scratch.offset.empty() ? 0.0 : scratch.offset[uk]);
      if (RootIdx {k} != best->index && g0[uk] != 0.0 && gk * g0[uk] <= 0.0) {
        best->also.emplace_back(k);
      }
    }
  }
  return best;
}

std::string_view event_state_name(EventState s) noexcept
{
  switch (s) {
    case EventState::consistent:
      return "consistent";
    case EventState::interpolant:
      return "interpolant";
  }
  return "consistent";
}

std::optional<EventState> parse_event_state(std::string_view name) noexcept
{
  for (const auto s : {EventState::consistent, EventState::interpolant}) {
    if (name == event_state_name(s)) {
      return s;
    }
  }
  return std::nullopt;
}

std::optional<RootHit> locate_event(const DaeProblem& problem,
                                    const Interpolant& interp,
                                    AlgebraicProjector* projector,
                                    double t0,
                                    std::span<const double> g0,
                                    double t1,
                                    std::span<const double> g1,
                                    double ttol,
                                    RootScratch& scratch,
                                    std::span<double> z_hit)
{
  auto hit = locate_root(problem, interp, t0, g0, t1, g1, ttol, scratch);
  if (!hit) {
    return hit;
  }
  if (projector == nullptr) {
    interp(hit->t, z_hit);
    return hit;
  }
  // the interpolant, then phi_alg = 0 with the differential unknowns
  // frozen (a failed projection: the interpolant, the behaviour before)
  const Interpolant consistent =
      [&interp, projector](double t, std::span<double> z)
  {
    interp(t, z);
    if (!projector->project(t, z)) {
      interp(t, z);
    }
  };
  const auto nr = static_cast<std::size_t>(problem.num_roots());
  const auto off = [&scratch](std::size_t k)
  { return scratch.offset.empty() ? 0.0 : scratch.offset[k]; };
  // z_hit may be the solver's own state, which its interpolant reads
  // (trap): written once, at the end
  std::vector<double> zc(static_cast<std::size_t>(problem.size()));
  std::vector<double> gc(nr);
  consistent(hit->t, zc);
  problem.roots(hit->t, zc, gc);
  for (std::size_t k = 0; k < nr; ++k) {
    gc[k] += off(k);
  }
  const auto k = static_cast<std::size_t>(hit->index.value_of());
  if (gc[k] * g0[k] > 0.0) {
    // not crossed on the consistent state: the crossing is later in the
    // step, located on consistent states from here
    const double ta = hit->t;
    auto again =
        locate_root(problem, consistent, ta, gc, t1, g1, ttol, scratch);
    if (again) {
      hit = std::move(again);
      consistent(hit->t, zc);
    }
  }
  // raw g at the hit's state (the caller's RootRearm reads it) and the
  // other roots that have changed sign by then
  scratch.g.resize(nr);
  problem.roots(hit->t, zc, scratch.g);
  hit->also.clear();
  for (std::size_t i = 0; i < nr; ++i) {
    const RootIdx ri {static_cast<int>(i)};
    if (ri != hit->index && g0[i] != 0.0
        && (scratch.g[i] + off(i)) * g0[i] <= 0.0)
    {
      hit->also.emplace_back(ri);
    }
  }
  std::ranges::copy(zc, z_hit.begin());
  return hit;
}

void RootRearm::note_hit(double t, std::span<const double> g_hit)
{
  m_g_hit_.assign(g_hit.begin(), g_hit.end());
  m_t_hit_ = t;
  m_have_hit_ = true;
}

void DecadeSketch::add(double r) noexcept
{
  ++count;
  if (!(r > 0.0)) {
    ++zeros;
    return;
  }
  max = std::max(max, r);
  const int k = static_cast<int>(std::floor(std::log10(r))) - k_lo;
  const auto b =
      static_cast<std::size_t>(std::clamp(k, 0, static_cast<int>(k_bins) - 1));
  ++bins[b];
}

double DecadeSketch::quantile(double q) const noexcept
{
  if (count == 0) {
    return 0.0;
  }
  const double target = q * static_cast<double>(count);
  auto cum = static_cast<double>(zeros);
  if (cum >= target) {
    return 0.0;
  }
  for (std::size_t b = 0; b < k_bins; ++b) {
    cum += static_cast<double>(bins[b]);
    if (cum >= target) {
      return std::min(max, std::pow(10.0, static_cast<int>(b) + 1 + k_lo));
    }
  }
  return max;
}

void RootRearm::arm(const DaeProblem& problem,
                    double rel_tol,
                    double t,
                    std::span<double> g,
                    bool hold)
{
  const bool after_hit = m_have_hit_ && m_t_hit_ == t;
  m_have_hit_ = false;
  const std::span<const double> g_hit = after_hit
      ? std::span<const double> {m_g_hit_}
      : std::span<const double> {};
  m_offset_.assign(g.size(), 0.0);
  m_tol_.assign(g.size(), 0.0);
  m_generation_.resize(g.size(), 0U);
  for (std::size_t i = 0; i < g.size(); ++i) {
    const RootIdx k {static_cast<int>(i)};
    // a root its device redefined by a mode switch since the previous
    // restart is never masked: its old sign says nothing about it
    const auto gen = problem.root_generation(k);
    const bool redefined = gen != m_generation_[i];
    m_generation_[i] = gen;
    if (rel_tol <= 0.0) {
      continue;
    }
    const double tol = rel_tol * problem.root_scale(k);
    if (!(std::abs(g[i]) < tol)) {
      continue;  // clear of zero at the restart: nothing to mask
    }
    // the side where the device's current mode holds: valid for the
    // function as it is now, redefined or not (asked only for the few
    // roots inside their band)
    const int hold_sign = hold ? problem.root_hold_sign(k) : 0;
    if (redefined && hold_sign == 0) {
      continue;
    }
    // reference sign: the mode's side when declared (an exact zero
    // included: a function pinned on its surface never chatters); else a
    // continuous root's far side at the crossing just located (the
    // restart may have moved it back to the near side); otherwise its
    // sign at the restart (0: an exact zero is already never counted as a
    // crossing, see locate_root)
    double ref = 0.0;
    if (hold_sign != 0) {
      ref = static_cast<double>(hold_sign);
    } else {
      const double gh = g_hit.size() == g.size() ? g_hit[i] : 0.0;
      const bool at_hit = gh != 0.0 && std::abs(gh) < tol;
      ref = at_hit && problem.root_continuous(k) ? gh : g[i];
    }
    if (ref == 0.0) {
      continue;
    }
    m_tol_[i] = tol;
    m_offset_[i] = std::copysign(tol, ref);
    g[i] += m_offset_[i];
    ++m_masked_;
  }
}

void RootRearm::apply(std::span<double> g) const
{
  if (m_offset_.size() != g.size()) {
    return;
  }
  for (std::size_t i = 0; i < g.size(); ++i) {
    g[i] += m_offset_[i];
  }
}

void RootRearm::release(std::span<double> g)
{
  if (m_offset_.size() != g.size()) {
    return;
  }
  for (std::size_t i = 0; i < g.size(); ++i) {
    const double off = m_offset_[i];
    if (off == 0.0) {
      continue;
    }
    const double raw = g[i] - off;
    if (std::abs(raw) > m_tol_[i] && raw * off > 0.0) {
      m_offset_[i] = 0.0;
      g[i] = raw;
    }
  }
}

std::unique_ptr<DaeSolverBackend> make_dae_solver(std::string_view name)
{
  if (name == "bdf") {
    return std::make_unique<BdfSolver>();
  }
  if (name == "trap") {
    return std::make_unique<TrapezoidalSolver>();
  }
  if (name == "cheb") {
    return std::make_unique<ChebyshevSolver>();
  }
  return nullptr;
}

}  // namespace gtopt::stab
