// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      dae_solver.cpp
 * @brief     Linear-solver wrapper, re-initialisation, root location
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 */

#include <algorithm>
#include <cmath>
#include <format>
#include <string_view>

#include <spdlog/spdlog.h>

#include <gtopt_stability/bdf_solver.hpp>
#include <gtopt_stability/chebyshev_solver.hpp>
#include <gtopt_stability/dae_solver.hpp>
#include <gtopt_stability/trapezoidal_solver.hpp>

namespace gtopt::stab
{

namespace
{
/// The hint appended to every builtin failure: pivoting backends run
/// only when named.
constexpr std::string_view k_lu_hint =
    "; the builtin LU keeps the problem's static pivot order: a pivoting "
    "backend runs only on request (--lu klu|eigen|superlu, "
    "DaeOptions::linear_solver)";
}  // namespace

std::expected<sparse_lu::Backend, std::string> resolve_lu_backend(
    std::string_view name)
{
  if (name.empty() || name == "auto") {
    return sparse_lu::Backend::builtin;
  }
  const auto b = sparse_lu::parse_backend(name);
  if (!b) {
    return std::unexpected(std::format(
        "unknown LU backend '{}' (builtin, klu, eigen, superlu; auto = "
        "builtin)",
        name));
  }
  if (!sparse_lu::is_available(*b)) {
    return std::unexpected(std::format("LU backend '{}' unavailable: {}",
                                       name,
                                       sparse_lu::backend_info(*b).note));
  }
  return *b;
}

std::expected<void, std::string> DaeLinearSolver::analyze(sparse_lu::Backend b)
{
  auto sym = m_cache_ != nullptr ? m_cache_->get(b, m_pattern_)
                                 : sparse_lu::analyze(b, m_pattern_);
  ++m_analyzes_;
  if (!sym) {
    return std::unexpected(std::format(
        "sparse LU analyze ({}): {}{}",
        sparse_lu::backend_name(b),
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
  const auto b = resolve_lu_backend(backend);
  if (!b) {
    return std::unexpected(b.error());
  }
  return analyze(*b);
}

std::expected<void, std::string> DaeLinearSolver::factor(
    std::span<const double> values)
{
  if (!m_numeric_) {
    return std::unexpected(std::string {"LU not set up"});
  }
  const bool refactor = m_numeric_->factored();
  auto r = refactor ? m_numeric_->refactor(values) : m_numeric_->factor(values);
  m_rescue_active_ = false;
  if (!r && refactor && m_backend_ != sparse_lu::Backend::builtin) {
    // re-pivot (the builtin's pivot order is static: factor would repeat
    // the refactor)
    r = m_numeric_->factor(values);
  }
  if (!r && m_backend_ != sparse_lu::Backend::builtin && rescue(values)) {
    return {};
  }
  if (!r) {
    const auto& e = r.error();  // names the backend and the column
    return std::unexpected(std::format("{}{}",
                                       e.message,
                                       m_backend_ == sparse_lu::Backend::builtin
                                           ? k_lu_hint
                                           : std::string_view {}));
  }
  return {};
}

bool DaeLinearSolver::rescue(std::span<const double> values)
{
  // Only for an explicitly requested pivoting backend (KLU: its block
  // triangular form is fixed at analyze, so the consistent-reinit matrix
  // can read as singular): that one matrix goes to gtopt's builtin LU,
  // the next factor goes back to the requested backend.  Never the other
  // way round: a builtin failure is reported, not hidden.
  if (m_rescue_numeric_ && m_rescue_numeric_->factor(values)) {
    m_rescue_active_ = true;
    ++m_rescues_;
    return true;
  }
  auto sym = sparse_lu::analyze(sparse_lu::Backend::builtin, m_pattern_);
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

std::expected<void, std::string> DaeLinearSolver::solve(std::span<double> rhs)
{
  sparse_lu::Numeric* num = nullptr;
  if (m_rescue_active_ && m_rescue_numeric_) {
    num = &*m_rescue_numeric_;
  } else if (m_numeric_) {
    num = &*m_numeric_;
  } else {
    return std::unexpected(std::string {"LU not set up"});
  }
  if (auto r = num->solve(rhs); !r) {
    return std::unexpected(
        std::format("sparse LU solve: {}", r.error().message));
  }
  return {};
}

std::size_t DaeLinearSolver::fill_nnz() const noexcept
{
  return m_numeric_ ? m_numeric_->fill_nnz() : 0;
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

std::expected<int, std::string> reinit_algebraic(DaeProblem& problem,
                                                 double t,
                                                 std::span<double> z,
                                                 std::span<double> zdot,
                                                 DaeLinearSolver& lu,
                                                 SolverStats* stats,
                                                 const ReinitOptions& opts)
{
  const auto n = static_cast<std::size_t>(problem.size());
  std::vector<double> phi(n);
  std::vector<double> rhs(n);
  std::vector<double> dz(n);
  std::vector<double> values(static_cast<std::size_t>(problem.pattern().nnz()));
  int total = 0;
  bool settled = false;
  for (int round = 0; round < opts.max_rounds; ++round) {
    bool converged = false;
    for (int it = 0; it < opts.max_iter; ++it) {
      problem.phi(t, z, phi);
      double res = 0.0;
      for (std::size_t i = 0; i < n; ++i) {
        if (problem.differential_mask()[i] != 0) {
          phi[i] = 0.0;
        } else {
          res = std::max(res, std::abs(phi[i]));
        }
      }
      if (res < opts.tol) {
        converged = true;
        break;
      }
      problem.assemble(AssemblyMode::algebraic_reinit, t, z, 0.0, values);
      if (stats != nullptr) {
        ++stats->jac_evals;
        ++stats->factorizations;
        ++stats->solves;
      }
      if (auto r = lu.factor(values); !r) {
        return std::unexpected(r.error());
      }
      for (std::size_t i = 0; i < n; ++i) {
        phi[i] = -phi[i];
      }
      problem.to_lu(phi, rhs);
      if (auto r = lu.solve(rhs); !r) {
        return std::unexpected(r.error());
      }
      problem.from_lu(rhs, dz);
      double step = 0.0;
      for (std::size_t i = 0; i < n; ++i) {
        z[i] += dz[i];
        step = std::max(step, std::abs(dz[i]) / (1.0 + std::abs(z[i])));
      }
      ++total;
      if (step < opts.step_tol) {
        converged = true;
        break;
      }
    }
    if (!converged) {
      return std::unexpected(std::format(
          "algebraic re-initialisation did not converge at t = {}", t));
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
      if (auto r = m_lu_.factor(m_values_); !r) {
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
  return std::unexpected(std::format(
      "output projection at t = {}: the algebraic residual did not fall "
      "below {} in {} iterations",
      t,
      m_tol_,
      k_max_iter));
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
      problem.roots(t, zt, g);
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
    bool located = true;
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
        // the interpolant or the device returned a non-finite g inside
        // the bracket: report and treat the root as not crossed rather
        // than driving the bracket with NaN
        spdlog::warn(
            "locate_root: non-finite g({:.6g}) = {:.6g} inside the bracket "
            "[{:.6g}, {:.6g}] of root {}: crossing not located",
            c,
            fc,
            a,
            b,
            k);
        located = false;
        break;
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
    if (!located) {
      continue;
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

void RootRearm::note_hit(double t, std::span<const double> g_hit)
{
  m_g_hit_.assign(g_hit.begin(), g_hit.end());
  m_t_hit_ = t;
  m_have_hit_ = true;
}

void RootRearm::arm(const DaeProblem& problem,
                    double rel_tol,
                    double t,
                    std::span<double> g)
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
    if (rel_tol <= 0.0 || redefined) {
      continue;
    }
    const double tol = rel_tol * problem.root_scale(k);
    if (!(std::abs(g[i]) < tol)) {
      continue;  // clear of zero at the restart: nothing to mask
    }
    // reference sign: a continuous root's far side at the crossing just
    // located (the restart may have moved it back to the near side);
    // otherwise its sign at the restart (0: an exact zero is already
    // never counted as a crossing, see locate_root)
    const double gh = g_hit.size() == g.size() ? g_hit[i] : 0.0;
    const bool at_hit = gh != 0.0 && std::abs(gh) < tol;
    const double ref = at_hit && problem.root_continuous(k) ? gh : g[i];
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
