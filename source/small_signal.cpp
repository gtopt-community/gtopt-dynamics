// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      small_signal.cpp
 * @brief     Small-signal (modal) analysis of the RMS DAE
 * @date      2026-12-08
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 */

#include <algorithm>
#include <chrono>
#include <cmath>
#include <complex>
#include <cstddef>
#include <format>
#include <memory>
#include <numbers>
#include <numeric>
#include <ranges>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <gtopt/csv_table_writer.hpp>
#include <gtopt/file_io.hpp>
#include <gtopt_stability/dae_solver.hpp>
#include <gtopt_stability/lapack_dense.hpp>
#include <gtopt_stability/models/machine_dae.hpp>
#include <gtopt_stability/simulation.hpp>
#include <gtopt_stability/small_signal.hpp>
#include <gtopt_stability/trajectory_output.hpp>
#include <spdlog/spdlog.h>

namespace gtopt::stab
{

namespace
{

using clock_type = std::chrono::steady_clock;

double seconds_since(clock_type::time_point t0)
{
  return std::chrono::duration<double>(clock_type::now() - t0).count();
}

/// A mode is a zero one when |λ| is within this many times its error.
/// Measured on the state matrices of 27 cases, plain and with scaled
/// states: the zero eigenvalues are at most 14 times (108 with the error
/// of the operating point left out), the other modes at least 2.8e4 times.
constexpr double k_zero_error = 100.0;
/// An oscillatory mode: Im λ above this [rad/s].
constexpr double k_min_omega = 1e-3;
/// |θ| / max|θ| below which a shift-invert Ritz value is an infinite
/// eigenvalue of the pencil (λ = σ − 1/θ beyond any physical mode)
constexpr double k_infinite_theta = 1e-8;

double norm2(std::span<const Complex> v)
{
  double s = 0.0;
  for (const auto& c : v) {
    s += std::norm(c);
  }
  return std::sqrt(s);
}

/// v scaled to unit 2-norm with its largest component real positive.
void normalize_phase(std::span<Complex> v)
{
  std::size_t imax = 0;
  double amax = -1.0;
  for (std::size_t i = 0; i < v.size(); ++i) {
    if (std::abs(v[i]) > amax) {
      amax = std::abs(v[i]);
      imax = i;
    }
  }
  const double nv = norm2(v);
  if (nv == 0.0 || amax <= 0.0) {
    return;
  }
  const Complex rot = std::conj(v[imax]) / (amax * nv);
  for (auto& c : v) {
    c *= rot;
  }
}

double damping_of(Complex l)
{
  const double a = std::abs(l);
  return a > 0.0 ? -l.real() / a : 0.0;
}

/// Distance from eigenvalue @p j to the nearest other one.
double gap_of(std::span<const Complex> lambda, std::size_t j)
{
  double gap = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < lambda.size(); ++i) {
    if (i != j) {
      gap = std::min(gap, std::abs(lambda[i] - lambda[j]));
    }
  }
  return gap;
}

/// λ is zero within its error.  @p error is the first-order one, δA over
/// the eigenvalue's condition s.  Close to a defective pair s ≈ gap / w (w
/// the coupling) and that bound diverges, while the pair only moves by
/// sqrt(δA·w) = sqrt(error·gap): the angle's double zero does, a repeated
/// time constant is not taken for a zero.
bool is_zero_eigenvalue(Complex lambda, double error, double gap)
{
  const double a = std::abs(lambda);
  if (a == 0.0 || gap == 0.0) {
    return a == 0.0;
  }
  const double e = k_zero_error * error;
  return a <= std::min(e, std::sqrt(e * gap));
}

void mark_reference(Mode& m)
{
  m.reference = true;
  m.damping = 0.0;
  m.electromechanical = false;
}

/// Ascending damping, the reference modes last.
void sort_modes(std::vector<Mode>& modes)
{
  std::ranges::stable_sort(
      modes,
      [](const Mode& a, const Mode& b)
      {
        return a.reference != b.reference ? b.reference : a.damping < b.damping;
      });
}

/// ψ from the left vector w (wᴴ A = λ wᴴ) and v: ψ_k = conj(w_k) / (wᴴ
/// v); participation p_k = v_k ψ_k; the electromechanical ratio.
void participation(Mode& m,
                   std::span<const Complex> w,
                   std::span<const StateInfo> states)
{
  Complex s {};
  for (std::size_t k = 0; k < w.size(); ++k) {
    s += std::conj(w[k]) * m.right[k];
  }
  const std::size_t n = m.right.size();
  m.left.assign(n, Complex {});
  m.participation.assign(n, Complex {});
  if (std::abs(s) == 0.0) {
    return;
  }
  double em = 0.0;
  double other = 0.0;
  double pmax = -1.0;
  StateRole top = StateRole::other;
  for (std::size_t k = 0; k < n; ++k) {
    m.left[k] = std::conj(w[k]) / s;
    m.participation[k] = m.right[k] * m.left[k];
    const double a = std::abs(m.participation[k]);
    if (states[k].role == StateRole::other) {
      other += a;
    } else {
      em += a;
    }
    if (a > pmax) {
      pmax = a;
      top = states[k].role;
    }
  }
  if (other > 0.0) {
    m.em_ratio = em / other;
  } else {
    m.em_ratio = em > 0.0 ? std::numeric_limits<double>::infinity() : 0.0;
  }
  // the rotor states dominate the mode: their summed participation
  // outweighs the rest (PST's ratio), or the largest single participant
  // is a rotor angle / speed (a controlled machine's swing mode, where the
  // flux, exciter and PSS states together can outweigh the rotor ones)
  m.electromechanical = m.lambda.imag() > k_min_omega
      && (m.em_ratio > 1.0 || top != StateRole::other);
}

void set_lambda(Mode& m, Complex l)
{
  m.lambda = l;
  m.freq_hz = l.imag() / (2.0 * std::numbers::pi);
  m.damping = damping_of(l);
}

/// y = J x over the CSC pattern (LU order).
void csc_mul(const sparse_lu::Pattern& p,
             std::span<const double> vals,
             std::span<const double> x,
             std::span<double> y)
{
  std::ranges::fill(y, 0.0);
  for (Index c = 0; c < p.n; ++c) {
    const double xc = x[static_cast<std::size_t>(c)];
    if (xc == 0.0) {
      continue;
    }
    for (Index q = p.col_ptr[c]; q < p.col_ptr[c + 1]; ++q) {
      y[static_cast<std::size_t>(p.row_idx[q])] +=
          vals[static_cast<std::size_t>(q)] * xc;
    }
  }
}

/// Error of the algebraic equations at the linearisation point: their
/// residual plus the roundoff of their terms, eps·max |J|·|z|.  The angle
/// shift is a null vector of J only where these equations hold.
double algebraic_error(const DaeProblem& problem,
                       double t,
                       std::span<const double> z)
{
  const auto n = static_cast<std::size_t>(problem.size());
  const auto& pat = problem.pattern();
  std::vector<double> vals(static_cast<std::size_t>(pat.nnz()));
  problem.jacobian_phi(t, z, vals);
  for (double& v : vals) {
    v = std::abs(v);
  }
  const auto lu_of = problem.lu_of_var();
  std::vector<double> x(n);
  for (std::size_t i = 0; i < n; ++i) {
    x[static_cast<std::size_t>(lu_of[i])] = std::abs(z[i]);
  }
  std::vector<double> terms(n);
  csc_mul(pat, vals, x, terms);
  std::vector<double> phi(n);
  problem.phi(t, z, phi);
  double residual = 0.0;
  double magnitude = 0.0;
  for (std::size_t i = 0; i < n; ++i) {
    if (!problem.is_differential(VarIdx {static_cast<Index>(i)})) {
      residual = std::max(residual, std::abs(phi[i]));
      magnitude =
          std::max(magnitude, terms[static_cast<std::size_t>(lu_of[i])]);
    }
  }
  return residual + (std::numeric_limits<double>::epsilon() * magnitude);
}

/// First-order effect on λ of an error @p alg of the algebraic equations,
/// which enters each state's equation divided by its mass.
double point_error(const Mode& m, std::span<const StateInfo> states, double alg)
{
  double s = 0.0;
  for (std::size_t k = 0; k < m.left.size(); ++k) {
    s += std::abs(m.left[k]) / states[k].mass;
  }
  return alg * s * norm2(m.right);
}

/// The states (differential, not frozen) in unknown order.
std::vector<VarIdx> state_vars(const DaeProblem& problem)
{
  std::vector<VarIdx> out;
  for (int i = 0; i < problem.size(); ++i) {
    const VarIdx v {i};
    if (problem.is_differential(v) && !problem.frozen(v)) {
      out.push_back(v);
    }
  }
  return out;
}

}  // namespace

// ---- names -------------------------------------------------------------

std::optional<EigenMethod> parse_eigen_method(std::string_view s) noexcept
{
  if (s == "auto" || s == "automatic") {
    return EigenMethod::automatic;
  }
  if (s == "dense") {
    return EigenMethod::dense;
  }
  if (s == "arnoldi" || s == "sparse") {
    return EigenMethod::arnoldi;
  }
  return std::nullopt;
}

std::string_view eigen_method_name(EigenMethod m) noexcept
{
  switch (m) {
    case EigenMethod::automatic:
      return "auto";
    case EigenMethod::dense:
      return "dense";
    case EigenMethod::arnoldi:
      return "arnoldi";
  }
  return "auto";
}

// ---- states --------------------------------------------------------------

std::vector<StateInfo> state_infos(const DaeProblem& problem)
{
  const auto n = static_cast<std::size_t>(problem.size());
  std::vector<int> owner(n, -1);
  std::vector<StateRole> role(n, StateRole::other);
  const auto devices = problem.devices();
  for (std::size_t d = 0; d < devices.size(); ++d) {
    const auto [first, last] =
        problem.device_vars(DeviceIdx {static_cast<Index>(d)});
    for (auto i = first.pos(); i < last.pos(); ++i) {
      owner[i] = static_cast<int>(d);
    }
    if (const auto* m = dynamic_cast<const MachineDae*>(devices[d].get())) {
      role[m->var_delta().pos()] = StateRole::rotor_angle;
      role[m->var_dw().pos()] = StateRole::rotor_speed;
    }
  }
  std::vector<StateInfo> out;
  for (const VarIdx v : state_vars(problem)) {
    const auto i = v.pos();
    StateInfo s;
    s.var = v;
    s.name = problem.var(static_cast<int>(i)).name;
    s.mass = problem.mass(static_cast<int>(i));
    s.role = role[i];
    if (owner[i] >= 0) {
      s.device =
          std::string {devices[static_cast<std::size_t>(owner[i])]->name()};
    }
    out.push_back(std::move(s));
  }
  return out;
}

// ---- the state matrix ------------------------------------------------------

std::expected<StateMatrix, std::string> state_matrix(
    const DaeProblem& problem,
    double t,
    std::span<const double> z,
    std::string_view linear_solver)
{
  StateMatrix out;
  out.states = state_vars(problem);
  const auto& pat = problem.pattern();
  const auto nnz = static_cast<std::size_t>(pat.nnz());
  const auto n = static_cast<std::size_t>(problem.size());
  const auto nx = out.states.size();
  // the consistent re-initialisation matrix [I 0; G_x G_y]
  std::vector<double> rvals(nnz);
  problem.assemble(AssemblyMode::algebraic_reinit, t, z, 0.0, rvals);
  DaeLinearSolver lu;
  if (auto r = lu.setup(pat, linear_solver); !r) {
    return std::unexpected(r.error());
  }
  if (auto r = lu.factor(rvals); !r) {
    return std::unexpected(std::format(
        "small-signal: algebraic elimination (G_y): {}", r.error()));
  }
  ++out.factorizations;
  std::vector<double> jphi(nnz);
  problem.jacobian_phi(t, z, jphi);
  const auto lu_of = problem.lu_of_var();
  std::vector<double> w(n);
  std::vector<double> y(n);
  out.a.assign(nx * nx, 0.0);
  for (std::size_t j = 0; j < nx; ++j) {
    std::ranges::fill(w, 0.0);
    w[static_cast<std::size_t>(lu_of[out.states[j].pos()])] = 1.0;
    if (auto r = lu.solve(w); !r) {
      return std::unexpected(r.error());
    }
    ++out.solves;
    csc_mul(pat, jphi, w, y);
    for (std::size_t i = 0; i < nx; ++i) {
      const auto vi = out.states[i];
      const double aij = -y[static_cast<std::size_t>(lu_of[vi.pos()])]
          / problem.mass(static_cast<int>(vi.pos()));
      if (!std::isfinite(aij)) {
        // LAPACK would only report an "illegal value" / no convergence
        return std::unexpected(std::format(
            "small-signal: state matrix entry A({}, {}) = {} (row '{}', "
            "column '{}'): a non-finite Jacobian entry or algebraic "
            "elimination at the linearisation point",
            i,
            j,
            aij,
            problem.var(static_cast<int>(vi.pos())).name,
            problem.var(static_cast<int>(out.states[j].pos())).name));
      }
      out.a[(j * nx) + i] = aij;
    }
  }
  return out;
}

// ---- the complex pencil solve ----------------------------------------------

std::expected<void, std::string> PencilSolver::setup(
    const sparse_lu::Pattern& jpattern,
    bool transpose,
    std::string_view linear_solver,
    sparse_lu::SymbolicCache* cache)
{
  const auto backend = resolve_lu_backend(linear_solver);
  if (!backend) {
    return std::unexpected(backend.error());
  }
  m_backend_ = *backend;
  m_base_ = jpattern;
  m_transpose_ = transpose;
  const Index n = jpattern.n;
  m_n_ = static_cast<std::size_t>(n);
  const auto nnz = static_cast<std::size_t>(jpattern.nnz());
  sparse_lu::RawPatternBuilder pb(2 * n);
  std::vector<Index> e00(nnz);
  std::vector<Index> e01(nnz);
  std::vector<Index> e10(nnz);
  std::vector<Index> e11(nnz);
  m_diag_.assign(m_n_, -1);
  for (Index c = 0; c < n; ++c) {
    for (Index q = jpattern.col_ptr[c]; q < jpattern.col_ptr[c + 1]; ++q) {
      const Index r = jpattern.row_idx[q];
      const Index rr = transpose ? c : r;
      const Index cc = transpose ? r : c;
      const auto uq = static_cast<std::size_t>(q);
      e00[uq] = pb.add(2 * rr, 2 * cc);
      e01[uq] = pb.add(2 * rr, (2 * cc) + 1);
      e10[uq] = pb.add((2 * rr) + 1, 2 * cc);
      e11[uq] = pb.add((2 * rr) + 1, (2 * cc) + 1);
      if (r == c) {
        m_diag_[static_cast<std::size_t>(r)] = q;
      }
    }
  }
  if (std::ranges::any_of(m_diag_, [](Index q) { return q < 0; })) {
    return std::unexpected(
        std::string {"small-signal: the Jacobian pattern lacks a diagonal"});
  }
  IndexVector<Index> slot;
  m_pat2_ = pb.finish(slot);
  if (m_pat2_.col_ptr.empty()) {
    return std::unexpected(std::string {"small-signal: invalid 2n pattern"});
  }
  m_s00_.resize(nnz);
  m_s01_.resize(nnz);
  m_s10_.resize(nnz);
  m_s11_.resize(nnz);
  for (std::size_t q = 0; q < nnz; ++q) {
    m_s00_[q] = slot[e00[q]];
    m_s01_[q] = slot[e01[q]];
    m_s10_[q] = slot[e10[q]];
    m_s11_[q] = slot[e11[q]];
  }
  auto sym = cache != nullptr ? cache->get(m_backend_, m_pat2_)
                              : sparse_lu::analyze(m_backend_, m_pat2_);
  if (!sym) {
    return std::unexpected(
        std::format("small-signal: sparse LU analyze ({}): {}",
                    lu_backend_display_name(m_backend_),
                    sym.error().message));
  }
  m_symbolic_ = *sym;
  m_numeric_.emplace(m_symbolic_);
  m_vals_.assign(nnz, Complex {});
  m_rot_.assign(m_n_, Complex {1.0, 0.0});
  m_flip_.assign(m_n_, 0);
  m_real_.assign(static_cast<std::size_t>(m_pat2_.nnz()), 0.0);
  m_rhs_.assign(2 * m_n_, 0.0);
  m_r_.assign(m_n_, Complex {});
  m_b_.assign(m_n_, Complex {});
  return {};
}

std::expected<void, std::string> PencilSolver::factor(
    std::span<const double> jvals,
    std::span<const double> mass_lu,
    Complex sigma)
{
  if (!m_numeric_) {
    return std::unexpected(std::string {"PencilSolver: not set up"});
  }
  const auto nnz = m_vals_.size();
  for (std::size_t q = 0; q < nnz; ++q) {
    m_vals_[q] = Complex {jvals[q], 0.0};
  }
  for (std::size_t p = 0; p < m_n_; ++p) {
    m_vals_[static_cast<std::size_t>(m_diag_[p])] += sigma * mass_lu[p];
  }
  // a pivoting backend needs no rotation; the gtopt-lu's static pivots
  // read the real part of each complex pivot first
  const bool rotate = m_backend_ == sparse_lu::Backend::builtin;
  constexpr int k_max_flips = 64;
  for (int attempt = 0;; ++attempt) {
    for (std::size_t p = 0; p < m_n_; ++p) {
      const Complex d = m_vals_[static_cast<std::size_t>(m_diag_[p])];
      Complex rot {1.0, 0.0};
      if (rotate && std::abs(d) > 0.0) {
        rot = std::conj(d) / std::abs(d);
      }
      if (m_flip_[p] != 0) {
        rot *= Complex {0.0, 1.0};
      }
      m_rot_[p] = rot;
    }
    const Index n = m_base_.n;
    for (Index c = 0; c < n; ++c) {
      for (Index q = m_base_.col_ptr[c]; q < m_base_.col_ptr[c + 1]; ++q) {
        const auto uq = static_cast<std::size_t>(q);
        const auto row =
            static_cast<std::size_t>(m_transpose_ ? c : m_base_.row_idx[q]);
        const Complex w = m_rot_[row] * m_vals_[uq];
        m_real_[static_cast<std::size_t>(m_s00_[uq])] = w.real();
        m_real_[static_cast<std::size_t>(m_s01_[uq])] = -w.imag();
        m_real_[static_cast<std::size_t>(m_s10_[uq])] = w.imag();
        m_real_[static_cast<std::size_t>(m_s11_[uq])] = w.real();
      }
    }
    ++m_factors_;
    auto r = m_numeric_->factor(m_real_);
    if (r) {
      return {};
    }
    const auto& e = r.error();
    if (!rotate || !e.col.has_value() || attempt >= k_max_flips) {
      return std::unexpected(std::format(
          "small-signal: factor of J + sigma M (sigma = {:.6g}{:+.6g}"
          "j, {}): {}",
          sigma.real(),
          sigma.imag(),
          lu_backend_display_name(m_backend_),
          e.message));
    }
    // the static pivot of that unknown's real copy failed: turn its row a
    // further 90° (the complex pivot's imaginary part becomes the real one)
    const auto p = static_cast<std::size_t>(e.col.value_of()) / 2;
    m_flip_[p] ^= 1U;
    ++m_flip_count_;
  }
}

void PencilSolver::apply(std::span<const Complex> x, std::span<Complex> y) const
{
  std::ranges::fill(y, Complex {});
  const Index n = m_base_.n;
  for (Index c = 0; c < n; ++c) {
    const auto uc = static_cast<std::size_t>(c);
    for (Index q = m_base_.col_ptr[c]; q < m_base_.col_ptr[c + 1]; ++q) {
      const auto r = static_cast<std::size_t>(m_base_.row_idx[q]);
      const Complex v = m_vals_[static_cast<std::size_t>(q)];
      if (m_transpose_) {
        y[uc] += v * x[r];
      } else {
        y[r] += v * x[uc];
      }
    }
  }
}

std::expected<double, std::string> PencilSolver::solve(std::span<Complex> x)
{
  if (!m_numeric_ || !m_numeric_->factored()) {
    return std::unexpected(std::string {"PencilSolver: not factored"});
  }
  std::ranges::copy(x, m_b_.begin());
  const double nb = norm2(m_b_);
  if (nb == 0.0) {
    return 0.0;
  }
  // the residual of the current x is r = b - C x; the first pass solves
  // with x = 0 (r = b)
  std::ranges::copy(m_b_, m_r_.begin());
  std::ranges::fill(x, Complex {});
  constexpr int k_refine = 3;
  double rel = 1.0;
  for (int pass = 0; pass < k_refine; ++pass) {
    for (std::size_t p = 0; p < m_n_; ++p) {
      const Complex rb = m_rot_[p] * m_r_[p];
      m_rhs_[2 * p] = rb.real();
      m_rhs_[(2 * p) + 1] = rb.imag();
    }
    if (auto s = m_numeric_->solve(m_rhs_); !s) {
      return std::unexpected(s.error().message);
    }
    ++m_solves_;
    for (std::size_t p = 0; p < m_n_; ++p) {
      x[p] += Complex {m_rhs_[2 * p], m_rhs_[(2 * p) + 1]};
    }
    apply(x, m_r_);
    for (std::size_t p = 0; p < m_n_; ++p) {
      m_r_[p] = m_b_[p] - m_r_[p];
    }
    rel = norm2(m_r_) / nb;
    if (rel < 1e-14) {
      break;
    }
  }
  return rel;
}

// ---- Krylov–Schur
// ------------------------------------------------------------

namespace
{

struct KsResult
{
  std::vector<Complex> theta {};
  std::vector<Complex> x {};  ///< n × k, column-major
  std::vector<double> res {};
  int restarts {0};
};

/// Indices of the @p k largest |T_ii| (select mask for ztrsen).
std::vector<int> select_largest(const lapack::ComplexSchur& s, std::size_t k)
{
  std::vector<std::size_t> idx(s.n);
  std::ranges::iota(idx, std::size_t {0});
  std::ranges::stable_sort(
      idx,
      [&](std::size_t a, std::size_t b)
      { return std::abs(s.diag(a)) > std::abs(s.diag(b)); });
  std::vector<int> sel(s.n, 0);
  for (std::size_t i = 0; i < std::min(k, s.n); ++i) {
    sel[idx[i]] = 1;
  }
  return sel;
}

/// Stewart's Krylov–Schur iteration for the @p nev eigenvalues of
/// largest modulus of the operator @p op (n×n, complex), subspace @p m.
template<class Op>
std::expected<KsResult, std::string> krylov_schur(std::size_t n,
                                                  std::size_t nev,
                                                  std::size_t m,
                                                  double tol,
                                                  int max_restarts,
                                                  const Op& op)
{
  KsResult out;
  if (n == 0 || nev == 0) {
    return out;
  }
  m = std::min(m, n);
  nev = std::min(nev, m > 1 ? m - 1 : std::size_t {1});
  const std::size_t ldh = m + 1;
  std::vector<Complex> v((m + 1) * n);
  std::vector<Complex> h(ldh * m);
  std::vector<Complex> w(n);
  std::vector<Complex> coef(m + 1);
  const auto col = [&](std::size_t j)
  { return std::span<Complex> {v.data() + (j * n), n}; };
  // deterministic start / restart vectors: the additive recurrence
  // frac(k φ) (golden ratio), spread over [-1, 1); reproducible runs
  double seq = 0.0;
  const auto random_into = [&](std::span<Complex> x)
  {
    for (auto& c : x) {
      seq += std::numbers::phi - 1.0;
      seq -= std::floor(seq);
      c = Complex {(2.0 * seq) - 1.0, 0.0};
    }
  };
  // orthogonalise x against columns [0, j] (classical Gram–Schmidt twice)
  const auto orthogonalize = [&](std::span<Complex> x, std::size_t j)
  {
    std::ranges::fill(coef, Complex {});
    for (int pass = 0; pass < 2; ++pass) {
      for (std::size_t i = 0; i <= j; ++i) {
        const auto vi = col(i);
        Complex s {};
        for (std::size_t k = 0; k < n; ++k) {
          s += std::conj(vi[k]) * x[k];
        }
        coef[i] += s;
        for (std::size_t k = 0; k < n; ++k) {
          x[k] -= s * vi[k];
        }
      }
    }
  };
  // start: the operator applied to a random vector (its range excludes
  // the null space of M, the algebraic directions)
  random_into(w);
  if (auto r = op(std::span<const Complex> {w}, col(0)); !r) {
    return std::unexpected(r.error());
  }
  {
    const double nv = norm2(col(0));
    if (nv == 0.0) {
      return std::unexpected(std::string {"Arnoldi: zero start vector"});
    }
    for (auto& c : col(0)) {
      c /= nv;
    }
  }
  std::size_t k = 0;
  for (int restart = 0;; ++restart) {
    for (std::size_t j = k; j < m; ++j) {
      if (auto r = op(std::span<const Complex> {col(j)}, w); !r) {
        return std::unexpected(r.error());
      }
      const double wn0 = norm2(w);
      orthogonalize(w, j);
      for (std::size_t i = 0; i <= j; ++i) {
        h[(j * ldh) + i] += coef[i];
      }
      double beta = norm2(w);
      if (beta <= 1e-12 * std::max(wn0, 1e-300)) {
        // invariant subspace: continue with a fresh orthogonal direction
        random_into(w);
        orthogonalize(w, j);
        beta = norm2(w);
        for (auto& c : w) {
          c /= beta;
        }
        std::ranges::copy(w, col(j + 1).begin());
        h[(j * ldh) + j + 1] = Complex {};
        continue;
      }
      for (auto& c : w) {
        c /= beta;
      }
      std::ranges::copy(w, col(j + 1).begin());
      h[(j * ldh) + j + 1] = Complex {beta, 0.0};
    }
    // Rayleigh quotient S = H(0:m, 0:m)
    std::vector<Complex> s(m * m);
    for (std::size_t j = 0; j < m; ++j) {
      for (std::size_t i = 0; i < m; ++i) {
        s[(j * m) + i] = h[(j * ldh) + i];
      }
    }
    auto schur = lapack::ComplexSchur::of(m, s);
    if (!schur) {
      return std::unexpected(schur.error());
    }
    const Complex hm = h[((m - 1) * ldh) + m];
    // the wanted cluster first: its convergence test
    if (auto r = schur->reorder(select_largest(*schur, nev)); !r) {
      return std::unexpected(r.error());
    }
    std::vector<Complex> b(m);
    for (std::size_t j = 0; j < m; ++j) {
      b[j] = hm * schur->q[(j * m) + (m - 1)];
    }
    auto y = schur->leading_eigenvectors(nev);
    if (!y) {
      return std::unexpected(y.error());
    }
    std::vector<double> res(nev);
    std::size_t nconv = 0;
    for (std::size_t i = 0; i < nev; ++i) {
      Complex e {};
      for (std::size_t j = 0; j < nev; ++j) {
        e += b[j] * (*y)[(i * nev) + j];
      }
      const double th = std::abs(schur->diag(i));
      res[i] = th > 0.0 ? std::abs(e) / th : std::abs(e);
      if (res[i] < tol) {
        ++nconv;
      }
    }
    if (nconv >= nev || restart >= max_restarts) {
      out.restarts = restart;
      out.theta.resize(nev);
      out.res = std::move(res);
      out.x.assign(n * nev, Complex {});
      // x_i = V Q(:, 0:nev) y_i
      std::vector<Complex> qy(m);
      for (std::size_t i = 0; i < nev; ++i) {
        out.theta[i] = schur->diag(i);
        for (std::size_t r = 0; r < m; ++r) {
          Complex acc {};
          for (std::size_t j = 0; j < nev; ++j) {
            acc += schur->q[(j * m) + r] * (*y)[(i * nev) + j];
          }
          qy[r] = acc;
        }
        for (std::size_t r = 0; r < m; ++r) {
          const auto vr = col(r);
          for (std::size_t kk = 0; kk < n; ++kk) {
            out.x[(i * n) + kk] += vr[kk] * qy[r];
          }
        }
      }
      return out;
    }
    // restart: keep the p largest Ritz values (Stewart 2001)
    const std::size_t p = std::min(m - 1, nev + ((m - nev) / 2));
    if (auto r = schur->reorder(select_largest(*schur, p)); !r) {
      return std::unexpected(r.error());
    }
    for (std::size_t j = 0; j < m; ++j) {
      b[j] = hm * schur->q[(j * m) + (m - 1)];
    }
    std::vector<Complex> vnew(p * n, Complex {});
    for (std::size_t j = 0; j < p; ++j) {
      for (std::size_t r = 0; r < m; ++r) {
        const Complex qrj = schur->q[(j * m) + r];
        const auto vr = col(r);
        for (std::size_t kk = 0; kk < n; ++kk) {
          vnew[(j * n) + kk] += vr[kk] * qrj;
        }
      }
    }
    std::ranges::copy(col(m), col(p).begin());
    std::ranges::copy(vnew, v.begin());
    std::ranges::fill(h, Complex {});
    for (std::size_t j = 0; j < p; ++j) {
      for (std::size_t i = 0; i <= j; ++i) {
        h[(j * ldh) + i] = schur->t[(j * m) + i];
      }
      h[(j * ldh) + p] = b[j];
    }
    k = p;
  }
}

}  // namespace

// ---- the analysis
// --------------------------------------------------------------

namespace
{

void finish_dense(SmallSignalResult& out,
                  const StateMatrix& sm,
                  lapack::RealEig& eig,
                  double alg_error)
{
  const std::size_t nx = sm.states.size();
  for (std::size_t j = 0; j < nx; ++j) {
    const Complex l = eig.lambda[j];
    if (l.imag() < 0.0) {
      continue;  // the conjugate of a reported mode
    }
    Mode m;
    set_lambda(m, l);
    m.right.assign(
        eig.right.begin() + static_cast<std::ptrdiff_t>(j * nx),
        eig.right.begin() + static_cast<std::ptrdiff_t>((j + 1) * nx));
    normalize_phase(m.right);
    participation(m,
                  std::span<const Complex> {eig.left.data() + (j * nx), nx},
                  out.states);
    const double roundoff =
        std::numeric_limits<double>::epsilon() * eig.norm / eig.rconde[j];
    if (is_zero_eigenvalue(l,
                           roundoff + point_error(m, out.states, alg_error),
                           gap_of(eig.lambda, j)))
    {
      mark_reference(m);
    }
    out.modes.push_back(std::move(m));
  }
}

/// ||A v − λ v|| / (||A||_F ||v||) for the dense path.
double dense_residual(const StateMatrix& sm, const Mode& m, double anorm)
{
  const std::size_t nx = sm.states.size();
  double s = 0.0;
  for (std::size_t i = 0; i < nx; ++i) {
    Complex acc = -m.lambda * m.right[i];
    for (std::size_t j = 0; j < nx; ++j) {
      acc += sm.a[(j * nx) + i] * m.right[j];
    }
    s += std::norm(acc);
  }
  const double nv = norm2(m.right);
  return anorm > 0.0 && nv > 0.0 ? std::sqrt(s) / (anorm * nv) : std::sqrt(s);
}

}  // namespace

std::expected<SmallSignalResult, std::string> small_signal(
    const DaeProblem& problem,
    double t,
    std::span<const double> z,
    const SmallSignalOptions& opts)
{
  if (!lapack::lapack_available()) {
    return std::unexpected(
        std::string {"small-signal: this build has no LAPACK (liblapack-dev; "
                     "GTOPT_STABILITY_LAPACK)"});
  }
  SmallSignalResult out;
  out.t = t;
  out.unknowns = problem.size();
  out.states = state_infos(problem);
  const std::size_t nx = out.states.size();
  if (nx == 0) {
    return std::unexpected(
        std::string {"small-signal: the case has no states"});
  }
  const auto backend = resolve_lu_backend(opts.linear_solver);
  if (!backend) {
    return std::unexpected(backend.error());
  }
  out.linear_backend = std::string {lu_backend_display_name(*backend)};
  const double alg_error = algebraic_error(problem, t, z);
  out.method = opts.method;
  if (out.method == EigenMethod::automatic) {
    out.method = std::cmp_less_equal(nx, std::max(0, opts.dense_max_states))
        ? EigenMethod::dense
        : EigenMethod::arnoldi;
  }

  if (out.method == EigenMethod::dense) {
    const auto t0 = clock_type::now();
    auto sm = state_matrix(problem, t, z, opts.linear_solver);
    if (!sm) {
      return std::unexpected(sm.error());
    }
    out.factorizations = sm->factorizations;
    out.solves = sm->solves;
    out.linearize_s = seconds_since(t0);
    const auto t1 = clock_type::now();
    // VarScaling::nominal: the eigen-solve of Ã = S⁻¹ A S (states in
    // z̃ = z/s; s powers of two, so Ã is exact), the eigenvalues those of
    // A, the vectors mapped back: v = S ṽ, w = S⁻¹ w̃ (participations
    // invariant); A itself stays the physical one (out.a, residuals)
    const bool scaled = opts.var_scaling == VarScaling::nominal;
    std::vector<double> s(nx, 1.0);
    std::vector<double> a = sm->a;
    if (scaled) {
      for (std::size_t k = 0; k < nx; ++k) {
        s[k] = problem.var_scale(out.states[k].var);
      }
      for (std::size_t j = 0; j < nx; ++j) {
        for (std::size_t i = 0; i < nx; ++i) {
          a[(j * nx) + i] *= s[j] / s[i];
        }
      }
    }
    auto eig = lapack::eig_real(nx, std::move(a), /*condition=*/true);
    if (!eig) {
      return std::unexpected(eig.error());
    }
    if (scaled) {
      for (std::size_t j = 0; j < nx; ++j) {
        for (std::size_t k = 0; k < nx; ++k) {
          eig->right[(j * nx) + k] *= s[k];
          eig->left[(j * nx) + k] /= s[k];
        }
      }
    }
    finish_dense(out, *sm, *eig, alg_error);
    out.eigen_s = seconds_since(t1);
    double fro = 0.0;
    for (const double x : sm->a) {
      fro += x * x;
    }
    fro = std::sqrt(fro);
    sort_modes(out.modes);
    for (const auto i : select_modes(out, opts)) {
      out.modes[i].residual = dense_residual(*sm, out.modes[i], fro);
    }
    out.a = std::move(sm->a);
    return out;
  }

  // ---- shift-invert Krylov–Schur on the pencil (J + λ M) z = 0 -------------
  const auto t0 = clock_type::now();
  const auto& pat = problem.pattern();
  const auto n = static_cast<std::size_t>(pat.n);
  const auto nnz = static_cast<std::size_t>(pat.nnz());
  std::vector<double> jvals(nnz);
  problem.jacobian_phi(t, z, jvals);
  const auto lu_of = problem.lu_of_var();
  std::vector<double> mass_lu(n, 0.0);
  for (int i = 0; i < problem.size(); ++i) {
    const VarIdx v {i};
    const auto p = static_cast<std::size_t>(lu_of[v.pos()]);
    if (problem.is_differential(v)) {
      if (problem.frozen(v)) {
        // a frozen state is a constant: z_i = 0 in the pencil
        jvals[static_cast<std::size_t>(problem.diag_slot()[v.pos()])] += 1.0;
      } else {
        mass_lu[p] = problem.mass(i);
      }
    }
  }
  sparse_lu::SymbolicCache cache {4};
  PencilSolver right;
  if (auto r =
          right.setup(pat, /*transpose=*/false, opts.linear_solver, &cache);
      !r)
  {
    return std::unexpected(r.error());
  }
  PencilSolver left;
  if (auto r = left.setup(pat, /*transpose=*/true, opts.linear_solver, &cache);
      !r)
  {
    return std::unexpected(r.error());
  }
  out.linearize_s = seconds_since(t0);
  const auto t1 = clock_type::now();
  const std::size_t nev =
      static_cast<std::size_t>(std::max(1, opts.modes_per_shift));
  const std::size_t mdim = opts.krylov_dim > 0
      ? static_cast<std::size_t>(opts.krylov_dim)
      : std::max<std::size_t>((2 * nev) + 10, 30);
  double jnorm = 0.0;  // ||J||_1-ish scale of the residuals
  for (const double x : jvals) {
    jnorm = std::max(jnorm, std::abs(x));
  }
  double mnorm = 0.0;
  for (const double x : mass_lu) {
    mnorm = std::max(mnorm, x);
  }
  std::vector<Complex> tmp(n);
  std::vector<Complex> rz(n);
  struct Found
  {
    Complex lambda;
    std::vector<Complex> z;  ///< LU order
    double residual;
    int shift;
  };
  std::vector<Found> found;
  double worst_solve = 0.0;
  std::size_t infinite = 0;
  for (std::size_t si = 0; si < opts.shift_hz.size(); ++si) {
    const Complex sigma {opts.shift_real,
                         2.0 * std::numbers::pi * opts.shift_hz[si]};
    if (auto r = right.factor(jvals, mass_lu, sigma); !r) {
      return std::unexpected(r.error());
    }
    const auto op =
        [&](std::span<const Complex> x,
            std::span<Complex> y) -> std::expected<void, std::string>
    {
      for (std::size_t p = 0; p < n; ++p) {
        y[p] = mass_lu[p] * x[p];
      }
      auto r = right.solve(y);
      if (!r) {
        return std::unexpected(r.error());
      }
      worst_solve = std::max(worst_solve, *r);
      return {};
    };
    auto ks = krylov_schur(n, nev, mdim, opts.tol, opts.max_restarts, op);
    if (!ks) {
      return std::unexpected(ks.error());
    }
    out.restarts += ks->restarts;
    // θ ≈ 0 are the infinite eigenvalues of the singular pencil (the
    // algebraic directions): they appear when nev exceeds the finite
    // modes the shift reaches, and are no modes
    double theta_max = 0.0;
    for (const Complex th : ks->theta) {
      theta_max = std::max(theta_max, std::abs(th));
    }
    for (std::size_t i = 0; i < ks->theta.size(); ++i) {
      const Complex th = ks->theta[i];
      if (std::abs(th) <= k_infinite_theta * theta_max) {
        ++infinite;
        continue;
      }
      const Complex lambda = sigma - (1.0 / th);
      std::vector<Complex> zv(
          ks->x.begin() + static_cast<std::ptrdiff_t>(i * n),
          ks->x.begin() + static_cast<std::ptrdiff_t>((i + 1) * n));
      // the pencil residual ||(J + λM) z|| / ((||J|| + |λ| ||M||) ||z||)
      std::ranges::fill(rz, Complex {});
      for (Index c = 0; c < pat.n; ++c) {
        for (Index q = pat.col_ptr[c]; q < pat.col_ptr[c + 1]; ++q) {
          rz[static_cast<std::size_t>(pat.row_idx[q])] +=
              jvals[static_cast<std::size_t>(q)]
              * zv[static_cast<std::size_t>(c)];
        }
      }
      for (std::size_t p = 0; p < n; ++p) {
        rz[p] += lambda * mass_lu[p] * zv[p];
      }
      const double scale =
          (jnorm + (std::abs(lambda) * mnorm)) * std::max(norm2(zv), 1e-300);
      found.push_back(Found {
          .lambda = lambda,
          .z = std::move(zv),
          .residual = norm2(rz) / scale,
          .shift = static_cast<int>(si),
      });
    }
  }
  if (worst_solve > 1e-8) {
    out.notes.push_back(
        std::format("shift-invert solves: worst relative residual {:.1e} after "
                    "refinement",
                    worst_solve));
  }
  if (infinite > 0) {
    out.notes.push_back(std::format(
        "{} Ritz values at infinity (algebraic directions) dropped", infinite));
  }
  if (right.flips() > 0) {
    out.notes.push_back(
        std::format("shift-invert LU: {} rows turned by 90° for "
                    "gtopt-lu's static pivots",
                    right.flips()));
  }
  // one entry per eigenvalue (shifts overlap): the smallest residual wins
  std::ranges::stable_sort(found,
                           [](const Found& a, const Found& b)
                           { return a.residual < b.residual; });
  std::vector<Found> unique;
  for (auto& f : found) {
    const bool dup =
        std::ranges::any_of(unique,
                            [&](const Found& u)
                            {
                              return std::abs(u.lambda - f.lambda)
                                  <= 1e-6 * std::max(1.0, std::abs(f.lambda));
                            });
    if (!dup && f.lambda.imag() >= -1e-9) {
      unique.push_back(std::move(f));
    }
  }
  // the eigenvalues found with their conjugates, for the gaps
  std::vector<Complex> all;
  all.reserve(2 * unique.size());
  for (const auto& f : unique) {
    all.push_back(f.lambda);
  }
  for (const auto& f : unique) {
    if (f.lambda.imag() > 0.0) {
      all.push_back(std::conj(f.lambda));
    }
  }
  // modes: right vector on the states, left by inverse iteration on the
  // transposed pencil
  std::vector<Complex> u(n);
  std::vector<Complex> wv(nx);
  for (std::size_t fi = 0; fi < unique.size(); ++fi) {
    const auto& f = unique[fi];
    Mode m;
    set_lambda(m, Complex {f.lambda.real(), std::max(0.0, f.lambda.imag())});
    m.residual = f.residual;
    m.shift = f.shift;
    m.right.resize(nx);
    for (std::size_t k = 0; k < nx; ++k) {
      m.right[k] =
          f.z[static_cast<std::size_t>(lu_of[out.states[k].var.pos()])];
    }
    normalize_phase(m.right);
    // (Jᵀ + μ M) u = M u_prev, μ = conj(λ) + δ
    const double scale = std::max(1.0, std::abs(f.lambda));
    bool ok = false;
    for (int step = 0; step < 3 && !ok; ++step) {
      const double rel = 1e-6 * std::pow(100.0, step);
      const Complex mu = std::conj(f.lambda)
          + Complex {rel * scale / std::numbers::sqrt2,
                     rel * scale / std::numbers::sqrt2};
      if (const auto r = left.factor(jvals, mass_lu, mu); !r) {
        continue;
      }
      // start: the right vector's conjugate (any vector with a component
      // along u works; this one has a large one for a normal mode)
      for (std::size_t p = 0; p < n; ++p) {
        u[p] = std::conj(f.z[p]);
      }
      ok = true;
      for (int it = 0; it < std::max(1, opts.left_iterations); ++it) {
        for (std::size_t p = 0; p < n; ++p) {
          tmp[p] = mass_lu[p] * u[p];
        }
        if (norm2(tmp) == 0.0) {
          // the start had no state component: take a fixed vector
          for (std::size_t p = 0; p < n; ++p) {
            tmp[p] = Complex {mass_lu[p], 0.0};
          }
        }
        const auto r = left.solve(tmp);
        if (!r) {
          ok = false;
          break;
        }
        const double nu = norm2(tmp);
        if (nu == 0.0) {
          ok = false;
          break;
        }
        for (std::size_t p = 0; p < n; ++p) {
          u[p] = tmp[p] / nu;
        }
      }
    }
    if (!ok) {
      out.notes.push_back(std::format(
          "left eigenvector of {:.4f}{:+.4f}j not computed: no participation",
          f.lambda.real(),
          f.lambda.imag()));
      m.left.assign(nx, Complex {});
      m.participation.assign(nx, Complex {});
      out.modes.push_back(std::move(m));
      continue;
    }
    for (std::size_t k = 0; k < nx; ++k) {
      const auto p = static_cast<std::size_t>(lu_of[out.states[k].var.pos()]);
      wv[k] = mass_lu[p] * u[p];
    }
    participation(m, wv, out.states);
    // the error of λ from that of the pencil: the roundoff of J's entries
    // and the residual r of the pair, (eps |u|ᵀ|J||z| + ||u|| ||r||) / |uᵀMz|
    double terms = 0.0;
    for (Index c = 0; c < pat.n; ++c) {
      for (Index q = pat.col_ptr[c]; q < pat.col_ptr[c + 1]; ++q) {
        terms += std::abs(u[static_cast<std::size_t>(pat.row_idx[q])])
            * std::abs(jvals[static_cast<std::size_t>(q)])
            * std::abs(f.z[static_cast<std::size_t>(c)]);
      }
    }
    Complex umz {};
    for (std::size_t p = 0; p < n; ++p) {
      umz += std::conj(u[p]) * mass_lu[p] * f.z[p];
    }
    const double residual = f.residual * (jnorm + (std::abs(f.lambda) * mnorm))
        * norm2(f.z) * norm2(u);
    const double pencil =
        ((std::numeric_limits<double>::epsilon() * terms) + residual)
        / std::abs(umz);
    if (is_zero_eigenvalue(f.lambda,
                           pencil + point_error(m, out.states, alg_error),
                           gap_of(all, fi)))
    {
      mark_reference(m);
    }
    out.modes.push_back(std::move(m));
  }
  out.factorizations = right.factorizations() + left.factorizations();
  out.solves = right.solves() + left.solves();
  out.eigen_s = seconds_since(t1);
  sort_modes(out.modes);
  return out;
}

std::expected<SmallSignalResult, std::string> small_signal_at(
    Simulation& sim,
    double t,
    const SimulationOptions& run_opts,
    const SmallSignalOptions& opts)
{
  if (t <= 0.0) {
    // the units out of service are tripped at t = 0 (as in a run):
    // their states frozen, out of the modes
    auto z0 = sim.in_service_initial_state(opts.linear_solver);
    if (!z0) {
      return std::unexpected(z0.error());
    }
    if (auto r = sim.problem().apply_var_scale_overrides(
            run_opts.dae.var_scale_overrides);
        !r)
    {
      return std::unexpected(r.error());
    }
    return small_signal(sim.problem(), 0.0, *z0, opts);
  }
  SimulationOptions o = run_opts;
  o.t_end = t;
  o.record_trajectory = false;
  std::vector<double> z;
  double t_last = 0.0;
  auto user_step = run_opts.on_step;
  o.on_step = [&](double tt, std::span<const double> zz)
  {
    t_last = tt;
    z.assign(zz.begin(), zz.end());
    if (user_step) {
      user_step(tt, zz);
    }
  };
  Trajectory traj;
  if (auto r = sim.run(o, traj); !r) {
    return std::unexpected(r.error());
  }
  if (z.empty()) {
    return std::unexpected(
        std::format("small-signal: no state reached at t = {}", t));
  }
  // the controllers of the units out of service (tripped at t = 0) are
  // decoupled: out of the modes, as at t = 0
  sim.switch_out_of_service_controllers(z);
  // a consistent point: the algebraic unknowns projected on phi_alg = 0
  DaeLinearSolver lu;
  if (auto r = lu.setup(sim.problem().pattern(), opts.linear_solver); !r) {
    return std::unexpected(r.error());
  }
  std::vector<double> zdot(z.size());
  if (auto r = reinit_algebraic(sim.problem(), t_last, z, zdot, lu); !r) {
    return std::unexpected(r.error());
  }
  return small_signal(sim.problem(), t_last, z, opts);
}

std::vector<std::size_t> select_modes(const SmallSignalResult& r,
                                      const SmallSignalOptions& opts)
{
  std::vector<std::size_t> out;
  for (std::size_t i = 0; i < r.modes.size(); ++i) {
    const auto& m = r.modes[i];
    if (m.freq_hz < opts.f_min_hz || m.freq_hz > opts.f_max_hz) {
      continue;
    }
    // a reference mode has no damping ratio to compare
    if (std::isfinite(opts.damping_max)
        && (m.reference || m.damping >= opts.damping_max))
    {
      continue;
    }
    if (opts.electromechanical_only && !m.electromechanical) {
      continue;
    }
    out.push_back(i);
  }
  return out;
}

std::vector<std::pair<std::size_t, double>> top_participants(const Mode& m,
                                                             std::size_t k)
{
  std::vector<std::pair<std::size_t, double>> all;
  double pmax = 0.0;
  for (std::size_t i = 0; i < m.participation.size(); ++i) {
    const double a = std::abs(m.participation[i]);
    pmax = std::max(pmax, a);
    all.emplace_back(i, a);
  }
  std::ranges::stable_sort(
      all, [](const auto& a, const auto& b) { return a.second > b.second; });
  all.resize(std::min(k, all.size()));
  if (pmax > 0.0) {
    for (auto& [i, a] : all) {
      a /= pmax;
    }
  }
  return all;
}

// ---- output
// --------------------------------------------------------------------

namespace
{

double rad_to_deg(double a)
{
  return a * 180.0 / std::numbers::pi;
}

}  // namespace

std::expected<void, std::string> write_small_signal(
    const SmallSignalResult& r,
    std::span<const std::size_t> selected,
    const std::filesystem::path& dir,
    bool parquet)
{
  if (auto d = fio::ensure_dir(dir); !d) {
    return std::unexpected(d.error().message());
  }
  const std::string ext = parquet ? ".parquet" : ".csv";
  const auto fmt = parquet ? TrajectoryFormat::parquet : TrajectoryFormat::csv;
  using K = CsvRows::Kind;
  CsvRows modes({
      {"mode", K::integer},
      {"real", K::real},
      {"imag", K::real},
      {"freq_hz", K::real},
      {"damping", K::real},
      {"electromechanical", K::integer},
      {"em_ratio", K::real},
      {"residual", K::real},
      {"shift", K::integer},
      {"top_state", K::text},
      {"top_device", K::text},
      {"reference", K::integer},
  });
  CsvRows part({
      {"mode", K::integer},
      {"state", K::text},
      {"device", K::text},
      {"role", K::text},
      {"p_norm", K::real},
      {"p_re", K::real},
      {"p_im", K::real},
  });
  CsvRows shapes({
      {"mode", K::integer},
      {"machine", K::text},
      {"speed_mag", K::real},
      {"speed_deg", K::real},
      {"angle_mag", K::real},
      {"angle_deg", K::real},
  });
  const auto role_name = [](StateRole s) -> std::string_view
  {
    switch (s) {
      case StateRole::rotor_angle:
        return "rotor_angle";
      case StateRole::rotor_speed:
        return "rotor_speed";
      case StateRole::other:
        return "other";
    }
    return "other";
  };
  for (const auto mi : selected) {
    const auto& m = r.modes[mi];
    const int id = static_cast<int>(mi) + 1;
    const auto top = top_participants(m, 1);
    const bool has_top = !top.empty() && top.front().second > 0.0;
    modes.integer(id)
        .real(m.lambda.real())
        .real(m.lambda.imag())
        .real(m.freq_hz)
        .real(m.damping)
        .integer(m.electromechanical ? 1 : 0)
        .real(std::isfinite(m.em_ratio) ? m.em_ratio : 1e300)
        .real(m.residual)
        .integer(m.shift)
        .text(has_top ? r.states[top.front().first].name : "")
        .text(has_top ? r.states[top.front().first].device : "")
        .integer(m.reference ? 1 : 0);
    double pmax = 0.0;
    for (const auto& p : m.participation) {
      pmax = std::max(pmax, std::abs(p));
    }
    for (std::size_t k = 0; k < m.participation.size(); ++k) {
      const auto& p = m.participation[k];
      part.integer(id)
          .text(r.states[k].name)
          .text(r.states[k].device)
          .text(role_name(r.states[k].role))
          .real(pmax > 0.0 ? std::abs(p) / pmax : 0.0)
          .real(p.real())
          .real(p.imag());
    }
    // mode shape: the machines' speed and angle components, scaled to the
    // largest of each kind
    double smax = 0.0;
    double amax = 0.0;
    for (std::size_t k = 0; k < r.states.size(); ++k) {
      if (r.states[k].role == StateRole::rotor_speed) {
        smax = std::max(smax, std::abs(m.right[k]));
      } else if (r.states[k].role == StateRole::rotor_angle) {
        amax = std::max(amax, std::abs(m.right[k]));
      }
    }
    for (std::size_t k = 0; k < r.states.size(); ++k) {
      if (r.states[k].role != StateRole::rotor_speed) {
        continue;
      }
      // the angle state of the same machine
      std::size_t ka = k;
      for (std::size_t q = 0; q < r.states.size(); ++q) {
        if (r.states[q].role == StateRole::rotor_angle
            && r.states[q].device == r.states[k].device)
        {
          ka = q;
          break;
        }
      }
      const Complex sv = m.right[k];
      const Complex av = ka != k ? m.right[ka] : Complex {};
      shapes.integer(id)
          .text(r.states[k].device)
          .real(smax > 0.0 ? std::abs(sv) / smax : 0.0)
          .real(rad_to_deg(std::arg(sv)))
          .real(amax > 0.0 ? std::abs(av) / amax : 0.0)
          .real(rad_to_deg(std::arg(av)));
    }
  }
  if (auto w = write_table(modes, dir / ("modes" + ext), fmt); !w) {
    return w;
  }
  if (auto w = write_table(part, dir / ("participation" + ext), fmt); !w) {
    return w;
  }
  if (auto w = write_table(shapes, dir / ("mode_shapes" + ext), fmt); !w) {
    return w;
  }
  // the state matrix (dense method only): its non-zero entries, the
  // states in the order of `participation` (comparisons against other
  // tools' A, e.g. cases/ieee39_tr18/compare.py)
  const std::size_t nx = r.states.size();
  if (r.a.empty() || r.a.size() != nx * nx) {
    return {};
  }
  CsvRows amat({
      {"row", K::integer},
      {"col", K::integer},
      {"row_state", K::text},
      {"col_state", K::text},
      {"value", K::real},
  });
  for (std::size_t j = 0; j < nx; ++j) {
    for (std::size_t i = 0; i < nx; ++i) {
      const double v = r.a[(j * nx) + i];
      if (v == 0.0) {
        continue;
      }
      amat.integer(i)
          .integer(j)
          .text(r.states[i].name)
          .text(r.states[j].name)
          .real(v);
    }
  }
  return write_table(amat, dir / ("state_matrix" + ext), fmt);
}

void log_small_signal(const SmallSignalResult& r,
                      std::span<const std::size_t> selected,
                      int top_n)
{
  spdlog::info(
      "small-signal ({}) at t = {:.6g} s: {} states of {} unknowns, {} modes "
      "computed, {} selected; linearise {:.3f} s, eigen {:.3f} s, LU {} "
      "({}), solves {}",
      eigen_method_name(r.method),
      r.t,
      r.states.size(),
      r.unknowns,
      r.modes.size(),
      selected.size(),
      r.linearize_s,
      r.eigen_s,
      r.factorizations,
      r.linear_backend,
      r.solves);
  for (const auto& n : r.notes) {
    spdlog::warn("small-signal: {}", n);
  }
  spdlog::info("{:>5} {:>12} {:>12} {:>9} {:>9} {:>3}  {}",
               "mode",
               "real [1/s]",
               "imag [rad/s]",
               "f [Hz]",
               "zeta",
               "EM",
               "top participants (|p| normalised)");
  for (const auto mi : selected) {
    const auto& m = r.modes[mi];
    std::string parts;
    for (const auto& [k, p] :
         top_participants(m, static_cast<std::size_t>(std::max(0, top_n))))
    {
      if (!parts.empty()) {
        parts += ", ";
      }
      parts += std::format("{} {:.2f}", r.states[k].name, p);
    }
    std::string_view kind = m.electromechanical ? "yes" : "";
    if (m.reference) {
      kind = "ref";
    }
    spdlog::info("{:>5} {:>12.5f} {:>12.5f} {:>9.4f} {:>9.4f} {:>3}  {}",
                 mi + 1,
                 m.lambda.real(),
                 m.lambda.imag(),
                 m.freq_hz,
                 m.damping,
                 kind,
                 parts);
  }
}

}  // namespace gtopt::stab
