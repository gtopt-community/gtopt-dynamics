// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      dae_solver.hpp
 * @brief     Time-domain DAE integrators behind one backend interface
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * `DaeSolverBackend` is the integrator interface (the analogue of gtopt's
 * LP `SolverBackend`): built-in backends are
 *
 *  - "bdf":   variable-order (1–5), variable-step BDF in variable-
 *             coefficient form, local error control, dishonest Newton
 *             (Jacobian and LU reused across iterations and steps);
 *  - "trap":  fixed-step implicit trapezoidal (PowerFactory / ANDES /
 *             PSS/E-implicit baseline), backward-Euler steps after events;
 *  - "cheb":  window-wise Chebyshev–Gauss–Lobatto collocation, Newton on
 *             the whole window, adaptive window length and degree from
 *             the decay of the Chebyshev coefficients, dense output.
 *
 * Every backend solves its Newton systems with gtopt's sparse LU
 * (`DaeLinearSolver`): one `Symbolic` per pattern, `refactor` per update.
 * A future plugin (SUNDIALS IDA) implements the same interface.
 */

#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <expected>
#include <functional>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include <gtopt/sparse_lu.hpp>
#include <gtopt_stability/dae_problem.hpp>

namespace gtopt::stab
{

/// Highest Chebyshev window degree (the order histogram has one slot per
/// BDF order / Chebyshev degree up to it).
inline constexpr int k_cheb_degree_cap = 16;
/// Newton iterations of one fixed trapezoid step / one Chebyshev window
/// before the step is rejected.
inline constexpr int k_fixed_newton_max_iter = 12;

/// Consistent re-initialisation (`reinit_algebraic`) tolerances; the
/// defaults are the values that were hard-wired before.
struct ReinitOptions
{
  /// Converged when max |phi_alg| < tol (p.u. of the rows' own units:
  /// current balance, control laws).
  double tol {1e-11};
  /// ... or when the Newton update max |dz_i| / (1 + |z_i|) < step_tol
  /// (the residual stalls at round-off above `tol`).
  double step_tol {1e-14};
  int max_iter {40};  ///< Newton iterations per round
  /// Rounds of (Newton, device mode update) before declaring chatter.
  int max_rounds {8};
};

struct DaeOptions
{
  // error control (bdf, cheb) and Newton norms (all)
  double rtol {1e-4};
  double atol {1e-6};
  /// Root re-arm band after a restart (IDA's rule), relative to
  /// `DaeProblem::root_scale`: a root function within the band at the
  /// restart (or at the located root) is masked until it leaves the band;
  /// leaving it on the far side of its pre-restart sign is a crossing
  /// (located where g reaches the band edge), leaving it on the same
  /// side releases the mask.  So the restart projection and the first
  /// steps after it never report the crossing just handled again.  0:
  /// no band (every sign change counts, the behaviour before).
  double root_rearm_tol {1e-7};
  // bdf
  double h_init {1e-4};
  double h_min {1e-12};
  double h_max {0.1};
  int max_order {5};
  int newton_max_iter {4};
  /// Newton convergence constant in the error-weighted norm (IDA 0.33).
  double newton_tol {0.33};
  /// Include algebraic unknowns in the local error test.
  bool error_on_algebraic {false};
  // trap
  double h_fixed {0.005};
  int post_event_be_steps {2};
  /// Fixed-step Newton tolerance (error-weighted norm of the update).
  double trap_newton_tol {1e-3};
  // cheb
  int cheb_degree {8};  ///< initial N (N+1 CGL nodes)
  int cheb_min_degree {4};
  int cheb_max_degree {16};
  bool cheb_adapt_degree {true};
  /// Fixed window H = cheb_window and fixed degree, no error test
  /// (convergence studies).
  bool cheb_fixed {false};
  /// Window Newton tolerance (error-weighted norm of the update; the
  /// window error test accepts at 1).
  double cheb_newton_tol {0.05};
  double cheb_window {0.02};  ///< initial window [s]
  double cheb_window_max {0.5};
  /// Window Newton: frozen Jacobian at the window start (simplified,
  /// I⊗J0 + D⊗M) or per-node Jacobians (exact).
  bool cheb_simplified_newton {true};
  /// Optional damping start after events: backward-Euler steps of this
  /// length (CGL collocation is A- but not L-stable).  Off by default:
  /// every restart is already consistent (`reinit_algebraic`), and the
  /// first-order steps would cap the accuracy (Kundur: 8.8e-4 rad with
  /// two 1 ms steps vs 4e-8 rad without).
  int cheb_post_event_be_steps {0};
  double cheb_be_step {1e-3};
  /// Window linear algebra: "schur" (decoupled by the real Schur form of
  /// D, ceil(N/2) systems of the BDF size) | "coupled" (one LU of the
  /// whole N·n window, the previous path).
  std::string cheb_linear {"schur"};
  /// Coupled window LU in the old node-major order (unknown-major with
  /// the nodes reversed otherwise; only the coupled path uses it).
  bool cheb_coupled_node_major {false};
  /// Keep H when the proposed growth factor is in [1, cheb_h_freeze]
  /// (RADAU5's quot2): the window factorisations stay valid across
  /// windows.  1 = off, the default (H follows the error estimate: on
  /// OMIB a freeze at 1.2 kept the window from growing, 5x more windows).
  double cheb_h_freeze {1.0};
  /// Reuse the window factorisation of H_fact for a window H while
  /// |H_fact/H − 1| <= this (the simplified Newton absorbs the stale
  /// 2/H, as BDF's alpha-ratio window [0.6, 1.67]); 0 = refactor on any
  /// change of H.
  double cheb_refactor_tol {0.0};
  /// Linear algebra: "builtin" (gtopt's LU, the default; "auto" is the
  /// same) | "klu" | "eigen" | "superlu".  A pivoting backend runs only
  /// when named here (CLI `--lu`): there is no automatic fallback.
  std::string linear_solver {"builtin"};
  /// Consistent re-initialisation after events and roots.
  ReinitOptions reinit {};
  /// Symbolic LU analyses shared across runs (`Simulation` owns one: a
  /// re-run or a rebound operating point does not analyse the pattern
  /// again; the analysis is deterministic).  nullptr: none.
  sparse_lu::SymbolicCache* symbolic_cache {nullptr};
};

struct SolverStats
{
  long steps {0};  ///< accepted steps (cheb: windows)
  long rejected_error {0};
  long rejected_newton {0};
  long newton_iters {0};
  long jac_evals {0};  ///< dphi/dz assemblies
  long factorizations {0};  ///< LU factor + refactor
  long solves {0};
  long roots {0};
  long be_steps {0};  ///< damping / start steps
  std::array<long, k_cheb_degree_cap + 1>
      order_count {};  ///< steps per order (cheb: degree)
  double h_min_used {0.0};
  double h_max_used {0.0};
  std::size_t lu_nnz {0};  ///< largest nnz(L+U)
  std::size_t system_size {0};  ///< largest Newton system
};

/// The sparse LU of one pattern on one backend: gtopt's builtin LU by
/// default (static pivot order: the problem's order makes it safe for
/// the step and reinit Jacobians), KLU / Eigen / SuperLU only when named.
/// A builtin failure is an error that names `--lu`; it never switches
/// backend silently.
class DaeLinearSolver
{
public:
  /// `cache` (optional, outliving this object) shares one analysis
  /// among the solvers of equal patterns (the Chebyshev Schur blocks).
  [[nodiscard]] std::expected<void, std::string> setup(
      const sparse_lu::Pattern& pattern,
      std::string_view backend,
      sparse_lu::SymbolicCache* cache = nullptr);
  /// Factor (refactor when possible) the values in CSC order.
  [[nodiscard]] std::expected<void, std::string> factor(
      std::span<const double> values);
  [[nodiscard]] std::expected<void, std::string> solve(std::span<double> rhs);
  [[nodiscard]] sparse_lu::Backend backend() const noexcept
  {
    return m_backend_;
  }
  [[nodiscard]] std::size_t fill_nnz() const noexcept;
  [[nodiscard]] bool ready() const noexcept { return m_numeric_.has_value(); }
  /// Factorizations that an explicitly requested pivoting backend
  /// refused and the builtin LU took (KLU: its block-triangular form is
  /// fixed at `analyze`, so a matrix whose structural transversal is
  /// numerically zero, e.g. the consistent-reinit matrix, reads as
  /// singular).  Always 0 on the builtin backend.
  [[nodiscard]] int rescues() const noexcept { return m_rescues_; }
  /// `analyze` calls (one per `setup`).
  [[nodiscard]] int analyzes() const noexcept { return m_analyzes_; }
  /// factor / refactor / solve counts of the main backend.
  [[nodiscard]] sparse_lu::NumericStats lu_stats() const noexcept
  {
    return m_numeric_ ? m_numeric_->stats() : sparse_lu::NumericStats {};
  }

private:
  [[nodiscard]] std::expected<void, std::string> analyze(sparse_lu::Backend b);

  sparse_lu::Pattern m_pattern_ {};
  sparse_lu::Backend m_backend_ {sparse_lu::Backend::builtin};
  sparse_lu::SymbolicPtr m_symbolic_ {};
  std::optional<sparse_lu::Numeric> m_numeric_ {};
  /// One-shot rescue: a second backend that factors only the matrices
  /// the main one refuses; the next `factor` goes back to the main one.
  sparse_lu::SymbolicPtr m_rescue_symbolic_ {};
  std::optional<sparse_lu::Numeric> m_rescue_numeric_ {};
  bool m_rescue_active_ {false};
  int m_rescues_ {0};
  int m_analyzes_ {0};
  sparse_lu::SymbolicCache* m_cache_ {nullptr};

  [[nodiscard]] bool rescue(std::span<const double> values);
};

/// The backend named by `DaeOptions::linear_solver` ("" and "auto" are
/// builtin); an error for an unknown or unavailable one.
[[nodiscard]] std::expected<sparse_lu::Backend, std::string> resolve_lu_backend(
    std::string_view name);

/// Error-weighted RMS norm over `mask` (all when empty).
[[nodiscard]] double wrms_norm(std::span<const double> v,
                               std::span<const double> w,
                               std::span<const std::uint8_t> mask = {});

/// Consistent algebraic unknowns at (t, z) with the differential ones
/// frozen (Newton on the algebraic rows); `zdot` gets the consistent
/// derivatives.  The device modes are re-evaluated and the solve
/// repeated when any changes.
[[nodiscard]] std::expected<int, std::string> reinit_algebraic(
    DaeProblem& problem,
    double t,
    std::span<double> z,
    std::span<double> zdot,
    DaeLinearSolver& lu,
    SolverStats* stats = nullptr,
    const ReinitOptions& opts = {});

/// Consistent dense output: the interpolant of a step is accurate for the
/// differential unknowns (error-controlled) but leaves an algebraic
/// residual (the network current balance) between the step points.
/// `project` restores phi_alg(t, z) = 0 at an output sample with the
/// differential unknowns frozen: a simplified Newton on the algebraic
/// rows, with the reinit matrix factored once and refactored only when
/// the iteration slows down.  No mode switching (that is `restart`'s).
class AlgebraicProjector
{
public:
  [[nodiscard]] std::expected<void, std::string> setup(
      DaeProblem& problem,
      std::string_view backend,
      double tol = 1e-10,
      sparse_lu::SymbolicCache* cache = nullptr);
  /// Newton iterations taken (0 when z was already consistent).
  [[nodiscard]] std::expected<int, std::string> project(double t,
                                                        std::span<double> z);
  [[nodiscard]] const SolverStats& stats() const noexcept { return m_stats_; }
  /// Refactor at the next projection (after a topology switch changed
  /// the rows, `switching.hpp`).
  void invalidate() noexcept { m_factored_ = false; }

private:
  DaeProblem* m_problem_ {nullptr};
  DaeLinearSolver m_lu_ {};
  bool m_factored_ {false};
  double m_tol_ {1e-10};
  SolverStats m_stats_ {};
  std::vector<double> m_phi_ {}, m_rhs_ {}, m_dz_ {}, m_values_ {};
};

/// Max |phi_i(t, z)| over the algebraic rows (the residual a consistent
/// point drives to 0).
[[nodiscard]] double algebraic_residual(const DaeProblem& problem,
                                        double t,
                                        std::span<const double> z);

/// Interpolant of the last step: writes z(t) for t in the step.
using Interpolant = std::function<void(double, std::span<double>)>;

struct RootHit
{
  double t {0.0};
  RootIdx index {};
  /// Other roots that changed sign by `t` too (a crossing at the same
  /// instant, e.g. two relays on one meter with the same threshold), in
  /// ascending index order.
  std::vector<RootIdx> also {};
};

/// Time tolerance of the root location at time t [s]: 1e-10 relative,
/// 1e-10 s absolute below 1 s.
[[nodiscard]] inline double root_time_tol(double t) noexcept
{
  return 1e-10 * std::max(1.0, std::abs(t));
}

/// Scratch of `locate_root` (one per solver: no allocation per step).
struct RootScratch
{
  std::vector<double> z {};
  std::vector<double> g {};  ///< raw g at the located time after a hit
  /// Per-root offsets added to g inside `locate_root` (the re-arm bands
  /// of `RootRearm`; empty: none).  Non-owning.
  std::span<const double> offset {};
};

/// IDA-style re-arming of the root functions after a restart.
///
/// At a restart, a root function g_i with |g_i| < tol_i there is masked
/// with a reference sign s_i (its far-side sign at the root just located
/// when the device declares it continuous, `DaeDevice::root_continuous`;
/// else its sign at the restart): the solver sees g_i + s_i·tol_i, which
/// keeps s_i's sign while g_i stays inside the band.  A root whose device
/// switched mode since the previous restart (`root_generation` changed:
/// the function may have been redefined) is never masked.  A real reverse
/// crossing (g_i leaving the band on the other side) still changes the sign and
/// is located where g_i = −s_i·tol_i; leaving on the s_i side releases
/// the mask.  tol_i = rel_tol · DaeProblem::root_scale(i).
class RootRearm
{
public:
  /// A root was located at `t` (`g_hit`: raw g there, far side).
  void note_hit(double t, std::span<const double> g_hit);
  /// Masks for a restart at `t`: `g` = raw g there, written back with the
  /// offsets applied.  The far-side signs of a root located at the same
  /// `t` (`note_hit`) are the references; otherwise g's own signs.
  void arm(const DaeProblem& problem,
           double rel_tol,
           double t,
           std::span<double> g);
  /// Adds the offsets to raw g values.
  void apply(std::span<double> g) const;
  /// After an accepted step without a hit (`g` with the offsets): masks
  /// whose raw g left the band on their own side are released.
  void release(std::span<double> g);
  [[nodiscard]] std::span<const double> offsets() const noexcept
  {
    return m_offset_;
  }
  [[nodiscard]] long masked() const noexcept { return m_masked_; }

private:
  std::vector<double> m_offset_ {};
  std::vector<double> m_tol_ {};
  std::vector<double> m_g_hit_ {};
  /// `DaeProblem::root_generation` at the previous restart
  std::vector<std::uint32_t> m_generation_ {};
  double m_t_hit_ {0.0};
  bool m_have_hit_ {false};
  long m_masked_ {0};  ///< masks set since construction (stats)
};

/// Earliest sign change of the root functions over [t0, t1] (g0 at t0,
/// g1 at t1), located by the Illinois method on the interpolant.  The
/// returned time is on the far side of the crossing (within `ttol`).
///
/// Ordering rules (test_dae_core.cpp):
///  - a root crosses in the step when g0 is nonzero and g1 has the other
///    sign or is exactly 0; a root with g0 == 0 crossed at the previous
///    step end and is not reported again;
///  - the hit is the earliest crossing; ties (equal located times) go to
///    the lowest index, and every other root that has changed sign by
///    the hit time is listed in `also` (ascending), so the driver can
///    switch all of them at that instant;
///  - a root that crosses later in the step is neither the hit nor in
///    `also`: the next step reports it.
[[nodiscard]] std::optional<RootHit> locate_root(const DaeProblem& problem,
                                                 const Interpolant& interp,
                                                 double t0,
                                                 std::span<const double> g0,
                                                 double t1,
                                                 std::span<const double> g1,
                                                 double ttol,
                                                 RootScratch& scratch);
/// As above with a scratch of its own (tests, one-off calls).
[[nodiscard]] std::optional<RootHit> locate_root(const DaeProblem& problem,
                                                 const Interpolant& interp,
                                                 double t0,
                                                 std::span<const double> g0,
                                                 double t1,
                                                 std::span<const double> g1,
                                                 double ttol);

struct AdvanceResult
{
  double t {0.0};
  bool root {false};
  MaybeIdx<RootTag> root_index {};  ///< set when `root`
  std::vector<RootIdx> also_roots {};  ///< `RootHit::also`
};

class DaeSolverBackend;
/// Called after every accepted step / window with its span; the solver's
/// `interpolate` is valid on [t_old, t_new].
using StepObserver =
    std::function<void(double t_old, double t_new, const DaeSolverBackend&)>;

class DaeSolverBackend
{
public:
  DaeSolverBackend() = default;
  DaeSolverBackend(const DaeSolverBackend&) = delete;
  DaeSolverBackend& operator=(const DaeSolverBackend&) = delete;
  DaeSolverBackend(DaeSolverBackend&&) = delete;
  DaeSolverBackend& operator=(DaeSolverBackend&&) = delete;
  virtual ~DaeSolverBackend() = default;

  [[nodiscard]] virtual std::string_view name() const noexcept = 0;
  [[nodiscard]] virtual std::expected<void, std::string> setup(
      DaeProblem& problem, const DaeOptions& opts) = 0;
  /// Restart from the consistent point (t, z, z').
  virtual void reinit(double t,
                      std::span<const double> z,
                      std::span<const double> zdot) = 0;
  /// Integrate to exactly `t_stop`, or stop at the first root crossing.
  [[nodiscard]] virtual std::expected<AdvanceResult, std::string> advance(
      double t_stop, const StepObserver& observer) = 0;
  [[nodiscard]] virtual double time() const noexcept = 0;
  [[nodiscard]] virtual std::span<const double> state() const noexcept = 0;
  /// Mutable state (the driver applies mode switches, then `reinit`s).
  [[nodiscard]] virtual std::span<double> state_mut() noexcept = 0;
  /// z(t) on the last step / window.
  virtual void interpolate(double t, std::span<double> z) const = 0;
  /// The accepted time points of the last step / window up to its end
  /// `t_new` (a root may have truncated it), ascending, ending at t_new:
  /// {t_new} for one-step methods, the window's collocation nodes for
  /// Chebyshev.
  virtual void step_nodes(double t_new, std::vector<double>& out) const
  {
    out.assign(1, t_new);
  }
  [[nodiscard]] virtual const SolverStats& stats() const noexcept = 0;

  /// A flag the caller sets (e.g. from the step observer) to make
  /// `advance` return after the current accepted step, before `t_stop`
  /// (oracle early stop).  The step sequence up to there is the one of a
  /// run without the flag.  nullptr: never.
  void set_stop_flag(const bool* flag) noexcept { m_stop_flag_ = flag; }

protected:
  [[nodiscard]] bool stop_requested() const noexcept
  {
    return m_stop_flag_ != nullptr && *m_stop_flag_;
  }

private:
  const bool* m_stop_flag_ {nullptr};
};

/// "bdf", "trap", "cheb".
[[nodiscard]] std::unique_ptr<DaeSolverBackend> make_dae_solver(
    std::string_view name);

}  // namespace gtopt::stab
