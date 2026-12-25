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
#include <format>
#include <functional>
#include <memory>
#include <optional>
#include <span>
#include <stdexcept>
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
/// IDA's first-iterate Newton test: a first correction below
/// `k_newton_first_frac * newton_tol` is converged without a rate.
inline constexpr double k_newton_first_frac = 1e-4;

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
  /// Last resort, when neither test holds after `max_iter` iterations
  /// and the damped Newton: every algebraic residual is within its
  /// roundoff floor c·eps·sum_j |J_ij z_j|.  At a source of 1e5 p.u. one
  /// ulp of V is 2e-11 p.u. of current, above `tol`.  0:
  /// k_default_roundoff_factor; `Simulation::run` passes
  /// `DaeOptions::roundoff_factor`.
  double roundoff_factor {0.0};
  int max_iter {40};  ///< Newton iterations per round
  /// Rounds of (Newton, device mode update) before declaring chatter.
  int max_rounds {8};
  /// A start whose algebraic residual is already <= accept_tol is
  /// consistent: the first round runs no Newton iteration (the modes are
  /// still re-read).  The restart after a root located under
  /// `EventState::consistent` passes k_event_projection_tol, so the
  /// state the event projector made consistent, on which the modes were
  /// decided, is the state the integrator restarts from (one source of
  /// truth: a re-solve to `tol` moved the drive of a just-released
  /// non-windup limit by 5e-13 back outward).  0: off.
  double accept_tol {0.0};
  /// `Simulation::run`: keep the LU factors from one re-initialisation to
  /// the next (`ReinitFactors`).  Fewer factorizations; the solution
  /// meets the same `tol` but not with the same bits, which may move a
  /// relay that hovers at its threshold.  false (default): a Jacobian and
  /// an LU per Newton iteration.
  bool keep_factors {false};

  [[nodiscard]] bool operator==(const ReinitOptions&) const = default;
};

/// The tolerance of the event projector (`locate_event`, the
/// `AlgebraicProjector` of a root under `EventState::consistent`): max
/// |phi_alg| of the state the mode decisions at a root read.
inline constexpr double k_event_projection_tol = 1e-10;

/// Diagonal scaling of the Newton matrix before the LU
/// (`DaeOptions::lu_scaling`): the LU factors S = D_r·M·D_c and the
/// solve is S·(D_c⁻¹·dz) = D_r·r.  The scale factors are exact powers of
/// two, so S's factors are the exact rescaling of M's (no rounding is
/// added: with every pivot accepted, dz is bit for bit the unscaled
/// one); the scaling changes what  gtopt-lu's pivot tests see.
enum class LuScaling : std::uint8_t
{
  none,  ///< S = M (the behaviour before)
  /// row equilibration as KLU: D_r = 1/max_j |m_ij| (to a power of two),
  /// D_c = I.  gtopt-lu's relative pivot test is invariant under it;
  /// its growth test becomes per row (max|U_i| / max|M_i|), never looser
  /// than unscaled, stricter where a large row (a high gain) hides the
  /// growth of a small one.
  row,
  /// D_c = 1/w (the error weights: each unknown in units of its
  /// tolerance), then the row equilibration of M·D_c: the pivot and
  /// growth tests measure in error-weighted units.  Deprecated,
  /// redundant under `VarScaling::nominal` (its weights already carry
  /// the characteristic scales; nominal factors R·M·S); kept reachable.
  weights,
};

/// "none", "row", "weights".
[[nodiscard]] std::string_view lu_scaling_name(LuScaling s) noexcept;
/// The scaling named `name`, or nullopt.
[[nodiscard]] std::optional<LuScaling> parse_lu_scaling(
    std::string_view name) noexcept;

/// The state the mode decisions at a located root read
/// (`DaeOptions::event_state`).  `consistent`: the algebraic unknowns are
/// projected onto phi_alg = 0 at the root time (the differential ones
/// from the step's interpolant) before the root is confirmed and handed
/// to `on_root`; when the projected root function has not crossed yet
/// (the interpolant's algebraic error moved the crossing early), the
/// crossing is located again on projected states between there and the
/// step end.  `interpolant`: the step's interpolant as it is, the
/// behaviour before (a release decided on an interpolated drive that the
/// restart's consistent state contradicts is undone by `update_modes`
/// and the root fires again).
enum class EventState : std::uint8_t
{
  consistent,
  interpolant,
};

[[nodiscard]] std::string_view event_state_name(EventState s) noexcept;
[[nodiscard]] std::optional<EventState> parse_event_state(
    std::string_view name) noexcept;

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
  /// Mask with the mode's side (`DaeDevice::root_hold_sign`): at a
  /// restart, a root inside the re-arm band whose device declares the
  /// side where its current mode holds is masked with that sign, even
  /// when the device just redefined it or it is exactly 0.  A root
  /// function that is identically 0 over an interval (a clamp whose input
  /// an upstream clamp with the same limit pins on its bound) then never
  /// chatters: no crossing until it leaves the band on the other side.
  /// false: the behaviour before (a redefined root is never masked, an
  /// exact zero never, the others with their own sign).
  bool root_hold {true};
  /// A root that changes only logic (`DaeDevice::root_is_logic`: the
  /// pick-up, reset or running timer of a definite-time relay) leaves
  /// the equations and the state as they are: the step that contains it
  /// stands and the integrator goes on with its order and step size
  /// (`DaeSolverBackend::continue_after_root`).  false (default): every
  /// root restarts the integrator at order 1.  BDF; the others restart.
  /// Fewer and larger steps at the same rtol: use rtol <= 3e-5 with it
  /// where relays pick up close to their threshold.
  bool continue_logic_roots {false};
  /// The state of the mode decisions at a located root (`EventState`):
  /// the interpolant (the default, the behaviour before) or consistent.
  /// The default stays the interpolant until it is chosen from
  /// the error table of both against the external references.
  EventState event_state {EventState::interpolant};
  /// Keep the decision of a mode switch: during a run, `update_modes`
  /// keeps a mode while its deciding quantity is within the re-arm band
  /// (`root_rearm_tol` · root scale) of its surface
  /// (`DaeDevice::mode_hold_tol`).  The restart after a root re-reads the
  /// modes at a point the consistent projection may have moved back
  /// across the surface by ~1e-10; re-deriving there released the OEL2C
  /// 'inv' clamp the root had just engaged, with its input below VINVMIN,
  /// and Newton 2-cycled on the clip kink down to h_min (SEXS, t = 7.04
  /// s).  With `root_hold` the re-arm masks then keep the same side, so
  /// the decision stands until the root function leaves the band on the
  /// other side.  false: every mode re-derived from the sign at the point
  /// (the behaviour before).
  bool mode_hold {true};
  // bdf
  double h_init {1e-4};
  double h_min {1e-12};
  double h_max {0.1};
  int max_order {5};
  int newton_max_iter {4};
  /// Newton convergence constant in the error-weighted norm (IDA 0.33).
  double newton_tol {0.33};
  // ---- roundoff floor (BDF; ESAC7B tight-tolerance stall) ------------
  //
  // The roundoff scale s_i of unknown i ("term magnitude"), from
  // J = dphi/dz at the last Jacobian evaluation (`DaeProblem::pattern`
  // order), the same for every device type:
  //   algebraic i, J_ii != 0:  s_i = Σ_j |J_ij · z_j| / |J_ii|
  //       (the magnitude of the terms row i cancels, expressed in z_i;
  //       one evaluation of the row carries ~eps·Σ_j |J_ij z_j| of
  //       roundoff, i.e. ~eps·s_i in z_i);
  //   algebraic i, J_ii == 0:  s_i = 0 (no floor);
  //   differential i:          s_i = |z_i| (the Newton iterate).
  // ESAC7B's VR (0 in the steady state, VR = PID(VREF − VC)): s = KPR +
  // KDR/TDR = 9 + 132 at VC = 1, eps·s = 3e-14; with atol = 1e-11 its
  // Newton corrections are pure roundoff that never shrink, the rate
  // test (> 0.9) failed every Newton down to h_min at t = 0.03-0.10 s.
  // Constant terms (VREF) are not in J·z: the variable that cancels them
  // (VC) carries their magnitude.

  /// c of every roundoff floor c·eps·magnitude: the two bdf mechanisms
  /// below (c·eps·s_i, on by their switches), the release floor of the
  /// non-windup limits (NonWindup::release_tol, always on) and the last
  /// resort of a re-initialisation (ReinitOptions::roundoff_factor).  0
  /// (default, unset): k_default_roundoff_factor (1e3), never no floor; so
  /// the choice of c, by this option or by that one constant,
  /// applies to all of them alike.  With the switches off (default) the
  /// bdf path is bit for bit the one before, and unset keeps the
  /// non-windup floor of before (1e3).  Measured: 1e4 recommended, 1e3
  /// acceptable.
  double roundoff_factor {0.0};
  /// Newton noise floor (c from `roundoff_factor`): the Newton test also
  /// accepts an iterate whose correction, with each component deflated
  /// by its floor (max(0, |dz_i| − c·eps·s_i)), is below IDA's
  /// first-iterate bound k_newton_first_frac · newton_tol in the weighted
  /// norm; a correction made of roundoff then counts as converged whatever
  /// the rate.  false (default): the rate test alone.
  bool newton_noise_floor {false};
  /// Algebraic weight floor (c from `roundoff_factor`): the error weight
  /// of an algebraic unknown is w_i = 1 / (rtol |z_i| + max(atol,
  /// c·eps·s_i)), its achievable accuracy.  Differential unknowns keep
  /// atol.  The weights are those of the Newton test; the local error
  /// test, the initial step and the order selection see the floor only
  /// with `error_on_algebraic` (they mask algebraic unknowns otherwise).
  /// false (default): the weights of before.
  bool algebraic_weight_floor {false};
  /// Record |dz_i| / (eps·s_i) of every Newton correction of an algebraic
  /// unknown with s_i > 0 (`SolverStats::roundoff_all`) and of the last
  /// correction of each converged Newton (`roundoff_last`, the observed
  /// floor; the first also holds genuine corrections, in its upper tail).
  /// Independent of `roundoff_factor`; false (default): nothing computed.
  bool roundoff_stats {false};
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
  /// Condition estimate of every Newton matrix factored by the
  /// integrator (bdf, trap, cheb): kappa_1(M) = ||M||_1 · est ||M^-1||_1,
  /// M = (alpha/h)·dF/dz' + dF/dz the matrix the LU holds, est the
  /// Hager–Higham estimate (LAPACK xLACON) from about 4-5 solves with
  /// the factors of M: A x = b and A^T x = b (`DaeLinearSolver::condest`,
  /// `sparse_lu::Numeric::solve_transpose`: no extra factorization).
  /// The estimates go to `SolverStats::condition`
  /// (min / median / max, time and event of the max) and the run report.
  /// The factors and the Newton iterates are not touched: a run with it
  /// is bit for bit the run without.  false (default): nothing computed,
  /// nothing allocated.
  bool newton_condest {false};
  /// Iterative refinement of every Newton solve of the integrators (bdf,
  /// trap, cheb): at most N corrections by the residual of the factored
  /// matrix (`sparse_lu::Options::refine_max_iter`; stops at berr <=
  /// eps or when berr stops halving).  Componentwise backward error and
  /// steps in `SolverStats::lu`.  0 (default): the plain solve, bit for
  /// bit.  Only the Newton step solve (`DaeLinearSolver::solve_step`):
  /// condest's solves and the FGMRES preconditioner are never refined
  /// (with bdf `newton_krylov`, FGMRES itself corrects the step).
  int lu_refine {0};
  /// gtopt-lu: a tiny pivot is perturbed to sqrt(eps)·s_k (at most 32
  /// per factor) instead of failing the factor (Li & Demmel;
  /// `sparse_lu::Options::pivot_perturbation`).  Needs `lu_refine` >= 1,
  /// or `newton_krylov` with bdf (FGMRES corrects the solves).  Count in
  /// `SolverStats::lu`.  false (default): the factor of before.
  bool lu_pivot_perturbation {false};
  /// gtopt-lu, bdf and trap: 2x2 block pivots on the (Vr, Vi) pair of
  /// every bus and the (delta, omega) pair of every machine (`DaeProblem::
  /// block_pivot_starts`), taken when the scalar pivot fails the test
  /// (`sparse_lu::Options::block_pivot_starts`).  The symbolic fill is
  /// that of the pairs' union.  Count in `SolverStats::lu`.  false
  /// (default): scalar pivots, the factor of before.  cheb ignores it.
  bool lu_block_pivots {false};
  /// Show `SolverStats::lu` (and the FGMRES numbers): the `newton lu`
  /// summary lines, the log line and the report's `newton_linear`.  On by
  /// itself with any of `lu_refine`, `lu_pivot_perturbation`,
  /// `lu_block_pivots`, `newton_krylov` (`lu_stats_shown`); false
  /// (default) with all of them off: the output of before.  The tally is
  /// kept either way (the growth is read only, O(1) per factor).
  bool lu_stats {false};
  /// Time the backend's factor and solve calls (gtlu `Options::
  /// profile`) into `SolverStats::lu.ms_factor` / `ms_solve` and the
  /// `newton lu` summary line.  Timing only: bit for bit the run
  /// without it.  CLI `--lu-profile 0|1`.
  bool lu_profile {false};
  /// Scaling of the Newton matrices of every integrator (bdf, trap,
  /// cheb; `LuScaling`).  O(nnz) per factor, nothing allocated after the
  /// first.  The roundoff floor's s_i (`roundoff_factor`) is invariant
  /// under it.  With `newton_condest`, kappa is that of the scaled matrix
  /// the LU factors.  Default `none` (the behaviour before).  The Chebyshev
  /// coupled window (`cheb_linear = coupled`) takes the row part only.
  LuScaling lu_scaling {LuScaling::none};
  /// bdf: the Newton linear solver is FGMRES (`fgmres.hpp`), right-
  /// preconditioned by the FROZEN LU of the last factorization, on the
  /// Newton matrix at the current alpha (dphi/dz as stored, alpha
  /// exact): no 2/(1 + alpha/alpha_ref) correction, and the LU is kept
  /// while alpha/alpha_ref stays in [1/W, W], W =
  /// `newton_krylov_alpha_window`, instead of [0.6, 1.67] (fewer
  /// refactorizations; the simplified Newton diverges when rho(I −
  /// M^-1 J) > 1, FGMRES converges).  An FGMRES that does not reach its
  /// tolerance returns its best iterate: the Newton test decides, as
  /// with a direct solve.  Stats: `SolverStats::krylov_*`.  false
  /// (default): the direct solve of before, bit for bit.  trap and cheb
  /// ignore it.
  bool newton_krylov {false};
  int newton_krylov_restart {20};  ///< FGMRES vectors per cycle
  int newton_krylov_max_iter {50};  ///< FGMRES iterations per solve
  /// FGMRES relative residual ||r||_2 / ||rhs||_2 (LU order)
  double newton_krylov_tol {1e-8};
  /// W >= 1.67 of the refactorization window [1/W, W] of alpha/alpha_ref
  /// with `newton_krylov`
  double newton_krylov_alpha_window {4.0};
  /// Characteristic scaling of the unknowns (`VarScaling`; docs/
  /// solvers-dae.md "Escalado característico").  `nominal`: every
  /// integrator (bdf, trap, cheb) works in z̃ = z/s with the scales the
  /// devices declare (`DaeProblem::var_scale`): ONE rtol / atol for every
  /// z̃_i (weights 1/(rtol·|z_i| + atol·s_i)) and the Newton matrix R·J·S
  /// (D_c = S, D_r the row equilibration of J·S at every factorization,
  /// powers of two).  Rows and columns always together: S alone makes
  /// kappa worse (PSS1A G07: 6e6–1.9e8 against 2e5–1.2e6 unscaled; R·J·S
  /// 40–70).  With it, `lu_scaling = row` is the identity (R·J·S is
  /// already row-equilibrated) and `weights` takes D_c = 1/w, which under
  /// `nominal` is S up to the rtol term (redundant; kept reachable).  The
  /// roundoff floor reads c·eps·max(s_i, term magnitude) (z̃ units: c·eps
  /// at least).  Default `none` (the behaviour before, the scales unread).
  VarScaling var_scaling {VarScaling::none};
  /// Scale overrides applied by `Simulation::run` before the integrator
  /// is set up (`DaeProblem::apply_var_scale_overrides`; CLI
  /// `--var-scale KEY=S`).  Read only under `nominal`.
  std::vector<VarScaleOverride> var_scale_overrides {};
  /// Internal / test hook, no CLI flag: under `VarScaling::none` the
  /// error weights take atol·s_i per unknown (the effective tolerance of
  /// `nominal`) while the integrator stays unscaled (J, not R·J·S).  The
  /// invariance test of nominal compares the two at the same tolerance.
  bool scaled_atol {false};
  /// Linear algebra: "gtopt-lu" (the gtopt sparse LU library, the
  /// default; "" and "auto" are the same, "builtin" its legacy name) |
  /// "klu" | "eigen" | "superlu".  A pivoting backend runs only when
  /// named here (CLI `--lu`): there is no automatic fallback.
  std::string linear_solver {"gtopt-lu"};
  /// gtopt-lu with `lu_threshold_fallback`: a static-order failure (tiny
  /// pivot, growth) re-pivots that matrix with threshold partial
  /// pivoting before it is reported (`sparse_lu::Options::
  /// threshold_fallback`; still gtopt-lu, never another backend).  CLI
  /// `--lu-threshold-fallback 0|1`.  false: the strict static order, the
  /// behaviour before.
  bool lu_threshold_fallback {true};
  /// gtopt-lu with `lu_threshold_fallback`: element growth above this
  /// fails the factor as a growth failure and re-pivots it with
  /// threshold pivoting, so a stiff instant (the Kundur fault: 2e4-1e5)
  /// keeps its accuracy margin instead of silently losing digits
  ///.  Typical factors stay under ~10; 1e4 is
  /// conservative.  0 or negative: the gtlu growth_limit default (1e8).
  /// CLI `--lu-growth-trigger X`.
  double lu_growth_trigger {1e4};
  /// Consistent re-initialisation after events and roots.
  ReinitOptions reinit {};
  /// Symbolic LU analyses shared across runs (`Simulation` owns one: a
  /// re-run or a rebound operating point does not analyse the pattern
  /// again; the analysis is deterministic).  nullptr: none.
  sparse_lu::SymbolicCache* symbolic_cache {nullptr};

  [[nodiscard]] bool operator==(const DaeOptions&) const = default;
};

/// The scaling of the error weights: `nominal` under
/// `DaeOptions::scaled_atol` (atol·s_i per unknown), else the run's.
[[nodiscard]] inline VarScaling weight_scaling(const DaeOptions& o) noexcept
{
  return o.scaled_atol ? VarScaling::nominal : o.var_scaling;
}

/// Decade histogram of positive ratios (`DaeOptions::roundoff_stats`):
/// bin k holds [10^(k + k_lo), 10^(k + 1 + k_lo)), the ends clamp; exact
/// count and max, quantiles to the decade (the bin's upper edge).
struct DecadeSketch
{
  static constexpr int k_lo = -6;
  static constexpr std::size_t k_bins = 26;  ///< 1e-6 .. 1e20
  std::array<long, k_bins> bins {};
  long count {0};
  long zeros {0};  ///< exactly 0 (not in the bins)
  double max {0.0};

  void add(double r) noexcept;
  /// Upper edge of the bin holding the q-quantile (0 when empty).
  [[nodiscard]] double quantile(double q) const noexcept;
};

/// Condition estimates of the Newton matrices (`DaeOptions::
/// newton_condest`): exact count, min and max (with the time and the
/// event of the max), quantiles from a log histogram of 10 bins per
/// decade over [1, 1e30) (the median within a factor 10^0.1).
struct ConditionStats
{
  static constexpr int k_bins_per_decade = 10;
  static constexpr std::size_t k_bins = 300;  ///< 1 .. 1e30, ends clamp
  std::array<long, k_bins> bins {};
  long count {0};  ///< estimates taken
  /// factorizations without an estimate (a solve failed, or the
  /// backend has no transpose solve: Eigen)
  long failures {0};
  long solves {0};  ///< LU solves of the estimates (M and M^T)
  double min {0.0};
  double max {0.0};
  double t_max {0.0};  ///< time of the max [s]
  /// what factored the max: "jacobian" (a fresh dF/dz), "alpha" (a
  /// stale dF/dz, new alpha), "be_step", "window" (cheb), ...
  std::string_view event_max {};
  /// the matrix the estimates are of (`DaeLinearSolver::
  /// factored_matrix`: "M", "Dr*M", "Dr*M*W", "R*M*S")
  std::string_view matrix {"M"};

  void add(double kappa, double t, std::string_view event) noexcept;
  /// Geometric centre of the bin holding the q-quantile (0 when empty).
  [[nodiscard]] double quantile(double q) const noexcept;
  [[nodiscard]] double median() const noexcept { return quantile(0.5); }
};

/// `DaeOptions::lu_stats`, or any option whose numbers they are.
[[nodiscard]] inline bool lu_stats_shown(const DaeOptions& o) noexcept
{
  return o.lu_stats || o.lu_refine > 0 || o.lu_pivot_perturbation
      || o.lu_block_pivots || o.newton_krylov;
}

/// The stabilized-LU numbers of the integrators' factors and solves
/// (`DaeOptions::lu_refine`, `lu_pivot_perturbation`, `lu_block_pivots`;
/// the growth always, gtopt-lu), summed by `DaeLinearSolver` into the
/// tally of `set_tally`.
struct LuTally
{
  /// in the run summary, log and report (`lu_stats_shown`; set by the
  /// integrator's setup)
  bool shown {false};
  long factors {0};  ///< factors seen (gtopt-lu and pivoting backends)
  /// max|U| / max|A| of the gtopt-lu factors: largest, and of the last
  /// (-1: none measured, e.g. a pivoting backend)
  double growth_max {-1.0};
  double growth_last {-1.0};
  long perturbations {0};  ///< perturbed pivots (all factors)
  long perturbed_factors {0};  ///< factors with a perturbed pivot
  long block_pivots {0};  ///< 2x2 pivots taken (all factors)
  long refined_solves {0};  ///< refined Newton step solves
  long refine_steps {0};  ///< corrections kept
  int refine_steps_max {0};  ///< most corrections of one solve
  /// componentwise backward error: largest before refinement, and
  /// largest after (-1: no refined solve)
  double berr_initial_max {-1.0};
  double berr_max {-1.0};
  /// re-pivots with threshold partial pivoting (`Options::
  /// threshold_fallback`): factors that re-pivoted, and the total count
  /// (builtin backend; a growth-trigger re-pivot counts here too)
  long fallback_factors {0};
  long fallbacks {0};
  /// wall time inside the backend's factor/refactor and solve calls
  /// (`LuConditioning::profile`, gtlu `Options::profile`; -1: profile
  /// off).  The solve time is the backend's triangular solves only
  /// (the D_c/D_r scaling of `solve_scaled` is not in it).
  double ms_factor {-1.0};
  double ms_solve {-1.0};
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
  /// `DaeOptions::roundoff_stats` (bdf): |dz_i| / (eps·s_i)
  DecadeSketch roundoff_all {};
  DecadeSketch roundoff_last {};
  /// `DaeOptions::newton_condest`: kappa_1 of the factored Newton matrices
  ConditionStats condition {};
  /// `DaeOptions::newton_krylov` (bdf): FGMRES solves, their iterations
  /// (total and largest), the solves that ended above the tolerance, and
  /// the largest final relative residual
  long krylov_solves {0};
  long krylov_iters {0};
  int krylov_max_iters {0};
  long krylov_unconverged {0};
  double krylov_max_residual {0.0};
  /// the integrators' LU: growth, perturbations, block pivots, refinement
  LuTally lu {};
};

/// Hager–Higham estimate of ||B||_1 (N. J. Higham, "FORTRAN codes for
/// estimating the one-norm of a real or complex matrix, with applications
/// to condition estimation", ACM TOMS 14(4), 1988; LAPACK xLACON /
/// xLACN2): a lower bound, in practice exact or within a factor 3, from
/// products with B and B^T only.  `apply(x)` overwrites x with B·x,
/// `apply_t(x)` with B^T·x; false: the product failed (no estimate).
/// `x` and `xi` (size n) are scratch.  Returns the estimate and the
/// number of products (typically 4-5), nullopt when a product failed.
struct NormEstimate
{
  double norm {0.0};
  int products {0};
};
[[nodiscard]] std::optional<NormEstimate> estimate_norm1(
    std::span<double> x,
    std::span<double> xi,
    const std::function<bool(std::span<double>)>& apply,
    const std::function<bool(std::span<double>)>& apply_t);

/// What the LU of a `DaeLinearSolver` does besides factor and solve
/// (`DaeOptions::newton_condest`).
struct LuConditioning
{
  /// a condition estimate after every factor (`DaeLinearSolver::condest`;
  /// ||M||_1 taken at the factor, O(nnz))
  bool condest {false};
  /// D_r·M·D_c before the factorization (`LuScaling`); `weights` takes
  /// D_c from `DaeLinearSolver::set_column_weights` (I until given)
  LuScaling scaling {LuScaling::none};
  /// `VarScaling::nominal`: D_c = S, the scales of
  /// `DaeLinearSolver::set_variable_scales` (I until given), and D_r the
  /// row equilibration of M·S at every factor (`weights`, when set,
  /// takes D_c instead)
  bool var_scaling {false};
  /// `sparse_lu::Options::refine_max_iter` of the analysis (0: off)
  int refine {0};
  /// `sparse_lu::Options::pivot_perturbation`
  bool pivot_perturbation {false};
  /// `sparse_lu::Options::caller_refines`: the caller corrects the
  /// solves (FGMRES, `DaeOptions::newton_krylov`)
  bool caller_refines {false};
  /// the starts of `DaeLinearSolver::set_block_pivot_starts` as
  /// `sparse_lu::Options::block_pivot_starts` (none given: scalar pivots)
  bool block_pivots {false};
  /// `sparse_lu::Options::growth_limit` while `threshold_fallback` is
  /// on: a factor whose element growth exceeds this fails as
  /// `Status::growth` (a repairable failure) and is re-pivoted with
  /// threshold pivoting, instead of silently eating digits of the
  /// margin.  0: the gtlu default (1e8).
  double growth_trigger {0.0};
  /// gtlu `Options::profile`: the backend times its factor and solve
  /// calls into `NumericStats::factor_seconds` / `solve_seconds`, summed
  /// into `LuTally::ms_factor` / `ms_solve`.  Timing only: the factors
  /// and solves are bit for bit the ones without it.
  bool profile {false};
};

/// The LU extras the integrators' Newton matrices take from `opts`.
[[nodiscard]] inline LuConditioning newton_lu_conditioning(
    const DaeOptions& opts) noexcept
{
  return LuConditioning {
      .condest = opts.newton_condest,
      .scaling = opts.lu_scaling,
      .var_scaling = opts.var_scaling == VarScaling::nominal,
      .refine = opts.lu_refine,
      .pivot_perturbation = opts.lu_pivot_perturbation,
      .caller_refines = false,
      .block_pivots = opts.lu_block_pivots,
      .growth_trigger = opts.lu_growth_trigger,
      .profile = opts.lu_profile,
  };
}

/// The condition estimate of the matrix factored last
/// (`DaeLinearSolver::condest`).
struct CondEstimate
{
  double kappa {0.0};  ///< ||M||_1 · est ||M^-1||_1
  double norm {0.0};  ///< ||M||_1
  double inv_norm {0.0};  ///< est ||M^-1||_1
  int solves {0};  ///< LU solves taken (M and M^T)
};

/// The sparse LU of one pattern on one backend: gtopt-lu by
/// default (static pivot order: the problem's order makes it safe for
/// the step and reinit Jacobians), KLU / Eigen / SuperLU only when named.
/// A gtopt-lu failure is an error that names `--lu`; it never switches
/// backend silently.  Inside gtopt-lu, a static-order failure (a tiny
/// pivot, growth) re-pivots that matrix with threshold partial pivoting
/// (`sparse_lu::Options::threshold_fallback`, gtopt-lu) before it is
/// reported: on by default, `set_threshold_fallback(false)` before
/// `setup` restores the strict static order.
class DaeLinearSolver
{
public:
  /// Read by the next `setup`.
  void set_threshold_fallback(bool on) noexcept { m_threshold_fallback_ = on; }
  [[nodiscard]] bool threshold_fallback() const noexcept
  {
    return m_threshold_fallback_;
  }
  /// `cache` (optional, outliving this object) shares one analysis
  /// among the solvers of equal patterns (the Chebyshev Schur blocks).
  [[nodiscard]] std::expected<void, std::string> setup(
      const sparse_lu::Pattern& pattern,
      std::string_view backend,
      sparse_lu::SymbolicCache* cache = nullptr);
  /// Factor (refactor when possible) the values in CSC order.
  /// `dump_label` names the matrix for the opt-in LU dump
  /// (`GTOPT_LU_DUMP_DIR`): one dump per call, four files
  /// `<label>.raw.mtx` / `.scaled.mtx` / `.dr.txt` / `.dc.txt` (the
  /// raw and scaled values with the row/column scales of this factor;
  /// empty label: "dae_newton").
  [[nodiscard]] std::expected<void, std::string> factor(
      std::span<const double> values,
      std::string_view dump_label = "dae_newton");
  /// Solve M x = rhs in place, never refined (condest, the FGMRES
  /// preconditioner, the reinit / projection solves).
  [[nodiscard]] std::expected<void, std::string> solve(std::span<double> rhs);
  /// The Newton step solve of an integrator: `solve` refined with
  /// `LuConditioning::refine` (the only refined solve).
  [[nodiscard]] std::expected<void, std::string> solve_step(
      std::span<double> rhs);
  /// Before `setup` (kept across setups): the extras of `LuConditioning`.
  void set_conditioning(const LuConditioning& c) noexcept
  {
    m_conditioning_ = c;
  }
  [[nodiscard]] const LuConditioning& conditioning() const noexcept
  {
    return m_conditioning_;
  }
  /// Before `setup` (kept across setups): the 2x2 pivot pairs (k, k+1)
  /// of the pattern's order (`DaeProblem::block_pivot_starts`), used with
  /// `LuConditioning::block_pivots`.
  void set_block_pivot_starts(std::span<const Index> starts)
  {
    m_block_starts_.assign(starts.begin(), starts.end());
  }
  /// Where every factor and solve adds its `LuTally` numbers (nullptr:
  /// nowhere; outlives this object or is reset).  Reading them changes
  /// no factor and no solve.  The integrators pass their own
  /// `SolverStats::lu`: they cannot move (`DaeSolverBackend`).
  void set_tally(LuTally* tally) noexcept { m_tally_ = tally; }
  /// `LuScaling::weights`: the error weights w (LU order) of the next
  /// `factor`; D_c = 1/w to a power of two (a non-positive or non-finite
  /// w_i gives 1).  Kept until the next call; the factors in use keep
  /// their own D_c.  No allocation (the buffers come from `setup`).
  void set_column_weights(std::span<const double> w_lu) noexcept;
  /// `LuConditioning::var_scaling`: the characteristic scales s (LU
  /// order, `DaeProblem::var_scales_lu`) as D_c of every later `factor`
  /// (to a power of two; a non-positive or non-finite s_i gives 1).  Kept
  /// until the next call or `setup`.  No allocation.
  void set_variable_scales(std::span<const double> s_lu) noexcept;
  /// What the LU factors (and `condest` measures): "M" (unscaled),
  /// "Dr*M" (row), "Dr*M*W" (weights, W = 1/w), "R*M*S" (var_scaling).
  [[nodiscard]] std::string_view factored_matrix() const noexcept;
  /// Row and column scale factors of the matrix factored last (empty
  /// with `LuScaling::none`); for tests and diagnostics.
  [[nodiscard]] std::span<const double> row_scale() const noexcept
  {
    return m_dr_;
  }
  [[nodiscard]] std::span<const double> col_scale() const noexcept
  {
    return m_dc_;
  }
  /// Solve M^T x = rhs in place, M the matrix of the last `factor`, on
  /// its factors (`sparse_lu::Numeric::solve_transpose`: the transposed
  /// triangular sweeps, no factorization, no allocation; with scaling,
  /// S^T (D_r^-1 x) = D_c b).  Errors: nothing factored, the backend has
  /// none (Eigen).
  [[nodiscard]] std::expected<void, std::string> solve_transpose(
      std::span<double> rhs);
  /// kappa_1 of the matrix of the last `factor` (with `LuConditioning::
  /// scaling`, of the scaled S = D_r·M·D_c the LU holds): ||S||_1 times
  /// the Hager–Higham estimate of ||S^-1||_1 (`estimate_norm1`, solves
  /// with S and S^T).  Errors: nothing factored (or condest off), a
  /// solve failed.  Allocates on its first call only.
  [[nodiscard]] std::expected<CondEstimate, std::string> condest();
  [[nodiscard]] sparse_lu::Backend backend() const noexcept
  {
    return m_backend_;
  }
  [[nodiscard]] std::size_t fill_nnz() const noexcept;
  [[nodiscard]] bool ready() const noexcept { return m_numeric_.has_value(); }
  /// Factorizations that an explicitly requested pivoting backend
  /// refused and gtopt-lu took (KLU: its block-triangular form is
  /// fixed at `analyze`, so a matrix whose structural transversal is
  /// numerically zero, e.g. the consistent-reinit matrix, reads as
  /// singular).  Always 0 on gtopt-lu.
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
  LuConditioning m_conditioning_ {};
  std::vector<Index> m_block_starts_ {};  ///< set_block_pivot_starts
  LuTally* m_tally_ {nullptr};
  /// `LuConditioning::refine`: the matrix of the last factor (scaled as
  /// factored), the residual of the refinement
  std::vector<double> m_ref_values_ {};
  void tally_factor() noexcept;
  void tally_solve() noexcept;
  /// `LuConditioning::profile`: the backend's accumulated
  /// factor/solve seconds last folded into the tally (deltas)
  double m_seen_factor_s_ {0.0};
  double m_seen_solve_s_ {0.0};
  // ---- condest ---------------------------------------------------------
  /// the last factor succeeded (solve / solve_transpose / condest valid)
  bool m_factored_ok_ {false};
  /// ||M||_1 of the last successful factor (`LuConditioning::condest`)
  double m_norm1_ {-1.0};
  std::vector<double> m_cx_ {}, m_cxi_ {};  ///< condest scratch
  // ---- scaling (LuConditioning::scaling; sized at setup) --------------
  std::vector<double> m_dr_ {}, m_dc_ {};  ///< of the factors in use
  std::vector<double> m_dc_next_ {};  ///< set_column_weights, next factor
  std::vector<double> m_dc_var_ {};  ///< set_variable_scales (var_scaling)
  std::vector<double> m_scaled_ {};  ///< D_r·M·D_c in CSC order
  bool m_threshold_fallback_ {true};
  /// gtopt-lu's options (threshold_fallback); defaults for the others
  [[nodiscard]] sparse_lu::Options lu_options(
      sparse_lu::Backend b) const noexcept;

  [[nodiscard]] bool rescue(std::span<const double> values);
  void note_norm1(std::span<const double> values) noexcept;
  /// D_c is not the identity (weights, or var_scaling's S)
  [[nodiscard]] bool column_scaled() const noexcept;
  /// D_r, D_c of `values` into m_dr_ / m_dc_ and the scaled values into
  /// m_scaled_; returns the span to factor (`values` itself with none).
  [[nodiscard]] std::span<const double> scale_values(
      std::span<const double> values);
  /// The solves of the factored S (no scaling applied).
  [[nodiscard]] std::expected<void, std::string> solve_factored(
      std::span<double> rhs, bool refine_step = false);
  [[nodiscard]] std::expected<void, std::string> solve_scaled(
      std::span<double> rhs, bool refine);
  [[nodiscard]] std::expected<void, std::string> solve_transpose_factored(
      std::span<double> rhs);
};

/// After a successful factor of the Newton matrix of an integrator: the
/// condition estimate into `stats.condition` when `lu` has condest on
/// (`DaeOptions::newton_condest`), else nothing.  `t` [s] and `event`
/// (a string literal: "jacobian", "alpha", "be_step", "window", ...)
/// name the factorization.
void record_condition(DaeLinearSolver& lu,
                      SolverStats& stats,
                      double t,
                      std::string_view event);

/// The user-facing name of an LU backend: gtopt-lu (the gtopt sparse LU
/// library, `sparse_lu::Backend::builtin`) under its own name; the others
/// as gtopt-lu names them.
[[nodiscard]] inline std::string_view lu_backend_display_name(
    sparse_lu::Backend b) noexcept
{
  return b == sparse_lu::Backend::builtin ? std::string_view {"gtopt-lu"}
                                          : sparse_lu::backend_name(b);
}

/// The backend named by `DaeOptions::linear_solver` ("" and "auto" are
/// gtopt-lu; "builtin" is the legacy name of the same backend); an error
/// for an unknown or unavailable one.
[[nodiscard]] std::expected<sparse_lu::Backend, std::string> resolve_lu_backend(
    std::string_view name);

/// Error-weighted RMS norm over `mask` (all when empty).
[[nodiscard]] double wrms_norm(std::span<const double> v,
                               std::span<const double> w,
                               std::span<const std::uint8_t> mask = {});

/// The marker of the error kind "the algebraic equations have no
/// solution near the trajectory" (`AlgebraicCollapse::message`): every
/// such error contains it, no other error does.
inline constexpr std::string_view k_no_algebraic_solution =
    "no algebraic solution";

/// The error is of the kind `k_no_algebraic_solution` (a voltage
/// collapse), not a solver failure on a solvable point.
[[nodiscard]] bool is_no_algebraic_solution(std::string_view error) noexcept;

/// A point whose algebraic equations phi_alg(t, z) = 0 (differential
/// unknowns frozen) have no solution near the trajectory: Newton with a
/// fresh Jacobian and a backtracking line search on |phi_alg|_2 stalls at
/// a residual far above the tolerance (`robust_algebraic_newton`).  In a
/// power system that is a voltage collapse: the point is past the nose of
/// a PV curve, or past a non-smooth fold such as a constant-power load at
/// its constant-impedance break (PSS/E PQBRAK) whose constant-power
/// branch the network cannot feed.
/// What the stall of an `AlgebraicCollapse` is, from the bus of lowest
/// |V| (`describe_algebraic_collapse`).
enum class CollapseKind : std::uint8_t
{
  /// a bus of the main island: the network cannot feed its loads (past
  /// the nose of a PV curve, a PQBRAK fold)
  voltage_collapse,
  /// the lowest bus is a converter's terminal at |V| below
  /// `k_ibr_terminal_zero_pu`: the converter (REGC_A, REGC_B, ...)
  /// drives its own bus to zero, a model or data fault, not a collapse
  /// of the system
  ibr_terminal_zero,
  /// the lowest bus is not in the main island (no network path left to
  /// the largest group of coupled buses)
  islanded_bus,
};

/// "voltage_collapse", "ibr_terminal_zero", "islanded_bus".
[[nodiscard]] std::string_view collapse_kind_name(CollapseKind k) noexcept;

/// |V| [p.u.] below which a converter terminal counts as driven to zero.
inline constexpr double k_ibr_terminal_zero_pu = 1e-3;

/// A converter device (REGC_A/B/C, REGFM_A1/B1, dVOC, VSC-HVDC): its
/// terminal at zero voltage is `CollapseKind::ibr_terminal_zero`.
[[nodiscard]] bool is_converter_model(std::string_view model) noexcept;

/// What σ_min(∂g/∂y) says about a stall (`AlgebraicCollapse::evidence`).
/// At a stall of a smooth phi, Newton's least-residual point has
/// J^T·phi = 0 with phi != 0, so J is singular there: a fold of the
/// algebraic manifold (the nose of a PV curve).  A stall on a regular J
/// is a non-smooth fold (a load's PQBRAK break, a limiter) or numerical.
enum class CollapseEvidence : std::uint8_t
{
  unknown,  ///< not computed (no algebraic unknowns, the estimate failed)
  /// σ_min <= k_sigma_near_singular_pu: physical near-singularity
  near_singular,
  /// σ_min above it: Newton fails on a regular algebraic Jacobian
  regular,
};

/// "unknown", "near_singular", "regular".
[[nodiscard]] std::string_view collapse_evidence_name(
    CollapseEvidence e) noexcept;

/// σ_min(∂g/∂y) [p.u.] at or below which a stall is `near_singular`.
/// The bus rows are current balances in p.u. of the system base: a
/// healthy network's σ_min is of the order of its weakest bus's
/// short-circuit admittance (0.1-10 p.u.); at the nose of a PV curve it
/// is 0 (two-bus: |1/X - |S|/|V|^2|).
inline constexpr double k_sigma_near_singular_pu = 1e-2;

struct SigmaMinOptions
{
  int max_iter {40};  ///< inverse iterations (2 LU solves each)
  double rel_tol {1e-8};  ///< |σ_k − σ_k−1| <= rel_tol·σ_k
  int power_iter {30};  ///< σ_max: power iterations (2 products each)
};

/// The extreme singular values of the algebraic Jacobian g_y = ∂g/∂y
/// (`algebraic_sigma_min`, `SigmaMinEstimator`): the Löf–Smed–Andersson–
/// Hill voltage stability index (IEEE TPWRS 7(1), 1992).
struct SigmaMinResult
{
  /// σ_min [p.u.]: inverse iteration on (g_y^T g_y)^-1, an upper bound
  /// that converges to σ_min (2 solves per iteration)
  double sigma_min {0.0};
  /// σ_max [p.u.]: power iteration on g_y^T g_y (products, no LU)
  double sigma_max {0.0};
  int iterations {0};
  int solves {0};
  bool converged {false};
  /// gtopt-lu refused g_y (a zero or tiny pivot): σ_min reported 0
  bool singular {false};
  /// the unknown (DaeProblem order) of the largest component of the
  /// singular vector (the critical unknown; npos when none)
  std::size_t var {static_cast<std::size_t>(-1)};
  /// share of the singular vector's squared norm on bus voltages
  /// ("<bus>.vr", "<bus>.vi"): ~1 a network mode, ~0 a device one
  double bus_share {0.0};
};

struct AlgebraicCollapse
{
  CollapseKind kind {CollapseKind::voltage_collapse};
  double t {0.0};  ///< [s]
  double residual {0.0};  ///< max |phi_alg| where Newton stalls
  std::string row {};  ///< the unknown of the row of largest |phi|
  /// The bus of that row (its unknowns "<bus>.vr" / "<bus>.vi"); empty
  /// when the row is not a bus current balance.
  std::string bus {};
  double vm {0.0};  ///< |V| of `bus` at the stall [p.u.]
  std::string vmin_bus {};  ///< the bus of lowest |V| at the stall
  double vmin {0.0};  ///< [p.u.]
  /// ibr_terminal_zero: the converter at `vmin_bus` ("<model> '<name>'")
  std::string device {};
  /// the buses coupled to `vmin_bus` through the network at the stall
  /// (its island; the main island has the most buses)
  int island_buses {0};
  /// σ_min(∂g/∂y) at the stall [p.u.] (always computed there: one LU
  /// and ~2·`SigmaMinOptions::max_iter` solves at most, once); -1 when
  /// the estimate failed
  double sigma_min {-1.0};
  double sigma_max {0.0};  ///< [p.u.]
  CollapseEvidence evidence {CollapseEvidence::unknown};
  /// the unknown of the largest component of the singular vector
  std::string sigma_var {};
  double sigma_bus_share {0.0};  ///< `SigmaMinResult::bus_share`
  /// "voltage collapse at t = ..., bus ..." (a bus row), "converter
  /// terminal at zero voltage ...", "islanded bus ..." or "no algebraic
  /// solution at t = ..."; all contain `k_no_algebraic_solution`.
  /// `context`: the operation that found it (re-initialisation, ...).
  [[nodiscard]] std::string message(std::string_view context) const;
};

/// The diagnosis of a stall at (t, z): the row of largest algebraic
/// residual, its bus and the lowest bus |V| (buses: the algebraic
/// unknown pairs "<bus>.vr", "<bus>.vi"), and the kind: the islands
/// are the groups of buses coupled by nonzero entries of dphi/dz at
/// (t, z) (a tripped line writes zeros), a converter is at the lowest
/// bus when its unknowns and the bus's couple in dphi/dz.
[[nodiscard]] AlgebraicCollapse describe_algebraic_collapse(
    const DaeProblem& problem, double t, std::span<const double> z);

/// σ_min / σ_max of g_y at (t, z), the differential unknowns frozen:
/// the algebraic rows of the consistent re-initialisation matrix
/// (`AssemblyMode::algebraic_reinit`), UNSCALED (per-unit rows; its own
/// gtopt-lu, whatever `DaeOptions::lu_scaling` the integrator uses).
/// Restricting the right-hand sides to the algebraic unknowns makes the
/// solves with that matrix and its transpose exactly g_y^-1, g_y^-T.
class SigmaMinEstimator
{
public:
  [[nodiscard]] std::expected<void, std::string> setup(
      const DaeProblem& problem, sparse_lu::SymbolicCache* cache = nullptr);
  /// Errors: not set up, no algebraic unknown, a solve failed.
  [[nodiscard]] std::expected<SigmaMinResult, std::string> estimate(
      double t, std::span<const double> z, const SigmaMinOptions& opts = {});

private:
  const DaeProblem* m_problem_ {nullptr};
  DaeLinearSolver m_lu_ {};
  std::vector<double> m_values_ {}, m_v_ {}, m_w_ {}, m_y_ {};
  std::vector<std::uint8_t> m_alg_lu_ {}, m_bus_lu_ {};
  std::vector<std::size_t> m_var_of_lu_ {};
};

/// One `SigmaMinEstimator` estimate (set up, used, dropped).
[[nodiscard]] std::expected<SigmaMinResult, std::string> algebraic_sigma_min(
    const DaeProblem& problem,
    double t,
    std::span<const double> z,
    const SigmaMinOptions& opts = {});

struct RobustNewtonOptions
{
  double tol {1e-10};  ///< converged when max |phi_alg| <= tol
  /// Full Newton steps first (a fresh Jacobian at every iterate, no line
  /// search): across a kink of phi (a load's constant-power /
  /// constant-impedance break) the first step may raise the residual
  /// and the second land on the solution.
  int full_iter {8};
  /// Then damped Newton from the least-residual iterate: a fresh
  /// Jacobian and a backtracking (Armijo) line search on |phi_alg|_2^2.
  int damped_iter {40};
  /// Smallest line-search step: no decrease down to it is a stall.
  double alpha_min {1.0 / 4096.0};
  /// A stall at a residual above stall_factor * tol is "no solution
  /// near" (below it, round-off: not converged, not a collapse).
  double stall_factor {1e3};
};

struct RobustNewtonResult
{
  bool converged {false};
  /// The damped iteration could not lower |phi_alg|_2 along the Newton
  /// direction (a local minimum of the residual far above tol): no
  /// solution near the start.  z then holds the least-residual iterate.
  bool stalled {false};
  int iterations {0};
  double residual {0.0};  ///< max |phi_alg| at z on return
};

/// Newton on the algebraic rows of (t, z) with the differential unknowns
/// frozen, robust where the simplified Newton of the callers fails (a
/// stale Jacobian across a kink of phi, a 2-cycle): `full_iter` full
/// Newton steps, then damped Newton (`RobustNewtonOptions`).  The device
/// modes are not touched.  Errors: the LU only.
[[nodiscard]] std::expected<RobustNewtonResult, std::string>
robust_algebraic_newton(const DaeProblem& problem,
                        double t,
                        std::span<double> z,
                        DaeLinearSolver& lu,
                        SolverStats* stats = nullptr,
                        const RobustNewtonOptions& opts = {});

/// What `reinit_algebraic` keeps between calls on the same problem and
/// `DaeLinearSolver`: whether that solver holds the factors of an earlier
/// algebraic matrix.
struct ReinitFactors
{
  bool valid {false};
  /// Rounds the kept factors did not solve and that were done again from
  /// their start with a Jacobian and an LU per iteration.
  long fallbacks {0};
  /// The rows changed (a topology switch, a fault): factor again.
  void invalidate() noexcept { valid = false; }
};

/// Consistent algebraic unknowns at (t, z) with the differential ones
/// frozen (Newton on the algebraic rows); `zdot` gets the consistent
/// derivatives.  The device modes are re-evaluated and the solve
/// repeated when any changes.  When Newton fails in every mode set it
/// tries, `robust_algebraic_newton` takes over from the least-residual
/// iterate (damped only: Newton's own steps were full).  An iterate whose
/// residual is only roundoff (`ReinitOptions::roundoff_factor`) is then
/// the solution; a stall above it is a `k_no_algebraic_solution` error,
/// and `collapse` (when given) gets its diagnosis.
///
/// `kept` (optional; `lu` must then serve this function only): each round
/// first runs the simplified Newton on the factors of an earlier matrix,
/// refactored when an iteration reduces the residual less than 10 times.
/// Same convergence tests (`tol`, `step_tol`).  A round that does not
/// converge in 10 iterations (near a fold, across a kink of phi) starts
/// again from its first point without kept factors, exactly the path of
/// `kept` = nullptr, and is counted in `ReinitFactors::fallbacks`.
[[nodiscard]] std::expected<int, std::string> reinit_algebraic(
    DaeProblem& problem,
    double t,
    std::span<double> z,
    std::span<double> zdot,
    DaeLinearSolver& lu,
    SolverStats* stats = nullptr,
    const ReinitOptions& opts = {},
    AlgebraicCollapse* collapse = nullptr,
    ReinitFactors* kept = nullptr);

/// Consistent dense output: the interpolant of a step is accurate for the
/// differential unknowns (error-controlled) but leaves an algebraic
/// residual (the network current balance) between the step points.
/// `project` restores phi_alg(t, z) = 0 at an output sample with the
/// differential unknowns frozen: a simplified Newton on the algebraic
/// rows, with the reinit matrix factored once and refactored only when
/// the iteration slows down.  No mode switching (that is `restart`'s).
/// When that fails (a matrix from the far side of a kink of phi: the
/// simplified Newton oscillates across a load's constant-power /
/// constant-impedance break with a growing residual),
/// `robust_algebraic_newton` restarts from the sample, same tolerance; a
/// stall there is a `k_no_algebraic_solution` error (`collapse()`).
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
  /// Samples the simplified Newton missed and the robust one projected.
  [[nodiscard]] long rescues() const noexcept { return m_rescues_; }
  /// The diagnosis of the last projection that found no solution.
  [[nodiscard]] const std::optional<AlgebraicCollapse>& collapse()
      const noexcept
  {
    return m_collapse_;
  }
  /// `DaeLinearSolver::set_threshold_fallback`, read by the next `setup`.
  void set_threshold_fallback(bool on) noexcept
  {
    m_lu_.set_threshold_fallback(on);
  }

private:
  DaeProblem* m_problem_ {nullptr};
  DaeLinearSolver m_lu_ {};
  bool m_factored_ {false};
  double m_tol_ {1e-10};
  SolverStats m_stats_ {};
  long m_rescues_ {0};
  std::optional<AlgebraicCollapse> m_collapse_ {};
  std::vector<double> m_phi_ {}, m_rhs_ {}, m_dz_ {}, m_values_ {}, m_start_ {};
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
/// with a reference sign s_i: the side where its device's current mode
/// holds when the device declares it (`DaeDevice::root_hold_sign`, with
/// `hold`); else its far-side sign at the root just located when the
/// device declares it continuous, `DaeDevice::root_continuous`; else its
/// sign at the restart.  The solver sees g_i + s_i·tol_i, which keeps
/// s_i's sign while g_i stays inside the band.  A root without a declared
/// hold sign whose device switched mode since the previous restart
/// (`root_generation` changed: the function may have been redefined) is
/// never masked; one with a hold sign is (its sign is the new mode's, so
/// a function identically 0 on its surface cannot chatter).  A real reverse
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
  /// `t` (`note_hit`) are the references; otherwise g's own signs.  With
  /// `hold` (`DaeOptions::root_hold`), a declared hold sign comes first.
  void arm(const DaeProblem& problem,
           double rel_tol,
           double t,
           std::span<double> g,
           bool hold = true);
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

/// `locate_root`, then the hit's state: with `projector` (the
/// `EventState::consistent` path) the algebraic unknowns at the located
/// time are projected onto phi_alg = 0; when the root function k of the
/// hit has not crossed there (same sign as g0[k], the interpolant's
/// algebraic error placed the crossing early), the crossing is located
/// again on projected states in [that time, t1] (`g1` is a converged
/// step end, consistent).  A projection that fails leaves that point on
/// the interpolant.  `z_hit` gets the state at the hit; `scratch.g` the
/// raw root functions there (for `RootRearm::note_hit`) and `also` is
/// re-read on that state.  Without a projector: `locate_root` and the
/// interpolant, as before.
[[nodiscard]] std::optional<RootHit> locate_event(const DaeProblem& problem,
                                                  const Interpolant& interp,
                                                  AlgebraicProjector* projector,
                                                  double t0,
                                                  std::span<const double> g0,
                                                  double t1,
                                                  std::span<const double> g1,
                                                  double ttol,
                                                  RootScratch& scratch,
                                                  std::span<double> z_hit);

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
  /// Neither copyable nor movable (so no integrator is): the LUs of an
  /// integrator keep a raw pointer to its `SolverStats::lu`
  /// (`DaeLinearSolver::set_tally`), valid only while the integrator
  /// stays where it was set up (test_lu_stabilization static_asserts it).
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
  /// After `advance` stopped at a root that changed neither the equations
  /// nor the state: go on with the step that contains it instead of a
  /// `reinit`.  The root functions are read again (a relay's logic may
  /// have changed them) and the next `advance` first finishes that step,
  /// where a second root is found.  false: not supported, `reinit`.
  [[nodiscard]] virtual bool continue_after_root() { return false; }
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

  // ---- a segment shared by several runs (Simulation::run) -------------
  /// Why the steps taken so far would still show after the next `reinit`
  /// (which drops the step history); empty: they would not, so a run that
  /// starts at the end of those steps (`resume`) gives the same bits as
  /// one that took them.  Default: the integrator does not say.
  [[nodiscard]] virtual std::string history_past_reinit() const
  {
    return std::format("integrator '{}' does not share segments", name());
  }
  /// Stand at (t, z) with the statistics of the run that got there; only
  /// `reinit` may follow.  Called when `history_past_reinit` was empty.
  virtual void resume(double /*t*/,
                      std::span<const double> /*z*/,
                      const SolverStats& /*stats*/)
  {
    throw std::logic_error(
        std::format("integrator '{}' does not share segments", name()));
  }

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
