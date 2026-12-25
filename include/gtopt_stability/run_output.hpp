// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      run_output.hpp
 * @brief     Machine-readable summary of one run (`gtopt_dyn --report`)
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * The integrator statistics, the initial residual and the AC operating
 * point of the load flow (bus |V| and angle, generator P and Q in MW /
 * MVAr) and the wall time per phase, written as JSON through daw_json_link so a
 * GUI or a script does not have to scrape the console line.
 */

#pragma once

#include <expected>
#include <filesystem>
#include <optional>
#include <string>

#include <gtopt_stability/network.hpp>
#include <gtopt_stability/simulation.hpp>

namespace gtopt::stab
{

struct BusPointOut
{
  Uid uid {unknown_uid};
  Name name {};
  Name type {};  ///< "slack" | "pv" | "pq" (as given; "" when unset)
  Real vm {0.0};  ///< |V| [p.u.]
  Real va_deg {0.0};  ///< angle [deg]
};

struct GeneratorPointOut
{
  Uid uid {unknown_uid};
  Name name {};
  Uid bus {unknown_uid};
  Real p_mw {0.0};
  Real q_mvar {0.0};
};

/// Mode events of one root function of one device (only roots that
/// crossed; most frequent first).
/// A device beyond its limits at some accepted steps
/// (RunReport::limit_violations; should never appear).
struct LimitViolationOut
{
  Name device {};
  Name model {};
  Int count {0};
  Real max_overshoot {0.0};  ///< relative
};

struct RootEventOut
{
  Name device {};
  Name model {};
  Int root {0};  ///< the device's local root index
  Int count {0};
  Int duplicates {0};  ///< `RunReport::root_duplicates`
};

/// Wall time of the phases of one `gtopt_dyn` run [s]: reading the
/// case files, building the DAE and its consistent initial point
/// (load flow included), integrating (`Simulation::run`: switching,
/// restarts and the output projection included), and writing the
/// trajectory and protection outputs (the report itself excluded).
struct RunPhases
{
  Real load_s {0.0};
  Real build_s {0.0};
  Real integrate_s {0.0};
  Real write_s {0.0};
};

/// Condition estimates of the integrator's Newton matrices
/// (`DaeOptions::newton_condest`, `SolverStats::condition`): kappa_1 of
/// the matrix the LU factored, M = (alpha/h)·dF/dz' + dF/dz.
struct NewtonConditionOut
{
  Int estimates {0};
  Int failures {0};  ///< factorizations without an estimate
  Int solves {0};  ///< LU solves of the estimates (M and M^T)
  Real kappa_min {0.0};
  /// within a factor 10^0.1 (a log histogram of 10 bins per decade)
  Real kappa_median {0.0};
  Real kappa_max {0.0};
  Real t_kappa_max {0.0};  ///< [s]
  Name event_kappa_max {};  ///< "jacobian", "alpha", "window", ...
  /// the matrix measured: "M" (unscaled), "Dr*M" (--lu-scaling row),
  /// "Dr*M*W" (weights), "R*M*S" (--var-scaling nominal: the scaled
  /// matrix of z̃ = z/s)
  Name matrix {};
};

/// The Newton linear solves of the integrator: FGMRES
/// (`--newton-krylov`) and the stabilized LU (`--lu-refine`,
/// `--lu-pivot-perturbation`, `--lu-block-pivots`; the growth of the
/// gtopt-lu factors always).  Bench numbers.
struct NewtonLinearOut
{
  Int factors {0};  ///< integrator factors seen
  Real lu_growth_max {-1.0};  ///< max|U| / max|A|, largest (-1: none)
  Real lu_growth_last {-1.0};  ///< of the last factor (-1: none)
  Int lu_perturbations {0};  ///< perturbed pivots
  Int lu_perturbed_factors {0};
  Int lu_block_pivots {0};  ///< 2x2 pivots taken
  Int lu_refined_solves {0};
  Int lu_refine_steps {0};
  Int lu_refine_steps_max {0};
  Real lu_berr_initial_max {-1.0};  ///< before refinement (-1: none)
  Real lu_berr_max {-1.0};  ///< after refinement (-1: none)
  Int krylov_solves {0};
  Int krylov_iters {0};
  Int krylov_max_iters {0};
  Int krylov_unconverged {0};
  Real krylov_max_residual {0.0};
};

/// σ_min(∂g/∂y) along the run (`SimulationOptions::sigma_min_trajectory`,
/// the Löf voltage stability index): t = 0 and every output sample.
struct SigmaMinOut
{
  Int samples {0};
  Int failures {0};  ///< samples whose estimate failed
  Real sigma_min_min {0.0};  ///< the smallest σ_min [p.u.]
  Real t_min {0.0};  ///< its time [s]
  Name var_min {};  ///< its critical unknown
  Real sigma_min_first {0.0};  ///< at t = 0
  Real sigma_min_last {0.0};
  std::vector<Real> t {};  ///< [s]
  std::vector<Real> sigma_min {};  ///< [p.u.]
  std::vector<Real> sigma_max {};  ///< [p.u.]
};

struct RunOutput
{
  Name solver {};
  Name linear_backend {};
  Real t_end {0.0};
  Real wall_seconds {0.0};
  Real init_residual {0.0};
  Int unknowns {0};
  Int load_flow_iterations {0};
  Real load_flow_mismatch {0.0};  ///< max injection mismatch [p.u.]
  Real load_flow_tolerance {0.0};  ///< tolerance met (target or fallback)
  /// the start that won (given | flat | shifted | dc; the island of the
  /// reported mismatch)
  Name load_flow_start {};
  /// max |V - V_op| [p.u.] when the case gives the operating point's V
  Real load_flow_dv_operating_point {0.0};
  Int steps {0};
  Int rejected_error {0};
  Int rejected_newton {0};
  Int newton_iters {0};
  Int jac_evals {0};
  Int factorizations {0};
  Int roots {0};
  Int scheduled_events {0};
  Int mode_events {0};
  Int reinits {0};
  /// Rounds of them that the kept LU factors did not solve
  /// (`RunReport::reinit_fallbacks`)
  Int reinit_fallbacks {0};
  /// Mode events without a restart (`RunReport::continued_roots`)
  Int continued_roots {0};
  /// Same crossing reported twice (sum of `RunReport::root_duplicates`)
  Int root_duplicates {0};
  /// Relay stage pickups and resets in the switching log (`pickup` /
  /// `reset`): a reset is a pickup that did not trip, so a large count
  /// is chatter about a threshold (docs/protections.md §3, histéresis)
  Int relay_pickups {0};
  Int relay_resets {0};
  Array<BusPointOut> buses {};
  Array<GeneratorPointOut> generators {};
  Array<RootEventOut> root_events {};
  /// Limit invariant: devices beyond their limits (empty: none)
  Array<LimitViolationOut> limit_violations {};
  std::optional<RunPhases> phases {};  ///< set by the standalone driver
  /// Simulated time [s] at which a stop request (SIGTERM / SIGINT, gtopt's
  /// `ProcessControl`) ended the run before `t_end`; unset: ran to the end
  std::optional<Real> t_stopped {};
  /// `--newton-condest 1` only (null otherwise)
  std::optional<NewtonConditionOut> newton_condition {};
  /// `--collapse-sigma-min 1` only (null otherwise)
  std::optional<SigmaMinOut> sigma_min {};
  /// set when the integrator factored (the growth) or ran FGMRES
  std::optional<NewtonLinearOut> newton_linear {};
};

/// Collect the summary of a finished run.
[[nodiscard]] RunOutput make_run_output(const NetworkCase& nc,
                                        const Simulation& sim,
                                        const SimulationOptions& opts,
                                        const RunReport& rep);

/// Mode events per (device, local root) of a run, most frequent first
/// (`RunReport::root_hits` through `DaeProblem::root_owner`).
[[nodiscard]] Array<RootEventOut> root_event_counts(const DaeProblem& problem,
                                                    const RunReport& rep);

/// `out` as pretty JSON.
[[nodiscard]] std::string run_output_json(const RunOutput& out);

/// Write `run_output_json(out)` to `path` atomically (gtopt's
/// `write_file_atomic`: a temporary in the same directory, renamed over
/// `path` only when complete; a failed write leaves no partial file).
[[nodiscard]] std::expected<void, std::string> write_run_output(
    const std::filesystem::path& path, const RunOutput& out);

}  // namespace gtopt::stab
