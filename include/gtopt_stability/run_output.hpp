// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      run_output.hpp
 * @brief     Machine-readable summary of one run (`gtopt_stab --report`)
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

/// Wall time of the phases of one `gtopt_stab` run [s]: reading the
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
  /// Same crossing reported twice (sum of `RunReport::root_duplicates`)
  Int root_duplicates {0};
  Array<BusPointOut> buses {};
  Array<GeneratorPointOut> generators {};
  Array<RootEventOut> root_events {};
  /// Limit invariant: devices beyond their limits (empty: none)
  Array<LimitViolationOut> limit_violations {};
  std::optional<RunPhases> phases {};  ///< set by the standalone driver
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

/// Write `run_output_json(out)` to `path`.
[[nodiscard]] std::expected<void, std::string> write_run_output(
    const std::filesystem::path& path, const RunOutput& out);

}  // namespace gtopt::stab
