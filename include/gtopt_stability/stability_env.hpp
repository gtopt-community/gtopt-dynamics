// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      stability_env.hpp
 * @brief     Reusable simulator for the stability oracle (step 8)
 * @date      2026-12-07
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * `StabilityEnv` (docs/stability-env.md rev 2) keeps a case and its
 * built DAE, takes the operating point through bulk setters, and answers
 * "is this point stable under these contingencies, and by how much?"
 * with signed margins in the criterion's unit (oracle mode: no
 * trajectory).
 *
 * Lifetime: `build` (topology) → `set_*` (operating point) →
 * `initialize` → `solve` over a contingency list, any number of times.
 * `solve` re-runs the built simulation from its initial point for each
 * contingency (`Simulation::reset`: nothing is rebuilt), so the result
 * of a query never depends on the queries before it (§2.1).  A new
 * operating point is rebound into the built DAE in `initialize`
 * (`Simulation::rebind`), or rebuilds it when the system changed.
 *
 * Inputs: the structs (in process) or the case's file sets (network and
 * dynamic, each merged by uid).  Outputs (§3): the signed margins, the
 * optional critical clearing time and finite-difference gradients.  The
 * C table of the plugin (`oracle_plugin.hpp`, gtopt's oracle_plugin.h)
 * wraps this class.
 */

#pragma once

#include <array>
#include <complex>
#include <cstdint>
#include <expected>
#include <filesystem>
#include <limits>
#include <memory>
#include <numbers>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include <gtopt/resource_pool.hpp>
#include <gtopt_stability/dynamic.hpp>
#include <gtopt_stability/network.hpp>
#include <gtopt_stability/simulation.hpp>
#include <gtopt_stability/verdict.hpp>

namespace gtopt::stab
{

/// Error codes, the same values as the C table's `gtopt_oracle_status`
/// (docs/stability-env.md §6).
enum class EnvStatus : std::uint8_t
{
  ok = 0,
  abi = 1,  ///< table version mismatch (C plugin)
  input = 2,  ///< unreadable or invalid case / arguments
  lookup = 3,  ///< unknown uid
  index = 4,  ///< index out of range
  load_flow = 5,  ///< the point cannot be repaired
  init = 6,  ///< device initialisation
  solve = 7,  ///< the integrator does not advance
  state = 8,  ///< call out of order
  memory = 9,
  internal = 10,
};

[[nodiscard]] std::string_view env_status_name(EnvStatus s) noexcept;

struct EnvError
{
  EnvStatus code {EnvStatus::internal};
  std::string message {};
};

/// The start of a point's load flow in an environment.
enum class LoadFlowStart : std::uint8_t
{
  /// The converged voltages of the env's first point, for every later
  /// point (and every rebuild): deterministic and order-independent --
  /// a point gives the same result whatever the env saw before (a pool
  /// of envs reproduces); = a fresh build started there, bit for bit.
  reference,
  /// The build's own start (the case's vm / va, else the shifted start):
  /// = a fresh build of the point, bit for bit.
  cold,
  /// The previous point's voltages: fewest iterations, but the result
  /// depends on the order the env saw the points (opt-in).
  previous,
};

/// The start every point's load flow takes (LoadFlowStart::reference).
struct LoadFlowReference
{
  std::vector<std::complex<double>> v {};  ///< by bus index [p.u.]
  /// The tolerance the reference point met: a point's target is not
  /// below it (LoadFlowOptions::tolerance; the fallback stays).
  double tolerance {0.0};
};

struct EnvOptions
{
  BuildOptions build {};
  /// A new point rebinds the built DAE (`Simulation::rebind`: no
  /// reallocation, same Jacobian pattern and symbolic LU) and rebuilds
  /// only when the system changed; false: every new point rebuilds
  /// (the step-8 behaviour).  Both give bit-identical results.
  bool rebind {true};
  /// Where every point's load flow starts (LoadFlowStart).
  LoadFlowStart load_flow_start {LoadFlowStart::reference};
  /// LoadFlowStart::reference: the reference (another env's
  /// `load_flow_reference()`), for every point including the first.
  /// Empty: the first point's converged load flow.
  LoadFlowReference load_flow_reference {};
};

/// Thresholds of the margins (docs/stability-env.md §3.1).
struct Criteria
{
  double angle_spread_rad {std::numbers::pi};  ///< max δ_i − min δ_i
  /// Frequency nadir [Hz]; unset: f_base − 1.2 (48.8 / 58.8 Hz).
  std::optional<double> nadir_hz {};
  double rocof_hz_s {2.0};
  double rocof_window_s {0.1};  ///< COI frequency difference window
  double voltage_pu {0.8};
  /// The voltage margin counts from the last event + this [s].
  double voltage_recovery_s {1.0};
};

/// Early stop (§3.2).  With `on`, a run ends at a loss of synchronism:
/// the verdict is then fixed (insecure), the margins are those up to that
/// instant.  With `settled` too, it also ends once the angle spread, the
/// frequency drop and the lowest voltage decay over the last window and,
/// extrapolating that decay, none passes the extreme it already set (with
/// `OracleOptions::verdict_only`, its threshold).  That is an
/// extrapolation, not a proof: a slow second swing can still set a
/// smaller margin, so it is only for a caller that asks for it, and
/// `OracleStats::stopped_settled` counts the runs it ended.
struct EarlyStop
{
  bool on {true};
  /// Also end the runs that look settled (approximate; needs `on`).
  bool settled {false};
  /// Loss of synchronism: the angle margin is negative for good.
  double angle_spread_rad {std::numbers::pi};
  /// Every island's COI frequency within this band over the window ...
  double frequency_band_hz {0.2};
  /// ... whose two halves give the decay of every signal [s].
  double damping_window_s {2.0};
};

/// Critical clearing time (§3.1, optional): bisection on the duration of
/// every contingency's fault.  A contingency qualifies when it has a
/// `bus_fault` and a later `clear_fault` of the same bus; its clearing
/// events are those at the `clear_fault` time (the clear and the line
/// trips that isolate the fault), moved together.  The verdict of a
/// trial is transient stability: the angle margin >= 0.
struct CriticalClearing
{
  bool on {false};
  double t_max {1.0};  ///< longest fault duration searched [s]
  double tol {1e-3};  ///< bisection tolerance [s]
};

/// Which margins an operation computes.
struct MarginMask
{
  bool angle {true};
  bool nadir {true};
  bool rocof {true};
  bool voltage {true};

  [[nodiscard]] constexpr bool any() const noexcept
  {
    return angle || nadir || rocof || voltage;
  }
  [[nodiscard]] constexpr std::array<bool, 4> array() const noexcept
  {
    return {angle, nadir, rocof, voltage};
  }
};

/// Gradients of the margins by finite differences (§3.1, first
/// version): d margin / d p_g with p_g + dp [p.u.] and d margin / d
/// state_g = margin(out of service) - margin(in service), each on the
/// contingency that sets the margin.  A perturbed point that does not
/// initialise is the solve's error.
///
/// Each generator costs one new point per non-empty mask, and on it one
/// integration per distinct contingency that sets a requested margin:
/// only what the masks ask for is computed (the rest stays NaN), and an
/// outage nobody asked for cannot fail the solve.
///
/// `dp` against the integrator's tolerance: the step sequence of the
/// perturbed run differs, so the quotient carries about (margin error at
/// `rtol`) / dp.  At rtol 1e-4 and dp 1e-3 that error can exceed the
/// gradient; use rtol <= 1e-6 or a larger dp (docs/stability-env.md
/// §3.1).
struct Gradients
{
  bool on {false};
  double dp {1e-3};  ///< [p.u. of the system base]
  std::vector<int> gens {};  ///< generator indices (lookup_generator)
  MarginMask injection {};  ///< the d margin / d p_g wanted
  MarginMask state {};  ///< the d margin / d state_g wanted
};

struct OracleOptions
{
  Criteria criteria {};
  EarlyStop stop {};
  CriticalClearing cct {};
  Gradients gradients {};
  /// Only "secure or not" is wanted: a run ends at its first violated
  /// criterion and the list at its first violated contingency.  `stable`
  /// and `verdict` are those of the full solve; the margins of an
  /// insecure answer are upper bounds (`OracleResult::complete` false).
  /// Not with `cct` or `gradients` (EnvStatus::input).
  bool verdict_only {false};
  /// The order the contingencies run in: a permutation of the list's
  /// indices (e.g. `critical_first` of a nearby point's result), empty:
  /// the list's.  A complete result does not depend on it; with
  /// `verdict_only` it decides which violated contingency is found.
  std::vector<int> order {};
  double t_end {10.0};  ///< [s]
  std::string solver {"bdf"};
  DaeOptions dae {};
  /// The work bound of each run (work_limit.hpp).  A run that reaches it
  /// is not evaluated: it does not end the solve and is never a pass.
  WorkLimit work {};
};

/// A signed margin: positive = met, negative = violated, in `unit`;
/// infinite when no run measured it (`verdict` = not_evaluated).
struct Margin
{
  double value {std::numeric_limits<double>::infinity()};
  std::string_view unit {};
  int contingency {-1};  ///< the one that sets it (index in the list)
  /// machines (angle: max, min), island (nadir, rocof: its machine of
  /// lowest index), bus (voltage)
  std::array<Uid, 2> where {unknown_uid, unknown_uid};
  double t {0.0};  ///< when it is reached [s]
  /// Over every contingency: not_evaluated when some run did not measure
  /// the criterion (it ended before the criterion's window, no machine),
  /// also with a finite `value` from the others.
  Verdict verdict {Verdict::not_evaluated};
};

struct OracleStats
{
  long steps {0};
  long newton_iters {0};
  long factorizations {0};
  long mode_events {0};
  double t_final {0.0};  ///< the latest end time of the runs [s]
  int stopped_early {0};  ///< runs ended by `EarlyStop` / `verdict_only`
  int stopped_settled {0};  ///< of them, those ended as settled
  long runs {0};  ///< integrations (contingencies, CCT trials, gradients)
  /// Runs that ended in a voltage collapse (`Simulation::last_collapse`:
  /// no algebraic solution near the trajectory); each counts as an
  /// insecure outcome, not an error (`OracleResult::voltage`).
  int collapses {0};
  /// Runs that reached `OracleOptions::work`: not evaluated.
  int work_limits {0};
  /// The numeric workspace of one integration (§4): Jacobian values and
  /// dphi/dz copy, LU factors, BDF history, z / z' / residual /
  /// temporaries [bytes]
  std::size_t numeric_bytes {0};
};

/// Why a result is insecure: the first of these that holds, in this
/// order (a collapse ends its run, so it comes first).
enum class InsecureCause : std::uint8_t
{
  none,  ///< stable
  voltage_collapse,  ///< no algebraic solution near a trajectory
  loss_of_synchronism,  ///< angle margin < 0
  voltage,  ///< voltage margin < 0 (a recovered trajectory)
  frequency_nadir,  ///< nadir margin < 0
  rocof,  ///< RoCoF margin < 0
  cct,  ///< CCT margin < 0
  /// no algebraic solution, but the lowest bus is a converter terminal
  /// driven to zero (CollapseKind::ibr_terminal_zero): a model or data
  /// fault of that converter, not a collapse of the system
  ibr_terminal_zero,
  /// no algebraic solution, the lowest bus outside the main island
  /// (CollapseKind::islanded_bus)
  islanded_bus,
  /// nothing measured is violated, but some criterion was not measured
  /// (`OracleResult::not_evaluated`): not known to be secure
  not_evaluated,
};

/// "none", "voltage_collapse", "loss_of_synchronism", "voltage",
/// "frequency_nadir", "rocof", "cct", "ibr_terminal_zero",
/// "islanded_bus", "not_evaluated".
[[nodiscard]] std::string_view insecure_cause_name(InsecureCause c) noexcept;

/// The voltage collapse of one contingency (`Simulation::last_collapse`).
struct CollapseInfo
{
  int contingency {-1};  ///< index in the solve list
  double t {0.0};  ///< the last consistent point before the collapse [s]
  Uid bus {unknown_uid};  ///< the bus of the worst algebraic row
  std::string bus_name {};
  double vm {0.0};  ///< its |V| there [p.u.]
  Uid vmin_bus {unknown_uid};  ///< the bus of lowest |V|
  double vmin {0.0};  ///< [p.u.]
  /// what the stall is (`AlgebraicCollapse::kind`)
  CollapseKind kind {CollapseKind::voltage_collapse};
  /// ibr_terminal_zero: the converter at `vmin_bus` ("<model> '<name>'")
  std::string device {};
  /// σ_min(∂g/∂y) at the stall [p.u.] (`AlgebraicCollapse::sigma_min`;
  /// -1: not computed) and what it says: near_singular (a fold of the
  /// algebraic equations, physical) or regular (a non-smooth fold or a
  /// numerical failure)
  double sigma_min {-1.0};
  CollapseEvidence evidence {CollapseEvidence::unknown};
};

/// A criterion some run did not measure.
struct NotEvaluated
{
  int contingency {-1};  ///< index in the solve list
  std::string_view criterion {};  ///< angle_spread | nadir | rocof | ...
  /// Why the run has no answer (`WorkLimitHit`, with the device and the
  /// instant); empty when it ran to its end without that measure.
  std::string reason {};
};

/// One contingency of a solve: its own margins (`contingency` = the
/// index in the list in each of them).
struct ContingencyResult
{
  int contingency {-1};  ///< index in the solve list
  /// false: skipped (`OracleOptions::verdict_only`, a violation before
  /// it); nothing below is then meaningful
  bool run {false};
  Verdict verdict {Verdict::not_evaluated};
  Margin angle {.unit = "rad"};
  Margin nadir {.unit = "Hz"};
  Margin rocof {.unit = "Hz/s"};
  Margin voltage {.unit = "p.u."};
  std::optional<Margin> cct {};
  InsecureCause cause {InsecureCause::none};
  /// The smallest measured margin over its criterion's scale (the
  /// allowed angle, frequency drop and RoCoF, the voltage threshold):
  /// dimensionless, < 0 violated, only to rank contingencies.
  double severity {std::numeric_limits<double>::infinity()};
};

/// The contingencies most critical first: those that ran by increasing
/// `severity` (ties: by index), then those that did not run, by index.
/// For `OracleOptions::order` at a nearby point.
[[nodiscard]] std::vector<int> critical_first(
    std::span<const ContingencyResult> results);

struct OracleResult
{
  /// Every criterion measured and met, in every contingency
  /// (`verdict` == pass).
  bool stable {false};
  Verdict verdict {Verdict::not_evaluated};  ///< of all the margins
  Margin angle {.unit = "rad"};
  Margin nadir {.unit = "Hz"};
  Margin rocof {.unit = "Hz/s"};
  Margin voltage {.unit = "p.u."};
  /// CCT − clearing time [s] (CriticalClearing::on and a qualifying
  /// contingency); `where` = {faulted bus, unknown} (a line_fault:
  /// {unknown, faulted line}), `t` = the CCT [s]
  std::optional<Margin> cct {};
  double shed_mw {0.0};  ///< the largest over the contingencies [MW]
  double tripped_mw {0.0};  ///< generation lost, the largest [MW]
  /// Gradients::on: one value per Gradients::gens entry [unit / p.u.]
  std::vector<double> d_angle_dp {}, d_nadir_dp {}, d_rocof_dp {},
      d_voltage_dp {};
  /// margin(out of service) − margin(in service) [unit]
  std::vector<double> d_angle_dst {}, d_nadir_dst {}, d_rocof_dst {},
      d_voltage_dst {};
  OracleStats stats {};
  /// Why it is insecure (`none` when stable); with a collapse, the one
  /// of the lowest contingency index (`stats.collapses` counts them all).
  InsecureCause cause {InsecureCause::none};
  std::optional<CollapseInfo> collapse {};
  /// The first criterion a run did not measure (after a violation that
  /// ends its run there may be one too: `cause` names the violation).
  std::optional<NotEvaluated> not_evaluated {};
  /// Every contingency, by its index in the list (one entry for an empty
  /// list: the case's own events).
  std::vector<ContingencyResult> contingencies {};
  /// false: `OracleOptions::verdict_only` ended a run or the list, so
  /// the margins are upper bounds of the full solve's.
  bool complete {true};
};

/// The insecurity of @p r as a compact JSON object (daw_json_link,
/// json/json_oracle_detail.hpp), the detail the C ABI writes into
/// `solve`'s `err` buffer on an insecure GTOPT_ORACLE_OK; "" when stable.
/// A collapse: `OracleDetailCollapse` {cause = "voltage_collapse",
/// contingency, t, bus, vm, vmin_bus, vmin, collapses}; another cause:
/// `OracleDetailMargin` {cause, contingency, margin, t, uid_a, uid_b} of
/// the margin the cause names; not_evaluated: `OracleDetailNotEvaluated`
/// {cause, contingency, criterion}.
[[nodiscard]] std::string insecure_detail(const OracleResult& r);
/// `{"cause": "<insecure_cause_name>"}` alone (`OracleDetailCause`), the
/// fallback when the full object does not fit a buffer; "" when stable.
[[nodiscard]] std::string insecure_detail_cause(const OracleResult& r);

/// One contingency: events added to the case's (times in s).
using Contingency = std::vector<Event>;

struct InitReport
{
  bool rebuilt {false};  ///< the DAE was built (new point)
  bool rebound {false};  ///< the new point was rebound into the DAE
  /// why a rebind fell back to a build (empty: it did not)
  std::string rebind_refusal {};
  int load_flow_iterations {0};
  double load_flow_mismatch {0.0};  ///< [p.u.]
  double dv_operating_point {0.0};  ///< max |V − V_op| [p.u.]
  double init_residual {0.0};
};

/// A whole operating point (system p.u.), by element index: every
/// element has its value, so nothing of the previous point survives.
/// An element whose variable the caller's model dropped is an explicit
/// zero, and whether that unit is synchronised is an explicit
/// `in_service`: 0 MW in service (inertia, voltage control and governor
/// stay) is another system than out of service.
struct OperatingPoint
{
  std::span<const double> gen_p {};  ///< every generator [p.u.]
  std::span<const double> gen_q {};
  std::span<const std::uint8_t> gen_in_service {};
  std::span<const double> demand_p {};  ///< every demand, consumed [p.u.]
  std::span<const double> demand_q {};
  std::span<const std::uint8_t> demand_in_service {};
  std::span<const std::uint8_t> branch_in_service {};
  /// Every bus [p.u.], or empty: the point carries no voltages (those of
  /// an earlier point or of the case are dropped, not kept).
  std::span<const std::complex<double>> bus_v {};
};

struct SnapshotHandle
{
  int slot {-1};
};

class StabilityEnv
{
public:
  StabilityEnv(const StabilityEnv&) = delete;
  StabilityEnv& operator=(const StabilityEnv&) = delete;
  StabilityEnv(StabilityEnv&&) = delete;
  StabilityEnv& operator=(StabilityEnv&&) = delete;
  ~StabilityEnv();

  /// In-process path: the structs already read (and merged by uid).
  [[nodiscard]] static std::expected<std::unique_ptr<StabilityEnv>, EnvError>
  build(const NetworkCase& nc,
        const DynamicSystem& dyn,
        const EnvOptions& opts = {});

  /// File path: the case's network files and dynamic files, each set
  /// merged by uid (case_files.hpp, gtopt::merge_by_uid).  An unreadable
  /// or invalid set is EnvStatus::input.
  [[nodiscard]] static std::expected<std::unique_ptr<StabilityEnv>, EnvError>
  build(std::span<const std::filesystem::path> network_files,
        std::span<const std::filesystem::path> dynamic_files,
        const EnvOptions& opts = {});

  // ---- identity: uid -> index, resolved once ------------------------
  [[nodiscard]] std::optional<int> lookup_bus(Uid uid) const;
  [[nodiscard]] std::optional<int> lookup_generator(Uid uid) const;
  [[nodiscard]] std::optional<int> lookup_demand(Uid uid) const;
  [[nodiscard]] std::optional<int> lookup_branch(Uid uid) const;

  // ---- operating point (system p.u.), in bulk -----------------------
  /// The whole point at once: the setter for repeated queries.  Each
  /// vector has the size of its element array (an empty or shorter one
  /// is EnvStatus::input, never "unchanged") and finite values; nothing
  /// changes on an error.
  [[nodiscard]] std::expected<void, EnvError> set_operating_point(
      const OperatingPoint& point);

  // The four setters below are partial: an element that is not listed
  // keeps the value of the env's current point (the case's or an earlier
  // query's), and so does the service state with an empty `in_service`.
  // A caller that means "zero" must say zero.
  /// p, q [p.u.]; `in_service` may be empty (unchanged).  An
  /// out-of-service unit is in the load flow at 0 and tripped at t = 0.
  [[nodiscard]] std::expected<void, EnvError> set_generators(
      std::span<const int> idx,
      std::span<const double> p,
      std::span<const double> q,
      std::span<const std::uint8_t> in_service = {});
  /// p, q consumed [p.u.]; out of service = 0.
  [[nodiscard]] std::expected<void, EnvError> set_demands(
      std::span<const int> idx,
      std::span<const double> p,
      std::span<const double> q,
      std::span<const std::uint8_t> in_service = {});
  /// The operating point's V [p.u.] (the load flow starts there).
  [[nodiscard]] std::expected<void, EnvError> set_bus_voltages(
      std::span<const int> idx, std::span<const std::complex<double>> v);
  [[nodiscard]] std::expected<void, EnvError> set_branch_status(
      std::span<const int> idx, std::span<const std::uint8_t> in_service);

  /// Load flow and device initialisation, always from the point
  /// received (deterministic).
  [[nodiscard]] std::expected<InitReport, EnvError> initialize();

  /// Where every point's load flow starts (LoadFlowStart::reference;
  /// empty in the other modes).
  [[nodiscard]] const LoadFlowReference& load_flow_reference() const noexcept
  {
    return m_reference_;
  }

  // ---- contingencies on one point -----------------------------------
  /// Saves the operating point (any number of slots).
  [[nodiscard]] SnapshotHandle snapshot();
  /// Back to the snapshot's point, initialised (as after `initialize`).
  [[nodiscard]] std::expected<void, EnvError> restore(SnapshotHandle h);
  void release(SnapshotHandle h);

  /// The minimum of each margin over the contingencies (each run from
  /// the initial point); an empty list runs the case's own events.  An
  /// event naming an unknown element is EnvStatus::lookup, an unknown
  /// type or a missing target EnvStatus::input (checked before any run);
  /// so is an event of the case or of a contingency at or after
  /// `opts.t_end` (check_event_horizon), and a CCT search whose longest
  /// clearing is.
  [[nodiscard]] std::expected<OracleResult, EnvError> solve(
      std::span<const Contingency> list, const OracleOptions& opts = {});

  /// The sampled trajectory of one contingency from the current point,
  /// on the built simulation (nothing is rebuilt): `so.t_end`, `so.solver`
  /// and `so.dae` as for `solve`; `on_step` / `stop` are the caller's.
  /// The env stays initialised at its point.
  [[nodiscard]] std::expected<Trajectory, EnvError> trajectory(
      const Contingency& c, SimulationOptions so);

  /// The numeric workspace of one integration [bytes] (§4; the LU fill
  /// of the last run, the Jacobian's nnz before any run).
  [[nodiscard]] std::size_t workspace_bytes() const noexcept;

  [[nodiscard]] std::size_t num_generators() const noexcept
  {
    return m_point_.net.generator_array.size();
  }

  /// The system base [MVA] (the setters take p.u. of it).
  [[nodiscard]] double sbase() const noexcept
  {
    return m_point_.net.options.sbase();
  }

  /// The built simulation (tests, diagnostics); nullptr before the
  /// first `initialize`.
  [[nodiscard]] const Simulation* simulation() const noexcept
  {
    return m_sim_.get();
  }
  [[nodiscard]] bool initialized() const noexcept { return m_initialized_; }

private:
  StabilityEnv() = default;
  [[nodiscard]] static std::expected<void, EnvError> check(
      std::span<const int> idx, std::size_t n, std::size_t size);
  /// The point's case into `nc` (assigned: its buffers are reused).
  void point_case(NetworkCase& nc) const;
  [[nodiscard]] std::expected<OracleResult, EnvError> run_one(
      int index, const Contingency& c, const OracleOptions& opts);
  /// The order of `opts` checked, or 0 .. n-1.
  [[nodiscard]] static std::expected<std::vector<int>, EnvError> run_order(
      const OracleOptions& opts, int n);
  [[nodiscard]] std::expected<void, EnvError> check_events(
      std::span<const Contingency> list, double t_end) const;
  /// CCT of contingency @p k (nullopt: it has no fault and clearing).
  [[nodiscard]] std::expected<std::optional<Margin>, EnvError>
  critical_clearing(int k, const Contingency& c, const OracleOptions& opts);
  /// Finite-difference gradients into @p out.  A perturbed point that
  /// cannot be initialised (its load flow, a device) is the error of
  /// that stage, naming the generator and the perturbation; the env is
  /// back at its operating point either way.
  [[nodiscard]] std::expected<void, EnvError> gradients(
      std::span<const Contingency> list,
      const OracleOptions& opts,
      OracleResult& out);

  struct Point
  {
    NetworkCase net {};
    std::vector<std::uint8_t> gen_out {};
    std::vector<std::uint8_t> demand_out {};
    long version {0};
  };

  DynamicSystem m_dyn_ {};
  EnvOptions m_opts_ {};
  LoadFlowReference m_reference_ {};  ///< see EnvOptions
  BuildOptions m_start_build_ {};  ///< m_opts_.build + a start (scratch)
  Point m_point_ {};
  /// point_case's scratch: kept so a point reuses its strings / arrays
  NetworkCase m_point_case_ {};
  long m_next_version_ {1};
  long m_built_version_ {-1};
  std::unique_ptr<Simulation> m_sim_ {};
  bool m_initialized_ {false};
  std::vector<std::optional<Point>> m_snapshots_ {};
  /// run_one's scratch (kept: a run reuses its capacity)
  Contingency m_events_ {};
  std::size_t m_lu_fill_ {0};  ///< LU nnz(L+U) of the last run
  long m_cct_runs_ {0};  ///< integrations of the last critical_clearing
  long m_gradient_runs_ {0};  ///< integrations of the last gradients
};

/// The error of a `StabilityEnv::build` inside a pool factory (the pool
/// propagates factory exceptions to `acquire()`).
class EnvBuildError : public std::runtime_error
{
public:
  explicit EnvBuildError(EnvError e)
      : std::runtime_error(e.message)
      , m_error_(std::move(e))
  {
  }
  [[nodiscard]] const EnvError& error() const noexcept { return m_error_; }

private:
  EnvError m_error_;
};

/// Environments of one case for parallel queries: gtopt's
/// `ResourcePool` (keep-warm = physical cores, a new env at once when
/// none is idle, never a wait).  A lease may hold any point a previous
/// task left: set the point and `initialize()` (or `restore`) first.
using StabilityEnvPool = gtopt::ResourcePool<StabilityEnv>;

/// A pool whose factory builds @p nc / @p dyn (copied into it);
/// `acquire()` throws `EnvBuildError` when the build fails.
[[nodiscard]] StabilityEnvPool make_env_pool(
    NetworkCase nc,
    DynamicSystem dyn,
    EnvOptions opts = {},
    gtopt::ResourcePoolOptions pool = {});

}  // namespace gtopt::stab
