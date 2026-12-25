// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      simulation.hpp
 * @brief     Case loading, load flow, DAE build and the event driver
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * `Simulation::build` turns a network case (`*.json`) and its dynamic
 * side-car (`*.dyn.json`) into a `DaeProblem`:
 *
 *  1. AC load flow with gtopt's `acpf::solve` (Newton on gtopt's sparse
 *     LU); generator outputs are recovered from the bus injections;
 *  2. bus unknowns Vr, Vi (algebraic), the Y-bus current-injection
 *     network, ZIP loads, machines, exciters, governors and PSSs;
 *  3. per-model steady-state initialisation from the load flow, checked
 *     by the residual norm at t = 0 (`init_residual`).
 *
 * `run` integrates to `t_end` with one `DaeSolverBackend`, applying the
 * scheduled events (fault on / off, line trip / close, admittance step,
 * generator trip, load shedding) and the root-function events of the
 * limiters and protections; topology changes go through the
 * `TopologyManager` (switching.hpp: islands, event log): at every discontinuity
 * the algebraic unknowns are re-initialised consistently
 * (`reinit_algebraic`) and the integrator restarts.
 */

#pragma once

#include <complex>
#include <cstdint>
#include <expected>
#include <filesystem>
#include <functional>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <vector>

#include <gtopt_stability/dae_solver.hpp>
#include <gtopt_stability/dynamic.hpp>
#include <gtopt_stability/models/network_dae.hpp>
#include <gtopt_stability/network.hpp>
#include <gtopt_stability/sample_matrix.hpp>
#include <gtopt_stability/switching.hpp>
#include <gtopt_stability/validate_case.hpp>
#include <gtopt_stability/work_limit.hpp>

namespace gtopt::stab
{

class NetworkDae;
class MachineDae;
class PlaybackWaveform;
class BusFrequencyBank;
class HvdcLink;
class LoadDevice;
struct DaeContext;

/// Parse a network case / dynamic side-car (daw_json_link, strict policy:
/// unknown members are errors, '#' comments allowed).
[[nodiscard]] std::expected<NetworkCase, std::string> parse_network_case(
    std::string text);
[[nodiscard]] std::expected<DynamicSystem, std::string> parse_dynamic_system(
    std::string text);
[[nodiscard]] std::expected<NetworkCase, std::string> load_network_case(
    const std::filesystem::path& path);
[[nodiscard]] std::expected<DynamicSystem, std::string> load_dynamic_system(
    const std::filesystem::path& path);

struct BuildOptions;

/// What `check_case` runs beyond the structural validation.
struct CheckOptions
{
  /// The load-flow / initialisation stage (default on; `gtopt_dyn
  /// --check=structural` turns it off): load flow and device
  /// initialisation, no integration.
  bool load_flow {true};
  /// |F(0, z0, 0)| above this is an error (rule init.residual) ...
  double init_residual_error {1e-6};
  /// ... and above this a warning.
  double init_residual_warning {1e-9};
  /// Horizon of the run to check for [s]: an event at or after it is an
  /// error (rule event.horizon); unset: no horizon check.
  std::optional<double> t_end {};
};

/// The verdict of `Simulation::build` (`gtopt_dyn --check`): a load
/// error, or the side-car's structural check, is one error of rule
/// "load.parse"; then `validate_case` with its defaults; then, when the
/// case is valid and `opts.load_flow`, the build itself without
/// integrating: family "network" (rules `lf.no_convergence`,
/// `lf.tolerance` when only the fallback tolerance was met,
/// `lf.q_limits` per bus outside its units' reactive range) and family
/// "machines" (`init.failed`, `init.residual`).
[[nodiscard]] ValidationResult check_case(
    const std::expected<NetworkCase, std::string>& net,
    const std::expected<DynamicSystem, std::string>& dyn,
    const CheckOptions& opts,
    const BuildOptions& build_opts);
[[nodiscard]] ValidationResult check_case(
    const std::expected<NetworkCase, std::string>& net,
    const std::expected<DynamicSystem, std::string>& dyn);

/// What the load flow does when a start does not reach the target
/// tolerance (`LoadFlowOptions::fallback_mode`, CLI `--lf-fallback-mode`).
enum class LfFallbackMode : std::uint8_t
{
  /// Per start, in the fixed order: the fallback tolerance first, then
  /// the target probed with Newton's iteration cap at the fallback's
  /// iterations + w, + w more while the best mismatch still decreases
  /// (w = `LoadFlowOptions::stall_window`); a start whose best mismatch
  /// does not decrease at all over w iterations (the round-off floor)
  /// is accepted at the fallback.  A target met gives
  /// `exhaust`'s result bit for bit; a stalled start gives exhaust's
  /// fallback result from that start.  It differs from `exhaust` only
  /// when an earlier start stalls and a later one would reach the
  /// target (exhaust takes the later one).  Default: large cases (CEN
  /// SEN, WECC 240) never reach 1e-12 and exhaust only wastes time.
  stall,
  /// Every start at the target, then every start at the fallback (the
  /// behaviour before the option).
  exhaust,
};

/// The start a load flow converged from.
enum class LfStart : std::uint8_t
{
  given,  ///< the warm start or the case's operating point
  flat,  ///< acpf's flat start
  shifted,  ///< flat with the phase shifts summed along a tree
  dc,  ///< acpf's DC angles
};

[[nodiscard]] std::string_view lf_start_name(LfStart s) noexcept;
/// "stall" | "exhaust"; nullopt otherwise.
[[nodiscard]] std::optional<LfFallbackMode> parse_lf_fallback_mode(
    std::string_view name) noexcept;

/// Load-flow convergence: the initial state of a protection or
/// stability run must not depend on a loose load flow, so the target
/// is tight; a case that cannot reach it (round-off on large networks,
/// e.g. the CEN SEN) is accepted at `fallback_tolerance` with a build
/// warning that states the mismatch reached.
struct LoadFlowOptions
{
  double tolerance {1e-12};  ///< target, acpf's max |dV| / mismatch [p.u.]
  /// Accepted when the target fails (<= tolerance: no fallback).
  double fallback_tolerance {1e-10};
  LfFallbackMode fallback_mode {LfFallbackMode::stall};
  /// Newton iterations without any decrease of the best mismatch that
  /// make a start stalled (stall mode; CLI `--lf-stall-window`).  4: a
  /// window of 2 with a halving test cut WECC 179 off at iteration 9
  /// although it meets 1e-12 at iteration 10 (round-off tail).
  int stall_window {4};
  /// Q-limit hook: enforce the voltage-holding units' summed `qmin` /
  /// `qmax` per bus (acpf PV -> PQ switching).  Off: the limits only
  /// split the bus Q and the violations are reported
  /// (`LoadFlowPoint::q_beyond_limits`).
  bool q_limits {false};
  /// Warm start: the initial voltages by bus index (a previous point's
  /// load flow, `Simulation::rebind`).  Empty: the case's operating
  /// point (StabBus::vm / va_deg), else flat, then the shifted and the
  /// DC starts.  A warm start that diverges falls back to that chain.
  std::vector<std::complex<double>> v_start {};
};

/// A bus whose reactive generation is outside its voltage-holding
/// units' summed range (the split is then not within every range).
struct QLimitViolation
{
  Uid bus {unknown_uid};
  double q_mvar {0.0};  ///< the holding units' total
  double qmin_mvar {0.0};
  double qmax_mvar {0.0};
};

/// The load-flow point in system per unit.
struct LoadFlowPoint
{
  std::vector<std::complex<double>> v {};  ///< by bus index
  std::vector<std::complex<double>> s_gen {};  ///< by generator index
  /// the slack bus of every island (an island without a `slack` bus:
  /// its largest voltage-holding unit's bus, noted in `notes`)
  std::vector<int> slacks {};
  int iterations {0};  ///< the largest of the islands
  /// acpf solves run (every start tried, every shunt round, every
  /// island) and their Newton iterations in all
  int solves {0};
  int total_iterations {0};
  /// max |scheduled - computed| injection over the buses whose
  /// injection is specified (P at PV buses, P and Q at PQ buses) [p.u.]
  double mismatch {0.0};
  int mismatch_bus {-1};  ///< the bus of `mismatch` (bus index; -1: none)
  double tolerance {0.0};  ///< the tolerance met (target or fallback)
  /// the start of every island's accepted solve, and the one of the
  /// island of `mismatch_bus` (the first island without a mismatch)
  std::vector<LfStart> starts {};
  LfStart start {LfStart::given};
  /// max |V - V_op| over the buses [p.u.] when the case gives the
  /// operating point's voltage (StabBus::vm / va_deg), else 0
  double dv_operating_point {0.0};
  std::vector<QLimitViolation> q_beyond_limits {};
  std::vector<std::string> notes {};  ///< choices made (build warnings)
  [[nodiscard]] bool used_fallback(const LoadFlowOptions& o) const noexcept
  {
    return tolerance > o.tolerance;
  }
};

/// Solve the AC load flow of `nc` with gtopt's acpf.
[[nodiscard]] std::expected<LoadFlowPoint, std::string> solve_load_flow(
    const NetworkCase& nc, const LoadFlowOptions& lf_opts = {});

/// A reusable load flow: one acpf::Workspace per island, the structure
/// (bus index, islands, adjacency, units per bus; rebuilt when the
/// buses, line ends, energised lines or the zero-impedance mode change)
/// and every scratch buffer kept between solves, so a new point of the
/// same structure allocates nothing once warmed up (`notes` /
/// `q_beyond_limits` entries and acpf's failure paths still do).  Results are
/// bit-identical to `solve_load_flow`.  One thread at a time.
class LoadFlowWorkspace
{
public:
  LoadFlowWorkspace();
  ~LoadFlowWorkspace();
  LoadFlowWorkspace(const LoadFlowWorkspace&) = delete;
  LoadFlowWorkspace& operator=(const LoadFlowWorkspace&) = delete;
  LoadFlowWorkspace(LoadFlowWorkspace&&) noexcept;
  LoadFlowWorkspace& operator=(LoadFlowWorkspace&&) noexcept;

  /// Solve into `lf`, reusing its buffers; on an error `lf` is
  /// unspecified.
  [[nodiscard]] std::expected<void, std::string> solve(
      const NetworkCase& nc, const LoadFlowOptions& lf_opts, LoadFlowPoint& lf);

private:
  struct Impl;
  std::unique_ptr<Impl> m_impl_;
};

/// Which implementation builds the controllers (exciters, governors,
/// stabilisers).
enum class ControllerImpl : std::uint8_t
{
  block_graph,  ///< declared block graphs (model_registry.hpp), default
  legacy,  ///< the hand-written devices of control_dae.hpp
};

struct ControllerBuild;  // models/model_registry.hpp

struct ShortCircuitData;  // short_circuit_data.hpp

/// Unbalanced faults and open poles in the positive-sequence RMS
/// simulation (docs/fallas-desbalanceadas.md): the negative- and
/// zero-sequence networks of the short-circuit calculation
/// (`build_sequence_networks`) give the fault shunt Z_Δ and the
/// open-pole series impedance.
struct UnbalancedOptions
{
  /// The sequence data (`*.sc.json`: line and transformer zero
  /// sequence, vector groups, machine X2 / X0); nullptr: the defaults of
  /// the short-circuit calculation (line Z0 = 3·Z1, machines from the
  /// dynamic records, one warning per default).
  std::shared_ptr<const ShortCircuitData> sequence_data {};
  /// The loads and bus shunts at their load-flow admittance in the
  /// negative-sequence network (PSS/E and PowerFactory RMS practice;
  /// IEC 60909 leaves them out).  false: the IEC network.
  bool loads_in_negative_sequence {true};
  /// Build the sequence networks even when no case event needs them
  /// (extra events with fault_type / line_fault / pole_open).  They are
  /// built anyway when `sequence_data` is set or a case event needs
  /// them.
  bool enabled {false};
};

struct BuildOptions
{
  ControllerImpl controllers {ControllerImpl::block_graph};
  /// Extra controller devices, added after the registered ones (block
  /// graphs: tests and user-defined models not in the registry).
  std::function<std::expected<void, std::string>(ControllerBuild&)>
      extra_controllers {};
  LoadFlowOptions load_flow {};
  /// A block-graph `pi` with a non-windup output limit, released while
  /// held (x frozen, the proportional part moving v inside) whereas the
  /// free motion (x' = ki·u) points back out, slides on the limit (the
  /// Filippov solution: the output stays at the limit, x tracks it)
  /// instead of chattering between held and free (Zeno root events);
  /// it leaves the limit when the free side turns inside.  Off: the
  /// IEEE 421.5 held / free switching only, which has no solution there
  /// and can switch at every step (CLI `--pi-sliding`).
  bool pi_sliding {true};
  /// Unbalanced faults and open poles (CLI `--sc`).
  UnbalancedOptions unbalanced {};
  /// The load flow honours the LTC voltage setpoints (`ltc_array`): a
  /// discrete outer loop moves the taps of the LTCs whose controlled
  /// |V| is out of its band until none moves (`ltc_load_flow_case`,
  /// models/discrete_control_dae.hpp), and the simulation starts from
  /// those taps.  Off (default): the taps of the network case, fixed
  /// (CLI `--ltc-load-flow`).  `rebind` does not apply it.
  bool ltc_load_flow {false};
  /// Undeclared root hold policies are an error (true) or one warning
  /// per device type (false); unset: `options.strict_root_policy`, else
  /// false (CLI `--strict-root-policy`).  Debug builds (no NDEBUG)
  /// always refuse.
  std::optional<bool> strict_root_policy {};
};

struct SimulationOptions
{
  std::string solver {"bdf"};  ///< "bdf" | "trap" | "cheb"
  DaeOptions dae {};
  double t_end {10.0};
  double output_dt {0.01};
  /// Project every output sample onto the algebraic constraints
  /// (`AlgebraicProjector`): the interpolant is error-controlled for the
  /// differential unknowns only, and leaves a network current-balance
  /// residual up to ~1e-2 p.u. between steps (Kundur).  false = the raw
  /// interpolant (the previous output).
  bool consistent_output {true};
  /// The projection of a sample ends when max |phi_alg| [p.u.] is below
  /// this.  1e-6 halves the projections' Newton iterations on a national
  /// system and moves |V| there by up to 1.1e-6 p.u., which is not the
  /// default: a clamped output leaves its limit and a played-back bus its
  /// recording by as much.  CLI `--output-projection-tol`.
  double output_projection_tol {1e-10};
  /// false: nobody reads an algebraic unknown of the samples (no reader,
  /// or signals that all copy a differential one), so they are not
  /// projected, unless `check_output_residual` or `sigma_min_trajectory`
  /// needs it.  A voltage collapse does not depend on it: the
  /// re-initialisation and the failed step find it.
  bool project_samples {true};
  /// Evaluate max |phi_alg| at every output sample (after the projection)
  /// into `RunReport::output_residual` (one residual evaluation each).
  bool check_output_residual {false};
  /// Report every root that crossed at a located root time, not only the
  /// first (relays on one meter with equal thresholds); false = the
  /// previous behaviour (one root per located time).
  bool simultaneous_roots {true};
  /// Sample the trajectory on the `output_dt` grid (false: oracle mode,
  /// no `Trajectory`, no output projection).
  bool record_trajectory {true};
  /// Share the trajectory from t = 0 to the first event with the other
  /// runs of this operating point (many contingencies that start at the
  /// same time): the first run keeps its accepted steps, the next ones
  /// start at the event and `on_step` is called with the kept steps.
  /// Results and statistics are bit-identical to a run without it.  Valid
  /// while the point (`rebind`), the solver options and the time of the
  /// first event stay the same; a run that cannot share says why in
  /// `RunReport::shared_refusal` and integrates from t = 0.
  bool share_pre_event {false};
  /// Called with every output sample (the time and every unknown, after
  /// the output projection), in time order, while the run goes on: the
  /// devices are in the state of that instant.  Needs
  /// `record_trajectory`.
  std::function<void(double, std::span<const double>)> on_sample {};
  /// Keep the output samples in the `Trajectory`; false when `on_sample`
  /// takes all that is needed (a long run then needs no memory for them).
  bool keep_trajectory {true};
  /// Called with the state at t = 0 and at the end of every accepted
  /// step (the oracle's margins).
  std::function<void(double, std::span<const double>)> on_step {};
  /// Set (e.g. from `on_step`) to stop after the current step (the
  /// oracle's early stop); nullptr: never.
  const bool* stop {nullptr};
  /// Deterministic limit of the work per interval of simulated time: a run
  /// that chatters or whose step collapses ends as "not evaluated"
  /// (`Simulation::last_work_limit`), never as a verdict.  CLI
  /// `--work-limit`.
  WorkLimit work {};
  /// Called with the simulated time after every accepted step (progress
  /// display; empty: no call).
  std::function<void(double)> on_progress {};
  /// σ_min(∂g/∂y) at t = 0 and at every output sample (after its
  /// projection): the Löf voltage stability index along the trajectory
  /// (`SigmaMinEstimator`; `RunReport::sigma_min`).  One LU of the
  /// unscaled reinit matrix and up to 2·40 solves per sample; the
  /// trajectory is unchanged.  Needs `record_trajectory`.  false
  /// (default): not sampled (a stall still gets its σ_min, see
  /// `AlgebraicCollapse::sigma_min`).  CLI `--collapse-sigma-min`.
  bool sigma_min_trajectory {false};
};

/// One σ_min(∂g/∂y) sample (`SimulationOptions::sigma_min_trajectory`).
struct SigmaSample
{
  double t {0.0};  ///< [s]
  double sigma_min {0.0};  ///< [p.u.]
  double sigma_max {0.0};  ///< [p.u.]
  /// the critical unknown (`SigmaMinResult::var`; npos when none)
  std::size_t var {static_cast<std::size_t>(-1)};
  double bus_share {0.0};
  bool converged {false};
};

/// The BDF step limit of the long-term mode [s].
inline constexpr double k_long_term_h_max = 1.0;

/// Long-term mode (simulations of minutes; CLI `--long-term
/// 1`): the BDF integrator with its step limit raised to @p h_max, so
/// that once the electromechanical transient has died out it takes
/// large steps between the discrete events (LTC taps, switched shunts,
/// OEL timers: located exactly by their roots, each one restarting the
/// integrator).  The error control still bounds the step during a
/// transient.  Not a quasi-steady-state model: every state stays.
void set_long_term(SimulationOptions& o, double h_max = k_long_term_h_max);
/// Validates the run options before any integration: the tolerances and
/// step bounds the solver divides by or loops on must be positive and
/// ordered (rtol/atol/tolerances > 0, 0 < h_min <= h_max, h_init > 0,
/// output_dt > 0, t_end > 0).  Throws std::invalid_argument naming the
/// offending field (a NaN fails the same `!(v > 0)` test as a zero).
/// Called at the start of `Simulation::run`, `StabilityEnv::run_one` and
/// the CLI (`gtopt_dyn`): without it, rtol = atol = 0 makes the error
/// weights inf (norms NaN, a spurious "step below h_min"), h_max = 0
/// zero-length steps, output_dt = 0 one output row per step.
void validate(const DaeOptions& dae, const SimulationOptions& sim);

/// Sampled trajectory: every unknown at the output times.
struct Trajectory
{
  std::vector<std::string> names {};
  std::vector<double> t {};
  SampleMatrix z {};  ///< per sample

  [[nodiscard]] int column(std::string_view name) const;
  [[nodiscard]] std::vector<double> series(std::string_view name) const;
  /// |V| of a bus (from its "<bus>.vr" / "<bus>.vi" columns).
  [[nodiscard]] std::vector<double> vmag(std::string_view bus) const;
  /// Linear interpolation of column `col` at time `tq`.
  [[nodiscard]] double at(int col, double tq) const;
  /// CSV (t + the given columns, all when empty) by gtopt's table writer.
  [[nodiscard]] std::expected<void, std::string> write_csv(
      const std::filesystem::path& path,
      const std::vector<std::string>& columns = {}) const;
  /// The same CSV as text (`gtopt_dyn --out -`: the trajectory on
  /// stdout).
  [[nodiscard]] std::expected<std::string, std::string> csv_text(
      const std::vector<std::string>& columns = {}) const;
};

/// A device whose limited quantities went beyond their limits at some
/// accepted steps (by more than DaeOptions::rtol, relative).
struct LimitViolation
{
  std::string device {};
  std::string model {};
  long count {0};  ///< accepted steps beyond a limit
  double max_overshoot {0.0};  ///< relative (limit_overshoot_of)
};

struct RunReport
{
  SolverStats stats {};  ///< integrator
  SolverStats reinit {};  ///< consistent re-initialisations
  SolverStats output {};  ///< output projections (`consistent_output`)
  /// Largest algebraic residual of the output samples
  /// (`SimulationOptions::check_output_residual`; samples on an event
  /// instant excluded); -1 when not checked.
  double output_residual {-1.0};
  double wall_seconds {0.0};
  int scheduled_events {0};
  int mode_events {0};
  int reinits {0};
  /// `ReinitOptions::keep_factors`: re-initialisation rounds that the kept
  /// LU factors did not solve, done again with a Jacobian and an LU per
  /// Newton iteration (near a voltage collapse, across a kink of a load)
  long reinit_fallbacks {0};
  /// `DaeOptions::continue_logic_roots`: mode events after which the
  /// integrator went on without a re-initialisation
  long continued_roots {0};
  std::string linear_backend {};
  /// Crossings handled per global root (`DaeProblem::root_owner` maps
  /// an index to its device): the primary root of each mode event and
  /// the simultaneous ones.  Finds chattering limiters and relays.
  std::vector<long> root_hits {};
  /// Per global root: crossings within `k_root_duplicate_window` [s] of
  /// that root's previous one, i.e. the same crossing reported twice
  /// (restart re-detection).  0 everywhere with the root re-arm band;
  /// a nonzero count is a regression.
  std::vector<long> root_duplicates {};
  /// `SimulationOptions::stop` ended the run before t_end
  bool stopped_early {false};
  /// `SimulationOptions::share_pre_event`: accepted steps taken from an
  /// earlier run (counted in `stats`, not integrated again), and why this
  /// run integrated its pre-event segment itself or did not keep it
  /// (empty: it took it, kept it for the next runs, or was not asked).
  long shared_steps {0};
  std::string shared_refusal {};
  /// Limited quantities beyond their limits (DaeDevice::limit_overshoot
  /// at every accepted step); empty: none.  A nonzero entry is a bug.
  std::vector<LimitViolation> limit_violations {};
  /// `SimulationOptions::sigma_min_trajectory`: t = 0 and every output
  /// sample (empty when off)
  std::vector<SigmaSample> sigma_min {};
  long sigma_min_failures {0};  ///< samples whose estimate failed
};

/// A playback source of the simulation (Playback record, playback.hpp).
struct PlaybackSource
{
  std::string name {};  ///< the record's name, else the generator's
  int bus {-1};  ///< bus index
  std::shared_ptr<const PlaybackWaveform> wave {};
};

/// Two hits of one root closer than this [s] count as a duplicate.
inline constexpr double k_root_duplicate_window = 1e-6;

class Simulation
{
public:
  Simulation();
  Simulation(const Simulation&) = delete;
  Simulation& operator=(const Simulation&) = delete;
  Simulation(Simulation&&) = delete;
  Simulation& operator=(Simulation&&) = delete;
  ~Simulation();

  /// Generators with `active = false` in @p nc_in are taken off the
  /// load flow and tripped at t = 0 in every run (out_of_service.hpp).
  [[nodiscard]] static std::expected<std::unique_ptr<Simulation>, std::string>
  build(const NetworkCase& nc_in,
        const DynamicSystem& dyn,
        const BuildOptions& build_opts = {});

  [[nodiscard]] DaeProblem& problem() noexcept { return m_problem_; }
  [[nodiscard]] const DaeProblem& problem() const noexcept
  {
    return m_problem_;
  }
  [[nodiscard]] const LoadFlowPoint& load_flow() const noexcept
  {
    return m_lf_;
  }
  /// Consistent initial point (t = 0).
  [[nodiscard]] std::span<const double> initial_state() const noexcept
  {
    return m_z0_;
  }
  /// The t = 0 point with the units out of service (`active = false`,
  /// out_of_service.hpp) tripped: their trip events applied, their
  /// controllers switched out (`switch_out_of_service_controllers`) and
  /// the algebraic unknowns re-initialised; `initial_state()` when no
  /// unit is out.  Like a run, it leaves those units tripped in the
  /// switching state (`reset()` restores it).  The small-signal point.
  [[nodiscard]] std::expected<std::vector<double>, std::string>
  in_service_initial_state(std::string_view linear_solver = "gtopt-lu");
  /// Switch out the controllers (exciter, governor, stabiliser, ...) of
  /// the units out of service, their unknowns frozen at `z`: a tripped
  /// machine leaves them decoupled, and the small-signal analysis must
  /// not report their modes.  A run keeps them in (no effect on the rest
  /// of the system); `reset()` restores them.
  void switch_out_of_service_controllers(std::span<const double> z);
  /// max |F(0, z0, 0)| over all rows: the steady-state check.
  [[nodiscard]] double init_residual() const noexcept
  {
    return m_init_residual_;
  }
  [[nodiscard]] int var_index(std::string_view name) const;
  /// Switching state, islands and the switching / protection event log.
  [[nodiscard]] const TopologyManager& topology() const noexcept
  {
    return *m_topology_;
  }
  [[nodiscard]] TopologyManager& topology() noexcept { return *m_topology_; }
  /// The network block: branch k is the case's line_array[k]
  /// (`NetworkDae::branch_end`: the line flows of a sample).
  [[nodiscard]] const NetworkDae& network() const noexcept
  {
    return *m_network_;
  }
  /// Warnings of the tier-1 validation (`validate_case`) of the case.
  [[nodiscard]] const std::vector<std::string>& warnings() const noexcept
  {
    return m_warnings_;
  }

  /// Integrate once (devices keep their modes: one run per build).
  /// One run from the initial point; a second needs `reset()` first.
  [[nodiscard]] std::expected<RunReport, std::string> run(
      const SimulationOptions& opts, Trajectory& out);

  /// The diagnosis of the last `run` when it stopped because the
  /// algebraic equations have no solution near the trajectory (a voltage
  /// collapse: its error contains `k_no_algebraic_solution`), found by
  /// the re-initialisation, the output projection or the probe after a
  /// failed step; empty otherwise.
  /// The σ_min samples of the last run (`SimulationOptions::
  /// sigma_min_trajectory`), kept when the run fails (up to its failure).
  [[nodiscard]] const std::vector<SigmaSample>& sigma_min_trajectory()
      const noexcept
  {
    return m_sigma_samples_;
  }
  [[nodiscard]] const std::optional<AlgebraicCollapse>& last_collapse()
      const noexcept
  {
    return m_last_collapse_;
  }
  /// Set when the last `run` was ended by its work limit
  /// (`SimulationOptions::work`): its error contains `k_not_evaluated`,
  /// and the contingency is neither stable nor unstable.  Empty
  /// otherwise.
  [[nodiscard]] const std::optional<WorkLimitHit>& last_work_limit()
      const noexcept
  {
    return m_last_work_limit_;
  }

  /// Back to the state after `build`: the events' switching undone
  /// (devices, branches, shunts, scales, islands, log) and the initial
  /// point recomputed exactly as `build` does it, so the next `run` is
  /// bit-identical to the first.  Clears the extra events.
  [[nodiscard]] std::expected<void, std::string> reset();
  /// A new operating point on the built DAE.  The system is fixed: it
  /// holds every bus, line, unit and load of the case, and the point
  /// only changes values and masks — demands and unit powers (zero is an
  /// ordinary value), branch and unit status (`active`), the slack buses
  /// (a unit without a dynamic model is an ideal source at the slack and
  /// a fixed injection elsewhere).  The load flow of @p nc is solved, the
  /// point is written into the devices (`bind_point`) and the initial
  /// point recomputed; the Jacobian pattern and its symbolic LU analysis
  /// are kept.  The next `run` is bit-identical to one on `build(nc)`.
  /// false (nothing changed, `rebind_refusal` says why): @p nc is another
  /// system — other elements, ends, line parameters, bus shunts or bases
  /// — and needs a `build`.  An error: the load flow or a model has no
  /// solution at this point; a `build` fails with the same message.
  /// @p v_start: the load flow's initial voltages by bus index
  /// (LoadFlowOptions::v_start); empty: the build's load-flow options.
  /// The run is bit-identical to `build(nc)` with the same load-flow
  /// options and start.
  [[nodiscard]] std::expected<bool, std::string> rebind(
      const NetworkCase& nc,
      std::span<const std::complex<double>> v_start = {});
  /// The same with the point's own load-flow options (start, target
  /// tolerance): bit-identical to `build(nc)` with them.
  [[nodiscard]] std::expected<bool, std::string> rebind(
      const NetworkCase& nc_in, const LoadFlowOptions& lf_opts);
  /// Why the last `rebind` returned false.
  [[nodiscard]] const std::string& rebind_refusal() const noexcept
  {
    return m_rebind_refusal_;
  }
  /// The symbolic LU analyses of this simulation (hits: reuses).
  [[nodiscard]] const sparse_lu::SymbolicCache& symbolic_cache() const noexcept
  {
    return m_symbolic_cache_;
  }
  /// Events added to the case's for the next `run` (a contingency); they
  /// are validated when applied.
  void set_extra_events(std::vector<Event> events);
  /// The same, copied into the simulation's own buffer (its capacity is
  /// kept between runs: the oracle's repeated contingencies).
  void assign_extra_events(std::span<const Event> events);
  /// The case's generator / demand / bus / line uids by index.
  [[nodiscard]] std::span<const Uid> generator_uids() const noexcept
  {
    return m_gen_uids_;
  }
  [[nodiscard]] std::span<const Uid> bus_uids() const noexcept
  {
    return m_bus_uids_;
  }
  /// Bus voltage unknowns (Vr, Vi) of bus b.
  [[nodiscard]] std::pair<VarIdx, VarIdx> bus_vars(int b) const;
  /// The playback sources, in record order.
  [[nodiscard]] std::span<const PlaybackSource> playbacks() const noexcept
  {
    return m_playbacks_;
  }
  /// The current playback source @p k injects into the network at
  /// (@p t, @p z) [system p.u.]: the devices' current balance at its bus
  /// (DaeProblem::phi_devices), which the ideal source closes.
  [[nodiscard]] std::complex<double> playback_current(
      std::size_t k, double t, std::span<const double> z) const;
  /// The same current from the devices' residuals @p phi that
  /// `problem().phi_devices` gave at that instant: one evaluation serves
  /// every source and signal.
  [[nodiscard]] std::complex<double> playback_current_of(
      std::size_t k, std::span<double> phi) const;
  /// Every controller device (exciters, governors, stabilisers; graph
  /// or native) with its generator, in build order.
  [[nodiscard]] std::span<const std::pair<Uid, DaeDevice*>> controllers()
      const noexcept
  {
    return m_controllers_;
  }

private:
  [[nodiscard]] std::expected<void, std::string> apply_event(const Event& ev);
  /// The controllers a reference_change event moves (an error when the
  /// generator has none with that reference).
  [[nodiscard]] std::expected<std::vector<DaeDevice*>, std::string>
  reference_devices(const Event& ev) const;
  /// The HVDC link an hvdc_block event blocks (by a terminal generator).
  [[nodiscard]] std::expected<HvdcLink*, std::string> hvdc_device(
      const Event& ev) const;
  /// The models have a steady state at the powers of the point (an
  /// error names the element that has none); changes nothing.
  [[nodiscard]] std::expected<void, std::string> check_point(
      const NetworkCase& nc, const LoadFlowPoint& lf) const;
  /// Write an operating point into the built devices: the power of every
  /// load, unit and HVDC terminal, which unmodelled units are the ideal
  /// source of a slack bus, and which devices have no steady state at
  /// zero power and are switched out.  `build` and `rebind` both end
  /// here, so the DAE of a rebound point is the one of a fresh build.
  void bind_point(const NetworkCase& nc, const LoadFlowPoint& lf);
  [[nodiscard]] std::expected<void, std::string> initial_point();
  /// bus_fault / line_fault with a fault_type, clear_fault of a line,
  /// pole_open / pole_close (docs/fallas-desbalanceadas.md)
  [[nodiscard]] std::expected<void, std::string> apply_unbalanced_event(
      const Event& ev, std::string_view type);
  /// Branch k's blocks from its fault / open-pole state.
  void refresh_line_blocks(int k);

  /// the sequence networks and the per-line fault / open-pole state
  /// (null: no unbalanced event possible)
  struct Unbalanced;
  std::unique_ptr<Unbalanced> m_unbal_;
  std::unique_ptr<DaeContext> m_ctx_;
  DaeProblem m_problem_ {};
  NetworkDae* m_network_ {nullptr};
  std::unique_ptr<TopologyManager> m_topology_;
  std::unique_ptr<BusFrequencyBank> m_freq_;
  LoadFlowPoint m_lf_ {};
  std::vector<double> m_z0_ {};
  double m_init_residual_ {0.0};
  std::vector<Event> m_events_ {};
  /// TGOV5 records with a fuel delay (name, TD): the Padé warning
  std::vector<std::pair<std::string, double>> m_pade_delays_ {};
  /// Every controller device with its generator uid (reference_change).
  std::vector<std::pair<Uid, DaeDevice*>> m_controllers_ {};
  std::vector<Uid> m_bus_uids_ {};
  std::vector<Uid> m_line_uids_ {};
  std::vector<Uid> m_gen_uids_ {};
  std::vector<Uid> m_demand_uids_ {};
  std::vector<std::string> m_warnings_ {};
  std::vector<Event> m_extra_events_ {};
  /// t = 0 trips of the generators out of service (out_of_service.hpp),
  /// from build / rebind
  std::vector<Event> m_out_events_ {};
  /// rebind's copy of a case whose out-of-service units are not applied
  NetworkCase m_rebind_case_ {};
  std::vector<PlaybackSource> m_playbacks_ {};
  DaeProblem::SwitchState m_switch0_ {};
  NetworkDae::EventState m_net0_ {};
  TopologyManager::State m_topo0_ {};
  bool m_ready_ {false};  ///< initial point set, not yet run
  std::optional<AlgebraicCollapse> m_last_collapse_ {};  ///< last_collapse
  std::optional<WorkLimitHit> m_last_work_limit_ {};  ///< last_work_limit
  std::vector<SigmaSample> m_sigma_samples_ {};  ///< sigma_min_trajectory
  LoadFlowOptions m_lf_opts_ {};
  LoadFlowOptions m_lf_warm_opts_ {};  ///< m_lf_opts_ + v_start (scratch)
  /// the load flow of `rebind` (warm across points) and its next point
  /// (swapped with m_lf_ once the point is accepted)
  LoadFlowWorkspace m_lf_ws_ {};
  LoadFlowPoint m_lf_next_ {};
  std::size_t m_case_warnings_ {0};  ///< warnings before the load flow's
  /// what `rebind` checks the new point against
  struct BuiltShape
  {
    double sbase {0.0};
    double fbase {0.0};
    std::optional<acpf::ZeroImpedanceMode> zero_mode {};
    std::vector<std::pair<Uid, Uid>> line_ends {};
    std::vector<acpf::BranchBlocks> line_pi {};
    std::vector<std::complex<double>> bus_shunt {};
    std::vector<Uid> bus_uid {};
    std::vector<Uid> gen_bus {};
    std::vector<Uid> demand_bus {};
    /// per generator: the device fed by its load-flow power (machine,
    /// converter, SVC, the fixed injection of an unmodelled unit;
    /// nullptr: an ideal source, an HVDC terminal)
    std::vector<DaeDevice*> gen_device {};
    std::vector<std::uint8_t> gen_unmodeled {};  ///< no dynamic model
    /// options.unmodeled_generator = error: only at the slack bus
    bool unmodeled_only_at_slack {false};
    /// buses with an ideal source at every point (GENCLS h = 0, playback)
    std::vector<int> source_bus {};
    /// an HVDC link and its two terminal generators
    struct Hvdc
    {
      HvdcLink* link {nullptr};
      DeviceIdx device {};
      std::size_t first {0};
      std::size_t second {0};
    };
    std::vector<Hvdc> hvdc {};
    std::vector<LoadDevice*> demand_device {};
  };
  BuiltShape m_shape_ {};
  /// The steps of a run from t = 0 to its first event, for the next runs
  /// of the same point (`SimulationOptions::share_pre_event`)
  struct PreEventSegment
  {
    bool valid {false};
    // what the steps depend on, besides the operating point
    std::string solver {};
    DaeOptions dae {};
    double t_begin {0.0};
    double t_end {0.0};
    // the accepted steps
    std::vector<double> t {};
    std::vector<double> z {};  ///< size() values per step
    std::vector<SolverStats> stats {};  ///< after each step

    void clear(std::string_view solver_name,
               const DaeOptions& opts,
               double from,
               double to);
  };
  PreEventSegment m_segment_ {};
  std::vector<double> m_phi_init_ {};  ///< initial-point residual scratch
  std::unordered_map<Uid, int> m_bus_index_ {};  ///< bus uid -> index
  std::string m_rebind_refusal_ {};
  sparse_lu::SymbolicCache m_symbolic_cache_ {16};
};

}  // namespace gtopt::stab
