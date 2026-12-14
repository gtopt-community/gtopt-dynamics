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
#include <gtopt_stability/switching.hpp>
#include <gtopt_stability/validate_case.hpp>

namespace gtopt::stab
{

class NetworkDae;
class MachineDae;
class BusFrequencyBank;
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
  /// IEEE 421.5 held / free switching only (CLI `--pi-sliding`).
  bool pi_sliding {false};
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
  /// Called with the state at t = 0 and at the end of every accepted
  /// step (the oracle's margins).
  std::function<void(double, std::span<const double>)> on_step {};
  /// Set (e.g. from `on_step`) to stop after the current step (the
  /// oracle's early stop); nullptr: never.
  const bool* stop {nullptr};
  /// Called with the simulated time after every accepted step (progress
  /// display; empty: no call).
  std::function<void(double)> on_progress {};
};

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
  std::vector<std::vector<double>> z {};  ///< per sample

  [[nodiscard]] int column(std::string_view name) const;
  [[nodiscard]] std::vector<double> series(std::string_view name) const;
  /// |V| of a bus (from its "<bus>.vr" / "<bus>.vi" columns).
  [[nodiscard]] std::vector<double> vmag(std::string_view bus) const;
  /// Linear interpolation of column `col` at time `tq`.
  [[nodiscard]] double at(int col, double tq) const;
  /// CSV (t + the given columns, all when empty) via gtopt's CsvRows.
  [[nodiscard]] std::expected<void, std::string> write_csv(
      const std::filesystem::path& path,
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
  /// Limited quantities beyond their limits (DaeDevice::limit_overshoot
  /// at every accepted step); empty: none.  A nonzero entry is a bug.
  std::vector<LimitViolation> limit_violations {};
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

  [[nodiscard]] static std::expected<std::unique_ptr<Simulation>, std::string>
  build(const NetworkCase& nc,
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
  /// Warnings of the tier-1 validation (`validate_case`) of the case.
  [[nodiscard]] const std::vector<std::string>& warnings() const noexcept
  {
    return m_warnings_;
  }

  /// Integrate once (devices keep their modes: one run per build).
  /// One run from the initial point; a second needs `reset()` first.
  [[nodiscard]] std::expected<RunReport, std::string> run(
      const SimulationOptions& opts, Trajectory& out);

  /// Back to the state after `build`: the events' switching undone
  /// (devices, branches, shunts, scales, islands, log) and the initial
  /// point recomputed exactly as `build` does it, so the next `run` is
  /// bit-identical to the first.  Clears the extra events.
  [[nodiscard]] std::expected<void, std::string> reset();
  /// A new operating point on the built DAE (system unchanged): the
  /// load flow of @p nc, then every device's load-flow power, the ideal
  /// sources' voltages and the branch statuses rebound, and the initial
  /// point recomputed (`reset`).  Nothing is rebuilt: the devices, the
  /// Jacobian pattern and its symbolic LU analysis are kept (a branch
  /// status changes values, not the pattern, which holds every branch).
  /// The next `run` is bit-identical to one on `build(nc, ...)`.
  /// false (nothing changed): @p nc is another system for this DAE — other
  /// elements or ends, a load or a fixed injection switching between
  /// zero and non-zero (a device appears or goes), other slack buses,
  /// a device that cannot take the new power — and needs a `build`.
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
      const NetworkCase& nc, const LoadFlowOptions& lf_opts);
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
  [[nodiscard]] std::expected<void, std::string> initial_point();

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
  DaeProblem::SwitchState m_switch0_ {};
  NetworkDae::EventState m_net0_ {};
  TopologyManager::State m_topo0_ {};
  bool m_ready_ {false};  ///< initial point set, not yet run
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
    std::vector<int> slacks {};
    std::vector<Uid> gen_bus {};
    std::vector<Uid> demand_bus {};
    /// per generator: the device fed by its load-flow power (machine,
    /// converter, SVC, fixed injection; nullptr: none / ideal source) and
    /// the sign of that power (an injection is a negative load)
    std::vector<DaeDevice*> gen_device {};
    std::vector<double> gen_sign {};
    std::vector<std::uint8_t> gen_inj_zero {};  ///< fixed injection = 0
    std::vector<DaeDevice*> demand_device {};
    /// a CIM5 without mbase sizes itself from P: that P is fixed
    std::vector<std::optional<double>> demand_fixed_p {};
  };
  BuiltShape m_shape_ {};
  std::vector<double> m_phi_init_ {};  ///< initial-point residual scratch
  std::unordered_map<Uid, int> m_bus_index_ {};  ///< bus uid -> index
  std::string m_rebind_refusal_ {};
  sparse_lu::SymbolicCache m_symbolic_cache_ {16};
};

}  // namespace gtopt::stab
