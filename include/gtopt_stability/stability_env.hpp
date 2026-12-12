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
 * operating point rebuilds the DAE in `initialize` (the rebinding of
 * the devices' set-points without a rebuild is a later step).
 *
 * The file-set input (`build(files)`, merged by uid) plugs in at step 7.
 */

#pragma once

#include <array>
#include <complex>
#include <cstdint>
#include <expected>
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

/// Early stop (§3.2): ends the run once every margin is fixed.
struct EarlyStop
{
  bool on {true};
  /// Loss of synchronism: the angle margin is negative for good.
  double angle_spread_rad {std::numbers::pi};
  /// Every island's COI frequency within this band over the window ...
  double frequency_band_hz {0.2};
  /// ... and its angle-spread envelope decreasing over it [s].
  double damping_window_s {2.0};
};

struct OracleOptions
{
  Criteria criteria {};
  EarlyStop stop {};
  double t_end {10.0};  ///< [s]
  std::string solver {"bdf"};
  DaeOptions dae {};
};

/// A signed margin: positive = met, negative = violated, in `unit`.
struct Margin
{
  double value {std::numeric_limits<double>::infinity()};
  std::string_view unit {};
  int contingency {-1};  ///< the one that sets it (index in the list)
  /// machines (angle: max, min), island (nadir, rocof: its machine of
  /// lowest index), bus (voltage)
  std::array<Uid, 2> where {unknown_uid, unknown_uid};
  double t {0.0};  ///< when it is reached [s]
};

struct OracleStats
{
  long steps {0};
  long newton_iters {0};
  long factorizations {0};
  long mode_events {0};
  double t_final {0.0};  ///< the latest end time of the runs [s]
  int stopped_early {0};  ///< runs ended by `EarlyStop`
};

struct OracleResult
{
  bool stable {true};  ///< every margin >= 0
  Margin angle {.unit = "rad"};
  Margin nadir {.unit = "Hz"};
  Margin rocof {.unit = "Hz/s"};
  Margin voltage {.unit = "p.u."};
  double shed_mw {0.0};  ///< the largest over the contingencies [MW]
  double tripped_mw {0.0};  ///< generation lost, the largest [MW]
  OracleStats stats {};
};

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

  // ---- identity: uid -> index, resolved once ------------------------
  [[nodiscard]] std::optional<int> lookup_bus(Uid uid) const;
  [[nodiscard]] std::optional<int> lookup_generator(Uid uid) const;
  [[nodiscard]] std::optional<int> lookup_demand(Uid uid) const;
  [[nodiscard]] std::optional<int> lookup_branch(Uid uid) const;

  // ---- operating point (system p.u.), in bulk -----------------------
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
  /// the initial point); an empty list runs the case's own events.
  [[nodiscard]] std::expected<OracleResult, EnvError> solve(
      std::span<const Contingency> list, const OracleOptions& opts = {});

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
