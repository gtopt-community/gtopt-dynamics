// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      protection_dae.hpp
 * @brief     Frequency meters, relays and defence schemes as DAE devices
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * `FrequencyMeterDae` measures a bus frequency from the voltage angle
 * (washout of time constant Tf, as PSS/E BUSFREQ / PowerFactory ElmPhi)
 * and its RoCoF over a window Tr:
 *
 *     Tf x' = wrap(θ − x),   f = 1 + wrap(θ − x)/(Tf ω_b)        [p.u.]
 *     Tr y' = f − y,         rocof = f_b (f − y)/Tr               [Hz/s]
 *
 * (θ = atan2(Vi, Vr); the wrap keeps θ − x in [−π, π] so the angle may
 * cross ±π.)  For a frequency ramp a·t the RoCoF output settles at a
 * exactly, with the lag of a window of length Tr.  The unknowns are
 * "<meter>.f" (p.u.) and "<meter>.rocof" (Hz/s) in the trajectory.
 *
 * `RelayDae` is one protection device with one or more stages.  A stage
 * holds AND-ed conditions `measure < threshold` (or `>`): each continuous
 * condition is a root function g = ±(measure − threshold), so its crossing
 * is located by the integrator's root finding (Illinois on the step's
 * interpolant, time tolerance 1e-10·max(1, t) s); a timer root
 * g = t − t_deadline locates the end of the intentional delay and of the
 * breaker time exactly.  State machine of a stage (docs/protections.md):
 *
 *     idle --all hold--> picked --delay--> tripped --breaker--> operated
 *       ^                  |  (any condition stops holding: reset)
 *       +------------------+
 *
 * A discontinuity of a measure at an event (the bus angle jumps when the
 * topology switches) is caught by `update_modes`, which every consistent
 * re-initialisation calls: the conditions are re-evaluated with a small
 * dead band so the root just crossed is never undone.  An inverse-time
 * stage integrates 1/T(M) in a differential unknown and trips when it
 * reaches 1 (root).  Operating posts `SwitchAction`s to the
 * `TopologyManager`; pickup, reset and trip are written to its log.
 */

#pragma once

#include <cstdint>
#include <expected>
#include <span>
#include <string>
#include <vector>

#include <gtopt_stability/dynamic.hpp>
#include <gtopt_stability/models/bus_frequency_dae.hpp>
#include <gtopt_stability/models/context.hpp>
#include <gtopt_stability/switching.hpp>

namespace gtopt::stab
{

class MachineDae;
class NetworkDae;

/// Bus frequency and RoCoF from the voltage angle (see the file comment).
class FrequencyMeterDae final : public DaeDevice
{
public:
  struct Data
  {
    std::string name {};
    int bus {0};
    double tf {0.02};  ///< [s]
    double t_rocof {0.2};  ///< [s]
  };
  /// `freq`: the shared measurement of (bus, tf) (its washout state; this
  /// device holds only the relay-side outputs f, rocof and the RoCoF lag).
  FrequencyMeterDae(const DaeContext& ctx, Data d, const BusFrequencyDae& freq);

  [[nodiscard]] std::string_view model() const noexcept override
  {
    return "frequency_meter";
  }
  [[nodiscard]] const std::string& name() const noexcept override
  {
    return m_d_.name;
  }
  void declare(DaeProblem& problem) override;
  void residual(double t,
                std::span<const double> z,
                std::span<double> phi) const override;
  void jacobian(double t,
                std::span<const double> z,
                JacobianSink& jac) const override;
  [[nodiscard]] std::expected<void, std::string> initialize(
      std::span<double> z) override;

  [[nodiscard]] int bus() const noexcept { return m_d_.bus; }
  /// Measured frequency [p.u.] and RoCoF [Hz/s] unknowns.
  [[nodiscard]] VarIdx var_f() const noexcept { return m_f_; }
  [[nodiscard]] VarIdx var_rocof() const noexcept { return m_r_; }
  /// Steady state at the bus angle in z (re-energised bus).
  void reset_state(std::span<double> z) const;

private:
  const DaeContext& m_ctx_;
  Data m_d_;
  const BusFrequencyDae& m_freq_;
  VarIdx m_f_ {}, m_y_ {}, m_r_ {};
};

/// A scalar measurement read from z (and the network status).
struct Measure
{
  enum class Kind : std::uint8_t
  {
    var_affine,  ///< a·z[var] + b
    vmag,  ///< |V| of `bus` [p.u.]
    load_angle_deg,  ///< |wrap(δ − θ_bus)| [deg]
    efd,  ///< field voltage of `machine` [p.u.]
    line_p_mw,  ///< |P| at the from end of `branch` [MW]
    line_open,  ///< 1 when `branch` is open, else 0 (discrete)
  };
  Kind kind {Kind::var_affine};
  VarIdx var {};
  double a {1.0};
  double b {0.0};
  BusVars bus {};
  const MachineDae* machine {nullptr};
  const NetworkDae* network {nullptr};
  int branch {-1};
  double s_base {100.0};
  std::string label {};  ///< "f [Hz]", "rocof [Hz/s]", ... (log)

  [[nodiscard]] double value(std::span<const double> z) const;
  [[nodiscard]] bool discrete() const noexcept
  {
    return kind == Kind::line_open;
  }
};

/// `measure < threshold` (below) or `measure > threshold`, with a
/// pickup/dropout differential: once held, the condition drops out only
/// when the measure is back past the threshold by `dropout`.
struct Condition
{
  Measure measure {};
  double threshold {0.0};
  bool below {true};
  double dropout {0.0};  ///< >= 0, in the measure's unit

  /// Root function: negative while the condition holds; `held` (the
  /// condition holds now) moves the threshold to the dropout value.
  [[nodiscard]] double g(std::span<const double> z, bool held) const
  {
    const double v = measure.value(z);
    const double d = held ? dropout : 0.0;
    return below ? v - (threshold + d) : (threshold - d) - v;
  }
};

struct RelayStage
{
  int number {1};
  std::vector<Condition> conditions {};
  double delay {0.0};  ///< [s]
  double breaker_time {0.0};  ///< [s]
  /// Inverse time t = tms·k/(M^alpha − 1) on condition 0 (|V|).
  bool inverse {false};
  double tms {1.0};
  double k {1.0};
  double alpha {1.0};
  std::vector<SwitchAction> actions {};
  /// Keep the condition roots once tripping / done
  /// (`DynamicOptions::relay_watch_operated`).
  bool watch_operated {false};

  enum class State : std::uint8_t
  {
    idle,
    picked,
    tripping,  ///< trip signal given, breaker opening
    done,
  };
  State state {State::idle};
  std::vector<std::uint8_t> holds {};
  double deadline {0.0};
  double t_pickup {0.0};
  MaybeVar acc {};  ///< inverse-time accumulator
  double acc_base {0.0};  ///< its value at the pickup
};

/// One protection device (relay or scheme row) with its stages.
class RelayDae final : public DaeDevice
{
public:
  RelayDae(std::string model,
           std::string name,
           std::vector<RelayStage> stages,
           TopologyManager& topology);

  [[nodiscard]] std::string_view model() const noexcept override
  {
    return m_model_;
  }
  [[nodiscard]] const std::string& name() const noexcept override
  {
    return m_name_;
  }
  void declare(DaeProblem& problem) override;
  void residual(double t,
                std::span<const double> z,
                std::span<double> phi) const override;
  void jacobian(double t,
                std::span<const double> z,
                JacobianSink& jac) const override;
  [[nodiscard]] std::expected<void, std::string> initialize(
      std::span<double> z) override;

  [[nodiscard]] int num_roots() const noexcept override { return m_num_roots_; }
  void roots(double t,
             std::span<const double> z,
             std::span<double> g) const override;
  bool on_root(int k, double t, std::span<double> z) override;
  /// No stage picked up (timer running) or tripping (breaker opening).
  [[nodiscard]] bool settled() const override;
  /// A condition's root is in its measure's units: max(1, |threshold|)
  /// (59.3 for a frequency stage in Hz); the timer roots 1 (s).
  [[nodiscard]] double root_scale(int k) const override;
  /// A condition root (g = ±(measure − threshold)) is continuous across
  /// its crossing unless a dropout differential redefines it there.
  [[nodiscard]] bool root_continuous(int k) const override;
  bool update_modes(double t, std::span<const double> z) override;

  [[nodiscard]] std::span<const RelayStage> stages() const noexcept
  {
    return m_stages_;
  }

private:
  /// Process the stage after its condition flags changed; true when the
  /// equations changed (inverse-time accumulator switched).
  bool process(RelayStage& s, double t, std::span<const double> z);
  bool trip(RelayStage& s, double t);
  void operate(RelayStage& s, double t);
  /// Inverse-time rate 1/T(M) and d(rate)/d|V|.
  [[nodiscard]] static std::pair<double, double> rate(const RelayStage& s,
                                                      double v);
  void log(const RelayStage& s, double t, std::string action) const;

  std::string m_model_;
  std::string m_name_;
  std::vector<RelayStage> m_stages_;
  TopologyManager* m_topology_;
  std::vector<int> m_root_offset_ {};
  int m_num_roots_ {0};
};

/// What the protection build needs from Simulation::build.
struct ProtectionBuild
{
  const DaeContext* ctx {nullptr};
  DaeProblem* problem {nullptr};
  TopologyManager* topology {nullptr};
  const NetworkDae* network {nullptr};
  std::span<const Uid> bus_uids {};
  std::span<const Uid> line_uids {};
  std::span<const Uid> gen_uids {};
  std::span<const Uid> demand_uids {};
  std::span<MachineDae* const> machine_of {};
  std::span<const std::string> bus_names {};
  /// The shared bus-frequency devices (the meters' washouts).
  BusFrequencyBank* bus_frequency {nullptr};
};

/// Add the meters, relays and schemes of `dyn` (after the machines and
/// loads, before `DaeProblem::finalize`).
[[nodiscard]] std::expected<void, std::string> build_protections(
    const DynamicSystem& dyn, ProtectionBuild& pb);

}  // namespace gtopt::stab
