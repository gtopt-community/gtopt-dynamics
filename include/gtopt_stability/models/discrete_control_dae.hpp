// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      discrete_control_dae.hpp
 * @brief     Discrete voltage controls: on-load tap changers, switched
 *            shunts (MSC / MSR)
 * @date      2026-12-09
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * Long-term voltage stability (docs/ltc-shunts.md).  Both
 * devices share one band controller (`VoltageBand`): |V| of a controlled
 * bus against a band [v_lo, v_hi], a side (below / inside / above) and
 * a timer.  Every transition is located exactly by root functions:
 *
 *   g0 = |V| − v_hi,  g1 = |V| − v_lo   (the band edges),
 *   g2 = t − t_deadline                  (the timer, −1 while idle),
 *   g3 = |V| − v_block                   (LTC blocking, +1 without one),
 *
 * so a step happens at the exact deadline and the integrator restarts
 * consistently after it (the network admittance jumps).  A jump of |V|
 * at an event or a step (no crossing) is caught by `update_modes`, which
 * every consistent re-initialisation calls, with a hysteresis of
 * `k_band_eps` so the crossing just handled is never undone.
 *
 * Timers.  "reset" (IEEE PES TR-19 Nordic V6, RAMSES LTC2): leaving the
 * band at t0 arms the first delay τ1 (step at t0 + τ1), then τ2 between
 * steps while |V| stays out; re-entering the band, or jumping across it,
 * restarts τ1.  "integrate" (OpenIPSL `Branches.Generic.ULTC`, Hiskens):
 * the time outside the band accumulates, held while inside or blocked,
 * and is cleared only by a step.  A device at its limit in the needed
 * direction does not count (OpenIPSL), nor below `v_block`.
 *
 * Each device exposes one algebraic unknown for the trajectory:
 * "<ltc>.tap" (the ratio) and "<shunt>.steps" (steps in service); its
 * steps are written to the TopologyManager event log ("tap_up",
 * "tap_down", "shunt_in", "shunt_out").  The network keeps the taps and
 * the switched admittance in its EventState, so `Simulation::reset`
 * restores them.
 */

#pragma once

#include <cstdint>
#include <expected>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include <gtopt_stability/dae_problem.hpp>
#include <gtopt_stability/dynamic.hpp>
#include <gtopt_stability/models/context.hpp>

namespace gtopt::stab
{

class NetworkDae;
class TopologyManager;
struct LoadFlowOptions;

/// |V| hysteresis of `update_modes` against a band edge [p.u.].
inline constexpr double k_band_eps = 1e-7;

enum class BandTimer : std::uint8_t
{
  reset,  ///< V6 / RAMSES LTC2: τ1 restarts on re-entry or a jump across
  integrate,  ///< OpenIPSL ULTC: time outside accumulates, held inside
};

/// "reset" | "integrate"; nullopt otherwise.
[[nodiscard]] std::optional<BandTimer> parse_band_timer(
    std::string_view name) noexcept;

/// The band controller shared by the LTC and the switched shunt.
class VoltageBand
{
public:
  struct Params
  {
    double v_lo {0.99};  ///< [p.u.]
    double v_hi {1.01};  ///< [p.u.]
    double delay_first {30.0};  ///< τ1 [s]
    double delay_next {30.0};  ///< τ2 [s]
    BandTimer timer {BandTimer::reset};
    double v_block {0.0};  ///< no count below it [p.u.] (0: never)
  };
  explicit VoltageBand(Params p) noexcept;

  [[nodiscard]] const Params& params() const noexcept { return m_p_; }
  /// −1 below the band, 0 inside, +1 above.
  [[nodiscard]] int side() const noexcept { return m_side_; }
  /// The timer counts (a step is pending).
  [[nodiscard]] bool counting() const noexcept { return m_counting_; }
  /// Time of the pending step [s] (+inf when not counting).
  [[nodiscard]] double deadline() const noexcept;

  /// Whether the device can step towards the band from below (`below`)
  /// and from above (`above`): false at the limit in that direction.
  struct Movable
  {
    bool below {true};
    bool above {true};
    [[nodiscard]] bool at(int side) const noexcept
    {
      return side < 0 ? below : (side > 0 && above);
    }
  };

  /// The four root functions at (t, |V|) (see the file comment).
  void roots(double t, double vm, std::span<double> g) const noexcept;
  /// Back to idle with the side of `vm` (initialisation).
  void start(double t, double vm, Movable mv);
  /// A band-edge root crossed (`k` = 0: v_hi, 1: v_lo) or `v_block`
  /// (k = 3) at t.
  void on_edge(int k, double t, double vm, Movable mv);
  /// Re-evaluate the side at a consistent point (hysteresis: the larger
  /// of k_band_eps and `band`, the device's mode-hold band).
  void update(double t, double vm, Movable mv, double band = 0.0);
  /// Root hold side (`DaeDevice::root_hold_sign`): the band edges (k 0,
  /// 1) and v_block (3) on the side the controller is on; 0 for the
  /// timer (2).
  [[nodiscard]] int hold_sign(int k) const noexcept;
  /// Held: the edges and v_block; not held: the timer (scheduled).
  [[nodiscard]] static RootPolicy policy(int k) noexcept;
  /// The step of the timer root happened at t: clear the timer, the next
  /// delay is τ2.
  void stepped(double t, double vm, Movable mv);
  /// A new band (the LTC setpoint moved): re-evaluated at the next
  /// consistent point.
  void set_band(double v_lo, double v_hi) noexcept
  {
    m_p_.v_lo = v_lo;
    m_p_.v_hi = v_hi;
  }

private:
  /// Start / stop counting after a change of side or of the movability.
  void refresh(double t, double vm, bool side_changed, Movable mv);

  Params m_p_;
  int m_side_ {0};
  bool m_counting_ {false};
  bool m_blocked_ {false};  ///< |V| < v_block
  double m_t_start_ {0.0};  ///< start of the current count [s]
  double m_acc_ {0.0};  ///< time counted before it (integrate) [s]
  double m_delay_ {30.0};  ///< delay of the pending step [s]
};

/// On-load tap changer of one branch (Ltc record).
class LtcDae final : public DaeDevice
{
public:
  struct Data
  {
    std::string name {};
    int branch {0};  ///< branch index in the network
    int bus {0};  ///< controlled bus index
    double v_set {1.0};
    double deadband {0.01};
    double tap_min {0.9};
    double tap_max {1.1};
    double tap_step {0.01};
    int direction {-1};  ///< +1: a higher tap raises |V|
    VoltageBand::Params band {};
    NetworkDae* network {nullptr};
    TopologyManager* topology {nullptr};  ///< event log (optional)
    std::string branch_name {};
  };
  LtcDae(const DaeContext& ctx, Data d);

  [[nodiscard]] std::string_view model() const noexcept override
  {
    return "ltc";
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
  [[nodiscard]] int num_roots() const noexcept override { return 4; }
  void roots(double t,
             std::span<const double> z,
             std::span<double> g) const override;
  [[nodiscard]] double root_scale(int k) const override;
  [[nodiscard]] bool root_continuous(int k) const override
  {
    return k == 0 || k == 1 || k == 3;
  }
  bool on_root(int k, double t, std::span<double> z) override;
  bool update_modes(double t, std::span<const double> z) override;
  [[nodiscard]] bool settled() const override { return !m_band_.counting(); }
  [[nodiscard]] int root_hold_sign(int k) const override
  {
    return m_band_.hold_sign(k);
  }
  [[nodiscard]] RootPolicy root_policy(int k) const override
  {
    return VoltageBand::policy(k);
  }
  /// "vref": the setpoint v_set [p.u.] (a SIPS lowering it, V6 §5.1).
  [[nodiscard]] std::optional<double> reference(
      std::string_view ref) const override;
  [[nodiscard]] std::expected<void, std::string> set_reference(
      std::string_view ref, double value) override;

  [[nodiscard]] int branch() const noexcept { return m_d_.branch; }
  [[nodiscard]] double tap() const noexcept { return m_tap_; }
  [[nodiscard]] int steps_up() const noexcept { return m_up_; }
  [[nodiscard]] int steps_down() const noexcept { return m_down_; }
  [[nodiscard]] const VoltageBand& band() const noexcept { return m_band_; }
  [[nodiscard]] VarIdx var_tap() const noexcept { return m_var_; }

private:
  [[nodiscard]] double vm(std::span<const double> z) const;
  /// The tap after one step towards the band from `side` (nullopt: at
  /// the limit).
  [[nodiscard]] std::optional<double> next_tap(int side) const;
  [[nodiscard]] VoltageBand::Movable movable() const;

  const DaeContext& m_ctx_;
  Data m_d_;
  VoltageBand m_band_;
  VarIdx m_var_ {};
  double m_v_set0_ {1.0};  ///< the setpoint as built (`reset` restores it)
  double m_tap_ {1.0};
  double m_tap0_ {1.0};
  int m_k_ {0};  ///< steps from m_tap0_
  int m_up_ {0};
  int m_down_ {0};
};

/// Mechanically switched capacitor / reactor bank (SwitchedShunt record).
class SwitchedShuntDae final : public DaeDevice
{
public:
  struct Data
  {
    std::string name {};
    int bus {0};  ///< connection bus index
    int controlled_bus {0};
    double b_step {0.0};  ///< per step at 1 p.u. [p.u. system]
    int steps {1};
    int steps_on {0};  ///< in service at the load flow
    VoltageBand::Params band {};
    NetworkDae* network {nullptr};
    TopologyManager* topology {nullptr};
    std::string bus_name {};
    double s_base {100.0};  ///< [MVA] (log)
  };
  SwitchedShuntDae(const DaeContext& ctx, Data d);

  [[nodiscard]] std::string_view model() const noexcept override
  {
    return "switched_shunt";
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
  [[nodiscard]] int num_roots() const noexcept override { return 4; }
  void roots(double t,
             std::span<const double> z,
             std::span<double> g) const override;
  [[nodiscard]] double root_scale(int k) const override;
  [[nodiscard]] bool root_continuous(int k) const override
  {
    return k == 0 || k == 1 || k == 3;
  }
  bool on_root(int k, double t, std::span<double> z) override;
  bool update_modes(double t, std::span<const double> z) override;
  [[nodiscard]] bool settled() const override { return !m_band_.counting(); }
  [[nodiscard]] int root_hold_sign(int k) const override
  {
    return m_band_.hold_sign(k);
  }
  [[nodiscard]] RootPolicy root_policy(int k) const override
  {
    return VoltageBand::policy(k);
  }

  /// Steps in service now.
  [[nodiscard]] int steps_in() const noexcept { return m_on_; }
  [[nodiscard]] int switchings() const noexcept { return m_switchings_; }
  [[nodiscard]] const VoltageBand& band() const noexcept { return m_band_; }
  [[nodiscard]] VarIdx var_steps() const noexcept { return m_var_; }

private:
  [[nodiscard]] double vm(std::span<const double> z) const;
  /// The steps in service after one switching towards the band from
  /// `side` (nullopt: none left in that direction).
  [[nodiscard]] std::optional<int> next_on(int side) const;
  [[nodiscard]] VoltageBand::Movable movable() const;

  const DaeContext& m_ctx_;
  Data m_d_;
  VoltageBand m_band_;
  VarIdx m_var_ {};
  int m_on_ {0};
  int m_switchings_ {0};
};

/// What `build_discrete_controls` needs from `Simulation::build`.
struct DiscreteControlBuild
{
  const DaeContext* ctx {nullptr};
  DaeProblem* problem {nullptr};
  NetworkDae* network {nullptr};
  TopologyManager* topology {nullptr};
};

/// Add the LTC and switched-shunt devices of `dyn` (the branch k of the
/// network is `nc.line_array[k]`).
[[nodiscard]] std::expected<void, std::string> build_discrete_controls(
    const NetworkCase& nc,
    const DynamicSystem& dyn,
    const DiscreteControlBuild& b);

/// The LTC voltage setpoints honoured by the load flow (BuildOptions::
/// ltc_load_flow, CLI `--ltc-load-flow 1`): a discrete outer loop over
/// gtopt's load flow that moves every LTC whose controlled |V| is out of
/// its band one step towards it (within its limits) and solves again,
/// until none moves.  Returns the case with the taps found; `notes`
/// gets one line per moved LTC.  Error: no fixed point within
/// `max_rounds` (taps cycling) or a load flow that fails.
[[nodiscard]] std::expected<NetworkCase, std::string> ltc_load_flow_case(
    const NetworkCase& nc,
    const DynamicSystem& dyn,
    const LoadFlowOptions& lf_opts,
    std::vector<std::string>& notes,
    int max_rounds = 100);

}  // namespace gtopt::stab
