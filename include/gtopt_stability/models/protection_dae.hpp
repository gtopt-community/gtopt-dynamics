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
 * Pickup / reset hysteresis: while a condition holds its root function
 * is the held form g = ±(measure − (threshold ± dropout)), so the reset
 * crossing at the dropout value is a root of its own that the
 * integrator locates (not a sign change of the pickup root).  At the
 * pickup the held g starts at −dropout and at the reset the idle g at
 * +dropout: neither switch lands near zero, so a measure hovering
 * at the threshold no longer toggles the mode (`root_continuous` is
 * false for such a root; a zero dropout keeps the single continuous
 * root of the behaviour before).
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
#include <optional>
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

/// Apparent positive-sequence impedance Z = V/I seen by an impedance
/// relay [system p.u.]: V of the relay bus and I the current into the
/// branch at that end (its π model, charging included), or two
/// prescribed unknowns Z = zr + j·zi (unit tests).
struct ApparentImpedance
{
  enum class Kind : std::uint8_t
  {
    branch_end,
    vars,
  };
  Kind kind {Kind::branch_end};
  const NetworkDae* network {nullptr};
  int branch {-1};
  bool from {true};  ///< relay at the branch's `from` end (bus_a)
  VarIdx zr {};
  VarIdx zi {};
  double z_base_ohm {0.0};  ///< kV²/S_base [ohm] (0: kV unknown)
  std::string label {};  ///< "<line>@<bus>" (impedance.csv)

  /// Z [p.u.]; nullopt when no current flows (open branch, |I| = 0).
  [[nodiscard]] std::optional<Complex> value(std::span<const double> z) const;
};

/// A closed region of the impedance plane with a signed boundary
/// function g(Z): < 0 inside, > 0 outside, continuous, in units of the
/// region's size (so the root tolerances do not depend on the unit).
/// All lengths in system p.u.; `angle` [rad] is the characteristic /
/// blinder angle; "right" is the side of +R.
///  - mho: circle through reach∠angle and −offset∠angle;
///  - quadrilateral: X <= x_reach, right blinder through (r_right, 0),
///    left through (−r_left, 0), both parallel to `angle`, and the
///    directional line `dir` below the R axis;
///  - blinders: |lateral| < r_blind·sin(angle) and, when x_limit > 0,
///    x_bottom < X < x_limit (x_bottom unset: −x_limit, i.e. |X| <
///    x_limit) (the power-swing regions).
/// `reverse` evaluates the region at −Z (a reverse zone).
struct ImpedanceRegion
{
  enum class Shape : std::uint8_t
  {
    mho,
    quadrilateral,
    blinders,
  };
  /// g when no current flows: far outside every region.
  static constexpr double k_no_current = 1e3;

  Shape shape {Shape::mho};
  double angle {1.5707963267948966};  ///< [rad]
  bool reverse {false};
  double reach {0.0};
  double offset {0.0};
  double x_reach {0.0};
  double r_right {0.0};
  double r_left {0.0};
  double dir {0.2617993877991494};  ///< 15 deg
  double r_blind {0.0};
  double x_limit {0.0};
  std::optional<double> x_bottom {};  ///< blinders: unset = −x_limit

  [[nodiscard]] double g(Complex zapp) const;
  /// Signed distance of Z to the right of the line through the origin
  /// at `angle`: R·sin(angle) − X·cos(angle).
  [[nodiscard]] double lateral(Complex zapp) const;
  /// The normalising length of g [p.u.].
  [[nodiscard]] double size() const;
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
    /// P at an end of `branch` [MW]: |P| at the from end (the default),
    /// or at the `from_end` end and signed (`absolute` false, positive
    /// into the branch)
    line_p_mw,
    line_open,  ///< 1 when `branch` is open, else 0 (discrete)
    /// g of `region` at the apparent impedance `zapp` (< 0 inside;
    /// `ImpedanceRegion::k_no_current` when no current flows)
    impedance,
    flag,  ///< *flag (0 / 1, discrete): another device's signal
    line_closed,  ///< 1 when `branch` is in service, else 0 (discrete)
    /// wrap(θ(bus) − θ(bus_b)) [deg] in (−180, 180]
    angle_diff_deg,
    /// |wrap(θ_bus − z[var])| [deg]: the angle step against its washout
    /// (a bus-frequency state), the IBR phase-jump measure
    phase_jump_deg,
  };
  Kind kind {Kind::var_affine};
  VarIdx var {};
  double a {1.0};
  double b {0.0};
  BusVars bus {};
  const MachineDae* machine {nullptr};
  const NetworkDae* network {nullptr};
  int branch {-1};
  bool from_end {true};  ///< line_p_mw: the branch end measured
  bool absolute {true};  ///< line_p_mw: |P| (false: signed)
  BusVars bus_b {};  ///< angle_diff_deg: the second bus
  double s_base {100.0};
  ApparentImpedance zapp {};
  ImpedanceRegion region {};
  const std::uint8_t* flag {nullptr};
  std::string label {};  ///< "f [Hz]", "rocof [Hz/s]", ... (log)

  [[nodiscard]] double value(std::span<const double> z) const;
  [[nodiscard]] bool discrete() const noexcept
  {
    return kind == Kind::line_open || kind == Kind::flag
        || kind == Kind::line_closed;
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
  /// Hold the root (RootPolicy::held): a condition without a reset band
  /// of its own (IBR ride-through curves, RoCoF, phase jump), whose
  /// measure may hover at the threshold.  False: not held (the dropout
  /// differential, the update dead band).
  bool hold {false};

  /// Root function: negative while the condition holds; `held` (the
  /// condition holds now) moves the threshold to the dropout value.
  [[nodiscard]] double g(std::span<const double> z, bool held) const
  {
    const double v = measure.value(z);
    const double d = held ? dropout : 0.0;
    return below ? v - (threshold + d) : (threshold - d) - v;
  }
};

// ---- pickup / reset hysteresis (docs/protections.md §3, "Histéresis")
// A picked-up stage resets only when its measure is back beyond the
// dropout value (`Condition::dropout`).  Precedence: the record's field
// (`f_dropout_hz`, `rocof_dropout_hz_s`, `reset_ratio`, a scheme
// condition's `dropout`), then `options.relay_*`, then the built-in
// defaults below; `options.relay_reset_band` false makes the built-in
// defaults 0 / ratio 1 (the reset at the threshold before the band,
// bit-identical).  IBR ride-through curves, pole slip, Efd, line flow,
// angle and impedance conditions have no default band.

/// Frequency stages (UF / OF relays, EDAC, EDAG, generator speed,
/// scheme frequency conditions) [Hz].  IEC 60255-181:2019 §5.8 leaves
/// the reset hysteresis to the manufacturer's declaration (no
/// normative value).  0.02 Hz is the manufacturer's default: Siemens
/// SIPROTEC Compact 7RW80 V4.6 Manual, C53000-G1140-C233-4, ed.
/// 07.2018, §2.3.3 p. 49, address 5415A "DO differential" (range
/// 0.02-1.00 Hz, default 0.02 Hz; §2.3.2 p. 48: "can usually remain");
/// SIPROTEC 5 (C53000-G5040-C017-8, ed. 07.2017) recommends the same
/// 20 mHz.
inline constexpr double k_relay_f_dropout_hz = 0.02;
/// RoCoF stages [Hz/s]: SIPROTEC 5 df/dt protection, "dropout
/// differential" recommended / default 0.10 Hz/s (range 0.02-0.99).
inline constexpr double k_relay_rocof_dropout_hz_s = 0.10;
/// Voltage stages, reset ratio = reset value / start value (IEC
/// 60255-127): SIPROTEC 5 applies 105 % for under-voltage and 95 % for
/// over-voltage where its dropout-ratio parameter is not available.
inline constexpr double k_relay_uv_reset_ratio = 1.05;
inline constexpr double k_relay_ov_reset_ratio = 0.95;

/// The default bands of a case (record fields not included).
struct RelayResetBands
{
  double f_dropout_hz {0.0};  ///< [Hz]
  double rocof_dropout_hz_s {0.0};  ///< [Hz/s]
  double uv_reset_ratio {1.0};  ///< >= 1
  double ov_reset_ratio {1.0};  ///< in (0, 1]
};

/// `options.relay_*`, else the built-in defaults (0 / 1 with
/// `relay_reset_band` false).
[[nodiscard]] RelayResetBands relay_reset_bands(const DynamicOptions& o);

/// Dropout differential [p.u.] of a voltage stage of pickup `v_pu` and
/// reset ratio `reset_ratio`: |v_pu·(ratio − 1)| (exactly 0 for ratio 1).
[[nodiscard]] double voltage_dropout(double reset_ratio, double v_pu) noexcept;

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
  /// Arrival time of each action after the trip [s], ascending (a
  /// special protection scheme: channel + own delay + breaker).  Empty:
  /// every action after `breaker_time` (relays, EDAC, EDAG).
  std::vector<double> action_after {};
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
  double t_trip {0.0};  ///< trip instant (timed actions)
  std::size_t next_action {0};  ///< first timed action not yet sent
};

/// One protection device (relay or scheme row) with its stages.
class RelayDae final : public DaeDevice
{
public:
  /// Scheme-level logic (special protection schemes; relays keep the
  /// defaults: independent stages, always armed).
  struct Logic
  {
    /// The first stage that trips ends the others (one scheme acts
    /// once).
    bool one_shot {false};
    /// Arming conditions read at `initialize` (the pre-disturbance
    /// operating point): not all holding = the device stays out
    /// ("disarmed").
    std::vector<Condition> arm {};
  };

  RelayDae(std::string model,
           std::string name,
           std::vector<RelayStage> stages,
           TopologyManager& topology);
  RelayDae(std::string model,
           std::string name,
           std::vector<RelayStage> stages,
           TopologyManager& topology,
           Logic logic);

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
  /// A definite-time stage only runs its timer; an inverse-time one
  /// starts and stops its integral (a new equation), and with `one_shot`
  /// any stage may stop another's.
  [[nodiscard]] bool root_is_logic(int k) const override;
  /// No stage picked up (timer running) or tripping (breaker opening).
  [[nodiscard]] bool settled() const override;
  /// A condition's root is in its measure's units: max(1, |threshold|)
  /// (59.3 for a frequency stage in Hz); the timer roots 1 (s).
  [[nodiscard]] double root_scale(int k) const override;
  /// A condition root (g = ±(measure − threshold)) is continuous across
  /// its crossing unless a dropout differential redefines it there.
  [[nodiscard]] bool root_continuous(int k) const override;
  /// A held condition (`Condition::hold`): −1 while it holds, +1 else (0
  /// once its stage stopped reading it); 0 for the others.
  [[nodiscard]] int root_hold_sign(int k) const override;
  /// Held: the `Condition::hold` conditions; not held: the others (their
  /// dropout or the update dead band), discrete measures, the timers.
  [[nodiscard]] RootPolicy root_policy(int k) const override;
  bool update_modes(double t, std::span<const double> z) override;

  [[nodiscard]] std::span<const RelayStage> stages() const noexcept
  {
    return m_stages_;
  }
  /// False when the arming conditions did not hold at the initial point.
  [[nodiscard]] bool armed() const noexcept { return m_armed_; }

private:
  /// Process the stage after its condition flags changed; true when the
  /// equations changed (inverse-time accumulator switched).
  bool process(RelayStage& s, double t, std::span<const double> z);
  bool trip(RelayStage& s, double t);
  void operate(RelayStage& s, double t);
  /// Timed actions (`action_after`): send those due at t; done when all
  /// are sent, else the next deadline.
  void release(RelayStage& s, double t);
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
  Logic m_logic_ {};
  bool m_armed_ {true};
};

/// Power-swing blocking (68) and out-of-step tripping (78) at one line
/// end (protection.hpp `PowerSwingRelay`, docs/protections.md §3.2).
/// Roots: the outer and inner regions' g (continuous), the swing timer
/// (t − t_enter − t_psb, then the unblock timer) and the trip timer.
/// The blocking signal (`blocking_flag`) is read by the zones that name
/// this element (a discrete condition, re-evaluated at every restart).
class PowerSwingDae final : public DaeDevice
{
public:
  enum class Oos : std::uint8_t
  {
    none,
    way_in,
    way_out,
  };
  struct Data
  {
    std::string name {};
    ApparentImpedance zapp {};
    ImpedanceRegion outer {};
    ImpedanceRegion inner {};
    double t_psb {0.03};  ///< [s]
    double t_unblock {0.0};  ///< [s]; <= 0: unlimited
    bool block {true};
    Oos oos {Oos::none};
    double delay {0.0};
    double breaker_time {0.0};
    std::vector<SwitchAction> actions {};
  };
  /// Where the impedance is (the state machine's phase).
  enum class Phase : std::uint8_t
  {
    outside,  ///< outside the outer region
    band,  ///< between the blinders, swing timer running
    swing,  ///< a power swing (detected after t_psb in the band)
    fault,  ///< entered the inner region before t_psb (not a swing)
  };

  PowerSwingDae(Data d, TopologyManager& topology);

  [[nodiscard]] std::string_view model() const noexcept override
  {
    return "power_swing";
  }
  [[nodiscard]] const std::string& name() const noexcept override
  {
    return m_d_.name;
  }
  void declare(DaeProblem& /*problem*/) override {}
  void residual(double /*t*/,
                std::span<const double> /*z*/,
                std::span<double> /*phi*/) const override
  {
  }
  void jacobian(double /*t*/,
                std::span<const double> /*z*/,
                JacobianSink& /*jac*/) const override
  {
  }
  [[nodiscard]] std::expected<void, std::string> initialize(
      std::span<double> z) override;
  [[nodiscard]] int num_roots() const noexcept override { return 4; }
  void roots(double t,
             std::span<const double> z,
             std::span<double> g) const override;
  bool on_root(int k, double t, std::span<double> z) override;
  bool update_modes(double t, std::span<const double> z) override;
  [[nodiscard]] bool settled() const override;
  [[nodiscard]] bool root_continuous(int k) const override { return k < 2; }
  /// Not held: the blinders (far-side re-arm, the phase machine) and the
  /// timers (scheduled).
  [[nodiscard]] RootPolicy root_policy(int k) const override;

  /// 1 while the element blocks its zones (PSB), else 0.
  [[nodiscard]] const std::uint8_t* blocking_flag() const noexcept
  {
    return &m_block_;
  }
  [[nodiscard]] bool blocking() const noexcept { return m_block_ != 0; }
  [[nodiscard]] Phase phase() const noexcept { return m_phase_; }
  /// Swings detected and pole slips (outer exits on the far side).
  [[nodiscard]] int swings() const noexcept { return m_swings_; }
  [[nodiscard]] int slips() const noexcept { return m_slips_; }
  [[nodiscard]] const ApparentImpedance& impedance() const noexcept
  {
    return m_d_.zapp;
  }

private:
  [[nodiscard]] double g_region(const ImpedanceRegion& r,
                                std::span<const double> z) const;
  /// The state machine after the region flags changed.
  void advance(double t, std::span<const double> z);
  void start_trip(double t, std::string_view why);
  void operate(double t);
  void log(double t, std::string action, std::string detail) const;
  [[nodiscard]] std::string z_text(std::span<const double> z) const;

  Data m_d_;
  TopologyManager* m_topology_;
  std::uint8_t m_out_ {0};
  std::uint8_t m_in_ {0};
  std::uint8_t m_block_ {0};
  Phase m_phase_ {Phase::outside};
  int m_side_ {0};  ///< lateral side of the outer entry (+1 right)
  bool m_seen_inner_ {false};
  double m_swing_deadline_ {0.0};
  double m_unblock_deadline_ {0.0};
  bool m_unblock_armed_ {false};
  /// OOS trip: idle / picked (delay) / tripping (breaker) / done.
  RelayStage::State m_trip_ {RelayStage::State::idle};
  double m_trip_deadline_ {0.0};
  int m_swings_ {0};
  int m_slips_ {0};
};

/// Teleprotection of one line end (protection.hpp `Teleprotection`):
/// polls the local and remote zones (RelayDae stages) at every restart;
/// roots: the receive timer (channel time) and the trip timer.
class TeleprotectionDae final : public DaeDevice
{
public:
  enum class Scheme : std::uint8_t
  {
    pott,
    acceleration,
  };
  struct Data
  {
    std::string name {};
    Scheme scheme {Scheme::pott};
    const RelayDae* local {nullptr};
    const RelayDae* remote {nullptr};
    double channel_time {0.02};
    double delay {0.0};
    double breaker_time {0.0};
    int stage {1};  ///< the local zone's number (log)
    std::vector<SwitchAction> actions {};
  };
  TeleprotectionDae(Data d, TopologyManager& topology);

  [[nodiscard]] std::string_view model() const noexcept override
  {
    return "teleprotection";
  }
  [[nodiscard]] const std::string& name() const noexcept override
  {
    return m_d_.name;
  }
  void declare(DaeProblem& /*problem*/) override {}
  void residual(double /*t*/,
                std::span<const double> /*z*/,
                std::span<double> /*phi*/) const override
  {
  }
  void jacobian(double /*t*/,
                std::span<const double> /*z*/,
                JacobianSink& /*jac*/) const override
  {
  }
  [[nodiscard]] std::expected<void, std::string> initialize(
      std::span<double> z) override;
  [[nodiscard]] int num_roots() const noexcept override { return 2; }
  void roots(double t,
             std::span<const double> z,
             std::span<double> g) const override;
  bool on_root(int k, double t, std::span<double> z) override;
  bool update_modes(double t, std::span<const double> z) override;
  [[nodiscard]] bool settled() const override;
  /// Not held: both roots are scheduled times.
  [[nodiscard]] RootPolicy root_policy(int k) const override;

  [[nodiscard]] bool received() const noexcept { return m_rx_ == Rx::received; }

private:
  enum class Rx : std::uint8_t
  {
    none,
    pending,  ///< sent, in the channel
    received,
  };
  /// The remote zone sends (POTT: picked up; acceleration: tripped).
  [[nodiscard]] bool sending() const;
  /// The local zone is picked up (its own timer running).
  [[nodiscard]] bool armed() const;
  /// Re-evaluate the send / receive / trip logic at t.
  void evaluate(double t);
  void log(double t, std::string action) const;

  Data m_d_;
  TopologyManager* m_topology_;
  Rx m_rx_ {Rx::none};
  double m_rx_deadline_ {0.0};
  RelayStage::State m_state_ {RelayStage::State::idle};
  double m_deadline_ {0.0};
};

/// Samples of the apparent impedance of every impedance element of a
/// problem (distance zones and power-swing elements; one point per
/// branch end), for `impedance.csv` and the tests.
class ImpedanceProbe
{
public:
  struct Point
  {
    ApparentImpedance zapp {};
    std::vector<std::string> devices {};  ///< the elements at this end
  };
  struct Sample
  {
    double t {0.0};
    int point {0};
    Complex z {};  ///< [p.u.]
  };
  explicit ImpedanceProbe(const DaeProblem& problem, double dt = 0.0);
  /// Record every point at t (no current: no row); at most one sample
  /// per `dt` (0: every call).
  void sample(double t, std::span<const double> z);
  [[nodiscard]] std::span<const Point> points() const noexcept
  {
    return m_points_;
  }
  [[nodiscard]] std::span<const Sample> samples() const noexcept
  {
    return m_samples_;
  }
  [[nodiscard]] bool empty() const noexcept { return m_points_.empty(); }

private:
  std::vector<Point> m_points_ {};
  std::vector<Sample> m_samples_ {};
  double m_dt_ {0.0};
  double m_next_ {-1e300};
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
  /// Series impedance r + jx of each line [p.u.] (distance relays).
  std::span<const Complex> line_z {};
  /// Nominal voltage of each bus [kV] (0: unknown; unit "ohm").
  std::span<const double> bus_kv {};
  /// The bus uid of each generator (IBR protections).
  std::span<const Uid> gen_bus_uids {};
};

/// Add the meters, relays and schemes of `dyn` (after the machines and
/// loads, before `DaeProblem::finalize`).
[[nodiscard]] std::expected<void, std::string> build_protections(
    const DynamicSystem& dyn, ProtectionBuild& pb);

}  // namespace gtopt::stab
