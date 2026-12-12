// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      dae_problem.hpp
 * @brief     Residual DAE F(t, z, z') = M z' + phi(t, z) and its Jacobian
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * The DAE layer, analogous to gtopt's LP layer (`*_lp.cpp` → `*_dae.cpp`):
 * every device (`DaeDevice`) declares its unknowns in `declare`, then
 * contributes to the residual and to the Jacobian.  The problem is the
 * semi-explicit, index-1 form
 *
 *     F(t, z, z') = M z' + phi(t, z) = 0,      M = diag(m),
 *
 * with m_i > 0 for a differential unknown (its equation reads
 * m_i z_i' = −phi_i) and m_i = 0 for an algebraic one.  The Jacobian
 * blocks are dF/dz = dphi/dz (assembled analytically by the devices,
 * kept accessible for small-signal analysis) and dF/dz' = M (constant).
 * An integrator with leading coefficient alpha (z' ≈ alpha·z + beta)
 * factors J = dphi/dz + alpha·M.
 *
 * Equation / unknown pairing.  Unknown i owns equation i, so the LU is
 * symmetrically permuted and its diagonal is structurally present.  The
 * bus voltages are rectangular (Vr, Vi); the Kirchhoff current rows are
 * paired so that the dominant susceptance lands on the diagonal: Vr owns
 * the IMAGINARY current balance and Vi the REAL one (`BusVars`).  Device
 * states come first in the LU order, the buses after them in
 * minimum-degree order: eliminating a device only fills its own bus
 * block, which is what gtopt's static-pivot builtin LU needs.
 *
 * Fixed pattern.  `finalize` runs every device's `jacobian` once in
 * recording mode; every later call must emit the same (row, col) sequence
 * (values may be zero).  The sequence is checked by count.  The CSC
 * pattern and the scatter map (gtopt `PatternBuilder`) are built once,
 * so the `Symbolic` is computed once and each Newton step refactors.
 */

#pragma once

#include <complex>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <format>
#include <limits>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include <gtopt/sparse_lu.hpp>
#include <gtopt_stability/indices.hpp>

namespace gtopt::stab
{

/// Greedy minimum-degree order of an undirected graph (the elimination
/// graph is updated after each pick; ties go to the lowest index).
/// O((n + fill) log n): a (degree, node) priority set, not a scan per
/// pick.  `DaeProblem::finalize` orders the buses with it.
[[nodiscard]] std::vector<int> min_degree_order(
    const std::vector<std::vector<int>>& adjacency);

enum class VarKind : std::uint8_t
{
  differential,
  algebraic,
};

struct VarInfo
{
  std::string name {};
  VarKind kind {VarKind::algebraic};
  double mass {0.0};  ///< m_i of M z' (0 for algebraic)
};

/// The unknowns of one bus and the rows of its current balance.
struct BusVars
{
  VarIdx vr {};  ///< unknown Vr (owns the imaginary current-balance row)
  VarIdx vi {};  ///< unknown Vi (owns the real current-balance row)
  /// Row of the real current balance sum(Y V) − I_inj (re), owned by Vi.
  [[nodiscard]] EqIdx kcl_re() const noexcept { return eq_of(vi); }
  /// Row of the imaginary current balance (im), owned by Vr.
  [[nodiscard]] EqIdx kcl_im() const noexcept { return eq_of(vr); }
};

/// Where the Jacobian entries of a device go.  In recording mode
/// (`finalize`) it stores the (row, col) sequence; in value mode it
/// scatters into the CSC value array through the slot map, skipping the
/// rows masked by the assembly mode.
class JacobianSink
{
public:
  void add(EqIdx row, VarIdx col, double value);
  /// An entry of an overriding row (`DaeProblem::mark_override_row`):
  /// never masked by the override mask.
  void add_override(EqIdx row, VarIdx col, double value);
  /// Entries emitted so far in this pass.
  [[nodiscard]] std::size_t count() const noexcept { return m_k_; }

private:
  friend class DaeProblem;
  bool m_record_ {true};
  std::vector<sparse_lu::detail::RawEntry> m_entries_ {};
  std::span<const Index> m_slot_ {};
  std::span<double> m_values_ {};
  std::span<const std::uint8_t> m_skip_row_ {};
  std::span<const std::uint8_t> m_override_row_ {};
  std::size_t m_k_ {0};
  /// The current device is switched out: entries are counted, not
  /// written (`DaeProblem::set_device_active`).
  bool m_mute_ {false};
};

class DaeProblem;

/// One dynamic device (machine, controller, load, the network).
class DaeDevice
{
public:
  DaeDevice() = default;
  DaeDevice(const DaeDevice&) = delete;
  DaeDevice& operator=(const DaeDevice&) = delete;
  DaeDevice(DaeDevice&&) = delete;
  DaeDevice& operator=(DaeDevice&&) = delete;
  virtual ~DaeDevice() = default;

  [[nodiscard]] virtual std::string_view model() const noexcept = 0;
  [[nodiscard]] virtual const std::string& name() const noexcept = 0;

  /// Register the unknowns (`DaeProblem::add_var`), once.
  virtual void declare(DaeProblem& problem) = 0;
  /// Add phi contributions (`phi` is zeroed by the problem first).
  virtual void residual(double t,
                        std::span<const double> z,
                        std::span<double> phi) const = 0;
  /// Emit dphi/dz entries, always the same (row, col) sequence.
  virtual void jacobian(double t,
                        std::span<const double> z,
                        JacobianSink& jac) const = 0;
  /// Write the rows this device overrides (after every `residual`;
  /// the problem zeroes them first).
  virtual void override_residual(double /*t*/,
                                 std::span<const double> /*z*/,
                                 std::span<double> /*phi*/) const
  {
  }
  /// Steady-state initial values of this device's unknowns from the
  /// load-flow point already written in `z` (buses, upstream devices).
  [[nodiscard]] virtual std::expected<void, std::string> initialize(
      std::span<double> z) = 0;

  /// Zero-crossing functions of the device's modes (limiters).
  [[nodiscard]] virtual int num_roots() const noexcept { return 0; }
  virtual void roots(double /*t*/,
                     std::span<const double> /*z*/,
                     std::span<double> /*g*/) const
  {
  }
  /// Scale of root function `k` (its units): the re-arm band after a
  /// restart is `DaeOptions::root_rearm_tol` times this (a frequency
  /// threshold in Hz: max(1, |threshold|)).
  [[nodiscard]] virtual double root_scale(int /*k*/) const { return 1.0; }
  /// Root `k` is the same continuous function on both sides of its own
  /// crossing (a relay condition), so its far-side sign at the located
  /// root is the reference of the re-arm mask.  False (default): the
  /// device may redefine it at the crossing (a limiter's release
  /// condition), and only its value at the restart counts.
  [[nodiscard]] virtual bool root_continuous(int /*k*/) const { return false; }
  /// The device limits some of its quantities (limiters, non-windup
  /// states): the run checks them (`limit_overshoot`).
  [[nodiscard]] virtual bool has_limits() const noexcept { return false; }
  /// The largest relative overshoot of the limited quantities beyond
  /// their limits at z (`limit_overshoot_of`); 0 within them.  An
  /// invariant of every run (RunReport::limit_violations).
  [[nodiscard]] virtual double limit_overshoot(
      std::span<const double> /*z*/) const
  {
    return 0.0;
  }
  /// No pending discrete action (a picked-up relay stage with its timer
  /// running, a breaker opening): the oracle's early stop waits for it.
  [[nodiscard]] virtual bool settled() const { return true; }
  /// Whether `set_operating_power(s0)` can take @p s0 (false: the
  /// device has no load-flow power input, or not this one: a rebuild).
  [[nodiscard]] virtual bool accepts_operating_power(
      std::complex<double> /*s0*/) const
  {
    return false;
  }
  /// Rebind the load-flow power this device was built with (P + jQ,
  /// system p.u.; a load: consumed, a source: injected) for a new
  /// operating point; `initialize` then starts from it.  Only called
  /// when `accepts_operating_power(s0)`.
  virtual void set_operating_power(std::complex<double> /*s0*/) {}
  /// Root `k` crossed at `t` (z on the crossing): switch mode.  Returns
  /// true when the equations changed.
  virtual bool on_root(int /*k*/, double /*t*/, std::span<double> /*z*/)
  {
    return false;
  }
  /// Re-evaluate the modes from scratch at a consistent point (after an
  /// event re-initialisation): true when any changed.
  virtual bool update_modes(double /*t*/, std::span<const double> /*z*/)
  {
    return false;
  }

  // ---- accepted-step hook (delay(), lastvalue()) -------------------------
  /// The device wants `on_step_accepted` (the driver evaluates z' only
  /// when some device does, so the others cost nothing).
  [[nodiscard]] virtual bool observes_steps() const noexcept { return false; }
  /// Called once per ACCEPTED step (each node of a Chebyshev window, in
  /// time order), never on a rejected step or a Newton iterate; at a root
  /// twice at t*: with the located z before the mode switch, then with the
  /// consistent post-switch z; after a scheduled event with the restarted
  /// z; once at t0 with the consistent initial z.  Devices are called in
  /// insertion order on one thread.  Update device-private state only:
  /// never z, and residual() / jacobian() must not depend on mutable
  /// state other than what this hook sets between steps.
  virtual void on_step_accepted(double /*t*/,
                                std::span<const double> /*z*/,
                                std::span<const double> /*zdot*/)
  {
  }
  // ---- scheduled reference changes (event reference_change) -----------
  /// The value of the controller reference `ref` ("vref": voltage
  /// reference of an exciter, "pref": power / speed reference of a
  /// governor) after initialisation; nullopt: the device has none.
  [[nodiscard]] virtual std::optional<double> reference(
      std::string_view /*ref*/) const
  {
    return std::nullopt;
  }
  /// Set reference `ref` (a parameter: the next consistent restart takes
  /// it).  Default: an error, so an event never silently does nothing.
  [[nodiscard]] virtual std::expected<void, std::string> set_reference(
      std::string_view ref, double /*value*/)
  {
    return std::unexpected(
        std::format("{} '{}' has no reference '{}'", model(), name(), ref));
  }

  /// Largest step this device tolerates (delay(x, T): T); +inf = none.
  [[nodiscard]] virtual double max_step() const noexcept
  {
    return std::numeric_limits<double>::infinity();
  }
};

/// Which Jacobian is assembled.
enum class AssemblyMode : std::uint8_t
{
  /// dphi/dz + alpha·M (integrator step).
  step,
  /// Consistent re-initialisation: differential rows replaced by the
  /// identity (states frozen), algebraic rows dphi/dz.
  algebraic_reinit,
};

/// A sparse matrix in the LU's CSC order (values of `DaeProblem::pattern`).
struct CscValues
{
  std::vector<double> values {};
};

class DaeProblem
{
public:
  /// Add an unknown (and its paired equation); returns its index.
  VarIdx add_var(std::string name, VarKind kind, double mass = 1.0);
  /// Take ownership of a device; `declare` is called at once.  Devices
  /// are evaluated and initialised in insertion order.
  DaeDevice& add_device(std::unique_ptr<DaeDevice> device);

  // ---- dynamic topology (switching.hpp) ---------------------------
  //
  // A switched-out device keeps its unknowns and its Jacobian entries
  // (the pattern, hence the LU's symbolic analysis, never changes): its
  // residual is not evaluated, its Jacobian entries are written as
  // zeros, its roots read +1 (never cross) and its own unknowns are
  // frozen.  A frozen unknown's row is replaced by z_i − v_i = 0
  // (algebraic) or z_i' = 0 (differential), whatever the devices write
  // there.  With nothing switched out or frozen every evaluation is the
  // one of the fixed topology bit for bit.

  /// Switch device `d` in or out.  Switching out freezes its own
  /// unknowns at their values in `z`; switching in thaws them.
  void set_device_active(DeviceIdx d, bool on, std::span<const double> z);
  [[nodiscard]] bool device_active(DeviceIdx d) const
  {
    return m_device_on_.empty() || m_device_on_[d.pos()] != 0;
  }
  /// Unknowns declared by device `d` ([first, last)).
  [[nodiscard]] std::pair<VarIdx, VarIdx> device_vars(DeviceIdx d) const
  {
    return m_device_vars_[d.pos()];
  }
  /// Hold unknown `v` at `value` (its row becomes z_v − value = 0, or
  /// z_v' = 0 for a differential unknown).
  void freeze_var(VarIdx v, double value);
  void thaw_var(VarIdx v);
  [[nodiscard]] bool frozen(VarIdx v) const
  {
    return !m_frozen_row_.empty() && m_frozen_row_[v.pos()] != 0;
  }

  /// Unknowns whose rows must not get device contributions: rows that a
  /// device overrides (the fixed-voltage rows of an infinite bus).  The
  /// overriding device writes them with `add_override`.
  void mark_override_row(EqIdx row);

  /// Record the Jacobian pattern, choose the LU order and build the CSC
  /// pattern.  `bus_vars` lists the network unknowns (ordered last, in
  /// minimum-degree order of `bus_adjacency`).
  [[nodiscard]] std::expected<void, std::string> finalize(
      std::span<const BusVars> bus_vars,
      const std::vector<std::vector<int>>& bus_adjacency);

  [[nodiscard]] int size() const noexcept
  {
    return static_cast<int>(m_vars_.size());
  }
  [[nodiscard]] const std::vector<VarInfo>& vars() const noexcept
  {
    return m_vars_;
  }
  [[nodiscard]] const VarInfo& var(int i) const
  {
    return m_vars_[static_cast<std::size_t>(i)];
  }
  [[nodiscard]] bool is_differential(VarIdx v) const
  {
    return m_vars_[v.pos()].kind == VarKind::differential;
  }
  /// 1 for a differential unknown, 0 for an algebraic one, in unknown
  /// order (after `finalize`): the solvers' loops over all unknowns.
  [[nodiscard]] std::span<const std::uint8_t> differential_mask() const noexcept
  {
    return m_differential_row_;
  }
  [[nodiscard]] std::span<const std::unique_ptr<DaeDevice>> devices()
      const noexcept
  {
    return m_devices_;
  }

  /// phi(t, z).
  void phi(double t, std::span<const double> z, std::span<double> out) const;
  /// F = M z' + phi(t, z).
  void residual(double t,
                std::span<const double> z,
                std::span<const double> zdot,
                std::span<double> out) const;
  /// Consistent derivatives of the differential unknowns at (t, z):
  /// z'_i = −phi_i / m_i (0 for algebraic unknowns).
  void derivatives(double t,
                   std::span<const double> z,
                   std::span<double> zdot) const;

  /// Some device observes accepted steps (DaeDevice::observes_steps).
  [[nodiscard]] bool observes_steps() const noexcept;
  /// DaeDevice::on_step_accepted of the observing devices, in order.
  void step_accepted(double t,
                     std::span<const double> z,
                     std::span<const double> zdot);
  /// min over the devices of DaeDevice::max_step (+inf: no bound).
  [[nodiscard]] double max_step() const noexcept;

  /// dphi/dz in the LU's CSC order (the small-signal block source).
  void jacobian_phi(double t,
                    std::span<const double> z,
                    std::span<double> values) const;
  /// Combine stored dphi/dz values with alpha·M (no device call).
  void combine(std::span<const double> jphi,
               double alpha,
               std::span<double> values) const;
  /// Assemble the Jacobian of `mode` at (t, z).
  void assemble(AssemblyMode mode,
                double t,
                std::span<const double> z,
                double alpha,
                std::span<double> values) const;

  /// The LU pattern (symmetric permutation of the unknown order).
  [[nodiscard]] const sparse_lu::Pattern& pattern() const noexcept
  {
    return m_pattern_;
  }
  /// LU position of unknown i (row and column).
  [[nodiscard]] std::span<const int> lu_of_var() const noexcept
  {
    return m_lu_of_var_;
  }
  /// CSC slots holding the diagonal (i, i) of each unknown.
  [[nodiscard]] std::span<const Index> diag_slot() const noexcept
  {
    return m_diag_slot_;
  }
  /// Scatter rhs (unknown order) into LU order and back.
  void to_lu(std::span<const double> v, std::span<double> lu) const;
  void from_lu(std::span<const double> lu, std::span<double> v) const;

  // ---- roots / modes ------------------------------------------------
  [[nodiscard]] int num_roots() const noexcept { return m_num_roots_; }
  void roots(double t, std::span<const double> z, std::span<double> g) const;
  /// Dispatch a crossed root to its device; true when equations changed
  /// (false for a switched-out device or an out-of-range root).
  bool on_root(RootIdx k, double t, std::span<double> z);
  /// `DaeDevice::root_scale` of global root k (1 out of range).
  [[nodiscard]] double root_scale(RootIdx k) const;
  /// `DaeDevice::root_continuous` of global root k (false out of range).
  [[nodiscard]] bool root_continuous(RootIdx k) const;
  /// Mode generation of global root k: bumped for every root a device
  /// does not declare continuous each time that device switches mode
  /// (`on_root` / `update_modes` true), i.e. whenever it may have
  /// redefined the function.  `RootRearm` never masks a root whose
  /// generation changed since the previous restart.
  [[nodiscard]] std::uint32_t root_generation(RootIdx k) const;
  /// Every active device `settled()`.
  [[nodiscard]] bool settled() const;

  /// The switching state: devices on / off, frozen rows, root
  /// generations.  Saved after the build and restored to re-run a
  /// simulation from its initial point (`Simulation::reset`).
  struct SwitchState
  {
    std::vector<std::uint8_t> device_on {};
    std::vector<std::uint8_t> frozen_row {};
    std::vector<double> frozen_value {};
    std::vector<std::uint32_t> root_generation {};
  };
  [[nodiscard]] SwitchState switch_state() const;
  void restore_switch_state(const SwitchState& s);
  bool update_modes(double t, std::span<const double> z);
  /// Device and local root index of global root k ({nullptr, -1} when
  /// out of range).  O(log devices): the root offsets are ascending.
  [[nodiscard]] std::pair<const DaeDevice*, int> root_owner(RootIdx k) const;

  /// Initialise every device in insertion order.
  [[nodiscard]] std::expected<void, std::string> initialize(
      std::span<double> z);

  /// Weighted RMS norm weights: w_i = 1 / (rtol·|z_i| + atol_i).
  static void error_weights(std::span<const double> z,
                            double rtol,
                            double atol,
                            std::span<double> w);

private:
  /// The device owning global root k (none when out of range).
  [[nodiscard]] std::optional<std::size_t> root_device(RootIdx k) const;
  void run_jacobian(JacobianSink& sink,
                    double t,
                    std::span<const double> z) const;
  /// Recompute the skip masks after a freeze / thaw.
  void update_masks();

  std::vector<VarInfo> m_vars_ {};
  std::vector<std::unique_ptr<DaeDevice>> m_devices_ {};
  std::vector<std::uint8_t> m_override_row_ {};
  std::vector<std::uint8_t> m_differential_row_ {};
  std::vector<std::uint8_t> m_skip_reinit_ {};  ///< override | differential
  /// Step-mode skip mask: override | frozen.
  std::vector<std::uint8_t> m_skip_step_ {};
  std::vector<std::pair<VarIdx, VarIdx>> m_device_vars_ {};
  std::vector<std::uint8_t> m_device_on_ {};  ///< empty: all on
  std::vector<std::uint8_t> m_frozen_row_ {};  ///< empty: none frozen
  std::vector<double> m_frozen_value_ {};
  bool m_any_frozen_ {false};
  bool m_any_off_ {false};
  std::vector<int> m_root_offset_ {};
  int m_num_roots_ {0};
  std::vector<std::uint32_t> m_root_generation_ {};  ///< per global root
  void bump_root_generation(std::size_t device);

  // pattern
  std::vector<int> m_lu_of_var_ {};
  std::vector<int> m_var_of_lu_ {};
  sparse_lu::Pattern m_pattern_ {};
  IndexVector<Index> m_slot_ {};  ///< device entries, then the diagonal
  std::size_t m_num_device_entries_ {0};
  std::vector<Index> m_diag_slot_ {};
  mutable JacobianSink m_sink_ {};
  bool m_finalized_ {false};
};

}  // namespace gtopt::stab
