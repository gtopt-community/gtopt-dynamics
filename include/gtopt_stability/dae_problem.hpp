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
 * block, which is what gtopt's static-pivot gtopt-lu needs.
 *
 * Fixed pattern.  `finalize` runs every device's `jacobian` once in
 * recording mode; every later call must emit the same (row, col) sequence
 * (values may be zero).  The sequence is checked by count.  The CSC
 * pattern and the scatter map (gtopt `PatternBuilder`) are built once,
 * so the `Symbolic` is computed once and each Newton step refactors.
 *
 * Characteristic scales (`VarScaling`, docs/solvers-dae.md "Escalado
 * característico").  Every unknown carries a FIXED scale s_i, declared by
 * its device in `declare` (`set_var_scale`; 1 when not declared): the
 * size of its excursion (a deviation state is 0 at equilibrium), raised
 * once to |z_init| after the initialisation (`raise_var_scales`): s =
 * max(|z_init|, deviation scale), so an absolute state far from 0 that
 * moves little (ESAC7B VA at 1.318 p.u., Δ 7.6e-4) is measured on its
 * own size.  Under `VarScaling::nominal` the integrators work in
 * z̃ = z/s: one rtol/atol for every z̃_i and the Newton matrix R·J·S.  The
 * scales are exact powers of two, so z̃ = z/s is exact and the integrator
 * keeps z in physical units: its error weights are those of z̃ expressed
 * in z (`error_weights` with `nominal`) and its LU factors R·J·S
 * (`DaeLinearSolver`, `LuConditioning::var_scaling`), which is bit for
 * bit the z̃ formulation.  Everything outside the integrator (devices,
 * outputs, roots and event thresholds, relays, the observer, the
 * consistent re-initialisation, σ_min, small-signal output) reads z.
 */

#pragma once

#include <array>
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
#include <utility>
#include <vector>

#include <gtopt/sparse_lu.hpp>
#include <gtopt_stability/indices.hpp>

namespace gtopt::stab
{

/// Fill-reducing elimination order of an undirected graph: gtopt-lu's
/// approximate minimum degree (`gtlu::amd_order`, Amestoy–Davis–Duff) on
/// its pattern.  Self loops, duplicate and out-of-range neighbours are
/// ignored; the result is a permutation of [0, n).  `DaeProblem::
/// finalize` orders the buses with it.
[[nodiscard]] std::vector<int> min_degree_order(
    const std::vector<std::vector<int>>& adjacency);

/// Default c of every roundoff floor c·eps·magnitude, used whenever
/// `DaeOptions::roundoff_factor` (--roundoff-factor) is unset (0): the
/// release tolerance of a non-windup limit (NonWindup::release_tol) and,
/// when their switches are on, the bdf Newton noise floor and algebraic
/// weight floor.  One constant for all of them, so the choice of
/// c, here or by the option, applies everywhere alike.  Measured: 1e4
/// recommended, 1e3 acceptable; 1e3 is the
/// non-windup floor of before, kept bit for bit.  Never 0 when unset: a
/// zero release floor reopens the WECC 240 SEXS duplicates.
inline constexpr double k_default_roundoff_factor = 1e3;

/// c of the roundoff floors: `c` when set (> 0), else
/// k_default_roundoff_factor.
[[nodiscard]] constexpr double roundoff_factor_or_default(double c) noexcept
{
  return c > 0.0 ? c : k_default_roundoff_factor;
}

enum class VarKind : std::uint8_t
{
  differential,
  algebraic,
};

/// Characteristic scaling of the unknowns (`DaeOptions::var_scaling`).
enum class VarScaling : std::uint8_t
{
  /// every unknown in its own units, one absolute tolerance for all (the
  /// behaviour before; the declared scales are not read)
  none,
  /// the integrators work in z̃ = z/s with the declared scales s_i: error
  /// weights 1/(rtol·|z̃_i| + atol) and the Newton matrix R·J·S (columns
  /// by S, rows equilibrated at every factorization)
  nominal,
};

/// "none", "nominal".
[[nodiscard]] std::string_view var_scaling_name(VarScaling s) noexcept;
/// The scaling named `name`, or nullopt.
[[nodiscard]] std::optional<VarScaling> parse_var_scaling(
    std::string_view name) noexcept;

/// Characteristic scale of a speed / frequency deviation (Δω, Δf, the
/// frequency of a grid-forming converter) [p.u.]: the excursion of a
/// large disturbance (literature rule, stability_numerics/NOTES.md).
inline constexpr double k_scale_deviation_pu = 1e-2;
/// Bounds of a declared scale; outside them (or not finite) a scale is
/// clamped (a block graph's propagated scale of an extreme gain chain).
inline constexpr double k_scale_min = 0x1p-40;
inline constexpr double k_scale_max = 0x1p40;

/// The power of two at or below @p s (rounded DOWN: under `nominal` the
/// absolute tolerance of an unknown is atol·s, so a scale is never
/// looser than its own estimate), clamped to [k_scale_min,
/// k_scale_max]; 1 for a non-positive or non-finite @p s.  Scales are
/// powers of two so z/s is exact.
[[nodiscard]] double scale_pow2(double s) noexcept;

struct VarInfo
{
  std::string name {};
  VarKind kind {VarKind::algebraic};
  /// characteristic scale s_i (a power of two, `scale_pow2`): declared by
  /// the device, possibly overridden (`apply_var_scale_overrides`)
  double scale {1.0};
  /// the scale the device declared (what an override replaces)
  double declared_scale {1.0};
};

/// A scale override (`DaeOptions::var_scale_overrides`, CLI
/// `--var-scale KEY=S`): KEY is an unknown's full name
/// ("<device>.<state>", one instance) or "<model>.<state>" (every device
/// of that model, e.g. "pss1a.w"); the scale S replaces the declared one.
struct VarScaleOverride
{
  std::string key {};
  double scale {1.0};

  [[nodiscard]] bool operator==(const VarScaleOverride&) const = default;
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
///
/// Symmetry by construction.  Every entry is written through exactly one
/// of two helpers: `add_symmetric` (the reciprocal coupling: (i,j) and
/// (j,i) with the same value) or `add_unsymmetric` (one direction only).
/// The invariant is autodocumented: nobody calling `add_unsymmetric`
/// means the Jacobian is symmetric by construction, and the grep of
/// `add_unsymmetric` is the complete list of the asymmetric couplings,
/// attributed per device by the `DaeProblem::run_jacobian` device
/// loop.
///
/// The S/K split.  `DaeProblem::assemble_split` assembles, in the same
/// emission pass, S = 0.5·(J + Jᵀ) and K = 0.5·(J − Jᵀ) alongside
/// J = dphi/dz + alpha·M: every recorded entry contributes its value to
/// J, one half to each of S's symmetric pair, and each unsymmetric
/// off-diagonal entry its ±half to K's skew pair.  So K is the sparse
/// matvec of the (d) iteration (S as the preconditioner) with no rescan
/// of J.  K's diagonal is 0 (a skew matrix); the diagonal and the mass /
/// reinit / frozen terms go to J and S identically.
class JacobianSink
{
public:
  /// One direction only: J(row,col) += value.  THE asymmetry marker: an
  /// `add_unsymmetric` whose mirror is written by no one is a deliberate
  /// one-way coupling (a control cascade, a current injection); the grep
  /// of the calls is the documented list of them.  In the split
  /// (`assemble_split`) the entry contributes +value/2 to K(row,col) and
  /// −value/2 to K(col,row), and +value/2 to each of S(row,col),
  /// S(col,row).
  void add_unsymmetric(EqIdx row, VarIdx col, double value)
  {
    if (!m_direct_) {
      add_unsymmetric_traced(row, col, value);
      return;
    }
    const auto k = m_k_++;
    if (k < m_slot_.size() && m_skip_row_[row.pos()] == 0) {
      m_values_[static_cast<std::size_t>(m_slot_[k])] += value;
    }
  }
  /// The reciprocal coupling: J(row,col) += value and J(col,row) += value
  /// (row == col: one write).  In the split it contributes +value to each
  /// of S(row,col), S(col,row) and nothing to K.  The default of the
  /// audit migration: a device writing a mirrored pair by hand migrates
  /// here and the pair becomes symmetric by construction.
  void add_symmetric(EqIdx row, VarIdx col, double value)
  {
    if (!m_direct_) {
      add_symmetric_traced(row, col, value);
      return;
    }
    const auto k = m_k_;
    const bool diag = row.value_of() == col.value_of();
    m_k_ += diag ? 1 : 2;
    if (m_k_ > m_slot_.size()) {
      return;  // the device's entry count is checked after its call
    }
    if (m_skip_row_[row.pos()] == 0) {
      m_values_[static_cast<std::size_t>(m_slot_[k])] += value;
    }
    if (!diag && m_skip_row_[col.pos()] == 0) {
      m_values_[static_cast<std::size_t>(m_slot_[k + 1])] += value;
    }
  }
  /// An entry of an overriding row (`DaeProblem::set_override_row`):
  /// never masked by the override mask.  Diagonal identity rows: in the
  /// split the value lands on S's diagonal (K's diagonal is 0).
  void add_override(EqIdx row, VarIdx col, double value);
  /// Entries emitted so far in this pass.
  [[nodiscard]] std::size_t count() const noexcept { return m_k_; }

private:
  friend class DaeProblem;
  /// The writers when `m_direct_` is off: recording (`finalize`), the
  /// S/K split and the sequence check.
  void add_unsymmetric_traced(EqIdx row, VarIdx col, double value);
  void add_symmetric_traced(EqIdx row, VarIdx col, double value);
  void check_sequence(std::size_t k,
                      Index row,
                      Index col,
                      const char* what) const;
  void guard_slot(Index slot,
                  std::size_t size,
                  const char* array,
                  std::size_t k,
                  const char* what) const;
  /// The kind of a recorded entry (`m_kinds_`), read by `finalize` to
  /// build the K pattern from the unsymmetric entries only.
  enum EntryKind : std::uint8_t
  {
    k_unsymmetric,
    k_symmetric,  ///< the main half of an `add_symmetric` (row, col)
    k_symmetric_mirror,  ///< its emitted mirror (col, row)
    k_override,
  };
  bool m_record_ {true};
  /// A plain `assemble`: values go straight to their slots
  bool m_direct_ {false};
  std::vector<sparse_lu::detail::RawEntry> m_entries_ {};
  std::vector<std::uint8_t> m_kinds_ {};
  std::span<const Index> m_slot_ {};
  std::span<double> m_values_ {};
  /// The S/K scatter maps of `finalize`: two slots (self, mirror) per
  /// recorded entry into the symmetrised S pattern and into the K
  /// pattern (−1: the entry contributes nothing there).  Empty in a
  /// plain `assemble`.
  std::span<const Index> m_sslot_ {};
  std::span<const Index> m_kslot_ {};
  std::span<double> m_svalues_ {};
  std::span<double> m_kvalues_ {};
  std::span<const std::uint8_t> m_skip_row_ {};
  std::span<const std::uint8_t> m_override_row_ {};
  std::size_t m_k_ {0};
  /// `GTOPT_JAC_SEQUENCE_CHECK=1`: the recorded (row, col) sequence of
  /// `finalize`, verified entry by entry in value mode
  /// (`DaeProblem::assemble_impl`).
  std::span<const sparse_lu::detail::RawEntry> m_check_ {};
  /// The device whose `jacobian` is running (`run_jacobian`): the
  /// sequence check and the audit reports name it.
  const char* m_device_ {"?"};
  /// An `add_symmetric` of this assembly saw exactly one of its two rows
  /// masked (a frozen / override row): the surviving half is one-sided,
  /// so the assembled K misses its ±value/2 skew pair and J ≠ S + K at
  /// those positions.  Read by `assemble_split`'s caller; assemblies
  /// without masked rows are exact (the test's identity check).
  bool m_skew_dirty_ {false};
};

class DaeProblem;

/// How the mode decision of a root resists a quantity that hovers at
/// its threshold (docs/solvers-dae.md, "Política de sostén de raíces").
enum class RootHold : std::uint8_t
{
  /// Nothing declared (the `DaeDevice` default): `Simulation::build`
  /// refuses the device, so a new root never falls back silently.
  undeclared,
  /// The device holds its mode: `root_hold_sign` gives the mode's side
  /// (the re-arm mask, `DaeOptions::root_hold`) and `update_modes` keeps
  /// the mode within `mode_hold_tol` · root scale of the surface
  /// (`DaeOptions::mode_hold`).
  hold,
  /// Not held, for the reason given: a one-shot or scheduled event, a
  /// discrete 0/1 input, or a hysteresis of the device's own.
  /// `root_hold_sign` is 0 for it.
  no_hold,
};

[[nodiscard]] constexpr std::string_view to_string(RootHold h) noexcept
{
  switch (h) {
    case RootHold::undeclared:
      return "undeclared";
    case RootHold::hold:
      return "hold";
    case RootHold::no_hold:
      return "no_hold";
  }
  return "";
}

/// The declared hold policy of one root and a one-line reason (static
/// storage: a string literal).
struct RootPolicy
{
  RootHold kind {RootHold::undeclared};
  std::string_view reason {};

  [[nodiscard]] static constexpr RootPolicy held(std::string_view why) noexcept
  {
    return {.kind = RootHold::hold, .reason = why};
  }
  [[nodiscard]] static constexpr RootPolicy not_held(
      std::string_view why) noexcept
  {
    return {.kind = RootHold::no_hold, .reason = why};
  }
  /// A kind and a non-empty reason.
  [[nodiscard]] constexpr bool declared() const noexcept
  {
    return kind != RootHold::undeclared && !reason.empty();
  }
};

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
  /// For a device whose `jacobian` does not depend on (t, z), only on its
  /// switching state (the network): a number that changes whenever an
  /// entry may have changed.  `DaeProblem` then keeps the values of its
  /// first device between assemblies.  nullopt (default): the entries are
  /// evaluated at every assembly.
  [[nodiscard]] virtual std::optional<std::uint64_t>
  constant_jacobian_revision() const noexcept
  {
    return std::nullopt;
  }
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
  /// The sign of root function `k` on the side where the device's
  /// current mode holds (+1 / −1; 0: not declared).  A limiter writes its
  /// roots positive while its mode is consistent (free: vmax − u, u −
  /// vmin; at max: u − vmax), a select switch has the sign of its own
  /// comparison.  `RootRearm` masks a declared root inside its band at a
  /// restart with this sign, whether or not the device redefined it and
  /// even at an exact zero: a root function that sits on its surface (a
  /// clamp whose input an upstream clamp with the same limit pins on its
  /// bound, identically 0) then never reports a crossing until it leaves
  /// the band on the other side (`DaeOptions::root_hold`).
  [[nodiscard]] virtual int root_hold_sign(int /*k*/) const { return 0; }
  /// The hold policy of root `k`, mandatory for every root: the default
  /// `RootHold::undeclared` makes `Simulation::build` refuse the device.
  /// `hold`: `root_hold_sign(k)` is the mode's side wherever the root can
  /// hover, and `update_modes` reads `mode_hold_tol`; `no_hold`:
  /// `root_hold_sign(k)` is 0 and the reason says why no hold is needed
  /// (one-shot, scheduled, a 0/1 input, a hysteresis of its own).  The
  /// solver does not read it: it declares what `root_hold_sign` and
  /// `update_modes` implement, and the guard test checks both.
  [[nodiscard]] virtual RootPolicy root_policy(int /*k*/) const { return {}; }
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
  /// `on_root(k)` never writes z, and changes the equations only when it
  /// returns true or posts a switching action: a root of the device's
  /// logic, after which the integrator may go on without a restart
  /// (`DaeOptions::continue_logic_roots`).  false (default): not known.
  [[nodiscard]] virtual bool root_is_logic(int /*k*/) const { return false; }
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
  /// Ramp reference `ref` linearly from its value at `t` to `value` in
  /// `duration` seconds (event reference_change with a `duration`).
  /// Default: a step when duration <= 0, else an error.
  [[nodiscard]] virtual std::expected<void, std::string> set_reference_ramp(
      std::string_view ref, double value, double /*t*/, double duration)
  {
    if (!(duration > 0.0)) {
      return set_reference(ref, value);
    }
    return std::unexpected(std::format(
        "{} '{}' cannot ramp reference '{}' (a step only: no 'duration')",
        model(),
        name(),
        ref));
  }

  /// Largest step this device tolerates (delay(x, T): T); +inf = none.
  [[nodiscard]] virtual double max_step() const noexcept
  {
    return std::numeric_limits<double>::infinity();
  }

  // ---- mode decisions ---------------------------------------------------
  /// Hysteresis of `update_modes`, relative to `root_scale` (the re-arm
  /// band, `DaeOptions::mode_hold`): a mode re-derived from a point whose
  /// deciding quantity lies within mode_hold_tol · root_scale of its
  /// surface keeps its current value, so a restart that moved the point
  /// back across the surface (the projection of a root just located on
  /// its far side) does not undo the decision of that root.  0 (default:
  /// the build and reset paths) re-derives every mode from the sign at
  /// the point, the behaviour before.  Set by `DaeProblem`.
  void set_mode_hold_tol(double rel) noexcept { m_mode_hold_tol_ = rel; }
  [[nodiscard]] double mode_hold_tol() const noexcept
  {
    return m_mode_hold_tol_;
  }
  /// c of the roundoff floors of this device's limits
  /// (NonWindup::release_tol): `DaeOptions::roundoff_factor` of the run,
  /// k_default_roundoff_factor when unset and outside a run (never 0).
  /// Set by `DaeProblem`.
  void set_roundoff_factor(double c) noexcept
  {
    m_roundoff_factor_ = roundoff_factor_or_default(c);
  }
  [[nodiscard]] double roundoff_factor() const noexcept
  {
    return m_roundoff_factor_;
  }
  /// The decision floor of this device's non-windup releases
  /// (NonWindup::roots / on_root `floor`): on under
  /// `EventState::consistent`, where a drive within the roundoff floor
  /// is zero and never switches a mode; off (the default, outside a run
  /// and under `interpolant`): the release on the drive's sign, the
  /// behaviour before, bit for bit.  Set by `DaeProblem`.
  void set_release_floor(bool on) noexcept { m_release_floor_ = on; }
  [[nodiscard]] bool release_floor() const noexcept { return m_release_floor_; }

private:
  double m_mode_hold_tol_ {0.0};
  double m_roundoff_factor_ {k_default_roundoff_factor};
  bool m_release_floor_ {false};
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
  /// Declare unknowns `a`, `b` a 2x2 pivot pair of the gtopt-lu (in
  /// `declare`; a machine's delta / omega): used when they land next to
  /// each other in the LU order, a before b (`block_pivot_starts`).  The
  /// buses' Vr / Vi pairs are always declared by `finalize`.
  void declare_pivot_pair(VarIdx a, VarIdx b);
  /// Declare the characteristic scale of unknown `v` (in `declare`, after
  /// `add_var`): stored as `scale_pow2(s)`.  Unknowns whose device
  /// declares nothing keep 1 (p.u., rad).
  void set_var_scale(VarIdx v, double s);
  /// s_i = max(s_i, |z0_i|) for every unknown (power of two; the
  /// declared scale too, so overrides reset to it; an override is
  /// dropped until the run re-applies it): the initial state
  /// `Simulation` initialises.  Idempotent for one z0.  Non-finite
  /// values are skipped.
  void raise_var_scales(std::span<const double> z0);
  /// The characteristic scale s_i of unknown `v` (a power of two).
  [[nodiscard]] double var_scale(VarIdx v) const
  {
    return m_vars_[v.pos()].scale;
  }
  /// The scales in LU order (`lu_of_var`), after `finalize`.
  void var_scales_lu(std::span<double> out) const;
  /// Reset every scale to its declared value, then apply @p overrides in
  /// order (`VarScaleOverride`).  An override that matches no unknown or
  /// has a non-positive / non-finite scale is an error naming it (none
  /// is applied then).
  [[nodiscard]] std::expected<void, std::string> apply_var_scale_overrides(
      std::span<const VarScaleOverride> overrides);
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

  /// Rows that must not get device contributions because a device
  /// overrides them (the fixed-voltage rows of an infinite bus); the
  /// overriding device writes them with `add_override`.  May change after
  /// `finalize` (a new operating point with another slack bus): it is a
  /// mask, not part of the pattern.
  void set_override_row(EqIdx row, bool on);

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
  /// m_i of M z' of unknown i (0 for an algebraic one).
  [[nodiscard]] double mass(int i) const
  {
    return m_mass_[static_cast<std::size_t>(i)];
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
  /// The devices' phi contributions only: no overriding rows (an ideal
  /// source's bus keeps its current balance, whose value is the current
  /// the source injects) and no frozen rows.
  void phi_devices(double t,
                   std::span<const double> z,
                   std::span<double> out) const;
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
  /// The same emission pass, split by construction: J goes to `values`
  /// (the `pattern` order), S = 0.5·(J + Jᵀ) to `s_values` (the
  /// `split_pattern_s` order) and K = 0.5·(J − Jᵀ) to `k_values` (the
  /// `split_pattern_k` order), so J = S + K exactly (up to round-off of
  /// the half sums; S is exactly symmetric and K exactly skew).  The
  /// arrays come zeroed; every term of `assemble` lands where it belongs
  /// (the mass / reinit / frozen diagonal terms in J AND S, never K).
  /// After the call `skew_dirty()` tells whether a masked row left a
  /// one-sided symmetric half (J ≠ S + K there; see
  /// `JacobianSink::m_skew_dirty_`).
  void assemble_split(AssemblyMode mode,
                      double t,
                      std::span<const double> z,
                      double alpha,
                      std::span<double> values,
                      std::span<double> s_values,
                      std::span<double> k_values) const;
  /// The last `assemble_split` saw a one-sided masked symmetric entry.
  [[nodiscard]] bool skew_dirty() const noexcept { return m_skew_dirty_; }

  /// The LU pattern (symmetric permutation of the unknown order).
  [[nodiscard]] const sparse_lu::Pattern& pattern() const noexcept
  {
    return m_pattern_;
  }
  /// The symmetrised pattern of the S/K split (after `finalize`): the
  /// symmetric closure of `pattern`'s off-diagonal plus the diagonal;
  /// K's pattern (`split_pattern_k`) is its skew subset.  Same CSC order
  /// convention as `pattern` (LU order).
  [[nodiscard]] const sparse_lu::Pattern& split_pattern_s() const noexcept
  {
    return m_spattern_;
  }
  /// The pattern of the split's K = 0.5·(J − Jᵀ): the symmetrised
  /// unsymmetric off-diagonal entries, no diagonal (after `finalize`).
  [[nodiscard]] const sparse_lu::Pattern& split_pattern_k() const noexcept
  {
    return m_kpattern_;
  }
  /// LU position of unknown i (row and column).
  [[nodiscard]] std::span<const int> lu_of_var() const noexcept
  {
    return m_lu_of_var_;
  }
  /// The unknown at LU position p (the inverse permutation; the split
  /// patterns are in LU order, the unknowns in unknown order).
  [[nodiscard]] int var_of_lu(int p) const
  {
    return m_var_of_lu_[static_cast<std::size_t>(p)];
  }
  /// The 2x2 pivot pairs of the LU order (`sparse_lu::Options::
  /// block_pivot_starts`, after `finalize`): k for each pair (k, k+1),
  /// increasing and disjoint: every bus's (Vr, Vi), and the declared
  /// device pairs that are adjacent in the order.
  [[nodiscard]] std::span<const Index> block_pivot_starts() const noexcept
  {
    return m_block_pivot_starts_;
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
  /// `roots` for the device that owns root k only: writes its entries of
  /// `g` (size `num_roots()`), leaves the others.  Out of range: nothing.
  void roots_of_owner(RootIdx k,
                      double t,
                      std::span<const double> z,
                      std::span<double> g) const;
  /// Dispatch a crossed root to its device; true when equations changed
  /// (false for a switched-out device or an out-of-range root).
  bool on_root(RootIdx k, double t, std::span<double> z);
  /// `DaeDevice::root_is_logic` of global root k (false out of range).
  [[nodiscard]] bool root_is_logic(RootIdx k) const;
  /// `DaeDevice::root_scale` of global root k (1 out of range).
  [[nodiscard]] double root_scale(RootIdx k) const;
  /// `DaeDevice::root_continuous` of global root k (false out of range).
  [[nodiscard]] bool root_continuous(RootIdx k) const;
  /// `DaeDevice::root_hold_sign` of global root k (0 out of range or for
  /// a switched-out device).
  [[nodiscard]] int root_hold_sign(RootIdx k) const;
  /// `DaeDevice::root_policy` of global root k (undeclared out of range).
  [[nodiscard]] RootPolicy root_policy(RootIdx k) const;
  /// One line per root of every device that declares no hold policy
  /// ("<model> '<name>' root <k>"); empty when every root declares one.
  [[nodiscard]] std::vector<std::string> undeclared_root_policies() const;
  /// The same grouped by device type, one line each ("<model>: <n>
  /// roots, e.g. '<name>' root <k>"), sorted by model:
  /// `Simulation::build` warns once per line (an error under
  /// `strict_root_policy`, in debug builds and in `--check`).
  [[nodiscard]] std::vector<std::string> undeclared_root_models() const;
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
  /// The same into @p s (its buffers are reused).
  void save_switch_state(SwitchState& s) const;
  void restore_switch_state(const SwitchState& s);
  bool update_modes(double t, std::span<const double> z);
  /// `DaeDevice::set_mode_hold_tol` of every device (`Simulation::run`
  /// sets `DaeOptions::root_rearm_tol` for the run when
  /// `DaeOptions::mode_hold`, and 0 again when it ends).
  void set_mode_hold_tol(double rel) noexcept;
  /// `DaeDevice::set_roundoff_factor` of every device (`Simulation::run`
  /// sets `DaeOptions::roundoff_factor` for the run, and the default
  /// again when it ends; 0 = unset: k_default_roundoff_factor).
  void set_roundoff_factor(double c) noexcept;
  /// `DaeDevice::set_release_floor` of every device (`Simulation::run`:
  /// on under `EventState::consistent`).
  void set_release_floor(bool on) noexcept;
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
  /// The weights of the integrators under `scaling`: `none` is the static
  /// form above (bit for bit); `nominal` the weights of z̃ = z/s written
  /// for z, w_i = 1 / (rtol·|z_i| + atol·s_i), i.e. |dz̃_i| / (rtol·|z̃_i|
  /// + atol) exactly (s_i a power of two).  One tolerance for every z̃_i,
  /// not a per-unknown atol: s_i is the unknown's characteristic size.
  void error_weights(std::span<const double> z,
                     double rtol,
                     double atol,
                     VarScaling scaling,
                     std::span<double> w) const;

private:
  /// The shared emission pass of `assemble` / `assemble_split`: the
  /// S/K scatter is wired only when `s_values` / `k_values` are given.
  void assemble_impl(AssemblyMode mode,
                     double t,
                     std::span<const double> z,
                     double alpha,
                     std::span<double> values,
                     std::span<double> s_values,
                     std::span<double> k_values) const;
  /// The root functions of device d into its entries of `g`.
  void device_roots(std::size_t d,
                    double t,
                    std::span<const double> z,
                    std::span<double> g) const;
  /// The device owning global root k (none when out of range).
  [[nodiscard]] std::optional<std::size_t> root_device(RootIdx k) const;
  /// Devices [first, last) in value mode, each one checked to emit the
  /// number of entries it recorded; a switched-out one is stepped over
  /// (its entries stay zero).
  void run_jacobian(JacobianSink& sink,
                    double t,
                    std::span<const double> z,
                    std::size_t first,
                    std::size_t last) const;
  /// The values of the first device when it is constant between
  /// switchings (`DaeDevice::constant_jacobian_revision`), one copy per
  /// assembly mode (their masked rows differ).
  struct ConstantPart
  {
    bool valid {false};
    std::uint64_t revision {0};  ///< of the device
    std::uint64_t masks {0};  ///< `m_mask_revision_`
    std::vector<double> values {};
  };
  /// Writes the first device's entries into `sink`'s values (all of
  /// them) from the kept copy, evaluated again only when stale.  False:
  /// the first device is not constant.
  bool load_constant_part(AssemblyMode mode,
                          JacobianSink& sink,
                          double t,
                          std::span<const double> z) const;
  /// Recompute the skip masks: all of them, or those of row i.
  void update_masks();
  void update_row_masks(std::size_t i);

  std::vector<VarInfo> m_vars_ {};
  std::vector<double> m_mass_ {};  ///< m_i by unknown
  std::vector<Index> m_differential_ {};  ///< the differential unknowns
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
  /// the set entries of m_override_row_ / m_frozen_row_, ascending
  std::vector<Index> m_override_rows_ {};
  std::vector<Index> m_frozen_rows_ {};
  std::uint64_t m_mask_revision_ {0};  ///< bumped when any mask changes
  bool m_any_off_ {false};
  std::vector<int> m_root_offset_ {};
  std::vector<std::uint32_t> m_root_device_ {};  ///< owner per global root
  int m_num_roots_ {0};
  std::vector<std::uint32_t> m_root_generation_ {};  ///< per global root
  void bump_root_generation(std::size_t device);

  // pattern
  std::vector<int> m_lu_of_var_ {};
  std::vector<int> m_var_of_lu_ {};
  sparse_lu::Pattern m_pattern_ {};
  IndexVector<Index> m_slot_ {};  ///< device entries, then the diagonal
  /// Device d's entries: [m_entry_offset_[d], m_entry_offset_[d + 1])
  std::vector<std::size_t> m_entry_offset_ {};
  std::size_t m_num_device_entries_ {0};
  mutable std::array<ConstantPart, 2> m_constant_ {};  ///< by AssemblyMode
  std::vector<Index> m_diag_slot_ {};
  /// The recorded entry sequence and kinds (`finalize`): the sequence
  /// check (`GTOPT_JAC_SEQUENCE_CHECK=1`) verifies them entry by entry
  /// at every `assemble`; the split debug dump reads them.
  std::vector<sparse_lu::detail::RawEntry> m_recorded_ {};
  std::vector<std::uint8_t> m_recorded_kinds_ {};
  // the S/K split (built in `finalize`)
  sparse_lu::Pattern m_spattern_ {};
  sparse_lu::Pattern m_kpattern_ {};
  IndexVector<Index> m_sslot_ {};  ///< 2 per device entry (self, mirror)
  IndexVector<Index> m_kslot_ {};  ///< 2 per device entry (−1: none)
  std::vector<Index> m_sdiag_slot_ {};
  /// `JacobianSink::m_skew_dirty_` of the last `assemble_split`.
  mutable bool m_skew_dirty_ {false};
  std::vector<std::pair<VarIdx, VarIdx>> m_pivot_pairs_ {};  ///< declared
  std::vector<Index> m_block_pivot_starts_ {};
  mutable JacobianSink m_sink_ {};
  bool m_finalized_ {false};
};

}  // namespace gtopt::stab
