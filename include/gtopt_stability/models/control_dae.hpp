// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      control_dae.hpp
 * @brief     Exciters (SEXS, IEEET1), governor (TGOV1), PSS (STAB1), ZIP load
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * Limiters are non-windup (IEEE 421.5-2016 Annex E) or output clamps,
 * both as hybrid modes driven by zero-crossing functions (`NonWindup`,
 * `OutputClamp`): the integrator locates the crossing, the device
 * switches mode and the algebraic unknowns are re-initialised.  No
 * `min`/`max` appears inside a residual, so Newton always sees a smooth
 * function within a mode.
 */

#pragma once

#include <algorithm>
#include <cmath>
#include <expected>
#include <optional>
#include <span>
#include <string>
#include <string_view>

#include <gtopt_stability/dae_problem.hpp>
#include <gtopt_stability/dynamic.hpp>
#include <gtopt_stability/models/machine_dae.hpp>

namespace gtopt::stab
{

/// Non-windup limited state T·x' = f (f = u − x for a lag).
///  free:     T x' = f;  roots: max − x, x − min
///  at max:   x' = 0;    root: f + r   (released when f <= −r)
///  at min:   x' = 0;    root: −f + r  (released when f >= r)
/// r = release_margin(x, c): the roundoff floor c·eps·max(1, |x|) (plus
/// the drift of x beyond its bound, which the release removes): a
/// drive within it is zero, and zero never switches a mode (a decision
/// floor, not a hysteresis: the release root is located where the drive
/// leaves the floor, so the release it reports is decided on a drive
/// past it).
struct NonWindup
{
  double vmin {-1e30};
  double vmax {1e30};
  int mode {0};  ///< 0 free, +1 at max, −1 at min
  [[nodiscard]] bool free() const noexcept { return mode == 0; }
  /// `c`: the roundoff factor of the release floor (release_tol).
  /// `floor` (DaeDevice::release_floor, on under EventState::consistent):
  /// the release root at a bound is f + release_margin (−f + ... at
  /// min); off: f (−f), the behaviour before, bit for bit.
  void roots(double x,
             double f,
             std::span<double> g,
             double c = k_default_roundoff_factor,
             bool floor = true) const;
  /// The drive's release threshold at a bound: f must point inside by
  /// more than this to free the state.  The mode-hold `band`, at least
  /// a roundoff floor c·eps·max(1, |x|): a clamped state drifts from its
  /// bound by roundoff (WECC 240 SEXS efd at 3 p.u.: 1e-14 to 7e-14),
  /// and so does a drive at rest.  `c`: `DaeOptions::roundoff_factor`
  /// (DaeDevice::roundoff_factor), the same c as the bdf floors; 0 =
  /// unset reads as k_default_roundoff_factor (1e3: 2.2e-13 at |x| <= 1),
  /// never as no floor.
  [[nodiscard]] static double release_tol(
      double x, double band, double c = k_default_roundoff_factor) noexcept;
  /// The release threshold of the clamped mode at x: release_tol(x, 0,
  /// c) plus the drift of x beyond its bound.  The release puts x back
  /// on the bound, which moves a lag's drive (f = u − x, ∂f/∂x = −1) by
  /// that drift toward outside; the decision reads the drive of the
  /// state the restart starts from (for an integrator, ∂f/∂x = 0, it is
  /// conservative by the drift, a roundoff amount).
  [[nodiscard]] double release_margin(
      double x, double c = k_default_roundoff_factor) const noexcept;
  /// Root k crossed with drive f there (`band`: the mode-hold band, as
  /// `update`).  Free, the bound is entered (x snapped on it) unless f
  /// points inside by more than `release_tol`: the very test `update`
  /// releases with, so the restart's update never undoes an entry.  A
  /// bound root crossed with f pointing inside (the state moving back in
  /// from a roundoff overshoot, or the peak of a graze) switches nothing
  /// and only puts x back on the bound when it is beyond it: an entry
  /// there was undone by the restart's update at once, and the root,
  /// unmasked after the switch, re-fired as the state moved in (WECC
  /// 240: 103 duplicate crossings).  At a bound, the release root frees
  /// the state unless f still points outward, and puts x back on the
  /// bound when its roundoff drift left it beyond: a free state beyond
  /// its bound crosses it inward right after, a second hit.  A release
  /// needs f <= −release_tol(x, 0, c) (the far side of the release
  /// root): a drive within the roundoff floor is zero and switches
  /// nothing.  `c`: the roundoff factor of release_tol.
  /// `floor` off: a release needs only f not pointing outward (side·f
  /// <= 0), the behaviour before.
  bool on_root(int k,
               double& x,
               double f,
               double band = 0.0,
               double c = k_default_roundoff_factor,
               bool floor = true);
  /// Mode from scratch at a consistent point; at a bound the state is
  /// released only when f points inside by more than `release_tol(x,
  /// band, c)` (`band`: the run's mode-hold band; 0: the sign up to the
  /// roundoff floor).
  bool update(double x,
              double f,
              double band = 0.0,
              double c = k_default_roundoff_factor);
  /// `DaeDevice::root_hold_sign` of both roots: at a bound the roots
  /// (f, 1 at max; 1, −f at min) are positive while the mode holds: +1;
  /// free they guard the state itself, which nothing clips (a mask would
  /// let it overshoot by the band): 0.
  [[nodiscard]] int hold_sign() const noexcept { return mode != 0 ? 1 : 0; }
  /// The policy of both roots.
  [[nodiscard]] static constexpr RootPolicy policy() noexcept
  {
    return RootPolicy::held(
        "non-windup limit: the release condition held at the bound; free, "
        "the bound roots guard a state nothing clips (sign 0)");
  }
};

/// A clamp mode decided on u in [lo, hi] still holds at u within `band`
/// of its surface (free: u in [lo − band, hi + band]; at max: u > hi −
/// band; at min: u < lo + band).  band 0: exactly the cases a
/// re-derivation from u keeps.
[[nodiscard]] inline bool clamp_mode_holds(
    int mode, double u, double lo, double hi, double band) noexcept
{
  if (mode > 0) {
    return u > hi - band;
  }
  if (mode < 0) {
    return u < lo + band;
  }
  return u <= hi + band && u >= lo - band;
}

/// Output clamp y = clip(u, −lim, lim) on an algebraic unknown.
struct OutputClamp
{
  double vmin {-1e30};
  double vmax {1e30};
  int mode {0};
  /// Free mode held with u beyond a limit (`update` kept it, u within its
  /// band): the band, and the free law y = u holds out to vmin − held /
  /// vmax + held; 0 otherwise (free clips at the limits).  A free output
  /// clipped at the limit there had a kink at u = vmin inside the mode,
  /// at the very point the restart left u (OEL2C 'inv' leaving VINVMIN:
  /// u = vmin − 1.4e-12 after the release's re-initialisation, Newton
  /// failing at every step size down to h_min).
  double held {0.0};
  void roots(double u, std::span<double> g) const;
  bool on_root(int k);
  /// Mode from scratch at a consistent point; with `band` > 0 the mode is
  /// kept while u is within band of the surface it was decided on (free:
  /// u in [vmin − band, vmax + band]; at max: u > vmax − band; at min: u <
  /// vmin + band), the side `roots` keeps positive.  band = 0: the sign
  /// at the point (the behaviour before).  Also sets `held`; true when
  /// the mode changed.
  bool update(double u, double band = 0.0);
  /// `DaeDevice::root_hold_sign` of both roots: positive while the mode
  /// holds, in every mode.
  [[nodiscard]] static constexpr int hold_sign() noexcept { return 1; }
  /// The policy of both roots.
  [[nodiscard]] static constexpr RootPolicy policy() noexcept
  {
    return RootPolicy::held(
        "output clamp: both roots positive while the mode holds");
  }
  /// The output: the mode's limit, else u within [vmin − held, vmax +
  /// held].  Free and beyond that is a crossing the roots missed (stepped
  /// over between two steps): the output still holds the limit.
  [[nodiscard]] double out(double u) const noexcept
  {
    if (mode > 0) {
      return vmax;
    }
    if (mode < 0) {
      return vmin;
    }
    const double lo = vmin - held;
    const double hi = vmax + held;
    return u > hi ? hi : (u < lo ? lo : u);
  }
  /// d out / d u: free and within [vmin − held, vmax + held].
  [[nodiscard]] bool passes(double u) const noexcept
  {
    return mode == 0 && u >= vmin - held && u <= vmax + held;
  }
};

/// Relative overshoot of v beyond [lo, hi]: (v − hi) / max(1, |hi|) or
/// (lo − v) / max(1, |lo|); 0 within (DaeDevice::limit_overshoot).
[[nodiscard]] inline double limit_overshoot_of(double v,
                                               double lo,
                                               double hi) noexcept
{
  const auto rel = [](double d, double ref)
  { return d / std::max(1.0, std::abs(ref)); };
  if (v > hi) {
    return rel(v - hi, hi);
  }
  if (v < lo) {
    return rel(lo - v, lo);
  }
  return 0.0;
}

class Stab1Dae;

class SexsDae final : public DaeDevice
{
public:
  SexsDae(const DaeContext& ctx, const Sexs& p, MachineDae& machine);
  [[nodiscard]] std::string_view model() const noexcept override
  {
    return "sexs";
  }
  [[nodiscard]] const std::string& name() const noexcept override
  {
    return m_p_.name;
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
  [[nodiscard]] int num_roots() const noexcept override { return 2; }
  void roots(double t,
             std::span<const double> z,
             std::span<double> g) const override;
  bool on_root(int k, double t, std::span<double> z) override;
  bool update_modes(double t, std::span<const double> z) override;
  [[nodiscard]] int root_hold_sign(int k) const override;
  [[nodiscard]] RootPolicy root_policy(int k) const override;
  [[nodiscard]] std::optional<double> reference(
      std::string_view ref) const override
  {
    return ref == "vref" ? std::optional {m_vref_} : std::nullopt;
  }
  [[nodiscard]] std::expected<void, std::string> set_reference(
      std::string_view ref, double value) override
  {
    if (ref != "vref") {
      return DaeDevice::set_reference(ref, value);
    }
    m_vref_ = value;
    return {};
  }
  [[nodiscard]] bool has_limits() const noexcept override { return true; }
  [[nodiscard]] double limit_overshoot(
      std::span<const double> z) const override;

  void connect_vs(VarIdx var) noexcept { m_vs_var_ = var; }
  [[nodiscard]] double vref() const noexcept { return m_vref_; }
  void set_vref(double v) noexcept { m_vref_ = v; }
  [[nodiscard]] VarIdx var_efd() const noexcept { return m_efd_; }

private:
  /// Lead-lag output y and the derivative of Efd's driving term.
  [[nodiscard]] double input(std::span<const double> z) const;

  const DaeContext& m_ctx_;
  Sexs m_p_;
  MachineDae& m_machine_;
  VarIdx m_x1_ {};
  VarIdx m_efd_ {};
  MaybeVar m_vs_var_ {};
  double m_vref_ {1.0};
  NonWindup m_lim_ {};
};

class Ieeet1Dae final : public DaeDevice
{
public:
  Ieeet1Dae(const DaeContext& ctx, const Ieeet1& p, MachineDae& machine);
  [[nodiscard]] std::string_view model() const noexcept override
  {
    return "ieeet1";
  }
  [[nodiscard]] const std::string& name() const noexcept override
  {
    return m_p_.name;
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
  [[nodiscard]] int num_roots() const noexcept override { return 2; }
  void roots(double t,
             std::span<const double> z,
             std::span<double> g) const override;
  bool on_root(int k, double t, std::span<double> z) override;
  bool update_modes(double t, std::span<const double> z) override;
  [[nodiscard]] int root_hold_sign(int k) const override;
  [[nodiscard]] RootPolicy root_policy(int k) const override;
  [[nodiscard]] std::optional<double> reference(
      std::string_view ref) const override
  {
    return ref == "vref" ? std::optional {m_vref_} : std::nullopt;
  }
  [[nodiscard]] std::expected<void, std::string> set_reference(
      std::string_view ref, double value) override
  {
    if (ref != "vref") {
      return DaeDevice::set_reference(ref, value);
    }
    m_vref_ = value;
    return {};
  }
  [[nodiscard]] bool has_limits() const noexcept override { return true; }
  [[nodiscard]] double limit_overshoot(
      std::span<const double> z) const override;

  void connect_vs(VarIdx var) noexcept { m_vs_var_ = var; }
  /// SE(Efd) of the exciter (quadratic through (E1, SE1), (E2, SE2)).
  [[nodiscard]] std::pair<double, double> saturation(double e) const noexcept;

private:
  [[nodiscard]] double vr_drive(std::span<const double> z) const;

  const DaeContext& m_ctx_;
  Ieeet1 m_p_;
  MachineDae& m_machine_;
  VarIdx m_vm_ {}, m_vr_ {}, m_efd_ {}, m_xf_ {};
  MaybeVar m_vs_var_ {};
  double m_vref_ {1.0};
  double m_sat_a_ {0.0}, m_sat_b_ {0.0};
  NonWindup m_lim_ {};
};

class Tgov1Dae final : public DaeDevice
{
public:
  Tgov1Dae(const DaeContext& ctx, const Tgov1& p, MachineDae& machine);
  [[nodiscard]] std::string_view model() const noexcept override
  {
    return "tgov1";
  }
  [[nodiscard]] const std::string& name() const noexcept override
  {
    return m_p_.name;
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
  [[nodiscard]] int num_roots() const noexcept override { return 2; }
  void roots(double t,
             std::span<const double> z,
             std::span<double> g) const override;
  bool on_root(int k, double t, std::span<double> z) override;
  bool update_modes(double t, std::span<const double> z) override;
  [[nodiscard]] int root_hold_sign(int k) const override;
  [[nodiscard]] RootPolicy root_policy(int k) const override;
  [[nodiscard]] std::optional<double> reference(
      std::string_view ref) const override
  {
    return ref == "pref" ? std::optional {m_pref_} : std::nullopt;
  }
  [[nodiscard]] std::expected<void, std::string> set_reference(
      std::string_view ref, double value) override
  {
    if (ref != "pref") {
      return DaeDevice::set_reference(ref, value);
    }
    m_pref_ = value;
    return {};
  }
  [[nodiscard]] bool has_limits() const noexcept override { return true; }
  [[nodiscard]] double limit_overshoot(
      std::span<const double> z) const override;

private:
  Tgov1 m_p_;
  MachineDae& m_machine_;
  VarIdx m_x1_ {}, m_x2_ {}, m_pm_ {};
  double m_pref_ {0.0};
  NonWindup m_lim_ {};
};

class Stab1Dae final : public DaeDevice
{
public:
  Stab1Dae(const DaeContext& ctx, const Stab1& p, MachineDae& machine);
  [[nodiscard]] std::string_view model() const noexcept override
  {
    return "stab1";
  }
  [[nodiscard]] const std::string& name() const noexcept override
  {
    return m_p_.name;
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
  [[nodiscard]] int num_roots() const noexcept override { return 2; }
  void roots(double t,
             std::span<const double> z,
             std::span<double> g) const override;
  bool on_root(int k, double t, std::span<double> z) override;
  bool update_modes(double t, std::span<const double> z) override;
  [[nodiscard]] int root_hold_sign(int k) const override;
  [[nodiscard]] RootPolicy root_policy(int k) const override;
  [[nodiscard]] bool has_limits() const noexcept override { return true; }
  [[nodiscard]] double limit_overshoot(
      std::span<const double> z) const override;
  [[nodiscard]] VarIdx var_vs() const noexcept { return m_vs_; }

private:
  /// Unclamped output and its gradient over (dw, w, l1, l2).
  [[nodiscard]] double unclamped(std::span<const double> z,
                                 std::array<double, 4>& g) const;

  Stab1 m_p_;
  MachineDae& m_machine_;
  double m_k_ {0.0}, m_t1_ {0.0}, m_t2_ {0.0};  ///< K, T1, T2
  VarIdx m_w_ {}, m_l1_ {}, m_l2_ {}, m_vs_ {};
  OutputClamp m_clamp_ {};
};

/// ZIP load (consumes; injects −I).  Below `vlow` the constant-current
/// and constant-power shares become constant impedance (PSS/E PQBRAK).
/// A demand's load device: what the switching / shedding logic needs
/// (`TopologyManager`), whatever the load model (ZIP, exponential).
class LoadDevice : public DaeDevice
{
public:
  /// Consumed current at z (after shedding).
  [[nodiscard]] virtual Complex current(std::span<const double> z) const = 0;
  /// Load-flow consumption P + jQ [p.u. system base] (before shedding).
  [[nodiscard]] virtual Complex s0() const noexcept = 0;
  /// Connected share of the load (1 = all; load shedding lowers it).
  [[nodiscard]] double scale() const noexcept { return m_scale_; }
  void set_scale(double s) noexcept { m_scale_ = s; }

protected:
  double m_scale_ {1.0};  ///< 1 (no shedding) multiplies bit for bit
};

class ZipLoadDae final : public LoadDevice
{
public:
  struct Data
  {
    std::string name {};
    int bus {0};
    Complex s0 {};  ///< consumed P + jQ [p.u. system base]
    double pz {1.0}, pi {0.0}, pp {0.0};
    double qz {1.0}, qi {0.0}, qp {0.0};
    double vlow {0.7};
    /// The constant-power shares below vlow: false = constant impedance
    /// at once (a kink of I(V)); true = the C¹ PSS/E PQBRAK curve
    /// P = P0·k(|V|/vlow), k(x) = 1 − 2(x − 1)² on [0.5, 1), 2x² below
    /// (OpenIPSL PSSE.Load).  The constant-current shares switch at
    /// vlow either way.
    bool smooth_pq_break {false};
  };
  ZipLoadDae(const DaeContext& ctx, Data d);
  [[nodiscard]] std::string_view model() const noexcept override
  {
    return "zip";
  }
  [[nodiscard]] const std::string& name() const noexcept override
  {
    return m_d_.name;
  }
  void declare(DaeProblem& /*problem*/) override {}
  void residual(double t,
                std::span<const double> z,
                std::span<double> phi) const override;
  void jacobian(double t,
                std::span<const double> z,
                JacobianSink& jac) const override;
  [[nodiscard]] std::expected<void, std::string> initialize(
      std::span<double> z) override;
  /// Consumed current at z.
  [[nodiscard]] Complex current(std::span<const double> z) const override;

  [[nodiscard]] int bus() const noexcept { return m_d_.bus; }
  [[nodiscard]] Complex s0() const noexcept override { return m_d_.s0; }
  [[nodiscard]] bool accepts_operating_power(Complex /*s0*/) const override
  {
    return true;
  }
  void set_operating_power(Complex s0) override { m_d_.s0 = s0; }

private:
  /// c(m) of I = c·V and, with derivatives only, dc/dm.
  struct Coef
  {
    Complex c {};
    Complex dc_dm {};
  };
  template<bool Derivatives>
  [[nodiscard]] Coef coef(double m) const;
  /// No constant current nor power share: c does not depend on |V|.
  [[nodiscard]] bool constant_z() const noexcept
  {
    return m_d_.pi == 0.0 && m_d_.pp == 0.0 && m_d_.qi == 0.0 && m_d_.qp == 0.0;
  }

  const DaeContext& m_ctx_;
  Data m_d_;
  double m_v0_ {1.0};
};

}  // namespace gtopt::stab
