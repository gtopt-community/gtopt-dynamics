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

#include <gtopt_stability/dynamic.hpp>
#include <gtopt_stability/models/machine_dae.hpp>

namespace gtopt::stab
{

/// Non-windup limited state T·x' = f (f = u − x for a lag).
///  free:     T x' = f;  roots: max − x, x − min
///  at max:   x' = 0;    root: f   (released when f < 0)
///  at min:   x' = 0;    root: −f  (released when f > 0)
struct NonWindup
{
  double vmin {-1e30};
  double vmax {1e30};
  int mode {0};  ///< 0 free, +1 at max, −1 at min
  [[nodiscard]] bool free() const noexcept { return mode == 0; }
  void roots(double x, double f, std::span<double> g) const;
  /// Root k crossed: switch, snap x on its bound when clamping.
  bool on_root(int k, double& x);
  /// Mode from scratch at a consistent point.
  bool update(double x, double f);
};

/// Output clamp y = clip(u, −lim, lim) on an algebraic unknown.
struct OutputClamp
{
  double vmin {-1e30};
  double vmax {1e30};
  int mode {0};
  void roots(double u, std::span<double> g) const;
  bool on_root(int k);
  bool update(double u);
  /// The output: the mode's limit, else u within [vmin, vmax].  Free
  /// and beyond a limit is a crossing the roots missed (stepped over
  /// between two steps): the output still holds the limit.
  [[nodiscard]] double out(double u) const noexcept
  {
    if (mode > 0) {
      return vmax;
    }
    if (mode < 0) {
      return vmin;
    }
    return u > vmax ? vmax : (u < vmin ? vmin : u);
  }
  /// d out / d u: free and within the limits.
  [[nodiscard]] bool passes(double u) const noexcept
  {
    return mode == 0 && u >= vmin && u <= vmax;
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
  /// c(m) of I = c·V and dc/dm.
  [[nodiscard]] std::pair<Complex, Complex> coef(double m) const;

  const DaeContext& m_ctx_;
  Data m_d_;
  double m_v0_ {1.0};
};

}  // namespace gtopt::stab
