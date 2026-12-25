// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      governor_dae.hpp
 * @brief     Turbine-governors: PSS/E HYGOV, IEEEG1
 * @date      2026-12-07
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * HYGOV (PSS/E hydro turbine-governor, Siemens PTI Model Library; the
 * same structure as OpenIPSL's PSS/E-verified HYGOV).  With Δω the
 * machine speed deviation and c the desired gate:
 *
 *   e     = nref − Δω − R c                     (R permanent droop)
 *   Tf x' = e − x                               (filter)
 *   c'    = clip((x + Tr x')/(r Tr), ±VELM),   c in [GMIN, GMAX]
 *           (the governor PI (1 + Tr s)/(r Tr s): the velocity limit on
 *           its rate, the position limit non-windup)
 *   Tg g' = c − g                               (servo, gate opening g)
 *   Tw q' = 1 − h,  h = (q/g)²                  (water column, flow q)
 *   Pm    = At h (q − qNL) − Dturb Δω g         [p.u. on mbase]
 *
 * Initialisation from the machine's Pm0 (h = 1, Δω = 0): q0 = Pm0/At +
 * qNL, g0 = c0 = q0, x0 = 0, nref = R c0.  The limits are modes switched
 * at zero crossings (rate: the PI output; position: non-windup on c).
 *
 * Validated against the PSS/E results of PowerSimulationsDynamics'
 * test 31 (cases/psse_hygov).
 */

#pragma once

#include <array>
#include <expected>
#include <optional>
#include <string>
#include <string_view>

#include <gtopt_stability/dynamic.hpp>
#include <gtopt_stability/models/context.hpp>
#include <gtopt_stability/models/control_dae.hpp>
#include <gtopt_stability/models/machine_dae.hpp>

namespace gtopt::stab
{

class HygovDae final : public DaeDevice
{
public:
  HygovDae(const DaeContext& /*ctx*/, const Hygov& p, MachineDae& machine);
  [[nodiscard]] std::string_view model() const noexcept override
  {
    return "hygov";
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
  [[nodiscard]] int num_roots() const noexcept override { return 4; }
  void roots(double t,
             std::span<const double> z,
             std::span<double> g) const override;
  bool on_root(int k, double t, std::span<double> z) override;
  bool update_modes(double t, std::span<const double> z) override;
  /// The rate clamp (roots 0, 1) and the limited state (2, 3): output
  /// clamp and non-windup policies (control_dae.hpp).
  [[nodiscard]] int root_hold_sign(int k) const override;
  [[nodiscard]] RootPolicy root_policy(int k) const override;
  [[nodiscard]] std::optional<double> reference(
      std::string_view ref) const override
  {
    return ref == "pref" ? std::optional {m_nref_} : std::nullopt;
  }
  [[nodiscard]] std::expected<void, std::string> set_reference(
      std::string_view ref, double value) override
  {
    if (ref != "pref") {
      return DaeDevice::set_reference(ref, value);
    }
    m_nref_ = value;
    return {};
  }

  [[nodiscard]] double nref() const noexcept { return m_nref_; }
  void set_nref(double v) noexcept { m_nref_ = v; }
  [[nodiscard]] VarIdx var_c() const noexcept { return m_c_; }
  [[nodiscard]] VarIdx var_g() const noexcept { return m_g_; }
  [[nodiscard]] VarIdx var_q() const noexcept { return m_q_; }
  [[nodiscard]] VarIdx var_pm() const noexcept { return m_pm_; }
  [[nodiscard]] int rate_mode() const noexcept { return m_rate_.mode; }
  [[nodiscard]] int gate_mode() const noexcept { return m_gate_.mode; }
  /// Smallest gate opening the turbine divides by.
  static constexpr double k_g_floor = 1e-4;

private:
  /// The PI rate v = (x + Tr x')/(r Tr) and its gradient.
  struct Rate
  {
    double v {0.0};
    double dx {0.0}, ddw {0.0}, dc {0.0};
  };
  [[nodiscard]] Rate rate(std::span<const double> z) const;
  /// v after the velocity limit (the mode's bound when clamped).
  [[nodiscard]] double clipped(double v) const noexcept;

  Hygov m_p_;
  MachineDae& m_machine_;
  VarIdx m_x_ {}, m_c_ {}, m_g_ {}, m_q_ {}, m_pm_ {};
  double m_nref_ {0.0};
  OutputClamp m_rate_ {};
  NonWindup m_gate_ {};
};

/// PSS/E IEEEG1 (IEEE type 1 turbine-governor, 1973 / 1981): speed
/// lead-lag K (1 + T2 s)/(1 + T1 s), valve servo 1/T3 with the rate
/// limits UC/UO and the position limits PMIN/PMAX (non-windup), four
/// turbine lags T4..T7 in cascade, Pm = K1 y4 + K3 y5 + K5 y6 + K7 y7 (the
/// high-pressure shaft; K2/K4/K6/K8 feed a second machine, unsupported).
/// A lag with T = 0 passes its input.  Initialised from Pm0: valve x0 =
/// Pm0/(K1 + K3 + K5 + K7), every lag at x0, Pref = x0.
class Ieeeg1Dae final : public DaeDevice
{
public:
  Ieeeg1Dae(const DaeContext& /*ctx*/, const Ieeeg1& p, MachineDae& machine);
  [[nodiscard]] std::string_view model() const noexcept override
  {
    return "ieeeg1";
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
  [[nodiscard]] int num_roots() const noexcept override { return 4; }
  void roots(double t,
             std::span<const double> z,
             std::span<double> g) const override;
  bool on_root(int k, double t, std::span<double> z) override;
  bool update_modes(double t, std::span<const double> z) override;
  /// The rate clamp (roots 0, 1) and the limited state (2, 3): output
  /// clamp and non-windup policies (control_dae.hpp).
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

  [[nodiscard]] double pref() const noexcept { return m_pref_; }
  void set_pref(double v) noexcept { m_pref_ = v; }
  [[nodiscard]] VarIdx var_valve() const noexcept { return m_x_; }
  [[nodiscard]] VarIdx var_pm() const noexcept { return m_pm_; }
  [[nodiscard]] int rate_mode() const noexcept { return m_rate_.mode; }
  [[nodiscard]] int valve_mode() const noexcept { return m_valve_.mode; }

private:
  /// The servo rate (Pref − K·ll − x)/T3 and its gradient.
  struct Rate
  {
    double v {0.0};
    double ddw {0.0}, dll {0.0}, dx {0.0};
  };
  [[nodiscard]] Rate rate(std::span<const double> z) const;
  [[nodiscard]] double clipped(double v) const noexcept;

  Ieeeg1 m_p_;
  MachineDae& m_machine_;
  std::array<double, 4> m_t_ {};  ///< T4..T7
  std::array<double, 4> m_k_ {};  ///< K1, K3, K5, K7
  MaybeVar m_ll_ {};  ///< speed lead-lag state (T1 > 0)
  VarIdx m_x_ {}, m_pm_ {};
  std::array<VarIdx, 4> m_y_ {};
  double m_pref_ {0.0};
  OutputClamp m_rate_ {};
  NonWindup m_valve_ {};
};

}  // namespace gtopt::stab
