// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      svc_dae.hpp
 * @brief     Static var compensator: PSS/E CSVGN1
 * @date      2026-12-07
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * CSVGN1 (PSS/E static shunt compensator; PowerSimulationsDynamics
 * CSVGN1): a fixed capacitor bank CBASE [Mvar] in parallel with a
 * thyristor-controlled reactor of MBASE [Mvar], on the load-flow
 * generator that holds the bus voltage.  With m = |V|:
 *
 *   u    = K (m − Vref)
 *   y    = (1 + s(T1 + T2) + s² T1 T2)/(1 + s(T3 + T4) + s² T3 T4) · u,
 *          output clamp [VMIN, VMAX]
 *   T5 R' = y − R,  R in [RMIN/MBASE, 1] (non-windup)
 *   B    = (CBASE − R · MBASE)/S_base,  I = −j B V injected
 *
 * so the injected reactive power is B·m² (capacitive B > 0).  The lead-
 * lag is in controllable canonical form (T3 T4 x1' = u − (T3 + T4) x1 −
 * x2, x2' = x1; x1 algebraic when T3 T4 = 0), as in
 * PowerSimulationsDynamics.  VMIN/VMAX clamp its output (the lead-lag
 * states keep integrating); RMIN/1 are a non-windup limit on the
 * thyristor lag.  Every limit is a mode switched at a zero crossing.
 *
 * Initialisation: B0 = Q0/m0² from the load flow (P0 must be 0), R0 =
 * (CBASE − B0 S_base)/MBASE, y0 = R0, x1 = 0, x2 = R0, Vref = m0 − R0/K.
 *
 * Sources: Siemens PTI, PSS/E Model Library, CSVGN1; validated against
 * the PSS/E results of PowerSimulationsDynamics' test 49
 * (cases/psse_csvgn1).
 */

#pragma once

#include <string>

#include <gtopt_stability/dynamic.hpp>
#include <gtopt_stability/models/context.hpp>
#include <gtopt_stability/models/control_dae.hpp>

namespace gtopt::stab
{

class SvcDae final : public DaeDevice
{
public:
  /// A CSVGN1 holds no active power (checked at the build): a new
  /// point with P != 0 is refused.
  [[nodiscard]] bool accepts_operating_power(Complex s0) const override
  {
    return std::abs(s0.real()) <= 1e-6;
  }
  void set_operating_power(Complex s0) override { m_d_.s0 = s0; }
  struct Data
  {
    std::string name {};
    int bus {0};
    Complex s0 {};  ///< injected P + jQ at the load flow [p.u. system]
    double k {1.0};
    double t1 {0.0}, t2 {0.0}, t3 {0.0}, t4 {0.0}, t5 {0.01};
    double rmin {0.0};  ///< [Mvar]
    double vmax {1.0}, vmin {0.0};
    double cbase {0.0};  ///< capacitor bank [Mvar]
    double mbase {100.0};  ///< reactor [Mvar]
  };
  SvcDae(const DaeContext& ctx, Data d);
  [[nodiscard]] std::string_view model() const noexcept override
  {
    return "csvgn1";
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
  bool on_root(int k, double t, std::span<double> z) override;
  bool update_modes(double t, std::span<const double> z) override;
  /// The rate clamp (roots 0, 1) and the limited state (2, 3): output
  /// clamp and non-windup policies (control_dae.hpp).
  [[nodiscard]] int root_hold_sign(int k) const override;
  [[nodiscard]] RootPolicy root_policy(int k) const override;
  [[nodiscard]] bool has_limits() const noexcept override { return true; }
  [[nodiscard]] double limit_overshoot(
      std::span<const double> z) const override;

  /// Shunt susceptance [p.u. system] (capacitive > 0).
  [[nodiscard]] double susceptance(std::span<const double> z) const;
  /// Injected reactive power [p.u. system].
  [[nodiscard]] double q(std::span<const double> z) const;
  [[nodiscard]] double vref() const noexcept { return m_vref_; }
  [[nodiscard]] VarIdx var_r() const noexcept { return m_r_; }
  [[nodiscard]] int lead_lag_mode() const noexcept { return m_out_.mode; }
  [[nodiscard]] int thyristor_mode() const noexcept { return m_lim_.mode; }

private:
  /// u = K(|V| − Vref) and the unclamped lead-lag output y.
  struct Eval;
  [[nodiscard]] Eval eval(std::span<const double> z) const;
  /// The lead-lag output after its clamp (the mode's bound when clamped).
  [[nodiscard]] double clamped(double y) const noexcept;

  const DaeContext& m_ctx_;
  Data m_d_;
  double m_a1_ {0.0}, m_a2_ {0.0};  ///< T3 + T4, T3 T4
  double m_b1_ {0.0}, m_b2_ {0.0};  ///< T1 + T2, T1 T2
  VarIdx m_x1_ {}, m_x2_ {}, m_r_ {};
  double m_vref_ {1.0};
  OutputClamp m_out_ {};
  NonWindup m_lim_ {};
};

}  // namespace gtopt::stab
