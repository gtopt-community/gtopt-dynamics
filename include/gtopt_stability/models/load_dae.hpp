// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      load_dae.hpp
 * @brief     Voltage- and frequency-dependent static loads
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * Exponential load with frequency dependence (IEEE Task Force on Load
 * Representation, "Standard load models for power flow and dynamic
 * performance simulation", IEEE Trans. PWRS 10(3), 1995; PowerFactory
 * general load; PSAT / ANDES FLoad):
 *
 *     P = P0 (V/V0)^np F(kpf, Δf),   Q = Q0 (V/V0)^nq F(kqf, Δf),
 *     F = 1 + k·Δf (linear, default)  |  (1 + Δf)^k (power, ANDES).
 *
 * Below `vlow` the load is a constant impedance (its value at vlow), as
 * the ZIP load (PSS/E PQBRAK); the switch is a root.  Δf [p.u.] is the
 * bus frequency deviation, read from the shared BusFrequencyDae of
 * (bus, tf), only when kpf or kqf is non-zero.
 */

#pragma once

#include <array>
#include <expected>
#include <span>
#include <string>
#include <string_view>
#include <utility>

#include <gtopt_stability/dae_problem.hpp>
#include <gtopt_stability/models/bus_frequency_dae.hpp>
#include <gtopt_stability/models/context.hpp>
#include <gtopt_stability/models/control_dae.hpp>

namespace gtopt::stab
{

/// Exponential, frequency-dependent load (consumes; injects −I).
class ExpLoadDae final : public LoadDevice
{
public:
  struct Data
  {
    std::string name {};
    int bus {0};
    Complex s0 {};  ///< consumed P + jQ at the load flow [p.u. system]
    double np {0.0}, nq {0.0};  ///< voltage exponents
    double kpf {0.0}, kqf {0.0};  ///< frequency sensitivities
    bool power_form {false};  ///< F = (1 + Δf)^k instead of 1 + k·Δf
    double tf {0.02};  ///< frequency washout [s]
    double vlow {0.7};  ///< constant impedance below it [p.u.]
    /// The shared bus-frequency measurement (bus, tf); required when
    /// kpf or kqf is non-zero.
    const BusFrequencyDae* meter {nullptr};
  };
  ExpLoadDae(const DaeContext& ctx, Data d);
  [[nodiscard]] std::string_view model() const noexcept override
  {
    return "exp_load";
  }
  [[nodiscard]] const std::string& name() const noexcept override
  {
    return m_d_.name;
  }
  /// No unknowns of its own (the frequency is the shared meter's).
  void declare(DaeProblem& /*problem*/) override {}
  void residual(double t,
                std::span<const double> z,
                std::span<double> phi) const override;
  void jacobian(double t,
                std::span<const double> z,
                JacobianSink& jac) const override;
  [[nodiscard]] std::expected<void, std::string> initialize(
      std::span<double> z) override;
  [[nodiscard]] int num_roots() const noexcept override { return 1; }
  void roots(double t,
             std::span<const double> z,
             std::span<double> g) const override;
  bool on_root(int k, double t, std::span<double> z) override;
  bool update_modes(double t, std::span<const double> z) override;

  /// Consumed current at z (after shedding).
  [[nodiscard]] Complex current(std::span<const double> z) const override;
  [[nodiscard]] Complex s0() const noexcept override { return m_d_.s0; }
  [[nodiscard]] bool accepts_operating_power(Complex /*s0*/) const override
  {
    return true;
  }
  void set_operating_power(Complex s0) override { m_d_.s0 = s0; }
  /// Consumed P + jQ at z [p.u. system base] (after shedding).
  [[nodiscard]] Complex power(std::span<const double> z) const;
  [[nodiscard]] bool low_voltage() const noexcept { return m_low_; }
  [[nodiscard]] bool frequency_dependent() const noexcept
  {
    return m_d_.kpf != 0.0 || m_d_.kqf != 0.0;
  }
  /// Bus frequency deviation seen by the load (0 when not dependent).
  [[nodiscard]] double frequency_deviation(std::span<const double> z) const;
  /// The measurement read (nullptr when not frequency dependent).
  [[nodiscard]] const BusFrequencyDae* meter() const noexcept
  {
    return frequency_dependent() ? m_d_.meter : nullptr;
  }

private:
  struct Eval;
  [[nodiscard]] Eval eval(std::span<const double> z) const;

  const DaeContext& m_ctx_;
  Data m_d_;
  double m_v0_ {1.0};
  double m_vlow_ {0.7};  ///< min(vlow, load-flow |V|)
  bool m_low_ {false};
};

/// Induction motor (PSS/E CIM5 double cage, PSAT / ANDES Motor5;
/// single cage when `double_cage` is false: Motor3) taking a demand's
/// active power, network frame, motor convention (I consumed):
///
///   V = E'' + (ra + j x'') I
///   E1' = −j ω_b s E1 − (E1 − j (x0 − x') I)/T'0
///   E2' = −j ω_b s E2 − (E1 − j (x0 − x') I)/T'0
///         + (E1 − E2 + j (x' − x'') I)/T''0
///   2H s' = Tm(ω) − Te,  Te = Re(E2 conj I),  ω = 1 − s
///   Tm = T0 ω^D (c1 + c2 ω + c3 ω²)/(c1 + c2 ω0 + c3 ω0²)
///
/// x0 = xa + xm, x' = xa + x1 xm/(x1 + xm), x'' = xa + x1 x2 xm/(x1 x2
/// + x1 xm + x2 xm), T'0 = (x1 + xm)/(ω_b r1), T''0 = (x2 + x1 xm/(x1 +
/// xm))/(ω_b r2).  Initialisation: the slip carrying the load-flow P at
/// the load-flow |V| (below the breakdown slip), T0 = Te0; the Q
/// difference is a constant shunt (PSS/E).  Single cage: E2 = E1, x'' =
/// x'.  A long low voltage stalls it (s → 1), with no trip.  Locked
/// rotor: a load torque that stays > 0 at standstill (D = 0, c1 > 0)
/// would drive ω < 0, so the rotor locks at ω = 0 (s' = 0) while Te <
/// Tm(0+) and is released when Te reaches it (two zero-crossing roots,
/// no chattering at s = 1).
class MotorDae final : public LoadDevice
{
public:
  struct Data
  {
    std::string name {};
    int bus {0};
    Complex s0 {};  ///< consumed P + jQ at the load flow [p.u. system]
    double mbase {1.0};  ///< [MVA]
    double ra {0.0}, xa {0.1}, xm {3.0};
    double r1 {0.01}, x1 {0.1};
    bool double_cage {true};
    double r2 {0.01}, x2 {0.1};
    double h {1.0};  ///< inertia [s] on mbase
    double d {0.0};  ///< load torque speed exponent
    double c1 {1.0}, c2 {0.0}, c3 {0.0};  ///< load torque polynomial
  };
  MotorDae(const DaeContext& ctx, Data d);
  [[nodiscard]] std::string_view model() const noexcept override
  {
    return "motor";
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
  [[nodiscard]] Complex current(std::span<const double> z) const override;
  [[nodiscard]] Complex s0() const noexcept override { return m_d_.s0; }
  [[nodiscard]] bool accepts_operating_power(Complex /*s0*/) const override
  {
    return true;
  }
  void set_operating_power(Complex s0) override { m_d_.s0 = s0; }

  [[nodiscard]] double slip(std::span<const double> z) const;
  [[nodiscard]] double slip0() const noexcept { return m_s0_; }
  [[nodiscard]] double te(std::span<const double> z) const;
  [[nodiscard]] double tm(std::span<const double> z) const;
  /// Q compensation shunt susceptance [p.u. system] (capacitive > 0).
  [[nodiscard]] double b_comp() const noexcept { return m_bc_; }
  /// Steady-state stator current [p.u. mbase] at slip s and voltage V.
  [[nodiscard]] Complex steady_current(double s, Complex v) const;
  [[nodiscard]] VarIdx var_slip() const noexcept { return m_s_; }
  /// Locked rotor at standstill (see the class note).
  [[nodiscard]] bool locked() const noexcept { return m_locked_; }

  [[nodiscard]] int num_roots() const noexcept override { return 1; }
  void roots(double t,
             std::span<const double> z,
             std::span<double> g) const override;
  bool on_root(int k, double t, std::span<double> z) override;
  bool update_modes(double t, std::span<const double> z) override;

private:
  struct Eval;
  [[nodiscard]] Eval eval(std::span<const double> z) const;
  [[nodiscard]] std::pair<double, double> load_torque(double w) const;
  /// Load torque at ω → 0+ (> 0 only when it can lock the rotor).
  [[nodiscard]] double standstill_torque() const noexcept;

  const DaeContext& m_ctx_;
  Data m_d_;
  double m_x0_ {0.0}, m_xp_ {0.0}, m_xpp_ {0.0};  ///< x0, x', x''
  double m_t1_ {0.0}, m_t2_ {0.0};  ///< T'0, T''0 [s]
  VarIdx m_e1r_ {}, m_e1i_ {}, m_e2r_ {}, m_e2i_ {}, m_s_ {};
  double m_s0_ {0.0};
  double m_t0_ {0.0};  ///< T0 / normalisation of the torque law
  double m_bc_ {0.0};
  bool m_locked_ {false};
};

}  // namespace gtopt::stab
