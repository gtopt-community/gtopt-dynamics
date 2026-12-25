// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      machine_dae.hpp
 * @brief     Synchronous machines: GENCLS, Sixth (TOPS/PowerFactory), GENROU
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * Frame: the network phasors rotate at the nominal frequency; the rotor
 * angle δ is the q-axis angle in that frame,
 *
 *     V = (Vq − j·Vd)·e^{jδ},   I = (Iq − j·Id)·e^{jδ}   (machine base),
 *
 * so Vd = Vr sinδ − Vi cosδ, Vq = Vr cosδ + Vi sinδ.  The stator is
 * algebraic and speed-independent (PSS/E, PowerFactory RMS):
 *
 *     Vd = E''d − Ra·Id + X''·Iq,    Vq = E''q − Ra·Iq − X''·Id,
 *
 * solved explicitly for (Id, Iq), so a machine has no algebraic unknowns:
 * it injects I(δ, V, emfs) into its bus.  Unknowns: δ [rad], Δω [p.u.]
 * (mass 2H) and the model's flux states (mass = their time constant).
 *
 * Swing (`SwingForm`), Te the air-gap power Pe + Ra|I|² (the stator
 * copper loss decelerates the rotor; ANDES te = ψd·iq − ψq·id, PSS/E):
 *   pss_e:  2H Δω' = (Pm − D·Δω)/(1+Δω) − Te
 *   torque: 2H Δω' = Pm/(1+Δω) − Te − D·Δω   (TOPS GEN, PowerFactory)
 *   power:  2H Δω' = Pm − Te − D·Δω          (ANDES, PSAT)
 *   torque_terminal / power_terminal: the same with the terminal power
 *   Pe instead of Te (the forms before 2026-12-08; equal when Ra = 0).
 * Pm0 = Te0 (Pe0 in the *_terminal forms).
 *   δ' = ω_b·Δω.
 *
 * Equation sources: TOPS `GEN` (MIT) for Sixth; PowerSimulationsDynamics.jl
 * `RoundRotorQuadratic` / `SalientPoleQuadratic` (BSD-3), themselves ports
 * of PSS/E GENROU / GENSAL, for GENROU and GENSAL.
 */

#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <utility>

#include <gtopt_stability/dynamic.hpp>
#include <gtopt_stability/models/context.hpp>
#include <gtopt_stability/models/signal_source.hpp>

namespace gtopt::stab
{

enum class SwingForm : std::uint8_t
{
  pss_e,
  torque,
  power,
  torque_terminal,  ///< torque with the terminal power Pe (no Ra·I²)
  power_terminal,  ///< power with the terminal power Pe (no Ra·I²)
};

/// True when the swing equation's electrical power is the air-gap power
/// Te = Pe + Ra·I² (every form but the *_terminal ones).
[[nodiscard]] constexpr bool swing_air_gap(SwingForm f) noexcept
{
  return f != SwingForm::torque_terminal && f != SwingForm::power_terminal;
}

[[nodiscard]] std::optional<SwingForm> parse_swing(std::string_view s);

/// Local gradient over the slots that the stator currents depend on:
/// δ, Vr, Vi and up to four flux states.
inline constexpr int k_slot_delta = 0;
inline constexpr int k_slot_vr = 1;
inline constexpr int k_slot_vi = 2;
inline constexpr int k_slot_x0 = 3;  ///< first internal state
inline constexpr int k_slot_x1 = 4;
inline constexpr int k_slot_x2 = 5;
inline constexpr int k_slot_x3 = 6;
inline constexpr int k_num_slots = 7;
using Grad = std::array<double, k_num_slots>;

/// The stator solution and its gradients (machine base).
struct StatorEval
{
  double vd {}, vq {}, id {}, iq {}, pe {}, te {};
  Grad g_vd {}, g_vq {}, g_id {}, g_iq {}, g_pe {}, g_te {};
};

/// Solve the stator for given subtransient emfs (with gradients).
[[nodiscard]] StatorEval solve_stator(double delta,
                                      double vr,
                                      double vi,
                                      double ed,
                                      const Grad& g_ed,
                                      double eq,
                                      const Grad& g_eq,
                                      double ra,
                                      double x);

/// A machine quantity a controller may read (block-graph source
/// endpoints `machine.<signal>`), machine base [p.u.].
enum class MachineSignal : std::uint8_t
{
  pe,  ///< electrical power P_e = vd·id + vq·iq
  pm,  ///< mechanical power (the governor's unknown, else P_m0)
  pacc,  ///< accelerating power P_m − (electrical power of the swing
         ///< equation: T_e = P_e + Ra·I², P_e in the *_terminal forms)
  ifd,  ///< field current X_ad·I_fd (PSS/E LADIFD); none on GENCLS
  it_re,  ///< terminal current, network frame, real part
  it_im,  ///< terminal current, imaginary part
  qe,  ///< reactive output Q_e = vq·id − vd·iq
  id,  ///< stator current, d axis (machine frame)
  iq,  ///< stator current, q axis
};

/// Machine-generic part: swing, injection, controller ports.
class MachineDae
    : public DaeDevice
    , public SignalSource
{
public:
  struct Common
  {
    std::string name {};
    int bus {0};
    double mbase {100.0};
    double cosn {1.0};  ///< rated power factor
    double h {1.0};
    double d {0.0};
    double ra {0.0};
    SwingForm swing {SwingForm::pss_e};
    Complex s0 {};  ///< load-flow injection, system base [p.u.]
    /// PSS/E H = 0: the rotor never moves (Δω ≡ 0, δ fixed), the EMF
    /// stays behind the machine's own reactances; `h` is not used.
    bool infinite_inertia {false};
  };

  MachineDae(const DaeContext& ctx, Common c);

  [[nodiscard]] const std::string& name() const noexcept override
  {
    return m_c_.name;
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

  // ---- ports ---------------------------------------------------------
  void connect_efd(VarIdx var) noexcept { m_efd_var_ = var; }
  void connect_pm(VarIdx var) noexcept { m_pm_var_ = var; }
  [[nodiscard]] VarIdx var_delta() const noexcept { return m_delta_; }
  [[nodiscard]] VarIdx var_dw() const noexcept { return m_dw_; }
  [[nodiscard]] int bus() const noexcept { return m_c_.bus; }
  [[nodiscard]] double efd0() const noexcept { return m_efd0_; }
  [[nodiscard]] double pm0() const noexcept { return m_pm0_; }
  [[nodiscard]] double efd(std::span<const double> z) const;
  [[nodiscard]] double pm(std::span<const double> z) const;
  [[nodiscard]] double h() const noexcept { return m_c_.h; }
  /// Share of the mechanical power reaching the rotor (1 = all; an
  /// automatic generation reduction, ERAG, lowers it: fast valving).
  [[nodiscard]] double pm_scale() const noexcept { return m_pm_scale_; }
  [[nodiscard]] bool accepts_operating_power(Complex /*s0*/) const override
  {
    return true;
  }
  void set_operating_power(Complex s0) override { m_c_.s0 = s0; }
  void set_pm_scale(double s) noexcept { m_pm_scale_ = s; }
  [[nodiscard]] double mbase() const noexcept { return m_c_.mbase; }
  /// Rated power factor (data `cosn`, default 1).
  [[nodiscard]] double cosn() const noexcept { return m_c_.cosn; }
  /// Rated active power mbase·cosn [MW]: the base of PowerFactory's
  /// turbine power `pt` (pm [p.u. of mbase] = pt·cosn).
  [[nodiscard]] double p_rated() const noexcept
  {
    return m_c_.mbase * m_c_.cosn;
  }
  /// Nominal frequency [Hz] (case `f_base`).
  [[nodiscard]] double f_nominal() const noexcept;
  /// Stator solution at z (outputs, tests).
  [[nodiscard]] StatorEval stator(std::span<const double> z) const;
  /// Injected current, system base.
  [[nodiscard]] Complex current(std::span<const double> z) const;
  /// The same from a stator solution already computed at z (the residual
  /// solves the stator once).
  [[nodiscard]] Complex current(std::span<const double> z,
                                const StatorEval& s) const;
  /// Subtransient emfs (E''d, E''q) (outputs).
  [[nodiscard]] std::pair<double, double> emf(std::span<const double> z) const;

  /// A machine quantity at z with its gradient; nullopt when this machine
  /// has no such quantity (the field current of GENCLS).  `initializing`:
  /// P_m reads P_m0 (the governor is initialised after the machine).
  [[nodiscard]] std::optional<SignalValue> signal(MachineSignal sig,
                                                  std::span<const double> z,
                                                  bool initializing) const;
  [[nodiscard]] bool has_signal(MachineSignal sig) const noexcept;

  // ---- SignalSource: endpoints machine.<sig> ---------------------------
  /// Handle of `machine.dw` (the speed unknown); the others are the
  /// MachineSignal values.
  static constexpr int k_signal_dw = 64;
  static constexpr int k_sink_efd = 0;
  static constexpr int k_sink_pm = 1;
  [[nodiscard]] std::string_view signal_scope() const noexcept override
  {
    return "machine";
  }
  [[nodiscard]] std::string_view signal_model() const noexcept override
  {
    return model();
  }
  [[nodiscard]] std::string_view signal_name() const noexcept override
  {
    return name();
  }
  [[nodiscard]] int signal_bus() const noexcept override { return bus(); }
  [[nodiscard]] double signal_mbase() const noexcept override
  {
    return mbase();
  }
  [[nodiscard]] int find_signal(std::string_view sig) const noexcept override;
  [[nodiscard]] bool has_signal(int id) const noexcept override;
  [[nodiscard]] bool signal_is_unknown(int id) const noexcept override
  {
    return id == k_signal_dw;
  }
  [[nodiscard]] MaybeVar signal_var(int id) const noexcept override;
  [[nodiscard]] std::optional<SignalValue> signal_value(
      int id, std::span<const double> z, bool initializing) const override;
  [[nodiscard]] int find_sink(std::string_view sig) const noexcept override;
  [[nodiscard]] bool connect_sink(int id, VarIdx var) override;
  [[nodiscard]] double sink_initial(int id) const override;

protected:
  /// Subtransient emfs and gradients over the slots.
  virtual void emfs(std::span<const double> z,
                    double& ed,
                    Grad& g_ed,
                    double& eq,
                    Grad& g_eq) const = 0;
  /// Subtransient reactance X'' (stator).
  [[nodiscard]] virtual double xpp() const noexcept = 0;
  /// Declare the flux states (after δ, Δω); fill `m_x_`.
  virtual void declare_states(DaeProblem& problem) = 0;
  /// Flux-state residuals and Jacobian rows.
  virtual void state_residual(std::span<const double> z,
                              const StatorEval& s,
                              std::span<double> phi) const = 0;
  virtual void state_jacobian(std::span<const double> z,
                              const StatorEval& s,
                              JacobianSink& jac) const = 0;
  /// Initial δ, flux states, Efd and Pm from the terminal V and I
  /// (machine base).
  [[nodiscard]] virtual std::expected<void, std::string> init_states(
      std::span<double> z, Complex v, Complex i) = 0;

  /// The model has a field winding (field_current is defined).
  [[nodiscard]] virtual bool has_field() const noexcept { return false; }
  /// X_ad·I_fd at z (adds its gradient to `out`); false: no field winding.
  [[nodiscard]] virtual bool field_current(std::span<const double> /*z*/,
                                           const StatorEval& /*s*/,
                                           SignalValue& /*out*/) const
  {
    return false;
  }
  /// Add scale · g over the active slots.
  void add_grad(SignalValue& out, const Grad& g, double scale) const;

  /// Global column of slot s.
  [[nodiscard]] VarIdx col(int s) const noexcept
  {
    return m_slot_col_[static_cast<std::size_t>(s)];
  }
  /// Emit d(row)/d(slots) for the active slots.
  void emit_grad(JacobianSink& jac,
                 VarIdx row,
                 const Grad& g,
                 double scale) const;
  [[nodiscard]] static double zval(std::span<const double> z, VarIdx var)
  {
    return at(z, var);
  }
  /// Residual row owned by unknown v.
  [[nodiscard]] static double& prow(std::span<double> phi, VarIdx v)
  {
    return row(phi, eq_of(v));
  }

  const DaeContext& m_ctx_;
  Common m_c_;
  VarIdx m_delta_ {};
  VarIdx m_dw_ {};
  std::array<VarIdx, k_num_slots> m_slot_col_ {};
  int m_num_state_slots_ {0};
  MaybeVar m_efd_var_ {};
  MaybeVar m_pm_var_ {};
  double m_efd0_ {0.0};
  double m_pm0_ {0.0};
  double m_pm_scale_ {1.0};
};

/// GENCLS: constant |E'| behind Ra + jX'd.
class GenclsDae final : public MachineDae
{
public:
  GenclsDae(const DaeContext& ctx, Common c, double xdp);
  [[nodiscard]] std::string_view model() const noexcept override
  {
    return "gencls";
  }

protected:
  void emfs(std::span<const double> z,
            double& ed,
            Grad& g_ed,
            double& eq,
            Grad& g_eq) const override;
  [[nodiscard]] double xpp() const noexcept override { return m_xdp_; }
  void declare_states(DaeProblem& /*problem*/) override {}
  void state_residual(std::span<const double> /*z*/,
                      const StatorEval& /*s*/,
                      std::span<double> /*phi*/) const override
  {
  }
  void state_jacobian(std::span<const double> /*z*/,
                      const StatorEval& /*s*/,
                      JacobianSink& /*jac*/) const override
  {
  }
  [[nodiscard]] std::expected<void, std::string> init_states(
      std::span<double> z, Complex v, Complex i) override;

private:
  double m_xdp_;
  double m_e_ {1.0};  ///< |E'|, fixed at initialisation
};

/// Sixth-order subtransient model (TOPS `GEN` / PowerFactory standard).
class SixthDae final : public MachineDae
{
public:
  SixthDae(const DaeContext& ctx, Common c, Sixth p);
  [[nodiscard]] std::string_view model() const noexcept override
  {
    return "sixth";
  }

protected:
  void emfs(std::span<const double> z,
            double& ed,
            Grad& g_ed,
            double& eq,
            Grad& g_eq) const override;
  [[nodiscard]] double xpp() const noexcept override { return m_p_.xdpp; }
  void declare_states(DaeProblem& problem) override;
  void state_residual(std::span<const double> z,
                      const StatorEval& s,
                      std::span<double> phi) const override;
  void state_jacobian(std::span<const double> z,
                      const StatorEval& s,
                      JacobianSink& jac) const override;
  [[nodiscard]] bool has_field() const noexcept override { return true; }
  [[nodiscard]] bool field_current(std::span<const double> z,
                                   const StatorEval& s,
                                   SignalValue& out) const override;
  [[nodiscard]] std::expected<void, std::string> init_states(
      std::span<double> z, Complex v, Complex i) override;

private:
  Sixth m_p_;
  VarIdx m_eqp_ {}, m_edp_ {}, m_eqpp_ {}, m_edpp_ {};
};

/// PSS/E machine saturation Se(x) of S(1.0) = s10, S(1.2) = s12, with
/// its derivative: quadratic B (x − A)² / x above the knee A (GENROU,
/// GENSAL) or exponential s10·x^n, n = ln(s12/s10)/ln 1.2 (GENROE,
/// GENSAE; OpenIPSL `SE_exp`).  s10 = 0 or s12 = 0: no saturation, as
/// PSS/E.
class PsseSaturation
{
public:
  enum class Kind : std::uint8_t
  {
    quadratic,
    exponential,
  };
  PsseSaturation() = default;
  PsseSaturation(Kind kind, double s10, double s12) noexcept;
  [[nodiscard]] std::pair<double, double> operator()(double x) const noexcept;
  [[nodiscard]] Kind kind() const noexcept { return m_kind_; }

private:
  Kind m_kind_ {Kind::quadratic};
  double m_a_ {0.0};  ///< knee A (quadratic) or exponent n (exponential)
  double m_b_ {0.0};  ///< B (quadratic) or s10 (exponential); 0: off
};

/// PSS/E GENROU (quadratic saturation on |ψ''|).
class GenrouDae final : public MachineDae
{
public:
  /// `kind` exponential: PSS/E GENROE (same model, Se(x) = S10·x^n)
  GenrouDae(const DaeContext& ctx,
            Common c,
            const Genrou& p,
            PsseSaturation::Kind kind = PsseSaturation::Kind::quadratic);
  [[nodiscard]] std::string_view model() const noexcept override
  {
    return m_sat_.kind() == PsseSaturation::Kind::exponential ? "genroe"
                                                              : "genrou";
  }
  /// Se(x) and dSe/dx (PsseSaturation).
  [[nodiscard]] std::pair<double, double> saturation(double x) const noexcept
  {
    return m_sat_(x);
  }

protected:
  void emfs(std::span<const double> z,
            double& ed,
            Grad& g_ed,
            double& eq,
            Grad& g_eq) const override;
  [[nodiscard]] double xpp() const noexcept override { return m_p_.xdpp; }
  void declare_states(DaeProblem& problem) override;
  void state_residual(std::span<const double> z,
                      const StatorEval& s,
                      std::span<double> phi) const override;
  void state_jacobian(std::span<const double> z,
                      const StatorEval& s,
                      JacobianSink& jac) const override;
  [[nodiscard]] bool has_field() const noexcept override { return true; }
  [[nodiscard]] bool field_current(std::span<const double> z,
                                   const StatorEval& s,
                                   SignalValue& out) const override;
  [[nodiscard]] std::expected<void, std::string> init_states(
      std::span<double> z, Complex v, Complex i) override;

private:
  /// Field and q-axis magnetising terms with gradients.
  void field_terms(std::span<const double> z,
                   const StatorEval& s,
                   double& xad,
                   Grad& g_xad,
                   double& xaq,
                   Grad& g_xaq) const;

  Genrou m_p_;
  double m_gd1_ {}, m_gq1_ {}, m_gd2_ {}, m_gq2_ {}, m_gqd_ {};
  PsseSaturation m_sat_ {};
  VarIdx m_eqp_ {}, m_edp_ {}, m_psikd_ {}, m_psikq_ {};
};

/// PSS/E GENSAL: salient pole, d-axis e'q and ψkd, q-axis ψ''q, X''q =
/// X''d, quadratic saturation Se(e'q) on the d axis only.
///   T'd0 e'q'  = Efd − XadIfd
///   T''d0 ψkd' = e'q − ψkd − (X'd − Xl) Id
///   T''q0 ψ''q' = −ψ''q − (Xq − X''d) Iq
///   XadIfd = e'q (1 + Se(e'q)) + (Xd − X'd)(Id + γd2 (e'q − ψkd − (X'd −
///   Xl) Id)),  E''q = γd1 e'q + (1 − γd1) ψkd,  E''d = −ψ''q.
class GensalDae final : public MachineDae
{
public:
  /// `kind` exponential: PSS/E GENSAE, Se(x) = S10·x^n of the air-gap
  /// flux |ψ''| on both axes (XadIfd = e'q + Se ψ''d + …, T''q0 ψ''q' =
  /// … − Se (Xq − Xl)/(Xd − Xl) ψ''q; OpenIPSL PSSE.GENSAE and
  /// PowerSimulationsDynamics.jl SalientPoleExponential, both verified
  /// against PSS/E)
  GensalDae(const DaeContext& ctx,
            Common c,
            const Gensal& p,
            PsseSaturation::Kind kind = PsseSaturation::Kind::quadratic);
  [[nodiscard]] std::string_view model() const noexcept override
  {
    return m_sat_.kind() == PsseSaturation::Kind::exponential ? "gensae"
                                                              : "gensal";
  }
  [[nodiscard]] std::pair<double, double> saturation(double x) const noexcept
  {
    return m_sat_(x);
  }

protected:
  void emfs(std::span<const double> z,
            double& ed,
            Grad& g_ed,
            double& eq,
            Grad& g_eq) const override;
  [[nodiscard]] double xpp() const noexcept override { return m_p_.xdpp; }
  void declare_states(DaeProblem& problem) override;
  void state_residual(std::span<const double> z,
                      const StatorEval& s,
                      std::span<double> phi) const override;
  void state_jacobian(std::span<const double> z,
                      const StatorEval& s,
                      JacobianSink& jac) const override;
  [[nodiscard]] bool has_field() const noexcept override { return true; }
  [[nodiscard]] bool field_current(std::span<const double> z,
                                   const StatorEval& s,
                                   SignalValue& out) const override;
  [[nodiscard]] std::expected<void, std::string> init_states(
      std::span<double> z, Complex v, Complex i) override;

private:
  /// XadIfd and its gradient.
  [[nodiscard]] double field(std::span<const double> z,
                             const StatorEval& s,
                             Grad& g) const;
  /// PSS/E GENSAE (exponential): saturation of the air-gap flux on both
  /// axes, not of e'q on the d axis only.
  [[nodiscard]] bool gensae() const noexcept
  {
    return m_sat_.kind() == PsseSaturation::Kind::exponential;
  }
  /// Air-gap flux ψ'' = (ψ''d, ψ''q), Se(|ψ''|), dSe/d|ψ''| and
  /// d|ψ''|/d(e'q, ψkd, ψ''q).
  struct Airgap
  {
    double psid {0.0};
    double psiq {0.0};
    double se {0.0};
    double dse {0.0};
    double dpsi_x0 {0.0};
    double dpsi_x1 {0.0};
    double dpsi_x2 {0.0};
  };
  [[nodiscard]] Airgap airgap(std::span<const double> z) const noexcept;

  Gensal m_p_;
  double m_gd1_ {}, m_gd2_ {}, m_gqd_ {};
  PsseSaturation m_sat_ {};
  VarIdx m_eqp_ {}, m_psikd_ {}, m_psiqpp_ {};
};

}  // namespace gtopt::stab
