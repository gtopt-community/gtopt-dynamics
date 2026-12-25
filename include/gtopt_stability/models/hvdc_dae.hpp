// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      hvdc_dae.hpp
 * @brief     Two-terminal VSC-HVDC link: RMS averaged model
 * @date      2026-12-08
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * One device for the whole link (both converters, the DC circuit and the
 * controls), because the DC network couples the two AC terminals.  The
 * converters are controlled current sources aligned with a PLL angle φ
 * (or with the terminal voltage when the PLL gains are 0):
 *
 *     I = (S/S_sys) (id − j iq) e^{jφ},   S = V conj(I) = U (id + j iq)
 *
 * (generator convention: id > 0 exports to the AC side, iq > 0 injects
 * capacitive reactive power), on the converter rating S.  Per end k:
 *
 *  - PLL (Dynawo `PLL`): vq = Vi cos φ − Vr sin φ,
 *    φ' = ω_b (kp_pll vq + ξ), ξ' = ki_pll vq;
 *  - inner current loops: t_id id' = id_ref − id, t_iq iq' = iq_ref − iq
 *    (algebraic with t = 0, as in the RTE model);
 *  - measurements: lags t_mu on U, t_mq on Q, t_mp on P (P end);
 *  - reactive channel (RTE `AcVoltageControl`): "v" mode
 *    Q_U = kp_ac e + x_u, e = U_ref − U_m − λ Q_m, x_u' = ki_ac (e +
 *    Q_lim − Q_U) (frozen while the fault current iq_mod > 0); "q" mode
 *    Q_ref; Q_lim = the order clipped to [qmin, qmax] and to the
 *    voltage-dependent diagram (u_qmax, u_qmin); t_q x_q' = Q_lim /
 *    clip(U_m, 0.1, 2) − x_q; iq_ref = clip(x_q + iq_mod, ±iq_max),
 *    iq_mod = in k_iqmod (clip(U_m, u_low, u_high) − U_m);
 *  - active channel, P end (RTE `ActivePowerControl`): P_ord =
 *    clip(rate-limited P_ref, pmin, pmax) + frequency droop + POD +
 *    DeltaP; id_ref = PI(P_ord − P_m) with back-calculation anti-windup
 *    on ±ip_max; DeltaP = PI on Udc − clip(Udc, udc_min, udc_max);
 *  - active channel, the other end (RTE `DcVoltageControl`): id_ref =
 *    −PI(U_dc,ref − U_dc) on ±ip_max, with the reference lowered by the
 *    line drop r_comp·idc (clipped to [−comp_max, 0]);
 *  - current limits: "d" priority iq_max = √(in² − id²); "q" priority
 *    ip_max = √(in² − iq²); "rte": d priority, and q priority on both
 *    ends while either end injects fault current (Dynawo
 *    `LimitsCalculation`);
 *  - DC circuit: c_k U_dc,k' = ±i_l − P_k/U_dc,k (clipped to
 *    ±dc_imbalance_max), l_dc i_l' = U_dc,a − U_dc,b − r_dc i_l (i_l
 *    algebraic with l_dc = 0).
 *
 * Every limiter is a mode switched at a zero crossing; the equations are
 * written once (templated on the scalar) and differentiated exactly by
 * forward-mode dual numbers, so residual and Jacobian never diverge.
 *
 * Sources: RTE / Dynawo `Dynawo.Electrical.HVDC.HvdcVsc` (MPL-2.0, the
 * generic VSC model RTE validates against Eurostag), CIGRE TB 604 (2014)
 * "Guide for the development of models for HVDC converters in a HVDC
 * grid", WECC "Generic VSC-HVDC model" white paper; docs/hvdc.md.
 */

#pragma once

#include <array>
#include <complex>
#include <expected>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include <gtopt_stability/dynamic.hpp>
#include <gtopt_stability/models/bus_frequency_dae.hpp>
#include <gtopt_stability/models/context.hpp>

namespace gtopt::stab
{

/// What the events see of an HVDC link (VSC or LCC): pole / bipole
/// blocking.
class HvdcLink : public DaeDevice
{
public:
  /// 1: the bipole blocked, 0.5: one pole out, 0: in service.
  virtual void set_blocked_fraction(double f) noexcept = 0;
  [[nodiscard]] virtual double blocked_fraction() const noexcept = 0;
  /// The load-flow injections of the two terminals [p.u. system], in the
  /// order of the record (a, b / rectifier, inverter); `initialize` then
  /// starts from them.
  virtual void set_terminal_powers(Complex first, Complex second) = 0;
  /// The link has a steady state at zero power (false: a line-commutated
  /// one is switched out there).
  [[nodiscard]] virtual bool runs_at_zero_power() const noexcept = 0;
};

class VscHvdcDae final : public HvdcLink
{
public:
  /// Most local unknowns + external columns a link reads.
  static constexpr int k_max_cols = 64;

  /// Where the link sits: buses, load-flow injections, meters.
  struct Terminals
  {
    int bus_a {0};
    int bus_b {0};
    Complex s0_a {};  ///< injected P + jQ at end a [p.u. system]
    Complex s0_b {};
    double s_base {100.0};  ///< system base [MVA]
    /// bus-frequency meters of the ends (frequency support / POD)
    const BusFrequencyDae* meter_a {nullptr};
    const BusFrequencyDae* meter_b {nullptr};
  };

  /// Resolved parameters (defaults applied, see `VscHvdc`).
  struct Params
  {
    std::string name {};
    int p_end {0};  ///< 0 = a, 1 = b
    double sn {100.0};
    std::optional<double> r_dc {};
    double l_dc {0.0}, c_dc_a {0.0}, c_dc_b {0.0};
    double dc_imax {0.0};  ///< 0: none
    double vdc_ref {1.0};
    double in {1.0}, ipmax {1.0};
    int priority {0};  ///< 0 d, 1 q, 2 rte
    double t_id {0.0}, t_iq {0.0};
    double kp_pll {0.0}, ki_pll {0.0};
    double kp_p {0.0}, ki_p {0.0}, t_mp {0.0};
    double dpref_max {0.0}, t_slew {1e-3};  ///< dpref_max 0: none
    double pmax {1.0}, pmin {-1.0};
    double kp_dc {0.0}, ki_dc {0.0};
    double r_comp {0.0}, comp_max {0.15};
    double vdcref_max {1e3}, vdcref_min {-1e3};
    double kp_dp {0.0}, ki_dp {0.0}, udc_max {1.05}, udc_min {0.95};
    double ip_deadband {0.01};
    std::array<bool, 2> mode_v {false, false};
    double kp_ac {0.0}, ki_ac {0.0}, lambda {0.0};
    double t_mu {0.0}, t_mq {0.0}, t_q {0.0};
    double duref_max {0.0}, dqref_max {0.0};  ///< 0: none
    double qmax {1.0}, qmin {-1.0};
    std::optional<double> u_qmax {}, u_qmin {};
    double du_q {1e-3};
    double k_iqmod {0.0}, u_iqmod_low {0.8}, u_iqmod_high {1.2};
    double k_f {0.0}, f_db {0.0};
    double k_pod {0.0}, tw_pod {5.0}, t1_pod {0.0}, t2_pod {0.0};
    double pod_max {0.1};
  };

  /// Defaults applied to a record (`sn_default`: the system base).
  [[nodiscard]] static std::expected<Params, std::string> resolve(
      const VscHvdc& r, double sn_default);

  VscHvdcDae(const DaeContext& ctx, Params p, Terminals t);

  [[nodiscard]] std::string_view model() const noexcept override
  {
    return "vsc_hvdc";
  }
  [[nodiscard]] const std::string& name() const noexcept override
  {
    return m_p_.name;
  }
  void declare(DaeProblem& pb) override;
  void residual(double t,
                std::span<const double> z,
                std::span<double> phi) const override;
  void jacobian(double t,
                std::span<const double> z,
                JacobianSink& jac) const override;
  [[nodiscard]] std::expected<void, std::string> initialize(
      std::span<double> z) override;
  [[nodiscard]] int num_roots() const noexcept override { return 2 * k_sites; }
  void roots(double t,
             std::span<const double> z,
             std::span<double> g) const override;
  bool on_root(int k, double t, std::span<double> z) override;
  bool update_modes(double t, std::span<const double> z) override;
  /// A site's roots on the side of its mode (`DaeDevice::root_hold_sign`).
  [[nodiscard]] int root_hold_sign(int k) const override;
  [[nodiscard]] RootPolicy root_policy(int k) const override;

  [[nodiscard]] std::optional<double> reference(
      std::string_view ref) const override;
  [[nodiscard]] std::expected<void, std::string> set_reference(
      std::string_view ref, double value) override;

  /// Block a share of the link (1 = both converters blocked: no current
  /// on either side, controllers frozen; 0 < f < 1 = loss of a pole:
  /// current ratings scaled by 1 − f; 0 = deblocked).
  void set_blocked_fraction(double f) noexcept override { m_block_ = f; }
  void set_terminal_powers(Complex a, Complex b) override
  {
    m_t_.s0_a = a;
    m_t_.s0_b = b;
  }
  [[nodiscard]] bool runs_at_zero_power() const noexcept override
  {
    return true;
  }
  [[nodiscard]] double blocked_fraction() const noexcept override
  {
    return m_block_;
  }

  // ---- read-outs (tests, reports) -----------------------------------
  /// Unknown "<name>.<end>.<what>" of end 0 (a) / 1 (b): "p", "q", "id",
  /// "iq", "udc"; invalid when the link has none.
  [[nodiscard]] MaybeVar var(int end, std::string_view what) const;
  /// Mode of a limiter site (tests): see `Site`.
  [[nodiscard]] int site_mode(int site) const
  {
    return m_mode_[static_cast<std::size_t>(site)];
  }
  [[nodiscard]] double r_dc() const noexcept { return m_r_; }
  [[nodiscard]] int p_end() const noexcept { return m_p_.p_end; }

  /// Limiter sites: every clip(u, lo, hi) of the model (two roots each).
  enum Site : int
  {
    // per end: base 0 (a) / k_end_sites (b)
    s_id = 0,  ///< id_ref clip ±ip_max
    s_iq,  ///< iq_ref clip ±iq_max
    s_iqmax,  ///< in² − id² floor (iq_max = √)
    s_ipmax,  ///< in² − iq² floor (ip_max = √)
    s_ipmin,  ///< "q": ip_max = min(ipmax0, √)
    s_iqmod,  ///< fault current deadband on U_m
    s_udiv,  ///< clip(U_m, 0.1, 2)
    s_qop,  ///< Q order clip [qmin, qmax]
    s_qumax,  ///< voltage diagram ramp (upper)
    s_qumin,  ///< voltage diagram ramp (lower)
    s_qlim,  ///< Q order clip to the diagram
    s_uslew,  ///< U_ref rate limiter
    s_qslew,  ///< Q_ref rate limiter
    s_iqsq,  ///< "rte" P end: max(iq_a², iq_b²)
    k_end_sites,
    // global, after the two ends
    s_pslew = 2 * k_end_sites,  ///< P_ref rate limiter
    s_pord,  ///< P order clip [pmin, pmax]
    s_dpband,  ///< DeltaP input: U_dc − clip(U_dc, udc_min, udc_max)
    s_dppi,  ///< DeltaP PI output ±ip_max
    s_dpact,  ///< "rte" DeltaP activation threshold
    s_fdb,  ///< frequency deadband
    s_pod,  ///< POD output clip
    s_comp,  ///< line-drop compensation clip [−comp_max, 0]
    s_vref,  ///< DC voltage reference clip
    s_dca,  ///< capacitor current limit, end a
    s_dcb,  ///< capacitor current limit, end b
    k_sites,
  };

private:
  template<typename S>
  struct Out;
  /// The model at z with the current modes: phi rows of the own unknowns
  /// and the two injected currents (system base).  `sites` (optional):
  /// the (u − lo, hi − u) pair of every site.
  template<typename S>
  void eval(std::span<const double> z,
            Out<S>& out,
            std::vector<std::array<double, 2>>* sites) const;
  [[nodiscard]] int vend() const noexcept { return 1 - m_p_.p_end; }
  /// Recompute every mode from the site values (fixed point).
  bool settle_modes(std::span<const double> z);
  [[nodiscard]] int mode_at(int site) const
  {
    return m_mode_[static_cast<std::size_t>(site)];
  }

  const DaeContext& m_ctx_;
  Params m_p_;
  Terminals m_t_;
  double m_r_ {0.0};  ///< DC series resistance in use
  double m_block_ {0.0};
  bool m_pll_ {false};

  // references (set by initialize / events)
  double m_pref_ {0.0};
  double m_vdcref_ {1.0};
  std::array<double, 2> m_uref_ {};
  std::array<double, 2> m_qref_ {};

  // own unknowns (MaybeVar: absent with the feature off)
  struct EndVars
  {
    MaybeVar theta {}, xi {};  ///< PLL
    VarIdx id {}, iq {}, p {}, q {}, um {}, qm {};
    MaybeVar us {}, qs {};  ///< reference rate limiters
    VarIdx xu {}, xq {};  ///< AC PI integrator, Q order lag
    VarIdx udc {};
  };
  std::array<EndVars, 2> m_v_ {};
  VarIdx m_pm_ {}, m_xp_ {}, m_xv_ {};
  MaybeVar m_xdp_ {}, m_ps_ {}, m_il_ {}, m_wpod_ {}, m_lpod_ {};
  VarIdx m_first_ {};
  int m_nown_ {0};
  /// local column -> unknown (own first, then buses, then meters)
  std::vector<VarIdx> m_cols_ {};
  std::array<int, k_sites> m_mode_ {};
};

}  // namespace gtopt::stab
