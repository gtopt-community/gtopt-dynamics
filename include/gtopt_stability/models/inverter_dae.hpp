// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      inverter_dae.hpp
 * @brief     Inverter-based resources: the WECC REGC_A network interface
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * REGC_A (PSS/E REGCA1) is a controlled current source.  With
 * m = |V|, u = V/m (no PLL: the phasor model aligns the current with
 * the terminal voltage, as the WECC model does):
 *
 *   Tg    Ip'  = min(Ipcmd − Ip, Tg·Rrpwr),  Ip <= LVPL(Vf) (non-windup)
 *   Tg    Iq'  = clip(Iqcmd − Iq, Tg·Iqrmin, Tg·Iqrmax)
 *   Tfltr Vf'  = m − Vf
 *   Ip_out = Ip · G(m)                            low-voltage active current
 *   Iq_out = max(Iq − Khv·max(m − Volim, 0), Iolim)   HV reactive current
 *   I_sys  = (mbase/S_base) · (Ip_out − j Iq_out) · u
 *
 * so S = |V|·(Ip_out + j Iq_out) on mbase (Iq > 0 injects reactive power).
 * LVPL(Vf): 0 below Zerox, linear to Lvpl1 at Brkpt, no limit above
 * (Lvplsw = 1; off: no limit).  As in PSS/E REGCA1 and ANDES, the LVPL
 * is a non-windup upper limit on the Ip lag state: at the limit Ip rides
 * it (Ip' = dLVPL/dt, a falling limit drags Ip down at once) and leaves
 * it when the free lag falls below it or the limit rises faster than
 * Rrpwr.  G(m): 0 below Lvpnt0, linear to 1 at
 * Lvpnt1.  Every corner is a mode switched at a zero crossing (10 roots,
 * no hysteresis: each mode is the sign of its root function), so the
 * residual is smooth between events and the Jacobian exact in each mode.
 *
 * Sources: WECC REMTF, "WECC Second Generation Wind Turbine Models"
 * (2014), REGC_A block diagram; EPRI 3002006525, "Model User Guide for
 * Generic Renewable Energy System Models" (2015), §2.
 *
 * Ports (the electrical controller REEC_A/B drives them):
 * `connect_ipcmd` / `connect_iqcmd` replace the constant initial
 * commands by unknowns; `var_ip` / `var_iq` / `var_vf` and
 * `terminal_voltage` / `pe` / `qe` are the measured signals.  The same
 * ports as a SignalSource (signal_source.hpp): block-graph controllers
 * with target "converter" read `converter.<sig>` and drive
 * `converter.ipcmd` / `converter.iqcmd`.
 */

#pragma once

#include <array>
#include <expected>
#include <span>
#include <string>
#include <string_view>

#include <gtopt_stability/dynamic.hpp>
#include <gtopt_stability/models/context.hpp>
#include <gtopt_stability/models/signal_source.hpp>

namespace gtopt::stab
{

class RegcaDae final
    : public DaeDevice
    , public SignalSource
{
public:
  /// Root functions (one mode each: active when the function is > 0).
  enum Root : std::uint8_t
  {
    k_vf_zerox,  ///< Vf − Zerox
    k_vf_brkpt,  ///< Vf − Brkpt
    /// Ip − LVPL(Vf) (free / rate); at the limit: dLVPL/dt − (Ipcmd −
    /// Ip)/Tg (leaves when the free lag falls below the limit)
    k_ip_lim,
    /// (Ipcmd − Ip)/Tg − Rrpwr (free / rate); at the limit:
    /// dLVPL/dt − Rrpwr (the limit outruns the rate limit)
    k_ip_rate,
    k_iq_rate_max,  ///< (Iqcmd − Iq)/Tg − Iqrmax
    k_iq_rate_min,  ///< Iqrmin − (Iqcmd − Iq)/Tg
    k_v_lvpnt0,  ///< m − Lvpnt0
    k_v_lvpnt1,  ///< m − Lvpnt1
    k_v_volim,  ///< m − Volim: HV reactive current management acts
    k_iolim,  ///< Iolim − (Iq − Iqhv): Iq output at its lower limit
    k_num_roots,
  };

  RegcaDae(const DaeContext& ctx,
           Regca p,
           std::string name,
           int bus,
           double mbase,
           Complex s0);

  [[nodiscard]] std::string_view model() const noexcept override
  {
    return "regca";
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
  [[nodiscard]] int num_roots() const noexcept override { return k_num_roots; }
  void roots(double t,
             std::span<const double> z,
             std::span<double> g) const override;
  bool on_root(int k, double t, std::span<double> z) override;
  bool update_modes(double t, std::span<const double> z) override;
  /// Held (`RootPolicy::held`): the threshold roots that are one
  /// function on both sides of their crossing, mode active while > 0
  /// (zerox, brkpt, the Iq rates, lvpnt0 / lvpnt1, volim, iolim); their
  /// hold sign is the mode's (+1 active, −1 not) and `update_modes` keeps
  /// a mode within `mode_hold_tol` of the surface.  Not held: ip_lim and
  /// ip_rate, redefined at each switch and re-settled from the state.
  [[nodiscard]] RootPolicy root_policy(int k) const override;
  [[nodiscard]] int root_hold_sign(int k) const override;

  // ---- ports ---------------------------------------------------------
  void connect_ipcmd(VarIdx var) noexcept { m_ipcmd_var_ = var; }
  void connect_iqcmd(VarIdx var) noexcept { m_iqcmd_var_ = var; }
  [[nodiscard]] VarIdx var_ip() const noexcept { return m_ip_; }
  [[nodiscard]] VarIdx var_iq() const noexcept { return m_iq_; }
  [[nodiscard]] VarIdx var_vf() const noexcept { return m_vf_; }
  [[nodiscard]] int bus() const noexcept { return m_bus_; }
  [[nodiscard]] double mbase() const noexcept { return m_mbase_; }
  /// Initial commands (the set-points of a controller) [p.u. mbase].
  [[nodiscard]] double ipcmd0() const noexcept { return m_ipcmd0_; }
  [[nodiscard]] double iqcmd0() const noexcept { return m_iqcmd0_; }
  [[nodiscard]] double ipcmd(std::span<const double> z) const;
  [[nodiscard]] double iqcmd(std::span<const double> z) const;
  [[nodiscard]] double terminal_voltage(std::span<const double> z) const;
  /// Output currents (after LVACM / HVRCM) [p.u. mbase].
  [[nodiscard]] double ip_out(std::span<const double> z) const;
  [[nodiscard]] double iq_out(std::span<const double> z) const;
  /// Injected P and Q [p.u. mbase].
  [[nodiscard]] double pe(std::span<const double> z) const;
  [[nodiscard]] double qe(std::span<const double> z) const;
  /// Mode k (tests, diagnostics).
  [[nodiscard]] bool mode(Root k) const noexcept
  {
    return m_mode_[static_cast<std::size_t>(k)];
  }
  /// LVPL(vf) with the current modes; +inf when it does not limit.
  [[nodiscard]] double lvpl(double vf) const noexcept;

  // ---- SignalSource: endpoints converter.<sig> (machine base) ----------
  enum ConverterSignal : std::uint8_t
  {
    k_sig_vf,  ///< filtered |V| (unknown)
    k_sig_ip,  ///< active current state (unknown)
    k_sig_iq,  ///< reactive current state (unknown)
    k_sig_ip_out,  ///< Ip·G(|V|) (LVACM)
    k_sig_iq_out,  ///< Iq − Iqhv, or Iolim (HVRCM)
    k_sig_pe,  ///< injected P = |V|·Ip_out
    k_sig_qe,  ///< injected Q = |V|·Iq_out
  };
  enum ConverterSink : std::uint8_t
  {
    k_sink_ipcmd,
    k_sink_iqcmd,
    /// the REEC_D current block: EPRI 3002027129 defines it for REGC_B /
    /// REGC_C only, so REGC_A accepts the link and ignores it (REEC_D
    /// also zeroes Ipcmd / Iqcmd itself)
    k_sink_block,
  };
  [[nodiscard]] std::string_view signal_scope() const noexcept override
  {
    return "converter";
  }
  [[nodiscard]] std::string_view signal_model() const noexcept override
  {
    return model();
  }
  [[nodiscard]] std::string_view signal_name() const noexcept override
  {
    return m_name_;
  }
  [[nodiscard]] int signal_bus() const noexcept override { return m_bus_; }
  [[nodiscard]] double signal_mbase() const noexcept override
  {
    return m_mbase_;
  }
  [[nodiscard]] int find_signal(std::string_view sig) const noexcept override;
  [[nodiscard]] bool signal_is_unknown(int id) const noexcept override
  {
    return id == k_sig_vf || id == k_sig_ip || id == k_sig_iq;
  }
  [[nodiscard]] MaybeVar signal_var(int id) const noexcept override;
  [[nodiscard]] std::optional<SignalValue> signal_value(
      int id, std::span<const double> z, bool initializing) const override;
  [[nodiscard]] int find_sink(std::string_view sig) const noexcept override;
  [[nodiscard]] bool connect_sink(int id, VarIdx var) override;
  [[nodiscard]] double sink_initial(int id) const override;

private:
  struct Eval;
  [[nodiscard]] Eval eval(std::span<const double> z) const;
  void root_values(const Eval& e, std::span<double> g) const;
  /// Ip channel mode (free / rate / at the LVPL limit) after a change of
  /// the LVPL region; resets Ip onto a limit that stepped below it.
  void settle_ip(std::span<double> z);
  /// The same mode from the state alone (`e`: the evaluation at it, which
  /// does not depend on this mode); reads only, never resets Ip.
  void settle_ip_mode(const Eval& e);
  /// The rate mode after the limit mode: a limit that outruns Rrpwr hands
  /// over to the rate limit.
  void settle_ip_rate(const Eval& e);

public:
  [[nodiscard]] bool accepts_operating_power(Complex /*s0*/) const override
  {
    return true;
  }
  void set_operating_power(Complex s0) override { m_s0_ = s0; }

private:
  [[nodiscard]] bool lvpl_on() const noexcept;

  const DaeContext& m_ctx_;
  Regca m_p_;
  std::string m_name_;
  int m_bus_ {0};
  double m_mbase_ {100.0};
  Complex m_s0_ {};  ///< load-flow injection, system base
  VarIdx m_ip_ {}, m_iq_ {}, m_vf_ {};
  MaybeVar m_ipcmd_var_ {}, m_iqcmd_var_ {};
  double m_ipcmd0_ {0.0}, m_iqcmd0_ {0.0};
  std::array<bool, k_num_roots> m_mode_ {};
  double m_rate_scale_ {1.0};  ///< 1 (WECC) or 1/Tg (ANDES convention)
  /// Rate limits in p.u./s on dI/dt (after `rate_convention`).
  [[nodiscard]] double rrpwr() const noexcept
  {
    return m_p_.rrpwr * m_rate_scale_;
  }
  /// The Iq rate limits act on the recovery of reactive power: the upward
  /// one for Qgen0 > 0, the downward one for Qgen0 < 0, none for Qgen0 = 0
  /// (REGC_A diagram of the WECC specification, SAND2013-8876 App. A).
  [[nodiscard]] bool iq_up_limited() const noexcept
  {
    return m_s0_.imag() > 0.0;
  }
  [[nodiscard]] bool iq_down_limited() const noexcept
  {
    return m_s0_.imag() < 0.0;
  }
  [[nodiscard]] double iqrmax() const noexcept
  {
    return m_p_.iqrmax * m_rate_scale_;
  }
  [[nodiscard]] double iqrmin() const noexcept
  {
    return m_p_.iqrmin * m_rate_scale_;
  }
};

}  // namespace gtopt::stab
