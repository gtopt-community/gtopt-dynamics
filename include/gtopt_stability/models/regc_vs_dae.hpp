// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      regc_vs_dae.hpp
 * @brief     WECC second-generation converters REGC_B and REGC_C: a
 *            voltage source behind the VSC filter impedance
 * @date      2026-12-09
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * EPRI 3002027129, "Model User Guide for Generic Renewable Energy System
 * Models" (2023), §4.1, Figures 4-2 (REGC_B) and 4-3 (REGC_C), Table
 * 4-2.  In the frame of angle θ (REGC_B: the terminal voltage, or a PLL
 * with `frame` = "pll"; REGC_C: the PLL), Vt·e^{−jθ} = Vtd + j·Vtq and
 * the converter current in generator convention is Ip − j·Iq (Iq > 0
 * injects reactive power; the figures' iq = −Iq):
 *
 *   Te Ed' = Vtd + Ip·re + Iq·xe − Ed      Te Eq' = Vtq − Iq·re + Ip·xe − Eq
 *   E = (Ed + j·Eq)·e^{jθ},   I = (E − Vt)/(re + j·xe)
 *
 * so at rest I is exactly the commanded Ip − j·Iq.  REGC_B: Ip, Iq are
 * the Tg lags of the commands (Ip through Ipcmd·Vf / max(Vf, 0.01) when
 * rateflg = 1, upward rate rrpwr; Iq rate limits Iqrmax when Qgen0 > 0,
 * Iqrmin when Qgen0 < 0).  REGC_C: the commands, rate limited, drive PI
 * loops (kip, kii) on the error to the measured current It·e^{−jθ}.
 * Both limit Ip, Iq to the rating imax with Q (dqflag 0) or P (1)
 * priority.  PLL: Vq → PI (kppll, kipll; output in [wmin, wmax] rad/s)
 * → θ' (rad/s), frozen (θ and the integral held) while Vf < vdip.
 *
 * The REEC_D current block (`converter.block` > 0.5) zeroes I at once
 * and lets E follow Vt, so the current restarts from 0 with Te.
 *
 * As a SignalSource (scope "converter") it offers the REGC_A signals
 * (vf, ip, iq, ip_out, iq_out, pe, qe) plus it_re / it_im (terminal
 * current, network frame, p.u. mbase) and the sinks ipcmd, iqcmd and
 * block.
 */

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <optional>
#include <span>
#include <string>
#include <string_view>

#include <gtopt_stability/dynamic.hpp>
#include <gtopt_stability/models/ad_device.hpp>
#include <gtopt_stability/models/signal_source.hpp>

namespace gtopt::stab
{

/// The parameters of REGC_B and REGC_C in one shape.
struct RegcVsParams
{
  bool inner_loops {false};  ///< REGC_C
  bool pll {false};
  double rrpwr {10.0};
  double tg {0.02};  ///< REGC_B lag; REGC_C: the rate-limiter tracking
  double tfltr {0.02};
  double iqrmax {999.0};
  double iqrmin {-999.0};
  double xe {0.15};
  double re {0.0};
  double te {0.0083};
  bool rateflg {true};
  bool p_priority {false};
  double imax {1.2};
  double kip {3.0};
  double kii {20.0};
  double kppll {20.0};
  double kipll {200.0};
  double wmax {31.4159};
  double wmin {-31.4159};
  double vdip {0.1};
};

[[nodiscard]] RegcVsParams regc_vs_params(const Regcb& p);
[[nodiscard]] RegcVsParams regc_vs_params(const Regcc& p);
/// "terminal" (default) | "pll"; error text otherwise.
[[nodiscard]] std::expected<bool, std::string> parse_regc_frame(
    const OptName& v);

class RegcVsDae final
    : public AdDevice<RegcVsDae, 24>
    , public SignalSource
{
public:
  RegcVsDae(const DaeContext& ctx,
            std::string_view model,
            RegcVsParams p,
            std::string name,
            int bus,
            double mbase,
            Complex s0);

  [[nodiscard]] std::string_view model() const noexcept override
  {
    return m_model_;
  }
  [[nodiscard]] const std::string& name() const noexcept override
  {
    return m_name_;
  }
  void declare(DaeProblem& problem) override;
  [[nodiscard]] std::expected<void, std::string> initialize(
      std::span<double> z) override;
  template<class T>
  void eval(double t, std::span<const T> u, Modes<T>& m, AdOut<T>& out) const;
  [[nodiscard]] bool accepts_operating_power(Complex /*s0*/) const override
  {
    return true;
  }
  void set_operating_power(Complex s0) override { m_s0_ = s0; }
  [[nodiscard]] const RegcVsParams& params() const noexcept { return m_p_; }
  [[nodiscard]] double mbase() const noexcept { return m_mbase_; }

  enum Var : std::uint8_t
  {
    k_vf,  ///< filtered |Vt|
    k_xp,  ///< Ip channel state (Ipcmd·Vf^rateflg, lagged / rate limited)
    k_xq,  ///< Iq channel state (lagged / rate limited)
    k_ed,  ///< Ed (source voltage, d axis of the frame)
    k_eq,  ///< Eq
    k_xpll,  ///< PLL integral [rad/s]
    k_th,  ///< PLL angle [rad]
    k_xip,  ///< REGC_C current PI integrals
    k_xiq,
    k_ip,  ///< Ip, Iq after the limits (algebraic) [p.u. mbase]
    k_iq,
    k_pe,  ///< injected P, Q [p.u. mbase]
    k_qe,
    k_ir,  ///< terminal current, network frame [p.u. mbase]
    k_ii,
    k_num_vars,
  };
  [[nodiscard]] VarIdx var(Var k) const { return own()[k]; }

  // ---- SignalSource ----------------------------------------------------
  enum Sink : std::uint8_t
  {
    k_sink_ipcmd,
    k_sink_iqcmd,
    k_sink_block,
    k_num_sinks,
  };
  [[nodiscard]] std::string_view signal_scope() const noexcept override
  {
    return "converter";
  }
  [[nodiscard]] std::string_view signal_model() const noexcept override
  {
    return m_model_;
  }
  [[nodiscard]] std::string_view signal_name() const noexcept override
  {
    return m_name_;
  }
  [[nodiscard]] int signal_bus() const noexcept override { return bus(); }
  [[nodiscard]] double signal_mbase() const noexcept override
  {
    return m_mbase_;
  }
  [[nodiscard]] int find_signal(std::string_view sig) const noexcept override;
  [[nodiscard]] bool signal_is_unknown(int /*id*/) const noexcept override
  {
    return true;
  }
  [[nodiscard]] MaybeVar signal_var(int id) const noexcept override;
  [[nodiscard]] std::optional<SignalValue> signal_value(
      int id, std::span<const double> z, bool initializing) const override;
  [[nodiscard]] int find_sink(std::string_view sig) const noexcept override;
  [[nodiscard]] bool connect_sink(int id, VarIdx var) override;
  [[nodiscard]] double sink_initial(int id) const override;

private:
  std::string m_model_;
  RegcVsParams m_p_;
  std::string m_name_;
  int m_bus_index_ {0};
  double m_mbase_ {100.0};
  Complex m_s0_ {};  ///< load-flow injection [p.u. system]
  double m_tt_ {1e-4};  ///< non-windup tracking [s]
  /// local input index of each connected sink (npos: constant)
  std::array<std::size_t, k_num_sinks> m_port_ {
      k_npos,
      k_npos,
      k_npos,
  };
  std::array<double, k_num_sinks> m_port0_ {};
  /// initialize(): read the sinks at their initial values m_port0_ (the
  /// controller that drives them initialises after the converter, from
  /// sink_initial, so its output unknowns are not yet set in z)
  bool m_ports_at_init_ {false};
  static constexpr std::size_t k_npos = static_cast<std::size_t>(-1);
};

}  // namespace gtopt::stab
