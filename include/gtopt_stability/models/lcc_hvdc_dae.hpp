// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      lcc_hvdc_dae.hpp
 * @brief     Two-terminal LCC-HVDC link: quasi-steady-state RMS model
 * @date      2026-12-08
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * One device for the link: rectifier r, inverter i, an RL DC line and the
 * classical controls (PSS/E CDC4T / CDC6T structure, Kundur ch. 10):
 *
 *  - converters (quasi-steady state, per unit of the DC ratings):
 *    V_dr = vd0_r U_r cos α − dx_r I_d,  V_di = vd0_i U_i cos γ − dx_i I_d
 *    (vd0: no-load DC voltage at 1 p.u. AC with the operating taps,
 *    dx = (3/π) X_c: the commutation drop);
 *  - DC line: l_dc I_d' = V_dr − V_di − r_dc I_d;
 *  - AC side: P = V_d I_d, |S| = vd0 U I_d (cos φ ≈ V_d / (vd0 U)), the
 *    converter absorbing Q = √(S² − P²), plus the filter bank b U²;
 *  - rectifier: current control, cos α = PI(I_o − I_dm) on [cos α_max,
 *    cos α_min];
 *  - inverter: extinction angle γ_min (cos γ = cos γ_min), taking over
 *    current control with the margin ΔI when the rectifier is at α_min:
 *    cos γ = cos γ_min − PI(I_o − ΔI − I_dm), the PI clipped to [0,
 *    cos γ_min − cos γ_max];
 *  - orders: I_o = min(P_ref / V_dm, VDCOL(V_dm)) in power mode (P_ref in
 *    current mode), VDCOL linear between (v_low, i_low) and (v_high,
 *    i_max);
 *  - commutation failure (simplified event, CDC6T-like): the inverter AC
 *    voltage below u_cf starts a failure of at least t_cf: V_di = 0 and
 *    the inverter takes P = 0 (all its current reactive) until U_i is
 *    back above u_cf.
 *
 * Same machinery as the VSC link (`hvdc_dae.hpp`): every limiter is a
 * mode switched at a zero crossing; one templated evaluation gives the
 * residual and, with dual numbers, the exact Jacobian.
 */

#pragma once

#include <array>
#include <expected>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include <gtopt_stability/dynamic.hpp>
#include <gtopt_stability/models/context.hpp>
#include <gtopt_stability/models/hvdc_dae.hpp>

namespace gtopt::stab
{

class LccHvdcDae final : public HvdcLink
{
public:
  static constexpr int k_max_cols = 32;

  struct Terminals
  {
    int bus_r {0};
    int bus_i {0};
    Complex s0_r {};  ///< injected P + jQ at the rectifier [p.u. system]
    Complex s0_i {};
    double s_base {100.0};
  };

  struct Params
  {
    std::string name {};
    double sn {100.0};  ///< DC power base [MW]
    std::optional<double> r_dc {};
    double l_dc {0.01};
    double vd0_r {1.35}, vd0_i {1.35};
    double dx_r {0.1}, dx_i {0.1};
    double ca_min {0.0}, ca_max {1.0};  ///< cos α_max, cos α_min
    double cg_min {1.0};  ///< cos γ_min
    double cg_span {0.5};  ///< cos γ_min − cos γ_max
    double kp_r {0.0}, ki_r {0.0}, kp_i {0.0}, ki_i {0.0};
    double margin {0.1};
    double t_idm {0.0}, t_vdm {0.0};
    bool power_mode {true};
    double v_low {0.4}, v_high {0.9}, i_low {0.3}, i_max {1.1};
    double u_cf {0.0}, t_cf {0.1};
    std::optional<double> b_r {}, b_i {};
  };

  [[nodiscard]] static std::expected<Params, std::string> resolve(
      const LccHvdc& r, double sn_default);

  LccHvdcDae(const DaeContext& ctx, Params p, Terminals t);

  [[nodiscard]] std::string_view model() const noexcept override
  {
    return "lcc_hvdc";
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
  [[nodiscard]] int num_roots() const noexcept override
  {
    return (2 * k_sites) + 3;
  }
  void roots(double t,
             std::span<const double> z,
             std::span<double> g) const override;
  bool on_root(int k, double t, std::span<double> z) override;
  bool update_modes(double t, std::span<const double> z) override;
  /// The limiter sites on the side of their mode; 0 for the commutation
  /// failure and the valves (not held).
  [[nodiscard]] int root_hold_sign(int k) const override;
  [[nodiscard]] RootPolicy root_policy(int k) const override;

  [[nodiscard]] std::optional<double> reference(
      std::string_view ref) const override;
  [[nodiscard]] std::expected<void, std::string> set_reference(
      std::string_view ref, double value) override;

  void set_blocked_fraction(double f) noexcept override { m_block_ = f; }
  void set_terminal_powers(Complex r, Complex i) override
  {
    m_t_.s0_r = r;
    m_t_.s0_i = i;
  }
  [[nodiscard]] bool runs_at_zero_power() const noexcept override
  {
    return false;
  }
  [[nodiscard]] double blocked_fraction() const noexcept override
  {
    return m_block_;
  }

  [[nodiscard]] double r_dc() const noexcept { return m_r_; }
  [[nodiscard]] bool commutation_failure() const noexcept { return m_cf_; }
  /// The valves stopped conducting: the DC current reached zero with
  /// the driving voltage V_dr − V_di negative (it cannot reverse).
  [[nodiscard]] bool extinguished() const noexcept { return m_ext_; }
  [[nodiscard]] int site_mode(int site) const
  {
    return m_mode_.at(static_cast<std::size_t>(site));
  }
  /// The filter banks in use [p.u. of sn at 1 p.u. AC].
  [[nodiscard]] std::array<double, 2> filters() const noexcept
  {
    return {m_b_[0], m_b_[1]};
  }

  enum Site : int
  {
    s_ca = 0,  ///< rectifier cos α clip
    s_cg,  ///< inverter current-control PI clip [0, span]
    s_vdcol,  ///< VDCOL ramp clip [i_low, i_max]
    s_iord,  ///< min(I_ord, I_vdcol)
    s_vdiv,  ///< clip(V_dm, 0.05, 2) under P_ref / V_dm
    s_ur,  ///< clip(U_r, 0.05, 2) under the injection
    s_ui,  ///< clip(U_i, 0.05, 2)
    k_sites,
  };

private:
  template<typename S>
  struct Out;
  template<typename S>
  void eval(std::span<const double> z,
            Out<S>& out,
            std::vector<std::array<double, 2>>* sites) const;
  bool settle_modes(std::span<const double> z);
  /// Start / end a commutation failure from U_i at t (true: changed).
  bool cf_update(double t, std::span<const double> z);
  /// Extinguish / re-ignite the valves from I_d and V_dr − V_di (true:
  /// changed).
  bool ext_update(std::span<const double> z);
  [[nodiscard]] double ui(std::span<const double> z) const;

  const DaeContext& m_ctx_;
  Params m_p_;
  Terminals m_t_;
  double m_r_ {0.0};
  std::array<double, 2> m_b_ {};
  double m_block_ {0.0};
  double m_pref_ {0.0};
  bool m_cf_ {false};
  double m_cf_end_ {-1e30};
  bool m_ext_ {false};

  VarIdx m_id_ {}, m_vdr_ {}, m_vdi_ {}, m_ca_ {}, m_xr_ {}, m_cg_ {}, m_xi_ {},
      m_idm_ {}, m_vdm_ {}, m_io_ {}, m_pr_ {}, m_qr_ {}, m_pi_ {}, m_qi_ {};
  VarIdx m_first_ {};
  int m_nown_ {0};
  std::vector<VarIdx> m_cols_ {};
  std::array<int, k_sites> m_mode_ {};
};

}  // namespace gtopt::stab
