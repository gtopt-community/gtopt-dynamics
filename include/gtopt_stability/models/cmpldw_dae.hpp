// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      cmpldw_dae.hpp
 * @brief     WECC composite load model CMPLDW (one device per demand)
 * @date      2026-12-08
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * The whole CMPLDW is one `AdDevice` at the demand's (system) bus: the
 * low-side and far-end buses are its own algebraic unknowns (vr, vi,
 * with their current balances as rows), so the power flow is untouched
 * and the device injects the transformer's high-side current.
 *
 *   system bus ─ a:1, j·Xt ─ low side (j·Bss, j·fb·Bf) ─ Rf + j·Xf ─
 *   far end (j·(1 − fb)·Bf) ─ motors A, B, C, D, electronic, static
 *
 * Three-phase motors (spec Figure 2, the CIM5 equations; motor
 * convention, I consumed, p.u. of the motor base P/LFm):
 *   V = E2 + (Rs + j·Lpp)·I
 *   E1' = −j·ωb·s·E1 − (E1 − j·(Ls − Lp)·I)/Tpo
 *   E2' = −j·ωb·s·E2 − (E1 − j·(Ls − Lp)·I)/Tpo + (E1 − E2 + j·(Lp −
 *         Lpp)·I)/Tppo                 (single cage, Lpp = Lp or Tppo = 0:
 *                                      E2 = E1)
 *   2H·s' = Tm − Te,  Te = Re(E2·conj I),  Tm = Tm0·ω^Etrq,  ω = 1 − s
 * (the rotor locks at s = 1), two cumulative undervoltage trip stages
 * (|Vfar| < Vtr for Ttr: Ftr of the motor out).
 *
 * Motor D, the single-phase A/C performance model (spec pp. 12-16):
 * run I (V > 0.86), run II (V'stall < V < 0.86), the stall curve G·V²,
 * −B·V² below V'stall or once stalled (Vm < Vstall for Tstall: both
 * parts), part B (Frst) restarts after Trst above Vrst; the UV relay
 * trips Fuvr (Vm < Vtr1 for Ttr1 or Vm < Vtr2 for Ttr2); contactor
 * fcn = max(f_off(min Vm), f_on(Vm)) (f_off linear from Vc1off down to
 * Vc2off, f_on from Vc2on up to Vc1on); thermal relay per part,
 * T_th·θ' = |I|²·Rstall − θ, fth = 1 − clip((max θ − Th1t)/(Th2t −
 * Th1t), 0, 1) (never reconnects).  Vm: |Vfar| lagged by Tv.
 *
 * Electronic load: the spec's pseudocode with Vmin tracking the lowest
 * |Vfar| (not below Vd2).  Static load: the two-exponent law (terms
 * below 0.5 p.u. as constant impedance, like PSS/E PQBRAK).  Frequency
 * terms read the system bus's measured frequency.
 *
 * Minimum tracking (Vmin, max θ) is x' = min(0, (u − x)/tt) with tt =
 * `t_track`.  Timers run at 1 s/s while their condition holds and decay
 * with 1 ms otherwise; their crossings trip the latches (`on_root`).
 * Load shedding (`set_scale`): every component and the extra vars Bf
 * scale with it, the feeder impedance grows as 1/scale (the spec's "Load
 * Shedding").  The extra vars trip in proportion to the MW of each
 * component tripped (spec p. 19).
 */

#pragma once

#include <array>
#include <cstdint>
#include <expected>
#include <span>
#include <string>
#include <string_view>

#include <gtopt_stability/dynamic.hpp>
#include <gtopt_stability/models/ad_device.hpp>
#include <gtopt_stability/models/control_dae.hpp>

namespace gtopt::stab
{

class BusFrequencyDae;

class CmpldwDae final : public AdDevice<CmpldwDae, 48, LoadDevice>
{
public:
  /// `s0`: the demand's P + jQ [p.u. system]; `meter`: the system bus's
  /// frequency (nullptr: no frequency dependence).
  CmpldwDae(const DaeContext& ctx,
            Cmpldw p,
            std::string name,
            int bus,
            Complex s0,
            const BusFrequencyDae* meter);
  [[nodiscard]] std::string_view model() const noexcept override
  {
    return "cmpldw";
  }
  [[nodiscard]] const std::string& name() const noexcept override
  {
    return m_name_;
  }
  void declare(DaeProblem& problem) override;
  [[nodiscard]] std::expected<void, std::string> initialize(
      std::span<double> z) override;
  bool on_root(int k, double t, std::span<double> z) override;
  [[nodiscard]] bool settled() const override;

  [[nodiscard]] Complex current(std::span<const double> z) const override;
  [[nodiscard]] Complex s0() const noexcept override { return m_s0_; }
  /// The composition is of a demand that consumes P > 0.
  [[nodiscard]] bool accepts_operating_power(Complex s0) const override
  {
    return s0.real() > 0.0;
  }
  void set_operating_power(Complex s0) override { m_s0_ = s0; }

  template<class T>
  void eval(double t, std::span<const T> u, Modes<T>& m, AdOut<T>& out) const;

  /// Own unknowns.  Motor j (A, B, C): k_m0 + 5·j + {e1r, e1i, e2r, e2i,
  /// s}; its UV timers k_uv0 + 2·j + {0, 1}.
  enum Var : std::uint8_t
  {
    k_vlr,
    k_vli,
    k_vfr,
    k_vfi,
    k_m0,
    k_uv0 = k_m0 + 15,
    k_vmin_el = k_uv0 + 6,
    k_vm,
    k_tuv1,
    k_tuv2,
    k_tstall,
    k_trst,
    k_vmin_c,
    k_tha,
    k_thb,
    k_thmax_a,
    k_thmax_b,
    k_p,
    k_q,
    k_vls,
    k_vld,
    k_pd,
    k_qd,
    k_num_vars,
  };
  /// Event switches, first in every evaluation: motor j's two UV
  /// conditions and two timers at 4·j + {0..3}, then motor D's.
  enum Switch : std::uint8_t
  {
    k_sw_d_uv1 = 12,
    k_sw_d_uv2,
    k_sw_d_tuv1,
    k_sw_d_tuv2,
    k_sw_stall,
    k_sw_tstall,
    k_sw_rst,
    k_sw_trst,
    k_num_event_sw,
  };

  // ---- initialisation results (tests, reports) ----------------------
  /// Far-end P [p.u. system] (power flow P minus the losses).
  [[nodiscard]] double pload() const noexcept { return m_pload_; }
  /// Feeder compensation Bf [p.u. system] (capacitive > 0).
  [[nodiscard]] double bfdr() const noexcept { return m_bf_; }
  /// Transformer ratio a (high side) after the LTC initialisation.
  [[nodiscard]] double tap() const noexcept { return m_a_; }
  /// V'stall of motor D (Vstallbrk) [p.u.].
  [[nodiscard]] double vstallbrk() const noexcept { return m_vbrk_; }
  /// Motor j's initial slip.
  [[nodiscard]] double slip0(std::size_t j) const { return m_mot_[j].s0; }
  /// Latches.
  [[nodiscard]] bool stalled_a() const noexcept { return m_stall_a_; }
  [[nodiscard]] bool stalled_b() const noexcept { return m_stall_b_; }
  [[nodiscard]] bool uv_tripped_d() const noexcept { return m_uvd_; }
  [[nodiscard]] bool uv_tripped(std::size_t j, std::size_t stage) const
  {
    return m_mot_[j].trip[stage];
  }
  [[nodiscard]] const Cmpldw& params() const noexcept { return m_p_; }
  /// Motor D's run / stall law per unit of its base: (P, Q) at |V| for
  /// a running (stalled = false) or stalled part, Δf = 0.
  [[nodiscard]] std::pair<double, double> motor_d_law(double v,
                                                      bool stalled) const;

private:
  struct Motor
  {
    bool on {false};
    bool single {false};
    double share {0.0};  ///< share of Pload
    double mb {0.0};  ///< base [p.u. system] = share·Pload/LFm
    double ra {0.0}, x0 {0.0}, xp {0.0}, xpp {0.0}, tp {1.0}, tpp {0.0};
    double h {1.0}, etrq {0.0};
    double tm0 {0.0};
    double s0 {0.0};
    std::array<double, 2> vtr {}, ttr {}, ftr {};
    std::array<bool, 2> trip {};
  };
  /// Steady-state impedance of motor j at slip s (motor base).
  [[nodiscard]] Complex motor_z(const Motor& mo, double s) const;
  /// Components at the far end, |V| = vf: consumed S [p.u. system] for
  /// a far-end P `pload` (and fills the per-component constants).
  [[nodiscard]] std::expected<Complex, std::string> compose(double vf,
                                                            double pload);
  /// Network from the far end back to the system bus: (Vs, S consumed).
  [[nodiscard]] std::pair<Complex, Complex> backward(Complex vf,
                                                     Complex scomp,
                                                     double bf) const;
  [[nodiscard]] std::expected<void, std::string> solve_init(Complex vs);

  Cmpldw m_p_;
  std::string m_name_;
  int m_bus_index_ {0};
  Complex m_s0_ {};
  const BusFrequencyDae* m_meter_ {nullptr};
  double m_tt_ {1e-4};
  double m_treset_ {1e-3};
  // network (system base)
  double m_mva_ {1.0};  ///< transformer / feeder base [p.u. system]
  double m_a_ {1.0};
  double m_xt_ {1e-4};
  double m_bss_ {0.0};
  Complex m_zf_ {0.0, 1e-4};
  double m_fb_ {0.0};
  double m_bf_ {0.0};
  // components
  double m_pload_ {0.0};
  std::array<Motor, 3> m_mot_ {};
  double m_fs_ {0.0}, m_fd_ {0.0}, m_fel_ {0.0};
  double m_pso_ {0.0}, m_qso_ {0.0};  ///< static Po, Qo [p.u. system]
  double m_pe10_ {0.0}, m_qe10_ {0.0};  ///< electronic [p.u. system]
  double m_mbd_ {0.0};  ///< motor D base [p.u. system]
  double m_pod_ {0.0}, m_qpod_ {0.0};  ///< Po, Q'o [p.u. motor D]
  double m_gst_ {0.0}, m_bst_ {0.0};  ///< stall G, B [p.u. motor D]
  double m_vbrk_ {0.0};
  double m_heat0_ {0.0};
  // latches
  bool m_uvd_ {false};
  bool m_stall_a_ {false};
  bool m_stall_b_ {false};
  // initial point
  Complex m_vl0_ {}, m_vf0_ {};
};

/// Whether the demand composition of a CMPLDW record is complete
/// (shares, motor types, base): an error text otherwise.
[[nodiscard]] std::expected<void, std::string> check_cmpldw(const Cmpldw& p);

}  // namespace gtopt::stab
