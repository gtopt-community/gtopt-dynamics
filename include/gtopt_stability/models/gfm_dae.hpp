// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      gfm_dae.hpp
 * @brief     Grid-forming inverters: WECC REGFM_A1 (droop), REGFM_B1
 *            (virtual synchronous machine) and dVOC
 * @date      2026-12-08
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * All three are a voltage source E∠δ behind the coupling impedance re +
 * j·xl (p.u. of `mbase`) at the generator's bus, in the synchronous frame
 * of the network (δ' = ω0·Δω, ω0 = 2π·f_base), with a fault current
 * limiter between the control's command and the source:
 *
 *  - clamp (PSS/E REGFMA1, REGFM_B1 eq. (13)): while the unlimited current
 *    Iu = (E − V)/(re + j·xl) exceeds Imax, I = Imax·Iu/|Iu| (the source
 *    voltage is V + (re + j·xl)·I);
 *  - virtual resistor (Du et al., IEEE TPWRD 39(3), 2024): while limited,
 *    a series R_e with |re + R_e + j·xl| = |E − V|/Imax, I = (E − V)/(re
 *    + R_e + j·xl) — a virtual impedance that keeps the angle of the
 *    droop control;
 *  - none.
 *
 * The control equations are in `gfm_dae.cpp` (one template per model,
 * `AdDevice`: the Jacobian is exact by dual numbers).  Every non-windup
 * integrator is x' = clip(k·u, (lo − x)/tt, (hi − x)/tt) with tt =
 * `t_track` (default 1e-5 s): free inside its limits, settled exactly
 * on a limit at rest, dragged by a limit that moves (REGFM_B1's Emin /
 * Emax and δIT limits are signals).  Outputs (algebraic unknowns, in the
 * trajectory): `<gen>.p`, `.q` (injected, p.u. mbase), `.i` (|I|), `.w`
 * (the speed deviation: the droop's ω_dev of REGFM_A1, Δωm of REGFM_B1,
 * Δω of dVOC) and `.e` (|E| commanded).
 *
 * References (event `reference_change`, steps or ramps with `duration`):
 * "pref", "vref" (all three), "qref" (REGFM_B1 / dVOC).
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
#include <utility>

#include <gtopt_stability/dynamic.hpp>
#include <gtopt_stability/models/ad_device.hpp>

namespace gtopt::stab
{

enum class GfmLimiter : std::uint8_t
{
  none,
  clamp,
  virtual_resistor,
};

/// "clamp" (default), "virtual_resistor", "none"; error text otherwise.
[[nodiscard]] std::expected<GfmLimiter, std::string> parse_gfm_limiter(
    const OptName& v);

/// A scheduled reference: a value, or a ramp from v0 at t0 to v1 at t1.
struct GfmReference
{
  double v0 {0.0};
  double v1 {0.0};
  double t0 {0.0};
  double t1 {-1e9};  ///< ramp end (far past: no ramp)
};

/// Shared parts of the three models: the coupling, the limiter, the
/// references and the initial point.
template<class Derived, std::size_t N>
class GfmBase : public AdDevice<Derived, N>
{
public:
  GfmBase(const DaeContext& ctx,
          std::string name,
          int bus,
          double mbase,
          Complex s0)
      : AdDevice<Derived, N>(ctx)
      , m_name_(std::move(name))
      , m_bus_index_(bus)
      , m_mbase_(mbase)
      , m_s0_(s0)
  {
  }
  [[nodiscard]] const std::string& name() const noexcept override
  {
    return m_name_;
  }
  [[nodiscard]] bool accepts_operating_power(Complex /*s0*/) const override
  {
    return true;
  }
  void set_operating_power(Complex s0) override { m_s0_ = s0; }
  [[nodiscard]] double mbase() const noexcept { return m_mbase_; }

  [[nodiscard]] std::optional<double> reference(
      std::string_view ref) const override;
  [[nodiscard]] std::expected<void, std::string> set_reference(
      std::string_view ref, double value) override;
  /// Ramp reference `ref` from its value at `t` to `value` in `duration`.
  [[nodiscard]] std::expected<void, std::string> set_reference_ramp(
      std::string_view ref, double value, double t, double duration) override;

protected:
  /// The reference names of the model, in the order of `m_refs_`.
  [[nodiscard]] std::span<const std::string_view> ref_names() const
  {
    return static_cast<const Derived&>(*this).ref_names_impl();
  }
  /// Reference k at time t (records the ramp-end switch function).
  template<class T>
  T ref_at(Modes<T>& m, std::size_t k, double t) const
  {
    const auto& r = m_refs_[k];
    if (m.sw(T {t - r.t1})) {
      return T {r.v1};
    }
    return T {r.v0 + (r.v1 - r.v0) * (t - r.t0) / (r.t1 - r.t0)};
  }
  /// The limited current [p.u. mbase] of command e at terminal voltage v.
  template<class T>
  Cx<T> limited_current(Modes<T>& m,
                        const Cx<T>& e,
                        const Cx<T>& v,
                        double re,
                        double xl,
                        double imax,
                        GfmLimiter lim) const;
  /// Load-flow injection at the terminal [p.u. mbase] and the source
  /// voltage behind re + j·xl that carries it.
  struct Initial
  {
    Complex v {};
    Complex i {};
    Complex s {};
    Complex e {};
  };
  [[nodiscard]] Initial initial_point(std::span<const double> z,
                                      double re,
                                      double xl) const;
  /// m_refs_[k] := value (no ramp).
  void set_ref_value(std::size_t k, double value)
  {
    m_refs_[k] = GfmReference {.v0 = value, .v1 = value};
  }

  std::string m_name_;
  int m_bus_index_ {0};
  double m_mbase_ {100.0};
  Complex m_s0_ {};  ///< load-flow injection [p.u. system]
  std::array<GfmReference, 3> m_refs_ {};

public:
  /// The ramp ends are scheduled times (not held); the other switches
  /// are AdDevice's held switch functions.
  [[nodiscard]] RootPolicy ad_root_policy(int k) const
  {
    if (k >= 0 && static_cast<std::size_t>(k) < ref_names().size()) {
      return RootPolicy::not_held("scheduled: a reference ramp end (t - t1)");
    }
    return AdDevice<Derived, N>::ad_root_policy(k);
  }

protected:
  [[nodiscard]] bool root_continuous(int k) const override
  {
    // the ramp-end switches (t − t1, first in every eval) are continuous
    return k >= 0 && static_cast<std::size_t>(k) < ref_names().size();
  }
};

/// REGFM_A1 (droop).  States: pf, δ, the four P / Q limiter integrators,
/// qf, vf, the voltage PI integrator.
class RegfmA1Dae final : public GfmBase<RegfmA1Dae, 24>
{
public:
  RegfmA1Dae(const DaeContext& ctx,
             Regfma1 p,
             std::string name,
             int bus,
             double mbase,
             Complex s0);
  [[nodiscard]] std::string_view model() const noexcept override
  {
    return "regfma1";
  }
  void declare(DaeProblem& problem) override;
  [[nodiscard]] std::expected<void, std::string> initialize(
      std::span<double> z) override;
  template<class T>
  void eval(double t, std::span<const T> u, Modes<T>& m, AdOut<T>& out) const;
  [[nodiscard]] static std::span<const std::string_view> ref_names_impl();
  [[nodiscard]] const Regfma1& params() const noexcept { return m_p_; }

  enum Var : std::uint8_t
  {
    k_pf,
    k_delta,
    k_xpmax,
    k_xpmin,
    k_qf,
    k_vf,
    k_xqmax,
    k_xqmin,
    k_xv,
    k_p,
    k_q,
    k_i,
    k_w,
    k_e,
    k_num_vars,
  };

private:
  Regfma1 m_p_;
  GfmLimiter m_lim_ {GfmLimiter::clamp};
  double m_tt_ {1e-5};
  double m_q0_ {0.0};  ///< initial Q [p.u. mbase] (Qref with qvflag 0)
};

/// REGFM_B1 (virtual synchronous machine).
class RegfmB1Dae final : public GfmBase<RegfmB1Dae, 28>
{
public:
  RegfmB1Dae(const DaeContext& ctx,
             Regfmb1 p,
             std::string name,
             int bus,
             double mbase,
             Complex s0);
  [[nodiscard]] std::string_view model() const noexcept override
  {
    return "regfmb1";
  }
  void declare(DaeProblem& problem) override;
  [[nodiscard]] std::expected<void, std::string> initialize(
      std::span<double> z) override;
  template<class T>
  void eval(double t, std::span<const T> u, Modes<T>& m, AdOut<T>& out) const;
  [[nodiscard]] static std::span<const std::string_view> ref_names_impl();
  [[nodiscard]] const Regfmb1& params() const noexcept { return m_p_; }

  enum Var : std::uint8_t
  {
    k_pinv,
    k_qinv,
    k_vinv,
    k_idinv,
    k_iqinv,
    k_xpll,
    k_dpll,
    k_xtp,
    k_dwm,
    k_xw,
    k_dit,
    k_xhi,
    k_xlo,
    k_xv,
    k_p,
    k_q,
    k_i,
    k_w,
    k_e,
    k_num_vars,
  };
  /// δmax = asin(xl·ImaxSS) (eq. 12) [rad].
  [[nodiscard]] double delta_max() const noexcept { return m_dmax_; }
  [[nodiscard]] double imaxss() const noexcept { return m_imaxss_; }

private:
  Regfmb1 m_p_;
  double m_tt_ {1e-5};
  double m_imaxss_ {1.0};
  double m_kf_ {0.9};
  double m_dmax_ {0.0};
};

/// Dispatchable virtual oscillator control.
class DvocDae final : public GfmBase<DvocDae, 12>
{
public:
  DvocDae(const DaeContext& ctx,
          Dvoc p,
          std::string name,
          int bus,
          double mbase,
          Complex s0);
  [[nodiscard]] std::string_view model() const noexcept override
  {
    return "dvoc";
  }
  void declare(DaeProblem& problem) override;
  [[nodiscard]] std::expected<void, std::string> initialize(
      std::span<double> z) override;
  template<class T>
  void eval(double t, std::span<const T> u, Modes<T>& m, AdOut<T>& out) const;
  [[nodiscard]] static std::span<const std::string_view> ref_names_impl();

  enum Var : std::uint8_t
  {
    k_emag,
    k_theta,
    k_p,
    k_q,
    k_i,
    k_w,
    k_num_vars,
  };

private:
  Dvoc m_p_;
  GfmLimiter m_lim_ {GfmLimiter::clamp};
  double m_kappa_ {0.0};
};

}  // namespace gtopt::stab
