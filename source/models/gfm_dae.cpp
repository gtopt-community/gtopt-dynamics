// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      gfm_dae.cpp
 * @brief     Grid-forming inverters: REGFM_A1, REGFM_B1, dVOC
 * @date      2026-12-08
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 */

#include <algorithm>
#include <array>
#include <cmath>
#include <format>
#include <initializer_list>
#include <numbers>
#include <string_view>
#include <utility>

#include <gtopt_stability/models/gfm_dae.hpp>

namespace gtopt::stab
{

std::expected<GfmLimiter, std::string> parse_gfm_limiter(const OptName& v)
{
  const auto s = v.value_or("clamp");
  if (s == "clamp") {
    return GfmLimiter::clamp;
  }
  if (s == "virtual_resistor") {
    return GfmLimiter::virtual_resistor;
  }
  if (s == "none") {
    return GfmLimiter::none;
  }
  return std::unexpected(std::format(
      "current_limiter '{}' is not clamp | virtual_resistor | none", s));
}

// ---- shared ---------------------------------------------------------------

template<class Derived, std::size_t N>
std::optional<double> GfmBase<Derived, N>::reference(std::string_view ref) const
{
  const auto names = ref_names();
  for (std::size_t k = 0; k < names.size(); ++k) {
    if (names[k] == ref) {
      return m_refs_[k].v1;
    }
  }
  return std::nullopt;
}

template<class Derived, std::size_t N>
std::expected<void, std::string> GfmBase<Derived, N>::set_reference(
    std::string_view ref, double value)
{
  const auto names = ref_names();
  for (std::size_t k = 0; k < names.size(); ++k) {
    if (names[k] == ref) {
      set_ref_value(k, value);
      this->set_mode(k, /*on=*/true);
      return {};
    }
  }
  return std::unexpected(std::format(
      "{} '{}' has no reference '{}'", this->model(), m_name_, ref));
}

template<class Derived, std::size_t N>
std::expected<void, std::string> GfmBase<Derived, N>::set_reference_ramp(
    std::string_view ref, double value, double t, double duration)
{
  if (!(duration > 0.0)) {
    return set_reference(ref, value);
  }
  const auto names = ref_names();
  for (std::size_t k = 0; k < names.size(); ++k) {
    if (names[k] == ref) {
      auto& r = m_refs_[k];
      // the value now (a ramp may still be running)
      double now = r.v1;
      if (t < r.t1) {
        now = r.v0 + ((r.v1 - r.v0) * (t - r.t0) / (r.t1 - r.t0));
      }
      r = GfmReference {.v0 = now, .v1 = value, .t0 = t, .t1 = t + duration};
      this->set_mode(k, /*on=*/false);
      return {};
    }
  }
  return std::unexpected(std::format(
      "{} '{}' has no reference '{}'", this->model(), m_name_, ref));
}

template<class Derived, std::size_t N>
template<class T>
Cx<T> GfmBase<Derived, N>::limited_current(Modes<T>& m,
                                           const Cx<T>& e,
                                           const Cx<T>& v,
                                           double re,
                                           double xl,
                                           double imax,
                                           GfmLimiter lim) const
{
  using std::sqrt;
  const Cx<T> z {T {re}, T {xl}};
  const Cx<T> de = e - v;
  const Cx<T> iu = de / z;
  if (lim == GfmLimiter::none) {
    return iu;
  }
  const double za2 = (re * re) + (xl * xl);
  // limited while |E − V|² > (Imax·|Z|)²
  const bool limited = m.sw(abs2(de) - T {imax * imax * za2});
  if (!limited) {
    return iu;
  }
  if (lim == GfmLimiter::clamp) {
    return iu * (T {imax} / sqrt(abs2(iu)));
  }
  // virtual resistor: |re + R_e + j·xl| = |E − V| / Imax, R_e >= 0 (a
  // Newton iterate inside the limited mode but below the threshold reads
  // R_e = 0, the unlimited current: continuous, never the root of a
  // negative number)
  const T r2 = (abs2(de) / T {imax * imax}) - T {xl * xl};
  const T rtot = value_of(r2) > re * re ? sqrt(r2) : T {re};
  return de / Cx<T> {rtot, T {xl}};
}

template<class Derived, std::size_t N>
GfmBase<Derived, N>::Initial GfmBase<Derived, N>::initial_point(
    std::span<const double> z, double re, double xl) const
{
  Initial r;
  const auto& bv = this->m_ctx_.bus_vars(m_bus_index_);
  r.v = DaeContext::voltage(z, bv);
  r.s = m_s0_ * (this->m_ctx_.s_base / m_mbase_);
  r.i = std::conj(r.s / r.v);
  r.e = r.v + Complex {re, xl} * r.i;
  return r;
}

namespace
{

/// The frequency unknowns of the grid-forming models (all deviations
/// Δω [p.u.]: the output "w", REGFM_B1's "dwm"): scale 1e-2 p.u.
bool gfm_frequency_unknown(std::string_view n) noexcept
{
  return n == "w" || n == "dwm";
}

/// sqrt(x) for x >= 0 whose derivative stays finite at x -> 0 (a mode
/// switching at x = 0 is evaluated on both sides by Newton iterates):
/// below 1e-8 the root of 1e-8 with the slope there.
template<class T>
T safe_sqrt(const T& x)
{
  using std::sqrt;
  constexpr double k_floor = 1e-8;
  if (value_of(x) > k_floor) {
    return sqrt(x);
  }
  const double r0 = std::sqrt(k_floor);
  return T {r0} + ((x - T {k_floor}) * (0.5 / r0));
}

/// Write the output rows: out = value.
template<class T>
void gfm_outputs(std::span<const T> u,
                 AdOut<T>& out,
                 std::size_t first,
                 std::initializer_list<T> values)
{
  std::size_t k = first;
  for (const auto& v : values) {
    out.f[k] = u[k] - v;
    ++k;
  }
}

constexpr std::array<std::string_view, 2> k_a1_refs {"pref", "vref"};
constexpr std::array<std::string_view, 3> k_b1_refs {"pref", "vref", "qref"};
constexpr std::array<std::string_view, 3> k_dvoc_refs {"pref", "qref", "vref"};

}  // namespace

// ---- REGFM_A1 -------------------------------------------------------------

RegfmA1Dae::RegfmA1Dae(const DaeContext& ctx,
                       Regfma1 p,
                       std::string name,
                       int bus,
                       double mbase,
                       Complex s0)
    : GfmBase(ctx, std::move(name), bus, mbase, s0)
    , m_p_(std::move(p))
{
  if (auto l = parse_gfm_limiter(m_p_.current_limiter)) {
    m_lim_ = *l;
  }  // the validator rejects a bad name
  m_tt_ = m_p_.t_track.value_or(1e-5);
}

std::span<const std::string_view> RegfmA1Dae::ref_names_impl()
{
  return k_a1_refs;
}

void RegfmA1Dae::declare(DaeProblem& problem)
{
  static constexpr std::array<std::pair<std::string_view, bool>, k_num_vars>
      k_vars {{
          {"pf", true},
          {"delta", true},
          {"xpmax", true},
          {"xpmin", true},
          {"qf", true},
          {"vf", true},
          {"xqmax", true},
          {"xqmin", true},
          {"xv", true},
          {"p", false},
          {"q", false},
          {"i", false},
          {"w", false},
          {"e", false},
      }};
  for (const auto& [n, diff] : k_vars) {
    const auto v = own_var(problem,
                           std::format("{}.{}", m_name_, n),
                           diff ? VarKind::differential : VarKind::algebraic);
    if (gfm_frequency_unknown(n)) {
      problem.set_var_scale(v, k_scale_deviation_pu);
    }
  }
  finish_inputs(m_bus_index_);
}

template<class T>
void RegfmA1Dae::eval(double t,
                      std::span<const T> u,
                      Modes<T>& m,
                      AdOut<T>& out) const
{
  using std::sqrt;
  const auto& p = m_p_;
  const T pref = ref_at(m, 0, t);
  const T vref = ref_at(m, 1, t);
  const auto vb = bus_input();
  const Cx<T> v {u[vb], u[vb + 1]};
  const T vm = sqrt(abs2(v));
  const T& pf = u[k_pf];
  const T& qf = u[k_qf];
  const T& vf = u[k_vf];
  const double w0 = m_ctx_.omega_b();

  // P overload limiter: PI on Pmax − Pf (≤ 0) and on Pmin − Pf (≥ 0)
  const T emx = T {p.pmax} - pf;
  const T emn = T {p.pmin} - pf;
  const T dxpmax = m.nw_rate_hi(p.kipmax * emx, u[k_xpmax], T {0.0}, m_tt_);
  const T dxpmin = m.nw_rate_lo(p.kipmax * emn, u[k_xpmin], T {0.0}, m_tt_);
  const T ymax = m.min_hi((p.kppmax * emx) + u[k_xpmax], T {0.0});
  const T ymin = m.max_lo((p.kppmax * emn) + u[k_xpmin], T {0.0});
  const T wdev = (p.mp * (pref - pf)) + ymax + ymin;

  // Q overload limiter
  const T eqx = T {p.qmax} - qf;
  const T eqn = T {p.qmin} - qf;
  const T dxqmax = m.nw_rate_hi(p.kiqmax * eqx, u[k_xqmax], T {0.0}, m_tt_);
  const T dxqmin = m.nw_rate_lo(p.kiqmax * eqn, u[k_xqmin], T {0.0}, m_tt_);
  const T qmx = m.min_hi((p.kpqmax * eqx) + u[k_xqmax], T {0.0});
  const T qmn = m.max_lo((p.kpqmax * eqn) + u[k_xqmin], T {0.0});

  // Q-V droop and voltage control
  const double qref = p.qvflag.value_or(1) != 0 ? 0.0 : m_q0_;
  const T vcmd = vref + (p.mq * (T {qref} - qf)) + qmx + qmn;
  T dxv {0.0};
  T edroop {0.0};
  if (p.vflag.value_or(1) != 0) {
    const T ev = vcmd - vf;
    dxv = m.nw_rate(p.kiv * ev, u[k_xv], T {p.emin}, T {p.emax}, m_tt_);
    edroop = m.clip((p.kpv * ev) + u[k_xv], T {p.emin}, T {p.emax});
  } else {
    edroop = m.clip(vcmd, T {p.emin}, T {p.emax});
  }

  // source and current limiter
  const Cx<T> e = polar_cx(edroop, u[k_delta]);
  const Cx<T> i = limited_current(m, e, v, p.re, p.xl, p.imax, m_lim_);
  const Cx<T> s = v * conj(i);

  out.f[k_pf] = (pf - s.re) / p.tpf;
  out.f[k_delta] = T {0.0} - (w0 * wdev);
  out.f[k_xpmax] = T {0.0} - dxpmax;
  out.f[k_xpmin] = T {0.0} - dxpmin;
  out.f[k_qf] = (qf - s.im) / p.tqf;
  out.f[k_vf] = (vf - vm) / p.tvf;
  out.f[k_xqmax] = T {0.0} - dxqmax;
  out.f[k_xqmin] = T {0.0} - dxqmin;
  out.f[k_xv] = T {0.0} - dxv;
  gfm_outputs(u, out, k_p, {s.re, s.im, sqrt(abs2(i)), wdev, edroop});
  out.i = i * T {m_mbase_ / m_ctx_.s_base};
}

std::expected<void, std::string> RegfmA1Dae::initialize(std::span<double> z)
{
  const auto& p = m_p_;
  const auto ip = initial_point(z, p.re, p.xl);
  const double vm = std::abs(ip.v);
  const double em = std::abs(ip.e);
  if (std::abs(ip.i) > p.imax) {
    return std::unexpected(
        std::format("regfma1 '{}': initial current {:.4f} p.u. above imax "
                    "{:.4f}",
                    m_name_,
                    std::abs(ip.i),
                    p.imax));
  }
  if (em > p.emax || em < p.emin) {
    return std::unexpected(std::format(
        "regfma1 '{}': initial |E| = {:.4f} p.u. outside [emin, emax] = "
        "[{}, {}]",
        m_name_,
        em,
        p.emin,
        p.emax));
  }
  if (ip.s.real() > p.pmax || ip.s.real() < p.pmin || ip.s.imag() > p.qmax
      || ip.s.imag() < p.qmin)
  {
    return std::unexpected(std::format(
        "regfma1 '{}': initial P, Q = {:.4f}, {:.4f} p.u. outside the "
        "limiter ranges [pmin, pmax] x [qmin, qmax]",
        m_name_,
        ip.s.real(),
        ip.s.imag()));
  }
  m_q0_ = ip.s.imag();
  const bool vflag = p.vflag.value_or(1) != 0;
  const double qref = p.qvflag.value_or(1) != 0 ? 0.0 : m_q0_;
  set_ref_value(0, ip.s.real());
  set_ref_value(1, (vflag ? vm : em) - (p.mq * (qref - m_q0_)));
  const auto own_vars = own();
  const auto set = [&](std::size_t k, double v) { at(z, own_vars[k]) = v; };
  set(k_pf, ip.s.real());
  set(k_delta, std::arg(ip.e));
  set(k_xpmax, 0.0);
  set(k_xpmin, 0.0);
  set(k_qf, ip.s.imag());
  set(k_vf, vm);
  set(k_xqmax, 0.0);
  set(k_xqmin, 0.0);
  set(k_xv, vflag ? em : 0.0);
  set(k_p, ip.s.real());
  set(k_q, ip.s.imag());
  set(k_i, std::abs(ip.i));
  set(k_w, 0.0);
  set(k_e, em);
  // nested switches (a limit that depends on another mode): repeat
  // until the modes agree with the point
  for (int r = 0; r < 8 && update_modes(0.0, z); ++r) {}
  const auto f = own_residual(0.0, z);
  for (std::size_t k = 0; k < f.size(); ++k) {
    if (std::abs(f[k]) > 1e-9) {
      return std::unexpected(
          std::format("regfma1 '{}': not in steady state at t = 0 (row {} "
                      "residual {:.3e})",
                      m_name_,
                      k,
                      f[k]));
    }
  }
  return {};
}

// ---- REGFM_B1 -------------------------------------------------------------

RegfmB1Dae::RegfmB1Dae(const DaeContext& ctx,
                       Regfmb1 p,
                       std::string name,
                       int bus,
                       double mbase,
                       Complex s0)
    : GfmBase(ctx, std::move(name), bus, mbase, s0)
    , m_p_(std::move(p))
    , m_tt_(m_p_.t_track.value_or(1e-5))
    , m_imaxss_(m_p_.imaxss > 0.0 ? m_p_.imaxss : 1.0 / m_p_.xl)
    , m_kf_(m_p_.kf != 0.0 ? m_p_.kf : 1.0)
    , m_dmax_(std::asin(std::min(1.0, m_p_.xl * m_imaxss_)))
{
}

std::span<const std::string_view> RegfmB1Dae::ref_names_impl()
{
  return k_b1_refs;
}

void RegfmB1Dae::declare(DaeProblem& problem)
{
  static constexpr std::array<std::pair<std::string_view, bool>, k_num_vars>
      k_vars {{
          {"pinv", true},  {"qinv", true}, {"vinv", true}, {"idinv", true},
          {"iqinv", true}, {"xpll", true}, {"dpll", true}, {"xtp", true},
          {"dwm", true},   {"xw", true},   {"dit", true},  {"xhi", true},
          {"xlo", true},   {"xv", true},   {"p", false},   {"q", false},
          {"i", false},    {"w", false},   {"e", false},
      }};
  for (const auto& [n, diff] : k_vars) {
    const auto v = own_var(problem,
                           std::format("{}.{}", m_name_, n),
                           diff ? VarKind::differential : VarKind::algebraic);
    if (gfm_frequency_unknown(n)) {
      problem.set_var_scale(v, k_scale_deviation_pu);
    }
  }
  finish_inputs(m_bus_index_);
}

template<class T>
void RegfmB1Dae::eval(double t,
                      std::span<const T> u,
                      Modes<T>& m,
                      AdOut<T>& out) const
{
  using std::cos;
  using std::sin;
  using std::sqrt;
  const auto& p = m_p_;
  const T pref = ref_at(m, 0, t);
  const T vref = ref_at(m, 1, t);
  const T qref = ref_at(m, 2, t);
  const auto vb = bus_input();
  const Cx<T> v {u[vb], u[vb + 1]};
  const T vm = sqrt(abs2(v));
  const double w0 = m_ctx_.omega_b();

  // PLL (Figure 4): Vq in the PLL frame, PI with limited output; frozen
  // (PI input 0, δPLL held) while |V| < VPLLfrz
  const T& dpll = u[k_dpll];
  const T vq = (T {0.0} - (v.re * sin(dpll))) + (v.im * cos(dpll));
  bool frz = false;
  if (p.vpllfrz > 0.0) {
    frz = m.sw(T {p.vpllfrz} - vm);
  }
  const T vq_in = frz ? T {0.0} : vq;
  const T dxpll = m.nw_rate(
      p.kipll * vq_in, u[k_xpll], T {p.dwpllmin}, T {p.dwpllmax}, m_tt_);
  const T dwpll =
      m.clip((p.kppll * vq_in) + u[k_xpll], T {p.dwpllmin}, T {p.dwpllmax});
  const T ddpll = frz ? T {0.0} : w0 * dwpll;

  // VSM (Figure 2)
  const T& dwm = u[k_dwm];
  const T wdev = p.omegaflag.value_or(0) != 0 ? dwpll : dwm;
  T dxtp {0.0};
  T dwf = T {0.0} - wdev;  // ωref − ω, ωref = 1
  if (p.tp > 0.0) {
    dxtp = (dwf - u[k_xtp]) / p.tp;
    dwf = u[k_xtp];
  }
  const T dpdroop = p.fflag.value_or(1) != 0 ? dwf / p.mp : T {0.0};
  const T pcmd = pref + dpdroop;
  const T rel = dwm - dwpll;
  const T dxw = p.wd * (rel - u[k_xw]);
  const T pdamp = (p.d1 * rel) + (p.d2 * (rel - u[k_xw]));
  const T ddwm = m.nw_rate((pcmd - u[k_pinv] - pdamp) / (2.0 * p.h),
                           dwm,
                           T {p.dwmin},
                           T {p.dwmax},
                           m_tt_);

  // steady-state current limits (Figure 5) and the active current
  // limiting loop (Figure 6)
  const T& idinv = u[k_idinv];
  const T& iqinv = u[k_iqinv];
  const double imss2 = m_imaxss_ * m_imaxss_;
  T idmax {0.0};
  T iqmax {0.0};
  if (p.pqflag.value_or(1) != 0) {
    idmax = T {m_kf_ * m_imaxss_};
    const T r = T {imss2} - (idinv * idinv);
    iqmax = m.sw(r) ? safe_sqrt(r) : T {0.0};
  } else {
    iqmax = T {m_kf_ * m_imaxss_};
    const T r = T {imss2} - (iqinv * iqinv);
    idmax = m.sw(r) ? safe_sqrt(r) : T {0.0};
  }
  const T dxhi =
      m.nw_rate(p.ki * (idmax - idinv), u[k_xhi], T {0.0}, T {m_dmax_}, m_tt_);
  const T dxlo = m.nw_rate(p.ki * ((T {0.0} - (p.ke * idmax)) - idinv),
                           u[k_xlo],
                           T {-m_dmax_},
                           T {0.0},
                           m_tt_);
  const T ditmax = u[k_xhi];
  const T ditmin = p.esflag.value_or(1) != 0 ? u[k_xlo] : T {0.0};
  const T ddit = m.nw_rate(w0 * rel, u[k_dit], ditmin, ditmax, m_tt_);

  // voltage control (Figure 3) inside Emin / Emax (eqs. 10, 11)
  const T& vinv = u[k_vinv];
  const T drop =
      p.vdrpflag.value_or(0) != 0 ? T {0.0} - iqinv : qref - u[k_qinv];
  const T vcmd = vref + (p.mq * drop);
  const T a = idinv * p.xl;
  const T emin =
      sqrt(((vinv - (iqmax * p.xl)) * (vinv - (iqmax * p.xl))) + (a * a));
  const T emax =
      sqrt(((vinv + (iqmax * p.xl)) * (vinv + (iqmax * p.xl))) + (a * a));
  const T ev = vcmd - vinv;
  const T dxv = m.nw_rate(p.kiv * ev, u[k_xv], emin, emax, m_tt_);
  const T evsm = m.clip((p.kpv * ev) + u[k_xv], emin, emax);

  // source, transient current limit (eq. 13), measurements
  const Cx<T> e = polar_cx(evsm, u[k_dit] + dpll);
  const Cx<T> i =
      limited_current(m, e, v, p.re, p.xl, p.imaxf, GfmLimiter::clamp);
  const Cx<T> s = v * conj(i);
  const Cx<T> rot {cos(dpll), T {0.0} - sin(dpll)};
  const Cx<T> idq = i * rot;  // Id + j·Im, Iq (generator) = −Im

  out.f[k_pinv] = (u[k_pinv] - s.re) / p.tpf;
  out.f[k_qinv] = (u[k_qinv] - s.im) / p.tqf;
  out.f[k_vinv] = (vinv - vm) / p.tvf;
  out.f[k_idinv] = (idinv - idq.re) / p.tif;
  out.f[k_iqinv] = (iqinv + idq.im) / p.tif;
  out.f[k_xpll] = T {0.0} - dxpll;
  out.f[k_dpll] = T {0.0} - ddpll;
  out.f[k_xtp] = T {0.0} - dxtp;
  out.f[k_dwm] = T {0.0} - ddwm;
  out.f[k_xw] = T {0.0} - dxw;
  out.f[k_dit] = T {0.0} - ddit;
  out.f[k_xhi] = T {0.0} - dxhi;
  out.f[k_xlo] = T {0.0} - dxlo;
  out.f[k_xv] = T {0.0} - dxv;
  gfm_outputs(u, out, k_p, {s.re, s.im, sqrt(abs2(i)), dwm, evsm});
  out.i = i * T {m_mbase_ / m_ctx_.s_base};
}

std::expected<void, std::string> RegfmB1Dae::initialize(std::span<double> z)
{
  const auto& p = m_p_;
  const auto ip = initial_point(z, p.re, p.xl);
  const double vm = std::abs(ip.v);
  const double em = std::abs(ip.e);
  if (std::abs(ip.i) > p.imaxf) {
    return std::unexpected(std::format(
        "regfmb1 '{}': initial current {:.4f} p.u. above imaxf {:.4f}",
        m_name_,
        std::abs(ip.i),
        p.imaxf));
  }
  const double dpll = std::arg(ip.v);
  const Complex idq = ip.i * std::polar(1.0, -dpll);
  const double id0 = idq.real();
  const double iq0 = -idq.imag();
  const double dit =
      std::remainder(std::arg(ip.e) - dpll, 2.0 * std::numbers::pi);
  if (dit > m_dmax_ || (p.esflag.value_or(1) == 0 && dit < 0.0)
      || dit < -m_dmax_)
  {
    return std::unexpected(std::format(
        "regfmb1 '{}': initial angle across xl {:.4f} rad outside the "
        "active-current limits (δmax = {:.4f} rad)",
        m_name_,
        dit,
        m_dmax_));
  }
  const bool qv = p.qvflag.value_or(1) != 0;
  const bool vdrp = p.vdrpflag.value_or(0) != 0;
  const double qref = (!vdrp && !qv) ? ip.s.imag() : 0.0;
  const double drop = vdrp ? -iq0 : qref - ip.s.imag();
  set_ref_value(0, ip.s.real());
  set_ref_value(1, vm - (p.mq * drop));
  set_ref_value(2, qref);
  const auto own_vars = own();
  const auto set = [&](std::size_t k, double v) { at(z, own_vars[k]) = v; };
  set(k_pinv, ip.s.real());
  set(k_qinv, ip.s.imag());
  set(k_vinv, vm);
  set(k_idinv, id0);
  set(k_iqinv, iq0);
  set(k_xpll, 0.0);
  set(k_dpll, dpll);
  set(k_xtp, 0.0);
  set(k_dwm, 0.0);
  set(k_xw, 0.0);
  set(k_dit, dit);
  set(k_xhi, m_dmax_);
  set(k_xlo, -m_dmax_);
  set(k_xv, em);
  set(k_p, ip.s.real());
  set(k_q, ip.s.imag());
  set(k_i, std::abs(ip.i));
  set(k_w, 0.0);
  set(k_e, em);
  // nested switches (a limit that depends on another mode): repeat
  // until the modes agree with the point
  for (int r = 0; r < 8 && update_modes(0.0, z); ++r) {}
  const auto f = own_residual(0.0, z);
  std::string bad;
  for (std::size_t k = 0; k < f.size(); ++k) {
    if (std::abs(f[k]) > 1e-9) {
      bad += std::format(" {}: {:.3e}", k, f[k]);
    }
  }
  if (!bad.empty()) {
    return std::unexpected(std::format(
        "regfmb1 '{}': not in steady state at t = 0 (row residuals{}; "
        "is |E| = {:.4f} inside Emin/Emax, P inside the current limits?)",
        m_name_,
        bad,
        em));
  }
  return {};
}

// ---- dVOC -----------------------------------------------------------------

DvocDae::DvocDae(const DaeContext& ctx,
                 Dvoc p,
                 std::string name,
                 int bus,
                 double mbase,
                 Complex s0)
    : GfmBase(ctx, std::move(name), bus, mbase, s0)
    , m_p_(std::move(p))
{
  if (auto l = parse_gfm_limiter(m_p_.current_limiter)) {
    m_lim_ = *l;
  }
  m_kappa_ = m_p_.kappa.value_or(std::numbers::pi / 2.0);
}

std::span<const std::string_view> DvocDae::ref_names_impl()
{
  return k_dvoc_refs;
}

void DvocDae::declare(DaeProblem& problem)
{
  static constexpr std::array<std::pair<std::string_view, bool>, k_num_vars>
      k_vars {{
          {"emag", true},
          {"theta", true},
          {"p", false},
          {"q", false},
          {"i", false},
          {"w", false},
      }};
  for (const auto& [n, diff] : k_vars) {
    const auto v = own_var(problem,
                           std::format("{}.{}", m_name_, n),
                           diff ? VarKind::differential : VarKind::algebraic);
    if (gfm_frequency_unknown(n)) {
      problem.set_var_scale(v, k_scale_deviation_pu);
    }
  }
  finish_inputs(m_bus_index_);
}

template<class T>
void DvocDae::eval(double t,
                   std::span<const T> u,
                   Modes<T>& m,
                   AdOut<T>& out) const
{
  using std::sqrt;
  const auto& p = m_p_;
  const T pref = ref_at(m, 0, t);
  const T qref = ref_at(m, 1, t);
  const T vref = ref_at(m, 2, t);
  const auto vb = bus_input();
  const Cx<T> v {u[vb], u[vb + 1]};
  const T& em = u[k_emag];
  const Cx<T> e = polar_cx(em, u[k_theta]);
  const Cx<T> i = limited_current(m, e, v, p.re, p.xl, p.imax, m_lim_);
  const Cx<T> s = v * conj(i);
  const double c = std::cos(m_kappa_);
  const double sn = std::sin(m_kappa_);
  const T e2 = em * em;
  const T vs2 = vref * vref;
  const T dp = (pref / vs2) - (s.re / e2);
  const T dq = (s.im / e2) - (qref / vs2);
  const T demag = (p.eta * em * ((c * dp) - (sn * dq)))
      + (p.eta * p.alpha * (T {1.0} - (e2 / vs2)) * em);
  const T wb_dw = p.eta * ((c * dq) + (sn * dp));
  out.f[k_emag] = T {0.0} - demag;
  out.f[k_theta] = T {0.0} - wb_dw;
  gfm_outputs(
      u, out, k_p, {s.re, s.im, sqrt(abs2(i)), wb_dw / m_ctx_.omega_b()});
  out.i = i * T {m_mbase_ / m_ctx_.s_base};
}

std::expected<void, std::string> DvocDae::initialize(std::span<double> z)
{
  const auto& p = m_p_;
  const auto ip = initial_point(z, p.re, p.xl);
  if (m_lim_ != GfmLimiter::none && std::abs(ip.i) > p.imax) {
    return std::unexpected(
        std::format("dvoc '{}': initial current {:.4f} p.u. above imax {:.4f}",
                    m_name_,
                    std::abs(ip.i),
                    p.imax));
  }
  const double em = std::abs(ip.e);
  set_ref_value(0, ip.s.real());
  set_ref_value(1, ip.s.imag());
  set_ref_value(2, em);
  const auto own_vars = own();
  const auto set = [&](std::size_t k, double v) { at(z, own_vars[k]) = v; };
  set(k_emag, em);
  set(k_theta, std::arg(ip.e));
  set(k_p, ip.s.real());
  set(k_q, ip.s.imag());
  set(k_i, std::abs(ip.i));
  set(k_w, 0.0);
  // nested switches (a limit that depends on another mode): repeat
  // until the modes agree with the point
  for (int r = 0; r < 8 && update_modes(0.0, z); ++r) {}
  const auto f = own_residual(0.0, z);
  for (std::size_t k = 0; k < f.size(); ++k) {
    if (std::abs(f[k]) > 1e-9) {
      return std::unexpected(
          std::format("dvoc '{}': not in steady state at t = 0 (row {} "
                      "residual {:.3e})",
                      m_name_,
                      k,
                      f[k]));
    }
  }
  return {};
}

template class GfmBase<RegfmA1Dae, 24>;
template class GfmBase<RegfmB1Dae, 28>;
template class GfmBase<DvocDae, 12>;

// The control equations are member templates defined here: an optimised
// build inlines their implicit instantiations into this file's callers and
// emits no out-of-line copy, so the AdDevice members instantiated in other
// files (residual, jacobian, roots, update_modes) did not link
// (RelWithDebInfo).  Explicit instantiations for both scalar types.
template void RegfmA1Dae::eval<double>(double,
                                       std::span<const double>,
                                       Modes<double>&,
                                       AdOut<double>&) const;
template void RegfmA1Dae::eval<Dual<24>>(double,
                                         std::span<const Dual<24>>,
                                         Modes<Dual<24>>&,
                                         AdOut<Dual<24>>&) const;
template void RegfmB1Dae::eval<double>(double,
                                       std::span<const double>,
                                       Modes<double>&,
                                       AdOut<double>&) const;
template void RegfmB1Dae::eval<Dual<28>>(double,
                                         std::span<const Dual<28>>,
                                         Modes<Dual<28>>&,
                                         AdOut<Dual<28>>&) const;
template void DvocDae::eval<double>(double,
                                    std::span<const double>,
                                    Modes<double>&,
                                    AdOut<double>&) const;
template void DvocDae::eval<Dual<12>>(double,
                                      std::span<const Dual<12>>,
                                      Modes<Dual<12>>&,
                                      AdOut<Dual<12>>&) const;

}  // namespace gtopt::stab
