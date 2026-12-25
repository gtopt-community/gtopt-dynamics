// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      lcc_hvdc_dae.cpp
 * @brief     Two-terminal LCC-HVDC link: quasi-steady-state RMS model
 * @date      2026-12-08
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 */

#include <algorithm>
#include <cmath>
#include <format>
#include <numbers>
#include <utility>

#include <gtopt_stability/models/lcc_hvdc_dae.hpp>

#include "hvdc_ad.hpp"

namespace gtopt::stab
{

namespace
{

using LccAd = hvdc_ad::Ad<LccHvdcDae::k_max_cols>;
constexpr double k_lcc_big = 1e30;
constexpr double k_lcc_mode_eps = 1e-10;
constexpr double k_lcc_root_hold = 1e-9;
/// Valve hysteresis: out at I_d < −k_lcc_ext_i, back in at V_dr − V_di >
/// k_lcc_ext_v [p.u.] (a grazing zero of both must not chatter).
constexpr double k_lcc_ext_i = 1e-6;
constexpr double k_lcc_ext_v = 1e-4;
/// time constant that drives the DC current to 0 in a block [s]
constexpr double k_lcc_t_block = 0.01;

double lcc_cos_deg(double deg)
{
  return std::cos(deg * std::numbers::pi / 180.0);
}

}  // namespace

template<typename S>
struct LccHvdcDae::Out
{
  std::vector<S> rows {};
  std::array<std::array<S, 2>, 2> inj {};
};

std::expected<LccHvdcDae::Params, std::string> LccHvdcDae::resolve(
    const LccHvdc& r, double sn_default)
{
  Params p;
  p.name = r.name;
  p.sn = r.sbase.value_or(sn_default);
  p.r_dc = r.r_dc;
  p.l_dc = r.l_dc;
  p.vd0_r = r.vd0_r.value_or(1.35);
  p.vd0_i = r.vd0_i.value_or(1.35);
  p.dx_r = r.dx_r.value_or(0.1);
  p.dx_i = r.dx_i.value_or(0.1);
  const double a_min = r.alpha_min.value_or(5.0);
  const double a_max = r.alpha_max.value_or(150.0);
  const double g_min = r.gamma_min.value_or(17.0);
  const double g_max = r.gamma_max.value_or(80.0);
  p.ca_max = lcc_cos_deg(a_min);
  p.ca_min = lcc_cos_deg(a_max);
  p.cg_min = lcc_cos_deg(g_min);
  p.cg_span = p.cg_min - lcc_cos_deg(g_max);
  p.kp_r = r.kp_r;
  p.ki_r = r.ki_r;
  p.kp_i = r.kp_i;
  p.ki_i = r.ki_i;
  p.margin = r.margin.value_or(0.1);
  p.t_idm = r.t_idm.value_or(0.0);
  p.t_vdm = r.t_vdm.value_or(0.0);
  const auto mode = r.mode.value_or("power");
  if (mode != "power" && mode != "current") {
    return std::unexpected(std::format(
        "lcc_hvdc '{}': mode '{}' is not power | current", r.name, mode));
  }
  p.power_mode = mode == "power";
  p.v_low = r.vdcol_v_low.value_or(0.4);
  p.v_high = r.vdcol_v_high.value_or(0.9);
  p.i_low = r.vdcol_i_low.value_or(0.3);
  p.i_max = r.i_max.value_or(1.1);
  p.u_cf = r.u_cf.value_or(0.0);
  p.t_cf = r.t_cf.value_or(0.1);
  p.b_r = r.b_filter_r;
  p.b_i = r.b_filter_i;
  const auto bad = [&](std::string_view what)
  { return std::unexpected(std::format("lcc_hvdc '{}': {}", r.name, what)); };
  if (!(p.sn > 0.0) || !(p.l_dc > 0.0)) {
    return bad("sbase and l_dc must be > 0");
  }
  if (!(p.vd0_r > 0.0) || !(p.vd0_i > 0.0) || p.dx_r < 0.0 || p.dx_i < 0.0) {
    return bad("vd0 > 0 and dx >= 0 at both converters");
  }
  if (!(a_min < a_max) || !(g_min < g_max) || a_min < 0.0 || g_min < 0.0
      || a_max > 180.0 || g_max > 90.0)
  {
    return bad(
        "0 <= alpha_min < alpha_max <= 180, 0 <= gamma_min < "
        "gamma_max <= 90 [deg]");
  }
  if ((p.kp_r == 0.0 && p.ki_r == 0.0) || (p.kp_i == 0.0 && p.ki_i == 0.0)) {
    return bad(
        "both current controllers need a gain (kp_r / ki_r, kp_i / "
        "ki_i)");
  }
  if (!(p.v_low < p.v_high) || !(p.i_low <= p.i_max) || !(p.i_low > 0.0)
      || !(p.margin > 0.0))
  {
    return bad("VDCOL needs v_low < v_high, 0 < i_low <= i_max; margin > 0");
  }
  if (p.l_dc < 0.0 || (p.r_dc && *p.r_dc < 0.0) || p.t_idm < 0.0
      || p.t_vdm < 0.0 || p.u_cf < 0.0 || !(p.t_cf > 0.0))
  {
    return bad("r_dc, t_idm, t_vdm, u_cf >= 0 and t_cf > 0");
  }
  return p;
}

LccHvdcDae::LccHvdcDae(const DaeContext& ctx, Params p, Terminals t)
    : m_ctx_(ctx)
    , m_p_(std::move(p))
    , m_t_(t)
{
  m_mode_.fill(0);
}

void LccHvdcDae::declare(DaeProblem& pb)
{
  const auto& p = m_p_;
  const auto add = [&](const std::string& n, double t)
  {
    const auto v =
        pb.add_var(p.name + "." + n,
                   t > 0.0 ? VarKind::differential : VarKind::algebraic,
                   t > 0.0 ? t : 0.0);
    if (m_nown_ == 0) {
      m_first_ = v;
    }
    ++m_nown_;
    return v;
  };
  m_id_ = add("id", p.l_dc);
  m_vdr_ = add("vdr", 0.0);
  m_vdi_ = add("vdi", 0.0);
  m_ca_ = add("cos_alpha", 0.0);
  m_xr_ = add("xr", 1.0);
  m_cg_ = add("cos_gamma", 0.0);
  m_xi_ = add("xi", 1.0);
  m_idm_ = add("idm", p.t_idm);
  m_vdm_ = add("vdm", p.t_vdm);
  m_io_ = add("io", 0.0);
  m_pr_ = add("r.p", 0.0);
  m_qr_ = add("r.q", 0.0);
  m_pi_ = add("i.p", 0.0);
  m_qi_ = add("i.q", 0.0);
  m_cols_.clear();
  for (int i = 0; i < m_nown_; ++i) {
    m_cols_.emplace_back(m_first_.value_of() + i);
  }
  for (const int b : {m_t_.bus_r, m_t_.bus_i}) {
    const auto& bv = m_ctx_.bus_vars(b);
    m_cols_.push_back(bv.vr);
    m_cols_.push_back(bv.vi);
  }
}

template<typename S>
void LccHvdcDae::eval(std::span<const double> z,
                      Out<S>& out,
                      std::vector<std::array<double, 2>>* sites) const
{
  const auto& p = m_p_;
  const int first = static_cast<int>(m_first_.value_of());
  const auto col_of = [&](VarIdx v) -> int
  {
    const int i = static_cast<int>(v.value_of()) - first;
    if (i >= 0 && i < m_nown_) {
      return i;
    }
    for (auto c = static_cast<std::size_t>(m_nown_); c < m_cols_.size(); ++c) {
      if (m_cols_[c] == v) {
        return static_cast<int>(c);
      }
    }
    return -1;
  };
  const auto in = [&](VarIdx v)
  { return hvdc_ad::seed<S>(at(z, v), col_of(v)); };
  out.rows.assign(static_cast<std::size_t>(m_nown_), S {0.0});
  const auto set = [&](VarIdx v, const S& r)
  { out.rows[static_cast<std::size_t>(v.value_of()) - first] = r; };
  const auto clip = [&](int s, const S& u, const S& lo, const S& hi) -> S
  {
    if (sites != nullptr) {
      (*sites)[static_cast<std::size_t>(s)] = {
          hvdc_ad::val(u) - hvdc_ad::val(lo),
          hvdc_ad::val(hi) - hvdc_ad::val(u)};
    }
    return hvdc_ad::by_mode(m_mode_[static_cast<std::size_t>(s)], u, lo, hi);
  };
  const bool blocked = m_block_ >= 1.0;
  const double keep = std::clamp(1.0 - m_block_, 0.0, 1.0);
  const double kr = p.sn / m_t_.s_base;

  // AC terminals
  std::array<S, 2> vr {};
  std::array<S, 2> vi {};
  std::array<S, 2> u {};
  for (int k = 0; k < 2; ++k) {
    const auto ku = static_cast<std::size_t>(k);
    const auto& bv = m_ctx_.bus_vars(k == 0 ? m_t_.bus_r : m_t_.bus_i);
    vr[ku] = in(bv.vr);
    vi[ku] = in(bv.vi);
    u[ku] = hvdc_ad::sqrt((vr[ku] * vr[ku]) + (vi[ku] * vi[ku]) + S {1e-12});
  }
  const S id = in(m_id_);
  const S idm = in(m_idm_);
  const S vdm = in(m_vdm_);

  // orders: power / current, VDCOL
  const S vdc_div = clip(s_vdiv, vdm, 0.05, 2.0);
  const S iord = p.power_mode ? S {m_pref_} / vdc_div : S {m_pref_};
  const S ivc = clip(s_vdcol,
                     S {p.i_low}
                         + ((vdm - S {p.v_low})
                            * S {(p.i_max - p.i_low) / (p.v_high - p.v_low)}),
                     p.i_low,
                     p.i_max);
  // min(I_ord, I_vdcol) = I_vdcol + min(0, I_ord − I_vdcol); a pole out
  // scales the current capability
  const S io_raw = (ivc + clip(s_iord, iord - ivc, -k_lcc_big, 0.0)) * S {keep};
  set(m_io_, in(m_io_)-io_raw);
  const S io = in(m_io_);

  // the PIs: x' = ki e + kt (y − y_raw), back-calculation with
  // kt = ki / kp (T_t = T_i): at a limit x tracks the limit value, so the
  // PI leaves it as soon as the error changes sign (any kp)
  const auto kt = [](double kp, double ki) { return kp > 0.0 ? ki / kp : ki; };
  // rectifier: current control on cos α
  {
    const S e = io - idm;
    const S yr = (S {p.kp_r} * e) + in(m_xr_);
    const S y = clip(s_ca, yr, p.ca_min, p.ca_max);
    set(m_xr_,
        blocked ? S {0.0}
                : -((S {p.ki_r} * e) + (S {kt(p.kp_r, p.ki_r)} * (y - yr))));
    set(m_ca_, in(m_ca_)-y);
  }
  // inverter: γ_min, current control with the margin below I_o
  {
    const S e = io - S {p.margin * keep} - idm;
    const S yr = (S {p.kp_i} * e) + in(m_xi_);
    const S y = clip(s_cg, yr, 0.0, p.cg_span);
    set(m_xi_,
        blocked ? S {0.0}
                : -((S {p.ki_i} * e) + (S {kt(p.kp_i, p.ki_i)} * (y - yr))));
    set(m_cg_, in(m_cg_) - (S {p.cg_min} - y));
  }
  // converters and the DC line
  const S ca = in(m_ca_);
  const S cg = in(m_cg_);
  const S vdr_v = (S {p.vd0_r} * u[0] * ca) - (S {p.dx_r} * id);
  const S vdi_v =
      m_cf_ ? S {0.0} : (S {p.vd0_i} * u[1] * cg) - (S {p.dx_i} * id);
  set(m_vdr_, in(m_vdr_)-vdr_v);
  set(m_vdi_, in(m_vdi_)-vdi_v);
  const S vdr = in(m_vdr_);
  const S vdi = in(m_vdi_);
  if (blocked || m_ext_) {
    // blocked, or the valves out: the current decays to zero (it never
    // reverses)
    set(m_id_, -(S {-p.l_dc / k_lcc_t_block} * id));
  } else {
    set(m_id_, -(vdr - vdi - (S {m_r_} * id)));
  }
  set(m_idm_, idm - id);
  set(m_vdm_, vdm - vdr);

  // AC side: P = V_d I_d, |S| = vd0 U I_d, Q absorbed; injection
  // I = conj(S_inj) / conj(V) = (P − jQ)/U · V/U (converter part), plus
  // the filter −j b V
  for (int k = 0; k < 2; ++k) {
    const auto ku = static_cast<std::size_t>(k);
    const bool rect = k == 0;
    const S pdc = rect ? (S {0.0} - (vdr * id)) : (vdi * id);  // injected
    const S sabs = S {rect ? p.vd0_r : p.vd0_i} * u[ku] * id;
    const S q2 = (sabs * sabs) - (pdc * pdc);
    const S qc =
        S {0.0} - hvdc_ad::sqrt_floor(q2 + S {1e-12}, 1e-12);  // absorbed
    const VarIdx pv = rect ? m_pr_ : m_pi_;
    const VarIdx qv = rect ? m_qr_ : m_qi_;
    // the filter banks of the blocked poles trip with them
    const double b = m_b_[ku] * keep;
    set(pv, in(pv) - (blocked ? S {0.0} : pdc));
    set(qv, in(qv) - ((blocked ? S {0.0} : qc) + (S {b} * u[ku] * u[ku])));
    const S pc = in(pv);
    const S qcv = in(qv) - (S {b} * u[ku] * u[ku]);
    const S ud = clip(rect ? s_ur : s_ui, u[ku], 0.05, 2.0);
    const S c = vr[ku] / u[ku];
    const S s = vi[ku] / u[ku];
    const S a = pc / ud;
    const S bq = qcv / ud;
    // (a − j bq)(c + j s) − j b (vr + j vi): the filter injects
    // conj(j b U²)/conj(V) = −j b V
    out.inj[ku] = {S {kr} * ((a * c) + (bq * s) + (S {b} * vi[ku])),
                   S {kr} * ((a * s) - (bq * c) - (S {b} * vr[ku]))};
  }
}

void LccHvdcDae::residual(double /*t*/,
                          std::span<const double> z,
                          std::span<double> phi) const
{
  Out<double> o;
  eval(z, o, nullptr);
  for (int i = 0; i < m_nown_; ++i) {
    row(phi, EqIdx {m_first_.value_of() + i}) +=
        o.rows[static_cast<std::size_t>(i)];
  }
  inject(phi, m_ctx_.bus_vars(m_t_.bus_r), Complex {o.inj[0][0], o.inj[0][1]});
  inject(phi, m_ctx_.bus_vars(m_t_.bus_i), Complex {o.inj[1][0], o.inj[1][1]});
}

void LccHvdcDae::jacobian(double /*t*/,
                          std::span<const double> z,
                          JacobianSink& jac) const
{
  Out<LccAd> o;
  eval(z, o, nullptr);
  const auto ncol = m_cols_.size();
  for (int i = 0; i < m_nown_; ++i) {
    const auto& r = o.rows[static_cast<std::size_t>(i)];
    for (std::size_t c = 0; c < ncol; ++c) {
      jac.add_unsymmetric(EqIdx {m_first_.value_of() + i}, m_cols_[c], r.d[c]);
    }
  }
  for (int k = 0; k < 2; ++k) {
    const auto& bv = m_ctx_.bus_vars(k == 0 ? m_t_.bus_r : m_t_.bus_i);
    const auto& inj = o.inj[static_cast<std::size_t>(k)];
    for (std::size_t c = 0; c < ncol; ++c) {
      jac.add_unsymmetric(bv.kcl_re(), m_cols_[c], -inj[0].d[c]);
      jac.add_unsymmetric(bv.kcl_im(), m_cols_[c], -inj[1].d[c]);
    }
  }
}

double LccHvdcDae::ui(std::span<const double> z) const
{
  return std::abs(DaeContext::voltage(z, m_ctx_.bus_vars(m_t_.bus_i)));
}

void LccHvdcDae::roots(double t,
                       std::span<const double> z,
                       std::span<double> g) const
{
  std::vector<std::array<double, 2>> s(k_sites, {1.0, 1.0});
  Out<double> o;
  eval(z, o, &s);
  for (std::size_t i = 0; i < s.size(); ++i) {
    // a held site's release root just below zero (as VscHvdcDae: an
    // exact 0 at a restart is never counted as a crossing)
    const int m = m_mode_[i];
    g[2 * i] = s[i][0] - (m < 0 ? k_lcc_root_hold : 0.0);
    g[(2 * i) + 1] = s[i][1] - (m > 0 ? k_lcc_root_hold : 0.0);
  }
  // commutation failure: start (U_i falls below u_cf), end (t_cf passed)
  const auto n = 2 * static_cast<std::size_t>(k_sites);
  g[n] = m_p_.u_cf > 0.0 ? ui(z) - m_p_.u_cf : 1.0;
  g[n + 1] = m_cf_ && m_cf_end_ < k_lcc_big ? t - m_cf_end_ : 1.0;
  // valves: I_d reaches zero (conducting), V_dr − V_di turns positive
  // (extinguished)
  g[n + 2] = m_ext_ ? at(z, m_vdr_) - at(z, m_vdi_) - k_lcc_ext_v
                    : at(z, m_id_) + k_lcc_ext_i;
}

bool LccHvdcDae::ext_update(std::span<const double> z)
{
  if (!m_ext_ && at(z, m_id_) < -k_lcc_ext_i) {
    m_ext_ = true;
    return true;
  }
  if (m_ext_ && at(z, m_vdr_) - at(z, m_vdi_) > k_lcc_ext_v) {
    m_ext_ = false;
    return true;
  }
  return false;
}

bool LccHvdcDae::cf_update(double t, std::span<const double> z)
{
  if (m_p_.u_cf <= 0.0) {
    return false;
  }
  const bool low = ui(z) < m_p_.u_cf;
  if (!m_cf_ && low) {
    m_cf_ = true;
    m_cf_end_ = t + m_p_.t_cf;
    return true;
  }
  // m_cf_end_ at k_lcc_big: the minimum duration passed with U_i still
  // low, the failure ends when it recovers
  if (m_cf_ && !low && (t >= m_cf_end_ || m_cf_end_ >= k_lcc_big)) {
    m_cf_ = false;
    return true;
  }
  return false;
}

bool LccHvdcDae::on_root(int k, double t, std::span<double> z)
{
  if (k == 2 * k_sites) {  // U_i crossed u_cf
    return cf_update(t, z);
  }
  if (k == (2 * k_sites) + 1) {  // the minimum duration passed
    if (m_cf_ && ui(z) < m_p_.u_cf) {
      m_cf_end_ = k_lcc_big;  // ends when U_i recovers
      return false;
    }
    m_cf_ = false;
    return true;
  }
  if (k == (2 * k_sites) + 2) {  // valves out / in
    m_ext_ = !m_ext_;
    return true;
  }
  auto& m = m_mode_[static_cast<std::size_t>(k / 2)];
  if (k % 2 == 0) {
    m = m == -1 ? 0 : -1;
  } else {
    m = m == 1 ? 0 : 1;
  }
  return true;
}

bool LccHvdcDae::settle_modes(std::span<const double> z)
{
  // as VscHvdcDae: the mode decided at a bound stands within the
  // mode-hold band (k_lcc_mode_eps sits below the projection noise)
  const double eps = std::max(k_lcc_mode_eps, mode_hold_tol());
  bool changed = false;
  for (int it = 0; it < 2 * k_sites; ++it) {
    std::vector<std::array<double, 2>> s(k_sites, {1.0, 1.0});
    Out<double> o;
    eval(z, o, &s);
    bool any = false;
    for (std::size_t i = 0; i < s.size(); ++i) {
      auto& m = m_mode_[i];
      const auto [glo, ghi] = s[i];
      int n = m;
      if (m == 0) {
        n = hvdc_ad::entered_mode(glo, ghi, eps);
      } else if (m > 0 && ghi > eps) {
        n = glo < -eps ? -1 : 0;
      } else if (m < 0 && glo > eps) {
        n = ghi < -eps ? 1 : 0;
      }
      if (n != m) {
        m = n;
        any = true;
      }
    }
    changed = changed || any;
    if (!any) {
      break;
    }
  }
  return changed;
}

bool LccHvdcDae::update_modes(double t, std::span<const double> z)
{
  // a voltage step at an event (a fault applied or cleared) is no
  // crossing: the commutation-failure state is checked here too
  const bool cf = cf_update(t, z);
  const bool ext = ext_update(z);
  return settle_modes(z) || cf || ext;
}

int LccHvdcDae::root_hold_sign(int k) const
{
  if (k >= 2 * k_sites) {
    return 0;  // commutation failure, valves: not held
  }
  // u − lo (k even) negative while held at lo, hi − u (k odd) at hi
  const int m = m_mode_[static_cast<std::size_t>(k / 2)];
  if (k % 2 == 0) {
    return m < 0 ? -1 : 1;
  }
  return m > 0 ? -1 : 1;
}

RootPolicy LccHvdcDae::root_policy(int k) const
{
  const int n = 2 * k_sites;
  if (k == n) {
    return RootPolicy::not_held(
        "commutation-failure start: latches t_cf at the located crossing");
  }
  if (k == n + 1) {
    return RootPolicy::not_held(
        "scheduled: the commutation-failure end (t - t_cf_end)");
  }
  if (k == n + 2) {
    return RootPolicy::not_held(
        "valves: own hysteresis (I_d at -1e-6, V_dr - V_di at 1e-4)");
  }
  return RootPolicy::held(
      "limiter site u - lo / hi - u, one function on both sides; mode kept "
      "within max(1e-10, mode_hold): a band below the projection noise is "
      "a guaranteed chatter source");
}

std::optional<double> LccHvdcDae::reference(std::string_view ref) const
{
  if (ref == "pref") {
    return m_pref_;
  }
  return std::nullopt;
}

std::expected<void, std::string> LccHvdcDae::set_reference(std::string_view ref,
                                                           double value)
{
  if (ref == "pref") {
    m_pref_ = value;
    return {};
  }
  return DaeDevice::set_reference(ref, value);
}

std::expected<void, std::string> LccHvdcDae::initialize(std::span<double> z)
{
  const auto& p = m_p_;
  // DaeProblem::initialize prefixes "lcc_hvdc '<name>': "
  const auto fail = [](std::string msg)
  { return std::unexpected(std::move(msg)); };
  m_mode_.fill(0);
  m_block_ = 0.0;
  m_cf_ = false;
  m_cf_end_ = -1e30;
  m_ext_ = false;
  const double ks = m_t_.s_base / p.sn;
  const Complex sr = m_t_.s0_r * ks;
  const Complex si = m_t_.s0_i * ks;
  const double ur =
      std::abs(DaeContext::voltage(z, m_ctx_.bus_vars(m_t_.bus_r)));
  const double uiv = ui(z);
  if (!(ur > 0.0) || !(uiv > 0.0)) {
    return fail("a terminal bus voltage is 0");
  }
  if (!(sr.real() < 0.0) || !(si.real() > 0.0)) {
    return fail(std::format(
        "the rectifier (generator_r) must take P (P < 0) and the inverter "
        "inject it (P > 0): {:.1f} MW, {:.1f} MW",
        sr.real() * p.sn,
        si.real() * p.sn));
  }
  // inverter at γ_min: dx I² − vd0 U cos γ_min I + P_i = 0, the low root
  const double a = p.vd0_i * uiv * p.cg_min;
  double id = 0.0;
  if (p.dx_i > 0.0) {
    const double disc = (a * a) - (4.0 * p.dx_i * si.real());
    if (disc < 0.0) {
      return fail(
          std::format("the inverter cannot deliver {:.1f} MW at "
                      "gamma_min (|U_i| = {:.4f}): raise vd0_i",
                      si.real() * p.sn,
                      uiv));
    }
    id = (a - std::sqrt(disc)) / (2.0 * p.dx_i);
  } else {
    id = si.real() / a;
  }
  const double vdi = a - (p.dx_i * id);
  const double vdr = -sr.real() / id;
  if (p.r_dc) {
    m_r_ = *p.r_dc;
    const double need = (vdi + (m_r_ * id)) * id;
    if (std::abs(need + sr.real()) > 1e-6 * std::max(1.0, need)) {
      return fail(std::format(
          "the load flow does not balance the DC circuit: the rectifier "
          "takes {:.3f} MW, the line (r_dc = {}) needs {:.3f} MW for the "
          "{:.3f} MW of the inverter (or leave r_dc unset)",
          -sr.real() * p.sn,
          m_r_,
          need * p.sn,
          si.real() * p.sn));
    }
    m_r_ = (vdr - vdi) / id;  // the exact balance, within the rounding
  } else {
    m_r_ = (vdr - vdi) / id;
    if (m_r_ < 0.0) {
      return fail(
          std::format("the load-flow DC losses are negative ({:.3f} MW)",
                      (-sr.real() - si.real()) * p.sn));
    }
  }
  const double ca = (vdr + (p.dx_r * id)) / (p.vd0_r * ur);
  if (!(ca > p.ca_min) || !(ca < p.ca_max)) {
    return fail(std::format(
        "alpha = {:.2f} deg at the load-flow point is "
        "outside [alpha_min, alpha_max]: adjust vd0_r "
        "(the rectifier tap)",
        std::acos(std::clamp(ca, -1.0, 1.0)) * 180.0 / std::numbers::pi));
  }
  m_pref_ = p.power_mode ? vdr * id : id;
  const double ivc = std::clamp(
      p.i_low + ((vdr - p.v_low) * (p.i_max - p.i_low) / (p.v_high - p.v_low)),
      p.i_low,
      p.i_max);
  if (ivc < id) {
    return fail(
        std::format("the VDCOL limit {:.4f} p.u. is below the "
                    "load-flow current {:.4f} p.u.",
                    ivc,
                    id));
  }
  // filters from the load-flow Q: Q_LF = −Q_conv + b U²
  const auto qconv = [](double vd0, double u, double i, double pd)
  {
    const double s = vd0 * u * i;
    return std::sqrt(std::max((s * s) - (pd * pd), 0.0) + 1e-12);
  };
  const double qr = qconv(p.vd0_r, ur, id, vdr * id);
  const double qi = qconv(p.vd0_i, uiv, id, vdi * id);
  const double br = (sr.imag() + qr) / (ur * ur);
  const double bi = (si.imag() + qi) / (uiv * uiv);
  const auto check_b = [&](const std::optional<double>& given,
                           double need,
                           char end) -> std::expected<double, std::string>
  {
    if (!given) {
      return need;
    }
    if (std::abs(*given - need) > 1e-6 * std::max(1.0, std::abs(need))) {
      return std::unexpected(std::format(
          "the load-flow Q at end {} needs a filter of "
          "{:.4f} p.u. ({:.1f} Mvar at 1 p.u.), b_filter_{} = {} (or leave "
          "it unset)",
          end,
          need,
          need * p.sn,
          end,
          *given));
    }
    return *given;
  };
  const auto bvr = check_b(p.b_r, br, 'r');
  const auto bvi = check_b(p.b_i, bi, 'i');
  if (!bvr || !bvi) {
    return std::unexpected(!bvr ? bvr.error() : bvi.error());
  }
  m_b_ = {*bvr, *bvi};
  z[m_id_.pos()] = id;
  z[m_vdr_.pos()] = vdr;
  z[m_vdi_.pos()] = vdi;
  z[m_ca_.pos()] = ca;
  z[m_xr_.pos()] = ca;
  z[m_cg_.pos()] = p.cg_min;
  // inverter PI at its floor 0: the back-calculation holds x at 0
  z[m_xi_.pos()] = 0.0;
  z[m_idm_.pos()] = id;
  z[m_vdm_.pos()] = vdr;
  z[m_io_.pos()] = id;
  z[m_pr_.pos()] = -vdr * id;
  z[m_qr_.pos()] = -qr + (m_b_[0] * ur * ur);
  z[m_pi_.pos()] = vdi * id;
  z[m_qi_.pos()] = -qi + (m_b_[1] * uiv * uiv);
  (void)settle_modes(z);
  if (m_mode_[s_ca] != 0 || m_mode_[s_cg] != -1) {
    return fail(
        "the load-flow point is not in the normal control mode "
        "(rectifier current control, inverter at gamma_min)");
  }
  Out<double> o;
  eval(z, o, nullptr);
  double worst = 0.0;
  for (const double r : o.rows) {
    worst = std::max(worst, std::abs(r));
  }
  if (worst > 1e-8) {
    return fail(std::format("initial residual {:.3e}", worst));
  }
  return {};
}

}  // namespace gtopt::stab
