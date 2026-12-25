// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      hvdc_dae.cpp
 * @brief     Two-terminal VSC-HVDC link: RMS averaged model
 * @date      2026-12-08
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 */

#include <algorithm>
#include <cmath>
#include <format>
#include <type_traits>
#include <utility>

#include <gtopt_stability/models/hvdc_dae.hpp>

#include "hvdc_ad.hpp"

namespace gtopt::stab
{

namespace
{

constexpr double k_big = 1e30;
/// Square-root floor of the current-limit circles: max(0.001, √·) as in
/// the RTE model (Dynawo `LimitsCalculation`).
constexpr double k_sqrt_floor = 1e-6;
/// Mode hysteresis of `update_modes` (a site exactly on its bound keeps
/// the mode the crossing gave it).
constexpr double k_mode_eps = 1e-10;
/// Offset of a held site's release root (`roots`).
constexpr double k_root_hold = 1e-9;

using HvdcAd = hvdc_ad::Ad<VscHvdcDae::k_max_cols>;

[[nodiscard]] std::expected<bool, std::string> hvdc_mode(const OptName& m,
                                                         std::string_view what)
{
  if (!m || *m == "q") {
    return false;
  }
  if (*m == "v") {
    return true;
  }
  return std::unexpected(
      std::format(R"({} '{}' is not "q" | "v")", what, m.value_or("")));
}

}  // namespace

template<typename S>
struct VscHvdcDae::Out
{
  std::vector<S> rows {};  ///< phi of the own unknowns (local order)
  std::array<std::array<S, 2>, 2> inj {};  ///< (re, im) per end, system
};

std::expected<VscHvdcDae::Params, std::string> VscHvdcDae::resolve(
    const VscHvdc& r, double sn_default)
{
  Params p;
  p.name = r.name;
  const auto pe = r.p_end.value_or("a");
  if (pe != "a" && pe != "b") {
    return std::unexpected(
        std::format("vsc_hvdc '{}': p_end '{}' is not a | b", r.name, pe));
  }
  p.p_end = pe == "a" ? 0 : 1;
  p.sn = r.sbase.value_or(sn_default);
  p.r_dc = r.r_dc;
  p.l_dc = r.l_dc.value_or(0.0);
  p.c_dc_a = r.c_dc_a;
  p.c_dc_b = r.c_dc_b;
  p.dc_imax = r.dc_imbalance_max.value_or(0.0);
  p.vdc_ref = r.vdc_ref.value_or(1.0);
  p.in = r.in;
  p.ipmax = r.ipmax.value_or(r.in);
  const auto pr = r.priority.value_or("d");
  if (pr == "d") {
    p.priority = 0;
  } else if (pr == "q") {
    p.priority = 1;
  } else if (pr == "rte") {
    p.priority = 2;
  } else {
    return std::unexpected(std::format(
        "vsc_hvdc '{}': priority '{}' is not d | q | rte", r.name, pr));
  }
  p.t_id = r.t_id.value_or(0.0);
  p.t_iq = r.t_iq.value_or(0.0);
  p.kp_pll = r.kp_pll.value_or(0.0);
  p.ki_pll = r.ki_pll.value_or(0.0);
  p.kp_p = r.kp_p;
  p.ki_p = r.ki_p;
  p.t_mp = r.t_mp.value_or(0.0);
  p.dpref_max = r.dpref_max.value_or(0.0);
  p.t_slew = r.t_slew.value_or(1e-3);
  p.pmax = r.pmax.value_or(r.in);
  p.pmin = r.pmin.value_or(-r.in);
  p.kp_dc = r.kp_dc;
  p.ki_dc = r.ki_dc;
  p.r_comp = r.r_comp.value_or(0.0);
  p.comp_max = r.comp_max.value_or(0.15);
  p.vdcref_max = r.vdcref_max.value_or(1e3);
  p.vdcref_min = r.vdcref_min.value_or(-1e3);
  p.kp_dp = r.kp_dp.value_or(0.0);
  p.ki_dp = r.ki_dp.value_or(0.0);
  p.udc_max = r.udc_max.value_or(1.05);
  p.udc_min = r.udc_min.value_or(0.95);
  p.ip_deadband = r.ip_deadband.value_or(0.01);
  const auto ma = hvdc_mode(r.mode_a, "mode_a");
  const auto mb = hvdc_mode(r.mode_b, "mode_b");
  if (!ma || !mb) {
    return std::unexpected(std::format(
        "vsc_hvdc '{}': {}", r.name, !ma ? ma.error() : mb.error()));
  }
  p.mode_v = {*ma, *mb};
  p.kp_ac = r.kp_ac;
  p.ki_ac = r.ki_ac;
  p.lambda = r.lambda.value_or(0.0);
  p.t_mu = r.t_mu.value_or(0.0);
  p.t_mq = r.t_mq.value_or(0.0);
  p.t_q = r.t_q.value_or(0.0);
  p.duref_max = r.duref_max.value_or(0.0);
  p.dqref_max = r.dqref_max.value_or(0.0);
  p.qmax = r.qmax.value_or(r.in);
  p.qmin = r.qmin.value_or(-r.in);
  p.u_qmax = r.u_qmax;
  p.u_qmin = r.u_qmin;
  p.du_q = r.du_q.value_or(1e-3);
  p.k_iqmod = r.k_iqmod.value_or(0.0);
  p.u_iqmod_low = r.u_iqmod_low.value_or(0.8);
  p.u_iqmod_high = r.u_iqmod_high.value_or(1.2);
  p.k_f = r.k_f.value_or(0.0);
  p.f_db = r.f_db.value_or(0.0);
  p.k_pod = r.k_pod.value_or(0.0);
  p.tw_pod = r.tw_pod.value_or(5.0);
  p.t1_pod = r.t1_pod.value_or(0.0);
  p.t2_pod = r.t2_pod.value_or(0.0);
  p.pod_max = r.pod_max.value_or(0.1);
  // the structural conditions the equations need (validate_case reports
  // them with field names; this guards a direct build)
  const auto bad = [&](std::string_view what)
  { return std::unexpected(std::format("vsc_hvdc '{}': {}", r.name, what)); };
  if (!(p.sn > 0.0) || !(p.in > 0.0) || !(p.ipmax > 0.0)) {
    return bad("sbase, in and ipmax must be > 0");
  }
  if (!(p.c_dc_a > 0.0) || !(p.c_dc_b > 0.0)) {
    return bad("c_dc_a and c_dc_b must be > 0");
  }
  if (p.l_dc < 0.0 || (p.r_dc && *p.r_dc < 0.0)
      || (p.l_dc == 0.0 && p.r_dc && *p.r_dc <= 0.0))
  {
    return bad("r_dc >= 0 and l_dc >= 0, with r_dc > 0 when l_dc = 0");
  }
  if (!(p.vdc_ref > 0.0) || !(p.t_slew > 0.0) || !(p.du_q > 0.0)) {
    return bad("vdc_ref, t_slew and du_q must be > 0");
  }
  if (p.pmin > p.pmax || p.qmin > p.qmax || p.udc_min > p.udc_max
      || p.u_iqmod_low > p.u_iqmod_high || p.vdcref_min > p.vdcref_max)
  {
    return bad("a lower limit above its upper limit");
  }
  if (p.qmax < 0.0 || p.qmin > 0.0) {
    return bad("qmin <= 0 <= qmax");
  }
  if (p.k_pod != 0.0
      && (!(p.tw_pod > 0.0) || p.t1_pod < 0.0 || p.t2_pod < 0.0
          || (p.t2_pod == 0.0 && p.t1_pod != 0.0)))
  {
    return bad("POD needs tw_pod > 0 and t2_pod > 0 with a lead t1_pod");
  }
  for (const double t : {p.t_id, p.t_iq, p.t_mp, p.t_mu, p.t_mq, p.t_q}) {
    if (t < 0.0) {
      return bad("time constants must be >= 0");
    }
  }
  return p;
}

VscHvdcDae::VscHvdcDae(const DaeContext& ctx, Params p, Terminals t)
    : m_ctx_(ctx)
    , m_p_(std::move(p))
    , m_t_(t)
    , m_pll_(m_p_.kp_pll != 0.0 || m_p_.ki_pll != 0.0)
{
  m_mode_.fill(0);
}

void VscHvdcDae::declare(DaeProblem& pb)
{
  const auto& p = m_p_;
  const auto mass = [](double t)
  { return t > 0.0 ? VarKind::differential : VarKind::algebraic; };
  const auto add = [&](const std::string& n, double t)
  { return pb.add_var(p.name + "." + n, mass(t), t > 0.0 ? t : 0.0); };
  bool first = true;
  const auto track = [&](VarIdx v)
  {
    if (first) {
      m_first_ = v;
      first = false;
    }
    ++m_nown_;
    return v;
  };
  for (int k = 0; k < 2; ++k) {
    auto& v = m_v_[static_cast<std::size_t>(k)];
    const std::string e = k == 0 ? "a." : "b.";
    if (m_pll_) {
      v.theta = track(add(e + "theta", 1.0));
      v.xi = track(add(e + "xi", 1.0));
    }
    v.id = track(add(e + "id", p.t_id));
    v.iq = track(add(e + "iq", p.t_iq));
    v.p = track(add(e + "p", 0.0));
    v.q = track(add(e + "q", 0.0));
    v.um = track(add(e + "um", p.t_mu));
    v.qm = track(add(e + "qm", p.t_mq));
    if (p.mode_v[static_cast<std::size_t>(k)] && p.duref_max > 0.0) {
      v.us = track(add(e + "us", 1.0));
    }
    if (!p.mode_v[static_cast<std::size_t>(k)] && p.dqref_max > 0.0) {
      v.qs = track(add(e + "qs", 1.0));
    }
    v.xu = track(add(e + "xu", 1.0));
    v.xq = track(add(e + "xq", p.t_q));
    v.udc = track(add(e + "udc", k == 0 ? p.c_dc_a : p.c_dc_b));
  }
  m_pm_ = track(add("pm", p.t_mp));
  if (p.dpref_max > 0.0) {
    m_ps_ = track(add("ps", 1.0));
  }
  m_xp_ = track(add("xp", 1.0));
  if (p.kp_dp != 0.0 || p.ki_dp != 0.0) {
    m_xdp_ = track(add("xdp", 1.0));
  }
  m_xv_ = track(add("xv", 1.0));
  if (p.l_dc > 0.0) {
    m_il_ = track(add("il", p.l_dc));
  }
  if (p.k_pod != 0.0) {
    m_wpod_ = track(add("pod_w", p.tw_pod));
    if (p.t2_pod > 0.0) {
      m_lpod_ = track(add("pod_l", p.t2_pod));
    }
  }
  // local columns: own, the two buses, the meters' own unknowns
  m_cols_.clear();
  for (int i = 0; i < m_nown_; ++i) {
    m_cols_.emplace_back(m_first_.value_of() + i);
  }
  for (const int b : {m_t_.bus_a, m_t_.bus_b}) {
    const auto& bv = m_ctx_.bus_vars(b);
    m_cols_.push_back(bv.vr);
    m_cols_.push_back(bv.vi);
  }
  for (const auto* m : {m_t_.meter_a, m_t_.meter_b}) {
    if (m == nullptr) {
      continue;
    }
    m_cols_.push_back(m->var_x());
    if (const MaybeVar y = m->var_y(); y) {
      m_cols_.push_back(y.value());
    }
  }
}

MaybeVar VscHvdcDae::var(int end, std::string_view what) const
{
  const auto& v = m_v_[static_cast<std::size_t>(end)];
  if (what == "p") {
    return v.p;
  }
  if (what == "q") {
    return v.q;
  }
  if (what == "id") {
    return v.id;
  }
  if (what == "iq") {
    return v.iq;
  }
  if (what == "udc") {
    return v.udc;
  }
  if (what == "theta") {
    return v.theta;
  }
  return {};
}

template<typename S>
void VscHvdcDae::eval(std::span<const double> z,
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
  const double in_e = p.in * keep;
  const double kr = p.sn / m_t_.s_base;
  const int pe = p.p_end;
  const int ve = vend();

  // ---- per end: injection, measurements, PLL -------------------------
  std::array<S, 2> id {};
  std::array<S, 2> iq {};
  std::array<S, 2> um {};
  std::array<S, 2> qm {};
  std::array<S, 2> pk {};
  std::array<S, 2> udc {};
  std::array<bool, 2> fault {};
  std::array<bool, 2> raise {};  ///< iq_mod > 0 (U below its band)
  std::array<S, 2> iqmod {};
  for (int k = 0; k < 2; ++k) {
    const auto ku = static_cast<std::size_t>(k);
    const auto& v = m_v_[ku];
    const auto& bv = m_ctx_.bus_vars(k == 0 ? m_t_.bus_a : m_t_.bus_b);
    const S vr = in(bv.vr);
    const S vi = in(bv.vi);
    const S u = hvdc_ad::sqrt_floor((vr * vr) + (vi * vi), 1e-12);
    S c {};
    S s {};
    if (m_pll_) {
      const S th = in(v.theta.value());
      c = hvdc_ad::cos(th);
      s = hvdc_ad::sin(th);
      const S vq = (vi * c) - (vr * s);
      set(v.theta.value(),
          -m_ctx_.omega_b() * ((p.kp_pll * vq) + in(v.xi.value())));
      set(v.xi.value(), -p.ki_pll * vq);
    } else {
      const S den = hvdc_ad::sqrt((vr * vr) + (vi * vi) + S {1e-12});
      c = vr / den;
      s = vi / den;
    }
    id[ku] = in(v.id);
    iq[ku] = in(v.iq);
    S ire = (id[ku] * c) + (iq[ku] * s);
    S iim = (id[ku] * s) - (iq[ku] * c);
    if (blocked) {
      ire = S {0.0};
      iim = S {0.0};
    }
    out.inj[ku] = {S {kr} * ire, S {kr} * iim};
    set(v.p, in(v.p) - ((vr * ire) + (vi * iim)));
    set(v.q, in(v.q) - ((vi * ire) - (vr * iim)));
    um[ku] = in(v.um);
    qm[ku] = in(v.qm);
    pk[ku] = in(v.p);
    udc[ku] = in(v.udc);
    set(v.um, um[ku] - u);
    set(v.qm, qm[ku] - in(v.q));
    const int base = k * k_end_sites;
    if (p.k_iqmod != 0.0) {
      const S cu = clip(base + s_iqmod, um[ku], p.u_iqmod_low, p.u_iqmod_high);
      iqmod[ku] = S {in_e * p.k_iqmod} * (cu - um[ku]);
      const int m = mode_at(base + s_iqmod);
      fault[ku] = m != 0;
      raise[ku] = m < 0;
    }
  }

  // ---- current limits ------------------------------------------------
  const auto circle = [&](int s, const S& x)
  {
    return hvdc_ad::sqrt_floor(
        clip(s, S {in_e * in_e} - (x * x), k_sqrt_floor, k_big), k_sqrt_floor);
  };
  std::array<S, 2> ipmax {};
  std::array<S, 2> iqmax {};
  const bool any_fault = fault[0] || fault[1];
  for (int k = 0; k < 2; ++k) {
    const auto ku = static_cast<std::size_t>(k);
    const int base = k * k_end_sites;
    const double ip0 = (k == pe ? p.ipmax : p.in) * keep;
    switch (p.priority) {
      case 0:  // d
        iqmax[ku] = circle(base + s_iqmax, id[ku]);
        ipmax[ku] = S {ip0};
        break;
      case 1:  // q
        iqmax[ku] = S {in_e};
        ipmax[ku] =
            clip(base + s_ipmin, circle(base + s_ipmax, iq[ku]), -k_big, ip0);
        break;
      default:  // rte
      {
        const S cd = circle(base + s_iqmax, id[ku]);
        iqmax[ku] = fault[ku] ? S {in_e} : cd;
        if (k == pe) {
          // max(iq_a², iq_b²) = iq_a² + max(0, iq_b² − iq_a²)
          const S a2 = iq[0] * iq[0];
          const S m2 =
              a2 + clip(base + s_iqsq, (iq[1] * iq[1]) - a2, 0.0, k_big);
          const S cq = hvdc_ad::sqrt_floor(
              clip(base + s_ipmax, S {in_e * in_e} - m2, k_sqrt_floor, k_big),
              k_sqrt_floor);
          ipmax[ku] = any_fault ? cq : S {ip0};
        } else {
          const S cq = circle(base + s_ipmax, iq[ku]);
          ipmax[ku] = any_fault ? cq : S {ip0};
        }
        break;
      }
    }
  }

  // ---- reactive channels ---------------------------------------------
  for (int k = 0; k < 2; ++k) {
    const auto ku = static_cast<std::size_t>(k);
    const auto& v = m_v_[ku];
    const int base = k * k_end_sites;
    const S ud = clip(base + s_udiv, um[ku], 0.1, 2.0);
    S ue {m_uref_[ku]};
    if (v.us) {
      const S us = in(v.us.value());
      set(v.us.value(),
          -clip(base + s_uslew,
                (S {m_uref_[ku]} - us) / S {p.t_slew},
                -p.duref_max,
                p.duref_max));
      ue = us;
    }
    const S e = ue - um[ku] - (S {p.lambda} * qm[ku]);
    const S qu = (S {p.kp_ac} * e) + in(v.xu);
    S qord = qu;
    if (!p.mode_v[ku]) {
      qord = S {m_qref_[ku]};
      if (v.qs) {
        const S qs = in(v.qs.value());
        set(v.qs.value(),
            -clip(base + s_qslew,
                  (S {m_qref_[ku]} - qs) / S {p.t_slew},
                  -p.dqref_max,
                  p.dqref_max));
        qord = qs;
      }
    }
    const S qc = clip(base + s_qop, qord, p.qmin, p.qmax);
    S qhi {k_big};
    S qlo {-k_big};
    if (p.u_qmax) {
      qhi = S {p.qmax}
          * clip(base + s_qumax,
                 (S {*p.u_qmax + p.du_q} - um[ku]) / S {p.du_q},
                 0.0,
                 1.0);
    }
    if (p.u_qmin) {
      qlo =
          S {p.qmin}
          * clip(
              base + s_qumin, (um[ku] - S {*p.u_qmin}) / S {p.du_q}, 0.0, 1.0);
    }
    const S qlim = clip(base + s_qlim, qc, qlo, qhi);
    const bool freeze_u = blocked || raise[ku];
    set(v.xu, freeze_u ? S {0.0} : -S {p.ki_ac} * (e + qlim - qu));
    set(v.xq, in(v.xq) - (qlim / ud));
    const S iqr = in(v.xq) + iqmod[ku];
    S iq_ref = clip(base + s_iq, iqr, -iqmax[ku], iqmax[ku]);
    if (blocked) {
      iq_ref = S {0.0};
    }
    set(v.iq, iq[ku] - iq_ref);
  }

  // ---- active channel, P end ----------------------------------------
  {
    const auto pu = static_cast<std::size_t>(pe);
    const int base = pe * k_end_sites;
    set(m_pm_, in(m_pm_)-pk[pu]);
    S pr {m_pref_};
    if (m_ps_) {
      const S ps = in(m_ps_.value());
      set(m_ps_.value(),
          -clip(s_pslew,
                (S {m_pref_} - ps) / S {p.t_slew},
                -p.dpref_max,
                p.dpref_max));
      pr = ps;
    }
    S pord = clip(s_pord, pr, p.pmin, p.pmax);
    // frequency droop and POD (Δf of the meters, with their gradient)
    const auto df = [&](const BusFrequencyDae* m) -> S
    {
      const auto meas = m->deviation(z);
      S r {meas.value};
      if constexpr (std::is_same_v<S, HvdcAd>) {
        for (std::size_t j = 0; j < meas.n; ++j) {
          const int c = col_of(meas.col[j]);
          if (c >= 0) {
            r.d[static_cast<std::size_t>(c)] += meas.d[j];
          }
        }
      }
      return r;
    };
    if (p.k_f != 0.0) {
      const S f = df(pe == 0 ? m_t_.meter_a : m_t_.meter_b);
      const S fd = f - clip(s_fdb, f, -p.f_db, p.f_db);
      pord = pord - (S {p.k_f} * fd);
    }
    if (p.k_pod != 0.0) {
      const S u = S {p.k_pod} * (df(m_t_.meter_a) - df(m_t_.meter_b));
      const S w = in(m_wpod_.value());
      set(m_wpod_.value(), w - u);
      const S y = u - w;
      S o = y;
      if (m_lpod_) {
        const S l = in(m_lpod_.value());
        set(m_lpod_.value(), l - y);
        o = l + (S {p.t1_pod / p.t2_pod} * (y - l));
      }
      pord = pord + clip(s_pod, o, -p.pod_max, p.pod_max);
    }
    if (m_xdp_) {
      const S ub = udc[pu];
      const S band = ub - clip(s_dpband, ub, p.udc_min, p.udc_max);
      const S xdp = in(m_xdp_.value());
      const S yr = (S {p.kp_dp} * band) + xdp;
      const S y = clip(s_dppi, yr, -p.ipmax, p.ipmax);
      set(m_xdp_.value(), blocked ? S {0.0} : -S {p.ki_dp} * (band + y - yr));
      bool active = true;
      if (p.priority == 2) {
        (void)clip(
            s_dpact,
            ipmax[static_cast<std::size_t>(ve)] - S {p.in - p.ip_deadband},
            0.0,
            k_big);
        active = m_mode_[s_dpact] < 0;
      } else {
        // d / q: the DC voltage end's limit does not move with the
        // fault, DeltaP acts while that end's AC voltage is below the
        // iq_mod band (else its integrator, at rest in the band, would
        // hold the cut after the clearing)
        active = fault[static_cast<std::size_t>(ve)];
      }
      if (active) {
        pord = pord + y;
      }
    }
    const S e = pord - in(m_pm_);
    const S yr = (S {p.kp_p} * e) + in(m_xp_);
    const S y = clip(base + s_id, yr, -ipmax[pu], ipmax[pu]);
    set(m_xp_, blocked ? S {0.0} : -S {p.ki_p} * (e + y - yr));
    set(m_v_[pu].id, id[pu] - (blocked ? S {0.0} : y));
  }

  // ---- active channel, DC voltage end -------------------------------
  {
    const auto vu = static_cast<std::size_t>(ve);
    const int base = ve * k_end_sites;
    S vref {m_vdcref_};
    if (p.r_comp != 0.0) {
      const S comp = S {p.r_comp / m_vdcref_} * (-id[vu]) * um[vu];
      vref = vref + clip(s_comp, comp, -p.comp_max, 0.0);
    }
    vref = clip(s_vref, vref, p.vdcref_min, p.vdcref_max);
    const S e = vref - udc[vu];
    const S yr = (S {p.kp_dc} * e) + in(m_xv_);
    const S y = clip(base + s_id, yr, -ipmax[vu], ipmax[vu]);
    set(m_xv_, blocked ? S {0.0} : -S {p.ki_dc} * (e + y - yr));
    set(m_v_[vu].id, id[vu] - (blocked ? S {0.0} : -y));
  }

  // ---- DC circuit -----------------------------------------------------
  S il {};
  if (m_il_) {
    il = in(m_il_.value());
    set(m_il_.value(), -(udc[0] - udc[1] - (S {m_r_} * il)));
  } else {
    il = (udc[0] - udc[1]) / S {m_r_};
  }
  S na = -il - (pk[0] / udc[0]);
  S nb = il - (pk[1] / udc[1]);
  if (p.dc_imax > 0.0) {
    na = clip(s_dca, na, -p.dc_imax, p.dc_imax);
    nb = clip(s_dcb, nb, -p.dc_imax, p.dc_imax);
  }
  set(m_v_[0].udc, -na);
  set(m_v_[1].udc, -nb);
}

void VscHvdcDae::residual(double /*t*/,
                          std::span<const double> z,
                          std::span<double> phi) const
{
  Out<double> o;
  eval(z, o, nullptr);
  for (int i = 0; i < m_nown_; ++i) {
    row(phi, EqIdx {m_first_.value_of() + i}) +=
        o.rows[static_cast<std::size_t>(i)];
  }
  inject(phi, m_ctx_.bus_vars(m_t_.bus_a), Complex {o.inj[0][0], o.inj[0][1]});
  inject(phi, m_ctx_.bus_vars(m_t_.bus_b), Complex {o.inj[1][0], o.inj[1][1]});
}

void VscHvdcDae::jacobian(double /*t*/,
                          std::span<const double> z,
                          JacobianSink& jac) const
{
  Out<HvdcAd> o;
  eval(z, o, nullptr);
  const auto ncol = m_cols_.size();
  for (int i = 0; i < m_nown_; ++i) {
    const auto& r = o.rows[static_cast<std::size_t>(i)];
    for (std::size_t c = 0; c < ncol; ++c) {
      jac.add_unsymmetric(EqIdx {m_first_.value_of() + i}, m_cols_[c], r.d[c]);
    }
  }
  for (int k = 0; k < 2; ++k) {
    const auto& bv = m_ctx_.bus_vars(k == 0 ? m_t_.bus_a : m_t_.bus_b);
    const auto& inj = o.inj[static_cast<std::size_t>(k)];
    for (std::size_t c = 0; c < ncol; ++c) {
      jac.add_unsymmetric(bv.kcl_re(), m_cols_[c], -inj[0].d[c]);
      jac.add_unsymmetric(bv.kcl_im(), m_cols_[c], -inj[1].d[c]);
    }
  }
}

void VscHvdcDae::roots(double /*t*/,
                       std::span<const double> z,
                       std::span<double> g) const
{
  std::vector<std::array<double, 2>> s(k_sites, {1.0, 1.0});
  Out<double> o;
  eval(z, o, &s);
  for (std::size_t i = 0; i < s.size(); ++i) {
    // a site held at a bound reports its release root just below zero:
    // a nested clip at the same bound (q_op inside q_lim at q_min) leaves
    // it at exactly 0, which a restart never counts as a crossing
    const int m = m_mode_[i];
    g[2 * i] = s[i][0] - (m < 0 ? k_root_hold : 0.0);
    g[(2 * i) + 1] = s[i][1] - (m > 0 ? k_root_hold : 0.0);
  }
}

bool VscHvdcDae::on_root(int k, double /*t*/, std::span<double> /*z*/)
{
  auto& m = m_mode_[static_cast<std::size_t>(k / 2)];
  if (k % 2 == 0) {
    m = m == -1 ? 0 : -1;
  } else {
    m = m == 1 ? 0 : 1;
  }
  return true;
}

bool VscHvdcDae::settle_modes(std::span<const double> z)
{
  // the mode decided at a bound stands within the mode-hold band (the
  // root's mask): k_mode_eps alone sits below the projection noise
  const double eps = std::max(k_mode_eps, mode_hold_tol());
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

bool VscHvdcDae::update_modes(double /*t*/, std::span<const double> z)
{
  return settle_modes(z);
}

int VscHvdcDae::root_hold_sign(int k) const
{
  // u − lo (k even) is negative while held at lo, hi − u (k odd) while
  // held at hi; both positive while free
  const int m = m_mode_[static_cast<std::size_t>(k / 2)];
  if (k % 2 == 0) {
    return m < 0 ? -1 : 1;
  }
  return m > 0 ? -1 : 1;
}

RootPolicy VscHvdcDae::root_policy(int /*k*/) const
{
  return RootPolicy::held(
      "limiter site u - lo / hi - u, one function on both sides; mode kept "
      "within max(1e-10, mode_hold): a band below the projection noise is "
      "a guaranteed chatter source");
}

std::optional<double> VscHvdcDae::reference(std::string_view ref) const
{
  if (ref == "pref") {
    return m_pref_;
  }
  if (ref == "vdc_ref") {
    return m_vdcref_;
  }
  if (ref == "vref_a" || ref == "vref_b") {
    return m_uref_[ref == "vref_a" ? 0 : 1];
  }
  if (ref == "qref_a" || ref == "qref_b") {
    return m_qref_[ref == "qref_a" ? 0 : 1];
  }
  return std::nullopt;
}

std::expected<void, std::string> VscHvdcDae::set_reference(std::string_view ref,
                                                           double value)
{
  if (ref == "pref") {
    m_pref_ = value;
  } else if (ref == "vdc_ref") {
    if (!(value > 0.0)) {
      return std::unexpected(
          std::format("vsc_hvdc '{}': vdc_ref must be > 0", m_p_.name));
    }
    m_vdcref_ = value;
  } else if (ref == "vref_a" || ref == "vref_b") {
    m_uref_[ref == "vref_a" ? 0 : 1] = value;
  } else if (ref == "qref_a" || ref == "qref_b") {
    m_qref_[ref == "qref_a" ? 0 : 1] = value;
  } else {
    return DaeDevice::set_reference(ref, value);
  }
  return {};
}

std::expected<void, std::string> VscHvdcDae::initialize(std::span<double> z)
{
  const auto& p = m_p_;
  // DaeProblem::initialize prefixes "vsc_hvdc '<name>': "
  const auto fail = [](std::string msg)
  { return std::unexpected(std::move(msg)); };
  m_mode_.fill(0);
  m_block_ = 0.0;
  const double ks = m_t_.s_base / p.sn;  // system p.u. -> converter p.u.
  std::array<Complex, 2> s {m_t_.s0_a * ks, m_t_.s0_b * ks};
  std::array<double, 2> idv {};
  std::array<double, 2> iqv {};
  std::array<double, 2> u0 {};
  for (int k = 0; k < 2; ++k) {
    const auto ku = static_cast<std::size_t>(k);
    const auto& v = m_v_[ku];
    const Complex vb = DaeContext::voltage(
        z, m_ctx_.bus_vars(k == 0 ? m_t_.bus_a : m_t_.bus_b));
    const double u = std::abs(vb);
    if (!(u > 0.0)) {
      return fail(std::format("end {} bus voltage is 0", k == 0 ? 'a' : 'b'));
    }
    u0[ku] = u;
    idv[ku] = s[ku].real() / u;
    iqv[ku] = s[ku].imag() / u;
    if (m_pll_) {
      z[v.theta.value().pos()] = std::arg(vb);
      z[v.xi.value().pos()] = 0.0;
    }
    z[v.id.pos()] = idv[ku];
    z[v.iq.pos()] = iqv[ku];
    z[v.p.pos()] = s[ku].real();
    z[v.q.pos()] = s[ku].imag();
    z[v.um.pos()] = u;
    z[v.qm.pos()] = s[ku].imag();
    if (std::hypot(idv[ku], iqv[ku]) > p.in * (1.0 + 1e-9)) {
      return fail(std::format(
          "end {} load-flow current {:.4f} p.u. above in = {} (P = {:.1f} MW, "
          "Q = {:.1f} Mvar, |V| = {:.4f})",
          k == 0 ? 'a' : 'b',
          std::hypot(idv[ku], iqv[ku]),
          p.in,
          s[ku].real() * p.sn,
          s[ku].imag() * p.sn,
          u));
    }
  }
  // DC operating point: the DC-voltage end holds its (compensated)
  // reference; the line current balances that end's capacitor
  const int pe = p.p_end;
  const int ve = vend();
  const auto vu = static_cast<std::size_t>(ve);
  m_vdcref_ = p.vdc_ref;
  double vref = p.vdc_ref;
  if (p.r_comp != 0.0) {
    vref += std::clamp(
        p.r_comp / m_vdcref_ * (-idv[vu]) * u0[vu], -p.comp_max, 0.0);
  }
  vref = std::clamp(vref, p.vdcref_min, p.vdcref_max);
  std::array<double, 2> udc {};
  udc[vu] = vref;
  // node balances: 0 = −il − P_a/U_a (end a), 0 = il − P_b/U_b (end b)
  const double il = ve == 1 ? s[1].real() / udc[1] : -s[0].real() / udc[0];
  const auto pu = static_cast<std::size_t>(pe);
  if (p.r_dc) {
    m_r_ = *p.r_dc;
    udc[pu] = ve == 1 ? udc[1] + (m_r_ * il) : udc[0] - (m_r_ * il);
    const double need = pe == 0 ? -il * udc[0] : il * udc[1];
    if (std::abs(need - s[pu].real()) > 1e-6 * std::max(1.0, std::abs(need))) {
      return fail(std::format(
          "the load flow does not balance the DC circuit: end {} injects "
          "{:.3f} MW, the DC line (r_dc = {} p.u.) needs {:.3f} MW for the "
          "{:.3f} MW of end {} (or leave r_dc unset to take it from the "
          "load flow)",
          pe == 0 ? 'a' : 'b',
          s[pu].real() * p.sn,
          m_r_,
          need * p.sn,
          s[vu].real() * p.sn,
          ve == 0 ? 'a' : 'b'));
    }
    // within the load flow's rounding: the line takes the exact balance
    udc[pu] = pe == 0 ? -s[0].real() / il : s[1].real() / il;
    m_r_ = (udc[0] - udc[1]) / il;
  } else {
    if (std::abs(il) < 1e-9) {
      return fail("r_dc unset and no DC current to derive it from");
    }
    // P end: P_a = −il U_a (a) or P_b = il U_b (b)
    udc[pu] = pe == 0 ? -s[0].real() / il : s[1].real() / il;
    m_r_ = (udc[0] - udc[1]) / il;
    if (!(m_r_ > 0.0) && p.l_dc == 0.0) {
      return fail(std::format(
          "the load-flow DC losses give r_dc = {:.3g} p.u. (losses {:.3f} "
          "MW): give r_dc",
          m_r_,
          -(s[0].real() + s[1].real()) * p.sn));
    }
    m_r_ = std::max(m_r_, 0.0);
  }
  for (int k = 0; k < 2; ++k) {
    z[m_v_[static_cast<std::size_t>(k)].udc.pos()] =
        udc[static_cast<std::size_t>(k)];
  }
  if (m_il_) {
    z[m_il_.value().pos()] = il;
  }
  // active channels
  m_pref_ = s[pu].real();
  z[m_pm_.pos()] = s[pu].real();
  if (m_ps_) {
    z[m_ps_.value().pos()] = m_pref_;
  }
  if (m_pref_ < p.pmin - 1e-9 || m_pref_ > p.pmax + 1e-9) {
    return fail(
        std::format("P end order {:.4f} p.u. outside [pmin, pmax]", m_pref_));
  }
  z[m_xp_.pos()] = idv[pu];
  if (m_xdp_) {
    z[m_xdp_.value().pos()] = 0.0;
  }
  z[m_xv_.pos()] = -idv[vu];
  // reactive channels: the Q order that holds the load-flow current
  for (int k = 0; k < 2; ++k) {
    const auto ku = static_cast<std::size_t>(k);
    const auto& v = m_v_[ku];
    double iqm = 0.0;
    if (p.k_iqmod != 0.0) {
      iqm = p.in * p.k_iqmod
          * (std::clamp(u0[ku], p.u_iqmod_low, p.u_iqmod_high) - u0[ku]);
    }
    const double xq = iqv[ku] - iqm;
    const double qlim = xq * std::clamp(u0[ku], 0.1, 2.0);
    z[v.xq.pos()] = xq;
    z[v.xu.pos()] = qlim;
    m_uref_[ku] = u0[ku] + (p.lambda * s[ku].imag());
    m_qref_[ku] = qlim;
    if (v.us) {
      z[v.us.value().pos()] = m_uref_[ku];
    }
    if (v.qs) {
      z[v.qs.value().pos()] = m_qref_[ku];
    }
  }
  if (p.k_pod != 0.0) {
    z[m_wpod_.value().pos()] = 0.0;
    if (m_lpod_) {
      z[m_lpod_.value().pos()] = 0.0;
    }
  }
  (void)settle_modes(z);
  for (int k = 0; k < 2; ++k) {
    const int base = k * k_end_sites;
    if (mode_at(base + s_id) != 0 || mode_at(base + s_iq) != 0) {
      return fail(std::format(
          "end {} starts on its current limit (id = {:.4f}, iq = {:.4f} p.u.)",
          k == 0 ? 'a' : 'b',
          idv[static_cast<std::size_t>(k)],
          iqv[static_cast<std::size_t>(k)]));
    }
    if (mode_at(base + s_qlim) != 0 || mode_at(base + s_qop) != 0) {
      return fail(std::format("end {} load-flow Q outside its Q limits",
                              k == 0 ? 'a' : 'b'));
    }
  }
  if (m_mode_[s_pord] != 0 || m_mode_[s_vref] != 0
      || (m_xdp_ && m_mode_[s_dpband] != 0))
  {
    return fail(
        "the load-flow point sits on a P order, DC voltage reference or DC "
        "voltage band limit");
  }
  // the steady state is exact: check it (a wrong initial point is never
  // started silently)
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
