// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      cmpldw_dae.cpp
 * @brief     WECC composite load model CMPLDW
 * @date      2026-12-08
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 */

#include <algorithm>
#include <array>
#include <cmath>
#include <format>
#include <numbers>
#include <utility>

#include <gtopt_stability/models/bus_frequency_dae.hpp>
#include <gtopt_stability/models/cmpldw_dae.hpp>

namespace gtopt::stab
{

namespace
{

/// tan(acos(|pf|)) with the sign of pf (pf < 0: leading).
double cmp_tan_pf(double pf)
{
  const double a = std::clamp(std::abs(pf), 1e-6, 1.0);
  const double q = std::tan(std::acos(a));
  return pf < 0.0 ? -q : q;
}

/// 4 × 4 linear solve (Gaussian elimination with partial pivoting).
bool cmp_solve4(std::array<std::array<double, 4>, 4> a,
                std::array<double, 4>& b)
{
  for (std::size_t c = 0; c < 4; ++c) {
    std::size_t piv = c;
    for (std::size_t r = c + 1; r < 4; ++r) {
      if (std::abs(a[r][c]) > std::abs(a[piv][c])) {
        piv = r;
      }
    }
    if (std::abs(a[piv][c]) < 1e-300) {
      return false;
    }
    std::swap(a[c], a[piv]);
    std::swap(b[c], b[piv]);
    for (std::size_t r = c + 1; r < 4; ++r) {
      const double f = a[r][c] / a[c][c];
      for (std::size_t k = c; k < 4; ++k) {
        a[r][k] -= f * a[c][k];
      }
      b[r] -= f * b[c];
    }
  }
  for (std::size_t c = 4; c-- > 0;) {
    double s = b[c];
    for (std::size_t k = c + 1; k < 4; ++k) {
      s -= a[c][k] * b[k];
    }
    b[c] = s / a[c][c];
  }
  return true;
}

constexpr double k_jumper = 1e-4;  ///< omitted transformer / feeder [p.u.]

}  // namespace

std::expected<void, std::string> check_cmpldw(const Cmpldw& p)
{
  for (const auto& [n, v] : {std::pair {"mtpa", p.mtpa},
                             std::pair {"mtpb", p.mtpb},
                             std::pair {"mtpc", p.mtpc}})
  {
    if (v && *v != 3) {
      return std::unexpected(
          std::format("{} = {}: only the three-phase motor (3) is modelled "
                      "in motors A, B, C",
                      n,
                      *v));
    }
  }
  if (p.mtpd && *p.mtpd != 1) {
    return std::unexpected(std::format(
        "mtpd = {}: only the single-phase A/C model (1) is modelled in motor "
        "D",
        *p.mtpd));
  }
  for (const auto& [n, v] : {std::pair {"fma", p.fma},
                             std::pair {"fmb", p.fmb},
                             std::pair {"fmc", p.fmc},
                             std::pair {"fmd", p.fmd},
                             std::pair {"fel", p.fel}})
  {
    if (!(v >= 0.0)) {
      return std::unexpected(std::format("{} = {} must be >= 0", n, v));
    }
  }
  const std::array<std::pair<double, double>, 4> lf {{
      {p.fma, p.lfma},
      {p.fmb, p.lfmb},
      {p.fmc, p.lfmc},
      {p.fmd, p.lfmd},
  }};
  for (std::size_t k = 0; k < lf.size(); ++k) {
    if (lf[k].first > 0.0 && !(lf[k].second > 0.0)) {
      return std::unexpected(
          std::format("motor {}: the loading factor must be > 0",
                      static_cast<char>('A' + k)));
    }
  }
  if (p.fmd > 0.0 && p.rstall <= 0.0 && p.xstall <= 0.0) {
    return std::unexpected(
        std::string {"motor D: rstall + j·xstall must not be 0"});
  }
  return {};
}

CmpldwDae::CmpldwDae(const DaeContext& ctx,
                     Cmpldw p,
                     std::string name,
                     int bus,
                     Complex s0,
                     const BusFrequencyDae* meter)
    : AdDevice(ctx)
    , m_p_(std::move(p))
    , m_name_(std::move(name))
    , m_bus_index_(bus)
    , m_s0_(s0)
    , m_meter_(meter)
{
  m_tt_ = m_p_.t_track.value_or(1e-4);
  const auto& q = m_p_;
  const double sum = q.fma + q.fmb + q.fmc + q.fmd + q.fel;
  const double norm = sum > 1.0 ? 1.0 / sum : 1.0;
  m_fs_ = sum > 1.0 ? 0.0 : 1.0 - sum;
  m_fd_ = q.fmd * norm;
  m_fel_ = q.fel * norm;
  const std::array<double, 3> share {q.fma * norm, q.fmb * norm, q.fmc * norm};
  const auto set_motor = [&](Motor& mo,
                             double sh,
                             double rs,
                             double ls,
                             double lp,
                             double lpp,
                             double tpo,
                             double tppo,
                             double h,
                             double etrq,
                             std::array<double, 2> vtr,
                             std::array<double, 2> ttr,
                             std::array<double, 2> ftr)
  {
    mo.share = sh;
    mo.on = sh > 0.0;
    mo.single = lpp >= lp || tppo <= 0.0;
    mo.ra = rs;
    mo.x0 = ls;
    mo.xp = lp;
    mo.xpp = mo.single ? lp : lpp;
    mo.tp = tpo;
    mo.tpp = tppo;
    mo.h = h;
    mo.etrq = etrq;
    mo.vtr = vtr;
    mo.ttr = ttr;
    mo.ftr = ftr;
  };
  set_motor(m_mot_[0],
            share[0],
            q.rsa,
            q.lsa,
            q.lpa,
            q.lppa,
            q.tpoa,
            q.tppoa,
            q.ha,
            q.etrqa,
            {q.vtr1a, q.vtr2a},
            {q.ttr1a, q.ttr2a},
            {q.ftr1a, q.ftr2a});
  set_motor(m_mot_[1],
            share[1],
            q.rsb,
            q.lsb,
            q.lpb,
            q.lppb,
            q.tpob,
            q.tppob,
            q.hb,
            q.etrqb,
            {q.vtr1b, q.vtr2b},
            {q.ttr1b, q.ttr2b},
            {q.ftr1b, q.ftr2b});
  set_motor(m_mot_[2],
            share[2],
            q.rsc,
            q.lsc,
            q.lpc,
            q.lppc,
            q.tpoc,
            q.tppoc,
            q.hc,
            q.etrqc,
            {q.vtr1c, q.vtr2c},
            {q.ttr1c, q.ttr2c},
            {q.ftr1c, q.ftr2c});
  const Complex y = 1.0 / Complex {q.rstall, q.xstall};
  m_gst_ = y.real();
  m_bst_ = y.imag();
}

void CmpldwDae::declare(DaeProblem& problem)
{
  const auto& q = m_p_;
  const auto var = [&](std::string_view n, bool diff)
  {
    (void)own_var(problem,
                  std::format("{}.{}", m_name_, n),
                  diff ? VarKind::differential : VarKind::algebraic);
  };
  var("vlr", false);
  var("vli", false);
  var("vfr", false);
  var("vfi", false);
  for (std::size_t j = 0; j < 3; ++j) {
    const auto& mo = m_mot_[j];
    const char c = static_cast<char>('a' + j);
    var(std::format("m{}.e1r", c), mo.on);
    var(std::format("m{}.e1i", c), mo.on);
    var(std::format("m{}.e2r", c), mo.on && !mo.single);
    var(std::format("m{}.e2i", c), mo.on && !mo.single);
    var(std::format("m{}.s", c), mo.on);
  }
  for (std::size_t j = 0; j < 3; ++j) {
    const char c = static_cast<char>('a' + j);
    var(std::format("m{}.tuv1", c), m_mot_[j].on);
    var(std::format("m{}.tuv2", c), m_mot_[j].on);
  }
  const bool el = m_fel_ > 0.0;
  const bool d = m_fd_ > 0.0;
  var("el.vmin", el);
  var("md.vm", d && q.tv > 0.0);
  var("md.tuv1", d);
  var("md.tuv2", d);
  var("md.tstall", d);
  var("md.trst", d);
  var("md.vmin", d);
  var("md.tha", d && q.tth > 0.0);
  var("md.thb", d && q.tth > 0.0);
  var("md.thmaxa", d);
  var("md.thmaxb", d);
  var("p", false);
  var("q", false);
  var("vls", false);
  var("vld", false);
  var("pd", false);
  var("qd", false);
  std::vector<VarIdx> extra;
  if (m_meter_ != nullptr) {
    extra.push_back(m_meter_->var_x());
  }
  finish_inputs(m_bus_index_, extra);
}

std::pair<double, double> CmpldwDae::motor_d_law(double v, bool stalled) const
{
  if (stalled || v < m_vbrk_) {
    return {m_gst_ * v * v, -m_bst_ * v * v};
  }
  if (v > 0.86) {
    return {m_pod_, m_qpod_ + (6.0 * (v - 0.86) * (v - 0.86))};
  }
  return {m_pod_ + (12.0 * std::pow(0.86 - v, 3.2)),
          m_qpod_ + (11.0 * std::pow(0.86 - v, 2.5))};
}

template<class T>
void CmpldwDae::eval(double /*t*/,
                     std::span<const T> u,
                     Modes<T>& m,
                     AdOut<T>& out) const
{
  using std::atan2;
  using std::pow;
  using std::sqrt;
  const auto& q = m_p_;
  const double wb = m_ctx_.omega_b();
  const auto vb = bus_input();
  const Cx<T> vs {u[vb], u[vb + 1]};
  const Cx<T> vl {u[k_vlr], u[k_vli]};
  const Cx<T> vf {u[k_vfr], u[k_vfi]};
  const T vfm = sqrt(abs2(vf));
  const T& vm = u[k_vm];
  const double scale = std::max(m_scale_, 0.0);
  const T zero {0.0};
  const T one {1.0};

  // measured frequency deviation of the system bus [p.u.]
  T df {0.0};
  if (m_meter_ != nullptr) {
    const T th = atan2(vs.im, vs.re);
    const T& x = u[vb + 2];
    const double tau = 2.0 * std::numbers::pi;
    const double shift = tau * std::round((value_of(th) - value_of(x)) / tau);
    df = (th - x - shift) / (m_meter_->tf() * wb);
  }
  const auto timer = [&](bool active, const T& tau)
  { return active ? one : zero - (tau / m_treset_); };

  // ---- event switches (fixed order: see enum Switch) ----------------
  std::array<std::array<bool, 2>, 3> uvc {};
  for (std::size_t j = 0; j < 3; ++j) {
    const auto& mo = m_mot_[j];
    for (std::size_t s = 0; s < 2; ++s) {
      uvc[j][s] = m.sw(T {mo.vtr[s]} - vfm);
    }
    for (std::size_t s = 0; s < 2; ++s) {
      (void)m.sw(u[k_uv0 + (2 * j) + s] - mo.ttr[s]);
    }
  }
  const bool d_uv1 = m.sw(T {q.vtr1d} - vm);
  const bool d_uv2 = m.sw(T {q.vtr2d} - vm);
  (void)m.sw(u[k_tuv1] - q.ttr1d);
  (void)m.sw(u[k_tuv2] - q.ttr2d);
  const bool d_low = m.sw(T {q.vstall} - vm);
  (void)m.sw(u[k_tstall] - std::abs(q.tstall));
  const bool d_rst = m.sw(vm - q.vrst);
  (void)m.sw(u[k_trst] - q.trst);

  Cx<T> isum {zero, zero};
  T bweight = zero;

  // ---- three-phase motors A, B, C ------------------------------------
  for (std::size_t j = 0; j < 3; ++j) {
    const auto& mo = m_mot_[j];
    const std::size_t o = k_m0 + (5 * j);
    const std::size_t ot = k_uv0 + (2 * j);
    if (!mo.on) {
      for (std::size_t k = 0; k < 5; ++k) {
        out.f[o + k] = u[o + k];
      }
      out.f[ot] = u[ot];
      out.f[ot + 1] = u[ot + 1];
      continue;
    }
    const Cx<T> e1 {u[o], u[o + 1]};
    const Cx<T> e2 {u[o + 2], u[o + 3]};
    const T& s = u[o + 4];
    const Cx<T> i = (vf - e2) / Cx<T> {T {mo.ra}, T {mo.xpp}};
    const double c1 = mo.x0 - mo.xp;
    const Cx<T> a {e1.re + (c1 * i.im), e1.im - (c1 * i.re)};
    const T ws = wb * s;
    out.f[o] = zero - ((ws * e1.im) - (a.re / mo.tp));
    out.f[o + 1] = zero - ((zero - (ws * e1.re)) - (a.im / mo.tp));
    if (mo.single) {
      out.f[o + 2] = e2.re - e1.re;
      out.f[o + 3] = e2.im - e1.im;
    } else {
      const double c2 = mo.xp - mo.xpp;
      const Cx<T> b {e1.re - e2.re - (c2 * i.im), e1.im - e2.im + (c2 * i.re)};
      out.f[o + 2] = zero - ((ws * e2.im) - (a.re / mo.tp) + (b.re / mo.tpp));
      out.f[o + 3] =
          zero - ((zero - (ws * e2.re)) - (a.im / mo.tp) + (b.im / mo.tpp));
    }
    const T te = (e2.re * i.re) + (e2.im * i.im);
    const T w = one - s;
    T tm {mo.tm0};
    if (mo.etrq != 0.0) {
      tm = value_of(w) > 1e-9 ? mo.tm0 * pow(w, mo.etrq) : zero;
    }
    const T ds = m.nw_rate_hi((tm - te) / (2.0 * mo.h), s, one, m_tt_);
    out.f[o + 4] = zero - ds;
    double fuv = 1.0;
    for (std::size_t st = 0; st < 2; ++st) {
      const bool tr = mo.trip[st];
      out.f[ot + st] = zero - timer(uvc[j][st] && !tr, u[ot + st]);
      fuv -= tr ? mo.ftr[st] : 0.0;
    }
    fuv = std::max(fuv, 0.0);
    isum = isum + (i * T {mo.mb * fuv * scale});
    bweight = bweight + (mo.share * fuv);
  }

  // ---- motor D: single-phase A/C -------------------------------------
  Cx<T> sd {zero, zero};
  if (m_fd_ > 0.0) {
    out.f[k_vm] = q.tv > 0.0 ? (vm - vfm) / q.tv : vm - vfm;
    const bool hi = m.sw(vfm - 0.86);
    const bool mid = m.sw(vfm - m_vbrk_);
    const T v2 = vfm * vfm;
    const Cx<T> sst {m_gst_ * v2, zero - (m_bst_ * v2)};
    const T heat_st = ((m_gst_ * m_gst_) + (m_bst_ * m_bst_)) * v2 * q.rstall;
    Cx<T> srun = sst;
    T heat_run = heat_st;
    if (hi || mid) {
      const T dv = T {0.86} - vfm;
      if (hi) {
        srun = {T {m_pod_}, m_qpod_ + (6.0 * dv * dv)};
      } else {
        // a Newton iterate past 0.86 in this mode: no root of a
        // negative number (the law is continuous there)
        srun = {T {m_pod_}, T {m_qpod_}};
        if (value_of(dv) > 0.0) {
          srun = {m_pod_ + (12.0 * pow(dv, 3.2)),
                  m_qpod_ + (11.0 * pow(dv, 2.5))};
        }
      }
      srun = {srun.re * (one + df), srun.im * (one - (3.3 * df))};
      heat_run = ((srun.re * srun.re) + (srun.im * srun.im)) / v2 * q.rstall;
    }
    const Cx<T> sa = m_stall_a_ ? sst : srun;
    const Cx<T> sb = m_stall_b_ ? sst : srun;
    const T heat_a = m_stall_a_ ? heat_st : heat_run;
    const T heat_b = m_stall_b_ ? heat_st : heat_run;
    // thermal relays
    const auto thermal = [&](const T& heat, std::size_t kth, std::size_t kmx)
    {
      const T& th = u[kth];
      const T& mx = u[kmx];
      out.f[kth] = q.tth > 0.0 ? (th - heat) / q.tth : th - heat;
      const bool up = m.sw(th - mx);
      out.f[kmx] = zero - (up ? (th - mx) / m_tt_ : zero);
      if (!(q.th2t > q.th1t)) {
        return one;
      }
      return one - m.clip((mx - q.th1t) / (q.th2t - q.th1t), zero, one);
    };
    const T fth_a = thermal(heat_a, k_tha, k_thmax_a);
    const T fth_b = thermal(heat_b, k_thb, k_thmax_b);
    // contactor
    const T& vmin_cx = u[k_vmin_c];
    const bool down = m.sw(vmin_cx - vm);
    out.f[k_vmin_c] = zero - (down ? (vm - vmin_cx) / m_tt_ : zero);
    const T vmin_c = down ? vm : vmin_cx;
    T fcn = one;
    if (q.vc1off > q.vc2off) {
      const T foff =
          m.clip((vmin_c - q.vc2off) / (q.vc1off - q.vc2off), zero, one);
      T fon = zero;
      if (q.vc1on > q.vc2on) {
        fon = m.clip((vm - q.vc2on) / (q.vc1on - q.vc2on), zero, one);
      }
      fcn = m.sw(fon - foff) ? fon : foff;
    }
    // UV relay, stall and restart timers
    out.f[k_tuv1] = zero - timer(d_uv1 && !m_uvd_, u[k_tuv1]);
    out.f[k_tuv2] = zero - timer(d_uv2 && !m_uvd_, u[k_tuv2]);
    const bool can_stall = !m_stall_a_ || (q.frst > 0.0 && !m_stall_b_);
    out.f[k_tstall] = zero - timer(d_low && can_stall, u[k_tstall]);
    out.f[k_trst] =
        zero - timer(d_rst && m_stall_b_ && q.frst > 0.0, u[k_trst]);
    const double fuv = 1.0 - (m_uvd_ ? q.fuvr : 0.0);
    const T wa = (1.0 - q.frst) * fth_a;
    const T wbp = q.frst * fth_b;
    const T k = fcn * (m_mbd_ * fuv * scale);
    sd = {k * ((wa * sa.re) + (wbp * sb.re)),
          k * ((wa * sa.im) + (wbp * sb.im))};
    isum = isum + conj(sd / vf);
    bweight = bweight + (m_fd_ * fuv * fcn * (wa + wbp));
  } else {
    for (const auto k : {k_vm,
                         k_tuv1,
                         k_tuv2,
                         k_tstall,
                         k_trst,
                         k_vmin_c,
                         k_tha,
                         k_thb,
                         k_thmax_a,
                         k_thmax_b})
    {
      out.f[k] = u[k];
    }
  }

  // ---- electronic load -----------------------------------------------
  if (m_fel_ > 0.0) {
    // the tracked minimum: the state follows a falling voltage with
    // t_track; the law reads min(state, Vfar) so that a voltage step is
    // seen at once (an algebraic re-initialisation keeps the state)
    const T& vmin_x = u[k_vmin_el];
    const bool down = m.sw(vmin_x - vfm);
    out.f[k_vmin_el] = zero - (down ? (vfm - vmin_x) / m_tt_ : zero);
    const T vmin = down ? vfm : vmin_x;
    T fv = one;
    if (q.vd1 > q.vd2) {
      const T vme = m.max_lo(vmin, T {q.vd2});
      const bool full = m.sw(vme - q.vd1);
      const T vcap = m.min_hi(vfm, T {q.vd1});
      const bool below = m.sw(T {q.vd2} - vfm);
      if (below) {
        fv = zero;
      } else if (!full) {
        fv = ((vme - q.vd2) + (q.frcel * (vcap - vme))) / (q.vd1 - q.vd2);
      }
    }
    const Cx<T> sel {fv * (m_pe10_ * scale), fv * (m_qe10_ * scale)};
    isum = isum + conj(sel / vf);
    bweight = bweight + (m_fel_ * fv);
  } else {
    out.f[k_vmin_el] = u[k_vmin_el];
  }

  // ---- static load ----------------------------------------------------
  if (m_fs_ > 0.0) {
    constexpr double vlow = 0.5;
    const bool low = m.sw(T {vlow} - vfm);
    const auto term = [&](double c, double e) -> T
    {
      if (c == 0.0) {
        return zero;
      }
      if (low) {
        return c * std::pow(vlow, e) * (vfm / vlow) * (vfm / vlow);
      }
      return e == 0.0 ? T {c} : c * pow(vfm, e);
    };
    const T fp = term(q.p1c, q.p1e) + term(q.p2c, q.p2e)
        + term(1.0 - q.p1c - q.p2c, 0.0);
    const T fq = term(q.q1c, q.q1e) + term(q.q2c, q.q2e)
        + term(1.0 - q.q1c - q.q2c, 0.0);
    const Cx<T> sst {fp * (one + (q.pfrq * df)) * (m_pso_ * scale),
                     fq * (one + (q.qfrq * df)) * (m_qso_ * scale)};
    isum = isum + conj(sst / vf);
    bweight = bweight + m_fs_;
  }

  // ---- substation and feeder -----------------------------------------
  const T bf = bweight * (m_bf_ * scale);
  const Complex zf = m_zf_ / std::max(scale, 1e-6);
  const Cx<T> zfc {T {zf.real()}, T {zf.imag()}};
  const Cx<T> it = ((vs * T {1.0 / m_a_}) - vl) / Cx<T> {zero, T {m_xt_}};
  const Cx<T> ifd = (vl - vf) / zfc;
  const T bl = m_bss_ + (m_fb_ * bf);
  const T bfar = (1.0 - m_fb_) * bf;
  const Cx<T> lv = it - Cx<T> {zero - (bl * vl.im), bl * vl.re} - ifd;
  const Cx<T> far = ifd - Cx<T> {zero - (bfar * vf.im), bfar * vf.re} - isum;
  // the reactive part of each current balance in the row of the real
  // part of its voltage (and the other way round): the transformer and
  // feeder reactances then sit on the diagonal, which the gtopt-lu's
  // static pivot order needs (the real-part rows' diagonal is only the
  // small conductance)
  out.f[k_vlr] = lv.im;
  out.f[k_vli] = lv.re;
  out.f[k_vfr] = far.im;
  out.f[k_vfi] = far.re;
  const Cx<T> ihs = it * T {1.0 / m_a_};
  const Cx<T> s = vs * conj(ihs);
  out.f[k_p] = u[k_p] - s.re;
  out.f[k_q] = u[k_q] - s.im;
  out.f[k_vls] = u[k_vls] - sqrt(abs2(vl));
  out.f[k_vld] = u[k_vld] - vfm;
  out.f[k_pd] = u[k_pd] - sd.re;
  out.f[k_qd] = u[k_qd] - sd.im;
  out.i = Cx<T> {zero - ihs.re, zero - ihs.im};
}

Complex CmpldwDae::current(std::span<const double> z) const
{
  return -injection(0.0, z);
}

Complex CmpldwDae::motor_z(const Motor& mo, double s) const
{
  const double wb = m_ctx_.omega_b();
  const Complex j {0.0, 1.0};
  Complex z = Complex {mo.ra, mo.xpp}
      + (j * (mo.x0 - mo.xp) / (1.0 + (j * wb * s * mo.tp)));
  if (!mo.single) {
    z += j * (mo.xp - mo.xpp) / (1.0 + (j * wb * s * mo.tpp));
  }
  return z;
}

std::expected<Complex, std::string> CmpldwDae::compose(double vf, double pload)
{
  const auto& q = m_p_;
  if (!(vf > 0.0) || !(pload > 0.0)) {
    return std::unexpected(std::string {"no far-end voltage or load"});
  }
  m_pload_ = pload;
  Complex total {};
  for (std::size_t j = 0; j < 3; ++j) {
    auto& mo = m_mot_[j];
    if (!mo.on) {
      continue;
    }
    const std::array<double, 3> lfm {q.lfma, q.lfmb, q.lfmc};
    const double ptarget = lfm[j];
    mo.mb = mo.share * pload / ptarget;
    const auto pm = [&](double s)
    {
      const Complex z = motor_z(mo, s);
      return vf * vf * z.real() / std::norm(z);
    };
    // the first maximum of P(s) (the breakdown slip)
    double s_pk = 1.0;
    double p_pk = pm(1.0);
    double prev = pm(1e-6);
    for (int k = 1; k <= 4000; ++k) {
      const double s = 1e-6 * std::pow(1e6, k / 4000.0);
      const double ps = pm(s);
      if (ps < prev) {
        s_pk = 1e-6 * std::pow(1e6, (k - 1) / 4000.0);
        p_pk = prev;
        break;
      }
      prev = ps;
      p_pk = ps;
      s_pk = s;
    }
    if (ptarget > p_pk) {
      return std::unexpected(std::format(
          "motor {} cannot carry its load ({:.3f} p.u.) at the far-end "
          "voltage {:.4f} p.u. (breakdown {:.3f} p.u.)",
          static_cast<char>('A' + j),
          ptarget,
          vf,
          p_pk));
    }
    double lo = 0.0;
    double hi = s_pk;
    for (int it = 0; it < 200; ++it) {
      const double mid = 0.5 * (lo + hi);
      (pm(mid) < ptarget ? lo : hi) = mid;
    }
    mo.s0 = 0.5 * (lo + hi);
    const Complex z = motor_z(mo, mo.s0);
    const Complex i = Complex {vf, 0.0} / z;
    const Complex e2 = Complex {vf, 0.0} - (Complex {mo.ra, mo.xpp} * i);
    const double te = (e2 * std::conj(i)).real();
    const double w0 = 1.0 - mo.s0;
    mo.tm0 = mo.etrq != 0.0 ? te / std::pow(w0, mo.etrq) : te;
    total += Complex {vf * vf, 0.0} / std::conj(z) * mo.mb;
  }
  if (m_fd_ > 0.0) {
    m_mbd_ = m_fd_ * pload / q.lfmd;
    m_pod_ = q.lfmd;
    if (vf < 0.86) {
      m_pod_ = q.lfmd - (12.0 * std::pow(0.86 - vf, 3.2));
    }
    m_qpod_ = (m_pod_ * cmp_tan_pf(q.comppf)) - (6.0 * 0.14 * 0.14);
    // V'stall: G·V² = Po + 12·(0.86 − V)^3.2 (bisection, increasing)
    const auto h = [&](double v)
    { return (m_gst_ * v * v) - (m_pod_ + (12.0 * std::pow(0.86 - v, 3.2))); };
    if (h(0.86) < 0.0) {
      m_vbrk_ = 0.86;
    } else {
      double lo = 0.0;
      double hi = 0.86;
      for (int it = 0; it < 100; ++it) {
        const double mid = 0.5 * (lo + hi);
        (h(mid) < 0.0 ? lo : hi) = mid;
      }
      m_vbrk_ = 0.5 * (lo + hi);
    }
    if (vf <= m_vbrk_) {
      return std::unexpected(std::format(
          "motor D: far-end voltage {:.4f} p.u. is below V'stall {:.4f}",
          vf,
          m_vbrk_));
    }
    const auto [pd, qd] = motor_d_law(vf, /*stalled=*/false);
    m_heat0_ = ((pd * pd) + (qd * qd)) / (vf * vf) * q.rstall;
    total += Complex {pd, qd} * m_mbd_;
  }
  if (m_fel_ > 0.0) {
    double fv = 1.0;
    if (q.vd1 > q.vd2 && vf < q.vd1) {
      if (vf <= q.vd2) {
        return std::unexpected(std::format(
            "electronic load: far-end voltage {:.4f} p.u. below vd2", vf));
      }
      fv = (vf - q.vd2) / (q.vd1 - q.vd2);
    }
    m_pe10_ = m_fel_ * pload / fv;
    m_qe10_ = m_pe10_ * cmp_tan_pf(q.pfel);
    total += Complex {m_pe10_, m_qe10_} * fv;
  }
  if (m_fs_ > 0.0) {
    const double fp = (q.p1c * std::pow(vf, q.p1e))
        + (q.p2c * std::pow(vf, q.p2e)) + (1.0 - q.p1c - q.p2c);
    const double fq = (q.q1c * std::pow(vf, q.q1e))
        + (q.q2c * std::pow(vf, q.q2e)) + (1.0 - q.q1c - q.q2c);
    m_pso_ = m_fs_ * pload / fp;
    m_qso_ = m_pso_ * cmp_tan_pf(q.pfs);
    total += Complex {m_pso_ * fp, m_qso_ * fq};
  }
  return total;
}

std::pair<Complex, Complex> CmpldwDae::backward(Complex vf,
                                                Complex scomp,
                                                double bf) const
{
  const Complex j {0.0, 1.0};
  const Complex icomp = std::conj(scomp / vf);
  const Complex ifd = icomp + (j * (1.0 - m_fb_) * bf * vf);
  const Complex vl = vf + (m_zf_ * ifd);
  const Complex it = ifd + (j * (m_bss_ + (m_fb_ * bf)) * vl);
  const Complex vs = m_a_ * (vl + (j * m_xt_ * it));
  return {vs, vs * std::conj(it / m_a_)};
}

std::expected<void, std::string> CmpldwDae::solve_init(Complex vs)
{
  const auto& q = m_p_;
  const double sb = m_ctx_.s_base;
  const double p_mw = m_s0_.real() * sb;
  double mva = 0.0;
  const double given = q.mva.value_or(0.0);
  if (given > 0.0) {
    mva = given;
  } else {
    mva = p_mw / (given < 0.0 ? -given : 0.8);
  }
  m_mva_ = mva / sb;
  m_xt_ = q.xxf > 0.0 ? q.xxf / m_mva_ : k_jumper;
  m_bss_ = q.bss * m_mva_;
  m_zf_ = Complex {q.rfdr, q.xfdr > 0.0 ? q.xfdr : 0.0} / m_mva_;
  if (!(q.xfdr > 0.0)) {
    m_zf_ = Complex {m_zf_.real(), k_jumper};
  }
  m_fb_ = q.fb;
  const double fixed = q.xxf > 0.0 ? q.tfixhs / q.tfixls : 1.0;
  double n = 1.0;
  const bool ltc = q.ltc.value_or(0) != 0 && q.xxf > 0.0;
  std::array<double, 4> x {vs.real(), vs.imag(), 0.0, m_s0_.real()};
  for (int pass = 0; pass < 40; ++pass) {
    m_a_ = fixed * n;
    const auto resid = [&](const std::array<double, 4>& y)
        -> std::expected<std::array<double, 4>, std::string>
    {
      const Complex vf {y[0], y[1]};
      auto sc = compose(std::abs(vf), y[3]);
      if (!sc) {
        return std::unexpected(sc.error());
      }
      const auto [vsc, ssys] = backward(vf, *sc, y[2]);
      return std::array<double, 4> {
          vsc.real() - vs.real(),
          vsc.imag() - vs.imag(),
          ssys.real() - m_s0_.real(),
          ssys.imag() - m_s0_.imag(),
      };
    };
    auto r = resid(x);
    if (!r) {
      return std::unexpected(r.error());
    }
    bool ok = false;
    for (int it = 0; it < 60; ++it) {
      double nr = 0.0;
      for (const double v : *r) {
        nr = std::max(nr, std::abs(v));
      }
      if (nr < 1e-12) {
        ok = true;
        break;
      }
      std::array<std::array<double, 4>, 4> jm {};
      for (std::size_t c = 0; c < 4; ++c) {
        auto y = x;
        const double h = 1e-7 * std::max(1.0, std::abs(x[c]));
        y[c] += h;
        const auto ry = resid(y);
        if (!ry) {
          return std::unexpected(ry.error());
        }
        for (std::size_t k = 0; k < 4; ++k) {
          jm[k][c] = ((*ry)[k] - (*r)[k]) / h;
        }
      }
      std::array<double, 4> dx {};
      for (std::size_t k = 0; k < 4; ++k) {
        dx[k] = -(*r)[k];
      }
      if (!cmp_solve4(jm, dx)) {
        return std::unexpected(
            std::string {"cmpldw initialisation: singular Jacobian"});
      }
      double lam = 1.0;
      bool stepped = false;
      for (int ls = 0; ls < 30; ++ls) {
        auto y = x;
        for (std::size_t k = 0; k < 4; ++k) {
          y[k] += lam * dx[k];
        }
        auto ry = resid(y);
        if (ry) {
          double ny = 0.0;
          for (const double v : *ry) {
            ny = std::max(ny, std::abs(v));
          }
          if (ny < nr || ny < 1e-12) {
            x = y;
            r = std::move(ry);
            stepped = true;
            break;
          }
        }
        lam *= 0.5;
      }
      if (!stepped) {
        break;
      }
    }
    if (!ok) {
      return std::unexpected(std::format(
          "cmpldw '{}': the initialisation (far-end voltage, feeder "
          "compensation, far-end P) does not converge",
          m_name_));
    }
    m_bf_ = x[2];
    m_pload_ = x[3];
    m_vf0_ = Complex {x[0], x[1]};
    {  // the final constants and the low-side voltage
      const Complex j {0.0, 1.0};
      const auto sc = compose(std::abs(m_vf0_), m_pload_);
      const Complex icomp = std::conj(sc.value_or(Complex {}) / m_vf0_);
      const Complex ifd = icomp + (j * (1.0 - m_fb_) * m_bf_ * m_vf0_);
      m_vl0_ = m_vf0_ + (m_zf_ * ifd);
    }
    if (!ltc) {
      break;
    }
    // the LTC: the regulated low-side voltage inside [vmin, vmax]
    const Complex j {0.0, 1.0};
    const Complex it = (vs / m_a_ - m_vl0_) / (j * m_xt_);  // into the low side
    const Complex zc =
        Complex {q.rcmp.value_or(0.0), q.xcmp.value_or(0.0)} / m_mva_;
    const double vreg = std::abs(m_vl0_ - (zc * it));
    if (vreg >= q.vmin && vreg <= q.vmax) {
      break;
    }
    const double mid = 0.5 * (q.vmin + q.vmax);
    double nn = n * vreg / mid;
    if (q.step > 0.0) {
      nn = 1.0 + (std::round((nn - 1.0) / q.step) * q.step);
    }
    nn = std::clamp(nn, q.tmin, q.tmax);
    if (std::abs(nn - n) < 1e-12) {
      break;
    }
    n = nn;
  }
  return {};
}

std::expected<void, std::string> CmpldwDae::initialize(std::span<double> z)
{
  const auto& q = m_p_;
  if (auto c = check_cmpldw(q); !c) {
    return std::unexpected(std::format("cmpldw '{}': {}", m_name_, c.error()));
  }
  if (!(m_s0_.real() > 0.0)) {
    return std::unexpected(std::format(
        "cmpldw '{}': the demand has no active power to compose", m_name_));
  }
  const auto vs = DaeContext::voltage(z, m_ctx_.bus_vars(m_bus_index_));
  if (auto r = solve_init(vs); !r) {
    return std::unexpected(std::format("cmpldw '{}': {}", m_name_, r.error()));
  }
  m_uvd_ = false;
  m_stall_a_ = false;
  m_stall_b_ = false;
  for (auto& mo : m_mot_) {
    mo.trip = {};
  }
  const auto own_vars = own();
  const auto set = [&](std::size_t k, double v) { at(z, own_vars[k]) = v; };
  for (std::size_t k = 0; k < k_num_vars; ++k) {
    set(k, 0.0);
  }
  set(k_vlr, m_vl0_.real());
  set(k_vli, m_vl0_.imag());
  set(k_vfr, m_vf0_.real());
  set(k_vfi, m_vf0_.imag());
  const double vfm = std::abs(m_vf0_);
  const double wb = m_ctx_.omega_b();
  const Complex j {0.0, 1.0};
  for (std::size_t m = 0; m < 3; ++m) {
    const auto& mo = m_mot_[m];
    if (!mo.on) {
      continue;
    }
    const Complex i = m_vf0_ / motor_z(mo, mo.s0);
    const Complex e2 = m_vf0_ - (Complex {mo.ra, mo.xpp} * i);
    const Complex e1 = mo.single
        ? e2
        : j * (mo.x0 - mo.xp) * i / (1.0 + (j * wb * mo.s0 * mo.tp));
    const std::size_t o = k_m0 + (5 * m);
    set(o, e1.real());
    set(o + 1, e1.imag());
    set(o + 2, e2.real());
    set(o + 3, e2.imag());
    set(o + 4, mo.s0);
  }
  set(k_vmin_el, vfm);
  set(k_vm, vfm);
  set(k_vmin_c, vfm);
  set(k_tha, m_heat0_);
  set(k_thb, m_heat0_);
  set(k_thmax_a, m_heat0_);
  set(k_thmax_b, m_heat0_);
  if (!(m_fd_ > 0.0)) {
    for (const auto k : {k_vm, k_vmin_c, k_tha, k_thb, k_thmax_a, k_thmax_b}) {
      set(k, 0.0);
    }
  }
  if (!(m_fel_ > 0.0)) {
    set(k_vmin_el, 0.0);
  }
  // nested switches (a limit that depends on another mode): repeat
  // until the modes agree with the point
  for (int r = 0; r < 8 && update_modes(0.0, z); ++r) {}
  // outputs from the evaluation, then the steady-state check
  auto f = own_residual(0.0, z);
  for (const auto k : {k_p, k_q, k_vls, k_vld, k_pd, k_qd}) {
    set(k, at(z, own_vars[k]) - f[k]);
  }
  // nested switches (a limit that depends on another mode): repeat
  // until the modes agree with the point
  for (int r = 0; r < 8 && update_modes(0.0, z); ++r) {}
  f = own_residual(0.0, z);
  for (std::size_t k = 0; k < f.size(); ++k) {
    if (std::abs(f[k]) > 1e-8) {
      return std::unexpected(
          std::format("cmpldw '{}': not in steady state at t = 0 (row {} "
                      "residual {:.3e})",
                      m_name_,
                      k,
                      f[k]));
    }
  }
  return {};
}

bool CmpldwDae::on_root(int k, double t, std::span<double> z)
{
  (void)AdDevice::on_root(k, t, z);
  if (k < 0 || k >= k_num_event_sw) {
    return true;
  }
  const auto ku = static_cast<std::size_t>(k);
  if (!mode(ku)) {
    return true;  // a timer decaying, or a condition releasing
  }
  if (ku < 12) {
    const std::size_t j = ku / 4;
    const std::size_t r = ku % 4;
    if (r >= 2 && m_mot_[j].on) {
      m_mot_[j].trip[r - 2] = true;
    }
    return true;
  }
  if (m_fd_ > 0.0) {
    if (ku == k_sw_d_tuv1 || ku == k_sw_d_tuv2) {
      m_uvd_ = true;
    } else if (ku == k_sw_tstall) {
      m_stall_a_ = true;
      m_stall_b_ = m_p_.frst > 0.0;
    } else if (ku == k_sw_trst) {
      m_stall_b_ = false;
    }
  }
  return true;
}

bool CmpldwDae::settled() const
{
  for (std::size_t j = 0; j < 3; ++j) {
    for (std::size_t s = 0; s < 2; ++s) {
      if (m_mot_[j].on && mode((4 * j) + s) && !m_mot_[j].trip[s]) {
        return false;
      }
    }
  }
  if (m_fd_ > 0.0) {
    if ((mode(k_sw_d_uv1) || mode(k_sw_d_uv2)) && !m_uvd_) {
      return false;
    }
    const bool all_stalled = m_stall_a_ && (m_stall_b_ || m_p_.frst <= 0.0);
    if (mode(k_sw_stall) && !all_stalled) {
      return false;
    }
    if (mode(k_sw_rst) && m_stall_b_) {
      return false;
    }
  }
  return true;
}

// The eval equations are member templates defined here: an optimised
// build inlines their implicit instantiations into this file's callers
// and emits no out-of-line copy, so the AdDevice members instantiated in
// other files (residual, jacobian, roots, update_modes) did not link.
// Explicit instantiations for both scalar types (same fix as gfm_dae.cpp).
template void CmpldwDae::eval<double>(double,
                                      std::span<const double>,
                                      Modes<double>&,
                                      AdOut<double>&) const;
template void CmpldwDae::eval<Dual<48>>(double,
                                        std::span<const Dual<48>>,
                                        Modes<Dual<48>>&,
                                        AdOut<Dual<48>>&) const;

}  // namespace gtopt::stab
