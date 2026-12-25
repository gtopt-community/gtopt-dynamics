// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      regc_vs_dae.cpp
 * @brief     WECC REGC_B / REGC_C voltage-source converters
 * @date      2026-12-09
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 */

#include <algorithm>
#include <array>
#include <cmath>
#include <format>
#include <utility>

#include <gtopt_stability/models/regc_vs_dae.hpp>

namespace gtopt::stab
{

namespace
{

/// sqrt(x) for x >= 0 with a finite slope at x -> 0 (a limit that a
/// Newton iterate sees on both sides of its switch).
template<class T>
T regc_safe_sqrt(const T& x)
{
  using std::sqrt;
  constexpr double k_floor = 1e-8;
  if (value_of(x) > k_floor) {
    return sqrt(x);
  }
  const double r0 = std::sqrt(k_floor);
  return T {r0} + ((x - T {k_floor}) * (0.5 / r0));
}

/// A rate limit that never binds (one side of the Iq rate limits).
constexpr double k_regc_no_rate = 1e30;

}  // namespace

std::expected<bool, std::string> parse_regc_frame(const OptName& v)
{
  const auto s = v.value_or("terminal");
  if (s == "terminal") {
    return false;
  }
  if (s == "pll") {
    return true;
  }
  return std::unexpected(std::format("frame '{}' is not terminal | pll", s));
}

RegcVsParams regc_vs_params(const Regcb& p)
{
  return {
      .inner_loops = false,
      .pll = parse_regc_frame(p.frame).value_or(false),
      .rrpwr = p.rrpwr,
      .tg = p.tg,
      .tfltr = p.tfltr,
      .iqrmax = p.iqrmax,
      .iqrmin = p.iqrmin,
      .xe = p.xe,
      .re = p.re,
      .te = p.te,
      .rateflg = p.rateflg.value_or(1) != 0,
      .p_priority = p.dqflag.value_or(0) != 0,
      .imax = p.imax,
      .kppll = p.kppll.value_or(20.0),
      .kipll = p.kipll.value_or(200.0),
      .wmax = p.wmax.value_or(31.4159),
      .wmin = p.wmin.value_or(-31.4159),
      .vdip = p.vdip.value_or(0.1),
  };
}

RegcVsParams regc_vs_params(const Regcc& p)
{
  return {
      .inner_loops = true,
      .pll = true,
      .rrpwr = p.rrpwr,
      .tg = p.t_track.value_or(1e-3),
      .tfltr = p.tfltr,
      .iqrmax = p.iqrmax,
      .iqrmin = p.iqrmin,
      .xe = p.xe,
      .re = p.re,
      .te = p.te,
      .rateflg = p.rateflg.value_or(1) != 0,
      .p_priority = p.dqflag.value_or(0) != 0,
      .imax = p.imax,
      .kip = p.kip,
      .kii = p.kii,
      .kppll = p.kppll,
      .kipll = p.kipll,
      .wmax = p.wmax,
      .wmin = p.wmin,
      .vdip = p.vdip,
  };
}

RegcVsDae::RegcVsDae(const DaeContext& ctx,
                     std::string_view model,
                     RegcVsParams p,
                     std::string name,
                     int bus,
                     double mbase,
                     Complex s0)
    : AdDevice(ctx)
    , m_model_(model)
    , m_p_(p)
    , m_name_(std::move(name))
    , m_bus_index_(bus)
    , m_mbase_(mbase)
    , m_s0_(s0)
{
}

void RegcVsDae::declare(DaeProblem& problem)
{
  static constexpr std::array<std::pair<std::string_view, bool>, k_num_vars>
      k_vars {{
          {"vf", true},
          {"xp", true},
          {"xq", true},
          {"ed", true},
          {"eq", true},
          {"xpll", true},
          {"th", true},
          {"xip", true},
          {"xiq", true},
          {"ip", false},
          {"iq", false},
          {"p", false},
          {"q", false},
          {"ir", false},
          {"ii", false},
      }};
  for (const auto& [n, diff] : k_vars) {
    own_var(problem,
            std::format("{}.{}", m_name_, n),
            diff ? VarKind::differential : VarKind::algebraic);
  }
  finish_inputs(m_bus_index_);
}

template<class T>
void RegcVsDae::eval(double /*t*/,
                     std::span<const T> u,
                     Modes<T>& m,
                     AdOut<T>& out) const
{
  using std::cos;
  using std::sin;
  using std::sqrt;
  const auto& p = m_p_;
  const auto port = [&](Sink k) -> T
  {
    const auto i = m_port_[k];
    return i == k_npos || m_ports_at_init_ ? T {m_port0_[k]} : u[i];
  };
  const T ipcmd = port(k_sink_ipcmd);
  const T iqcmd = port(k_sink_iqcmd);
  const T blk = port(k_sink_block);

  const auto vb = bus_input();
  const Cx<T> v {u[vb], u[vb + 1]};
  const T vm = sqrt(abs2(v));
  const T& vf = u[k_vf];
  out.f[k_vf] = (vf - vm) / p.tfltr;

  // frame: the PLL angle, or the terminal voltage angle
  Cx<T> rot {};  // e^{−jθ}
  if (p.pll) {
    rot = {cos(u[k_th]), T {0.0} - sin(u[k_th])};
  } else {
    const T vmg = value_of(vm) > 1e-6 ? vm : T {1e-6};
    rot = {v.re / vmg, T {0.0} - (v.im / vmg)};
  }
  const Cx<T> vdq = v * rot;

  // source and current (network frame, p.u. mbase)
  const Cx<T> e = Cx<T> {u[k_ed], u[k_eq]} * conj(rot);
  const Cx<T> z {T {p.re}, T {p.xe}};
  const bool blocked = m.sw(blk - T {0.5});
  const Cx<T> i = blocked ? Cx<T> {T {0.0}, T {0.0}} : (e - v) / z;
  const Cx<T> idq = i * rot;  // Ip − j·Iq measured
  const T ip_meas = idq.re;
  const T iq_meas = T {0.0} - idq.im;

  // PLL
  if (p.pll) {
    const bool frz = m.sw(T {p.vdip} - vf);
    const T vq_in = frz ? T {0.0} : vdq.im;
    const T dxpll =
        m.nw_rate(p.kipll * vq_in, u[k_xpll], T {p.wmin}, T {p.wmax}, m_tt_);
    const T w = m.clip((p.kppll * vq_in) + u[k_xpll], T {p.wmin}, T {p.wmax});
    out.f[k_xpll] = T {0.0} - dxpll;
    out.f[k_th] = frz ? T {0.0} : T {0.0} - w;
  } else {
    out.f[k_xpll] = u[k_xpll];
    out.f[k_th] = T {0.0};
  }

  // command channels: lag (REGC_B) or rate-limiter tracking (REGC_C)
  const T div = p.rateflg ? m.max_lo(vf, T {0.01}) : T {1.0};
  const T dxp = m.min_hi(((ipcmd * div) - u[k_xp]) / p.tg, T {p.rrpwr});
  out.f[k_xp] = T {0.0} - dxp;
  const double qgen0 = m_s0_.imag();
  const double rhi = qgen0 > 0.0 ? p.iqrmax : k_regc_no_rate;
  const double rlo = qgen0 < 0.0 ? p.iqrmin : -k_regc_no_rate;
  const T dxq = m.clip((iqcmd - u[k_xq]) / p.tg, T {rlo}, T {rhi});
  out.f[k_xq] = T {0.0} - dxq;
  const T ip_ref = u[k_xp] / div;
  const T iq_ref = u[k_xq];

  // current limits (P / Q priority) on the algebraic Ip, Iq
  const double im2 = p.imax * p.imax;
  T ipmax {p.imax};
  T iqmax {p.imax};
  if (p.p_priority) {
    const T r = T {im2} - (u[k_ip] * u[k_ip]);
    iqmax = m.sw(r) ? regc_safe_sqrt(r) : T {0.0};
  } else {
    const T r = T {im2} - (u[k_iq] * u[k_iq]);
    ipmax = m.sw(r) ? regc_safe_sqrt(r) : T {0.0};
  }
  const T ipmin = T {0.0} - ipmax;
  const T iqmin = T {0.0} - iqmax;
  T ip {};
  T iq {};
  if (p.inner_loops) {
    const T ep = ip_ref - ip_meas;
    const T eqe = iq_ref - iq_meas;
    const T dxip = m.nw_rate(p.kii * ep, u[k_xip], ipmin, ipmax, m_tt_);
    const T dxiq = m.nw_rate(p.kii * eqe, u[k_xiq], iqmin, iqmax, m_tt_);
    out.f[k_xip] = blocked ? T {0.0} : T {0.0} - dxip;
    out.f[k_xiq] = blocked ? T {0.0} : T {0.0} - dxiq;
    ip = m.clip((p.kip * ep) + u[k_xip], ipmin, ipmax);
    iq = m.clip((p.kip * eqe) + u[k_xiq], iqmin, iqmax);
  } else {
    out.f[k_xip] = u[k_xip];
    out.f[k_xiq] = u[k_xiq];
    ip = m.clip(ip_ref, ipmin, ipmax);
    iq = m.clip(iq_ref, iqmin, iqmax);
  }
  out.f[k_ip] = u[k_ip] - ip;
  out.f[k_iq] = u[k_iq] - iq;

  // source voltage lags (blocked: E follows Vt, zero current)
  const T ted = blocked ? vdq.re : vdq.re + (u[k_ip] * p.re) + (u[k_iq] * p.xe);
  const T teq = blocked ? vdq.im : vdq.im - (u[k_iq] * p.re) + (u[k_ip] * p.xe);
  out.f[k_ed] = (u[k_ed] - ted) / p.te;
  out.f[k_eq] = (u[k_eq] - teq) / p.te;

  const Cx<T> s = v * conj(i);
  out.f[k_pe] = u[k_pe] - s.re;
  out.f[k_qe] = u[k_qe] - s.im;
  out.f[k_ir] = u[k_ir] - i.re;
  out.f[k_ii] = u[k_ii] - i.im;
  out.i = i * T {m_mbase_ / m_ctx_.s_base};
}

std::expected<void, std::string> RegcVsDae::initialize(std::span<double> z)
{
  const auto& p = m_p_;
  const auto& bv = m_ctx_.bus_vars(m_bus_index_);
  const Complex v = DaeContext::voltage(z, bv);
  const double vm = std::abs(v);
  const Complex s = m_s0_ * (m_ctx_.s_base / m_mbase_);
  const Complex i = std::conj(s / v);
  if (std::abs(i) > p.imax * (1.0 + 1e-9)) {
    return std::unexpected(
        std::format("{} '{}': initial current {:.4f} p.u. above imax {:.4f}",
                    m_model_,
                    m_name_,
                    std::abs(i),
                    p.imax));
  }
  const double th = std::arg(v);
  const Complex rot = std::polar(1.0, -th);
  const Complex idq = i * rot;
  const double ip0 = idq.real();
  const double iq0 = -idq.imag();
  const double div = p.rateflg ? std::max(vm, 0.01) : 1.0;
  m_port0_[k_sink_ipcmd] = ip0;
  m_port0_[k_sink_iqcmd] = iq0;
  m_port0_[k_sink_block] = 0.0;
  const auto own_vars = own();
  const auto set = [&](std::size_t k, double x) { at(z, own_vars[k]) = x; };
  set(k_vf, vm);
  set(k_xp, ip0 * div);
  set(k_xq, iq0);
  set(k_ed, vm + (ip0 * p.re) + (iq0 * p.xe));
  set(k_eq, (ip0 * p.xe) - (iq0 * p.re));
  set(k_xpll, 0.0);
  set(k_th, th);
  set(k_xip, p.inner_loops ? ip0 : 0.0);
  set(k_xiq, p.inner_loops ? iq0 : 0.0);
  set(k_ip, ip0);
  set(k_iq, iq0);
  set(k_pe, s.real());
  set(k_qe, s.imag());
  set(k_ir, i.real());
  set(k_ii, i.imag());
  // the own rows at the commanded initial currents: the driving
  // controller's outputs are set from sink_initial() after this call
  m_ports_at_init_ = true;
  for (int r = 0; r < 8 && update_modes(0.0, z); ++r) {}
  const auto f = own_residual(0.0, z);
  m_ports_at_init_ = false;
  std::string bad;
  for (std::size_t k = 0; k < f.size(); ++k) {
    if (std::abs(f[k]) > 1e-9) {
      bad += std::format(" {}: {:.3e}", k, f[k]);
    }
  }
  if (!bad.empty()) {
    return std::unexpected(
        std::format("{} '{}': not in steady state at t = 0 (row "
                    "residuals{}; is the initial current inside imax with "
                    "the priority of dqflag?)",
                    m_model_,
                    m_name_,
                    bad));
  }
  return {};
}

// ---- SignalSource ----------------------------------------------------------

int RegcVsDae::find_signal(std::string_view sig) const noexcept
{
  constexpr std::array<std::pair<std::string_view, Var>, 9> k_names {{
      {"vf", k_vf},
      {"ip", k_ip},
      {"iq", k_iq},
      {"ip_out", k_ip},
      {"iq_out", k_iq},
      {"pe", k_pe},
      {"qe", k_qe},
      {"it_re", k_ir},
      {"it_im", k_ii},
  }};
  for (const auto& [n, k] : k_names) {
    if (n == sig) {
      return k;
    }
  }
  return -1;
}

MaybeVar RegcVsDae::signal_var(int id) const noexcept
{
  if (id < 0 || id >= k_num_vars || own().size() != k_num_vars) {
    return {};
  }
  return own()[static_cast<std::size_t>(id)];
}

std::optional<SignalValue> RegcVsDae::signal_value(int id,
                                                   std::span<const double> z,
                                                   bool /*initializing*/) const
{
  const MaybeVar v = signal_var(id);
  if (!v.has_value()) {
    return std::nullopt;
  }
  SignalValue out;
  out.value = at(z, v.value());
  out.add(v.value(), 1.0);
  return out;
}

int RegcVsDae::find_sink(std::string_view sig) const noexcept
{
  if (sig == "ipcmd") {
    return k_sink_ipcmd;
  }
  if (sig == "iqcmd") {
    return k_sink_iqcmd;
  }
  if (sig == "block") {
    return k_sink_block;
  }
  return -1;
}

bool RegcVsDae::connect_sink(int id, VarIdx var)
{
  if (id < 0 || id >= k_num_sinks) {
    return false;
  }
  auto& port = m_port_[static_cast<std::size_t>(id)];
  if (port != k_npos) {
    return false;
  }
  port = add_input(var);
  return true;
}

double RegcVsDae::sink_initial(int id) const
{
  return id >= 0 && id < k_num_sinks ? m_port0_[static_cast<std::size_t>(id)]
                                     : 0.0;
}

// the residual / Jacobian of other translation units (AdDevice helpers)
template void RegcVsDae::eval<double>(double,
                                      std::span<const double>,
                                      Modes<double>&,
                                      AdOut<double>&) const;
template void RegcVsDae::eval<Dual<24>>(double,
                                        std::span<const Dual<24>>,
                                        Modes<Dual<24>>&,
                                        AdOut<Dual<24>>&) const;

}  // namespace gtopt::stab
