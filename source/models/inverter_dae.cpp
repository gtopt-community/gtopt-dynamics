// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      inverter_dae.cpp
 * @brief     WECC REGC_A converter interface (controlled current source)
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 */

#include <algorithm>
#include <array>
#include <cmath>
#include <format>
#include <limits>
#include <optional>
#include <string_view>
#include <utility>
#include <vector>

#include <gtopt_stability/models/inverter_dae.hpp>

namespace gtopt::stab
{

namespace
{

/// |V| below which the current direction is undefined (bolted fault).
constexpr double k_regca_vmin = 1e-8;

}  // namespace

/// Everything one residual / Jacobian / root evaluation needs.
struct RegcaDae::Eval
{
  Complex v {};
  double m {0.0};
  Complex u {1.0, 0.0};  ///< V / |V|
  double ip {0.0}, iq {0.0}, vf {0.0};
  double ipc {0.0}, iqc {0.0};
  double lim {0.0};  ///< LVPL(vf) (+inf: no limit)
  double dlim {0.0};  ///< d LVPL / d vf
  double ldot {0.0};  ///< d LVPL / dt = dlim·(m − vf)/Tfltr
  double fd {0.0};  ///< free Ip derivative (Ipcmd − Ip)/Tg
  double g {1.0}, dg {0.0};  ///< LVACM gain and d/dm
  double iqhv {0.0}, diqhv {0.0};  ///< HV reactive current and d/dm
  double ipo {0.0}, iqo {0.0};  ///< output currents
};

RegcaDae::RegcaDae(const DaeContext& ctx,
                   Regca p,
                   std::string name,
                   int bus,
                   double mbase,
                   Complex s0)
    : m_ctx_(ctx)
    , m_p_(std::move(p))
    , m_name_(std::move(name))
    , m_bus_(bus)
    , m_mbase_(mbase)
    , m_s0_(s0)
{
}

void RegcaDae::declare(DaeProblem& problem)
{
  m_ip_ = problem.add_var(m_name_ + ".ip", VarKind::differential, m_p_.tg);
  m_iq_ = problem.add_var(m_name_ + ".iq", VarKind::differential, m_p_.tg);
  m_vf_ = problem.add_var(m_name_ + ".vf", VarKind::differential, m_p_.tfltr);
}

bool RegcaDae::lvpl_on() const noexcept
{
  return m_p_.lvplsw.value_or(1) != 0;
}

double RegcaDae::lvpl(double vf) const noexcept
{
  if (!lvpl_on() || mode(k_vf_brkpt)) {
    return std::numeric_limits<double>::infinity();
  }
  if (!mode(k_vf_zerox)) {
    return 0.0;
  }
  return m_p_.lvpl1 * (vf - m_p_.zerox) / (m_p_.brkpt - m_p_.zerox);
}

double RegcaDae::ipcmd(std::span<const double> z) const
{
  return m_ipcmd_var_.has_value() ? at(z, m_ipcmd_var_.value()) : m_ipcmd0_;
}

double RegcaDae::iqcmd(std::span<const double> z) const
{
  return m_iqcmd_var_.has_value() ? at(z, m_iqcmd_var_.value()) : m_iqcmd0_;
}

RegcaDae::Eval RegcaDae::eval(std::span<const double> z) const
{
  const auto& p = m_p_;
  Eval e;
  e.v = DaeContext::voltage(z, m_ctx_.bus_vars(m_bus_));
  e.m = std::abs(e.v);
  if (e.m > k_regca_vmin) {
    e.u = e.v / e.m;
  }
  e.ip = at(z, m_ip_);
  e.iq = at(z, m_iq_);
  e.vf = at(z, m_vf_);
  e.ipc = ipcmd(z);
  e.iqc = iqcmd(z);
  e.lim = lvpl(e.vf);
  if (lvpl_on() && mode(k_vf_zerox) && !mode(k_vf_brkpt)) {
    e.dlim = p.lvpl1 / (p.brkpt - p.zerox);
  }
  e.ldot = e.dlim * (e.m - e.vf) / p.tfltr;
  e.fd = (e.ipc - e.ip) / p.tg;
  if (!mode(k_v_lvpnt0)) {
    e.g = 0.0;
  } else if (!mode(k_v_lvpnt1)) {
    e.g = (e.m - p.lvpnt0) / (p.lvpnt1 - p.lvpnt0);
    e.dg = 1.0 / (p.lvpnt1 - p.lvpnt0);
  }
  if (mode(k_v_volim)) {
    e.iqhv = p.khv * (e.m - p.volim);
    e.diqhv = p.khv;
  }
  e.ipo = e.ip * e.g;
  e.iqo = mode(k_iolim) ? p.iolim : e.iq - e.iqhv;
  return e;
}

double RegcaDae::terminal_voltage(std::span<const double> z) const
{
  return std::abs(DaeContext::voltage(z, m_ctx_.bus_vars(m_bus_)));
}

double RegcaDae::ip_out(std::span<const double> z) const
{
  return eval(z).ipo;
}

double RegcaDae::iq_out(std::span<const double> z) const
{
  return eval(z).iqo;
}

double RegcaDae::pe(std::span<const double> z) const
{
  const auto e = eval(z);
  return e.m * e.ipo;
}

double RegcaDae::qe(std::span<const double> z) const
{
  const auto e = eval(z);
  return e.m * e.iqo;
}

void RegcaDae::residual(double /*t*/,
                        std::span<const double> z,
                        std::span<double> phi) const
{
  const auto& p = m_p_;
  const auto e = eval(z);
  double ip_rhs = e.ip - e.ipc;  // free lag
  if (mode(k_ip_lim)) {
    ip_rhs = -(p.tg * e.ldot);  // riding the (moving) LVPL limit
  } else if (mode(k_ip_rate)) {
    ip_rhs = -(p.tg * rrpwr());
  }
  row(phi, eq_of(m_ip_)) += ip_rhs;
  double iq_rhs = e.iq - e.iqc;
  if (mode(k_iq_rate_max)) {
    iq_rhs = -(p.tg * iqrmax());
  } else if (mode(k_iq_rate_min)) {
    iq_rhs = -(p.tg * iqrmin());
  }
  row(phi, eq_of(m_iq_)) += iq_rhs;
  row(phi, eq_of(m_vf_)) += e.vf - e.m;
  const double k = m_mbase_ / m_ctx_.s_base;
  inject(phi, m_ctx_.bus_vars(m_bus_), k * Complex {e.ipo, -e.iqo} * e.u);
}

void RegcaDae::jacobian(double /*t*/,
                        std::span<const double> z,
                        JacobianSink& jac) const
{
  const auto e = eval(z);
  const auto& bv = m_ctx_.bus_vars(m_bus_);

  const double dmr = e.m > k_regca_vmin ? e.v.real() / e.m : 0.0;
  const double dmi = e.m > k_regca_vmin ? e.v.imag() / e.m : 0.0;

  // Ip lag (every entry always emitted: fixed pattern)
  const auto& p = m_p_;
  const bool clamp = mode(k_ip_lim);
  const bool ip_free = !clamp && !mode(k_ip_rate);
  // clamp: phi = −Tg·dlim·(m − vf)/Tfltr
  const double c_m = clamp ? -(p.tg * e.dlim / p.tfltr) : 0.0;
  jac.add_unsymmetric(eq_of(m_ip_), m_ip_, ip_free ? 1.0 : 0.0);
  jac.add_unsymmetric(eq_of(m_ip_), m_vf_, -c_m);
  jac.add_unsymmetric(eq_of(m_ip_), bv.vr, c_m * dmr);
  jac.add_unsymmetric(eq_of(m_ip_), bv.vi, c_m * dmi);
  if (m_ipcmd_var_.has_value()) {
    jac.add_unsymmetric(
        eq_of(m_ip_), m_ipcmd_var_.value(), ip_free ? -1.0 : 0.0);
  }
  // Iq lag
  const bool iq_free = !mode(k_iq_rate_max) && !mode(k_iq_rate_min);
  jac.add_unsymmetric(eq_of(m_iq_), m_iq_, iq_free ? 1.0 : 0.0);
  if (m_iqcmd_var_.has_value()) {
    jac.add_unsymmetric(
        eq_of(m_iq_), m_iqcmd_var_.value(), iq_free ? -1.0 : 0.0);
  }
  // voltage filter
  jac.add_unsymmetric(eq_of(m_vf_), m_vf_, 1.0);
  jac.add_unsymmetric(eq_of(m_vf_), bv.vr, -dmr);
  jac.add_unsymmetric(eq_of(m_vf_), bv.vi, -dmi);

  // injection I = k c u, c = Ip_out − j Iq_out
  const double k = m_mbase_ / m_ctx_.s_base;
  const Complex c {e.ipo, -e.iqo};
  const double diqo_diq = mode(k_iolim) ? 0.0 : 1.0;
  const double diqo_dm = mode(k_iolim) ? 0.0 : -e.diqhv;
  const Complex dc_dm {e.ip * e.dg, -diqo_dm};
  Complex du_dvr {};
  Complex du_dvi {};
  if (e.m > k_regca_vmin) {
    const double m2 = e.m * e.m;
    du_dvr = Complex {1.0 / e.m, 0.0} - (e.u * (e.v.real() / m2));
    du_dvi = Complex {0.0, 1.0 / e.m} - (e.u * (e.v.imag() / m2));
  }
  inject_jac(jac, bv, m_ip_, k * e.g * e.u);
  inject_jac(jac, bv, m_iq_, k * Complex {0.0, -diqo_diq} * e.u);
  inject_jac(jac, bv, bv.vr, k * ((dc_dm * dmr * e.u) + (c * du_dvr)));
  inject_jac(jac, bv, bv.vi, k * ((dc_dm * dmi * e.u) + (c * du_dvi)));
}

void RegcaDae::root_values(const Eval& e, std::span<double> g) const
{
  const auto& p = m_p_;
  const auto at_k = [&](Root k) -> double&
  { return g[static_cast<std::size_t>(k)]; };
  at_k(k_vf_zerox) = e.vf - p.zerox;
  at_k(k_vf_brkpt) = e.vf - p.brkpt;
  if (mode(k_ip_lim)) {
    // leave the limit when the free lag falls below it, or when the
    // limit rises faster than Rrpwr
    at_k(k_ip_lim) = e.ldot - e.fd;
    at_k(k_ip_rate) = e.ldot - rrpwr();
  } else {
    // −1 when the LVPL does not limit (off, or above the breakpoint)
    at_k(k_ip_lim) = std::isfinite(e.lim) ? e.ip - e.lim : -1.0;
    at_k(k_ip_rate) = e.fd - rrpwr();
  }
  // −1: the limit does not exist for this sign of Qgen0
  at_k(k_iq_rate_max) =
      iq_up_limited() ? ((e.iqc - e.iq) / p.tg) - iqrmax() : -1.0;
  at_k(k_iq_rate_min) =
      iq_down_limited() ? iqrmin() - ((e.iqc - e.iq) / p.tg) : -1.0;
  at_k(k_v_lvpnt0) = e.m - p.lvpnt0;
  at_k(k_v_lvpnt1) = e.m - p.lvpnt1;
  at_k(k_v_volim) = e.m - p.volim;
  at_k(k_iolim) = p.iolim - (e.iq - e.iqhv);
}

void RegcaDae::roots(double /*t*/,
                     std::span<const double> z,
                     std::span<double> g) const
{
  root_values(eval(z), g);
}

void RegcaDae::settle_ip(std::span<double> z)
{
  const auto e = eval(z);
  if (std::isfinite(e.lim) && e.ip > e.lim) {
    // the limit stepped below the state (Vf crossing Brkpt down with
    // Ip > Lvpl1): the non-windup limit resets the state onto it
    at(z, m_ip_) = e.lim;
    m_mode_[k_ip_lim] = true;
    settle_ip_rate(eval(z));
    return;
  }
  settle_ip_mode(e);
}

void RegcaDae::settle_ip_mode(const Eval& e)
{
  auto& clamp = m_mode_[k_ip_lim];
  if (!std::isfinite(e.lim)) {
    clamp = false;
  } else if (!clamp) {
    clamp = e.ip >= e.lim && e.fd >= e.ldot;
  } else {
    clamp = e.fd >= e.ldot;
  }
  settle_ip_rate(e);
}

void RegcaDae::settle_ip_rate(const Eval& e)
{
  auto& clamp = m_mode_[k_ip_lim];
  bool outrun = false;
  if (clamp && e.ldot > rrpwr()) {
    clamp = false;  // the limit outruns the rate limit
    outrun = true;
  }
  m_mode_[k_ip_rate] = outrun || (!clamp && e.fd > rrpwr());
}

bool RegcaDae::on_root(int k, double /*t*/, std::span<double> z)
{
  const auto kk = static_cast<std::size_t>(k);
  if (k == k_ip_lim) {
    const bool was = m_mode_[k_ip_lim];
    m_mode_[k_ip_lim] = !was;
    m_mode_[k_ip_rate] = false;
    if (was) {
      m_mode_[k_ip_rate] = eval(z).fd > rrpwr();
    } else if (eval(z).ldot > rrpwr()) {
      m_mode_[k_ip_lim] = false;
      m_mode_[k_ip_rate] = true;
    }
  } else if (k == k_ip_rate) {
    if (m_mode_[k_ip_lim]) {
      m_mode_[k_ip_lim] = false;
      m_mode_[k_ip_rate] = true;
    } else {
      m_mode_[k_ip_rate] = !m_mode_[k_ip_rate];
    }
  } else {
    m_mode_[kk] = !m_mode_[kk];
  }
  // the modes after k may depend on it (the LVPL limit on its region,
  // Iolim on the HV management): settle them, in dependency order
  if (kk < k_ip_lim) {
    settle_ip(z);
  }
  std::array<double, k_num_roots> g {};
  for (std::size_t j = std::max<std::size_t>(kk + 1, k_iq_rate_max);
       j < m_mode_.size();
       ++j)
  {
    root_values(eval(z), g);
    m_mode_[j] = g[j] > 0.0;
  }
  return true;
}

namespace
{
/// The roots of REGC_A that are one function on both sides of their
/// crossing (all but the Ip limit and rate, redefined at each switch).
constexpr bool regca_held_root(int k) noexcept
{
  return k != RegcaDae::k_ip_lim && k != RegcaDae::k_ip_rate && k >= 0
      && k < RegcaDae::k_num_roots;
}
}  // namespace

RootPolicy RegcaDae::root_policy(int k) const
{
  if (regca_held_root(k)) {
    return RootPolicy::held(
        "threshold root (Vf, |V|, Iq rate, Iolim): one function on both "
        "sides, mode active while > 0");
  }
  return RootPolicy::not_held(
      "Ip limit / rate: redefined at each switch, settle_ip re-derives "
      "both from the state (non-windup reset onto LVPL)");
}

int RegcaDae::root_hold_sign(int k) const
{
  if (!regca_held_root(k)) {
    return 0;
  }
  return m_mode_[static_cast<std::size_t>(k)] ? 1 : -1;
}

bool RegcaDae::update_modes(double /*t*/, std::span<const double> z)
{
  const auto before = m_mode_;
  // DaeOptions::mode_hold: a held root within the band of its surface
  // (root scale 1) keeps its mode; band 0 re-derives it from the sign
  const double band = mode_hold_tol();
  const auto decide = [&](std::size_t j, double gj)
  {
    const bool keep = band > 0.0 && std::abs(gj) <= band;
    if (!keep) {
      m_mode_[j] = gj > 0.0;
    }
  };
  std::array<double, k_num_roots> g {};
  for (const auto j : {k_vf_zerox, k_vf_brkpt}) {
    root_values(eval(z), g);
    decide(j, g[j]);
  }
  m_mode_[k_ip_lim] = false;
  settle_ip_mode(eval(z));
  for (std::size_t j = k_iq_rate_max; j < m_mode_.size(); ++j) {
    root_values(eval(z), g);
    decide(j, g[j]);
  }
  return m_mode_ != before;
}

std::expected<void, std::string> RegcaDae::initialize(std::span<double> z)
{
  const auto& p = m_p_;
  if (p.tg <= 0.0 || p.tfltr <= 0.0) {
    return std::unexpected(std::string {"REGC_A needs Tg, Tfltr > 0"});
  }
  const auto conv = p.rate_convention.value_or("wecc");
  if (conv != "wecc" && conv != "andes") {
    return std::unexpected(
        std::format("rate_convention '{}' is not wecc | andes", conv));
  }
  // ANDES limits Tg·dI/dt (the lag right-hand side) with the rate
  m_rate_scale_ = conv == "andes" ? 1.0 / p.tg : 1.0;
  if (p.brkpt <= p.zerox || p.lvpnt1 <= p.lvpnt0) {
    return std::unexpected(
        std::string {"REGC_A needs Brkpt > Zerox and Lvpnt1 > Lvpnt0"});
  }
  const Complex v = DaeContext::voltage(z, m_ctx_.bus_vars(m_bus_));
  const double m = std::abs(v);
  if (m <= p.lvpnt0) {
    return std::unexpected(std::format(
        "initial |V| = {} at or below Lvpnt0 = {}: no active current",
        m,
        p.lvpnt0));
  }
  const Complex s = m_s0_ * (m_ctx_.s_base / m_mbase_);
  const double g = m >= p.lvpnt1 ? 1.0 : (m - p.lvpnt0) / (p.lvpnt1 - p.lvpnt0);
  const double ip = s.real() / m / g;
  const double iqo = s.imag() / m;
  if (iqo <= p.iolim) {
    return std::unexpected(
        std::format("initial Iq = {} at or below Iolim = {}", iqo, p.iolim));
  }
  const double iq = iqo + (m > p.volim ? p.khv * (m - p.volim) : 0.0);
  at(z, m_ip_) = ip;
  at(z, m_iq_) = iq;
  at(z, m_vf_) = m;
  m_ipcmd0_ = ip;
  m_iqcmd0_ = iq;
  // a controller driving the commands starts at these set-points
  if (m_ipcmd_var_.has_value()) {
    at(z, m_ipcmd_var_.value()) = ip;
  }
  if (m_iqcmd_var_.has_value()) {
    at(z, m_iqcmd_var_.value()) = iq;
  }
  m_mode_ = {};
  (void)update_modes(0.0, z);
  if (ip > lvpl(m)) {
    return std::unexpected(std::format(
        "initial Ip = {} above the LVPL limit {} at |V| = {}", ip, lvpl(m), m));
  }
  return {};
}

// ---- SignalSource ----------------------------------------------------------

int RegcaDae::find_signal(std::string_view sig) const noexcept
{
  constexpr std::array<std::pair<std::string_view, ConverterSignal>, 7>
      k_names {{
          {"vf", k_sig_vf},
          {"ip", k_sig_ip},
          {"iq", k_sig_iq},
          {"ip_out", k_sig_ip_out},
          {"iq_out", k_sig_iq_out},
          {"pe", k_sig_pe},
          {"qe", k_sig_qe},
      }};
  for (const auto& [n, s] : k_names) {
    if (n == sig) {
      return s;
    }
  }
  return -1;
}

MaybeVar RegcaDae::signal_var(int id) const noexcept
{
  switch (id) {
    case k_sig_vf:
      return m_vf_;
    case k_sig_ip:
      return m_ip_;
    case k_sig_iq:
      return m_iq_;
    default:
      return {};
  }
}

std::optional<SignalValue> RegcaDae::signal_value(int id,
                                                  std::span<const double> z,
                                                  bool /*initializing*/) const
{
  SignalValue out;
  if (const MaybeVar v = signal_var(id); v.has_value()) {
    out.value = at(z, v.value());
    out.add(v.value(), 1.0);
    return out;
  }
  const auto e = eval(z);
  const auto& bv = m_ctx_.bus_vars(m_bus_);
  const double dmr = e.m > k_regca_vmin ? e.v.real() / e.m : 0.0;
  const double dmi = e.m > k_regca_vmin ? e.v.imag() / e.m : 0.0;
  // d(Ip_out)/d(Ip), d(Ip_out)/dm; the same for Iq_out
  const double dipo_dip = e.g;
  const double dipo_dm = e.ip * e.dg;
  const double diqo_diq = mode(k_iolim) ? 0.0 : 1.0;
  const double diqo_dm = mode(k_iolim) ? 0.0 : -e.diqhv;
  // value = scale_m(m)·x(state, m): x is ip_out or iq_out
  const auto emit = [&](double value, VarIdx state, double dstate, double dm)
  {
    out.value = value;
    out.add(state, dstate);
    out.add(bv.vr, dm * dmr);
    out.add(bv.vi, dm * dmi);
  };
  switch (id) {
    case k_sig_ip_out:
      emit(e.ipo, m_ip_, dipo_dip, dipo_dm);
      return out;
    case k_sig_iq_out:
      emit(e.iqo, m_iq_, diqo_diq, diqo_dm);
      return out;
    case k_sig_pe:
      emit(e.m * e.ipo, m_ip_, e.m * dipo_dip, e.ipo + (e.m * dipo_dm));
      return out;
    case k_sig_qe:
      emit(e.m * e.iqo, m_iq_, e.m * diqo_diq, e.iqo + (e.m * diqo_dm));
      return out;
    default:
      return std::nullopt;
  }
}

int RegcaDae::find_sink(std::string_view sig) const noexcept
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

bool RegcaDae::connect_sink(int id, VarIdx var)
{
  if (id == k_sink_block) {
    return true;  // accepted, not modelled (see ConverterSink)
  }
  auto& port = id == k_sink_ipcmd ? m_ipcmd_var_ : m_iqcmd_var_;
  if (port.has_value()) {
    return false;
  }
  port = var;
  return true;
}

double RegcaDae::sink_initial(int id) const
{
  if (id == k_sink_block) {
    return 0.0;
  }
  return id == k_sink_ipcmd ? m_ipcmd0_ : m_iqcmd0_;
}

}  // namespace gtopt::stab
