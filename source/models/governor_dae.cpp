// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      governor_dae.cpp
 * @brief     PSS/E HYGOV and IEEEG1 turbine-governors
 * @date      2026-12-07
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 */

#include <algorithm>
#include <format>

#include <gtopt_stability/models/governor_dae.hpp>

namespace gtopt::stab
{

HygovDae::HygovDae(const DaeContext& /*ctx*/,
                   const Hygov& p,
                   MachineDae& machine)
    : m_p_(p)
    , m_machine_(machine)
{
  m_rate_.vmin = -p.velm;
  m_rate_.vmax = p.velm;
  m_gate_.vmin = p.gmin;
  m_gate_.vmax = p.gmax;
}

void HygovDae::declare(DaeProblem& problem)
{
  const auto& n = m_p_.name;
  m_x_ = problem.add_var(n + ".x", VarKind::differential, m_p_.tf);
  m_c_ = problem.add_var(n + ".c", VarKind::differential, 1.0);
  m_g_ = problem.add_var(n + ".g", VarKind::differential, m_p_.tg);
  m_q_ = problem.add_var(n + ".q", VarKind::differential, m_p_.tw);
  m_pm_ = problem.add_var(n + ".pm", VarKind::algebraic, 1.0);
  m_machine_.connect_pm(m_pm_);
}

HygovDae::Rate HygovDae::rate(std::span<const double> z) const
{
  // v = (x + Tr x')/(r Tr), Tf x' = e − x, e = nref − Δω − R c
  const double x = at(z, m_x_);
  const double e =
      m_nref_ - at(z, m_machine_.var_dw()) - (m_p_.r_perm * at(z, m_c_));
  const double rtr = m_p_.r_temp * m_p_.tr;
  const double rtf = m_p_.r_temp * m_p_.tf;
  return {
      .v = (x / rtr) + ((e - x) / rtf),
      .dx = (1.0 / rtr) - (1.0 / rtf),
      .ddw = -1.0 / rtf,
      .dc = -m_p_.r_perm / rtf,
  };
}

double HygovDae::clipped(double v) const noexcept
{
  if (m_rate_.mode > 0) {
    return m_rate_.vmax;
  }
  if (m_rate_.mode < 0) {
    return m_rate_.vmin;
  }
  return v;
}

void HygovDae::residual(double /*t*/,
                        std::span<const double> z,
                        std::span<double> phi) const
{
  const double dw = at(z, m_machine_.var_dw());
  const double x = at(z, m_x_);
  const double c = at(z, m_c_);
  const double g = std::max(at(z, m_g_), k_g_floor);
  const double q = at(z, m_q_);
  const double e = m_nref_ - dw - (m_p_.r_perm * c);
  row(phi, eq_of(m_x_)) += x - e;
  if (m_gate_.free()) {
    row(phi, eq_of(m_c_)) -= clipped(rate(z).v);
  }
  row(phi, eq_of(m_g_)) += at(z, m_g_) - c;
  const double h = (q / g) * (q / g);
  row(phi, eq_of(m_q_)) += h - 1.0;
  row(phi, eq_of(m_pm_)) +=
      at(z, m_pm_) - ((m_p_.at * h * (q - m_p_.qnl)) - (m_p_.dturb * dw * g));
}

void HygovDae::jacobian(double /*t*/,
                        std::span<const double> z,
                        JacobianSink& jac) const
{
  const VarIdx dwv = m_machine_.var_dw();
  const double dw = at(z, dwv);
  const double graw = at(z, m_g_);
  const bool floored = graw < k_g_floor;
  const double g = floored ? k_g_floor : graw;
  const double q = at(z, m_q_);
  // filter
  jac.add_unsymmetric(eq_of(m_x_), m_x_, 1.0);
  jac.add_unsymmetric(eq_of(m_x_), dwv, 1.0);
  jac.add_unsymmetric(eq_of(m_x_), m_c_, m_p_.r_perm);
  // gate: free and below the velocity limit reads v
  const double through = (m_gate_.free() && m_rate_.mode == 0) ? 1.0 : 0.0;
  const auto r = rate(z);
  jac.add_unsymmetric(eq_of(m_c_), m_x_, -through * r.dx);
  jac.add_unsymmetric(eq_of(m_c_), dwv, -through * r.ddw);
  jac.add_unsymmetric(eq_of(m_c_), m_c_, -through * r.dc);
  // servo
  jac.add_unsymmetric(eq_of(m_g_), m_g_, 1.0);
  jac.add_unsymmetric(eq_of(m_g_), m_c_, -1.0);
  // water column and turbine power
  const double dg_on = floored ? 0.0 : 1.0;
  const double h = (q / g) * (q / g);
  const double dh_dq = 2.0 * q / (g * g);
  const double dh_dg = -2.0 * h / g * dg_on;
  jac.add_unsymmetric(eq_of(m_q_), m_q_, dh_dq);
  jac.add_unsymmetric(eq_of(m_q_), m_g_, dh_dg);
  const double at_ = m_p_.at;
  const double qn = q - m_p_.qnl;
  jac.add_unsymmetric(eq_of(m_pm_), m_pm_, 1.0);
  jac.add_unsymmetric(eq_of(m_pm_), m_q_, -at_ * ((dh_dq * qn) + h));
  jac.add_unsymmetric(eq_of(m_pm_), m_g_, (-at_ * dh_dg * qn) + (m_p_.dturb * dw * dg_on));
  jac.add_unsymmetric(eq_of(m_pm_), dwv, m_p_.dturb * g);
}

std::expected<void, std::string> HygovDae::initialize(std::span<double> z)
{
  const auto& p = m_p_;
  if (p.r_temp <= 0.0 || p.tr <= 0.0 || p.tf <= 0.0 || p.tg <= 0.0
      || p.tw <= 0.0 || p.at <= 0.0 || p.velm <= 0.0)
  {
    return std::unexpected(std::format(
        "HYGOV '{}': needs r, Tr, Tf, Tg, Tw, At and VELM > 0", p.name));
  }
  const double pm0 = m_machine_.pm0();
  const double q0 = (pm0 / p.at) + p.qnl;
  if (q0 < p.gmin - 1e-9 || q0 > p.gmax + 1e-9) {
    return std::unexpected(
        std::format("HYGOV '{}': initial gate {} outside [GMIN, GMAX] = "
                    "[{}, {}] (Pm0 = {}, At = {}, qNL = {})",
                    p.name,
                    q0,
                    p.gmin,
                    p.gmax,
                    pm0,
                    p.at,
                    p.qnl));
  }
  if (q0 <= k_g_floor) {
    return std::unexpected(
        std::format("HYGOV '{}': initial gate {} is closed", p.name, q0));
  }
  z[m_x_.pos()] = 0.0;
  z[m_c_.pos()] = q0;
  z[m_g_.pos()] = q0;
  z[m_q_.pos()] = q0;
  z[m_pm_.pos()] = pm0;
  m_nref_ = p.r_perm * q0;
  m_rate_.mode = 0;
  m_gate_.mode = 0;
  return {};
}

void HygovDae::roots(double /*t*/,
                     std::span<const double> z,
                     std::span<double> g) const
{
  const double v = rate(z).v;
  m_rate_.roots(v, g.subspan(0, 2));
  m_gate_.roots(at(z, m_c_),
                clipped(v),
                g.subspan(2, 2),
                roundoff_factor(),
                release_floor());
}

bool HygovDae::on_root(int k, double /*t*/, std::span<double> z)
{
  if (k < 2) {
    return m_rate_.on_root(k);
  }
  const double f = clipped(rate(z).v);  // the drive of update_modes
  return m_gate_.on_root(k - 2,
                         z[m_c_.pos()],
                         f,
                         mode_hold_tol(),
                         roundoff_factor(),
                         release_floor());
}

bool HygovDae::update_modes(double /*t*/, std::span<const double> z)
{
  const double v = rate(z).v;
  const bool a = m_rate_.update(v, mode_hold_tol());
  const bool b = m_gate_.update(
      at(z, m_c_), clipped(v), mode_hold_tol(), roundoff_factor());
  return a || b;
}

int HygovDae::root_hold_sign(int k) const
{
  return k < 2 ? OutputClamp::hold_sign() : m_gate_.hold_sign();
}

RootPolicy HygovDae::root_policy(int k) const
{
  return k < 2 ? OutputClamp::policy() : NonWindup::policy();
}

// ---- IEEEG1
// ------------------------------------------------------------------

Ieeeg1Dae::Ieeeg1Dae(const DaeContext& /*ctx*/,
                     const Ieeeg1& p,
                     MachineDae& machine)
    : m_p_(p)
    , m_machine_(machine)
    , m_t_ {p.t4, p.t5.value_or(0.0), p.t6.value_or(0.0), p.t7.value_or(0.0)}
    , m_k_ {p.k1, p.k3.value_or(0.0), p.k5.value_or(0.0), p.k7.value_or(0.0)}
{
  m_rate_.vmin = p.uc;
  m_rate_.vmax = p.uo;
  m_valve_.vmin = p.pmin;
  m_valve_.vmax = p.pmax;
}

void Ieeeg1Dae::declare(DaeProblem& problem)
{
  const auto& n = m_p_.name;
  if (m_p_.t1 > 0.0) {
    m_ll_ = problem.add_var(n + ".ll", VarKind::differential, m_p_.t1);
  }
  m_x_ = problem.add_var(n + ".x", VarKind::differential, 1.0);
  for (std::size_t i = 0; i < 4; ++i) {
    const bool lag = m_t_[i] > 0.0;
    m_y_[i] = problem.add_var(std::format("{}.y{}", n, i + 4),
                              lag ? VarKind::differential : VarKind::algebraic,
                              lag ? m_t_[i] : 1.0);
  }
  m_pm_ = problem.add_var(n + ".pm", VarKind::algebraic, 1.0);
  m_machine_.connect_pm(m_pm_);
}

Ieeeg1Dae::Rate Ieeeg1Dae::rate(std::span<const double> z) const
{
  // lead-lag K (1 + T2 s)/(1 + T1 s) of Δω: K (a Δω + (1 − a) l), a =
  // T2/T1 (T1 = 0: K Δω)
  const double dw = at(z, m_machine_.var_dw());
  const double k = m_p_.k;
  double ll = k * dw;
  double ddw = k;
  double dll = 0.0;
  if (m_ll_) {
    const double a = m_p_.t2 / m_p_.t1;
    const double l = at(z, m_ll_.value());
    ll = k * ((a * dw) + ((1.0 - a) * l));
    ddw = k * a;
    dll = k * (1.0 - a);
  }
  const double x = at(z, m_x_);
  const double t3 = m_p_.t3;
  return {
      .v = (m_pref_ - ll - x) / t3,
      .ddw = -ddw / t3,
      .dll = -dll / t3,
      .dx = -1.0 / t3,
  };
}

double Ieeeg1Dae::clipped(double v) const noexcept
{
  // a free rate beyond a limit (a crossing stepped over) is clipped too,
  // as OutputClamp::out (the block graph's rate_integrator)
  return m_rate_.out(v);
}

void Ieeeg1Dae::residual(double /*t*/,
                         std::span<const double> z,
                         std::span<double> phi) const
{
  if (m_ll_) {
    // T1 l' = Δω − l
    row(phi, eq_of(m_ll_.value())) +=
        at(z, m_ll_.value()) - at(z, m_machine_.var_dw());
  }
  if (m_valve_.free()) {
    row(phi, eq_of(m_x_)) -= clipped(rate(z).v);
  }
  double prev = at(z, m_x_);
  double pm = 0.0;
  for (std::size_t i = 0; i < 4; ++i) {
    const double y = at(z, m_y_[i]);
    row(phi, eq_of(m_y_[i])) += y - prev;  // T y' = prev − y, or y = prev
    pm += m_k_[i] * y;
    prev = y;
  }
  row(phi, eq_of(m_pm_)) += at(z, m_pm_) - pm;
}

void Ieeeg1Dae::jacobian(double /*t*/,
                         std::span<const double> z,
                         JacobianSink& jac) const
{
  const VarIdx dwv = m_machine_.var_dw();
  if (m_ll_) {
    jac.add_unsymmetric(eq_of(m_ll_.value()), m_ll_.value(), 1.0);
    jac.add_unsymmetric(eq_of(m_ll_.value()), dwv, -1.0);
  }
  const auto r = rate(z);
  const double through = (m_valve_.free() && m_rate_.passes(r.v)) ? 1.0 : 0.0;
  jac.add_unsymmetric(eq_of(m_x_), m_x_, -through * r.dx);
  jac.add_unsymmetric(eq_of(m_x_), dwv, -through * r.ddw);
  if (m_ll_) {
    jac.add_unsymmetric(eq_of(m_x_), m_ll_.value(), -through * r.dll);
  }
  VarIdx prev = m_x_;
  for (std::size_t i = 0; i < 4; ++i) {
    jac.add_unsymmetric(eq_of(m_y_[i]), m_y_[i], 1.0);
    jac.add_unsymmetric(eq_of(m_y_[i]), prev, -1.0);
    jac.add_unsymmetric(eq_of(m_pm_), m_y_[i], -m_k_[i]);
    prev = m_y_[i];
  }
  jac.add_unsymmetric(eq_of(m_pm_), m_pm_, 1.0);
}

std::expected<void, std::string> Ieeeg1Dae::initialize(std::span<double> z)
{
  const auto& p = m_p_;
  const double ksum = m_k_[0] + m_k_[1] + m_k_[2] + m_k_[3];
  if (p.t3 <= 0.0 || ksum <= 0.0 || p.uo <= 0.0 || p.uc >= 0.0) {
    return std::unexpected(std::format(
        "IEEEG1 '{}': needs T3 > 0, K1 + K3 + K5 + K7 > 0, UO > 0 > UC",
        p.name));
  }
  const double pm0 = m_machine_.pm0();
  const double x0 = pm0 / ksum;
  if (x0 < p.pmin - 1e-9 || x0 > p.pmax + 1e-9) {
    return std::unexpected(
        std::format("IEEEG1 '{}': initial valve {} outside [PMIN, PMAX] = "
                    "[{}, {}] (Pm0 = {}, K1 + K3 + K5 + K7 = {})",
                    p.name,
                    x0,
                    p.pmin,
                    p.pmax,
                    pm0,
                    ksum));
  }
  if (m_ll_) {
    z[m_ll_.value().pos()] = 0.0;
  }
  z[m_x_.pos()] = x0;
  for (const auto& y : m_y_) {
    z[y.pos()] = x0;
  }
  z[m_pm_.pos()] = pm0;
  m_pref_ = x0;
  m_rate_.mode = 0;
  m_valve_.mode = 0;
  return {};
}

void Ieeeg1Dae::roots(double /*t*/,
                      std::span<const double> z,
                      std::span<double> g) const
{
  const double v = rate(z).v;
  m_rate_.roots(v, g.subspan(0, 2));
  m_valve_.roots(at(z, m_x_),
                 clipped(v),
                 g.subspan(2, 2),
                 roundoff_factor(),
                 release_floor());
}

bool Ieeeg1Dae::on_root(int k, double /*t*/, std::span<double> z)
{
  if (k < 2) {
    return m_rate_.on_root(k);
  }
  const double f = clipped(rate(z).v);  // the drive of update_modes
  return m_valve_.on_root(k - 2,
                          z[m_x_.pos()],
                          f,
                          mode_hold_tol(),
                          roundoff_factor(),
                          release_floor());
}

bool Ieeeg1Dae::update_modes(double /*t*/, std::span<const double> z)
{
  const double v = rate(z).v;
  const bool a = m_rate_.update(v, mode_hold_tol());
  const bool b = m_valve_.update(
      at(z, m_x_), clipped(v), mode_hold_tol(), roundoff_factor());
  return a || b;
}

int Ieeeg1Dae::root_hold_sign(int k) const
{
  return k < 2 ? OutputClamp::hold_sign() : m_valve_.hold_sign();
}

RootPolicy Ieeeg1Dae::root_policy(int k) const
{
  return k < 2 ? OutputClamp::policy() : NonWindup::policy();
}

}  // namespace gtopt::stab
