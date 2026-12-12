// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      control_dae.cpp
 * @brief     Exciters, governor, PSS and ZIP load
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 */

#include <cmath>
#include <format>

#include <gtopt_stability/models/control_dae.hpp>

namespace gtopt::stab
{

namespace
{
double zv(std::span<const double> z, VarIdx i)
{
  return at(z, i);
}
double& zr(std::span<double> z, VarIdx i)
{
  return at(z, i);
}
/// Row owned by unknown i (its residual).
double& pr(std::span<double> phi, VarIdx i)
{
  return row(phi, eq_of(i));
}
/// |V| of a bus and d|V|/dVr, d|V|/dVi.
struct Vmag
{
  double m {}, dr {}, di {};
};
Vmag vmag(std::span<const double> z, const BusVars& bv)
{
  const double vr = zv(z, bv.vr);
  const double vi = zv(z, bv.vi);
  const double m = std::hypot(vr, vi);
  if (m <= 0.0) {
    return {.m = 0.0, .dr = 0.0, .di = 0.0};
  }
  return {.m = m, .dr = vr / m, .di = vi / m};
}
}  // namespace

// ---- limiter modes ----------------------------------------------------

void NonWindup::roots(double x, double f, std::span<double> g) const
{
  if (mode == 0) {
    g[0] = vmax - x;
    g[1] = x - vmin;
  } else if (mode > 0) {
    g[0] = f;
    g[1] = 1.0;
  } else {
    g[0] = 1.0;
    g[1] = -f;
  }
}

bool NonWindup::on_root(int k, double& x)
{
  if (mode == 0) {
    mode = k == 0 ? 1 : -1;
    x = k == 0 ? vmax : vmin;
    return true;
  }
  if ((mode > 0 && k == 0) || (mode < 0 && k == 1)) {
    mode = 0;
    return true;
  }
  return false;
}

bool NonWindup::update(double x, double f)
{
  const int old = mode;
  if (mode == 0) {
    if (x >= vmax && f > 0.0) {
      mode = 1;
    } else if (x <= vmin && f < 0.0) {
      mode = -1;
    }
  } else if ((mode > 0 && f < 0.0) || (mode < 0 && f > 0.0)) {
    mode = 0;
  }
  return mode != old;
}

void OutputClamp::roots(double u, std::span<double> g) const
{
  if (mode == 0) {
    g[0] = vmax - u;
    g[1] = u - vmin;
  } else if (mode > 0) {
    g[0] = u - vmax;
    g[1] = 1.0;
  } else {
    g[0] = 1.0;
    g[1] = vmin - u;
  }
}

bool OutputClamp::on_root(int k)
{
  if (mode == 0) {
    mode = k == 0 ? 1 : -1;
    return true;
  }
  if ((mode > 0 && k == 0) || (mode < 0 && k == 1)) {
    mode = 0;
    return true;
  }
  return false;
}

bool OutputClamp::update(double u)
{
  const int old = mode;
  if (u > vmax) {
    mode = 1;
  } else if (u < vmin) {
    mode = -1;
  } else {
    mode = 0;
  }
  return mode != old;
}

// ---- SEXS ---------------------------------------------------------------

SexsDae::SexsDae(const DaeContext& ctx, const Sexs& p, MachineDae& machine)
    : m_ctx_(ctx)
    , m_p_(p)
    , m_machine_(machine)
{
  m_lim_.vmin = p.emin;
  m_lim_.vmax = p.emax;
}

void SexsDae::declare(DaeProblem& problem)
{
  m_x1_ = problem.add_var(m_p_.name + ".x1", VarKind::differential, m_p_.tb);
  m_efd_ = problem.add_var(m_p_.name + ".efd", VarKind::differential, m_p_.te);
  m_machine_.connect_efd(m_efd_);
}

double SexsDae::input(std::span<const double> z) const
{
  const auto v = vmag(z, m_ctx_.bus_vars(m_machine_.bus()));
  const double vs = m_vs_var_.has_value() ? zv(z, m_vs_var_.value()) : 0.0;
  return m_vref_ - v.m + vs;
}

void SexsDae::residual(double /*t*/,
                       std::span<const double> z,
                       std::span<double> phi) const
{
  const double u = input(z);
  const double x1 = zv(z, m_x1_);
  pr(phi, m_x1_) += x1 - u;
  if (m_lim_.free()) {
    const double y = ((1.0 - m_p_.ta_tb) * x1) + (m_p_.ta_tb * u);
    pr(phi, m_efd_) += zv(z, m_efd_) - (m_p_.k * y);
  }
}

void SexsDae::jacobian(double /*t*/,
                       std::span<const double> z,
                       JacobianSink& jac) const
{
  const auto& bv = m_ctx_.bus_vars(m_machine_.bus());
  const auto v = vmag(z, bv);
  jac.add(eq_of(m_x1_), m_x1_, 1.0);
  jac.add(eq_of(m_x1_), bv.vr, v.dr);
  jac.add(eq_of(m_x1_), bv.vi, v.di);
  if (m_vs_var_.has_value()) {
    jac.add(eq_of(m_x1_), m_vs_var_.value(), -1.0);
  }
  const double on = m_lim_.free() ? 1.0 : 0.0;
  const double k = m_p_.k;
  const double a = m_p_.ta_tb;
  jac.add(eq_of(m_efd_), m_efd_, on);
  jac.add(eq_of(m_efd_), m_x1_, -on * k * (1.0 - a));
  jac.add(eq_of(m_efd_), bv.vr, on * k * a * v.dr);
  jac.add(eq_of(m_efd_), bv.vi, on * k * a * v.di);
  if (m_vs_var_.has_value()) {
    jac.add(eq_of(m_efd_), m_vs_var_.value(), -on * k * a);
  }
}

std::expected<void, std::string> SexsDae::initialize(std::span<double> z)
{
  if (m_p_.te <= 0.0 || m_p_.tb <= 0.0 || m_p_.k == 0.0) {
    return std::unexpected(std::string {"SEXS needs TE > 0, TB > 0, K != 0"});
  }
  const double efd0 = m_machine_.efd0();
  if (efd0 > m_p_.emax || efd0 < m_p_.emin) {
    return std::unexpected(std::format(
        "initial Efd {} outside [{}, {}]", efd0, m_p_.emin, m_p_.emax));
  }
  const double y0 = efd0 / m_p_.k;
  zr(z, m_efd_) = efd0;
  zr(z, m_x1_) = y0;
  const auto v = vmag(z, m_ctx_.bus_vars(m_machine_.bus()));
  m_vref_ = v.m + y0;
  m_lim_.mode = 0;
  return {};
}

void SexsDae::roots(double /*t*/,
                    std::span<const double> z,
                    std::span<double> g) const
{
  const double u = input(z);
  const double x1 = zv(z, m_x1_);
  const double y = ((1.0 - m_p_.ta_tb) * x1) + (m_p_.ta_tb * u);
  m_lim_.roots(zv(z, m_efd_), (m_p_.k * y) - zv(z, m_efd_), g);
}

bool SexsDae::on_root(int k, double /*t*/, std::span<double> z)
{
  return m_lim_.on_root(k, zr(z, m_efd_));
}

bool SexsDae::update_modes(double /*t*/, std::span<const double> z)
{
  const double u = input(z);
  const double x1 = zv(z, m_x1_);
  const double y = ((1.0 - m_p_.ta_tb) * x1) + (m_p_.ta_tb * u);
  return m_lim_.update(zv(z, m_efd_), (m_p_.k * y) - zv(z, m_efd_));
}

// ---- IEEET1 -------------------------------------------------------------

Ieeet1Dae::Ieeet1Dae(const DaeContext& ctx,
                     const Ieeet1& p,
                     MachineDae& machine)
    : m_ctx_(ctx)
    , m_p_(p)
    , m_machine_(machine)
{
  m_lim_.vmin = p.vrmin;
  m_lim_.vmax = p.vrmax;
  const double e1 = p.e1.value_or(0.0);
  const double s1 = p.se1.value_or(0.0);
  const double e2 = p.e2.value_or(0.0);
  const double s2 = p.se2.value_or(0.0);
  if (e1 > 0.0 && e2 > 0.0 && s1 > 0.0 && s2 > 0.0) {
    const double r = std::sqrt((s2 * e2) / (s1 * e1));
    if (std::abs(r - 1.0) > 1e-12) {
      m_sat_a_ = ((r * e1) - e2) / (r - 1.0);
      m_sat_b_ = (s1 * e1) / ((e1 - m_sat_a_) * (e1 - m_sat_a_));
    }
  }
}

std::pair<double, double> Ieeet1Dae::saturation(double e) const noexcept
{
  if (m_p_.sat_a && m_p_.sat_b) {  // exponential A·exp(B·Efd)
    const double se = *m_p_.sat_a * std::exp(*m_p_.sat_b * e);
    return {se, *m_p_.sat_b * se};
  }
  if (m_sat_b_ <= 0.0 || e <= m_sat_a_) {
    return {0.0, 0.0};
  }
  const double a = m_sat_a_;
  return {m_sat_b_ * (e - a) * (e - a) / e,
          m_sat_b_ * (e - a) * (e + a) / (e * e)};
}

void Ieeet1Dae::declare(DaeProblem& problem)
{
  const auto& p = m_p_;
  m_vm_ =
      problem.add_var(p.name + ".vm",
                      p.tr > 0.0 ? VarKind::differential : VarKind::algebraic,
                      p.tr);
  m_vr_ = problem.add_var(p.name + ".vr", VarKind::differential, p.ta);
  m_efd_ = problem.add_var(p.name + ".efd", VarKind::differential, p.te);
  m_xf_ = problem.add_var(p.name + ".xf", VarKind::differential, p.tf);
  m_machine_.connect_efd(m_efd_);
}

double Ieeet1Dae::vr_drive(std::span<const double> z) const
{
  const auto& p = m_p_;
  const double vs = m_vs_var_.has_value() ? zv(z, m_vs_var_.value()) : 0.0;
  const double vf = (p.kf / p.tf) * (zv(z, m_efd_) - zv(z, m_xf_));
  return (p.ka * (m_vref_ - zv(z, m_vm_) + vs - vf)) - zv(z, m_vr_);
}

void Ieeet1Dae::residual(double /*t*/,
                         std::span<const double> z,
                         std::span<double> phi) const
{
  const auto& p = m_p_;
  const auto v = vmag(z, m_ctx_.bus_vars(m_machine_.bus()));
  pr(phi, m_vm_) += zv(z, m_vm_) - v.m;
  if (m_lim_.free()) {
    pr(phi, m_vr_) += -vr_drive(z);
  }
  const double efd = zv(z, m_efd_);
  const auto [se, dse] = saturation(efd);
  pr(phi, m_efd_) += ((p.ke + se) * efd) - zv(z, m_vr_);
  pr(phi, m_xf_) += zv(z, m_xf_) - efd;
}

void Ieeet1Dae::jacobian(double /*t*/,
                         std::span<const double> z,
                         JacobianSink& jac) const
{
  const auto& p = m_p_;
  const auto& bv = m_ctx_.bus_vars(m_machine_.bus());
  const auto v = vmag(z, bv);
  jac.add(eq_of(m_vm_), m_vm_, 1.0);
  jac.add(eq_of(m_vm_), bv.vr, -v.dr);
  jac.add(eq_of(m_vm_), bv.vi, -v.di);
  const double on = m_lim_.free() ? 1.0 : 0.0;
  const double kk = p.ka * p.kf / p.tf;
  jac.add(eq_of(m_vr_), m_vr_, on);
  jac.add(eq_of(m_vr_), m_vm_, on * p.ka);
  jac.add(eq_of(m_vr_), m_efd_, on * kk);
  jac.add(eq_of(m_vr_), m_xf_, -on * kk);
  if (m_vs_var_.has_value()) {
    jac.add(eq_of(m_vr_), m_vs_var_.value(), -on * p.ka);
  }
  const double efd = zv(z, m_efd_);
  const auto [se, dse] = saturation(efd);
  jac.add(eq_of(m_efd_), m_efd_, p.ke + se + (dse * efd));
  jac.add(eq_of(m_efd_), m_vr_, -1.0);
  jac.add(eq_of(m_xf_), m_xf_, 1.0);
  jac.add(eq_of(m_xf_), m_efd_, -1.0);
}

std::expected<void, std::string> Ieeet1Dae::initialize(std::span<double> z)
{
  const auto& p = m_p_;
  if (p.ta <= 0.0 || p.te <= 0.0 || p.tf <= 0.0 || p.ka == 0.0) {
    return std::unexpected(
        std::string {"IEEET1 needs TA, TE, TF > 0 and KA != 0"});
  }
  const double efd0 = m_machine_.efd0();
  const auto [se, dse] = saturation(efd0);
  const double vr0 = (p.ke + se) * efd0;
  if (vr0 > p.vrmax || vr0 < p.vrmin) {
    return std::unexpected(
        std::format("initial VR {} outside [{}, {}]", vr0, p.vrmin, p.vrmax));
  }
  const auto v = vmag(z, m_ctx_.bus_vars(m_machine_.bus()));
  zr(z, m_vm_) = v.m;
  zr(z, m_vr_) = vr0;
  zr(z, m_efd_) = efd0;
  zr(z, m_xf_) = efd0;
  m_vref_ = v.m + (vr0 / p.ka);
  m_lim_.mode = 0;
  return {};
}

void Ieeet1Dae::roots(double /*t*/,
                      std::span<const double> z,
                      std::span<double> g) const
{
  m_lim_.roots(zv(z, m_vr_), vr_drive(z), g);
}

bool Ieeet1Dae::on_root(int k, double /*t*/, std::span<double> z)
{
  return m_lim_.on_root(k, zr(z, m_vr_));
}

bool Ieeet1Dae::update_modes(double /*t*/, std::span<const double> z)
{
  return m_lim_.update(zv(z, m_vr_), vr_drive(z));
}

// ---- TGOV1 ---------------------------------------------------------------

Tgov1Dae::Tgov1Dae(const DaeContext& /*ctx*/,
                   const Tgov1& p,
                   MachineDae& machine)
    : m_p_(p)
    , m_machine_(machine)
{
  m_lim_.vmin = p.vmin;
  m_lim_.vmax = p.vmax;
}

void Tgov1Dae::declare(DaeProblem& problem)
{
  m_x1_ = problem.add_var(m_p_.name + ".x1", VarKind::differential, m_p_.t1);
  m_x2_ = problem.add_var(m_p_.name + ".x2", VarKind::differential, m_p_.t3);
  m_pm_ = problem.add_var(m_p_.name + ".pm", VarKind::algebraic);
  m_machine_.connect_pm(m_pm_);
}

void Tgov1Dae::residual(double /*t*/,
                        std::span<const double> z,
                        std::span<double> phi) const
{
  const auto& p = m_p_;
  const double dw = zv(z, m_machine_.var_dw());
  const double x1 = zv(z, m_x1_);
  const double x2 = zv(z, m_x2_);
  if (m_lim_.free()) {
    pr(phi, m_x1_) += x1 - ((m_pref_ - dw) / p.r);
  }
  pr(phi, m_x2_) += x2 - x1;
  const double a = p.t2 / p.t3;
  pr(phi, m_pm_) +=
      zv(z, m_pm_) - (x2 + (a * (x1 - x2)) - (p.dt.value_or(0.0) * dw));
}

void Tgov1Dae::jacobian(double /*t*/,
                        std::span<const double> /*z*/,
                        JacobianSink& jac) const
{
  const auto& p = m_p_;
  const VarIdx dw = m_machine_.var_dw();
  const double on = m_lim_.free() ? 1.0 : 0.0;
  jac.add(eq_of(m_x1_), m_x1_, on);
  jac.add(eq_of(m_x1_), dw, on / p.r);
  jac.add(eq_of(m_x2_), m_x2_, 1.0);
  jac.add(eq_of(m_x2_), m_x1_, -1.0);
  const double a = p.t2 / p.t3;
  jac.add(eq_of(m_pm_), m_pm_, 1.0);
  jac.add(eq_of(m_pm_), m_x1_, -a);
  jac.add(eq_of(m_pm_), m_x2_, -(1.0 - a));
  jac.add(eq_of(m_pm_), dw, p.dt.value_or(0.0));
}

std::expected<void, std::string> Tgov1Dae::initialize(std::span<double> z)
{
  const auto& p = m_p_;
  if (p.t1 <= 0.0 || p.t3 <= 0.0 || p.r <= 0.0) {
    return std::unexpected(std::string {"TGOV1 needs T1, T3, R > 0"});
  }
  const double pm0 = m_machine_.pm0();
  if (pm0 > p.vmax || pm0 < p.vmin) {
    return std::unexpected(std::format(
        "initial Pm {} outside [VMIN, VMAX] = [{}, {}]", pm0, p.vmin, p.vmax));
  }
  zr(z, m_x1_) = pm0;
  zr(z, m_x2_) = pm0;
  zr(z, m_pm_) = pm0;
  m_pref_ = p.r * pm0;
  m_lim_.mode = 0;
  return {};
}

void Tgov1Dae::roots(double /*t*/,
                     std::span<const double> z,
                     std::span<double> g) const
{
  const double dw = zv(z, m_machine_.var_dw());
  const double x1 = zv(z, m_x1_);
  m_lim_.roots(x1, ((m_pref_ - dw) / m_p_.r) - x1, g);
}

bool Tgov1Dae::on_root(int k, double /*t*/, std::span<double> z)
{
  return m_lim_.on_root(k, zr(z, m_x1_));
}

bool Tgov1Dae::update_modes(double /*t*/, std::span<const double> z)
{
  const double dw = zv(z, m_machine_.var_dw());
  const double x1 = zv(z, m_x1_);
  return m_lim_.update(x1, ((m_pref_ - dw) / m_p_.r) - x1);
}

// ---- STAB1 ---------------------------------------------------------------

Stab1Dae::Stab1Dae(const DaeContext& /*ctx*/,
                   const Stab1& p,
                   MachineDae& machine)
    : m_p_(p)
    , m_machine_(machine)
    // PSS/E CONs are the ratios K/T, T1/T3, T2/T4
    , m_k_(p.k_t * p.t)
    , m_t1_(p.t1_t3 * p.t3)
    , m_t2_(p.t2_t4 * p.t4)
{
  m_clamp_.vmin = -p.hlim;
  m_clamp_.vmax = p.hlim;
}

void Stab1Dae::declare(DaeProblem& problem)
{
  m_w_ = problem.add_var(m_p_.name + ".w", VarKind::differential, m_p_.t);
  m_l1_ = problem.add_var(m_p_.name + ".l1", VarKind::differential, m_p_.t3);
  m_l2_ = problem.add_var(m_p_.name + ".l2", VarKind::differential, m_p_.t4);
  m_vs_ = problem.add_var(m_p_.name + ".vs", VarKind::algebraic);
}

double Stab1Dae::unclamped(std::span<const double> z,
                           std::array<double, 4>& g) const
{
  const auto& p = m_p_;
  const double dw = zv(z, m_machine_.var_dw());
  const double out1 = ((m_k_ * dw) - zv(z, m_w_)) / p.t;
  const std::array<double, 4> g1 {m_k_ / p.t, -1.0 / p.t, 0.0, 0.0};
  const double a1 = m_t1_ / p.t3;
  const double y1 = ((1.0 - a1) * zv(z, m_l1_)) + (a1 * out1);
  std::array<double, 4> gy1 {};
  for (std::size_t k = 0; k < 4; ++k) {
    gy1[k] = a1 * g1[k];
  }
  gy1[2] += 1.0 - a1;
  const double a2 = m_t2_ / p.t4;
  const double y2 = ((1.0 - a2) * zv(z, m_l2_)) + (a2 * y1);
  for (std::size_t k = 0; k < 4; ++k) {
    g[k] = a2 * gy1[k];
  }
  g[3] += 1.0 - a2;
  return y2;
}

void Stab1Dae::residual(double /*t*/,
                        std::span<const double> z,
                        std::span<double> phi) const
{
  const auto& p = m_p_;
  const double dw = zv(z, m_machine_.var_dw());
  const double w = zv(z, m_w_);
  const double out1 = ((m_k_ * dw) - w) / p.t;
  pr(phi, m_w_) += w - (m_k_ * dw);
  pr(phi, m_l1_) += zv(z, m_l1_) - out1;
  const double a1 = m_t1_ / p.t3;
  const double y1 = ((1.0 - a1) * zv(z, m_l1_)) + (a1 * out1);
  pr(phi, m_l2_) += zv(z, m_l2_) - y1;
  std::array<double, 4> g {};
  const double y2 = unclamped(z, g);
  pr(phi, m_vs_) += zv(z, m_vs_) - m_clamp_.out(y2);
}

void Stab1Dae::jacobian(double /*t*/,
                        std::span<const double> z,
                        JacobianSink& jac) const
{
  const auto& p = m_p_;
  const VarIdx dw = m_machine_.var_dw();
  jac.add(eq_of(m_w_), m_w_, 1.0);
  jac.add(eq_of(m_w_), dw, -m_k_);
  jac.add(eq_of(m_l1_), m_l1_, 1.0);
  jac.add(eq_of(m_l1_), dw, -m_k_ / p.t);
  jac.add(eq_of(m_l1_), m_w_, 1.0 / p.t);
  const double a1 = m_t1_ / p.t3;
  // y1 = (1 − a1) l1 + a1 out1
  jac.add(eq_of(m_l2_), m_l2_, 1.0);
  jac.add(eq_of(m_l2_), m_l1_, -(1.0 - a1));
  jac.add(eq_of(m_l2_), dw, -a1 * m_k_ / p.t);
  jac.add(eq_of(m_l2_), m_w_, a1 / p.t);
  std::array<double, 4> g {};
  const double on = m_clamp_.passes(unclamped(z, g)) ? 1.0 : 0.0;
  jac.add(eq_of(m_vs_), m_vs_, 1.0);
  jac.add(eq_of(m_vs_), dw, -on * g[0]);
  jac.add(eq_of(m_vs_), m_w_, -on * g[1]);
  jac.add(eq_of(m_vs_), m_l1_, -on * g[2]);
  jac.add(eq_of(m_vs_), m_l2_, -on * g[3]);
}

std::expected<void, std::string> Stab1Dae::initialize(std::span<double> z)
{
  const auto& p = m_p_;
  if (p.t <= 0.0 || p.t3 <= 0.0 || p.t4 <= 0.0) {
    return std::unexpected(std::string {"STAB1 needs T, T3, T4 > 0"});
  }
  zr(z, m_w_) = m_k_ * zv(z, m_machine_.var_dw());
  zr(z, m_l1_) = 0.0;
  zr(z, m_l2_) = 0.0;
  zr(z, m_vs_) = 0.0;
  m_clamp_.mode = 0;
  return {};
}

void Stab1Dae::roots(double /*t*/,
                     std::span<const double> z,
                     std::span<double> g) const
{
  std::array<double, 4> gg {};
  m_clamp_.roots(unclamped(z, gg), g);
}

bool Stab1Dae::on_root(int k, double /*t*/, std::span<double> /*z*/)
{
  return m_clamp_.on_root(k);
}

bool Stab1Dae::update_modes(double /*t*/, std::span<const double> z)
{
  std::array<double, 4> gg {};
  return m_clamp_.update(unclamped(z, gg));
}

// ---- ZIP load -------------------------------------------------------------

ZipLoadDae::ZipLoadDae(const DaeContext& ctx, Data d)
    : m_ctx_(ctx)
    , m_d_(std::move(d))
{
}

std::pair<Complex, Complex> ZipLoadDae::coef(double m) const
{
  const auto& d = m_d_;
  const double v0 = m_v0_;
  const bool low = m < d.vlow;
  const double me = low ? d.vlow : m;
  const double ap =
      (d.pz / (v0 * v0)) + (d.pi / (v0 * me)) + (d.pp / (me * me));
  const double aq =
      (d.qz / (v0 * v0)) + (d.qi / (v0 * me)) + (d.qp / (me * me));
  double dap = 0.0;
  double daq = 0.0;
  if (!low) {
    dap = (-d.pi / (v0 * m * m)) - (2.0 * d.pp / (m * m * m));
    daq = (-d.qi / (v0 * m * m)) - (2.0 * d.qp / (m * m * m));
  }
  // `m_scale_` = 1 (no shedding) multiplies bit for bit
  const double p0 = d.s0.real() * m_scale_;
  const double q0 = d.s0.imag() * m_scale_;
  return {Complex {p0 * ap, -q0 * aq}, Complex {p0 * dap, -q0 * daq}};
}

Complex ZipLoadDae::current(std::span<const double> z) const
{
  const Complex v = DaeContext::voltage(z, m_ctx_.bus_vars(m_d_.bus));
  return coef(std::abs(v)).first * v;
}

void ZipLoadDae::residual(double /*t*/,
                          std::span<const double> z,
                          std::span<double> phi) const
{
  inject(phi, m_ctx_.bus_vars(m_d_.bus), -current(z));
}

void ZipLoadDae::jacobian(double /*t*/,
                          std::span<const double> z,
                          JacobianSink& jac) const
{
  const auto& bv = m_ctx_.bus_vars(m_d_.bus);
  const Complex v = DaeContext::voltage(z, bv);
  const double m = std::abs(v);
  const auto [c, dc] = coef(m);
  const double dr = m > 0.0 ? v.real() / m : 0.0;
  const double di = m > 0.0 ? v.imag() / m : 0.0;
  // injection −I = −c V
  inject_jac(jac, bv, bv.vr, -(c + (v * dc * dr)));
  inject_jac(jac, bv, bv.vi, -((c * Complex {0.0, 1.0}) + (v * dc * di)));
}

std::expected<void, std::string> ZipLoadDae::initialize(std::span<double> z)
{
  const Complex v = DaeContext::voltage(z, m_ctx_.bus_vars(m_d_.bus));
  m_v0_ = std::abs(v);
  if (m_v0_ <= 0.0) {
    return std::unexpected(std::string {"zero load-flow voltage"});
  }
  return {};
}

// ---- limit invariant (RunReport::limit_violations) ----------------------

double SexsDae::limit_overshoot(std::span<const double> z) const
{
  return limit_overshoot_of(zv(z, m_efd_), m_lim_.vmin, m_lim_.vmax);
}

double Ieeet1Dae::limit_overshoot(std::span<const double> z) const
{
  return limit_overshoot_of(zv(z, m_vr_), m_lim_.vmin, m_lim_.vmax);
}

double Tgov1Dae::limit_overshoot(std::span<const double> z) const
{
  return limit_overshoot_of(zv(z, m_x1_), m_lim_.vmin, m_lim_.vmax);
}

double Stab1Dae::limit_overshoot(std::span<const double> z) const
{
  return limit_overshoot_of(zv(z, m_vs_), m_clamp_.vmin, m_clamp_.vmax);
}

}  // namespace gtopt::stab
