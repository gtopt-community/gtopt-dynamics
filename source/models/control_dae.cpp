// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      control_dae.cpp
 * @brief     Exciters, governor, PSS and ZIP load
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 */

#include <algorithm>
#include <cmath>
#include <format>
#include <limits>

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

void NonWindup::roots(
    double x, double f, std::span<double> g, double c, bool floor) const
{
  const double m = floor ? release_margin(x, c) : 0.0;
  if (mode == 0) {
    g[0] = vmax - x;
    g[1] = x - vmin;
  } else if (mode > 0) {
    // the release where the drive leaves the roundoff floor (zero never
    // switches a mode), read at the bound (release_margin)
    g[0] = f + m;
    g[1] = 1.0;
  } else {
    g[0] = 1.0;
    g[1] = -f + m;
  }
}

double NonWindup::release_margin(double x, double c) const noexcept
{
  // the drift of a clamped state beyond its bound: the release puts x
  // back on the bound, which moves a lag's drive (f = u − x) by as much
  // toward outside
  const double beyond =
      mode > 0 ? std::max(0.0, x - vmax) : std::max(0.0, vmin - x);
  return release_tol(x, 0.0, c) + beyond;
}

double NonWindup::release_tol(double x, double band, double c) noexcept
{
  // c unset (0) is the default, never a zero floor
  return std::max(band,
                  roundoff_factor_or_default(c)
                      * std::numeric_limits<double>::epsilon()
                      * std::max(1.0, std::abs(x)));
}

bool NonWindup::on_root(
    int k, double& x, double f, double band, double c, bool floor)
{
  if (k != 0 && k != 1) {
    return false;
  }
  const int side = k == 0 ? 1 : -1;  // the bound of root k: max / min
  // x back on the bound when beyond it (inside: left where it is)
  const auto onto_bound = [&]
  { x = k == 0 ? std::min(x, vmax) : std::max(x, vmin); };
  if (mode == 0) {
    if (static_cast<double>(side) * f < -release_tol(x, band, c)) {
      // the drive points inside: no entry (update would release it at
      // once); the state stays free, on or within its bound
      onto_bound();
      return false;
    }
    mode = side;
    x = k == 0 ? vmax : vmin;
    return true;
  }
  if (mode != side) {
    return false;  // the other root of a clamped mode is the constant 1
  }
  if (static_cast<double>(side) * f > (floor ? -release_margin(x, c) : 0.0)) {
    // the drive still points outward, or is zero within the roundoff
    // floor (zero never switches a mode), on the state put back on the
    // bound: no release
    return false;
  }
  mode = 0;
  onto_bound();
  return true;
}

bool NonWindup::update(double x, double f, double band, double c)
{
  const int old = mode;
  if (mode == 0) {
    if (x >= vmax && f > 0.0) {
      mode = 1;
    } else if (x <= vmin && f < 0.0) {
      mode = -1;
    }
  } else if (const double tol = release_tol(x, band, c);
             (mode > 0 && f < -tol) || (mode < 0 && f > tol))
  {
    // the release decided at the bound stands while f is within the band
    // (band 0: the sign, up to the roundoff floor)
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
    held = 0.0;
    return true;
  }
  if ((mode > 0 && k == 0) || (mode < 0 && k == 1)) {
    mode = 0;
    held = 0.0;
    return true;
  }
  return false;
}

bool OutputClamp::update(double u, double band)
{
  const int old = mode;
  // the decided mode stands while u is within the band of its surface
  // (with band 0 exactly the cases the re-derivation keeps)
  if (!clamp_mode_holds(mode, u, vmin, vmax, band)) {
    if (u > vmax) {
      mode = 1;
    } else if (u < vmin) {
      mode = -1;
    } else {
      mode = 0;
    }
  }
  // free and held beyond a limit (only with band > 0): the free law
  // continues out to the band, where the root (masked by the same band)
  // switches the mode; the output and its derivative stay smooth.  Not
  // reported as a change: it moves the output by less than the band,
  // which the next step's Newton absorbs, and a report could cycle a
  // re-initialisation whose u depends on the output
  held = (mode == 0 && (u > vmax || u < vmin)) ? band : 0.0;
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
  jac.add_unsymmetric(eq_of(m_x1_), m_x1_, 1.0);
  jac.add_unsymmetric(eq_of(m_x1_), bv.vr, v.dr);
  jac.add_unsymmetric(eq_of(m_x1_), bv.vi, v.di);
  if (m_vs_var_.has_value()) {
    jac.add_unsymmetric(eq_of(m_x1_), m_vs_var_.value(), -1.0);
  }
  const double on = m_lim_.free() ? 1.0 : 0.0;
  const double k = m_p_.k;
  const double a = m_p_.ta_tb;
  jac.add_unsymmetric(eq_of(m_efd_), m_efd_, on);
  jac.add_unsymmetric(eq_of(m_efd_), m_x1_, -on * k * (1.0 - a));
  jac.add_unsymmetric(eq_of(m_efd_), bv.vr, on * k * a * v.dr);
  jac.add_unsymmetric(eq_of(m_efd_), bv.vi, on * k * a * v.di);
  if (m_vs_var_.has_value()) {
    jac.add_unsymmetric(eq_of(m_efd_), m_vs_var_.value(), -on * k * a);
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
  m_lim_.roots(zv(z, m_efd_),
               (m_p_.k * y) - zv(z, m_efd_),
               g,
               roundoff_factor(),
               release_floor());
}

bool SexsDae::on_root(int k, double /*t*/, std::span<double> z)
{
  const double u = input(z);
  const double x1 = zv(z, m_x1_);
  const double y = ((1.0 - m_p_.ta_tb) * x1) + (m_p_.ta_tb * u);
  const double f = (m_p_.k * y) - zv(z, m_efd_);
  return m_lim_.on_root(
      k, zr(z, m_efd_), f, mode_hold_tol(), roundoff_factor(), release_floor());
}

bool SexsDae::update_modes(double /*t*/, std::span<const double> z)
{
  const double u = input(z);
  const double x1 = zv(z, m_x1_);
  const double y = ((1.0 - m_p_.ta_tb) * x1) + (m_p_.ta_tb * u);
  return m_lim_.update(zv(z, m_efd_),
                       (m_p_.k * y) - zv(z, m_efd_),
                       mode_hold_tol(),
                       roundoff_factor());
}

int SexsDae::root_hold_sign(int /*k*/) const
{
  return m_lim_.hold_sign();
}

RootPolicy SexsDae::root_policy(int /*k*/) const
{
  return NonWindup::policy();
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
  jac.add_unsymmetric(eq_of(m_vm_), m_vm_, 1.0);
  jac.add_unsymmetric(eq_of(m_vm_), bv.vr, -v.dr);
  jac.add_unsymmetric(eq_of(m_vm_), bv.vi, -v.di);
  const double on = m_lim_.free() ? 1.0 : 0.0;
  const double kk = p.ka * p.kf / p.tf;
  jac.add_unsymmetric(eq_of(m_vr_), m_vr_, on);
  jac.add_unsymmetric(eq_of(m_vr_), m_vm_, on * p.ka);
  jac.add_unsymmetric(eq_of(m_vr_), m_efd_, on * kk);
  jac.add_unsymmetric(eq_of(m_vr_), m_xf_, -on * kk);
  if (m_vs_var_.has_value()) {
    jac.add_unsymmetric(eq_of(m_vr_), m_vs_var_.value(), -on * p.ka);
  }
  const double efd = zv(z, m_efd_);
  const auto [se, dse] = saturation(efd);
  jac.add_unsymmetric(eq_of(m_efd_), m_efd_, p.ke + se + (dse * efd));
  jac.add_unsymmetric(eq_of(m_efd_), m_vr_, -1.0);
  jac.add_unsymmetric(eq_of(m_xf_), m_xf_, 1.0);
  jac.add_unsymmetric(eq_of(m_xf_), m_efd_, -1.0);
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
  m_lim_.roots(
      zv(z, m_vr_), vr_drive(z), g, roundoff_factor(), release_floor());
}

bool Ieeet1Dae::on_root(int k, double /*t*/, std::span<double> z)
{
  const double f = vr_drive(z);
  return m_lim_.on_root(
      k, zr(z, m_vr_), f, mode_hold_tol(), roundoff_factor(), release_floor());
}

bool Ieeet1Dae::update_modes(double /*t*/, std::span<const double> z)
{
  return m_lim_.update(
      zv(z, m_vr_), vr_drive(z), mode_hold_tol(), roundoff_factor());
}

int Ieeet1Dae::root_hold_sign(int /*k*/) const
{
  return m_lim_.hold_sign();
}

RootPolicy Ieeet1Dae::root_policy(int /*k*/) const
{
  return NonWindup::policy();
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
  jac.add_unsymmetric(eq_of(m_x1_), m_x1_, on);
  jac.add_unsymmetric(eq_of(m_x1_), dw, on / p.r);
  jac.add_unsymmetric(eq_of(m_x2_), m_x2_, 1.0);
  jac.add_unsymmetric(eq_of(m_x2_), m_x1_, -1.0);
  const double a = p.t2 / p.t3;
  jac.add_unsymmetric(eq_of(m_pm_), m_pm_, 1.0);
  jac.add_unsymmetric(eq_of(m_pm_), m_x1_, -a);
  jac.add_unsymmetric(eq_of(m_pm_), m_x2_, -(1.0 - a));
  jac.add_unsymmetric(eq_of(m_pm_), dw, p.dt.value_or(0.0));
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
  m_lim_.roots(x1,
               ((m_pref_ - dw) / m_p_.r) - x1,
               g,
               roundoff_factor(),
               release_floor());
}

bool Tgov1Dae::on_root(int k, double /*t*/, std::span<double> z)
{
  const double dw = zv(z, m_machine_.var_dw());
  const double f = ((m_pref_ - dw) / m_p_.r) - zv(z, m_x1_);
  return m_lim_.on_root(
      k, zr(z, m_x1_), f, mode_hold_tol(), roundoff_factor(), release_floor());
}

bool Tgov1Dae::update_modes(double /*t*/, std::span<const double> z)
{
  const double dw = zv(z, m_machine_.var_dw());
  const double x1 = zv(z, m_x1_);
  return m_lim_.update(
      x1, ((m_pref_ - dw) / m_p_.r) - x1, mode_hold_tol(), roundoff_factor());
}

int Tgov1Dae::root_hold_sign(int /*k*/) const
{
  return m_lim_.hold_sign();
}

RootPolicy Tgov1Dae::root_policy(int /*k*/) const
{
  return NonWindup::policy();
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
  // characteristic scales (block_scales.cpp's rule, Δω 1e-2 p.u.):
  // washout state |K|·s, its output |K|/T·s, each lead-lag max(1, a)
  const double su = k_scale_deviation_pu;
  const double s_out1 =
      m_p_.t > 0.0 ? std::abs(m_k_) / m_p_.t * su : std::abs(m_k_) * su;
  const double a1 = m_p_.t3 > 0.0 ? std::abs(m_t1_ / m_p_.t3) : 1.0;
  const double a2 = m_p_.t4 > 0.0 ? std::abs(m_t2_ / m_p_.t4) : 1.0;
  const double s_y1 = std::max(1.0, a1) * s_out1;
  const double s_y2 = std::max(1.0, a2) * s_y1;
  problem.set_var_scale(m_w_, std::abs(m_k_) * su);
  problem.set_var_scale(m_l1_, s_out1);
  problem.set_var_scale(m_l2_, s_y1);
  problem.set_var_scale(m_vs_,
                        m_p_.hlim > 0.0 ? std::min(m_p_.hlim, s_y2) : s_y2);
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
  jac.add_unsymmetric(eq_of(m_w_), m_w_, 1.0);
  jac.add_unsymmetric(eq_of(m_w_), dw, -m_k_);
  jac.add_unsymmetric(eq_of(m_l1_), m_l1_, 1.0);
  jac.add_unsymmetric(eq_of(m_l1_), dw, -m_k_ / p.t);
  jac.add_unsymmetric(eq_of(m_l1_), m_w_, 1.0 / p.t);
  const double a1 = m_t1_ / p.t3;
  // y1 = (1 − a1) l1 + a1 out1
  jac.add_unsymmetric(eq_of(m_l2_), m_l2_, 1.0);
  jac.add_unsymmetric(eq_of(m_l2_), m_l1_, -(1.0 - a1));
  jac.add_unsymmetric(eq_of(m_l2_), dw, -a1 * m_k_ / p.t);
  jac.add_unsymmetric(eq_of(m_l2_), m_w_, a1 / p.t);
  std::array<double, 4> g {};
  const double on = m_clamp_.passes(unclamped(z, g)) ? 1.0 : 0.0;
  jac.add_unsymmetric(eq_of(m_vs_), m_vs_, 1.0);
  jac.add_unsymmetric(eq_of(m_vs_), dw, -on * g[0]);
  jac.add_unsymmetric(eq_of(m_vs_), m_w_, -on * g[1]);
  jac.add_unsymmetric(eq_of(m_vs_), m_l1_, -on * g[2]);
  jac.add_unsymmetric(eq_of(m_vs_), m_l2_, -on * g[3]);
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
  return m_clamp_.update(unclamped(z, gg), mode_hold_tol());
}

int Stab1Dae::root_hold_sign(int /*k*/) const
{
  return OutputClamp::hold_sign();
}

RootPolicy Stab1Dae::root_policy(int /*k*/) const
{
  return OutputClamp::policy();
}

// ---- ZIP load -------------------------------------------------------------

ZipLoadDae::ZipLoadDae(const DaeContext& ctx, Data d)
    : m_ctx_(ctx)
    , m_d_(std::move(d))
{
}

namespace
{

/// k(x)/m² and its derivative over m of the smooth PQBRAK curve, x =
/// m/vlow: a constant-power share P = P0·k(x) draws I = P0·(k/m²)·V.
/// k = 1 (x >= 1), 1 − 2(x − 1)² (0.5 <= x < 1), 2x² (x < 0.5: constant
/// impedance, k/m² = 2/vlow²); k and dk/dx continuous at 0.5 and 1.
std::pair<double, double> zip_smooth_pq_break(double m, double vlow) noexcept
{
  const double x = m / vlow;
  if (x >= 1.0) {
    return {1.0 / (m * m), -2.0 / (m * m * m)};
  }
  if (x >= 0.5) {
    const double k = 1.0 - (2.0 * (x - 1.0) * (x - 1.0));
    const double dk = -4.0 * (x - 1.0) / vlow;
    return {k / (m * m), (dk / (m * m)) - (2.0 * k / (m * m * m))};
  }
  return {2.0 / (vlow * vlow), 0.0};
}

}  // namespace

template<bool Derivatives>
ZipLoadDae::Coef ZipLoadDae::coef(double m) const
{
  const auto& d = m_d_;
  const double v0 = m_v0_;
  // `m_scale_` = 1 (no shedding) multiplies bit for bit
  const double p0 = d.s0.real() * m_scale_;
  const double q0 = d.s0.imag() * m_scale_;
  if (constant_z()) {
    return {.c = Complex {p0 * (d.pz / (v0 * v0)), -q0 * (d.qz / (v0 * v0))}};
  }
  const bool low = m < d.vlow;
  const double me = low ? d.vlow : m;
  // the constant-power shares below vlow: constant impedance, or the C¹
  // PQBRAK curve (above vlow both forms agree)
  const bool smooth = d.smooth_pq_break && low;
  const auto [g, dg] =
      smooth ? zip_smooth_pq_break(m, d.vlow) : std::pair {0.0, 0.0};
  const auto share = [&](double z, double i, double p)
  {
    return (z / (v0 * v0)) + (i / (v0 * me)) + (smooth ? p * g : p / (me * me));
  };
  Coef out {.c = Complex {p0 * share(d.pz, d.pi, d.pp),
                          -q0 * share(d.qz, d.qi, d.qp)}};
  if constexpr (Derivatives) {
    const auto slope = [&](double i, double p)
    {
      if (low) {
        return smooth ? p * dg : 0.0;
      }
      return (-i / (v0 * m * m)) - (2.0 * p / (m * m * m));
    };
    out.dc_dm = Complex {p0 * slope(d.pi, d.pp), -q0 * slope(d.qi, d.qp)};
  }
  return out;
}

Complex ZipLoadDae::current(std::span<const double> z) const
{
  const Complex v = DaeContext::voltage(z, m_ctx_.bus_vars(m_d_.bus));
  return coef<false>(constant_z() ? 0.0 : std::abs(v)).c * v;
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
  const auto [c, dc] = coef<true>(m);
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
  // free and held beyond a limit: within the band, the held free mode
  return limit_overshoot_of(zv(z, m_vs_),
                            m_clamp_.vmin - m_clamp_.held,
                            m_clamp_.vmax + m_clamp_.held);
}

}  // namespace gtopt::stab
