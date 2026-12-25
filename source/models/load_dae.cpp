// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      load_dae.cpp
 * @brief     Voltage- and frequency-dependent static loads
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 */

#include <algorithm>
#include <cmath>
#include <format>
#include <tuple>
#include <utility>
#include <vector>

#include <gtopt_stability/models/bus_frequency.hpp>
#include <gtopt_stability/models/load_dae.hpp>

namespace gtopt::stab
{

// ---- ExpLoadDae ---------------------------------------------------------

namespace
{

/// F(k, Δf) and dF/dΔf.
std::pair<double, double> exp_load_freq(double k, double df, bool power)
{
  if (power) {
    const double f = 1.0 + df;
    if (f <= 0.0) {
      return {0.0, 0.0};
    }
    return {std::pow(f, k), k * std::pow(f, k - 1.0)};
  }
  return {1.0 + (k * df), k};
}

}  // namespace

struct ExpLoadDae::Eval
{
  Complex v {};
  /// I = c·V, c = (P − jQ)/m², m = |V|
  Complex c {};
  /// Partials of c, with derivatives only
  Complex dc_dm {}, dc_df {};
  BusFrequencyDae::Measure f {};
};

ExpLoadDae::ExpLoadDae(const DaeContext& ctx, Data d)
    : m_ctx_(ctx)
    , m_d_(std::move(d))
{
  set_voltage_factors();
}

void ExpLoadDae::set_voltage_factors()
{
  const auto& d = m_d_;
  const auto of = [this](double n) -> VoltageFactors
  {
    return {
        .in = std::pow(m_v0_, -n),
        .low = std::pow(m_vlow_ / m_v0_, n),
        .high = m_d_.vhigh.has_value() ? std::pow(m_vhigh_ / m_v0_, n) : 0.0,
    };
  };
  m_fp_ = of(d.np);
  m_fq_ = of(d.nq);
}

template<bool Derivatives>
ExpLoadDae::Eval ExpLoadDae::eval(std::span<const double> z) const
{
  const auto& d = m_d_;
  Eval e;
  e.v = DaeContext::voltage(z, m_ctx_.bus_vars(d.bus));
  double fp = 1.0;
  double fq = 1.0;
  double dfp = 0.0;
  double dfq = 0.0;
  if (const auto* m = meter()) {
    e.f = m->deviation(z);
    std::tie(fp, dfp) = exp_load_freq(d.kpf, e.f.value, d.power_form);
    std::tie(fq, dfq) = exp_load_freq(d.kqf, e.f.value, d.power_form);
  }
  // `m_scale_` = 1 (no shedding) multiplies bit for bit
  const double p0 = d.s0.real() * m_scale_;
  const double q0 = d.s0.imag() * m_scale_;
  if (m_low_ || m_high_) {
    // constant impedance at its vlow (vhigh) value: c = S(vx)/vx²
    const double vl = m_low_ ? m_vlow_ : m_vhigh_;
    const double a = p0 * (m_low_ ? m_fp_.low : m_fp_.high) / (vl * vl);
    const double b = q0 * (m_low_ ? m_fq_.low : m_fq_.high) / (vl * vl);
    e.c = Complex {a * fp, -b * fq};
    if constexpr (Derivatives) {
      e.dc_df = Complex {a * dfp, -b * dfq};
    }
    return e;
  }
  // c = S0 (m/v0)^n / m² = S0 v0^−n m^(n−2)
  const double a = p0 * m_fp_.in;
  const double b = q0 * m_fq_.in;
  if (d.np == 2.0 && d.nq == 2.0) {
    // constant impedance: m^0 = 1, no slope over m
    e.c = Complex {a * fp, -b * fq};
    if constexpr (Derivatives) {
      e.dc_df = Complex {a * dfp, -b * dfq};
    }
    return e;
  }
  const double m = std::abs(e.v);
  const double mp = std::pow(m, d.np - 2.0);
  const double mq = d.nq == d.np ? mp : std::pow(m, d.nq - 2.0);
  e.c = Complex {a * mp * fp, -b * mq * fq};
  if constexpr (Derivatives) {
    e.dc_df = Complex {a * mp * dfp, -b * mq * dfq};
    e.dc_dm = Complex {a * (d.np - 2.0) * mp / m * fp,
                       -b * (d.nq - 2.0) * mq / m * fq};
  }
  return e;
}

Complex ExpLoadDae::power(std::span<const double> z) const
{
  const auto e = eval<false>(z);
  const double m = std::abs(e.v);
  return std::conj(e.c) * m * m;
}

Complex ExpLoadDae::current(std::span<const double> z) const
{
  const auto e = eval<false>(z);
  return e.c * e.v;
}

double ExpLoadDae::frequency_deviation(std::span<const double> z) const
{
  const auto* m = meter();
  return m != nullptr ? m->deviation(z).value : 0.0;
}

void ExpLoadDae::residual(double /*t*/,
                          std::span<const double> z,
                          std::span<double> phi) const
{
  inject(phi, m_ctx_.bus_vars(m_d_.bus), -current(z));
}

void ExpLoadDae::jacobian(double /*t*/,
                          std::span<const double> z,
                          JacobianSink& jac) const
{
  const auto& bv = m_ctx_.bus_vars(m_d_.bus);
  const auto e = eval<true>(z);
  // injection −I = −c V; c depends on m, and on Δf through the
  // measurement's gradient (vr, vi of this bus and its state)
  const double m = std::abs(e.v);
  const double dr = m > 0.0 ? e.v.real() / m : 0.0;
  const double di = m > 0.0 ? e.v.imag() / m : 0.0;
  inject_jac(jac, bv, bv.vr, -(e.c + (e.v * e.dc_dm * dr)));
  inject_jac(
      jac, bv, bv.vi, -((e.c * Complex {0.0, 1.0}) + (e.v * e.dc_dm * di)));
  for (std::size_t k = 0; k < e.f.n; ++k) {
    inject_jac(jac, bv, e.f.col[k], -(e.v * e.dc_df * e.f.d[k]));
  }
}

void ExpLoadDae::roots(double /*t*/,
                       std::span<const double> z,
                       std::span<double> g) const
{
  const double m = std::abs(DaeContext::voltage(z, m_ctx_.bus_vars(m_d_.bus)));
  g[0] = m - m_vlow_;
  if (m_d_.vhigh.has_value()) {
    g[1] = m - m_vhigh_;
  }
}

bool ExpLoadDae::on_root(int k, double /*t*/, std::span<double> /*z*/)
{
  if (k == 1) {
    m_high_ = !m_high_;
  } else {
    m_low_ = !m_low_;
  }
  return true;
}

int ExpLoadDae::root_hold_sign(int k) const
{
  if (k == 1) {
    return m_high_ ? 1 : -1;
  }
  return m_low_ ? -1 : 1;
}

RootPolicy ExpLoadDae::root_policy(int /*k*/) const
{
  return RootPolicy::held(
      "|V| - vlow / |V| - vhigh: one function on both sides of the "
      "crossing");
}

bool ExpLoadDae::update_modes(double /*t*/, std::span<const double> z)
{
  const double m = std::abs(DaeContext::voltage(z, m_ctx_.bus_vars(m_d_.bus)));
  // DaeOptions::mode_hold: within the band (root scale 1) each mode
  // keeps its decision; 0 outside a run re-derives it from the sign
  const double band = mode_hold_tol();
  bool low = m < m_vlow_;
  if (band > 0.0 && std::abs(m - m_vlow_) <= band) {
    low = m_low_;
  }
  bool high = m_d_.vhigh.has_value() && m > m_vhigh_;
  if (band > 0.0 && m_d_.vhigh.has_value() && std::abs(m - m_vhigh_) <= band) {
    high = m_high_;
  }
  const bool changed = low != m_low_ || high != m_high_;
  m_low_ = low;
  m_high_ = high;
  return changed;
}

std::expected<void, std::string> ExpLoadDae::initialize(std::span<double> z)
{
  const auto& d = m_d_;
  if (d.vlow <= 0.0) {
    return std::unexpected(std::format("vlow = {} must be > 0", d.vlow));
  }
  if (d.vhigh.has_value() && !(*d.vhigh > d.vlow)) {
    return std::unexpected(
        std::format("vhigh = {} must be > vlow = {}", *d.vhigh, d.vlow));
  }
  if (frequency_dependent() && d.tf <= 0.0) {
    return std::unexpected(std::format("tf = {} must be > 0", d.tf));
  }
  if (frequency_dependent() && d.meter == nullptr) {
    return std::unexpected(
        std::string {"frequency dependent without a bus-frequency meter"});
  }
  m_v0_ = std::abs(DaeContext::voltage(z, m_ctx_.bus_vars(d.bus)));
  if (m_v0_ <= 0.0) {
    return std::unexpected(std::string {"zero load-flow voltage"});
  }
  // a load-flow point below vlow keeps the exponential form down to it
  m_vlow_ = std::min(d.vlow, m_v0_);
  // ... and one above vhigh keeps it up to it
  m_vhigh_ = d.vhigh.has_value() ? std::max(*d.vhigh, m_v0_) : 0.0;
  set_voltage_factors();
  (void)update_modes(0.0, z);
  return {};
}

// ---- ExpRecoveryLoadDae ---------------------------------------------------

namespace
{

/// k (m/v0)^alpha and its derivative in m (0 at m <= 0).
std::pair<double, double> recovery_law(double k,
                                       double v0,
                                       double alpha,
                                       double m)
{
  if (alpha == 0.0) {
    return {k, 0.0};
  }
  if (!(m > 0.0)) {
    return {0.0, 0.0};
  }
  const double f = k * std::pow(m / v0, alpha);
  return {f, alpha * f / m};
}

}  // namespace

struct ExpRecoveryLoadDae::Eval
{
  Complex v {};
  double m {0.0};
  double xp {0.0}, xq {0.0};
  double ps {0.0}, pt {0.0}, qs {0.0}, qt {0.0};  ///< at |V|
  double dps {0.0}, dpt {0.0}, dqs {0.0}, dqt {0.0};  ///< d/d|V|
  /// I = c·V, c = (P − jQ)/m²; partials of c
  Complex c {}, dc_dm {}, dc_dxp {}, dc_dxq {};
};

ExpRecoveryLoadDae::ExpRecoveryLoadDae(const DaeContext& ctx, Data d)
    : m_ctx_(ctx)
    , m_d_(std::move(d))
{
}

void ExpRecoveryLoadDae::declare(DaeProblem& problem)
{
  m_xp_ = problem.add_var(m_d_.name + ".xp", VarKind::differential, 1.0);
  m_xq_ = problem.add_var(m_d_.name + ".xq", VarKind::differential, 1.0);
}

ExpRecoveryLoadDae::Eval ExpRecoveryLoadDae::eval(
    std::span<const double> z) const
{
  const auto& d = m_d_;
  Eval e;
  e.v = DaeContext::voltage(z, m_ctx_.bus_vars(d.bus));
  e.m = std::abs(e.v);
  e.xp = at(z, m_xp_);
  e.xq = at(z, m_xq_);
  const double p0 = d.s0.real() * m_scale_;
  const double q0 = d.s0.imag() * m_scale_;
  std::tie(e.ps, e.dps) = recovery_law(p0, m_v0_, d.alpha_s, e.m);
  std::tie(e.pt, e.dpt) = recovery_law(p0, m_v0_, d.alpha_t, e.m);
  std::tie(e.qs, e.dqs) = recovery_law(q0, m_v0_, d.beta_s, e.m);
  std::tie(e.qt, e.dqt) = recovery_law(q0, m_v0_, d.beta_t, e.m);
  const Complex mj {0.0, -1.0};
  if (m_low_ || !(e.m > 0.0)) {
    // constant impedance at its vlow value
    const double vl = m_vlow_;
    const double vl2 = vl * vl;
    const double p =
        (e.xp / d.tp) + recovery_law(p0, m_v0_, d.alpha_t, vl).first;
    const double q =
        (e.xq / d.tq) + recovery_law(q0, m_v0_, d.beta_t, vl).first;
    e.c = Complex {p, -q} / vl2;
    e.dc_dxp = Complex {1.0 / (d.tp * vl2), 0.0};
    e.dc_dxq = mj / (d.tq * vl2);
    return e;
  }
  const double m2 = e.m * e.m;
  const double p = (e.xp / d.tp) + e.pt;
  const double q = (e.xq / d.tq) + e.qt;
  e.c = Complex {p, -q} / m2;
  e.dc_dxp = Complex {1.0 / (d.tp * m2), 0.0};
  e.dc_dxq = mj / (d.tq * m2);
  e.dc_dm = Complex {e.dpt - (2.0 * p / e.m), -(e.dqt - (2.0 * q / e.m))} / m2;
  return e;
}

Complex ExpRecoveryLoadDae::power(std::span<const double> z) const
{
  const auto e = eval(z);
  return std::conj(e.c) * e.m * e.m;
}

Complex ExpRecoveryLoadDae::current(std::span<const double> z) const
{
  const auto e = eval(z);
  return e.c * e.v;
}

void ExpRecoveryLoadDae::residual(double /*t*/,
                                  std::span<const double> z,
                                  std::span<double> phi) const
{
  const auto e = eval(z);
  inject(phi, m_ctx_.bus_vars(m_d_.bus), -(e.c * e.v));
  // xp' = −xp/Tp + Ps − Pt  <=>  phi = xp/Tp − Ps + Pt
  row(phi, eq_of(m_xp_)) += (e.xp / m_d_.tp) - e.ps + e.pt;
  row(phi, eq_of(m_xq_)) += (e.xq / m_d_.tq) - e.qs + e.qt;
}

void ExpRecoveryLoadDae::jacobian(double /*t*/,
                                  std::span<const double> z,
                                  JacobianSink& jac) const
{
  const auto& bv = m_ctx_.bus_vars(m_d_.bus);
  const auto e = eval(z);
  const double dr = e.m > 0.0 ? e.v.real() / e.m : 0.0;
  const double di = e.m > 0.0 ? e.v.imag() / e.m : 0.0;
  inject_jac(jac, bv, bv.vr, -(e.c + (e.v * e.dc_dm * dr)));
  inject_jac(
      jac, bv, bv.vi, -((e.c * Complex {0.0, 1.0}) + (e.v * e.dc_dm * di)));
  inject_jac(jac, bv, m_xp_, -(e.v * e.dc_dxp));
  inject_jac(jac, bv, m_xq_, -(e.v * e.dc_dxq));
  const double gp = e.dpt - e.dps;
  const double gq = e.dqt - e.dqs;
  jac.add_unsymmetric(eq_of(m_xp_), m_xp_, 1.0 / m_d_.tp);
  jac.add_unsymmetric(eq_of(m_xp_), bv.vr, gp * dr);
  jac.add_unsymmetric(eq_of(m_xp_), bv.vi, gp * di);
  jac.add_unsymmetric(eq_of(m_xq_), m_xq_, 1.0 / m_d_.tq);
  jac.add_unsymmetric(eq_of(m_xq_), bv.vr, gq * dr);
  jac.add_unsymmetric(eq_of(m_xq_), bv.vi, gq * di);
}

void ExpRecoveryLoadDae::roots(double /*t*/,
                               std::span<const double> z,
                               std::span<double> g) const
{
  g[0] = std::abs(DaeContext::voltage(z, m_ctx_.bus_vars(m_d_.bus))) - m_vlow_;
}

bool ExpRecoveryLoadDae::on_root(int /*k*/,
                                 double /*t*/,
                                 std::span<double> /*z*/)
{
  m_low_ = !m_low_;
  return true;
}

int ExpRecoveryLoadDae::root_hold_sign(int /*k*/) const
{
  return m_low_ ? -1 : 1;
}

RootPolicy ExpRecoveryLoadDae::root_policy(int /*k*/) const
{
  return RootPolicy::held(
      "|V| - vlow: one function on both sides of the crossing");
}

bool ExpRecoveryLoadDae::update_modes(double /*t*/, std::span<const double> z)
{
  const double m = std::abs(DaeContext::voltage(z, m_ctx_.bus_vars(m_d_.bus)));
  // DaeOptions::mode_hold: within the band (root scale 1) the mode keeps
  // its decision; 0 outside a run re-derives it from the sign
  const double band = mode_hold_tol();
  bool low = m < m_vlow_;
  if (band > 0.0 && std::abs(m - m_vlow_) <= band) {
    low = m_low_;
  }
  const bool changed = low != m_low_;
  m_low_ = low;
  return changed;
}

std::expected<void, std::string> ExpRecoveryLoadDae::initialize(
    std::span<double> z)
{
  const auto& d = m_d_;
  if (!(d.tp > 0.0) || !(d.tq > 0.0)) {
    return std::unexpected(
        std::format("tp = {}, tq = {} must be > 0", d.tp, d.tq));
  }
  if (!(d.vlow > 0.0)) {
    return std::unexpected(std::format("vlow = {} must be > 0", d.vlow));
  }
  m_v0_ = std::abs(DaeContext::voltage(z, m_ctx_.bus_vars(d.bus)));
  if (!(m_v0_ > 0.0)) {
    return std::unexpected(std::string {"zero load-flow voltage"});
  }
  m_vlow_ = std::min(d.vlow, m_v0_);
  // steady state: Ps = Pt at V0, so the recovery states start at 0
  at(z, m_xp_) = 0.0;
  at(z, m_xq_) = 0.0;
  (void)update_modes(0.0, z);
  return {};
}

}  // namespace gtopt::stab

// ---- MotorDae -----------------------------------------------------------

namespace gtopt::stab
{

namespace
{

constexpr Complex k_j {0.0, 1.0};

}  // namespace

struct MotorDae::Eval
{
  Complex v {};
  Complex e1 {}, e2 {};
  double s {0.0};
  Complex i {};  ///< motor current [p.u. mbase], consumed
  Complex f1 {}, f2 {};  ///< E1', E2' right-hand sides
};

MotorDae::MotorDae(const DaeContext& ctx, Data d)
    : m_ctx_(ctx)
    , m_d_(std::move(d))
{
  set_operating_power(m_d_.s0);
  const auto& p = m_d_;
  const double wb = ctx.omega_b();
  m_x0_ = p.xa + p.xm;
  m_xp_ = p.xa + (p.x1 * p.xm / (p.x1 + p.xm));
  m_t1_ = (p.x1 + p.xm) / (wb * p.r1);
  if (p.double_cage) {
    m_xpp_ = p.xa
        + (p.x1 * p.x2 * p.xm
           / ((p.x1 * p.x2) + (p.x1 * p.xm) + (p.x2 * p.xm)));
    m_t2_ = (p.x2 + (p.x1 * p.xm / (p.x1 + p.xm))) / (wb * p.r2);
  } else {
    m_xpp_ = m_xp_;
  }
}

void MotorDae::set_operating_power(Complex s0)
{
  m_d_.s0 = s0;
  if (m_d_.mbase_per_p > 0.0) {
    m_d_.mbase = m_d_.mbase_per_p * s0.real() * m_ctx_.s_base;
  }
}

void MotorDae::declare(DaeProblem& problem)
{
  const auto& n = m_d_.name;
  m_e1r_ = problem.add_var(n + ".e1.re", VarKind::differential, 1.0);
  m_e1i_ = problem.add_var(n + ".e1.im", VarKind::differential, 1.0);
  if (m_d_.double_cage) {
    m_e2r_ = problem.add_var(n + ".e2.re", VarKind::differential, 1.0);
    m_e2i_ = problem.add_var(n + ".e2.im", VarKind::differential, 1.0);
  }
  m_s_ = problem.add_var(n + ".slip", VarKind::differential, 2.0 * m_d_.h);
}

std::pair<double, double> MotorDae::load_torque(double w) const
{
  const auto& p = m_d_;
  if (w <= 0.0) {
    return {0.0, 0.0};
  }
  const double poly = p.c1 + (p.c2 * w) + (p.c3 * w * w);
  const double dpoly = p.c2 + (2.0 * p.c3 * w);
  const double pw = p.d == 0.0 ? 1.0 : std::pow(w, p.d);
  const double dpw = p.d == 0.0 ? 0.0 : p.d * std::pow(w, p.d - 1.0);
  return {m_t0_ * pw * poly, m_t0_ * ((dpw * poly) + (pw * dpoly))};
}

MotorDae::Eval MotorDae::eval(std::span<const double> z) const
{
  const double wb = m_ctx_.omega_b();
  Eval e;
  e.v = DaeContext::voltage(z, m_ctx_.bus_vars(m_d_.bus));
  e.e1 = {at(z, m_e1r_), at(z, m_e1i_)};
  e.e2 = m_d_.double_cage ? Complex {at(z, m_e2r_), at(z, m_e2i_)} : e.e1;
  e.s = at(z, m_s_);
  e.i = (e.v - e.e2) / Complex {m_d_.ra, m_xpp_};
  e.f1 = (-k_j * wb * e.s * e.e1)
      - ((e.e1 - (k_j * (m_x0_ - m_xp_) * e.i)) / m_t1_);
  if (m_d_.double_cage) {
    e.f2 = (-k_j * wb * e.s * e.e2)
        - ((e.e1 - (k_j * (m_x0_ - m_xp_) * e.i)) / m_t1_)
        + ((e.e1 - e.e2 + (k_j * (m_xp_ - m_xpp_) * e.i)) / m_t2_);
  }
  return e;
}

Complex MotorDae::current(std::span<const double> z) const
{
  const auto e = eval(z);
  return (m_scale_ * (m_d_.mbase / m_ctx_.s_base) * e.i)
      + (Complex {0.0, m_scale_ * m_bc_} * e.v);
}

double MotorDae::slip(std::span<const double> z) const
{
  return at(z, m_s_);
}

double MotorDae::te(std::span<const double> z) const
{
  const auto e = eval(z);
  return (e.e2 * std::conj(e.i)).real();
}

double MotorDae::tm(std::span<const double> z) const
{
  return load_torque(1.0 - at(z, m_s_)).first;
}

void MotorDae::residual(double /*t*/,
                        std::span<const double> z,
                        std::span<double> phi) const
{
  const auto e = eval(z);
  row(phi, eq_of(m_e1r_)) -= e.f1.real();
  row(phi, eq_of(m_e1i_)) -= e.f1.imag();
  if (m_d_.double_cage) {
    row(phi, eq_of(m_e2r_)) -= e.f2.real();
    row(phi, eq_of(m_e2i_)) -= e.f2.imag();
  }
  if (!m_locked_) {
    const double te = (e.e2 * std::conj(e.i)).real();
    row(phi, eq_of(m_s_)) += te - load_torque(1.0 - e.s).first;
  }
  inject(phi, m_ctx_.bus_vars(m_d_.bus), -current(z));
}

void MotorDae::jacobian(double /*t*/,
                        std::span<const double> z,
                        JacobianSink& jac) const
{
  const auto& bv = m_ctx_.bus_vars(m_d_.bus);
  const auto e = eval(z);
  const double wb = m_ctx_.omega_b();
  const bool dbl = m_d_.double_cage;
  const Complex zs {m_d_.ra, m_xpp_};
  const double a = m_x0_ - m_xp_;
  const double b = m_xp_ - m_xpp_;
  const double k = m_scale_ * m_d_.mbase / m_ctx_.s_base;
  const double kt = m_locked_ ? 0.0 : 1.0;  // locked: s' = 0

  // the real unknowns and their complex directions dV, dE1, dE2
  struct Col
  {
    VarIdx var;
    Complex dv, de1, de2;
  };
  const Complex zero {};
  const Complex one {1.0, 0.0};
  std::vector<Col> cols {
      {.var = bv.vr, .dv = one, .de1 = zero, .de2 = zero},
      {.var = bv.vi, .dv = k_j, .de1 = zero, .de2 = zero},
      {.var = m_e1r_, .dv = zero, .de1 = one, .de2 = dbl ? zero : one},
      {.var = m_e1i_, .dv = zero, .de1 = k_j, .de2 = dbl ? zero : k_j},
  };
  if (dbl) {
    cols.push_back({.var = m_e2r_, .dv = zero, .de1 = zero, .de2 = one});
    cols.push_back({.var = m_e2i_, .dv = zero, .de1 = zero, .de2 = k_j});
  }
  for (const auto& c : cols) {
    const Complex di = (c.dv - c.de2) / zs;
    const Complex df1 =
        (-k_j * wb * e.s * c.de1) - ((c.de1 - (k_j * a * di)) / m_t1_);
    jac.add_unsymmetric(eq_of(m_e1r_), c.var, -df1.real());
    jac.add_unsymmetric(eq_of(m_e1i_), c.var, -df1.imag());
    if (dbl) {
      const Complex df2 = (-k_j * wb * e.s * c.de2)
          - ((c.de1 - (k_j * a * di)) / m_t1_)
          + ((c.de1 - c.de2 + (k_j * b * di)) / m_t2_);
      jac.add_unsymmetric(eq_of(m_e2r_), c.var, -df2.real());
      jac.add_unsymmetric(eq_of(m_e2i_), c.var, -df2.imag());
    }
    const double dte =
        ((c.de2 * std::conj(e.i)) + (e.e2 * std::conj(di))).real();
    jac.add_unsymmetric(eq_of(m_s_), c.var, kt * dte);
    // consumed current k I + j b_c V (b_c > 0 capacitive)
    inject_jac(
        jac, bv, c.var, -((k * di) + (Complex {0.0, m_scale_ * m_bc_} * c.dv)));
  }
  // slip column
  const Complex df1_ds = -k_j * wb * e.e1;
  jac.add_unsymmetric(eq_of(m_e1r_), m_s_, -df1_ds.real());
  jac.add_unsymmetric(eq_of(m_e1i_), m_s_, -df1_ds.imag());
  if (dbl) {
    const Complex df2_ds = -k_j * wb * e.e2;
    jac.add_unsymmetric(eq_of(m_e2r_), m_s_, -df2_ds.real());
    jac.add_unsymmetric(eq_of(m_e2i_), m_s_, -df2_ds.imag());
  }
  // Te − Tm(1 − s): d/ds = + dTm/dω
  jac.add_unsymmetric(eq_of(m_s_), m_s_, kt * load_torque(1.0 - e.s).second);
}

double MotorDae::standstill_torque() const noexcept
{
  return m_d_.d == 0.0 ? m_t0_ * m_d_.c1 : 0.0;
}

void MotorDae::roots(double /*t*/,
                     std::span<const double> z,
                     std::span<double> g) const
{
  // free: ω = 1 − s reaching 0; locked: Te − Tm(0+) reaching 0
  g[0] = m_locked_ ? te(z) - standstill_torque() : 1.0 - at(z, m_s_);
}

bool MotorDae::on_root(int /*k*/, double /*t*/, std::span<double> z)
{
  if (m_locked_) {
    m_locked_ = false;
    return true;
  }
  if (standstill_torque() <= 0.0 || te(z) >= standstill_torque()) {
    return false;  // Tm → 0 or Te ≥ Tm at ω = 0: it cannot reverse
  }
  m_locked_ = true;
  z[m_s_.pos()] = 1.0;
  return true;
}

bool MotorDae::update_modes(double /*t*/, std::span<const double> z)
{
  // locked, the release decided at Te = Tm(0+) stands within the band
  const double band = m_locked_ ? mode_hold_tol() : 0.0;
  const bool locked = at(z, m_s_) >= 1.0 && standstill_torque() > 0.0
      && te(z) - standstill_torque() < band;
  const bool changed = locked != m_locked_;
  m_locked_ = locked;
  return changed;
}

int MotorDae::root_hold_sign(int /*k*/) const
{
  // locked: Te − Tm(0+) < 0 while it holds; free: the speed root guards
  // ω = 1 − s itself (sign 0, never masked)
  return m_locked_ ? -1 : 0;
}

RootPolicy MotorDae::root_policy(int /*k*/) const
{
  return RootPolicy::held(
      "locked rotor: Te - Tm(0+) held while locked; free: omega = 1 - s "
      "reaching 0 guards the state itself (sign 0)");
}

Complex MotorDae::steady_current(double s, Complex v) const
{
  // E1' = 0: E1 = j a I/(1 + j ω_b s T'0); E2 = V − zs I; E2' = 0 is
  // linear in I: solve c_i I = c_v V
  const double wb = m_ctx_.omega_b();
  const Complex zs {m_d_.ra, m_xpp_};
  const double a = m_x0_ - m_xp_;
  const Complex g1 = k_j * a / (1.0 + (k_j * wb * s * m_t1_));  // E1 = g1 I
  if (!m_d_.double_cage) {
    // single cage: E1 = E2 = V − zs I
    return v / (zs + g1);
  }
  const double b = m_xp_ - m_xpp_;
  // E1' = 0 turns the E1' terms of E2' into +j ω_b s E1:
  // m (V − zs I) − m g1 I + j b I/T''0 = 0, m = −j ω_b s − 1/T''0
  const Complex m = (-k_j * wb * s) - (1.0 / m_t2_);
  return -(m * v) / ((-m * (zs + g1)) + (k_j * b / m_t2_));
}

std::expected<void, std::string> MotorDae::initialize(std::span<double> z)
{
  const auto& p = m_d_;
  if (p.mbase <= 0.0 || p.h <= 0.0 || p.r1 <= 0.0 || p.xm <= 0.0
      || (p.double_cage && p.r2 <= 0.0))
  {
    return std::unexpected(
        std::string {"motor needs mbase, h, r1, xm (and r2) > 0"});
  }
  const Complex v = DaeContext::voltage(z, m_ctx_.bus_vars(p.bus));
  const double pm = p.s0.real() * m_ctx_.s_base / p.mbase;
  if (pm <= 0.0) {
    return std::unexpected(std::format("motor P = {} must be > 0", pm));
  }
  const auto pe = [&](double s)
  { return (v * std::conj(steady_current(s, v))).real(); };
  // the breakdown slip: P(s) rises from s = 0 to its maximum
  constexpr int k_grid = 400;
  double s_hi = 0.0;
  double p_hi = pe(0.0);
  for (int i = 1; i <= k_grid; ++i) {
    const double s = static_cast<double>(i) / k_grid;
    const double ps = pe(s);
    if (ps < p_hi) {
      break;
    }
    s_hi = s;
    p_hi = ps;
  }
  if (pm > p_hi || pe(0.0) > pm) {
    return std::unexpected(std::format(
        "motor '{}': P = {} p.u. outside the steady-state range [{}, {}] at "
        "|V| = {}",
        p.name,
        pm,
        pe(0.0),
        p_hi,
        std::abs(v)));
  }
  double lo = 0.0;
  double hi = s_hi;
  for (int it = 0; it < 200 && hi - lo > 1e-15; ++it) {
    const double mid = 0.5 * (lo + hi);
    (pe(mid) < pm ? lo : hi) = mid;
  }
  m_s0_ = 0.5 * (lo + hi);
  const Complex i = steady_current(m_s0_, v);
  const Complex zs {p.ra, m_xpp_};
  const Complex e2 = v - (zs * i);
  const Complex e1 = p.double_cage ? k_j * (m_x0_ - m_xp_) * i
          / (1.0 + (k_j * m_ctx_.omega_b() * m_s0_ * m_t1_))
                                   : e2;
  at(z, m_e1r_) = e1.real();
  at(z, m_e1i_) = e1.imag();
  if (p.double_cage) {
    at(z, m_e2r_) = e2.real();
    at(z, m_e2i_) = e2.imag();
  }
  at(z, m_s_) = m_s0_;
  // T0 such that Tm(ω0) = Te0
  const double te0 = (e2 * std::conj(i)).real();
  m_t0_ = 1.0;
  const double tl = load_torque(1.0 - m_s0_).first;
  if (tl <= 0.0) {
    return std::unexpected(std::format(
        "motor '{}': load torque law is 0 at the initial speed", p.name));
  }
  m_t0_ = te0 / tl;
  // Q difference → constant shunt: Q0 = Qm − b V²
  const double qm = (v * std::conj(i)).imag() * p.mbase / m_ctx_.s_base;
  m_bc_ = (qm - p.s0.imag()) / std::norm(v);
  return {};
}

}  // namespace gtopt::stab
