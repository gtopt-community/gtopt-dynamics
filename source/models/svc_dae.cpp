// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      svc_dae.cpp
 * @brief     Static var compensator: PSS/E CSVGN1
 * @date      2026-12-07
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 */

#include <cmath>
#include <format>
#include <utility>

#include <gtopt_stability/models/svc_dae.hpp>

namespace gtopt::stab
{

namespace
{
constexpr Complex k_j_svc {0.0, 1.0};
}  // namespace

struct SvcDae::Eval
{
  Complex v {};
  double m {0.0};  ///< |V|
  double dm_dr {0.0}, dm_di {0.0};
  double u {0.0};  ///< K (|V| − Vref)
  double y {0.0};  ///< unclamped lead-lag output
  double dy_du {0.0}, dy_dx1 {0.0}, dy_dx2 {0.0};
};

SvcDae::SvcDae(const DaeContext& ctx, Data d)
    : m_ctx_(ctx)
    , m_d_(std::move(d))
    , m_a1_(m_d_.t3 + m_d_.t4)
    , m_a2_(m_d_.t3 * m_d_.t4)
    , m_b1_(m_d_.t1 + m_d_.t2)
    , m_b2_(m_d_.t1 * m_d_.t2)
{
  m_out_.vmin = m_d_.vmin;
  m_out_.vmax = m_d_.vmax;
  m_lim_.vmin = m_d_.rmin / m_d_.mbase;
  m_lim_.vmax = 1.0;
}

void SvcDae::declare(DaeProblem& problem)
{
  const bool second = m_a2_ > 0.0;
  m_x1_ = problem.add_var(m_d_.name + ".x1",
                          second ? VarKind::differential : VarKind::algebraic,
                          second ? m_a2_ : 1.0);
  m_x2_ = problem.add_var(m_d_.name + ".x2", VarKind::differential, 1.0);
  m_r_ = problem.add_var(m_d_.name + ".r", VarKind::differential, m_d_.t5);
}

SvcDae::Eval SvcDae::eval(std::span<const double> z) const
{
  Eval e;
  e.v = DaeContext::voltage(z, m_ctx_.bus_vars(m_d_.bus));
  e.m = std::abs(e.v);
  if (e.m > 0.0) {
    e.dm_dr = e.v.real() / e.m;
    e.dm_di = e.v.imag() / e.m;
  }
  e.u = m_d_.k * (e.m - m_vref_);
  const double d = m_a2_ > 0.0 ? m_b2_ / m_a2_ : 0.0;
  e.dy_du = d;
  e.dy_dx1 = m_b1_ - (m_a1_ * d);
  e.dy_dx2 = 1.0 - d;
  e.y = (e.dy_du * e.u) + (e.dy_dx1 * at(z, m_x1_)) + (e.dy_dx2 * at(z, m_x2_));
  return e;
}

double SvcDae::clamped(double y) const noexcept
{
  return m_out_.out(y);
}

double SvcDae::susceptance(std::span<const double> z) const
{
  return (m_d_.cbase - (at(z, m_r_) * m_d_.mbase)) / m_ctx_.s_base;
}

double SvcDae::q(std::span<const double> z) const
{
  const auto v = DaeContext::voltage(z, m_ctx_.bus_vars(m_d_.bus));
  return susceptance(z) * std::norm(v);
}

void SvcDae::residual(double /*t*/,
                      std::span<const double> z,
                      std::span<double> phi) const
{
  const auto e = eval(z);
  const double x1 = at(z, m_x1_);
  const double x2 = at(z, m_x2_);
  // a2 x1' = u − a1 x1 − x2;  x2' = x1
  row(phi, eq_of(m_x1_)) += (m_a1_ * x1) + x2 - e.u;
  row(phi, eq_of(m_x2_)) -= x1;
  if (m_lim_.free()) {
    const double yc = clamped(e.y);
    row(phi, eq_of(m_r_)) += at(z, m_r_) - yc;
  }
  // a shunt susceptance B draws j B V: it injects −j B V (Q = B |V|²)
  inject(phi, m_ctx_.bus_vars(m_d_.bus), -k_j_svc * susceptance(z) * e.v);
}

void SvcDae::jacobian(double /*t*/,
                      std::span<const double> z,
                      JacobianSink& jac) const
{
  const auto& bv = m_ctx_.bus_vars(m_d_.bus);
  const auto e = eval(z);
  const double k = m_d_.k;
  jac.add_unsymmetric(eq_of(m_x1_), m_x1_, m_a1_);
  jac.add_unsymmetric(eq_of(m_x1_), m_x2_, 1.0);
  jac.add_unsymmetric(eq_of(m_x1_), bv.vr, -k * e.dm_dr);
  jac.add_unsymmetric(eq_of(m_x1_), bv.vi, -k * e.dm_di);
  jac.add_unsymmetric(eq_of(m_x2_), m_x1_, -1.0);
  // thyristor lag: free and unclamped reads y(u, x1, x2)
  const double on = m_lim_.free() ? 1.0 : 0.0;
  const double through = (m_lim_.free() && m_out_.passes(e.y)) ? 1.0 : 0.0;
  jac.add_unsymmetric(eq_of(m_r_), m_r_, on);
  jac.add_unsymmetric(eq_of(m_r_), m_x1_, -through * e.dy_dx1);
  jac.add_unsymmetric(eq_of(m_r_), m_x2_, -through * e.dy_dx2);
  jac.add_unsymmetric(eq_of(m_r_), bv.vr, -through * e.dy_du * k * e.dm_dr);
  jac.add_unsymmetric(eq_of(m_r_), bv.vi, -through * e.dy_du * k * e.dm_di);
  // I = −j B V, B = (cbase − R mbase)/S_base
  const Complex mjb = -k_j_svc * susceptance(z);
  inject_jac(jac, bv, bv.vr, mjb);
  inject_jac(jac, bv, bv.vi, mjb * k_j_svc);
  inject_jac(jac, bv, m_r_, k_j_svc * (m_d_.mbase / m_ctx_.s_base) * e.v);
}

std::expected<void, std::string> SvcDae::initialize(std::span<double> z)
{
  const auto& p = m_d_;
  if (p.mbase <= 0.0 || p.t5 <= 0.0 || p.k == 0.0) {
    return std::unexpected(
        std::string {"CSVGN1 needs MBASE > 0, T5 > 0 and K != 0"});
  }
  if (m_a1_ <= 0.0 || (m_a2_ <= 0.0 && m_b2_ != 0.0)) {
    return std::unexpected(std::string {
        "CSVGN1 lead-lag needs T3 + T4 > 0 and, with T3 T4 = 0, T1 T2 = 0"});
  }
  if (std::abs(p.s0.real()) > 1e-6) {
    return std::unexpected(std::format(
        "CSVGN1 '{}': load-flow P = {} must be 0", p.name, p.s0.real()));
  }
  const Complex v = DaeContext::voltage(z, m_ctx_.bus_vars(p.bus));
  const double m2 = std::norm(v);
  if (m2 <= 0.0) {
    return std::unexpected(std::string {"CSVGN1 bus voltage is 0"});
  }
  const double b0 = p.s0.imag() / m2;
  const double r0 = (p.cbase - (b0 * m_ctx_.s_base)) / p.mbase;
  if (r0 < m_lim_.vmin - 1e-9 || r0 > m_lim_.vmax + 1e-9 || r0 < p.vmin - 1e-9
      || r0 > p.vmax + 1e-9)
  {
    return std::unexpected(
        std::format("CSVGN1 '{}': initial reactor output {} outside its limits "
                    "(Q0 = {} Mvar, CBASE = {} Mvar, MBASE = {} Mvar)",
                    p.name,
                    r0,
                    p.s0.imag() * m_ctx_.s_base,
                    p.cbase,
                    p.mbase));
  }
  z[m_x1_.pos()] = 0.0;
  z[m_x2_.pos()] = r0;
  z[m_r_.pos()] = r0;
  m_vref_ = std::sqrt(m2) - (r0 / p.k);
  m_out_.mode = 0;
  m_lim_.mode = 0;
  return {};
}

void SvcDae::roots(double /*t*/,
                   std::span<const double> z,
                   std::span<double> g) const
{
  const auto e = eval(z);
  m_out_.roots(e.y, g.subspan(0, 2));
  const double yc = clamped(e.y);
  m_lim_.roots(at(z, m_r_),
               yc - at(z, m_r_),
               g.subspan(2, 2),
               roundoff_factor(),
               release_floor());
}

bool SvcDae::on_root(int k, double /*t*/, std::span<double> z)
{
  if (k < 2) {
    return m_out_.on_root(k);
  }
  // the drive of the update (the output clamp's mode is the current one)
  const double f = clamped(eval(z).y) - at(z, m_r_);
  return m_lim_.on_root(k - 2,
                        z[m_r_.pos()],
                        f,
                        mode_hold_tol(),
                        roundoff_factor(),
                        release_floor());
}

bool SvcDae::update_modes(double /*t*/, std::span<const double> z)
{
  const auto e = eval(z);
  const bool a = m_out_.update(e.y, mode_hold_tol());
  const double yc = clamped(e.y);
  const bool b = m_lim_.update(
      at(z, m_r_), yc - at(z, m_r_), mode_hold_tol(), roundoff_factor());
  return a || b;
}

int SvcDae::root_hold_sign(int k) const
{
  return k < 2 ? OutputClamp::hold_sign() : m_lim_.hold_sign();
}

RootPolicy SvcDae::root_policy(int k) const
{
  return k < 2 ? OutputClamp::policy() : NonWindup::policy();
}

double SvcDae::limit_overshoot(std::span<const double> z) const
{
  return limit_overshoot_of(at(z, m_r_), m_lim_.vmin, m_lim_.vmax);
}

}  // namespace gtopt::stab
