// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      machine_dae.cpp
 * @brief     Synchronous machine models (analytic Jacobians)
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 */

#include <array>
#include <cmath>
#include <format>
#include <span>
#include <stdexcept>
#include <string_view>
#include <utility>
#include <vector>

#include <gtopt_stability/models/machine_dae.hpp>

namespace gtopt::stab
{

std::optional<SwingForm> parse_swing(std::string_view s)
{
  if (s == "pss_e") {
    return SwingForm::pss_e;
  }
  if (s == "torque") {
    return SwingForm::torque;
  }
  if (s == "power") {
    return SwingForm::power;
  }
  if (s == "torque_terminal") {
    return SwingForm::torque_terminal;
  }
  if (s == "power_terminal") {
    return SwingForm::power_terminal;
  }
  return std::nullopt;
}

namespace
{

Grad unit_grad(int s)
{
  Grad g {};
  g[static_cast<std::size_t>(s)] = 1.0;
  return g;
}

Grad axpy(double a, const Grad& x, const Grad& y)
{
  Grad r {};
  for (std::size_t k = 0; k < r.size(); ++k) {
    r[k] = (a * x[k]) + y[k];
  }
  return r;
}

Grad scaled(double a, const Grad& x)
{
  Grad r {};
  for (std::size_t k = 0; k < r.size(); ++k) {
    r[k] = a * x[k];
  }
  return r;
}

/// Dense LU with partial pivoting, in place; false when singular.
bool machine_dense_solve(std::span<double> a, std::span<double> b, int n)
{
  const auto un = static_cast<std::size_t>(n);
  for (std::size_t k = 0; k < un; ++k) {
    std::size_t p = k;
    for (std::size_t i = k + 1; i < un; ++i) {
      if (std::abs(a[(i * un) + k]) > std::abs(a[(p * un) + k])) {
        p = i;
      }
    }
    if (std::abs(a[(p * un) + k]) < 1e-300) {
      return false;
    }
    if (p != k) {
      for (std::size_t j = 0; j < un; ++j) {
        std::swap(a[(k * un) + j], a[(p * un) + j]);
      }
      std::swap(b[k], b[p]);
    }
    for (std::size_t i = k + 1; i < un; ++i) {
      const double f = a[(i * un) + k] / a[(k * un) + k];
      for (std::size_t j = k; j < un; ++j) {
        a[(i * un) + j] -= f * a[(k * un) + j];
      }
      b[i] -= f * b[k];
    }
  }
  for (std::size_t kk = un; kk-- > 0;) {
    double s = b[kk];
    for (std::size_t j = kk + 1; j < un; ++j) {
      s -= a[(kk * un) + j] * b[j];
    }
    b[kk] = s / a[(kk * un) + kk];
  }
  return true;
}

}  // namespace

StatorEval solve_stator(double delta,
                        double vr,
                        double vi,
                        double ed,
                        const Grad& g_ed,
                        double eq,
                        const Grad& g_eq,
                        double ra,
                        double x)
{
  StatorEval s;
  const double sd = std::sin(delta);
  const double cd = std::cos(delta);
  s.vd = (vr * sd) - (vi * cd);
  s.vq = (vr * cd) + (vi * sd);
  s.g_vd[k_slot_delta] = s.vq;
  s.g_vd[k_slot_vr] = sd;
  s.g_vd[k_slot_vi] = -cd;
  s.g_vq[k_slot_delta] = -s.vd;
  s.g_vq[k_slot_vr] = cd;
  s.g_vq[k_slot_vi] = sd;

  const double a = s.vd - ed;
  const double b = s.vq - eq;
  const double det = (ra * ra) + (x * x);
  s.id = ((-ra * a) - (x * b)) / det;
  s.iq = ((x * a) - (ra * b)) / det;
  for (std::size_t k = 0; k < s.g_id.size(); ++k) {
    const double ga = s.g_vd[k] - g_ed[k];
    const double gb = s.g_vq[k] - g_eq[k];
    s.g_id[k] = ((-ra * ga) - (x * gb)) / det;
    s.g_iq[k] = ((x * ga) - (ra * gb)) / det;
  }
  s.pe = (s.vd * s.id) + (s.vq * s.iq);
  s.te = s.pe + (ra * ((s.id * s.id) + (s.iq * s.iq)));
  for (std::size_t k = 0; k < s.g_pe.size(); ++k) {
    s.g_pe[k] = (s.id * s.g_vd[k]) + (s.vd * s.g_id[k]) + (s.iq * s.g_vq[k])
        + (s.vq * s.g_iq[k]);
    s.g_te[k] =
        s.g_pe[k] + (2.0 * ra * ((s.id * s.g_id[k]) + (s.iq * s.g_iq[k])));
  }
  return s;
}

// ---- MachineDae ------------------------------------------------------

MachineDae::MachineDae(const DaeContext& ctx, Common c)
    : m_ctx_(ctx)
    , m_c_(std::move(c))
{
}

void MachineDae::declare(DaeProblem& problem)
{
  m_delta_ = problem.add_var(m_c_.name + ".delta", VarKind::differential, 1.0);
  // infinite inertia: Δω' = −Δω from Δω = 0 keeps it at 0 (mass 1)
  m_dw_ = problem.add_var(m_c_.name + ".dw",
                          VarKind::differential,
                          m_c_.infinite_inertia ? 1.0 : 2.0 * m_c_.h);
  // characteristic scales: δ 1 rad (the default), Δω 1e-2 p.u.
  problem.set_var_scale(m_dw_, k_scale_deviation_pu);
  // delta / omega: a 2x2 pivot pair of the gtopt-lu (--lu-block-pivots;
  // the delta row's own entry is alpha alone: dF/d(delta) = alpha)
  problem.declare_pivot_pair(m_delta_, m_dw_);
  const auto& bv = m_ctx_.bus_vars(m_c_.bus);
  m_slot_col_[k_slot_delta] = m_delta_;
  m_slot_col_[k_slot_vr] = bv.vr;
  m_slot_col_[k_slot_vi] = bv.vi;
  declare_states(problem);
}

double MachineDae::efd(std::span<const double> z) const
{
  return m_efd_var_.has_value() ? zval(z, m_efd_var_.value()) : m_efd0_;
}

double MachineDae::pm(std::span<const double> z) const
{
  // `m_pm_scale_` = 1 (no runback) multiplies bit for bit
  return (m_pm_var_.has_value() ? zval(z, m_pm_var_.value()) : m_pm0_)
      * m_pm_scale_;
}

StatorEval MachineDae::stator(std::span<const double> z) const
{
  double ed = 0.0;
  double eq = 0.0;
  Grad g_ed {};
  Grad g_eq {};
  emfs(z, ed, g_ed, eq, g_eq);
  const auto& bv = m_ctx_.bus_vars(m_c_.bus);
  return solve_stator(zval(z, m_delta_),
                      zval(z, bv.vr),
                      zval(z, bv.vi),
                      ed,
                      g_ed,
                      eq,
                      g_eq,
                      m_c_.ra,
                      xpp());
}

std::pair<double, double> MachineDae::emf(std::span<const double> z) const
{
  double ed = 0.0;
  double eq = 0.0;
  Grad g_ed {};
  Grad g_eq {};
  emfs(z, ed, g_ed, eq, g_eq);
  return {ed, eq};
}

Complex MachineDae::current(std::span<const double> z) const
{
  return current(z, stator(z));
}

Complex MachineDae::current(std::span<const double> z,
                            const StatorEval& s) const
{
  const double k = m_c_.mbase / m_ctx_.s_base;
  const double d = zval(z, m_delta_);
  return k * Complex {s.iq, -s.id} * std::polar(1.0, d);
}

void SignalValue::add(VarIdx c, double v)
{
  for (std::size_t i = 0; i < n; ++i) {
    if (col[i] == c) {
      d[i] += v;
      return;
    }
  }
  if (n == k_max) {
    throw std::logic_error("SignalValue: too many columns");
  }
  col[n] = c;
  d[n] = v;
  ++n;
}

void MachineDae::add_grad(SignalValue& out, const Grad& g, double scale) const
{
  const int ns = k_slot_x0 + m_num_state_slots_;
  for (int s = 0; s < ns; ++s) {
    out.add(col(s), scale * g[static_cast<std::size_t>(s)]);
  }
}

double MachineDae::f_nominal() const noexcept
{
  return m_ctx_.f_base;
}

bool MachineDae::has_signal(MachineSignal sig) const noexcept
{
  return sig != MachineSignal::ifd || has_field();
}

std::optional<SignalValue> MachineDae::signal(MachineSignal sig,
                                              std::span<const double> z,
                                              bool initializing) const
{
  SignalValue out;
  // the shaft power of the swing equation, a runback included (pm())
  const auto pm_into = [&](double sign)
  {
    const double scale = sign * m_pm_scale_;
    if (!initializing && m_pm_var_.has_value()) {
      out.value += scale * zval(z, m_pm_var_.value());
      out.add(m_pm_var_.value(), scale);
    } else {
      out.value += scale * m_pm0_;
    }
  };
  switch (sig) {
    case MachineSignal::pm:
      pm_into(1.0);
      return out;
    case MachineSignal::pe: {
      const auto s = stator(z);
      out.value = s.pe;
      add_grad(out, s.g_pe, 1.0);
      return out;
    }
    case MachineSignal::pacc: {
      // the electrical power of the swing equation: the air-gap power
      // T_e = P_e + Ra·I², P_e in the *_terminal forms; 0 at the steady
      // state either way
      const auto s = stator(z);
      const bool air_gap = swing_air_gap(m_c_.swing);
      out.value = -(air_gap ? s.te : s.pe);
      add_grad(out, air_gap ? s.g_te : s.g_pe, -1.0);
      pm_into(1.0);
      return out;
    }
    case MachineSignal::ifd: {
      const auto s = stator(z);
      if (!field_current(z, s, out)) {
        return std::nullopt;
      }
      return out;
    }
    case MachineSignal::qe: {
      // S = (vq − j vd)(iq − j id)*: Q = vq·id − vd·iq
      const auto s = stator(z);
      out.value = (s.vq * s.id) - (s.vd * s.iq);
      const int ns = k_slot_x0 + m_num_state_slots_;
      for (int sl = 0; sl < ns; ++sl) {
        const auto u = static_cast<std::size_t>(sl);
        out.add(col(sl),
                (s.g_vq[u] * s.id) + (s.vq * s.g_id[u]) - (s.g_vd[u] * s.iq)
                    - (s.vd * s.g_iq[u]));
      }
      return out;
    }
    case MachineSignal::id:
    case MachineSignal::iq: {
      const auto s = stator(z);
      const bool d = sig == MachineSignal::id;
      out.value = d ? s.id : s.iq;
      add_grad(out, d ? s.g_id : s.g_iq, 1.0);
      return out;
    }
    case MachineSignal::it_re:
    case MachineSignal::it_im: {
      // I = (iq − j id) e^{jδ}, machine base (current() times S_b / S_m)
      const auto s = stator(z);
      const double d = zval(z, m_delta_);
      const double sd = std::sin(d);
      const double cd = std::cos(d);
      const bool re = sig == MachineSignal::it_re;
      out.value = re ? (s.iq * cd) + (s.id * sd) : (s.iq * sd) - (s.id * cd);
      const int ns = k_slot_x0 + m_num_state_slots_;
      for (int sl = 0; sl < ns; ++sl) {
        const auto u = static_cast<std::size_t>(sl);
        double v = re ? (s.g_iq[u] * cd) + (s.g_id[u] * sd)
                      : (s.g_iq[u] * sd) - (s.g_id[u] * cd);
        if (sl == k_slot_delta) {
          v += re ? (-s.iq * sd) + (s.id * cd) : (s.iq * cd) + (s.id * sd);
        }
        out.add(col(sl), v);
      }
      return out;
    }
  }
  return std::nullopt;
}

int MachineDae::find_signal(std::string_view sig) const noexcept
{
  constexpr std::array<std::pair<std::string_view, MachineSignal>, 9> k_names {{
      {"pe", MachineSignal::pe},
      {"pm", MachineSignal::pm},
      {"pacc", MachineSignal::pacc},
      {"ifd", MachineSignal::ifd},
      {"it_re", MachineSignal::it_re},
      {"it_im", MachineSignal::it_im},
      {"qe", MachineSignal::qe},
      {"id", MachineSignal::id},
      {"iq", MachineSignal::iq},
  }};
  if (sig == "dw") {
    return k_signal_dw;
  }
  for (const auto& [n, s] : k_names) {
    if (n == sig) {
      return static_cast<int>(s);
    }
  }
  return -1;
}

bool MachineDae::has_signal(int id) const noexcept
{
  return id == k_signal_dw || has_signal(static_cast<MachineSignal>(id));
}

MaybeVar MachineDae::signal_var(int id) const noexcept
{
  return id == k_signal_dw ? MaybeVar {m_dw_} : MaybeVar {};
}

std::optional<SignalValue> MachineDae::signal_value(int id,
                                                    std::span<const double> z,
                                                    bool initializing) const
{
  if (id == k_signal_dw) {
    SignalValue out;
    out.value = zval(z, m_dw_);
    out.add(m_dw_, 1.0);
    return out;
  }
  return signal(static_cast<MachineSignal>(id), z, initializing);
}

int MachineDae::find_sink(std::string_view sig) const noexcept
{
  if (sig == "efd") {
    return k_sink_efd;
  }
  if (sig == "pm") {
    return k_sink_pm;
  }
  return -1;
}

bool MachineDae::connect_sink(int id, VarIdx var)
{
  auto& port = id == k_sink_efd ? m_efd_var_ : m_pm_var_;
  if (port.has_value()) {
    return false;
  }
  port = var;
  return true;
}

double MachineDae::sink_initial(int id) const
{
  return id == k_sink_efd ? efd0() : pm0();
}

void MachineDae::emit_grad(JacobianSink& jac,
                           VarIdx row,
                           const Grad& g,
                           double scale) const
{
  const int ns = k_slot_x0 + m_num_state_slots_;
  for (int s = 0; s < ns; ++s) {
    jac.add_unsymmetric(eq_of(row), col(s), scale * g[static_cast<std::size_t>(s)]);
  }
}

void MachineDae::residual(double /*t*/,
                          std::span<const double> z,
                          std::span<double> phi) const
{
  const auto s = stator(z);
  const double dw = zval(z, m_dw_);
  const double p_m = pm(z);
  prow(phi, m_delta_) += -m_ctx_.omega_b() * dw;
  double acc = 0.0;
  if (m_c_.infinite_inertia) {
    prow(phi, m_dw_) += dw;
    inject(phi, m_ctx_.bus_vars(m_c_.bus), current(z, s));
    state_residual(z, s, phi);
    return;
  }
  switch (m_c_.swing) {
    case SwingForm::pss_e:
      acc = ((p_m - (m_c_.d * dw)) / (1.0 + dw)) - s.te;
      break;
    case SwingForm::torque:
      acc = (p_m / (1.0 + dw)) - s.te - (m_c_.d * dw);
      break;
    case SwingForm::power:
      acc = p_m - s.te - (m_c_.d * dw);
      break;
    case SwingForm::torque_terminal:
      acc = (p_m / (1.0 + dw)) - s.pe - (m_c_.d * dw);
      break;
    case SwingForm::power_terminal:
      acc = p_m - s.pe - (m_c_.d * dw);
      break;
  }
  prow(phi, m_dw_) += -acc;
  inject(phi, m_ctx_.bus_vars(m_c_.bus), current(z, s));
  state_residual(z, s, phi);
}

void MachineDae::jacobian(double /*t*/,
                          std::span<const double> z,
                          JacobianSink& jac) const
{
  const auto s = stator(z);
  const double dw = zval(z, m_dw_);
  const double p_m = pm(z);
  const double opw = 1.0 + dw;

  // δ' = ω_b Δω
  jac.add_unsymmetric(eq_of(m_delta_), m_dw_, -m_ctx_.omega_b());

  // swing (infinite inertia: Δω' = −Δω, no torque coupling)
  double d_dw = 0.0;
  double d_pm = 0.0;
  const Grad* g_el = swing_air_gap(m_c_.swing) ? &s.g_te : &s.g_pe;
  const double coupled = m_c_.infinite_inertia ? 0.0 : 1.0;
  switch (m_c_.swing) {
    case SwingForm::pss_e:
      d_dw = (m_c_.d + p_m) / (opw * opw);
      d_pm = -1.0 / opw;
      break;
    case SwingForm::torque:
    case SwingForm::torque_terminal:
      d_dw = (p_m / (opw * opw)) + m_c_.d;
      d_pm = -1.0 / opw;
      break;
    case SwingForm::power:
    case SwingForm::power_terminal:
      d_dw = m_c_.d;
      d_pm = -1.0;
      break;
  }
  jac.add_unsymmetric(eq_of(m_dw_), m_dw_, (coupled * d_dw) + (1.0 - coupled));
  if (m_pm_var_.has_value()) {
    jac.add_unsymmetric(eq_of(m_dw_), m_pm_var_.value(), coupled * d_pm * m_pm_scale_);
  }
  emit_grad(jac, m_dw_, *g_el, coupled);

  // injection I = k (iq − j id) e^{jδ}
  const double k = m_c_.mbase / m_ctx_.s_base;
  const double d = zval(z, m_delta_);
  const double sd = std::sin(d);
  const double cd = std::cos(d);
  const auto& bv = m_ctx_.bus_vars(m_c_.bus);
  const int ns = k_slot_x0 + m_num_state_slots_;
  for (int sl = 0; sl < ns; ++sl) {
    const auto u = static_cast<std::size_t>(sl);
    double dir = k * ((s.g_iq[u] * cd) + (s.g_id[u] * sd));
    double dii = k * ((s.g_iq[u] * sd) - (s.g_id[u] * cd));
    if (sl == k_slot_delta) {
      dir += k * ((-s.iq * sd) + (s.id * cd));
      dii += k * ((s.iq * cd) + (s.id * sd));
    }
    inject_jac(jac, bv, col(sl), Complex {dir, dii});
  }
  state_jacobian(z, s, jac);
}

std::expected<void, std::string> MachineDae::initialize(std::span<double> z)
{
  const Complex v = DaeContext::voltage(z, m_ctx_.bus_vars(m_c_.bus));
  if (std::abs(v) < 1e-6) {
    return std::unexpected(std::string {"zero terminal voltage"});
  }
  const Complex i_sys = std::conj(m_c_.s0 / v);
  const Complex i = i_sys * (m_ctx_.s_base / m_c_.mbase);
  at(z, m_dw_) = 0.0;
  if (auto r = init_states(z, v, i); !r) {
    return r;
  }
  const auto s = stator(z);
  m_pm0_ = swing_air_gap(m_c_.swing) ? s.te : s.pe;
  return {};
}

// ---- GENCLS ----------------------------------------------------------

GenclsDae::GenclsDae(const DaeContext& ctx, Common c, double xdp)
    : MachineDae(ctx, std::move(c))
    , m_xdp_(xdp)
{
}

void GenclsDae::emfs(std::span<const double> /*z*/,
                     double& ed,
                     Grad& g_ed,
                     double& eq,
                     Grad& g_eq) const
{
  ed = 0.0;
  eq = m_e_;
  g_ed = {};
  g_eq = {};
}

std::expected<void, std::string> GenclsDae::init_states(std::span<double> z,
                                                        Complex v,
                                                        Complex i)
{
  const Complex e = v + (Complex {m_c_.ra, m_xdp_} * i);
  at(z, m_delta_) = std::arg(e);
  m_e_ = std::abs(e);
  m_efd0_ = m_e_;
  return {};
}

// ---- Sixth -----------------------------------------------------------

SixthDae::SixthDae(const DaeContext& ctx, Common c, Sixth p)
    : MachineDae(ctx, std::move(c))
    , m_p_(std::move(p))
{
}

void SixthDae::declare_states(DaeProblem& problem)
{
  m_eqp_ =
      problem.add_var(m_c_.name + ".eqp", VarKind::differential, m_p_.td0p);
  m_edp_ =
      problem.add_var(m_c_.name + ".edp", VarKind::differential, m_p_.tq0p);
  m_eqpp_ =
      problem.add_var(m_c_.name + ".eqpp", VarKind::differential, m_p_.td0pp);
  m_edpp_ =
      problem.add_var(m_c_.name + ".edpp", VarKind::differential, m_p_.tq0pp);
  m_slot_col_[k_slot_x0] = m_eqpp_;
  m_slot_col_[k_slot_x1] = m_edpp_;
  m_num_state_slots_ = 2;
}

void SixthDae::emfs(std::span<const double> z,
                    double& ed,
                    Grad& g_ed,
                    double& eq,
                    Grad& g_eq) const
{
  eq = zval(z, m_eqpp_);
  ed = zval(z, m_edpp_);
  g_eq = unit_grad(k_slot_x0);
  g_ed = unit_grad(k_slot_x1);
}

void SixthDae::state_residual(std::span<const double> z,
                              const StatorEval& s,
                              std::span<double> phi) const
{
  const auto& p = m_p_;
  const double xqpp = p.xdpp;
  prow(phi, m_eqp_) += zval(z, m_eqp_) + (s.id * (p.xd - p.xdp)) - efd(z);
  prow(phi, m_edp_) += zval(z, m_edp_) - (s.iq * (p.xq - p.xqp));
  prow(phi, m_eqpp_) +=
      zval(z, m_eqpp_) - zval(z, m_eqp_) + (s.id * (p.xdp - p.xdpp));
  prow(phi, m_edpp_) +=
      zval(z, m_edpp_) - zval(z, m_edp_) - (s.iq * (p.xqp - xqpp));
}

bool SixthDae::field_current(std::span<const double> z,
                             const StatorEval& s,
                             SignalValue& out) const
{
  // T'd0 e'q' = Efd − (e'q + (Xd − X'd) Id): XadIfd = e'q + (Xd − X'd) Id
  const auto& p = m_p_;
  out.value = zval(z, m_eqp_) + (s.id * (p.xd - p.xdp));
  out.add(m_eqp_, 1.0);
  add_grad(out, s.g_id, p.xd - p.xdp);
  return true;
}

void SixthDae::state_jacobian(std::span<const double> /*z*/,
                              const StatorEval& s,
                              JacobianSink& jac) const
{
  const auto& p = m_p_;
  const double xqpp = p.xdpp;
  jac.add_unsymmetric(eq_of(m_eqp_), m_eqp_, 1.0);
  emit_grad(jac, m_eqp_, s.g_id, p.xd - p.xdp);
  if (m_efd_var_.has_value()) {
    jac.add_unsymmetric(eq_of(m_eqp_), m_efd_var_.value(), -1.0);
  }
  jac.add_unsymmetric(eq_of(m_edp_), m_edp_, 1.0);
  emit_grad(jac, m_edp_, s.g_iq, -(p.xq - p.xqp));
  jac.add_unsymmetric(eq_of(m_eqpp_), m_eqpp_, 1.0);
  jac.add_unsymmetric(eq_of(m_eqpp_), m_eqp_, -1.0);
  emit_grad(jac, m_eqpp_, s.g_id, p.xdp - p.xdpp);
  jac.add_unsymmetric(eq_of(m_edpp_), m_edpp_, 1.0);
  jac.add_unsymmetric(eq_of(m_edpp_), m_edp_, -1.0);
  emit_grad(jac, m_edpp_, s.g_iq, -(p.xqp - xqpp));
}

std::expected<void, std::string> SixthDae::init_states(std::span<double> z,
                                                       Complex v,
                                                       Complex i)
{
  const auto& p = m_p_;
  const double ra = m_c_.ra;
  const Complex eqv = v + (Complex {ra, p.xq} * i);
  const double d = std::arg(eqv);
  const Complex rot = std::polar(1.0, -d);
  const Complex vdq = v * rot;  // = vq − j vd
  const Complex idq = i * rot;  // = iq − j id
  const double vq = vdq.real();
  const double vd = -vdq.imag();
  const double iq = idq.real();
  const double id = -idq.imag();
  at(z, m_delta_) = d;
  const double eqp = vq + (ra * iq) + (p.xdp * id);
  at(z, m_eqp_) = eqp;
  at(z, m_edp_) = vd + (ra * id) - (p.xqp * iq);
  at(z, m_eqpp_) = vq + (ra * iq) + (p.xdpp * id);
  at(z, m_edpp_) = vd + (ra * id) - (p.xdpp * iq);
  m_efd0_ = eqp + ((p.xd - p.xdp) * id);
  return {};
}

PsseSaturation::PsseSaturation(Kind kind, double s10, double s12) noexcept
    : m_kind_(kind)
{
  // S(1.0) = 0 disables saturation, as PSS/E does: the PSS/E trajectory
  // of PowerSimulationsDynamics.jl's GENROU_NO_SAT case (S(1.0) = 0,
  // S(1.2) = 1) is the unsaturated one (validated in test_validation).
  if (s10 <= 0.0 || s12 <= 0.0) {
    return;
  }
  if (kind == Kind::exponential) {
    m_a_ = std::log(s12 / s10) / std::log(1.2);
    m_b_ = s10;
    return;
  }
  const double r = std::sqrt(1.2 * s12 / s10);
  m_a_ = (r - 1.2) / (r - 1.0);
  m_b_ = s10 / ((1.0 - m_a_) * (1.0 - m_a_));
}

std::pair<double, double> PsseSaturation::operator()(double x) const noexcept
{
  if (m_b_ <= 0.0) {
    return {0.0, 0.0};
  }
  if (m_kind_ == Kind::exponential) {
    if (x <= 0.0) {
      return {0.0, 0.0};
    }
    const double se = m_b_ * std::pow(x, m_a_);
    return {se, m_a_ * se / x};
  }
  if (x <= m_a_) {
    return {0.0, 0.0};
  }
  const double a = m_a_;
  return {m_b_ * (x - a) * (x - a) / x, m_b_ * (x - a) * (x + a) / (x * x)};
}

// ---- GENROU / GENROE ---------------------------------------------------

GenrouDae::GenrouDae(const DaeContext& ctx,
                     Common c,
                     const Genrou& p,
                     PsseSaturation::Kind kind)
    : MachineDae(ctx, std::move(c))
    , m_p_(p)
    , m_sat_(kind, p.s10.value_or(0.0), p.s12.value_or(0.0))
{
  const double xl = p.xl;
  m_gd1_ = (p.xdpp - xl) / (p.xdp - xl);
  m_gq1_ = (p.xdpp - xl) / (p.xqp - xl);
  m_gd2_ = (p.xdp - p.xdpp) / ((p.xdp - xl) * (p.xdp - xl));
  m_gq2_ = (p.xqp - p.xdpp) / ((p.xqp - xl) * (p.xqp - xl));
  m_gqd_ = (p.xq - xl) / (p.xd - xl);
}

void GenrouDae::declare_states(DaeProblem& problem)
{
  m_eqp_ =
      problem.add_var(m_c_.name + ".eqp", VarKind::differential, m_p_.td0p);
  m_edp_ =
      problem.add_var(m_c_.name + ".edp", VarKind::differential, m_p_.tq0p);
  m_psikd_ =
      problem.add_var(m_c_.name + ".psikd", VarKind::differential, m_p_.td0pp);
  m_psikq_ =
      problem.add_var(m_c_.name + ".psikq", VarKind::differential, m_p_.tq0pp);
  m_slot_col_[k_slot_x0] = m_eqp_;
  m_slot_col_[k_slot_x1] = m_edp_;
  m_slot_col_[k_slot_x2] = m_psikd_;
  m_slot_col_[k_slot_x3] = m_psikq_;
  m_num_state_slots_ = 4;
}

void GenrouDae::emfs(std::span<const double> z,
                     double& ed,
                     Grad& g_ed,
                     double& eq,
                     Grad& g_eq) const
{
  eq = (m_gd1_ * zval(z, m_eqp_)) + ((1.0 - m_gd1_) * zval(z, m_psikd_));
  ed = (m_gq1_ * zval(z, m_edp_)) + ((1.0 - m_gq1_) * zval(z, m_psikq_));
  g_eq = {};
  g_ed = {};
  g_eq[k_slot_x0] = m_gd1_;
  g_eq[k_slot_x2] = 1.0 - m_gd1_;
  g_ed[k_slot_x1] = m_gq1_;
  g_ed[k_slot_x3] = 1.0 - m_gq1_;
}

void GenrouDae::field_terms(std::span<const double> z,
                            const StatorEval& s,
                            double& xad,
                            Grad& g_xad,
                            double& xaq,
                            Grad& g_xaq) const
{
  const auto& p = m_p_;
  double ed = 0.0;
  double eq = 0.0;
  Grad g_ed {};
  Grad g_eq {};
  emfs(z, ed, g_ed, eq, g_eq);
  const double psi = std::hypot(ed, eq);
  Grad g_psi {};
  if (psi > 0.0) {
    g_psi = scaled(1.0 / psi, axpy(ed, g_ed, scaled(eq, g_eq)));
  }
  const auto [se, dse] = saturation(psi);
  const Grad g_se = scaled(dse, g_psi);

  const double eqp = zval(z, m_eqp_);
  const double edp = zval(z, m_edp_);
  const double kd = zval(z, m_psikd_);
  const double kq = zval(z, m_psikq_);
  const Grad e3 = unit_grad(k_slot_x0);
  const Grad e4 = unit_grad(k_slot_x1);
  const Grad e5 = unit_grad(k_slot_x2);
  const Grad e6 = unit_grad(k_slot_x3);

  const double cd = p.xd - p.xdp;
  xad = eqp + (cd * ((m_gd1_ * s.id) - (m_gd2_ * kd) + (m_gd2_ * eqp)))
      + (se * eq);
  const double cq = p.xq - p.xqp;
  xaq = edp + (cq * ((m_gq2_ * edp) - (m_gq2_ * kq) - (m_gq1_ * s.iq)))
      + (se * ed * m_gqd_);
  for (std::size_t k = 0; k < g_xad.size(); ++k) {
    g_xad[k] = e3[k]
        + (cd * ((m_gd1_ * s.g_id[k]) - (m_gd2_ * e5[k]) + (m_gd2_ * e3[k])))
        + (g_se[k] * eq) + (se * g_eq[k]);
    g_xaq[k] = e4[k]
        + (cq * ((m_gq2_ * e4[k]) - (m_gq2_ * e6[k]) - (m_gq1_ * s.g_iq[k])))
        + (m_gqd_ * ((g_se[k] * ed) + (se * g_ed[k])));
  }
}

bool GenrouDae::field_current(std::span<const double> z,
                              const StatorEval& s,
                              SignalValue& out) const
{
  double xad = 0.0;
  double xaq = 0.0;
  Grad g_xad {};
  Grad g_xaq {};
  field_terms(z, s, xad, g_xad, xaq, g_xaq);
  out.value = xad;
  add_grad(out, g_xad, 1.0);
  return true;
}

void GenrouDae::state_residual(std::span<const double> z,
                               const StatorEval& s,
                               std::span<double> phi) const
{
  const auto& p = m_p_;
  double xad = 0.0;
  double xaq = 0.0;
  Grad g_xad {};
  Grad g_xaq {};
  field_terms(z, s, xad, g_xad, xaq, g_xaq);
  prow(phi, m_eqp_) += xad - efd(z);
  prow(phi, m_edp_) += xaq;
  prow(phi, m_psikd_) +=
      zval(z, m_psikd_) - zval(z, m_eqp_) + ((p.xdp - p.xl) * s.id);
  prow(phi, m_psikq_) +=
      zval(z, m_psikq_) - zval(z, m_edp_) - ((p.xqp - p.xl) * s.iq);
}

void GenrouDae::state_jacobian(std::span<const double> z,
                               const StatorEval& s,
                               JacobianSink& jac) const
{
  const auto& p = m_p_;
  double xad = 0.0;
  double xaq = 0.0;
  Grad g_xad {};
  Grad g_xaq {};
  field_terms(z, s, xad, g_xad, xaq, g_xaq);
  emit_grad(jac, m_eqp_, g_xad, 1.0);
  if (m_efd_var_.has_value()) {
    jac.add_unsymmetric(eq_of(m_eqp_), m_efd_var_.value(), -1.0);
  }
  emit_grad(jac, m_edp_, g_xaq, 1.0);
  jac.add_unsymmetric(eq_of(m_psikd_), m_psikd_, 1.0);
  jac.add_unsymmetric(eq_of(m_psikd_), m_eqp_, -1.0);
  emit_grad(jac, m_psikd_, s.g_id, p.xdp - p.xl);
  jac.add_unsymmetric(eq_of(m_psikq_), m_psikq_, 1.0);
  jac.add_unsymmetric(eq_of(m_psikq_), m_edp_, -1.0);
  emit_grad(jac, m_psikq_, s.g_iq, -(p.xqp - p.xl));
}

std::expected<void, std::string> GenrouDae::init_states(std::span<double> z,
                                                        Complex v,
                                                        Complex i)
{
  const auto& p = m_p_;
  const double ra = m_c_.ra;
  // unsaturated closed form (see machine_dae.hpp)
  {
    const double d = std::arg(v + (Complex {ra, p.xq} * i));
    const Complex rot = std::polar(1.0, -d);
    const Complex vdq = v * rot;
    const Complex idq = i * rot;
    const double vq = vdq.real();
    const double iq = idq.real();
    const double id = -idq.imag();
    at(z, m_delta_) = d;
    const double eqp = vq + (ra * iq) + (p.xdp * id);
    const double edp = (p.xq - p.xqp) * iq;
    at(z, m_eqp_) = eqp;
    at(z, m_edp_) = edp;
    at(z, m_psikd_) = eqp - ((p.xdp - p.xl) * id);
    at(z, m_psikq_) = edp + ((p.xqp - p.xl) * iq);
  }
  // Newton polish with saturation: unknowns δ, e'q, e'd, ψkd, ψkq;
  // equations: injected current = I, X_aq·I_1q = 0, ψkd' = 0, ψkq' = 0.
  const std::array<VarIdx, 5> u {m_delta_, m_eqp_, m_edp_, m_psikd_, m_psikq_};
  const Complex i_target = i * (m_c_.mbase / m_ctx_.s_base);
  const auto eqs = [&](std::span<const double> zz)
  {
    const auto s = stator(zz);
    double xad = 0.0;
    double xaq = 0.0;
    Grad g1 {};
    Grad g2 {};
    field_terms(zz, s, xad, g1, xaq, g2);
    const Complex di = current(zz, s) - i_target;
    return std::array<double, 5> {
        di.real(),
        di.imag(),
        xaq,
        zval(zz, m_psikd_) - zval(zz, m_eqp_) + ((p.xdp - p.xl) * s.id),
        zval(zz, m_psikq_) - zval(zz, m_edp_) - ((p.xqp - p.xl) * s.iq),
    };
  };
  // the Newton runs in z itself (only the 5 unknowns change; no copy of
  // the whole state per machine), restored on a failure
  std::array<double, 5> start {};
  for (std::size_t c = 0; c < 5; ++c) {
    start[c] = z[u[c].pos()];
  }
  const auto restore = [&]
  {
    for (std::size_t c = 0; c < 5; ++c) {
      z[u[c].pos()] = start[c];
    }
  };
  const std::span<double> zz = z;
  for (int it = 0; it < 30; ++it) {
    const auto f = eqs(zz);
    double nf = 0.0;
    for (const double x : f) {
      nf = std::max(nf, std::abs(x));
    }
    if (nf < 1e-13) {
      break;
    }
    std::array<double, 25> a {};
    for (std::size_t c = 0; c < 5; ++c) {
      const auto ui = u[c].pos();
      const double h = 1e-7 * std::max(1.0, std::abs(zz[ui]));
      const double keep = zz[ui];
      zz[ui] = keep + h;
      const auto fp = eqs(zz);
      zz[ui] = keep - h;
      const auto fm = eqs(zz);
      zz[ui] = keep;
      for (std::size_t r = 0; r < 5; ++r) {
        a[(r * 5) + c] = (fp[r] - fm[r]) / (2.0 * h);
      }
    }
    std::array<double, 5> b = f;
    if (!machine_dense_solve(a, b, 5)) {
      restore();
      return std::unexpected(std::string {"singular GENROU initialisation"});
    }
    for (std::size_t c = 0; c < 5; ++c) {
      zz[u[c].pos()] -= b[c];
    }
    // 1e-13 is the target; the finite-difference Newton can stall a
    // round-off above it on a large MBASE unit (WECC 240, 13 GVA
    // GENROU: 1.6e-13 after 30 iterations), so fail only past 1e-11
    if (it == 29 && nf > 1e-11) {
      restore();
      return std::unexpected(
          std::string {"GENROU initialisation did not converge"});
    }
  }
  const auto s = stator(z);
  double xad = 0.0;
  double xaq = 0.0;
  Grad g1 {};
  Grad g2 {};
  field_terms(z, s, xad, g1, xaq, g2);
  m_efd0_ = xad;
  return {};
}

// ---- GENSAL ----------------------------------------------------------

GensalDae::GensalDae(const DaeContext& ctx,
                     Common c,
                     const Gensal& p,
                     PsseSaturation::Kind kind)
    : MachineDae(ctx, std::move(c))
    , m_p_(p)
    , m_sat_(kind, p.s10.value_or(0.0), p.s12.value_or(0.0))
{
  const double xl = p.xl;
  m_gd1_ = (p.xdpp - xl) / (p.xdp - xl);
  m_gd2_ = (p.xdp - p.xdpp) / ((p.xdp - xl) * (p.xdp - xl));
  m_gqd_ = (p.xq - xl) / (p.xd - xl);
}

void GensalDae::declare_states(DaeProblem& problem)
{
  m_eqp_ =
      problem.add_var(m_c_.name + ".eqp", VarKind::differential, m_p_.td0p);
  m_psikd_ =
      problem.add_var(m_c_.name + ".psikd", VarKind::differential, m_p_.td0pp);
  m_psiqpp_ =
      problem.add_var(m_c_.name + ".psiqpp", VarKind::differential, m_p_.tq0pp);
  m_slot_col_[k_slot_x0] = m_eqp_;
  m_slot_col_[k_slot_x1] = m_psikd_;
  m_slot_col_[k_slot_x2] = m_psiqpp_;
  m_num_state_slots_ = 3;
}

void GensalDae::emfs(std::span<const double> z,
                     double& ed,
                     Grad& g_ed,
                     double& eq,
                     Grad& g_eq) const
{
  eq = (m_gd1_ * zval(z, m_eqp_)) + ((1.0 - m_gd1_) * zval(z, m_psikd_));
  ed = -zval(z, m_psiqpp_);
  g_eq = {};
  g_ed = {};
  g_eq[k_slot_x0] = m_gd1_;
  g_eq[k_slot_x1] = 1.0 - m_gd1_;
  g_ed[k_slot_x2] = -1.0;
}

double GensalDae::field(std::span<const double> z,
                        const StatorEval& s,
                        Grad& g) const
{
  const auto& p = m_p_;
  const double eqp = zval(z, m_eqp_);
  const double kd = zval(z, m_psikd_);
  const double cd = p.xd - p.xdp;
  const double xlk = p.xdp - p.xl;
  for (std::size_t k = 0; k < g.size(); ++k) {
    g[k] = cd * (1.0 - (m_gd2_ * xlk)) * s.g_id[k];
  }
  g[k_slot_x0] += cd * m_gd2_;
  g[k_slot_x1] -= cd * m_gd2_;
  const double lin = cd * (s.id + (m_gd2_ * (eqp - kd - (xlk * s.id))));
  if (gensae()) {
    // PSS/E GENSAE: Se of the air-gap flux |ψ''| times ψ''d
    const auto a = airgap(z);
    g[k_slot_x0] += 1.0 + (a.se * m_gd1_) + (a.dse * a.psid * a.dpsi_x0);
    g[k_slot_x1] += (a.se * (1.0 - m_gd1_)) + (a.dse * a.psid * a.dpsi_x1);
    g[k_slot_x2] += a.dse * a.psid * a.dpsi_x2;
    return eqp + (a.se * a.psid) + lin;
  }
  const auto [se, dse] = saturation(eqp);
  g[k_slot_x0] += 1.0 + se + (dse * eqp);
  return (eqp * (1.0 + se)) + lin;
}

GensalDae::Airgap GensalDae::airgap(std::span<const double> z) const noexcept
{
  Airgap a;
  a.psid = (m_gd1_ * zval(z, m_eqp_)) + ((1.0 - m_gd1_) * zval(z, m_psikd_));
  a.psiq = zval(z, m_psiqpp_);
  const double psi = std::hypot(a.psid, a.psiq);
  const auto [se, dse_dpsi] = saturation(psi);
  a.se = se;
  if (psi > 0.0) {
    // dSe/dx = dSe/d|ψ''| · d|ψ''|/dx
    a.dse = dse_dpsi;
    a.dpsi_x0 = a.psid * m_gd1_ / psi;
    a.dpsi_x1 = a.psid * (1.0 - m_gd1_) / psi;
    a.dpsi_x2 = a.psiq / psi;
  }
  return a;
}

bool GensalDae::field_current(std::span<const double> z,
                              const StatorEval& s,
                              SignalValue& out) const
{
  Grad g {};
  out.value = field(z, s, g);
  add_grad(out, g, 1.0);
  return true;
}

void GensalDae::state_residual(std::span<const double> z,
                               const StatorEval& s,
                               std::span<double> phi) const
{
  const auto& p = m_p_;
  Grad g {};
  const double xad = field(z, s, g);
  prow(phi, m_eqp_) += xad - efd(z);
  prow(phi, m_psikd_) +=
      zval(z, m_psikd_) - zval(z, m_eqp_) + ((p.xdp - p.xl) * s.id);
  prow(phi, m_psiqpp_) += zval(z, m_psiqpp_) + ((p.xq - p.xdpp) * s.iq);
  if (gensae()) {
    // q-axis saturation Se(|ψ''|)·(Xq − Xl)/(Xd − Xl)·ψ''q
    prow(phi, m_psiqpp_) += airgap(z).se * m_gqd_ * zval(z, m_psiqpp_);
  }
}

void GensalDae::state_jacobian(std::span<const double> z,
                               const StatorEval& s,
                               JacobianSink& jac) const
{
  const auto& p = m_p_;
  Grad g {};
  (void)field(z, s, g);
  emit_grad(jac, m_eqp_, g, 1.0);
  if (m_efd_var_.has_value()) {
    jac.add_unsymmetric(eq_of(m_eqp_), m_efd_var_.value(), -1.0);
  }
  jac.add_unsymmetric(eq_of(m_psikd_), m_psikd_, 1.0);
  jac.add_unsymmetric(eq_of(m_psikd_), m_eqp_, -1.0);
  emit_grad(jac, m_psikd_, s.g_id, p.xdp - p.xl);
  jac.add_unsymmetric(eq_of(m_psiqpp_), m_psiqpp_, 1.0);
  emit_grad(jac, m_psiqpp_, s.g_iq, p.xq - p.xdpp);
  if (gensae()) {
    const auto a = airgap(z);
    const double k = m_gqd_ * a.dse * a.psiq;
    jac.add_unsymmetric(eq_of(m_psiqpp_), m_eqp_, k * a.dpsi_x0);
    jac.add_unsymmetric(eq_of(m_psiqpp_), m_psikd_, k * a.dpsi_x1);
    jac.add_unsymmetric(eq_of(m_psiqpp_), m_psiqpp_, (m_gqd_ * a.se) + (k * a.dpsi_x2));
  }
}

std::expected<void, std::string> GensalDae::init_states(std::span<double> z,
                                                        Complex v,
                                                        Complex i)
{
  const auto& p = m_p_;
  const double ra = m_c_.ra;
  // GENSAL: the q axis is unsaturated, δ follows from Xq.  GENSAE: the
  // q-axis reactance is (Xq − X''d)/(1 + Se γqd) + X''d with Se of the
  // air-gap flux |E''| = |V + (Ra + jX''d) I|, known before δ.
  double xq_eff = p.xq;
  if (gensae()) {
    const double se =
        saturation(std::abs(v + (Complex {ra, p.xdpp} * i))).first;
    xq_eff = p.xdpp + ((p.xq - p.xdpp) / (1.0 + (se * m_gqd_)));
  }
  const double d = std::arg(v + (Complex {ra, xq_eff} * i));
  const Complex rot = std::polar(1.0, -d);
  const Complex vdq = v * rot;
  const Complex idq = i * rot;
  const double vq = vdq.real();
  const double iq = idq.real();
  const double id = -idq.imag();
  at(z, m_delta_) = d;
  const double eqp = vq + (ra * iq) + (p.xdp * id);
  at(z, m_eqp_) = eqp;
  at(z, m_psikd_) = eqp - ((p.xdp - p.xl) * id);
  at(z, m_psiqpp_) = -(xq_eff - p.xdpp) * iq;
  const auto s = stator(z);
  Grad g {};
  m_efd0_ = field(z, s, g);
  return {};
}

}  // namespace gtopt::stab
