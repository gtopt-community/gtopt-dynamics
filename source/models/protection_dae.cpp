// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      protection_dae.cpp
 * @brief     Frequency meters, relays and defence schemes
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 */

#include <algorithm>
#include <cctype>
#include <cmath>
#include <flat_map>
#include <flat_set>
#include <format>
#include <numbers>
#include <stdexcept>
#include <string>
#include <utility>

#include <gtopt_stability/models/bus_frequency.hpp>
#include <gtopt_stability/models/machine_dae.hpp>
#include <gtopt_stability/models/network_dae.hpp>
#include <gtopt_stability/models/protection_dae.hpp>

namespace gtopt::stab
{

namespace
{

/// Dead band of `update_modes` relative to the threshold (|th| >= 1):
/// a jump at an event must clear it to change a condition, so the
/// re-initialisation after a root (which moves algebraic measures by
/// the interpolation error, ~1e-6) never undoes the crossing.  5 mHz at
/// 50 Hz, below a relay's measuring accuracy.
constexpr double k_relay_band = 1e-4;

/// IBR phase-jump defaults [deg]: the withstand limits of AT IBR 2026
/// (CNE), Art. 4-1 d (GFL, 25) and Art. 3-8 (GFM, 30).
constexpr double k_ibr_phase_jump_gfl_deg = 25.0;
constexpr double k_ibr_phase_jump_gfm_deg = 30.0;

double prot_wrap(double x)
{
  return bus_frequency::wrap(x);
}

std::string prot_lower(std::string_view s)
{
  std::string out(s);
  std::ranges::transform(out,
                         out.begin(),
                         [](unsigned char c)
                         { return static_cast<char>(std::tolower(c)); });
  return out;
}

}  // namespace

// ---- pickup / reset hysteresis ------------------------------------------

RelayResetBands relay_reset_bands(const DynamicOptions& o)
{
  // relay_reset_band false: 0 / ratio 1, the reset at the threshold of
  // the behaviour before the band (an explicit option still applies)
  const bool band = o.relay_reset_band.value_or(true);
  return RelayResetBands {
      .f_dropout_hz =
          o.relay_f_dropout_hz.value_or(band ? k_relay_f_dropout_hz : 0.0),
      .rocof_dropout_hz_s = o.relay_rocof_dropout_hz_s.value_or(
          band ? k_relay_rocof_dropout_hz_s : 0.0),
      .uv_reset_ratio =
          o.relay_uv_reset_ratio.value_or(band ? k_relay_uv_reset_ratio : 1.0),
      .ov_reset_ratio =
          o.relay_ov_reset_ratio.value_or(band ? k_relay_ov_reset_ratio : 1.0),
  };
}

double voltage_dropout(double reset_ratio, double v_pu) noexcept
{
  // ratio 1: exactly 0 (v·0), the reset at the threshold
  return std::abs(v_pu * (reset_ratio - 1.0));
}

// ---- frequency meter -------------------------------------------------

FrequencyMeterDae::FrequencyMeterDae(const DaeContext& ctx,
                                     Data d,
                                     const BusFrequencyDae& freq)
    : m_ctx_(ctx)
    , m_d_(std::move(d))
    , m_freq_(freq)
{
}

void FrequencyMeterDae::declare(DaeProblem& problem)
{
  m_f_ = problem.add_var(m_d_.name + ".f", VarKind::algebraic, 0.0);
  m_y_ = problem.add_var(m_d_.name + ".y", VarKind::differential, m_d_.t_rocof);
  m_r_ = problem.add_var(m_d_.name + ".rocof", VarKind::algebraic, 0.0);
}

void FrequencyMeterDae::residual(double /*t*/,
                                 std::span<const double> z,
                                 std::span<double> phi) const
{
  // f = 1 + Δf of the shared washout; T_r y' = f − y; rocof = f_b (f −
  // y)/T_r
  const double f = at(z, m_f_);
  const double y = at(z, m_y_);
  row(phi, eq_of(m_f_)) += f - 1.0 - m_freq_.deviation(z).value;
  row(phi, eq_of(m_y_)) += y - f;
  row(phi, eq_of(m_r_)) +=
      at(z, m_r_) - (m_ctx_.f_base * (f - y) / m_d_.t_rocof);
}

void FrequencyMeterDae::jacobian(double /*t*/,
                                 std::span<const double> z,
                                 JacobianSink& jac) const
{
  const double kr = m_ctx_.f_base / m_d_.t_rocof;
  const auto m = m_freq_.deviation(z);
  jac.add_unsymmetric(eq_of(m_f_), m_f_, 1.0);
  for (std::size_t i = 0; i < m.n; ++i) {
    jac.add_unsymmetric(eq_of(m_f_), m.col[i], -m.d[i]);
  }
  jac.add_unsymmetric(eq_of(m_y_), m_y_, 1.0);
  jac.add_unsymmetric(eq_of(m_y_), m_f_, -1.0);
  jac.add_unsymmetric(eq_of(m_r_), m_r_, 1.0);
  jac.add_unsymmetric(eq_of(m_r_), m_f_, -kr);
  jac.add_unsymmetric(eq_of(m_r_), m_y_, kr);
}

void FrequencyMeterDae::reset_state(std::span<double> z) const
{
  // the shared washout is reset by its own bus-device registration
  at(z, m_f_) = 1.0;
  at(z, m_y_) = 1.0;
  at(z, m_r_) = 0.0;
}

std::expected<void, std::string> FrequencyMeterDae::initialize(
    std::span<double> z)
{
  if (!(m_d_.tf > 0.0) || !(m_d_.t_rocof > 0.0)) {
    return std::unexpected(std::string {"tf and t_rocof must be > 0"});
  }
  reset_state(z);
  return {};
}

// ---- measures ---------------------------------------------------------

double Measure::value(std::span<const double> z) const
{
  switch (kind) {
    case Kind::var_affine:
      return (a * at(z, var)) + b;
    case Kind::vmag:
      return std::hypot(at(z, bus.vr), at(z, bus.vi));
    case Kind::load_angle_deg: {
      const double theta = std::atan2(at(z, bus.vi), at(z, bus.vr));
      return std::abs(prot_wrap(at(z, machine->var_delta()) - theta)) * 180.0
          / std::numbers::pi;
    }
    case Kind::efd:
      return machine->efd(z);
    case Kind::line_p_mw: {
      const auto& br = network->branch(branch);
      if (!br.active) {
        return 0.0;
      }
      if (from_end && absolute) {
        const Complex i = network->from_current(branch, z);
        const Complex v = DaeContext::voltage(z, bus);
        return std::abs((v * std::conj(i)).real()) * s_base;
      }
      const auto e = network->branch_end(branch, from_end, z);
      const double p = (e.v * std::conj(e.i)).real() * s_base;
      return absolute ? std::abs(p) : p;
    }
    case Kind::line_open:
      return network->branch(branch).active ? 0.0 : 1.0;
    case Kind::line_closed:
      return network->branch(branch).active ? 1.0 : 0.0;
    case Kind::angle_diff_deg: {
      const double ta = std::atan2(at(z, bus.vi), at(z, bus.vr));
      const double tb = std::atan2(at(z, bus_b.vi), at(z, bus_b.vr));
      return prot_wrap(ta - tb) * 180.0 / std::numbers::pi;
    }
    case Kind::impedance: {
      const auto zz = zapp.value(z);
      return zz ? region.g(*zz) : ImpedanceRegion::k_no_current;
    }
    case Kind::flag:
      return flag != nullptr && *flag != 0 ? 1.0 : 0.0;
    case Kind::phase_jump_deg: {
      const double theta = std::atan2(at(z, bus.vi), at(z, bus.vr));
      return std::abs(prot_wrap(theta - at(z, var))) * 180.0 / std::numbers::pi;
    }
  }
  return 0.0;
}

// ---- apparent impedance -------------------------------------------------

std::optional<Complex> ApparentImpedance::value(std::span<const double> z) const
{
  if (kind == Kind::vars) {
    return Complex {at(z, zr), at(z, zi)};
  }
  if (network == nullptr || !network->branch(branch).active) {
    return std::nullopt;
  }
  const auto e = network->branch_end(branch, from, z);
  // no current through the relay: no impedance (a dead end, an open line)
  if (!(std::abs(e.i) > 1e-12)) {
    return std::nullopt;
  }
  return e.v / e.i;
}

double ImpedanceRegion::lateral(Complex zapp) const
{
  return (zapp.real() * std::sin(angle)) - (zapp.imag() * std::cos(angle));
}

double ImpedanceRegion::size() const
{
  switch (shape) {
    case Shape::mho:
      return 0.5 * (reach + offset);
    case Shape::quadrilateral:
      return std::max(x_reach, r_right);
    case Shape::blinders:
      return r_blind * std::sin(angle);
  }
  return 1.0;
}

double ImpedanceRegion::g(Complex zapp) const
{
  const Complex zz = reverse ? -zapp : zapp;
  const double sz = size();
  if (!(sz > 0.0)) {
    return k_no_current;
  }
  switch (shape) {
    case Shape::mho: {
      const Complex c = std::polar(0.5 * (reach - offset), angle);
      return (std::abs(zz - c) - sz) / sz;
    }
    case Shape::quadrilateral: {
      const double lat = lateral(zz);
      const double sa = std::sin(angle);
      const double h_top = zz.imag() - x_reach;
      const double h_right = lat - (r_right * sa);
      const double h_left = -lat - (r_left * sa);
      const double h_dir =
          -((zz.imag() * std::cos(dir)) + (zz.real() * std::sin(dir)));
      return std::max({h_top, h_right, h_left, h_dir}) / sz;
    }
    case Shape::blinders: {
      double h = std::abs(lateral(zz)) - sz;
      if (x_limit > 0.0) {
        const double bottom = x_bottom.value_or(-x_limit);
        h = std::max({h, zz.imag() - x_limit, bottom - zz.imag()});
      }
      return h / sz;
    }
  }
  return k_no_current;
}

// ---- relay ------------------------------------------------------------

RelayDae::RelayDae(std::string model,
                   std::string name,
                   std::vector<RelayStage> stages,
                   TopologyManager& topology)
    : RelayDae(std::move(model),
               std::move(name),
               std::move(stages),
               topology,
               Logic {})
{
}

RelayDae::RelayDae(std::string model,
                   std::string name,
                   std::vector<RelayStage> stages,
                   TopologyManager& topology,
                   Logic logic)
    : m_model_(std::move(model))
    , m_name_(std::move(name))
    , m_stages_(std::move(stages))
    , m_topology_(&topology)
    , m_logic_(std::move(logic))
{
  for (auto& s : m_stages_) {
    m_root_offset_.push_back(m_num_roots_);
    m_num_roots_ += static_cast<int>(s.conditions.size()) + 1;
    s.holds.assign(s.conditions.size(), 0);
  }
}

void RelayDae::declare(DaeProblem& problem)
{
  for (auto& s : m_stages_) {
    if (s.inverse) {
      s.acc = problem.add_var(std::format("{}.s{}.acc", m_name_, s.number),
                              VarKind::differential,
                              1.0);
    }
  }
}

std::pair<double, double> RelayDae::rate(const RelayStage& s, double v)
{
  const auto& c = s.conditions.front();
  const double th = c.threshold;
  // M > 1 while picked up
  double m = 1.0;
  double dm = 0.0;
  if (c.below) {
    m = v > 0.0 ? th / v : 1e6;
    dm = v > 0.0 ? -th / (v * v) : 0.0;
  } else {
    m = v / th;
    dm = 1.0 / th;
  }
  if (m <= 1.0) {
    return {0.0, 0.0};
  }
  const double den = s.tms * s.k;
  return {(std::pow(m, s.alpha) - 1.0) / den,
          s.alpha * std::pow(m, s.alpha - 1.0) * dm / den};
}

void RelayDae::residual(double /*t*/,
                        std::span<const double> z,
                        std::span<double> phi) const
{
  for (const auto& s : m_stages_) {
    if (!s.acc.has_value()) {
      continue;
    }
    if (s.state == RelayStage::State::picked) {
      const double v = s.conditions.front().measure.value(z);
      row(phi, eq_of(s.acc.value())) += -rate(s, v).first;
    }
  }
}

void RelayDae::jacobian(double /*t*/,
                        std::span<const double> z,
                        JacobianSink& jac) const
{
  // inverse-time stages: d(−rate)/dz through the measure (|V| or a·z_k)
  for (const auto& s : m_stages_) {
    if (!s.acc.has_value()) {
      continue;
    }
    const auto& m = s.conditions.front().measure;
    const bool on = s.state == RelayStage::State::picked;
    const auto row_acc = eq_of(s.acc.value());
    if (m.kind == Measure::Kind::vmag) {
      const double vr = at(z, m.bus.vr);
      const double vi = at(z, m.bus.vi);
      const double v = std::hypot(vr, vi);
      double dr = 0.0;
      double di = 0.0;
      if (on && v > 0.0) {
        const double dv = rate(s, v).second;
        dr = -dv * vr / v;
        di = -dv * vi / v;
      }
      jac.add_unsymmetric(row_acc, m.bus.vr, dr);
      jac.add_unsymmetric(row_acc, m.bus.vi, di);
    } else {
      const double dv = on ? rate(s, m.value(z)).second : 0.0;
      jac.add_unsymmetric(row_acc, m.var, -dv * m.a);
    }
  }
}

std::expected<void, std::string> RelayDae::initialize(std::span<double> z)
{
  for (auto& s : m_stages_) {
    s.state = RelayStage::State::idle;
    std::ranges::fill(s.holds, std::uint8_t {0});
    s.next_action = 0;
    if (s.acc.has_value()) {
      at(z, s.acc.value()) = 0.0;
    }
  }
  // arming on the pre-disturbance operating point (a scheme armed by
  // the dispatch): one condition not holding keeps the device out
  m_armed_ = true;
  if (!m_logic_.arm.empty()) {
    std::string detail;
    for (const auto& c : m_logic_.arm) {
      const bool holds = c.g(z, /*held=*/false) < 0.0;
      m_armed_ = m_armed_ && holds;
      if (!detail.empty()) {
        detail += " and ";
      }
      detail += std::format("{} {} {} ({:.6g}: {})",
                            c.measure.label,
                            c.below ? "<" : ">",
                            c.threshold,
                            c.measure.value(z),
                            holds ? "holds" : "fails");
    }
    m_topology_->log(SwitchingEvent {
        .t = 0.0,
        .device = m_name_,
        .stage = -1,
        .action = m_armed_ ? "armed" : "disarmed",
        .target = m_model_,
        .detail = std::move(detail),
    });
    if (!m_armed_) {
      for (auto& s : m_stages_) {
        s.state = RelayStage::State::done;
      }
    }
  }
  return {};
}

void RelayDae::roots(double t,
                     std::span<const double> z,
                     std::span<double> g) const
{
  for (std::size_t si = 0; si < m_stages_.size(); ++si) {
    const auto& s = m_stages_[si];
    auto off = static_cast<std::size_t>(m_root_offset_[si]);
    // a stage that is tripping or done no longer reads its conditions
    // (on_root ignores them): constant root functions, so a measure
    // that keeps swinging about the threshold after the operation does
    // not stop the integrator at every crossing
    const bool live = s.watch_operated || s.state == RelayStage::State::idle
        || s.state == RelayStage::State::picked;
    for (std::size_t j = 0; j < s.conditions.size(); ++j) {
      const auto& c = s.conditions[j];
      g[off++] = !live || c.measure.discrete() ? 1.0 : c.g(z, s.holds[j] != 0);
    }
    double gt = -1.0;
    if (s.state == RelayStage::State::picked) {
      gt = s.inverse ? at(z, s.acc.value()) - s.acc_base - 1.0 : t - s.deadline;
    } else if (s.state == RelayStage::State::tripping) {
      gt = t - s.deadline;
    }
    g[off] = gt;
  }
}

void RelayDae::log(const RelayStage& s, double t, std::string action) const
{
  std::string detail;
  for (const auto& c : s.conditions) {
    if (!detail.empty()) {
      detail += " and ";
    }
    detail += std::format(
        "{} {} {}", c.measure.label, c.below ? "<" : ">", c.threshold);
  }
  m_topology_->log(SwitchingEvent {
      .t = t,
      .device = m_name_,
      .stage = s.number,
      .action = std::move(action),
      .target = m_model_,
      .detail = std::move(detail),
  });
}

void RelayDae::operate(RelayStage& s, double t)
{
  s.state = RelayStage::State::done;
  log(s, t, "operate");
  for (auto a : s.actions) {
    a.source = m_name_;
    a.stage = s.number;
    m_topology_->post(std::move(a));
  }
}

void RelayDae::release(RelayStage& s, double t)
{
  bool sent = false;
  while (s.next_action < s.actions.size()
         && s.t_trip + s.action_after[s.next_action] <= t + 1e-12)
  {
    if (!sent) {
      log(s, t, "operate");
      sent = true;
    }
    auto a = s.actions[s.next_action];
    a.source = m_name_;
    a.stage = s.number;
    m_topology_->post(std::move(a));
    ++s.next_action;
  }
  if (s.next_action >= s.actions.size()) {
    s.state = RelayStage::State::done;
  } else {
    s.state = RelayStage::State::tripping;
    s.deadline = s.t_trip + s.action_after[s.next_action];
  }
}

bool RelayDae::trip(RelayStage& s, double t)
{
  log(s, t, "trip");
  const bool eq = s.inverse;  // the accumulator stops integrating
  if (!s.action_after.empty()) {
    s.t_trip = t;
    s.next_action = 0;
    release(s, t);
  } else if (s.breaker_time <= 0.0) {
    operate(s, t);
  } else {
    s.state = RelayStage::State::tripping;
    s.deadline = t + s.breaker_time;
  }
  if (m_logic_.one_shot) {
    // one scheme acts once: the other groups stop
    for (auto& o : m_stages_) {
      if (&o == &s) {
        continue;
      }
      if (o.state == RelayStage::State::picked) {
        log(o, t, "reset");
      }
      if (o.state == RelayStage::State::idle
          || o.state == RelayStage::State::picked)
      {
        o.state = RelayStage::State::done;
      }
    }
  }
  return eq;
}

bool RelayDae::process(RelayStage& s, double t, std::span<const double> z)
{
  const bool all =
      std::ranges::all_of(s.holds, [](std::uint8_t h) { return h != 0; });
  if (s.state == RelayStage::State::idle && all) {
    s.state = RelayStage::State::picked;
    s.t_pickup = t;
    log(s, t, "pickup");
    if (s.inverse) {
      s.acc_base = at(z, s.acc.value());  // integrate 1/T(M) from here
      return true;
    }
    if (s.delay <= 0.0) {
      return trip(s, t);
    }
    s.deadline = t + s.delay;
    return false;
  }
  if (s.state == RelayStage::State::picked && !all) {
    s.state = RelayStage::State::idle;
    log(s, t, "reset");
    if (s.inverse) {
      return true;  // the accumulator stops (instantaneous reset)
    }
  }
  return false;
}

bool RelayDae::on_root(int k, double t, std::span<double> z)
{
  for (std::size_t si = 0; si < m_stages_.size(); ++si) {
    auto& s = m_stages_[si];
    const int off = m_root_offset_[si];
    const int nc = static_cast<int>(s.conditions.size());
    if (k < off || k > off + nc) {
      continue;
    }
    if (s.state == RelayStage::State::done) {
      return false;
    }
    const int j = k - off;
    if (j < nc) {
      // the sign on the far side of the crossing decides (idempotent: a
      // re-initialisation that nudges g back is caught as a new root
      // with the same verdict); g exactly 0 is the crossing itself
      auto& h = s.holds[static_cast<std::size_t>(j)];
      const double gj = s.conditions[static_cast<std::size_t>(j)].g(z, h != 0);
      if (gj < 0.0) {
        h = 1;
      } else if (gj > 0.0) {
        h = 0;
      } else {
        h = h != 0 ? 0 : 1;
      }
      return s.state == RelayStage::State::tripping ? false : process(s, t, z);
    }
    if (s.state == RelayStage::State::picked) {
      return trip(s, t);
    }
    if (s.state == RelayStage::State::tripping) {
      if (s.action_after.empty()) {
        operate(s, t);
      } else {
        release(s, t);
      }
    }
    return false;
  }
  return false;
}

bool RelayDae::root_is_logic(int k) const
{
  if (m_logic_.one_shot && std::ranges::any_of(m_stages_, &RelayStage::inverse))
  {
    return false;
  }
  for (std::size_t si = 0; si < m_stages_.size(); ++si) {
    const int off = m_root_offset_[si];
    const int nc = static_cast<int>(m_stages_[si].conditions.size());
    if (k >= off && k <= off + nc) {
      return !m_stages_[si].inverse;
    }
  }
  return false;
}

bool RelayDae::settled() const
{
  return std::ranges::none_of(m_stages_,
                              [](const RelayStage& s)
                              {
                                return s.state == RelayStage::State::picked
                                    || s.state == RelayStage::State::tripping;
                              });
}

double RelayDae::root_scale(int k) const
{
  for (std::size_t si = 0; si < m_stages_.size(); ++si) {
    const auto& s = m_stages_[si];
    const int off = m_root_offset_[si];
    const int nc = static_cast<int>(s.conditions.size());
    if (k >= off && k < off + nc) {
      return std::max(
          1.0,
          std::abs(s.conditions[static_cast<std::size_t>(k - off)].threshold));
    }
  }
  return 1.0;
}

bool RelayDae::root_continuous(int k) const
{
  for (std::size_t si = 0; si < m_stages_.size(); ++si) {
    const int off = m_root_offset_[si];
    const int nc = static_cast<int>(m_stages_[si].conditions.size());
    if (k >= off && k < off + nc) {
      // a dropout differential redefines g at the crossing (held form)
      return m_stages_[si].conditions[static_cast<std::size_t>(k - off)].dropout
          == 0.0;
    }
  }
  return false;
}

int RelayDae::root_hold_sign(int k) const
{
  for (std::size_t si = 0; si < m_stages_.size(); ++si) {
    const auto& s = m_stages_[si];
    const int off = m_root_offset_[si];
    const int nc = static_cast<int>(s.conditions.size());
    if (k < off || k >= off + nc) {
      continue;
    }
    const auto j = static_cast<std::size_t>(k - off);
    const auto& c = s.conditions[j];
    const bool live = s.watch_operated || s.state == RelayStage::State::idle
        || s.state == RelayStage::State::picked;
    if (!c.hold || c.measure.discrete() || !live) {
      return 0;
    }
    // g < 0 while the condition holds
    return s.holds[j] != 0 ? -1 : 1;
  }
  return 0;
}

RootPolicy RelayDae::root_policy(int k) const
{
  for (std::size_t si = 0; si < m_stages_.size(); ++si) {
    const auto& s = m_stages_[si];
    const int off = m_root_offset_[si];
    const int nc = static_cast<int>(s.conditions.size());
    if (k < off || k > off + nc) {
      continue;
    }
    if (k == off + nc) {
      return RootPolicy::not_held(
          "scheduled: the stage timer (t - deadline) or the inverse-time "
          "integral reaching 1");
    }
    const auto& c = s.conditions[static_cast<std::size_t>(k - off)];
    if (c.measure.discrete()) {
      return RootPolicy::not_held(
          "discrete 0/1 measure: the root is constant, update_modes reads "
          "it");
    }
    if (c.hold) {
      return RootPolicy::held(
          "IBR ride-through condition (no reset band): held with the "
          "pickup state");
    }
    if (c.dropout > 0.0) {
      return RootPolicy::not_held(
          "own hysteresis: the pickup / dropout differential (reset band)");
    }
    return RootPolicy::not_held(
        "own dead band k_relay_band = 1e-4 x scale in update_modes, far-side "
        "re-arm (root_continuous); the reset band of the relays");
  }
  return {};
}

bool RelayDae::update_modes(double t, std::span<const double> z)
{
  // a measure that jumped across its threshold at an event (no root
  // crossing is seen across a restart); the dead band keeps the root
  // just crossed from being undone by the re-initialisation
  bool changed = false;
  for (auto& s : m_stages_) {
    if (s.state == RelayStage::State::done
        || s.state == RelayStage::State::tripping)
    {
      continue;
    }
    bool flipped = false;
    for (std::size_t j = 0; j < s.conditions.size(); ++j) {
      const auto& c = s.conditions[j];
      auto& h = s.holds[j];
      const double g = c.g(z, h != 0);
      const double band = c.measure.discrete()
          ? 0.0
          : k_relay_band * std::max(1.0, std::abs(c.threshold));
      if (h != 0 && g > band) {
        h = 0;
        flipped = true;
      } else if (h == 0 && g < -band) {
        h = 1;
        flipped = true;
      }
    }
    if (flipped) {
      changed = process(s, t, z) || changed;
    }
  }
  return changed;
}

// ---- power swing (68 / 78) ---------------------------------------------

PowerSwingDae::PowerSwingDae(Data d, TopologyManager& topology)
    : m_d_(std::move(d))
    , m_topology_(&topology)
{
}

std::expected<void, std::string> PowerSwingDae::initialize(
    std::span<double> /*z*/)
{
  m_out_ = 0;
  m_in_ = 0;
  m_block_ = 0;
  m_phase_ = Phase::outside;
  m_side_ = 0;
  m_seen_inner_ = false;
  m_unblock_armed_ = false;
  m_trip_ = RelayStage::State::idle;
  m_swings_ = 0;
  m_slips_ = 0;
  return {};
}

double PowerSwingDae::g_region(const ImpedanceRegion& r,
                               std::span<const double> z) const
{
  const auto zz = m_d_.zapp.value(z);
  return zz ? r.g(*zz) : ImpedanceRegion::k_no_current;
}

std::string PowerSwingDae::z_text(std::span<const double> z) const
{
  const auto zz = m_d_.zapp.value(z);
  if (!zz) {
    return "Z: no current";
  }
  if (m_d_.zapp.z_base_ohm > 0.0) {
    const Complex zo = *zz * m_d_.zapp.z_base_ohm;
    return std::format("Z = {:.4f} {:+.4f}j p.u. ({:.2f} {:+.2f}j ohm)",
                       zz->real(),
                       zz->imag(),
                       zo.real(),
                       zo.imag());
  }
  return std::format("Z = {:.4f} {:+.4f}j p.u.", zz->real(), zz->imag());
}

void PowerSwingDae::log(double t, std::string action, std::string detail) const
{
  m_topology_->log(SwitchingEvent {
      .t = t,
      .device = m_d_.name,
      .stage = -1,
      .action = std::move(action),
      .target = "power_swing",
      .detail = std::move(detail),
  });
}

void PowerSwingDae::roots(double t,
                          std::span<const double> z,
                          std::span<double> g) const
{
  g[0] = g_region(m_d_.outer, z);
  g[1] = g_region(m_d_.inner, z);
  double gs = -1.0;
  if (m_phase_ == Phase::band) {
    gs = t - m_swing_deadline_;
  } else if (m_unblock_armed_) {
    gs = t - m_unblock_deadline_;
  }
  g[2] = gs;
  g[3] = (m_trip_ == RelayStage::State::picked
          || m_trip_ == RelayStage::State::tripping)
      ? t - m_trip_deadline_
      : -1.0;
}

RootPolicy PowerSwingDae::root_policy(int k) const
{
  if (k < 2) {
    return RootPolicy::not_held(
        "impedance blinders: the phase machine changes on the located "
        "crossing (on_root), far-side re-arm (root_continuous)");
  }
  return RootPolicy::not_held(
      "scheduled: the swing / unblock / trip timer (t - deadline)");
}

void PowerSwingDae::operate(double t)
{
  m_trip_ = RelayStage::State::done;
  log(t, "operate", {});
  for (auto a : m_d_.actions) {
    a.source = m_d_.name;
    a.stage = -1;
    m_topology_->post(std::move(a));
  }
}

void PowerSwingDae::start_trip(double t, std::string_view why)
{
  if (m_trip_ != RelayStage::State::idle) {
    return;  // trips once
  }
  log(t, "pickup", std::format("out of step ({})", why));
  if (m_d_.delay > 0.0) {
    m_trip_ = RelayStage::State::picked;
    m_trip_deadline_ = t + m_d_.delay;
    return;
  }
  log(t, "trip", std::format("out of step ({})", why));
  if (m_d_.breaker_time > 0.0) {
    m_trip_ = RelayStage::State::tripping;
    m_trip_deadline_ = t + m_d_.breaker_time;
  } else {
    operate(t);
  }
}

void PowerSwingDae::advance(double t, std::span<const double> z)
{
  const auto zz = m_d_.zapp.value(z);
  const double lat = zz ? m_d_.outer.lateral(*zz) : 0.0;
  const int side = static_cast<int>(lat > 0.0) - static_cast<int>(lat < 0.0);
  const bool out = m_out_ != 0 || m_in_ != 0;  // inner lies inside outer
  const bool in = m_in_ != 0;
  const auto release = [&]
  {
    if (m_block_ != 0) {
      m_block_ = 0;
      log(t, "unblock", z_text(z));
    }
    m_unblock_armed_ = false;
  };
  switch (m_phase_) {
    case Phase::outside:
      if (in) {
        m_phase_ = Phase::fault;  // jumped inside at once: not a swing
        log(t, "fault", z_text(z));
      } else if (out) {
        m_phase_ = Phase::band;
        m_side_ = side;
        m_seen_inner_ = false;
        m_swing_deadline_ = t + m_d_.t_psb;
      }
      break;
    case Phase::band:
      if (!out) {
        m_phase_ = Phase::outside;
      } else if (in) {
        m_phase_ = Phase::fault;  // crossed the band faster than t_psb
        log(t, "fault", z_text(z));
      }
      break;
    case Phase::swing:
      if (in && !m_seen_inner_) {
        m_seen_inner_ = true;
        log(t, "inner", z_text(z));
        if (m_d_.oos == Oos::way_in) {
          start_trip(t, "way in");
        }
      }
      if (!out) {
        if (m_seen_inner_ && side != 0 && m_side_ != 0 && side != m_side_) {
          ++m_slips_;
          log(t, "slip", z_text(z));
          if (m_d_.oos == Oos::way_out) {
            start_trip(t, "way out");
          }
        }
        m_phase_ = Phase::outside;
        release();
      }
      break;
    case Phase::fault:
      if (!out) {
        m_phase_ = Phase::outside;
      } else if (!in) {
        // back between the blinders (fault cleared): time it as a swing
        // that would have just entered the band
        m_phase_ = Phase::band;
        m_side_ = side;
        m_seen_inner_ = false;
        m_swing_deadline_ = t + m_d_.t_psb;
      }
      break;
  }
}

bool PowerSwingDae::on_root(int k, double t, std::span<double> z)
{
  if (k < 2) {
    auto& h = k == 0 ? m_out_ : m_in_;
    const double gk = g_region(k == 0 ? m_d_.outer : m_d_.inner, z);
    if (gk < 0.0) {
      h = 1;
    } else if (gk > 0.0) {
      h = 0;
    } else {
      h = h != 0 ? 0 : 1;
    }
    advance(t, z);
    return false;
  }
  if (k == 2) {
    if (m_phase_ == Phase::band && t >= m_swing_deadline_ - 1e-12) {
      m_phase_ = Phase::swing;
      ++m_swings_;
      log(t, "swing", z_text(z));
      if (m_d_.block) {
        m_block_ = 1;
        log(t, "block", {});
        m_unblock_armed_ = m_d_.t_unblock > 0.0;
        m_unblock_deadline_ = t + m_d_.t_unblock;
      }
    } else if (m_unblock_armed_ && t >= m_unblock_deadline_ - 1e-12) {
      m_unblock_armed_ = false;
      m_block_ = 0;
      log(t, "unblock", "t_unblock expired");
    }
    return false;
  }
  if (m_trip_ == RelayStage::State::picked) {
    log(t, "trip", "out of step");
    if (m_d_.breaker_time > 0.0) {
      m_trip_ = RelayStage::State::tripping;
      m_trip_deadline_ = t + m_d_.breaker_time;
    } else {
      operate(t);
    }
  } else if (m_trip_ == RelayStage::State::tripping) {
    operate(t);
  }
  return false;
}

bool PowerSwingDae::update_modes(double t, std::span<const double> z)
{
  // a jump of the impedance at an event (fault, switching): no root is
  // seen across the restart; the dead band keeps a root just crossed
  bool flipped = false;
  for (int k = 0; k < 2; ++k) {
    auto& h = k == 0 ? m_out_ : m_in_;
    const double gk = g_region(k == 0 ? m_d_.outer : m_d_.inner, z);
    if (h != 0 && gk > k_relay_band) {
      h = 0;
      flipped = true;
    } else if (h == 0 && gk < -k_relay_band) {
      h = 1;
      flipped = true;
    }
  }
  if (flipped) {
    advance(t, z);
  }
  return false;
}

bool PowerSwingDae::settled() const
{
  return m_phase_ != Phase::band && m_trip_ != RelayStage::State::picked
      && m_trip_ != RelayStage::State::tripping;
}

// ---- teleprotection ------------------------------------------------------

TeleprotectionDae::TeleprotectionDae(Data d, TopologyManager& topology)
    : m_d_(std::move(d))
    , m_topology_(&topology)
{
}

std::expected<void, std::string> TeleprotectionDae::initialize(
    std::span<double> /*z*/)
{
  m_rx_ = Rx::none;
  m_state_ = RelayStage::State::idle;
  return {};
}

bool TeleprotectionDae::sending() const
{
  const auto st = m_d_.remote->stages().front().state;
  using S = RelayStage::State;
  return m_d_.scheme == Scheme::pott ? st != S::idle
                                     : (st == S::tripping || st == S::done);
}

bool TeleprotectionDae::armed() const
{
  return m_d_.local->stages().front().state == RelayStage::State::picked;
}

void TeleprotectionDae::log(double t, std::string action) const
{
  m_topology_->log(SwitchingEvent {
      .t = t,
      .device = m_d_.name,
      .stage = m_d_.stage,
      .action = std::move(action),
      .target = "teleprotection",
      .detail =
          std::format("{} from '{}' to '{}'",
                      m_d_.scheme == Scheme::pott ? "pott" : "acceleration",
                      m_d_.remote->name(),
                      m_d_.local->name()),
  });
}

void TeleprotectionDae::evaluate(double t)
{
  using S = RelayStage::State;
  if (m_state_ == S::tripping || m_state_ == S::done) {
    return;
  }
  // the channel
  const bool send = sending();
  if (send && m_rx_ == Rx::none) {
    log(t, "send");
    if (m_d_.channel_time > 0.0) {
      m_rx_ = Rx::pending;
      m_rx_deadline_ = t + m_d_.channel_time;
    } else {
      m_rx_ = Rx::received;
      log(t, "receive");
    }
  } else if (!send && m_rx_ != Rx::none && m_d_.scheme == Scheme::pott) {
    m_rx_ = Rx::none;  // the permissive drops with the remote zone
    log(t, "drop");
  }
  // the trip logic
  const bool all = m_rx_ == Rx::received && armed();
  if (m_state_ == S::idle && all) {
    m_state_ = S::picked;
    log(t, "pickup");
    m_deadline_ = t + m_d_.delay;
    if (m_d_.delay <= 0.0) {
      (void)on_root(1, t, {});
    }
  } else if (m_state_ == S::picked && !all) {
    m_state_ = S::idle;
    log(t, "reset");
  }
}

void TeleprotectionDae::roots(double t,
                              std::span<const double> /*z*/,
                              std::span<double> g) const
{
  g[0] = m_rx_ == Rx::pending ? t - m_rx_deadline_ : -1.0;
  g[1] = (m_state_ == RelayStage::State::picked
          || m_state_ == RelayStage::State::tripping)
      ? t - m_deadline_
      : -1.0;
}

RootPolicy TeleprotectionDae::root_policy(int /*k*/) const
{
  return RootPolicy::not_held(
      "scheduled: the channel / trip timer (t - deadline)");
}

bool TeleprotectionDae::on_root(int k, double t, std::span<double> /*z*/)
{
  using S = RelayStage::State;
  if (k == 0) {
    if (m_rx_ == Rx::pending) {
      m_rx_ = Rx::received;
      log(t, "receive");
      evaluate(t);
    }
    return false;
  }
  if (m_state_ == S::picked) {
    log(t, "trip");
    if (m_d_.breaker_time > 0.0) {
      m_state_ = S::tripping;
      m_deadline_ = t + m_d_.breaker_time;
      return false;
    }
  } else if (m_state_ != S::tripping) {
    return false;
  }
  m_state_ = S::done;
  log(t, "operate");
  for (auto a : m_d_.actions) {
    a.source = m_d_.name;
    a.stage = m_d_.stage;
    m_topology_->post(std::move(a));
  }
  return false;
}

bool TeleprotectionDae::update_modes(double t, std::span<const double> /*z*/)
{
  evaluate(t);
  return false;
}

bool TeleprotectionDae::settled() const
{
  return m_rx_ != Rx::pending && m_state_ != RelayStage::State::picked
      && m_state_ != RelayStage::State::tripping;
}

// ---- impedance probe -------------------------------------------------------

ImpedanceProbe::ImpedanceProbe(const DaeProblem& problem, double dt)
    : m_dt_(dt)
{
  const auto add = [&](const ApparentImpedance& za, std::string_view dev)
  {
    const auto it = std::ranges::find_if(
        m_points_,
        [&](const Point& p)
        {
          return p.zapp.kind == za.kind && p.zapp.network == za.network
              && p.zapp.branch == za.branch && p.zapp.from == za.from
              && p.zapp.zr == za.zr && p.zapp.zi == za.zi;
        });
    if (it != m_points_.end()) {
      it->devices.emplace_back(dev);
      return;
    }
    m_points_.push_back(Point {.zapp = za, .devices = {std::string {dev}}});
  };
  for (const auto& d : problem.devices()) {
    if (const auto* r = dynamic_cast<const RelayDae*>(d.get())) {
      for (const auto& st : r->stages()) {
        for (const auto& c : st.conditions) {
          if (c.measure.kind == Measure::Kind::impedance) {
            add(c.measure.zapp, r->name());
          }
        }
      }
    } else if (const auto* p = dynamic_cast<const PowerSwingDae*>(d.get())) {
      add(p->impedance(), p->name());
    }
  }
}

void ImpedanceProbe::sample(double t, std::span<const double> z)
{
  if (m_points_.empty() || (m_dt_ > 0.0 && t < m_next_)) {
    return;
  }
  m_next_ = t + (m_dt_ * (1.0 - 1e-9));
  for (std::size_t p = 0; p < m_points_.size(); ++p) {
    if (const auto zz = m_points_[p].zapp.value(z)) {
      m_samples_.push_back(
          Sample {.t = t, .point = static_cast<int>(p), .z = *zz});
    }
  }
}

// ---- build ------------------------------------------------------------

namespace
{

struct ProtBuilder
{
  // a short-lived builder over the caller's objects (never stored)
  // NOLINTNEXTLINE(cppcoreguidelines-avoid-const-or-ref-data-members)
  const DynamicSystem& dyn;
  // NOLINTNEXTLINE(cppcoreguidelines-avoid-const-or-ref-data-members)
  ProtectionBuild& pb;
  std::flat_map<int, FrequencyMeterDae*> meters {};

  template<class Uids>
  [[nodiscard]] static int index_of(const Uids& uids, Uid uid)
  {
    const auto it = std::ranges::find(uids, uid);
    return it == uids.end() ? -1 : static_cast<int>(it - uids.begin());
  }

  [[nodiscard]] std::expected<int, std::string> bus(std::string_view what,
                                                    Uid uid) const
  {
    const int b = index_of(pb.bus_uids, uid);
    if (b < 0) {
      return std::unexpected(std::format("{}: unknown bus {}", what, uid));
    }
    return b;
  }

  [[nodiscard]] std::expected<int, std::string> gen(std::string_view what,
                                                    Uid uid) const
  {
    const int g = index_of(pb.gen_uids, uid);
    if (g < 0) {
      return std::unexpected(
          std::format("{}: unknown generator {}", what, uid));
    }
    return g;
  }

  [[nodiscard]] std::expected<MachineDae*, std::string> machine(
      std::string_view what, Uid uid) const
  {
    auto g = gen(what, uid);
    if (!g) {
      return std::unexpected(g.error());
    }
    auto* m = pb.machine_of[static_cast<std::size_t>(*g)];
    if (m == nullptr) {
      return std::unexpected(
          std::format("{}: generator {} has no machine model", what, uid));
    }
    return m;
  }

  /// The meter of bus b (created with the defaults or its record).
  FrequencyMeterDae& meter(int b)
  {
    if (const auto it = meters.find(b); it != meters.end()) {
      return *it->second;
    }
    FrequencyMeterDae::Data d {
        .name = std::format("fm_{}", pb.bus_names[static_cast<std::size_t>(b)]),
        .bus = b,
    };
    for (const auto& m : dyn.frequency_meter_array) {
      if (index_of(pb.bus_uids, m.bus) == b) {
        d.name = m.name;
        d.tf = m.tf.value_or(d.tf);
        d.t_rocof = m.t_rocof.value_or(d.t_rocof);
      }
    }
    if (pb.bus_frequency == nullptr) {
      throw std::invalid_argument(
          "frequency meters need the bus-frequency "
          "devices");
    }
    if (!(d.tf > 0.0)) {
      throw std::invalid_argument(std::format(
          "frequency meter '{}': tf = {} must be > 0", d.name, d.tf));
    }
    const auto& freq = pb.bus_frequency->get(b, d.tf);
    auto dev = std::make_unique<FrequencyMeterDae>(*pb.ctx, std::move(d), freq);
    auto* p = dev.get();
    pb.problem->add_device(std::move(dev));
    pb.topology->add_bus_device(
        last_device(), b, [p](std::span<double> z) { p->reset_state(z); });
    meters.emplace(b, p);
    return *p;
  }

  [[nodiscard]] DeviceIdx last_device() const
  {
    return narrow_idx<DeviceTag>(pb.problem->devices().size() - 1);
  }

  /// Dropout differential of a frequency condition [Hz]: the record's,
  /// else the options' / built-in band (`relay_reset_bands`).
  [[nodiscard]] double f_dropout(const OptReal& own) const
  {
    return own.value_or(relay_reset_bands(dyn.options).f_dropout_hz);
  }

  /// Dropout differential of a RoCoF condition [Hz/s] (as f_dropout).
  [[nodiscard]] double rocof_dropout(const OptReal& own) const
  {
    return own.value_or(relay_reset_bands(dyn.options).rocof_dropout_hz_s);
  }

  /// Dropout differential [p.u.] of a voltage condition with pickup
  /// `v_pu`, from the record's reset ratio, else the options' /
  /// built-in one of its sense.
  [[nodiscard]] double v_dropout(const OptReal& own_ratio,
                                 double v_pu,
                                 bool below) const
  {
    const auto b = relay_reset_bands(dyn.options);
    return voltage_dropout(
        own_ratio.value_or(below ? b.uv_reset_ratio : b.ov_reset_ratio), v_pu);
  }

  [[nodiscard]] Measure f_bus(int b)
  {
    const auto& m = meter(b);
    return Measure {
        .kind = Measure::Kind::var_affine,
        .var = m.var_f(),
        .a = pb.ctx->f_base,
        .b = 0.0,
        .label = std::format("f({}) [Hz]", m.name()),
    };
  }
  [[nodiscard]] Measure rocof_bus(int b)
  {
    const auto& m = meter(b);
    return Measure {
        .kind = Measure::Kind::var_affine,
        .var = m.var_rocof(),
        .label = std::format("rocof({}) [Hz/s]", m.name()),
    };
  }
  [[nodiscard]] Measure speed(const MachineDae& m) const
  {
    return Measure {
        .kind = Measure::Kind::var_affine,
        .var = m.var_dw(),
        .a = pb.ctx->f_base,
        .b = pb.ctx->f_base,
        .label = std::format("speed({}) [Hz]", m.name()),
    };
  }

  [[nodiscard]] std::expected<void, std::string> actions(
      std::string_view what,
      const Array<Uid>& demands,
      double fraction,
      const Array<Uid>& gens,
      const Array<Uid>& lines,
      std::vector<SwitchAction>& out) const
  {
    for (const auto u : demands) {
      const int d = index_of(pb.demand_uids, u);
      if (d < 0) {
        return std::unexpected(std::format("{}: unknown demand {}", what, u));
      }
      out.push_back(SwitchAction {
          .kind = SwitchAction::Kind::shed_load,
          .target = d,
          .fraction = fraction,
      });
    }
    for (const auto u : gens) {
      auto g = gen(what, u);
      if (!g) {
        return std::unexpected(g.error());
      }
      out.push_back(SwitchAction {
          .kind = SwitchAction::Kind::trip_generator,
          .target = *g,
      });
    }
    for (const auto u : lines) {
      const int k = index_of(pb.line_uids, u);
      if (k < 0) {
        return std::unexpected(std::format("{}: unknown line {}", what, u));
      }
      out.push_back(SwitchAction {
          .kind = SwitchAction::Kind::open_branch,
          .target = k,
      });
    }
    return {};
  }

  /// Add a relay; bound to `bus` (switched out with it) when >= 0.
  void add_relay(std::string model,
                 std::string name,
                 std::vector<RelayStage> stages,
                 int bus,
                 RelayDae::Logic logic = {}) const
  {
    const bool watch = dyn.options.relay_watch_operated.value_or(false);
    for (auto& s : stages) {
      s.watch_operated = watch;
    }
    pb.problem->add_device(std::make_unique<RelayDae>(std::move(model),
                                                      std::move(name),
                                                      std::move(stages),
                                                      *pb.topology,
                                                      std::move(logic)));
    if (bus >= 0) {
      pb.topology->add_bus_device(last_device(), bus);
    }
  }

  [[nodiscard]] std::expected<void, std::string> frequency_relays()
  {
    for (const auto& r : dyn.frequency_relay_array) {
      const auto what = std::format("frequency relay '{}'", r.name);
      RelayStage s {
          .delay = r.delay.value_or(0.0),
          .breaker_time = r.breaker_time.value_or(0.0),
      };
      int bus_of = -1;
      if (r.generator) {
        auto m = machine(what, *r.generator);
        if (!m) {
          return std::unexpected(m.error());
        }
        bus_of = (*m)->bus();
        if (r.f_hz) {
          s.conditions.push_back(Condition {
              .measure = speed(**m),
              .threshold = *r.f_hz,
              .below = prot_lower(r.mode.value_or("under")) != "over",
              .dropout = f_dropout(r.f_dropout_hz),
          });
        }
        if (r.rocof_hz_s) {
          return std::unexpected(std::format(
              "{}: rocof_hz_s needs a bus measurement ('bus')", what));
        }
      } else if (r.bus) {
        auto b = bus(what, *r.bus);
        if (!b) {
          return std::unexpected(b.error());
        }
        bus_of = *b;
        if (r.f_hz) {
          s.conditions.push_back(Condition {
              .measure = f_bus(*b),
              .threshold = *r.f_hz,
              .below = prot_lower(r.mode.value_or("under")) != "over",
              .dropout = f_dropout(r.f_dropout_hz),
          });
        }
        if (r.rocof_hz_s) {
          s.conditions.push_back(Condition {
              .measure = rocof_bus(*b),
              .threshold = *r.rocof_hz_s,
              .below = *r.rocof_hz_s < 0.0,
              .dropout = rocof_dropout(r.rocof_dropout_hz_s),
          });
        }
      } else {
        return std::unexpected(
            std::format("{}: needs 'bus' or 'generator'", what));
      }
      if (s.conditions.empty()) {
        return std::unexpected(
            std::format("{}: needs 'f_hz' and/or 'rocof_hz_s'", what));
      }
      if (auto a = actions(what,
                           r.shed_demand,
                           r.shed_fraction.value_or(1.0),
                           r.trip_generator,
                           r.open_line,
                           s.actions);
          !a)
      {
        return std::unexpected(a.error());
      }
      std::vector<RelayStage> st;
      st.push_back(std::move(s));
      add_relay("frequency_relay", r.name, std::move(st), bus_of);
    }
    return {};
  }

  [[nodiscard]] std::expected<void, std::string> voltage_relays()
  {
    for (const auto& r : dyn.voltage_relay_array) {
      const auto what = std::format("voltage relay '{}'", r.name);
      auto b = bus(what, r.bus);
      if (!b) {
        return std::unexpected(b.error());
      }
      const auto curve = prot_lower(r.curve.value_or("definite"));
      if (curve != "definite" && curve != "inverse") {
        return std::unexpected(std::format(
            "{}: curve '{}' is not definite | inverse", what, curve));
      }
      RelayStage s {
          .delay = r.delay.value_or(0.0),
          .breaker_time = r.breaker_time.value_or(0.0),
          .inverse = curve == "inverse",
          .tms = r.tms.value_or(1.0),
          .k = r.k.value_or(1.0),
          .alpha = r.alpha.value_or(1.0),
      };
      const bool below = prot_lower(r.mode.value_or("under")) != "over";
      // an inverse-time stage holds its integral inside the band (rate 0
      // for M <= 1) and restarts it at the next pickup
      s.conditions.push_back(Condition {
          .measure =
              Measure {
                  .kind = Measure::Kind::vmag,
                  .bus = pb.ctx->bus_vars(*b),
                  .label =
                      std::format("|V|({}) [p.u.]",
                                  pb.bus_names[static_cast<std::size_t>(*b)]),
              },
          .threshold = r.v_pu,
          .below = below,
          .dropout = v_dropout(r.reset_ratio, r.v_pu, below),
      });
      if (auto a = actions(what,
                           r.shed_demand,
                           r.shed_fraction.value_or(1.0),
                           r.trip_generator,
                           r.open_line,
                           s.actions);
          !a)
      {
        return std::unexpected(a.error());
      }
      std::vector<RelayStage> st;
      st.push_back(std::move(s));
      add_relay("voltage_relay", r.name, std::move(st), *b);
    }
    return {};
  }

  /// IBR ride-through protection: one stage per curve point, RoCoF and
  /// the supervised phase jump; every stage trips the generator.
  [[nodiscard]] std::expected<void, std::string> ibr_protections()
  {
    for (const auto& r : dyn.ibr_protection_array) {
      const auto what = std::format("IBR protection '{}'", r.name);
      auto g = gen(what, r.generator);
      if (!g) {
        return std::unexpected(g.error());
      }
      const Uid bus_uid =
          r.bus.value_or(pb.gen_bus_uids.empty()
                             ? unknown_uid
                             : pb.gen_bus_uids[static_cast<std::size_t>(*g)]);
      auto b = bus(what, bus_uid);
      if (!b) {
        return std::unexpected(b.error());
      }
      const auto forming = prot_lower(r.forming.value_or("gfl"));
      if (forming != "gfl" && forming != "gfm") {
        return std::unexpected(
            std::format("{}: forming '{}' is not gfl | gfm", what, forming));
      }
      const double brk = r.breaker_time.value_or(0.0);
      const auto bv = pb.ctx->bus_vars(*b);
      const auto& bname = pb.bus_names[static_cast<std::size_t>(*b)];
      const Measure vmag {
          .kind = Measure::Kind::vmag,
          .bus = bv,
          .label = std::format("|V|({}) [p.u.]", bname),
      };
      std::vector<RelayStage> st;
      const auto add = [&](std::vector<Condition> c, double delay)
      {
        RelayStage s {
            .number = static_cast<int>(st.size()) + 1,
            .conditions = std::move(c),
            .delay = delay,
            .breaker_time = brk,
            .actions = {SwitchAction {
                .kind = SwitchAction::Kind::trip_generator,
                .target = *g,
            }},
        };
        // no reset band for ride-through curves, RoCoF and the phase
        // jump: their roots hold the condition (RootPolicy::held)
        for (auto& cond : s.conditions) {
          cond.hold = true;
        }
        st.push_back(std::move(s));
      };
      const auto curve = [&](std::string_view field,
                             const Array<Real>& t,
                             const Array<Real>& x,
                             const Measure& m,
                             bool below) -> std::expected<void, std::string>
      {
        if (t.size() != x.size()) {
          return std::unexpected(
              std::format("{}: {} curve has {} durations and {} levels",
                          what,
                          field,
                          t.size(),
                          x.size()));
        }
        for (std::size_t k = 0; k < t.size(); ++k) {
          if (!(t[k] >= 0.0) || !std::isfinite(t[k])) {
            return std::unexpected(std::format(
                "{}: {} duration {} s must be >= 0", what, field, t[k]));
          }
          add({Condition {.measure = m, .threshold = x[k], .below = below}},
              t[k]);
        }
        return {};
      };
      for (const auto& r2 : {curve("uv", r.uv_t, r.uv_v, vmag, true),
                             curve("ov", r.ov_t, r.ov_v, vmag, false)})
      {
        if (!r2) {
          return std::unexpected(r2.error());
        }
      }
      if (!r.uf_t.empty() || !r.of_t.empty() || !r.uf_hz.empty()
          || !r.of_hz.empty())
      {
        const auto f = f_bus(*b);
        for (const auto& r2 : {curve("uf", r.uf_t, r.uf_hz, f, true),
                               curve("of", r.of_t, r.of_hz, f, false)})
        {
          if (!r2) {
            return std::unexpected(r2.error());
          }
        }
      }
      if (const auto& rocof = r.rocof_hz_s; rocof.has_value()) {
        const double lim = rocof.value_or(0.0);  // [Hz/s]
        if (!(lim > 0.0)) {
          return std::unexpected(
              std::format("{}: rocof_hz_s = {} Hz/s must be > 0", what, lim));
        }
        const auto rc = rocof_bus(*b);
        const double d = r.rocof_delay.value_or(0.0);
        add({Condition {.measure = rc, .threshold = lim, .below = false}}, d);
        add({Condition {.measure = rc, .threshold = -lim, .below = true}}, d);
      }
      const double jump = r.phase_jump_deg.value_or(
          forming == "gfm" ? k_ibr_phase_jump_gfm_deg
                           : k_ibr_phase_jump_gfl_deg);
      if (jump > 0.0) {
        const double tf = r.phase_jump_tf.value_or(0.02);
        if (!(tf > 0.0)) {
          return std::unexpected(
              std::format("{}: phase_jump_tf = {} s must be > 0", what, tf));
        }
        if (pb.bus_frequency == nullptr) {
          return std::unexpected(std::format(
              "{}: the phase jump needs the bus-frequency devices", what));
        }
        const auto& w = pb.bus_frequency->get(*b, tf);
        add(
            {
                Condition {
                    .measure =
                        Measure {
                            .kind = Measure::Kind::phase_jump_deg,
                            .var = w.var_x(),
                            .bus = bv,
                            .label = std::format("phase jump({}) [deg]", bname),
                        },
                    .threshold = jump,
                    .below = false,
                },
                Condition {
                    .measure = vmag,
                    .threshold = r.phase_jump_vmin.value_or(0.5),
                    .below = false,
                },
            },
            0.0);
      }
      if (st.empty()) {
        return std::unexpected(std::format(
            "{}: no criterion (curves, rocof_hz_s, phase_jump_deg)", what));
      }
      add_relay("ibr_protection", r.name, std::move(st), *b);
    }
    return {};
  }

  [[nodiscard]] std::expected<void, std::string> generator_protections()
  {
    for (const auto& r : dyn.generator_protection_array) {
      const auto what = std::format("generator protection '{}'", r.name);
      auto m = machine(what, r.generator);
      if (!m) {
        return std::unexpected(m.error());
      }
      const int g = *gen(what, r.generator);
      const MachineDae& mach = **m;
      std::vector<RelayStage> st;
      const auto add =
          [&](Measure meas, double th, bool below, double dropout = 0.0)
      {
        RelayStage s {
            .number = static_cast<int>(st.size()) + 1,
            .delay = r.delay.value_or(0.0),
            .breaker_time = r.breaker_time.value_or(0.0),
        };
        s.conditions.push_back(Condition {
            .measure = std::move(meas),
            .threshold = th,
            .below = below,
            .dropout = dropout,
        });
        s.actions.push_back(SwitchAction {
            .kind = SwitchAction::Kind::trip_generator,
            .target = g,
        });
        st.push_back(std::move(s));
      };
      // the speed stages are frequency stages (their dropout); pole slip
      // and the Efd limits keep the reset at the threshold
      const double f_drop = f_dropout(r.f_dropout_hz);
      if (r.over_speed_hz) {
        add(speed(mach), *r.over_speed_hz, false, f_drop);
      }
      if (r.under_speed_hz) {
        add(speed(mach), *r.under_speed_hz, true, f_drop);
      }
      if (r.pole_slip_deg) {
        add(Measure {.kind = Measure::Kind::load_angle_deg,
                     .bus = pb.ctx->bus_vars(mach.bus()),
                     .machine = &mach,
                     .label = std::format("load angle({}) [deg]", mach.name())},
            *r.pole_slip_deg,
            false);
      }
      if (r.efd_max) {
        add(Measure {.kind = Measure::Kind::efd,
                     .machine = &mach,
                     .label = std::format("efd({}) [p.u.]", mach.name())},
            *r.efd_max,
            false);
      }
      if (r.efd_min) {
        add(Measure {.kind = Measure::Kind::efd,
                     .machine = &mach,
                     .label = std::format("efd({}) [p.u.]", mach.name())},
            *r.efd_min,
            true);
      }
      if (st.empty()) {
        return std::unexpected(std::format("{}: no criterion given", what));
      }
      add_relay("generator_protection", r.name, std::move(st), mach.bus());
    }
    return {};
  }

  [[nodiscard]] std::expected<void, std::string> edac()
  {
    for (const auto& r : dyn.edac_array) {
      const auto what = std::format("EDAC '{}'", r.name);
      std::vector<int> loads;
      int load_bus = -1;
      if (r.demand) {
        const int d = index_of(pb.demand_uids, *r.demand);
        if (d < 0) {
          return std::unexpected(
              std::format("{}: unknown demand {}", what, *r.demand));
        }
        loads.push_back(d);
        load_bus = pb.topology->demand_bus(d);
      } else if (r.bus) {
        auto b = bus(what, *r.bus);
        if (!b) {
          return std::unexpected(b.error());
        }
        load_bus = *b;
        for (int d = 0; d < pb.topology->num_demands(); ++d) {
          if (pb.topology->demand_bus(d) == *b) {
            loads.push_back(d);
          }
        }
      } else {
        return std::unexpected(
            std::format("{}: needs 'demand' or 'bus'", what));
      }
      int mb = load_bus;
      if (const OptUid meter = r.meter_bus; meter.has_value()) {
        auto b = bus(what, *meter);
        if (!b) {
          return std::unexpected(b.error());
        }
        mb = *b;
      }
      RelayStage s {
          .number = r.stage,
          .delay = r.delay.value_or(0.0),
          .breaker_time = r.breaker_time.value_or(0.0),
      };
      if (const OptReal f = r.f_hz; f.has_value()) {
        s.conditions.push_back(
            Condition {.measure = f_bus(mb),
                       .threshold = *f,
                       .below = true,
                       .dropout = f_dropout(r.f_dropout_hz)});
      }
      if (const OptReal rr = r.rocof_hz_s; rr.has_value()) {
        s.conditions.push_back(Condition {
            .measure = rocof_bus(mb),
            .threshold = *rr,
            .below = *rr < 0.0,
            .dropout = rocof_dropout(r.rocof_dropout_hz_s),
        });
      }
      if (s.conditions.empty()) {
        return std::unexpected(
            std::format("{}: needs 'f_hz' and/or 'rocof_hz_s'", what));
      }
      for (const int d : loads) {
        s.actions.push_back(SwitchAction {
            .kind = SwitchAction::Kind::shed_load,
            .target = d,
            .fraction = r.shed_fraction,
        });
      }
      const OptName scheme = r.scheme;
      const auto name =
          scheme.has_value() ? std::format("{}/{}", *scheme, r.name) : r.name;
      std::vector<RelayStage> st;
      st.push_back(std::move(s));
      add_relay("edac", name, std::move(st), mb);
    }
    return {};
  }

  // ---- special protection schemes (EDAG / ERAG are the simple case) --

  /// One condition of a special protection scheme (and the trigger of
  /// an EDAG / ERAG record, translated): measure, threshold, sense.
  [[nodiscard]] std::expected<Condition, std::string> scheme_condition(
      std::string_view what, const SchemeCondition& c)
  {
    const auto k = prot_lower(c.kind);
    const auto mode = c.mode ? std::optional {prot_lower(*c.mode)}
                             : std::optional<std::string> {};
    if (mode && *mode != "over" && *mode != "under") {
      return std::unexpected(std::format(
          "{}: mode '{}' is not over | under", what, c.mode.value_or("")));
    }
    const bool under = mode.value_or("over") == "under";
    const auto need_bus =
        [&](const OptUid& u,
            std::string_view field) -> std::expected<int, std::string>
    {
      if (!u) {
        return std::unexpected(
            std::format("{}: condition '{}' needs '{}'", what, k, field));
      }
      return bus(what, *u);
    };
    const auto need_line = [&] -> std::expected<int, std::string>
    {
      if (!c.line) {
        return std::unexpected(
            std::format("{}: condition '{}' needs 'line'", what, k));
      }
      const int l = index_of(pb.line_uids, *c.line);
      if (l < 0) {
        return std::unexpected(
            std::format("{}: unknown line {}", what, *c.line));
      }
      return l;
    };
    const bool valued = k != "line_open" && k != "line_closed";
    if (valued && !c.value) {
      return std::unexpected(
          std::format("{}: condition '{}' needs 'value'", what, k));
    }
    const double v = c.value.value_or(0.0);
    const double drop = c.dropout.value_or(0.0);
    if (k == "frequency") {
      auto b = need_bus(c.bus, "bus");
      if (!b) {
        return std::unexpected(b.error());
      }
      return Condition {
          .measure = f_bus(*b),
          .threshold = v,
          .below = under,
          .dropout = f_dropout(c.dropout),
      };
    }
    if (k == "rocof") {
      auto b = need_bus(c.bus, "bus");
      if (!b) {
        return std::unexpected(b.error());
      }
      return Condition {
          .measure = rocof_bus(*b),
          .threshold = v,
          .below = mode ? under : v < 0.0,
          .dropout = rocof_dropout(c.dropout),
      };
    }
    if (k == "voltage") {
      auto b = need_bus(c.bus, "bus");
      if (!b) {
        return std::unexpected(b.error());
      }
      return Condition {
          .measure =
              Measure {
                  .kind = Measure::Kind::vmag,
                  .bus = pb.ctx->bus_vars(*b),
                  .label =
                      std::format("|V|({}) [p.u.]",
                                  pb.bus_names[static_cast<std::size_t>(*b)]),
              },
          .threshold = v,
          .below = under,
          .dropout = c.dropout ? drop : v_dropout(OptReal {}, v, under),
      };
    }
    if (k == "line_flow") {
      auto l = need_line();
      if (!l) {
        return std::unexpected(l.error());
      }
      const auto& br = pb.network->branch(*l);
      bool from = true;
      if (c.bus) {
        auto b = bus(what, *c.bus);
        if (!b) {
          return std::unexpected(b.error());
        }
        if (*b != br.from && *b != br.to) {
          return std::unexpected(
              std::format("{}: bus {} is not an end of line {}",
                          what,
                          c.bus.value_or(unknown_uid),
                          c.line.value_or(unknown_uid)));
        }
        from = *b == br.from;
      }
      const bool absolute = !c.signed_flow.value_or(false);
      return Condition {
          .measure =
              Measure {
                  .kind = Measure::Kind::line_p_mw,
                  .bus = pb.ctx->bus_vars(from ? br.from : br.to),
                  .network = pb.network,
                  .branch = *l,
                  .from_end = from,
                  .absolute = absolute,
                  .s_base = pb.ctx->s_base,
                  // the EDAG label (|P| at bus_a) unchanged
                  .label = absolute && from
                      ? std::format("|P|(line {}) [MW]",
                                    c.line.value_or(unknown_uid))
                      : std::format("{}(line {}@{}) [MW]",
                                    absolute ? "|P|" : "P",
                                    c.line.value_or(unknown_uid),
                                    pb.bus_names[static_cast<std::size_t>(
                                        from ? br.from : br.to)]),
              },
          .threshold = v,
          .below = under,
          .dropout = drop,
      };
    }
    if (k == "line_open" || k == "line_closed") {
      auto l = need_line();
      if (!l) {
        return std::unexpected(l.error());
      }
      const bool open = k == "line_open";
      return Condition {
          .measure =
              Measure {
                  .kind = open ? Measure::Kind::line_open
                               : Measure::Kind::line_closed,
                  .network = pb.network,
                  .branch = *l,
                  .label = std::format("{}(line {})",
                                       open ? "open" : "closed",
                                       c.line.value_or(unknown_uid)),
              },
          .threshold = 0.5,
          .below = false,
      };
    }
    if (k == "angle_difference") {
      auto a = need_bus(c.bus, "bus");
      if (!a) {
        return std::unexpected(a.error());
      }
      auto b = need_bus(c.bus_b, "bus_b");
      if (!b) {
        return std::unexpected(b.error());
      }
      return Condition {
          .measure =
              Measure {
                  .kind = Measure::Kind::angle_diff_deg,
                  .bus = pb.ctx->bus_vars(*a),
                  .bus_b = pb.ctx->bus_vars(*b),
                  .label =
                      std::format("theta({}) - theta({}) [deg]",
                                  pb.bus_names[static_cast<std::size_t>(*a)],
                                  pb.bus_names[static_cast<std::size_t>(*b)]),
              },
          .threshold = v,
          .below = under,
          .dropout = drop,
      };
    }
    return std::unexpected(
        std::format("{}: condition kind '{}' is not frequency | rocof | "
                    "voltage | line_flow | line_open | line_closed | "
                    "angle_difference",
                    what,
                    c.kind));
  }

  /// The switch actions of one scheme action row (and of an EDAG / ERAG
  /// record, translated).
  [[nodiscard]] std::expected<void, std::string> scheme_action(
      std::string_view what,
      const SchemeAction& a,
      std::vector<SwitchAction>& out) const
  {
    const auto k = prot_lower(a.kind);
    const double frac = a.fraction.value_or(1.0);
    for (const auto u : a.elements) {
      if (k == "trip_generator" || k == "reduce_generation") {
        auto g = gen(what, u);
        if (!g) {
          return std::unexpected(g.error());
        }
        out.push_back(SwitchAction {
            .kind = k == "trip_generator"
                ? SwitchAction::Kind::trip_generator
                : SwitchAction::Kind::reduce_generation,
            .target = *g,
            .fraction = frac,
        });
      } else if (k == "shed_load") {
        const int d = index_of(pb.demand_uids, u);
        if (d < 0) {
          return std::unexpected(std::format("{}: unknown demand {}", what, u));
        }
        out.push_back(SwitchAction {
            .kind = SwitchAction::Kind::shed_load,
            .target = d,
            .fraction = frac,
        });
      } else if (k == "open_line" || k == "block_reclose") {
        const int l = index_of(pb.line_uids, u);
        if (l < 0) {
          return std::unexpected(std::format("{}: unknown line {}", what, u));
        }
        out.push_back(SwitchAction {
            .kind = k == "open_line" ? SwitchAction::Kind::open_branch
                                     : SwitchAction::Kind::block_reclose,
            .target = l,
        });
      } else {
        return std::unexpected(std::format(
            "{}: action kind '{}' is not trip_generator | reduce_generation "
            "| shed_load | open_line | block_reclose",
            what,
            a.kind));
      }
    }
    return {};
  }

  /// EDAG / ERAG: one trigger (frequency and/or RoCoF at a bus, a line
  /// flow, a line opening) and one action on its generators, through
  /// the special-protection condition and action code.
  [[nodiscard]] std::expected<void, std::string> edag()
  {
    for (const auto& r : dyn.edag_array) {
      const auto what = std::format("EDAG/ERAG '{}'", r.name);
      const auto mode = prot_lower(r.mode.value_or("trip"));
      if (mode != "trip" && mode != "reduce") {
        return std::unexpected(
            std::format("{}: mode '{}' is not trip | reduce", what, mode));
      }
      const auto trig = prot_lower(r.trigger);
      std::vector<SchemeCondition> conds;
      int bound = -1;
      if (trig == "frequency") {
        if (!r.bus) {
          return std::unexpected(
              std::format("{}: frequency trigger needs 'bus'", what));
        }
        auto b = bus(what, *r.bus);
        if (!b) {
          return std::unexpected(b.error());
        }
        bound = *b;
        if (r.f_hz) {
          conds.push_back(SchemeCondition {
              .kind = "frequency",
              .bus = r.bus,
              .mode = r.f_mode.value_or("over"),
              .value = r.f_hz,
              .dropout = r.f_dropout_hz,
          });
        }
        if (r.rocof_hz_s) {
          conds.push_back(SchemeCondition {
              .kind = "rocof",
              .bus = r.bus,
              .value = r.rocof_hz_s,
              .dropout = r.rocof_dropout_hz_s,
          });
        }
      } else if (trig == "line_flow" || trig == "line_open") {
        if (!r.line) {
          return std::unexpected(
              std::format("{}: {} needs 'line'", what, trig));
        }
        if (trig == "line_flow") {
          if (!r.p_mw) {
            return std::unexpected(
                std::format("{}: line_flow needs 'p_mw'", what));
          }
          conds.push_back(SchemeCondition {
              .kind = "line_flow",
              .line = r.line,
              .value = r.p_mw,
          });
        } else {
          conds.push_back(SchemeCondition {
              .kind = "line_open",
              .line = r.line,
          });
        }
      } else {
        return std::unexpected(std::format(
            "{}: trigger '{}' is not frequency | line_flow | line_open",
            what,
            r.trigger));
      }
      if (conds.empty()) {
        return std::unexpected(
            std::format("{}: needs 'f_hz' and/or 'rocof_hz_s'", what));
      }
      RelayStage s {
          .delay = r.delay.value_or(0.0),
          .breaker_time = r.breaker_time.value_or(0.0),
      };
      for (const auto& c : conds) {
        auto cc = scheme_condition(what, c);
        if (!cc) {
          return std::unexpected(cc.error());
        }
        s.conditions.push_back(std::move(*cc));
      }
      if (auto a =
              scheme_action(what,
                            SchemeAction {
                                .kind = mode == "trip" ? "trip_generator"
                                                       : "reduce_generation",
                                .elements = r.generators,
                                .fraction = r.fraction,
                            },
                            s.actions);
          !a)
      {
        return std::unexpected(a.error());
      }
      std::vector<RelayStage> st;
      st.push_back(std::move(s));
      add_relay(mode == "trip" ? "edag" : "erag", r.name, std::move(st), bound);
    }
    return {};
  }

  /// Special protection schemes: OR of AND-groups, arming, timed actions.
  [[nodiscard]] std::expected<void, std::string> special_protections()
  {
    std::flat_set<Uid> known;
    for (const auto& sp : dyn.special_protection_array) {
      known.insert(sp.uid);
    }
    for (const auto& c : dyn.scheme_condition_array) {
      if (!known.contains(c.scheme)) {
        return std::unexpected(std::format(
            "scheme condition '{}': unknown scheme {}", c.name, c.scheme));
      }
    }
    for (const auto& a : dyn.scheme_action_array) {
      if (!known.contains(a.scheme)) {
        return std::unexpected(std::format(
            "scheme action '{}': unknown scheme {}", a.name, a.scheme));
      }
    }
    for (const auto& sp : dyn.special_protection_array) {
      const auto what = std::format("special protection '{}'", sp.name);
      const auto arm_mode = prot_lower(sp.arm_mode.value_or("initial"));
      if (arm_mode != "initial" && arm_mode != "continuous") {
        return std::unexpected(std::format(
            "{}: arm_mode '{}' is not initial | continuous", what, arm_mode));
      }
      std::flat_map<int, std::vector<Condition>> groups;
      std::vector<Condition> arm;
      for (const auto& c : dyn.scheme_condition_array) {
        if (c.scheme != sp.uid) {
          continue;
        }
        const auto role = prot_lower(c.role.value_or("trigger"));
        if (role != "trigger" && role != "arm") {
          return std::unexpected(
              std::format("{}: condition '{}': role '{}' is not trigger | arm",
                          what,
                          c.name,
                          role));
        }
        auto cc =
            scheme_condition(std::format("{} condition '{}'", what, c.name), c);
        if (!cc) {
          return std::unexpected(cc.error());
        }
        if (role == "arm") {
          arm.push_back(std::move(*cc));
        } else {
          const int g = c.group.value_or(1);
          if (g < 1) {
            return std::unexpected(std::format(
                "{}: condition '{}': group numbers start at 1", what, c.name));
          }
          groups[g].push_back(std::move(*cc));
        }
      }
      if (groups.empty()) {
        return std::unexpected(std::format("{}: no trigger condition", what));
      }
      // actions in arrival order: channel + own delay + breaker
      const double channel = sp.channel_time.value_or(0.0);
      const double brk = sp.breaker_time.value_or(0.0);
      std::vector<std::pair<double, SwitchAction>> timed;
      if (!sp.monitor.value_or(false)) {
        for (const auto& a : dyn.scheme_action_array) {
          if (a.scheme != sp.uid) {
            continue;
          }
          std::vector<SwitchAction> acts;
          if (auto r = scheme_action(
                  std::format("{} action '{}'", what, a.name), a, acts);
              !r)
          {
            return std::unexpected(r.error());
          }
          const double after = channel + a.delay.value_or(0.0) + brk;
          for (auto& x : acts) {
            timed.emplace_back(after, std::move(x));
          }
        }
      }
      std::ranges::stable_sort(
          timed, {}, [](const auto& p) { return p.first; });
      std::vector<RelayStage> st;
      for (auto&& [g, conds] : groups) {
        RelayStage s {
            .number = g,
            .conditions = std::move(conds),
            .delay = sp.delay.value_or(0.0),
            .breaker_time = brk,
        };
        if (arm_mode == "continuous") {
          s.conditions.insert(s.conditions.end(), arm.begin(), arm.end());
        }
        for (const auto& [after, a] : timed) {
          s.actions.push_back(a);
          s.action_after.push_back(after);
        }
        st.push_back(std::move(s));
      }
      RelayDae::Logic logic {
          .one_shot = sp.one_shot.value_or(true),
      };
      if (arm_mode == "initial") {
        logic.arm = std::move(arm);
      }
      add_relay("special_protection",
                sp.name,
                std::move(st),
                /*bus=*/-1,
                std::move(logic));
    }
    return {};
  }

  // ---- impedance protections (21, 68/78, 85) ------------------------

  /// The relay end of an impedance element and its unit conversion.
  struct ImpedanceEnd
  {
    ApparentImpedance zapp {};
    int bus {-1};
    int branch {-1};
    double to_pu {1.0};  ///< setting unit -> system p.u.
    double line_angle {0.0};  ///< [rad]
  };

  [[nodiscard]] std::expected<ImpedanceEnd, std::string> impedance_end(
      std::string_view what,
      Uid line,
      const OptUid& bus_uid,
      const OptName& unit_name) const
  {
    const int k = index_of(pb.line_uids, line);
    if (k < 0) {
      return std::unexpected(std::format("{}: unknown line {}", what, line));
    }
    const auto& br = pb.network->branch(k);
    int b = br.from;
    if (bus_uid) {
      auto bi = bus(what, *bus_uid);
      if (!bi) {
        return std::unexpected(bi.error());
      }
      if (*bi != br.from && *bi != br.to) {
        return std::unexpected(std::format(
            "{}: bus {} is not an end of line {}", what, *bus_uid, line));
      }
      b = *bi;
    }
    const auto ku = static_cast<std::size_t>(k);
    const Complex zl = ku < pb.line_z.size() ? pb.line_z[ku] : Complex {};
    if (!(std::abs(zl) > 0.0)) {
      return std::unexpected(
          std::format("{}: line {} has no series impedance", what, line));
    }
    const auto bu = static_cast<std::size_t>(b);
    const double kv = bu < pb.bus_kv.size() ? pb.bus_kv[bu] : 0.0;
    const double z_base = kv > 0.0 ? kv * kv / pb.ctx->s_base : 0.0;
    ImpedanceEnd e {
        .zapp =
            ApparentImpedance {
                .kind = ApparentImpedance::Kind::branch_end,
                .network = pb.network,
                .branch = k,
                .from = b == br.from,
                .z_base_ohm = z_base,
                .label = std::format("{}@{}", line, pb.bus_names[bu]),
            },
        .bus = b,
        .branch = k,
        .line_angle = std::arg(zl),
    };
    const auto unit = prot_lower(unit_name.value_or("pu"));
    if (unit == "ohm") {
      if (!(z_base > 0.0)) {
        return std::unexpected(
            std::format("{}: unit 'ohm' needs the voltage [kV] of bus '{}'",
                        what,
                        pb.bus_names[bu]));
      }
      e.to_pu = 1.0 / z_base;
    } else if (unit == "line") {
      e.to_pu = std::abs(zl);
    } else if (unit != "pu") {
      return std::unexpected(
          std::format("{}: unit '{}' is not pu | ohm | line", what, unit));
    }
    return e;
  }

  [[nodiscard]] static double angle_of(const OptReal& deg, double dflt)
  {
    return deg ? *deg * std::numbers::pi / 180.0 : dflt;
  }

  [[nodiscard]] std::expected<std::vector<SwitchAction>, std::string>
  open_lines(std::string_view what,
             const Array<Uid>& lines,
             int default_branch,
             bool monitor) const
  {
    std::vector<SwitchAction> out;
    if (monitor) {
      return out;
    }
    if (lines.empty()) {
      out.push_back(SwitchAction {
          .kind = SwitchAction::Kind::open_branch,
          .target = default_branch,
      });
      return out;
    }
    if (auto a = actions(what, {}, 1.0, {}, lines, out); !a) {
      return std::unexpected(a.error());
    }
    return out;
  }

  std::flat_map<Uid, const PowerSwingDae*> swing_of {};
  std::flat_map<Uid, const RelayDae*> zone_of {};

  [[nodiscard]] std::expected<void, std::string> power_swings()
  {
    for (const auto& r : dyn.power_swing_array) {
      const auto what = std::format("power swing '{}'", r.name);
      auto e = impedance_end(what, r.line, r.bus, r.unit);
      if (!e) {
        return std::unexpected(e.error());
      }
      if (r.r_inner <= 0.0 || r.r_inner >= r.r_outer) {
        return std::unexpected(
            std::format("{}: needs 0 < r_inner < r_outer", what));
      }
      const auto shape = prot_lower(r.shape.value_or("blinders"));
      if (shape != "blinders" && shape != "mho") {
        return std::unexpected(
            std::format("{}: shape '{}' is not blinders | mho", what, shape));
      }
      const double ang = angle_of(r.angle_deg, e->line_angle);
      const double u = e->to_pu;
      const auto region = [&](double rb,
                              const OptReal& xl,
                              const OptReal& xb,
                              const OptReal& off)
      {
        if (shape == "mho") {
          // concentric mho circles (PSRC D6 §4.1.1)
          return ImpedanceRegion {
              .shape = ImpedanceRegion::Shape::mho,
              .angle = ang,
              .reach = rb * u,
              .offset = off.value_or(0.0) * u,
          };
        }
        ImpedanceRegion g {
            .shape = ImpedanceRegion::Shape::blinders,
            .angle = ang,
            .r_blind = rb * u,
            .x_limit = xl.value_or(0.0) * u,
        };
        if (xb) {
          g.x_bottom = *xb * u;
        }
        return g;
      };
      const auto oos = prot_lower(r.oos_trip.value_or("none"));
      PowerSwingDae::Oos mode = PowerSwingDae::Oos::none;
      if (oos == "way_in") {
        mode = PowerSwingDae::Oos::way_in;
      } else if (oos == "way_out") {
        mode = PowerSwingDae::Oos::way_out;
      } else if (oos != "none") {
        return std::unexpected(std::format(
            "{}: oos_trip '{}' is not none | way_in | way_out", what, oos));
      }
      auto acts =
          open_lines(what, r.open_line, e->branch, r.monitor.value_or(false));
      if (!acts) {
        return std::unexpected(acts.error());
      }
      PowerSwingDae::Data d {
          .name = r.name,
          .zapp = e->zapp,
          .outer =
              region(r.r_outer, r.x_outer, r.x_outer_bottom, r.offset_outer),
          .inner =
              region(r.r_inner, r.x_inner, r.x_inner_bottom, r.offset_inner),
          .t_psb = r.t_psb.value_or(0.03),
          .t_unblock = r.t_unblock.value_or(0.0),
          .block = r.block.value_or(true),
          .oos = mode,
          .delay = r.delay.value_or(0.0),
          .breaker_time = r.breaker_time.value_or(0.0),
          .actions = std::move(*acts),
      };
      auto dev = std::make_unique<PowerSwingDae>(std::move(d), *pb.topology);
      swing_of.emplace(r.uid, dev.get());
      pb.problem->add_device(std::move(dev));
      pb.topology->add_bus_device(last_device(), e->bus);
    }
    return {};
  }

  [[nodiscard]] std::expected<void, std::string> distance_relays()
  {
    for (const auto& r : dyn.distance_relay_array) {
      const auto what = std::format("distance relay '{}'", r.name);
      auto e = impedance_end(what, r.line, r.bus, r.unit);
      if (!e) {
        return std::unexpected(e.error());
      }
      const double u = e->to_pu;
      ImpedanceRegion reg {
          .angle = angle_of(r.angle_deg, e->line_angle),
          .reverse = prot_lower(r.direction.value_or("forward")) == "reverse",
      };
      const auto shape = prot_lower(r.shape.value_or("mho"));
      if (shape == "mho") {
        const double reach = r.reach.value_or(0.0);
        if (reach <= 0.0) {
          return std::unexpected(std::format("{}: mho needs reach > 0", what));
        }
        reg.shape = ImpedanceRegion::Shape::mho;
        reg.reach = reach * u;
        reg.offset = r.offset.value_or(0.0) * u;
      } else if (shape == "quadrilateral") {
        const double xr = r.x_reach.value_or(0.0);
        const double rr = r.r_reach.value_or(0.0);
        if (xr <= 0.0 || rr <= 0.0) {
          return std::unexpected(std::format(
              "{}: quadrilateral needs x_reach > 0 and r_reach > 0", what));
        }
        reg.shape = ImpedanceRegion::Shape::quadrilateral;
        reg.x_reach = xr * u;
        reg.r_right = rr * u;
        reg.r_left = r.r_reach_left.value_or(rr) * u;
        reg.dir = angle_of(r.dir_deg, reg.dir);
      } else {
        return std::unexpected(std::format(
            "{}: shape '{}' is not mho | quadrilateral", what, shape));
      }
      RelayStage s {
          .number = r.zone.value_or(1),
          .delay = r.delay.value_or(0.0),
          .breaker_time = r.breaker_time.value_or(0.0),
      };
      s.conditions.push_back(Condition {
          .measure =
              Measure {
                  .kind = Measure::Kind::impedance,
                  .zapp = e->zapp,
                  .region = reg,
                  .label = std::format(
                      "Z({}) in zone {}", e->zapp.label, r.zone.value_or(1)),
              },
          .threshold = 0.0,
          .below = true,
      });
      if (r.power_swing) {
        const auto it = swing_of.find(*r.power_swing);
        if (it == swing_of.end()) {
          return std::unexpected(
              std::format("{}: unknown power_swing {}", what, *r.power_swing));
        }
        s.conditions.push_back(Condition {
            .measure =
                Measure {
                    .kind = Measure::Kind::flag,
                    .flag = it->second->blocking_flag(),
                    .label = std::format("psb({})", it->second->name()),
                },
            .threshold = 0.5,
            .below = true,
        });
      }
      auto acts =
          open_lines(what, r.open_line, e->branch, r.monitor.value_or(false));
      if (!acts) {
        return std::unexpected(acts.error());
      }
      s.actions = std::move(*acts);
      std::vector<RelayStage> st;
      st.push_back(std::move(s));
      add_relay("distance_relay", r.name, std::move(st), e->bus);
      zone_of.emplace(
          r.uid,
          dynamic_cast<const RelayDae*>(pb.problem->devices().back().get()));
    }
    return {};
  }

  [[nodiscard]] std::expected<void, std::string> teleprotections()
  {
    for (const auto& r : dyn.teleprotection_array) {
      const auto what = std::format("teleprotection '{}'", r.name);
      const auto loc = zone_of.find(r.local_zone);
      const auto rem = zone_of.find(r.remote_zone);
      if (loc == zone_of.end() || rem == zone_of.end()) {
        return std::unexpected(
            std::format("{}: unknown distance zone {}",
                        what,
                        loc == zone_of.end() ? r.local_zone : r.remote_zone));
      }
      const auto& lm = loc->second->stages().front().conditions.front().measure;
      const auto& rm = rem->second->stages().front().conditions.front().measure;
      // a circuit of series segments has its ends on different lines
      if (lm.zapp.branch == rm.zapp.branch && lm.zapp.from == rm.zapp.from) {
        return std::unexpected(std::format(
            "{}: local_zone and remote_zone are at the same line end", what));
      }
      const auto scheme = prot_lower(r.scheme);
      TeleprotectionDae::Scheme sc = TeleprotectionDae::Scheme::pott;
      if (scheme == "acceleration") {
        sc = TeleprotectionDae::Scheme::acceleration;
      } else if (scheme != "pott") {
        return std::unexpected(std::format(
            "{}: scheme '{}' is not pott | acceleration", what, r.scheme));
      }
      auto acts = open_lines(
          what, r.open_line, lm.zapp.branch, r.monitor.value_or(false));
      if (!acts) {
        return std::unexpected(acts.error());
      }
      TeleprotectionDae::Data d {
          .name = r.name,
          .scheme = sc,
          .local = loc->second,
          .remote = rem->second,
          .channel_time = r.channel_time.value_or(0.02),
          .delay = r.delay.value_or(0.0),
          .breaker_time = r.breaker_time.value_or(0.0),
          .stage = loc->second->stages().front().number,
          .actions = std::move(*acts),
      };
      const auto& br = pb.network->branch(lm.zapp.branch);
      const int b = lm.zapp.from ? br.from : br.to;
      pb.problem->add_device(
          std::make_unique<TeleprotectionDae>(std::move(d), *pb.topology));
      pb.topology->add_bus_device(last_device(), b);
    }
    return {};
  }
};

}  // namespace

std::expected<void, std::string> build_protections(const DynamicSystem& dyn,
                                                   ProtectionBuild& pb)
{
  ProtBuilder b {.dyn = dyn, .pb = pb};
  try {
    // explicit meters first (a meter without a relay still measures)
    for (const auto& m : dyn.frequency_meter_array) {
      auto bi = b.bus(std::format("frequency meter '{}'", m.name), m.bus);
      if (!bi) {
        return std::unexpected(bi.error());
      }
      (void)b.meter(*bi);
    }
    for (const auto step : {&ProtBuilder::frequency_relays,
                            &ProtBuilder::voltage_relays,
                            &ProtBuilder::generator_protections,
                            &ProtBuilder::ibr_protections,
                            &ProtBuilder::edac,
                            &ProtBuilder::edag,
                            &ProtBuilder::special_protections,
                            &ProtBuilder::power_swings,
                            &ProtBuilder::distance_relays,
                            &ProtBuilder::teleprotections})
    {
      if (auto r = (b.*step)(); !r) {
        return std::unexpected(r.error());
      }
    }
  } catch (const std::invalid_argument& e) {
    // a meter without its shared measurement / with a bad tf
    return std::unexpected(std::string {e.what()});
  }
  return {};
}

}  // namespace gtopt::stab
