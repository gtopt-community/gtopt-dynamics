// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      discrete_control_dae.cpp
 * @brief     On-load tap changers and switched shunts
 * @date      2026-12-09
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 */

#include <algorithm>
#include <cmath>
#include <format>
#include <limits>
#include <memory>
#include <unordered_map>
#include <utility>
#include <vector>

#include <gtopt_stability/indices.hpp>
#include <gtopt_stability/models/discrete_control_dae.hpp>
#include <gtopt_stability/models/network_dae.hpp>
#include <gtopt_stability/network_util.hpp>
#include <gtopt_stability/simulation.hpp>
#include <gtopt_stability/switching.hpp>

namespace gtopt::stab
{

std::optional<BandTimer> parse_band_timer(std::string_view name) noexcept
{
  if (name == "reset") {
    return BandTimer::reset;
  }
  if (name == "integrate") {
    return BandTimer::integrate;
  }
  return std::nullopt;
}

// ---- VoltageBand ---------------------------------------------------------

namespace
{

/// A tap / step position counts as within its limit up to this [p.u.].
constexpr double k_dc_limit_tol = 1e-9;

[[nodiscard]] int dc_band_side(double vm, double lo, double hi) noexcept
{
  if (vm > hi) {
    return 1;
  }
  return vm < lo ? -1 : 0;
}

}  // namespace

VoltageBand::VoltageBand(Params p) noexcept
    : m_p_(p)
    , m_delay_(p.delay_first)
{
}

double VoltageBand::deadline() const noexcept
{
  return m_counting_ ? m_t_start_ + m_delay_ - m_acc_
                     : std::numeric_limits<double>::infinity();
}

void VoltageBand::roots(double t, double vm, std::span<double> g) const noexcept
{
  g[0] = vm - m_p_.v_hi;
  g[1] = vm - m_p_.v_lo;
  g[2] = m_counting_ ? t - deadline() : -1.0;
  g[3] = m_p_.v_block > 0.0 ? vm - m_p_.v_block : 1.0;
}

void VoltageBand::start(double t, double vm, Movable mv)
{
  m_side_ = dc_band_side(vm, m_p_.v_lo, m_p_.v_hi);
  m_blocked_ = m_p_.v_block > 0.0 && vm < m_p_.v_block;
  m_counting_ = false;
  m_acc_ = 0.0;
  m_delay_ = m_p_.delay_first;
  m_t_start_ = t;
  refresh(t, vm, /*side_changed=*/false, mv);
}

void VoltageBand::on_edge(int k, double t, double vm, Movable mv)
{
  if (k == 3) {
    m_blocked_ = !m_blocked_;
    refresh(t, vm, /*side_changed=*/false, mv);
    return;
  }
  // the crossing toggles the side across that edge
  int side = m_side_;
  if (k == 0) {
    side = m_side_ > 0 ? 0 : 1;
  } else {
    side = m_side_ < 0 ? 0 : -1;
  }
  const bool changed = side != m_side_;
  m_side_ = side;
  refresh(t, vm, changed, mv);
}

void VoltageBand::update(double t, double vm, Movable mv, double band)
{
  // only a clear jump past an edge changes the side: the crossing just
  // handled (|V| on the edge) is kept
  const double eps = std::max(k_band_eps, band);
  int side = m_side_;
  if (vm > m_p_.v_hi + eps) {
    side = 1;
  } else if (vm < m_p_.v_lo - eps) {
    side = -1;
  } else if (vm > m_p_.v_lo + eps && vm < m_p_.v_hi - eps) {
    side = 0;
  }
  if (m_p_.v_block > 0.0) {
    if (m_blocked_ && vm > m_p_.v_block + eps) {
      m_blocked_ = false;
    } else if (!m_blocked_ && vm < m_p_.v_block - eps) {
      m_blocked_ = true;
    }
  }
  const bool changed = side != m_side_;
  m_side_ = side;
  refresh(t, vm, changed, mv);
}

int VoltageBand::hold_sign(int k) const noexcept
{
  switch (k) {
    case 0:  // |V| − v_hi: positive above the band
      return m_side_ > 0 ? 1 : -1;
    case 1:  // |V| − v_lo: negative below the band
      return m_side_ < 0 ? -1 : 1;
    case 3:  // |V| − v_block: negative while blocked
      return m_blocked_ ? -1 : 1;
    default:  // the timer
      return 0;
  }
}

RootPolicy VoltageBand::policy(int k) noexcept
{
  if (k == 2) {
    return RootPolicy::not_held("scheduled: the band timer (t - deadline)");
  }
  return RootPolicy::held(
      "band edge / v_block: |V| - level, one function on both sides; the "
      "side is kept within max(k_band_eps, mode_hold)");
}

void VoltageBand::stepped(double t, double vm, Movable mv)
{
  m_counting_ = false;
  m_acc_ = 0.0;
  m_delay_ = m_p_.delay_next;
  refresh(t, vm, /*side_changed=*/false, mv);
}

void VoltageBand::refresh(double t,
                          double /*vm*/,
                          bool side_changed,
                          Movable mv)
{
  const bool reset = m_p_.timer == BandTimer::reset;
  if (side_changed && reset) {
    // V6: re-entering or jumping across the band restarts the first
    // delay (OpenIPSL's integrating timer runs on across both sides)
    m_acc_ = 0.0;
    m_delay_ = m_p_.delay_first;
    m_t_start_ = t;
  }
  const bool want = m_side_ != 0 && !m_blocked_ && mv.at(m_side_);
  if (m_counting_ && !want) {
    if (reset) {
      m_acc_ = 0.0;
      m_delay_ = m_p_.delay_first;
    } else {
      m_acc_ += t - m_t_start_;
    }
    m_counting_ = false;
  } else if (!m_counting_ && want) {
    m_counting_ = true;
    m_t_start_ = t;
  }
}

// ---- LtcDae --------------------------------------------------------------

LtcDae::LtcDae(const DaeContext& ctx, Data d)
    : m_ctx_(ctx)
    , m_d_(std::move(d))
    , m_band_(m_d_.band)
    , m_v_set0_(m_d_.v_set)
{
}

void LtcDae::declare(DaeProblem& problem)
{
  m_var_ = problem.add_var(m_d_.name + ".tap", VarKind::algebraic, 0.0);
}

void LtcDae::residual(double /*t*/,
                      std::span<const double> z,
                      std::span<double> phi) const
{
  row(phi, eq_of(m_var_)) += at(z, m_var_) - m_tap_;
}

void LtcDae::jacobian(double /*t*/,
                      std::span<const double> /*z*/,
                      JacobianSink& jac) const
{
  jac.add_unsymmetric(eq_of(m_var_), m_var_, 1.0);
}

double LtcDae::vm(std::span<const double> z) const
{
  return std::abs(DaeContext::voltage(z, m_ctx_.bus_vars(m_d_.bus)));
}

std::optional<double> LtcDae::next_tap(int side) const
{
  if (side == 0) {
    return std::nullopt;
  }
  // below the band: raise |V|, i.e. move the tap by +direction
  const int dk = side < 0 ? m_d_.direction : -m_d_.direction;
  const double tap = m_tap0_ + (static_cast<double>(m_k_ + dk) * m_d_.tap_step);
  if (tap < m_d_.tap_min - k_dc_limit_tol
      || tap > m_d_.tap_max + k_dc_limit_tol)
  {
    return std::nullopt;
  }
  return tap;
}

VoltageBand::Movable LtcDae::movable() const
{
  return {
      .below = next_tap(-1).has_value(),
      .above = next_tap(1).has_value(),
  };
}

std::expected<void, std::string> LtcDae::initialize(std::span<double> z)
{
  if (m_d_.network == nullptr) {
    return std::unexpected(std::string {"no network"});
  }
  m_d_.v_set = m_v_set0_;
  m_band_.set_band(m_d_.v_set - m_d_.deadband, m_d_.v_set + m_d_.deadband);
  m_tap0_ = m_d_.network->branch_tap(m_d_.branch);
  if (m_tap0_ < m_d_.tap_min - k_dc_limit_tol
      || m_tap0_ > m_d_.tap_max + k_dc_limit_tol)
  {
    return std::unexpected(
        std::format("initial tap {} outside [tap_min, tap_max] = [{}, {}]",
                    m_tap0_,
                    m_d_.tap_min,
                    m_d_.tap_max));
  }
  m_tap_ = m_tap0_;
  m_k_ = 0;
  m_up_ = 0;
  m_down_ = 0;
  at(z, m_var_) = m_tap_;
  m_band_.start(0.0, vm(z), movable());
  return {};
}

void LtcDae::roots(double t,
                   std::span<const double> z,
                   std::span<double> g) const
{
  m_band_.roots(t, vm(z), g);
}

double LtcDae::root_scale(int k) const
{
  return k == 2 ? std::max(1.0, m_d_.band.delay_first) : 1.0;
}

bool LtcDae::on_root(int k, double t, std::span<double> z)
{
  const double v = vm(z);
  if (k != 2) {
    m_band_.on_edge(k, t, v, movable());
    return false;
  }
  const int side = m_band_.side();
  const auto tap = next_tap(side);
  if (!tap) {  // the limit was reached by another path: stop counting
    m_band_.update(t, v, movable());
    return false;
  }
  const bool up = *tap > m_tap_;
  const double old = m_tap_;
  m_k_ += side < 0 ? m_d_.direction : -m_d_.direction;
  m_tap_ = *tap;
  (void)m_d_.network->set_branch_tap(m_d_.branch, m_tap_);
  ++(up ? m_up_ : m_down_);
  if (m_d_.topology != nullptr) {
    m_d_.topology->log(SwitchingEvent {
        .t = t,
        .device = m_d_.name,
        .action = up ? "tap_up" : "tap_down",
        .target = m_d_.branch_name,
        .detail = std::format(
            "tap {:.4f} -> {:.4f}, |V| {:.4f} p.u. (band [{:.4f}, {:.4f}])",
            old,
            m_tap_,
            v,
            m_band_.params().v_lo,
            m_band_.params().v_hi),
    });
  }
  m_band_.stepped(t, v, movable());
  return true;
}

bool LtcDae::update_modes(double t, std::span<const double> z)
{
  m_band_.update(t, vm(z), movable(), mode_hold_tol());
  return false;
}

std::optional<double> LtcDae::reference(std::string_view ref) const
{
  if (ref == "vref") {
    return m_d_.v_set;
  }
  return std::nullopt;
}

std::expected<void, std::string> LtcDae::set_reference(std::string_view ref,
                                                       double value)
{
  if (ref != "vref") {
    return std::unexpected(
        std::format("ltc '{}' has no reference '{}'", m_d_.name, ref));
  }
  if (!std::isfinite(value) || !(value > 0.0)) {
    return std::unexpected(
        std::format("ltc '{}': vref = {} must be > 0", m_d_.name, value));
  }
  m_d_.v_set = value;
  m_band_.set_band(value - m_d_.deadband, value + m_d_.deadband);
  return {};
}

// ---- SwitchedShuntDae ----------------------------------------------------

SwitchedShuntDae::SwitchedShuntDae(const DaeContext& ctx, Data d)
    : m_ctx_(ctx)
    , m_d_(std::move(d))
    , m_band_(m_d_.band)
{
}

void SwitchedShuntDae::declare(DaeProblem& problem)
{
  m_var_ = problem.add_var(m_d_.name + ".steps", VarKind::algebraic, 0.0);
}

void SwitchedShuntDae::residual(double /*t*/,
                                std::span<const double> z,
                                std::span<double> phi) const
{
  row(phi, eq_of(m_var_)) += at(z, m_var_) - static_cast<double>(m_on_);
}

void SwitchedShuntDae::jacobian(double /*t*/,
                                std::span<const double> /*z*/,
                                JacobianSink& jac) const
{
  jac.add_unsymmetric(eq_of(m_var_), m_var_, 1.0);
}

double SwitchedShuntDae::vm(std::span<const double> z) const
{
  return std::abs(DaeContext::voltage(z, m_ctx_.bus_vars(m_d_.controlled_bus)));
}

std::optional<int> SwitchedShuntDae::next_on(int side) const
{
  if (side == 0) {
    return std::nullopt;
  }
  // below the band: more capacitive (a capacitor step in, a reactor
  // step out)
  const bool capacitor = m_d_.b_step > 0.0;
  const int dk = (side < 0) == capacitor ? 1 : -1;
  const int on = m_on_ + dk;
  if (on < 0 || on > m_d_.steps) {
    return std::nullopt;
  }
  return on;
}

VoltageBand::Movable SwitchedShuntDae::movable() const
{
  return {
      .below = next_on(-1).has_value(),
      .above = next_on(1).has_value(),
  };
}

std::expected<void, std::string> SwitchedShuntDae::initialize(
    std::span<double> z)
{
  if (m_d_.network == nullptr) {
    return std::unexpected(std::string {"no network"});
  }
  m_on_ = m_d_.steps_on;
  m_switchings_ = 0;
  at(z, m_var_) = static_cast<double>(m_on_);
  m_band_.start(0.0, vm(z), movable());
  return {};
}

void SwitchedShuntDae::roots(double t,
                             std::span<const double> z,
                             std::span<double> g) const
{
  m_band_.roots(t, vm(z), g);
}

double SwitchedShuntDae::root_scale(int k) const
{
  return k == 2 ? std::max(1.0, m_d_.band.delay_first) : 1.0;
}

bool SwitchedShuntDae::on_root(int k, double t, std::span<double> z)
{
  const double v = vm(z);
  if (k != 2) {
    m_band_.on_edge(k, t, v, movable());
    return false;
  }
  const auto on = next_on(m_band_.side());
  if (!on) {
    m_band_.update(t, v, movable());
    return false;
  }
  const int delta = *on - m_on_;
  m_on_ = *on;
  m_d_.network->add_switched_shunt(
      m_d_.bus, Complex {0.0, m_d_.b_step * static_cast<double>(delta)});
  ++m_switchings_;
  if (m_d_.topology != nullptr) {
    m_d_.topology->log(SwitchingEvent {
        .t = t,
        .device = m_d_.name,
        .action = delta > 0 ? "shunt_in" : "shunt_out",
        .target = m_d_.bus_name,
        .detail = std::format(
            "{} of {} steps of {:.2f} MVAr in service, |V| {:.4f} p.u. "
            "(band [{:.4f}, {:.4f}])",
            m_on_,
            m_d_.steps,
            m_d_.b_step * m_d_.s_base,
            v,
            m_band_.params().v_lo,
            m_band_.params().v_hi),
    });
  }
  m_band_.stepped(t, v, movable());
  return true;
}

bool SwitchedShuntDae::update_modes(double t, std::span<const double> z)
{
  m_band_.update(t, vm(z), movable(), mode_hold_tol());
  return false;
}

// ---- build ---------------------------------------------------------------

namespace
{

struct LtcSpec
{
  int line {-1};
  int bus {-1};
  int direction {-1};
};

/// Line, controlled bus and direction of an LTC record.
[[nodiscard]] std::expected<LtcSpec, std::string> ltc_spec(
    const NetworkCase& nc,
    const Ltc& l,
    const std::unordered_map<Uid, int>& bus_index,
    const std::unordered_map<Uid, int>& line_index)
{
  const auto li = line_index.find(l.line);
  if (li == line_index.end()) {
    return std::unexpected(
        std::format("ltc '{}': line uid {} does not exist", l.name, l.line));
  }
  const auto& line = nc.line_array[static_cast<std::size_t>(li->second)];
  const Uid bus = l.bus.value_or(line.bus_b);
  const auto bi = bus_index.find(bus);
  if (bi == bus_index.end()) {
    return std::unexpected(
        std::format("ltc '{}': bus uid {} does not exist", l.name, bus));
  }
  int direction = 0;
  if (l.direction) {
    direction = *l.direction;
  } else if (bus == line.bus_b) {
    direction = -1;  // V_b ~ V_a / tap
  } else if (bus == line.bus_a) {
    direction = 1;
  }
  if (direction != 1 && direction != -1) {
    return std::unexpected(
        std::format("ltc '{}': direction must be +1 or -1 (required when the "
                    "controlled bus is not an end of line '{}')",
                    l.name,
                    line.name));
  }
  return LtcSpec {
      .line = li->second,
      .bus = bi->second,
      .direction = direction,
  };
}

[[nodiscard]] std::expected<BandTimer, std::string> band_timer_of(
    const OptName& timer, std::string_view model, std::string_view name)
{
  const auto t = parse_band_timer(timer.value_or("reset"));
  if (!t) {
    return std::unexpected(
        std::format("{} '{}': timer '{}' is not reset | integrate",
                    model,
                    name,
                    timer.value_or("")));
  }
  return *t;
}

}  // namespace

std::expected<void, std::string> build_discrete_controls(
    const NetworkCase& nc,
    const DynamicSystem& dyn,
    const DiscreteControlBuild& b)
{
  if (dyn.ltc_array.empty() && dyn.switched_shunt_array.empty()) {
    return {};
  }
  const auto bus_index = uid_index(nc.bus_array);
  const auto line_index = uid_index(nc.line_array);
  auto& pb = *b.problem;
  const auto added = [&](int bus)
  {
    if (b.topology != nullptr) {
      // switched out with its bus (a dead island freezes the controller)
      b.topology->add_bus_device(narrow_idx<DeviceTag>(pb.devices().size() - 1),
                                 bus);
    }
  };
  for (const auto& l : dyn.ltc_array) {
    auto spec = ltc_spec(nc, l, bus_index, line_index);
    if (!spec) {
      return std::unexpected(spec.error());
    }
    if (!b.network->branch(spec->line).spec) {
      return std::unexpected(
          std::format("ltc '{}': its branch has no tap data", l.name));
    }
    auto timer = band_timer_of(l.timer, "ltc", l.name);
    if (!timer) {
      return std::unexpected(timer.error());
    }
    if (!(l.tap_step > 0.0) || !(l.deadband > 0.0) || !(l.tap_min > 0.0)
        || !(l.tap_max >= l.tap_min) || !(l.delay_first >= 0.0))
    {
      return std::unexpected(std::format(
          "ltc '{}': needs tap_step > 0, deadband > 0, 0 < tap_min <= "
          "tap_max and delay_first >= 0",
          l.name));
    }
    const double tau2 = l.delay_next.value_or(l.delay_first);
    auto dev = std::make_unique<LtcDae>(
        *b.ctx,
        LtcDae::Data {
            .name = l.name,
            .branch = spec->line,
            .bus = spec->bus,
            .v_set = l.v_set,
            .deadband = l.deadband,
            .tap_min = l.tap_min,
            .tap_max = l.tap_max,
            .tap_step = l.tap_step,
            .direction = spec->direction,
            .band =
                VoltageBand::Params {
                    .v_lo = l.v_set - l.deadband,
                    .v_hi = l.v_set + l.deadband,
                    .delay_first = l.delay_first,
                    .delay_next = tau2,
                    .timer = *timer,
                    .v_block = l.v_block.value_or(0.0),
                },
            .network = b.network,
            .topology = b.topology,
            .branch_name =
                nc.line_array[static_cast<std::size_t>(spec->line)].name,
        });
    pb.add_device(std::move(dev));
    added(spec->bus);
  }
  for (const auto& s : dyn.switched_shunt_array) {
    const auto bi = bus_index.find(s.bus);
    const auto ci = bus_index.find(s.controlled_bus.value_or(s.bus));
    if (bi == bus_index.end() || ci == bus_index.end()) {
      return std::unexpected(
          std::format("switched_shunt '{}': unknown bus", s.name));
    }
    auto timer = band_timer_of(s.timer, "switched_shunt", s.name);
    if (!timer) {
      return std::unexpected(timer.error());
    }
    const int on = s.steps_on.value_or(0);
    if (s.b_step == 0.0 || !std::isfinite(s.b_step) || s.steps < 1 || on < 0
        || on > s.steps || !(s.v_high > s.v_low) || !(s.delay_first >= 0.0))
    {
      return std::unexpected(std::format(
          "switched_shunt '{}': needs b_step != 0, steps >= 1, 0 <= "
          "steps_on <= steps, v_low < v_high and delay_first >= 0",
          s.name));
    }
    const double sb = nc.options.sbase();
    auto dev = std::make_unique<SwitchedShuntDae>(
        *b.ctx,
        SwitchedShuntDae::Data {
            .name = s.name,
            .bus = bi->second,
            .controlled_bus = ci->second,
            .b_step = s.b_step / sb,
            .steps = s.steps,
            .steps_on = on,
            .band =
                VoltageBand::Params {
                    .v_lo = s.v_low,
                    .v_hi = s.v_high,
                    .delay_first = s.delay_first,
                    .delay_next = s.delay_next.value_or(s.delay_first),
                    .timer = *timer,
                },
            .network = b.network,
            .topology = b.topology,
            .bus_name = nc.bus_array[static_cast<std::size_t>(bi->second)].name,
            .s_base = sb,
        });
    pb.add_device(std::move(dev));
    added(ci->second);
  }
  return {};
}

std::expected<NetworkCase, std::string> ltc_load_flow_case(
    const NetworkCase& nc,
    const DynamicSystem& dyn,
    const LoadFlowOptions& lf_opts,
    std::vector<std::string>& notes,
    int max_rounds)
{
  NetworkCase out = nc;
  if (dyn.ltc_array.empty()) {
    return out;
  }
  const auto bus_index = uid_index(nc.bus_array);
  const auto line_index = uid_index(nc.line_array);
  struct Item
  {
    const Ltc* ltc {nullptr};
    LtcSpec spec {};
    double tap0 {1.0};
    int k {0};
  };
  std::vector<Item> items;
  items.reserve(dyn.ltc_array.size());
  for (const auto& l : dyn.ltc_array) {
    auto spec = ltc_spec(nc, l, bus_index, line_index);
    if (!spec) {
      return std::unexpected(spec.error());
    }
    items.push_back(Item {
        .ltc = &l,
        .spec = *spec,
        .tap0 =
            nc.line_array[static_cast<std::size_t>(spec->line)].tap.value_or(
                1.0),
    });
  }
  LoadFlowOptions opts = lf_opts;
  for (int round = 0; round <= max_rounds; ++round) {
    auto lf = solve_load_flow(out, opts);
    if (!lf) {
      return std::unexpected(
          std::format("LTC load flow, round {}: {}", round, lf.error()));
    }
    bool moved = false;
    for (auto& it : items) {
      const auto& l = *it.ltc;
      const double v = std::abs(lf->v[static_cast<std::size_t>(it.spec.bus)]);
      const int side =
          dc_band_side(v, l.v_set - l.deadband, l.v_set + l.deadband);
      if (side == 0) {
        continue;
      }
      const int dk = side < 0 ? it.spec.direction : -it.spec.direction;
      const double tap =
          it.tap0 + (static_cast<double>(it.k + dk) * l.tap_step);
      if (tap < l.tap_min - k_dc_limit_tol || tap > l.tap_max + k_dc_limit_tol)
      {
        continue;  // at its limit: |V| stays out of the band
      }
      it.k += dk;
      out.line_array[static_cast<std::size_t>(it.spec.line)].tap = tap;
      moved = true;
    }
    if (!moved) {
      for (const auto& it : items) {
        const auto& l = *it.ltc;
        const double v = std::abs(lf->v[static_cast<std::size_t>(it.spec.bus)]);
        if (it.k != 0) {
          notes.push_back(std::format(
              "LTC load flow: '{}' tap {:.4f} -> {:.4f} ({:+d} steps), "
              "|V| {:.4f} p.u. ({} rounds)",
              l.name,
              it.tap0,
              it.tap0 + (static_cast<double>(it.k) * l.tap_step),
              it.k,
              v,
              round));
        }
        if (dc_band_side(v, l.v_set - l.deadband, l.v_set + l.deadband) != 0) {
          notes.push_back(std::format(
              "LTC load flow: '{}' at its tap limit, |V| {:.4f} p.u. "
              "outside [{:.4f}, {:.4f}]",
              l.name,
              v,
              l.v_set - l.deadband,
              l.v_set + l.deadband));
        }
      }
      return out;
    }
    opts.v_start = lf->v;  // warm start of the next round
  }
  return std::unexpected(std::format(
      "LTC load flow: the taps did not settle in {} rounds (interacting "
      "LTCs with too narrow bands?)",
      max_rounds));
}

}  // namespace gtopt::stab
