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

/// Default pickup/dropout differential of the frequency stages [Hz]
/// (`DynamicOptions::relay_f_dropout_hz`): 0, a stage resets at its
/// threshold (the behaviour before the option).  A case that models
/// real relays sets their dropout value.
constexpr double k_default_f_dropout_hz = 0.0;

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
  jac.add(eq_of(m_f_), m_f_, 1.0);
  for (std::size_t i = 0; i < m.n; ++i) {
    jac.add(eq_of(m_f_), m.col[i], -m.d[i]);
  }
  jac.add(eq_of(m_y_), m_y_, 1.0);
  jac.add(eq_of(m_y_), m_f_, -1.0);
  jac.add(eq_of(m_r_), m_r_, 1.0);
  jac.add(eq_of(m_r_), m_f_, -kr);
  jac.add(eq_of(m_r_), m_y_, kr);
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
      const Complex i = network->from_current(branch, z);
      const Complex v = DaeContext::voltage(z, bus);
      return std::abs((v * std::conj(i)).real()) * s_base;
    }
    case Kind::line_open:
      return network->branch(branch).active ? 0.0 : 1.0;
  }
  return 0.0;
}

// ---- relay ------------------------------------------------------------

RelayDae::RelayDae(std::string model,
                   std::string name,
                   std::vector<RelayStage> stages,
                   TopologyManager& topology)
    : m_model_(std::move(model))
    , m_name_(std::move(name))
    , m_stages_(std::move(stages))
    , m_topology_(&topology)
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
      jac.add(row_acc, m.bus.vr, dr);
      jac.add(row_acc, m.bus.vi, di);
    } else {
      const double dv = on ? rate(s, m.value(z)).second : 0.0;
      jac.add(row_acc, m.var, -dv * m.a);
    }
  }
}

std::expected<void, std::string> RelayDae::initialize(std::span<double> z)
{
  for (auto& s : m_stages_) {
    s.state = RelayStage::State::idle;
    std::ranges::fill(s.holds, std::uint8_t {0});
    if (s.acc.has_value()) {
      at(z, s.acc.value()) = 0.0;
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

bool RelayDae::trip(RelayStage& s, double t)
{
  log(s, t, "trip");
  const bool eq = s.inverse;  // the accumulator stops integrating
  if (s.breaker_time <= 0.0) {
    operate(s, t);
  } else {
    s.state = RelayStage::State::tripping;
    s.deadline = t + s.breaker_time;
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
      operate(s, t);
    }
    return false;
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
  /// else `options.relay_f_dropout_hz`, else the default.
  [[nodiscard]] double f_dropout(const OptReal& own) const
  {
    return own.value_or(
        dyn.options.relay_f_dropout_hz.value_or(k_default_f_dropout_hz));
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
                 int bus) const
  {
    const bool watch = dyn.options.relay_watch_operated.value_or(false);
    for (auto& s : stages) {
      s.watch_operated = watch;
    }
    pb.problem->add_device(std::make_unique<RelayDae>(
        std::move(model), std::move(name), std::move(stages), *pb.topology));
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
          .below = prot_lower(r.mode.value_or("under")) != "over",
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
      const auto add = [&](Measure meas, double th, bool below)
      {
        RelayStage s {
            .number = static_cast<int>(st.size()) + 1,
            .delay = r.delay.value_or(0.0),
            .breaker_time = r.breaker_time.value_or(0.0),
        };
        s.conditions.push_back(Condition {
            .measure = std::move(meas), .threshold = th, .below = below});
        s.actions.push_back(SwitchAction {
            .kind = SwitchAction::Kind::trip_generator,
            .target = g,
        });
        st.push_back(std::move(s));
      };
      if (r.over_speed_hz) {
        add(speed(mach), *r.over_speed_hz, false);
      }
      if (r.under_speed_hz) {
        add(speed(mach), *r.under_speed_hz, true);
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
            .measure = rocof_bus(mb), .threshold = *rr, .below = *rr < 0.0});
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

  [[nodiscard]] std::expected<void, std::string> edag()
  {
    for (const auto& r : dyn.edag_array) {
      const auto what = std::format("EDAG/ERAG '{}'", r.name);
      const auto mode = prot_lower(r.mode.value_or("trip"));
      if (mode != "trip" && mode != "reduce") {
        return std::unexpected(
            std::format("{}: mode '{}' is not trip | reduce", what, mode));
      }
      RelayStage s {
          .delay = r.delay.value_or(0.0),
          .breaker_time = r.breaker_time.value_or(0.0),
      };
      const auto trig = prot_lower(r.trigger);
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
          s.conditions.push_back(Condition {
              .measure = f_bus(*b),
              .threshold = *r.f_hz,
              .below = prot_lower(r.f_mode.value_or("over")) == "under",
              .dropout = f_dropout(r.f_dropout_hz),
          });
        }
        if (r.rocof_hz_s) {
          s.conditions.push_back(Condition {.measure = rocof_bus(*b),
                                            .threshold = *r.rocof_hz_s,
                                            .below = *r.rocof_hz_s < 0.0});
        }
      } else if (trig == "line_flow" || trig == "line_open") {
        if (!r.line) {
          return std::unexpected(
              std::format("{}: {} needs 'line'", what, trig));
        }
        const int k = index_of(pb.line_uids, *r.line);
        if (k < 0) {
          return std::unexpected(
              std::format("{}: unknown line {}", what, *r.line));
        }
        const auto& br = pb.network->branch(k);
        if (trig == "line_flow") {
          if (!r.p_mw) {
            return std::unexpected(
                std::format("{}: line_flow needs 'p_mw'", what));
          }
          s.conditions.push_back(Condition {
              .measure =
                  Measure {
                      .kind = Measure::Kind::line_p_mw,
                      .bus = pb.ctx->bus_vars(br.from),
                      .network = pb.network,
                      .branch = k,
                      .s_base = pb.ctx->s_base,
                      .label = std::format("|P|(line {}) [MW]", *r.line),
                  },
              .threshold = *r.p_mw,
              .below = false,
          });
        } else {
          s.conditions.push_back(Condition {
              .measure =
                  Measure {
                      .kind = Measure::Kind::line_open,
                      .network = pb.network,
                      .branch = k,
                      .label = std::format("open(line {})", *r.line),
                  },
              .threshold = 0.5,
              .below = false,
          });
        }
      } else {
        return std::unexpected(std::format(
            "{}: trigger '{}' is not frequency | line_flow | line_open",
            what,
            r.trigger));
      }
      if (s.conditions.empty()) {
        return std::unexpected(
            std::format("{}: needs 'f_hz' and/or 'rocof_hz_s'", what));
      }
      for (const auto u : r.generators) {
        auto g = gen(what, u);
        if (!g) {
          return std::unexpected(g.error());
        }
        s.actions.push_back(SwitchAction {
            .kind = mode == "trip" ? SwitchAction::Kind::trip_generator
                                   : SwitchAction::Kind::reduce_generation,
            .target = *g,
            .fraction = r.fraction.value_or(1.0),
        });
      }
      std::vector<RelayStage> st;
      st.push_back(std::move(s));
      add_relay(mode == "trip" ? "edag" : "erag", r.name, std::move(st), bound);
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
                            &ProtBuilder::edac,
                            &ProtBuilder::edag})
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
