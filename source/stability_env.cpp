// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      stability_env.cpp
 * @brief     StabilityEnv: operating point, initialisation, oracle runs
 * @date      2026-12-07
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 */

#include <algorithm>
#include <cmath>
#include <complex>
#include <deque>
#include <flat_map>
#include <format>
#include <limits>
#include <numbers>
#include <ranges>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <gtopt_stability/models/machine_dae.hpp>
#include <gtopt_stability/stability_env.hpp>

namespace gtopt::stab
{

std::string_view env_status_name(EnvStatus s) noexcept
{
  switch (s) {
    case EnvStatus::ok:
      return "ok";
    case EnvStatus::abi:
      return "abi";
    case EnvStatus::input:
      return "input";
    case EnvStatus::lookup:
      return "lookup";
    case EnvStatus::index:
      return "index";
    case EnvStatus::load_flow:
      return "load_flow";
    case EnvStatus::init:
      return "init";
    case EnvStatus::solve:
      return "solve";
    case EnvStatus::state:
      return "state";
    case EnvStatus::memory:
      return "memory";
    case EnvStatus::internal:
      return "internal";
  }
  return "internal";
}

namespace
{

[[nodiscard]] EnvError env_error(EnvStatus code, std::string message)
{
  return EnvError {.code = code, .message = std::move(message)};
}

/// Simulation::build's message -> the code of the stage that failed.
[[nodiscard]] EnvError build_error(const std::string& message)
{
  if (message.contains("load flow")) {
    return env_error(EnvStatus::load_flow, message);
  }
  if (message.contains("initiali")) {
    return env_error(EnvStatus::init, message);
  }
  return env_error(EnvStatus::input, message);
}

template<class Array>
[[nodiscard]] std::optional<int> env_find_uid(const Array& a, Uid uid)
{
  const auto it =
      std::ranges::find(a, uid, [](const auto& e) { return e.uid; });
  if (it == a.end()) {
    return std::nullopt;
  }
  return static_cast<int>(it - a.begin());
}

/// One island's COI samples (keyed by its machine of lowest index).
struct IslandSample
{
  double t {0.0};
  double f {0.0};  ///< COI frequency [Hz]
  double spread {0.0};  ///< max δ − min δ [rad]
};

/// The margins of one run, accumulated at every accepted step.
class MarginTracker
{
public:
  MarginTracker(const Simulation& sim,
                const NetworkCase& nc,
                const OracleOptions& opts,
                double t_last_event)
      : m_sim_(&sim)
      , m_nc_(&nc)
      , m_opts_(&opts)
      , m_f_base_(nc.options.fbase())
      , m_nadir_thr_(opts.criteria.nadir_hz.value_or(nc.options.fbase() - 1.2))
      , m_t_voltage_(t_last_event + opts.criteria.voltage_recovery_s)
      , m_min_time_(t_last_event
                    + std::max(opts.stop.damping_window_s,
                               opts.criteria.voltage_recovery_s))
  {
  }

  /// Updates the margins at (t, z); true when the run may stop.
  bool sample(double t, std::span<const double> z)
  {
    const auto& topo = m_sim_->topology();
    const auto island = topo.bus_island();
    struct Acc
    {
      double h {0.0};
      double hw {0.0};
      double dmax {-std::numeric_limits<double>::infinity()};
      double dmin {std::numeric_limits<double>::infinity()};
      int gmax {-1};
      int gmin {-1};
      int rep {-1};
    };
    std::flat_map<int, Acc> acc;
    for (int g = 0; g < topo.num_generators(); ++g) {
      const auto* m = topo.generator_machine(g);
      const int b = topo.generator_bus(g);
      if (m == nullptr || !topo.generator_connected(g) || m->h() <= 0.0
          || !topo.bus_energised(b))
      {
        continue;
      }
      auto& a = acc[island[static_cast<std::size_t>(b)]];
      const double w = m->h() * m->mbase();
      const double delta = at(z, m->var_delta());
      a.h += w;
      a.hw += w * at(z, m->var_dw());
      if (delta > a.dmax) {
        a.dmax = delta;
        a.gmax = g;
      }
      if (delta < a.dmin) {
        a.dmin = delta;
        a.gmin = g;
      }
      if (a.rep < 0) {
        a.rep = g;
      }
    }
    double spread_now = 0.0;
    for (const auto& [id, a] : acc) {
      if (a.h <= 0.0) {
        continue;
      }
      const double f = m_f_base_ * (1.0 + (a.hw / a.h));
      const double spread = a.dmax - a.dmin;
      spread_now = std::max(spread_now, spread);
      lower(m_angle_,
            m_opts_->criteria.angle_spread_rad - spread,
            t,
            gen_uid(a.gmax),
            gen_uid(a.gmin));
      lower(m_nadir_, f - m_nadir_thr_, t, gen_uid(a.rep), unknown_uid);
      auto& hist = m_hist_[a.rep];
      hist.push_back({.t = t, .f = f, .spread = spread});
      const double w = m_opts_->criteria.rocof_window_s;
      if (const auto f0 = value_at(hist, t - w); f0) {
        lower(m_rocof_,
              m_opts_->criteria.rocof_hz_s - (std::abs(f - *f0) / w),
              t,
              gen_uid(a.rep),
              unknown_uid);
      }
      const double keep = std::max(w, m_opts_->stop.damping_window_s) + 1e-9;
      while (hist.size() > 2 && hist[1].t <= t - keep) {
        hist.pop_front();
      }
    }
    if (t >= m_t_voltage_) {
      for (int b = 0; std::cmp_less(b, m_nc_->bus_array.size()); ++b) {
        if (!topo.bus_energised(b)) {
          continue;
        }
        const auto [vr, vi] = m_sim_->bus_vars(b);
        const double v = std::hypot(at(z, vr), at(z, vi));
        lower(m_voltage_,
              v - m_opts_->criteria.voltage_pu,
              t,
              m_nc_->bus_array[static_cast<std::size_t>(b)].uid,
              unknown_uid);
      }
    }
    return may_stop(t, spread_now, acc);
  }

  [[nodiscard]] const Margin& angle() const noexcept { return m_angle_; }
  [[nodiscard]] const Margin& nadir() const noexcept { return m_nadir_; }
  [[nodiscard]] const Margin& rocof() const noexcept { return m_rocof_; }
  [[nodiscard]] const Margin& voltage() const noexcept { return m_voltage_; }

private:
  static void lower(Margin& m, double v, double t, Uid a, Uid b)
  {
    if (v < m.value) {
      m.value = v;
      m.t = t;
      m.where = {a, b};
    }
  }

  [[nodiscard]] Uid gen_uid(int g) const
  {
    return g >= 0 && std::cmp_less(g, m_nc_->generator_array.size())
        ? m_nc_->generator_array[static_cast<std::size_t>(g)].uid
        : unknown_uid;
  }

  /// f at time tq by linear interpolation (nullopt: before the history).
  [[nodiscard]] static std::optional<double> value_at(
      const std::deque<IslandSample>& h, double tq)
  {
    if (h.empty() || h.front().t > tq) {
      return std::nullopt;
    }
    for (std::size_t i = h.size() - 1; i > 0; --i) {
      const auto& a = h[i - 1];
      const auto& b = h[i];
      if (a.t <= tq && tq <= b.t) {
        const double s = b.t > a.t ? (tq - a.t) / (b.t - a.t) : 1.0;
        return a.f + (s * (b.f - a.f));
      }
    }
    return h.front().f;
  }

  template<class Acc>
  [[nodiscard]] bool may_stop(double t,
                              double spread_now,
                              const std::flat_map<int, Acc>& acc) const
  {
    const auto& st = m_opts_->stop;
    if (!st.on) {
      return false;
    }
    if (spread_now > st.angle_spread_rad) {
      return true;  // loss of synchronism
    }
    if (t < m_min_time_ || !m_sim_->problem().settled()
        || m_sim_->topology().has_pending())
    {
      return false;
    }
    const double w = st.damping_window_s;
    for (const auto& [id, a] : acc) {
      if (a.h <= 0.0) {
        continue;
      }
      const auto it = m_hist_.find(a.rep);
      if (it == m_hist_.end() || it->second.front().t > t - w) {
        return false;  // window not covered yet
      }
      double fmin = std::numeric_limits<double>::infinity();
      double fmax = -fmin;
      double s_old = 0.0;
      double s_new = 0.0;
      for (const auto& s : it->second) {
        if (s.t < t - w) {
          continue;
        }
        fmin = std::min(fmin, s.f);
        fmax = std::max(fmax, s.f);
        (s.t < t - (0.5 * w) ? s_old : s_new) =
            std::max(s.t < t - (0.5 * w) ? s_old : s_new, s.spread);
      }
      if (fmax - fmin > st.frequency_band_hz || s_new > s_old) {
        return false;
      }
    }
    return true;
  }

  const Simulation* m_sim_;
  const NetworkCase* m_nc_;
  const OracleOptions* m_opts_;
  double m_f_base_;
  double m_nadir_thr_;
  double m_t_voltage_;
  double m_min_time_;
  Margin m_angle_ {.unit = "rad"};
  Margin m_nadir_ {.unit = "Hz"};
  Margin m_rocof_ {.unit = "Hz/s"};
  Margin m_voltage_ {.unit = "p.u."};
  std::flat_map<int, std::deque<IslandSample>> m_hist_ {};
};

/// The smaller of two margins (the contingency that sets it).
void env_take_min(Margin& into, const Margin& m, int contingency)
{
  if (m.value < into.value) {
    into = m;
    into.contingency = contingency;
  }
}

}  // namespace

StabilityEnv::~StabilityEnv() = default;

std::expected<std::unique_ptr<StabilityEnv>, EnvError> StabilityEnv::build(
    const NetworkCase& nc, const DynamicSystem& dyn, const EnvOptions& opts)
{
  std::unique_ptr<StabilityEnv> env {new StabilityEnv()};
  env->m_dyn_ = dyn;
  env->m_opts_ = opts;
  env->m_point_.net = nc;
  env->m_point_.gen_out.assign(nc.generator_array.size(), 0);
  env->m_point_.demand_out.assign(nc.demand_array.size(), 0);
  env->m_point_.version = 0;
  if (opts.load_flow_start == LoadFlowStart::reference) {
    const auto& ref = opts.load_flow_reference;
    if (!ref.v.empty() && ref.v.size() != nc.bus_array.size()) {
      return std::unexpected(
          env_error(EnvStatus::input,
                    std::format("load_flow_reference: {} voltages for {} buses",
                                ref.v.size(),
                                nc.bus_array.size())));
    }
    env->m_reference_ = ref;
  }
  if (auto r = env->initialize(); !r) {
    return std::unexpected(r.error());
  }
  if (opts.load_flow_start == LoadFlowStart::reference
      && env->m_reference_.v.empty())
  {
    // the first point's converged voltages and the tolerance it met,
    // once: every later point starts there, whatever the env saw before
    const auto& lf = env->m_sim_->load_flow();
    env->m_reference_.v.assign(lf.v.begin(), lf.v.end());
    env->m_reference_.tolerance = lf.tolerance;
    // the first point too from the reference (as when the env comes
    // back to it: a restore, a pool lease)
    env->m_built_version_ = -1;
    if (auto r = env->initialize(); !r) {
      return std::unexpected(r.error());
    }
  }
  return env;
}

std::optional<int> StabilityEnv::lookup_bus(Uid uid) const
{
  return env_find_uid(m_point_.net.bus_array, uid);
}

std::optional<int> StabilityEnv::lookup_generator(Uid uid) const
{
  return env_find_uid(m_point_.net.generator_array, uid);
}

std::optional<int> StabilityEnv::lookup_demand(Uid uid) const
{
  return env_find_uid(m_point_.net.demand_array, uid);
}

std::optional<int> StabilityEnv::lookup_branch(Uid uid) const
{
  return env_find_uid(m_point_.net.line_array, uid);
}

std::expected<void, EnvError> StabilityEnv::check(std::span<const int> idx,
                                                  std::size_t n,
                                                  std::size_t size)
{
  if (n != idx.size()) {
    return std::unexpected(
        env_error(EnvStatus::input,
                  std::format("{} values for {} indices", n, idx.size())));
  }
  for (const int i : idx) {
    if (i < 0 || std::cmp_greater_equal(i, size)) {
      return std::unexpected(
          env_error(EnvStatus::index,
                    std::format("index {} out of range [0, {})", i, size)));
    }
  }
  return {};
}

std::expected<void, EnvError> StabilityEnv::set_generators(
    std::span<const int> idx,
    std::span<const double> p,
    std::span<const double> q,
    std::span<const std::uint8_t> in_service)
{
  auto& gens = m_point_.net.generator_array;
  for (const std::size_t n : {p.size(), q.size()}) {
    if (auto r = check(idx, n, gens.size()); !r) {
      return r;
    }
  }
  if (!in_service.empty()) {
    if (auto r = check(idx, in_service.size(), gens.size()); !r) {
      return r;
    }
  }
  const double sb = m_point_.net.options.sbase();
  for (std::size_t k = 0; k < idx.size(); ++k) {
    const auto i = static_cast<std::size_t>(idx[k]);
    gens[i].pgen = p[k] * sb;
    gens[i].qgen = q[k] * sb;
    if (!in_service.empty()) {
      m_point_.gen_out[i] = in_service[k] == 0 ? 1 : 0;
    }
  }
  m_point_.version = m_next_version_++;
  m_initialized_ = false;
  return {};
}

std::expected<void, EnvError> StabilityEnv::set_demands(
    std::span<const int> idx,
    std::span<const double> p,
    std::span<const double> q,
    std::span<const std::uint8_t> in_service)
{
  auto& dems = m_point_.net.demand_array;
  for (const std::size_t n : {p.size(), q.size()}) {
    if (auto r = check(idx, n, dems.size()); !r) {
      return r;
    }
  }
  if (!in_service.empty()) {
    if (auto r = check(idx, in_service.size(), dems.size()); !r) {
      return r;
    }
  }
  const double sb = m_point_.net.options.sbase();
  for (std::size_t k = 0; k < idx.size(); ++k) {
    const auto i = static_cast<std::size_t>(idx[k]);
    dems[i].p = p[k] * sb;
    dems[i].q = q[k] * sb;
    if (!in_service.empty()) {
      m_point_.demand_out[i] = in_service[k] == 0 ? 1 : 0;
    }
  }
  m_point_.version = m_next_version_++;
  m_initialized_ = false;
  return {};
}

std::expected<void, EnvError> StabilityEnv::set_bus_voltages(
    std::span<const int> idx, std::span<const std::complex<double>> v)
{
  auto& buses = m_point_.net.bus_array;
  if (auto r = check(idx, v.size(), buses.size()); !r) {
    return r;
  }
  for (std::size_t k = 0; k < idx.size(); ++k) {
    auto& b = buses[static_cast<std::size_t>(idx[k])];
    b.vm = std::abs(v[k]);
    b.va_deg = std::arg(v[k]) * 180.0 / std::numbers::pi;
  }
  m_point_.version = m_next_version_++;
  m_initialized_ = false;
  return {};
}

std::expected<void, EnvError> StabilityEnv::set_branch_status(
    std::span<const int> idx, std::span<const std::uint8_t> in_service)
{
  auto& lines = m_point_.net.line_array;
  if (auto r = check(idx, in_service.size(), lines.size()); !r) {
    return r;
  }
  for (std::size_t k = 0; k < idx.size(); ++k) {
    lines[static_cast<std::size_t>(idx[k])].active = in_service[k] != 0;
  }
  m_point_.version = m_next_version_++;
  m_initialized_ = false;
  return {};
}

void StabilityEnv::point_case(NetworkCase& nc) const
{
  nc = m_point_.net;
  // out-of-service units: in the load flow at 0 (tripped at t = 0 in
  // every run), so their buses lose the voltage they held
  for (std::size_t g = 0; g < nc.generator_array.size(); ++g) {
    if (m_point_.gen_out[g] != 0) {
      auto& gen = nc.generator_array[g];
      gen.pgen = 0.0;
      gen.qgen = 0.0;
      gen.v_set.reset();
    }
  }
  for (auto& b : nc.bus_array) {
    const bool held = std::ranges::any_of(
        nc.generator_array,
        [&](const StabGenerator& g) { return g.bus == b.uid && g.v_set; });
    const std::string_view type =
        b.type ? std::string_view {*b.type} : std::string_view {};
    if ((type == "pv" || type == "slack") && !held) {
      b.type = "pq";  // a slack moves to the island's largest unit
    }
  }
  for (std::size_t d = 0; d < nc.demand_array.size(); ++d) {
    if (m_point_.demand_out[d] != 0) {
      nc.demand_array[d].p = 0.0;
      nc.demand_array[d].q = 0.0;
    }
  }
}

std::expected<InitReport, EnvError> StabilityEnv::initialize()
{
  InitReport rep;
  // the point's load-flow options (EnvOptions::load_flow_start), the
  // same for a rebind and a rebuild
  auto& lf_opts = m_start_build_.load_flow;
  lf_opts = m_opts_.build.load_flow;
  switch (m_opts_.load_flow_start) {
    case LoadFlowStart::reference:
      lf_opts.v_start.assign(m_reference_.v.begin(), m_reference_.v.end());
      if (!m_reference_.v.empty()) {
        // a target the reference itself missed (the CEN SEN: 1e-12 out
        // of reach, 1e-10 met) is not tried again at every point
        lf_opts.tolerance = std::max(lf_opts.tolerance, m_reference_.tolerance);
      }
      break;
    case LoadFlowStart::previous:
      if (m_sim_) {
        const auto& v = m_sim_->load_flow().v;
        lf_opts.v_start.assign(v.begin(), v.end());
      }
      break;
    case LoadFlowStart::cold:
      break;
  }
  if (m_sim_ && m_built_version_ == m_point_.version) {
    if (auto r = (*m_sim_).reset(); !r) {
      return std::unexpected(env_error(EnvStatus::init, r.error()));
    }
  } else {
    m_initialized_ = false;
    if (m_sim_ && m_opts_.rebind) {
      point_case(m_point_case_);
      auto rb = m_sim_->rebind(m_point_case_, lf_opts);
      if (!rb) {
        // the build reports it with its own status (load flow, init)
        rep.rebind_refusal = rb.error();
        m_sim_ = nullptr;
      } else if (*rb) {
        m_built_version_ = m_point_.version;
        rep.rebound = true;
      } else {
        rep.rebind_refusal = m_sim_->rebind_refusal();
      }
    }
  }
  if (!rep.rebound && (!m_sim_ || m_built_version_ != m_point_.version)) {
    m_sim_ = nullptr;
    auto load_flow = std::move(m_start_build_.load_flow);
    m_start_build_ = m_opts_.build;
    m_start_build_.load_flow = std::move(load_flow);
    point_case(m_point_case_);
    auto sim = Simulation::build(m_point_case_, m_dyn_, m_start_build_);
    if (!sim) {
      return std::unexpected(build_error(sim.error()));
    }
    m_sim_ = std::move(*sim);
    m_built_version_ = m_point_.version;
    rep.rebuilt = true;
  }
  const auto& lf = m_sim_->load_flow();
  rep.load_flow_iterations = lf.iterations;
  rep.load_flow_mismatch = lf.mismatch;
  rep.dv_operating_point = lf.dv_operating_point;
  rep.init_residual = m_sim_->init_residual();
  m_initialized_ = true;
  return rep;
}

SnapshotHandle StabilityEnv::snapshot()
{
  for (std::size_t k = 0; k < m_snapshots_.size(); ++k) {
    if (!m_snapshots_[k]) {
      m_snapshots_[k] = m_point_;
      return {.slot = static_cast<int>(k)};
    }
  }
  m_snapshots_.emplace_back(m_point_);
  return {.slot = static_cast<int>(m_snapshots_.size()) - 1};
}

std::expected<void, EnvError> StabilityEnv::restore(SnapshotHandle h)
{
  const auto* snap =
      h.slot < 0 || std::cmp_greater_equal(h.slot, m_snapshots_.size())
      ? nullptr
      : &m_snapshots_[static_cast<std::size_t>(h.slot)];
  if (snap == nullptr || !snap->has_value()) {
    return std::unexpected(env_error(
        EnvStatus::index, std::format("no snapshot in slot {}", h.slot)));
  }
  m_point_ = snap->value();
  if (auto r = initialize(); !r) {
    return std::unexpected(r.error());
  }
  return {};
}

void StabilityEnv::release(SnapshotHandle h)
{
  if (h.slot >= 0 && std::cmp_less(h.slot, m_snapshots_.size())) {
    m_snapshots_[static_cast<std::size_t>(h.slot)].reset();
  }
}

std::expected<OracleResult, EnvError> StabilityEnv::run_one(
    int index, const Contingency& c, const OracleOptions& opts)
{
  if (auto r = (*m_sim_).reset(); !r) {
    return std::unexpected(env_error(EnvStatus::init, r.error()));
  }
  Contingency events;
  for (std::size_t g = 0; g < m_point_.gen_out.size(); ++g) {
    if (m_point_.gen_out[g] != 0) {
      const auto& gen = m_point_.net.generator_array[g];
      events.push_back({
          .uid = gen.uid,
          .name = std::format("out_of_service_{}", gen.name),
          .time = 0.0,
          .type = "generator_trip",
          .generator = static_cast<Int>(gen.uid),
      });
    }
  }
  events.insert(events.end(), c.begin(), c.end());
  double t_last = 0.0;
  for (const auto& e : m_dyn_.event_array) {
    t_last = std::max(t_last, e.time);
  }
  for (const auto& e : events) {
    t_last = std::max(t_last, e.time);
  }
  m_sim_->set_extra_events(std::move(events));

  MarginTracker tracker(*m_sim_, m_point_.net, opts, t_last);
  bool stop = false;
  double t_final = 0.0;
  SimulationOptions so;
  so.solver = opts.solver;
  so.dae = opts.dae;
  so.t_end = opts.t_end;
  so.record_trajectory = false;
  so.consistent_output = false;
  so.on_step = [&](double t, std::span<const double> z)
  {
    t_final = t;
    stop = tracker.sample(t, z) || stop;
  };
  so.stop = &stop;
  Trajectory none;
  auto rep = m_sim_->run(so, none);
  if (!rep) {
    return std::unexpected(env_error(EnvStatus::solve, rep.error()));
  }
  OracleResult out;
  env_take_min(out.angle, tracker.angle(), index);
  env_take_min(out.nadir, tracker.nadir(), index);
  env_take_min(out.rocof, tracker.rocof(), index);
  env_take_min(out.voltage, tracker.voltage(), index);
  const auto& topo = m_sim_->topology();
  out.shed_mw = topo.shed_mw();
  for (const auto& e : topo.events()) {
    if (e.action == "trip_generator") {
      out.tripped_mw += e.amount_mw;
    }
  }
  out.stats = {
      .steps = rep->stats.steps,
      .newton_iters = rep->stats.newton_iters,
      .factorizations = rep->stats.factorizations,
      .mode_events = rep->mode_events,
      .t_final = t_final,
      .stopped_early = rep->stopped_early ? 1 : 0,
  };
  return out;
}

std::expected<OracleResult, EnvError> StabilityEnv::solve(
    std::span<const Contingency> list, const OracleOptions& opts)
{
  if (!m_initialized_ || !m_sim_) {
    return std::unexpected(env_error(
        EnvStatus::state, "solve before initialize() of the current point"));
  }
  const Contingency none;
  const int n = list.empty() ? 1 : static_cast<int>(list.size());
  OracleResult total;
  for (int k = 0; k < n; ++k) {
    const auto& c = list.empty() ? none : list[static_cast<std::size_t>(k)];
    auto r = run_one(k, c, opts);
    if (!r) {
      return std::unexpected(r.error());
    }
    env_take_min(total.angle, r->angle, k);
    env_take_min(total.nadir, r->nadir, k);
    env_take_min(total.rocof, r->rocof, k);
    env_take_min(total.voltage, r->voltage, k);
    total.shed_mw = std::max(total.shed_mw, r->shed_mw);
    total.tripped_mw = std::max(total.tripped_mw, r->tripped_mw);
    total.stats.steps += r->stats.steps;
    total.stats.newton_iters += r->stats.newton_iters;
    total.stats.factorizations += r->stats.factorizations;
    total.stats.mode_events += r->stats.mode_events;
    total.stats.t_final = std::max(total.stats.t_final, r->stats.t_final);
    total.stats.stopped_early += r->stats.stopped_early;
  }
  total.stable = total.angle.value >= 0.0 && total.nadir.value >= 0.0
      && total.rocof.value >= 0.0 && total.voltage.value >= 0.0;
  // the env stays at the initial point of its operating point
  if (auto r = (*m_sim_).reset(); !r) {
    return std::unexpected(env_error(EnvStatus::init, r.error()));
  }
  return total;
}

StabilityEnvPool make_env_pool(NetworkCase nc,
                               DynamicSystem dyn,
                               EnvOptions opts,
                               gtopt::ResourcePoolOptions pool)
{
  auto factory = [nc = std::move(nc),
                  dyn = std::move(dyn),
                  opts = std::move(opts)] -> std::unique_ptr<StabilityEnv>
  {
    auto env = StabilityEnv::build(nc, dyn, opts);
    if (!env) {
      throw EnvBuildError(std::move(env.error()));
    }
    return std::move(*env);
  };
  return StabilityEnvPool {std::move(factory), std::move(pool)};
}

}  // namespace gtopt::stab
