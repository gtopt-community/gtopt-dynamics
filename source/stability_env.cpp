// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      stability_env.cpp
 * @brief     StabilityEnv: operating point, initialisation, oracle runs
 * @date      2026-12-07
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 */

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <deque>
#include <flat_map>
#include <format>
#include <limits>
#include <numbers>
#include <numeric>
#include <optional>
#include <ranges>
#include <string>
#include <string_view>
#include <tuple>
#include <utility>
#include <vector>

#include <daw/json/daw_json_link.h>
#include <gtopt_stability/case_files.hpp>
#include <gtopt_stability/event_horizon.hpp>
#include <gtopt_stability/json/json_oracle_detail.hpp>
#include <gtopt_stability/models/machine_dae.hpp>
#include <gtopt_stability/out_of_service.hpp>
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

/// The lowest bus voltage at a step.
struct VoltageSample
{
  double t {0.0};
  double v {0.0};  ///< [p.u.]
};

/// The range of a signal over the two halves of a window.
struct HalfRanges
{
  double old_lo {std::numeric_limits<double>::infinity()};
  double old_hi {-std::numeric_limits<double>::infinity()};
  double new_lo {std::numeric_limits<double>::infinity()};
  double new_hi {-std::numeric_limits<double>::infinity()};

  void add(double x, bool recent) noexcept
  {
    (recent ? new_lo : old_lo) = std::min(recent ? new_lo : old_lo, x);
    (recent ? new_hi : old_hi) = std::max(recent ? new_hi : old_hi, x);
  }
};

/// Largest ratio of the swings of two half windows that still counts as
/// decaying (the tail 1 / (1 − ratio) is then at most 10 swings).
constexpr double k_env_decay_max = 0.9;

/// Whether the signal, its violation upwards, cannot pass `limit` any
/// more when its swings keep the decay seen between the two halves of
/// the window: with the ranges A1 (old) and A2 (recent), ratio r = A2/A1
/// and the drift d of the centre towards the violation, everything still
/// to come adds at most (r·A2 + d) / (1 − r) to the recent maximum.
/// `noise`: a range below it is at rest (the integrator's tolerance).
/// An extrapolation, not a proof: a slower mode than the window shows a
/// drift, not its period.
[[nodiscard]] bool env_stays_within(const HalfRanges& h,
                                    double limit,
                                    double noise) noexcept
{
  if (!std::isfinite(h.old_hi) || !std::isfinite(h.new_hi)) {
    return false;  // a half without samples
  }
  const double a1 = h.old_hi - h.old_lo;
  const double a2 = h.new_hi - h.new_lo;
  const double drift =
      std::max(0.0, 0.5 * ((h.new_hi + h.new_lo) - (h.old_hi + h.old_lo)));
  if (a2 <= noise && drift <= noise) {
    return h.new_hi <= limit + noise;
  }
  if (a2 > k_env_decay_max * a1) {
    return false;
  }
  const double ratio = a2 / a1;
  return h.new_hi + (((ratio * a2) + drift) / (1.0 - ratio)) <= limit + noise;
}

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
      , m_t_voltage_(voltage_from(t_last_event, opts))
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
    // the lowest voltage: the margin from the recovery time on, and the
    // window of the settled stop at every step
    if (t < m_t_voltage_ && !m_opts_->stop.settled) {
      return may_stop(t, spread_now, acc);
    }
    double v_min = std::numeric_limits<double>::infinity();
    int b_min = -1;
    for (int b = 0; std::cmp_less(b, m_nc_->bus_array.size()); ++b) {
      if (!topo.bus_energised(b)) {
        continue;
      }
      const auto [vr, vi] = m_sim_->bus_vars(b);
      const double v = std::hypot(at(z, vr), at(z, vi));
      if (v < v_min) {
        v_min = v;
        b_min = b;
      }
    }
    if (b_min >= 0) {
      if (t >= m_t_voltage_) {
        lower(m_voltage_,
              v_min - m_opts_->criteria.voltage_pu,
              t,
              m_nc_->bus_array[static_cast<std::size_t>(b_min)].uid,
              unknown_uid);
      }
      m_v_hist_.push_back({.t = t, .v = v_min});
      while (m_v_hist_.size() > 2
             && m_v_hist_[1].t <= t - m_opts_->stop.damping_window_s)
      {
        m_v_hist_.pop_front();
      }
    }
    return may_stop(t, spread_now, acc);
  }

  [[nodiscard]] const Margin& angle() const noexcept { return m_angle_; }
  [[nodiscard]] const Margin& nadir() const noexcept { return m_nadir_; }
  [[nodiscard]] const Margin& rocof() const noexcept { return m_rocof_; }
  [[nodiscard]] const Margin& voltage() const noexcept { return m_voltage_; }
  /// The run was stopped as settled (an extrapolation), not by a loss of
  /// synchronism.
  [[nodiscard]] bool settled() const noexcept { return m_settled_; }
  /// Some criterion is already violated.
  [[nodiscard]] bool violated() const noexcept
  {
    return m_angle_.verdict == Verdict::fail
        || m_nadir_.verdict == Verdict::fail
        || m_rocof_.verdict == Verdict::fail
        || m_voltage_.verdict == Verdict::fail;
  }

private:
  static void lower(Margin& m, double v, double t, Uid a, Uid b)
  {
    if (v < m.value) {
      m.value = v;
      m.t = t;
      m.where = {a, b};
      m.verdict = margin_verdict(v);
    }
  }

  /// The voltage margin counts from the recovery time after the last
  /// event; one that falls on the end of the run is the run's last point.
  [[nodiscard]] static double voltage_from(double t_last_event,
                                           const OracleOptions& opts)
  {
    const double t = t_last_event + opts.criteria.voltage_recovery_s;
    return std::abs(t - opts.t_end) <= run_time_tolerance(opts.t_end)
        ? opts.t_end - run_time_tolerance(opts.t_end)
        : t;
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
                              const std::flat_map<int, Acc>& acc)
  {
    const auto& st = m_opts_->stop;
    if (!st.on) {
      return false;
    }
    if (spread_now > st.angle_spread_rad) {
      return true;  // loss of synchronism
    }
    if (!st.settled || t < m_min_time_ || !m_sim_->problem().settled()
        || m_sim_->topology().has_pending())
    {
      return false;
    }
    // every margin fixed: no signal passes its recorded extreme any more
    // (with `verdict_only`, its threshold), extrapolating its decay
    const double w = st.damping_window_s;
    const auto& crit = m_opts_->criteria;
    const double rtol = m_opts_->dae.rtol;
    const bool verdict_only = m_opts_->verdict_only;
    const auto limit = [&](const Margin& m, double threshold)
    { return verdict_only ? threshold : threshold - m.value; };
    if (!verdict_only && m_rocof_.t > t - (0.5 * w)
        && crit.rocof_hz_s - m_rocof_.value > rtol * crit.rocof_hz_s)
    {
      return false;  // the RoCoF is still setting its extreme
    }
    for (const auto& [id, a] : acc) {
      if (a.h <= 0.0) {
        continue;
      }
      const auto it = m_hist_.find(a.rep);
      if (it == m_hist_.end() || it->second.front().t > t - w) {
        return false;  // window not covered yet
      }
      HalfRanges spread;
      HalfRanges drop;  // the frequency's, downwards: f_base − f
      for (const auto& s : it->second) {
        if (s.t < t - w) {
          continue;
        }
        const bool recent = s.t >= t - (0.5 * w);
        spread.add(s.spread, recent);
        drop.add(m_f_base_ - s.f, recent);
      }
      if (std::max(drop.old_hi, drop.new_hi)
              - std::min(drop.old_lo, drop.new_lo)
          > st.frequency_band_hz)
      {
        return false;
      }
      if (!env_stays_within(spread,
                            limit(m_angle_, crit.angle_spread_rad),
                            rtol * crit.angle_spread_rad)
          || !env_stays_within(
              drop, limit(m_nadir_, m_f_base_ - m_nadir_thr_), rtol))
      {
        return false;
      }
    }
    if (!m_v_hist_.empty()) {
      if (m_v_hist_.front().t > t - w) {
        return false;
      }
      HalfRanges low;  // downwards: −|V|
      for (const auto& s : m_v_hist_) {
        if (s.t >= t - w) {
          low.add(-s.v, s.t >= t - (0.5 * w));
        }
      }
      if (!env_stays_within(low, limit(m_voltage_, -crit.voltage_pu), rtol)) {
        return false;
      }
    }
    m_settled_ = true;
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
  std::deque<VoltageSample> m_v_hist_ {};
  bool m_settled_ {false};
};

/// A run's margin as the one of contingency `index` (-1: not measured).
[[nodiscard]] Margin env_margin_of(Margin m, int index)
{
  m.contingency = m.verdict == Verdict::not_evaluated ? -1 : index;
  return m;
}

/// Adds the margin of another contingency: the smaller value (with the
/// contingency that sets it) and the verdict of both.
void env_take_min(Margin& into, const Margin& m)
{
  const auto both = combined(into.verdict, m.verdict);
  if (m.value < into.value) {
    into = m;
  }
  into.verdict = both;
}

/// The criteria of a result, by the names of the oracle's metrics.
[[nodiscard]] std::array<std::pair<std::string_view, const Margin*>, 5>
env_criteria(const OracleResult& r)
{
  return {{
      {"angle_spread", &r.angle},
      {"nadir", &r.nadir},
      {"rocof", &r.rocof},
      {"voltage", &r.voltage},
      {"cct", r.cct ? &*r.cct : nullptr},
  }};
}

/// The verdict of all the margins together.
[[nodiscard]] Verdict env_verdict(const OracleResult& r)
{
  auto v = Verdict::pass;
  for (const auto& [name, m] : env_criteria(r)) {
    if (m != nullptr) {
      v = combined(v, m->verdict);
    }
  }
  return v;
}

/// Records in `into` the first criterion contingency `index` left out.
void env_note_not_evaluated(OracleResult& into,
                            const OracleResult& r,
                            int index)
{
  if (into.not_evaluated) {
    return;
  }
  for (const auto& [name, m] : env_criteria(r)) {
    if (m != nullptr && m->verdict == Verdict::not_evaluated) {
      into.not_evaluated =
          NotEvaluated {.contingency = index, .criterion = name};
      return;
    }
  }
}

/// The cause of a run that ended without an algebraic solution.
InsecureCause collapse_cause(CollapseKind k) noexcept
{
  switch (k) {
    case CollapseKind::ibr_terminal_zero:
      return InsecureCause::ibr_terminal_zero;
    case CollapseKind::islanded_bus:
      return InsecureCause::islanded_bus;
    case CollapseKind::voltage_collapse:
      break;
  }
  return InsecureCause::voltage_collapse;
}

/// The first insecurity of `r`, in InsecureCause's order.
InsecureCause insecure_cause(const OracleResult& r) noexcept
{
  if (r.collapse) {
    return collapse_cause(r.collapse->kind);
  }
  if (r.angle.value < 0.0) {
    return InsecureCause::loss_of_synchronism;
  }
  if (r.voltage.value < 0.0) {
    return InsecureCause::voltage;
  }
  if (r.nadir.value < 0.0) {
    return InsecureCause::frequency_nadir;
  }
  if (r.rocof.value < 0.0) {
    return InsecureCause::rocof;
  }
  if (r.cct && r.cct->value < 0.0) {
    return InsecureCause::cct;
  }
  return r.not_evaluated ? InsecureCause::not_evaluated : InsecureCause::none;
}

/// `ContingencyResult::severity`: the smallest measured margin over its
/// criterion's scale.
[[nodiscard]] double env_severity(const OracleResult& r,
                                  const Criteria& c,
                                  double f_base)
{
  // a threshold that is no scale (zero, a nadir above nominal) counts 1
  const auto scaled = [](const Margin& m, double scale)
  {
    return std::isfinite(m.value) ? m.value / (scale > 0.0 ? scale : 1.0)
                                  : std::numeric_limits<double>::infinity();
  };
  return std::min({
      scaled(r.angle, c.angle_spread_rad),
      scaled(r.nadir, f_base - c.nadir_hz.value_or(f_base - 1.2)),
      scaled(r.rocof, c.rocof_hz_s),
      scaled(r.voltage, c.voltage_pu),
  });
}

}  // namespace

std::vector<int> critical_first(std::span<const ContingencyResult> results)
{
  std::vector<int> order(results.size());
  std::ranges::iota(order, 0);
  const auto key = [&](int k)
  {
    const auto& r = results[static_cast<std::size_t>(k)];
    return std::pair {!r.run, r.run ? r.severity : 0.0};
  };
  std::ranges::stable_sort(order, {}, key);
  return order;
}

std::string_view insecure_cause_name(InsecureCause c) noexcept
{
  switch (c) {
    case InsecureCause::none:
      return "none";
    case InsecureCause::voltage_collapse:
      return "voltage_collapse";
    case InsecureCause::loss_of_synchronism:
      return "loss_of_synchronism";
    case InsecureCause::voltage:
      return "voltage";
    case InsecureCause::frequency_nadir:
      return "frequency_nadir";
    case InsecureCause::rocof:
      return "rocof";
    case InsecureCause::cct:
      return "cct";
    case InsecureCause::ibr_terminal_zero:
      return "ibr_terminal_zero";
    case InsecureCause::islanded_bus:
      return "islanded_bus";
    case InsecureCause::not_evaluated:
      return "not_evaluated";
  }
  return "none";
}

std::string insecure_detail(const OracleResult& r)
{
  if (r.cause == InsecureCause::none) {
    return {};
  }
  std::string cause {insecure_cause_name(r.cause)};
  if (r.collapse
      && (r.cause == InsecureCause::voltage_collapse
          || r.cause == InsecureCause::ibr_terminal_zero
          || r.cause == InsecureCause::islanded_bus))
  {
    const auto& c = *r.collapse;
    return daw::json::to_json(OracleDetailCollapse {
        .cause = std::move(cause),
        .contingency = c.contingency,
        .t = c.t,
        .bus = c.bus,
        .vm = c.vm,
        .vmin_bus = c.vmin_bus,
        .vmin = c.vmin,
        .collapses = r.stats.collapses,
        .device = c.device,
    });
  }
  if (r.cause == InsecureCause::not_evaluated && r.not_evaluated) {
    return daw::json::to_json(OracleDetailNotEvaluated {
        .cause = std::move(cause),
        .contingency = r.not_evaluated->contingency,
        .criterion = std::string {r.not_evaluated->criterion},
    });
  }
  const Margin* m = nullptr;
  switch (r.cause) {
    case InsecureCause::loss_of_synchronism:
      m = &r.angle;
      break;
    case InsecureCause::voltage:
      m = &r.voltage;
      break;
    case InsecureCause::frequency_nadir:
      m = &r.nadir;
      break;
    case InsecureCause::rocof:
      m = &r.rocof;
      break;
    case InsecureCause::cct:
      m = r.cct ? &*r.cct : nullptr;
      break;
    default:
      break;
  }
  if (m == nullptr) {
    return insecure_detail_cause(r);
  }
  return daw::json::to_json(OracleDetailMargin {
      .cause = std::move(cause),
      .contingency = m->contingency,
      .margin = m->value,
      .t = m->t,
      .uid_a = m->where[0],
      .uid_b = m->where[1],
  });
}

std::string insecure_detail_cause(const OracleResult& r)
{
  if (r.cause == InsecureCause::none) {
    return {};
  }
  return daw::json::to_json(
      OracleDetailCause {.cause = std::string {insecure_cause_name(r.cause)}});
}

StabilityEnv::~StabilityEnv() = default;

std::expected<std::unique_ptr<StabilityEnv>, EnvError> StabilityEnv::build(
    const NetworkCase& nc, const DynamicSystem& dyn, const EnvOptions& opts)
{
  std::unique_ptr<StabilityEnv> env {new StabilityEnv()};
  env->m_dyn_ = dyn;
  env->m_opts_ = opts;
  env->m_point_.net = nc;
  // a unit out of service in the case (`active = false`) starts out of
  // service here: gen_out is the env's one record of it (point_case
  // writes it back as `active = false`)
  env->m_point_.gen_out.assign(nc.generator_array.size(), 0);
  for (std::size_t g = 0; g < nc.generator_array.size(); ++g) {
    if (out_of_service(nc.generator_array[g])) {
      env->m_point_.gen_out[g] = 1;
      env->m_point_.net.generator_array[g].active.reset();
    }
  }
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

std::expected<std::unique_ptr<StabilityEnv>, EnvError> StabilityEnv::build(
    std::span<const std::filesystem::path> network_files,
    std::span<const std::filesystem::path> dynamic_files,
    const EnvOptions& opts)
{
  if (network_files.empty() || dynamic_files.empty()) {
    return std::unexpected(
        env_error(EnvStatus::input,
                  std::format("a case needs network and dynamic files ({} "
                              "network, {} dynamic)",
                              network_files.size(),
                              dynamic_files.size())));
  }
  auto nc = load_network_files(network_files);
  if (!nc) {
    return std::unexpected(env_error(EnvStatus::input, nc.error()));
  }
  auto dyn = load_dynamic_files(dynamic_files);
  if (!dyn) {
    return std::unexpected(env_error(EnvStatus::input, dyn.error()));
  }
  return build(*nc, *dyn, opts);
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

std::expected<void, EnvError> StabilityEnv::set_operating_point(
    const OperatingPoint& point)
{
  auto& net = m_point_.net;
  const auto ng = net.generator_array.size();
  const auto nd = net.demand_array.size();
  // every vector whole: a missing value is an error, never the one the
  // previous query left
  for (const auto& [what, got, want] :
       {
           std::tuple {"gen_p", point.gen_p.size(), ng},
           std::tuple {"gen_q", point.gen_q.size(), ng},
           std::tuple {"gen_in_service", point.gen_in_service.size(), ng},
           std::tuple {"demand_p", point.demand_p.size(), nd},
           std::tuple {"demand_q", point.demand_q.size(), nd},
           std::tuple {"demand_in_service", point.demand_in_service.size(), nd},
           std::tuple {"branch_in_service",
                       point.branch_in_service.size(),
                       net.line_array.size()},
           std::tuple {"bus_v",
                       point.bus_v.size(),
                       point.bus_v.empty() ? 0 : net.bus_array.size()},
       })
  {
    if (got != want) {
      return std::unexpected(env_error(
          EnvStatus::input,
          std::format("set_operating_point: {} has {} values for {} elements",
                      what,
                      got,
                      want)));
    }
  }
  const auto finite = [](double x) { return std::isfinite(x); };
  if (!std::ranges::all_of(point.gen_p, finite)
      || !std::ranges::all_of(point.gen_q, finite)
      || !std::ranges::all_of(point.demand_p, finite)
      || !std::ranges::all_of(point.demand_q, finite)
      || !std::ranges::all_of(point.bus_v,
                              [&](const auto& v)
                              { return finite(v.real()) && finite(v.imag()); }))
  {
    return std::unexpected(env_error(
        EnvStatus::input, "set_operating_point: a value is not finite"));
  }
  const double sb = net.options.sbase();
  for (std::size_t g = 0; g < ng; ++g) {
    auto& gen = net.generator_array[g];
    gen.pgen = point.gen_p[g] * sb;
    gen.qgen = point.gen_q[g] * sb;
    m_point_.gen_out[g] = point.gen_in_service[g] == 0 ? 1 : 0;
  }
  for (std::size_t d = 0; d < nd; ++d) {
    auto& dem = net.demand_array[d];
    dem.p = point.demand_p[d] * sb;
    dem.q = point.demand_q[d] * sb;
    m_point_.demand_out[d] = point.demand_in_service[d] == 0 ? 1 : 0;
  }
  for (std::size_t k = 0; k < net.line_array.size(); ++k) {
    net.line_array[k].active = point.branch_in_service[k] != 0;
  }
  for (std::size_t b = 0; b < net.bus_array.size(); ++b) {
    auto& bus = net.bus_array[b];
    if (point.bus_v.empty()) {
      bus.vm.reset();
      bus.va_deg.reset();
    } else {
      bus.vm = std::abs(point.bus_v[b]);
      bus.va_deg = std::arg(point.bus_v[b]) * 180.0 / std::numbers::pi;
    }
  }
  m_point_.version = m_next_version_++;
  m_initialized_ = false;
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
  // out-of-service units: `active = false`, the one path of every entry
  // point (out_of_service.hpp): in the load flow at 0, so their buses
  // lose the voltage they held, and tripped at t = 0 in every run (the
  // simulation's own events)
  for (std::size_t g = 0; g < nc.generator_array.size(); ++g) {
    if (m_point_.gen_out[g] != 0) {
      nc.generator_array[g].active = false;
    }
  }
  apply_out_of_service(nc);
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
  // the out-of-service units' t = 0 trips are the simulation's own
  // (point_case marks them, Simulation::build / rebind add the events)
  auto& events = m_events_;
  events.clear();
  events.insert(events.end(), c.begin(), c.end());
  double t_last = 0.0;
  for (const auto& e : m_dyn_.event_array) {
    t_last = std::max(t_last, e.time);
  }
  for (const auto& e : events) {
    t_last = std::max(t_last, e.time);
  }
  m_sim_->assign_extra_events(events);

  MarginTracker tracker(*m_sim_, m_point_.net, opts, t_last);
  bool stop = false;
  double t_final = 0.0;
  SimulationOptions so;
  so.solver = opts.solver;
  so.dae = opts.dae;
  so.t_end = opts.t_end;
  so.work = opts.work;
  so.record_trajectory = false;
  so.consistent_output = false;
  so.share_pre_event = true;  // the contingencies of a point start alike
  so.on_step = [&](double t, std::span<const double> z)
  {
    t_final = t;
    stop = tracker.sample(t, z) || stop;
    if (opts.verdict_only && tracker.violated()) {
      stop = true;  // the verdict is fixed, the margins are not
    }
  };
  so.stop = &stop;
  Trajectory none;
  auto rep = m_sim_->run(so, none);
  // the shed load and the generation tripped by the run's switching
  const auto take_switching = [&](OracleResult& r)
  {
    const auto& topo = m_sim_->topology();
    r.shed_mw = topo.shed_mw();
    for (const auto& e : topo.events()) {
      if (e.action == "trip_generator") {
        r.tripped_mw += e.amount_mw;
      }
    }
  };
  if (!rep) {
    if (const auto& hit = m_sim_->last_work_limit()) {
      // neither stable nor unstable: a criterion already violated stays
      // so, nothing else is measured
      OracleResult out;
      const auto keep_violated = [&](Margin& into, const Margin& m)
      {
        if (m.verdict == Verdict::fail) {
          into = env_margin_of(m, index);
        }
      };
      keep_violated(out.angle, tracker.angle());
      keep_violated(out.nadir, tracker.nadir());
      keep_violated(out.rocof, tracker.rocof());
      keep_violated(out.voltage, tracker.voltage());
      env_note_not_evaluated(out, out, index);
      if (!out.not_evaluated) {
        out.not_evaluated = NotEvaluated {
            .contingency = index,
        };
      }
      out.not_evaluated->reason = hit->message();
      out.verdict = env_verdict(out);
      out.cause = insecure_cause(out);
      out.complete = false;
      take_switching(out);
      out.stats = {
          .t_final = t_final,
          .runs = 1,
          .work_limits = 1,
          .numeric_bytes = workspace_bytes(),
      };
      return out;
    }
    const auto& collapse = m_sim_->last_collapse();
    if (!collapse) {
      return std::unexpected(env_error(EnvStatus::solve, rep.error()));
    }
    // a voltage collapse (no algebraic solution near the trajectory) is
    // the contingency's outcome, not an engine failure: insecure, the
    // margins up to the collapse, and the voltage margin of a collapsed
    // bus (|V| = 0, i.e. -voltage_pu) at the collapse bus and time
    OracleResult out;
    out.angle = env_margin_of(tracker.angle(), index);
    out.nadir = env_margin_of(tracker.nadir(), index);
    out.rocof = env_margin_of(tracker.rocof(), index);
    const auto uid_of = [&](std::string_view name)
    {
      Uid uid = unknown_uid;
      for (const auto& b : m_point_.net.bus_array) {
        if (b.name == name) {
          uid = b.uid;
        }
      }
      return uid;
    };
    const auto bus =
        uid_of(collapse->bus.empty() ? collapse->vmin_bus : collapse->bus);
    out.voltage = Margin {
        .value = -opts.criteria.voltage_pu,
        .unit = "p.u.",
        .contingency = index,
        .where = {bus, unknown_uid},
        .t = collapse->t,
        .verdict = Verdict::fail,
    };
    out.verdict = Verdict::fail;
    out.cause = collapse_cause(collapse->kind);
    out.collapse = CollapseInfo {
        .contingency = index,
        .t = collapse->t,
        .bus = bus,
        .bus_name = collapse->bus.empty() ? collapse->vmin_bus : collapse->bus,
        .vm = collapse->bus.empty() ? collapse->vmin : collapse->vm,
        .vmin_bus = uid_of(collapse->vmin_bus),
        .vmin = collapse->vmin,
        .kind = collapse->kind,
        .device = collapse->device,
        .sigma_min = collapse->sigma_min,
        .evidence = collapse->evidence,
    };
    take_switching(out);
    out.stats = {
        .t_final = t_final,
        .runs = 1,
        .collapses = 1,
        .numeric_bytes = workspace_bytes(),
    };
    return out;
  }
  OracleResult out;
  out.angle = env_margin_of(tracker.angle(), index);
  out.nadir = env_margin_of(tracker.nadir(), index);
  out.rocof = env_margin_of(tracker.rocof(), index);
  out.voltage = env_margin_of(tracker.voltage(), index);
  out.verdict = env_verdict(out);
  out.stable = out.verdict == Verdict::pass;
  take_switching(out);
  if (rep->stats.lu_nnz > 0) {
    m_lu_fill_ = rep->stats.lu_nnz;
  }
  out.complete = !(opts.verdict_only && rep->stopped_early);
  out.stats = {
      .steps = rep->stats.steps,
      .newton_iters = rep->stats.newton_iters,
      .factorizations = rep->stats.factorizations,
      .mode_events = rep->mode_events,
      .t_final = t_final,
      .stopped_early = rep->stopped_early ? 1 : 0,
      .stopped_settled = rep->stopped_early && tracker.settled() ? 1 : 0,
      .runs = 1,
      .numeric_bytes = workspace_bytes(),
  };
  return out;
}

std::expected<std::vector<int>, EnvError> StabilityEnv::run_order(
    const OracleOptions& opts, int n)
{
  std::vector<int> order(static_cast<std::size_t>(n));
  std::ranges::iota(order, 0);
  if (opts.order.empty()) {
    return order;
  }
  if (!std::ranges::is_permutation(opts.order, order)) {
    return std::unexpected(env_error(
        EnvStatus::input,
        std::format("order: {} entries that are not a permutation of the {} "
                    "contingencies",
                    opts.order.size(),
                    n)));
  }
  return opts.order;
}

std::expected<Trajectory, EnvError> StabilityEnv::trajectory(
    const Contingency& c, SimulationOptions so)
{
  if (!m_initialized_ || !m_sim_) {
    return std::unexpected(
        env_error(EnvStatus::state,
                  "trajectory before initialize() of the current point"));
  }
  if (auto v = check_events(std::span {&c, 1}, so.t_end); !v) {
    return std::unexpected(v.error());
  }
  if (auto r = (*m_sim_).reset(); !r) {
    return std::unexpected(env_error(EnvStatus::init, r.error()));
  }
  m_sim_->assign_extra_events(c);
  so.record_trajectory = true;
  Trajectory out;
  const auto rep = m_sim_->run(so, out);
  // back at the initial point whatever the run did, as after `solve`
  if (auto r = (*m_sim_).reset(); !r) {
    m_initialized_ = false;
    return std::unexpected(env_error(EnvStatus::init, r.error()));
  }
  if (!rep) {
    return std::unexpected(env_error(EnvStatus::solve, rep.error()));
  }
  return out;
}

std::expected<OracleResult, EnvError> StabilityEnv::solve(
    std::span<const Contingency> list, const OracleOptions& opts)
{
  if (!m_initialized_ || !m_sim_) {
    return std::unexpected(env_error(
        EnvStatus::state, "solve before initialize() of the current point"));
  }
  if (auto v = check_events(list, opts.t_end); !v) {
    return std::unexpected(v.error());
  }
  if (opts.gradients.on) {
    for (const int g : opts.gradients.gens) {
      if (g < 0
          || std::cmp_greater_equal(g, m_point_.net.generator_array.size()))
      {
        return std::unexpected(env_error(
            EnvStatus::index,
            std::format("gradient generator index {} out of range [0, {})",
                        g,
                        m_point_.net.generator_array.size())));
      }
    }
  }
  if (opts.verdict_only && (opts.cct.on || opts.gradients.on)) {
    return std::unexpected(
        env_error(EnvStatus::input,
                  "verdict_only has no margins to search or differentiate: "
                  "not with cct or gradients"));
  }
  const Contingency none;
  const int n = list.empty() ? 1 : static_cast<int>(list.size());
  const auto order = run_order(opts, n);
  if (!order) {
    return std::unexpected(order.error());
  }
  OracleResult total;
  const auto add_stats = [&](const OracleStats& s)
  {
    total.stats.steps += s.steps;
    total.stats.newton_iters += s.newton_iters;
    total.stats.factorizations += s.factorizations;
    total.stats.mode_events += s.mode_events;
    total.stats.t_final = std::max(total.stats.t_final, s.t_final);
    total.stats.stopped_early += s.stopped_early;
    total.stats.stopped_settled += s.stopped_settled;
    total.stats.runs += s.runs;
    total.stats.collapses += s.collapses;
    total.stats.work_limits += s.work_limits;
    total.stats.numeric_bytes =
        std::max(total.stats.numeric_bytes, s.numeric_bytes);
  };
  // the runs in the given order, the result folded by index: a complete
  // answer does not depend on the order
  std::vector<std::optional<OracleResult>> runs(static_cast<std::size_t>(n));
  for (const int k : *order) {
    const auto& c = list.empty() ? none : list[static_cast<std::size_t>(k)];
    auto r = run_one(k, c, opts);
    if (!r) {
      return std::unexpected(r.error());
    }
    if (opts.cct.on) {
      auto m = critical_clearing(k, c, opts);
      if (!m) {
        return std::unexpected(m.error());
      }
      r->stats.runs += m_cct_runs_;
      r->cct = *m;
    }
    auto& kept = runs[static_cast<std::size_t>(k)];
    kept = std::move(*r);
    if (opts.verdict_only && kept->verdict == Verdict::fail) {
      break;  // the list's verdict is fixed
    }
  }
  total.contingencies.reserve(runs.size());
  bool first = true;
  for (int k = 0; k < n; ++k) {
    auto& one = total.contingencies.emplace_back();
    one.contingency = k;
    auto& r = runs[static_cast<std::size_t>(k)];
    if (!r) {
      total.complete = false;
      continue;
    }
    env_note_not_evaluated(*r, *r, k);
    if (r->not_evaluated && !total.not_evaluated) {
      total.not_evaluated = r->not_evaluated;
    }
    if (first) {
      total.angle = r->angle;
      total.nadir = r->nadir;
      total.rocof = r->rocof;
      total.voltage = r->voltage;
      first = false;
    } else {
      env_take_min(total.angle, r->angle);
      env_take_min(total.nadir, r->nadir);
      env_take_min(total.rocof, r->rocof);
      env_take_min(total.voltage, r->voltage);
    }
    if (r->collapse && !total.collapse) {
      total.collapse = r->collapse;
    }
    total.shed_mw = std::max(total.shed_mw, r->shed_mw);
    total.tripped_mw = std::max(total.tripped_mw, r->tripped_mw);
    total.complete = total.complete && r->complete;
    add_stats(r->stats);
    if (r->cct) {
      if (total.cct) {
        env_take_min(*total.cct, *r->cct);
      } else {
        total.cct = r->cct;
      }
    }
    one.run = true;
    one.angle = r->angle;
    one.nadir = r->nadir;
    one.rocof = r->rocof;
    one.voltage = r->voltage;
    one.cct = r->cct;
    one.verdict = env_verdict(*r);
    one.severity =
        env_severity(*r, opts.criteria, m_point_.net.options.fbase());
    one.cause = insecure_cause(*r);
  }
  total.verdict = env_verdict(total);
  total.stable = total.verdict == Verdict::pass;
  total.cause = insecure_cause(total);
  if (opts.gradients.on) {
    const auto before = total.stats.runs;
    auto g = gradients(list, opts, total);
    total.stats.runs = before + m_gradient_runs_;
    if (!g) {
      return std::unexpected(std::move(g.error()));
    }
    // the env is back at its operating point, initialised
  }
  // the env stays at the initial point of its operating point
  if (auto r = (*m_sim_).reset(); !r) {
    return std::unexpected(env_error(EnvStatus::init, r.error()));
  }
  return total;
}

std::size_t StabilityEnv::workspace_bytes() const noexcept
{
  if (!m_sim_) {
    return 0;
  }
  const auto& pb = m_sim_->problem();
  const auto n = static_cast<std::size_t>(pb.size());
  const auto nnz = static_cast<std::size_t>(pb.pattern().nnz());
  const std::size_t fill = m_lu_fill_ > 0 ? m_lu_fill_ : nnz;
  // §4: Jacobian values + dphi/dz copy, LU factors (value + index),
  // BDF history (order <= 5: 7 vectors), z / z' / residual / Newton
  // temporaries (6 vectors)
  return (2 * sizeof(double) * nnz) + (12 * fill) + (7 * sizeof(double) * n)
      + (6 * sizeof(double) * n);
}

std::expected<void, EnvError> StabilityEnv::check_events(
    std::span<const Contingency> list, double t_end) const
{
  if (auto r = check_event_horizon(m_dyn_.event_array, t_end); !r) {
    return std::unexpected(
        env_error(EnvStatus::input, std::format("the case: {}", r.error())));
  }
  for (std::size_t k = 0; k < list.size(); ++k) {
    for (const auto& e : list[k]) {
      const std::string_view t = e.type;
      const auto need = [&](const OptInt& ref,
                            const char* what,
                            auto lookup) -> std::expected<void, EnvError>
      {
        if (!ref) {
          return std::unexpected(env_error(
              EnvStatus::input,
              std::format("contingency {}: event '{}' ({}) needs a {}",
                          k,
                          e.name,
                          t,
                          what)));
        }
        if (!(this->*lookup)(static_cast<Uid>(*ref))) {
          return std::unexpected(env_error(
              EnvStatus::lookup,
              std::format("contingency {}: event '{}' ({}): unknown {} uid {}",
                          k,
                          e.name,
                          t,
                          what,
                          *ref)));
        }
        return {};
      };
      std::expected<void, EnvError> r {};
      // clear_fault of a line fault: by line, not by bus
      const bool clear_line = t == "clear_fault" && e.line && !e.bus;
      if (clear_line || t == "line_trip" || t == "line_close"
          || t == "line_fault" || t == "pole_open" || t == "pole_close")
      {
        r = need(e.line, "line", &StabilityEnv::lookup_branch);
      } else if (t == "bus_fault" || t == "clear_fault" || t == "load_step") {
        r = need(e.bus, "bus", &StabilityEnv::lookup_bus);
      } else if (t == "generator_trip" || t == "generation_reduce"
                 || t == "reference_change")
      {
        r = need(e.generator, "generator", &StabilityEnv::lookup_generator);
      } else if (t == "load_shed" || t == "load_reconnect") {
        r = need(e.demand, "demand", &StabilityEnv::lookup_demand);
      } else {
        r = std::unexpected(
            env_error(EnvStatus::input,
                      std::format("contingency {}: event '{}': unknown type "
                                  "'{}'",
                                  k,
                                  e.name,
                                  t)));
      }
      if (!r) {
        return r;
      }
      if (t == "generation_reduce"
          && !(e.fraction && *e.fraction > 0.0 && *e.fraction <= 1.0))
      {
        return std::unexpected(env_error(
            EnvStatus::input,
            std::format("contingency {}: event '{}' ({}) needs a 'fraction' "
                        "in (0, 1]",
                        k,
                        e.name,
                        t)));
      }
      if (!std::isfinite(e.time) || e.time < 0.0) {
        return std::unexpected(env_error(
            EnvStatus::input,
            std::format(
                "contingency {}: event '{}': time {} s", k, e.name, e.time)));
      }
    }
    if (auto r = check_event_horizon(list[k], t_end); !r) {
      return std::unexpected(env_error(
          EnvStatus::input, std::format("contingency {}: {}", k, r.error())));
    }
  }
  return {};
}

std::expected<std::optional<Margin>, EnvError> StabilityEnv::critical_clearing(
    int k, const Contingency& c, const OracleOptions& opts)
{
  m_cct_runs_ = 0;
  // the first fault: at a bus, or along a line (line_fault)
  const Event* fault = nullptr;
  for (const auto& e : c) {
    if ((e.type == "bus_fault" && e.bus) || (e.type == "line_fault" && e.line))
    {
      fault = &e;
      break;
    }
  }
  if (fault == nullptr) {
    return std::nullopt;
  }
  const bool on_line = fault->type == "line_fault";
  double t_clear = std::numeric_limits<double>::infinity();
  for (const auto& e : c) {
    const bool same =
        on_line ? (e.line == fault->line && !e.bus) : (e.bus == fault->bus);
    if (e.type == "clear_fault" && same && e.time > fault->time) {
      t_clear = std::min(t_clear, e.time);
    }
  }
  if (!std::isfinite(t_clear)) {
    return std::nullopt;
  }
  const double d0 = t_clear - fault->time;
  const double t_fault = fault->time;
  const double tol = std::max(opts.cct.tol, 1e-6);
  const double d_max = std::max(opts.cct.t_max, tol);
  if (!event_within_run(t_fault + d_max, opts.t_end)) {
    return std::unexpected(env_error(
        EnvStatus::input,
        std::format("contingency {}: the CCT search clears the fault at up to "
                    "{} s, not before the end of the run (t_end = {} s)",
                    k,
                    t_fault + d_max,
                    opts.t_end)));
  }
  // where: {faulted bus, unknown}, or {unknown, faulted line}
  const Uid bus {on_line ? unknown_uid
                         : static_cast<Uid>(fault->bus.value_or(0))};
  const Uid fault_line {on_line ? static_cast<Uid>(fault->line.value_or(0))
                                : unknown_uid};
  Contingency trial(c);
  auto o = opts;
  o.cct.on = false;
  o.gradients.on = false;
  // transient stability only: the trials stop at the loss of synchronism
  o.stop.on = true;
  const auto stable_at = [&](double d) -> std::expected<Verdict, EnvError>
  {
    for (std::size_t j = 0; j < c.size(); ++j) {
      trial[j].time = c[j].time == t_clear ? t_fault + d : c[j].time;
    }
    ++m_cct_runs_;
    auto r = run_one(k, trial, o);
    if (!r) {
      return std::unexpected(r.error());
    }
    // a voltage collapse is not a stable trial either
    return r->stats.collapses == 0 ? r->angle.verdict : Verdict::fail;
  };
  double lo = 0.0;
  double hi = d_max;
  auto s_hi = stable_at(hi);
  if (!s_hi) {
    return std::unexpected(s_hi.error());
  }
  if (*s_hi == Verdict::not_evaluated) {
    // no synchronous machine: the search has no verdict to bisect on
    return Margin {.unit = "s", .where = {bus, fault_line}};
  }
  if (*s_hi == Verdict::pass) {
    lo = hi;  // stable over the whole search range: CCT >= t_max
  } else {
    while (hi - lo > tol) {
      const double mid = 0.5 * (lo + hi);
      auto s = stable_at(mid);
      if (!s) {
        return std::unexpected(s.error());
      }
      if (*s == Verdict::not_evaluated) {
        // a trial without a verdict is not an unstable one
        return Margin {.unit = "s", .where = {bus, fault_line}};
      }
      (*s == Verdict::pass ? lo : hi) = mid;
    }
  }
  return Margin {
      .value = lo - d0,
      .unit = "s",
      .contingency = k,
      .where = {bus, fault_line},
      .t = lo,
      .verdict = margin_verdict(lo - d0),
  };
}

std::expected<void, EnvError> StabilityEnv::gradients(
    std::span<const Contingency> list,
    const OracleOptions& opts,
    OracleResult& out)
{
  m_gradient_runs_ = 0;
  const auto& gens = opts.gradients.gens;
  const auto n = gens.size();
  constexpr double nan = std::numeric_limits<double>::quiet_NaN();
  for (auto* v : {&out.d_angle_dp,
                  &out.d_nadir_dp,
                  &out.d_rocof_dp,
                  &out.d_voltage_dp,
                  &out.d_angle_dst,
                  &out.d_nadir_dst,
                  &out.d_rocof_dst,
                  &out.d_voltage_dst})
  {
    v->assign(n, nan);
  }
  if (n == 0
      || (!opts.gradients.injection.any() && !opts.gradients.state.any()))
  {
    return {};
  }
  auto o = opts;
  o.cct.on = false;
  o.gradients.on = false;
  const Contingency none;
  const std::array<const Margin*, 4> base {
      &out.angle, &out.nadir, &out.rocof, &out.voltage};
  // the wanted margins of a perturbed point, each on its base
  // contingency; nothing runs for a margin nobody asked for
  const auto margins = [&](const std::array<bool, 4>& wanted,
                           std::size_t g,
                           std::string_view what)
      -> std::expected<std::array<double, 4>, EnvError>
  {
    if (auto ir = initialize(); !ir) {
      auto e = std::move(ir.error());
      e.message = std::format("gradient: generator uid {} {}: {}",
                              m_point_.net.generator_array[g].uid,
                              what,
                              e.message);
      return std::unexpected(std::move(e));
    }
    std::array<double, 4> v {nan, nan, nan, nan};
    const auto usable = [&](std::size_t i)
    {
      return wanted.at(i) && base.at(i)->contingency >= 0
          && std::isfinite(base.at(i)->value);
    };
    std::array<bool, 4> done {};
    for (std::size_t i = 0; i < base.size(); ++i) {
      if (done.at(i) || !usable(i)) {
        continue;
      }
      const int k = base.at(i)->contingency;
      const auto& c = list.empty() ? none : list[static_cast<std::size_t>(k)];
      ++m_gradient_runs_;
      const auto r = run_one(k, c, o);
      // a run without an answer gives no derivative
      const auto got = r && r->stats.work_limits == 0
          ? std::array {r->angle.value,
                        r->nadir.value,
                        r->rocof.value,
                        r->voltage.value}
          : std::array {nan, nan, nan, nan};
      for (std::size_t j = i; j < base.size(); ++j) {
        if (usable(j) && base.at(j)->contingency == k) {
          v.at(j) = got.at(j);
          done.at(j) = true;
        }
      }
    }
    return v;
  };
  const double sb = m_point_.net.options.sbase();
  const double dp = opts.gradients.dp;
  const auto wanted_dp = opts.gradients.injection.array();
  const auto wanted_dst = opts.gradients.state.array();
  const std::array<std::vector<double>*, 4> ddp {
      &out.d_angle_dp, &out.d_nadir_dp, &out.d_rocof_dp, &out.d_voltage_dp};
  const std::array<std::vector<double>*, 4> dst {
      &out.d_angle_dst, &out.d_nadir_dst, &out.d_rocof_dst, &out.d_voltage_dst};
  // the first perturbed point that cannot be initialised ends the
  // gradients: the solve is that error
  std::optional<EnvError> failed;
  for (std::size_t i = 0; i < n && !failed; ++i) {
    const auto g = static_cast<std::size_t>(gens[i]);
    if (opts.gradients.injection.any()) {
      auto& pgen = m_point_.net.generator_array[g].pgen;
      const auto p0 = pgen;
      pgen += dp * sb;
      m_point_.version = m_next_version_++;
      const auto m = margins(wanted_dp, g, "p + dp");
      pgen = p0;
      if (!m) {
        failed = m.error();
        break;
      }
      for (std::size_t j = 0; j < 4; ++j) {
        (*ddp.at(j))[i] = (m->at(j) - base.at(j)->value) / dp;
      }
    }
    if (opts.gradients.state.any()) {
      const auto out0 = m_point_.gen_out[g];
      const bool was_out = out0 != 0;
      m_point_.gen_out[g] = was_out ? 0 : 1;
      m_point_.version = m_next_version_++;
      const auto m = margins(
          wanted_dst, g, was_out ? "back in service" : "out of service");
      m_point_.gen_out[g] = out0;
      if (!m) {
        failed = m.error();
        break;
      }
      for (std::size_t j = 0; j < 4; ++j) {
        // margin(out of service) − margin(in service)
        (*dst.at(j))[i] = was_out ? base.at(j)->value - m->at(j)
                                  : m->at(j) - base.at(j)->value;
      }
    }
  }
  // back to the operating point (its own version: the same start)
  m_point_.version = m_next_version_++;
  if (auto r = initialize(); !r && !failed) {
    failed = std::move(r.error());
  }
  if (failed) {
    return std::unexpected(std::move(*failed));
  }
  return {};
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
