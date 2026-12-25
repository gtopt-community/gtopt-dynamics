// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * Protections, larger tier: IEEE 39-bus (New England, 60 Hz,
 * cases/ieee39_ufls) with the conventional UFLS of C. Li et al., IEEE
 * Trans. PWRS 35(2), 2020, doi:10.1109/TPWRS.2019.2943150, Sec. V-A,
 * Table I (59.5 / 59.3 / 59.1 / 58.9 Hz, 7 % of every load, 0.3 s, and
 * 2.5 % at 59.5 Hz after 10 s), on all 19 loads, and the trip of G 09 (bus 38,
 * 830 MW, the unit tripped in that paper) with no spinning reserve (their 0 %
 * case).
 *
 * Checked: stages 1 and 2 operate on (nearly) every load in stage
 * order; the shed exceeds the 830 MW lost by less than one stage; the
 * nadir stays above the 58.9 Hz stage; without the UFLS the frequency
 * keeps falling (no reserve).
 */
#include <algorithm>
#include <cmath>
#include <format>
#include <functional>
#include <map>
#include <optional>
#include <span>
#include <string>
#include <utility>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt_stability/frequency_metrics.hpp>
#include <gtopt_stability/models/protection_dae.hpp>
#include <gtopt_stability/run_output.hpp>
#include <gtopt_stability/simulation.hpp>

#include "error_of.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::load_case;

namespace
{

constexpr double k_load_mw = 6097.1;  // total demand of the case [MW]

/// Stages 1, 2 and 5 on the 19 loads: 7 + 7 + 2.5 % of 6097.1 MW =
/// 1006.02 MW, the shed of every run with the UFLS.
constexpr long k_ufls_trips = 57;

struct Run
{
  Trajectory traj {};
  double shed_mw {0.0};
  std::vector<StageShed> stages {};
  long max_root_hits {0};  ///< most crossings of one root function
  long duplicates {0};  ///< root hits < 1e-6 s apart (RunReport)
  /// pickup and reset (either order) of one stage < 1e-8 s apart: the
  /// same crossing handled twice with opposite verdicts
  long event_pairs {0};
  /// pickups / resets per stage ("device/stage") after `t_settle`
  std::map<std::string, std::pair<long, long>, std::less<>> after {};
  long pickups {0};  ///< all pickups of the run
  long resets {0};  ///< all resets of the run
  RunOutput summary {};  ///< make_run_output (relay_pickups / resets)
  /// Semantic checks of the UFLS relay log, at the accepted step of each
  /// event: the meter frequency of the stage [Hz] against its threshold
  /// (pickup: f < thr; reset: f > thr + dropout), a stage tripping twice
  /// and a pickup after the stage's trip.  One line per violation.
  std::vector<std::string> violations {};
  long trips {0};  ///< UFLS stage trips
};

struct RunSpec
{
  bool ufls {true};
  double t_end {30.0};
  /// Added to Load 03's P [p.u.] (the slack G 02 takes it): moves the
  /// operating point, hence the initial state, by about this much.
  double dp_pu {0.0};
  std::optional<double> f_dropout_hz {};  ///< options.relay_f_dropout_hz
  std::optional<bool> reset_band {};  ///< options.relay_reset_band
  /// Pickups / resets counted per stage after this time [s]: past the
  /// spike of the measured frequencies at the trip (angle jump at 1 s,
  /// washout tf = 0.02 s: 2.5 tf later it is down to 8 %).
  double t_settle {1.05};
  bool watch_operated {false};  ///< options.relay_watch_operated
  double root_rearm_tol {DaeOptions {}.root_rearm_tol};
};

Run run_ieee39(const RunSpec& spec)
{
  auto c = load_case("pf2gtopt_ieee39/IEEE_39.net.json",
                     "ieee39_ufls/ieee39_ufls.dyn.json");
  if (!spec.ufls) {
    c.dyn.edac_array.clear();
  }
  c.dyn.options.relay_f_dropout_hz = spec.f_dropout_hz;
  c.dyn.options.relay_reset_band = spec.reset_band;
  c.dyn.options.relay_watch_operated = spec.watch_operated;
  if (spec.dp_pu != 0.0) {
    c.net.demand_array.front().p += spec.dp_pu * c.net.options.sbase();
  }
  std::map<std::string, double, std::less<>> thr_hz;  // stage -> f_hz
  for (const auto& e : c.dyn.edac_array) {
    if (e.f_hz) {
      thr_hz[e.name] = *e.f_hz;
    }
  }
  auto sim = Simulation::build(c.net, c.dyn);
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  SimulationOptions opts;
  opts.t_end = spec.t_end;
  opts.output_dt = 0.01;
  opts.dae.root_rearm_tol = spec.root_rearm_tol;
  // every accepted step: the relay events sit on step ends (located roots)
  std::vector<std::pair<double, std::vector<double>>> steps;
  opts.on_step = [&steps](double t, std::span<const double> z)
  { steps.emplace_back(t, std::vector<double>(z.begin(), z.end())); };
  Run r;
  auto rep = (*sim)->run(opts, r.traj);
  REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
  r.shed_mw = (*sim)->topology().shed_mw();
  r.stages = shed_by_stage((*sim)->topology().events());
  r.max_root_hits =
      rep->root_hits.empty() ? 0 : std::ranges::max(rep->root_hits);
  r.duplicates = std::ranges::fold_left(rep->root_duplicates, 0L, std::plus {});
  std::map<std::string, std::pair<double, std::string>, std::less<>> last;
  r.summary = make_run_output(c.net, **sim, opts, *rep);
  for (const auto& e : (*sim)->topology().events()) {
    if (e.action != "pickup" && e.action != "reset") {
      continue;
    }
    const bool pickup = e.action == "pickup";
    ++(pickup ? r.pickups : r.resets);
    const auto key = std::format("{}/{}", e.device, e.stage);
    if (e.t > spec.t_settle) {
      auto& n = r.after[key];
      ++(pickup ? n.first : n.second);
    }
    if (const auto it = last.find(key); it != last.end()
        && it->second.second != e.action && e.t - it->second.first < 1e-8)
    {
      ++r.event_pairs;
    }
    last[key] = {e.t, std::string {e.action}};
  }
  // the semantic checks (frequency stages only; the meter is named in
  // the event detail, "f(fm_Bus 08) [Hz] < 59.3")
  const double dropout = spec.reset_band.value_or(true)
      ? spec.f_dropout_hz.value_or(k_relay_f_dropout_hz)
      : 0.0;
  std::map<std::string, int, std::less<>> trips;
  for (const auto& e : (*sim)->topology().events()) {
    const auto slash = e.device.find('/');
    const auto name =
        slash == std::string::npos ? e.device : e.device.substr(slash + 1);
    const auto thr = thr_hz.find(name);
    if (thr == thr_hz.end()) {
      continue;
    }
    if (e.action == "trip") {
      ++r.trips;
      if (++trips[name] > 1) {
        r.violations.push_back(std::format("{} trips twice ({} s)", name, e.t));
      }
      continue;
    }
    if (e.action != "pickup" && e.action != "reset") {
      continue;
    }
    if (e.action == "pickup" && trips.contains(name)) {
      r.violations.push_back(
          std::format("{} picks up after its trip ({} s)", name, e.t));
    }
    const auto a = e.detail.find("f(");
    const auto b = e.detail.find(')', a);
    REQUIRE(a != std::string::npos);
    REQUIRE(b != std::string::npos);
    const int k = (*sim)->var_index(e.detail.substr(a + 2, b - a - 2) + ".f");
    REQUIRE(k >= 0);
    const auto it = std::ranges::min_element(
        steps, {}, [&e](const auto& st) { return std::abs(st.first - e.t); });
    REQUIRE(it != steps.end());
    // the crossing is located to the root tolerance: 1e-4 Hz of slack
    const double f = 60.0 * it->second[static_cast<std::size_t>(k)];
    // the first step after the event: a reset taken at another stage's
    // shed sees the meter after the shed's jump (the closest step is the
    // one before it: Load 20 s5 at 3.30014 s, 59.458 Hz there, 59.551 Hz
    // 1e-4 s later)
    const auto nx = std::ranges::find_if(
        steps, [&e](const auto& st) { return st.first > e.t + 1e-12; });
    const double f_next =
        nx == steps.end() ? f : 60.0 * nx->second[static_cast<std::size_t>(k)];
    if (e.action == "pickup" && e.t > spec.t_settle && f >= thr->second + 1e-4)
    {
      r.violations.push_back(
          std::format("{} picks up at {} s with f = {} Hz >= {}",
                      name,
                      e.t,
                      f,
                      thr->second));
    }
    if (e.action == "reset"
        && std::max(f, f_next) <= thr->second + dropout - 1e-4)
    {
      r.violations.push_back(
          std::format("{} resets at {} s with f = {} Hz <= {} + {}",
                      name,
                      e.t,
                      f,
                      thr->second,
                      dropout));
    }
  }
  return r;
}

/// Nadir of G 01's speed after the trip at 1 s [Hz].
FrequencyMetrics g01_metrics(const Run& r)
{
  FrequencyMetricsOptions fo;
  fo.t_event = 1.0;
  const auto f = r.traj.series("G 01.dw");
  std::vector<double> hz(f.size());
  for (std::size_t k = 0; k < f.size(); ++k) {
    hz[k] = 60.0 * (1.0 + f[k]);
  }
  return frequency_metrics("G 01", r.traj.t, hz, fo);
}

}  // namespace

// Nadir history: 59.2257 Hz (load flow at 1e-12), 59.2217 Hz with
// 3ea85e1 (1e-10 for every case), 59.2228 Hz with the 1e-12 target back
// and constant roots for operated stages, 59.2245 Hz (13.06 s, f(30 s)
// 59.6856 Hz) with the root re-arm band.  The differences are the event
// sequence sensitivity of the reset at the threshold (see the
// perturbation test below), not model changes; the bounds below hold
// for all of them.
TEST_CASE("IEEE 39: G 09 trip with UFLS on every load")  // NOLINT
{
  const auto r = run_ieee39({});
  REQUIRE(r.stages.size() >= 2);
  CHECK(r.stages[0].stage == 1);
  CHECK(r.stages[1].stage == 2);
  CHECK(r.stages[0].t_first > 1.3);  // after the 0.3 s delay
  CHECK(r.stages[1].t_first > r.stages[0].t_first);
  // stages 1 and 2: 7 % of the loads whose meter crossed the threshold
  // (at least 80 % of the demand each)
  CHECK(r.stages[0].shed_mw > 0.8 * 0.07 * k_load_mw);
  CHECK(r.stages[1].shed_mw > 0.8 * 0.07 * k_load_mw);
  // the shed covers the 830 MW lost and stops within one stage of it
  CHECK(r.shed_mw > 830.0);
  CHECK(r.shed_mw < 830.0 + (0.07 * k_load_mw));
  FrequencyMetricsOptions fo;
  fo.t_event = 1.0;
  const auto f = r.traj.series("G 01.dw");
  std::vector<double> hz(f.size());
  for (std::size_t k = 0; k < f.size(); ++k) {
    hz[k] = 60.0 * (1.0 + f[k]);
  }
  const auto m = frequency_metrics("G 01", r.traj.t, hz, fo);
  CHECK(m.nadir_hz > 58.9);
  CHECK(m.nadir_hz < 59.3);
  CHECK(hz.back() > m.nadir_hz);  // recovering
  MESSAGE("nadir ",
          m.nadir_hz,
          " Hz at ",
          m.t_nadir,
          " s; shed ",
          r.shed_mw,
          " MW; f(30 s) ",
          hz.back(),
          " Hz");
}

TEST_CASE("IEEE 39: G 09 trip without UFLS keeps falling")  // NOLINT
{
  const auto r = run_ieee39({.ufls = false});
  const auto f = r.traj.series("G 01.dw");
  REQUIRE_FALSE(f.empty());
  CHECK(60.0 * (1.0 + f.back()) < 58.0);
  CHECK(r.shed_mw == doctest::Approx(0.0));
}

// The mode events of the UFLS run: a stage that is tripping or done no
// longer watches its conditions (constant root functions), so the meters
// that keep swinging about the thresholds after the shed no longer stop
// the integrator at every crossing.  With the reset at the threshold
// (relay_f_dropout_hz 0, the case's setting before the reset band) a
// stage whose meter hovers at 59.3 Hz picks up and resets ~10 times
// before it trips, and
// whether a 0.3 s timer runs out depends on the exact crossing times: a
// 1e-10 p.u. perturbation of the initial point moves the nadir 0.7 mHz
// (1.9 mHz before the root re-arm band).  With a 0.02 Hz dropout
// differential (a relay's reset value) the two runs agree within 0.1 mHz
// while the same stages graze their reset; where one more or one less
// does, the nadir is 59.2268 or 59.2277 Hz.
//
// How many times a hovering meter crosses its threshold is not a property
// of the case at dropout 0: the most crossings of one root were 7 to 14
// in builds whose arithmetic differs in the last bits only (the order of
// one sum in the LU or in the network currents), and 8 against 11 for the
// 1e-10 perturbation within one build.  What does not move is checked:
// every pickup ends in a reset or in the trip of its stage, and the same
// 57 stages trip (that no crossing is handled twice: the next test).
TEST_CASE(
    "IEEE 39: UFLS run insensitive to a 1e-10 initial perturbation")  // NOLINT
{
  struct Expect
  {
    double dropout {0.0};
    double nadir_tol {0.0};  ///< [Hz]
    std::optional<long> max_hits {};  ///< crossings of one root
  };
  for (const auto& [dropout, tol, hits] :
       {
           Expect {.dropout = k_relay_f_dropout_hz,
                   .nadir_tol = 1e-4,
                   .max_hits = 4},
           Expect {.dropout = 0.02, .nadir_tol = 1e-4, .max_hits = 4},
           Expect {.dropout = 0.0, .nadir_tol = 5e-3, .max_hits = {}},
       })
  {
    CAPTURE(dropout);
    const auto a = run_ieee39({.f_dropout_hz = dropout});
    const auto b = run_ieee39({.dp_pu = 1e-10, .f_dropout_hz = dropout});
    const auto ma = g01_metrics(a);
    const auto mb = g01_metrics(b);
    MESSAGE("dropout ",
            dropout,
            " Hz: nadir ",
            ma.nadir_hz,
            " vs ",
            mb.nadir_hz,
            " Hz; most crossings of one root ",
            a.max_root_hits,
            " (",
            b.max_root_hits,
            ")");
    CHECK(std::abs(ma.nadir_hz - mb.nadir_hz) < tol);
    if (hits) {
      CHECK(a.max_root_hits <= *hits);
    }
    CHECK(a.trips == k_ufls_trips);
    CHECK(b.trips == k_ufls_trips);
    CHECK(a.pickups - a.resets == a.trips);
    CHECK(b.pickups - b.resets == b.trips);
    CHECK(a.shed_mw == doctest::Approx(b.shed_mw).epsilon(1e-9));
  }
}

// The same crossing reported twice: the root is located on the step's
// interpolant, the restart re-projects and restarts at order 1, and the
// root function comes back across zero by ~1e-10 Hz within ~1e-8 s.
// Without the re-arm band (root_rearm_tol 0) that happens ~36 times in
// this run, and one such pair (pickup, then a spurious reset 2e-11 s
// later) delayed a stage-2 trip by 0.46 s.  With the band: none, and the
// stages that stop watching their conditions once operated
// (relay_watch_operated false, the default) change only the step
// sequence.
TEST_CASE("IEEE 39: no crossing is reported twice")  // NOLINT
{
  // the reset at the threshold (relay_reset_band false): with a dropout
  // band the held root starts a band away from zero and no crossing
  // can come back across it (see the chatter test below)
  const auto old = run_ieee39({.reset_band = false, .root_rearm_tol = 0.0});
  const auto a = run_ieee39({.reset_band = false});
  const auto b = run_ieee39({.reset_band = false, .watch_operated = true});
  const auto ma = g01_metrics(a);
  const auto mb = g01_metrics(b);
  MESSAGE("pickup/reset pairs < 1e-8 s: no band ",
          old.event_pairs,
          ", band ",
          a.event_pairs,
          " (watching operated stages ",
          b.event_pairs,
          "); root hits < 1e-6 s apart: ",
          old.duplicates,
          ", ",
          a.duplicates,
          " (",
          b.duplicates,
          "); nadir ",
          ma.nadir_hz,
          " vs ",
          mb.nadir_hz,
          " Hz; shed ",
          a.shed_mw,
          " vs ",
          b.shed_mw,
          " MW");
  CHECK(old.event_pairs > 0);
  CHECK(a.event_pairs == 0);
  CHECK(b.event_pairs == 0);
  CHECK(a.duplicates < old.duplicates);
  CHECK(a.shed_mw == doctest::Approx(b.shed_mw).epsilon(1e-9));
}

// Chatter of the UFLS stages (cases/ieee39_ufls, Athay H).  With the
// reset at the threshold (relay_reset_band false) the meters hovering at
// 59.5 / 59.3 Hz pick their stages up and reset them over and over
// (~300 pickup / reset events per run); the operating times then hang on
// the exact crossing instants (Load 26 stage 1 moved 3.590 -> 3.892 s
// after a 1e-6 load-model change).  With the default dropout
// (k_relay_f_dropout_hz) a stage resets only when its meter is back
// above f_hz + k_relay_f_dropout_hz.
//
// The relay log is checked on its meaning (Run::violations): every
// pickup has the meter below the threshold, every reset has it above
// threshold + dropout, no stage trips twice, a tripped stage never
// picks up again; and the band run has fewer pickups + resets than the
// band-0 run.  A stage may pick up more than once: the meter recovers
// above f_hz + dropout and falls back.  Measured (1 ms trace of
// fm_Bus XX.f): Load 08 s2 resets at 4.7272 s
// (meter 59.3294 Hz > 59.32) and picks up at 4.7511 s (59.2986 Hz);
// Load 20 s5 at 3.3001 s (59.5471 > 59.52; its own stage 1 shed then) /
// 3.3155 s (59.4969); Load 26 s2 at 4.6691 s (59.3454) / 4.7581 s
// (59.2992); Load 29 s5 at 3.5010 s (59.5199, its stage 1 shed at
// 3.5005 s) / 3.5058 s (59.4957): every re-pickup follows a genuine
// recrossing.
//
// How many such recrossings there are is not checked: Load 29 s5 resets
// 1e-4 Hz from its reset value, so the last bits of the arithmetic decide
// it.  Pickups / resets of four builds that differ in the order of a sum
// (the LU, the network currents) or in the output tolerance: 87 / 30,
// 88 / 31, 91 / 34, 91 / 34 with the default band, 108 / 51, 105 / 48,
// 115 / 58, 108 / 51 with band 0.  The difference is 57 in all eight, the
// stages that trip: each trips once, whatever its recrossings.
TEST_CASE("IEEE 39: UFLS stages do not chatter at pickup")  // NOLINT
{
  const auto def = run_ieee39({});
  const auto old = run_ieee39({.reset_band = false});
  const auto pin = run_ieee39({.f_dropout_hz = 0.0});
  long after_pickups = 0;
  long after_resets = 0;
  for (const auto& [stage, n] : def.after) {
    after_pickups += n.first;
    after_resets += n.second;
  }
  for (const auto& v : def.violations) {
    MESSAGE(v);
  }
  CHECK(def.violations.empty());
  CHECK(def.trips == k_ufls_trips);
  CHECK(old.trips == k_ufls_trips);
  // every pickup ends in a reset or in the trip of its stage
  CHECK(def.pickups - def.resets == def.trips);
  CHECK(old.pickups - old.resets == old.trips);
  MESSAGE("pickup / reset events: default band ",
          def.pickups,
          " / ",
          def.resets,
          " (after 1.05 s ",
          after_pickups,
          " / ",
          after_resets,
          "); band 0 ",
          old.pickups,
          " / ",
          old.resets,
          "; most root hits ",
          def.max_root_hits,
          " vs ",
          old.max_root_hits);
  CHECK(def.pickups + def.resets < old.pickups + old.resets);
  CHECK(after_pickups - after_resets == def.trips);
  // the counters of the run summary (--report)
  CHECK(def.summary.relay_pickups == def.pickups);
  CHECK(def.summary.relay_resets == def.resets);
  CHECK(old.summary.relay_resets == old.resets);
  // the shed is the case's: stages 1, 2 and 5 on all 19 loads
  CHECK(def.shed_mw > 830.0);
  CHECK(def.shed_mw < 830.0 + (0.07 * k_load_mw));
  // band 0 == the old explicit pin, bit for bit
  REQUIRE(old.traj.t.size() == pin.traj.t.size());
  const auto wo = old.traj.series("G 01.dw");
  const auto wp = pin.traj.series("G 01.dw");
  CHECK(std::ranges::equal(old.traj.t, pin.traj.t));
  CHECK(std::ranges::equal(wo, wp));
  CHECK(old.pickups == pin.pickups);
  CHECK(old.resets == pin.resets);
}
