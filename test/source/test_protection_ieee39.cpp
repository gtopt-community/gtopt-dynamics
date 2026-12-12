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
#include <string>

#include <doctest/doctest.h>
#include <gtopt_stability/frequency_metrics.hpp>
#include <gtopt_stability/simulation.hpp>

#include "error_of.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::load_case;

namespace
{

constexpr double k_load_mw = 6097.1;  // total demand of the case [MW]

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
};

struct RunSpec
{
  bool ufls {true};
  double t_end {30.0};
  /// Added to Load 03's P [p.u.] (the slack G 01 takes it): moves the
  /// operating point, hence the initial state, by about this much.
  double dp_pu {0.0};
  std::optional<double> f_dropout_hz {};  ///< options.relay_f_dropout_hz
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
  c.dyn.options.relay_watch_operated = spec.watch_operated;
  if (spec.dp_pu != 0.0) {
    c.net.demand_array.front().p += spec.dp_pu * c.net.options.sbase();
  }
  auto sim = Simulation::build(c.net, c.dyn);
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  SimulationOptions opts;
  opts.t_end = spec.t_end;
  opts.output_dt = 0.01;
  opts.dae.root_rearm_tol = spec.root_rearm_tol;
  Run r;
  auto rep = (*sim)->run(opts, r.traj);
  REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
  r.shed_mw = (*sim)->topology().shed_mw();
  r.stages = shed_by_stage((*sim)->topology().events());
  r.max_root_hits =
      rep->root_hits.empty() ? 0 : std::ranges::max(rep->root_hits);
  r.duplicates = std::ranges::fold_left(rep->root_duplicates, 0L, std::plus {});
  std::map<std::string, std::pair<double, std::string>, std::less<>> last;
  for (const auto& e : (*sim)->topology().events()) {
    if (e.action != "pickup" && e.action != "reset") {
      continue;
    }
    const auto key = std::format("{}/{}", e.device, e.stage);
    if (const auto it = last.find(key); it != last.end()
        && it->second.second != e.action && e.t - it->second.first < 1e-8)
    {
      ++r.event_pairs;
    }
    last[key] = {e.t, std::string {e.action}};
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
// (Li et al.'s semantics, relay_f_dropout_hz 0) a stage whose meter
// hovers at 59.3 Hz picks up and resets ~10 times before it trips, and
// whether a 0.3 s timer runs out depends on the exact crossing times: a
// 1e-10 p.u. perturbation of the initial point moves the nadir 0.7 mHz
// (1.9 mHz before the root re-arm band).  With a 0.02 Hz dropout
// differential (a relay's reset value) the nadir agrees within 0.1 mHz.
TEST_CASE(
    "IEEE 39: UFLS run insensitive to a 1e-10 initial perturbation")  // NOLINT
{
  struct Expect
  {
    double dropout;
    double nadir_tol;  ///< [Hz]
    long max_hits;
  };
  for (const auto& [dropout, tol, hits] :
       {
           Expect {.dropout = 0.02, .nadir_tol = 1e-4, .max_hits = 4},
           Expect {.dropout = 0.0, .nadir_tol = 5e-3, .max_hits = 12},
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
    CHECK(a.max_root_hits <= hits);
    if (dropout > 0.0) {
      CHECK(a.shed_mw == doctest::Approx(b.shed_mw).epsilon(1e-9));
    }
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
  const auto old = run_ieee39({.root_rearm_tol = 0.0});
  const auto a = run_ieee39({});
  const auto b = run_ieee39({.watch_operated = true});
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
