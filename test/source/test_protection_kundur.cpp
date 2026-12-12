// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * Protections and switching, small end-to-end tier on Kundur's two-area
 * system (cases/kundur_k2a, cases/kundur_edac):
 *
 *  - trip of G1 (700 MW): the frequency falls, a RoCoF stage and the
 *    first frequency stage shed load and the frequency settles higher
 *    and with a shallower nadir than without the EDAC; shed amounts,
 *    stage times and the threshold at pickup are checked, and the
 *    measured-frequency spike at the trip is ridden out by the delay;
 *  - islanding: opening both L7-8 circuits splits the system into the
 *    two areas, each with two machines, and both keep simulating; then
 *    tripping G1 and G2 leaves area 1 without a source: frozen at 0 V
 *    and flagged, its load reported lost, area 2 unaffected.
 */
#include <algorithm>
#include <cmath>
#include <functional>
#include <string>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt_stability/simulation.hpp>

#include "error_of.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::load_case;

namespace
{

struct Nadir
{
  double f {1e9};
  double t {0.0};
};

Nadir nadir(const Trajectory& tr, const std::string& col)
{
  const auto f = tr.series(col);
  Nadir n;
  for (std::size_t k = 0; k < f.size(); ++k) {
    if (f[k] < n.f) {
      n.f = f[k];
      n.t = tr.t[k];
    }
  }
  return n;
}

}  // namespace

namespace
{

/// Time of the last `action` of `device` at or before t_max (−1 if none).
double last_event(const std::vector<SwitchingEvent>& log,
                  const std::string& device,
                  const std::string& action,
                  double t_max = 1e9)
{
  double t = -1.0;
  for (const auto& e : log) {
    if (e.device == device && e.action == action && e.t <= t_max) {
      t = e.t;
    }
  }
  return t;
}

double shed_of(const std::vector<SwitchingEvent>& log,
               const std::string& device)
{
  double mw = 0.0;
  for (const auto& e : log) {
    if (e.device == device && e.action == "shed_load") {
      mw += e.amount_mw;
    }
  }
  return mw;
}

}  // namespace

TEST_CASE(
    "Kundur: G1 trip, EDAC sheds load and the frequency recovers")  // NOLINT
{
  auto c = load_case("kundur_k2a/k2a.json", "kundur_edac/k2a_edac.dyn.json");
  REQUIRE(c.dyn.edac_array.size() == 8);  // merged from edac.json
  auto sim = Simulation::build(c.net, c.dyn);
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  SimulationOptions opts;
  opts.t_end = 20.0;
  opts.output_dt = 0.01;
  Trajectory traj;
  auto rep = (*sim)->run(opts, traj);
  REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
  // root hits < 1e-6 s apart: at most the 15 of the run without the
  // re-arm band (limiters that clamp and release at once; the band
  // never masks a root its device just redefined)
  CHECK(std::ranges::fold_left(rep->root_duplicates, 0L, std::plus {}) <= 15);

  // the meters read the shared bus-frequency washouts (one per bus and
  // tf); no meter integrates an angle of its own
  int shared = 0;
  for (const auto& d : (*sim)->problem().devices()) {
    shared += d->model() == "bus_frequency" ? 1 : 0;
  }
  CHECK(shared >= 2);  // B7 and B9
  CHECK((*sim)->var_index("fm_B7.x") < 0);
  CHECK((*sim)->var_index("fm_B7.f") >= 0);

  const auto& topo = (*sim)->topology();
  const auto& log = topo.events();
  // the trip
  REQUIRE_FALSE(log.empty());
  CHECK(log.front().action == "trip_generator");
  CHECK(log.front().t == doctest::Approx(1.0));
  CHECK(log.front().amount_mw == doctest::Approx(700.0).epsilon(0.02));

  // the angle jump at B7 makes its measured frequency spike below every
  // threshold at 1.0 s; the 0.1 s delay rides it out: stage 1 picks up
  // at the trip and resets within the delay, without a trip
  CHECK(last_event(log, "edac/EDAC_L1_s1", "pickup", 1.0)
        == doctest::Approx(1.0));
  const double t_reset = last_event(log, "edac/EDAC_L1_s1", "reset", 1.1);
  CHECK(t_reset > 1.0);
  CHECK(t_reset < 1.1);

  // the RoCoF stage of L1 (f < 49.5 Hz and df/dt < −0.6 Hz/s) operates
  // first, stage 1 (49.3 Hz) of both loads later; each at pickup +
  // 0.1 s delay + 0.08 s breaker, shedding 5 % of the initial load
  const double l1 = 967.0;
  const double l2 = 1767.0;
  struct Expect
  {
    std::string device;
    double mw;
  };
  for (const auto& [dev, mw] :
       {Expect {.device = "edac/EDAC_L1_grad", .mw = 0.05 * l1},
        Expect {.device = "edac/EDAC_L1_s1", .mw = 0.05 * l1},
        Expect {.device = "edac/EDAC_L2_s1", .mw = 0.05 * l2}})
  {
    CAPTURE(dev);
    const double t_op = last_event(log, dev, "operate");
    REQUIRE(t_op > 1.1);
    const double t_pick = last_event(log, dev, "pickup", t_op);
    CHECK(t_op - t_pick == doctest::Approx(0.18).epsilon(1e-9));
    CHECK(last_event(log, dev, "trip") - t_pick
          == doctest::Approx(0.1).epsilon(1e-9));
    CHECK(shed_of(log, dev) == doctest::Approx(mw).epsilon(1e-9));
    // the measured frequency at the pickup instant is the threshold
    // (interpolated trajectory, output step 0.01 s)
    const bool l1_dev = dev.contains("_L1_");
    const int col = traj.column(l1_dev ? "fm_B7.f" : "fm_B9.f");
    REQUIRE(col >= 0);
    if (!dev.contains("grad")) {
      CHECK(50.0 * traj.at(col, t_pick) == doctest::Approx(49.3).epsilon(2e-4));
    }
  }
  CHECK(last_event(log, "edac/EDAC_L1_grad", "operate") < 2.0);
  // stages 2 and 3 never operate, nor the RoCoF stage of L2 (B9 is far
  // from the trip: its df/dt stays above −0.6 Hz/s below 49.5 Hz)
  CHECK(topo.shed_mw() == doctest::Approx((0.1 * l1) + (0.05 * l2)));

  // nadir after the trip (past the spike) and recovery
  const auto n9 = nadir(traj, "fm_B9.f");
  CHECK(n9.t > 2.0);
  CHECK(50.0 * n9.f > 49.25);
  CHECK(50.0 * traj.series("fm_B9.f").back() > 49.5);
  MESSAGE("B9 nadir ",
          50.0 * n9.f,
          " Hz at ",
          n9.t,
          " s; shed ",
          topo.shed_mw(),
          " MW; final ",
          50.0 * traj.series("fm_B9.f").back(),
          " Hz");
}

TEST_CASE("Kundur: without the EDAC the frequency settles lower")  // NOLINT
{
  auto c = load_case("kundur_k2a/k2a.json", "kundur_edac/k2a_edac.dyn.json");
  c.dyn.edac_array.clear();
  auto sim = Simulation::build(c.net, c.dyn);
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  SimulationOptions opts;
  opts.t_end = 20.0;
  opts.output_dt = 0.01;
  Trajectory traj;
  auto rep = (*sim)->run(opts, traj);
  REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
  const auto n9 = nadir(traj, "fm_B9.f");
  CHECK(50.0 * n9.f < 49.25);  // deeper than with the EDAC
  // governor droop alone: 700 MW on 5 % droop of the three units left
  CHECK(50.0 * traj.series("fm_B9.f").back() < 49.45);
  CHECK((*sim)->topology().shed_mw() == doctest::Approx(0.0));
}

TEST_CASE("Kundur: islanding into two live areas, then a dead one")  // NOLINT
{
  auto c = load_case("kundur_k2a/k2a.json", "kundur_k2a/k2a.dyn.json");
  c.dyn.event_array = {
      {.uid = 1,
       .name = "open_78a",
       .time = 1.0,
       .type = "line_trip",
       .line = 3},
      {.uid = 2,
       .name = "open_78b",
       .time = 1.0,
       .type = "line_trip",
       .line = 4},
      {.uid = 3,
       .name = "trip_G1",
       .time = 3.0,
       .type = "generator_trip",
       .generator = 1},
      {.uid = 4,
       .name = "trip_G2",
       .time = 3.0,
       .type = "generator_trip",
       .generator = 2},
  };
  auto sim = Simulation::build(c.net, c.dyn);
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  SimulationOptions opts;
  opts.t_end = 6.0;
  Trajectory traj;
  auto rep = (*sim)->run(opts, traj);
  REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
  const auto& topo = (*sim)->topology();
  const auto& log = topo.events();

  // at 1.0 s: two energised islands, each with two machines; area 1
  // (1400 MW, load 967 MW) has a surplus, area 2 a deficit
  int live_at_split = 0;
  for (const auto& e : log) {
    if (e.t == doctest::Approx(1.0) && e.action == "island") {
      ++live_at_split;
      CHECK(e.detail.contains("2 sources"));
    }
  }
  CHECK(live_at_split == 2);
  // both areas kept simulating between 1 s and 3 s: their speeds part
  const auto w1 = traj.series("G1.dw");
  const auto w3 = traj.series("G3.dw");
  const auto k = static_cast<std::size_t>(290);  // t = 2.9 s
  REQUIRE(w1.size() > k);
  CHECK(w1[k] > 0.0);  // surplus area accelerates
  CHECK(w3[k] < 0.0);  // deficit area decelerates

  // at 3.0 s area 1 loses its machines: frozen at 0 V, flagged, L1 lost
  CHECK_FALSE(topo.bus_energised(6));  // B7
  CHECK(topo.bus_energised(8));  // B9
  CHECK(traj.vmag("B7").back() == doctest::Approx(0.0));
  CHECK(traj.vmag("B9").back() > 0.5);
  CHECK(topo.lost_mw() == doctest::Approx(967.0));
  bool flagged = false;
  for (const auto& e : log) {
    flagged = flagged || (e.action == "island_deenergised" && e.t > 2.9);
  }
  CHECK(flagged);
}
