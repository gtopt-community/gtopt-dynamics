// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * WECC 240 (cases/psid_wecc240): the load flow converges (it needs the
 * vector-group-shift starting point and the scheduled Q of non-PV
 * units), the case validates and initialises at a steady state, also
 * with the HYGOV and IEEEST of the dyr (wecc240_full.dyn.json).
 */
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <format>
#include <functional>
#include <map>
#include <string>
#include <utility>

#include <doctest/doctest.h>
#include <gtopt_stability/simulation.hpp>

#include "error_of.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::load_case;

TEST_CASE("WECC 240: load flow converges and the case initialises")  // NOLINT
{
  const auto c = load_case("psid_wecc240/wecc240.net.json",
                           "psid_wecc240/wecc240.dyn.json");
  const auto lf = solve_load_flow(c.net);
  REQUIRE_MESSAGE(lf.has_value(), gtopt::stab::test::error_of(lf));
  CHECK(lf->iterations > 0);
  CHECK(lf->iterations < 30);
  CHECK(lf->v.size() == c.net.bus_array.size());
  const auto r = validate_case(c.net, c.dyn);
  CHECK_MESSAGE(r.ok(), error_text(r));
  auto sim = Simulation::build(c.net, c.dyn);
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  CHECK((*sim)->init_residual() < 1e-8);
}

TEST_CASE(
    "WECC 240 with its HYGOV and IEEEST: validates, flat start")  // NOLINT
{
  // the dyr's 25 HYGOV and 10 IEEEST on top of the GENROU/SEXS/TGOV1 set,
  // GENCLS for the units ANDES models as classical, swing "power" (the
  // set of the ANDES comparison in the README)
  const auto c = load_case("psid_wecc240/wecc240.net.json",
                           "psid_wecc240/wecc240_full.dyn.json");
  CHECK(c.dyn.hygov_array.size() == 25);
  CHECK(c.dyn.ieeest_array.size() == 10);
  const auto r = validate_case(c.net, c.dyn);
  CHECK_MESSAGE(r.ok(), error_text(r));
  auto sim = Simulation::build(c.net, c.dyn);
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  CHECK((*sim)->init_residual() < 1e-8);
  SimulationOptions opts;
  opts.t_end = 2.0;
  opts.output_dt = 0.5;
  Trajectory traj;
  auto rep = (*sim)->run(opts, traj);
  REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
  double drift = 0.0;
  for (const auto& zs : traj.z) {
    for (std::size_t i = 0; i < zs.size(); ++i) {
      drift = std::max(drift, std::abs(zs[i] - traj.z.front()[i]));
    }
  }
  CHECK(drift < 1e-6);
}

namespace
{

struct WeccUfls
{
  double shed_mw {0.0};
  long duplicates {0};  ///< root hits < 1e-6 s apart
  long event_pairs {0};  ///< pickup + reset of one stage < 1e-8 s apart
  long pickups {0};
  long trips {0};
  int mode_events {0};
};

WeccUfls run_wecc_ufls(double root_rearm_tol)
{
  const auto c = load_case("psid_wecc240/wecc240.net.json",
                           "psid_wecc240/wecc240_ufls.dyn.json");
  auto sim = Simulation::build(c.net, c.dyn);
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  SimulationOptions opts;
  opts.t_end = 10.0;
  opts.output_dt = 0.05;
  opts.dae.root_rearm_tol = root_rearm_tol;
  Trajectory traj;
  auto rep = (*sim)->run(opts, traj);
  REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
  WeccUfls r;
  r.shed_mw = (*sim)->topology().shed_mw();
  r.duplicates = std::ranges::fold_left(rep->root_duplicates, 0L, std::plus {});
  r.mode_events = rep->mode_events;
  std::map<std::string, std::pair<double, std::string>, std::less<>> last;
  for (const auto& e : (*sim)->topology().events()) {
    r.pickups += e.action == "pickup" ? 1 : 0;
    r.trips += e.action == "trip" ? 1 : 0;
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

}  // namespace

TEST_CASE("WECC 240 UFLS: the re-arm band on a large case")  // NOLINT
{
  // a double unit trip (13.4 GW) and four UFLS stages on the ten
  // largest demands (cases/psid_wecc240/make_ufls.py)
  const auto band = run_wecc_ufls(DaeOptions {}.root_rearm_tol);
  const auto none = run_wecc_ufls(0.0);
  MESSAGE(std::format(
      "WECC 240 UFLS band: shed {:.1f} MW, pickups {}, trips {}, "
      "duplicates {}, pairs {}, mode events {}; none: shed {:.1f} MW, "
      "pickups {}, trips {}, duplicates {}, pairs {}, mode events {}",
      band.shed_mw,
      band.pickups,
      band.trips,
      band.duplicates,
      band.event_pairs,
      band.mode_events,
      none.shed_mw,
      none.pickups,
      none.trips,
      none.duplicates,
      none.event_pairs,
      none.mode_events));
  CHECK(band.pickups > 0);  // the relays are exercised
  CHECK(band.shed_mw > 0.0);
  // no crossing handled twice with opposite verdicts
  CHECK(band.event_pairs == 0);
  CHECK(band.duplicates <= none.duplicates);
}
