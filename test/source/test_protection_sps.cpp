// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * Special protection schemes (special_protection_array +
 * scheme_condition_array + scheme_action_array, docs/protections.md
 * §3c), on the Kundur two-area case (cases/kundur_k2a; area 1 exports
 * ~400 MW to area 2 over L7-8-1 / L7-8-2):
 *
 *  - EDAG armed by a line opening AND a flow condition: the opening of
 *    L7-8-1 with |P| on L7-8-2 above 250 MW trips G1 after the channel
 *    and breaker times, and sheds 10 % of L2 later (two actions, two
 *    arrival times); the scheme acts once;
 *  - arming on the pre-disturbance point: an arm threshold above the
 *    initial flow keeps the scheme out ("disarmed"); "continuous"
 *    arming lost before the trigger prevents the action, "initial"
 *    arming does not;
 *  - OR of AND-groups and one_shot; the bus-angle-difference condition;
 *  - reclose blocking: a scheduled line_close of the opened circuit is
 *    refused ("close_blocked");
 *  - EDAG / ERAG records, now built by the same condition / action code,
 *    give the same times as the equivalent scheme;
 *  - the side-car JSON and the validator rules.
 */
#include <memory>
#include <string>
#include <string_view>

#include <doctest/doctest.h>
#include <gtopt_stability/simulation.hpp>
#include <gtopt_stability/validate_case.hpp>

#include "error_of.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::load_case;
using gtopt::stab::test::LoadedCase;

namespace
{

/// Kundur with only the trip of L7-8-1 (uid 3) at 1.0 s.
LoadedCase sps_kundur()
{
  auto c = load_case("kundur_k2a/k2a.json", "kundur_k2a/k2a.dyn.json");
  c.dyn.event_array = {
      Event {.uid = 1,
             .name = "trip_L7-8-1",
             .time = 1.0,
             .type = "line_trip",
             .line = 3},
  };
  return c;
}

/// The EDAG of the case study: open(L7-8-1) AND |P|(L7-8-2) > 250 MW
/// -> trip G1 (channel 0.05 s, breaker 0.05 s) and shed 10 % of L2
/// 0.1 s later; armed when |P|(L7-8-2) > arm_mw before the disturbance.
void sps_add_edag(LoadedCase& c, double arm_mw, std::string_view arm_mode)
{
  c.dyn.special_protection_array.push_back(SpecialProtection {
      .uid = 1,
      .name = "sps_tie",
      .arm_mode = std::string {arm_mode},
      .channel_time = 0.05,
      .breaker_time = 0.05,
  });
  c.dyn.scheme_condition_array = {
      SchemeCondition {.uid = 1,
                       .name = "L7-8-1 open",
                       .scheme = 1,
                       .kind = "line_open",
                       .line = 3},
      SchemeCondition {.uid = 2,
                       .name = "L7-8-2 overload",
                       .scheme = 1,
                       .kind = "line_flow",
                       .line = 4,
                       .value = 250.0},
      SchemeCondition {.uid = 3,
                       .name = "armed by the tie flow",
                       .scheme = 1,
                       .role = "arm",
                       .kind = "line_flow",
                       .line = 4,
                       .value = arm_mw},
  };
  c.dyn.scheme_action_array = {
      SchemeAction {.uid = 1,
                    .name = "EDAG G1",
                    .scheme = 1,
                    .kind = "trip_generator",
                    .elements = {1}},
      SchemeAction {.uid = 2,
                    .name = "EDAC L2",
                    .scheme = 1,
                    .kind = "shed_load",
                    .elements = {2},
                    .fraction = 0.1,
                    .delay = 0.1},
  };
}

std::unique_ptr<Simulation> sps_run(const LoadedCase& c, double t_end)
{
  const auto v = validate_case(c.net, c.dyn);
  REQUIRE_MESSAGE(v.ok(), "validator");
  auto sim = Simulation::build(c.net, c.dyn);
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  SimulationOptions opts;
  opts.t_end = t_end;
  Trajectory traj;
  auto rep = (*sim)->run(opts, traj);
  REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
  return std::move(*sim);
}

double sps_time(const Simulation& sim,
                std::string_view device,
                std::string_view action,
                int nth = 1)
{
  int seen = 0;
  for (const auto& e : sim.topology().events()) {
    if (e.device == device && e.action == action && ++seen == nth) {
      return e.t;
    }
  }
  return -1.0;
}

int sps_count(const Simulation& sim,
              std::string_view device,
              std::string_view action)
{
  int n = 0;
  for (const auto& e : sim.topology().events()) {
    if (e.device == device && e.action == action) {
      ++n;
    }
  }
  return n;
}

}  // namespace

TEST_CASE("SPS: EDAG armed by a line opening and a flow condition")  // NOLINT
{
  auto c = sps_kundur();
  sps_add_edag(c, 50.0, "initial");
  const auto sim = sps_run(c, 1.5);
  CHECK(sps_time(*sim, "sps_tie", "armed") == doctest::Approx(0.0));
  // both conditions hold at the switching instant (the flow jumps
  // onto L7-8-2): pickup and trip at 1.0 s (delay 0)
  CHECK(sps_time(*sim, "sps_tie", "pickup") == doctest::Approx(1.0));
  CHECK(sps_time(*sim, "sps_tie", "trip") == doctest::Approx(1.0));
  // G1: channel 0.05 + breaker 0.05; L2: + its own 0.1 s
  CHECK(sps_time(*sim, "sps_tie", "trip_generator")
        == doctest::Approx(1.1).epsilon(1e-9));
  CHECK(sps_time(*sim, "sps_tie", "shed_load")
        == doctest::Approx(1.2).epsilon(1e-9));
  CHECK(sps_count(*sim, "sps_tie", "operate") == 2);  // two arrivals
  CHECK(sps_count(*sim, "sps_tie", "trip") == 1);  // acts once
  CHECK_FALSE(sim->topology().generator_connected(0));
  CHECK(sim->topology().demand_scale(1) == doctest::Approx(0.9));
}

TEST_CASE("SPS: arming on the operating point")  // NOLINT
{
  SUBCASE("an arm threshold above the initial flow: disarmed")
  {
    auto c = sps_kundur();
    sps_add_edag(c, 5000.0, "initial");
    const auto sim = sps_run(c, 1.3);
    CHECK(sps_time(*sim, "sps_tie", "disarmed") == doctest::Approx(0.0));
    CHECK(sps_time(*sim, "sps_tie", "pickup") < 0.0);
    CHECK(sim->topology().generator_connected(0));
  }
  SUBCASE("continuous arming lost before the trigger: no action")
  {
    // arm: L8-9-1 (uid 5) in service; it opens at 0.5 s, the trigger
    // comes at 1.0 s
    for (const char* mode : {"continuous", "initial"}) {
      CAPTURE(mode);
      auto c = sps_kundur();
      c.dyn.event_array.insert(c.dyn.event_array.begin(),
                               Event {.uid = 2,
                                      .name = "trip_L8-9-1",
                                      .time = 0.5,
                                      .type = "line_trip",
                                      .line = 5});
      sps_add_edag(c, 50.0, mode);
      c.dyn.scheme_condition_array[2] = SchemeCondition {
          .uid = 3,
          .name = "armed while L8-9-1 is in",
          .scheme = 1,
          .role = "arm",
          .kind = "line_closed",
          .line = 5,
      };
      const auto sim = sps_run(c, 1.3);
      const bool continuous = std::string_view {mode} == "continuous";
      // initial: armed at t = 0 and acts; continuous: the third
      // condition of the group fails from 0.5 s on
      CHECK((sps_time(*sim, "sps_tie", "trip_generator") > 0.0) == !continuous);
      CHECK(sim->topology().generator_connected(0) == continuous);
    }
  }
}

TEST_CASE("SPS: OR of AND-groups, one shot, bus angle difference")  // NOLINT
{
  auto c = sps_kundur();
  c.dyn.special_protection_array.push_back(SpecialProtection {
      .uid = 7,
      .name = "sps_or",
      .delay = 0.02,
  });
  // group 1 never holds (L5-6 never opens); group 2: θ(B7) − θ(B9)
  // above 1 deg (area 1 exports: holds from t = 0) AND the opening of
  // L7-8-1; group 3: the same opening alone (also trips at 1.0 s, but
  // the scheme acts once)
  c.dyn.scheme_condition_array = {
      SchemeCondition {.uid = 1,
                       .name = "L5-6 open",
                       .scheme = 7,
                       .group = 1,
                       .kind = "line_open",
                       .line = 1},
      SchemeCondition {.uid = 2,
                       .name = "angle 7-9",
                       .scheme = 7,
                       .group = 2,
                       .kind = "angle_difference",
                       .bus = 7,
                       .bus_b = 9,
                       .value = 1.0},
      SchemeCondition {.uid = 3,
                       .name = "L7-8-1 open (2)",
                       .scheme = 7,
                       .group = 2,
                       .kind = "line_open",
                       .line = 3},
      SchemeCondition {.uid = 4,
                       .name = "L7-8-1 open (3)",
                       .scheme = 7,
                       .group = 3,
                       .kind = "line_open",
                       .line = 3},
  };
  c.dyn.scheme_action_array = {
      SchemeAction {.uid = 1,
                    .name = "ERAG G2",
                    .scheme = 7,
                    .kind = "reduce_generation",
                    .elements = {2},
                    .fraction = 0.5},
  };
  const auto sim = sps_run(c, 1.3);
  CHECK(sps_count(*sim, "sps_or", "trip") == 1);
  CHECK(sps_time(*sim, "sps_or", "trip") == doctest::Approx(1.02));
  CHECK(sps_count(*sim, "sps_or", "reduce_generation") == 1);
  // the reduction removed half of G2's mechanical power (~700 MW)
  for (const auto& e : sim->topology().events()) {
    if (e.device == "sps_or" && e.action == "reduce_generation") {
      CHECK(e.amount_mw > 300.0);
      CHECK(e.amount_mw < 400.0);
    }
  }
}

TEST_CASE("SPS: reclose blocking refuses a later close")  // NOLINT
{
  auto c = sps_kundur();
  c.dyn.event_array.push_back(Event {.uid = 2,
                                     .name = "reclose_L7-8-1",
                                     .time = 1.4,
                                     .type = "line_close",
                                     .line = 3});
  c.dyn.special_protection_array.push_back(SpecialProtection {
      .uid = 1,
      .name = "sps_block",
      .channel_time = 0.03,
  });
  c.dyn.scheme_condition_array = {
      SchemeCondition {.uid = 1,
                       .name = "L7-8-1 open",
                       .scheme = 1,
                       .kind = "line_open",
                       .line = 3},
  };
  c.dyn.scheme_action_array = {
      SchemeAction {.uid = 1,
                    .name = "block L7-8-1",
                    .scheme = 1,
                    .kind = "block_reclose",
                    .elements = {3}},
  };
  const auto sim = sps_run(c, 1.6);
  CHECK(sps_time(*sim, "sps_block", "block_reclose")
        == doctest::Approx(1.03).epsilon(1e-9));
  CHECK(sps_time(*sim, "reclose_L7-8-1", "close_blocked")
        == doctest::Approx(1.4));
  CHECK(sim->topology().close_blocked(2));  // branch index of uid 3
  CHECK(sps_time(*sim, "reclose_L7-8-1", "close_branch") < 0.0);

  SUBCASE("without the scheme the circuit recloses")
  {
    auto free = sps_kundur();
    free.dyn.event_array = c.dyn.event_array;
    const auto s2 = sps_run(free, 1.6);
    CHECK(sps_time(*s2, "reclose_L7-8-1", "close_branch")
          == doctest::Approx(1.4));
  }
}

TEST_CASE("EDAG records and the equivalent scheme act at the same time")
// NOLINT
{
  SUBCASE("line_open trigger, trip")
  {
    auto a = sps_kundur();
    a.dyn.edag_array.push_back(Edag {
        .uid = 1,
        .name = "edag_G1",
        .trigger = "line_open",
        .line = 3,
        .delay = 0.05,
        .breaker_time = 0.08,
        .generators = {1},
    });
    auto b = sps_kundur();
    b.dyn.special_protection_array.push_back(SpecialProtection {
        .uid = 1,
        .name = "edag_G1",
        .delay = 0.05,
        .breaker_time = 0.08,
    });
    b.dyn.scheme_condition_array = {SchemeCondition {
        .uid = 1,
        .name = "c",
        .scheme = 1,
        .kind = "line_open",
        .line = 3,
    }};
    b.dyn.scheme_action_array = {SchemeAction {
        .uid = 1,
        .name = "a",
        .scheme = 1,
        .kind = "trip_generator",
        .elements = {1},
    }};
    const auto sa = sps_run(a, 1.4);
    const auto sb = sps_run(b, 1.4);
    const double ta = sps_time(*sa, "edag_G1", "trip_generator");
    CHECK(ta == doctest::Approx(1.13).epsilon(1e-9));
    CHECK(sps_time(*sb, "edag_G1", "trip_generator") == doctest::Approx(ta));
    CHECK(sps_time(*sa, "edag_G1", "pickup")
          == doctest::Approx(sps_time(*sb, "edag_G1", "pickup")));
  }
  SUBCASE("line_flow trigger on the remaining circuit, ERAG")
  {
    auto a = sps_kundur();
    a.dyn.edag_array.push_back(Edag {
        .uid = 1,
        .name = "erag_G2",
        .mode = "reduce",
        .trigger = "line_flow",
        .line = 4,
        .p_mw = 250.0,
        .generators = {2},
        .fraction = 0.3,
    });
    const auto sa = sps_run(a, 1.3);
    // |P| of L7-8-2 doubles at the trip: above 250 MW at once
    CHECK(sps_time(*sa, "erag_G2", "pickup") == doctest::Approx(1.0));
    CHECK(sps_time(*sa, "erag_G2", "reduce_generation")
          == doctest::Approx(1.0));
  }
}

TEST_CASE("SPS: side-car JSON and validator rules")  // NOLINT
{
  auto c = sps_kundur();
  const std::string side = R"({
    "special_protection_array": [
      {"uid": 1, "name": "sps", "arm_mode": "sometimes",
       "channel_time": -0.1}
    ],
    "scheme_condition_array": [
      {"uid": 1, "name": "c1", "scheme": 1, "kind": "line_flow",
       "line": 4, "bus": 9},
      {"uid": 2, "name": "c2", "scheme": 2, "kind": "frequency",
       "value": 50.5},
      {"uid": 3, "name": "c3", "scheme": 1, "kind": "angle_difference",
       "bus": 7, "value": 30.0, "group": 0},
      {"uid": 4, "name": "c4", "scheme": 1, "kind": "pressure",
       "value": 1.0}
    ],
    "scheme_action_array": [
      {"uid": 1, "name": "a1", "scheme": 1, "kind": "trip_generator",
       "elements": [99]},
      {"uid": 2, "name": "a2", "scheme": 1, "kind": "teleport",
       "elements": [1]},
      {"uid": 3, "name": "a3", "scheme": 1, "kind": "shed_load",
       "elements": [2], "fraction": 1.5}
    ]
  })";
  auto dyn = parse_dynamic_system(side);
  REQUIRE_MESSAGE(dyn.has_value(), gtopt::stab::test::error_of(dyn));
  REQUIRE(dyn->special_protection_array.size() == 1);
  REQUIRE(dyn->scheme_condition_array.size() == 4);
  REQUIRE(dyn->scheme_action_array.size() == 3);
  CHECK(dyn->scheme_condition_array[2].group.value_or(-1) == 0);
  c.dyn.special_protection_array = dyn->special_protection_array;
  c.dyn.scheme_condition_array = dyn->scheme_condition_array;
  c.dyn.scheme_action_array = dyn->scheme_action_array;
  const auto r = validate_case(c.net, c.dyn);
  CHECK_FALSE(r.ok());
  CHECK(count_rule(r, "enum.protection") == 3);  // arm_mode, 2 kinds
  CHECK(count_rule(r, "ref.special_protection") == 1);  // scheme 2
  CHECK(count_rule(r, "protection.relay_end") == 1);  // bus 9 of L7-8
  CHECK(count_rule(r, "event.missing_ref") >= 3);  // value, bus, bus_b
  CHECK(count_rule(r, "range.protection") >= 3);  // channel, group, 1.5
  CHECK(count_rule(r, "ref.generator") == 1);
  // the build refuses it too
  CHECK_FALSE(Simulation::build(c.net, c.dyn).has_value());
}

TEST_CASE("SPS: the cases/kundur_sps reference case")  // NOLINT
{
  // the scheme in a protection library (sps.json) through the side-car
  auto c = load_case("kundur_k2a/k2a.json", "kundur_sps/k2a_sps.dyn.json");
  REQUIRE(c.dyn.special_protection_array.size() == 1);
  REQUIRE(c.dyn.scheme_condition_array.size() == 5);
  REQUIRE(c.dyn.scheme_action_array.size() == 3);
  const auto sim = sps_run(c, 2.0);
  CHECK(sps_time(*sim, "sps_tie", "armed") == doctest::Approx(0.0));
  CHECK(sps_time(*sim, "sps_tie", "trip") == doctest::Approx(1.0));
  CHECK(sps_time(*sim, "sps_tie", "trip_generator")
        == doctest::Approx(1.1).epsilon(1e-9));
  CHECK(sps_time(*sim, "sps_tie", "block_reclose")
        == doctest::Approx(1.1).epsilon(1e-9));
  CHECK(sps_time(*sim, "sps_tie", "shed_load")
        == doctest::Approx(1.2).epsilon(1e-9));
  CHECK(sps_time(*sim, "reclose_L7-8-1", "close_blocked")
        == doctest::Approx(1.6));
  CHECK(sps_count(*sim, "sps_tie", "trip") == 1);
}
