// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * Reduced -> full network projection.
 *
 * Unit tier: the map JSON, the allocation rule (share / base / equal,
 * independent of the entry order), commitment, the controllable PST
 * rule (solved angle, never 0 by default) and every map error, on a
 * 5-bus network reduced to 3.  e2e tier: project, solve and report on
 * that network (corridor sums = member flows, injection balance 0).
 * Literature tier: IEEE 39 (cases/pf2gtopt_ieee39) reduced to 18 buses
 * with gtopt_reduce_network (cases/ieee39_reduced_projection): three
 * operating points against the independent numpy reference
 * (reference.csv) and the round trip full -> reduced -> projected full.
 */
#include <algorithm>
#include <cmath>
#include <complex>
#include <cstddef>
#include <limits>
#include <map>
#include <numbers>
#include <string>
#include <utility>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt/csv_table_writer.hpp>
#include <gtopt_stability/network_projection.hpp>
#include <gtopt_stability/out_of_service.hpp>

#include "error_of.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::case_path;
using gtopt::stab::test::error_of;

namespace
{

/// Full: buses 1..5, groups A = {1}, B = {2, 3}, C = {4, 5}; the PST
/// 3 -> 4 and the line 1 -> 5 close a loop A - B - C.
NetworkCase np_full()
{
  NetworkCase nc;
  nc.options.s_base = 100.0;
  nc.bus_array = {
      {.uid = 1, .name = "b1", .type = "slack", .voltage = 220.0},
      {.uid = 2, .name = "b2", .voltage = 220.0},
      {.uid = 3, .name = "b3", .voltage = 220.0},
      {.uid = 4, .name = "b4", .voltage = 220.0},
      {.uid = 5, .name = "b5", .voltage = 220.0},
  };
  nc.line_array = {
      {
          .uid = 11,
          .name = "l1_2",
          .bus_a = 1,
          .bus_b = 2,
          .r = 0.01,
          .x = 0.1,
          .b = 0.02,
      },
      {
          .uid = 12,
          .name = "l2_3",
          .bus_a = 2,
          .bus_b = 3,
          .r = 0.005,
          .x = 0.05,
      },
      {
          .uid = 13,
          .name = "l3_1",
          .bus_a = 3,
          .bus_b = 1,
          .r = 0.01,
          .x = 0.12,
          .b = 0.02,
      },
      {
          .uid = 14,
          .name = "pst3_4",
          .bus_a = 3,
          .bus_b = 4,
          .r = 0.002,
          .x = 0.08,
          .tap = 1.0,
      },
      {
          .uid = 15,
          .name = "l4_5",
          .bus_a = 4,
          .bus_b = 5,
          .r = 0.004,
          .x = 0.04,
      },
      {
          .uid = 16,
          .name = "l1_5",
          .bus_a = 1,
          .bus_b = 5,
          .r = 0.02,
          .x = 0.2,
      },
  };
  nc.generator_array = {
      {.uid = 1, .name = "g1", .bus = 1, .pgen = 100.0, .v_set = 1.02},
      {.uid = 2, .name = "g2", .bus = 5, .pgen = 10.0, .v_set = 1.01},
      {.uid = 3, .name = "g3", .bus = 4, .pgen = 30.0, .v_set = 1.01},
  };
  nc.demand_array = {
      {.uid = 1, .name = "d1", .bus = 2, .p = 50.0, .q = 10.0},
      {.uid = 2, .name = "d2", .bus = 3, .p = 150.0, .q = 30.0},
  };
  return nc;
}

NetworkMap np_map()
{
  NetworkMap m;
  m.bus_array = {
      {.full_uid = 1, .reduced_uid = 1},
      {.full_uid = 2, .reduced_uid = 2},
      {.full_uid = 3, .reduced_uid = 2},
      {.full_uid = 4, .reduced_uid = 4},
      {.full_uid = 5, .reduced_uid = 4},
  };
  m.line_array = {
      {.full_uid = 11, .reduced_uid = 10},
      {.full_uid = 12},
      {.full_uid = 13, .reduced_uid = 10},
      {.full_uid = 14, .reduced_uid = 20, .pst = true},
      {.full_uid = 15},
      {.full_uid = 16, .reduced_uid = 30},
  };
  m.generator_array = {
      {.full_uid = 1, .reduced_uid = 1},
      {.full_uid = 2, .reduced_uid = 2},
      {.full_uid = 3, .reduced_uid = 2},
  };
  m.demand_array = {
      {.full_uid = 1, .reduced_uid = 7},
      {.full_uid = 2, .reduced_uid = 7},
  };
  return m;
}

/// Reduced dispatch: unit 2 at C makes 60 MW, demand 7 at B takes
/// 160 MW, the PST corridor 20 solved at 7.5 deg.
ReducedDispatch np_dispatch()
{
  ReducedDispatch d;
  d.buses = {
      {.uid = 1, .vm = 1.02, .va_deg = 0.0},
      {.uid = 2, .vm = 1.0, .va_deg = -3.0},
      {.uid = 4, .vm = 1.01, .va_deg = -1.0},
  };
  d.units = {
      {.uid = 1, .bus = 1, .status = 1, .p = 101.0, .vset = 1.02},
      {.uid = 2, .bus = 4, .status = 1, .p = 60.0, .vset = 1.01},
  };
  d.loads = {{.uid = 7, .bus = 2, .p = 160.0, .q = 32.0}};
  d.branches = {
      {.uid = 10, .bus_a = 1, .bus_b = 2, .p_ab = 110.0},
      {.uid = 20, .bus_a = 2, .bus_b = 4, .shift_deg = 7.5, .p_ab = -50.0},
      {.uid = 30, .bus_a = 1, .bus_b = 4, .p_ab = -10.0},
  };
  return d;
}

const StabGenerator* np_gen(const NetworkCase& nc, gtopt::Uid uid)
{
  const auto it =
      std::ranges::find(nc.generator_array, uid, &StabGenerator::uid);
  return it == nc.generator_array.end() ? nullptr : &*it;
}

const StabLine* np_line(const NetworkCase& nc, gtopt::Uid uid)
{
  const auto it = std::ranges::find(nc.line_array, uid, &StabLine::uid);
  return it == nc.line_array.end() ? nullptr : &*it;
}

}  // namespace

TEST_CASE("network map JSON round trip")  // NOLINT
{
  const std::string text = R"({
    "name": "t",
    "bus_array": [{"full_uid": 3, "reduced_uid": 2, "representative": true}],
    "line_array": [{"full_uid": 14, "reduced_uid": 20, "pst": true},
                   {"full_uid": 12}],
    "generator_array": [{"full_uid": 2, "reduced_uid": 2, "share": 0.25}],
    "demand_array": [{"full_uid": 1, "reduced_uid": 7}]
  })";
  auto m = parse_network_map(text);
  REQUIRE_MESSAGE(m.has_value(), error_of(m));
  CHECK(m->name.value_or("") == "t");
  REQUIRE(m->bus_array.size() == 1);
  CHECK(m->bus_array[0].representative.value_or(false));
  REQUIRE(m->line_array.size() == 2);
  CHECK(m->line_array[0].reduced_uid.value_or(0) == 20);
  CHECK(m->line_array[0].pst.value_or(false));
  CHECK_FALSE(m->line_array[1].reduced_uid.has_value());
  CHECK(m->generator_array[0].share.value_or(0.0) == doctest::Approx(0.25));
  auto again = parse_network_map(network_map_json(*m));
  REQUIRE_MESSAGE(again.has_value(), error_of(again));
  CHECK(network_map_json(*again) == network_map_json(*m));

  SUBCASE("an unknown key is refused (strict parser)")
  {
    CHECK_FALSE(parse_network_map(R"({"bus_arrays": []})").has_value());
  }
}

TEST_CASE("projection allocation rule")  // NOLINT
{
  const auto full = np_full();
  const auto d = np_dispatch();

  SUBCASE("base P pro rata, Σ preserved")
  {
    auto pc = project_dispatch(full, np_map(), d);
    REQUIRE_MESSAGE(pc.has_value(), error_of(pc));
    const auto* g2 = np_gen(pc->network, 2);
    const auto* g3 = np_gen(pc->network, 3);
    REQUIRE(g2 != nullptr);
    REQUIRE(g3 != nullptr);
    CHECK(g2->pgen == doctest::Approx(15.0));  // 60 MW · 10/40
    CHECK(g3->pgen == doctest::Approx(45.0));  // 60 MW · 30/40
    CHECK(pc->network.demand_array[0].p == doctest::Approx(40.0));
    CHECK(pc->network.demand_array[1].p == doctest::Approx(120.0));
    CHECK(pc->network.demand_array[0].q == doctest::Approx(8.0));
    CHECK(pc->network.demand_array[1].q == doctest::Approx(24.0));
    const auto rule = std::ranges::find(pc->units, 3, &Allocation::full_uid);
    REQUIRE(rule != pc->units.end());
    CHECK(rule->rule == "base");
  }

  SUBCASE("explicit shares win, a non-unit sum is normalised")
  {
    auto m = np_map();
    m.generator_array[1].share = 1.0;
    m.generator_array[2].share = 3.0;
    auto pc = project_dispatch(full, m, d);
    REQUIRE_MESSAGE(pc.has_value(), error_of(pc));
    const auto* g2 = np_gen(pc->network, 2);
    REQUIRE(g2 != nullptr);
    CHECK(g2->pgen == doctest::Approx(15.0));
    CHECK(std::ranges::any_of(pc->notes,
                              [](const auto& n)
                              { return n.find("normalised") != n.npos; }));
  }

  SUBCASE("no base P: equal parts")
  {
    auto f = full;
    f.generator_array[1].pgen = 0.0;
    f.generator_array[2].pgen = 0.0;
    auto pc = project_dispatch(f, np_map(), d);
    REQUIRE_MESSAGE(pc.has_value(), error_of(pc));
    const auto* g3 = np_gen(pc->network, 3);
    REQUIRE(g3 != nullptr);
    CHECK(g3->pgen == doctest::Approx(30.0));
  }

  SUBCASE("the order of the map entries does not matter")
  {
    auto m = np_map();
    std::ranges::reverse(m.generator_array);
    std::ranges::reverse(m.demand_array);
    std::ranges::reverse(m.bus_array);
    std::ranges::reverse(m.line_array);
    auto a = project_dispatch(full, np_map(), d);
    auto b = project_dispatch(full, m, d);
    REQUIRE_MESSAGE(a.has_value(), error_of(a));
    REQUIRE_MESSAGE(b.has_value(), error_of(b));
    REQUIRE(a->network.generator_array.size()
            == b->network.generator_array.size());
    for (std::size_t i = 0; i < a->network.generator_array.size(); ++i) {
      CHECK(a->network.generator_array[i].pgen
            == b->network.generator_array[i].pgen);
    }
  }

  SUBCASE("mixed shares are refused")
  {
    auto m = np_map();
    m.generator_array[1].share = 0.5;
    CHECK_FALSE(project_dispatch(full, m, d).has_value());
  }
}

TEST_CASE("projection commitment and voltages")  // NOLINT
{
  auto d = np_dispatch();
  d.units[1].status = 0;
  d.units[1].p = 0.0;
  {
    // the earlier behaviour (ProjectionOptions::off_units_inactive =
    // false): the off unit's members leave the case
    auto pr = project_dispatch(np_full(),
                               np_map(),
                               d,
                               ProjectionOptions {.off_units_inactive = false});
    REQUIRE_MESSAGE(pr.has_value(), error_of(pr));
    CHECK(np_gen(pr->network, 2) == nullptr);
    CHECK(np_gen(pr->network, 3) == nullptr);
    CHECK(np_gen(pr->network, 1) != nullptr);
    CHECK(std::ranges::count(pr->units, std::string {"off"}, &Allocation::rule)
          == 2);
  }
  // default: commitment u = 0 -> active = false (out_of_service.hpp): the
  // members stay, off the load flow, their machines tripped at t = 0
  auto pc = project_dispatch(np_full(), np_map(), d);
  REQUIRE_MESSAGE(pc.has_value(), error_of(pc));
  for (const gtopt::Uid uid : {2, 3}) {
    CAPTURE(uid);
    const auto* g = np_gen(pc->network, uid);
    REQUIRE(g != nullptr);
    CHECK(out_of_service(*g));
    CHECK(g->pgen == 0.0);
    CHECK(g->qgen.value_or(-1.0) == 0.0);
    CHECK_FALSE(g->v_set.has_value());
  }
  const auto* g1 = np_gen(pc->network, 1);
  REQUIRE(g1 != nullptr);
  CHECK_FALSE(out_of_service(*g1));
  CHECK(std::ranges::count(pc->units, std::string {"off"}, &Allocation::rule)
        == 2);
  // the round trip of the status: a reduced case with the unit
  // active = false gives a dispatch with status 0
  {
    NetworkCase red;
    red.bus_array = {{.uid = 1, .name = "a", .type = "slack"}};
    red.generator_array = {
        {.uid = 1, .name = "on", .bus = 1, .pgen = 10.0, .v_set = 1.0},
        {.uid = 2, .name = "off", .active = false, .bus = 1, .pgen = 0.0},
        {.uid = 3, .name = "unset", .bus = 1, .pgen = 0.0},
    };
    const auto rd = dispatch_from_case(red);
    REQUIRE_MESSAGE(rd.has_value(), error_of(rd));
    REQUIRE(rd->units.size() == 3);
    CHECK(rd->units[0].status == 1);
    CHECK(rd->units[1].status == 0);
    CHECK(rd->units[2].status == 1);  // unset: in service
  }
  // warm start: every full bus starts at its group's voltage
  CHECK(pc->network.bus_array[2].vm.value_or(0.0) == doctest::Approx(1.0));
  CHECK(pc->network.bus_array[2].va_deg.value_or(0.0) == doctest::Approx(-3.0));
  CHECK(pc->network.bus_array[4].va_deg.value_or(0.0) == doctest::Approx(-1.0));
}

TEST_CASE("projection controllable PST: solved angle, never 0")  // NOLINT
{
  const auto full = np_full();

  SUBCASE("the member takes the corridor's angle and tap")
  {
    auto d = np_dispatch();
    d.branches[1].tap = 1.03;
    auto pc = project_dispatch(full, np_map(), d);
    REQUIRE_MESSAGE(pc.has_value(), error_of(pc));
    const auto* l = np_line(pc->network, 14);
    REQUIRE(l != nullptr);
    CHECK(l->shift.value_or(0.0) == doctest::Approx(7.5));
    CHECK(l->tap.value_or(0.0) == doctest::Approx(1.03));
    CHECK(pc->pst_lines == std::vector<gtopt::Uid> {14});
  }

  SUBCASE("a reversed member takes the opposite angle")
  {
    auto f = full;
    f.line_array[3].bus_a = 4;
    f.line_array[3].bus_b = 3;
    auto pc = project_dispatch(f, np_map(), np_dispatch());
    REQUIRE_MESSAGE(pc.has_value(), error_of(pc));
    const auto* l = np_line(pc->network, 14);
    REQUIRE(l != nullptr);
    CHECK(l->shift.value_or(0.0) == doctest::Approx(-7.5));
    CHECK(l->tap.value_or(0.0) == doctest::Approx(1.0));  // its own
  }

  SUBCASE("no solved angle: an error, not 0")
  {
    auto d = np_dispatch();
    d.branches[1].shift_deg.reset();
    auto pc = project_dispatch(full, np_map(), d);
    REQUIRE_FALSE(pc.has_value());
    CHECK(error_of(pc).find("never 0") != std::string::npos);
  }

  SUBCASE("a solved 0 deg is a solved angle")
  {
    auto d = np_dispatch();
    d.branches[1].shift_deg = 0.0;
    auto pc = project_dispatch(full, np_map(), d);
    REQUIRE_MESSAGE(pc.has_value(), error_of(pc));
    const auto* l = np_line(pc->network, 14);
    REQUIRE(l != nullptr);
    CHECK(l->shift.value_or(1.0) == doctest::Approx(0.0));
  }

  SUBCASE("a solved angle without a pst member is refused")
  {
    auto m = np_map();
    m.line_array[3].pst.reset();
    auto pc = project_dispatch(full, m, np_dispatch());
    REQUIRE_FALSE(pc.has_value());
    CHECK(error_of(pc).find("no member marked pst") != std::string::npos);
  }
}

TEST_CASE("projection refuses an incomplete or inconsistent map")  // NOLINT
{
  const auto full = np_full();
  const auto d = np_dispatch();

  SUBCASE("unmapped bus")
  {
    auto m = np_map();
    m.bus_array.pop_back();
    CHECK(error_of(project_dispatch(full, m, d)).find("has no reduced bus")
          != std::string::npos);
  }
  SUBCASE("a branch between groups without a corridor")
  {
    auto m = np_map();
    m.line_array[0].reduced_uid.reset();
    CHECK(error_of(project_dispatch(full, m, d)).find("has no corridor")
          != std::string::npos);
  }
  SUBCASE("a member off its corridor")
  {
    auto m = np_map();
    m.line_array[0].reduced_uid = 20;
    CHECK(error_of(project_dispatch(full, m, d)).find("is not on corridor")
          != std::string::npos);
  }
  SUBCASE("a unit in another group")
  {
    auto m = np_map();
    m.generator_array[0].reduced_uid = 2;  // g1 sits in A, unit 2 in C
    m.generator_array.pop_back();
    m.generator_array.push_back({.full_uid = 3, .reduced_uid = 2});
    CHECK_FALSE(project_dispatch(full, m, d).has_value());
  }
  SUBCASE("a reduced unit with P and no members")
  {
    auto dd = d;
    dd.units.push_back({.uid = 99, .bus = 2, .status = 1, .p = 5.0});
    CHECK(error_of(project_dispatch(full, np_map(), dd))
              .find("has no full members")
          != std::string::npos);
  }
  SUBCASE("an unmapped unit: error, or kept at base on request")
  {
    auto m = np_map();
    m.generator_array.pop_back();
    CHECK_FALSE(project_dispatch(full, m, d).has_value());
    ProjectionOptions o;
    o.keep_unmapped = true;
    auto pc = project_dispatch(full, m, d, o);
    REQUIRE_MESSAGE(pc.has_value(), error_of(pc));
    const auto* g3 = np_gen(pc->network, 3);
    REQUIRE(g3 != nullptr);
    CHECK(g3->pgen == doctest::Approx(30.0));
  }
  SUBCASE("entries for full buses / lines the case lacks are noted")
  {
    auto m = np_map();
    m.bus_array.push_back({.full_uid = 77, .reduced_uid = 2});
    m.line_array.push_back({.full_uid = 88, .reduced_uid = 10});
    auto pc = project_dispatch(full, m, d);
    REQUIRE_MESSAGE(pc.has_value(), error_of(pc));
    CHECK(std::ranges::count_if(pc->notes,
                                [](const auto& n)
                                { return n.find("skipped") != n.npos; })
          == 2);
  }
  SUBCASE("a map of another full network")
  {
    auto m = np_map();
    m.full_network = "0000";
    CHECK(error_of(project_dispatch(full, m, d)).find("built for full network")
          != std::string::npos);
  }
}

TEST_CASE("projection e2e: 5 buses -> 3, project, solve, report")  // NOLINT
{
  const auto full = np_full();
  const auto map = np_map();
  const auto d = np_dispatch();
  auto res = project_and_solve(full, map, d);
  REQUIRE_MESSAGE(res.has_value(), error_of(res));
  const auto& rep = res->report;
  auto flows = branch_flows(res->projected.network, res->load_flow);
  REQUIRE_MESSAGE(flows.has_value(), error_of(flows));
  std::map<gtopt::Uid, BranchFlow> f;
  for (const auto& bf : *flows) {
    f[bf.uid] = bf;
  }
  REQUIRE(rep.corridors.size() == 3);
  // corridor 10 (A -> B): l1_2 forward (bus_a end), l3_1 reversed (bus_b end)
  CHECK(rep.corridors[0].members == 2);
  CHECK(rep.corridors[0].p_full
        == doctest::Approx(f[11].p_from + f[13].p_to).epsilon(1e-12));
  CHECK(rep.corridors[0].error_mw
        == doctest::Approx(rep.corridors[0].p_full - 110.0));
  CHECK(rep.corridors[1].p_full == doctest::Approx(f[14].p_from));
  CHECK(rep.corridors[2].p_full == doctest::Approx(f[16].p_from));
  // injections per reduced bus are the reduced ones
  CHECK(rep.max_injection_error_mw < 1e-9);
  double losses = 0.0;
  for (const auto& bf : *flows) {
    losses += bf.p_from + bf.p_to;
  }
  CHECK(rep.losses_full_mw == doctest::Approx(losses));
  CHECK(res->load_flow.mismatch < 1e-10);
  // the PST shifts the flow: the same dispatch at 0 deg moves corridor 20
  auto d0 = d;
  d0.branches[1].shift_deg = 0.0;
  auto res0 = project_and_solve(full, map, d0);
  REQUIRE_MESSAGE(res0.has_value(), error_of(res0));
  CHECK(std::abs(res0->report.corridors[1].p_full - rep.corridors[1].p_full)
        > 1.0);
  const auto json = projection_report_json(rep);
  CHECK(json.find("\"corridor_array\"") != std::string::npos);
  CHECK(json.find("\"max_error_mw\"") != std::string::npos);
}

namespace
{

/// The reference.py operating points on the reduced case.
NetworkCase np_ieee39_op(NetworkCase red, const std::string& op)
{
  if (op == "load105") {
    for (auto& d : red.demand_array) {
      d.p *= 1.05;
      d.q *= 1.05;
    }
    for (auto& g : red.generator_array) {
      g.pgen *= 1.05;
    }
  } else if (op == "g10_off") {
    std::erase_if(red.generator_array,
                  [](const auto& g) { return g.uid == 10; });
  }
  return red;
}

}  // namespace

TEST_CASE("projection IEEE 39 -> 18 buses: round trip vs reference")  // NOLINT
{
  auto full = load_network_case(case_path("pf2gtopt_ieee39/IEEE_39.net.json"));
  REQUIRE_MESSAGE(full.has_value(), error_of(full));
  auto red = load_network_case(
      case_path("ieee39_reduced_projection/ieee39_r18.net.json"));
  REQUIRE_MESSAGE(red.has_value(), error_of(red));
  auto map = load_network_map(
      case_path("ieee39_reduced_projection/ieee39_r18.network_map.json"));
  REQUIRE_MESSAGE(map.has_value(), error_of(map));
  auto ref = gtopt::read_csv_strings_file(
      case_path("ieee39_reduced_projection/reference.csv"));
  REQUIRE_MESSAGE(ref.has_value(), error_of(ref));
  auto summary = gtopt::read_csv_strings_file(
      case_path("ieee39_reduced_projection/reference_summary.csv"));
  REQUIRE_MESSAGE(summary.has_value(), error_of(summary));
  auto base_full = solve_load_flow(*full);
  REQUIRE_MESSAGE(base_full.has_value(), error_of(base_full));

  for (const std::string op : {"base", "load105", "g10_off"}) {
    CAPTURE(op);
    const auto rc = np_ieee39_op(*red, op);
    auto rlf = solve_load_flow(rc);
    REQUIRE_MESSAGE(rlf.has_value(), error_of(rlf));
    auto d = dispatch_from_case(rc, &*rlf);
    REQUIRE_MESSAGE(d.has_value(), error_of(d));
    auto res = project_and_solve(*full, *map, *d);
    REQUIRE_MESSAGE(res.has_value(), error_of(res));
    const auto& rep = res->report;
    CHECK(rep.corridors.size() == 21);
    CHECK(rep.max_injection_error_mw < 1e-9);

    std::size_t matched = 0;
    for (std::size_t i = 0; i < ref->rows.size(); ++i) {
      if (ref->at(i, "op") != op) {
        continue;
      }
      const auto uid = std::stoi(ref->at(i, "corridor"));
      const auto it =
          std::ranges::find(rep.corridors, uid, &CorridorMismatch::reduced_uid);
      REQUIRE(it != rep.corridors.end());
      CAPTURE(uid);
      CHECK(it->members == std::stoi(ref->at(i, "members")));
      CHECK(std::abs(it->p_reduced - std::stod(ref->at(i, "p_reduced_mw")))
            < 1e-6);
      CHECK(std::abs(it->p_full - std::stod(ref->at(i, "p_full_mw"))) < 1e-6);
      ++matched;
    }
    CHECK(matched == 21);
    for (std::size_t i = 0; i < summary->rows.size(); ++i) {
      if (summary->at(i, "op") != op) {
        continue;
      }
      CHECK(
          std::abs(rep.max_error_mw - std::stod(summary->at(i, "max_error_mw")))
          < 1e-6);
      CHECK(rep.worst_corridor == std::stoi(summary->at(i, "worst_corridor")));
      CHECK(std::abs(rep.max_dvm - std::stod(summary->at(i, "max_dvm_pu")))
            < 1e-8);
      CHECK(std::abs(rep.max_dva_deg - std::stod(summary->at(i, "max_dva_deg")))
            < 1e-5);
      CHECK(std::abs(rep.losses_full_mw
                     - std::stod(summary->at(i, "losses_full_mw")))
            < 1e-6);
      CHECK(std::abs(rep.slack_redispatch_mw
                     - std::stod(summary->at(i, "slack_redispatch_mw")))
            < 1e-6);
    }
    if (op == "load105") {
      // the projected network equals the reference's (the bitident case)
      auto pref = load_network_case(case_path(
          "ieee39_reduced_projection/ieee39_load105_projected.net.json"));
      REQUIRE_MESSAGE(pref.has_value(), error_of(pref));
      const auto& pn = res->projected.network;
      REQUIRE(pn.generator_array.size() == pref->generator_array.size());
      for (std::size_t g = 0; g < pn.generator_array.size(); ++g) {
        CHECK(pn.generator_array[g].uid == pref->generator_array[g].uid);
        CHECK(
            std::abs(pn.generator_array[g].pgen - pref->generator_array[g].pgen)
            < 1e-6);
        CHECK(pn.generator_array[g].v_set.value_or(0.0)
              == doctest::Approx(pref->generator_array[g].v_set.value_or(0.0)));
      }
      REQUIRE(pn.demand_array.size() == pref->demand_array.size());
      for (std::size_t i = 0; i < pn.demand_array.size(); ++i) {
        CHECK(pn.demand_array[i].p
              == doctest::Approx(pref->demand_array[i].p).epsilon(1e-12));
        CHECK(pn.demand_array[i].q
              == doctest::Approx(pref->demand_array[i].q).epsilon(1e-12));
      }
    }
    if (op == "base") {
      // round trip: the base dispatch projected back is the full case
      double dv = 0.0;
      for (std::size_t b = 0; b < base_full->v.size(); ++b) {
        dv = std::max(dv, std::abs(res->load_flow.v[b] - base_full->v[b]));
      }
      MESSAGE("IEEE 39 round trip max |dV| " << dv << " p.u.");
      CHECK(dv < 1e-9);
    }
    MESSAGE("IEEE 39 " << op << ": corridor max error " << rep.max_error_mw
                       << " MW (corridor " << rep.worst_corridor << "), RMS "
                       << rep.rms_error_mw << " MW, max |dV| " << rep.max_dvm
                       << " p.u.");
  }
}

TEST_CASE("projection dispatch from a gtopt operating point")  // NOLINT
{
  NetworkCase red;
  red.bus_array = {{.uid = 1, .name = "a"}, {.uid = 2, .name = "b"}};
  red.line_array = {
      {.uid = 10, .name = "c", .bus_a = 1, .bus_b = 2, .r = 0.0, .x = 0.1},
  };
  red.generator_array = {{.uid = 5, .name = "g", .bus = 2, .pgen = 0.0}};
  red.demand_array = {{.uid = 6, .name = "d", .bus = 1, .p = 0.0, .q = 0.0}};
  OperatingPoint op;
  op.buses = {{.uid = 1, .vm = 1.01, .va = 0.0, .slack = true},
              {.uid = 2, .vm = 0.99, .va = -0.1}};
  op.generators = {{.uid = 5, .status = 1, .p = 80.0, .q = 5.0, .vset = 1.0}};
  op.demands = {{.uid = 6, .p = 79.0, .q = 2.0}};
  op.lines = {{.uid = 10,
               .in_service = true,
               .tap = 1.0,
               .shift_deg = 4.0,
               .p_lp = -80.0,
               .p_ac = -79.5}};
  const auto ac = dispatch_from_operating_point(op, red);
  REQUIRE(ac.units.size() == 1);
  CHECK(ac.units[0].bus == 2);
  CHECK(ac.loads[0].bus == 1);
  CHECK(ac.buses[1].va_deg == doctest::Approx(-0.1 * 180.0 / std::numbers::pi));
  REQUIRE(ac.branches.size() == 1);
  CHECK(ac.branches[0].bus_a == 1);
  CHECK(ac.branches[0].shift_deg.value_or(0.0) == doctest::Approx(4.0));
  CHECK(ac.branches[0].p_ab.value_or(0.0) == doctest::Approx(-79.5));
  const auto lp = dispatch_from_operating_point(op, red, ReducedFlow::lp);
  CHECK(lp.branches[0].p_ab.value_or(0.0) == doctest::Approx(-80.0));
  op.lines[0].p_ac = std::numeric_limits<double>::quiet_NaN();
  CHECK_FALSE(
      dispatch_from_operating_point(op, red).branches[0].p_ab.has_value());
}

// ---- slack distribution -------------------------------

TEST_CASE("projection slack distribution: names")  // NOLINT
{
  for (const auto m : {SlackDistribution::single,
                       SlackDistribution::pro_rata,
                       SlackDistribution::participation})
  {
    CHECK(parse_slack_distribution(slack_distribution_name(m)) == m);
  }
  CHECK_FALSE(parse_slack_distribution("headroom").has_value());
  CHECK_FALSE(parse_slack_distribution("").has_value());
  CHECK(ProjectionOptions {}.slack_distribution == SlackDistribution::single);
}

TEST_CASE("projection slack distribution: 5 buses")  // NOLINT
{
  const auto full = np_full();
  const auto map = np_map();
  const auto d = np_dispatch();
  auto single = project_and_solve(full, map, d);
  REQUIRE_MESSAGE(single.has_value(), error_of(single));
  const auto& rs = single->report;

  SUBCASE("single is the default and adds nothing to the report")
  {
    auto expl = project_and_solve(
        full,
        map,
        d,
        ProjectionOptions {.slack_distribution = SlackDistribution::single});
    REQUIRE_MESSAGE(expl.has_value(), error_of(expl));
    REQUIRE(expl->report.corridors.size() == rs.corridors.size());
    for (std::size_t i = 0; i < rs.corridors.size(); ++i) {
      CHECK(expl->report.corridors[i].p_full == rs.corridors[i].p_full);
    }
    CHECK(rs.slack_iterations == 1);
    CHECK(rs.distributed_mw == doctest::Approx(0.0));
    const auto json = projection_report_json(rs);
    CHECK(json.find("slack_distribution") == std::string::npos);
    CHECK(json.find("distributed_mw") == std::string::npos);
    // the slack takes the reduced-vs-full mismatch
    CHECK(std::abs(rs.slack_redispatch_mw) > 1e-3);
  }

  SUBCASE("pro_rata: the slack keeps its share, the rest is spread")
  {
    ProjectionOptions o;
    o.slack_distribution = SlackDistribution::pro_rata;
    o.slack_tol_mw = 1e-9;
    auto res = project_and_solve(full, map, d, o);
    REQUIRE_MESSAGE(res.has_value(), error_of(res));
    const auto& rep = res->report;
    CHECK(std::abs(rep.slack_redispatch_mw) <= 1e-9);
    CHECK(rep.slack_iterations > 1);
    CHECK(rep.slack_distribution == SlackDistribution::pro_rata);
    // the distributed MW are about the single slack's take (the losses
    // move a little with the dispatch)
    CHECK(rep.distributed_mw
          == doctest::Approx(rs.slack_redispatch_mw).epsilon(0.05));
    // every in-service unit moved by its scheduled-P share
    const auto& pn = res->projected.network;
    const auto* g1 = np_gen(pn, 1);
    const auto* g2 = np_gen(pn, 2);
    const auto* g3 = np_gen(pn, 3);
    const auto* p1 = np_gen(single->projected.network, 1);
    const auto* p2 = np_gen(single->projected.network, 2);
    const auto* p3 = np_gen(single->projected.network, 3);
    REQUIRE((g1 && g2 && g3 && p1 && p2 && p3));
    const double tot = p1->pgen + p2->pgen + p3->pgen;
    CHECK(g1->pgen - p1->pgen
          == doctest::Approx(rep.distributed_mw * p1->pgen / tot));
    CHECK(g2->pgen - p2->pgen
          == doctest::Approx(rep.distributed_mw * p2->pgen / tot));
    CHECK(g3->pgen - p3->pgen
          == doctest::Approx(rep.distributed_mw * p3->pgen / tot));
    // the injection balance stays the reduced dispatch's
    CHECK(rep.max_injection_error_mw < 1e-9);
    CHECK(res->load_flow.mismatch < 1e-10);
    const auto json = projection_report_json(rep);
    CHECK(json.find("\"slack_distribution\": \"pro_rata\"")
          != std::string::npos);
    CHECK(json.find("\"distributed_mw\"") != std::string::npos);
  }

  SUBCASE("participation of the slack alone is single")
  {
    ProjectionOptions o;
    o.slack_distribution = SlackDistribution::participation;
    o.participation = {{.unit = 1, .weight = 3.0}};
    auto res = project_and_solve(full, map, d, o);
    REQUIRE_MESSAGE(res.has_value(), error_of(res));
    REQUIRE(res->report.corridors.size() == rs.corridors.size());
    for (std::size_t i = 0; i < rs.corridors.size(); ++i) {
      CHECK(std::abs(res->report.corridors[i].p_full - rs.corridors[i].p_full)
            < 1e-6);
    }
  }

  SUBCASE("participation: only the listed units move")
  {
    ProjectionOptions o;
    o.slack_distribution = SlackDistribution::participation;
    o.slack_tol_mw = 1e-9;
    o.participation = {{.unit = 3, .weight = 1.0}};
    auto res = project_and_solve(full, map, d, o);
    REQUIRE_MESSAGE(res.has_value(), error_of(res));
    const auto* g2 = np_gen(res->projected.network, 2);
    const auto* g3 = np_gen(res->projected.network, 3);
    const auto* p2 = np_gen(single->projected.network, 2);
    const auto* p3 = np_gen(single->projected.network, 3);
    REQUIRE((g2 && g3 && p2 && p3));
    CHECK(g2->pgen == p2->pgen);
    CHECK(g3->pgen - p3->pgen == doctest::Approx(res->report.distributed_mw));
    CHECK(std::abs(res->report.slack_redispatch_mw) <= 1e-9);
  }

  SUBCASE("participation errors")
  {
    ProjectionOptions o;
    o.slack_distribution = SlackDistribution::participation;
    CHECK(error_of(project_and_solve(full, map, d, o)).find("no participating")
          != std::string::npos);
    o.participation = {{.unit = 99, .weight = 1.0}};
    CHECK(error_of(project_and_solve(full, map, d, o))
              .find("not in the full network")
          != std::string::npos);
    o.participation = {{.unit = 2, .weight = -1.0}};
    CHECK(error_of(project_and_solve(full, map, d, o)).find("not >= 0")
          != std::string::npos);
    o.participation = {{.unit = 2, .weight = 1.0}, {.unit = 2, .weight = 1.0}};
    CHECK(error_of(project_and_solve(full, map, d, o)).find("listed twice")
          != std::string::npos);
    o.participation = {{.unit = 2, .weight = 0.0}};
    CHECK(error_of(project_and_solve(full, map, d, o)).find("weigh 0")
          != std::string::npos);
  }

  SUBCASE("no convergence within the iteration cap")
  {
    ProjectionOptions o;
    o.slack_distribution = SlackDistribution::pro_rata;
    o.slack_tol_mw = 0.0;
    o.slack_max_iterations = 1;
    CHECK(error_of(project_and_solve(full, map, d, o)).find("still takes")
          != std::string::npos);
  }
}

namespace
{

/// @p nc with its slack moved to bus @p bus.
NetworkCase np_with_slack(NetworkCase nc, gtopt::Uid bus)
{
  for (auto& b : nc.bus_array) {
    b.type.reset();
    if (b.uid == bus) {
      b.type = "slack";
    }
  }
  return nc;
}

void np_set_pgen(NetworkCase& nc, gtopt::Uid uid, double p)
{
  for (auto& g : nc.generator_array) {
    if (g.uid == uid) {
      g.pgen = p;
    }
  }
}

}  // namespace

TEST_CASE(  // NOLINT
    "projection IEEE 39 -> 18: distributed slack is independent of its bus")
{
  // The same dispatch with the slack at Bus 31 (G 02, the shipped case)
  // and at Bus 39 (G 01, G 02 scheduled at the P it closes at Bus 31):
  // single moves the corridors by up to the 16.8 MW redispatch (corridor
  // 109, 6-31), pro_rata gives the same flows; both against the
  // independent reference (slack_decomposition.csv, placements s31 and
  // s39_same).
  auto full = load_network_case(case_path("pf2gtopt_ieee39/IEEE_39.net.json"));
  REQUIRE_MESSAGE(full.has_value(), error_of(full));
  auto red = load_network_case(
      case_path("ieee39_reduced_projection/ieee39_r18.net.json"));
  REQUIRE_MESSAGE(red.has_value(), error_of(red));
  auto map = load_network_map(
      case_path("ieee39_reduced_projection/ieee39_r18.network_map.json"));
  REQUIRE_MESSAGE(map.has_value(), error_of(map));
  auto ref = gtopt::read_csv_strings_file(
      case_path("ieee39_reduced_projection/slack_decomposition.csv"));
  REQUIRE_MESSAGE(ref.has_value(), error_of(ref));

  const auto solve =
      [&](const NetworkCase& f, const NetworkCase& r, SlackDistribution mode)
  {
    auto rlf = solve_load_flow(r);
    REQUIRE_MESSAGE(rlf.has_value(), error_of(rlf));
    auto d = dispatch_from_case(r, &*rlf);
    REQUIRE_MESSAGE(d.has_value(), error_of(d));
    ProjectionOptions o;
    o.slack_distribution = mode;
    o.slack_tol_mw = 1e-9;
    auto res = project_and_solve(f, *map, *d, o);
    REQUIRE_MESSAGE(res.has_value(), error_of(res));
    std::map<gtopt::Uid, double> p;
    for (const auto& c : res->report.corridors) {
      p[c.reduced_uid] = c.p_full;
    }
    return std::pair {p, res->report};
  };

  // G 02's P when it closes the reduced balance at Bus 31
  auto rlf31 = solve_load_flow(*red);
  REQUIRE_MESSAGE(rlf31.has_value(), error_of(rlf31));
  auto d31 = dispatch_from_case(*red, &*rlf31);
  REQUIRE_MESSAGE(d31.has_value(), error_of(d31));
  const auto u2 = std::ranges::find(
      d31->units, gtopt::Uid {2}, &ReducedDispatch::Unit::uid);
  REQUIRE(u2 != d31->units.end());
  auto full39 = np_with_slack(*full, 39);
  auto red39 = np_with_slack(*red, 39);
  np_set_pgen(full39, 2, u2->p);
  np_set_pgen(red39, 2, u2->p);

  const auto [s31, rep_s31] = solve(*full, *red, SlackDistribution::single);
  const auto [s39, rep_s39] = solve(full39, red39, SlackDistribution::single);
  const auto [d31p, rep_d31] = solve(*full, *red, SlackDistribution::pro_rata);
  const auto [d39p, rep_d39] =
      solve(full39, red39, SlackDistribution::pro_rata);
  REQUIRE(s31.size() == 21);
  double max_single = 0.0;
  double max_dist = 0.0;
  for (const auto& [uid, p] : s31) {
    CAPTURE(uid);
    REQUIRE((s39.contains(uid) && d31p.contains(uid) && d39p.contains(uid)));
    max_single = std::max(max_single, std::abs(p - s39.at(uid)));
    max_dist = std::max(max_dist, std::abs(d31p.at(uid) - d39p.at(uid)));
  }
  MESSAGE("IEEE 39 slack Bus 31 vs Bus 39, same dispatch: corridor max |dP| "
          << max_single << " MW single, " << max_dist << " MW pro_rata");
  CHECK(max_single > 10.0);
  CHECK(max_dist < 1e-4);
  CHECK(std::abs(rep_d31.slack_redispatch_mw) <= 1e-9);
  CHECK(std::abs(rep_d39.slack_redispatch_mw) <= 1e-9);
  CHECK(rep_s31.slack_redispatch_mw
        == doctest::Approx(rep_d31.distributed_mw).epsilon(0.05));

  // the independent reference (6 decimals in the CSV)
  std::size_t matched = 0;
  for (std::size_t i = 0; i < ref->rows.size(); ++i) {
    if (ref->at(i, "op") != "base") {
      continue;
    }
    const auto pl = ref->at(i, "placement");
    const auto uid = static_cast<gtopt::Uid>(std::stoi(ref->at(i, "corridor")));
    CAPTURE(pl);
    CAPTURE(uid);
    const double single_ref = std::stod(ref->at(i, "p_full_single_mw"));
    const double dist_ref = std::stod(ref->at(i, "p_full_dist_mw"));
    if (pl == "s31") {
      CHECK(std::abs(s31.at(uid) - single_ref) < 1e-5);
      CHECK(std::abs(d31p.at(uid) - dist_ref) < 1e-5);
      ++matched;
    } else if (pl == "s39_same") {
      CHECK(std::abs(s39.at(uid) - single_ref) < 1e-5);
      CHECK(std::abs(d39p.at(uid) - dist_ref) < 1e-5);
      ++matched;
    }
  }
  CHECK(matched == 42);
}
