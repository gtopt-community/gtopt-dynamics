// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * The `*.dyn.json` schema v2 (docs/dyn-json.md): metadata, provenance,
 * unmapped models, strict member checking, the unmodeled-generator
 * policy and the JSON round trip of every contract.
 */
#include <cmath>
#include <string>

#include <daw/json/daw_json_link.h>
#include <doctest/doctest.h>
#include <gtopt_stability/json/json_dynamic.hpp>

#include "error_of.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;

namespace
{

const char* const k_v2 = R"({
  "version": 2,
  "source": {"format": "PowerFactory DGS", "version": "7.0", "file": "x.dgs"},
  "planning": "x.json",
  "network": "x.net.json",
  "options": {"unmodeled_generator": "constant_power"},
  "gensal_array": [
    {"uid": 1, "name": "G1", "generator": 1, "mbase": 247.5, "td0p": 8.96,
     "td0pp": 0.075, "tq0pp": 0.15, "h": 9.55, "d": 0.0, "xd": 0.361,
     "xq": 0.24, "xdp": 0.15, "xdpp": 0.1, "xl": 0.083, "ra": 0.0}],
  "esst1a_array": [
    {"uid": 1, "name": "A", "generator": 2, "uel": 1, "vos": 1, "tr": 0.02,
     "tc": 1.0, "tb": 10.0, "ka": 200, "ta": 0.02, "vrmax": 5, "vrmin": -5,
     "kc": 0.1, "kf": 0.0, "tf": 1.0}],
  "pss2a_array": [
    {"uid": 1, "name": "P", "generator": 2, "ics1": 1, "ib1": 0, "ics2": 3,
     "ib2": 0, "m": 5, "n": 1, "tw1": 2, "tw2": 2, "t6": 0, "tw3": 2,
     "tw4": 0, "t7": 2, "ks2": 0.2, "ks3": 1, "t8": 0.5, "t9": 0.1,
     "ks1": 10, "t1": 0.15, "t2": 0.03, "t3": 0.15, "t4": 0.03,
     "vstmax": 0.1, "vstmin": -0.1}],
  "provenance_array": [
    {"array": "gensal_array", "uid": 1, "block": "TypSym", "frame": "F",
     "notes": ["x''q != x''d: x''d used"], "fallback_params": ["h"],
     "fallback_source": "CEN Infotecnica ficha 123"}],
  "unmapped_array": [
    {"block": "gov_GOV", "frame": "Frame", "reason": "custom", "count": 3,
     "units": ["U1", "U2"]}],
  "network_repair_array": [
    {"element": "line", "uid": 7, "name": "TR_hv", "kind": "z_floor",
     "detail": "|z| 0 p.u. -> x 0.001, tap 1.045"},
    {"element": "bus", "uid": 9, "kind": "outside_island"}]
})";

const char* const k_two_bus = R"({
  "options": {"s_base": 100, "f_base": 50},
  "bus_array": [
    {"uid": 1, "name": "B1", "type": "slack"},
    {"uid": 2, "name": "B2", "type": "pv"},
    {"uid": 3, "name": "B3", "type": "pq"}],
  "line_array": [
    {"uid": 1, "name": "L12", "bus_a": 1, "bus_b": 2, "r": 0.01, "x": 0.1},
    {"uid": 2, "name": "L23", "bus_a": 2, "bus_b": 3, "r": 0.01, "x": 0.1}],
  "generator_array": [
    {"uid": 1, "name": "G1", "bus": 1, "pgen": 0, "v_set": 1.0},
    {"uid": 2, "name": "G2", "bus": 2, "pgen": 50, "v_set": 1.0}],
  "demand_array": [{"uid": 1, "name": "D3", "bus": 3, "p": 80, "q": 20}]
})";

std::string with_policy(const std::string& policy)
{
  return R"({"options": {"unmodeled_generator": ")" + policy
      + R"("}, "gencls_array": [{"uid": 1, "name": "c1", "generator": 1, "h": 0.0, "xdp": 0.0001}],
      "event_array": [
        {"uid": 1, "name": "f", "time": 0.1, "type": "bus_fault", "bus": 3, "b": -20.0},
        {"uid": 2, "name": "c", "time": 0.2, "type": "clear_fault", "bus": 3}]})";
}

}  // namespace

TEST_CASE("dyn.json v2: metadata, provenance and unmapped models")  // NOLINT
{
  auto dyn = parse_dynamic_system(k_v2);
  REQUIRE_MESSAGE(dyn.has_value(), gtopt::stab::test::error_of(dyn));
  CHECK(dyn->version.value_or(0) == 2);
  CHECK(dyn->source.format.value_or("") == "PowerFactory DGS");
  CHECK(dyn->network.value_or("") == "x.net.json");
  REQUIRE(dyn->gensal_array.size() == 1);
  CHECK(dyn->gensal_array[0].tq0pp == doctest::Approx(0.15));
  REQUIRE(dyn->pss2a_array.size() == 1);
  CHECK(dyn->pss2a_array[0].ics2.value_or(0) == 3);
  REQUIRE(dyn->provenance_array.size() == 1);
  CHECK(dyn->provenance_array[0].fallback_params.size() == 1);
  REQUIRE(dyn->unmapped_array.size() == 1);
  CHECK(dyn->unmapped_array[0].units.size() == 2);
  REQUIRE(dyn->network_repair_array.size() == 2);
  CHECK(dyn->network_repair_array[0].kind == "z_floor");
  CHECK(dyn->network_repair_array[1].uid.value_or(0) == 9);

  SUBCASE("round trip through the contracts")
  {
    const auto text = daw::json::to_json(*dyn);
    auto back = parse_dynamic_system(text);
    REQUIRE_MESSAGE(back.has_value(), gtopt::stab::test::error_of(back));
    CHECK(daw::json::to_json(*back) == text);
  }
}

TEST_CASE("dyn.json v2: strict members and version")  // NOLINT
{
  // a misspelled parameter (PowerFactory "Ta" instead of "ta_tb") fails
  auto bad = parse_dynamic_system(R"({"sexs_array": [
    {"uid": 1, "name": "e", "generator": 1, "ta": 0.1, "ta_tb": 0.1, "tb": 10,
     "k": 100, "te": 0.1, "emin": 0, "emax": 4}]})");
  CHECK_FALSE(bad.has_value());

  auto net = parse_network_case(k_two_bus);
  REQUIRE(net.has_value());
  auto future = parse_dynamic_system(R"({"version": 3})");
  REQUIRE(future.has_value());
  auto sim = Simulation::build(*net, *future);
  CHECK_FALSE(sim.has_value());

  auto both = parse_dynamic_system(R"({"gencls_array": [
    {"uid": 1, "name": "c1", "generator": 1, "h": 0.0, "xdp": 0.0001}],
    "ieeet1_array": [{"uid": 1, "name": "e", "generator": 2, "tr": 0,
    "ka": 50, "ta": 0.05, "vrmax": 5, "vrmin": -5, "ke": 1, "te": 0.5,
    "kf": 0.05, "tf": 1, "e1": 2.5, "se1": 0.1, "e2": 3.5, "se2": 0.4,
    "sat_a": 0.01, "sat_b": 1.0}]})");
  REQUIRE(both.has_value());
  auto sim2 = Simulation::build(*net, *both);
  REQUIRE_FALSE(sim2.has_value());
  CHECK(sim2.error().find("exclusive") != std::string::npos);
}

TEST_CASE("unmodeled generators: error or fixed injection")  // NOLINT
{
  auto net = parse_network_case(k_two_bus);
  REQUIRE(net.has_value());
  {
    auto dyn = parse_dynamic_system(with_policy("error"));
    REQUIRE(dyn.has_value());
    auto sim = Simulation::build(*net, *dyn);
    REQUIRE_FALSE(sim.has_value());
    CHECK(sim.error().find("G2") != std::string::npos);
  }
  {
    auto dyn = parse_dynamic_system(with_policy("bogus"));
    REQUIRE(dyn.has_value());
    CHECK_FALSE(Simulation::build(*net, *dyn).has_value());
  }
  for (const char* policy :
       {"constant_power", "constant_current", "constant_impedance"})
  {
    CAPTURE(policy);
    auto dyn = parse_dynamic_system(with_policy(policy));
    REQUIRE(dyn.has_value());
    auto sim = Simulation::build(*net, *dyn);
    REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
    CHECK((*sim)->init_residual() < 1e-10);
    // a fault on B3 and its clearing: the injection follows its law
    SimulationOptions ro;
    ro.t_end = 0.5;
    Trajectory tr;
    auto rep = (*sim)->run(ro, tr);
    REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
    CHECK(rep->scheduled_events == 2);
  }
}

TEST_CASE("load flow across vector-group shifts")  // NOLINT
{
  // a Yd 150° transformer between the slack and a loaded subnetwork:
  // the flat start sits 150° off; the start from the summed shifts
  // (or the DC fallback) must still converge
  auto net = parse_network_case(R"({
    "options": {"s_base": 100, "f_base": 50},
    "bus_array": [
      {"uid": 1, "name": "HV", "type": "slack"},
      {"uid": 2, "name": "LV1"}, {"uid": 3, "name": "LV2"},
      {"uid": 4, "name": "LV3"}],
    "line_array": [
      {"uid": 1, "name": "T", "bus_a": 1, "bus_b": 2, "r": 0.002, "x": 0.05,
       "tap": 1.02, "shift": 150},
      {"uid": 2, "name": "L23", "bus_a": 2, "bus_b": 3, "r": 0.02, "x": 0.1},
      {"uid": 3, "name": "T34", "bus_a": 3, "bus_b": 4, "r": 0.001,
       "x": 0.04, "shift": -30}],
    "generator_array": [{"uid": 1, "name": "G", "bus": 1, "pgen": 0,
                         "v_set": 1.02}],
    "demand_array": [{"uid": 1, "name": "D", "bus": 4, "p": 120, "q": 40}]
  })");
  REQUIRE(net.has_value());
  auto dyn = parse_dynamic_system(R"({"gencls_array": [
    {"uid": 1, "name": "c", "generator": 1, "h": 0.0, "xdp": 0.0001}]})");
  REQUIRE(dyn.has_value());
  auto sim = Simulation::build(*net, *dyn);
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  CHECK((*sim)->init_residual() < 1e-9);
}

TEST_CASE("load flow keeps the scheduled Q of non-PV units")  // NOLINT
{
  // bus 2: a voltage-controlling unit and a PQ unit (qgen 7 MVAr); the
  // PQ unit keeps its 7 MVAr, the PV unit takes the rest of the bus Q
  auto net = parse_network_case(R"({
    "options": {"s_base": 100, "f_base": 50},
    "bus_array": [{"uid": 1, "name": "A", "type": "slack"},
                  {"uid": 2, "name": "B"}, {"uid": 3, "name": "C"}],
    "line_array": [
      {"uid": 1, "name": "L12", "bus_a": 1, "bus_b": 2, "r": 0.01, "x": 0.1},
      {"uid": 2, "name": "L23", "bus_a": 2, "bus_b": 3, "r": 0.01, "x": 0.1}],
    "generator_array": [
      {"uid": 1, "name": "G1", "bus": 1, "pgen": 0, "v_set": 1.0},
      {"uid": 2, "name": "PV", "bus": 2, "pgen": 40, "v_set": 1.02},
      {"uid": 3, "name": "PQ", "bus": 2, "pgen": 10, "qgen": 7},
      {"uid": 4, "name": "Q3", "bus": 3, "pgen": 5, "qgen": 2}],
    "demand_array": [{"uid": 1, "name": "D", "bus": 3, "p": 80, "q": 30}]
  })");
  REQUIRE(net.has_value());
  auto lf = solve_load_flow(*net);
  REQUIRE_MESSAGE(lf.has_value(), gtopt::stab::test::error_of(lf));
  CHECK(lf->s_gen[2].imag() == doctest::Approx(0.07));
  CHECK(lf->s_gen[3].imag() == doctest::Approx(0.02));
  CHECK(lf->s_gen[3].real() == doctest::Approx(0.05));
  // bus 2 balance: the two units together give the bus generation
  CHECK(lf->s_gen[1].real() + lf->s_gen[2].real() == doctest::Approx(0.5));
  CHECK(std::abs(lf->s_gen[1].imag() - 0.07) > 1e-3);
}
