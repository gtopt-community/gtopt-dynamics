// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * Generator events address the generator by uid, which maps to the
 * topology index through its position in generator_array.  A
 * converter-only generator (REGC_A, no machine) listed BEFORE a
 * synchronous one used to be missing from the topology, so every later
 * index was shifted: a trip by uid hit the next unit and a converter
 * could not be tripped at all (CEN SEN case: the trip of PFV CEME
 * tripped a 3 MW injection).  Every generator is now registered in
 * generator_array order.
 */
#include <memory>
#include <string>

#include <doctest/doctest.h>
#include <gtopt_stability/simulation.hpp>
#include <gtopt_stability/switching.hpp>

#include "error_of.hpp"

using namespace gtopt::stab;

namespace
{

/// 4-bus radial-ring: a REGC_A converter (uid 7) FIRST in
/// generator_array, then a GENCLS (uid 3), then the slack GENCLS (uid 1).
const char* const k_net = R"({
  "options": {"s_base": 100, "f_base": 50},
  "bus_array": [
    {"uid": 1, "name": "B1", "type": "slack"},
    {"uid": 2, "name": "B2", "type": "pv"},
    {"uid": 3, "name": "B3", "type": "pv"},
    {"uid": 4, "name": "B4", "type": "pq"}],
  "line_array": [
    {"uid": 1, "name": "L12", "bus_a": 1, "bus_b": 2, "r": 0.01, "x": 0.1},
    {"uid": 2, "name": "L24", "bus_a": 2, "bus_b": 4, "r": 0.01, "x": 0.1},
    {"uid": 3, "name": "L34", "bus_a": 3, "bus_b": 4, "r": 0.01, "x": 0.1},
    {"uid": 4, "name": "L13", "bus_a": 1, "bus_b": 3, "r": 0.01, "x": 0.1}],
  "generator_array": [
    {"uid": 7, "name": "PVC", "bus": 2, "pgen": 30, "v_set": 1.01},
    {"uid": 3, "name": "GM", "bus": 3, "pgen": 40, "v_set": 1.01},
    {"uid": 1, "name": "GA", "bus": 1, "pgen": 50, "v_set": 1.02}],
  "demand_array": [
    {"uid": 1, "name": "D4", "bus": 4, "p": 110, "q": 20}]
})";

std::string dyn_with(const std::string& events)
{
  return R"({
  "gencls_array": [
    {"uid": 1, "name": "GM.m", "generator": 3, "h": 4.0, "d": 1.0,
     "xdp": 0.2},
    {"uid": 2, "name": "GA.m", "generator": 1, "h": 5.0, "d": 1.0,
     "xdp": 0.2}],
  "regca_array": [
    {"uid": 1, "name": "PVC.rg", "generator": 7, "mbase": 100,
     "lvplsw": 1, "tg": 0.02, "rrpwr": 10, "brkpt": 0.9, "zerox": 0.4,
     "lvpl1": 1.22, "volim": 1.2, "lvpnt1": 0.8, "lvpnt0": 0.4,
     "iolim": -1.3, "tfltr": 0.02, "khv": 0.7, "iqrmax": 99,
     "iqrmin": -99}],
  "event_array": [)"
      + events + "]}";
}

std::unique_ptr<Simulation> build(const std::string& events)
{
  auto nc = parse_network_case(std::string {k_net});
  REQUIRE_MESSAGE(nc.has_value(), gtopt::stab::test::error_of(nc));
  auto dyn = parse_dynamic_system(dyn_with(events));
  REQUIRE_MESSAGE(dyn.has_value(), gtopt::stab::test::error_of(dyn));
  auto sim = Simulation::build(*nc, *dyn);
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  return std::move(*sim);
}

std::string trip(int uid)
{
  return R"({"uid": 1, "name": "trip", "time": 0.2,
             "type": "generator_trip", "generator": )"
      + std::to_string(uid) + "}";
}

/// The single trip_generator record of the log.
const SwitchingEvent* trip_record(const TopologyManager& topo)
{
  const SwitchingEvent* out = nullptr;
  for (const auto& e : topo.events()) {
    if (e.action == "trip_generator") {
      CHECK(out == nullptr);
      out = &e;
    }
  }
  return out;
}

}  // namespace

TEST_CASE(
    "generator_trip: the topology index is the generator_array position")  // NOLINT
{
  auto sim = build(trip(3));
  const auto& topo = sim->topology();
  REQUIRE(topo.num_generators() == 3);  // the converter is registered too
  CHECK(topo.generator_name(0) == "PVC");
  CHECK(topo.generator_name(1) == "GM");
  CHECK(topo.generator_name(2) == "GA");
  CHECK(topo.generator_machine(0) == nullptr);
  CHECK(topo.generator_machine(1) != nullptr);
}

TEST_CASE(
    "generator_trip: a synchronous unit after a converter trips by uid")  // NOLINT
{
  auto sim = build(trip(3));
  SimulationOptions opts;
  opts.t_end = 1.0;
  Trajectory traj;
  auto rep = sim->run(opts, traj);
  REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
  const auto& topo = sim->topology();
  const auto* e = trip_record(topo);
  REQUIRE(e != nullptr);
  CHECK(e->target == "GM");
  CHECK(e->amount_mw == doctest::Approx(40.0).epsilon(1e-3));
  CHECK(topo.generator_connected(0));
  CHECK_FALSE(topo.generator_connected(1));
  CHECK(topo.generator_connected(2));
  // 40 MW lost: the remaining machine slows down
  const auto dw = traj.series("GA.dw");
  REQUIRE_FALSE(dw.empty());
  CHECK(dw.back() < -1e-4);
}

TEST_CASE("generator_trip: a converter generator can be tripped")  // NOLINT
{
  auto sim = build(trip(7));
  SimulationOptions opts;
  opts.t_end = 1.0;
  Trajectory traj;
  auto rep = sim->run(opts, traj);
  REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
  const auto& topo = sim->topology();
  const auto* e = trip_record(topo);
  REQUIRE(e != nullptr);
  CHECK(e->target == "PVC");
  CHECK(e->detail == "converter");
  CHECK_FALSE(topo.generator_connected(0));
  CHECK(topo.generator_connected(1));
  CHECK(topo.generator_connected(2));
  // 30 MW of converter output lost: both machines slow down
  const auto dw_a = traj.series("GA.dw");
  const auto dw_m = traj.series("GM.dw");
  REQUIRE_FALSE(dw_a.empty());
  REQUIRE_FALSE(dw_m.empty());
  CHECK(dw_a.back() < -1e-4);
  CHECK(dw_m.back() < -1e-4);
}

TEST_CASE(
    "generation_reduce: a converter has no mechanical power to reduce")  // NOLINT
{
  auto sim = build(R"({"uid": 1, "name": "red", "time": 0.2,
                       "type": "generation_reduce", "generator": 7,
                       "fraction": 0.5})");
  SimulationOptions opts;
  opts.t_end = 0.5;
  Trajectory traj;
  auto rep = sim->run(opts, traj);
  REQUIRE_FALSE(rep.has_value());
  CHECK(gtopt::stab::test::error_of(rep).find("PVC") != std::string::npos);
}
