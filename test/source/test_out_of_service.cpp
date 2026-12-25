// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      test_out_of_service.cpp
 * @brief     Generators out of service (`StabGenerator::active = false`,
 *            out_of_service.hpp): the helpers, the JSON flag, the case
 *            build (CLI / --check) = a unit taken off the load flow and
 *            tripped at t = 0 by hand, bit for bit, and the oracle's
 *            in_service = 0 = the flag in the case, bit for bit; the
 *            small-signal analysis with a unit out = the unit removed
 */
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <span>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt_stability/out_of_service.hpp>
#include <gtopt_stability/simulation.hpp>
#include <gtopt_stability/small_signal.hpp>
#include <gtopt_stability/stability_env.hpp>

#include "error_of.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::error_of;
using gtopt::stab::test::load_case;

namespace
{

StabGenerator& oos_gen(NetworkCase& nc, gtopt::Uid uid)
{
  for (auto& g : nc.generator_array) {
    if (g.uid == uid) {
      return g;
    }
  }
  throw std::runtime_error("no such generator");
}

const StabBus& oos_bus(const NetworkCase& nc, gtopt::Uid uid)
{
  for (const auto& b : nc.bus_array) {
    if (b.uid == uid) {
      return b;
    }
  }
  throw std::runtime_error("no such bus");
}

/// Kundur EDAC (G1 trips at 1 s) at the oracle test's point: loads x0.7,
/// G1 = G2 = 450 MW, G4 = 750 MW, G3 the slack; it survives G2 out.
gtopt::stab::test::LoadedCase oos_kundur()
{
  auto c = load_case("kundur_k2a/k2a.json", "kundur_edac/k2a_edac.dyn.json");
  for (auto& d : c.net.demand_array) {
    d.p *= 0.7;
    d.q *= 0.7;
  }
  oos_gen(c.net, 1).pgen = 450.0;
  oos_gen(c.net, 2).pgen = 450.0;
  oos_gen(c.net, 4).pgen = 750.0;
  return c;
}

Trajectory oos_run(const NetworkCase& nc, const DynamicSystem& dyn)
{
  auto sim = Simulation::build(nc, dyn);
  REQUIRE_MESSAGE(sim.has_value(), error_of(sim));
  SimulationOptions opts;
  opts.t_end = 5.0;
  opts.output_dt = 0.01;
  Trajectory traj;
  const auto rep = (*sim)->run(opts, traj);
  REQUIRE_MESSAGE(rep.has_value(), error_of(rep));
  return traj;
}

/// @p c without generator @p uid: off the network and every dyn record
/// of it gone, its bus a pq bus (nothing else holds it in Kundur)
gtopt::stab::test::LoadedCase oos_removed(gtopt::stab::test::LoadedCase c,
                                          gtopt::Uid uid)
{
  const auto bus = oos_gen(c.net, uid).bus;
  std::erase_if(c.net.generator_array,
                [uid](const StabGenerator& g) { return g.uid == uid; });
  for (auto& b : c.net.bus_array) {
    if (b.uid == bus) {
      b.type = "pq";
    }
  }
  const auto of = [uid](const auto& r) { return r.generator == uid; };
  std::erase_if(c.dyn.sixth_array, of);
  std::erase_if(c.dyn.sexs_array, of);
  std::erase_if(c.dyn.tgov1_array, of);
  std::erase_if(c.dyn.stab1_array, of);
  return c;
}

SmallSignalResult oos_small_signal(const NetworkCase& nc,
                                   const DynamicSystem& dyn)
{
  auto sim = Simulation::build(nc, dyn);
  REQUIRE_MESSAGE(sim.has_value(), error_of(sim));
  SmallSignalOptions o;
  o.method = EigenMethod::dense;
  auto r = small_signal_at(**sim, 0.0, SimulationOptions {}, o);
  REQUIRE_MESSAGE(r.has_value(), error_of(r));
  return std::move(*r);
}

std::vector<Complex> oos_eigenvalues(const SmallSignalResult& r)
{
  std::vector<Complex> l;
  l.reserve(r.modes.size());
  for (const auto& m : r.modes) {
    l.push_back(m.lambda);
  }
  return l;
}

}  // namespace

TEST_CASE("out of service: the helpers")  // NOLINT
{
  NetworkCase nc;
  nc.bus_array = {
      StabBus {.uid = 1, .name = "b1", .type = "slack"},
      StabBus {.uid = 2, .name = "b2", .type = "pv"},
      StabBus {.uid = 3, .name = "b3", .type = "pv"},
  };
  nc.generator_array = {
      StabGenerator {.uid = 1, .name = "g1", .bus = 1, .v_set = 1.0},
      StabGenerator {.uid = 2,
                     .name = "g2",
                     .active = false,
                     .bus = 2,
                     .pgen = 80.0,
                     .qgen = 5.0,
                     .v_set = 1.02},
      StabGenerator {.uid = 3, .name = "g3", .active = true, .bus = 3},
      StabGenerator {
          .uid = 4, .name = "g4", .active = true, .bus = 3, .v_set = 1.0},
  };
  CHECK_FALSE(out_of_service(nc.generator_array[0]));  // unset: in
  CHECK(out_of_service(nc.generator_array[1]));
  CHECK_FALSE(out_of_service(nc.generator_array[2]));  // explicit true
  CHECK(any_out_of_service(nc));
  CHECK(out_of_service_pending(nc));

  apply_out_of_service(nc);
  const auto& g2 = nc.generator_array[1];
  CHECK(g2.pgen == 0.0);
  CHECK(g2.qgen.value_or(-1.0) == 0.0);
  CHECK_FALSE(g2.v_set.has_value());
  CHECK(g2.active == gtopt::OptBool {false});  // still out of service
  CHECK(oos_bus(nc, 1).type.value_or("") == "slack");  // held by g1
  CHECK(oos_bus(nc, 2).type.value_or("") == "pq");  // g2 held it
  CHECK(oos_bus(nc, 3).type.value_or("") == "pv");  // g4 holds it
  CHECK_FALSE(out_of_service_pending(nc));

  // idempotent
  const auto once = nc;
  apply_out_of_service(nc);
  CHECK(nc.bus_array[1].type == once.bus_array[1].type);
  CHECK(nc.generator_array[1].pgen == once.generator_array[1].pgen);

  std::vector<Event> events;
  append_out_of_service_trips(nc, events);
  REQUIRE(events.size() == 1);
  CHECK(events[0].type == "generator_trip");
  CHECK(events[0].time == 0.0);
  CHECK(events[0].generator.value_or(-1) == 2);
  CHECK(events[0].name == "out_of_service_g2");
  CHECK(events[0].name == out_of_service_event_name(g2));

  {
    // no unit out of service: nothing pending, no events
    NetworkCase in;
    in.bus_array = {StabBus {.uid = 1, .name = "b1", .type = "pv"}};
    in.generator_array = {StabGenerator {.uid = 1, .name = "g1", .bus = 1}};
    CHECK_FALSE(any_out_of_service(in));
    CHECK_FALSE(out_of_service_pending(in));  // the unheld pv is not ours
    std::vector<Event> none;
    append_out_of_service_trips(in, none);
    CHECK(none.empty());
  }
}

TEST_CASE("out of service: the JSON flag")  // NOLINT
{
  const auto nc = parse_network_case(R"({
    "options": {"s_base": 100},
    "bus_array": [{"uid": 1, "name": "b1", "type": "slack"}],
    "generator_array": [
      {"uid": 1, "name": "g1", "bus": 1, "pgen": 0, "v_set": 1.0},
      {"uid": 2, "name": "g2", "active": false, "bus": 1, "pgen": 10},
      {"uid": 3, "name": "g3", "active": true, "bus": 1, "pgen": 0}
    ]
  })");
  REQUIRE_MESSAGE(nc.has_value(), error_of(nc));
  REQUIRE(nc->generator_array.size() == 3);
  CHECK_FALSE(nc->generator_array[0].active.has_value());
  CHECK(out_of_service(nc->generator_array[1]));
  CHECK(nc->generator_array[2].active == gtopt::OptBool {true});
}

TEST_CASE(
    "out of service: the case build = off the load flow and tripped at "
    "t = 0")  // NOLINT
{
  // the CLI / --check path (Simulation::build) with the flag, against the
  // same unit taken off the load flow and tripped at t = 0 by hand (the
  // event the build adds, under the same name): bit for bit
  const auto c = oos_kundur();
  auto flagged = c.net;
  oos_gen(flagged, 2).active = false;
  const auto with_flag = oos_run(flagged, c.dyn);

  auto by_hand = c.net;
  auto& g2 = oos_gen(by_hand, 2);
  g2.pgen = 0.0;
  g2.qgen = 0.0;
  g2.v_set.reset();
  for (auto& b : by_hand.bus_array) {
    if (b.uid == g2.bus) {
      b.type = "pq";
    }
  }
  auto dyn = c.dyn;
  dyn.event_array.push_back(Event {
      .uid = 99,
      .name = out_of_service_event_name(g2),
      .time = 0.0,
      .type = "generator_trip",
      .generator = 2,
  });
  const auto tripped = oos_run(by_hand, dyn);

  CHECK(with_flag.names == tripped.names);
  CHECK(with_flag.t == tripped.t);
  CHECK(with_flag.z == tripped.z);

  // and it is not the case with G2 in service
  const auto in_service = oos_run(c.net, c.dyn);
  CHECK(in_service.z != with_flag.z);
}

TEST_CASE("out of service: oracle in_service 0 equals the flag")  // NOLINT
{
  // StabilityEnv: a case with G2 `active = false` and the case with G2
  // set out of service through set_generators (point_case, then a
  // rebind) give the same result, bit for bit (cold load-flow starts:
  // each point = a fresh build)
  const auto c = oos_kundur();
  const EnvOptions eo {.load_flow_start = LoadFlowStart::cold};
  OracleOptions oo;
  oo.t_end = 8.0;

  auto flagged = c.net;
  oos_gen(flagged, 2).active = false;
  auto a = StabilityEnv::build(flagged, c.dyn, eo);
  REQUIRE(a.has_value());
  REQUIRE((*a)->initialize().has_value());
  const auto ra = (*a)->solve({}, oo);
  REQUIRE(ra.has_value());

  auto b = StabilityEnv::build(c.net, c.dyn, eo);
  REQUIRE(b.has_value());
  const auto g2 = (*b)->lookup_generator(2);
  REQUIRE(g2.has_value());
  const std::array<int, 1> idx {g2.value_or(-1)};
  const std::array<double, 1> p {450.0 / (*b)->sbase()};
  const std::array<double, 1> q {0.0};
  const std::array<std::uint8_t, 1> on {1};
  const std::array<std::uint8_t, 1> off {0};
  // in service first, with the Q the oracle sets (0: G2 holds its v_set)
  REQUIRE((*b)->set_generators(idx, p, q, on).has_value());
  REQUIRE((*b)->initialize().has_value());
  const auto rin = (*b)->solve({}, oo);
  REQUIRE(rin.has_value());
  REQUIRE((*b)->set_generators(idx, p, q, off).has_value());
  const auto init = (*b)->initialize();
  REQUIRE(init.has_value());
  const auto rb = (*b)->solve({}, oo);
  REQUIRE(rb.has_value());

  CHECK(ra->nadir.value == rb->nadir.value);
  CHECK(ra->nadir.t == rb->nadir.t);
  CHECK(ra->angle.value == rb->angle.value);
  CHECK(ra->rocof.value == rb->rocof.value);
  CHECK(ra->voltage.value == rb->voltage.value);
  CHECK(ra->stable == rb->stable);
  CHECK(ra->shed_mw == rb->shed_mw);
  CHECK(ra->stats.steps == rb->stats.steps);
  // G2 out raises the nadir margin here (constant-impedance loads, see
  // test_oracle_plugin.cpp): the flag took effect
  CHECK(ra->nadir.value > rin->nadir.value);

  {
    // back in service through the oracle = the case without the flag
    REQUIRE((*a)->set_generators(idx, p, q, on).has_value());
    REQUIRE((*a)->initialize().has_value());
    const auto back = (*a)->solve({}, oo);
    REQUIRE(back.has_value());
    CHECK(back->nadir.value == rin->nadir.value);
    CHECK(back->voltage.value == rin->voltage.value);
  }
}

TEST_CASE("out of service: small-signal = the unit removed")  // NOLINT
{
  // small_signal_at(t = 0) with G2 `active = false` and with G2 removed
  // (network + dyn records): the same states and the same state matrix.
  // Not bit for bit: the flagged case keeps G2's unknowns, frozen, in its
  // DAE, so the algebraic elimination factors a different (larger)
  // matrix; A and the eigenvalues agree to 1e-9 relative.
  const auto c = oos_kundur();
  auto flagged = c.net;
  oos_gen(flagged, 2).active = false;
  const auto out = oos_small_signal(flagged, c.dyn);
  const auto rem = oos_removed(c, 2);
  const auto removed = oos_small_signal(rem.net, rem.dyn);

  REQUIRE(out.states.size() == removed.states.size());
  for (std::size_t i = 0; i < out.states.size(); ++i) {
    CAPTURE(i);
    CHECK(out.states[i].name == removed.states[i].name);
    CHECK(out.states[i].device == removed.states[i].device);
  }
  REQUIRE(out.a.size() == removed.a.size());
  double a_max = 0.0;
  for (const double v : removed.a) {
    a_max = std::max(a_max, std::abs(v));
  }
  for (std::size_t i = 0; i < out.a.size(); ++i) {
    CAPTURE(i);
    CHECK(std::abs(out.a[i] - removed.a[i]) <= 1e-9 * a_max);
  }
  // every eigenvalue has its twin (nearest match: a sort could pair two
  // modes of nearly equal real part crosswise)
  const auto l_out = oos_eigenvalues(out);
  const auto l_rem = oos_eigenvalues(removed);
  REQUIRE(l_out.size() == l_rem.size());
  for (const auto& l : l_out) {
    CAPTURE(l.real());
    CAPTURE(l.imag());
    double d_min = std::numeric_limits<double>::infinity();
    for (const auto& r : l_rem) {
      d_min = std::min(d_min, std::abs(l - r));
    }
    CHECK(d_min <= 1e-8 * (1.0 + std::abs(l)));
  }

  // G2 in service has its own states (machine and controllers)
  const auto in = oos_small_signal(c.net, c.dyn);
  CHECK(in.states.size() > out.states.size());
}
