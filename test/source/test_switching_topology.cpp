// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * Dynamic topology (switching.hpp), unit tier: a switched branch gives
 * the residual and Jacobian of the network built without it, the LU
 * keeps its symbolic analysis and only refactors, a ring opened twice
 * splits into two islands, and an island without a source is frozen and
 * flagged instead of failing.
 */
#include <cmath>
#include <string>
#include <string_view>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt_stability/simulation.hpp>
#include <gtopt_stability/switching.hpp>

#include "error_of.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::load_case;

namespace
{

/// 4-bus ring 1-2-3-4-1 (100 MVA, 50 Hz): GENCLS at 1 (slack) and, when
/// `second_machine`, at 3; constant-impedance loads at 2 and 4.
std::string_view ring_net()
{
  return R"({
  "options": {"s_base": 100, "f_base": 50},
  "bus_array": [
    {"uid": 1, "name": "R1", "type": "slack"},
    {"uid": 2, "name": "R2", "type": "pq"},
    {"uid": 3, "name": "R3", "type": "pv"},
    {"uid": 4, "name": "R4", "type": "pq"}
  ],
  "line_array": [
    {"uid": 1, "name": "R1-R2", "bus_a": 1, "bus_b": 2, "r": 0.01, "x": 0.1},
    {"uid": 2, "name": "R2-R3", "bus_a": 2, "bus_b": 3, "r": 0.01, "x": 0.1},
    {"uid": 3, "name": "R3-R4", "bus_a": 3, "bus_b": 4, "r": 0.01, "x": 0.1},
    {"uid": 4, "name": "R4-R1", "bus_a": 4, "bus_b": 1, "r": 0.01, "x": 0.1}
  ],
  "generator_array": [
    {"uid": 1, "name": "GA", "bus": 1, "pgen": 60, "v_set": 1.02},
    {"uid": 2, "name": "GB", "bus": 3, "pgen": 40, "v_set": 1.01}
  ],
  "demand_array": [
    {"uid": 1, "name": "D2", "bus": 2, "p": 50, "q": 10},
    {"uid": 2, "name": "D4", "bus": 4, "p": 50, "q": 10}
  ]
})";
}

std::string ring_dyn(bool second_machine, const std::string& events)
{
  std::string gb = second_machine
      ? R"(, {"uid": 2, "name": "GB.m", "generator": 2, "h": 4.0,
             "d": 1.0, "xdp": 0.2})"
      : "";
  return std::string {R"({
  "options": {"unmodeled_generator": "constant_power"},
  "gencls_array": [
    {"uid": 1, "name": "GA.m", "generator": 1, "h": 5.0, "d": 1.0,
     "xdp": 0.2})"}
  + gb + R"(],
  "event_array": [)"
      + events + "]}";
}

std::unique_ptr<Simulation> build_ring(bool second_machine,
                                       const std::string& events)
{
  auto nc = parse_network_case(std::string {ring_net()});
  REQUIRE_MESSAGE(nc.has_value(), gtopt::stab::test::error_of(nc));
  auto dyn = parse_dynamic_system(ring_dyn(second_machine, events));
  REQUIRE_MESSAGE(dyn.has_value(), gtopt::stab::test::error_of(dyn));
  auto sim = Simulation::build(*nc, *dyn);
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  return std::move(*sim);
}

double max_abs_diff(const std::vector<double>& a, const std::vector<double>& b)
{
  double m = 0.0;
  for (std::size_t i = 0; i < a.size(); ++i) {
    m = std::max(m, std::abs(a[i] - b[i]));
  }
  return m;
}

}  // namespace

TEST_CASE(
    "switching: a tripped branch equals the network built without it")  // NOLINT
{
  auto c = load_case("kundur_k2a/k2a.json", "kundur_k2a/k2a.dyn.json");
  c.dyn.event_array.clear();
  auto switched = Simulation::build(c.net, c.dyn);
  REQUIRE_MESSAGE(switched.has_value(), gtopt::stab::test::error_of(switched));

  auto net_off = c.net;
  net_off.line_array[2].active = false;  // L7-8-1
  // the load flow of the reduced network is another point: compare the
  // two problems at the same z (the switched one's)
  auto scratch = Simulation::build(net_off, c.dyn);
  REQUIRE_MESSAGE(scratch.has_value(), gtopt::stab::test::error_of(scratch));

  auto& ps = (*switched)->problem();
  auto& pr = (*scratch)->problem();
  REQUIRE(ps.size() == pr.size());
  REQUIRE(ps.pattern().nnz() == pr.pattern().nnz());

  std::vector<double> z((*switched)->initial_state().begin(),
                        (*switched)->initial_state().end());
  auto& topo = (*switched)->topology();
  topo.post(SwitchAction {
      .kind = SwitchAction::Kind::open_branch,
      .target = 2,
      .source = "test",
  });
  const auto rows = topo.apply(1.0, z);
  REQUIRE(rows.has_value());
  CHECK_FALSE(*rows);  // a branch only: no frozen rows
  REQUIRE(topo.islands().size() == 1);

  // The network device (device 0) stamps Y·V: equal residuals at several
  // voltage vectors mean equal admittance matrices.  (The rest of the
  // two problems differ: loads and machines initialise from different
  // load flows.)
  const auto n = static_cast<std::size_t>(ps.size());
  const auto& net_s = *ps.devices()[0];
  const auto& net_r = *pr.devices()[0];
  REQUIRE(net_s.model() == "network");
  REQUIRE(net_r.model() == "network");
  for (int k = 0; k < 5; ++k) {
    std::vector<double> zk(z);
    for (std::size_t i = 0; i < n; ++i) {
      zk[i] += 0.01 * std::sin(static_cast<double>((k + 1) * (i + 3)));
    }
    std::vector<double> phi_s(n, 0.0);
    std::vector<double> phi_r(n, 0.0);
    net_s.residual(1.0, zk, phi_s);
    net_r.residual(1.0, zk, phi_r);
    CHECK(max_abs_diff(phi_s, phi_r) <= 1e-13);
  }
  // and the switched problem stays consistent after a reinit
  DaeLinearSolver lu;
  REQUIRE(lu.setup(ps.pattern(), "builtin").has_value());
  std::vector<double> zdot(n);
  auto ri = reinit_algebraic(ps, 1.0, z, zdot, lu);
  REQUIRE_MESSAGE(ri.has_value(), gtopt::stab::test::error_of(ri));

  // closing it again restores the original residual
  topo.post(SwitchAction {
      .kind = SwitchAction::Kind::close_branch,
      .target = 2,
      .source = "test",
  });
  REQUIRE(topo.apply(1.5, z).has_value());
  std::vector<double> phi_0(n);
  ps.phi(0.0, (*switched)->initial_state(), phi_0);
  double res = 0.0;
  for (const double v : phi_0) {
    res = std::max(res, std::abs(v));
  }
  CHECK(res <= (*switched)->init_residual() + 1e-12);
  CHECK(topo.events().size() == 2);
}

TEST_CASE(
    "switching: the LU keeps its symbolic analysis across switches")  // NOLINT
{
  auto sim = build_ring(/*second_machine=*/true, "");
  auto& pb = sim->problem();
  DaeLinearSolver lu;
  REQUIRE(lu.setup(pb.pattern(), "builtin").has_value());
  std::vector<double> z(sim->initial_state().begin(),
                        sim->initial_state().end());
  std::vector<double> zdot(z.size());
  REQUIRE(reinit_algebraic(pb, 0.0, z, zdot, lu).has_value());
  const auto before = lu.lu_stats();
  // split the ring and isolate R2-R3 with GB: both islands keep a source
  auto& topo = sim->topology();
  for (const int k : {0, 2}) {
    topo.post(SwitchAction {
        .kind = SwitchAction::Kind::open_branch,
        .target = k,
        .source = "test",
    });
  }
  REQUIRE(topo.apply(0.5, z).has_value());
  auto r = reinit_algebraic(pb, 0.5, z, zdot, lu);
  REQUIRE_MESSAGE(r.has_value(), gtopt::stab::test::error_of(r));
  CHECK(lu.analyzes() == 1);
  const auto after = lu.lu_stats();
  CHECK(after.factors + after.refactors > before.factors + before.refactors);
  CHECK(algebraic_residual(pb, 0.5, z) <= 1e-10);
}

TEST_CASE("switching: a ring opened twice splits into two islands")  // NOLINT
{
  auto sim = build_ring(/*second_machine=*/true, "");
  auto& topo = sim->topology();
  std::vector<double> z(sim->initial_state().begin(),
                        sim->initial_state().end());
  REQUIRE(topo.islands().size() == 1);

  topo.post({.kind = SwitchAction::Kind::open_branch, .target = 0});
  REQUIRE(topo.apply(0.1, z).has_value());
  CHECK(topo.islands().size() == 1);  // a ring opened once stays whole

  topo.post({.kind = SwitchAction::Kind::open_branch, .target = 2});
  REQUIRE(topo.apply(0.2, z).has_value());
  REQUIRE(topo.islands().size() == 2);
  const auto isl = topo.bus_island();
  CHECK(isl[0] == isl[3]);  // {R1, R4}
  CHECK(isl[1] == isl[2]);  // {R2, R3}
  CHECK(isl[0] != isl[1]);
  for (const auto& i : topo.islands()) {
    CHECK(i.energised);
    CHECK(i.machines == 1);
  }
  // the split is logged with each island's Pm, load and imbalance [MW]
  int logged = 0;
  for (const auto& e : topo.events()) {
    logged += e.action == "island" ? 1 : 0;
  }
  CHECK(logged == 2);
}

TEST_CASE(
    "switching: an island without a source is frozen and flagged")  // NOLINT
{
  // GB is a fixed injection here (no machine): opening R1-R2 and R3-R4
  // leaves {R2, R3} without a voltage source
  auto sim = build_ring(/*second_machine=*/false,
                        R"({"uid": 1, "name": "open12", "time": 0.5,
                            "type": "line_trip", "line": 1},
                           {"uid": 2, "name": "open34", "time": 0.5,
                            "type": "line_trip", "line": 3})");
  SimulationOptions opts;
  opts.t_end = 2.0;
  Trajectory traj;
  auto rep = sim->run(opts, traj);
  REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
  const auto& topo = sim->topology();
  REQUIRE(topo.islands().size() == 2);
  CHECK_FALSE(topo.bus_energised(1));
  CHECK_FALSE(topo.bus_energised(2));
  CHECK(topo.bus_energised(0));
  CHECK(topo.bus_energised(3));
  // the dead island's buses read 0 V; the live island keeps simulating
  const auto v2 = traj.vmag("R2");
  const auto v4 = traj.vmag("R4");
  CHECK(v2.back() == doctest::Approx(0.0));
  CHECK(v4.back() > 0.8);
  // D2 (50 MW) is reported lost in the de-energised island
  CHECK(topo.lost_mw() == doctest::Approx(50.0));
  bool flagged = false;
  for (const auto& e : topo.events()) {
    if (e.action == "island_deenergised") {
      flagged = true;
      CHECK(e.amount_mw == doctest::Approx(50.0));
    }
  }
  CHECK(flagged);
}

TEST_CASE("switching: reclosing a line re-energises the island")  // NOLINT
{
  auto sim = build_ring(/*second_machine=*/false,
                        R"({"uid": 1, "name": "open12", "time": 0.5,
                            "type": "line_trip", "line": 1},
                           {"uid": 2, "name": "open34", "time": 0.5,
                            "type": "line_trip", "line": 3},
                           {"uid": 3, "name": "close12", "time": 1.0,
                            "type": "line_close", "line": 1})");
  SimulationOptions opts;
  opts.t_end = 3.0;
  Trajectory traj;
  auto rep = sim->run(opts, traj);
  REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
  const auto& topo = sim->topology();
  CHECK(topo.islands().size() == 1);
  CHECK(topo.bus_energised(1));
  CHECK(topo.bus_energised(2));
  CHECK(traj.vmag("R2").back() > 0.8);
  bool energised = false;
  for (const auto& e : topo.events()) {
    energised = energised || e.action == "island_energised";
  }
  CHECK(energised);
}

TEST_CASE("switching: generator trip and load shedding events")  // NOLINT
{
  auto sim = build_ring(/*second_machine=*/true,
                        R"({"uid": 1, "name": "trip_GB", "time": 0.5,
                            "type": "generator_trip", "generator": 2},
                           {"uid": 2, "name": "shed_D4", "time": 0.7,
                            "type": "load_shed", "demand": 2,
                            "fraction": 0.4})");
  SimulationOptions opts;
  opts.t_end = 2.0;
  Trajectory traj;
  auto rep = sim->run(opts, traj);
  REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
  const auto& topo = sim->topology();
  CHECK_FALSE(topo.generator_connected(1));
  CHECK(topo.demand_scale(1) == doctest::Approx(0.6));
  CHECK(topo.shed_mw() == doctest::Approx(20.0));  // 0.4 · 50 MW
  // the tripped machine's states are frozen
  const auto dw = traj.series("GB.dw");
  REQUIRE(dw.size() > 60);
  CHECK(dw.back() == doctest::Approx(dw[static_cast<std::size_t>(60)]));
}
