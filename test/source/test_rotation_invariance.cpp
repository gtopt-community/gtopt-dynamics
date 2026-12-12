// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * The neutral angle mode.  Without an infinite bus the RMS equations
 * are equivariant under a common rotation R (every machine angle +theta,
 * every bus phasor times e^{j theta}): the device rows do not change and
 * the current-balance rows rotate with the phasors, phi(R z) = R phi(z).
 * At the steady state (phi = 0) that gives J r = 0 for the rotation
 * tangent r, so the state matrix has the eigenvalue 0 with
 * the rigid eigenvector and a flat start never drifts.  Pinned for every
 * device: unmodeled units as constant P / I / Z injections, ZIP loads,
 * GENROU, GENSAL, D = 0, no controllers (the CEN 2026-12-06 diagnosis:
 * the +1.28 /s mode of the SEN flat run is the constant-power
 * equivalent's, not a broken frame).
 */
#include <cmath>
#include <string>
#include <utility>

#include <doctest/doctest.h>
#include <gtopt_stability/validate_case.hpp>

#include "error_of.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::rotation_check;

namespace
{

const char* const k_net = R"({
  "options": {"s_base": 100, "f_base": 50},
  "bus_array": [
    {"uid": 1, "name": "B1", "type": "slack"},
    {"uid": 2, "name": "B2", "type": "pv"},
    {"uid": 3, "name": "B3", "type": "pv"},
    {"uid": 4, "name": "B4", "type": "pq", "b_shunt": 10},
    {"uid": 5, "name": "B5", "type": "pq"}],
  "line_array": [
    {"uid": 1, "name": "L14", "bus_a": 1, "bus_b": 4, "r": 0.01, "x": 0.1, "b": 0.02},
    {"uid": 2, "name": "L24", "bus_a": 2, "bus_b": 4, "r": 0.02, "x": 0.15, "b": 0.03},
    {"uid": 3, "name": "T35", "bus_a": 3, "bus_b": 5, "r": 0.0, "x": 0.08, "tap": 1.02, "shift": 30.0},
    {"uid": 4, "name": "L45", "bus_a": 4, "bus_b": 5, "r": 0.015, "x": 0.12},
    {"uid": 5, "name": "L12", "bus_a": 1, "bus_b": 2, "r": 0.01, "x": 0.2}],
  "generator_array": [
    {"uid": 1, "name": "G1", "bus": 1, "pgen": 0, "v_set": 1.03},
    {"uid": 2, "name": "G2", "bus": 2, "pgen": 60, "v_set": 1.02},
    {"uid": 3, "name": "G3", "bus": 3, "pgen": 90, "v_set": 1.01}],
  "demand_array": [
    {"uid": 1, "name": "D4", "bus": 4, "p": 150, "q": 40},
    {"uid": 2, "name": "D5", "bus": 5, "p": 60, "q": 10}]
})";

std::string dyn_json(const std::string& unmodeled)
{
  return R"({
  "options": {"unmodeled_generator": ")"
      + unmodeled + R"("},
  "genrou_array": [
    {"uid": 1, "name": "r1", "generator": 1, "mbase": 200, "td0p": 8.0, "td0pp": 0.03,
     "tq0p": 0.4, "tq0pp": 0.05, "h": 5.0, "d": 0.0, "xd": 1.8, "xq": 1.7, "xdp": 0.3,
     "xqp": 0.55, "xdpp": 0.25, "xl": 0.2, "s10": 0.1, "s12": 0.5, "ra": 0.003}],
  "gensal_array": [
    {"uid": 2, "name": "sal2", "generator": 2, "mbase": 90, "td0p": 5.0, "td0pp": 0.05,
     "tq0pp": 0.1, "h": 3.5, "d": 0.0, "xd": 1.2, "xq": 0.7, "xdp": 0.3, "xdpp": 0.2,
     "xl": 0.12, "s10": 0.1, "s12": 0.4, "ra": 0.002}],
  "zip_load_array": [
    {"uid": 1, "name": "z4", "demand": 1, "pz": 0.3, "pi": 0.3, "pp": 0.4,
     "qz": 0.5, "qi": 0.2, "qp": 0.3}]
})";
}

}  // namespace

TEST_CASE("Common rotation: phi invariant, J r = 0, flat start")  // NOLINT
{
  for (const std::string u :
       {"constant_power", "constant_current", "constant_impedance"})
  {
    CAPTURE(u);
    auto net = parse_network_case(k_net);
    auto dyn = parse_dynamic_system(dyn_json(u));
    REQUIRE_MESSAGE(net.has_value(), gtopt::stab::test::error_of(net));
    REQUIRE_MESSAGE(dyn.has_value(), gtopt::stab::test::error_of(dyn));
    auto sim = Simulation::build(*net, *dyn);
    REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
    CHECK((*sim)->init_residual() < 1e-10);
    const auto& pb = (*sim)->problem();

    SUBCASE("at the steady state")
    {
      const auto z0 = (*sim)->initial_state();
      for (const double theta : {0.3, -1.1, 2.5}) {
        const auto rc = rotation_check(pb, z0, 0.0, theta);
        CHECK(rc.r_norm > 0.5);  // the direction is not trivial
        CHECK(rc.phi_change < 1e-10);
        CHECK(rc.jr < 1e-7);
      }
    }

    SUBCASE("away from it (invariance is global, not only at z0)")
    {
      std::vector<double> z((*sim)->initial_state().begin(),
                            (*sim)->initial_state().end());
      for (std::size_t i = 0; i < z.size(); ++i) {
        const double w = std::sin((1.3 * static_cast<double>(i)) + 0.7);
        z[i] += 0.02 * w * std::max(0.1, std::abs(z[i]));
      }
      const auto rc = rotation_check(pb, z, 0.5, 0.8);
      CHECK(rc.phi_change < 1e-10);
      CHECK(rc.jr < 1e-7);
    }

    SUBCASE("flat start: no drift over 10 s")
    {
      SimulationOptions opts;
      opts.t_end = 10.0;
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
      CHECK(drift < 1e-8);
    }
  }
}

TEST_CASE("Common rotation: an infinite bus anchors the angle")  // NOLINT
{
  // the check must detect a broken invariance: an ideal source at B1
  // (GENCLS with H = 0) holds its phasor, so a rotation changes phi
  auto net = parse_network_case(k_net);
  auto dyn = parse_dynamic_system(R"({
  "gencls_array": [
    {"uid": 1, "name": "c1", "generator": 1, "h": 0.0, "xdp": 0.0001}],
  "gensal_array": [
    {"uid": 2, "name": "sal2", "generator": 2, "mbase": 90, "td0p": 5.0, "td0pp": 0.05,
     "tq0pp": 0.1, "h": 3.5, "d": 0.0, "xd": 1.2, "xq": 0.7, "xdp": 0.3, "xdpp": 0.2,
     "xl": 0.12, "s10": 0.1, "s12": 0.4, "ra": 0.002}],
  "options": {"unmodeled_generator": "constant_power"}
})");
  REQUIRE_MESSAGE(net.has_value(), gtopt::stab::test::error_of(net));
  REQUIRE_MESSAGE(dyn.has_value(), gtopt::stab::test::error_of(dyn));
  auto sim = Simulation::build(*net, *dyn);
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  const auto rc =
      rotation_check((*sim)->problem(), (*sim)->initial_state(), 0.0, 0.3);
  CHECK(rc.phi_change > 1e-3);
  CHECK(rc.jr > 1e-3);
}

TEST_CASE(
    "validate_case: large constant-power unmodeled share warns")  // NOLINT
{
  // G3 (90 MW) is unmodeled: 90 / 150 MW = 60 % > 20 %
  auto net = parse_network_case(k_net);
  REQUIRE_MESSAGE(net.has_value(), gtopt::stab::test::error_of(net));
  for (const std::string u :
       {"constant_power", "constant_current", "constant_impedance"})
  {
    CAPTURE(u);
    auto dyn = parse_dynamic_system(dyn_json(u));
    REQUIRE_MESSAGE(dyn.has_value(), gtopt::stab::test::error_of(dyn));
    const auto r = validate_case(*net, *dyn);
    CHECK(r.ok());
    CHECK(count_rule(r, "share.unmodeled_constant_power")
          == (u == "constant_power" ? 1U : 0U));
  }
  // below the threshold: G3 scheduled at 20 of 80 MW (25 %) warns,
  // 10 of 70 MW (14 %) does not
  for (const auto& [p3, n] : {std::pair {20.0, 1U}, std::pair {10.0, 0U}}) {
    auto n2 = *net;
    n2.generator_array[2].pgen = p3;
    auto dyn = parse_dynamic_system(dyn_json("constant_power"));
    REQUIRE(dyn.has_value());
    CHECK(count_rule(validate_case(n2, *dyn), "share.unmodeled_constant_power")
          == n);
  }
}
