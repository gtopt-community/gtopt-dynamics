// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * Load flow on gtopt's acpf (step 6): one slack per island, the
 * zero-impedance policy (acpf::ZeroImpedanceMode), the operating
 * point's voltage as the initial point (ΔV reported), the bus Q split
 * by acpf::split_bus_q with the Q-limit hook, the network DAE on
 * acpf::branch_blocks, and the load-flow / initialisation stage of
 * `check_case`.
 */
#include <algorithm>
#include <cmath>
#include <complex>
#include <numbers>
#include <string>

#include <doctest/doctest.h>
#include <gtopt/ac_power_flow.hpp>
#include <gtopt_stability/models/network_dae.hpp>
#include <gtopt_stability/network_util.hpp>
#include <gtopt_stability/simulation.hpp>

#include "error_of.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::load_case;
namespace acpf = gtopt::acpf;

namespace
{

/// Buses `u`, `u + 1`: a slack (or PV) unit at `u` (v_set 1.02), a
/// 50 + j10 MVA load at `u + 1`, one line x = 0.1 p.u.
void add_pair(NetworkCase& nc, gtopt::Uid u, const char* type)
{
  const auto s = std::to_string(u);
  nc.bus_array.push_back({.uid = u, .name = "b" + s, .type = type});
  nc.bus_array.push_back(
      {.uid = u + 1, .name = "b" + std::to_string(u + 1), .type = "pq"});
  nc.line_array.push_back({
      .uid = u,
      .name = "l" + s,
      .bus_a = u,
      .bus_b = u + 1,
      .r = 0.01,
      .x = 0.1,
  });
  nc.generator_array.push_back({
      .uid = u,
      .name = "g" + s,
      .bus = u,
      .pgen = 50.0,
      .v_set = 1.02,
  });
  nc.demand_array.push_back({
      .uid = u,
      .name = "d" + s,
      .bus = u + 1,
      .p = 50.0,
      .q = 10.0,
  });
}

[[nodiscard]] bool has_warning(const Simulation& sim, std::string_view part)
{
  return std::ranges::any_of(sim.warnings(),
                             [part](const std::string& w)
                             { return w.contains(part); });
}

}  // namespace

TEST_CASE("network_util: islands and the zero-impedance policy")  // NOLINT
{
  NetworkCase nc;
  add_pair(nc, 1, "slack");
  add_pair(nc, 3, "slack");
  auto isl = bus_islands(nc, std::nullopt);
  CHECK(isl.count == 2);
  CHECK(isl.of_bus == std::vector<int> {0, 0, 1, 1});
  nc.line_array.push_back({.uid = 9, .name = "tie", .bus_a = 2, .bus_b = 3});
  CHECK(zero_impedance(nc.line_array.back()));
  CHECK(bus_islands(nc, acpf::ZeroImpedanceMode::floor).count == 1);
  CHECK(bus_islands(nc, acpf::ZeroImpedanceMode::open).count == 2);
  nc.line_array.back().active = false;
  CHECK(bus_islands(nc, acpf::ZeroImpedanceMode::floor).count == 2);

  CHECK_FALSE(zero_impedance_mode(nc.options).value().has_value());
  nc.options.zero_impedance = "Floor";
  CHECK(zero_impedance_mode(nc.options).value()
        == acpf::ZeroImpedanceMode::floor);
  nc.options.zero_impedance = "merge";  // only --gtopt-case merges
  CHECK_FALSE(zero_impedance_mode(nc.options).has_value());
}

TEST_CASE("load flow: one slack per island")  // NOLINT
{
  NetworkCase nc;
  add_pair(nc, 1, "slack");
  add_pair(nc, 3, "slack");
  const auto two = solve_load_flow(nc);
  REQUIRE_MESSAGE(two.has_value(), gtopt::stab::test::error_of(two));
  CHECK(two->slacks == std::vector<int> {0, 2});
  // the two islands are equal: the same voltages, each at its own angle
  // reference
  CHECK(std::abs(two->v[0]) == doctest::Approx(1.02));
  CHECK(std::abs(two->v[1] - two->v[3]) < 1e-12);
  CHECK(std::arg(two->v[2]) == doctest::Approx(0.0));
  CHECK(two->mismatch < 1e-10);
  CHECK(two->notes.empty());

  SUBCASE("an island without a slack bus: its PV unit takes it")
  {
    nc.bus_array[2].type = "pv";
    const auto lf = solve_load_flow(nc);
    REQUIRE_MESSAGE(lf.has_value(), gtopt::stab::test::error_of(lf));
    CHECK(lf->slacks == std::vector<int> {0, 2});
    REQUIRE(lf->notes.size() == 1);
    CHECK(lf->notes[0].contains("'b3' takes it"));
    CHECK(std::abs(lf->v[3] - two->v[3]) < 1e-12);
    const auto r = validate_case(nc, DynamicSystem {});
    CHECK(count_rule(r, "slack.auto") == 1);
    CHECK(count_rule(r, "count.slack") == 0);
  }
  SUBCASE("an island without any source is an error")
  {
    nc.bus_array[2].type = "pq";
    nc.generator_array[1].v_set.reset();
    CHECK_FALSE(solve_load_flow(nc).has_value());
    CHECK(count_rule(validate_case(nc, DynamicSystem {}), "count.slack") == 1);
  }
  SUBCASE("two slack buses in one island are an error")
  {
    nc.bus_array[1].type = "slack";
    CHECK_FALSE(solve_load_flow(nc).has_value());
    CHECK(count_rule(validate_case(nc, DynamicSystem {}), "count.slack") == 1);
  }
}

TEST_CASE(
    "load flow: zero-impedance lines follow options.zero_impedance")  // NOLINT
{
  NetworkCase nc;
  add_pair(nc, 1, "slack");
  // a coupler from the load bus to a third bus with a second load
  nc.bus_array.push_back({.uid = 5, .name = "b5", .type = "pq"});
  nc.line_array.push_back({.uid = 5, .name = "cpl", .bus_a = 2, .bus_b = 5});
  nc.demand_array.push_back(
      {.uid = 5, .name = "d5", .bus = 5, .p = 10.0, .q = 0.0});

  // unset: an error, never 1 / (0 + 0j)
  CHECK_FALSE(solve_load_flow(nc).has_value());
  CHECK(count_rule(validate_case(nc, DynamicSystem {}), "range.impedance")
        == 1);

  nc.options.zero_impedance = "floor";
  const auto fl = solve_load_flow(nc);
  REQUIRE_MESSAGE(fl.has_value(), gtopt::stab::test::error_of(fl));
  CHECK(std::abs(fl->v[1] - fl->v[2]) < 1e-6);  // one electrical bus

  // open: the coupler is out, bus b5 is a dead island
  nc.options.zero_impedance = "open";
  CHECK_FALSE(solve_load_flow(nc).has_value());
  nc.demand_array.pop_back();
  nc.bus_array.back().type = "pv";
  nc.generator_array.push_back(
      {.uid = 5, .name = "g5", .bus = 5, .pgen = 0.0, .v_set = 1.0});
  const auto op = solve_load_flow(nc);
  REQUIRE_MESSAGE(op.has_value(), gtopt::stab::test::error_of(op));
  CHECK(op->slacks.size() == 2);
}

TEST_CASE("network DAE: the π stamp is acpf::branch_blocks")  // NOLINT
{
  NetworkCase nc;
  add_pair(nc, 1, "slack");
  auto& l = nc.line_array[0];
  l.b = 0.2;
  l.tap = 0.95;
  l.shift = 30.0;
  const auto br = acpf_branch(l, 0, 1);
  CHECK(br.shift == doctest::Approx(std::numbers::pi / 6.0));
  const auto pi = acpf::branch_blocks(br);
  const auto blk = NetworkDae::blocks(NetBranch {.pi = pi});
  // the MATPOWER π model, by hand
  const std::complex<double> ys = 1.0 / std::complex<double> {0.01, 0.1};
  const std::complex<double> yc {0.0, 0.1};
  const auto t = std::polar(0.95, std::numbers::pi / 6.0);
  CHECK(std::abs(blk[0] - ((ys + yc) / std::norm(t))) < 1e-12);
  CHECK(std::abs(blk[1] - (-ys / std::conj(t))) < 1e-12);
  CHECK(std::abs(blk[2] - (-ys / t)) < 1e-12);
  CHECK(std::abs(blk[3] - (ys + yc)) < 1e-12);
  const auto off = NetworkDae::blocks(NetBranch {.pi = pi, .active = false});
  CHECK(std::abs(off[0]) == 0.0);
}

TEST_CASE(
    "load flow: the operating point's voltage is the initial point")  // NOLINT
{
  auto c = load_case("pf2gtopt_ieee39/IEEE_39.net.json",
                     "ieee39_ufls/ieee39_ufls.dyn.json");
  const auto ref = solve_load_flow(c.net);
  REQUIRE_MESSAGE(ref.has_value(), gtopt::stab::test::error_of(ref));
  CHECK(ref->dv_operating_point == 0.0);  // no point given
  auto with_op = c.net;
  for (std::size_t i = 0; i < with_op.bus_array.size(); ++i) {
    auto& b = with_op.bus_array[i];
    b.vm = std::abs(ref->v[i]) + 1e-4;  // a point off by 1e-4 p.u.
    b.va_deg = std::arg(ref->v[i]) * 180.0 / std::numbers::pi;
  }
  const auto lf = solve_load_flow(with_op);
  REQUIRE_MESSAGE(lf.has_value(), gtopt::stab::test::error_of(lf));
  // repaired to the same solution; the move is reported
  for (std::size_t i = 0; i < lf->v.size(); ++i) {
    CHECK(std::abs(lf->v[i] - ref->v[i]) < 1e-9);
  }
  CHECK(lf->dv_operating_point > 0.5e-4);
  CHECK(lf->dv_operating_point < 2e-4);

  // only vm: a validation error (both or neither)
  auto half = c.net;
  half.bus_array[0].vm = 1.0;
  CHECK(count_rule(validate_case(half, c.dyn), "range.operating_point") == 1);
}

TEST_CASE(
    "load flow: bus Q split by acpf::split_bus_q, Q-limit hook")  // NOLINT
{
  NetworkCase nc;
  add_pair(nc, 1, "slack");
  // a second voltage-holding unit at the slack bus, three times the
  // range of the first
  nc.generator_array.push_back({
      .uid = 2,
      .name = "g2",
      .bus = 1,
      .pgen = 0.0,
      .v_set = 1.02,
      .qmin = -30.0,
      .qmax = 30.0,
  });
  nc.generator_array[0].qmin = -10.0;
  nc.generator_array[0].qmax = 10.0;
  const auto lf = solve_load_flow(nc);
  REQUIRE_MESSAGE(lf.has_value(), gtopt::stab::test::error_of(lf));
  const double q0 = lf->s_gen[0].imag();
  const double q1 = lf->s_gen[1].imag();
  // one fraction of each range: q_u = lo_u + f (hi_u - lo_u)
  const double f = (q0 + 0.1) / 0.2;
  CHECK(q1 == doctest::Approx(-0.3 + (f * 0.6)));
  CHECK(lf->q_beyond_limits.empty());

  // unbounded ranges: equal parts (the split before split_bus_q)
  auto eq = nc;
  for (auto& g : eq.generator_array) {
    g.qmin.reset();
    g.qmax.reset();
  }
  const auto le = solve_load_flow(eq);
  REQUIRE(le.has_value());
  CHECK(le->s_gen[0].imag() == doctest::Approx(le->s_gen[1].imag()));

  // a bus beyond its units' summed range is reported ...
  auto tight = nc;
  tight.generator_array[0].qmax = 0.0;
  tight.generator_array[0].qmin = 0.0;
  tight.generator_array[1].qmax = 0.5;
  tight.generator_array[1].qmin = 0.0;
  const auto lt = solve_load_flow(tight);
  REQUIRE(lt.has_value());
  REQUIRE(lt->q_beyond_limits.size() == 1);
  CHECK(lt->q_beyond_limits[0].bus == 1);
  CHECK(lt->q_beyond_limits[0].qmax_mvar == doctest::Approx(0.5));
  CHECK(lt->q_beyond_limits[0].q_mvar > 0.5);
}

TEST_CASE("check_case: the load-flow / initialisation stage")  // NOLINT
{
  auto c = load_case("pf2gtopt_ieee39/IEEE_39.net.json",
                     "ieee39_ufls/ieee39_ufls.dyn.json");
  const CheckOptions full;
  const BuildOptions bo;
  const auto ok = check_case(c.net, c.dyn, full, bo);
  CHECK_MESSAGE(ok.ok(), error_text(ok));
  CHECK(count_rule(ok, "lf.no_convergence") == 0);
  CHECK(count_rule(ok, "init.residual") == 0);

  // a load the network cannot carry: valid data, no load flow
  auto heavy = c.net;
  for (auto& d : heavy.demand_array) {
    d.p *= 20.0;
  }
  const auto bad = check_case(heavy, c.dyn, full, bo);
  CHECK_FALSE(bad.ok());
  REQUIRE(count_rule(bad, "lf.no_convergence") == 1);
  CHECK(std::ranges::any_of(
      bad.error_meta, [](const auto& m) { return m.family == "network"; }));
  // --check=structural: no load-flow stage, the data itself is valid
  const auto structural =
      check_case(heavy, c.dyn, CheckOptions {.load_flow = false}, bo);
  CHECK(structural.ok());

  // an unreachable target: only the fallback, a warning
  BuildOptions tight;
  tight.load_flow.tolerance = 1e-30;
  const auto fb = check_case(c.net, c.dyn, full, tight);
  CHECK(fb.ok());
  CHECK(count_rule(fb, "lf.tolerance") == 1);
}

TEST_CASE("Simulation::build: a Q-limit violation is a warning")  // NOLINT
{
  auto c = load_case("pf2gtopt_ieee39/IEEE_39.net.json",
                     "ieee39_ufls/ieee39_ufls.dyn.json");
  // G 02 (bus 31, a PV unit) with a reactive range it cannot meet
  auto& g = c.net.generator_array[1];
  g.qmin = 0.0;
  g.qmax = 0.0;
  auto sim = Simulation::build(c.net, c.dyn);
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  const auto& lf = (*sim)->load_flow();
  REQUIRE(std::abs(lf.s_gen[1].imag()) > 1e-6);
  CHECK(has_warning(**sim, "outside its units' range"));
  CHECK_FALSE(has_warning(**sim, "takes it"));  // one island, one slack
}
