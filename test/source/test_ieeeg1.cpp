// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * PSS/E IEEEG1 steam turbine-governor: steady state, validation, the
 * Jacobian against finite differences in every limiter mode, a flat
 * start, a load step (the valve opens, the droop settles it), T = 0
 * lags as pass-throughs, and the literature tier: WECC 179 with its 29
 * IEEEG1 against ANDES 2.0 (cases/andes_wecc179).
 */
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <format>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt_stability/models/block_diagram_dae.hpp>
#include <gtopt_stability/models/governor_dae.hpp>
#include <gtopt_stability/simulation.hpp>
#include <gtopt_stability/validate_case.hpp>

#include "error_of.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::case_path;
using gtopt::stab::test::compare;
using gtopt::stab::test::fd_jacobian_mismatches;
using gtopt::stab::test::load_case;
using gtopt::stab::test::LoadedCase;
using gtopt::stab::test::read_xy;

namespace
{

/// The PSD test 31 three-bus case (GENROU + SEXS at bus 102 against an
/// infinite bus), its HYGOV replaced by an IEEEG1 with the WECC 179 data
/// of unit 3 (T5 = T6 = 0: two pass-through lags).
LoadedCase ieeeg1_case()
{
  auto c =
      load_case("psse_hygov/psse_hygov.json", "psse_hygov/psse_hygov.dyn.json");
  c.dyn.event_array.clear();
  c.dyn.hygov_array.clear();
  c.dyn.ieeeg1_array.push_back(Ieeeg1 {
      .uid = 1,
      .name = "IEEEG1 102",
      .generator = 2,
      .k = 20.0,
      .t1 = 0.1,
      .t2 = 0.0,
      .t3 = 0.2,
      .uo = 1.0,
      .uc = -1.0,
      .pmax = 1.2,
      .pmin = 0.0,
      .t4 = 0.1,
      .k1 = 0.0,
      .t5 = 0.0,
      .t6 = 0.0,
      .k5 = 0.3,
      .t7 = 8.72,
      .k7 = 0.7,
  });
  return c;
}

std::unique_ptr<Simulation> build(const LoadedCase& c)
{
  auto sim = Simulation::build(c.net, c.dyn);
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  return std::move(*sim);
}

Ieeeg1Dae& ieeeg1_device(Simulation& sim)
{
  for (const auto& d : sim.problem().devices()) {
    if (auto* h = dynamic_cast<Ieeeg1Dae*>(d.get())) {
      return *h;
    }
  }
  FAIL("no IEEEG1 device");
  throw std::logic_error("unreachable");
}

std::size_t var(const Simulation& sim, const std::string& name)
{
  const int i = sim.var_index(name);
  REQUIRE(i >= 0);
  return static_cast<std::size_t>(i);
}

void check_fd(Simulation& sim, const std::vector<double>& z)
{
  auto& pb = sim.problem();
  (void)pb.update_modes(0.0, z);
  std::vector<std::string> msgs;
  const int bad = fd_jacobian_mismatches(pb, z, 0.0, &msgs);
  for (const auto& m : msgs) {
    MESSAGE(m);
  }
  CHECK(bad == 0);
}

}  // namespace

TEST_CASE("IEEEG1: steady state, validation")  // NOLINT
{
  auto c = ieeeg1_case();
  auto sim = build(c);
  CHECK(sim->init_residual() < 1e-9);
  const auto& pb = sim->problem();
  std::vector<double> zdot(static_cast<std::size_t>(pb.size()));
  pb.derivatives(0.0, sim->initial_state(), zdot);
  CHECK(std::ranges::max(zdot, {}, [](double x) { return std::abs(x); })
        == doctest::Approx(0.0).epsilon(1e-10));
  auto& g = ieeeg1_device(*sim);
  const auto z0 = sim->initial_state();
  // Pm0 = 1 p.u., K5 + K7 = 1: valve x0 = Pref = 1
  CHECK(z0[g.var_pm().pos()] == doctest::Approx(1.0).epsilon(1e-6));
  CHECK(z0[g.var_valve().pos()] == doctest::Approx(1.0).epsilon(1e-6));
  CHECK(g.pref() == doctest::Approx(1.0).epsilon(1e-6));
  CHECK(g.rate_mode() == 0);
  CHECK(g.valve_mode() == 0);

  SUBCASE("validate_case")
  {
    CHECK(validate_case(c.net, c.dyn).ok());
    auto bad = c;
    auto& p = bad.dyn.ieeeg1_array[0];
    p.t3 = 0.0;
    p.uc = 0.5;  // a closing limit must be negative
    p.pmin = 1.5;  // > pmax
    p.t1 = 0.0;
    p.t2 = 0.3;  // lead without lag
    const auto r = validate_case(bad.net, bad.dyn);
    CHECK_FALSE(r.ok());
    CHECK(count_rule(r, "range.positive") == 2);  // t3, -uc
    CHECK(count_rule(r, "range.bounds") == 1);
    CHECK(count_rule(r, "range.proper") == 1);
  }
  SUBCASE("second machine: rejected; LP shares: dropped with a warning")
  {
    auto two = c;
    two.dyn.ieeeg1_array[0].ibus2 = 103;
    two.dyn.ieeeg1_array[0].k8 = 0.2;
    const auto r = validate_case(two.net, two.dyn);
    CHECK(count_rule(r, "model.unsupported") == 1);
    CHECK(count_rule(r, "ignored.k2") == 1);
  }
  SUBCASE("no turbine power is an error")
  {
    auto none = c;
    auto& p = none.dyn.ieeeg1_array[0];
    p.k5 = 0.0;
    p.k7 = 0.0;
    CHECK(count_rule(validate_case(none.net, none.dyn), "range.positive") == 1);
  }
  SUBCASE("an initial valve outside [PMIN, PMAX] is an error")
  {
    auto lo = c;
    lo.dyn.ieeeg1_array[0].pmax = 0.9;
    auto s = Simulation::build(lo.net, lo.dyn);
    REQUIRE_FALSE(s.has_value());
    CHECK(s.error().find("outside [PMIN, PMAX]") != std::string::npos);
  }
}

TEST_CASE("IEEEG1: Jacobian vs finite differences in every mode")  // NOLINT
{
  auto c = ieeeg1_case();
  c.dyn.ieeeg1_array[0].t2 = 0.05;  // the lead term too
  c.dyn.ieeeg1_array[0].t5 = 0.4;  // and a lag on every stage
  c.dyn.ieeeg1_array[0].t6 = 0.6;
  c.dyn.ieeeg1_array[0].k1 = 0.1;
  c.dyn.ieeeg1_array[0].k3 = 0.1;
  c.dyn.ieeeg1_array[0].k5 = 0.3;
  c.dyn.ieeeg1_array[0].k7 = 0.5;
  auto sim = build(c);
  auto& g = ieeeg1_device(*sim);
  const std::vector<double> z0(sim->initial_state().begin(),
                               sim->initial_state().end());
  const auto ix = var(*sim, "IEEEG1 102.x");
  const auto idw = var(*sim, "G102.dw");
  SUBCASE("nominal, off the operating point")
  {
    auto z = z0;
    z[idw] = 1e-3;  // rate −20·1e-3/0.2 = −0.1, inside ±1
    z[var(*sim, "IEEEG1 102.ll")] = 5e-4;
    z[var(*sim, "IEEEG1 102.y5")] = 0.97;
    check_fd(*sim, z);
    CHECK(g.rate_mode() == 0);
    CHECK(g.valve_mode() == 0);
  }
  SUBCASE("rate limits, both directions")
  {
    auto z = z0;
    // K·a·Δω = 20·0.5·(∓0.05) = ∓0.5: rate ±2.5 p.u./s beyond UO, UC
    z[idw] = -0.05;
    check_fd(*sim, z);
    CHECK(g.rate_mode() == 1);
    z[idw] = 0.05;
    (void)sim->problem().update_modes(0.0, z);
    check_fd(*sim, z);
    CHECK(g.rate_mode() == -1);
  }
  SUBCASE("valve at PMAX and at PMIN (non-windup)")
  {
    auto z = z0;
    z[ix] = 1.2;  // at PMAX, opening: rate (1 + 0.5 − 1.2)/0.2 > 0
    z[idw] = -0.05;
    check_fd(*sim, z);
    CHECK(g.valve_mode() == 1);
    z[ix] = 0.0;  // at PMIN, closing: rate (1 − 2)/0.2 < 0
    z[idw] = 0.2;
    (void)sim->problem().update_modes(0.0, z);
    check_fd(*sim, z);
    CHECK(g.valve_mode() == -1);
  }
}

TEST_CASE("IEEEG1: flat start, load step, pass-through lags")  // NOLINT
{
  auto c = ieeeg1_case();
  SUBCASE("flat start")
  {
    auto sim = build(c);
    SimulationOptions opts;
    opts.t_end = 10.0;
    opts.output_dt = 1.0;
    Trajectory traj;
    auto rep = sim->run(opts, traj);
    REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
    double drift = 0.0;
    for (const auto& zs : traj.z) {
      for (std::size_t i = 0; i < zs.size(); ++i) {
        drift = std::max(drift, std::abs(zs[i] - traj.z.front()[i]));
      }
    }
    CHECK(drift < 1e-8);
  }
  SUBCASE("a load step opens the valve, the droop closes it again")
  {
    c.dyn.event_array = {
        Event {.uid = 1,
               .name = "load",
               .time = 0.5,
               .type = "load_step",
               .bus = 103,
               .g = 0.05,
               .b = 0.0},
    };
    auto sim = build(c);
    auto& g = ieeeg1_device(*sim);
    SimulationOptions opts;
    opts.t_end = 60.0;
    opts.output_dt = 0.05;
    Trajectory traj;
    auto rep = sim->run(opts, traj);
    REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
    const auto iw = var(*sim, "G102.dw");
    const auto i4 = var(*sim, "IEEEG1 102.y4");
    const auto i5 = var(*sim, "IEEEG1 102.y5");
    const auto i6 = var(*sim, "IEEEG1 102.y6");
    const double x0 = traj.z.front()[g.var_valve().pos()];
    double x_max = x0;
    double dw_min = 0.0;
    double pass = 0.0;
    for (const auto& z : traj.z) {
      x_max = std::max(x_max, z[g.var_valve().pos()]);
      dw_min = std::min(dw_min, z[iw]);
      pass = std::max({pass, std::abs(z[i5] - z[i4]), std::abs(z[i6] - z[i4])});
    }
    const auto& z1 = traj.z.back();
    MESSAGE(std::format("x {} -> max {} -> {}, dw min {}",
                        x0,
                        x_max,
                        z1[g.var_valve().pos()],
                        dw_min));
    CHECK(dw_min < -1e-6);
    CHECK(x_max > x0 + 1e-5);
    // the infinite bus holds the speed: at rest the valve is back at Pref
    CHECK(z1[iw] == doctest::Approx(0.0).epsilon(1e-6));
    CHECK(z1[g.var_valve().pos()] == doctest::Approx(x0).epsilon(1e-4));
    CHECK(pass < 1e-12);  // T5 = T6 = 0: y5 = y6 = y4
  }
}

namespace
{

void run_vs_andes(std::string_view conv, std::string_view engine)
{
  auto c = load_case("andes_wecc179/wecc179.net.json",
                     "andes_wecc179/wecc179_ieeeg1.dyn.json");
  c.dyn.options.ieeeg1_engine = std::string {engine};
  REQUIRE(c.dyn.ieeeg1_array.size() == 29);
  CHECK(validate_case(c.net, c.dyn).ok());
  if (conv == "andes") {
    for (auto& p : c.dyn.ieeeg1_array) {
      const auto m =
          std::ranges::find(c.dyn.genrou_array,
                            p.generator,
                            [](const Genrou& g) { return g.generator; });
      REQUIRE(m != c.dyn.genrou_array.end());
      const double s = 100.0 / m->mbase.value_or(100.0);
      p.uo *= s;
      p.uc *= s;
    }
  }
  auto sim = build(c);
  SimulationOptions opts;
  opts.t_end = 10.0;
  opts.output_dt = 0.01;
  opts.dae.rtol = 1e-6;
  opts.dae.atol = 1e-8;
  opts.dae.h_max = 0.01;
  Trajectory traj;
  auto rep = sim->run(opts, traj);
  REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
  const auto ref_file =
      case_path("andes_wecc179/reference/andes_wecc179_ieeeg1_fault_b47.csv");
  const auto ref_a = read_xy(ref_file, 0, 1);  // delta_3
  const int ca = traj.column("g3_1.delta");
  REQUIRE(ca >= 0);
  double worst = 0.0;
  for (const auto& [col, bus] : {std::pair {2U, 35}, {3U, 102}, {4U, 161}}) {
    const auto ref_b = read_xy(ref_file, 0, col);
    REQUIRE(ref_b.size() == ref_a.size());
    std::vector<std::pair<double, double>> rel;
    rel.reserve(ref_a.size());
    for (std::size_t k = 0; k < ref_a.size(); ++k) {
      rel.emplace_back(ref_a[k].first, ref_a[k].second - ref_b[k].second);
    }
    const int cb = traj.column(std::format("g{}_1.delta", bus));
    REQUIRE(cb >= 0);
    // fault-on and clearing instants excluded (event times on the grid)
    for (const auto& [t0, t1] : {std::pair {0.0, 0.999},
                                 std::pair {1.006, 1.099},
                                 std::pair {1.106, 10.0}})
    {
      worst = std::max(
          worst,
          compare(
              rel,
              [&](double t) { return traj.at(ca, t) - traj.at(cb, t); },
              t0,
              t1)
              .max);
    }
  }
  // the speed shows the governors: without them it keeps rising
  const auto ref_w = read_xy(ref_file, 0, 5);
  const int cw = traj.column("g3_1.dw");
  REQUIRE(cw >= 0);
  std::vector<std::pair<double, double>> ref_dw;
  ref_dw.reserve(ref_w.size());
  for (const auto& [t, w] : ref_w) {
    ref_dw.emplace_back(t, w - 1.0);
  }
  double worst_w = 0.0;
  for (const auto& [t0, t1] : {std::pair {0.0, 0.999},
                               std::pair {1.006, 1.099},
                               std::pair {1.106, 10.0}})
  {
    worst_w = std::max(
        worst_w,
        compare(ref_dw, [&](double t) { return traj.at(cw, t); }, t0, t1).max);
  }
  MESSAGE(std::format(
      "WECC 179 + IEEEG1 ({}) vs ANDES, rates {}: δ {:.2e} rad, Δω {:.2e}",
      engine,
      conv,
      worst,
      worst_w));
  if (conv == "andes") {
    CHECK(worst < 2e-3);
    CHECK(worst_w < 1e-5);
  } else {
    CHECK(worst > 0.05);  // PSS/E's machine-base rates: another model
  }
}

}  // namespace

TEST_CASE("IEEEG1: WECC 179 bolted fault vs ANDES 2.0")  // NOLINT
{
  // cases/andes_wecc179 with the 29 IEEEG1 of wecc_full.dyr in both
  // tools (no exciters, no PSS); ANDES 2.0.0 trapezoid at half a cycle.
  // ANDES converts K, PMAX, PMIN to the system base but not the valve
  // rates UO, UC: its limits act as UO, UC in system p.u./s.  "andes"
  // runs that convention (UO, UC × S_base/mbase), "pss_e" PSS/E's.
  for (const std::string_view engine : {"native", "graph"}) {
    for (const std::string_view conv : {"andes", "pss_e"}) {
      CAPTURE(conv);
      CAPTURE(engine);
      run_vs_andes(conv, engine);
    }
  }
}

namespace
{

/// Max |native − graph| over every sample and column of two runs, and
/// the number of values that are not bit-identical.
struct EngineDiff
{
  double max {0.0};
  long differ {0};
  long values {0};
};

EngineDiff run_both(LoadedCase c, const SimulationOptions& opts)
{
  std::vector<Trajectory> runs;
  for (const std::string_view engine : {"native", "graph"}) {
    c.dyn.options.ieeeg1_engine = std::string {engine};
    auto sim = build(c);
    Trajectory traj;
    auto rep = sim->run(opts, traj);
    REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
    runs.push_back(std::move(traj));
  }
  const auto& a = runs[0];
  const auto& b = runs[1];
  REQUIRE(a.names == b.names);
  REQUIRE(a.t.size() == b.t.size());
  EngineDiff d;
  for (std::size_t k = 0; k < a.z.size(); ++k) {
    CHECK(a.t[k] == b.t[k]);
    for (std::size_t i = 0; i < a.z[k].size(); ++i) {
      const double e = std::abs(a.z[k][i] - b.z[k][i]);
      d.max = std::max(d.max, e);
      d.differ += a.z[k][i] != b.z[k][i] ? 1 : 0;
      ++d.values;
    }
  }
  return d;
}

}  // namespace

TEST_CASE("IEEEG1: the block graph equals Ieeeg1Dae")  // NOLINT
{
  // options.ieeeg1_engine = "graph": the same unknowns (names, order)
  // and the same expressions as the hand-written device
  SUBCASE("three-bus case, a load step through the limits")
  {
    auto c = ieeeg1_case();
    c.dyn.ieeeg1_array[0].pmax = 1.005;  // the valve reaches PMAX
    c.dyn.event_array = {
        Event {.uid = 1,
               .name = "load",
               .time = 0.5,
               .type = "load_step",
               .bus = 103,
               .g = 0.3,
               .b = 0.0},
    };
    SimulationOptions opts;
    opts.t_end = 20.0;
    opts.output_dt = 0.01;
    const auto d = run_both(c, opts);
    MESSAGE(
        std::format("three-bus IEEEG1 native vs graph: max {:.3e}, "
                    "{} of {} values differ",
                    d.max,
                    d.differ,
                    d.values));
    CHECK(d.max <= 1e-12);
  }
  SUBCASE("WECC 179, 29 IEEEG1, bolted fault")
  {
    auto c = load_case("andes_wecc179/wecc179.net.json",
                       "andes_wecc179/wecc179_ieeeg1.dyn.json");
    SimulationOptions opts;
    opts.t_end = 10.0;
    opts.output_dt = 0.01;
    opts.dae.rtol = 1e-6;
    opts.dae.atol = 1e-8;
    opts.dae.h_max = 0.01;
    const auto d = run_both(c, opts);
    MESSAGE(
        std::format("WECC 179 IEEEG1 native vs graph: max {:.3e}, "
                    "{} of {} values differ",
                    d.max,
                    d.differ,
                    d.values));
    CHECK(d.max <= 1e-12);
  }
  SUBCASE("graph: Jacobian vs finite differences, flat start")
  {
    auto c = ieeeg1_case();
    c.dyn.options.ieeeg1_engine = "graph";
    auto sim = build(c);
    CHECK(sim->init_residual() < 1e-10);
    const auto z0 = sim->initial_state();
    check_fd(*sim, std::vector<double>(z0.begin(), z0.end()));
    const long n0 = BlockDiagramDae::newton_init_count();
    const auto again = build(c);
    CHECK(again->init_residual() < 1e-10);
    CHECK(BlockDiagramDae::newton_init_count() == n0);  // linear meet
  }
}
