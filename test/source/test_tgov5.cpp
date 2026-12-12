// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * PSS/E TGOV5 (IEEE PES-TR1 Fig. 2-10): the steady state through the
 * boiler (steady-state Newton, checked against the closed-form root of
 * the throttle-pressure quadratic), validation, the Jacobian against
 * finite differences in every limiter mode, a flat start, a load step
 * (the throttle pressure dips and the pressure controller recovers it),
 * the reduction to IEEEG1 (boiler and load control frozen) and the
 * exact TD = 0 bypass of the Padé delay.  Data: TER Andina U1 (CEN
 * Infotécnica study 126760, Table 12), on the PSD three-bus case.
 */
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <expected>
#include <format>
#include <functional>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt_stability/models/block_diagram_dae.hpp>
#include <gtopt_stability/models/model_registry.hpp>
#include <gtopt_stability/simulation.hpp>
#include <gtopt_stability/validate_case.hpp>

#include "error_of.hpp"
#include "jacobian_fd.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::check_each_mode;
using gtopt::stab::test::fd_jacobian_mismatches;
using gtopt::stab::test::load_case;
using gtopt::stab::test::LoadedCase;

namespace
{

constexpr std::string_view k_dev = "TGOV5 102";

/// TER Andina U1 (study 126760, Table 12; K = 1/R with the census
/// R = 0.14, no speed lead-lag in the study).
Tgov5 cta_tgov5()
{
  return Tgov5 {
      .uid = 1,
      .name = std::string {k_dev},
      .generator = 2,
      .k = 1.0 / 0.14,
      .t1 = 0.0,
      .t2 = 0.0,
      .t3 = 0.1,
      .uo = 1.0,
      .uc = -5.0,
      .vmax = 1.0,
      .vmin = -0.039,
      .t4 = 0.2,
      .k1 = 0.5,
      .t5 = 0.6,
      .k3 = 0.3,
      .t6 = 0.8,
      .k5 = 0.2,
      .t7 = 1.0,
      .k7 = 0.0,
      .k9 = 0.075,
      .k10 = 0.05,
      .k11 = 0.7431,
      .k12 = 0.0,
      .k13 = 0.0,
      .k14 = 0.0155,
      .rmax = 0.02,
      .rmin = -0.02,
      .lmax = 1.0,
      .lmin = 0.0,
      .c1 = 0.7,
      .c2 = 1.0,
      .c3 = 1.0,
      .b = 0.0,
      .cb = 192.3076,
      .ki = 0.0227,
      .ti = 1800.0,
      .tr = 110.0,
      .tr1 = 5.0,
      .cmax = 1.2,
      .cmin = 0.0,
      .td = 5.0,
      .tf = 140.0,
      .tw = 27.0,
      .tmw = 10.0,
      .kl = 0.0,
      .kmw = 1.0,
      .dpe = 0.03,
  };
}

LoadedCase tgov5_case(const Tgov5& g = cta_tgov5())
{
  auto c =
      load_case("psse_hygov/psse_hygov.json", "psse_hygov/psse_hygov.dyn.json");
  c.dyn.event_array.clear();
  c.dyn.hygov_array.clear();
  c.dyn.tgov5_array.push_back(g);
  // G102 at 0.8 p.u.: the valve (VMAX = 1) has room to open
  for (auto& gen : c.net.generator_array) {
    if (gen.name == "G102") {
      gen.pgen = 80.0;
    }
  }
  return c;
}

std::unique_ptr<Simulation> build(const LoadedCase& c)
{
  auto sim = Simulation::build(c.net, c.dyn);
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  return std::move(*sim);
}

std::size_t var(const Simulation& sim, std::string_view state)
{
  const auto name = std::format("{}.{}", k_dev, state);
  const int i = sim.var_index(name);
  REQUIRE_MESSAGE(i >= 0, name);
  return static_cast<std::size_t>(i);
}

/// PT = PD − ms²·(C1 − K9·PD) from the states.
double throttle(const Tgov5& g, double pd, double ms)
{
  return pd - (ms * ms * (g.c1 - (g.k9 * pd)));
}

Event load_step(double g)
{
  return Event {.uid = 1,
                .name = "load",
                .time = 0.5,
                .type = "load_step",
                .bus = 103,
                .g = g,
                .b = 0.0};
}

}  // namespace

TEST_CASE("TGOV5: steady state through the boiler (Newton)")  // NOLINT
{
  const auto g = cta_tgov5();
  const auto c = tgov5_case(g);
  CHECK(validate_case(c.net, c.dyn).ok());
  const long n0 = BlockDiagramDae::newton_init_count();
  auto sim = build(c);
  CHECK(BlockDiagramDae::newton_init_count() == n0 + 1);
  CHECK(sim->init_residual() < 1e-10);
  const auto z = sim->initial_state();
  const double ms = z[var(*sim, "ms")];
  const double pm = z[var(*sim, "pm")];
  const double pt = throttle(g, z[var(*sim, "pd")], ms);
  // K13 = KL = 0: PT0 = PSP0 = C3; x0 = Po0 = ms0 / PT0; ksum = 1
  CHECK(pt == doctest::Approx(g.c3).epsilon(1e-12));
  CHECK(ms == doctest::Approx(pm).epsilon(1e-12));
  CHECK(z[var(*sim, "x")] == doctest::Approx(ms / pt).epsilon(1e-12));
  CHECK(z[var(*sim, "po")] == doctest::Approx(ms / pt).epsilon(1e-12));
  // fuel = ms; the PI integrator carries c0 = ms − K11·MWd − K10·ms
  CHECK(z[var(*sim, "fuel")] == doctest::Approx(ms).epsilon(1e-12));
  const double mwd = z[var(*sim, "pef")];  // KMW·Pe0 = MWd (B = KL = 0)
  CHECK(z[var(*sim, "c")]
        == doctest::Approx(ms - (g.k11 * mwd) - (g.k10 * ms)).epsilon(1e-10));
}

TEST_CASE("TGOV5: K13·KL ≠ 0, Newton vs the closed-form root")  // NOLINT
{
  auto g = cta_tgov5();
  g.k13 = 0.5;
  g.kl = 0.3;
  g.c3 = 0.6;
  g.b = 0.02;
  const auto c = tgov5_case(g);
  CHECK(validate_case(c.net, c.dyn).ok());
  auto sim = build(c);
  CHECK(sim->init_residual() < 1e-10);
  const auto z = sim->initial_state();
  const double ms = z[var(*sim, "ms")];
  const double pef = z[var(*sim, "pef")];  // KMW·Pe0
  // PT² − (C3 + K13·KMW·Pe0)·PT − K13·KL·ms0 = 0, the positive root
  const double bq = g.c3 + (g.k13 * pef);
  const double cq = g.k13 * g.kl * ms;
  const double pt_root = (bq + std::sqrt((bq * bq) + (4.0 * cq))) / 2.0;
  const double pt = throttle(g, z[var(*sim, "pd")], ms);
  MESSAGE(std::format("PT0 Newton {:.15f}, closed form {:.15f}", pt, pt_root));
  CHECK(pt == doctest::Approx(pt_root).epsilon(1e-11));
  CHECK(z[var(*sim, "po")] == doctest::Approx(ms / pt_root).epsilon(1e-11));
  SUBCASE("K13·KL < 0 is rejected: two positive roots possible")
  {
    auto bad = g;
    bad.kl = -0.3;
    CHECK_FALSE(validate_case(tgov5_case(bad).net, tgov5_case(bad).dyn).ok());
  }
}

TEST_CASE("TGOV5: validation")  // NOLINT
{
  const auto rejected = [](const std::function<void(Tgov5&)>& f)
  {
    auto g = cta_tgov5();
    f(g);
    const auto c = tgov5_case(g);
    return !validate_case(c.net, c.dyn).ok();
  };
  // no published-curve comparison yet (cases/cen_cta_tgov5/README.md)
  CHECK(find_model_kind("tgov5")->validation == "reduction-only");
  CHECK(rejected([](Tgov5& g) { g.ki = 0.0; }));
  CHECK(rejected([](Tgov5& g) { g.k14 = 0.0; }));
  CHECK(rejected([](Tgov5& g) { g.tr1 = 0.0; }));
  CHECK(rejected([](Tgov5& g) { g.cb = 0.0; }));
  CHECK(rejected([](Tgov5& g) { g.lmin = -0.1; }));
  CHECK(rejected([](Tgov5& g) { g.rmin = 0.01; }));
  CHECK(rejected([](Tgov5& g) { g.t3 = 0.0; }));
  CHECK_FALSE(rejected([](Tgov5&) {}));
}

TEST_CASE("TGOV5: Jacobian vs finite differences in every mode")  // NOLINT
{
  auto c = tgov5_case();
  auto sim = build(c);
  const auto z0 = sim->initial_state();
  std::vector<double> z(z0.begin(), z0.end());
  // move off the steady state (a pressure error, a speed deviation)
  z[var(*sim, "pd")] += 0.05;
  z[var(*sim, "ll")] += 0.001;
  auto& pb = sim->problem();
  (void)pb.update_modes(0.0, z);
  std::vector<std::string> msgs;
  CHECK(fd_jacobian_mismatches(pb, z, 0.0, &msgs) == 0);
  for (const auto& m : msgs) {
    MESSAGE(m);
  }
  // valve rate and position, load-reference rate and position, the
  // pressure controller, the dead band: each forced on through its root
  const int n = check_each_mode(
      [&] -> std::expected<std::unique_ptr<Simulation>, std::string>
      { return Simulation::build(c.net, c.dyn); },
      k_dev);
  CHECK(n >= 6);
}

TEST_CASE(
    "TGOV5: flat start, a load step dips the throttle pressure")  // NOLINT
{
  const auto g = cta_tgov5();
  SUBCASE("flat start")
  {
    auto sim = build(tgov5_case(g));
    SimulationOptions opts;
    opts.t_end = 20.0;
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
  SUBCASE("load step: the valve opens, PT falls, the controller fires")
  {
    auto c = tgov5_case(g);
    c.dyn.event_array = {load_step(0.05)};
    auto sim = build(c);
    SimulationOptions opts;
    opts.t_end = 60.0;
    opts.output_dt = 0.1;
    Trajectory traj;
    auto rep = sim->run(opts, traj);
    REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
    const auto ix = var(*sim, "x");
    const auto ipd = var(*sim, "pd");
    const auto ims = var(*sim, "ms");
    const auto ic = var(*sim, "c");
    const auto& z0 = traj.z.front();
    const double pt0 = throttle(g, z0[ipd], z0[ims]);
    double x_max = z0[ix];
    double pt_min = pt0;
    double c_max = z0[ic];
    for (const auto& z : traj.z) {
      x_max = std::max(x_max, z[ix]);
      pt_min = std::min(pt_min, throttle(g, z[ipd], z[ims]));
      c_max = std::max(c_max, z[ic]);
    }
    MESSAGE(std::format("x {} -> max {}, PT {} -> min {}, c {} -> max {}",
                        z0[ix],
                        x_max,
                        pt0,
                        pt_min,
                        z0[ic],
                        c_max));
    CHECK(x_max > z0[ix] + 1e-4);  // the speed droop opens the valve
    CHECK(pt_min < pt0 - 1e-5);  // more steam out of the drum
    CHECK(c_max > z0[ic] + 1e-6);  // the pressure controller raises fuel
    CHECK(rep->limit_violations.empty());
  }
}

TEST_CASE("TGOV5: reduces to IEEEG1 with the boiler frozen")  // NOLINT
{
  // C1 = K9 = 0 and a huge drum (CB): PT = PD stays at C3 = 1; a huge
  // TMW freezes the load reference Po: the turbine is IEEEG1's with
  // Pref = Po0 and the valve flow x·1
  auto g = cta_tgov5();
  g.t1 = 0.1;
  g.t2 = 0.0;
  g.k = 20.0;
  g.c1 = 0.0;
  g.k9 = 0.0;
  g.cb = 1e12;
  g.tmw = 1e12;
  auto c5 = tgov5_case(g);
  c5.dyn.event_array = {load_step(0.05)};
  auto c1 = c5;
  c1.dyn.tgov5_array.clear();
  c1.dyn.ieeeg1_array.push_back(Ieeeg1 {
      .uid = 1,
      .name = "IEEEG1 102",
      .generator = 2,
      .k = g.k,
      .t1 = g.t1,
      .t2 = g.t2,
      .t3 = g.t3,
      .uo = g.uo,
      .uc = g.uc,
      .pmax = g.vmax,
      .pmin = g.vmin,
      .t4 = g.t4,
      .k1 = g.k1,
      .t5 = g.t5,
      .k3 = g.k3,
      .t6 = g.t6,
      .k5 = g.k5,
      .t7 = g.t7,
      .k7 = g.k7,
  });
  SimulationOptions opts;
  opts.t_end = 20.0;
  opts.output_dt = 0.05;
  opts.dae.rtol = 1e-8;
  opts.dae.atol = 1e-10;
  Trajectory t5;
  Trajectory t1;
  auto s5 = build(c5);
  auto s1 = build(c1);
  REQUIRE(s5->run(opts, t5).has_value());
  REQUIRE(s1->run(opts, t1).has_value());
  double worst = 0.0;
  for (const std::string_view col : {"G102.delta", "G102.dw"}) {
    const int a = t5.column(col);
    const int b = t1.column(col);
    REQUIRE(a >= 0);
    REQUIRE(b >= 0);
    for (std::size_t k = 0; k < t5.t.size(); ++k) {
      worst = std::max(
          worst,
          std::abs(t5.z[k][static_cast<std::size_t>(a)] - t1.at(b, t5.t[k])));
    }
  }
  const int pa = t5.column(std::format("{}.pm", k_dev));
  const int pb = t1.column("IEEEG1 102.pm");
  REQUIRE(pa >= 0);
  REQUIRE(pb >= 0);
  double worst_pm = 0.0;
  for (std::size_t k = 0; k < t5.t.size(); ++k) {
    worst_pm = std::max(
        worst_pm,
        std::abs(t5.z[k][static_cast<std::size_t>(pa)] - t1.at(pb, t5.t[k])));
  }
  MESSAGE(std::format("TGOV5 (boiler frozen) vs IEEEG1: δ/Δω {:.2e}, Pm {:.2e}",
                      worst,
                      worst_pm));
  CHECK(worst < 1e-6);
  CHECK(worst_pm < 1e-6);
}

TEST_CASE("TGOV5: TD = 0 bypasses the Padé delay exactly")  // NOLINT
{
  auto g = cta_tgov5();
  g.td = 0.0;
  auto c = tgov5_case(g);
  c.dyn.event_array = {load_step(0.05)};
  auto sim = build(c);
  SimulationOptions opts;
  opts.t_end = 10.0;
  opts.output_dt = 0.5;
  Trajectory traj;
  REQUIRE(sim->run(opts, traj).has_value());
  // order 0: the second state is identically 0, the first is the input
  const int d2 = traj.column(std::format("{}.xd_d", k_dev));
  REQUIRE(d2 >= 0);
  for (const auto& z : traj.z) {
    CHECK(z[static_cast<std::size_t>(d2)] == 0.0);
  }
}
