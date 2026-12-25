// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * PSS/E CSVGN1 static var compensator (`svc_dae.hpp`): steady state,
 * validation, Jacobian vs finite differences in every mode, rotation
 * equivariance and flat start, the regulator direction and its limits
 * on a voltage step, and the literature tier: PSS/E results of
 * PowerSimulationsDynamics' test 49 (3-bus, load step at bus 2;
 * cases/psse_csvgn1).
 */
#include <algorithm>
#include <array>
#include <cmath>
#include <format>
#include <memory>
#include <print>
#include <stdexcept>
#include <string>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt_stability/models/svc_dae.hpp>
#include <gtopt_stability/validate_case.hpp>

#include "error_of.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::case_path;
using gtopt::stab::test::compare;
using gtopt::stab::test::fd_jacobian_mismatches;
using gtopt::stab::test::load_case;
using gtopt::stab::test::read_xy;
using gtopt::stab::test::rotation_check;

namespace
{

/// B1 slack, the SVC holds B2 (PV, P = 0), a load at B3.
const char* const k_svc_net = R"({
  "options": {"s_base": 100, "f_base": 50},
  "bus_array": [
    {"uid": 1, "name": "B1", "type": "slack"},
    {"uid": 2, "name": "B2", "type": "pv"},
    {"uid": 3, "name": "B3", "type": "pq"}],
  "line_array": [
    {"uid": 1, "name": "L12", "bus_a": 1, "bus_b": 2, "r": 0.01, "x": 0.1},
    {"uid": 2, "name": "L23", "bus_a": 2, "bus_b": 3, "r": 0.01, "x": 0.05}],
  "generator_array": [
    {"uid": 1, "name": "G1", "bus": 1, "pgen": 0, "v_set": 1.0},
    {"uid": 2, "name": "SVC2", "bus": 2, "pgen": 0, "v_set": 1.0}],
  "demand_array": [
    {"uid": 1, "name": "D3", "bus": 3, "p": 60, "q": 30}]
})";

std::string svc(double t1 = 0.0, double t2 = 1.0, double rmin = 0.0)
{
  return std::format(
      R"({{"uid": 1, "name": "sv2", "generator": 2, "k": 20.0,
     "t1": {}, "t2": {}, "t3": 0.15, "t4": 1.0, "t5": 0.005,
     "rmin": {}, "vmax": 1.0, "vmin": 0.0, "cbase": 80.0,
     "mbase": 100.0}})",
      t1,
      t2,
      rmin);
}

std::string dyn_svc(const std::string& rec,
                    const std::string& events = "",
                    bool machine = false)
{
  const std::string gen = machine
      ? R"("genrou_array": [
    {"uid": 1, "name": "r1", "generator": 1, "mbase": 200, "td0p": 8.0,
     "td0pp": 0.03, "tq0p": 0.4, "tq0pp": 0.05, "h": 5.0, "d": 0.0,
     "xd": 1.8, "xq": 1.7, "xdp": 0.3, "xqp": 0.55, "xdpp": 0.25,
     "xl": 0.2, "ra": 0.003}])"
      : R"("gencls_array": [{"uid": 1, "name": "inf", "generator": 1,
     "h": 0.0, "xdp": 0.0001}])";
  return "{" + gen + R"(, "csvgn1_array": [)" + rec + "], \"event_array\": ["
      + events + "]}";
}

std::unique_ptr<Simulation> build_svc(const std::string& dyn_text)
{
  auto net = parse_network_case(k_svc_net);
  auto dyn = parse_dynamic_system(dyn_text);
  REQUIRE_MESSAGE(net.has_value(), gtopt::stab::test::error_of(net));
  REQUIRE_MESSAGE(dyn.has_value(), gtopt::stab::test::error_of(dyn));
  auto sim = Simulation::build(*net, *dyn);
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  return std::move(*sim);
}

SvcDae& svc_device(Simulation& sim)
{
  for (const auto& d : sim.problem().devices()) {
    if (auto* r = dynamic_cast<SvcDae*>(d.get())) {
      return *r;
    }
  }
  FAIL("no CSVGN1 device");
  throw std::logic_error("unreachable");
}

void set_var(const Simulation& sim,
             std::vector<double>& z,
             const std::string& name,
             double v)
{
  const int i = sim.var_index(name);
  REQUIRE(i >= 0);
  z[static_cast<std::size_t>(i)] = v;
}

double bus_vmag(const Simulation& sim,
                std::span<const double> z,
                const std::string& bus)
{
  return std::hypot(z[static_cast<std::size_t>(sim.var_index(bus + ".vr"))],
                    z[static_cast<std::size_t>(sim.var_index(bus + ".vi"))]);
}

void check_fd_svc(Simulation& sim, std::vector<double> z)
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

TEST_CASE("CSVGN1: steady state, schema, validation")  // NOLINT
{
  auto sim = build_svc(dyn_svc(svc()));
  CHECK(sim->init_residual() < 1e-10);
  const auto& pb = sim->problem();
  std::vector<double> zdot(static_cast<std::size_t>(pb.size()));
  pb.derivatives(0.0, sim->initial_state(), zdot);
  CHECK(std::ranges::max(zdot, {}, [](double x) { return std::abs(x); })
        == doctest::Approx(0.0).epsilon(1e-12));
  auto& sv = svc_device(*sim);
  const auto z0 = sim->initial_state();
  // the SVC holds |V2| = 1 and supplies the load-flow Q
  CHECK(bus_vmag(*sim, z0, "B2") == doctest::Approx(1.0).epsilon(1e-9));
  const double r0 = z0[sv.var_r().pos()];
  CHECK(sv.q(z0) == doctest::Approx((80.0 - (r0 * 100.0)) / 100.0));
  CHECK(r0 > 0.0);
  CHECK(r0 < 1.0);
  CHECK(sv.vref() == doctest::Approx(1.0 - (r0 / 20.0)));
  CHECK(sv.lead_lag_mode() == 0);
  CHECK(sv.thyristor_mode() == 0);

  SUBCASE("validate_case")
  {
    auto net = parse_network_case(k_svc_net);
    auto ok = parse_dynamic_system(dyn_svc(svc()));
    REQUIRE((net && ok));
    CHECK(validate_case(*net, *ok).ok());
    auto bad = parse_dynamic_system(dyn_svc(
        R"({"uid": 1, "name": "sv2", "generator": 2, "k": 0.0, "t1": 0.5,
            "t2": 1.0, "t3": 0.0, "t4": 0.0, "t5": 0.0, "rmin": -1,
            "vmax": 0.0, "vmin": 1.0, "cbase": 80.0, "mbase": 0.0})"));
    REQUIRE(bad.has_value());
    const auto r = validate_case(*net, *bad);
    CHECK_FALSE(r.ok());
    CHECK(count_rule(r, "range.nonzero") == 1);  // k
    CHECK(count_rule(r, "range.lead_lag") == 1);  // T3 + T4 = 0
    CHECK(count_rule(r, "range.bounds") == 1);  // vmin > vmax
  }
  SUBCASE("a P on the SVC's generator is an error")
  {
    std::string net_text = k_svc_net;
    const std::string from = R"("bus": 2, "pgen": 0)";
    net_text.replace(
        net_text.find(from), from.size(), R"("bus": 2, "pgen": 5)");
    auto net = parse_network_case(net_text);
    auto dyn = parse_dynamic_system(dyn_svc(svc()));
    REQUIRE((net && dyn));
    auto s = Simulation::build(*net, *dyn);
    REQUIRE_FALSE(s.has_value());
    CHECK(s.error().find("has no steady state at P = 5") != std::string::npos);
  }
}

TEST_CASE("CSVGN1: Jacobian vs finite differences in every mode")  // NOLINT
{
  // regulator limits [-0.2, 1.2] wider than the thyristor's [0.1, 1], so
  // every mode is reachable; t1 > 0: a direct u term (T1 T2 / T3 T4 = 2)
  // y = d u + (b1 − a1 d) x1 + (1 − d) x2, u = K(|V| − Vref) = R0 at z0
  const std::string rec_fmt =
      R"({{"uid": 1, "name": "sv2", "generator": 2, "k": 20.0,
     "t1": {}, "t2": 1.0, "t3": 0.15, "t4": 1.0, "t5": 0.005,
     "rmin": 10.0, "vmax": 1.2, "vmin": -0.2, "cbase": 80.0,
     "mbase": 100.0}})";
  for (const double t1 : {0.0, 0.3}) {
    CAPTURE(t1);
    auto sim =
        build_svc(dyn_svc(std::vformat(rec_fmt, std::make_format_args(t1))));
    auto& sv = svc_device(*sim);
    const std::vector<double> z0(sim->initial_state().begin(),
                                 sim->initial_state().end());
    const bool lead = t1 > 0.0;
    const double r0 = z0[sv.var_r().pos()];
    // y as a function of x2 at x1 = 0 and z0's voltage
    const auto x2_for = [&](double y) { return lead ? ((2.0 * r0) - y) : y; };
    SUBCASE("nominal")
    {
      auto z = z0;
      set_var(*sim, z, "SVC2.x1", 0.05);
      check_fd_svc(*sim, z);
      CHECK(sv.lead_lag_mode() == 0);
      CHECK(sv.thyristor_mode() == 0);
    }
    SUBCASE("lead-lag output clamped at VMAX and VMIN")
    {
      auto z = z0;
      set_var(*sim, z, "SVC2.x2", x2_for(1.6));
      check_fd_svc(*sim, z);
      CHECK(sv.lead_lag_mode() == 1);
      set_var(*sim, z, "SVC2.x2", x2_for(-0.7));
      check_fd_svc(*sim, z);
      CHECK(sv.lead_lag_mode() == -1);
    }
    SUBCASE("thyristor at its limits")
    {
      auto z = z0;
      set_var(*sim, z, "SVC2.r", 1.0);
      set_var(*sim, z, "SVC2.x2", x2_for(1.1));
      check_fd_svc(*sim, z);
      CHECK(sv.lead_lag_mode() == 0);
      CHECK(sv.thyristor_mode() == 1);
      set_var(*sim, z, "SVC2.r", 0.1);
      set_var(*sim, z, "SVC2.x2", x2_for(0.0));
      // from the upper limit a mode update first releases (+1 -> 0), as
      // a crossing would; the second one finds the lower limit
      (void)sim->problem().update_modes(0.0, z);
      check_fd_svc(*sim, z);
      CHECK(sv.thyristor_mode() == -1);
      // and clamped at the same time
      set_var(*sim, z, "SVC2.x2", x2_for(-0.5));
      check_fd_svc(*sim, z);
      CHECK(sv.lead_lag_mode() == -1);
      CHECK(sv.thyristor_mode() == -1);
    }
  }
}

TEST_CASE("CSVGN1: common rotation is neutral, flat start")  // NOLINT
{
  auto sim = build_svc(dyn_svc(svc(), "", /*machine=*/true));
  CHECK(sim->init_residual() < 1e-10);
  const auto& pb = sim->problem();
  const auto rc = rotation_check(pb, sim->initial_state(), 0.0, 0.7);
  CHECK(rc.r_norm > 0.5);
  CHECK(rc.phi_change < 1e-10);
  CHECK(rc.jr < 1e-7);
  SimulationOptions opts;
  opts.t_end = 3.0;
  opts.output_dt = 0.5;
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

TEST_CASE("CSVGN1: regulation direction and the reactor limits")  // NOLINT
{
  // load step at B3: a heavier load drops |V2|, the SVC lowers its reactor
  // (more capacitive Q) and pulls |V2| back towards Vref (K = 20: the
  // steady-state droop is ΔR/K)
  auto run_step = [](double g)
  {
    auto sim =
        build_svc(dyn_svc(svc(),
                          std::format(R"({{"uid": 1, "name": "s", "time": 0.1,
          "type": "load_step", "bus": 3, "g": {}, "b": 0.0}})",
                                      g)));
    SimulationOptions opts;
    opts.t_end = 3.0;
    opts.output_dt = 0.01;
    Trajectory traj;
    auto rep = sim->run(opts, traj);
    REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
    auto& sv = svc_device(*sim);
    const auto& z0 = traj.z.front();
    const auto& z1 = traj.z.back();
    struct Out
    {
      double r0, r1, q0, q1, v1;
      int mode;
    };
    return Out {
        .r0 = z0[sv.var_r().pos()],
        .r1 = z1[sv.var_r().pos()],
        .q0 = sv.q(z0),
        .q1 = sv.q(z1),
        .v1 = bus_vmag(*sim, z1, "B2"),
        .mode = sv.thyristor_mode(),
    };
  };
  const auto small = run_step(0.2);
  MESSAGE(std::format("small step: R {} -> {}, Q {} -> {}, |V2| {}",
                      small.r0,
                      small.r1,
                      small.q0,
                      small.q1,
                      small.v1));
  CHECK(small.r1 < small.r0);
  CHECK(small.q1 > small.q0);
  CHECK(small.v1 < 1.0);
  CHECK(small.v1 > 1.0 - (small.r0 / 20.0) - 1e-6);  // above Vref
  CHECK(small.mode == 0);
  // a large step drives the reactor to its floor (RMIN = 0): pure capacitor
  const auto large = run_step(3.0);
  MESSAGE(std::format(
      "large step: R {} -> {}, mode {}", large.r0, large.r1, large.mode));
  CHECK(large.r1 == doctest::Approx(0.0).epsilon(1e-9));
  CHECK(large.mode == -1);
}

TEST_CASE("CSVGN1: 3-bus load step vs PSS/E (PSD test 49)")  // NOLINT
{
  // PowerSimulationsDynamics test 49 with the PSS/E results it ships:
  // PSS/E GENCLS H = 0 at bus 1 (an infinite-inertia EMF behind ZSORCE:
  // infinite_inertia), CSVGN1 on bus 3 (CBASE 60 Mvar, 500 Mvar reactor),
  // the constant-impedance load at bus 2 stepped from 455 MW to 400 MW
  // (at the load-flow voltage) at 5 ms; 70 ms
  const std::string dir = "psse_csvgn1/";
  auto c = load_case(dir + "psse_csvgn1.json", dir + "psse_csvgn1.dyn.json");
  auto sim = Simulation::build(c.net, c.dyn);
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  CHECK((*sim)->init_residual() < 1e-9);
  SimulationOptions opts;
  opts.t_end = 0.07;
  opts.output_dt = 1e-4;
  opts.dae.rtol = 1e-7;
  opts.dae.atol = 1e-9;
  opts.dae.h_max = 1e-4;
  Trajectory traj;
  auto rep = (*sim)->run(opts, traj);
  REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
  const auto ref_file = case_path(dir + "reference/psse_csvgn1_load_step.csv");
  double worst_all = 0.0;
  for (std::size_t k = 1; k <= 3; ++k) {
    const auto ref = read_xy(ref_file, 0, k);
    REQUIRE(ref.size() > 600);
    const int cr = traj.column(std::format("b{}.vr", k));
    const int ci = traj.column(std::format("b{}.vi", k));
    REQUIRE((cr >= 0 && ci >= 0));
    const auto e = compare(
        ref,
        [&](double t) { return std::hypot(traj.at(cr, t), traj.at(ci, t)); },
        0.0,
        0.07);
    std::println("| PSS/E CSVGN1 | |V{}| | {:.2e} |", k, e.max);
    worst_all = std::max(worst_all, e.max);
  }
  // PSD's own acceptance against these PSS/E results is 1e-3; gtopt
  // matches them within 2e-6
  CHECK(worst_all < 1e-5);
  const auto& z1 = traj.z.back();
  CHECK(z1[static_cast<std::size_t>((*sim)->var_index("G1.dw"))]
        == doctest::Approx(0.0).epsilon(1e-14));

  SUBCASE("gtopt h = 0 instead: a fixed terminal voltage, and a warning")
  {
    auto c2 = c;
    c2.dyn.gencls_array[0].infinite_inertia.reset();
    CHECK(count_rule(validate_case(c2.net, c2.dyn), "semantics.infinite_bus")
          == 1);
    CHECK(count_rule(validate_case(c.net, c.dyn), "semantics.infinite_bus")
          == 0);
    auto sim2 = Simulation::build(c2.net, c2.dyn);
    REQUIRE_MESSAGE(sim2.has_value(), gtopt::stab::test::error_of(sim2));
    Trajectory traj2;
    auto rep2 = (*sim2)->run(opts, traj2);
    REQUIRE_MESSAGE(rep2.has_value(), gtopt::stab::test::error_of(rep2));
    const int cr = traj2.column("b1.vr");
    const int ci = traj2.column("b1.vi");
    REQUIRE((cr >= 0 && ci >= 0));
    // |V1| stays 1 while PSS/E's rises to 1.0086
    CHECK(std::hypot(traj2.at(cr, 0.03), traj2.at(ci, 0.03))
          == doctest::Approx(1.0).epsilon(1e-9));
  }
}
