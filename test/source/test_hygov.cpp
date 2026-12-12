// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * PSS/E HYGOV hydro turbine-governor (`governor_dae.hpp`): steady state,
 * validation, Jacobian vs finite differences in every limiter mode,
 * rotation equivariance and flat start, the governor's response to a
 * load step, and the literature tier: PSS/E results of
 * PowerSimulationsDynamics' test 31 (3-bus, GENROU + SEXS + HYGOV, line
 * trip; cases/psse_hygov).
 */
#include <algorithm>
#include <cmath>
#include <format>
#include <memory>
#include <numbers>
#include <print>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt_stability/models/governor_dae.hpp>
#include <gtopt_stability/models/model_registry.hpp>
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
using gtopt::stab::test::rotation_check;

namespace
{

constexpr std::string_view k_dir = "psse_hygov/";

LoadedCase hygov_case()
{
  return load_case(std::string {k_dir} + "psse_hygov.json",
                   std::string {k_dir} + "psse_hygov.dyn.json");
}

std::unique_ptr<Simulation> build(const LoadedCase& c)
{
  auto sim = Simulation::build(c.net, c.dyn);
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  return std::move(*sim);
}

HygovDae& hygov_device(Simulation& sim)
{
  for (const auto& d : sim.problem().devices()) {
    if (auto* h = dynamic_cast<HygovDae*>(d.get())) {
      return *h;
    }
  }
  FAIL("no HYGOV device");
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

TEST_CASE("HYGOV: steady state, schema, validation")  // NOLINT
{
  auto c = hygov_case();
  c.dyn.event_array.clear();
  auto sim = build(c);
  CHECK(sim->init_residual() < 1e-9);
  const auto& pb = sim->problem();
  std::vector<double> zdot(static_cast<std::size_t>(pb.size()));
  pb.derivatives(0.0, sim->initial_state(), zdot);
  CHECK(std::ranges::max(zdot, {}, [](double x) { return std::abs(x); })
        == doctest::Approx(0.0).epsilon(1e-10));
  auto& hg = hygov_device(*sim);
  const auto z0 = sim->initial_state();
  // Pm0 = 1 p.u. (100 MW on 100 MVA): q0 = g0 = c0 = 1/1.5 + 0.08
  const double q0 = (1.0 / 1.5) + 0.08;
  CHECK(z0[hg.var_pm().pos()] == doctest::Approx(1.0).epsilon(1e-6));
  CHECK(z0[hg.var_q().pos()] == doctest::Approx(q0).epsilon(1e-6));
  CHECK(z0[hg.var_g().pos()] == doctest::Approx(q0).epsilon(1e-6));
  CHECK(z0[hg.var_c().pos()] == doctest::Approx(q0).epsilon(1e-6));
  CHECK(hg.nref() == doctest::Approx(0.05 * q0).epsilon(1e-6));
  CHECK(hg.rate_mode() == 0);
  CHECK(hg.gate_mode() == 0);

  SUBCASE("validate_case")
  {
    CHECK(validate_case(c.net, c.dyn).ok());
    auto bad = c;
    auto& h = bad.dyn.hygov_array[0];
    h.r_temp = 0.0;
    h.tg = -1.0;
    h.gmin = 1.2;  // > gmax
    h.qnl = -0.1;
    const auto r = validate_case(bad.net, bad.dyn);
    CHECK_FALSE(r.ok());
    CHECK(count_rule(r, "range.positive") == 2);  // r_temp, tg
    CHECK(count_rule(r, "range.bounds") == 1);
    CHECK(count_rule(r, "range.non_negative") == 1);  // qnl
  }
  SUBCASE("one governor per machine")
  {
    auto two = c;
    two.dyn.tgov1_array.push_back(Tgov1 {
        .uid = 1,
        .name = "TGOV1 102",
        .generator = 2,
        .r = 0.05,
        .t1 = 0.5,
        .vmax = 1.5,
        .vmin = 0.0,
        .t2 = 1.0,
        .t3 = 3.0,
    });
    CHECK(count_rule(validate_case(two.net, two.dyn), "unique.governor") == 1);
  }
  SUBCASE("an initial gate outside [GMIN, GMAX] is an error")
  {
    auto lo = c;
    lo.dyn.hygov_array[0].gmax = 0.5;  // q0 = 0.7467
    auto s = Simulation::build(lo.net, lo.dyn);
    REQUIRE_FALSE(s.has_value());
    CHECK(s.error().find("outside [GMIN, GMAX]") != std::string::npos);
  }
}

TEST_CASE("HYGOV: Jacobian vs finite differences in every mode")  // NOLINT
{
  auto c = hygov_case();
  c.dyn.event_array.clear();
  c.dyn.hygov_array[0].dturb = 0.4;  // the Δω·g term too
  auto sim = build(c);
  auto& hg = hygov_device(*sim);
  const std::vector<double> z0(sim->initial_state().begin(),
                               sim->initial_state().end());
  const double c0 = z0[hg.var_c().pos()];
  SUBCASE("nominal, off the operating point")
  {
    auto z = z0;
    set_var(*sim, z, "HYGOV 102.x", 1e-3);  // v = 1e-3/(r Tf) + ... < VELM
    set_var(*sim, z, "G102.dw", 2e-3);
    set_var(*sim, z, "HYGOV 102.q", c0 * 1.05);
    set_var(*sim, z, "HYGOV 102.g", c0 * 0.97);
    check_fd(*sim, z);
    CHECK(hg.rate_mode() == 0);
    CHECK(hg.gate_mode() == 0);
  }
  SUBCASE("velocity limit, both directions")
  {
    auto z = z0;
    // v = x/(r Tr) + (e − x)/(r Tf): the Tf term rules, x < 0 opens
    set_var(*sim, z, "HYGOV 102.x", -0.05);  // v ≈ 1.28 > VELM = 0.1
    check_fd(*sim, z);
    CHECK(hg.rate_mode() == 1);
    set_var(*sim, z, "HYGOV 102.x", 0.05);
    (void)sim->problem().update_modes(0.0, z);  // release first
    check_fd(*sim, z);
    CHECK(hg.rate_mode() == -1);
  }
  SUBCASE("gate at GMAX and at GMIN (non-windup)")
  {
    auto z = z0;
    set_var(*sim, z, "HYGOV 102.c", 1.0);
    set_var(*sim, z, "HYGOV 102.x", -0.05);
    check_fd(*sim, z);
    CHECK(hg.gate_mode() == 1);
    set_var(*sim, z, "HYGOV 102.c", 0.0);
    set_var(*sim, z, "HYGOV 102.x", 0.05);
    (void)sim->problem().update_modes(0.0, z);
    check_fd(*sim, z);
    CHECK(hg.gate_mode() == -1);
  }
  SUBCASE("a closed gate is floored, no division by zero")
  {
    auto z = z0;
    set_var(*sim, z, "HYGOV 102.g", 0.0);
    std::vector<double> phi(z.size());
    sim->problem().phi(0.0, z, phi);
    CHECK(std::ranges::all_of(phi, [](double v) { return std::isfinite(v); }));
    // (h = (q/1e-4)² ~ 6e7: finite differences are noise there)
  }
}

TEST_CASE("HYGOV: common rotation is neutral, flat start")  // NOLINT
{
  auto c = hygov_case();
  c.dyn.event_array.clear();
  auto sim = build(c);
  const auto& pb = sim->problem();
  const auto rc = rotation_check(pb, sim->initial_state(), 0.0, 0.7);
  CHECK(rc.r_norm > 0.5);
  CHECK(rc.phi_change < 1e-10);
  CHECK(rc.jr < 1e-7);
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

TEST_CASE(
    "HYGOV: a load step opens the gate, the droop closes it again")  // NOLINT
{
  // more load at bus 103: the rotor slows, the governor opens the gate;
  // the infinite bus holds the frequency, so at rest Δω = 0 and the
  // permanent droop (e = nref − R c = 0) brings the gate back to c0
  auto c = hygov_case();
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
  auto& hg = hygov_device(*sim);
  SimulationOptions opts;
  opts.t_end = 200.0;
  opts.output_dt = 1.0;
  Trajectory traj;
  auto rep = sim->run(opts, traj);
  REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
  const auto& z0 = traj.z.front();
  const auto& z1 = traj.z.back();
  const double c0 = z0[hg.var_c().pos()];
  const double c1 = z1[hg.var_c().pos()];
  const double dw1 = z1[static_cast<std::size_t>(sim->var_index("G102.dw"))];
  MESSAGE(std::format("c {} -> {}, dw {}", c0, c1, dw1));
  double c_max = c0;
  double dw_min = 0.0;
  const auto iw = static_cast<std::size_t>(sim->var_index("G102.dw"));
  for (const auto& z : traj.z) {
    c_max = std::max(c_max, z[hg.var_c().pos()]);
    dw_min = std::min(dw_min, z[iw]);
  }
  MESSAGE(std::format("c max {}, dw min {}", c_max, dw_min));
  // the load slows the rotor first: the governor opens the gate
  CHECK(dw_min < -1e-6);
  CHECK(c_max > c0 + 1e-5);
  CHECK(dw1 == doctest::Approx(0.0).epsilon(1e-6));
  CHECK(c1 == doctest::Approx(c0).epsilon(1e-4));
}

TEST_CASE("HYGOV: 3-bus line trip vs PSS/E (PSD test 31)")  // NOLINT
{
  // PowerSimulationsDynamics test 31 with the PSS/E results it ships:
  // GENCLS H = 0 at bus 101 (infinite_inertia behind ZSORCE x = 1e-5),
  // GENROU + SEXS + HYGOV at bus 102, constant-impedance load at 103;
  // line 101-102 trips at 1 s; 20 s
  auto c = hygov_case();
  auto sim = build(c);
  CHECK(sim->init_residual() < 1e-8);
  SimulationOptions opts;
  opts.t_end = 20.0;
  opts.output_dt = 0.005;
  opts.dae.rtol = 1e-7;
  opts.dae.atol = 1e-9;
  opts.dae.h_max = 5e-3;
  Trajectory traj;
  auto rep = (*sim).run(opts, traj);
  REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
  const auto ref_file =
      case_path(std::string {k_dir} + "reference/psse_hygov_line_trip.csv");
  const auto vt = read_xy(ref_file, 0, 1);
  const auto delta = read_xy(ref_file, 0, 2);
  const auto dw = read_xy(ref_file, 0, 3);
  REQUIRE(vt.size() > 3000);
  const int cr = traj.column("b102.vr");
  const int ci = traj.column("b102.vi");
  const int cd = traj.column("G102.delta");
  const int cw = traj.column("G102.dw");
  REQUIRE((cr >= 0 && ci >= 0 && cd >= 0 && cw >= 0));
  // PSS/E's ANGLE [deg] is the rotor angle in the same frame; gtopt's δ
  // may differ by a constant (the d/q axis convention): take it at t = 0
  const double off =
      traj.at(cd, 0.0) - (delta.front().second * std::numbers::pi / 180.0);
  // PSS/E writes the trip instant twice (t = 0.999999, before and
  // after): compare off that instant
  const auto err = [](const auto& ref, const auto& f)
  {
    return std::max(compare(ref, f, 0.0, 0.9999).max,
                    compare(ref, f, 1.0001, 20.0).max);
  };
  const auto vmag = [&](double t)
  { return std::hypot(traj.at(cr, t), traj.at(ci, t)); };
  const auto ddeg = [&](double t)
  { return (traj.at(cd, t) - off) * 180.0 / std::numbers::pi; };
  const auto dwv = [&](double t) { return traj.at(cw, t); };
  struct
  {
    double max;
  } ev {err(vt, vmag)}, ed {err(delta, ddeg)}, ew {err(dw, dwv)};
  std::println("| PSS/E HYGOV | offset δ | {:.4f} rad |", off);
  std::println("| PSS/E HYGOV | |V102| | {:.2e} p.u. |", ev.max);
  std::println("| PSS/E HYGOV | δ | {:.2e} deg |", ed.max);
  std::println("| PSS/E HYGOV | Δω | {:.2e} p.u. |", ew.max);
  // PSD's own acceptance against these results: 1e-3 p.u. on |V| and
  // ω, 1e-2 rad (0.57 deg) on δ
  CHECK(ev.max < 5e-4);
  CHECK(ed.max < 0.02);
  CHECK(ew.max < 1e-5);
}

TEST_CASE(
    "contract-only models: listed by the registry, rejected early")  // NOLINT
{
  // the schema models with no DAE yet; HYGOV, IEEEST, IEEEG1, ESST4B,
  // PSS2A left it
  std::vector<std::string_view> names;
  for (const auto* k : contract_only_models()) {
    names.push_back(k->name);
    CHECK(k->build == nullptr);
  }
  CHECK(names == std::vector<std::string_view> {"esst1a", "pss1a"});
  CHECK(find_model_kind("hygov")->build != nullptr);
  CHECK(find_model_kind("ieeest")->build != nullptr);
  CHECK(find_model_kind("ieeeg1")->build != nullptr);
  CHECK(find_model_kind("esst4b")->build != nullptr);
  auto c = hygov_case();
  CHECK(contract_only_errors(c.dyn).empty());
  c.dyn.pss1a_array.push_back(Pss1a {.uid = 1, .name = "st", .generator = 2});
  c.dyn.pss1a_array.push_back(Pss1a {.uid = 2, .name = "st2", .generator = 2});
  const auto errs = contract_only_errors(c.dyn);
  REQUIRE(errs.size() == 1);
  CHECK(errs[0].find("model PSS1A is not implemented") != std::string::npos);
  CHECK(errs[0].find("2 record(s) in pss1a_array") != std::string::npos);
  CHECK(count_rule(validate_case(c.net, c.dyn), "model.unsupported") == 1);
  auto s = Simulation::build(c.net, c.dyn);
  REQUIRE_FALSE(s.has_value());
  CHECK(s.error().find("model PSS1A is not implemented") != std::string::npos);
}
