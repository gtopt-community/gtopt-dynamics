// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      test_ggov1.cpp
 * @brief     GGOV1 (PSS/E GGOV1, GE general governor): steady state,
 *            Jacobian in every mode, flat start in both load-limiter
 *            forms, and the OpenIPSL SMIB fault against OpenIPSL
 *            PSSE.TG.GGOV1 (PSS/E verified)
 */

#include <algorithm>
#include <cmath>
#include <expected>
#include <memory>
#include <print>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt_stability/models/model_registry.hpp>
#include <gtopt_stability/validate_case.hpp>

#include "error_of.hpp"
#include "jacobian_fd.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::case_path;
using gtopt::stab::test::check_each_mode;
using gtopt::stab::test::compare;
using gtopt::stab::test::fd_jacobian_mismatches;
using gtopt::stab::test::load_case;
using gtopt::stab::test::LoadedCase;
using gtopt::stab::test::read_xy;

namespace
{

constexpr std::string_view k_dir = "openipsl_ggov1/";

LoadedCase ggov1_case()
{
  return load_case(std::string {k_dir} + "openipsl_ggov1.json",
                   std::string {k_dir} + "openipsl_ggov1.dyn.json");
}

std::unique_ptr<Simulation> build(const LoadedCase& c)
{
  auto sim = Simulation::build(c.net, c.dyn);
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  return std::move(*sim);
}

double value(const Simulation& s, std::string_view name)
{
  const int i = s.var_index(name);
  REQUIRE_MESSAGE(i >= 0, name);
  return s.initial_state()[static_cast<std::size_t>(i)];
}

int check_fd_at(Simulation& sim, const std::vector<double>& z)
{
  auto& pb = sim.problem();
  (void)pb.update_modes(0.0, z);
  std::vector<std::string> msgs;
  const int bad = fd_jacobian_mismatches(pb, z, 0.0, &msgs);
  for (const auto& m : msgs) {
    MESSAGE(m);
  }
  return bad;
}

}  // namespace

TEST_CASE("GGOV1: steady state matches OpenIPSL's initialisation")  // NOLINT
{
  auto c = ggov1_case();
  {
    // nonwindup: an exact equilibrium
    auto cn = ggov1_case();
    cn.dyn.ggov1_array.front().load_limiter = std::string {"nonwindup"};
    CHECK(build(cn)->init_residual() < 1e-8);
  }
  auto sim = build(c);
  // pss_e: the only residual is the load-limiter integrator winding up,
  // Kiload (Wfnl + Ldref / Kturb − fsr0) = 0.67 · 0.4, as in PSS/E
  CHECK(sim->init_residual() == doctest::Approx(0.67 * 0.4).epsilon(1e-6));
  // OpenIPSL: Pmech0 = Pe0 = 0.4, fsr0 = Pmech0 / Kturb + Wfnl, TEXM0 =
  // fsr0 (flag 0), FSRT clipped at 1, the load-limiter integrator at fsr0
  const double fsr0 = (0.4 / 1.5) + 0.2;
  CHECK(value(*sim, "gGOV1.pm") == doctest::Approx(0.4).epsilon(1e-6));
  CHECK(value(*sim, "gGOV1.fsr") == doctest::Approx(fsr0).epsilon(1e-6));
  CHECK(value(*sim, "gGOV1.vstroke") == doctest::Approx(fsr0).epsilon(1e-6));
  CHECK(value(*sim, "gGOV1.texm") == doctest::Approx(fsr0).epsilon(1e-6));
  CHECK(value(*sim, "gGOV1.fsrt") == doctest::Approx(1.0));
  CHECK(value(*sim, "gGOV1.ll") == doctest::Approx(fsr0).epsilon(1e-6));
  CHECK(find_model_kind("ggov1")->build != nullptr);
  CHECK(find_model_kind("ggov1")->validation == "openipsl-verified");
}

TEST_CASE("GGOV1: Jacobian vs finite differences in every mode")  // NOLINT
{
  auto c = ggov1_case();
  c.dyn.event_array.clear();
  // the droop on Pe, FSR and the stroke, speed-proportional fuel and Dm
  for (const int rsel : {1, -1, -2}) {
    CAPTURE(rsel);
    auto& g = c.dyn.ggov1_array.front();
    g.rselect = rsel;
    g.r = 0.04;
    g.flag = 1;
    g.dm = 0.05;
    g.db = 0.001;
    g.load_limiter = std::string {"nonwindup"};
    auto sim = build(c);
    CHECK(sim->init_residual() < 1e-8);
    std::vector<double> z(sim->initial_state().begin(),
                          sim->initial_state().end());
    CHECK(check_fd_at(*sim, z) == 0);
    for (std::size_t i = 0; i < z.size(); ++i) {
      const double u = std::sin((1.3 * static_cast<double>(i)) + 0.7);
      z[i] += 0.002 * u * std::max(0.1, std::abs(z[i]));
    }
    CHECK(check_fd_at(*sim, z) == 0);
  }
  for (const auto* mode : {"pss_e", "nonwindup"}) {
    CAPTURE(mode);
    c.dyn.ggov1_array.front().load_limiter = std::string {mode};
    {
      auto sim = build(c);
      const std::vector<double> z(sim->initial_state().begin(),
                                  sim->initial_state().end());
      CHECK(check_fd_at(*sim, z) == 0);
    }
    const int n = check_each_mode(
        [&] -> std::expected<std::unique_ptr<Simulation>, std::string>
        { return Simulation::build(c.net, c.dyn); },
        "gGOV1");
    CHECK(n >= 8);
  }
}

TEST_CASE("GGOV1: flat start; the PSS/E load limiter winds up")  // NOLINT
{
  // pss_e (default): the load-limiter integrator starts at fsr0 and
  // winds up (Kiload (tlim − TEXM) > 0) while FSRT stays at 1, exactly
  // as PSS/E and OpenIPSL; every other unknown stays flat.  nonwindup:
  // the 421.5 non-windup PI holds the integrator while FSRT is at 1.
  for (const auto* mode : {"pss_e", "nonwindup"}) {
    CAPTURE(mode);
    auto c = ggov1_case();
    c.dyn.event_array.clear();
    c.dyn.ggov1_array.front().load_limiter = std::string {mode};
    auto sim = build(c);
    SimulationOptions opts;
    opts.t_end = 5.0;
    opts.output_dt = 0.5;
    Trajectory traj;
    auto rep = sim->run(opts, traj);
    REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
    const int ll = traj.column("gGOV1.ll");
    REQUIRE(ll >= 0);
    double drift = 0.0;
    for (const auto& zs : traj.z) {
      for (std::size_t i = 0; i < zs.size(); ++i) {
        if (std::cmp_not_equal(i, ll)) {
          drift = std::max(drift, std::abs(zs[i] - traj.z.front()[i]));
        }
      }
    }
    CHECK(drift < 1e-8);
    const double ll0 = traj.z.front()[static_cast<std::size_t>(ll)];
    const double ll5 = traj.z.back()[static_cast<std::size_t>(ll)];
    if (std::string_view {mode} == "pss_e") {
      // Kiload (Wfnl + Ldref / Kturb − fsr0) = 0.67 · 0.4 per second
      CHECK(ll5 - ll0 == doctest::Approx(5.0 * 0.67 * 0.4).epsilon(1e-3));
    } else {
      CHECK(std::abs(ll5 - ll0) < 1e-10);
    }
  }
}

TEST_CASE("GGOV1: OpenIPSL SMIB fault vs PSSE.TG.GGOV1")  // NOLINT
{
  // OpenIPSL.Tests.Controls.PSSE.TG.GGOV1 with Teng = 0 and the load at
  // constant impedance (reference/GGOV1_Z.mo), OpenModelica 1.27.1:
  // GENROU + GGOV1 (isochronous, R = 0) at GEN1, GENCLS H = 0 at GEN2,
  // a bolted fault at FAULT 2.00-2.15 s; 10 s
  auto c = ggov1_case();
  auto sim = build(c);
  SimulationOptions opts;
  opts.t_end = 10.0;
  opts.output_dt = 0.005;
  opts.dae.rtol = 1e-7;
  opts.dae.atol = 1e-9;
  opts.dae.h_max = 5e-3;
  Trajectory traj;
  auto rep = sim->run(opts, traj);
  REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
  const auto ref =
      case_path(std::string {k_dir} + "reference/openipsl_ggov1_fault.csv");
  const auto vt = read_xy(ref, 0, 1);
  const auto delta = read_xy(ref, 0, 2);
  const auto dw = read_xy(ref, 0, 3);
  const auto pm = read_xy(ref, 0, 4);
  const auto fsr = read_xy(ref, 0, 6);
  REQUIRE(vt.size() > 2000);
  const int cr = traj.column("GEN1.vr");
  const int ci = traj.column("GEN1.vi");
  const int cd = traj.column("G1.delta");
  const int cw = traj.column("G1.dw");
  const int cp = traj.column("gGOV1.pm");
  const int cf = traj.column("gGOV1.fsr");
  REQUIRE((cr >= 0 && ci >= 0 && cd >= 0 && cw >= 0 && cp >= 0 && cf >= 0));
  const double off = traj.at(cd, 0.0) - delta.front().second;
  const auto err = [](const auto& r, const auto& f)
  {
    return std::max({compare(r, f, 0.0, 1.999).max,
                     compare(r, f, 2.001, 2.149).max,
                     compare(r, f, 2.151, 10.0).max});
  };
  const double ev = err(
      vt, [&](double t) { return std::hypot(traj.at(cr, t), traj.at(ci, t)); });
  const double ed = err(delta, [&](double t) { return traj.at(cd, t) - off; });
  const double ew = err(dw, [&](double t) { return traj.at(cw, t); });
  const double ep = err(pm, [&](double t) { return traj.at(cp, t); });
  const double ef = err(fsr, [&](double t) { return traj.at(cf, t); });
  std::println("| OpenIPSL GGOV1 | |V GEN1| | {:.2e} p.u. |", ev);
  std::println("| OpenIPSL GGOV1 | δ | {:.2e} rad |", ed);
  std::println("| OpenIPSL GGOV1 | Δω | {:.2e} p.u. |", ew);
  std::println("| OpenIPSL GGOV1 | Pm | {:.2e} p.u. |", ep);
  std::println("| OpenIPSL GGOV1 | FSR | {:.2e} p.u. |", ef);
  CHECK(ev < 2e-3);
  CHECK(ed < 5e-3);
  CHECK(ew < 1e-4);
  CHECK(ep < 2e-3);
  CHECK(ef < 2e-3);
}

TEST_CASE("GGOV1: validation and reference_change")  // NOLINT
{
  const auto has = [](const gtopt::ValidationResult& r, std::string_view rule)
  { return gtopt::stab::count_rule(r, rule) > 0; };
  SUBCASE("parts not modelled are errors, never silent")
  {
    auto c = ggov1_case();
    auto& g = c.dyn.ggov1_array.front();
    g.kdgov = 1.0;
    g.teng = 0.5;
    g.rselect = 3;
    g.load_limiter = std::string {"soft"};
    const auto r = validate_case(c.net, c.dyn);
    CHECK(has(r, "model.unsupported"));
    CHECK(has(r, "enum.rselect"));
    CHECK(has(r, "enum.load_limiter"));
  }
  SUBCASE("a pref step opens the valve")
  {
    auto c = ggov1_case();
    c.dyn.event_array.clear();
    auto& g = c.dyn.ggov1_array.front();
    g.r = 0.04;  // droop: the step settles
    c.dyn.event_array.push_back({.uid = 1,
                                 .name = "step",
                                 .time = 0.5,
                                 .type = "reference_change",
                                 .generator = 1,
                                 .ref = std::string {"pref"},
                                 .value = 0.01,
                                 .mode = std::string {"delta"}});
    auto sim = build(c);
    SimulationOptions opts;
    opts.t_end = 3.0;
    opts.output_dt = 0.01;
    Trajectory traj;
    auto rep = sim->run(opts, traj);
    REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
    const int cs = traj.column("gGOV1.vstroke");
    REQUIRE(cs >= 0);
    CHECK(traj.at(cs, 3.0) > traj.at(cs, 0.0) + 1e-3);
  }
}

TEST_CASE("GGOV1: Kdgov, Kimw and Trate (as SEN units use them)")  // NOLINT
{
  // Kdgov: a derivative zero branch at init; Kimw 0.002 with R 0.04 (TER
  // Los Guindos U2); Trate 50 MW on a 100 MVA machine: the governor
  // sees Pe·MBASE/Trate and returns Pm·Trate/MBASE (pm: machine base,
  // tctb: the turbine output on the turbine base)
  auto c = ggov1_case();
  c.dyn.event_array.clear();
  auto& g = c.dyn.ggov1_array.front();
  g.kdgov = 2.0;
  g.tdgov = 0.5;
  g.kimw = 0.002;
  g.r = 0.04;
  g.trate = 50.0;
  g.load_limiter = std::string {"nonwindup"};
  {
    const auto r = validate_case(c.net, c.dyn);
    CHECK(gtopt::stab::count_rule(r, "model.unsupported") == 0);
  }
  auto sim = build(c);
  CHECK(sim->init_residual() < 1e-8);
  CHECK(value(*sim, "gGOV1.pm") == doctest::Approx(0.4).epsilon(1e-6));
  CHECK(value(*sim, "gGOV1.tctb") == doctest::Approx(0.8).epsilon(1e-6));
  CHECK(value(*sim, "gGOV1.pe_f") == doctest::Approx(0.8).epsilon(1e-6));
  CHECK(value(*sim, "gGOV1.pmwset") == doctest::Approx(0.8).epsilon(1e-6));
  CHECK(value(*sim, "gGOV1.s7") == doctest::Approx(0.0));
  CHECK(value(*sim, "gGOV1.deriv") == doctest::Approx(0.0));
  {
    std::vector<double> z(sim->initial_state().begin(),
                          sim->initial_state().end());
    CHECK(check_fd_at(*sim, z) == 0);
    for (std::size_t i = 0; i < z.size(); ++i) {
      const double u = std::sin((1.3 * static_cast<double>(i)) + 0.7);
      z[i] += 0.002 * u * std::max(0.1, std::abs(z[i]));
    }
    CHECK(check_fd_at(*sim, z) == 0);
  }
  sim = build(c);  // the FD check moved the modes: a fresh build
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
  // Kimw needs a droop (its integrator is limited to ±1.1 R)
  g.r = 0.0;
  const auto bad = validate_case(c.net, c.dyn);
  CHECK(gtopt::stab::count_rule(bad, "model.unsupported") == 1);
}
