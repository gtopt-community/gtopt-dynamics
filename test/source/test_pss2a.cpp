// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      test_pss2a.cpp
 * @brief     PSS2A / PSS2B dual-input stabilizer and the reference_change
 *            event: Jacobian in every mode, flat start, the PSS/E results
 *            of PowerSimulationsDynamics tests 52 (PSS2A) and 53 (PSS2B),
 *            absolute vs delta reference steps, validation
 */

#include <algorithm>
#include <cmath>
#include <expected>
#include <format>
#include <functional>
#include <memory>
#include <print>
#include <string>
#include <string_view>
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

constexpr std::string_view k_dir = "psse_pss2a/";

LoadedCase pss_case(std::string_view dyn = "psse_pss2a.dyn.json")
{
  return load_case(std::string {k_dir} + "psse_pss2a.json",
                   std::string {k_dir} + std::string {dyn});
}

std::unique_ptr<Simulation> build(const LoadedCase& c)
{
  auto sim = Simulation::build(c.net, c.dyn);
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  return std::move(*sim);
}

Trajectory run(Simulation& sim, double t_end)
{
  SimulationOptions opts;
  opts.t_end = t_end;
  opts.output_dt = 0.005;
  opts.dae.rtol = 1e-7;
  opts.dae.atol = 1e-9;
  opts.dae.h_max = 5e-3;
  Trajectory traj;
  auto rep = sim.run(opts, traj);
  REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
  return traj;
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

struct Errors
{
  double pe {0.0};
  double v {0.0};
  double w {0.0};
};

/// |V1|, Pe and ω of the case against the PSS/E columns t, Pe, V1, ω.
Errors vs_psse(std::string_view dyn, std::string_view ref_csv)
{
  auto c = pss_case(dyn);
  auto sim = build(c);
  CHECK(sim->init_residual() < 1e-8);
  const auto traj = run(*sim, 20.0);
  const auto ref =
      case_path(std::string {k_dir} + "reference/" + std::string {ref_csv});
  const auto pe = read_xy(ref, 0, 1);
  const auto v1 = read_xy(ref, 0, 2);
  const auto w = read_xy(ref, 0, 3);
  REQUIRE(pe.size() > 3000);
  const int r1 = traj.column("GENBUS.vr");
  const int i1 = traj.column("GENBUS.vi");
  const int r2 = traj.column("INFBUS.vr");
  const int i2 = traj.column("INFBUS.vi");
  const int cw = traj.column("G1.dw");
  REQUIRE((r1 >= 0 && i1 >= 0 && r2 >= 0 && i2 >= 0 && cw >= 0));
  // the only element at GENBUS: Pe = the flow on the lossless line
  // P12 = Re(V1 · conj((V1 − V2)/(j X))), X = 0.45
  const auto p12 = [&](double t)
  {
    const double a = traj.at(r1, t);
    const double b = traj.at(i1, t);
    const double c2 = traj.at(r2, t);
    const double d = traj.at(i2, t);
    return ((b * c2) - (a * d)) / 0.45;
  };
  const auto vm = [&](double t)
  { return std::hypot(traj.at(r1, t), traj.at(i1, t)); };
  const auto om = [&](double t) { return 1.0 + traj.at(cw, t); };
  // off the reference step (PSS/E writes t = 1 twice)
  const auto err = [](const auto& r, const auto& f)
  {
    return std::max(compare(r, f, 0.0, 0.999).max,
                    compare(r, f, 1.001, 20.0).max);
  };
  return {.pe = err(pe, p12), .v = err(v1, vm), .w = err(w, om)};
}

}  // namespace

TEST_CASE("PSS2A: registry, steady state, flat start")  // NOLINT
{
  CHECK(find_model_kind("pss2a")->build != nullptr);
  CHECK(find_model_kind("pss2a")->contract_records == nullptr);
  for (const auto* dyn : {"psse_pss2a.dyn.json", "psse_pss2b.dyn.json"}) {
    CAPTURE(dyn);
    auto c = pss_case(dyn);
    c.dyn.event_array.clear();
    auto sim = build(c);
    CHECK(sim->init_residual() < 1e-8);
    const auto traj = run(*sim, 3.0);
    double drift = 0.0;
    for (const auto& zs : traj.z) {
      for (std::size_t i = 0; i < zs.size(); ++i) {
        drift = std::max(drift, std::abs(zs[i] - traj.z.front()[i]));
      }
    }
    CHECK(drift < 1e-8);
  }
}

TEST_CASE("PSS2A: Jacobian vs finite differences in every mode")  // NOLINT
{
  // the PSS/E data, a full ramp-tracking filter (M·N = 8: four
  // second-order sections) and every washout bypassed (TW = 0)
  const std::vector<std::function<void(Pss2a&)>> variants {
      [](Pss2a&) {},
      [](Pss2a& p)
      {
        p.m = 4;
        p.n = 2;
        p.t6 = 0.05;
        p.t10 = 0.3;
        p.t11 = 0.1;
      },
      [](Pss2a& p)
      {
        p.tw2 = 0.0;
        p.tw4 = 0.0;
        p.m = 0;
        p.n = 0;
      },
  };
  int vi = 0;
  for (const auto& mutate : variants) {
    CAPTURE(vi++);
    for (const auto* dyn : {"psse_pss2a.dyn.json", "psse_pss2b.dyn.json"}) {
      CAPTURE(dyn);
      auto c = pss_case(dyn);
      c.dyn.event_array.clear();
      mutate(c.dyn.pss2a_array.front());
      auto sim = build(c);
      CHECK(sim->init_residual() < 1e-8);
      std::vector<double> z(sim->initial_state().begin(),
                            sim->initial_state().end());
      CHECK(check_fd_at(*sim, z) == 0);
      for (std::size_t i = 0; i < z.size(); ++i) {
        const double u = std::sin((1.9 * static_cast<double>(i)) + 0.4);
        z[i] += 0.002 * u * std::max(0.1, std::abs(z[i]));
      }
      CHECK(check_fd_at(*sim, z) == 0);
      // the input and output limits forced on through their roots
      const int n = check_each_mode(
          [&] -> std::expected<std::unique_ptr<Simulation>, std::string>
          { return Simulation::build(c.net, c.dyn); },
          "PSS 1");
      CHECK(n >= 2);
    }
  }
}

TEST_CASE("PSS2A: Vref step vs PSS/E (PSD test 52)")  // NOLINT
{
  const auto e = vs_psse("psse_pss2a.dyn.json", "pss2a_results_psse.csv");
  std::println("| PSS/E PSS2A | Pe | {:.2e} p.u. |", e.pe);
  std::println("| PSS/E PSS2A | |V1| | {:.2e} p.u. |", e.v);
  std::println("| PSS/E PSS2A | ω | {:.2e} p.u. |", e.w);
  // PSD's own acceptance: Pe 5e-3, |V| 2e-3, ω 1e-4; measured Pe
  // 3.6e-5, |V| 1.3e-5, ω 5.9e-7
  CHECK(e.pe < 2e-4);
  CHECK(e.v < 1e-4);
  CHECK(e.w < 1e-5);
}

TEST_CASE("PSS2B: Vref step vs PSS/E (PSD test 53)")  // NOLINT
{
  const auto e = vs_psse("psse_pss2b.dyn.json", "pss2b_results_psse.csv");
  std::println("| PSS/E PSS2B | Pe | {:.2e} p.u. |", e.pe);
  std::println("| PSS/E PSS2B | |V1| | {:.2e} p.u. |", e.v);
  std::println("| PSS/E PSS2B | ω | {:.2e} p.u. |", e.w);
  // measured Pe 1.2e-4, |V| 2.8e-5, ω 1.7e-6
  CHECK(e.pe < 5e-4);
  CHECK(e.v < 1e-4);
  CHECK(e.w < 1e-5);
}

TEST_CASE("reference_change: absolute and delta give the same run")  // NOLINT
{
  auto ca = pss_case();
  auto sa = build(ca);
  double vref0 = 0.0;
  for (const auto& d : sa->problem().devices()) {
    if (d->name() == "SEXS 1") {
      vref0 = d->reference("vref").value_or(0.0);
    }
  }
  REQUIRE(vref0 > 0.9);
  const auto ta = run(*sa, 3.0);
  auto cd = pss_case();
  auto& ev = cd.dyn.event_array.front();
  ev.mode = std::string {"delta"};
  ev.value = 1.04691 - vref0;
  auto sd = build(cd);
  const auto td = run(*sd, 3.0);
  REQUIRE(ta.z.size() == td.z.size());
  double diff = 0.0;
  for (std::size_t k = 0; k < ta.z.size(); ++k) {
    for (std::size_t i = 0; i < ta.z[k].size(); ++i) {
      diff = std::max(diff, std::abs(ta.z[k][i] - td.z[k][i]));
    }
  }
  CHECK(diff < 1e-9);
  // the step moved the machine: the terminal voltage rises
  const auto v = ta.vmag("GENBUS");
  CHECK(v.back() > v.front() + 1e-3);
}

TEST_CASE("reference_change: a governor's pref")  // NOLINT
{
  // HYGOV (native) of the PSS/E HYGOV case: a +0.05 p.u. pref (nref)
  // step opens the gate
  auto c =
      load_case("psse_hygov/psse_hygov.json", "psse_hygov/psse_hygov.dyn.json");
  c.dyn.event_array = {
      Event {.uid = 1,
             .name = "pref",
             .time = 0.5,
             .type = "reference_change",
             .generator = 2,
             .ref = std::string {"pref"},
             .value = 0.05,
             .mode = std::string {"delta"}},
  };
  auto sim = build(c);
  SimulationOptions opts;
  opts.t_end = 5.0;
  opts.output_dt = 0.5;
  Trajectory traj;
  auto rep = sim->run(opts, traj);
  REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
  const auto c_gate = traj.series("HYGOV 102.c");
  REQUIRE(!c_gate.empty());
  CHECK(c_gate.back() > c_gate.front() + 1e-3);
}

TEST_CASE("reference_change and PSS2A: validation and build errors")  // NOLINT
{
  const auto has = [](const gtopt::ValidationResult& r, std::string_view rule)
  {
    return std::ranges::any_of(r.diagnostics(),
                               [&](const gtopt::Diagnostic& d)
                               { return d.meta.rule == rule; });
  };
  SUBCASE("event fields")
  {
    auto c = pss_case();
    auto& ev = c.dyn.event_array.front();
    ev.ref = std::string {"qref"};
    ev.mode = std::string {"ramp"};
    ev.value.reset();
    const auto r = validate_case(c.net, c.dyn);
    CHECK(has(r, "enum.ref"));
    CHECK(has(r, "enum.mode"));
    CHECK(has(r, "event.missing_value"));
  }
  SUBCASE("X'' = X' with T'' = 999: PSS/E's no-damper machine is a warning")
  {
    auto c = pss_case();  // PSD's GENROU: T''d0 = T''q0 = 999, X'' = X'
    auto r = validate_case(c.net, c.dyn);
    CHECK_MESSAGE(r.ok(), error_text(r));
    CHECK(count_rule(r, "degenerate.damper") == 2);
    CHECK(count_rule(r, "range.order") == 0);
    // with a real damper (X'' < X') the same T'' is still an error
    c.dyn.genrou_array.front().xdpp = 0.25;
    r = validate_case(c.net, c.dyn);
    CHECK_FALSE(r.ok());
    CHECK(count_rule(r, "range.order") >= 1);
  }
  SUBCASE("a generator without that reference is a build error")
  {
    auto c = pss_case();
    c.dyn.event_array.front().ref = std::string {"pref"};  // no governor
    auto sim = Simulation::build(c.net, c.dyn);
    REQUIRE_FALSE(sim.has_value());
    CHECK_MESSAGE(
        sim.error().contains("no controller with the reference 'pref'"),
        gtopt::stab::test::error_of(sim));
  }
  SUBCASE("PSS2A ranges")
  {
    auto c = pss_case();
    auto& p = c.dyn.pss2a_array.front();
    p.m = 5;
    p.n = 2;  // M·N = 10 > 8
    p.ics2 = 6;
    p.ib1 = 3;
    p.t2 = 0.0;  // lead T1 without a lag
    const auto r = validate_case(c.net, c.dyn);
    CHECK(has(r, "range.rtf"));
    CHECK(has(r, "enum.ics"));
    CHECK(has(r, "model.unsupported"));
    CHECK(has(r, "range.proper"));
  }
  SUBCASE("ESST4B ranges")
  {
    auto c = load_case("openipsl_esst4b/openipsl_esst4b.json",
                       "openipsl_esst4b/openipsl_esst4b.dyn.json");
    auto& p = c.dyn.esst4b_array.front();
    p.kp = 0.0;
    p.kpm = 0.0;
    p.kim = 0.0;
    p.vrmin = 2.0;  // above VRMAX
    const auto r = validate_case(c.net, c.dyn);
    CHECK(has(r, "range.positive"));
    CHECK(has(r, "range.bounds"));
  }
}
