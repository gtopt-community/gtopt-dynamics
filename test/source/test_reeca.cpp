// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      test_reeca.cpp
 * @brief     REEC_A (PSS/E REECA1) graph: steady state of the eight
 *            OpenIPSL SMIB tests, Jacobian at t = 0, two tests against
 *            OpenIPSL at tight tolerance (the Q-priority circle with the
 *            sqrt eps, and the Tiq hold), validation rules, and the
 *            dPmax ramp in both rate conventions (hand ramp, ANDES)
 */

#include <algorithm>
#include <array>
#include <cmath>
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
using gtopt::stab::test::compare;
using gtopt::stab::test::fd_jacobian_mismatches;
using gtopt::stab::test::load_case;
using gtopt::stab::test::LoadedCase;
using gtopt::stab::test::read_xy;

namespace
{

constexpr std::string_view k_dir = "openipsl_reeca1/";
constexpr std::array<std::string_view, 8> k_tests {
    "CurrentLimitP",
    "CurrentLimitQ",
    "CurrentLimitCircle",
    "VoltageDipInjection",
    "VoltageDipTiqHold",
    "VoltageControl",
    "VoltageControlP",
    "VoltageQControl",
};

LoadedCase reeca_case(std::string_view test)
{
  return load_case(std::string {k_dir} + "openipsl_reeca1.json",
                   std::string {k_dir} + std::string {test} + ".dyn.json");
}

std::unique_ptr<Simulation> build(const LoadedCase& c)
{
  auto sim = Simulation::build(c.net, c.dyn);
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  return std::move(*sim);
}

struct Err
{
  double vt {0.0};
  double iqcmd {0.0};
  double ipcmd {0.0};
};

/// Max |gtopt − OpenIPSL| [p.u.] of |Vt|, Iqcmd, Ipcmd over 6 s, away
/// from the event instants of the reference.
Err versus_openipsl(std::string_view test, const SimulationOptions& opts)
{
  auto c = reeca_case(test);
  auto sim = build(c);
  Trajectory traj;
  auto rep = sim->run(opts, traj);
  REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
  const auto ref = case_path(std::string {k_dir} + "reference/openipsl_REECA1"
                             + std::string {test} + ".csv");
  const auto vt = read_xy(ref, 0, 1);
  const auto ipcmd = read_xy(ref, 0, 9);
  const auto iqcmd = read_xy(ref, 0, 10);
  REQUIRE(vt.size() > 1000);  // 5 ms + the event points
  const int cr = traj.column("GEN1.vr");
  const int ci = traj.column("GEN1.vi");
  const int cq = traj.column("RenewableController.iqcmd");
  const int cp = traj.column("RenewableController.ipcmd");
  REQUIRE((cr >= 0 && ci >= 0 && cq >= 0 && cp >= 0));
  // OpenModelica writes both sides of an event at the same t (the fault,
  // its clearing, the dip flag): skip ±2 ms around them, where a jump
  // shows only as a timing difference
  std::vector<double> events;
  for (std::size_t k = 1; k < vt.size(); ++k) {
    if (vt[k].first == vt[k - 1].first) {
      events.push_back(vt[k].first);
    }
  }
  const auto err = [&](const auto& r, const auto& f)
  {
    double m = 0.0;
    for (const auto& [t, y] : r) {
      if (std::ranges::any_of(
              events, [&](double te) { return std::abs(t - te) < 2e-3; }))
      {
        continue;
      }
      m = std::max(m, std::abs(f(t) - y));
    }
    return m;
  };
  return {
      .vt = err(vt,
                [&](double t)
                { return std::hypot(traj.at(cr, t), traj.at(ci, t)); }),
      .iqcmd = err(iqcmd, [&](double t) { return traj.at(cq, t); }),
      .ipcmd = err(ipcmd, [&](double t) { return traj.at(cp, t); }),
  };
}

SimulationOptions tight()
{
  SimulationOptions o;
  o.t_end = 6.0;
  o.output_dt = 0.001;
  o.dae.rtol = 1e-8;
  o.dae.atol = 1e-9;
  o.dae.h_max = 1e-3;
  return o;
}

}  // namespace

TEST_CASE("REEC_A: exact steady state in the eight OpenIPSL tests")  // NOLINT
{
  CHECK(find_model_kind("reeca")->validation == "openipsl-unverified");
  for (const auto t : k_tests) {
    CAPTURE(t);
    auto c = reeca_case(t);
    c.dyn.event_array.clear();
    auto sim = build(c);
    CHECK(sim->init_residual() < 1e-10);
    std::vector<double> z(sim->initial_state().begin(),
                          sim->initial_state().end());
    auto& pb = sim->problem();
    (void)pb.update_modes(0.0, z);
    std::vector<std::string> msgs;
    CHECK(fd_jacobian_mismatches(pb, z, 0.0, &msgs) == 0);
    for (const auto& m : msgs) {
      MESSAGE(m);
    }
  }
}

TEST_CASE("REEC_A: OpenIPSL CurrentLimitQ and VoltageDipTiqHold")  // NOLINT
{
  // Q priority: Iqcmd on Imax, Ipmax = √(Imax² − Iqcmd²) at 0 and
  // leaving it (the sqrt eps); and the Tiq hold through the dip
  for (const std::string_view t : {"CurrentLimitQ", "VoltageDipTiqHold"}) {
    const auto e = versus_openipsl(t, tight());
    std::println(
        "| OpenIPSL REECA1 {} | Vt {:.2e} | Iqcmd {:.2e} | Ipcmd "
        "{:.2e} p.u. |",
        t,
        e.vt,
        e.iqcmd,
        e.ipcmd);
    CHECK(e.vt < 1e-6);
    CHECK(e.iqcmd < 1e-6);
    CHECK(e.ipcmd < 1e-5);
  }
}

TEST_CASE(
    "REEC_A: voltage control converges to OpenIPSL with t_track")  // NOLINT
{
  // VoltageControlP: the PIV rides Iqmax; the error falls ~ t_track
  double prev = 1.0;
  for (const double tt : {1e-3, 1e-4, 1e-5}) {
    auto ci = reeca_case("VoltageControlP");
    ci.dyn.reeca_array.front().t_track = tt;
    auto sim = build(ci);
    Trajectory traj;
    auto rep = sim->run(tight(), traj);
    REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
    const auto ref = case_path(
        std::string {k_dir} + "reference/openipsl_REECA1VoltageControlP.csv");
    const auto vt = read_xy(ref, 0, 1);
    const int cr = traj.column("GEN1.vr");
    const int cc = traj.column("GEN1.vi");
    const double e = compare(
                         vt,
                         [&](double t)
                         { return std::hypot(traj.at(cr, t), traj.at(cc, t)); },
                         2.153,
                         6.0)
                         .max;
    std::println(
        "| OpenIPSL REECA1 VoltageControlP t_track {:.0e} s | Vt "
        "{:.2e} p.u. |",
        tt,
        e);
    CHECK(e < 0.2 * prev);  // ~ linear in t_track
    prev = e;
  }
  CHECK(prev < 1e-4);
}

TEST_CASE("REEC_A: validation rules")  // NOLINT
{
  const auto has = [](const gtopt::ValidationResult& r, std::string_view rule)
  { return gtopt::stab::count_rule(r, rule) > 0; };
  SUBCASE("the bundled cases validate")
  {
    for (const auto t : k_tests) {
      auto c = reeca_case(t);
      const auto r = validate_case(c.net, c.dyn);
      CAPTURE(t);
      CHECK(gtopt::stab::count_rule(r, "model.unsupported") == 0);
      CHECK(!has(r, "range.vref0"));
    }
  }
  SUBCASE("a low Vref0 warns, a negative t_track and a bad convention err")
  {
    auto c = reeca_case("VoltageDipInjection");
    auto& p = c.dyn.reeca_array.front();
    p.vref0 = 0.3;
    p.t_track = -1.0;
    p.rate_convention = std::string {"psse"};
    const auto r = validate_case(c.net, c.dyn);
    CHECK(has(r, "range.vref0"));
    CHECK(has(r, "range.non_negative"));
    CHECK(has(r, "enum.rate_convention"));
  }
  SUBCASE("Thld warns, or errs with options.reec_thld = error")
  {
    auto c = reeca_case("VoltageDipInjection");
    c.dyn.reeca_array.front().thld = 0.1;
    CHECK(has(validate_case(c.net, c.dyn), "ignored.thld"));
    c.dyn.options.reec_thld = std::string {"error"};
    CHECK(has(validate_case(c.net, c.dyn), "model.unsupported"));
  }
  SUBCASE("pflag = 1 is not supported")
  {
    auto c = reeca_case("VoltageDipInjection");
    c.dyn.reeca_array.front().pflag = 1;
    CHECK(has(validate_case(c.net, c.dyn), "model.unsupported"));
  }
}

TEST_CASE("REEC_A: dPmax ramp, wecc (hand ramp) and andes (ANDES)")  // NOLINT
{
  // IEEE 14, REGCA1 + REECA1 at bus 2, Pref +0.2 p.u. at 1 s, dPmax 0.1
  const std::string dir = "andes_ieee14_regca/";
  SimulationOptions opts;
  opts.t_end = 4.0;
  opts.output_dt = 0.001;
  opts.dae.rtol = 1e-8;
  opts.dae.atol = 1e-9;
  opts.dae.h_max = 1e-3;
  const std::string pr = "REECA1 2 '1'.pref_r";
  const std::string po = "REECA1 2 '1'.pord";
  SUBCASE("wecc: dPref/dt = dPmax, the hand ramp")
  {
    auto c = load_case(dir + "ieee14_regca.json",
                       dir + "ieee14_reeca_ramp.dyn.json");
    auto sim = build(c);
    Trajectory traj;
    auto rep = sim->run(opts, traj);
    REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
    const int cr = traj.column(pr);
    REQUIRE(cr >= 0);
    double e = 0.0;
    for (int k = 50; k < 295; ++k) {
      const double t = 0.01 * k;
      const double hand =
          t < 1.0 ? 0.4 : std::min(0.6, 0.4 + (0.1 * (t - 1.0)));
      e = std::max(e, std::abs(traj.at(cr, t) - hand));
    }
    std::println("| REECA1 dPmax ramp wecc | Pref vs hand ramp {:.2e} p.u. |",
                 e);
    CHECK(e < 1e-6);
    CHECK(traj.at(cr, 3.9) == doctest::Approx(0.6).epsilon(1e-6));
  }
  SUBCASE("andes: tpfilt·dPref/dt = dPmax, ANDES REECA1")
  {
    auto c = load_case(dir + "ieee14_regca.json",
                       dir + "ieee14_reeca_ramp_andes.dyn.json");
    auto sim = build(c);
    Trajectory traj;
    auto rep = sim->run(opts, traj);
    REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
    const auto ref = case_path(dir + "reference/andes_reeca_pref_ramp.csv");
    const auto pfilt = read_xy(ref, 0, 2);
    const auto pord = read_xy(ref, 0, 3);
    const int cr = traj.column(pr);
    const int cp = traj.column(po);
    REQUIRE((cr >= 0 && cp >= 0));
    // the slope of the limited filter: dPmax / tpfilt = 5 p.u./s
    const auto slope = [](double a, double b, double ya, double yb)
    { return (yb - ya) / (b - a); };
    const auto at_ref = [&](double t)
    {
      const auto it = std::ranges::lower_bound(
          pfilt, t, {}, [](const auto& q) { return q.first; });
      return it->second;
    };
    const double sg =
        slope(1.003, 1.015, traj.at(cr, 1.003), traj.at(cr, 1.015));
    const double sa = slope(1.0031, 1.0151, at_ref(1.003), at_ref(1.015));
    // ANDES (trapezoidal, 1 ms steps) applies the Alter half a 0.1 ms
    // step late: |Δ| ≤ 5 p.u./s · 5e-5 s on the ramp, exact elsewhere
    const double ef =
        compare(pfilt, [&](double t) { return traj.at(cr, t); }, 0.0, 3.9).max;
    const double ep =
        compare(pord, [&](double t) { return traj.at(cp, t); }, 0.0, 3.9).max;
    const double ef_flat = std::max(
        compare(
            pfilt, [&](double t) { return traj.at(cr, t); }, 0.0, 0.999)
            .max,
        compare(pfilt, [&](double t) { return traj.at(cr, t); }, 1.3, 3.9).max);
    std::println(
        "| REECA1 dPmax ramp andes | slope {:.6f} (ANDES {:.6f}) "
        "p.u./s | pfilt {:.2e} (flat {:.2e}) | Pord {:.2e} p.u. |",
        sg,
        sa,
        ef,
        ef_flat,
        ep);
    CHECK(sg == doctest::Approx(5.0).epsilon(1e-6));
    CHECK(sa == doctest::Approx(5.0).epsilon(1e-4));
    CHECK(ef < 3e-4);
    CHECK(ep < 3e-4);
    CHECK(ef_flat < 1e-6);
  }
}
