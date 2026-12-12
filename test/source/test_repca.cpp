// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      test_repca.cpp
 * @brief     REPC_A (PSS/E REPCA1) plant controller: steady state and
 *            Jacobian, the OpenIPSL PVPlant tests (cases/openipsl_repca1),
 *            the ANDES IEEE 14 Q / P steps (cases/andes_ieee14_regca),
 *            the Vref check of the init_finish hook, fan-out to two REECs
 *            in both shares, and the validation rules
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
using gtopt::stab::test::error_of;
using gtopt::stab::test::fd_jacobian_mismatches;
using gtopt::stab::test::load_case;
using gtopt::stab::test::LoadedCase;
using gtopt::stab::test::read_xy;

namespace
{

constexpr std::string_view k_dir = "openipsl_repca1/";
constexpr std::array<std::string_view, 5> k_tests {
    "PVPlant",
    "PVPlantQ",
    "PVPlantQP",
    "PVPlantV",
    "PVPlantVD",
};
/// gtopt's initial compensated voltage of PVPlantV [p.u.]
constexpr double k_vcomp0 = 1.000104158047792;

LoadedCase repca_case(std::string_view test)
{
  return load_case(std::string {k_dir} + "openipsl_repca1.json",
                   std::string {k_dir} + std::string {test} + ".dyn.json");
}

std::unique_ptr<Simulation> build(const LoadedCase& c)
{
  auto sim = Simulation::build(c.net, c.dyn);
  REQUIRE_MESSAGE(sim.has_value(), error_of(sim));
  return std::move(*sim);
}

SimulationOptions opts_of(bool tight, double t_end)
{
  SimulationOptions o;
  o.t_end = t_end;
  o.output_dt = 0.001;
  if (tight) {
    o.dae.rtol = 1e-8;
    o.dae.atol = 1e-9;
    o.dae.h_max = 1e-3;
  }
  return o;
}

struct Err
{
  double vt {0.0};
  double qext {0.0};
  double pref {0.0};
  double iqcmd {0.0};
  double ipcmd {0.0};
};

/// Max |gtopt − OpenIPSL| [p.u.] over 5 s, skipping ±2 ms around the
/// fault (2.00 s), its clearing (2.15 s) and every instant OpenModelica
/// writes twice.
Err versus_openipsl(std::string_view test, bool tight)
{
  auto c = repca_case(test);
  auto sim = build(c);
  Trajectory traj;
  auto rep = sim->run(opts_of(tight, 5.0), traj);
  REQUIRE_MESSAGE(rep.has_value(), error_of(rep));
  const auto ref = case_path(std::string {k_dir} + "reference/openipsl_"
                             + std::string {test} + ".csv");
  const auto vt = read_xy(ref, 0, 1);
  REQUIRE(vt.size() > 1000);
  std::vector<double> events {2.0, 2.15};
  for (std::size_t k = 1; k < vt.size(); ++k) {
    if (vt[k].first == vt[k - 1].first) {
      events.push_back(vt[k].first);
    }
  }
  const auto col = [&](std::string_view n)
  {
    const int i = traj.column(n);
    REQUIRE_MESSAGE(i >= 0, n);
    return i;
  };
  const int cr = col("GEN1.vr");
  const int ci = col("GEN1.vi");
  const int cq = col("PlantController.qext");
  const int cp = col("PlantController.pref");
  const int ciq = col("RenewableController.iqcmd");
  const int cip = col("RenewableController.ipcmd");
  const auto err = [&](std::size_t c_ref, const auto& f)
  {
    double m = 0.0;
    for (const auto& [t, y] : read_xy(ref, 0, c_ref)) {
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
      .vt = err(1,
                [&](double t)
                { return std::hypot(traj.at(cr, t), traj.at(ci, t)); }),
      .qext = err(8, [&](double t) { return traj.at(cq, t); }),
      .pref = err(12, [&](double t) { return traj.at(cp, t); }),
      .iqcmd = err(14, [&](double t) { return traj.at(ciq, t); }),
      .ipcmd = err(13, [&](double t) { return traj.at(cip, t); }),
  };
}

}  // namespace

TEST_CASE("REPC_A: exact steady state and Jacobian")  // NOLINT
{
  CHECK(find_model_kind("repca")->validation == "openipsl-unverified");
  std::vector<LoadedCase> cases;
  cases.reserve(k_tests.size() + 1);
  for (const auto t : k_tests) {
    cases.push_back(repca_case(t));
  }
  cases.push_back(load_case("andes_ieee14_regca/ieee14_regca.json",
                            "andes_ieee14_regca/ieee14_repca_andes.dyn.json"));
  for (auto& c : cases) {
    REQUIRE_FALSE(c.dyn.repca_array.empty());
    const auto refflag = c.dyn.repca_array.front().refflag.value_or(1);
    CAPTURE(refflag);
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

TEST_CASE("REPC_A: OpenIPSL PVPlant tests at tight tolerance")  // NOLINT
{
  // Q control, Q + P control, V control with line drop compensation,
  // V control with reactive droop; REECB1 Trv = 0.02 s
  for (const std::string_view t :
       {"PVPlantQ", "PVPlantQP", "PVPlantV", "PVPlantVD"})
  {
    CAPTURE(t);
    const auto e = versus_openipsl(t, /*tight=*/true);
    std::println(
        "| OpenIPSL REPCA1 {} | Vt {:.2e} | Qext {:.2e} | Pref {:.2e} "
        "| Iqcmd {:.2e} | Ipcmd {:.2e} p.u. |",
        t,
        e.vt,
        e.qext,
        e.pref,
        e.iqcmd,
        e.ipcmd);
    CHECK(e.vt < 1e-6);
    CHECK(e.qext < 1e-6);
    CHECK(e.pref < 1e-6);
    CHECK(e.iqcmd < 1e-6);
    CHECK(e.ipcmd < 1e-5);
  }
}

TEST_CASE("REPC_A: OpenIPSL PVPlant as is (REECB1 Trv = 0)")  // NOLINT
{
  // gtopt's voltage lag needs trv > 0: trv = 1e-4 s against OpenIPSL's
  // Trv = 0 (no filter) leaves ~7e-5 p.u. in Iqcmd at any tolerance
  const auto e = versus_openipsl("PVPlant", /*tight=*/true);
  std::println(
      "| OpenIPSL REPCA1 PVPlant (trv 1e-4 s) | Vt {:.2e} | Qext {:.2e} | "
      "Iqcmd {:.2e} p.u. |",
      e.vt,
      e.qext,
      e.iqcmd);
  CHECK(e.vt < 2e-5);
  CHECK(e.qext < 1e-4);
  CHECK(e.iqcmd < 2e-4);
}

TEST_CASE("REPC_A: ANDES IEEE 14, Qref and Plant_pref steps")  // NOLINT
{
  // REGCA1 + REECA1 + REPCA1 at bus 2, line 2-3 measured at bus 2;
  // Qref -0.05 p.u. at 1 s, Plant_pref +0.05 p.u. at 2 s.  ANDES takes
  // the line current from r + jx only (no charging): with the line's
  // b = 0.0438 p.u. its Qline is gtopt's plus b/2 · V², and the Q loop
  // integrates the difference; ieee14_regca_b0.json (b = 0 on line 2-3
  // in both tools) removes it.  Pext / Qext of ANDES are increments
  // over the REEC's initial Pref / Qref: compared as deviations.
  const std::string dir = "andes_ieee14_regca/";
  const auto run = [&](const std::string& net,
                       const std::string& dyn,
                       const std::string& csv)
  {
    auto c = load_case(dir + net, dir + dyn);
    auto sim = build(c);
    Trajectory traj;
    auto rep = sim->run(opts_of(/*tight=*/true, 4.0), traj);
    REQUIRE_MESSAGE(rep.has_value(), error_of(rep));
    const auto ref = case_path(dir + "reference/" + csv);
    const std::string p = "REPCA1 2 '1'.";
    const int cpf = traj.column(p + "pf");
    const int cqf = traj.column(p + "qf");
    const int cpo = traj.column(p + "pref");
    const int cqo = traj.column(p + "qext");
    REQUIRE((cpf >= 0 && cqf >= 0 && cpo >= 0 && cqo >= 0));
    const double p0 = traj.at(cpo, 0.0);
    const double q0 = traj.at(cqo, 0.0);
    const double qf0 = traj.at(cqf, 0.0);
    const auto qline = read_xy(ref, 0, 2);
    const double qa0 = qline.front().second;
    struct Out
    {
      double dq0;
      std::array<double, 4> q_win;  // pline, qline, pext, qext in [1, 2)
      std::array<double, 4> p_win;  // the same in [2, 4]
    } o {.dq0 = qa0 - qf0, .q_win = {}, .p_win = {}};
    const auto skip = [](double t)
    { return std::abs(t - 1.0) < 2e-3 || std::abs(t - 2.0) < 2e-3; };
    const std::array<std::pair<int, double>, 4> g {
        std::pair {cpf, 0.0},
        std::pair {cqf, qf0},
        std::pair {cpo, p0},
        std::pair {cqo, q0},
    };
    const std::array<std::pair<std::size_t, double>, 4> a {
        std::pair {std::size_t {1}, 0.0},
        std::pair {std::size_t {2}, qa0},
        std::pair {std::size_t {5}, 0.0},
        std::pair {std::size_t {6}, 0.0},
    };
    for (std::size_t k = 0; k < 4; ++k) {
      for (const auto& [t, y] : read_xy(ref, 0, a[k].first)) {
        if (t < 1.0 || skip(t)) {
          continue;
        }
        const double d = std::abs((traj.at(g[k].first, t) - g[k].second)
                                  - (y - a[k].second));
        auto& w = t < 2.0 ? o.q_win : o.p_win;
        w[k] = std::max(w[k], d);
      }
    }
    return o;
  };
  SUBCASE("line 2-3 without charging: the loops agree")
  {
    const auto o = run("ieee14_regca_b0.json",
                       "ieee14_repca_andes_b0.dyn.json",
                       "andes_repca_b0.csv");
    std::println(
        "| ANDES REPCA1 b=0 | Q step: Pline {:.2e} Qline {:.2e} Qext {:.2e} "
        "| P step: Pline {:.2e} Pext {:.2e} p.u. |",
        o.q_win[0],
        o.q_win[1],
        o.q_win[3],
        o.p_win[0],
        o.p_win[2]);
    CHECK(std::abs(o.dq0) < 1e-8);
    CHECK(o.q_win[1] < 2e-4);
    CHECK(o.q_win[3] < 2e-4);
    // the P step accelerates the system (no governors): the GENROU
    // speeds drift (~0.4 % at 4 s), so the P loop is compared loosely
    CHECK(o.p_win[0] < 1e-3);
    CHECK(o.p_win[2] < 3e-3);
  }
  SUBCASE("the IEEE 14 line: ANDES's Qline omits b/2 · V²")
  {
    const auto o = run(
        "ieee14_regca.json", "ieee14_repca_andes.dyn.json", "andes_repca.csv");
    std::println(
        "| ANDES REPCA1 | Qline0 offset {:.6f} p.u. (b/2 · V² = {:.6f}) | Q "
        "step: Qext {:.2e} p.u. |",
        o.dq0,
        0.0438 / 2 * 1.03 * 1.03,
        o.q_win[3]);
    CHECK(o.dq0 == doctest::Approx(0.0438 / 2 * 1.03 * 1.03).epsilon(1e-6));
    CHECK(o.q_win[3] < 3e-3);
  }
}

TEST_CASE("REPC_A: Vref of the init_finish hook")  // NOLINT
{
  // refflag 1: vref = 0 solves Vref = Vcomp0; a nonzero vref must be
  // within the deadband of Vcomp0
  SUBCASE("vref = Vcomp0: accepted, steady")
  {
    auto c = repca_case("PVPlantV");
    c.dyn.repca_array.front().vref = k_vcomp0;
    auto sim = build(c);
    CHECK(sim->init_residual() < 1e-10);
  }
  SUBCASE("vref inside the deadband: accepted, steady")
  {
    auto c = repca_case("PVPlantV");
    auto& p = c.dyn.repca_array.front();
    p.vref = 1.0;
    p.dbd1 = -0.01;
    p.dbd2 = 0.01;
    auto sim = build(c);
    CHECK(sim->init_residual() < 1e-10);
  }
  SUBCASE("vref outside the deadband: an init error with the values")
  {
    // OpenIPSL's default Vref = v_0 = 1 is 1.04e-4 p.u. off Vcomp0
    auto c = repca_case("PVPlantV");
    c.dyn.repca_array.front().vref = 1.0;
    auto sim = Simulation::build(c.net, c.dyn);
    REQUIRE_FALSE(sim.has_value());
    const auto e = error_of(sim);
    CAPTURE(e);
    CHECK(e.find("PlantController") != std::string::npos);
    CHECK(e.find("vref = 1") != std::string::npos);
    CHECK(e.find("Vcomp0 = 1.0001") != std::string::npos);
    CHECK(e.find("deadband") != std::string::npos);
  }
  SUBCASE("a reference_change on ref moves Vref")
  {
    auto c = repca_case("PVPlantV");
    c.dyn.event_array = {{
        .uid = 1,
        .name = "vref_step",
        .time = 0.5,
        .type = "reference_change",
        .generator = 1,
        .ref = std::string {"ref"},
        .value = 0.002,
        .mode = std::string {"delta"},
    }};
    auto sim = build(c);
    Trajectory traj;
    auto rep = sim->run(opts_of(/*tight=*/false, 4.0), traj);
    REQUIRE_MESSAGE(rep.has_value(), error_of(rep));
    const int cv = traj.column("PlantController.vf");
    REQUIRE(cv >= 0);
    // the PI drives Vcomp onto the new reference (+0.002 p.u. needs
    // ~0.13 p.u. of Q, inside Qmax = 0.436 p.u.)
    CHECK(std::abs(traj.at(cv, 0.49) - k_vcomp0) < 1e-9);
    CHECK(std::abs(traj.at(cv, 4.0) - (k_vcomp0 + 0.002)) < 1e-4);
  }
}

TEST_CASE("REPC_A: fan-out to two REEC_B units")  // NOLINT
{
  // PVPlantQP with the plant split in two converters at GEN1 (1.0 and
  // 0.5 MW, equal Q ranges: equal Q)
  const auto two = [](std::string_view share)
  {
    auto c = repca_case("PVPlantQP");
    c.dyn.event_array.clear();
    auto& g = c.net.generator_array;
    g.front().pgen = 1.0;
    g.front().qmin = -10.0;
    g.front().qmax = 10.0;
    auto g2 = g.front();
    g2.uid = 3;
    g2.name = "pV2";
    g2.pgen = 0.5;
    g.push_back(g2);
    auto ra = c.dyn.regca_array.front();
    ra.uid = 2;
    ra.name = "RenewableGenerator2";
    ra.generator = 3;
    c.dyn.regca_array.push_back(ra);
    auto rb = c.dyn.reecb_array.front();
    rb.uid = 2;
    rb.name = "RenewableController2";
    rb.generator = 3;
    c.dyn.reecb_array.push_back(rb);
    auto& p = c.dyn.repca_array.front();
    p.reec = {1, 2};
    p.share = std::string {share};
    return c;
  };
  SUBCASE("share init: Pref split by the initial values, steady")
  {
    auto c = two("init");
    auto sim = build(c);
    CHECK(sim->init_residual() < 1e-10);
    const auto z = sim->initial_state();
    const auto at = [&](std::string_view n)
    {
      const int i = sim->var_index(n);
      REQUIRE_MESSAGE(i >= 0, n);
      return z[static_cast<std::size_t>(i)];
    };
    // 1.5 MW on 100 MVA: the plant output is the mean, 0.0075 p.u.
    CHECK(at("PlantController.pref") == doctest::Approx(0.0075).epsilon(1e-9));
    CHECK(at("RenewableController.pord")
          == doctest::Approx(0.01).epsilon(1e-9));
    CHECK(at("RenewableController2.pord")
          == doctest::Approx(0.005).epsilon(1e-9));
    std::vector<double> zz(z.begin(), z.end());
    (void)sim->problem().update_modes(0.0, zz);
    CHECK(fd_jacobian_mismatches(sim->problem(), zz, 0.0, nullptr) == 0);
    auto cf = two("init");
    cf.dyn.event_array = repca_case("PVPlantQP").dyn.event_array;
    auto sf = build(cf);
    Trajectory traj;
    auto rep = sf->run(opts_of(/*tight=*/false, 3.0), traj);
    REQUIRE_MESSAGE(rep.has_value(), error_of(rep));
  }
  SUBCASE("share equal with different Pref: an init error naming both")
  {
    auto c = two("equal");
    auto sim = Simulation::build(c.net, c.dyn);
    REQUIRE_FALSE(sim.has_value());
    const auto e = error_of(sim);
    CAPTURE(e);
    CHECK(e.find("'RenewableController'") != std::string::npos);
    CHECK(e.find("'RenewableController2'") != std::string::npos);
  }
  SUBCASE("share equal with equal units: steady")
  {
    auto c = two("equal");
    c.net.generator_array.front().pgen = 0.75;
    c.net.generator_array.back().pgen = 0.75;
    auto sim = build(c);
    CHECK(sim->init_residual() < 1e-10);
  }
}

TEST_CASE("REPC_A: validation rules")  // NOLINT
{
  const auto has = [](const gtopt::ValidationResult& r, std::string_view rule)
  { return gtopt::stab::count_rule(r, rule) > 0; };
  SUBCASE("the bundled cases validate")
  {
    for (const auto t : k_tests) {
      CAPTURE(t);
      auto c = repca_case(t);
      const auto r = validate_case(c.net, c.dyn);
      CHECK(r.errors.empty());
      CHECK(!has(r, "topology.measurement"));
    }
  }
  SUBCASE("a REEC driven by two REPCs, unknown REEC, line and buses")
  {
    auto c = repca_case("PVPlantQ");
    auto p2 = c.dyn.repca_array.front();
    p2.uid = 2;
    p2.name = "PlantController2";
    c.dyn.repca_array.push_back(p2);
    CHECK(has(validate_case(c.net, c.dyn), "ref.duplicate_controller"));
    c.dyn.repca_array.pop_back();
    auto& p = c.dyn.repca_array.front();
    p.reec = {7};
    p.busr = 99;
    p.line = 42;
    const auto r = validate_case(c.net, c.dyn);
    CHECK(has(r, "ref.reec"));
    CHECK(has(r, "ref.bus"));
    CHECK(has(r, "ref.line"));
  }
  SUBCASE("line_end not an end of the line; busr off the measured end")
  {
    auto c = repca_case("PVPlantQ");
    auto& p = c.dyn.repca_array.front();
    p.line_end = 3;
    CHECK(has(validate_case(c.net, c.dyn), "ref.line_end"));
    p.line_end = 2;  // FAULT, the other end of pwLine2
    CHECK(has(validate_case(c.net, c.dyn), "topology.measurement"));
  }
  SUBCASE("enums, time constants, bounds, vref under Q control")
  {
    auto c = repca_case("PVPlantQ");
    auto& p = c.dyn.repca_array.front();
    p.share = std::string {"half"};
    p.refflag = 2;
    p.tfv = 0.0;
    p.tg = -1.0;
    p.emin = 0.2;
    p.vref = 1.0;
    const auto r = validate_case(c.net, c.dyn);
    CHECK(has(r, "enum.share"));
    CHECK(has(r, "enum.refflag"));
    CHECK(has(r, "range.positive"));
    CHECK(has(r, "range.bounds"));
    p.refflag = 0;
    CHECK(has(validate_case(c.net, c.dyn), "ignored.vref"));
  }
  SUBCASE("a REPC on a generator without a converter")
  {
    auto c = repca_case("PVPlantQ");
    c.dyn.repca_array.front().generator = 2;
    CHECK(has(validate_case(c.net, c.dyn), "ref.converter"));
  }
  SUBCASE("reference_change accepts ref and plant_pref")
  {
    auto c = load_case("andes_ieee14_regca/ieee14_regca.json",
                       "andes_ieee14_regca/ieee14_repca_andes.dyn.json");
    CHECK(!has(validate_case(c.net, c.dyn), "enum.ref"));
    c.dyn.event_array.front().ref = std::string {"qref"};
    CHECK(has(validate_case(c.net, c.dyn), "enum.ref"));
  }
}
