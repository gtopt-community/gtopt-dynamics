// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      test_psse_psd_wave1.cpp
 * @brief     Second reference of the OpenIPSL wave 1 models: the PSS/E
 *            results that PowerSimulationsDynamics.jl ships (GENROE,
 *            GENSAE, ESAC1A, GAST on its 3-bus case)
 *
 * cases/psse_psd_wave1: PSD tests 16 (GENROE), 19 (GENSAE), 20 (ESAC1A)
 * and 21 (GAST), BSD-3-Clause.  GENCLS H = 0 at bus 101, the unit under
 * test at bus 102 (100 MW), 250 + j30 MW/Mvar at constant impedance at
 * bus 103; line 101-102 trips at 1 s; 20 s.  PSS/E writes the rotor angle
 * [deg] (and |V102| for ESAC1A) every 5 ms; PSD accepts its own
 * trajectory within 0.1 rad (GENROE, GENSAE) or 0.01 rad / 0.01 p.u.
 * (ESAC1A, GAST).
 */

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <format>
#include <numbers>
#include <print>
#include <string>
#include <string_view>

#include <doctest/doctest.h>

#include "error_of.hpp"
#include "openipsl_smib.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::case_path;
using gtopt::stab::test::compare;
using gtopt::stab::test::load_case;
using gtopt::stab::test::read_xy;

namespace
{

struct PsdErr
{
  double delta_deg {1e30};
  double v {1e30};
};

/// Run cases/psse_psd_wave1/<dyn> for 20 s and compare the rotor angle
/// (column 2, deg, initial offset removed) and, when `v_col` > 0, |V102|
/// with reference/<csv>, off the trip instant.
PsdErr run_psd(std::string_view title,
               std::string_view dyn,
               std::string_view csv,
               std::size_t v_col = 0)
{
  auto c = load_case("psse_psd_wave1/psse_psd_wave1.json",
                     std::format("psse_psd_wave1/{}.dyn.json", dyn));
  auto built = Simulation::build(c.net, c.dyn);
  REQUIRE_MESSAGE(built.has_value(), gtopt::stab::test::error_of(built));
  auto& sim = **built;
  CHECK(sim.init_residual() < 1e-8);
  SimulationOptions opts;
  opts.t_end = 20.0;
  opts.output_dt = 0.005;
  opts.dae.rtol = 1e-7;
  opts.dae.atol = 1e-9;
  opts.dae.h_max = 5e-3;
  Trajectory traj;
  auto rep = sim.run(opts, traj);
  REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
  const auto file = case_path(std::format("psse_psd_wave1/reference/{}", csv));
  const auto delta = read_xy(file, 0, 1);
  REQUIRE(delta.size() > 3000);
  const int cd = traj.column("G102.delta");
  const int cr = traj.column("b102.vr");
  const int ci = traj.column("b102.vi");
  REQUIRE((cd >= 0 && cr >= 0 && ci >= 0));
  const double off =
      traj.at(cd, 0.0) - (delta.front().second * std::numbers::pi / 180.0);
  const auto err = [](const auto& ref, const auto& f)
  {
    return std::max(compare(ref, f, 0.0, 0.9999).max,
                    compare(ref, f, 1.0001, 20.0).max);
  };
  PsdErr out;
  out.delta_deg =
      err(delta,
          [&](double t)
          { return (traj.at(cd, t) - off) * 180.0 / std::numbers::pi; });
  std::println("| PSS/E (PSD) {} | δ | {:.2e} deg |", title, out.delta_deg);
  if (v_col > 0) {
    const auto v = read_xy(file, 0, v_col);
    out.v = err(v,
                [&](double t)
                { return std::hypot(traj.at(cr, t), traj.at(ci, t)); });
    std::println("| PSS/E (PSD) {} | |V102| | {:.2e} p.u. |", title, out.v);
  }
  return out;
}

}  // namespace

// Tolerances: about twice the measured max error (PSS/E prints δ to
// 1e-4 deg, |V| to 1e-5 p.u.).
TEST_CASE("GENROE: 3-bus line trip vs PSS/E (PSD test 16)")  // NOLINT
{
  SUBCASE("S(1.0) 0.0392, S(1.2) 0.2672")
  {
    const auto e = run_psd("GENROE", "genroe", "TEST_GENROE.csv");
    CHECK(e.delta_deg < 1e-2);
  }
  SUBCASE("high saturation: S(1.0) 0.04, S(1.2) 0.8")
  {
    const auto e = run_psd(
        "GENROE high sat", "genroe_high_sat", "TEST_GENROE_HIGH_SAT.csv");
    CHECK(e.delta_deg < 1e-2);
  }
}

TEST_CASE("GENSAE: 3-bus line trip vs PSS/E (PSD test 19)")  // NOLINT
{
  const auto e = run_psd("GENSAE", "gensae", "TEST_GENSAE.csv");
  CHECK(e.delta_deg < 5e-3);
}

TEST_CASE("ESAC1A: 3-bus line trip vs PSS/E (PSD test 20)")  // NOLINT
{
  SUBCASE("no exciter saturation")
  {
    const auto e = run_psd("ESAC1A", "esac1a", "TEST_ESAC1A.csv", 2);
    CHECK(e.delta_deg < 4e-2);
    CHECK(e.v < 4e-4);
  }
  SUBCASE("exciter saturation E1 4 / 0.4, E2 5 / 0.5")
  {
    const auto e =
        run_psd("ESAC1A sat", "esac1a_sat", "TEST_ESAC1A_SAT.csv", 2);
    CHECK(e.delta_deg < 3e-2);
    CHECK(e.v < 4e-4);
  }
}

TEST_CASE("GAST: 3-bus line trip vs PSS/E (PSD test 21)")  // NOLINT
{
  const auto e = run_psd("GAST", "gast", "GAST_TEST.csv");
  CHECK(e.delta_deg < 4e-2);
}

// ---- ANDES 2.0 (run apart: reference/run_andes_wave1.py) ------------------
//
// The same 3-bus line trip with ANDES' slack as bus 101, GENROU at 102 and
// each wave 1 exciter (OpenIPSL test parameters) or ESAC1A + GAST.

namespace
{

struct AndesErr
{
  double v {1e30};
  double delta {1e30};
  double dw {1e30};
  double efd {1e30};
  double pm {1e30};
};

AndesErr run_andes(std::string_view name)
{
  auto c = load_case("psse_psd_wave1/psse_psd_wave1.json",
                     std::format("psse_psd_wave1/andes_{}.dyn.json", name));
  auto built = Simulation::build(c.net, c.dyn);
  REQUIRE_MESSAGE(built.has_value(), gtopt::stab::test::error_of(built));
  auto& sim = **built;
  CHECK(sim.init_residual() < 1e-8);
  SimulationOptions opts;
  opts.t_end = 20.0;
  opts.output_dt = 0.001;
  opts.dae.rtol = 1e-7;
  opts.dae.atol = 1e-9;
  opts.dae.h_max = 5e-3;
  Trajectory traj;
  auto rep = sim.run(opts, traj);
  REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
  const auto ref = gtopt::stab::test::read_named(case_path(
      std::format("psse_psd_wave1/reference/andes_{}.csv.zst", name)));
  const int cd = traj.column("G102.delta");
  const int cw = traj.column("G102.dw");
  const int cr = traj.column("b102.vr");
  const int ci = traj.column("b102.vi");
  REQUIRE((cd >= 0 && cw >= 0 && cr >= 0 && ci >= 0));
  const std::string efd_var =
      gtopt::stab::test::controller_output(sim, "efd", Uid {2});
  const std::string pm_var =
      gtopt::stab::test::controller_output(sim, "pm", Uid {2});
  const double off = traj.at(cd, 0.0) - ref.at("delta").front().second;
  const auto err = [](const auto& r, const auto& f)
  {
    // ANDES samples 0.1 ms after the trip: start one output step later
    return std::max(compare(r, f, 0.0, 0.9999).max,
                    compare(r, f, 1.0011, 20.0).max);
  };
  AndesErr e;
  e.v =
      err(ref.at("v102"),
          [&](double t) { return std::hypot(traj.at(cr, t), traj.at(ci, t)); });
  e.delta =
      err(ref.at("delta"), [&](double t) { return traj.at(cd, t) - off; });
  // ANDES ω in p.u.: Δω = ω − 1
  auto dw_ref = ref.at("omega");
  for (auto& [t, w] : dw_ref) {
    w -= 1.0;
  }
  e.dw = err(dw_ref, [&](double t) { return traj.at(cw, t); });
  if (!efd_var.empty()) {
    const int ce = traj.column(efd_var);
    REQUIRE(ce >= 0);
    e.efd = err(ref.at("efd"), [&](double t) { return traj.at(ce, t); });
  }
  if (!pm_var.empty()) {
    const int cp = traj.column(pm_var);
    REQUIRE(cp >= 0);
    e.pm = err(ref.at("pm"), [&](double t) { return traj.at(cp, t); });
  }
  std::println(
      "| ANDES {} | |V102| {:.2e} | δ {:.2e} rad | Δω {:.2e} | EFD "
      "{:.2e} | PM {:.2e} |",
      name,
      e.v,
      e.delta,
      e.dw,
      e.efd,
      e.pm);
  return e;
}

}  // namespace

TEST_CASE("OpenIPSL wave 1 exciters: 3-bus line trip vs ANDES")  // NOLINT
{
  // Tolerances: the measured max error with about 2x headroom.  The two
  // tools differ in the exciter details (ANDES' own block forms), so the
  // bounds are looser than against OpenIPSL / PSS/E.
  struct Tol
  {
    const char* name;
    double v;
    double delta;
    double dw;
    double efd;
  };
  for (const auto& t :
       {
           Tol {
               .name = "esst1a",
               .v = 5e-5,
               .delta = 2e-3,
               .dw = 3e-5,
               .efd = 4e-2,
           },
           Tol {
               .name = "ieeex1",
               .v = 4e-5,
               .delta = 2e-3,
               .dw = 2e-5,
               .efd = 1e-3,
           },
           Tol {
               .name = "exac1",
               .v = 6e-4,
               .delta = 6e-3,
               .dw = 6e-5,
               .efd = 0.12,
           },
           Tol {
               .name = "esac8b",
               .v = 3e-3,
               .delta = 1.2e-2,
               .dw = 7e-5,
               .efd = 0.11,
           },
       })
  {
    CAPTURE(t.name);
    const auto e = run_andes(t.name);
    CHECK(e.v < t.v);
    CHECK(e.delta < t.delta);
    CHECK(e.dw < t.dw);
    CHECK(e.efd < t.efd);
  }
}

// ESAC1A, ESDC1A and GAST: ANDES 2.0 departs from the PSS/E-verified
// references on this case (ANDES GAST vs the PSS/E GAST_TEST trace: 8.1
// deg, gtopt: 0.018 deg; ANDES ESDC1A drifts to |V102| = 0.85 in 20 s and
// ANDES ESAC1A drops EFD from 2.15 to 0.57 after the trip into a 0.08 Hz
// swing, where gtopt matches OpenIPSL to 5e-6).  Informational only
// (reference/README.md); EXAC2 is left out: ANDES 2.0 does not
// initialise it.
TEST_CASE(
    "ESAC1A, ESDC1A, GAST: 3-bus line trip vs ANDES (informational)")  // NOLINT
{
  for (const auto* name : {"esac1a", "esdc1a", "gast"}) {
    CAPTURE(name);
    const auto e = run_andes(name);
    CHECK(std::isfinite(e.delta));
  }
}
