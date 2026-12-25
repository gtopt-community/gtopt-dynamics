// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      test_openipsl_controls.cpp
 * @brief     OpenIPSL wave 1 PSS/E controls (ESST1A, ESAC8B, ESDC1A,
 *            ESAC1A, EXAC1, EXAC2, SCRX, GAST, PSS1A) and the existing
 *            PSS/E controls against the OpenIPSL control tests
 *
 * Unit tier: registry, flat start, Jacobian vs finite differences in every
 * mode, each limit (the limited unknown stays within its bound, reaches
 * it, and the non-windup state comes back once the input reverses).
 * Reference tier: the OpenIPSL test of the model (SMIB, fault at bus
 * FAULT 2.00-2.15 s, OpenModelica 1.27.1 with the load at constant
 * impedance), max error per signal in p.u. (δ in rad).
 */

#include <algorithm>
#include <array>
#include <cmath>
#include <format>
#include <functional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt_stability/models/machine_dae.hpp>
#include <gtopt_stability/models/model_registry.hpp>
#include <gtopt_stability/validate_case.hpp>

#include "openipsl_smib.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::oipsl_case;
using gtopt::stab::test::oipsl_each_mode;
using gtopt::stab::test::oipsl_fd_mismatches;
using gtopt::stab::test::oipsl_flat_drift;
using gtopt::stab::test::oipsl_range;
using gtopt::stab::test::OipslSignal;
using gtopt::stab::test::run_openipsl_smib;

namespace
{

/// A limit forced into play: run once to read the limited unknown at
/// t = 0 (`v0`), set the bound at v0 ± `margin` with `set`, rerun the
/// fault, and check the unknown never crosses the bound, reaches it, and
/// is back at its steady state at 60 s (the limit releases).
void check_limit(std::string_view dyn,
                 std::string_view var,
                 bool upper,
                 double margin,
                 const std::function<void(DynamicSystem&, double)>& set,
                 double settle_tol = 1e-3)
{
  CAPTURE(dyn);
  CAPTURE(var);
  const auto free = oipsl_range(dyn, var, [](DynamicSystem&) {});
  const double bound = free.first + (upper ? margin : -margin);
  // the fault drives it past the bound when unlimited
  if (upper) {
    REQUIRE(free.hi > bound + 1e-3);
  } else {
    REQUIRE(free.lo < bound - 1e-3);
  }
  // 60 s: the slow exciters (TB = 10 s lead-lags, PID integrals) need
  // that long to settle once the limit releases
  const auto lim =
      oipsl_range(dyn, var, [&](DynamicSystem& d) { set(d, bound); }, 60.0);
  if (upper) {
    CHECK(lim.hi <= bound + 1e-7);
    CHECK(lim.hi >= bound - 1e-6);
  } else {
    CHECK(lim.lo >= bound - 1e-7);
    CHECK(lim.lo <= bound + 1e-6);
  }
  CHECK(lim.first == doctest::Approx(free.first).epsilon(1e-9));
  CHECK(std::abs(lim.last - lim.first) < settle_tol);
}

}  // namespace

TEST_CASE("OpenIPSL wave 1 controls: registry")  // NOLINT
{
  struct Row
  {
    const char* name;
    ModelRole role;
    const char* validation;
  };
  for (const auto& r :
       {
           Row {
               .name = "esst1a",
               .role = ModelRole::exciter,
               .validation = "openipsl-verified",
           },
           Row {
               .name = "esac8b",
               .role = ModelRole::exciter,
               .validation = "openipsl-unverified",
           },
           Row {
               .name = "esdc1a",
               .role = ModelRole::exciter,
               .validation = "openipsl-verified",
           },
           Row {
               .name = "esac1a",
               .role = ModelRole::exciter,
               .validation = "openipsl-verified",
           },
           Row {
               .name = "ieeex1",
               .role = ModelRole::exciter,
               .validation = "openipsl-unverified",
           },
           Row {
               .name = "esdc4b",
               .role = ModelRole::exciter,
               .validation = "openipsl-unverified",
           },
           Row {
               .name = "exac1",
               .role = ModelRole::exciter,
               .validation = "openipsl-verified",
           },
           Row {
               .name = "exac2",
               .role = ModelRole::exciter,
               .validation = "openipsl-verified",
           },
           Row {
               .name = "scrx",
               .role = ModelRole::exciter,
               .validation = "openipsl-verified",
           },
           Row {
               .name = "gast",
               .role = ModelRole::governor,
               .validation = "openipsl-verified",
           },
           Row {
               .name = "pss1a",
               .role = ModelRole::pss,
               .validation = "openipsl-unverified",
           },
       })
  {
    CAPTURE(r.name);
    const auto* k = find_model_kind(r.name);
    REQUIRE(k != nullptr);
    CHECK(k->role == r.role);
    CHECK(k->validation == r.validation);
    CHECK(k->build != nullptr);
    CHECK(k->contract_records == nullptr);
    REQUIRE(k->graph_problems != nullptr);
    CHECK(k->graph_problems().empty());
  }
}

TEST_CASE("OpenIPSL controls: flat start and Jacobian")  // NOLINT
{
  for (const auto* dyn : {"esst1a",
                          "ac8b",
                          "esdc1a",
                          "ieeex1",
                          "dc4b",
                          "esac1a",
                          "exac1",
                          "exac2",
                          "scrx",
                          "sexs",
                          "ieeet1",
                          "gast",
                          "ieeeg1",
                          "hygov",
                          "tgov1",
                          "ieeest",
                          "pss1a",
                          "pss2b"})
  {
    CAPTURE(dyn);
    CHECK(oipsl_flat_drift(dyn, 5.0) < 1e-8);
    CHECK(oipsl_fd_mismatches(dyn) == 0);
  }
}

TEST_CASE("OpenIPSL wave 1 controls: Jacobian in every mode")  // NOLINT
{
  struct Row
  {
    const char* dyn;
    const char* device;
    int min_roots;
  };
  for (const auto& r :
       {
           Row {
               .dyn = "esst1a",
               .device = "eSST1A",
               .min_roots = 3,
           },  // VI, VA, EFD clamp
           Row {
               .dyn = "ac8b",
               .device = "aC8B",
               .min_roots = 2,
           },  // VR, VE / VFE
           Row {
               .dyn = "esdc1a",
               .device = "eSDC1A",
               .min_roots = 2,
           },  // VR, EFD >= 0
           Row {
               .dyn = "ieeex1",
               .device = "iEEEX1",
               .min_roots = 1,
           },  // VR
           Row {
               .dyn = "dc4b",
               .device = "dC4B",
               .min_roots = 4,
           },  // PI, PID clamp, VR (VT·VRMAX), EFD
           Row {
               .dyn = "exac2",
               .device = "eXAC2",
               .min_roots = 3,
           },  // VA, VR, VE >= 0
           Row {
               .dyn = "scrx",
               .device = "sCRX",
               .min_roots = 1,
           },  // EMIN / EMAX
           Row {
               .dyn = "gast",
               .device = "gAST",
               .min_roots = 1,
           },  // VMIN / VMAX
       })
  {
    CAPTURE(r.dyn);
    CHECK(oipsl_each_mode(r.dyn, r.device) >= r.min_roots);
  }
}

// With VE forced to its upper root (VE = VEMAX = 1e3) the rows that read
// VFE through the rate feedback (ESAC1A VA, EXAC1 VR; EXAC1 VR also with
// its take-over gates forced to ±1e4) are ~4e6: a fixed h = 1e-6 centred
// difference is off by 1.2e-5..7.5e-5 relative from rounding alone.
// check_fd sweeps its step per entry (k_fd_steps), so the analytic
// partials, which are right, pass at 1e-5.
TEST_CASE("ESAC1A / EXAC1: Jacobian with VE clamped")  // NOLINT
{
  CHECK(oipsl_each_mode("esac1a", "eSAC1A") >= 3);  // VA, VR, VE >= 0
  CHECK(oipsl_each_mode("exac1", "eXAC1") >= 2);  // VR, VE >= 0
}

TEST_CASE("OpenIPSL wave 1 controls: each limit holds, no windup")  // NOLINT
{
  // the fault (2.00-2.15 s) drops |Vt|: the exciters' regulators rise
  // into their upper limits; the governor's speed rises and its valve
  // closes into VMIN
  SUBCASE("ESST1A VAMAX")
  {
    check_limit("esst1a",
                "eSST1A.va",
                /*upper=*/true,
                0.05,
                [](DynamicSystem& d, double b)
                { d.esst1a_array.front().vamax = b; });
  }
  SUBCASE("ESST1A VIMAX")
  {
    check_limit("esst1a",
                "eSST1A.vi",
                /*upper=*/true,
                0.002,
                [](DynamicSystem& d, double b)
                { d.esst1a_array.front().vimax = b; });
  }
  SUBCASE("ESAC8B VRMAX")
  {
    // the PID integral (VPIDMAX / VPIDMIN ±99, i.e. unlimited) winds up
    // while VR sits at VRMAX: IEEE AC8B has no anti-windup there, so VR
    // leaves the bound but is still 0.013 p.u. away at 60 s
    check_limit(
        "ac8b",
        "aC8B.vr",
        /*upper=*/true,
        0.05,
        [](DynamicSystem& d, double b) { d.esac8b_array.front().vrmax = b; },
        /*settle_tol=*/0.02);
  }
  SUBCASE("ESDC1A VRMAX")
  {
    check_limit("esdc1a",
                "eSDC1A.vr",
                /*upper=*/true,
                0.05,
                [](DynamicSystem& d, double b)
                { d.esdc1a_array.front().vrmax = b; });
  }
  SUBCASE("IEEEX1 VRMAX")
  {
    check_limit("ieeex1",
                "iEEEX1.vr",
                /*upper=*/true,
                0.05,
                [](DynamicSystem& d, double b)
                { d.ieeex1_array.front().vrmax = b; });
  }
  SUBCASE("ESAC1A VAMAX")
  {
    check_limit("esac1a",
                "eSAC1A.va",
                /*upper=*/true,
                0.05,
                [](DynamicSystem& d, double b)
                { d.esac1a_array.front().vamax = b; });
  }
  SUBCASE("ESAC1A VRMAX")
  {
    check_limit("esac1a",
                "eSAC1A.vr",
                /*upper=*/true,
                0.05,
                [](DynamicSystem& d, double b)
                { d.esac1a_array.front().vrmax = b; });
  }
  SUBCASE("EXAC1 VRMAX")
  {
    check_limit("exac1",
                "eXAC1.vr",
                /*upper=*/true,
                0.05,
                [](DynamicSystem& d, double b)
                { d.exac1_array.front().vrmax = b; });
  }
  SUBCASE("EXAC2 VAMAX")
  {
    check_limit("exac2",
                "eXAC2.va",
                /*upper=*/true,
                0.05,
                [](DynamicSystem& d, double b)
                { d.exac2_array.front().vamax = b; });
  }
  SUBCASE("SCRX EMAX")
  {
    check_limit("scrx",
                "sCRX.vr",
                /*upper=*/true,
                0.05,
                [](DynamicSystem& d, double b)
                { d.scrx_array.front().emax = b; });
  }
  SUBCASE("GAST VMIN")
  {
    check_limit(
        "gast",
        "gAST.x1",
        /*upper=*/false,
        0.002,
        [](DynamicSystem& d, double b) { d.gast_array.front().vmin = b; },
        1e-2);
  }
}

TEST_CASE("OpenIPSL wave 1 controls: validation")  // NOLINT
{
  auto c = oipsl_case("esdc1a");
  CHECK(count_rule(validate_case(c.net, c.dyn), "model.unsupported") == 0);
  SUBCASE("ESDC1A: PSS/E KE = 0 is rejected")
  {
    c.dyn.esdc1a_array.front().ke = 0.0;
    CHECK(count_rule(validate_case(c.net, c.dyn), "model.unsupported") == 1);
  }
  SUBCASE("ESDC1A: KF != 0 needs TF1 > 0")
  {
    c.dyn.esdc1a_array.front().tf1 = 0.0;
    CHECK(count_rule(validate_case(c.net, c.dyn), "range.positive") == 1);
  }
  SUBCASE("IEEEST: a signed filter numerator is valid, an improper one not")
  {
    auto e = oipsl_case("ieeest");
    REQUIRE(e.dyn.ieeest_array.front().a5 < 0.0);  // PSS/E test: -85.78
    CHECK(error_text(validate_case(e.net, e.dyn)).empty());
    auto& p = e.dyn.ieeest_array.front();
    p.a1 = 0.0;
    p.a2 = 0.0;
    p.a3 = 0.0;
    p.a4 = 0.0;
    p.a6 = -0.01;  // order 2 over order 0
    CHECK(count_rule(validate_case(e.net, e.dyn), "range.proper") == 1);
  }
  SUBCASE("ESST1A: VOS 3 is not a choice")
  {
    auto e = oipsl_case("esst1a");
    e.dyn.esst1a_array.front().vos = 3;
    CHECK(count_rule(validate_case(e.net, e.dyn), "enum.vos") == 1);
  }
  SUBCASE("ESDC4B: VRMIN != 0 is rejected")
  {
    auto e = oipsl_case("dc4b");
    e.dyn.esdc4b_array.front().vrmin = -1.0;
    CHECK(count_rule(validate_case(e.net, e.dyn), "model.unsupported") == 1);
  }
  SUBCASE("SCRX: CSWITCH 2 is not a choice")
  {
    auto e = oipsl_case("scrx");
    e.dyn.scrx_array.front().cswitch = 2;
    CHECK(count_rule(validate_case(e.net, e.dyn), "enum.cswitch") == 1);
  }
}

// ---- reference tier: OpenIPSL tests ---------------------------------------
//
// Tolerances: twice the measured max error (docs/openipsl-coverage.md),
// rounded up, but not below 1e-5 p.u. / rad (2e-7 for Δω) so a change of
// compiler or BDF step pattern does not trip them.

namespace
{

std::vector<OipslSignal> efd_signals()
{
  return {
      {.ref = "efd", .var = "@efd", .label = "EFD"},
  };
}
std::vector<OipslSignal> pm_signals()
{
  return {
      {.ref = "pm", .var = "@pm", .label = "PMECH"},
  };
}

}  // namespace

TEST_CASE("ESST1A: OpenIPSL SMIB fault vs PSSE.ES.ESST1A")  // NOLINT
{
  const auto r = run_openipsl_smib("ESST1A", "esst1a", "esst1a", efd_signals());
  CHECK(r["v_gen1"] < 1e-5);
  CHECK(r["delta"] < 1e-5);
  CHECK(r["dw"] < 2e-7);
  CHECK(r["efd"] < 6e-3);
}

TEST_CASE("ESAC8B: OpenIPSL SMIB fault vs PSSE.ES.AC8B")  // NOLINT
{
  const auto r = run_openipsl_smib("ESAC8B", "ac8b", "ac8b", efd_signals());
  CHECK(r["v_gen1"] < 1e-5);
  CHECK(r["delta"] < 1e-5);
  CHECK(r["dw"] < 2e-7);
  CHECK(r["efd"] < 2e-5);
}

TEST_CASE("ESDC1A: OpenIPSL SMIB fault vs PSSE.ES.ESDC1A")  // NOLINT
{
  const auto r = run_openipsl_smib("ESDC1A", "esdc1a", "esdc1a", efd_signals());
  CHECK(r["v_gen1"] < 2e-5);
  CHECK(r["delta"] < 1e-5);
  CHECK(r["dw"] < 2e-7);
  CHECK(r["efd"] < 2e-5);
}

TEST_CASE("IEEEX1: OpenIPSL SMIB fault vs PSSE.ES.IEEEX1")  // NOLINT
{
  const auto r = run_openipsl_smib("IEEEX1", "ieeex1", "ieeex1", efd_signals());
  CHECK(r["v_gen1"] < 1e-5);
  CHECK(r["delta"] < 1e-5);
  CHECK(r["dw"] < 2e-7);
  CHECK(r["efd"] < 2e-5);
}

TEST_CASE("ESDC4B: OpenIPSL SMIB fault vs PSSE.ES.DC4B")  // NOLINT
{
  const auto r = run_openipsl_smib("ESDC4B", "dc4b", "dc4b", efd_signals());
  CHECK(r["v_gen1"] < 2e-4);
  CHECK(r["delta"] < 6e-4);
  CHECK(r["dw"] < 6e-6);
  CHECK(r["efd"] < 7e-3);
}

TEST_CASE("ESAC1A: OpenIPSL SMIB fault vs PSSE.ES.ESAC1A")  // NOLINT
{
  const auto r = run_openipsl_smib("ESAC1A", "esac1a", "esac1a", efd_signals());
  CHECK(r["v_gen1"] < 2e-5);
  CHECK(r["delta"] < 1e-5);
  CHECK(r["dw"] < 2e-7);
  CHECK(r["efd"] < 1e-5);
}

TEST_CASE("EXAC1: OpenIPSL SMIB fault vs PSSE.ES.EXAC1")  // NOLINT
{
  const auto r = run_openipsl_smib("EXAC1", "exac1", "exac1", efd_signals());
  CHECK(r["v_gen1"] < 1e-5);
  CHECK(r["delta"] < 1e-5);
  CHECK(r["dw"] < 2e-7);
  CHECK(r["efd"] < 3e-5);
}

TEST_CASE("EXAC2: OpenIPSL SMIB fault vs PSSE.ES.EXAC2")  // NOLINT
{
  const auto r = run_openipsl_smib("EXAC2", "exac2", "exac2", efd_signals());
  CHECK(r["v_gen1"] < 1e-5);
  CHECK(r["delta"] < 1e-5);
  CHECK(r["dw"] < 2e-7);
  CHECK(r["efd"] < 2e-5);
}

TEST_CASE("SCRX: OpenIPSL SMIB fault vs PSSE.ES.SCRX")  // NOLINT
{
  const auto r = run_openipsl_smib("SCRX", "scrx", "scrx", efd_signals());
  CHECK(r["v_gen1"] < 1e-5);
  CHECK(r["delta"] < 1e-5);
  CHECK(r["dw"] < 2e-7);
  CHECK(r["efd"] < 8e-5);
}

TEST_CASE("SCRX: Efd at a negative field current")  // NOLINT
{
  // rc_rfd = 0: no crowbar, the exciter takes negative field current and
  // Efd = VR·VT; rc_rfd > 0: Efd = −rc_rfd·Ifd
  for (const double rc : {0.0, 10.0}) {
    CAPTURE(rc);
    auto c = oipsl_case("scrx");
    c.dyn.event_array.clear();
    c.dyn.scrx_array.front().rc_rfd = rc;
    auto built = Simulation::build(c.net, c.dyn);
    REQUIRE_MESSAGE(built.has_value(), gtopt::stab::test::error_of(built));
    auto& sim = **built;
    auto& pb = sim.problem();
    const auto at = [&](const char* name)
    {
      const int i = sim.var_index(name);
      REQUIRE_MESSAGE(i >= 0, name);
      return static_cast<std::size_t>(i);
    };
    std::vector<double> z(sim.initial_state().begin(),
                          sim.initial_state().end());
    z[at("G1.eqp")] = -1.0;
    const MachineDae* g1 = nullptr;
    for (const auto& d : pb.devices()) {
      const auto* m = dynamic_cast<const MachineDae*>(d.get());
      if (m != nullptr && m->var_delta().pos() == at("G1.delta")) {
        g1 = m;
      }
    }
    REQUIRE(g1 != nullptr);
    const auto ifd = g1->signal(MachineSignal::ifd, z, /*initializing=*/false);
    REQUIRE(ifd.has_value());
    const double i_fd = ifd ? ifd->value : 0.0;
    REQUIRE(i_fd < -0.1);
    const double vt = std::hypot(z[at("GEN1.vr")], z[at("GEN1.vi")]);
    const double efd = rc > 0.0 ? -rc * i_fd : z[at("sCRX.vr")] * vt;
    REQUIRE(std::abs(efd) > 0.1);
    z[at("sCRX.efd")] = efd;
    (void)pb.update_modes(0.0, z);
    std::vector<double> phi(z.size());
    pb.phi(0.0, z, phi);
    CHECK(std::abs(phi[at("sCRX.efd")]) < 1e-12);
  }
}

TEST_CASE("SEXS: OpenIPSL SMIB fault vs PSSE.ES.SEXS")  // NOLINT
{
  const auto r = run_openipsl_smib("SEXS", "sexs", "sexs", efd_signals());
  CHECK(r["v_gen1"] < 1e-5);
  CHECK(r["delta"] < 1e-5);
  CHECK(r["dw"] < 2e-7);
  CHECK(r["efd"] < 8e-5);
}

TEST_CASE("IEEET1: OpenIPSL SMIB fault vs PSSE.ES.IEEET1")  // NOLINT
{
  const auto r = run_openipsl_smib("IEEET1", "ieeet1", "ieeet1", efd_signals());
  CHECK(r["v_gen1"] < 2e-5);
  CHECK(r["delta"] < 1e-5);
  CHECK(r["dw"] < 2e-7);
  CHECK(r["efd"] < 2e-5);
}

TEST_CASE("GAST: OpenIPSL SMIB fault vs PSSE.TG.GAST")  // NOLINT
{
  const auto r = run_openipsl_smib("GAST", "gast", "gast", pm_signals());
  CHECK(r["v_gen1"] < 1e-5);
  CHECK(r["delta"] < 1e-5);
  CHECK(r["dw"] < 2e-7);
  CHECK(r["pm"] < 1e-5);
}

TEST_CASE("IEEEG1: OpenIPSL SMIB fault vs PSSE.TG.IEEEG1")  // NOLINT
{
  const auto r = run_openipsl_smib("IEEEG1", "ieeeg1", "ieeeg1", pm_signals());
  CHECK(r["v_gen1"] < 1e-5);
  CHECK(r["delta"] < 1e-5);
  CHECK(r["dw"] < 2e-7);
  CHECK(r["pm"] < 1e-5);
}

TEST_CASE("HYGOV: OpenIPSL SMIB fault vs PSSE.TG.HYGOV")  // NOLINT
{
  const auto r = run_openipsl_smib("HYGOV", "hygov", "hygov", pm_signals());
  CHECK(r["v_gen1"] < 1e-5);
  CHECK(r["delta"] < 1e-5);
  CHECK(r["dw"] < 2e-7);
  CHECK(r["pm"] < 1e-5);
}

TEST_CASE("TGOV1: OpenIPSL SMIB fault vs PSSE.TG.TGOV1")  // NOLINT
{
  const auto r = run_openipsl_smib("TGOV1", "tgov1", "tgov1", pm_signals());
  CHECK(r["v_gen1"] < 1e-5);
  CHECK(r["delta"] < 1e-5);
  CHECK(r["dw"] < 2e-7);
  CHECK(r["pm"] < 1e-5);
}

TEST_CASE("IEEEST: OpenIPSL SMIB fault vs PSSE.PSS.IEEEST")  // NOLINT
{
  const auto r =
      run_openipsl_smib("IEEEST",
                        "ieeest",
                        "ieeest",
                        {{.ref = "efd", .var = "@efd", .label = "EFD"},
                         {.ref = "vs", .var = "@vs", .label = "VOTHSG"}});
  CHECK(r["v_gen1"] < 2e-5);
  CHECK(r["delta"] < 1e-5);
  CHECK(r["dw"] < 2e-7);
  CHECK(r["vs"] < 2e-5);
}

TEST_CASE("PSS2B: OpenIPSL SMIB fault vs PSSE.PSS.PSS2B")  // NOLINT
{
  const auto r =
      run_openipsl_smib("PSS2B",
                        "pss2b",
                        "pss2b",
                        {{.ref = "efd", .var = "@efd", .label = "EFD"},
                         {.ref = "vs", .var = "@vs", .label = "VOTHSG"}});
  CHECK(r["v_gen1"] < 2e-5);
  CHECK(r["delta"] < 1e-5);
  CHECK(r["dw"] < 2e-7);
  CHECK(r["vs"] < 6e-4);
}

TEST_CASE("PSS1A: OpenIPSL IEEEST test with A3..A6 = 0")  // NOLINT
{
  // OpenIPSL has no PSS1A: IEEEST with A3 = A4 = A5 = A6 = 0 is PSS1A
  // (IEEE 421.5-2016 §9.1); reference/PSS1A_Z.mo
  const auto r =
      run_openipsl_smib("PSS1A",
                        "pss1a",
                        "pss1a",
                        {{.ref = "efd", .var = "@efd", .label = "EFD"},
                         {.ref = "vs", .var = "@vs", .label = "VOTHSG"}});
  CHECK(r["v_gen1"] < 1e-5);
  CHECK(r["delta"] < 1e-5);
  CHECK(r["dw"] < 2e-7);
  CHECK(r["vs"] < 1e-5);
}

TEST_CASE("Kundur two-area with the wave 1 models: fault at B1")  // NOLINT
{
  // Small end-to-end case of the wave: GENROE + ESAC1A + TGOV1 (G1),
  // GENSAE + SCRX + TGOV1 (G2), GENROE + ESST1A + GAST + PSS1A (G3),
  // GENROU + ESDC1A + TGOV1 (G4), control parameters of the OpenIPSL
  // tests, Kundur machines (cases/kundur_k2a/k2a_wave1.dyn.json).
  // GAST sits on G3: on G1 the inter-area mode grows (README).
  auto c = gtopt::stab::test::load_case("kundur_k2a/k2a.json",
                                        "kundur_k2a/k2a_wave1.dyn.json");
  CHECK(error_text(validate_case(c.net, c.dyn)).empty());
  auto built = Simulation::build(c.net, c.dyn);
  REQUIRE_MESSAGE(built.has_value(), gtopt::stab::test::error_of(built));
  auto& sim = **built;
  {
    // name the worst initial residual when it is not an equilibrium
    const auto& pb = sim.problem();
    std::vector<double> phi(sim.initial_state().size());
    pb.phi(0.0, sim.initial_state(), phi);
    const auto worst =
        std::ranges::max_element(phi, {}, [](double v) { return std::abs(v); });
    CAPTURE(pb.var(static_cast<int>(worst - phi.begin())).name);
    CHECK(sim.init_residual() < 1e-8);
  }
  for (const auto& [g, out] :
       std::vector<std::pair<int, std::string>> {
           {1, "efd"},
           {2, "efd"},
           {3, "efd"},
           {3, "pm"},
           {3, "vs"},
           {4, "efd"},
       })
  {
    CAPTURE(g);
    CAPTURE(out);
    CHECK(!gtopt::stab::test::controller_output(sim, out, Uid {g}).empty());
  }
  SimulationOptions opts;
  // the inter-area mode is lightly damped (about half the peak at 8 s):
  // 20 s, tail over the last 2 s
  opts.t_end = 20.0;
  opts.output_dt = 0.01;
  opts.dae.h_max = 5e-3;
  Trajectory traj;
  auto rep = sim.run(opts, traj);
  REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
  CHECK(rep->scheduled_events == 2);
  // the fault collapses B1; after clearing every machine stays in step
  // and the voltages come back
  CHECK(traj.vmag("B1").at(105) < 0.05);
  for (const auto* bus : {"B1", "B2", "B3", "B4", "B7", "B9"}) {
    CAPTURE(bus);
    const auto v = traj.vmag(bus);
    CHECK(v.back() > 0.9);
    CHECK(v.back() < 1.15);
  }
  // the electromechanical swings (speed relative to the mean of the four
  // machines) die out; the common frequency follows the governors
  std::array<std::vector<double>, 4> dw;
  for (std::size_t g = 0; g < dw.size(); ++g) {
    dw[g] = traj.series(std::format("G{}.dw", g + 1));
    REQUIRE(dw[g].size() == traj.t.size());
  }
  for (std::size_t g = 0; g < dw.size(); ++g) {
    CAPTURE(g + 1);
    double peak = 0.0;
    double tail = 0.0;
    double absmax = 0.0;
    for (std::size_t s = 0; s < traj.t.size(); ++s) {
      const double mean = (dw[0][s] + dw[1][s] + dw[2][s] + dw[3][s]) / 4.0;
      const double rel = std::abs(dw[g][s] - mean);
      absmax = std::max(absmax, std::abs(dw[g][s]));
      peak = std::max(peak, rel);
      if (traj.t[s] > 18.0) {
        tail = std::max(tail, rel);
      }
    }
    MESSAGE("G" << g + 1 << " relative |dw| peak " << peak << " last 2 s "
                << tail);
    CHECK(absmax < 0.02);
    CHECK(tail < 0.3 * peak);
  }
}
