// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      test_openipsl_machines.cpp
 * @brief     PSS/E machines (GENROU, GENROE, GENSAL, GENSAE) against the
 *            OpenIPSL machine tests, and the exponential saturation of
 *            GENROE / GENSAE
 */

#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt_stability/models/machine_dae.hpp>
#include <gtopt_stability/models/model_registry.hpp>

#include "error_of.hpp"
#include "jacobian_fd.hpp"
#include "openipsl_smib.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::load_case;
using gtopt::stab::test::oipsl_fd_mismatches;
using gtopt::stab::test::oipsl_flat_drift;
using gtopt::stab::test::run_openipsl_smib;

TEST_CASE("PSS/E saturation: quadratic and exponential")  // NOLINT
{
  using Kind = PsseSaturation::Kind;
  SUBCASE("exponential passes through S(1.0) and S(1.2)")
  {
    const PsseSaturation se(Kind::exponential, 0.11, 0.39);
    CHECK(se(1.0).first == doctest::Approx(0.11));
    CHECK(se(1.2).first == doctest::Approx(0.39));
    // no knee: below 1 p.u. it is still positive (OpenIPSL SE_exp)
    CHECK(se(0.5).first > 0.0);
    CHECK(se(0.0).first == 0.0);
    CHECK(se(-0.1).first == 0.0);
    const double h = 1e-6;
    for (const double x : {0.3, 0.9, 1.1, 1.4}) {
      const double fd = (se(x + h).first - se(x - h).first) / (2.0 * h);
      CHECK(se(x).second == doctest::Approx(fd).epsilon(1e-6));
    }
  }
  SUBCASE("quadratic is zero below its knee")
  {
    const PsseSaturation se(Kind::quadratic, 0.11, 0.39);
    CHECK(se(1.0).first == doctest::Approx(0.11));
    CHECK(se(1.2).first == doctest::Approx(0.39));
    CHECK(se(0.5).first == 0.0);
  }
  SUBCASE("S(1.0) = 0 or S(1.2) = 0: off")
  {
    CHECK(PsseSaturation(Kind::exponential, 0.0, 0.3)(1.1).first == 0.0);
    CHECK(PsseSaturation(Kind::exponential, 0.1, 0.0)(1.1).first == 0.0);
  }
}

TEST_CASE("GENROE / GENSAE: registry, flat start, Jacobian")  // NOLINT
{
  for (const auto* name : {"genroe", "gensae"}) {
    CAPTURE(name);
    const auto* k = find_model_kind(name);
    REQUIRE(k != nullptr);
    CHECK(k->role == ModelRole::machine);
    CHECK(k->validation == "openipsl-verified");
    CHECK(oipsl_flat_drift(name, 5.0) < 1e-8);
    CHECK(oipsl_fd_mismatches(name) == 0);
  }
}

TEST_CASE("GENROE differs from GENROU only by its saturation")  // NOLINT
{
  // the same data with S(1.0) = S(1.2) = 0: both are unsaturated and
  // give the same trajectory
  auto c = load_case("openipsl_psse/openipsl_psse.json",
                     "openipsl_psse/genroe.dyn.json");
  auto& m = c.dyn.genroe_array.front();
  m.s10 = 0.0;
  m.s12 = 0.0;
  auto d2 = c.dyn;
  d2.genrou_array = d2.genroe_array;
  d2.genroe_array.clear();
  SimulationOptions opts;
  opts.t_end = 3.0;
  opts.output_dt = 0.01;
  Trajectory a;
  Trajectory b;
  auto sa = Simulation::build(c.net, c.dyn);
  auto sb = Simulation::build(c.net, d2);
  REQUIRE((sa.has_value() && sb.has_value()));
  REQUIRE((*sa)->run(opts, a).has_value());
  REQUIRE((*sb)->run(opts, b).has_value());
  REQUIRE(a.z.size() == b.z.size());
  double d = 0.0;
  for (std::size_t i = 0; i < a.z.size(); ++i) {
    for (std::size_t j = 0; j < a.z[i].size(); ++j) {
      d = std::max(d, std::abs(a.z[i][j] - b.z[i][j]));
    }
  }
  CHECK(d < 1e-12);
}

TEST_CASE("GENROU: OpenIPSL SMIB fault vs PSSE.GENROU")  // NOLINT
{
  const auto r = run_openipsl_smib("GENROU", "genrou", "genrou", {});
  CHECK(r["v_gen1"] < 1e-5);
  CHECK(r["delta"] < 1e-5);
  CHECK(r["dw"] < 2e-7);
  CHECK(r["p"] < 1e-5);
  CHECK(r["q"] < 1e-5);
}

TEST_CASE("GENROE: OpenIPSL SMIB fault vs PSSE.GENROE")  // NOLINT
{
  const auto r = run_openipsl_smib("GENROE", "genroe", "genroe", {});
  CHECK(r["v_gen1"] < 1e-5);
  CHECK(r["delta"] < 1e-5);
  CHECK(r["dw"] < 2e-7);
  CHECK(r["p"] < 1e-5);
  CHECK(r["q"] < 1e-5);
}

TEST_CASE("GENSAL: OpenIPSL SMIB fault vs PSSE.GENSAL")  // NOLINT
{
  const auto r = run_openipsl_smib("GENSAL", "gensal", "gensal", {});
  CHECK(r["v_gen1"] < 1e-5);
  CHECK(r["delta"] < 1e-5);
  CHECK(r["dw"] < 2e-7);
  CHECK(r["p"] < 1e-5);
  CHECK(r["q"] < 1e-5);
}

TEST_CASE("GENSAE: OpenIPSL SMIB fault vs PSSE.GENSAE")  // NOLINT
{
  const auto r = run_openipsl_smib("GENSAE", "gensae", "gensae", {});
  CHECK(r["v_gen1"] < 1e-5);
  CHECK(r["delta"] < 1e-5);
  CHECK(r["dw"] < 2e-7);
  CHECK(r["p"] < 1e-5);
  CHECK(r["q"] < 1e-5);
}
