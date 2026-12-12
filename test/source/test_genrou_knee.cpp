// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * GENROU initialisation below the PSS/E saturation knee
 * (cases/psse_genrou_knee: WECC 240 unit 3731 'NH' on an infinite bus,
 * strongly under-excited).  |psi''| = 0.911 < A = 0.933: saturation is
 * exactly zero, the rotor angle is the unsaturated phasor angle
 * (ANDES 2.0 agrees; PSD's knee-less quadratic does not).  Above the
 * knee the angle moves.
 */
#include <cmath>
#include <complex>
#include <cstddef>
#include <format>
#include <numbers>
#include <string>

#include <doctest/doctest.h>
#include <gtopt_stability/simulation.hpp>

#include "error_of.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::load_case;
using gtopt::stab::test::LoadedCase;

namespace
{

constexpr double k_deg = 180.0 / std::numbers::pi;

LoadedCase knee_case()
{
  return load_case("psse_genrou_knee/psse_genrou_knee.json",
                   "psse_genrou_knee/psse_genrou_knee.dyn.json");
}

/// δ − θ_V of the GENROU at bus 102 at t = 0 [deg].
double rotor_minus_bus_angle(const LoadedCase& c)
{
  auto sim = Simulation::build(c.net, c.dyn);
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  CHECK((*sim)->init_residual() < 1e-9);
  const auto z = (*sim)->initial_state();
  auto at = [&](const std::string& name)
  {
    const int i = (*sim)->var_index(name);
    REQUIRE_MESSAGE(i >= 0, name);
    return z[static_cast<std::size_t>(i)];
  };
  const std::complex<double> v {at("b102.vr"), at("b102.vi")};
  return (at("G102.delta") - std::arg(v)) * k_deg;
}

}  // namespace

TEST_CASE("GENROU: below the saturation knee, the unsaturated angle")  // NOLINT
{
  const auto c = knee_case();
  const double d = rotor_minus_bus_angle(c);
  MESSAGE(std::format("delta - theta_V = {:.5f} deg", d));
  // ANDES 2.0.0 and angle(V + j Xq I): 64.2981 deg (PSD: 64.116, its
  // quadratic has no knee)
  CHECK(d == doctest::Approx(64.2981).epsilon(2e-6));

  SUBCASE("the saturation data change nothing below the knee")
  {
    auto flat = c;
    flat.dyn.genrou_array[0].s10 = 0.0;
    flat.dyn.genrou_array[0].s12 = 0.0;
    CHECK(rotor_minus_bus_angle(flat) == doctest::Approx(d).epsilon(1e-12));
  }
  SUBCASE("above the knee saturation moves the angle")
  {
    // S(1.0) = 0.3, S(1.2) = 0.5: A = 0.517 < |psi''| = 0.911
    auto sat = c;
    sat.dyn.genrou_array[0].s10 = 0.3;
    sat.dyn.genrou_array[0].s12 = 0.5;
    const double ds = rotor_minus_bus_angle(sat);
    MESSAGE(std::format("saturated: {:.5f} deg", ds));
    CHECK(std::abs(ds - d) > 0.1);
  }
}
