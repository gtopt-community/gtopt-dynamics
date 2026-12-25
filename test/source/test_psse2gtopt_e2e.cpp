// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      test_psse2gtopt_e2e.cpp
 * @brief     End to end: PSS/E RAW + DYR -> `psse2gtopt` ->
 *            gtopt-dynamics (cases/bangladesh_1995)
 */
#include <cmath>
#include <complex>
#include <numbers>
#include <string>

#include <doctest/doctest.h>
#include <gtopt_stability/simulation.hpp>

#include "error_of.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::load_case;

namespace
{

/// Max |z(t) - z(0)| over every unknown and output sample.
double max_drift(const Trajectory& tr)
{
  double worst = 0.0;
  for (const auto& row : tr.z) {
    for (std::size_t j = 0; j < row.size(); ++j) {
      worst = std::max(worst, std::abs(row[j] - tr.z.front()[j]));
    }
  }
  return worst;
}

}  // namespace

TEST_CASE(
    "psse2gtopt Bangladesh 1995 NB: load flow vs the RAW solution")  // NOLINT
{
  auto c = load_case("bangladesh_1995/bangladesh_1995_NB.net.json",
                     "bangladesh_1995/bangladesh_1995_NB.dyn.json");
  CHECK(c.dyn.version.value_or(0) == 2);
  REQUIRE(c.dyn.source.format.has_value());
  CHECK(*c.dyn.source.format == "PSS/E RAW + DYR");
  CHECK(c.dyn.genrou_array.size() == 24);
  CHECK(c.dyn.gensal_array.size() == 2);
  CHECK(c.dyn.gencls_array.size() == 1);
  CHECK(c.dyn.gencls_array.front().generator
        == c.net.generator_array.back().uid);  // G 41, the swing
  REQUIRE(c.dyn.gencls_array.front().infinite_inertia.has_value());
  CHECK(*c.dyn.gencls_array.front().infinite_inertia);
  CHECK(c.net.bus_array.size() == 103);
  CHECK(c.net.generator_array.size() == 27);
  CHECK(c.net.line_array.size() == 114);  // 80 lines + 34 transformers

  // The source case was solved by PSS/E with enforced Q limits (the
  // RAW's QG column is a zeroed placeholder, inconsistent with its own
  // voltages; the units below 1 p.u. sit on their QT -- see the case
  // README).  The load flow must enforce the limits to land on the
  // PSS/E operating point (gtopt_dyn --lf-q-limits 1).
  BuildOptions opts {};
  opts.load_flow.q_limits = true;
  auto sim = Simulation::build(c.net, c.dyn, opts);
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  const auto& lf = (*sim)->load_flow();
  CHECK(lf.mismatch < 1e-10);

  // The case's operating point is the RAW's printed solution; the
  // converged load flow must reproduce it within the documented
  // 1e-3 p.u. (it sits at the RAW's print resolution, ~5e-6).
  double max_dvm = 0.0;
  double max_dva_deg = 0.0;
  for (std::size_t i = 0; i < c.net.bus_array.size(); ++i) {
    const auto& b = c.net.bus_array[i];
    REQUIRE(b.vm.has_value());
    REQUIRE(b.va_deg.has_value());
    const std::complex<double> v = lf.v.at(i);
    max_dvm = std::max(max_dvm, std::abs(std::abs(v) - *b.vm));
    const double dva =
        std::abs(std::arg(v) * 180.0 / std::numbers::pi - *b.va_deg);
    max_dva_deg = std::max(max_dva_deg, dva);
  }
  MESSAGE("max |dV| = ",
          max_dvm,
          " p.u., max |dangle| = ",
          max_dva_deg,
          " deg vs the RAW solution");
  CHECK(max_dvm < 1e-3);
  CHECK(max_dva_deg < 1e-3);

  // The initialized equilibrium is flat: a 10 s run without events
  // stays at the operating point.
  CHECK((*sim)->init_residual() < 1e-10);
  SimulationOptions run {};
  run.solver = "bdf";
  run.t_end = 10.0;
  run.output_dt = 0.05;
  Trajectory tr {};
  auto rep = (*sim)->run(run, tr);
  REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
  const double drift = max_drift(tr);
  MESSAGE("flat 10 s drift ", drift);
  CHECK(drift < 1e-6);
}
