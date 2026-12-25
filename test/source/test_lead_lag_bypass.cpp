// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      test_lead_lag_bypass.cpp
 * @brief     A lead-lag block with T1 = T2 = 0 is a unit gain (regression)
 *
 * PSS/E writes TC = TB = 0 (or TC1 = TB1 = 0, the ESST1A default) for an
 * absent lead-lag, and the validators accept it.  The block graph's
 * lead_lag kernel computed its feedthrough a = T1/T2 = 0/0 = NaN: the
 * exciter output was NaN, the initial residual skipped it (std::max
 * ignores a NaN), the time-domain run failed with a sparse-LU pivot error
 * and the small-signal analysis with a LAPACK "illegal value" (found on
 * the IEEE 39 TR-18 case, whose static AVR has one lead-lag only).  The
 * absent lead-lag must give exactly the run and the modes of an identity
 * lead-lag (1 + s)/(1 + s).
 */

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstddef>
#include <format>
#include <optional>
#include <string>

#include <doctest/doctest.h>
#include <gtopt_stability/simulation.hpp>
#include <gtopt_stability/small_signal.hpp>
#include <gtopt_stability/validate_case.hpp>

#include "error_of.hpp"
#include "openipsl_smib.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::error_of;
using gtopt::stab::test::oipsl_case;

namespace
{

/// The OpenIPSL ESST1A SMIB with its second lead-lag set by @p set.
template<class Set>
gtopt::stab::test::LoadedCase esst1a_case(Set set)
{
  auto c = oipsl_case("esst1a");
  REQUIRE(c.dyn.esst1a_array.size() == 1);
  set(c.dyn.esst1a_array.front());
  return c;
}

}  // namespace

TEST_CASE("Lead-lag T1 = T2 = 0: a unit gain (ESST1A TC1 = TB1 = 0)")  // NOLINT
{
  auto none = esst1a_case(
      [](Esst1a& p)
      {
        p.tc1 = std::nullopt;
        p.tb1 = std::nullopt;
      });
  auto unit = esst1a_case(
      [](Esst1a& p)
      {
        p.tc1 = 1.0;
        p.tb1 = 1.0;
      });

  SUBCASE("the validator accepts it, and rejects T2 = 0 < T1")
  {
    CHECK(error_text(validate_case(none.net, none.dyn)).empty());
    auto bad = esst1a_case(
        [](Esst1a& p)
        {
          p.tc1 = 0.5;
          p.tb1 = 0.0;
        });
    CHECK(count_rule(validate_case(bad.net, bad.dyn), "range.positive") == 1);
    // built anyway, its NaN output must not pass as an equilibrium
    // (std::max skipped the NaN: init residual ~1e-13)
    auto sbad = Simulation::build(bad.net, bad.dyn);
    if (sbad.has_value()) {
      CHECK_FALSE((*sbad)->init_residual() < 1e-6);
    }
  }

  SUBCASE("finite initial point, same trajectory as (1 + s)/(1 + s)")
  {
    auto sa = Simulation::build(none.net, none.dyn);
    REQUIRE_MESSAGE(sa.has_value(), error_of(sa));
    auto sb = Simulation::build(unit.net, unit.dyn);
    REQUIRE_MESSAGE(sb.has_value(), error_of(sb));
    // NaN once (std::max skipped it): now the residual must be finite
    // and an equilibrium
    CHECK(std::isfinite((*sa)->init_residual()));
    CHECK((*sa)->init_residual() < 1e-8);
    SimulationOptions opts;
    opts.t_end = 4.0;
    opts.output_dt = 0.05;
    // tight tolerances: the two graphs differ in states (the bypassed
    // lead-lag has none), so their step sequences differ and at the
    // default rtol 1e-6 so do their global errors (up to 1.1e-4); the
    // comparison is of the models, not of the error
    opts.dae.rtol = 1e-9;
    opts.dae.atol = 1e-11;
    Trajectory ta;
    Trajectory tb;
    auto ra = (*sa)->run(opts, ta);
    REQUIRE_MESSAGE(ra.has_value(), error_of(ra));
    auto rb = (*sb)->run(opts, tb);
    REQUIRE_MESSAGE(rb.has_value(), error_of(rb));
    REQUIRE(ta.t.size() == tb.t.size());
    int compared = 0;
    for (const auto& name : ta.names) {
      const int ca = ta.column(name);
      const int cb = tb.column(name);
      if (cb < 0 || name.ends_with(".x2")) {
        continue;  // the second lead-lag's own state differs by design
      }
      for (std::size_t k = 0; k < ta.t.size(); ++k) {
        const double va = ta.z[k][static_cast<std::size_t>(ca)];
        const double vb = tb.z[k][static_cast<std::size_t>(cb)];
        REQUIRE(std::isfinite(va));
        CHECK(std::abs(va - vb) < 1e-5 * std::max(1.0, std::abs(vb)));
      }
      ++compared;
    }
    CHECK(compared > 10);
  }

  SUBCASE("small-signal: the modes of (1 + s)/(1 + s) without its -1")
  {
    auto sa = Simulation::build(none.net, none.dyn);
    REQUIRE_MESSAGE(sa.has_value(), error_of(sa));
    auto sb = Simulation::build(unit.net, unit.dyn);
    REQUIRE_MESSAGE(sb.has_value(), error_of(sb));
    auto ma = small_signal((*sa)->problem(),
                           0.0,
                           (*sa)->initial_state(),
                           {.method = EigenMethod::dense});
    REQUIRE_MESSAGE(ma.has_value(), error_of(ma));
    auto mb = small_signal((*sb)->problem(),
                           0.0,
                           (*sb)->initial_state(),
                           {.method = EigenMethod::dense});
    REQUIRE_MESSAGE(mb.has_value(), error_of(mb));
    // one state fewer: the cancelled pole -1 of the identity lead-lag
    CHECK(ma->states.size() + 1 == mb->states.size());
    for (const auto& m : ma->modes) {
      bool found = false;
      for (const auto& q : mb->modes) {
        found = found || std::abs(q.lambda - m.lambda) < 1e-7;
      }
      CHECK_MESSAGE(found,
                    std::format("{}{:+}j", m.lambda.real(), m.lambda.imag()));
    }
  }
}
