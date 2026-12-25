// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      test_pi_sliding.cpp
 * @brief     BuildOptions::pi_sliding: a block-graph pi released while
 *            held slides on its limit instead of chattering held / free
 */

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <memory>
#include <print>
#include <string>
#include <string_view>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt_stability/simulation.hpp>

#include "error_of.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::load_case;
using gtopt::stab::test::LoadedCase;

namespace
{

struct SlideRun
{
  Trajectory tr {};
  long roots {0};
  long steps {0};
  long duplicates {0};
  std::size_t violations {0};  ///< RunReport::limit_violations
};

/// The OpenIPSL ESST4B SMIB (bolted fault 2.00–2.15 s) with the inner
/// loop's upper limit VMMAX at `vmmax`; 4 s.
SlideRun st4b_run(bool sliding,
                  double vmmax,
                  double rtol,
                  double h_max,
                  EventState event_state = EventState::interpolant)
{
  LoadedCase c = load_case("openipsl_esst4b/openipsl_esst4b.json",
                           "openipsl_esst4b/openipsl_esst4b.dyn.json");
  REQUIRE(!c.dyn.esst4b_array.empty());
  c.dyn.esst4b_array.front().vmmax = vmmax;
  BuildOptions bo;
  bo.pi_sliding = sliding;
  auto sim = Simulation::build(c.net, c.dyn, bo);
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  SimulationOptions opts;
  opts.t_end = 4.0;
  opts.output_dt = 0.005;
  opts.dae.rtol = rtol;
  opts.dae.atol = rtol * 1e-2;
  opts.dae.h_max = h_max;
  opts.dae.event_state = event_state;
  SlideRun out;
  auto rep = (*sim)->run(opts, out.tr);
  REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
  out.roots = rep->stats.roots;
  out.steps = rep->stats.steps;
  out.violations = rep->limit_violations.size();
  for (const long d : rep->root_duplicates) {
    out.duplicates += d;
  }
  return out;
}

/// max |a − b| of column `name` over the common samples.
double max_diff(const Trajectory& a, const Trajectory& b, std::string_view name)
{
  const auto x = a.series(name);
  const auto y = b.series(name);
  REQUIRE(x.size() == y.size());
  double d = 0.0;
  for (std::size_t i = 0; i < x.size(); ++i) {
    d = std::max(d, std::abs(x[i] - y[i]));
  }
  return d;
}

}  // namespace

TEST_CASE("pi sliding: ESST4B inner loop on VMMAX")  // NOLINT
{
  // VMMAX under the post-fault demand of the inner loop: the pi is held
  // at VMMAX while its proportional part moves v inside, and the free
  // motion (x' = ki·u > 0) moves it back out.  Off, the roots chatter
  // held / free (duplicate crossings); on, it slides on VMMAX.  Both
  // tight-tolerance solutions agree (the sliding motion is the limit of
  // the chattering one), and at the default tolerances the error
  // against that limit does not grow.
  for (const double vmmax : {0.6, 0.5, 0.45}) {
    CAPTURE(vmmax);
    const auto off = st4b_run(/*sliding=*/false, vmmax, 1e-4, 0.1);
    const auto on = st4b_run(/*sliding=*/true, vmmax, 1e-4, 0.1);
    const auto ref = st4b_run(/*sliding=*/false, vmmax, 1e-9, 1e-4);
    const auto ref_on = st4b_run(/*sliding=*/true, vmmax, 1e-9, 1e-4);
    const double e_off = max_diff(off.tr, ref.tr, "eSST4B.efd");
    const double e_on = max_diff(on.tr, ref.tr, "eSST4B.efd");
    const double e_ref = max_diff(ref_on.tr, ref.tr, "eSST4B.efd");
    std::println(
        "| VMMAX {:.2f} p.u. | off: roots {}, steps {}, duplicates {} | on: "
        "roots {}, steps {}, duplicates {} | Efd error off {:.2e}, on "
        "{:.2e} p.u.; tight off vs on {:.2e} p.u. |",
        vmmax,
        off.roots,
        off.steps,
        off.duplicates,
        on.roots,
        on.steps,
        on.duplicates,
        e_off,
        e_on,
        e_ref);
    // measured: roots 10/12/15 -> 4/7/7, duplicates 7/8/11 -> 0/1/2,
    // error 6.20e-4/2.17e-4/3.31e-4 -> 6.23e-4/2.22e-4/3.32e-4 p.u.,
    // tight off vs on <= 1e-6 p.u.
    CHECK(on.roots < off.roots);
    CHECK(on.duplicates < off.duplicates);
    CHECK(on.steps <= off.steps);
    CHECK(e_ref < 5e-6);
    CHECK(e_on <= (1.05 * e_off) + 5e-6);
    // the limited quantities stay within their limits (the run's check)
    CHECK(on.violations == 0);
  }
}

TEST_CASE(
    "pi sliding: under event_state consistent the held pi does not "
    "chatter")  // NOLINT
{
  // the chatter of "ESST4B inner loop on VMMAX" (duplicate crossings
  // without sliding) comes from releases decided on the interpolant that
  // the consistent restart undoes; decided on the consistent state
  // (DaeOptions::event_state) there is none with or without sliding, so
  // pi sliding may be redundant under consistent
  for (const double vmmax : {0.6, 0.5, 0.45}) {
    CAPTURE(vmmax);
    const auto off = st4b_run(
        /*sliding=*/false, vmmax, 1e-4, 0.1, EventState::consistent);
    const auto on = st4b_run(
        /*sliding=*/true, vmmax, 1e-4, 0.1, EventState::consistent);
    std::println(
        "| consistent, VMMAX {:.2f} p.u. | off: roots {}, duplicates {} | "
        "on: roots {}, duplicates {} |",
        vmmax,
        off.roots,
        off.duplicates,
        on.roots,
        on.duplicates);
    CHECK(off.duplicates == 0);
    CHECK(on.duplicates == 0);
    CHECK(off.roots <= on.roots);
    CHECK(off.violations == 0);
  }
}

TEST_CASE("pi sliding: on by default, no effect without a limit hit")  // NOLINT
{
  // VMMAX 1.0 is never reached: on and off are the same run, bit for bit
  const auto off = st4b_run(/*sliding=*/false, 1.0, 1e-4, 0.1);
  const auto on = st4b_run(/*sliding=*/true, 1.0, 1e-4, 0.1);
  CHECK(BuildOptions {}.pi_sliding);
  CHECK(off.roots == 0);
  CHECK(on.roots == off.roots);
  CHECK(on.steps == off.steps);
  REQUIRE(on.tr.z.size() == off.tr.z.size());
  bool same = true;
  for (std::size_t s = 0; s < on.tr.z.size(); ++s) {
    same = same && on.tr.z[s] == off.tr.z[s];
  }
  CHECK(same);
}
