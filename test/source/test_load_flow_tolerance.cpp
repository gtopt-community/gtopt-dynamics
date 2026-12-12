// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * Load-flow tolerance (LoadFlowOptions): the 1e-12 target, the 1e-10
 * fallback with a build warning that states the mismatch reached, and
 * the error when neither is met.
 */
#include <algorithm>
#include <array>
#include <string>
#include <utility>

#include <doctest/doctest.h>
#include <gtopt_stability/simulation.hpp>

#include "error_of.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::load_case;

namespace
{

[[nodiscard]] bool has_lf_warning(const Simulation& sim)
{
  return std::ranges::any_of(sim.warnings(),
                             [](const std::string& w)
                             { return w.starts_with("load flow: tolerance"); });
}

}  // namespace

TEST_CASE("load flow: the 1e-12 target is met on IEEE 39")  // NOLINT
{
  const auto c = load_case("pf2gtopt_ieee39/IEEE_39.net.json",
                           "ieee39_ufls/ieee39_ufls.dyn.json");
  const LoadFlowOptions o;
  CHECK(o.tolerance == doctest::Approx(1e-12));
  CHECK(o.fallback_tolerance == doctest::Approx(1e-10));
  const auto lf = solve_load_flow(c.net, o);
  REQUIRE_MESSAGE(lf.has_value(), gtopt::stab::test::error_of(lf));
  CHECK(lf->tolerance == doctest::Approx(1e-12));
  CHECK_FALSE(lf->used_fallback(o));
  CHECK(lf->mismatch < 1e-10);
  auto sim = Simulation::build(c.net, c.dyn);
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  CHECK_FALSE(has_lf_warning(**sim));
}

TEST_CASE(
    "load flow: an unreachable target falls back with a warning")  // NOLINT
{
  const auto c = load_case("pf2gtopt_ieee39/IEEE_39.net.json",
                           "ieee39_ufls/ieee39_ufls.dyn.json");
  const LoadFlowOptions o {.tolerance = 1e-30, .fallback_tolerance = 1e-10};
  const auto lf = solve_load_flow(c.net, o);
  REQUIRE_MESSAGE(lf.has_value(), gtopt::stab::test::error_of(lf));
  CHECK(lf->tolerance == doctest::Approx(1e-10));
  CHECK(lf->used_fallback(o));
  CHECK(lf->mismatch < 1e-8);

  BuildOptions bo;
  bo.load_flow = o;
  auto sim = Simulation::build(c.net, c.dyn, bo);
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  REQUIRE(has_lf_warning(**sim));
  const auto it = std::ranges::find_if((*sim)->warnings(),
                                       [](const std::string& w)
                                       { return w.starts_with("load flow"); });
  CHECK(it->contains("mismatch"));
  CHECK(it->contains("1e-30"));

  // neither the target nor the fallback: an error, never a loose point
  const auto bad = solve_load_flow(
      c.net, LoadFlowOptions {.tolerance = 1e-30, .fallback_tolerance = 1e-30});
  CHECK_FALSE(bad.has_value());
}

namespace
{

/// Same point, bit for bit (V by bus, generation by unit).
[[nodiscard]] bool same_point(const LoadFlowPoint& a, const LoadFlowPoint& b)
{
  return a.v == b.v && a.s_gen == b.s_gen && a.slacks == b.slacks
      && a.tolerance == b.tolerance && a.mismatch == b.mismatch
      && a.iterations == b.iterations && a.starts == b.starts;
}

}  // namespace

TEST_CASE("load flow: fallback mode names")  // NOLINT
{
  CHECK(parse_lf_fallback_mode("stall") == LfFallbackMode::stall);
  CHECK(parse_lf_fallback_mode("exhaust") == LfFallbackMode::exhaust);
  CHECK_FALSE(parse_lf_fallback_mode("Stall").has_value());
  CHECK_FALSE(parse_lf_fallback_mode("").has_value());
  CHECK(LoadFlowOptions {}.fallback_mode == LfFallbackMode::stall);
  CHECK(lf_start_name(LfStart::given) == "given");
  CHECK(lf_start_name(LfStart::flat) == "flat");
  CHECK(lf_start_name(LfStart::shifted) == "shifted");
  CHECK(lf_start_name(LfStart::dc) == "dc");
}

TEST_CASE(
    "load flow: a target met is the same under stall and exhaust")  // NOLINT
{
  // the stall probe follows the same Newton iterates up to the target:
  // the point is bit-identical, only the solve count differs
  for (const auto& [net, dyn] :
       {
           std::pair {"pf2gtopt_ieee39/IEEE_39.net.json",
                      "ieee39_ufls/ieee39_ufls.dyn.json"},
           std::pair {"kundur_k2a/k2a.json", "kundur_k2a/k2a.dyn.json"},
       })
  {
    CAPTURE(net);
    const auto c = load_case(net, dyn);
    const auto stall = solve_load_flow(c.net, LoadFlowOptions {});
    const auto exhaust = solve_load_flow(
        c.net, LoadFlowOptions {.fallback_mode = LfFallbackMode::exhaust});
    REQUIRE((stall.has_value() && exhaust.has_value()));
    CHECK(stall->tolerance == doctest::Approx(1e-12));
    CHECK(same_point(*stall, *exhaust));
    CHECK(stall->start == exhaust->start);
  }
}

TEST_CASE("load flow: a stalled target accepts the fallback")  // NOLINT
{
  // IEEE 39 with an unreachable target (1e-30) and WECC 240 at the
  // default 1e-12 (round-off keeps it above): both modes end on the
  // first start at the fallback, so the point is the same; stall
  // spends far fewer Newton iterations (no full-cap target runs)
  const auto ieee39 = load_case("pf2gtopt_ieee39/IEEE_39.net.json",
                                "ieee39_ufls/ieee39_ufls.dyn.json");
  const auto wecc240 = load_case("psid_wecc240/wecc240.net.json",
                                 "psid_wecc240/wecc240_ufls.dyn.json");
  const std::array cases {
      std::pair {&ieee39, 1e-30},
      std::pair {&wecc240, 1e-12},
  };
  for (const auto& [c, target] : cases) {
    CAPTURE(target);
    const LoadFlowOptions stall_o {.tolerance = target};
    const LoadFlowOptions exhaust_o {
        .tolerance = target,
        .fallback_mode = LfFallbackMode::exhaust,
    };
    const auto stall = solve_load_flow(c->net, stall_o);
    const auto exhaust = solve_load_flow(c->net, exhaust_o);
    REQUIRE_MESSAGE(stall.has_value(), gtopt::stab::test::error_of(stall));
    REQUIRE_MESSAGE(exhaust.has_value(), gtopt::stab::test::error_of(exhaust));
    CHECK(stall->used_fallback(stall_o));
    CHECK(exhaust->used_fallback(exhaust_o));
    REQUIRE(stall->starts == exhaust->starts);
    CHECK(same_point(*stall, *exhaust));
    CHECK(stall->total_iterations < exhaust->total_iterations);
    MESSAGE("LF_STALL solves ",
            stall->solves,
            " / ",
            exhaust->solves,
            ", Newton iterations ",
            stall->total_iterations,
            " / ",
            exhaust->total_iterations,
            " (stall / exhaust)");
  }
}

TEST_CASE("LoadFlowWorkspace: reused solves match a fresh one")  // NOLINT
{
  // the same workspace over points of one structure, a structure change
  // (a line out: other islands / branches) and back: every solve is the
  // fresh solve_load_flow bit for bit
  auto c = load_case("pf2gtopt_ieee39/IEEE_39.net.json",
                     "ieee39_ufls/ieee39_ufls.dyn.json");
  LoadFlowWorkspace ws;
  LoadFlowPoint out;
  for (const LfFallbackMode mode :
       {LfFallbackMode::stall, LfFallbackMode::exhaust})
  {
    const LoadFlowOptions o {.fallback_mode = mode};
    for (const double k : {1.0, 0.98, 1.02, 1.0}) {
      CAPTURE(k);
      auto nc = c.net;
      for (auto& d : nc.demand_array) {
        d.p *= k;
        d.q *= k;
      }
      for (const bool line_out : {false, true, false}) {
        CAPTURE(line_out);
        nc.line_array.front().active = !line_out;  // a meshed line
        const auto fresh = solve_load_flow(nc, o);
        REQUIRE_MESSAGE(fresh.has_value(), gtopt::stab::test::error_of(fresh));
        REQUIRE(ws.solve(nc, o, out).has_value());
        CHECK(same_point(out, *fresh));
        CHECK(out.solves == fresh->solves);
      }
    }
  }
}
