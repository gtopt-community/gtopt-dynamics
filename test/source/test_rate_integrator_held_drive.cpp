// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      test_rate_integrator_held_drive.cpp
 * @brief     rate_integrator: the position limiter sees the rate the row
 *            integrates, the rate clamp's held band included
 *
 * T x' = clip(k·in, rmin, rmax) with x in [vmin, vmax].  The rate clamp
 * is an OutputClamp: free and held beyond a rate limit by the mode-hold
 * band, the row integrates the free rate out to the band (OutputClamp::
 * held).  The non-windup position limiter took its drive from
 * std::clamp(rate, rmin, rmax) instead: a held rate beyond rmax = 0 was
 * drive 0 at the limiter, which then never entered vmax while the row
 * pushed x through it.  Now the drive is the clamp's output in the
 * roots, on_root and update alike; band 0 (nothing held, the mode
 * re-derived from the sign) gives the drive of before bit for bit.
 */

#include <array>
#include <cstddef>
#include <span>
#include <string>
#include <utility>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt_stability/dae_problem.hpp>
#include <gtopt_stability/models/block_diagram_dae.hpp>
#include <gtopt_stability/models/block_graph.hpp>
#include <gtopt_stability/models/model_registry.hpp>

#include "error_of.hpp"
#include "jacobian_fd.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::build_k_all;
using gtopt::stab::test::with_graph_devices;

namespace
{

// u (an algebraic unknown, 0 at rest) into a rate_integrator k = 1,
// rate in [−1, 0] (closing only), position in [0, 1], x = 0.5 at rest;
// it reaches pm only through a zero gain
struct Ri
{
  std::string name {};
  Uid generator {unknown_uid};
};

constexpr std::array<SignalDecl, 2> ri_in {{
    {.id = "pref", .endpoint = "init"},
    {.id = "zero", .endpoint = "const", .param = "0"},
}};
constexpr std::array<SignalDecl, 1> ri_out {{
    {.id = "pm", .endpoint = "machine.pm"},
}};
constexpr std::array<ParamDecl<Ri>, 3> ri_par {{
    {.name = "k", .text = "1"},
    {.name = "rmin", .text = "-1"},
    {.name = "rmax", .text = "0"},
}};
constexpr std::array<ParamDecl<Ri>, 1> ri_k0 {{{.name = "k", .text = "0"}}};
constexpr ParamDecl<Ri> ri_x0 {.text = "0.5"};
constexpr std::array<BlockDecl<Ri>, 4> ri_blocks {{
    {.id = "u", .kernel = Kernel::sum, .state = "u", .signs = "+"},
    {.id = "ri",
     .kernel = Kernel::rate_integrator,
     .params = ri_par,
     .limit = LimitKind::nonwindup,
     .lim_min = {.text = "=0", .value = [](const Ri&) { return 0.0; }},
     .lim_max = {.text = "=1", .value = [](const Ri&) { return 1.0; }},
     .state = "x",
     .init_state = ri_x0},
    {.id = "k0", .kernel = Kernel::gain, .params = ri_k0},
    {.id = "o", .kernel = Kernel::sum, .state = "pm", .signs = "++"},
}};
constexpr std::array<EdgeDecl, 6> ri_edges {{
    {.from = "zero", .to = "u.in"},
    {.from = "u.out", .to = "ri.in"},
    {.from = "ri.out", .to = "k0.in"},
    {.from = "pref", .to = "o.in"},
    {.from = "k0.out", .to = "o.in2"},
    {.from = "o.out", .to = "pm"},
}};
constexpr GraphDecl<Ri> ri_graph {.model = "krih",
                                  .inputs = ri_in,
                                  .outputs = ri_out,
                                  .blocks = ri_blocks,
                                  .edges = ri_edges};
static_assert(graph_ok(ri_graph));

}  // namespace

TEST_CASE(
    "rate_integrator: the position limiter's drive is the held rate")  // NOLINT
{
  auto sim = build_k_all(
      with_graph_devices(std::vector<std::pair<const GraphDecl<Ri>*, Ri>> {
          {&ri_graph, Ri {.name = "r6", .generator = 6}},
      }));
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  auto& pb = (*sim)->problem();
  const auto col = [&](const char* name)
  {
    const int i = (*sim)->var_index(name);
    REQUIRE_MESSAGE(i >= 0, name);
    return static_cast<std::size_t>(i);
  };
  const auto u_at = col("r6.u");
  const auto x_at = col("r6.x");
  std::vector<double> z((*sim)->initial_state().begin(),
                        (*sim)->initial_state().end());
  std::vector<double> phi(z.size());
  // the rate k·u beyond rmax = 0 by roundoff, x at its upper limit
  constexpr double rate = 1e-12;
  z[x_at] = 1.0;
  z[u_at] = rate;
  const auto x_row = [&]
  {
    pb.phi(0.0, z, phi);
    return phi[x_at];
  };

  SUBCASE("band > 0: the held rate drives x into vmax")
  {
    pb.set_mode_hold_tol(1e-7);
    (void)pb.update_modes(0.0, z);
    // the rate clamp stays free and held (its row would integrate
    // +1e-12), the drive is that rate: the position limiter enters vmax
    // and x' = 0
    CHECK(x_row() == 0.0);
  }
  SUBCASE("band 0: the rate clamped at rmax = 0, x free (as before)")
  {
    pb.set_mode_hold_tol(0.0);
    (void)pb.update_modes(0.0, z);
    // the rate clamp at rmax: x' = 0 from the rate, the limiter free
    CHECK(x_row() == 0.0);
    // u back inside the rate limits: the free position integrates it
    z[u_at] = -0.25;
    (void)pb.update_modes(0.0, z);
    CHECK(x_row() == doctest::Approx(0.25));
  }
}
