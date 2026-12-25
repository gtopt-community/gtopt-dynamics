// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      test_pi_chatter.cpp
 * @brief     A pi limiter that would chatter for ever: it slides
 *            (BuildOptions::pi_sliding), and without sliding the run ends
 *            as "not evaluated" at its work limit
 *
 * The input decays, u = e^(-t/T) with T = 1 s, into a pi with kp = 1,
 * ki = 5 1/s, x(0) = 0.5 and the limit 1.  It starts held (v = 1.5) and v
 * reaches the limit at u = 1/2, t = ln 2.  From there on the held side
 * moves v inside (v' = -u/T) and the free side back out
 * (v' = (ki - 1/T)·u = 4u > 0) until the end: IEEE 421.5 §E.7 read
 * literally switches at every step.  The motion on the limit is
 * out = 1, x = 1 - u.
 */
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt_stability/models/block_diagram_dae.hpp>
#include <gtopt_stability/models/block_graph.hpp>
#include <gtopt_stability/models/model_registry.hpp>

#include "error_of.hpp"
#include "jacobian_fd.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::build_k_all;
using gtopt::stab::test::with_graph_devices;

namespace
{

struct Ch
{
  std::string name {};
  Uid generator {unknown_uid};
};

constexpr std::array<SignalDecl, 1> ch_in {{
    {.id = "pref", .endpoint = "init"},
}};
constexpr std::array<SignalDecl, 1> ch_out {{
    {.id = "pm", .endpoint = "machine.pm"},
}};
constexpr std::array<ParamDecl<Ch>, 1> ch_int {{{.name = "k", .text = "1"}}};
constexpr std::array<ParamDecl<Ch>, 2> ch_pi {{
    {.name = "kp", .text = "1"},
    {.name = "ki", .text = "5"},
}};
constexpr std::array<ParamDecl<Ch>, 1> ch_k0 {{{.name = "k", .text = "0"}}};
constexpr ParamDecl<Ch> ch_u0 {.text = "1"};
constexpr ParamDecl<Ch> ch_x0 {.text = "0.5"};
constexpr std::array<BlockDecl<Ch>, 6> ch_blocks {{
    {.id = "n", .kernel = Kernel::sum, .signs = "-"},  // u' = -u
    {.id = "u",
     .kernel = Kernel::integrator,
     .params = ch_int,
     .state = "u",
     .init_state = ch_u0},
    {.id = "p",
     .kernel = Kernel::pi,
     .params = ch_pi,
     .limit = LimitKind::nonwindup,
     .lim_min = {.text = "=0", .value = [](const Ch&) { return 0.0; }},
     .lim_max = {.text = "=1", .value = [](const Ch&) { return 1.0; }},
     .state = "x",
     .init_state = ch_x0},
    {.id = "po", .kernel = Kernel::sum, .state = "out", .signs = "+"},
    {.id = "k0", .kernel = Kernel::gain, .params = ch_k0},
    {.id = "o", .kernel = Kernel::sum, .state = "pm", .signs = "++"},
}};
constexpr std::array<EdgeDecl, 8> ch_edges {{
    {.from = "u.out", .to = "n.in"},
    {.from = "n.out", .to = "u.in"},
    {.from = "u.out", .to = "p.in"},
    {.from = "p.out", .to = "po.in"},
    {.from = "po.out", .to = "k0.in"},
    {.from = "pref", .to = "o.in"},
    {.from = "k0.out", .to = "o.in2"},
    {.from = "o.out", .to = "pm"},
}};
constexpr GraphDecl<Ch> ch_graph {.model = "kchat",
                                  .inputs = ch_in,
                                  .outputs = ch_out,
                                  .blocks = ch_blocks,
                                  .edges = ch_edges};
static_assert(graph_ok(ch_graph));

BuildOptions chatter_case()
{
  return with_graph_devices(std::vector<std::pair<const GraphDecl<Ch>*, Ch>> {
      {&ch_graph, Ch {.name = "c6", .generator = 6}},
  });
}

SimulationOptions chatter_run()
{
  SimulationOptions opts;
  opts.t_end = 3.0;
  opts.output_dt = 0.01;
  return opts;
}

}  // namespace

TEST_CASE("pi chatter: the default slides on the limit")  // NOLINT
{
  auto sim = build_k_all(chatter_case());
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  Trajectory tr;
  const auto rep = (*sim)->run(chatter_run(), tr);
  REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
  CHECK_FALSE((*sim)->last_work_limit().has_value());
  CHECK(rep->stats.roots < 10);
  const auto u = tr.series("c6.u");
  const auto x = tr.series("c6.x");
  const auto out = tr.series("c6.out");
  double err_u = 0.0;
  double err_x = 0.0;
  double err_out = 0.0;
  for (std::size_t s = 0; s < tr.t.size(); ++s) {
    const double ue = std::exp(-tr.t[s]);
    err_u = std::max(err_u, std::abs(u[s] - ue));
    err_out = std::max(err_out, std::abs(out[s] - 1.0));
    err_x = std::max(err_x, std::abs(x[s] - std::max(0.5, 1.0 - ue)));
  }
  MESSAGE("roots ",
          rep->stats.roots,
          ", steps ",
          rep->stats.steps,
          ", errors u ",
          err_u,
          ", x ",
          err_x,
          ", out ",
          err_out);
  CHECK(err_u < 1e-2);
  CHECK(err_x < 1e-2);
  CHECK(err_out < 1e-3);
}

TEST_CASE("pi chatter: without sliding the run is not evaluated")  // NOLINT
{
  auto bo = chatter_case();
  bo.pi_sliding = false;
  auto sim = build_k_all(bo);
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  Trajectory tr;
  const auto rep = (*sim)->run(chatter_run(), tr);
  REQUIRE_FALSE(rep.has_value());
  CHECK(rep.error().contains(k_not_evaluated));
  // neither a collapse nor a verdict: its own status, with the device
  CHECK_FALSE((*sim)->last_collapse().has_value());
  REQUIRE((*sim)->last_work_limit().has_value());
  const auto hit = (*sim)->last_work_limit().value_or(WorkLimitHit {});
  CHECK(hit.kind == WorkKind::root_repeats);
  CHECK(hit.device == "c6");
  CHECK(hit.t > 0.69);
  CHECK(hit.t < 1.0);
  MESSAGE(hit.message());
  // the next run of the same simulation starts clean
  REQUIRE((**sim).reset().has_value());
  auto o = chatter_run();
  o.t_end = 0.5;  // before the chatter
  const auto again = (*sim)->run(o, tr);
  CHECK_MESSAGE(again.has_value(), gtopt::stab::test::error_of(again));
  CHECK_FALSE((*sim)->last_work_limit().has_value());
}
