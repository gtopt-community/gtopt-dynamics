// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      test_pivl_held_free.cpp
 * @brief     pi_vl and pi: a free mode the mode-hold band keeps beyond a
 *            limit follows the free law, out = kp·in + x, through it
 *
 * The pattern of 'OEL.inv' (test_clamp_held_free.cpp) in the PI with
 * signal limits: `update` keeps the free clamp mode while v = kp·in + x
 * is within the band beyond a limit (bk_clamp_mode_held), but gen_out
 * clipped a free v beyond a limit: a kink at the limit inside the mode,
 * the corrector saw out flat on one side and out = v on the other.  Now
 * the free law holds out to the band (m_clamp_[b].held), where the
 * root, masked by the same band, switches the mode; beyond the band
 * (a crossing the roots stepped over) the output sits at the band edge.
 * Band 0 (--mode-hold 0): nothing held, the output of before bit for
 * bit.  The pi (OutputClamp) reports its limit overshoot within the
 * same band.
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
#include "test_helpers.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::build_k_all;
using gtopt::stab::test::dense_jacobian;
using gtopt::stab::test::with_graph_devices;

namespace
{

// u (an algebraic unknown, 0 at rest) into a pi_vl with limits [0, 1] as
// signals and a pi with limits [0, 1], both kp = ki = 1, x = 0.5 at rest
// (v = 0.5, free); both outputs reach pm only through a zero gain
struct Pv
{
  std::string name {};
  Uid generator {unknown_uid};
};

constexpr std::array<SignalDecl, 3> pv_in {{
    {.id = "pref", .endpoint = "init"},
    {.id = "zero", .endpoint = "const", .param = "0"},
    {.id = "one", .endpoint = "const", .param = "1"},
}};
constexpr std::array<SignalDecl, 1> pv_out {{
    {.id = "pm", .endpoint = "machine.pm"},
}};
constexpr std::array<ParamDecl<Pv>, 5> pv_pivl {{
    {.name = "kp", .text = "1"},
    {.name = "ki", .text = "1"},
    {.name = "thr", .text = "0.5"},
    {.name = "t_track", .text = "0"},
    {.name = "exit_hyst", .text = "0"},
}};
constexpr std::array<ParamDecl<Pv>, 2> pv_pi {{
    {.name = "kp", .text = "1"},
    {.name = "ki", .text = "1"},
}};
constexpr std::array<ParamDecl<Pv>, 1> pv_k0 {{{.name = "k", .text = "0"}}};
constexpr ParamDecl<Pv> pv_x0 {.text = "0.5"};
constexpr std::array<BlockDecl<Pv>, 8> pv_blocks {{
    {.id = "u", .kernel = Kernel::sum, .state = "u", .signs = "+"},
    {.id = "k",
     .kernel = Kernel::pi_vl,
     .params = pv_pivl,
     .state = "x",
     .init_state = pv_x0},
    {.id = "ko", .kernel = Kernel::sum, .state = "out", .signs = "+"},
    {.id = "p",
     .kernel = Kernel::pi,
     .params = pv_pi,
     .limit = LimitKind::nonwindup,
     .lim_min = {.text = "=0", .value = [](const Pv&) { return 0.0; }},
     .lim_max = {.text = "=1", .value = [](const Pv&) { return 1.0; }},
     .state = "xp",
     .init_state = pv_x0},
    {.id = "po", .kernel = Kernel::sum, .state = "pout", .signs = "+"},
    {.id = "s", .kernel = Kernel::sum, .signs = "++"},
    {.id = "k0", .kernel = Kernel::gain, .params = pv_k0},
    {.id = "o", .kernel = Kernel::sum, .state = "pm", .signs = "++"},
}};
constexpr std::array<EdgeDecl, 14> pv_edges {{
    {.from = "zero", .to = "u.in"},
    {.from = "u.out", .to = "k.in"},
    {.from = "zero", .to = "k.in2"},
    {.from = "one", .to = "k.in3"},
    {.from = "zero", .to = "k.in4"},
    {.from = "k.out", .to = "ko.in"},
    {.from = "u.out", .to = "p.in"},
    {.from = "p.out", .to = "po.in"},
    {.from = "ko.out", .to = "s.in"},
    {.from = "po.out", .to = "s.in2"},
    {.from = "s.out", .to = "k0.in"},
    {.from = "pref", .to = "o.in"},
    {.from = "k0.out", .to = "o.in2"},
    {.from = "o.out", .to = "pm"},
}};
constexpr GraphDecl<Pv> pv_graph {.model = "kpvh",
                                  .inputs = pv_in,
                                  .outputs = pv_out,
                                  .blocks = pv_blocks,
                                  .edges = pv_edges};
static_assert(graph_ok(pv_graph));

}  // namespace

TEST_CASE("pi_vl / pi: the free mode held beyond a limit")  // NOLINT
{
  constexpr double band = 1e-7;
  auto sim = build_k_all(
      with_graph_devices(std::vector<std::pair<const GraphDecl<Pv>*, Pv>> {
          {&pv_graph, Pv {.name = "v6", .generator = 6}},
      }));
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  auto& pb = (*sim)->problem();
  const BlockDiagramDae* dev = nullptr;
  for (const auto& d : pb.devices()) {
    if (d->name() == "v6") {
      dev = dynamic_cast<const BlockDiagramDae*>(d.get());
    }
  }
  REQUIRE(dev != nullptr);
  const auto col = [&](const char* name)
  {
    const int i = (*sim)->var_index(name);
    REQUIRE_MESSAGE(i >= 0, name);
    return static_cast<std::size_t>(i);
  };
  const auto u_at = col("v6.u");
  const auto x_at = col("v6.x");
  const auto xp_at = col("v6.xp");
  const auto out_at = col("v6.out");
  const auto pout_at = col("v6.pout");
  std::vector<double> z((*sim)->initial_state().begin(),
                        (*sim)->initial_state().end());
  std::vector<double> phi(z.size());
  // the integrators at 0: v = kp·u = u exactly
  z[x_at] = 0.0;
  z[xp_at] = 0.0;
  // the residual of out = pi_vl(u) and of pout = pi(u) at a trial value
  const auto row = [&](std::size_t at, double u, double y)
  {
    z[u_at] = u;
    z[at] = y;
    pb.phi(0.0, z, phi);
    return phi[at];
  };
  const auto d_du = [&](std::size_t at)
  {
    const auto jac = dense_jacobian(pb, z, 0.0);
    return jac.val[(at * jac.n) + u_at];
  };

  SUBCASE("band 0: a free v beyond a limit clips (as before)")
  {
    z[u_at] = -1.4e-12;
    // no update: the crossing stepped over, the output at the limit
    CHECK(row(out_at, -1.4e-12, 0.0) == 0.0);
    CHECK(d_du(out_at) == 0.0);
    // the restart re-derives the mode: clamped
    (void)pb.update_modes(0.0, z);
    CHECK(row(out_at, -1.4e-12, 0.0) == 0.0);
    CHECK(d_du(out_at) == 0.0);
    CHECK(row(pout_at, -1.4e-12, 0.0) == 0.0);
    CHECK(d_du(pout_at) == 0.0);
  }
  SUBCASE("band > 0: free and held, the free law through the limit")
  {
    pb.set_mode_hold_tol(band);
    // free at rest, then a restart with v below the limit by roundoff
    z[u_at] = -1.4e-12;
    (void)pb.update_modes(0.0, z);
    for (const double u : {-5e-8, -1.4e-12, 0.0, 1.4e-12, 5e-8}) {
      CAPTURE(u);
      // pi_vl: out = v on both sides of the limit, with its derivative
      CHECK(row(out_at, u, u) == 0.0);
      CHECK(d_du(out_at) == -1.0);
      // pi (OutputClamp::held): likewise
      CHECK(row(pout_at, u, u) == 0.0);
      CHECK(d_du(pout_at) == -1.0);
      // inside the band of the held free mode: no limit violation
      CHECK(dev->limit_overshoot(z) == 0.0);
    }
    // beyond the band (a crossing the roots stepped over): its edge
    CHECK(row(out_at, -1e-6, -band) == 0.0);
    CHECK(d_du(out_at) == 0.0);
    CHECK(row(pout_at, -1e-6, -band) == 0.0);
    CHECK(d_du(pout_at) == 0.0);
    // the same at the upper limit
    z[u_at] = 1.0 + 3e-11;
    (void)pb.update_modes(0.0, z);
    CHECK(row(out_at, 1.0 + 3e-11, 1.0 + 3e-11) == 0.0);
    CHECK(d_du(out_at) == -1.0);
    // v back inside at the next restart: nothing held, clips again
    z[u_at] = 0.5;
    (void)pb.update_modes(0.0, z);
    CHECK(row(out_at, 1.0 + 3e-11, 1.0) == 0.0);
    CHECK(d_du(out_at) == 0.0);
    // v beyond the band at a restart: the mode switches, clamped at lo
    z[u_at] = -0.5;
    (void)pb.update_modes(0.0, z);
    CHECK(row(out_at, -1.4e-12, 0.0) == 0.0);
    CHECK(d_du(out_at) == 0.0);
  }
}
