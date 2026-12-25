// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      test_clamp_held_free.cpp
 * @brief     An output clamp released at its root and held free by the
 *            mode-hold band keeps the free law, y = u, through its limit
 *
 * The excitation-limiter suite, SCRX at position 1 (OEL2C on the
 * OpenIPSL SMIB, VINVMIN = 0 / −0.05, a vref step): the 'inv' limiter
 * left VINVMIN at its root, the restart's re-initialisation put u back
 * below it by 1.4e-12 (seen in a debugger), and `update` kept the
 * free mode inside the band, as it should.  But the free output clipped
 * at the limit: a kink at u = VINVMIN inside the mode, exactly where the
 * state sat, so the corrector saw y flat and then y = u (contraction
 * ratio 25 at every step size): "bdf: step size 2.989e-13 below h_min at
 * t = 0.558819, worst 'OEL.inv'".  With --mode-hold 0 the release was
 * undone instead (a duplicate crossing 2.6e-8 s later) and the run went
 * on.  Now a free mode held beyond a limit has the free law out to the
 * band (OutputClamp::held; the block var_clamp likewise), where the
 * root, masked by the same band, switches it.
 */

#include <array>
#include <cmath>
#include <cstddef>
#include <span>
#include <string>
#include <utility>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt_stability/dae_problem.hpp>
#include <gtopt_stability/models/block_diagram_dae.hpp>
#include <gtopt_stability/models/block_graph.hpp>
#include <gtopt_stability/models/control_dae.hpp>
#include <gtopt_stability/models/model_registry.hpp>

#include "error_of.hpp"
#include "jacobian_fd.hpp"
#include "root_hover.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::build_k_all;
using gtopt::stab::test::dense_jacobian;
using gtopt::stab::test::global_root;
using gtopt::stab::test::with_graph_devices;

namespace
{

// u (an algebraic unknown, 0.5 at rest) through a limiter [0, 1] into a
// zero gain: the limiter's modes can be set at will without moving pm
struct Lg
{
  std::string name {};
  Uid generator {unknown_uid};
};

constexpr std::array<SignalDecl, 2> lg_in {{
    {.id = "pref", .endpoint = "init"},
    {.id = "c", .endpoint = "const", .param = "0.5"},
}};
constexpr std::array<SignalDecl, 1> lg_out {{
    {.id = "pm", .endpoint = "machine.pm"},
}};
constexpr std::array<ParamDecl<Lg>, 1> lg_k0 {{{.name = "k", .text = "0"}}};
constexpr std::array<BlockDecl<Lg>, 4> lg_blocks {{
    {.id = "u", .kernel = Kernel::sum, .state = "u", .signs = "+"},
    {.id = "lim",
     .kernel = Kernel::limiter,
     .limit = LimitKind::output,
     .lim_min = {.text = "=0", .value = [](const Lg&) { return 0.0; }},
     .lim_max = {.text = "=1", .value = [](const Lg&) { return 1.0; }},
     .state = "y"},
    {.id = "k0", .kernel = Kernel::gain, .params = lg_k0},
    {.id = "o", .kernel = Kernel::sum, .state = "pm", .signs = "++"},
}};
constexpr std::array<EdgeDecl, 6> lg_edges {{
    {.from = "c", .to = "u.in"},
    {.from = "u.out", .to = "lim.in"},
    {.from = "lim.out", .to = "k0.in"},
    {.from = "pref", .to = "o.in"},
    {.from = "k0.out", .to = "o.in2"},
    {.from = "o.out", .to = "pm"},
}};
constexpr GraphDecl<Lg> lg_graph {.model = "klim",
                                  .inputs = lg_in,
                                  .outputs = lg_out,
                                  .blocks = lg_blocks,
                                  .edges = lg_edges};
static_assert(graph_ok(lg_graph));

}  // namespace

TEST_CASE("OutputClamp: the free mode held beyond a limit")  // NOLINT
{
  constexpr double band = 1e-7;
  SUBCASE("released at min, the restart back below it by roundoff")
  {
    OutputClamp c {.vmin = 0.0, .vmax = 99.0, .mode = -1};
    CHECK(c.on_root(1));  // the release root
    CHECK(c.mode == 0);
    CHECK(c.held == 0.0);
    const double u = -1.4e-12;  // SCRX pos 1, t = 0.545694 s
    CHECK_FALSE(c.update(u, band));  // the decision stands
    CHECK(c.mode == 0);
    CHECK(c.held == band);
    // the free law, smooth through the limit: no kink inside the mode
    for (const double v : {-5e-8, -1.4e-12, 0.0, 1.4e-12, 5e-8}) {
      CAPTURE(v);
      CHECK(c.out(v) == v);
      CHECK(c.passes(v));
    }
    // beyond the band (a re-entry the roots stepped over): the band edge
    CHECK(c.out(-2e-7) == -band);
    CHECK_FALSE(c.passes(-2e-7));
    // the root that enters the limit clears it
    CHECK(c.on_root(1));
    CHECK(c.mode == -1);
    CHECK(c.held == 0.0);
    CHECK(c.out(-1.4e-12) == 0.0);
  }
  SUBCASE("released at max, and back inside")
  {
    OutputClamp c {.vmin = -1.0, .vmax = 1.0, .mode = 1};
    CHECK(c.on_root(0));
    CHECK_FALSE(c.update(1.0 + 3e-11, band));
    CHECK(c.held == band);
    CHECK(c.out(1.0 + 3e-11) == 1.0 + 3e-11);
    CHECK(c.passes(1.0 + 3e-11));
    // u back inside at the next restart: free clips at the limits again
    CHECK_FALSE(c.update(0.5, band));
    CHECK(c.held == 0.0);
    CHECK(c.out(1.0 + 3e-11) == 1.0);
    CHECK_FALSE(c.passes(1.0 + 3e-11));
  }
  SUBCASE("band 0: re-derived from the sign, nothing held (as before)")
  {
    OutputClamp c {.vmin = 0.0, .vmax = 99.0, .mode = -1};
    CHECK(c.on_root(1));
    CHECK(c.update(-1.4e-12, 0.0));
    CHECK(c.mode == -1);
    CHECK(c.held == 0.0);
    OutputClamp f {.vmin = 0.0, .vmax = 99.0};
    CHECK_FALSE(f.update(0.5, 0.0));
    CHECK(f.held == 0.0);
    CHECK(f.out(-1e-12) == 0.0);  // a crossing stepped over: clipped
  }
}

TEST_CASE(
    "Block graph limiter: the release under mode_hold keeps y = u")  // NOLINT
{
  auto sim = build_k_all(
      with_graph_devices(std::vector<std::pair<const GraphDecl<Lg>*, Lg>> {
          {&lg_graph, Lg {.name = "l6", .generator = 6}},
      }));
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  auto& pb = (*sim)->problem();
  const BlockDiagramDae* dev = nullptr;
  for (const auto& d : pb.devices()) {
    if (d->name() == "l6") {
      dev = dynamic_cast<const BlockDiagramDae*>(d.get());
    }
  }
  REQUIRE(dev != nullptr);
  const int iu = (*sim)->var_index("l6.u");
  const int iy = (*sim)->var_index("l6.y");
  REQUIRE(iu >= 0);
  REQUIRE(iy >= 0);
  const auto u_at = static_cast<std::size_t>(iu);
  const auto y_at = static_cast<std::size_t>(iy);
  const int k_min = global_root(pb, dev, 1);  // the limiter's min root
  REQUIRE(k_min >= 0);
  std::vector<double> z((*sim)->initial_state().begin(),
                        (*sim)->initial_state().end());
  std::vector<double> phi(z.size());
  const auto y_row = [&](double u, double y)
  {
    z[u_at] = u;
    z[y_at] = y;
    pb.phi(0.0, z, phi);
    return phi[y_at];
  };
  const auto dy_du = [&]
  {
    const auto jac = dense_jacobian(pb, z, 0.0);
    return jac.val[(y_at * jac.n) + u_at];
  };

  // clamped at VINVMIN = 0, decided without a band
  z[u_at] = -0.5;
  (void)pb.update_modes(0.0, z);
  CHECK(y_row(-0.5, 0.0) == 0.0);  // y = vmin
  // the run's bands, then the release root and its restart, which put u
  // back below the limit by roundoff
  pb.set_mode_hold_tol(1e-7);
  CHECK(pb.on_root(RootIdx {k_min}, 0.0, z));
  z[u_at] = -1.4e-12;
  (void)pb.update_modes(0.0, z);
  // free and held: y = u on both sides of the limit, with its derivative
  for (const double u : {-5e-8, -1.4e-12, 0.0, 1.4e-12, 5e-8}) {
    CAPTURE(u);
    CHECK(y_row(u, u) == 0.0);
    CHECK(dy_du() == -1.0);
    // inside the band of the held free mode: no limit violation
    CHECK(dev->limit_overshoot(z) == 0.0);
  }
  // beyond the band: held at its edge, the root's business
  CHECK(y_row(-1e-6, -1e-7) == 0.0);
  CHECK(dy_du() == 0.0);
  // band 0 (--mode-hold 0): re-derived, clamped again (as before)
  pb.set_mode_hold_tol(0.0);
  z[u_at] = -1.4e-12;
  (void)pb.update_modes(0.0, z);
  CHECK(y_row(-1.4e-12, 0.0) == 0.0);
  CHECK(dy_du() == 0.0);
}
