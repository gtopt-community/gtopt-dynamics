// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * Backward-initialisation rules for ports that lead to an init input but
 * are not the init path (block_kernels.cpp, gen_init_backward):
 *  - R1: a select_switch whose control does not lead to an init input
 *    (a const flag or a measurement) follows the port it selects at
 *    t = 0; the other port is initialised forward once the init inputs
 *    are solved;
 *  - R2: the limit ports of var_clamp and pi_vl (and pi_vl's freeze) are
 *    never the init path; when they lead to an init input they are
 *    initialised forward at the end, and the block's initial output is
 *    then checked against them (an init error naming the block).
 * Each: the closed-form steady state, a zero residual for every state,
 * the FD Jacobian, and no Newton fallback.
 */
#include <array>
#include <cmath>
#include <expected>
#include <memory>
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

using namespace gtopt::stab;
using gtopt::stab::test::build_k_all;
using gtopt::stab::test::check_case;
using gtopt::stab::test::with_graph_devices;

namespace
{

struct Ri
{
  std::string name {};
  Uid generator {unknown_uid};
  double flag {1.0};  ///< switch control (const) or threshold on Vt
  double khi {2.0};  ///< upper limit = khi·pref
};

constexpr std::array<FieldDecl<Ri>, 2> ri_fields {{
    {.name = "flag", .get = [](const Ri& p) { return p.flag; }},
    {.name = "khi", .get = [](const Ri& p) { return p.khi; }},
}};
constexpr std::array<SignalDecl, 1> pm_out {{
    {.id = "pm", .endpoint = "machine.pm"},
}};
constexpr std::array<ParamDecl<Ri>, 2> lag_a {{
    {.name = "k", .text = "2"},
    {.name = "t", .text = "0.2"},
}};
constexpr std::array<ParamDecl<Ri>, 2> lag_b {{
    {.name = "k", .text = "3"},
    {.name = "t", .text = "0.3"},
}};
constexpr std::array<ParamDecl<Ri>, 1> thr_half {
    {{.name = "thr", .text = "0.5"}}};
constexpr std::array<ParamDecl<Ri>, 1> thr_flag {
    {{.name = "thr", .text = "flag"}}};

// ---- R1: pm = flag ? lag(2·pref) : lag(3·pref), the flag a const ---------
constexpr std::array<SignalDecl, 2> sw_const_in {{
    {.id = "pref", .endpoint = "init"},
    {.id = "f", .endpoint = "const", .param = "flag"},
}};
constexpr std::array<BlockDecl<Ri>, 4> sw_const_blocks {{
    {.id = "a", .kernel = Kernel::lag, .params = lag_a, .state = "a"},
    {.id = "b", .kernel = Kernel::lag, .params = lag_b, .state = "b"},
    {.id = "sw", .kernel = Kernel::select_switch, .params = thr_half},
    {.id = "o", .kernel = Kernel::sum, .state = "pm", .signs = "+"},
}};
constexpr std::array<EdgeDecl, 7> sw_const_edges {{
    {.from = "pref", .to = "a.in"},
    {.from = "pref", .to = "b.in"},
    {.from = "a.out", .to = "sw.in"},
    {.from = "b.out", .to = "sw.in2"},
    {.from = "f", .to = "sw.in3"},
    {.from = "sw.out", .to = "o.in"},
    {.from = "o.out", .to = "pm"},
}};
constexpr GraphDecl<Ri> sw_const_graph {.model = "ksc",
                                        .fields = ri_fields,
                                        .inputs = sw_const_in,
                                        .outputs = pm_out,
                                        .blocks = sw_const_blocks,
                                        .edges = sw_const_edges};
static_assert(graph_ok(sw_const_graph));

// ---- R1: the same, the control a measurement: Vt > flag selects lag 2·pref
constexpr std::array<SignalDecl, 2> sw_meas_in {{
    {.id = "pref", .endpoint = "init"},
    {.id = "vt", .endpoint = "machine.vt"},
}};
constexpr std::array<BlockDecl<Ri>, 4> sw_meas_blocks {{
    {.id = "a", .kernel = Kernel::lag, .params = lag_a, .state = "a"},
    {.id = "b", .kernel = Kernel::lag, .params = lag_b, .state = "b"},
    {.id = "sw", .kernel = Kernel::select_switch, .params = thr_flag},
    {.id = "o", .kernel = Kernel::sum, .state = "pm", .signs = "+"},
}};
constexpr std::array<EdgeDecl, 7> sw_meas_edges {{
    {.from = "pref", .to = "a.in"},
    {.from = "pref", .to = "b.in"},
    {.from = "a.out", .to = "sw.in"},
    {.from = "b.out", .to = "sw.in2"},
    {.from = "vt", .to = "sw.in3"},
    {.from = "sw.out", .to = "o.in"},
    {.from = "o.out", .to = "pm"},
}};
constexpr GraphDecl<Ri> sw_meas_graph {.model = "ksm",
                                       .fields = ri_fields,
                                       .inputs = sw_meas_in,
                                       .outputs = pm_out,
                                       .blocks = sw_meas_blocks,
                                       .edges = sw_meas_edges};
static_assert(graph_ok(sw_meas_graph));

// ---- R2: pm = clip(lag(2·pref), 0, khi·pref): the upper limit leads to
//          the init input ------------------------------------------------
constexpr std::array<SignalDecl, 2> vc_in {{
    {.id = "pref", .endpoint = "init"},
    {.id = "zero", .endpoint = "const"},
}};
constexpr std::array<ParamDecl<Ri>, 1> hi_gain {{{.name = "k", .text = "khi"}}};
constexpr std::array<BlockDecl<Ri>, 4> vc_blocks {{
    {.id = "a", .kernel = Kernel::lag, .params = lag_a, .state = "a"},
    {.id = "hi", .kernel = Kernel::gain, .params = hi_gain},
    {.id = "vc", .kernel = Kernel::var_clamp},
    {.id = "o", .kernel = Kernel::sum, .state = "pm", .signs = "+"},
}};
constexpr std::array<EdgeDecl, 7> vc_edges {{
    {.from = "pref", .to = "a.in"},
    {.from = "pref", .to = "hi.in"},
    {.from = "a.out", .to = "vc.in"},
    {.from = "zero", .to = "vc.in2"},
    {.from = "hi.out", .to = "vc.in3"},
    {.from = "vc.out", .to = "o.in"},
    {.from = "o.out", .to = "pm"},
}};
constexpr GraphDecl<Ri> vc_graph {.model = "kvc",
                                  .fields = ri_fields,
                                  .inputs = vc_in,
                                  .outputs = pm_out,
                                  .blocks = vc_blocks,
                                  .edges = vc_edges};
static_assert(graph_ok(vc_graph));

// ---- R2: pm = pi_vl(e, 0, khi·pref, freeze = pref − 10) with
//          e = pref − Pm (machine): the upper limit and the freeze lead
//          to pref = Pm0 ---------------------------------------------------
constexpr std::array<SignalDecl, 4> pv_in {{
    {.id = "pref", .endpoint = "init"},
    {.id = "pmm", .endpoint = "machine.pm"},
    {.id = "zero", .endpoint = "const"},
    {.id = "ten", .endpoint = "const", .param = "10"},
}};
constexpr std::array<ParamDecl<Ri>, 2> pv_p {{
    {.name = "kp", .text = "2"},
    {.name = "ki", .text = "5"},
}};
constexpr std::array<BlockDecl<Ri>, 5> pv_blocks {{
    {.id = "e", .kernel = Kernel::sum, .signs = "+-"},
    {.id = "hi", .kernel = Kernel::gain, .params = hi_gain},
    {.id = "fz", .kernel = Kernel::sum, .signs = "+-"},
    {.id = "k", .kernel = Kernel::pi_vl, .params = pv_p, .state = "x"},
    {.id = "o", .kernel = Kernel::sum, .state = "pm", .signs = "+"},
}};
constexpr std::array<EdgeDecl, 11> pv_edges {{
    {.from = "pref", .to = "e.in"},
    {.from = "pmm", .to = "e.in2"},
    {.from = "pref", .to = "hi.in"},
    {.from = "pref", .to = "fz.in"},
    {.from = "ten", .to = "fz.in2"},
    {.from = "e.out", .to = "k.in"},
    {.from = "zero", .to = "k.in2"},
    {.from = "hi.out", .to = "k.in3"},
    {.from = "fz.out", .to = "k.in4"},
    {.from = "k.out", .to = "o.in"},
    {.from = "o.out", .to = "pm"},
}};
constexpr GraphDecl<Ri> pv_graph {.model = "kpv",
                                  .fields = ri_fields,
                                  .inputs = pv_in,
                                  .outputs = pm_out,
                                  .blocks = pv_blocks,
                                  .edges = pv_edges};
static_assert(graph_ok(pv_graph));

using Devs = std::vector<std::pair<const GraphDecl<Ri>*, Ri>>;

std::expected<std::unique_ptr<Simulation>, std::string> build(
    const GraphDecl<Ri>& g, double flag, double khi = 2.0)
{
  return build_k_all(with_graph_devices(Devs {
      {&g, Ri {.name = "d6", .generator = 6, .flag = flag, .khi = khi}},
  }));
}

double value(const Simulation& s, std::string_view name)
{
  const int i = s.var_index(name);
  REQUIRE_MESSAGE(i >= 0, name);
  return s.initial_state()[static_cast<std::size_t>(i)];
}

}  // namespace

TEST_CASE(
    "Init rule R1: a switch follows the port its control selects")  // NOLINT
{
  const long newton0 = BlockDiagramDae::newton_init_count();
  // pm = a = 2·pref (port 1) or b = 3·pref (port 2); the other lag is
  // initialised forward from the solved pref
  const auto check = [](Simulation& s, bool first)
  {
    CHECK(s.init_residual() < 1e-10);
    const double pm = value(s, "d6.pm");
    REQUIRE(pm > 0.1);
    const double pref = first ? pm / 2.0 : pm / 3.0;
    CHECK(value(s, "d6.a") == doctest::Approx(2.0 * pref).epsilon(1e-12));
    CHECK(value(s, "d6.b") == doctest::Approx(3.0 * pref).epsilon(1e-12));
    check_case(s);
  };
  SUBCASE("const flag")
  {
    for (const double flag : {1.0, 0.0}) {
      CAPTURE(flag);
      auto sim = build(sw_const_graph, flag);
      REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
      check(**sim, flag > 0.5);
    }
  }
  SUBCASE("measured control: Vt against a threshold")
  {
    // Vt ≈ 1.01 p.u. at G6: threshold 0.5 selects port 1, 2.0 port 2
    for (const double thr : {0.5, 2.0}) {
      CAPTURE(thr);
      auto sim = build(sw_meas_graph, thr);
      REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
      check(**sim, thr < 1.0);
    }
  }
  CHECK(BlockDiagramDae::newton_init_count() == newton0);
}

TEST_CASE("Init rule R2: limit ports that lead to the init input")  // NOLINT
{
  const long newton0 = BlockDiagramDae::newton_init_count();
  SUBCASE("var_clamp, upper limit khi·pref")
  {
    auto sim = build(vc_graph, 1.0, 3.0);
    REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
    auto& s = **sim;
    CHECK(s.init_residual() < 1e-10);
    // pm = a = 2·pref, inside [0, 3·pref]
    const double pm = value(s, "d6.pm");
    CHECK(value(s, "d6.a") == doctest::Approx(pm));
    check_case(s);
  }
  SUBCASE("var_clamp: the initial output above the post-init limit")
  {
    // pm = 2·pref > 1.5·pref: an init error naming the block
    auto sim = build(vc_graph, 1.0, 1.5);
    REQUIRE_FALSE(sim.has_value());
    CHECK(sim.error().find("'vc'") != std::string::npos);
    CHECK(sim.error().find("outside its limits") != std::string::npos);
  }
  SUBCASE("pi_vl, upper limit khi·pref and a freeze port from pref")
  {
    auto sim = build(pv_graph, 1.0, 2.0);
    REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
    auto& s = **sim;
    CHECK(s.init_residual() < 1e-10);
    // e = 0 at steady state: pref = Pm0, pm = x, below 2·Pm0
    CHECK(value(s, "d6.x") == doctest::Approx(value(s, "d6.pm")));
    check_case(s);
  }
  SUBCASE("pi_vl: the initial output above the post-init limit")
  {
    // pm = Pm0 > 0.5·Pm0
    auto sim = build(pv_graph, 1.0, 0.5);
    REQUIRE_FALSE(sim.has_value());
    CHECK(sim.error().find("'k'") != std::string::npos);
    CHECK(sim.error().find("outside its limits") != std::string::npos);
  }
  CHECK(BlockDiagramDae::newton_init_count() == newton0);
}
