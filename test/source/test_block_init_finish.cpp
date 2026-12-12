// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * The system.sbase source and the GraphDecl::init_finish hook:
 *  - system.sbase reads the system MVA base (s_base / mbase of G6:
 *    100 / 90);
 *  - the hook reads block outputs and init inputs, and may set a declared
 *    init input that leaves the steady state as it is;
 *  - a hook that moves the steady state is an init error (residual check);
 *  - a state, a block output or a measured input cannot be set;
 *  - a hook error is an init error naming the device.
 */
#include <array>
#include <cmath>
#include <expected>
#include <format>
#include <memory>
#include <string>
#include <string_view>
#include <utility>

#include <doctest/doctest.h>
#include <gtopt_stability/models/block_diagram_dae.hpp>
#include <gtopt_stability/models/block_graph.hpp>
#include <gtopt_stability/models/model_registry.hpp>

#include "error_of.hpp"
#include "jacobian_fd.hpp"

using namespace gtopt::stab;

namespace
{

struct Fi
{
  std::string name {"fin6"};
  Uid generator {6};
  int mode {0};
};

constexpr std::array<FieldDecl<Fi>, 0> fi_fields {};
// pm = sel(pa, pb; flag 1) + 0·(sb / mb): pa is the init path, pb is an
// init input the switch does not select (free at the steady state)
constexpr std::array<SignalDecl, 5> fi_in {{
    {.id = "pa", .endpoint = "init"},
    {.id = "pb", .endpoint = "init"},
    {.id = "one", .endpoint = "const", .param = "1"},
    {.id = "sb", .endpoint = "system.sbase"},
    {.id = "mb", .endpoint = "machine.mbase"},
}};
constexpr std::array<SignalDecl, 1> fi_out {{
    {.id = "pm", .endpoint = "machine.pm"},
}};
constexpr std::array<ParamDecl<Fi>, 1> fi_half {
    {{.name = "thr", .text = "0.5"}}};
constexpr std::array<ParamDecl<Fi>, 1> fi_k0 {{{.name = "k", .text = "0"}}};
constexpr std::array<BlockDecl<Fi>, 5> fi_blocks {{
    {.id = "sel", .kernel = Kernel::select_switch, .params = fi_half},
    {.id = "r", .kernel = Kernel::divide},
    {.id = "rs", .kernel = Kernel::sum, .state = "ratio", .signs = "+"},
    {.id = "k0", .kernel = Kernel::gain, .params = fi_k0},
    {.id = "o", .kernel = Kernel::sum, .state = "pm", .signs = "++"},
}};
constexpr std::array<EdgeDecl, 10> fi_edges {{
    {.from = "pa", .to = "sel.in"},
    {.from = "pb", .to = "sel.in2"},
    {.from = "one", .to = "sel.in3"},
    {.from = "sb", .to = "r.in"},
    {.from = "mb", .to = "r.in2"},
    {.from = "r.out", .to = "rs.in"},
    {.from = "rs.out", .to = "k0.in"},
    {.from = "sel.out", .to = "o.in"},
    {.from = "k0.out", .to = "o.in2"},
    {.from = "o.out", .to = "pm"},
}};

std::expected<void, std::string> fi_finish(const Fi& p, GraphInitView& v)
{
  switch (p.mode) {
    case 1:  // the unselected reference: the steady state holds
      if (!v.set_init_input("pb", 7.0)) {
        return std::unexpected(std::string {"pb not settable"});
      }
      break;
    case 2:  // the selected one: pm moves off its value
      (void)v.set_init_input("pa", v.init_input("pa") + 0.1);
      break;
    case 3: {  // not init inputs: refused
      const bool any = v.set_init_input("sb", 1.0)
          || v.set_init_input("one", 1.0) || v.set_init_input("rs", 1.0)
          || v.set_init_input("pm", 1.0) || v.set_init_input("nope", 1.0);
      return std::unexpected(std::format(
          "settable {}, ratio {:.12f}, pa {:.12f}, nope {}",
          any,
          v.block_output("rs"),
          v.init_input("pa"),
          std::isnan(v.block_output("nope")) && std::isnan(v.init_input("sb"))
              ? "nan"
              : "value"));
    }
    default:
      break;
  }
  return {};
}

constexpr GraphDecl<Fi> fi_graph {
    .model = "kfi",
    .fields = fi_fields,
    .inputs = fi_in,
    .outputs = fi_out,
    .blocks = fi_blocks,
    .edges = fi_edges,
    .init_finish = fi_finish,
};
static_assert(graph_ok(fi_graph));

std::expected<std::unique_ptr<Simulation>, std::string> build(const Fi& p)
{
  auto net = parse_network_case(gtopt::stab::test::k_all_net);
  auto dyn = parse_dynamic_system(gtopt::stab::test::k_all_dyn);
  REQUIRE(net.has_value());
  REQUIRE(dyn.has_value());
  BuildOptions o;
  o.extra_controllers =
      [p](ControllerBuild& cb) -> std::expected<void, std::string>
  {
    auto src = bound_source(fi_graph.target, p.generator, p.name, cb);
    if (!src) {
      return std::unexpected(src.error());
    }
    cb.problem->add_device(std::make_unique<BlockDiagramDae>(
        *cb.ctx, p.name, compile_graph(fi_graph, p), **src));
    return {};
  };
  return Simulation::build(*net, *dyn, o);
}

}  // namespace

TEST_CASE("Block graph system.sbase and init_finish")  // NOLINT
{
  SUBCASE("system.sbase: s_base / mbase = 100 / 90 MVA")
  {
    auto sim = build(Fi {});
    REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
    const int i = (*sim)->var_index("fin6.ratio");
    REQUIRE(i >= 0);
    CHECK((*sim)->initial_state()[static_cast<std::size_t>(i)]
          == doctest::Approx(100.0 / 90.0).epsilon(1e-15));
  }
  SUBCASE("a set that keeps the steady state is accepted")
  {
    auto sim = build(Fi {.mode = 1});
    REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
    CHECK((*sim)->init_residual() < 1e-10);
  }
  SUBCASE("a set that moves the steady state is an init error")
  {
    auto sim = build(Fi {.mode = 2});
    REQUIRE_FALSE(sim.has_value());
    const auto e = gtopt::stab::test::error_of(sim);
    CAPTURE(e);
    CHECK(e.find("kfi 'fin6'") != std::string::npos);
    CHECK(e.find("init_finish step leaves the steady state")
          != std::string::npos);
    CHECK(e.find("residual 1.0") != std::string::npos);
  }
  SUBCASE("states, outputs, consts and measured inputs are not settable")
  {
    auto sim = build(Fi {.mode = 3});
    REQUIRE_FALSE(sim.has_value());
    const auto e = gtopt::stab::test::error_of(sim);
    CAPTURE(e);
    CHECK(e.find("kfi 'fin6': settable false") != std::string::npos);
    CHECK(e.find(std::format("ratio {:.12f}", 100.0 / 90.0))
          != std::string::npos);
    CHECK(e.find("nope nan") != std::string::npos);
  }
}
