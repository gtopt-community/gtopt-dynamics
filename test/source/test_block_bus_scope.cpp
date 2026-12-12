// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * Bus scope of block-graph inputs: bus.v / bus.vr / bus.vi / bus.f of a
 * bus named by a record field (SignalDecl::bus), the remote bus of a
 * plant controller (REPC_A's regulated bus).
 *  - the values at the steady state are those of that bus;
 *  - FD Jacobian at the steady state and off it;
 *  - field value 0: the bus of the bound device; an unknown uid: an
 *    error naming the input.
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
using gtopt::stab::test::check_fd;

namespace
{

struct Bs
{
  std::string name {};
  Uid generator {unknown_uid};
  double busr {4.0};
};

constexpr std::array<FieldDecl<Bs>, 1> bs_fields {{
    {.name = "busr", .get = [](const Bs& p) { return p.busr; }},
}};
constexpr std::array<SignalDecl, 6> bs_in {{
    {.id = "pref", .endpoint = "init"},
    {.id = "vm", .endpoint = "bus.v", .bus = "busr"},
    {.id = "vr", .endpoint = "bus.vr", .bus = "busr"},
    {.id = "vi", .endpoint = "bus.vi", .bus = "busr"},
    {.id = "f", .endpoint = "bus.f", .param = "0.02", .bus = "busr"},
    {.id = "vt", .endpoint = "machine.vt"},
}};
constexpr std::array<SignalDecl, 1> bs_out {{
    {.id = "pm", .endpoint = "machine.pm"},
}};
constexpr std::array<ParamDecl<Bs>, 2> bs_lag {{
    {.name = "k", .text = "1"},
    {.name = "t", .text = "0.05"},
}};
constexpr std::array<ParamDecl<Bs>, 1> bs_k0 {{{.name = "k", .text = "0"}}};
// y = lag(|V_r|), s = Vr_r + Vi_r + f_r, d = |V_r| − Vt (pm = pref: the
// measurements reach pm only through gains 0)
constexpr std::array<BlockDecl<Bs>, 7> bs_blocks {{
    {.id = "y", .kernel = Kernel::lag, .params = bs_lag, .state = "y"},
    {.id = "s", .kernel = Kernel::sum, .state = "s", .signs = "+++"},
    {.id = "d", .kernel = Kernel::sum, .state = "d", .signs = "+-"},
    {.id = "k1", .kernel = Kernel::gain, .params = bs_k0},
    {.id = "k2", .kernel = Kernel::gain, .params = bs_k0},
    {.id = "k3", .kernel = Kernel::gain, .params = bs_k0},
    {.id = "o", .kernel = Kernel::sum, .state = "pm", .signs = "++++"},
}};
constexpr std::array<EdgeDecl, 14> bs_edges {{
    {.from = "vm", .to = "y.in"},
    {.from = "vr", .to = "s.in"},
    {.from = "vi", .to = "s.in2"},
    {.from = "f", .to = "s.in3"},
    {.from = "vm", .to = "d.in"},
    {.from = "vt", .to = "d.in2"},
    {.from = "y.out", .to = "k1.in"},
    {.from = "s.out", .to = "k2.in"},
    {.from = "d.out", .to = "k3.in"},
    {.from = "pref", .to = "o.in"},
    {.from = "k1.out", .to = "o.in2"},
    {.from = "k2.out", .to = "o.in3"},
    {.from = "k3.out", .to = "o.in4"},
    {.from = "o.out", .to = "pm"},
}};
constexpr GraphDecl<Bs> bs_graph {.model = "kbs",
                                  .fields = bs_fields,
                                  .inputs = bs_in,
                                  .outputs = bs_out,
                                  .blocks = bs_blocks,
                                  .edges = bs_edges};
static_assert(graph_ok(bs_graph));

std::expected<std::unique_ptr<Simulation>, std::string> build(const Bs& p)
{
  auto net = parse_network_case(gtopt::stab::test::k_all_net);
  auto dyn = parse_dynamic_system(gtopt::stab::test::k_all_dyn);
  REQUIRE(net.has_value());
  REQUIRE(dyn.has_value());
  BuildOptions o;
  o.extra_controllers =
      [p](ControllerBuild& cb) -> std::expected<void, std::string>
  {
    auto src = bound_source(bs_graph.target, p.generator, p.name, cb);
    if (!src) {
      return std::unexpected(src.error());
    }
    auto cg = compile_graph(bs_graph, p);
    if (auto r = resolve_buses(cg, cb.bus_index); !r) {
      return std::unexpected(r.error());
    }
    try {
      cb.problem->add_device(std::make_unique<BlockDiagramDae>(
          *cb.ctx, p.name, std::move(cg), **src, cb.bus_frequency));
    } catch (const std::invalid_argument& e) {
      return std::unexpected(std::string {e.what()});
    }
    return {};
  };
  return Simulation::build(*net, *dyn, o);
}

std::size_t column(const Simulation& s, std::string_view name)
{
  const int i = s.var_index(name);
  REQUIRE_MESSAGE(i >= 0, name);
  return static_cast<std::size_t>(i);
}

}  // namespace

TEST_CASE("Block graph bus scope: a remote bus, values and Jacobian")  // NOLINT
{
  auto sim = build(Bs {.name = "m6", .generator = 6});
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  auto& s = **sim;
  std::vector<double> z(s.initial_state().begin(), s.initial_state().end());
  const double vr = z[column(s, "B4.vr")];
  const double vi = z[column(s, "B4.vi")];
  const double vm6 = std::hypot(z[column(s, "B6.vr")], z[column(s, "B6.vi")]);
  // the steady state of the measurements of B4 (not of B6, the own bus)
  CHECK(z[column(s, "m6.y")] == doctest::Approx(std::hypot(vr, vi)));
  CHECK(z[column(s, "m6.s")] == doctest::Approx(vr + vi + 1.0));
  CHECK(z[column(s, "m6.d")] == doctest::Approx(std::hypot(vr, vi) - vm6));
  CHECK(std::abs(std::hypot(vr, vi) - vm6) > 1e-3);  // B4 is not B6
  check_fd(s.problem(), z, 0.0);
  // off the steady state: B4 and its frequency meter moved
  z[column(s, "B4.vr")] += 0.03;
  z[column(s, "B4.vi")] -= 0.02;
  check_fd(s.problem(), z, 0.0);
}

TEST_CASE("Block graph bus scope: own bus and unknown uid")  // NOLINT
{
  SUBCASE("busr = 0: the bus of the bound device")
  {
    auto sim = build(Bs {.name = "m6", .generator = 6, .busr = 0.0});
    REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
    const auto& s = **sim;
    const auto z = s.initial_state();
    CHECK(std::abs(z[column(s, "m6.d")]) < 1e-14);
    CHECK(z[column(s, "m6.s")]
          == doctest::Approx(z[column(s, "B6.vr")] + z[column(s, "B6.vi")]
                             + 1.0));
  }
  SUBCASE("an unknown uid: an error naming the input")
  {
    auto sim = build(Bs {.name = "m6", .generator = 6, .busr = 99.0});
    REQUIRE_FALSE(sim.has_value());
    const auto e = gtopt::stab::test::error_of(sim);
    CHECK(e.find("'vm'") != std::string::npos);
    CHECK(e.find("99") != std::string::npos);
  }
}
