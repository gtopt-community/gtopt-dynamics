// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * Plant fan-out of block-graph slots (the REPC_A engine): a producer's
 * output drives the init_fallback input of the consumers it names.
 *  - no producer: the input is an init input (solved at initialisation);
 *  - share "init": consumer k reads output · v_k / mean(v), the producer
 *    initialises to mean(v); through a fault pm_k = g_k · out exactly;
 *  - share "equal" with different needs: an init error naming both;
 *  - two producers on one input: a build error naming both;
 *  - FD Jacobian with the shares.
 */
#include <array>
#include <cmath>
#include <expected>
#include <format>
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

struct Fo
{
  Uid uid {unknown_uid};
  std::string name {};
  Uid generator {unknown_uid};
  std::vector<Uid> reec {};
  bool share_init {false};
};

constexpr std::array<FieldDecl<Fo>, 0> fo_fields {};

// consumer: pm = pref (a unit's Pref under a plant controller)
constexpr std::array<SignalDecl, 1> cons_in {{
    {.id = "pref",
     .endpoint = "slot.plant_control.pref",
     .init_fallback = true},
}};
constexpr std::array<SignalDecl, 1> cons_out {{
    {.id = "pm", .endpoint = "machine.pm"},
}};
constexpr std::array<BlockDecl<Fo>, 1> cons_blocks {{
    {.id = "o", .kernel = Kernel::sum, .state = "pm", .signs = "+"},
}};
constexpr std::array<EdgeDecl, 2> cons_edges {{
    {.from = "pref", .to = "o.in"},
    {.from = "o.out", .to = "pm"},
}};
constexpr GraphDecl<Fo> cons_graph {.model = "kfc",
                                    .fields = fo_fields,
                                    .inputs = cons_in,
                                    .outputs = cons_out,
                                    .blocks = cons_blocks,
                                    .edges = cons_edges};
static_assert(graph_ok(cons_graph));

// producer: out = lag(pp) + washout(Vt) (moves in a fault)
constexpr std::array<SignalDecl, 2> prod_in {{
    {.id = "pp", .endpoint = "init"},
    {.id = "vt", .endpoint = "machine.vt"},
}};
constexpr std::array<SignalDecl, 1> prod_out {{
    {.id = "pref", .endpoint = "slot.converter_control.pref"},
}};
constexpr std::array<ParamDecl<Fo>, 2> prod_lag {{
    {.name = "k", .text = "1"},
    {.name = "t", .text = "0.1"},
}};
constexpr std::array<ParamDecl<Fo>, 2> prod_wo {{
    {.name = "k", .text = "1"},
    {.name = "t", .text = "0.5"},
}};
constexpr std::array<BlockDecl<Fo>, 3> prod_blocks {{
    {.id = "y", .kernel = Kernel::lag, .params = prod_lag, .state = "y"},
    {.id = "w", .kernel = Kernel::washout, .params = prod_wo, .state = "w"},
    {.id = "o", .kernel = Kernel::sum, .state = "out", .signs = "++"},
}};
constexpr std::array<EdgeDecl, 5> prod_edges {{
    {.from = "pp", .to = "y.in"},
    {.from = "vt", .to = "w.in"},
    {.from = "y.out", .to = "o.in"},
    {.from = "w.out", .to = "o.in2"},
    {.from = "o.out", .to = "pref"},
}};
constexpr GraphDecl<Fo> prod_graph {
    .model = "kfp",
    .fields = fo_fields,
    .inputs = prod_in,
    .outputs = prod_out,
    .blocks = prod_blocks,
    .edges = prod_edges,
    .fanout = [](const Fo& p)
    { return GraphFanOut {.targets = p.reec, .share_init = p.share_init}; },
};
static_assert(graph_ok(prod_graph));

struct Dev
{
  const GraphDecl<Fo>* g {nullptr};
  ModelRole role {ModelRole::converter_control};
  Fo p {};
};

std::expected<std::unique_ptr<Simulation>, std::string> build(
    const std::vector<Dev>& devs, bool fault = false)
{
  auto net = parse_network_case(gtopt::stab::test::k_all_net);
  auto dyn = parse_dynamic_system(gtopt::stab::test::k_all_dyn);
  REQUIRE(net.has_value());
  REQUIRE(dyn.has_value());
  if (fault) {
    dyn->event_array.push_back({.uid = 1,
                                .name = "f",
                                .time = 0.2,
                                .type = "bus_fault",
                                .bus = 4,
                                .x = 0.05});
    dyn->event_array.push_back(
        {.uid = 2, .name = "c", .time = 0.3, .type = "clear_fault", .bus = 4});
  }
  BuildOptions o;
  o.extra_controllers =
      [devs](ControllerBuild& cb) -> std::expected<void, std::string>
  {
    for (const auto& d : devs) {
      auto src = bound_source(d.g->target, d.p.generator, d.p.name, cb);
      if (!src) {
        return std::unexpected(src.error());
      }
      auto dev = std::make_unique<BlockDiagramDae>(
          *cb.ctx, d.p.name, compile_graph(*d.g, d.p), **src);
      BuiltController bc {.generator = d.p.generator,
                          .role = d.role,
                          .device = dev.get(),
                          .uid = d.p.uid};
      if (d.g->fanout != nullptr) {
        auto f = d.g->fanout(d.p);
        bc.targets = std::move(f.targets);
        bc.share_init = f.share_init;
      }
      cb.built.push_back(std::move(bc));
      cb.problem->add_device(std::move(dev));
    }
    return {};
  };
  return Simulation::build(*net, *dyn, o);
}

Dev consumer(Uid uid, Uid gen)
{
  return {.g = &cons_graph,
          .p = {.uid = uid, .name = std::format("u{}", gen), .generator = gen}};
}

Dev producer(Uid uid, std::vector<Uid> reec, bool share_init)
{
  return {.g = &prod_graph,
          .role = ModelRole::plant_control,
          .p = {.uid = uid,
                .name = std::format("plant{}", uid),
                .generator = 6,
                .reec = std::move(reec),
                .share_init = share_init}};
}

std::size_t column(const Simulation& s, std::string_view name)
{
  const int i = s.var_index(name);
  REQUIRE_MESSAGE(i >= 0, name);
  return static_cast<std::size_t>(i);
}

}  // namespace

TEST_CASE("Block graph fan-out: share init, through a fault")  // NOLINT
{
  // alone, each consumer solves its own Pref (init fallback)
  auto alone = build({consumer(15, 5), consumer(16, 6)});
  REQUIRE_MESSAGE(alone.has_value(), gtopt::stab::test::error_of(alone));
  const auto za = (*alone)->initial_state();
  const double v5 = za[column(**alone, "u5.pm")];
  const double v6 = za[column(**alone, "u6.pm")];
  REQUIRE(std::abs(v5 - v6) > 1e-3);  // 40 MW on 80 MVA, 50 on 90

  auto sim = build({consumer(15, 5),
                    consumer(16, 6),
                    producer(1, {15, 16}, /*share_init=*/true)},
                   /*fault=*/true);
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  auto& s = **sim;
  std::vector<double> z(s.initial_state().begin(), s.initial_state().end());
  const double mean = 0.5 * (v5 + v6);
  CHECK(z[column(s, "plant1.out")] == doctest::Approx(mean).epsilon(1e-12));
  CHECK(z[column(s, "u5.pm")] == doctest::Approx(v5).epsilon(1e-12));
  CHECK(z[column(s, "u6.pm")] == doctest::Approx(v6).epsilon(1e-12));
  check_fd(s.problem(), z, 0.0);
  z[column(s, "plant1.out")] += 0.05;
  check_fd(s.problem(), z, 0.0);

  SimulationOptions opts;
  opts.t_end = 0.6;
  opts.output_dt = 0.005;
  Trajectory tr;
  const auto rep = s.run(opts, tr);
  REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
  const auto io = column(s, "plant1.out");
  const auto i5 = column(s, "u5.pm");
  const auto i6 = column(s, "u6.pm");
  double e = 0.0;
  double moved = 0.0;
  for (const auto& zk : tr.z) {
    e = std::max(e, std::abs(zk[i5] - ((v5 / mean) * zk[io])));
    e = std::max(e, std::abs(zk[i6] - ((v6 / mean) * zk[io])));
    moved = std::max(moved, std::abs(zk[io] - mean));
  }
  CAPTURE(moved);
  CHECK(moved > 1e-3);  // the washout moved the plant output
  CHECK(e < 1e-9);
}

TEST_CASE("Block graph fan-out: equal share and two producers")  // NOLINT
{
  SUBCASE("share equal with different needs: an init error naming both")
  {
    auto sim = build({consumer(15, 5),
                      consumer(16, 6),
                      producer(1, {15, 16}, /*share_init=*/false)});
    REQUIRE_FALSE(sim.has_value());
    const auto e = gtopt::stab::test::error_of(sim);
    CHECK(e.find("different initial") != std::string::npos);
    CHECK(e.find("'u5'") != std::string::npos);
    CHECK(e.find("'u6'") != std::string::npos);
  }
  SUBCASE("share equal, one consumer: the producer copies its value")
  {
    auto sim =
        build({consumer(16, 6), producer(1, {16}, /*share_init=*/false)});
    REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
    const auto z = (*sim)->initial_state();
    CHECK(z[column(**sim, "plant1.out")]
          == doctest::Approx(z[column(**sim, "u6.pm")]).epsilon(1e-14));
  }
  SUBCASE("default targets: the consumer on the producer's generator")
  {
    auto sim = build({consumer(16, 6), producer(1, {}, /*share_init=*/false)});
    REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  }
  SUBCASE("two producers on one input: a build error naming both")
  {
    auto sim = build({consumer(16, 6),
                      producer(1, {16}, /*share_init=*/false),
                      producer(2, {16}, /*share_init=*/false)});
    REQUIRE_FALSE(sim.has_value());
    const auto e = gtopt::stab::test::error_of(sim);
    CHECK(e.find("driven by both") != std::string::npos);
    CHECK(e.find("'plant1'") != std::string::npos);
    CHECK(e.find("'plant2'") != std::string::npos);
  }
  SUBCASE("a named consumer that does not exist")
  {
    auto sim =
        build({consumer(16, 6), producer(1, {99}, /*share_init=*/false)});
    REQUIRE_FALSE(sim.has_value());
    CHECK(gtopt::stab::test::error_of(sim).find("uid 99") != std::string::npos);
  }
}
