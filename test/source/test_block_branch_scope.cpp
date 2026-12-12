// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * Branch scope of block-graph inputs: branch.p / q / ir / ii at one end
 * of a line named by a record field (SignalDecl::branch; the end by
 * SignalDecl::bus, default the from end), REPC_A's measured branch.
 *  - B6 has only G6 and L46: P and Q into L46 at B6 are G6's output;
 *  - P = Re(V·conj(I)) with the Ir / Ii of the same end;
 *  - FD Jacobian through a tap + phase-shift transformer (T34);
 *  - an open line reads 0; a bus that is not an end of the line and an
 *    unknown line uid are errors.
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

struct Br
{
  std::string name {};
  Uid generator {unknown_uid};
  double line {6.0};  ///< L46
  double end {6.0};  ///< B6: the to end of L46
};

constexpr std::array<FieldDecl<Br>, 2> br_fields {{
    {.name = "line", .get = [](const Br& p) { return p.line; }},
    {.name = "end", .get = [](const Br& p) { return p.end; }},
}};
constexpr std::array<SignalDecl, 5> br_in {{
    {.id = "pref", .endpoint = "init"},
    {.id = "p", .endpoint = "branch.p", .bus = "end", .branch = "line"},
    {.id = "q", .endpoint = "branch.q", .bus = "end", .branch = "line"},
    {.id = "ir", .endpoint = "branch.ir", .bus = "end", .branch = "line"},
    {.id = "ii", .endpoint = "branch.ii", .bus = "end", .branch = "line"},
}};
constexpr std::array<SignalDecl, 1> br_out {{
    {.id = "pm", .endpoint = "machine.pm"},
}};
constexpr std::array<ParamDecl<Br>, 1> br_k0 {{{.name = "k", .text = "0"}}};
// four algebraic copies (states mp, mq, mir, mii); pm = pref
constexpr std::array<BlockDecl<Br>, 9> br_blocks {{
    {.id = "mp", .kernel = Kernel::sum, .state = "mp", .signs = "+"},
    {.id = "mq", .kernel = Kernel::sum, .state = "mq", .signs = "+"},
    {.id = "mir", .kernel = Kernel::sum, .state = "mir", .signs = "+"},
    {.id = "mii", .kernel = Kernel::sum, .state = "mii", .signs = "+"},
    {.id = "k1", .kernel = Kernel::gain, .params = br_k0},
    {.id = "k2", .kernel = Kernel::gain, .params = br_k0},
    {.id = "k3", .kernel = Kernel::gain, .params = br_k0},
    {.id = "k4", .kernel = Kernel::gain, .params = br_k0},
    {.id = "o", .kernel = Kernel::sum, .state = "pm", .signs = "+++++"},
}};
constexpr std::array<EdgeDecl, 14> br_edges {{
    {.from = "p", .to = "mp.in"},
    {.from = "q", .to = "mq.in"},
    {.from = "ir", .to = "mir.in"},
    {.from = "ii", .to = "mii.in"},
    {.from = "mp.out", .to = "k1.in"},
    {.from = "mq.out", .to = "k2.in"},
    {.from = "mir.out", .to = "k3.in"},
    {.from = "mii.out", .to = "k4.in"},
    {.from = "pref", .to = "o.in"},
    {.from = "k1.out", .to = "o.in2"},
    {.from = "k2.out", .to = "o.in3"},
    {.from = "k3.out", .to = "o.in4"},
    {.from = "k4.out", .to = "o.in5"},
    {.from = "o.out", .to = "pm"},
}};
constexpr GraphDecl<Br> br_graph {.model = "kbr",
                                  .fields = br_fields,
                                  .inputs = br_in,
                                  .outputs = br_out,
                                  .blocks = br_blocks,
                                  .edges = br_edges};
static_assert(graph_ok(br_graph));

std::expected<std::unique_ptr<Simulation>, std::string> build(const Br& p,
                                                              bool trip = false)
{
  auto net = parse_network_case(gtopt::stab::test::k_all_net);
  auto dyn = parse_dynamic_system(gtopt::stab::test::k_all_dyn);
  REQUIRE(net.has_value());
  REQUIRE(dyn.has_value());
  if (trip) {
    dyn->event_array.push_back(
        {.uid = 1, .name = "t", .time = 0.1, .type = "line_trip", .line = 2});
  }
  BuildOptions o;
  o.extra_controllers =
      [p](ControllerBuild& cb) -> std::expected<void, std::string>
  {
    auto src = bound_source(br_graph.target, p.generator, p.name, cb);
    if (!src) {
      return std::unexpected(src.error());
    }
    auto cg = compile_graph(br_graph, p);
    if (auto r = resolve_buses(cg, cb.bus_index); !r) {
      return std::unexpected(r.error());
    }
    if (auto r = resolve_branches(cg, cb.branch_index, cb.network); !r) {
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

TEST_CASE("Block graph branch scope: L46 at B6 carries G6")  // NOLINT
{
  auto sim = build(Br {.name = "m6", .generator = 6});
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  auto& s = **sim;
  std::vector<double> z(s.initial_state().begin(), s.initial_state().end());
  const double p = z[column(s, "m6.mp")];
  const double q = z[column(s, "m6.mq")];
  // G6: pgen 50 MW on 100 MVA, the only injection at B6
  CHECK(p == doctest::Approx(0.5).epsilon(1e-6));
  const double vr = z[column(s, "B6.vr")];
  const double vi = z[column(s, "B6.vi")];
  const double ir = z[column(s, "m6.mir")];
  const double ii = z[column(s, "m6.mii")];
  CHECK(p == doctest::Approx((vr * ir) + (vi * ii)));
  CHECK(q == doctest::Approx((vi * ir) - (vr * ii)));
  check_fd(s.problem(), z, 0.0);
  SUBCASE("the from end (B4): −P plus the losses")
  {
    auto s4 = build(Br {.name = "m6", .generator = 6, .end = 0.0});
    REQUIRE_MESSAGE(s4.has_value(), gtopt::stab::test::error_of(s4));
    const auto z4 = (*s4)->initial_state();
    const double p4 = z4[column(**s4, "m6.mp")];
    CHECK(p4 < -0.48);
    CHECK(p4 + p > 0.0);  // r·|I|² > 0
    CHECK(p4 + p < 0.01);
  }
}

TEST_CASE("Block graph branch scope: Jacobian through tap and shift")  // NOLINT
{
  for (const double end : {3.0, 4.0}) {
    auto sim =
        build(Br {.name = "m6", .generator = 6, .line = 3.0, .end = end});
    REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
    auto& s = **sim;
    std::vector<double> z(s.initial_state().begin(), s.initial_state().end());
    check_fd(s.problem(), z, 0.0);
    z[column(s, "B3.vr")] += 0.02;
    z[column(s, "B4.vi")] -= 0.03;
    check_fd(s.problem(), z, 0.0);
  }
}

TEST_CASE("Block graph branch scope: open line, bad end, bad uid")  // NOLINT
{
  SUBCASE("L24 tripped at 0.1 s reads 0 after")
  {
    auto sim = build(Br {.name = "m6", .generator = 6, .line = 2.0, .end = 0.0},
                     /*trip=*/true);
    REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
    auto& s = **sim;
    SimulationOptions opts;
    opts.t_end = 0.2;
    opts.output_dt = 0.01;
    Trajectory tr;
    const auto rep = s.run(opts, tr);
    REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
    const auto ip = column(s, "m6.mp");
    const auto iq = column(s, "m6.mq");
    CHECK(std::abs(tr.z.front()[ip]) > 1e-3);
    CHECK(std::abs(tr.z.back()[ip]) < 1e-14);
    CHECK(std::abs(tr.z.back()[iq]) < 1e-14);
  }
  SUBCASE("B6 is not an end of L24")
  {
    auto sim = build(Br {.name = "m6", .generator = 6, .line = 2.0});
    REQUIRE_FALSE(sim.has_value());
    CHECK(gtopt::stab::test::error_of(sim).find("not one of its ends")
          != std::string::npos);
  }
  SUBCASE("unknown line uid")
  {
    auto sim = build(Br {.name = "m6", .generator = 6, .line = 77.0});
    REQUIRE_FALSE(sim.has_value());
    CHECK(gtopt::stab::test::error_of(sim).find("77") != std::string::npos);
  }
}
