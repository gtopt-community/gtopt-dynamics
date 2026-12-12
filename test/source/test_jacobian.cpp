// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * Analytic Jacobian blocks vs centred finite differences, for every model
 * (network, ZIP load, GENCLS, GENROU with and without saturation, sixth
 * order, SEXS, IEEET1, TGOV1, STAB1, infinite bus), and the block-graph
 * sources (machine.pe/pm/pacc/ifd/vt_re/vt_im/it_re/it_im, bus.f, ICON
 * select) and the integrator kernel in each of its limit modes.
 */
#include <array>
#include <cmath>
#include <format>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt_stability/models/block_diagram_dae.hpp>
#include <gtopt_stability/models/model_registry.hpp>

#include "error_of.hpp"
#include "jacobian_fd.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::check_case;
using gtopt::stab::test::check_fd;
using gtopt::stab::test::k_all_dyn;
using gtopt::stab::test::k_all_net;
using gtopt::stab::test::load_case;

TEST_CASE("Jacobian vs finite differences: every model")  // NOLINT
{
  auto net = parse_network_case(k_all_net);
  auto dyn = parse_dynamic_system(k_all_dyn);
  REQUIRE_MESSAGE(net.has_value(), gtopt::stab::test::error_of(net));
  REQUIRE_MESSAGE(dyn.has_value(), gtopt::stab::test::error_of(dyn));
  auto sim = Simulation::build(*net, *dyn);
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  CHECK((*sim)->init_residual() < 1e-8);
  check_case(**sim);

  // regression: every PSS output reaches its exciter's input
  auto& pb = (*sim)->problem();
  for (const auto& [pss, exc] :
       std::vector<std::pair<std::string, std::string>> {{"p3.vs", "e3.x1"},
                                                         {"p2.vs", "e2.vr"}})
  {
    CAPTURE(pss);
    const int vs = (*sim)->var_index(pss);
    const int row = (*sim)->var_index(exc);
    REQUIRE(vs >= 0);
    REQUIRE(row >= 0);
    std::vector<double> z((*sim)->initial_state().begin(),
                          (*sim)->initial_state().end());
    std::vector<double> f0(z.size());
    std::vector<double> f1(z.size());
    pb.phi(0.0, z, f0);
    z[static_cast<std::size_t>(vs)] += 1e-3;
    pb.phi(0.0, z, f1);
    CHECK(std::abs(f1[static_cast<std::size_t>(row)]
                   - f0[static_cast<std::size_t>(row)])
          > 1e-6);
  }
}

TEST_CASE("Jacobian vs finite differences: case files")  // NOLINT
{
  for (const auto& [n, d] :
       std::vector<std::pair<std::string, std::string>> {
           {"psd_omib/omib.json", "psd_omib/omib.dyn.json"},
           {"psd_three_bus/three_bus.json", "psd_three_bus/genrou.dyn.json"},
           {"psd_three_bus/three_bus.json", "psd_three_bus/sexs.dyn.json"},
           {"psd_three_bus/three_bus.json",
            "psd_three_bus/genrou_nosat.dyn.json"},
           {"kundur_k2a/k2a.json", "kundur_k2a/k2a.dyn.json"},
           {"ieee9_classical/ieee9.json", "ieee9_classical/ieee9.dyn.json"},
       })
  {
    CAPTURE(d);
    auto c = load_case(n, d);
    auto sim = Simulation::build(c.net, c.dyn);
    REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
    CHECK((*sim)->init_residual() < 1e-8);
    check_case(**sim);
  }
}

TEST_CASE("Jacobian vs finite differences: every limiter mode")  // NOLINT
{
  // Each root k of a fresh build switches one limiter (NonWindup root 0:
  // at max, root 1: at min; OutputClamp likewise); the Jacobian of the
  // clamped mode must match the residual of that mode.
  auto net = parse_network_case(k_all_net);
  auto dyn = parse_dynamic_system(k_all_dyn);
  REQUIRE(net.has_value());
  REQUIRE(dyn.has_value());
  int num_roots = 0;
  {
    auto sim = Simulation::build(*net, *dyn);
    REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
    num_roots = (*sim)->problem().num_roots();
  }
  REQUIRE(num_roots > 0);
  for (int k = 0; k < num_roots; ++k) {
    auto sim = Simulation::build(*net, *dyn);
    REQUIRE(sim.has_value());
    auto& pb = (*sim)->problem();
    const auto [dev, local] = pb.root_owner(RootIdx {k});
    REQUIRE(dev != nullptr);
    CAPTURE(dev->name());
    CAPTURE(local);
    std::vector<double> z((*sim)->initial_state().begin(),
                          (*sim)->initial_state().end());
    CHECK(pb.on_root(RootIdx {k}, 0.0, z));
    check_fd(pb, z, 0.0);
  }
}

// ---- block-graph sources (machine.*, bus.f, select) and the integrator ----

namespace
{

/// A probe record: generator, bus.f filter, ICON-like selector, and an
/// integrating governor's gain and limits.
struct Probe
{
  std::string name {};
  Uid generator {unknown_uid};
  double tf {0.05};
  double ics {1.0};
  double ki {2.0};
  double vmin {0.0};
  double vmax {5.0};
};

constexpr std::array<FieldDecl<Probe>, 5> probe_fields {{
    {.name = "tf", .get = [](const Probe& p) { return p.tf; }},
    {.name = "ics", .get = [](const Probe& p) { return p.ics; }},
    {.name = "ki", .get = [](const Probe& p) { return p.ki; }},
    {.name = "vmin", .get = [](const Probe& p) { return p.vmin; }},
    {.name = "vmax", .get = [](const Probe& p) { return p.vmax; }},
}};

// every source endpoint -> its own lag -> two sums -> one output
constexpr std::array<SignalDecl, 10> probe_in {{
    {.id = "pe", .endpoint = "machine.pe"},
    {.id = "pm", .endpoint = "machine.pm"},
    {.id = "pacc", .endpoint = "machine.pacc"},
    {.id = "ifd", .endpoint = "machine.ifd"},
    {.id = "vre", .endpoint = "machine.vt_re"},
    {.id = "vim", .endpoint = "machine.vt_im"},
    {.id = "ire", .endpoint = "machine.it_re"},
    {.id = "iim", .endpoint = "machine.it_im"},
    {.id = "f", .endpoint = "bus.f", .param = "tf"},
    {.id = "vt", .endpoint = "machine.vt"},
}};
constexpr std::array<SignalDecl, 1> probe_out {{
    {.id = "y", .endpoint = "slot.probe.y"},
}};
constexpr std::array<ParamDecl<Probe>, 1> t1 {{{.name = "t", .text = "0.1"}}};
constexpr std::array<ParamDecl<Probe>, 1> t2 {{{.name = "t", .text = "0.2"}}};
constexpr std::array<ParamDecl<Probe>, 1> t3 {{{.name = "t", .text = "0.3"}}};
constexpr std::array<ParamDecl<Probe>, 1> t4 {{{.name = "t", .text = "0.4"}}};
constexpr std::array<ParamDecl<Probe>, 1> t5 {{{.name = "t", .text = "0.5"}}};
constexpr std::array<BlockDecl<Probe>, 13> probe_blocks {{
    {.id = "l0", .kernel = Kernel::lag, .params = t1, .state = "s0"},
    {.id = "l1", .kernel = Kernel::lag, .params = t2, .state = "s1"},
    {.id = "l2", .kernel = Kernel::lag, .params = t3, .state = "s2"},
    {.id = "l3", .kernel = Kernel::lag, .params = t4, .state = "s3"},
    {.id = "l4", .kernel = Kernel::lag, .params = t5, .state = "s4"},
    {.id = "l5", .kernel = Kernel::lag, .params = t1, .state = "s5"},
    {.id = "l6", .kernel = Kernel::lag, .params = t2, .state = "s6"},
    {.id = "l7", .kernel = Kernel::lag, .params = t3, .state = "s7"},
    {.id = "l8", .kernel = Kernel::lag, .params = t4, .state = "s8"},
    {.id = "l9", .kernel = Kernel::lag, .params = t5, .state = "s9"},
    {.id = "sa", .kernel = Kernel::sum, .signs = "+++++"},
    {.id = "sb", .kernel = Kernel::sum, .signs = "+++++"},
    {.id = "st", .kernel = Kernel::sum, .signs = "+-"},
}};
constexpr std::array<EdgeDecl, 23> probe_edges {{
    {.from = "pe", .to = "l0.in"},      {.from = "pm", .to = "l1.in"},
    {.from = "pacc", .to = "l2.in"},    {.from = "ifd", .to = "l3.in"},
    {.from = "vre", .to = "l4.in"},     {.from = "vim", .to = "l5.in"},
    {.from = "ire", .to = "l6.in"},     {.from = "iim", .to = "l7.in"},
    {.from = "f", .to = "l8.in"},       {.from = "vt", .to = "l9.in"},
    {.from = "l0.out", .to = "sa.in"},  {.from = "l1.out", .to = "sa.in2"},
    {.from = "l2.out", .to = "sa.in3"}, {.from = "l3.out", .to = "sa.in4"},
    {.from = "l4.out", .to = "sa.in5"}, {.from = "l5.out", .to = "sb.in"},
    {.from = "l6.out", .to = "sb.in2"}, {.from = "l7.out", .to = "sb.in3"},
    {.from = "l8.out", .to = "sb.in4"}, {.from = "l9.out", .to = "sb.in5"},
    {.from = "sa.out", .to = "st.in"},  {.from = "sb.out", .to = "st.in2"},
    {.from = "st.out", .to = "y"},
}};
constexpr GraphDecl<Probe> probe_graph {.model = "probe",
                                        .fields = probe_fields,
                                        .inputs = probe_in,
                                        .outputs = probe_out,
                                        .blocks = probe_blocks,
                                        .edges = probe_edges};
static_assert(graph_ok(probe_graph));

// ICON-style input selection: ics = 1..5
constexpr std::array<std::string_view, 6> sel_choices {
    "machine.dw",
    "bus.df",
    "machine.pe",
    "machine.pacc",
    "machine.vt",
    "",
};
constexpr std::array<SignalDecl, 1> sel_in {{
    {.id = "u",
     .endpoint = "select",
     .param = "tf",
     .select = "ics",
     .choices = sel_choices},
}};
constexpr std::array<BlockDecl<Probe>, 1> sel_blocks {{
    {.id = "l", .kernel = Kernel::lag, .params = t1, .state = "x"},
}};
constexpr std::array<EdgeDecl, 2> sel_edges {{
    {.from = "u", .to = "l.in"},
    {.from = "l.out", .to = "y"},
}};
constexpr GraphDecl<Probe> sel_graph {.model = "sel",
                                      .fields = probe_fields,
                                      .inputs = sel_in,
                                      .outputs = probe_out,
                                      .blocks = sel_blocks,
                                      .edges = sel_edges};
static_assert(graph_ok(sel_graph));

// an integrating (isochronous) governor: x' = ki (pref − Δω), Pm = x
constexpr std::array<SignalDecl, 2> igov_in {{
    {.id = "pref", .endpoint = "init"},
    {.id = "dw", .endpoint = "machine.dw"},
}};
constexpr std::array<SignalDecl, 1> igov_out {{
    {.id = "pm", .endpoint = "machine.pm"},
}};
constexpr std::array<ParamDecl<Probe>, 1> igov_int {{
    {.name = "k", .text = "ki"},
}};
constexpr std::array<BlockDecl<Probe>, 2> igov_blocks {{
    {.id = "e", .kernel = Kernel::sum, .signs = "+-"},
    {.id = "int",
     .kernel = Kernel::integrator,
     .params = igov_int,
     .limit = LimitKind::nonwindup,
     .lim_min = {.name = "min", .text = "vmin"},
     .lim_max = {.name = "max", .text = "vmax"},
     .state = "x"},
}};
constexpr std::array<EdgeDecl, 4> igov_edges {{
    {.from = "pref", .to = "e.in"},
    {.from = "dw", .to = "e.in2"},
    {.from = "e.out", .to = "int.in"},
    {.from = "int.out", .to = "pm"},
}};
constexpr GraphDecl<Probe> igov_graph {.model = "igov",
                                       .fields = probe_fields,
                                       .inputs = igov_in,
                                       .outputs = igov_out,
                                       .blocks = igov_blocks,
                                       .edges = igov_edges};
static_assert(graph_ok(igov_graph));

std::expected<std::unique_ptr<Simulation>, std::string> build_all(
    std::vector<std::pair<const GraphDecl<Probe>*, Probe>> devs)
{
  return gtopt::stab::test::build_k_all(
      gtopt::stab::test::with_graph_devices(std::move(devs)));
}

Probe probe(std::string name, Uid gen, double ics = 1.0)
{
  return {.name = std::move(name), .generator = gen, .ics = ics};
}

}  // namespace

TEST_CASE(  // NOLINT
    "Block graph sources: Jacobian vs finite differences, every endpoint")
{
  // GENROU (2), sixth order (3), GENSAL (6): every machine with a field;
  // ics 1..5 of the selector; the integrating governor on GENSAL
  std::vector<std::pair<const GraphDecl<Probe>*, Probe>> devs {
      {&probe_graph, probe("q2", 2)},
      {&probe_graph, probe("q3", 3)},
      {&probe_graph, probe("q6", 6)},
      {&igov_graph, probe("i6", 6)},
  };
  for (int k = 1; k <= 5; ++k) {
    devs.emplace_back(&sel_graph, probe(std::format("sel{}", k), 2, k));
  }
  auto sim = build_all(devs);
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  CHECK((*sim)->init_residual() < 1e-8);
  check_case(**sim);

  SUBCASE("each mode of the integrator's non-windup limits")
  {
    auto& pb = (*sim)->problem();
    int checked = 0;
    for (int k = 0; k < pb.num_roots(); ++k) {
      auto s2 = build_all(devs);
      REQUIRE(s2.has_value());
      auto& p2 = (*s2)->problem();
      const auto [dev, local] = p2.root_owner(RootIdx {k});
      REQUIRE(dev != nullptr);
      if (dev->name() != "i6") {
        continue;
      }
      std::vector<double> z((*s2)->initial_state().begin(),
                            (*s2)->initial_state().end());
      CHECK(p2.on_root(RootIdx {k}, 0.0, z));
      check_fd(p2, z, 0.0);
      ++checked;
    }
    CHECK(checked == 2);
  }
}

TEST_CASE("Block graph sources: steady state and selection")  // NOLINT
{
  SUBCASE("ICON selection resolves at build time")
  {
    for (const auto& [ics, ep] :
         std::vector<std::pair<double, std::string_view>> {{1, "machine.dw"},
                                                           {2, "bus.df"},
                                                           {3, "machine.pe"},
                                                           {4, "machine.pacc"},
                                                           {5, "machine.vt"}})
    {
      const auto cg = compile_graph(sel_graph, probe("s", 2, ics));
      CHECK(cg.input_endpoint.front() == ep);
    }
    CHECK_THROWS_AS((void)compile_graph(sel_graph, probe("s", 2, 6)),
                    std::invalid_argument);
    CHECK_THROWS_AS((void)compile_graph(sel_graph, probe("s", 2, 1.5)),
                    std::invalid_argument);
    const auto bad = build_all({{&sel_graph, probe("s", 2, 7)}});
    REQUIRE_FALSE(bad.has_value());
    CHECK(bad.error().contains("ics = 7 is not supported"));
    CHECK(bad.error().contains("2 (bus.df)"));
  }
  SUBCASE("machine.ifd on a machine without field winding is an error")
  {
    const auto bad = build_all({{&probe_graph, probe("q5", 5)}});
    REQUIRE_FALSE(bad.has_value());
    CHECK(bad.error().contains("machine.ifd"));
    CHECK(bad.error().contains("gencls"));
  }
  SUBCASE("steady state: sources hold, the integrator governor holds Pm0")
  {
    auto sim = build_all({{&probe_graph, probe("q2", 2)},
                          {&igov_graph, probe("i6", 6)},
                          {&sel_graph, probe("sel2", 2, 2)}});
    REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
    // at the steady state Pacc and the selector (bus.df) are 0, the
    // lag of bus.f is 1 [p.u.]
    for (const auto* name : {"q2.s2", "q2.s8", "sel2.x"}) {
      CAPTURE(name);
      REQUIRE((*sim)->var_index(name) >= 0);
    }
    // q2 (bus.f) and sel2 (bus.df) on the same bus and tf share ONE
    // measurement device; no per-input state any more
    int meters = 0;
    for (const auto& d : (*sim)->problem().devices()) {
      meters += d->model() == "bus_frequency" ? 1 : 0;
    }
    CHECK(meters == 1);
    CHECK((*sim)->var_index("q2.f_ang") < 0);
    const auto z0 = (*sim)->initial_state();
    const auto at = [&](std::string_view n)
    { return z0[static_cast<std::size_t>((*sim)->var_index(n))]; };
    CHECK(at("q2.s2") == doctest::Approx(0.0).epsilon(1e-9));
    CHECK(at("q2.s8") == doctest::Approx(1.0).epsilon(1e-12));
    CHECK(at("sel2.x") == doctest::Approx(0.0).epsilon(1e-12));
    SimulationOptions opts;
    opts.t_end = 1.0;
    opts.output_dt = 0.1;
    Trajectory traj;
    const auto rep = (*sim)->run(opts, traj);
    REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
    const int xi = traj.column("i6.x");
    REQUIRE(xi >= 0);
    const auto xs = traj.series("i6.x");
    CHECK(xs.back() == doctest::Approx(xs.front()).epsilon(1e-8));
    const auto f = traj.series("q2.s8");
    CHECK(std::abs(f.back() - 1.0) < 1e-8);
  }
}
