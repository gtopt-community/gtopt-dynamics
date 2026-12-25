// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * Block-graph controllers (model_registry.hpp, block_diagram_dae.hpp):
 *  - every registered declaration is well formed; malformed ones are
 *    caught (dangling ports, unknown fields, algebraic loops, ...);
 *  - field tables agree with the daw contracts (schema registry);
 *  - the schema block diagram follows gui/docs/block-graph-schema.md;
 *  - REFACTOR EQUIVALENCE: every shipped case, every integrator, with
 *    and without a fault, gives the same trajectory bit for bit (==) with
 *    the legacy hand-written controllers and with the block graphs.
 */
#include <algorithm>
#include <array>
#include <cstddef>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <daw/json/daw_json_link.h>
#include <doctest/doctest.h>
#include <gtopt_stability/json/json_schema.hpp>
#include <gtopt_stability/models/block_diagram_dae.hpp>
#include <gtopt_stability/models/block_graph.hpp>
#include <gtopt_stability/models/model_registry.hpp>
#include <gtopt_stability/schema.hpp>
#include <gtopt_stability/simulation.hpp>

#include "error_of.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::load_case;

namespace
{

// ---- a toy parameter struct for malformed declarations -------------------

struct Toy
{
  double k {2.0};
  double t {0.5};
};

constexpr std::array<FieldDecl<Toy>, 2> toy_fields {{
    {.name = "k", .get = [](const Toy& p) { return p.k; }},
    {.name = "t", .get = [](const Toy& p) { return p.t; }},
}};
constexpr std::array<SignalDecl, 1> toy_in {{
    {.id = "u", .endpoint = "machine.dw"},
}};
constexpr std::array<SignalDecl, 1> toy_out {{
    {.id = "y", .endpoint = "slot.exciter.vs"},
}};
constexpr std::array<ParamDecl<Toy>, 2> toy_lag {{
    {.name = "k", .text = "k"},
    {.name = "t", .text = "t"},
}};
constexpr std::array<ParamDecl<Toy>, 1> toy_gain {{
    {.name = "k", .text = "k"},
}};

// a well-formed graph: u -> lag -> y
constexpr std::array<BlockDecl<Toy>, 1> ok_blocks {{
    {.id = "lag", .kernel = Kernel::lag, .params = toy_lag, .state = "x"},
}};
constexpr std::array<EdgeDecl, 2> ok_edges {{
    {.from = "u", .to = "lag.in"},
    {.from = "lag.out", .to = "y"},
}};
constexpr GraphDecl<Toy> ok_graph {.model = "toy",
                                   .fields = toy_fields,
                                   .inputs = toy_in,
                                   .outputs = toy_out,
                                   .blocks = ok_blocks,
                                   .edges = ok_edges};
static_assert(graph_ok(ok_graph));

// an unknown field name in a parameter
constexpr std::array<ParamDecl<Toy>, 2> bad_field_params {{
    {.name = "k", .text = "kk"},
    {.name = "t", .text = "t"},
}};
constexpr std::array<BlockDecl<Toy>, 1> bad_field_blocks {{
    {.id = "lag",
     .kernel = Kernel::lag,
     .params = bad_field_params,
     .state = "x"},
}};
constexpr GraphDecl<Toy> bad_field {.model = "toy",
                                    .fields = toy_fields,
                                    .inputs = toy_in,
                                    .outputs = toy_out,
                                    .blocks = bad_field_blocks,
                                    .edges = ok_edges};
static_assert(!graph_ok(bad_field));

// an "=expression" the engine reads, without its value function
constexpr std::array<ParamDecl<Toy>, 2> bad_expr_params {{
    {.name = "k", .text = "=2*k"},
    {.name = "t", .text = "t"},
}};
constexpr std::array<BlockDecl<Toy>, 1> bad_expr_blocks {{
    {.id = "lag",
     .kernel = Kernel::lag,
     .params = bad_expr_params,
     .state = "x"},
}};
constexpr GraphDecl<Toy> bad_expr {.model = "toy",
                                   .fields = toy_fields,
                                   .inputs = toy_in,
                                   .outputs = toy_out,
                                   .blocks = bad_expr_blocks,
                                   .edges = ok_edges};
static_assert(!graph_ok(bad_expr));

// a dangling edge (port that does not exist) and an unwired port
constexpr std::array<EdgeDecl, 2> dangling_edges {{
    {.from = "u", .to = "lag.in2"},
    {.from = "lag.out", .to = "y"},
}};
constexpr GraphDecl<Toy> dangling {.model = "toy",
                                   .fields = toy_fields,
                                   .inputs = toy_in,
                                   .outputs = toy_out,
                                   .blocks = ok_blocks,
                                   .edges = dangling_edges};
static_assert(!graph_ok(dangling));

// an algebraic loop: sum -> gain -> sum, no state on the cycle
constexpr std::array<BlockDecl<Toy>, 2> loop_blocks {{
    {.id = "sum", .kernel = Kernel::sum, .signs = "+-"},
    {.id = "g", .kernel = Kernel::gain, .params = toy_gain},
}};
constexpr std::array<EdgeDecl, 4> loop_edges {{
    {.from = "u", .to = "sum.in"},
    {.from = "g.out", .to = "sum.in2"},
    {.from = "sum.out", .to = "g.in"},
    {.from = "g.out", .to = "y"},
}};
constexpr GraphDecl<Toy> loop {.model = "toy",
                               .fields = toy_fields,
                               .inputs = toy_in,
                               .outputs = toy_out,
                               .blocks = loop_blocks,
                               .edges = loop_edges};
static_assert(!graph_ok(loop));

// the same loop broken by a state (lag instead of gain) is fine
constexpr std::array<BlockDecl<Toy>, 2> noloop_blocks {{
    {.id = "sum", .kernel = Kernel::sum, .signs = "+-"},
    {.id = "g", .kernel = Kernel::lag, .params = toy_lag, .state = "x"},
}};
constexpr GraphDecl<Toy> noloop {.model = "toy",
                                 .fields = toy_fields,
                                 .inputs = toy_in,
                                 .outputs = toy_out,
                                 .blocks = noloop_blocks,
                                 .edges = loop_edges};
static_assert(graph_ok(noloop));

// source endpoints: unknown, bus.f without its filter T, select without
// a field / with a bad choice
constexpr std::array<SignalDecl, 1> bad_src_in {{
    {.id = "u", .endpoint = "machine.speed"},
}};
constexpr std::array<SignalDecl, 1> f_no_param_in {{
    {.id = "u", .endpoint = "bus.f"},
}};
constexpr std::array<std::string_view, 2> bad_choices {"machine.dw",
                                                       "machine.efd"};
constexpr std::array<SignalDecl, 1> bad_select_in {{
    {.id = "u", .endpoint = "select", .select = "ics", .choices = bad_choices},
}};
constexpr std::array<SignalDecl, 1> bad_sink_out {{
    {.id = "y", .endpoint = "machine.vt"},
}};
template<std::size_t N>
constexpr GraphDecl<Toy> with_io(const std::array<SignalDecl, N>& in,
                                 std::span<const SignalDecl> out = toy_out)
{
  return {.model = "toy",
          .fields = toy_fields,
          .inputs = in,
          .outputs = out,
          .blocks = ok_blocks,
          .edges = ok_edges};
}
static_assert(!graph_ok(with_io(bad_src_in)));
static_assert(!graph_ok(with_io(f_no_param_in)));
static_assert(!graph_ok(with_io(bad_select_in)));
static_assert(!graph_ok(with_io(toy_in, bad_sink_out)));
constexpr std::array<SignalDecl, 1> f_in {{
    {.id = "u", .endpoint = "bus.f", .param = "t"},
}};
static_assert(graph_ok(with_io(f_in)));

template<class P>
std::vector<std::string> problems(const GraphDecl<P>& g)
{
  std::vector<std::string> out;
  visit_graph_problems(
      g,
      [&out](std::string_view what, std::string_view where)
      { out.push_back(std::string {what} + ": " + std::string {where}); });
  return out;
}

bool mentions(const std::vector<std::string>& v, std::string_view s)
{
  return std::ranges::any_of(
      v, [s](const std::string& x) { return x.contains(s); });
}

/// Shipped cases with controllers (and the controller-free ones: the
/// network and machine path must not change either).
std::vector<std::pair<std::string, std::string>> equivalence_cases()
{
  return {
      {"psd_omib/omib.json", "psd_omib/omib.dyn.json"},
      {"psd_three_bus/three_bus.json", "psd_three_bus/genrou.dyn.json"},
      {"psd_three_bus/three_bus.json", "psd_three_bus/sexs.dyn.json"},
      {"kundur_k2a/k2a.json", "kundur_k2a/k2a.dyn.json"},
      {"ieee9_classical/ieee9.json", "ieee9_classical/ieee9.dyn.json"},
      {"pf2gtopt_wscc9/nine_bus_avr_pss.net.json",
       "pf2gtopt_wscc9/nine_bus_avr_pss.dyn.json"},
  };
}

struct Run
{
  Trajectory traj {};
  RunReport rep {};
};

/// `holds` false: DaeOptions::root_hold and mode_hold off, the decisions
/// of the legacy devices (which declare no hold) on both sides.
Run run_with(const test::LoadedCase& c,
             ControllerImpl impl,
             const std::string& solver,
             double t_end,
             bool holds = true)
{
  auto sim = Simulation::build(c.net, c.dyn, {.controllers = impl});
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  SimulationOptions opts;
  opts.solver = solver;
  opts.t_end = t_end;
  opts.output_dt = 0.01;
  opts.dae.root_hold = holds;
  opts.dae.mode_hold = holds;
  Run r;
  auto rep = (*sim)->run(opts, r.traj);
  REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
  r.rep = *rep;
  return r;
}

}  // namespace

TEST_CASE("Block graph declarations are checked")  // NOLINT
{
  SUBCASE("every registered graph is well formed")
  {
    int graphs = 0;
    for (const auto& k : model_registry()) {
      if (k.graph_problems != nullptr) {
        ++graphs;
        const auto p = k.graph_problems();
        // the message is built on success too (-s): never p.front() there
        const std::string first = p.empty() ? std::string {} : p.front();
        CAPTURE(k.name);
        CHECK_MESSAGE(p.empty(), first);
      }
    }
    // 15 + the 11 graphs of OpenIPSL wave 1 + the 4 excitation limiters
    // + REEC_C and REEC_D + IEEEG3
    CHECK(graphs == 33);
  }
  SUBCASE("malformed declarations name the problem")
  {
    CHECK(problems(ok_graph).empty());
    CHECK(mentions(problems(bad_field), "parameter text"));
    CHECK(mentions(problems(bad_expr), "parameter text"));
    const auto d = problems(dangling);
    CHECK(mentions(d, "edge target"));
    CHECK(mentions(d, "not wired exactly once"));
    CHECK(mentions(problems(loop), "algebraic loop"));
    CHECK(mentions(problems(with_io(bad_src_in)), "unknown source endpoint"));
    CHECK(mentions(problems(with_io(f_no_param_in)),
                   "bus.f / bus.df need param"));
    CHECK(mentions(problems(with_io(bad_select_in)),
                   "select needs an integer field"));
    CHECK(mentions(problems(with_io(bad_select_in)),
                   "select choice is not a source endpoint"));
    CHECK(mentions(problems(with_io(toy_in, bad_sink_out)),
                   "unknown sink endpoint"));
    CHECK(problems(noloop).empty());
  }
}

TEST_CASE("Block graph field tables match the contracts")  // NOLINT
{
  const auto reg = make_schema_registry();
  for (const auto& k : model_registry()) {
    if (k.field_names == nullptr) {
      continue;
    }
    CAPTURE(k.name);
    const SchemaModel* model = nullptr;
    for (const auto& d : reg.documents) {
      for (const auto& m : d.models) {
        if (m.key == k.array) {
          model = &m;
        }
      }
    }
    REQUIRE(model != nullptr);
    CHECK(model->role == to_string(k.role));
    const auto is_field = [&](std::string_view n)
    {
      return std::ranges::any_of(model->fields,
                                 [n](const auto& f) { return f.name == n; });
    };
    for (const auto n : k.field_names()) {
      CAPTURE(n);
      CHECK(is_field(n));
    }
    // and every parameter / limit the diagram names is one of them --
    // a record field or a derived field of the graph table (REEC_D
    // binds its VDL table points vq1.. vq10, derived from the record
    // arrays; the engine resolves bindings through the graph table)
    const auto all_fields = k.field_names_all != nullptr ? k.field_names_all()
                                                         : k.field_names();
    const auto is_graph_field = [&](std::string_view n)
    {
      return std::ranges::find(all_fields, n) != all_fields.end();
    };
    REQUIRE(model->blocks.has_value());
    for (const auto& b : model->blocks.value_or(SchemaBlockGraph {}).blocks) {
      for (const auto& [name, text] : b.params) {
        // literals are values, not field references (the library form of
        // what a table wrote as "=1"; an expression starts with '=')
        if (!text.starts_with('=') && !graph_detail::is_number(text)) {
          CAPTURE(text);
          const bool names_a_field = is_field(text) || is_graph_field(text);
          CHECK(names_a_field);
        }
      }
    }
  }
}

TEST_CASE("Schema block diagram of SEXS follows the GUI shape")  // NOLINT
{
  const auto opt = schema_block_graph("sexs");
  REQUIRE(opt.has_value());
  const auto g = opt.value_or(SchemaBlockGraph {});
  CHECK(g.version == 1);
  // vt, vref, the PSS slot, then the excitation-limiter slots: VOEL,
  // VUEL, VSCL at the summing point, VOEL / VUEL at the take-over gates
  REQUIRE(g.inputs.size() == 8);
  CHECK(g.inputs[0].id == "vt");
  CHECK(g.inputs[0].source.value_or("") == "machine.vt");
  CHECK(g.inputs[2].source.value_or("") == "slot.pss.vs");
  CHECK(g.inputs[2].optional.value_or(false));
  for (std::size_t i = 3; i < g.inputs.size(); ++i) {
    CAPTURE(g.inputs[i].id);
    CHECK(g.inputs[i].optional.value_or(false));
  }
  CHECK(g.inputs[3].source.value_or("") == "slot.oel.voel");
  CHECK(g.inputs[4].source.value_or("") == "slot.uel.vuel");
  CHECK(g.inputs[5].source.value_or("") == "slot.scl.vscl");
  CHECK(g.inputs[6].source.value_or("") == "slot.oel.voel_g");
  CHECK(g.inputs[7].source.value_or("") == "slot.uel.vuel_g");
  REQUIRE(g.outputs.size() == 1);
  CHECK(g.outputs[0].sink.value_or("") == "machine.efd");
  REQUIRE(g.blocks.size() == 5);
  const auto& sum = g.blocks[0];
  CHECK(sum.type == "sum");
  CHECK(sum.signs.value_or("") == "+-++++");
  CHECK(sum.inputs.value_or(Array<Name> {})
        == Array<Name> {"vref", "vt", "vs", "voel", "vuel", "vscl"});
  const auto& ll = g.blocks[1];
  CHECK(ll.type == "lead_lag");
  CHECK(ll.params.at("t1") == "=ta_tb*tb");
  CHECK(ll.params.at("t2") == "tb");
  CHECK_FALSE(ll.params.contains("ratio"));  // engine only
  const auto& exc = g.blocks[2];
  CHECK(exc.type == "lag");
  CHECK(exc.params.at("k") == "k");
  CHECK(exc.params.at("t") == "te");
  const auto lim = exc.limits.value_or(SchemaBlockLimits {});
  CHECK(lim.min.value_or("") == "emin");
  CHECK(lim.max.value_or("") == "emax");
  CHECK(lim.kind.value_or("") == "nonwindup");
  CHECK(exc.state.value_or("") == "efd");
  CHECK(g.blocks[3].type == "max");  // the UEL take-over gate (HV)
  CHECK(g.blocks[4].type == "min");  // the OEL take-over gate (LV)
  REQUIRE_FALSE(g.edges.empty());
  CHECK(std::ranges::any_of(g.edges,
                            [](const auto& e)
                            { return e.from == "exc.out" && e.to == "efd"; }));
  // machines declare no diagram (yet)
  CHECK_FALSE(schema_block_graph("genrou").has_value());
}

TEST_CASE("Schema block diagram shows the init_fallback slots")  // NOLINT
{
  // REEC_A / REEC_B Pref and Qext: solved at initialisation until a plant
  // controller (REPC_A) drives them
  for (const auto* model : {"reeca", "reecb"}) {
    CAPTURE(model);
    const auto g = schema_block_graph(model).value_or(SchemaBlockGraph {});
    REQUIRE_FALSE(g.inputs.empty());
    std::vector<std::string> fallback;
    for (const auto& in : g.inputs) {
      if (in.init_fallback.value_or(false)) {
        fallback.emplace_back(in.id);
        CHECK(in.source.value_or("").starts_with("slot.plant_control."));
      } else {
        CHECK_FALSE(in.init_fallback.has_value());
      }
    }
    CHECK(fallback == std::vector<std::string> {"pref", "qext"});
  }
  // a plain slot input carries no flag
  const auto sexs = schema_block_graph("sexs").value_or(SchemaBlockGraph {});
  for (const auto& in : sexs.inputs) {
    CHECK_FALSE(in.init_fallback.has_value());
  }
}

TEST_CASE("Schema block diagram names the measured bus and line")  // NOLINT
{
  // REPC_A measures |V| / f at busr and P / Q / I at the line_end end of
  // the line `line`: describe_graph emits them, other inputs carry none
  const auto g = schema_block_graph("repca").value_or(SchemaBlockGraph {});
  REQUIRE_FALSE(g.inputs.empty());
  std::vector<std::string> at_bus;
  std::vector<std::string> at_branch;
  for (const auto& in : g.inputs) {
    CAPTURE(in.id);
    const auto source = in.source.value_or("");
    if (source.starts_with("bus.")) {
      at_bus.emplace_back(in.id);
      CHECK(in.bus.value_or("") == "busr");
      CHECK_FALSE(in.branch.has_value());
    } else if (source.starts_with("branch.")) {
      at_branch.emplace_back(in.id);
      CHECK(in.bus.value_or("") == "line_end");
      CHECK(in.branch.value_or("") == "line");
    } else {
      CHECK_FALSE(in.bus.has_value());
      CHECK_FALSE(in.branch.has_value());
    }
  }
  CHECK(at_bus == std::vector<std::string> {"vr", "vi", "vreg", "freq"});
  CHECK(at_branch == std::vector<std::string> {"ir", "ii", "pbr", "qbr"});
  for (const auto& out : g.outputs) {
    CHECK_FALSE(out.bus.has_value());
    CHECK_FALSE(out.branch.has_value());
  }

  // the JSON fields appear only when set
  const auto text = daw::json::to_json(g);
  CHECK(text.find(R"("bus":"busr")") != std::string::npos);
  CHECK(text.find(R"("branch":"line")") != std::string::npos);
  const auto sexs = daw::json::to_json(
      schema_block_graph("sexs").value_or(SchemaBlockGraph {}));
  CHECK(sexs.find(R"("bus":)") == std::string::npos);
  CHECK(sexs.find(R"("branch":)") == std::string::npos);
  const auto back = daw::json::from_json<SchemaBlockGraph>(text);
  REQUIRE(back.inputs.size() == g.inputs.size());
  for (std::size_t i = 0; i < g.inputs.size(); ++i) {
    CHECK(back.inputs[i].bus == g.inputs[i].bus);
    CHECK(back.inputs[i].branch == g.inputs[i].branch);
  }
}

TEST_CASE(  // NOLINT
    "Block graph controllers reproduce the legacy devices bit for bit")
{
  long modes = 0;  // limiter switches seen: the hybrid paths ran
  long runs = 0;
  const long newton0 = BlockDiagramDae::newton_init_count();
  for (const auto& [n, d] : equivalence_cases()) {
    for (const bool fault : {false, true}) {
      auto c = load_case(n, d);
      if (fault && c.dyn.event_array.empty()) {
        // drive the limiters: a bolted fault on a load bus, 100 ms
        const auto bus = c.net.demand_array.empty()
            ? c.net.bus_array.back().uid
            : c.net.demand_array.front().bus;
        c.dyn.event_array.push_back(Event {.uid = 901,
                                           .name = "f",
                                           .time = 0.5,
                                           .type = "bus_fault",
                                           .bus = bus,
                                           .r = 0.0,
                                           .x = 0.001});
        c.dyn.event_array.push_back(Event {.uid = 902,
                                           .name = "c",
                                           .time = 0.6,
                                           .type = "clear_fault",
                                           .bus = bus});
      } else if (fault) {
        continue;  // the case's own events already
      }
      for (const std::string solver : {"bdf", "trap", "cheb"}) {
        CAPTURE(d);
        CAPTURE(fault);
        CAPTURE(solver);
        const double t_end = 3.0;
        // the legacy path is the reference: root_hold / mode_hold are
        // declared by the block graphs only (BlockDiagramDae), so both
        // run without them; with them the graphs keep a decision inside
        // the re-arm band where the legacy device re-decides
        const auto a =
            run_with(c, ControllerImpl::legacy, solver, t_end, /*holds=*/false);
        const auto b = run_with(
            c, ControllerImpl::block_graph, solver, t_end, /*holds=*/false);
        REQUIRE(a.traj.names == b.traj.names);
        REQUIRE(a.traj.t.size() == b.traj.t.size());
        std::size_t differ = 0;
        for (std::size_t s = 0; s < a.traj.t.size(); ++s) {
          differ += a.traj.t[s] == b.traj.t[s] ? 0U : 1U;
          for (std::size_t i = 0; i < a.traj.z[s].size(); ++i) {
            differ += a.traj.z[s][i] == b.traj.z[s][i] ? 0U : 1U;
          }
        }
        CHECK(differ == 0);
        CHECK(a.rep.stats.steps == b.rep.stats.steps);
        CHECK(a.rep.stats.newton_iters == b.rep.stats.newton_iters);
        CHECK(a.rep.stats.factorizations == b.rep.stats.factorizations);
        CHECK(a.rep.stats.roots == b.rep.stats.roots);
        CHECK(a.rep.mode_events == b.rep.mode_events);
        modes += a.rep.mode_events;
        ++runs;
      }
    }
  }
  MESSAGE(runs << " runs, " << modes << " limiter mode events");
  CHECK(modes > 0);
  // the steady-state Newton is a fallback only: none of these uses it
  CHECK(BlockDiagramDae::newton_init_count() == newton0);
}
