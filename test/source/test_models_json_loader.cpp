// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * models.json loader (model_loader.hpp) and the P1 compile_graph guard
 * (block_diagram_dae.hpp):
 *  - a well-formed file loads and compiles to the expected structure,
 *    with CONs resolved per record through the pilot SexsParamResolver
 *    (and literals bound directly);
 *  - a bad file is rejected at the right pipeline step, every error
 *    naming the model and the reason: unknown format, unknown kernel,
 *    more than k_graph_max_blocks blocks, an edge to a block that does
 *    not exist, an unknown hook, a duplicate model (no shadowing);
 *  - a CON the resolver does not know is a compile error naming it;
 *  - a malformed declaration through the PUBLIC compile_graph throws
 *    std::invalid_argument (the audit 2026-12-11 P1: previously the
 *    compilation indexed -1 positions: UB).
 */
#include <array>
#include <cmath>
#include <format>
#include <limits>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt_stability/models/block_diagram_dae.hpp>
#include <gtopt_stability/models/model_loader.hpp>
#include <gtopt_stability/models/param_resolver.hpp>
#include <gtopt_stability/models/runtime_graph_check.hpp>

#include "error_of.hpp"

using namespace gtopt::stab;

namespace
{

/// The SEXS of the design (docs/design/modelos-como-datos.md §3), written
/// against the real kernel vocabulary: sum + lead_lag + lag(nonwindup),
/// mirroring the compiled sexs_graph (controller_graphs.cpp) minus its
/// gui-only =expression parameter.  A tiny second model binds a literal.
constexpr std::string_view k_models_ok = R"json(
{
  "format": "gtopt-stab-models/1",
  "model_array": [
    {
      "model": "sexs",
      "reference": "PSS/E SEXS (simplified excitation system), PSS/E Model Library",
      "target": "machine",
      "inputs": [
        {"id": "vt", "label": "|Vt|", "unit": "p.u.", "endpoint": "machine.vt"},
        {"id": "vref", "label": "Vref", "unit": "p.u.", "endpoint": "init"},
        {"id": "vs", "label": "Vs", "unit": "p.u.", "endpoint": "slot.pss.vs",
         "optional": true}
      ],
      "outputs": [
        {"id": "efd", "label": "Efd", "unit": "p.u.", "endpoint": "machine.efd"}
      ],
      "blocks": [
        {"id": "sum", "kernel": "sum", "signs": "+-+"},
        {"id": "leadlag", "kernel": "lead_lag",
         "params": {"t2": "tb", "ratio": "ta_tb"}, "state": "x1"},
        {"id": "exc", "kernel": "lag", "params": {"k": "k", "t": "te"},
         "limit": "nonwindup", "lim_min": "emin", "lim_max": "emax",
         "state": "efd"}
      ],
      "edges": [
        {"from": "vref", "to": "sum.in"},
        {"from": "vt", "to": "sum.in2"},
        {"from": "vs", "to": "sum.in3"},
        {"from": "sum.out", "to": "leadlag.in"},
        {"from": "leadlag.out", "to": "exc.in"},
        {"from": "exc.out", "to": "efd"}
      ]
    },
    {
      "model": "mini",
      "reference": "loader literal-parameter smoke test",
      "inputs": [{"id": "u", "endpoint": "init"}],
      "outputs": [{"id": "y", "endpoint": "slot.exciter.vs"}],
      "blocks": [{"id": "g", "kernel": "gain", "params": {"k": 2.5}}],
      "edges": [
        {"from": "u", "to": "g.in"},
        {"from": "g.out", "to": "y"}
      ]
    }
  ]
}
)json";

std::string replaced(std::string s, std::string_view from, std::string_view to)
{
  const auto pos = s.find(from);
  if (pos == std::string::npos) {
    throw std::logic_error("fixture must contain the replaced text");
  }
  s.replace(pos, from.size(), to);
  return s;
}

Sexs sexs_record()
{
  Sexs p {};
  p.ta_tb = 0.1;
  p.tb = 2.0;
  p.k = 50.0;
  p.te = 0.5;
  p.emin = -1.0;
  p.emax = 3.0;
  return p;
}

const CompiledBlock* block_of(const CompiledGraph& cg, std::string_view id)
{
  for (const auto& b : cg.blocks) {
    if (b.id == id) {
      return &b;
    }
  }
  return nullptr;
}

// ---- a toy parameter struct for the P1 guard tests -------------------------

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
constexpr std::array<EdgeDecl, 2> toy_edges {{
    {.from = "u", .to = "lag.in"},
    {.from = "lag.out", .to = "y"},
}};
constexpr std::array<BlockDecl<Toy>, 1> toy_ok_blocks {{
    {.id = "lag", .kernel = Kernel::lag, .params = toy_lag, .state = "x"},
}};
constexpr GraphDecl<Toy> toy_ok {.model = "toy",
                                 .fields = toy_fields,
                                 .inputs = toy_in,
                                 .outputs = toy_out,
                                 .blocks = toy_ok_blocks,
                                 .edges = toy_edges};
static_assert(graph_ok(toy_ok));

// a parameter name that is not one of the kernel's: kernel_param_index
// is -1 and the compilation wrote b.par[-1] (the audit's finding)
constexpr std::array<ParamDecl<Toy>, 2> toy_bad_par {{
    {.name = "kk", .text = "k"},
    {.name = "t", .text = "t"},
}};
constexpr std::array<BlockDecl<Toy>, 1> toy_bad_par_blocks {{
    {.id = "lag", .kernel = Kernel::lag, .params = toy_bad_par, .state = "x"},
}};
constexpr GraphDecl<Toy> toy_bad_param {.model = "toy",
                                        .fields = toy_fields,
                                        .inputs = toy_in,
                                        .outputs = toy_out,
                                        .blocks = toy_bad_par_blocks,
                                        .edges = toy_edges};
static_assert(!graph_ok(toy_bad_param));

// an edge to a block that does not exist: finish_compile indexed
// cg.blocks[-1]
constexpr std::array<EdgeDecl, 2> toy_dangling_edges {{
    {.from = "u", .to = "nosuch.in"},
    {.from = "lag.out", .to = "y"},
}};
constexpr GraphDecl<Toy> toy_dangling {.model = "toy",
                                       .fields = toy_fields,
                                       .inputs = toy_in,
                                       .outputs = toy_out,
                                       .blocks = toy_ok_blocks,
                                       .edges = toy_dangling_edges};
static_assert(!graph_ok(toy_dangling));

}  // namespace

TEST_CASE(
    "models_json loader: a well-formed file loads and compiles")  // NOLINT
{
  ModelLoader loader;
  const auto ok = loader.load_text("models.json", k_models_ok);
  REQUIRE_MESSAGE(ok.has_value(), gtopt::stab::test::error_of(ok));
  CHECK(loader.contains("sexs"));
  CHECK(loader.contains("mini"));
  CHECK(loader.models().size() == 2);

  SUBCASE("sexs compiles to the expected structure, CONs resolved")
  {
    const auto record = sexs_record();
    const auto cg = loader.compile("sexs", SexsParamResolver {record});
    REQUIRE_MESSAGE(cg.has_value(), gtopt::stab::test::error_of(cg));
    CHECK(cg->model == "sexs");
    CHECK(cg->inputs.size() == 3);
    CHECK(cg->outputs.size() == 1);
    CHECK(cg->input_endpoint.size() == 3);
    CHECK(cg->input_endpoint[0] == "machine.vt");
    CHECK(cg->input_endpoint[1] == "init");
    CHECK(cg->input_endpoint[2] == "slot.pss.vs");
    REQUIRE(cg->blocks.size() == 3);
    CHECK(cg->topo.size() == 3);
    CHECK(std::array {cg->topo[0], cg->topo[1], cg->topo[2]}
          == std::array {0, 1, 2});
    REQUIRE(cg->output_block.size() == 1);
    CHECK(cg->output_block[0] == 2);  // exc drives efd

    const auto* sum = block_of(*cg, "sum");
    REQUIRE(sum != nullptr);
    CHECK(sum->kernel == Kernel::sum);
    CHECK(sum->signs == "+-+");
    CHECK(sum->nin == 3);

    const auto* ll = block_of(*cg, "leadlag");
    REQUIRE(ll != nullptr);
    CHECK(ll->kernel == Kernel::lead_lag);
    CHECK(ll->state == "x1");
    CHECK(std::isnan(ll->par[0]));  // t1 is gui-only, as in the table
    CHECK(ll->par[1] == 2.0);  // t2 = tb
    CHECK(ll->par[2] == 0.1);  // ratio = ta_tb

    const auto* exc = block_of(*cg, "exc");
    REQUIRE(exc != nullptr);
    CHECK(exc->kernel == Kernel::lag);
    CHECK(exc->limit == LimitKind::nonwindup);
    CHECK(exc->par[0] == 50.0);  // k
    CHECK(exc->par[1] == 0.5);  // t = te
    CHECK(exc->vmin == -1.0);  // emin
    CHECK(exc->vmax == 3.0);  // emax
  }

  SUBCASE("a literal parameter binds without a resolver lookup")
  {
    const auto record = sexs_record();
    const auto cg = loader.compile("mini", SexsParamResolver {record});
    REQUIRE_MESSAGE(cg.has_value(), gtopt::stab::test::error_of(cg));
    REQUIRE(cg->blocks.size() == 1);
    CHECK(cg->blocks[0].par[0] == 2.5);
    CHECK(cg->topo == std::vector {0});
  }

  SUBCASE("the compile cache distinguishes records by resolved values")
  {
    const auto record = sexs_record();
    const auto a1 = loader.compile("sexs", SexsParamResolver {record});
    REQUIRE(a1.has_value());
    const auto a2 = loader.compile("sexs", SexsParamResolver {record});
    REQUIRE(a2.has_value());
    CHECK(a1->blocks.size() == a2->blocks.size());
    Sexs other = record;
    other.te = 1.5;
    const auto b = loader.compile("sexs", SexsParamResolver {other});
    REQUIRE(b.has_value());
    const auto* exc = block_of(*b, "exc");
    REQUIRE(exc != nullptr);
    CHECK(exc->par[1] == 1.5);
  }
}

TEST_CASE(
    "models_json loader: a bad file is rejected with the reason")  // NOLINT
{
  SUBCASE("unknown format")
  {
    ModelLoader loader;
    const auto r = loader.load_text("models.json",
                                    replaced(std::string {k_models_ok},
                                             "gtopt-stab-models/1",
                                             "gtopt-stab-models/9"));
    REQUIRE_FALSE(r.has_value());
    CHECK(r.error().contains("unsupported format 'gtopt-stab-models/9'"));
  }
  SUBCASE("unknown kernel")
  {
    ModelLoader loader;
    const auto r = loader.load_text(
        "models.json",
        replaced(std::string {k_models_ok}, "\"lead_lag\"", "\"clamp\""));
    REQUIRE_FALSE(r.has_value());
    CHECK(r.error().contains("model 'sexs'"));
    CHECK(r.error().contains("unknown kernel 'clamp'"));
  }
  SUBCASE("more than k_graph_max_blocks blocks")
  {
    std::string blocks;
    for (int i = 0; i < static_cast<int>(k_graph_max_blocks) + 1; ++i) {
      blocks += std::format(
          R"({{"id": "b{}", "kernel": "gain", "params": {{"k": "k"}}}}, )", i);
    }
    const std::string text = std::format(
        R"({{"format": "gtopt-stab-models/1", "model_array": [{{
          "model": "fat", "reference": "limits test",
          "blocks": [{}]}}]}})",
        blocks);
    ModelLoader loader;
    const auto r = loader.load_text("models.json", text);
    REQUIRE_FALSE(r.has_value());
    CHECK(r.error().contains("model 'fat'"));
    CHECK(r.error().contains("too many blocks (65; 64 max)"));
  }
  SUBCASE("an edge to a block that does not exist")
  {
    ModelLoader loader;
    const auto r = loader.load_text(
        "models.json",
        replaced(std::string {k_models_ok}, "sum.in2", "nosuch.in2"));
    REQUIRE_FALSE(r.has_value());
    CHECK(r.error().contains("model 'sexs'"));
    CHECK(
        r.error().contains("edge target is neither an output nor "
                           "<block>.in<k>"));
  }
  SUBCASE("an unknown native hook")
  {
    ModelLoader loader;
    const auto r =
        loader.load_text("models.json",
                         replaced(std::string {k_models_ok},
                                  "\"edges\": [",
                                  "\"fanout\": \"repca_share\", \"edges\": ["));
    REQUIRE_FALSE(r.has_value());
    CHECK(r.error().contains("unknown hook 'repca_share'"));
  }
  SUBCASE("a duplicate model name is a load error (no shadowing)")
  {
    ModelLoader loader;
    REQUIRE(loader.load_text("models.json", k_models_ok).has_value());
    const auto r = loader.load_text("more.json", k_models_ok);
    REQUIRE_FALSE(r.has_value());
    CHECK(r.error().contains("model 'sexs' is already loaded"));
  }
  SUBCASE("a CON the resolver does not know, at compile, naming it")
  {
    ModelLoader loader;
    REQUIRE(loader.load_text("models.json", k_models_ok).has_value());
    ModelLoader bad;
    REQUIRE(bad.load_text("models.json",
                          replaced(std::string {k_models_ok},
                                   "\"t\": \"te\"",
                                   "\"t\": \"te2\""))
                .has_value());
    const auto record = sexs_record();
    const auto cg = bad.compile("sexs", SexsParamResolver {record});
    REQUIRE_FALSE(cg.has_value());
    CHECK(cg.error().contains("model 'sexs'"));
    CHECK(cg.error().contains("block 'exc' parameter 't'"));
    CHECK(cg.error().contains("unknown CON 'te2'"));
    // the good loader still compiles the good model
    CHECK(loader.compile("sexs", SexsParamResolver {record}).has_value());
  }
}

TEST_CASE(
    "models_json loader: compile_graph validates its input (P1)")  // NOLINT
{
  // the audit (2026-12-11): the compilation indexed -1 positions
  // (unknown kernel parameter -> par[-1]; edge to a missing block ->
  // blocks[-1]) when graph_ok had not run.  The public entry must throw
  // std::invalid_argument with the problems instead of the UB.
  const Toy toy {};
  CHECK_THROWS_AS(static_cast<void>(compile_graph(toy_bad_param, toy)),
                  std::invalid_argument);
  CHECK_THROWS_AS(static_cast<void>(compile_graph(toy_dangling, toy)),
                  std::invalid_argument);
  try {
    static_cast<void>(compile_graph(toy_bad_param, toy));
    FAIL("compile_graph accepted an unknown kernel parameter");
  } catch (const std::invalid_argument& e) {
    const std::string msg {e.what()};
    CHECK(msg.contains("model 'toy'"));
    CHECK(msg.contains("unknown kernel parameter"));
  }
  // a well-formed declaration still compiles
  const auto cg = compile_graph(toy_ok, toy);
  CHECK(cg.blocks.size() == 1);
}
