// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * Derived models (base + param_overrides) and the graphic layout layer
 * of models.json (docs/models-json.md):
 *  - a derived model resolves to the same compiled graph as its
 *    explicit twin (same blocks, same numbers), they share one compile
 *    cache entry, and a short simulation of both is bit-identical —
 *    with and without the layout, the engine sees the same graph;
 *  - chains resolve in postorder; cycles, depth over
 *    k_max_model_derivation_depth, overrides of unknown blocks /
 *    parameters and every layout rule are load errors naming the model;
 *  - a derived model inherits the base's layout, a declared entry
 *    merging field-wise over it;
 *  - a file with both features serializes back to JSON (to_json) and
 *    parses again to the same text (round trip).
 */
#include <cstddef>
#include <filesystem>
#include <format>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt/json/json_parse_policy.hpp>
#include <gtopt_stability/json/json_models.hpp>
#include <gtopt_stability/models/block_diagram_dae.hpp>
#include <gtopt_stability/models/model_loader.hpp>
#include <gtopt_stability/models/model_registry.hpp>
#include <gtopt_stability/models/param_resolver.hpp>
#include <gtopt_stability/simulation.hpp>

#include "error_of.hpp"
#include "jacobian_fd.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::error_of;

namespace
{

/// The SEXS of the loader tests, as a base model with a graphic layer,
/// plus its explicit twin (same graph, no layout) and a derived model
/// overriding one CON binding and one literal.
constexpr std::string_view k_family = R"json(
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
      ],
      "layout": {
        "canvas": {"w": 640, "h": 400, "grid": 20},
        "blocks": [
          {"id": "sum", "x": 40, "y": 160, "w": 48, "h": 48, "icon": "generic",
           "color": "#3060c0"},
          {"id": "leadlag", "x": 160, "y": 160, "w": 64, "h": 48,
           "icon": "generic", "color": "gray"},
          {"id": "exc", "x": 300, "y": 150, "w": 72, "h": 64,
           "icon": "exciter", "label": "SEXS", "color": "green", "rot": 90}
        ],
        "edges": [
          {"from": "sum.out", "to": "leadlag.in",
           "points": [{"x": 120, "y": 184}], "label": "e"},
          {"from": "leadlag.out", "to": "exc.in", "points": []}
        ]
      }
    },
    {
      "model": "sexs_twin",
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
      "model": "sexs_fast",
      "base": "sexs",
      "reference": "loader derived-model test: a faster SEXS",
      "param_overrides": {
        "exc": {"k": "k_fast", "t": 0.05}
      },
      "layout": {
        "blocks": [
          {"id": "exc", "x": 300, "y": 200, "color": "orange"}
        ]
      }
    }
  ]
}
)json";

/// The body of a minimal valid plain model (gain -> sum-with-state ->
/// output), for rejection and chain tests where the SEXS family is too
/// heavy; k_mini_model wraps it into a complete def, file_with adds a
/// layout member inside it.
constexpr std::string_view k_mini_model_body = R"json(
      "model": "mini",
      "reference": "derived-model test fixture",
      "inputs": [{"id": "u", "endpoint": "machine.vt"}],
      "outputs": [{"id": "y", "endpoint": "slot.exciter.vs"}],
      "blocks": [
        {"id": "g", "kernel": "gain", "params": {"k": 1}},
        {"id": "s", "kernel": "sum", "signs": "+", "state": "ys"}
      ],
      "edges": [
        {"from": "u", "to": "g.in"},
        {"from": "g.out", "to": "s.in"},
        {"from": "s.out", "to": "y"}
      ])json";

const std::string k_mini_model =
    std::format("{{{}}}", k_mini_model_body);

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

/// A CON the pilot SexsParamResolver does not know, for override tests.
class FastSexsResolver final : public ParamResolver
{
public:
  explicit FastSexsResolver(const Sexs& record, double k_fast)
      : m_rec_(&record)
      , m_k_fast_(k_fast)
  {
  }

  [[nodiscard]] std::optional<double> find(std::string_view name) const override
  {
    if (name == "k_fast") {
      return m_k_fast_;
    }
    return SexsParamResolver {*m_rec_}.find(name);
  }

private:
  const Sexs* m_rec_;
  double m_k_fast_;
};

const CompiledBlock* block_of(const CompiledGraph& cg, std::string_view id)
{
  for (const auto& b : cg.blocks) {
    if (b.id == id) {
      return &b;
    }
  }
  return nullptr;
}

const BlockLayout* layout_block(const RuntimeGraph& g, std::string_view id)
{
  for (const auto& b : g.layout.blocks) {
    if (b.id == id) {
      return &b;
    }
  }
  return nullptr;
}

/// One genrou (G2 of the shared case) plus a loader-built SEXS through
/// extra_controllers: the same wiring a sexs_array record gets, with a
/// compiled graph that came from a models.json model.  `loader` must
/// outlive the returned simulation (the graph's views point into it).
std::expected<std::unique_ptr<Simulation>, std::string> build_sexs_sim(
    ModelLoader& loader, std::string_view model, const ParamResolver& resolver)
{
  auto net = parse_network_case(gtopt::stab::test::k_all_net);
  if (!net) {
    return std::unexpected(error_of(net));
  }
  const std::string dyn_text = R"({
    "gencls_array": [
      {"uid": 1, "name": "c2", "generator": 2, "mbase": 150, "h": 5.0,
       "d": 0.5, "xdp": 0.3},
      {"uid": 2, "name": "c3", "generator": 3, "mbase": 120, "h": 6.0,
       "xdp": 0.3},
      {"uid": 3, "name": "c5", "generator": 5, "mbase": 80, "h": 4.0,
       "xdp": 0.25},
      {"uid": 4, "name": "c6", "generator": 6, "mbase": 90, "h": 3.5,
       "xdp": 0.2}],
    "event_array": [
      {"uid": 1, "name": "f", "time": 0.2, "type": "bus_fault", "bus": 4,
       "x": 0.05},
      {"uid": 2, "name": "c", "time": 0.3, "type": "clear_fault", "bus": 4}]
  })";
  auto dyn = parse_dynamic_system(dyn_text);
  if (!dyn) {
    return std::unexpected(error_of(dyn));
  }
  BuildOptions o;
  o.extra_controllers =
      [&loader, model, &resolver](
          ControllerBuild& cb) -> std::expected<void, std::string>
  {
    auto src = bound_source("machine", 2, model, cb);
    if (!src) {
      return std::unexpected(src.error());
    }
    auto compiled = loader.compile(model, resolver);
    if (!compiled) {
      return std::unexpected(compiled.error());
    }
    auto dev = std::make_unique<BlockDiagramDae>(
        *cb.ctx, std::string(model), std::move(*compiled), **src);
    cb.built.push_back({.generator = 2,
                        .role = ModelRole::exciter,
                        .device = dev.get(),
                        .uid = 700});
    cb.problem->add_device(std::move(dev));
    return {};
  };
  return Simulation::build(*net, *dyn, o);
}

}  // namespace

TEST_CASE("models_json derived models: resolution, twin equality, cache")  // NOLINT
{
  ModelLoader loader;
  const auto ok = loader.load_text("models.json", k_family);
  REQUIRE_MESSAGE(ok.has_value(), error_of(ok));
  REQUIRE(loader.contains("sexs"));
  REQUIRE(loader.contains("sexs_twin"));
  REQUIRE(loader.contains("sexs_fast"));

  SUBCASE("the derived model compiles to the base's structure, overridden numbers")
  {
    const auto record = sexs_record();
    FastSexsResolver resolver {record, 80.0};
    const auto want = loader.compile("sexs", SexsParamResolver {record});
    REQUIRE_MESSAGE(want.has_value(), error_of(want));
    const auto fast = loader.compile("sexs_fast", resolver);
    REQUIRE_MESSAGE(fast.has_value(), error_of(fast));
    CHECK(fast->model == "sexs_fast");
    CHECK(fast->inputs.size() == want->inputs.size());
    CHECK(fast->outputs.size() == want->outputs.size());
    REQUIRE(fast->blocks.size() == want->blocks.size());
    CHECK(fast->blocks[0].id == want->blocks[0].id);
    CHECK(fast->blocks[0].kernel == want->blocks[0].kernel);
    CHECK(fast->blocks[1].par[1] == want->blocks[1].par[1]);  // t2 = tb
    // overridden: k rebound to another CON, t to a literal
    const auto* exc = block_of(*fast, "exc");
    REQUIRE(exc != nullptr);
    CHECK(exc->par[0] == 80.0);  // k_fast
    CHECK(exc->par[1] == 0.05);  // literal
    CHECK(exc->vmin == -1.0);  // limits inherited
    CHECK(exc->vmax == 3.0);
    // the base still holds its own numbers
    const auto* base_exc = block_of(*want, "exc");
    REQUIRE(base_exc != nullptr);
    CHECK(base_exc->par[0] == 50.0);
  }

  SUBCASE("a derived model and its explicit twin share the cache")
  {
    const auto record = sexs_record();
    const auto a = loader.compile("sexs_twin", SexsParamResolver {record});
    REQUIRE_MESSAGE(a.has_value(), error_of(a));
    CHECK(loader.compiled_cache_size() == 1);
    // "sexs" declares a layout but the resolved graph is the same:
    // same cache entry, and the copy names the requested model
    const auto b = loader.compile("sexs", SexsParamResolver {record});
    REQUIRE_MESSAGE(b.has_value(), error_of(b));
    CHECK(loader.compiled_cache_size() == 1);
    CHECK(b->model == "sexs");
    // a different record resolves to different numbers: a second entry
    Sexs other = record;
    other.te = 1.5;
    const auto c = loader.compile("sexs", SexsParamResolver {other});
    REQUIRE_MESSAGE(c.has_value(), error_of(c));
    CHECK(loader.compiled_cache_size() == 2);
  }

  SUBCASE("chains: a derived model may be the base of another")
  {
    std::string text {k_family};
    const auto pos = text.rfind("]");
    text.replace(pos, 1, R"json(
    ,
    {
      "model": "sexs_faster",
      "base": "sexs_fast",
      "param_overrides": {"exc": {"k": "k_fast"}}
    }
  ])json");
    ModelLoader l2;
    const auto ok2 = l2.load_text("chain.json", text);
    REQUIRE_MESSAGE(ok2.has_value(), error_of(ok2));
    const auto record = sexs_record();
    FastSexsResolver resolver {record, 120.0};
    const auto cg = l2.compile("sexs_faster", resolver);
    REQUIRE_MESSAGE(cg.has_value(), error_of(cg));
    const auto* exc = block_of(*cg, "exc");
    REQUIRE(exc != nullptr);
    CHECK(exc->par[0] == 120.0);  // the chain's override wins
    CHECK(exc->par[1] == 0.05);  // the middle link's literal stays
  }

  SUBCASE("an extension and its explicit flat twin share one cache entry")
  {
    // mini_ext (derived, adds aux/y2, overrides g.k=7) and mini_ext_flat
    // (the same resolved graph written by hand): one fingerprint — and
    // the untouched base mixes differently
    const std::string text = std::format(
        R"({{
          "format": "gtopt-stab-models/1",
          "model_array": [
            {{{}}},
            {{
              "model": "mini_ext",
              "base": "mini",
              "param_overrides": {{"g": {{"k": 7}}}},
              "blocks": [{{"id": "aux", "kernel": "sum", "signs": "++"}}],
              "outputs": [{{"id": "y2", "endpoint": "slot.meter.aux"}}],
              "edges": [
                {{"from": "u", "to": "aux.in"}},
                {{"from": "g.out", "to": "aux.in2"}},
                {{"from": "aux.out", "to": "y2"}}
              ]
            }},
            {{
              "model": "mini_ext_flat",
              "reference": "derived-model test fixture",
              "inputs": [{{"id": "u", "endpoint": "machine.vt"}}],
              "outputs": [
                {{"id": "y", "endpoint": "slot.exciter.vs"}},
                {{"id": "y2", "endpoint": "slot.meter.aux"}}
              ],
              "blocks": [
                {{"id": "g", "kernel": "gain", "params": {{"k": 7}}}},
                {{"id": "s", "kernel": "sum", "signs": "+", "state": "ys"}},
                {{"id": "aux", "kernel": "sum", "signs": "++"}}
              ],
              "edges": [
                {{"from": "u", "to": "g.in"}},
                {{"from": "g.out", "to": "s.in"}},
                {{"from": "s.out", "to": "y"}},
                {{"from": "u", "to": "aux.in"}},
                {{"from": "g.out", "to": "aux.in2"}},
                {{"from": "aux.out", "to": "y2"}}
              ]
            }}
          ]
        }})",
        k_mini_model_body);
    ModelLoader l2;
    const auto ok2 = l2.load_text("ext.json", text);
    REQUIRE_MESSAGE(ok2.has_value(), error_of(ok2));
    const auto resolver = SexsParamResolver {sexs_record()};
    const auto ext = l2.compile("mini_ext", resolver);
    REQUIRE_MESSAGE(ext.has_value(), error_of(ext));
    CHECK(l2.compiled_cache_size() == 1);
    const auto flat = l2.compile("mini_ext_flat", resolver);
    REQUIRE_MESSAGE(flat.has_value(), error_of(flat));
    CHECK(l2.compiled_cache_size() == 1);  // the twin: same fingerprint
    CHECK(flat->model == "mini_ext_flat");
    const auto base = l2.compile("mini", resolver);
    REQUIRE_MESSAGE(base.has_value(), error_of(base));
    CHECK(l2.compiled_cache_size() == 2);  // the base mixes differently
  }

  SUBCASE("a base in an earlier file resolves (multi-file)")
  {
    const std::string base_file = std::format(
        R"({{"format": "gtopt-stab-models/1", "model_array": [{}]}})",
        k_mini_model);
    const std::string der_file = std::format(
        R"({{
          "format": "gtopt-stab-models/1",
          "model_array": [{{
            "model": "mini_fast",
            "base": "mini",
            "param_overrides": {{"g": {{"k": 2}}}}
          }}]
        }})");
    ModelLoader l2;
    const auto okb = l2.load_text("base.json", base_file);
    REQUIRE_MESSAGE(okb.has_value(), error_of(okb));
    const auto okd = l2.load_text("derived.json", der_file);
    REQUIRE_MESSAGE(okd.has_value(), error_of(okd));
    CHECK(l2.contains("mini_fast"));
    const auto cg = l2.compile("mini_fast", SexsParamResolver {sexs_record()});
    REQUIRE_MESSAGE(cg.has_value(), error_of(cg));
    const auto* g = block_of(*cg, "g");
    REQUIRE(g != nullptr);
    CHECK(g->par[0] == 2.0);
  }

  SUBCASE("a base in a LATER file is an unknown base (sequential loads)")
  {
    const std::string der_file = std::format(
        R"({{
          "format": "gtopt-stab-models/1",
          "model_array": [{{
            "model": "mini_fast",
            "base": "mini",
            "param_overrides": {{"g": {{"k": 2}}}}
          }}]
        }})");
    ModelLoader l2;
    const auto r = l2.load_text("derived.json", der_file);
    REQUIRE_FALSE(r.has_value());
    CHECK(r.error().contains("unknown base model 'mini'"));
  }
}

TEST_CASE("models_json derived models: rejections")  // NOLINT
{
  SUBCASE("a cycle is rejected, naming the chain")
  {
    const std::string text = R"({
      "format": "gtopt-stab-models/1",
      "model_array": [
        {"model": "a", "base": "b"},
        {"model": "b", "base": "a"}
      ]
    })";
    ModelLoader loader;
    const auto r = loader.load_text("cycle.json", text);
    REQUIRE_FALSE(r.has_value());
    const auto msg = r.error();
    CHECK(msg.contains("model 'a'"));
    CHECK(msg.contains("derivation cycle: a -> b -> a"));
  }
  SUBCASE("a self-referencing base is a one-link cycle")
  {
    const std::string text = R"({
      "format": "gtopt-stab-models/1",
      "model_array": [{"model": "a", "base": "a"}]
    })";
    ModelLoader loader;
    const auto r = loader.load_text("self.json", text);
    REQUIRE_FALSE(r.has_value());
    CHECK(r.error().contains("derivation cycle: a -> a"));
  }
  SUBCASE("an unknown base names it")
  {
    ModelLoader loader;
    const auto r = loader.load_text(
        "missing.json", replaced(std::string {k_family},
                                 "\"base\": \"sexs\"",
                                 "\"base\": \"nosuch\""));
    REQUIRE_FALSE(r.has_value());
    CHECK(r.error().contains("unknown base model 'nosuch'"));
  }
  SUBCASE("a derived model may extend the base with additional blocks and edges")
  {
    // mini (u -> g -> s -> y) extended with an aux sum fed from the
    // inherited input u and from the inherited block g (fan-out), plus
    // a new output y2 — and a parameter override on the inherited g
    const std::string base_file = std::format(
        R"({{"format": "gtopt-stab-models/1", "model_array": [{}]}})",
        k_mini_model);
    const std::string der_file = R"({
      "format": "gtopt-stab-models/1",
      "model_array": [{
        "model": "mini_ext",
        "base": "mini",
        "param_overrides": {"g": {"k": 7}},
        "blocks": [
          {"id": "aux", "kernel": "sum", "signs": "++"}
        ],
        "outputs": [
          {"id": "y2", "endpoint": "slot.meter.aux"}
        ],
        "edges": [
          {"from": "u", "to": "aux.in"},
          {"from": "g.out", "to": "aux.in2"},
          {"from": "aux.out", "to": "y2"}
        ]
      }]
    })";
    ModelLoader l2;
    REQUIRE_MESSAGE(l2.load_text("base.json", base_file).has_value(),
                    "base must load");
    const auto okd = l2.load_text("derived.json", der_file);
    REQUIRE_MESSAGE(okd.has_value(), error_of(okd));
    const auto cg = l2.compile("mini_ext", SexsParamResolver {sexs_record()});
    REQUIRE_MESSAGE(cg.has_value(), error_of(cg));
    REQUIRE(cg->blocks.size() == 3);
    REQUIRE(cg->outputs.size() == 2);
    const auto* g = block_of(*cg, "g");
    const auto* aux = block_of(*cg, "aux");
    REQUIRE(g != nullptr);
    REQUIRE(aux != nullptr);
    CHECK(g->par[0] == 7.0);  // the inherited block, overridden
    // the base model is untouched
    const auto base = l2.compile("mini", SexsParamResolver {sexs_record()});
    REQUIRE_MESSAGE(base.has_value(), error_of(base));
    CHECK(base->blocks.size() == 2);
    const auto* base_g = block_of(*base, "g");
    REQUIRE(base_g != nullptr);
    CHECK(base_g->par[0] == 1.0);
  }
  SUBCASE("a derived model may add inputs, wired like any other member")
  {
    // the new input u2 drives a new gain g2; a new sum s2 merges the
    // inherited s output with g2 (s.out fans out to y and s2), and s2
    // feeds a new output y2
    const std::string text = std::format(
        R"({{
          "format": "gtopt-stab-models/1",
          "model_array": [
            {{{}}},
            {{
              "model": "mini_2in",
              "base": "mini",
              "inputs": [{{"id": "u2", "endpoint": "machine.dw"}}],
              "outputs": [{{"id": "y2", "endpoint": "slot.meter.s2"}}],
              "blocks": [
                {{"id": "g2", "kernel": "gain", "params": {{"k": 2}}}},
                {{"id": "s2", "kernel": "sum", "signs": "++", "state": "ys2"}}
              ],
              "edges": [
                {{"from": "u2", "to": "g2.in"}},
                {{"from": "s.out", "to": "s2.in"}},
                {{"from": "g2.out", "to": "s2.in2"}},
                {{"from": "s2.out", "to": "y2"}}
              ]
            }}
          ]
        }})",
        k_mini_model_body);
    ModelLoader l2;
    const auto r = l2.load_text("ok.json", text);
    REQUIRE_MESSAGE(r.has_value(), error_of(r));
    const auto cg = l2.compile("mini_2in", SexsParamResolver {sexs_record()});
    REQUIRE_MESSAGE(cg.has_value(), error_of(cg));
    CHECK(cg->inputs.size() == 2);
    CHECK(cg->outputs.size() == 2);
    CHECK(cg->blocks.size() == 4);
  }
  SUBCASE("param_overrides without base is rejected")
  {
    ModelLoader loader;
    const auto text = replaced(std::string {k_family},
                               "\"model\": \"sexs_twin\"",
                               "\"model\": \"sexs_twin\", "
                               "\"param_overrides\": {\"exc\": {\"k\": 2}}");
    const auto r = loader.load_text("orphan.json", text);
    REQUIRE_FALSE(r.has_value());
    CHECK(r.error().contains("'param_overrides' requires 'base'"));
  }
  SUBCASE("a derived block id colliding with the base is rejected")
  {
    ModelLoader l2;
    const auto r = l2.load_text(
        "blocks.json",
        replaced(std::string {k_family},
                 "\"param_overrides\": {",
                 "\"blocks\": [{\"id\": \"exc\", \"kernel\": \"gain\"}], "
                 "\"param_overrides\": {"));
    REQUIRE_FALSE(r.has_value());
    const auto msg = r.error();
    CHECK(msg.contains("model 'sexs_fast'"));
    CHECK(msg.contains(
        "block 'exc' is already declared by the base model 'sexs'"));
  }
  SUBCASE("a derived edge colliding with the base is rejected")
  {
    ModelLoader l2;
    const auto r = l2.load_text(
        "edges.json",
        replaced(std::string {k_family},
                 "\"param_overrides\": {",
                 "\"edges\": [{\"from\": \"vt\", \"to\": \"sum.in2\"}], "
                 "\"param_overrides\": {"));
    REQUIRE_FALSE(r.has_value());
    const auto msg = r.error();
    CHECK(msg.contains(
        "edge 'vt -> sum.in2' is already declared by the base model "
        "'sexs'"));
  }
  SUBCASE("a derived signal id colliding with the base is rejected")
  {
    ModelLoader l2;
    const auto r = l2.load_text(
        "io.json", replaced(std::string {k_family},
                            "\"param_overrides\": {",
                            "\"inputs\": [{\"id\": \"vt\", \"endpoint\": "
                            "\"machine.dw\"}], \"param_overrides\": {"));
    REQUIRE_FALSE(r.has_value());
    CHECK(r.error().contains(
        "input 'vt' is already declared by the base model 'sexs'"));
  }
  SUBCASE("a derived model must not declare a target (it is inherited)")
  {
    ModelLoader l2;
    const auto r = l2.load_text(
        "target.json", replaced(std::string {k_family},
                                "\"param_overrides\": {",
                                "\"target\": \"converter\", "
                                "\"param_overrides\": {"));
    REQUIRE_FALSE(r.has_value());
    CHECK(r.error().contains("must not declare a target"));
  }
  SUBCASE("an override of an unknown block is rejected with a candidate")
  {
    ModelLoader loader;
    const auto r = loader.load_text(
        "badblock.json", replaced(std::string {k_family},
                                  "\"exc\": {\"k\": \"k_fast\", \"t\": 0.05}",
                                  "\"exc2\": {\"k\": \"k_fast\"}"));
    REQUIRE_FALSE(r.has_value());
    const auto msg = r.error();
    CHECK(msg.contains("unknown block 'exc2'"));
    CHECK(msg.contains("did you mean 'exc'?"));
  }
  SUBCASE("an override of an unknown parameter is rejected with a candidate")
  {
    ModelLoader loader;
    const auto r = loader.load_text(
        "badparam.json", replaced(std::string {k_family},
                                  "\"k\": \"k_fast\", \"t\": 0.05",
                                  "\"k2\": \"k_fast\""));
    REQUIRE_FALSE(r.has_value());
    const auto msg = r.error();
    CHECK(msg.contains("unknown kernel parameter 'k2'"));
    CHECK(msg.contains("did you mean 'k'"));
  }
  SUBCASE("the chain depth is capped")
  {
    std::string defs {k_mini_model};
    constexpr int k_over = k_max_model_derivation_depth + 1;
    for (int i = 1; i <= k_over; ++i) {
      defs += std::format(
          R"(, {{
            "model": "m{}", "base": "{}",
            "param_overrides": {{"g": {{"k": {}}}}}
          }})",
          i,
          i == 1 ? "mini" : std::format("m{}", i - 1),
          i);
    }
    const std::string text = std::format(
        R"({{"format": "gtopt-stab-models/1", "model_array": [{}]}})", defs);
    ModelLoader loader;
    const auto r = loader.load_text("deep.json", text);
    REQUIRE_FALSE(r.has_value());
    const auto msg = r.error();
    CHECK(msg.contains("derivation chain too deep"));
    CHECK(msg.contains("32 max"));
  }
}

TEST_CASE("models_json layout: inheritance, merge, engine parity")  // NOLINT
{
  ModelLoader loader;
  const auto ok = loader.load_text("models.json", k_family);
  REQUIRE_MESSAGE(ok.has_value(), error_of(ok));

  SUBCASE("a derived model without a layout inherits the base's")
  {
    // drop the derived def's own layout (the block and the comma that
    // precedes it): the resolved layout must be the base's
    std::string clean {k_family};
    const std::string from = R"json(,
      "layout": {
        "blocks": [
          {"id": "exc", "x": 300, "y": 200, "color": "orange"}
        ]
      })json";
    const auto pos = clean.rfind(from);
    REQUIRE(pos != std::string::npos);
    clean.replace(pos, from.size(), "");
    ModelLoader l2;
    const auto ok2 = l2.load_text("inherit.json", clean);
    REQUIRE_MESSAGE(ok2.has_value(), error_of(ok2));
    const auto* base = l2.find("sexs");
    const auto* der = l2.find("sexs_fast");
    REQUIRE(base != nullptr);
    REQUIRE(der != nullptr);
    REQUIRE(der->layout.blocks.size() == 3);
    CHECK(der->layout.canvas_w == base->layout.canvas_w);
    CHECK(der->layout.canvas_h == base->layout.canvas_h);
    CHECK(der->layout.canvas_grid == base->layout.canvas_grid);
    for (std::size_t i = 0; i < base->layout.blocks.size(); ++i) {
      CHECK(der->layout.blocks[i].id == base->layout.blocks[i].id);
      CHECK(der->layout.blocks[i].x == base->layout.blocks[i].x);
      CHECK(der->layout.blocks[i].y == base->layout.blocks[i].y);
      CHECK(der->layout.blocks[i].icon == base->layout.blocks[i].icon);
      CHECK(der->layout.blocks[i].color == base->layout.blocks[i].color);
      CHECK(der->layout.blocks[i].rot == base->layout.blocks[i].rot);
    }
    REQUIRE(der->layout.edges.size() == base->layout.edges.size());
    REQUIRE(der->layout.edges.size() == 2);
    CHECK(der->layout.edges[0].points.size() == 1);
    CHECK(der->layout.edges[0].label == "e");
  }

  SUBCASE("a partial layout override wins field by field, the rest inherits")
  {
    const auto* base = loader.find("sexs");
    const auto* der = loader.find("sexs_fast");
    REQUIRE(base != nullptr);
    REQUIRE(der != nullptr);
    REQUIRE(der->layout.blocks.size() == 3);
    const auto* exc = layout_block(*der, "exc");
    REQUIRE(exc != nullptr);
    CHECK(exc->x == 300);  // overridden (same value as the base here)
    CHECK(exc->y == 200);  // overridden
    CHECK(exc->color == "orange");  // overridden
    CHECK(exc->icon == "exciter");  // inherited
    CHECK(exc->label == "SEXS");  // inherited
    CHECK(exc->rot == 90);  // inherited
    const auto* sum = layout_block(*der, "sum");
    REQUIRE(sum != nullptr);
    CHECK(sum->color == "#3060c0");  // untouched entries inherit
  }

  SUBCASE("the engine is bit-identical with and without the layer")
  {
    const auto record = sexs_record();
    auto sim_a =
        build_sexs_sim(loader, "sexs", SexsParamResolver {record});
    REQUIRE_MESSAGE(sim_a.has_value(), error_of(sim_a));
    auto sim_b =
        build_sexs_sim(loader, "sexs_twin", SexsParamResolver {record});
    REQUIRE_MESSAGE(sim_b.has_value(), error_of(sim_b));
    SimulationOptions opts;
    opts.t_end = 0.6;
    opts.output_dt = 0.005;
    Trajectory ta;
    const auto ra = (*sim_a)->run(opts, ta);
    REQUIRE_MESSAGE(ra.has_value(), error_of(ra));
    Trajectory tb;
    const auto rb = (*sim_b)->run(opts, tb);
    REQUIRE_MESSAGE(rb.has_value(), error_of(rb));
    REQUIRE(ta.z.size() == tb.z.size());
    REQUIRE(!ta.z.empty());
    for (std::size_t k = 0; k < ta.z.size(); ++k) {
      CHECK(ta.z[k] == tb.z[k]);  // bitwise: no layout reaches the engine
    }
  }
}

TEST_CASE("models_json layout: validation rejections")  // NOLINT
{
  // the k_mini_model graph (blocks g, s; edges u->g.in, g.out->s.in,
  // s.out->y) with a caller-supplied layout member object
  const auto file_with = [](const std::string& layout_member)
  {
    return std::format(
        R"({{
          "format": "gtopt-stab-models/1",
          "model_array": [{{
            {},
            "layout": {{
              {}
            }}
          }}]
        }})",
        k_mini_model_body,
        layout_member);
  };
  const auto expect_rejected = [&file_with](const std::string& layout_member,
                                            std::string_view why)
  {
    ModelLoader loader;
    const auto r = loader.load_text("bad.json", file_with(layout_member));
    REQUIRE_FALSE(r.has_value());
    const auto msg = r.error();
    CHECK_MESSAGE(msg.contains(why), msg);
  };

  SUBCASE("a non-finite coordinate is rejected")
  {
    expect_rejected(R"("blocks": [{"id": "g", "x": 1e999}])",
                    "must be finite");
  }
  SUBCASE("a coordinate past 1e6 is rejected")
  {
    expect_rejected(R"("blocks": [{"id": "g", "x": 1000001}])",
                    "|v| <= 1000000");
  }
  SUBCASE("a non-finite waypoint is rejected")
  {
    expect_rejected(
        R"("edges": [{"from": "g.out", "to": "s.in",
          "points": [{"x": 0, "y": -1e999}]}])",
        "must be finite");
  }
  SUBCASE("a bad color is rejected")
  {
    expect_rejected(R"("blocks": [{"id": "g", "color": "rojo"}])",
                    "not #rrggbb or a named color");
  }
  SUBCASE("a bad rotation is rejected")
  {
    expect_rejected(R"("blocks": [{"id": "g", "rot": 45}])",
                    "rot of block 'g' is 45");
  }
  SUBCASE("an over-long label is rejected")
  {
    expect_rejected(
        std::format(R"("blocks": [{{"id": "g", "label": "{}"}}])",
                    std::string(257, 'a')),
        "longer than 256 bytes");
  }
  SUBCASE("too many waypoints are rejected")
  {
    std::string points;
    for (std::size_t i = 0; i <= k_layout_max_points; ++i) {
      points += std::format("{{\"x\": {}, \"y\": {}}}, ", i, i);
    }
    points.resize(points.size() - 2);
    expect_rejected(
        std::format(R"("edges": [{{"from": "g.out", "to": "s.in",
          "points": [{}]}}])",
                    points),
        "1025 waypoints (1024 max)");
  }
  SUBCASE("a layout entry naming no block is rejected with a candidate")
  {
    expect_rejected(R"("blocks": [{"id": "gg", "x": 1}])",
                    "did you mean 'g'");
  }
  SUBCASE("a layout entry naming no edge is rejected")
  {
    expect_rejected(R"("edges": [{"from": "g.out", "to": "s.in2"}])",
                    "matches no edge");
  }
  SUBCASE("a duplicate layout block entry is rejected")
  {
    expect_rejected(R"("blocks": [{"id": "g", "x": 1}, {"id": "g", "y": 2}])",
                    "duplicate block entry 'g'");
  }
}

TEST_CASE("models_json committed examples load in the real loader")  // NOLINT
{
  // examples/models/*.json are inputs of the draw_models exporter and
  // of the format doc: they must pass the real loader (schema, graph
  // validation, layout rules, derivation).
  const std::filesystem::path dir =
      std::filesystem::path {GTOPT_DYN_CASES_DIR}.parent_path() / "examples"
      / "models";
  for (const char* file :
       {"sexs.json", "tgov1_family.json", "unit_andina.json"}) {
    CAPTURE(file);
    ModelLoader loader;
    const auto ok = loader.load_file(dir / file);
    REQUIRE_MESSAGE(ok.has_value(), error_of(ok));
  }
  ModelLoader fam;
  REQUIRE(fam.load_file(dir / "tgov1_family.json").has_value());
  const auto* u1 = fam.find("tgov1_andina_u1");
  REQUIRE(u1 != nullptr);
  CHECK(u1->layout.blocks.size() == 6);  // the base's layout, inherited
  const auto* droop = layout_block(*u1, "droop");
  REQUIRE(droop != nullptr);
  CHECK(droop->color == "purple");  // inherited from the base

  ModelLoader unit;
  REQUIRE(unit.load_file(dir / "unit_andina.json").has_value());
  const auto* composite = unit.find("unit_andina");
  REQUIRE(composite != nullptr);
  REQUIRE(composite->instances.size() == 3);  // gov1, mach1, avr1
  REQUIRE(composite->blocks.size() == 11);  // 6 + 2 + 3, flattened
  CHECK(composite->blocks[0].id == "gov1$sum1");
  CHECK(composite->blocks[6].id == "mach1$dw_dyn");
  CHECK(composite->blocks[8].id == "avr1$sum");
  const auto* extended = unit.find("gen_roe_gov_andina");
  REQUIRE(extended != nullptr);
  CHECK(extended->blocks.size() == 10);  // 8 inherited + 2 added
  CHECK(extended->outputs.size() == 3);  // pm, efd + the added vstab
}

TEST_CASE("models_json derived + layout: JSON round trip")  // NOLINT
{
  std::string text {k_family};
  const auto f1 =
      daw::json::from_json<JsonModelFile>(gtopt::json_document(text),
                                          gtopt::StrictParsePolicy);
  std::string s1 = daw::json::to_json(f1);
  // json_document appends its sentinel '\n' to the string it receives
  // (gtopt, audit D-13): parse a copy, keep s1 pristine
  std::string in1 {s1};
  const auto f2 =
      daw::json::from_json<JsonModelFile>(gtopt::json_document(in1),
                                          gtopt::StrictParsePolicy);
  const std::string s2 = daw::json::to_json(f2);
  CHECK(s1 == s2);
  // the re-serialized file loads with the same resolution
  ModelLoader loader;
  const auto ok = loader.load_text("roundtrip.json", s2);
  REQUIRE_MESSAGE(ok.has_value(), error_of(ok));
  CHECK(loader.contains("sexs_fast"));
  const auto* der = loader.find("sexs_fast");
  REQUIRE(der != nullptr);
  CHECK(der->layout.blocks.size() == 3);
}
