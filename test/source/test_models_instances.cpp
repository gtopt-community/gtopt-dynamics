// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * Model instances (composition) of models.json (docs/models-json.md):
 *  - a model may carry `instances` of other models; the loader flattens
 *    them into the plain equivalent graph — block ids, states and
 *    init_from namespaced "<instance>$<name>", the submodel's signals
 *    becoming ports referenced as "<instance>.<signal>" — and the
 *    compiled graph of a composed model is bit-identical to its
 *    hand-flattened twin (one cache entry, one short simulation);
 *  - nesting (an instance of a model that itself carries instances)
 *    flattens recursively; instantiation cycles are named, the nesting
 *    depth is capped at k_max_model_instantiation_depth;
 *  - unknown ports (with typo candidates), a port used in the wrong
 *    direction, ports not wired exactly once/at all, unknown instance
 *    models and bad per-instance `params` are load errors naming the
 *    instance and the model;
 *  - the instance box is a normal layout block entry; a layout edge
 *    entry keeps the declared "<instance>.<port>" spelling; a derived
 *    model inherits all of it and may override field-wise.
 */
#include <cstddef>
#include <cmath>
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

/// The SEXS of the loader tests as the submodel, a composed wrapper
/// (one instance, passthrough wiring) and the wrapper's explicit flat
/// twin — same resolved content, one compiled cache entry.
constexpr std::string_view k_wrap = R"json(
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
      "model": "sexs_wrap",
      "reference": "loader instance test: SEXS behind a composed wrapper",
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
      "instances": [
        {"id": "avr1", "model": "sexs"}
      ],
      "edges": [
        {"from": "vt", "to": "avr1.vt"},
        {"from": "vref", "to": "avr1.vref"},
        {"from": "vs", "to": "avr1.vs"},
        {"from": "avr1.efd", "to": "efd"}
      ]
    },
    {
      "model": "sexs_wrap_flat",
      "reference": "loader instance test: the flat twin of sexs_wrap",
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
        {"id": "avr1$sum", "kernel": "sum", "signs": "+-+"},
        {"id": "avr1$leadlag", "kernel": "lead_lag",
         "params": {"t2": "tb", "ratio": "ta_tb"}, "state": "avr1$x1"},
        {"id": "avr1$exc", "kernel": "lag", "params": {"k": "k", "t": "te"},
         "limit": "nonwindup", "lim_min": "emin", "lim_max": "emax",
         "state": "avr1$efd"}
      ],
      "edges": [
        {"from": "vref", "to": "avr1$sum.in"},
        {"from": "vt", "to": "avr1$sum.in2"},
        {"from": "vs", "to": "avr1$sum.in3"},
        {"from": "avr1$sum.out", "to": "avr1$leadlag.in"},
        {"from": "avr1$leadlag.out", "to": "avr1$exc.in"},
        {"from": "avr1$exc.out", "to": "efd"}
      ]
    }
  ]
}
)json";

/// k_wrap plus a second wrapper around the composed one (nesting).
std::string wrap_nested_text()
{
  std::string text {k_wrap};
  const auto pos = text.rfind("]");
  text.replace(pos, 1, R"json(
    ,
    {
      "model": "sexs_wrap2",
      "reference": "loader instance test: a wrapper around the wrapper",
      "target": "machine",
      "inputs": [
        {"id": "vt", "endpoint": "machine.vt"},
        {"id": "vref", "endpoint": "init"},
        {"id": "vs", "endpoint": "slot.pss.vs", "optional": true}
      ],
      "outputs": [
        {"id": "efd", "endpoint": "machine.efd"}
      ],
      "instances": [
        {"id": "w1", "model": "sexs_wrap"}
      ],
      "edges": [
        {"from": "vt", "to": "w1.vt"},
        {"from": "vref", "to": "w1.vref"},
        {"from": "vs", "to": "w1.vs"},
        {"from": "w1.efd", "to": "efd"}
      ]
    }
  ])json");
  return text;
}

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

/// NaN-aware equality (unbound parameter slots stay NaN on both sides).
bool same_number(double x, double y)
{
  return x == y || (std::isnan(x) && std::isnan(y));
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

/// One genrou (G2 of the shared case) plus a loader-built model through
/// extra_controllers: the same wiring a record array gets, with a
/// compiled graph that came from a models.json model.  `loader` must
/// outlive the returned simulation (the graph's views point into it).
std::expected<std::unique_ptr<Simulation>, std::string> build_model_sim(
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

TEST_CASE("models_json instances: flattening, twin equality, cache")  // NOLINT
{
  ModelLoader loader;
  const auto ok = loader.load_text("models.json", k_wrap);
  REQUIRE_MESSAGE(ok.has_value(), error_of(ok));
  REQUIRE(loader.contains("sexs"));
  REQUIRE(loader.contains("sexs_wrap"));
  REQUIRE(loader.contains("sexs_wrap_flat"));

  SUBCASE("the composed model resolves to the namespaced flat graph")
  {
    const auto* wrap = loader.find("sexs_wrap");
    REQUIRE(wrap != nullptr);
    CHECK(wrap->instances.size() == 1);
    CHECK(wrap->instances[0] == "avr1");
    REQUIRE(wrap->blocks.size() == 3);
    CHECK(wrap->blocks[0].id == "avr1$sum");
    CHECK(wrap->blocks[1].id == "avr1$leadlag");
    CHECK(wrap->blocks[1].state == "avr1$x1");
    CHECK(wrap->blocks[2].id == "avr1$exc");
    CHECK(wrap->blocks[2].state == "avr1$efd");
    // the declared edge spellings stay available to the graphic layer
    REQUIRE(wrap->layout_edge_keys.size() == 4);
    CHECK(wrap->layout_edge_keys[1]
          == std::pair<std::string, std::string> {"vref", "avr1.vref"});
  }

  SUBCASE("the composed model and its flat twin share one cache entry")
  {
    const auto record = sexs_record();
    const auto resolver = SexsParamResolver {record};
    const auto a = loader.compile("sexs_wrap", resolver);
    REQUIRE_MESSAGE(a.has_value(), error_of(a));
    CHECK(a->model == "sexs_wrap");
    CHECK(loader.compiled_cache_size() == 1);
    const auto b = loader.compile("sexs_wrap_flat", resolver);
    REQUIRE_MESSAGE(b.has_value(), error_of(b));
    CHECK(loader.compiled_cache_size() == 1);
    CHECK(b->model == "sexs_wrap_flat");
    // the plain submodel itself mixes differently (its own signals)
    const auto c = loader.compile("sexs", resolver);
    REQUIRE_MESSAGE(c.has_value(), error_of(c));
    CHECK(loader.compiled_cache_size() == 2);
  }

  SUBCASE("the compiled graphs are the flat twin's, numbers included")
  {
    const auto record = sexs_record();
    const auto resolver = SexsParamResolver {record};
    const auto wrap = loader.compile("sexs_wrap", resolver);
    REQUIRE_MESSAGE(wrap.has_value(), error_of(wrap));
    const auto flat = loader.compile("sexs_wrap_flat", resolver);
    REQUIRE_MESSAGE(flat.has_value(), error_of(flat));
    REQUIRE(wrap->blocks.size() == 3);
    for (std::size_t i = 0; i < wrap->blocks.size(); ++i) {
      CHECK(wrap->blocks[i].id == flat->blocks[i].id);
      CHECK(wrap->blocks[i].kernel == flat->blocks[i].kernel);
      CHECK(wrap->blocks[i].state == flat->blocks[i].state);
      for (std::size_t k = 0; k < wrap->blocks[i].par.size(); ++k) {
        CHECK(same_number(wrap->blocks[i].par[k], flat->blocks[i].par[k]));
      }
    }
  }

  SUBCASE("per-instance params override the submodel independently")
  {
    std::string text {k_wrap};
    const auto pos = text.rfind("]");
    text.replace(pos, 1, R"json(
    ,
    {
      "model": "sexs_pair",
      "reference": "loader instance test: two tuned SEXS",
      "target": "machine",
      "inputs": [
        {"id": "vt", "endpoint": "machine.vt"},
        {"id": "vref", "endpoint": "init"},
        {"id": "vs", "endpoint": "slot.pss.vs", "optional": true}
      ],
      "outputs": [
        {"id": "efd", "endpoint": "machine.efd"}
      ],
      "instances": [
        {"id": "avr1", "model": "sexs",
         "params": {"exc": {"k": "k_fast", "t": 0.05}}},
        {"id": "avr2", "model": "sexs",
         "params": {"exc": {"k": "k_fast", "t": 0.2}}}
      ],
      "blocks": [
        {"id": "merge", "kernel": "sum", "signs": "++", "state": "pm"}
      ],
      "edges": [
        {"from": "vt", "to": "avr1.vt"},
        {"from": "vref", "to": "avr1.vref"},
        {"from": "vs", "to": "avr1.vs"},
        {"from": "vt", "to": "avr2.vt"},
        {"from": "vref", "to": "avr2.vref"},
        {"from": "vs", "to": "avr2.vs"},
        {"from": "avr1.efd", "to": "merge.in"},
        {"from": "avr2.efd", "to": "merge.in2"},
        {"from": "merge.out", "to": "efd"}
      ]
    }
  ])json");
    ModelLoader l2;
    const auto ok2 = l2.load_text("pair.json", text);
    REQUIRE_MESSAGE(ok2.has_value(), error_of(ok2));
    const auto record = sexs_record();
    FastSexsResolver resolver {record, 80.0};
    const auto cg = l2.compile("sexs_pair", resolver);
    REQUIRE_MESSAGE(cg.has_value(), error_of(cg));
    const auto* e1 = block_of(*cg, "avr1$exc");
    const auto* e2 = block_of(*cg, "avr2$exc");
    REQUIRE(e1 != nullptr);
    REQUIRE(e2 != nullptr);
    CHECK(e1->par[0] == 80.0);  // k_fast
    CHECK(e1->par[1] == 0.05);  // its own literal
    CHECK(e2->par[0] == 80.0);
    CHECK(e2->par[1] == 0.2);  // the same model, another instance
    // the submodel itself still binds its own CONs
    const auto base = l2.compile("sexs", resolver);
    REQUIRE_MESSAGE(base.has_value(), error_of(base));
    const auto* e0 = block_of(*base, "exc");
    REQUIRE(e0 != nullptr);
    CHECK(e0->par[0] == 50.0);
  }

  SUBCASE("nesting: an instance of a composed model flattens recursively")
  {
    ModelLoader l2;
    const auto ok2 = l2.load_text("nested.json", wrap_nested_text());
    REQUIRE_MESSAGE(ok2.has_value(), error_of(ok2));
    const auto* wrap2 = l2.find("sexs_wrap2");
    REQUIRE(wrap2 != nullptr);
    REQUIRE(wrap2->blocks.size() == 3);
    CHECK(wrap2->blocks[0].id == "w1$avr1$sum");
    CHECK(wrap2->blocks[2].state == "w1$avr1$efd");
    const auto record = sexs_record();
    const auto cg = l2.compile("sexs_wrap2", SexsParamResolver {record});
    REQUIRE_MESSAGE(cg.has_value(), error_of(cg));
    CHECK(block_of(*cg, "w1$avr1$exc") != nullptr);
  }

  SUBCASE("the engine is bit-identical between composed and flat twin")
  {
    const auto record = sexs_record();
    const auto resolver = SexsParamResolver {record};
    auto sim_a = build_model_sim(loader, "sexs_wrap", resolver);
    REQUIRE_MESSAGE(sim_a.has_value(), error_of(sim_a));
    auto sim_b = build_model_sim(loader, "sexs_wrap_flat", resolver);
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
      CHECK(ta.z[k] == tb.z[k]);  // bitwise: the flat twin is the same DAE
    }
  }
}

TEST_CASE("models_json instances: rejections")  // NOLINT
{
  SUBCASE("an instantiation cycle is rejected, naming the chain")
  {
    const std::string text = R"({
      "format": "gtopt-stab-models/1",
      "model_array": [
        {"model": "a", "reference": "t",
         "instances": [{"id": "b1", "model": "b"}]},
        {"model": "b", "reference": "t",
         "instances": [{"id": "a1", "model": "a"}]}
      ]
    })";
    ModelLoader loader;
    const auto r = loader.load_text("cycle.json", text);
    REQUIRE_FALSE(r.has_value());
    const auto msg = r.error();
    CHECK(msg.contains("model 'a'"));
    CHECK(msg.contains("instantiation cycle: a -> b -> a"));
  }
  SUBCASE("a self-instantiating model is a one-link cycle")
  {
    const std::string text = R"({
      "format": "gtopt-stab-models/1",
      "model_array": [
        {"model": "a", "reference": "t",
         "instances": [{"id": "a1", "model": "a"}]}
      ]
    })";
    ModelLoader loader;
    const auto r = loader.load_text("self.json", text);
    REQUIRE_FALSE(r.has_value());
    CHECK(r.error().contains("instantiation cycle: a -> a"));
  }
  SUBCASE("the instance nesting depth is capped")
  {
    // a chain of 33 nested instances (34 models, the last one a leaf)
    // exceeds the cap of 32 links
    std::string defs;
    for (int i = 1; i <= k_max_model_instantiation_depth + 2; ++i) {
      if (i > 1) {
        defs += ", ";
      }
      if (i <= k_max_model_instantiation_depth + 1) {
        defs += std::format(
            R"({{"model": "n{}", "reference": "t",
              "instances": [{{"id": "x", "model": "n{}"}}]}})",
            i,
            i + 1);
      } else {
        defs += std::format(R"({{"model": "n{}", "reference": "t"}})", i);
      }
    }
    const std::string text = std::format(
        R"({{"format": "gtopt-stab-models/1", "model_array": [{}]}})", defs);
    ModelLoader loader;
    const auto r = loader.load_text("deep.json", text);
    REQUIRE_FALSE(r.has_value());
    const auto msg = r.error();
    CHECK(msg.contains("instance nesting too deep"));
    CHECK(msg.contains("32 max"));
  }
  SUBCASE("an unknown instance model names the instance")
  {
    ModelLoader loader;
    const auto r = loader.load_text(
        "missing.json",
        replaced(std::string {k_wrap},
                 "{\"id\": \"avr1\", \"model\": \"sexs\"}",
                 "{\"id\": \"avr1\", \"model\": \"nosuch\"}"));
    REQUIRE_FALSE(r.has_value());
    const auto msg = r.error();
    CHECK(msg.contains("unknown model 'nosuch' for instance 'avr1'"));
    CHECK(msg.contains("not in this file nor loaded before"));
  }
  SUBCASE("a port that does not exist is rejected with a candidate")
  {
    ModelLoader loader;
    const auto r = loader.load_text(
        "badport.json",
        replaced(std::string {k_wrap},
                 "{\"from\": \"vref\", \"to\": \"avr1.vref\"}",
                 "{\"from\": \"vref\", \"to\": \"avr1.vrefs\"}"));
    REQUIRE_FALSE(r.has_value());
    const auto msg = r.error();
    CHECK(msg.contains("model 'sexs_wrap'"));
    CHECK(msg.contains("has no input port 'vrefs'"));
    CHECK(msg.contains("did you mean 'vref'?"));
  }
  SUBCASE("an input port used as a source is rejected")
  {
    ModelLoader loader;
    const auto r = loader.load_text(
        "dir.json",
        replaced(std::string {k_wrap},
                 "{\"from\": \"avr1.efd\", \"to\": \"efd\"}",
                 "{\"from\": \"avr1.vref\", \"to\": \"efd\"}"));
    REQUIRE_FALSE(r.has_value());
    const auto msg = r.error();
    CHECK(msg.contains(
        "'vref' is an input port of instance 'avr1' (model 'sexs')"));
    CHECK(msg.contains("an instance source must name one of its output "
                       "ports"));
  }
  SUBCASE("an instance input port must be wired exactly once")
  {
    ModelLoader loader;
    const auto text = replaced(std::string {k_wrap},
                               "{\"from\": \"vs\", \"to\": \"avr1.vs\"},\n        ",
                               "");
    const auto r = loader.load_text("unwired.json", text);
    REQUIRE_FALSE(r.has_value());
    const auto msg = r.error();
    CHECK(msg.contains(
        "input port 'vs' of instance 'avr1' (model 'sexs') is wired 0 "
        "times (exactly once)"));
  }
  SUBCASE("an instance output port must be used")
  {
    ModelLoader loader;
    const auto text = replaced(std::string {k_wrap},
                               "{\"from\": \"avr1.efd\", \"to\": \"efd\"}",
                               "{\"from\": \"vref\", \"to\": \"efd\"}");
    const auto r = loader.load_text("unused.json", text);
    REQUIRE_FALSE(r.has_value());
    const auto msg = r.error();
    CHECK(msg.contains(
        "output port 'efd' of instance 'avr1' (model 'sexs') is not "
        "wired"));
  }
  SUBCASE("an instance overriding an unknown block is rejected")
  {
    ModelLoader loader;
    const auto r = loader.load_text(
        "badov.json",
        replaced(std::string {k_wrap},
                 "{\"id\": \"avr1\", \"model\": \"sexs\"}",
                 "{\"id\": \"avr1\", \"model\": \"sexs\", "
                 "\"params\": {\"excc\": {\"k\": 2}}}"));
    REQUIRE_FALSE(r.has_value());
    const auto msg = r.error();
    CHECK(msg.contains("instance 'avr1' (model 'sexs')"));
    CHECK(msg.contains("unknown block 'excc'"));
    CHECK(msg.contains("did you mean 'exc'?"));
  }
  SUBCASE("an instance overriding an unknown parameter is rejected")
  {
    ModelLoader loader;
    const auto r = loader.load_text(
        "badparam.json",
        replaced(std::string {k_wrap},
                 "{\"id\": \"avr1\", \"model\": \"sexs\"}",
                 "{\"id\": \"avr1\", \"model\": \"sexs\", "
                 "\"params\": {\"exc\": {\"k2\": 2}}}"));
    REQUIRE_FALSE(r.has_value());
    const auto msg = r.error();
    CHECK(msg.contains("unknown kernel parameter 'k2'"));
    CHECK(msg.contains("did you mean 'k'"));
  }
  SUBCASE("an instance id colliding with a block is rejected")
  {
    ModelLoader loader;
    const auto r = loader.load_text(
        "clash.json",
        replaced(std::string {k_wrap},
                 "{\"id\": \"avr1\", \"model\": \"sexs\"}",
                 "{\"id\": \"vt\", \"model\": \"sexs\"}"));
    REQUIRE_FALSE(r.has_value());
    CHECK(r.error().contains(
        "instance 'vt' collides with a block, signal or instance"));
  }
}

TEST_CASE("models_json instances: layout")  // NOLINT
{
  SUBCASE("the instance box is a normal layout entry; edge entries keep "
          "the declared port spelling")
  {
    std::string text {k_wrap};
    const auto pos = text.rfind("]");
    text.replace(pos, 1, R"json(
    ,
    {
      "model": "sexs_wrap_laid",
      "reference": "loader instance test: layout over a composed wrapper",
      "target": "machine",
      "inputs": [
        {"id": "vt", "endpoint": "machine.vt"},
        {"id": "vref", "endpoint": "init"},
        {"id": "vs", "endpoint": "slot.pss.vs", "optional": true}
      ],
      "outputs": [
        {"id": "efd", "endpoint": "machine.efd"}
      ],
      "instances": [
        {"id": "avr1", "model": "sexs"}
      ],
      "edges": [
        {"from": "vt", "to": "avr1.vt"},
        {"from": "vref", "to": "avr1.vref"},
        {"from": "vs", "to": "avr1.vs"},
        {"from": "avr1.efd", "to": "efd"}
      ],
      "layout": {
        "canvas": {"w": 400, "h": 300, "grid": 20},
        "blocks": [
          {"id": "avr1", "x": 140, "y": 100, "w": 96, "h": 72,
           "icon": "avr", "label": "SEXS 1", "color": "green"}
        ],
        "edges": [
          {"from": "vref", "to": "avr1.vref",
           "points": [{"x": 80, "y": 160}], "label": "vref"}
        ]
      }
    }
  ])json");
    ModelLoader l2;
    const auto ok = l2.load_text("laid.json", text);
    REQUIRE_MESSAGE(ok.has_value(), error_of(ok));
    const auto* laid = l2.find("sexs_wrap_laid");
    REQUIRE(laid != nullptr);
    REQUIRE(laid->layout.blocks.size() == 1);
    const auto* box = layout_block(*laid, "avr1");
    REQUIRE(box != nullptr);
    CHECK(box->x == 140);
    CHECK(box->icon == "avr");
    CHECK(box->label == "SEXS 1");
    CHECK(box->color == "green");
    REQUIRE(laid->layout.edges.size() == 1);
    CHECK(laid->layout.edges[0].label == "vref");
    // a flat (post-flattening) edge spelling is NOT a layout key
    ModelLoader l3;
    const auto bad = l3.load_text(
        "flatedge.json",
        replaced(text,
                 "{\"from\": \"vref\", \"to\": \"avr1.vref\",",
                 "{\"from\": \"vref\", \"to\": \"avr1$sum.in\","));
    REQUIRE_FALSE(bad.has_value());
    CHECK(bad.error().contains("matches no edge"));
    // an entry naming no block/instance is rejected with a candidate
    ModelLoader l4;
    const auto badb = l4.load_text(
        "badblock.json",
        replaced(text, "{\"id\": \"avr1\", \"x\": 140,", "{\"id\": \"avr2\", \"x\": 140,"));
    REQUIRE_FALSE(badb.has_value());
    const auto bmsg = badb.error();
    CHECK(bmsg.contains("matches no block"));
    CHECK(bmsg.contains("or 'avr1'?"));  // the instance box is a candidate
  }

  SUBCASE("a derived model inherits the layout, instances included")
  {
    // the base file: k_wrap plus the laid wrapper; the derived file:
    // only the derived def (its base lives in the earlier file)
    std::string base {k_wrap};
    const auto bpos = base.rfind("]");
    base.replace(bpos, 1, R"json(
    ,
    {
      "model": "sexs_wrap_laid",
      "reference": "loader instance test: layout over a composed wrapper",
      "target": "machine",
      "inputs": [
        {"id": "vt", "endpoint": "machine.vt"},
        {"id": "vref", "endpoint": "init"},
        {"id": "vs", "endpoint": "slot.pss.vs", "optional": true}
      ],
      "outputs": [
        {"id": "efd", "endpoint": "machine.efd"}
      ],
      "instances": [
        {"id": "avr1", "model": "sexs"}
      ],
      "edges": [
        {"from": "vt", "to": "avr1.vt"},
        {"from": "vref", "to": "avr1.vref"},
        {"from": "vs", "to": "avr1.vs"},
        {"from": "avr1.efd", "to": "efd"}
      ],
      "layout": {
        "blocks": [
          {"id": "avr1", "x": 140, "y": 100, "icon": "avr",
           "label": "SEXS 1", "color": "green"}
        ]
      }
    }
  ])json");
    const std::string der = R"({
      "format": "gtopt-stab-models/1",
      "model_array": [
        {
          "model": "sexs_wrap_der",
          "base": "sexs_wrap_laid",
          "layout": {
            "blocks": [
              {"id": "avr1", "y": 140, "color": "orange"}
            ]
          }
        }
      ]
    })";
    ModelLoader l2;
    const auto okb = l2.load_text("base.json", base);
    REQUIRE_MESSAGE(okb.has_value(), error_of(okb));
    const auto okd = l2.load_text("der.json", der);
    REQUIRE_MESSAGE(okd.has_value(), error_of(okd));
    const auto* derp = l2.find("sexs_wrap_der");
    REQUIRE(derp != nullptr);
    CHECK(derp->instances.size() == 1);  // the base's instance box
    const auto* box = layout_block(*derp, "avr1");
    REQUIRE(box != nullptr);
    CHECK(box->x == 140);  // inherited
    CHECK(box->y == 140);  // overridden
    CHECK(box->color == "orange");  // overridden
    CHECK(box->icon == "avr");  // inherited
  }
}

TEST_CASE("models_json instances: JSON round trip")  // NOLINT
{
  std::string text {k_wrap};
  const auto f1 =
      daw::json::from_json<JsonModelFile>(gtopt::json_document(text),
                                          gtopt::StrictParsePolicy);
  const std::string s1 = daw::json::to_json(f1);
  // json_document appends its sentinel '\n' to the string it receives
  // (gtopt, audit D-13): parse a copy, keep s1 pristine
  std::string in1 {s1};
  const auto f2 =
      daw::json::from_json<JsonModelFile>(gtopt::json_document(in1),
                                          gtopt::StrictParsePolicy);
  const std::string s2 = daw::json::to_json(f2);
  CHECK(s1 == s2);
  // the re-serialized file loads with the same flattening
  ModelLoader loader;
  const auto ok = loader.load_text("roundtrip.json", s2);
  REQUIRE_MESSAGE(ok.has_value(), error_of(ok));
  const auto* wrap = loader.find("sexs_wrap");
  REQUIRE(wrap != nullptr);
  REQUIRE(wrap->blocks.size() == 3);
  CHECK(wrap->blocks[2].id == "avr1$exc");
}
