// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * The models.json form of every compiled block graph (`--dump-models`,
 * ModelKind::model_json) against its `GraphDecl` table: the gate of the
 * move of the controller models from C++ to data.
 *
 *  - the "=expression" parameters (param_expr.hpp): C++ precedence and
 *    associativity, comparisons as 1 / 0, min / max ties, builtins, and
 *    the errors (syntax, unknown CON) naming the position or the CON;
 *  - the dump is one valid gtopt-stab-models/1 document that the strict
 *    loader accepts (every model without native hooks), through the
 *    JSON text;
 *  - parity: every record of every case side-car (each .dyn.json under
 *    cases/) and a default record of every model compile to bit-identical
 *    graphs from the table and from the JSON (compiled_graph_diff).
 */
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <filesystem>
#include <format>
#include <functional>
#include <limits>
#include <map>
#include <numbers>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <daw/json/daw_json_link.h>
#include <doctest/doctest.h>
#include <gtopt/compressed_text_file.hpp>
#include <gtopt_stability/json/json_models.hpp>
#include <gtopt_stability/models/block_diagram_dae.hpp>
#include <gtopt_stability/models/model_library.hpp>
#include <gtopt_stability/models/model_loader.hpp>
#include <gtopt_stability/models/model_registry.hpp>
#include <gtopt_stability/models/param_expr.hpp>
#include <gtopt_stability/models/param_resolver.hpp>
#include <gtopt_stability/simulation.hpp>

#include "error_of.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;

namespace
{

/// CONs from a map (the expression tests).
class MapResolver final : public ParamResolver
{
public:
  explicit MapResolver(std::map<std::string, double, std::less<>> values)
      : m_values_(std::move(values))
  {
  }
  [[nodiscard]] std::optional<double> find(std::string_view name) const override
  {
    if (const auto it = m_values_.find(name); it != m_values_.end()) {
      return it->second;
    }
    return std::nullopt;
  }

private:
  std::map<std::string, double, std::less<>> m_values_;
};

double eval_or_nan(std::string_view expr, const ParamResolver& r)
{
  return eval_param_expr(expr, r).value_or(
      std::numeric_limits<double>::quiet_NaN());
}

/// One default-constructed record of every graph model, so that a model
/// no case uses (TGOV5, UEL1, UEL2C, SCL1C) is still compared.
DynamicSystem default_records()
{
  DynamicSystem d;
  d.sexs_array.emplace_back();
  d.ieeet1_array.emplace_back();
  d.tgov1_array.emplace_back();
  d.stab1_array.emplace_back();
  d.ieeest_array.emplace_back();
  d.esst4b_array.emplace_back();
  d.esac7b_array.emplace_back();
  d.pss2a_array.emplace_back();
  d.ggov1_array.emplace_back();
  d.pidgov_array.emplace_back();
  d.ieeeg3_array.emplace_back();
  d.ieeeg1_array.emplace_back();
  d.tgov5_array.emplace_back();
  d.reeca_array.emplace_back();
  d.reecc_array.emplace_back();
  d.reecd_array.emplace_back();
  d.reecb_array.emplace_back();
  d.repca_array.emplace_back();
  d.esst1a_array.emplace_back();
  d.esac8b_array.emplace_back();
  d.esdc1a_array.emplace_back();
  d.ieeex1_array.emplace_back();
  d.esdc4b_array.emplace_back();
  d.esac1a_array.emplace_back();
  d.exac1_array.emplace_back();
  d.exac2_array.emplace_back();
  d.scrx_array.emplace_back();
  d.gast_array.emplace_back();
  d.pss1a_array.emplace_back();
  d.oel2c_array.emplace_back();
  d.uel1_array.emplace_back();
  d.uel2c_array.emplace_back();
  d.scl1c_array.emplace_back();
  return d;
}

}  // namespace

TEST_CASE("param_expr: C++ precedence, comparisons and builtins")  // NOLINT
{
  const MapResolver r {{
      {"a", 2.0},
      {"b", 3.0},
      {"c", 0.5},
      {"neg", -1.0},
  }};
  SUBCASE("arithmetic, left associative, unary minus")
  {
    CHECK(eval_or_nan("a+b*c", r) == 2.0 + (3.0 * 0.5));
    CHECK(eval_or_nan("a-b-c", r) == (2.0 - 3.0) - 0.5);
    CHECK(eval_or_nan("a/b/c", r) == (2.0 / 3.0) / 0.5);
    CHECK(eval_or_nan("a*a/12", r) == (2.0 * 2.0) / 12.0);
    CHECK(eval_or_nan("-a*b", r) == -2.0 * 3.0);
    CHECK(eval_or_nan("-(a+b)", r) == -5.0);
    CHECK(eval_or_nan(" 1e-3 * a ", r) == 1e-3 * 2.0);
  }
  SUBCASE("comparisons bind below + and -, and read 1 / 0")
  {
    CHECK(eval_or_nan("a<b", r) == 1.0);
    CHECK(eval_or_nan("a>b", r) == 0.0);
    // neg = -1: (neg > 0) is 0 and (neg < 0) is 1, so 1 - 0 - 1
    CHECK(eval_or_nan("1 - (neg > 0) - (neg < 0)", r) == 0.0);
    CHECK(eval_or_nan("a+1<b", r) == 0.0);  // (a + 1) < b
    CHECK(eval_or_nan("1.1*c+1000*(c<0.000001)", r) == 1.1 * 0.5);
  }
  SUBCASE("builtins")
  {
    CHECK(eval_or_nan("pi", r) == std::numbers::pi);
    CHECK(std::isinf(eval_or_nan("inf", r)));
    CHECK(eval_or_nan("sin(c)", r) == std::sin(0.5));
    CHECK(eval_or_nan("a*cos(c)", r) == 2.0 * std::cos(0.5));
    CHECK(eval_or_nan("sqrt(a)", r) == std::sqrt(2.0));
    CHECK(eval_or_nan("min(max(b-6,0),2)*a", r) == 0.0);
    CHECK(eval_or_nan("min(a,b)", r) == 2.0);
    CHECK(eval_or_nan("max(a,b)", r) == 3.0);
  }
  SUBCASE("if(c, a, b): a when c != 0, the guards of the tables")
  {
    const MapResolver g {{{"t1", 0.0}, {"t2", 3.0}, {"vmin", -0.5}}};
    // t1 > 0 ? t2 / t1 : 1 (t2 / t1 = inf is computed and dropped)
    CHECK(eval_or_nan("if(t1>0,t2/t1,1)", g) == 1.0);
    CHECK(eval_or_nan("if(t2>0,t1/t2,1)", g) == 0.0);
    // the zero is +0, not vmin * 0 = -0 (bit parity with the tables)
    CHECK(!std::signbit(eval_or_nan("if(t1>0,vmin,0)", g)));
    CHECK(std::signbit(eval_or_nan("vmin*(t1>0)", g)));
    CHECK(eval_or_nan("if(vmin,if(t2>0,7,8),9)", g) == 7.0);
    CHECK(eval_or_nan("-if(t2>1e-6,1.1*t2,1000)", g) == -(1.1 * 3.0));
    CHECK_FALSE(check_param_expr("if(a,b)").has_value());
  }
  SUBCASE("min / max keep std::min / std::max's tie and NaN rules")
  {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const MapResolver z {{{"pz", 0.0}, {"nz", -0.0}, {"n", nan}}};
    // a tie returns the first argument (the sign of zero shows it)
    CHECK(std::signbit(eval_or_nan("min(nz,pz)", z)));
    CHECK(!std::signbit(eval_or_nan("min(pz,nz)", z)));
    CHECK(std::signbit(eval_or_nan("max(nz,pz)", z)));
    // a NaN second argument is never picked
    CHECK(eval_or_nan("min(pz,n)", z) == 0.0);
    CHECK(eval_or_nan("max(pz,n)", z) == 0.0);
  }
  SUBCASE("check_param_expr lists the CONs, not the builtins")
  {
    const auto cons = check_param_expr("ki+kp*cos(thetap)*xl");
    REQUIRE_MESSAGE(cons.has_value(), gtopt::stab::test::error_of(cons));
    CHECK(*cons == std::vector<std::string> {"ki", "kp", "thetap", "xl"});
    const auto guarded = check_param_expr("if(t1>0,t2/t1,1)");
    REQUIRE_MESSAGE(guarded.has_value(), gtopt::stab::test::error_of(guarded));
    CHECK(*guarded == std::vector<std::string> {"t1", "t2", "t1"});
  }
  SUBCASE("errors name the position or the CON")
  {
    for (const std::string_view bad :
         {"", "a+", "(a", "a)", "a $ b", "min(a)", "sin(a,b)", "1.2.3", "a b"})
    {
      CAPTURE(bad);
      CHECK_FALSE(check_param_expr(bad).has_value());
    }
    const auto unknown = eval_param_expr("a*zz", r);
    REQUIRE_FALSE(unknown.has_value());
    CHECK(unknown.error().find("unknown CON 'zz'") != std::string::npos);
    const auto pos = check_param_expr("a + * b");
    REQUIRE_FALSE(pos.has_value());
    CHECK(pos.error().find("position 5") != std::string::npos);
  }
}

TEST_CASE("models_json loader: =expression parameters and limits")  // NOLINT
{
  constexpr std::string_view k_file = R"({
  "format": "gtopt-stab-models/1",
  "model_array": [{
    "model": "expr_lag",
    "reference": "test: =expression parameters",
    "inputs": [{"id": "u", "endpoint": "machine.vt"}],
    "outputs": [{"id": "y", "endpoint": "machine.efd"}],
    "blocks": [{"id": "lag", "kernel": "lag",
                "params": {"k": "=1/ka", "t": "=ta_tb*tb"},
                "limit": "nonwindup", "lim_min": "=-emax", "lim_max": "emax",
                "state": "x"}],
    "edges": [{"from": "u", "to": "lag.in"}, {"from": "lag.out", "to": "y"}]
  }]
})";
  ModelLoader loader;
  const auto ok = loader.load_text("expr.json", k_file);
  REQUIRE_MESSAGE(ok.has_value(), gtopt::stab::test::error_of(ok));
  const MapResolver rec {
      {{"ka", 4.0}, {"ta_tb", 0.1}, {"tb", 10.0}, {"emax", 3.0}}};
  const auto cg = loader.compile("expr_lag", rec);
  REQUIRE_MESSAGE(cg.has_value(), gtopt::stab::test::error_of(cg));
  REQUIRE(cg->blocks.size() == 1);
  CHECK(cg->blocks[0].par[0] == 1.0 / 4.0);
  CHECK(cg->blocks[0].par[1] == 0.1 * 10.0);
  CHECK(cg->blocks[0].vmin == -3.0);
  CHECK(cg->blocks[0].vmax == 3.0);

  SUBCASE("an unknown CON in an expression is a compile error naming it")
  {
    const MapResolver partial {{{"ka", 4.0}, {"tb", 10.0}, {"emax", 3.0}}};
    const auto bad = loader.compile("expr_lag", partial);
    REQUIRE_FALSE(bad.has_value());
    CHECK(bad.error().find("ta_tb") != std::string::npos);
  }
  SUBCASE("a malformed expression is a load error naming the block")
  {
    std::string text {k_file};
    text.replace(text.find("=1/ka"), 5, "=1/*ka");
    ModelLoader bad;
    const auto r = bad.load_text("bad.json", text);
    REQUIRE_FALSE(r.has_value());
    CHECK(r.error().find("block 'lag'") != std::string::npos);
  }
}

TEST_CASE("models_json: the power and timer kernels have a spelling")  // NOLINT
{
  CHECK(kernel_from_name("power") == Kernel::power);
  CHECK(kernel_from_name("timer") == Kernel::timer);
  CHECK(kernel_json_name(Kernel::power) == "power");
  CHECK(kernel_json_name(Kernel::timer) == "timer");
}

TEST_CASE("--dump-models: the compiled graphs as one models.json")  // NOLINT
{
  const auto all = dump_models_json();
  REQUIRE_MESSAGE(all.has_value(), gtopt::stab::test::error_of(all));
  const auto file = daw::json::from_json<JsonModelFile>(*all);
  CHECK(file.format == "gtopt-stab-models/1");
  CHECK(file.model_array.size() == 33);

  const std::vector<std::string_view> two {"sexs", "esst4b"};
  const auto some = dump_models_json(two);
  REQUIRE_MESSAGE(some.has_value(), gtopt::stab::test::error_of(some));
  CHECK(daw::json::from_json<JsonModelFile>(*some).model_array.size() == 2);

  const std::vector<std::string_view> machine {"genrou"};
  CHECK_FALSE(dump_models_json(machine).has_value());
  const std::vector<std::string_view> unknown {"nosuch"};
  CHECK_FALSE(dump_models_json(unknown).has_value());
}

TEST_CASE("models_json parity: the bundled library = the committed golden")  // NOLINT
{
  // the models with native hooks stay compiled (REPC_A: fanout +
  // init_finish); every other graph model is a bundled library file
  std::vector<std::string> hooked;
  for (const auto& kind : model_registry()) {
    if (kind.model_json == nullptr) {
      continue;
    }
    JsonModelDef def;
    kind.model_json(def);
    if (def.fanout || def.init_finish) {
      hooked.emplace_back(kind.name);
      continue;
    }
  }
  // REPC_A (fanout + init_finish) waits for its hooks as data
  CHECK(hooked == std::vector<std::string> {"repca"});

  // the committed golden: the frozen dump the library is checked
  // against, record by record and bit by bit
  const auto golden_text =
      gtopt::read_text_file(gtopt::stab::test::golden_models_path());
  REQUIRE_MESSAGE(golden_text.has_value(),
                  gtopt::stab::test::error_of(golden_text));
  ModelLoader golden;
  const auto loaded =
      golden.load_text("models_golden.json", *golden_text);
  REQUIRE_MESSAGE(loaded.has_value(), gtopt::stab::test::error_of(loaded));

  // the bundled library itself must load (the registry builds from it)
  const auto lib = bundled_library();
  REQUIRE_MESSAGE(lib.has_value(), gtopt::stab::test::error_of(lib));

  // the records: a default one of every model, then every case side-car
  std::vector<std::pair<std::string, DynamicSystem>> systems;
  systems.emplace_back("default records", default_records());
  std::size_t unreadable = 0;
  for (const auto& entry : std::filesystem::recursive_directory_iterator(
           gtopt::stab::test::case_path("")))
  {
    const auto name = entry.path().filename().string();
    if (!entry.is_regular_file() || !name.ends_with(".dyn.json")) {
      continue;
    }
    auto dyn = load_dynamic_system(entry.path());
    if (!dyn) {
      ++unreadable;  // e.g. a side-car merged over another one
      MESSAGE(
          std::format("skipped {}: {}", entry.path().string(), dyn.error()));
      continue;
    }
    systems.emplace_back(entry.path().string(), std::move(*dyn));
  }
  CHECK(systems.size() > 100);
  MESSAGE(
      std::format("{} side-cars, {} skipped", systems.size() - 1, unreadable));

  std::map<std::string_view, std::size_t> records;
  std::vector<std::string> diffs;
  for (const auto& kind : model_registry()) {
    if (kind.json_parity == nullptr
        || std::ranges::find(hooked, kind.name) != hooked.end())
    {
      continue;
    }
    for (const auto& [source, dyn] : systems) {
      auto r = kind.json_parity(dyn, golden);
      records[kind.name] += r.records;
      for (auto& d : r.diffs) {
        diffs.push_back(std::format("{}: {}", source, d));
      }
    }
  }
  for (const auto& [model, n] : records) {
    CAPTURE(model);
    CHECK(n >= 1);
  }
  CHECK(records.size() == 32);
  constexpr std::size_t k_show = 40;
  for (std::size_t i = 0; i < diffs.size() && i < k_show; ++i) {
    MESSAGE(diffs[i]);
  }
  CHECK_MESSAGE(diffs.empty(),
                std::format("{} differences (first {} above)",
                            diffs.size(),
                            std::min(diffs.size(), k_show)));
}
