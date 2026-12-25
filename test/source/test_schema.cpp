// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
#include <algorithm>
#include <fstream>
#include <map>
#include <optional>
#include <sstream>
#include <string>
#include <string_view>
#include <vector>

#include <daw/json/daw_json_link.h>
#include <doctest/doctest.h>
#include <gtopt_stability/json/json_run_output.hpp>
#include <gtopt_stability/json/json_schema.hpp>
#include <gtopt_stability/run_output.hpp>
#include <gtopt_stability/schema.hpp>
#include <gtopt_stability/schema_types.hpp>

#include "test_helpers.hpp"

using namespace gtopt::stab;

namespace
{

const SchemaModel* find_model(const SchemaRegistry& reg,
                              std::string_view doc,
                              std::string_view name)
{
  for (const auto& d : reg.documents) {
    if (d.name != doc) {
      continue;
    }
    for (const auto& m : d.models) {
      if (m.name == name) {
        return &m;
      }
    }
  }
  return nullptr;
}

const SchemaField* find_field(const SchemaModel& m, std::string_view name)
{
  const auto it = std::ranges::find(m.fields, name, &SchemaField::name);
  return it == m.fields.end() ? nullptr : &*it;
}

}  // namespace

TEST_CASE("Schema registry mirrors the daw contracts")  // NOLINT
{
  const auto reg = make_schema_registry();
  REQUIRE(reg.documents.size() == 2);
  CHECK(reg.documents[0].name == "network");
  CHECK(reg.documents[1].suffix == ".dyn.json");

  SUBCASE("every dynamic array member is a model")
  {
    for (const auto* name : {"gencls",
                             "genrou",
                             "sixth",
                             "sexs",
                             "ieeet1",
                             "tgov1",
                             "stab1",
                             "zip_load",
                             "event",
                             "options"})
    {
      CAPTURE(name);
      CHECK(find_model(reg, "dynamic", name) != nullptr);
    }
    for (const auto* name : {"options", "bus", "line", "generator", "demand"}) {
      CAPTURE(name);
      CHECK(find_model(reg, "network", name) != nullptr);
    }
  }

  SUBCASE("types, required members and defaults")
  {
    const auto* sexs = find_model(reg, "dynamic", "sexs");
    REQUIRE(sexs != nullptr);
    CHECK(sexs->key == "sexs_array");
    CHECK(sexs->kind == "array");
    CHECK(sexs->role == "exciter");
    CHECK(sexs->attach.value_or("") == "generator");
    const auto* k = find_field(*sexs, "k");
    REQUIRE(k != nullptr);
    CHECK(k->type == "number");
    CHECK(k->required);
    CHECK(k->default_number.value_or(-1.0) == doctest::Approx(1.0));
    CHECK(k->unit.value_or("") == "p.u.");
    const auto* uid = find_field(*sexs, "uid");
    REQUIRE(uid != nullptr);
    CHECK(uid->type == "integer");
    const auto* gen = find_field(*sexs, "generator");
    REQUIRE(gen != nullptr);
    CHECK(gen->reference.value_or("") == "generator");

    const auto* gencls = find_model(reg, "dynamic", "gencls");
    REQUIRE(gencls != nullptr);
    CHECK(gencls->role == "machine");
    const auto* mbase = find_field(*gencls, "mbase");
    REQUIRE(mbase != nullptr);
    CHECK_FALSE(mbase->required);
    CHECK_FALSE(mbase->default_number.has_value());
    CHECK(mbase->unit.value_or("") == "MVA");
    const auto* swing = find_field(*gencls, "swing");
    REQUIRE(swing != nullptr);
    CHECK(swing->type == "string");
    CHECK(swing->choices.value_or(gtopt::Array<gtopt::Name> {}).size() == 5);

    const auto* line = find_model(reg, "network", "line");
    REQUIRE(line != nullptr);
    const auto* active = find_field(*line, "active");
    REQUIRE(active != nullptr);
    CHECK(active->type == "boolean");
    CHECK(find_field(*line, "bus_a")->reference.value_or("") == "bus");

    const auto* ev = find_model(reg, "dynamic", "event");
    REQUIRE(ev != nullptr);
    CHECK(ev->role == "event");
    CHECK_FALSE(ev->attach.has_value());
    CHECK(find_field(*ev, "bus")->reference.value_or("") == "bus");

    const auto* opts = find_model(reg, "dynamic", "options");
    REQUIRE(opts != nullptr);
    CHECK(opts->kind == "object");
  }

  SUBCASE("every member has a type the GUI understands")
  {
    for (const auto& d : reg.documents) {
      for (const auto& m : d.models) {
        for (const auto& f : m.fields) {
          CAPTURE(m.name);
          CAPTURE(f.name);
          CHECK(f.type != "unsupported");
        }
      }
    }
  }

  SUBCASE("the JSON dump parses back")
  {
    const auto text = dump_schema_json();
    const auto back = daw::json::from_json<SchemaRegistry>(text);
    REQUIRE(back.documents.size() == reg.documents.size());
    CHECK(back.documents[1].models.size() == reg.documents[1].models.size());
  }
}

TEST_CASE("Schema walker types lists and maps of scalars")  // NOLINT
{
  using namespace daw::json;
  using gtopt::stab::detail::schema_type_name;
  using StrMap = std::map<std::string, std::string>;
  using NumMap = std::map<std::string, double>;
  // json_array<name, element, container>; json_array_null<name,
  // container, element>
  static_assert(
      schema_type_name<json_array<"a", std::string, std::vector<std::string>>>()
      == "array<string>");
  static_assert(
      schema_type_name<
          json_array_null<"a", std::vector<std::string>, std::string>>()
      == "array<string>");
  static_assert(schema_type_name<json_array<"a", double, std::vector<double>>>()
                == "array<number>");
  static_assert(schema_type_name<json_key_value<"m", StrMap, std::string>>()
                == "map<string>");
  static_assert(schema_type_name<json_key_value<"m", NumMap, double>>()
                == "map<number>");
  static_assert(schema_type_name<
                    json_key_value_null<"m", std::optional<NumMap>, double>>()
                == "map<number>");
  // and the members of the dyn.json v2 side-car that use them
  const auto reg = make_schema_registry();
  const auto type_of = [&](std::string_view model, std::string_view field)
  {
    for (const auto& d : reg.documents) {
      for (const auto& m : d.models) {
        for (const auto& f : m.fields) {
          if (m.name == model && f.name == field) {
            return f.type;
          }
        }
      }
    }
    return Name {};
  };
  CHECK(type_of("provenance", "notes") == "array<string>");
  CHECK(type_of("provenance", "fallback_params") == "array<string>");
  CHECK(type_of("unmapped", "units") == "array<string>");
}

TEST_CASE(
    "Schema block graph round-trips; only declared models have one")  // NOLINT
{
  using namespace gtopt::stab;

  SUBCASE("the block-graph controllers declare one, nothing else does")
  {
    const auto reg = make_schema_registry();
    for (const auto& doc : reg.documents) {
      for (const auto& m : doc.models) {
        CAPTURE(m.name);
        const bool graph = m.name == "sexs" || m.name == "ieeet1"
            || m.name == "tgov1" || m.name == "stab1" || m.name == "ieeest"
            || m.name == "esst4b" || m.name == "pss2a" || m.name == "ggov1"
            || m.name == "esac7b" || m.name == "pidgov" || m.name == "ieeeg1"
            || m.name == "tgov5" || m.name == "reeca" || m.name == "reecb"
            || m.name == "reecc" || m.name == "reecd" || m.name == "repca"
            || m.name == "esst1a" || m.name == "esac8b" || m.name == "esdc1a"
            || m.name == "esac1a" || m.name == "exac2" || m.name == "exac1"
            || m.name == "ieeex1" || m.name == "esdc4b" || m.name == "scrx"
            || m.name == "gast" || m.name == "pss1a" || m.name == "oel2c"
            || m.name == "uel1" || m.name == "uel2c" || m.name == "scl1c"
            || m.name == "ieeeg3";
        CHECK(m.blocks.has_value() == graph);
      }
    }
  }

  SUBCASE("graph serialises in the GUI shape and parses back")
  {
    SchemaModel m {
        .name = "sexs",
        .key = "sexs_array",
        .kind = "array",
        .role = "exciter",
    };
    m.blocks = SchemaBlockGraph {
        .reference = Name {"PSS/E SEXS"},
        .inputs =
            {
                {
                    .id = "vt",
                    .unit = Name {"p.u."},
                    .source = Name {"machine.vt"},
                },
                {
                    .id = "vs",
                    .source = Name {"slot.pss.vs"},
                    .optional = true,
                },
            },
        .outputs =
            {
                {
                    .id = "efd",
                    .sink = Name {"machine.efd"},
                },
            },
        .blocks =
            {
                {
                    .id = "sum",
                    .type = "sum",
                    .signs = Name {"+-+"},
                    .inputs =
                        Array<Name> {
                            "vref",
                            "vt",
                            "vs",
                        },
                },
                {
                    .id = "exc",
                    .type = "lag",
                    .params =
                        {
                            {"k", "k"},
                            {"t", "te"},
                        },
                    .limits =
                        SchemaBlockLimits {
                            .min = Name {"emin"},
                            .max = Name {"emax"},
                            .kind = Name {"nonwindup"},
                        },
                    .state = Name {"efd"},
                },
            },
        .edges =
            {
                {
                    .from = "sum.out",
                    .to = "exc.in",
                },
                {
                    .from = "exc.out",
                    .to = "efd",
                },
            },
    };
    const auto text = daw::json::to_json(m);
    CHECK(text.find(R"("blocks":{"version":1)") != std::string::npos);
    CHECK(text.find(R"("params":{"k":"k","t":"te"})") != std::string::npos);
    const auto back = daw::json::from_json<SchemaModel>(text);
    REQUIRE(back.blocks.has_value());
    const auto& g = back.blocks.value_or(SchemaBlockGraph {});
    REQUIRE(g.blocks.size() == 2);
    CHECK(g.blocks[1].params.at("t") == "te");
    CHECK(g.blocks[1].limits.value_or(SchemaBlockLimits {}).kind
          == Name {"nonwindup"});
    CHECK(g.inputs[1].optional.value_or(false));
    CHECK(g.edges[1].to == "efd");
  }
}

TEST_CASE("Committed schema/registry.json matches the contracts")  // NOLINT
{
  // Fails when a contract changes and the registry is not regenerated:
  //   build/standalone/gtopt_dyn --dump-schema > schema/registry.json
  const std::ifstream in(GTOPT_DYN_SCHEMA_FILE, std::ios::binary);
  REQUIRE_MESSAGE(static_cast<bool>(in), "missing " GTOPT_DYN_SCHEMA_FILE);
  std::ostringstream ss;
  ss << in.rdbuf();
  const bool same = ss.str() == dump_schema_json();
  CHECK_MESSAGE(same,
                "schema/registry.json is stale: regenerate it with "
                "'gtopt_dyn --dump-schema > schema/registry.json'");
}

TEST_CASE("Run summary: AC operating point and progress")  // NOLINT
{
  auto c = test::load_case("kundur_k2a/k2a.json", "kundur_k2a/k2a.dyn.json");
  c.dyn.event_array.clear();
  auto sim = Simulation::build(c.net, c.dyn);
  REQUIRE(sim.has_value());
  SimulationOptions opts;
  opts.t_end = 0.2;
  std::vector<double> seen;
  opts.on_progress = [&seen](double t) { seen.push_back(t); };
  Trajectory traj;
  auto rep = (*sim)->run(opts, traj);
  REQUIRE(rep.has_value());
  REQUIRE_FALSE(seen.empty());
  CHECK(std::ranges::is_sorted(seen));
  CHECK(seen.back() == doctest::Approx(0.2));

  auto out = make_run_output(c.net, **sim, opts, *rep);
  CHECK(out.solver == "bdf");
  CHECK(out.unknowns > 0);
  REQUIRE(out.buses.size() == c.net.bus_array.size());
  REQUIRE(out.generators.size() == c.net.generator_array.size());
  for (const auto& b : out.buses) {
    CAPTURE(b.name);
    CHECK(b.vm > 0.9);
    CHECK(b.vm < 1.1);
    if (b.type == "slack") {
      CHECK(b.va_deg == doctest::Approx(0.0));
    }
  }
  // G1 is a PV unit scheduled at 700 MW
  CHECK(out.generators[0].p_mw == doctest::Approx(700.0).epsilon(1e-9));

  const auto back = daw::json::from_json<RunOutput>(run_output_json(out));
  CHECK(back.buses.size() == out.buses.size());
  CHECK(back.generators[0].q_mvar == doctest::Approx(out.generators[0].q_mvar));
  // the load flow's start and achieved mismatch are in the report
  CHECK(out.load_flow_start == "flat");  // no operating point in k2a
  CHECK(back.load_flow_start == out.load_flow_start);
  CHECK(back.load_flow_mismatch == doctest::Approx(out.load_flow_mismatch));
  CHECK_FALSE(back.phases.has_value());  // only the standalone sets it

  // the phase timings round-trip as the "phases" object
  out.phases = RunPhases {
      .load_s = 0.25,
      .build_s = 0.5,
      .integrate_s = 1.5,
      .write_s = 0.125,
  };
  const auto json = run_output_json(out);
  CHECK(json.contains("\"integrate_s\""));
  const auto back2 = daw::json::from_json<RunOutput>(json);
  REQUIRE(back2.phases.has_value());
  CHECK(back2.phases.value_or(RunPhases {}).integrate_s
        == doctest::Approx(1.5));
  CHECK(back2.phases.value_or(RunPhases {}).write_s == doctest::Approx(0.125));
}
