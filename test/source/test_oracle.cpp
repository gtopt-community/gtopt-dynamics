// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      test_oracle.cpp
 * @brief     Tests of the stability-oracle prototype
 * @date      2026-12-13
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * The wiring (models.json instance by generator uid → BlockDiagramDae),
 * the one-shot evaluation (stable/unstable, reproducible) and the JSON
 * contract of the request.  The e2e over the gtopt_oracle binary on the
 * example case runs when the test build has the target (all/): the
 * binary path arrives in GTOPT_DYN_ORACLE_BIN.
 */

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include <doctest/doctest.h>

#include <gtopt/json/json_parse_policy.hpp>
#include <gtopt_stability/json/json_oracle.hpp>
#include <gtopt_stability/oracle.hpp>

#include "error_of.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::error_of;

namespace
{

/// examples/oracle, next to the cases dir the suite is compiled with.
std::filesystem::path examples_dir()
{
  return std::filesystem::path {GTOPT_DYN_CASES_DIR}.parent_path()
         / "examples/oracle";
}

std::string read_file(const std::filesystem::path& path)
{
  std::ifstream f(path, std::ios::binary);
  return std::string {std::istreambuf_iterator<char>(f),
                      std::istreambuf_iterator<char>()};
}

OracleRequest example_request(const std::string& name)
{
  auto request =
      parse_oracle_request(read_file(examples_dir() / name), examples_dir());
  if (!request) {
    FAIL("parse ", name, ": ", request.error());
  }
  return std::move(*request);
}

/// The metric of `name` (nullptr: none).
const OracleMetric* metric_of(const OracleVerdict& verdict, std::string_view n)
{
  for (const auto& m : verdict.metrics) {
    if (m.name == n) {
      return &m;
    }
  }
  return nullptr;
}

void check_same_verdict(const OracleVerdict& a, const OracleVerdict& b)
{
  REQUIRE(a.metrics.size() == b.metrics.size());
  CHECK(a.stable == b.stable);
  CHECK(a.shed_mw == b.shed_mw);
  CHECK(a.tripped_mw == b.tripped_mw);
  CHECK(a.stats.steps == b.stats.steps);
  for (std::size_t k = 0; k < a.metrics.size(); ++k) {
    CAPTURE(k);
    CHECK(a.metrics[k].name == b.metrics[k].name);
    CHECK(a.metrics[k].margin.value == b.metrics[k].margin.value);
    CHECK(a.metrics[k].margin.t == b.metrics[k].margin.t);
  }
}

}  // namespace

TEST_CASE("oracle request: zip of the demand contract")  // NOLINT
{
  const auto parse_with = [](const char* zip)
  {
    const std::string text = std::format(R"({{
    "format": "gtopt-stab-oracle/1",
    "system": {{
      "bus_array": [{{"uid": 1, "name": "b", "type": "slack"}}],
      "demand_array": [
        {{"uid": 31, "name": "d1", "bus": 1, "p": 10, "q": 3{}}}
      ]
    }}
  }})",
                                         zip);
    return parse_oracle_request(text);
  };
  SUBCASE("absent zip: constant power (pp = qp = 1)")
  {
    const auto r = parse_with("");
    REQUIRE_MESSAGE(r.has_value(), error_of(r));
    REQUIRE(r->dynamics.zip_load_array.size() == 1);
    const auto& z = r->dynamics.zip_load_array.front();
    CHECK(*z.pp == 1.0);
    CHECK(*z.qp == 1.0);
    CHECK(*z.pz == 0.0);
    CHECK(*z.pi == 0.0);
    CHECK(*z.qz == 0.0);
    CHECK(*z.qi == 0.0);
  }
  SUBCASE("given zip: the shares verbatim; an unset triple is all-power")
  {
    const auto r = parse_with(R"(, "zip": {"pz": 0.5, "pi": 0.2, "pp": 0.3})");
    REQUIRE_MESSAGE(r.has_value(), error_of(r));
    REQUIRE(r->dynamics.zip_load_array.size() == 1);
    const auto& z = r->dynamics.zip_load_array.front();
    CHECK(*z.pz == 0.5);
    CHECK(*z.pi == 0.2);
    CHECK(*z.pp == 0.3);
    CHECK(*z.qp == 1.0);  // Q triple unset: constant power
    CHECK(*z.qz == 0.0);  // the engine default (qz = 1) never leaks
  }
  SUBCASE("gtopt's serialised zip: an all-zero triple is constant power")
  {
    // gtopt's ZipLoad has plain doubles: every share is written, and
    // "all zeros = fixed PQ" (gtopt demand.hpp) — never "sum to 0"
    const auto r = parse_with(R"(, "zip": {"pz": 0.4, "pi": 0, "pp": 0.6,
        "qz": 0, "qi": 0, "qp": 0})");
    REQUIRE_MESSAGE(r.has_value(), error_of(r));
    REQUIRE(r->dynamics.zip_load_array.size() == 1);
    const auto& z = r->dynamics.zip_load_array.front();
    CHECK(*z.pz == 0.4);
    CHECK(*z.pp == 0.6);
    CHECK(*z.qz == 0.0);
    CHECK(*z.qi == 0.0);
    CHECK(*z.qp == 1.0);
  }
  SUBCASE("shares that do not sum to 1 are an error")
  {
    const auto r = parse_with(R"(, "zip": {"pz": 0.2, "pp": 0.3})");
    REQUIRE_FALSE(r.has_value());
    CHECK(r.error().contains("sum"));
  }
  SUBCASE("a bad format is an error")
  {
    const auto r = parse_oracle_request(std::format(
        R"({{"format": "something/9", "system": {{"bus_array": []}}}})"));
    REQUIRE_FALSE(r.has_value());
    CHECK(r.error().contains("format"));
  }
}

TEST_CASE("oracle evaluate: f_base must be positive")  // NOLINT
{
  OracleRequest request {};
  request.system.options.f_base = 0.0;
  const auto verdict = oracle_evaluate(request);
  REQUIRE_FALSE(verdict.has_value());
  CHECK(verdict.error().code == EnvStatus::input);
  CHECK(std::string {verdict.error().message}.contains("f_base"));
}

TEST_CASE("oracle wiring: a models.json instance per generator uid")  // NOLINT
{
  ModelLoader loader;
  const auto loaded =
      loader.load_file(examples_dir() / "models.json");
  REQUIRE_MESSAGE(loaded.has_value(), error_of(loaded));
  REQUIRE(loader.contains("tgov1"));

  const auto request = example_request("line_trip.json");
  const std::vector<ModelInstance> none {};
  SUBCASE("no instances: an empty wiring")
  {
    auto wiring = make_model_instance_wiring(loader, none);
    REQUIRE_MESSAGE(wiring.has_value(), error_of(wiring));
    CHECK(!wiring.value());  // an empty std::function: no extra controllers
  }
  SUBCASE("a model the loader does not have is an error naming the instance")
  {
    std::vector<ModelInstance> bad {request.model_instances.front()};
    bad.front().model = "nope";
    const auto wiring = make_model_instance_wiring(loader, bad);
    REQUIRE_FALSE(wiring.has_value());
    CHECK(wiring.error().contains("g2_gov"));
    CHECK(wiring.error().contains("nope"));
  }
  SUBCASE("an unknown role is an error")
  {
    std::vector<ModelInstance> bad {request.model_instances.front()};
    bad.front().role = "turbine";
    const auto wiring = make_model_instance_wiring(loader, bad);
    REQUIRE_FALSE(wiring.has_value());
    CHECK(wiring.error().contains("role"));
  }
  SUBCASE("the instance builds a tgov1 device on generator 22")
  {
    auto wiring = make_model_instance_wiring(loader, request.model_instances);
    REQUIRE_MESSAGE(wiring.has_value(), error_of(wiring));
    BuildOptions build_opts {};
    build_opts.extra_controllers = *wiring;
    auto sim = Simulation::build(request.system, request.dynamics, build_opts);
    REQUIRE_MESSAGE(sim.has_value(), error_of(sim));
    bool found = false;
    for (const auto& [gen, dev] : (*sim)->controllers()) {
      if (dev->model() == "tgov1") {
        found = true;
        CHECK(gen == 22);
        CHECK(dev->name() == "g2_gov");
      }
    }
    CHECK(found);
  }
  SUBCASE("an instance on an unknown generator uid fails the build")
  {
    std::vector<ModelInstance> bad {request.model_instances.front()};
    bad.front().generator = 999;
    auto wiring = make_model_instance_wiring(loader, bad);
    REQUIRE_MESSAGE(wiring.has_value(), error_of(wiring));
    BuildOptions build_opts {};
    build_opts.extra_controllers = *wiring;
    const auto sim = Simulation::build(request.system, request.dynamics,
                                       build_opts);
    REQUIRE_FALSE(sim.has_value());
    CHECK(sim.error().contains("g2_gov"));
  }
}

TEST_CASE("oracle evaluate: the line-trip contingency is stable, twice")  // NOLINT
{
  const auto request = example_request("line_trip.json");
  auto a = oracle_evaluate(request);
  REQUIRE_MESSAGE(a.has_value(), error_of(a));
  CHECK(a->stable);
  for (const auto& m : a->metrics) {
    CAPTURE(m.name);
    CHECK(std::isfinite(m.margin.value));
    CHECK(m.margin.value >= 0.0);
  }
  const auto* nadir = metric_of(*a, "nadir");
  REQUIRE(nadir != nullptr);
  CHECK(nadir->margin.unit == "Hz");
  CHECK(nadir->margin.where.front() == 21);  // the island's lowest-index
                                             // machine reports the nadir
  const auto b = oracle_evaluate(request);
  REQUIRE_MESSAGE(b.has_value(), error_of(b));
  check_same_verdict(*a, *b);
}

TEST_CASE("oracle evaluate: the slow-cleared fault is unstable, twice")  // NOLINT
{
  const auto request = example_request("fault_slow_clear.json");
  auto a = oracle_evaluate(request);
  REQUIRE_MESSAGE(a.has_value(), error_of(a));
  CHECK_FALSE(a->stable);
  const auto* spread = metric_of(*a, "angle_spread");
  REQUIRE(spread != nullptr);
  CHECK(spread->margin.value < 0.0);
  CHECK(spread->margin.verdict == Verdict::fail);
  const auto b = oracle_evaluate(request);
  REQUIRE_MESSAGE(b.has_value(), error_of(b));
  check_same_verdict(*a, *b);
}

TEST_CASE("oracle evaluate: trajectories on request")  // NOLINT
{
  auto request = example_request("line_trip.json");
  request.record_trajectories = true;
  request.output_dt = 0.05;
  const auto verdict = oracle_evaluate(request);
  REQUIRE_MESSAGE(verdict.has_value(), error_of(verdict));
  REQUIRE(verdict->trajectories.has_value());
  CHECK(verdict->trajectories->t.size() > 10);
  CHECK(verdict->trajectories->t.front() == 0.0);
  CHECK(verdict->trajectories->names.size()
        == verdict->trajectories->z.front().size());
}

TEST_CASE("oracle verdict: the JSON round-trips")  // NOLINT
{
  const auto verdict = oracle_evaluate(example_request("line_trip.json"));
  REQUIRE_MESSAGE(verdict.has_value(), error_of(verdict));
  const std::string json = oracle_verdict_to_json(*verdict);
  auto text = json;
  const auto out = daw::json::from_json<OracleVerdictOut>(
      gtopt::json_document(text), gtopt::StrictParsePolicy);
  REQUIRE(out.format == "gtopt-stab-oracle-result/1");
  CHECK(out.stable == verdict->stable);
  REQUIRE(out.metrics.size() == verdict->metrics.size());
  for (std::size_t k = 0; k < out.metrics.size(); ++k) {
    CHECK(out.metrics[k].name == verdict->metrics[k].name);
    CHECK(out.metrics[k].margin == verdict->metrics[k].margin.value);
    CHECK(out.metrics[k].verdict == "pass");
  }
}

#ifdef GTOPT_DYN_ORACLE_BIN
TEST_CASE("e2e: gtopt_oracle on the example case")  // NOLINT
{
  const std::filesystem::path bin {GTOPT_DYN_ORACLE_BIN};
  const auto dir = std::filesystem::temp_directory_path()
                   / std::format("gtopt_oracle_e2e_{}", ::getpid());
  std::filesystem::create_directories(dir);
  const auto run = [&](const std::string& request, const char* out)
  {
    const std::string cmd = std::format("\"{}\" \"{}\" --out \"{}\"",
                                        bin.string(),
                                        (examples_dir() / request).string(),
                                        (dir / out).string());
    const int rc = std::system(cmd.c_str());
    REQUIRE_MESSAGE(rc == 0, "gtopt_oracle exited ", rc, " (", cmd, ")");
    auto text = read_file(dir / out);
    return daw::json::from_json<OracleVerdictOut>(
        gtopt::json_document(text), gtopt::StrictParsePolicy);
  };
  SUBCASE("the line trip is stable with four margins")
  {
    const auto out = run("line_trip.json", "stable.json");
    CHECK(out.stable);
    REQUIRE(out.metrics.size() == 4);
    CHECK(out.stats.steps > 0);
  }
  SUBCASE("the slow-cleared fault is unstable")
  {
    const auto out = run("fault_slow_clear.json", "unstable.json");
    CHECK_FALSE(out.stable);
  }
  SUBCASE("a bad request exits 1 with no verdict file")
  {
    const std::string cmd = std::format("\"{}\" \"{}\" --out \"{}\"",
                                        bin.string(),
                                        (dir / "nope.json").string(),
                                        (dir / "bad.json").string());
    CHECK(std::system(cmd.c_str()) != 0);
    CHECK_FALSE(std::filesystem::exists(dir / "bad.json"));
  }
  std::filesystem::remove_all(dir);
}
#endif
