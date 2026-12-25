// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      test_case_files.cpp
 * @brief     A case as a file set (step 7): gtopt's merge_by_uid, its
 *            shared fixture, split cases equal to the single files
 */
#include <filesystem>
#include <format>
#include <fstream>
#include <span>
#include <string>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt/compressed_text_file.hpp>
#include <gtopt/json_canonical.hpp>
#include <gtopt/platform/process.hpp>
#include <gtopt_stability/case_files.hpp>
#include <gtopt_stability/gtopt_case.hpp>
#include <gtopt_stability/simulation.hpp>

#include "error_of.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;
namespace fs = std::filesystem;
namespace jcs = gtopt::jcs;
using gtopt::stab::test::case_path;

namespace
{

fs::path cf_test_dir(std::string_view tag)
{
  const auto d = fs::temp_directory_path()
      / std::format("stab-files-{}-{}", tag, gtopt::platform::current_pid());
  fs::remove_all(d);
  fs::create_directories(d);
  return d;
}

void cf_write(const fs::path& p, const jcs::JsonNode& doc)
{
  std::ofstream(p) << jcs::write(doc);
}

jcs::JsonNode cf_read(const fs::path& p)
{
  auto text = gtopt::read_text_file(p);
  REQUIRE(text.has_value());
  auto doc = jcs::parse(text.value_or(""));
  REQUIRE(doc.has_value());
  return std::move(*doc);
}

/// @p doc with only the members named in @p keep.
jcs::JsonNode cf_only(const jcs::JsonNode& doc,
                      std::initializer_list<std::string_view> keep)
{
  auto out = jcs::JsonNode::make_object();
  for (const auto& m : doc.members) {
    if (std::ranges::find(keep, std::string_view {m.first}) != keep.end()) {
      out.members.push_back(m);
    }
  }
  return out;
}

}  // namespace

TEST_CASE("case files: gtopt's shared merge_by_uid fixture")  // NOLINT
{
  const auto fixture = cf_read(fs::path {GTOPT_DYN_GTOPT_FIXTURES_DIR}
                               / "merge_by_uid" / "cases.json");
  const auto* cases = fixture.find("cases");
  REQUIRE(cases != nullptr);
  REQUIRE(cases->items.size() >= 20);
  const auto dir = cf_test_dir("fixture");
  int n = 0;
  for (const auto& c : cases->items) {
    CAPTURE(c.find("name")->text);
    std::vector<fs::path> files;
    for (const auto& f : c.find("files")->items) {
      files.push_back(dir / std::format("c{}_f{}.json", n, files.size()));
      std::ofstream(files.back()) << jcs::write(f);
    }
    ++n;
    const auto r = merge_case_file_set(files, CaseFileKind::network);
    CHECK(r.has_value() == c.find("ok")->boolean);
    if (const auto* kinds = c.find("kinds"); kinds != nullptr && !r) {
      for (const auto& k : kinds->items) {
        CHECK(r.error().contains(std::format("merge_by_uid {} ", k.text)));
      }
    }
    if (const auto* merged = c.find("merged"); merged != nullptr && r) {
      CHECK(r.value_or("") == merged->text);
    }
  }
  fs::remove_all(dir);
}

TEST_CASE("case files: a split case loads as the single files")  // NOLINT
{
  const auto dir = cf_test_dir("split");
  const auto net_file = case_path("kundur_k2a/k2a.json");
  const auto dyn_file = case_path("kundur_edac/k2a_edac.dyn.json");
  const auto net = cf_read(net_file);
  const auto dyn = cf_read(dyn_file);
  // the network in two files, the generators repeated identically
  cf_write(
      dir / "grid.json",
      cf_only(net, {"options", "bus_array", "line_array", "generator_array"}));
  cf_write(dir / "units.json",
           cf_only(net, {"generator_array", "demand_array"}));
  // the dynamics: machines and controls here, the events and the
  // protection reference in a file of another directory
  fs::create_directories(dir / "events");
  auto events = cf_only(dyn, {"event_array", "protection_files"});
  for (auto& m : events.members) {
    if (m.first == "protection_files") {
      for (auto& f : m.second.items) {
        f.text = (dyn_file.parent_path() / f.text).string();
      }
    }
  }
  cf_write(dir / "events" / "events.json", events);
  auto machines = dyn;
  std::erase_if(
      machines.members,
      [](const auto& m)
      { return m.first == "event_array" || m.first == "protection_files"; });
  cf_write(dir / "machines.json", machines);

  const auto one_net = load_network_case(net_file);
  REQUIRE(one_net.has_value());
  const std::vector<fs::path> net_set {dir / "grid.json", dir / "units.json"};
  const auto split_net = load_network_files(net_set);
  REQUIRE_MESSAGE(split_net.has_value(),
                  gtopt::stab::test::error_of(split_net));
  CHECK(stab_network_sha256(*split_net) == stab_network_sha256(*one_net));
  CHECK(split_net->generator_array.size() == one_net->generator_array.size());
  CHECK(split_net->demand_array.size() == one_net->demand_array.size());

  const auto one_dyn = load_dynamic_system(dyn_file);
  REQUIRE(one_dyn.has_value());
  const std::vector<fs::path> dyn_set {dir / "machines.json",
                                       dir / "events" / "events.json"};
  const auto split_dyn = load_dynamic_files(dyn_set);
  REQUIRE_MESSAGE(split_dyn.has_value(),
                  gtopt::stab::test::error_of(split_dyn));
  CHECK(split_dyn->event_array.size() == one_dyn->event_array.size());
  CHECK(split_dyn->edac_array.size() == one_dyn->edac_array.size());
  CHECK(split_dyn->sixth_array.size() == one_dyn->sixth_array.size());

  // the same simulation, bit for bit
  auto a = Simulation::build(*one_net, *one_dyn);
  auto b = Simulation::build(*split_net, *split_dyn);
  REQUIRE(a.has_value());
  REQUIRE(b.has_value());
  SimulationOptions opts;
  opts.t_end = 3.0;
  Trajectory ta;
  Trajectory tb;
  REQUIRE((*a)->run(opts, ta).has_value());
  REQUIRE((*b)->run(opts, tb).has_value());
  CHECK(ta.t == tb.t);
  CHECK(ta.z == tb.z);

  SUBCASE("a different definition of one uid names both files")
  {
    auto clash = cf_only(net, {"generator_array"});
    clash.members.front().second.items.front().find("pgen")->text = "1";
    clash.members.front().second.items.front().find("pgen")->raw = "1";
    cf_write(dir / "clash.json", clash);
    const std::vector<fs::path> bad {dir / "grid.json", dir / "clash.json"};
    const auto r = load_network_files(bad);
    REQUIRE_FALSE(r.has_value());
    CHECK(r.error().contains("uid_conflict"));
    CHECK(r.error().contains("grid.json"));
    CHECK(r.error().contains("clash.json"));
  }
  SUBCASE("one name on two uids of one array from two files")
  {
    auto twin = cf_only(net, {"demand_array"});
    auto& d = twin.members.front().second.items.front();
    d.find("uid")->text = "901";
    d.find("uid")->raw = "901";
    cf_write(dir / "twin.json", twin);
    const std::vector<fs::path> bad {dir / "units.json", dir / "twin.json"};
    const auto r = load_network_files(bad);
    REQUIRE_FALSE(r.has_value());
    CHECK(r.error().contains("name_conflict"));
  }
  fs::remove_all(dir);
}

TEST_CASE("case files: repeated --dyn with repair records")  // NOLINT
{
  const auto dir = cf_test_dir("repair");
  const auto put = [&](std::string_view name, std::string_view text)
  {
    std::ofstream(dir / name) << text;
    return dir / name;
  };
  // a converter side-car: one line repaired twice (line_data + z_floor)
  // and a bus with the uid of that line
  const auto flat = put("flat.dyn.json", R"({
    "network_repair_array": [
      {"element": "line", "uid": 240, "kind": "line_data"},
      {"element": "line", "uid": 240, "kind": "z_floor"},
      {"element": "bus", "uid": 240, "kind": "outside_island"},
      {"element": "bus", "kind": "outside_island", "name": "CT03"}],
    "event_array": [
      {"uid": 1, "name": "f", "time": 1.0, "type": "bus_fault", "bus": 3}]
  })");
  const auto events = put("events.dyn.json", R"({
    "network_repair_array": [
      {"element": "line", "uid": 240, "kind": "z_floor", "detail": "b"}],
    "event_array": [
      {"uid": 2, "name": "c", "time": 1.1, "type": "clear_fault", "bus": 3}]
  })");
  const auto clash = put("clash.dyn.json", R"({
    "event_array": [
      {"uid": 1, "name": "f", "time": 1.2, "type": "bus_fault", "bus": 3}]
  })");

  SUBCASE("repair records are annotations: appended, never a conflict")
  {
    const std::vector<fs::path> files {flat, events};
    const auto r = load_dynamic_files(files);
    REQUIRE_MESSAGE(r.has_value(), gtopt::stab::test::error_of(r));
    CHECK(r->network_repair_array.size() == 5);
    CHECK(r->event_array.size() == 2);
  }
  SUBCASE("a duplicate uid of a keyed array names the array, uid, files")
  {
    const std::vector<fs::path> files {flat, clash};
    const auto r = load_dynamic_files(files);
    REQUIRE_FALSE(r.has_value());
    CHECK(r.error().contains("uid_conflict"));
    CHECK(r.error().contains("event_array uid 1"));
    CHECK(r.error().contains("flat.dyn.json"));
    CHECK(r.error().contains("clash.dyn.json"));
  }
  fs::remove_all(dir);
}
