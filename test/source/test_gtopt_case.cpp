// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      test_gtopt_case.cpp
 * @brief     The gtopt case loader: planning +
 *            operating point → NetworkCase, the capability Q split
 *            (D7 / D8), round trip T1 on the stability side
 *
 * `cases/gtopt_coh3`: a 3-bus 220 kV ring (Ω lines), g1 the reference,
 * g2 / g3 on bus 3 with different Q ranges, a 20 MVAr bank at bus 2;
 * `op/` holds the operating point gtopt wrote for it
 * (`ac_check_emit_operating_points`, CSV).
 */

#include <algorithm>
#include <charconv>
#include <cmath>
#include <complex>
#include <cstdlib>
#include <filesystem>
#include <format>
#include <fstream>
#include <limits>
#include <map>
#include <memory>
#include <set>
#include <sstream>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt/ac_network.hpp>
#include <gtopt/ac_power_flow.hpp>
#include <gtopt/csv_table_writer.hpp>
#include <gtopt/gtopt_json_io.hpp>
#include <gtopt/json_canonical.hpp>
#include <gtopt/planning.hpp>
#include <gtopt/planning_options_lp.hpp>
#include <gtopt/platform/process.hpp>
#include <gtopt/simulation_lp.hpp>
#include <gtopt/system_lp.hpp>
#include <gtopt_stability/gtopt_case.hpp>
#include <gtopt_stability/out_of_service.hpp>
#include <gtopt_stability/simulation.hpp>
#include <gtopt_stability/trajectory_output.hpp>

#include "error_of.hpp"

using namespace gtopt::stab;

namespace gtopt_case_test
{
namespace
{

/// The coh3 fixture (a function: no static path that may throw).
std::filesystem::path coh3_dir()
{
  return std::filesystem::path {GTOPT_DYN_CASES_DIR} / "gtopt_coh3";
}

/// `fingerprint_command` that must recognise the command line.
FingerprintResult fingerprint(const std::vector<std::string_view>& args)
{
  const auto r = fingerprint_command(args);
  REQUIRE(r.has_value());
  return r.value_or(FingerprintResult {});
}

std::vector<std::string> planning()
{
  return {(coh3_dir() / "coh3.json").string()};
}

}  // namespace
}  // namespace gtopt_case_test

using namespace gtopt_case_test;

TEST_CASE("gtopt case: read the operating point")  // NOLINT
{
  const auto op = read_operating_point(coh3_dir() / "op",
                                       {.scenario = 1, .stage = 1, .block = 2});
  REQUIRE(op.has_value());
  CHECK(op->converged);
  CHECK(op->network.starts_with("sha256:"));
  CHECK(op->buses.size() == 3);
  CHECK(op->generators.size() == 3);
  CHECK(op->demands.size() == 1);
  CHECK(op->dc_links.size() == 1);
  CHECK(op->lines.size() == 3);
  CHECK(op->demands[0].p == doctest::Approx(100.0));
  CHECK(op->demands[0].q == doctest::Approx(40.0));

  const auto none = read_operating_point(
      coh3_dir() / "op", {.scenario = 1, .stage = 1, .block = 9});
  CHECK_FALSE(none.has_value());
  const auto nodir = read_operating_point(
      coh3_dir() / "missing", {.scenario = 1, .stage = 1, .block = 1});
  CHECK_FALSE(nodir.has_value());
}

TEST_CASE("gtopt case: planning + point re-solve to the point (T1)")  // NOLINT
{
  for (const int block : {1, 2}) {
    CAPTURE(block);
    const OpKey key {.scenario = 1, .stage = 1, .block = block};
    const auto gc = load_gtopt_case(planning(), coh3_dir() / "op", key);
    REQUIRE_MESSAGE(gc.has_value(), gtopt::stab::test::error_of(gc));
    const auto op = read_operating_point(coh3_dir() / "op", key);
    REQUIRE(op.has_value());
    const auto& nc = gc->network;
    REQUIRE(nc.bus_array.size() == 3);
    CHECK(nc.bus_array[0].type.value_or("") == "slack");
    CHECK(nc.bus_array[1].type.value_or("") == "pq");
    CHECK(nc.bus_array[2].type.value_or("") == "pv");
    CHECK(nc.bus_array[1].b_shunt.value_or(0.0) == doctest::Approx(20.0));
    REQUIRE(nc.line_array.size() == 3);
    // Ω on 220 kV re-based to 100 MVA: x = 40 / 484
    CHECK(nc.line_array[0].x == doctest::Approx(40.0 / 484.0));
    CHECK(nc.line_array[0].b.value_or(0.0) == doctest::Approx(0.2));
    REQUIRE(gc->q_limits.size() == 3);
    CHECK(gc->q_limits[1].qmin == doctest::Approx(-20.0));
    // the DC link: two constant injections, declared as an approximation
    REQUIRE(gc->dc_links.size() == 1);
    CHECK(gc->dc_links[0] == gtopt::Uid {4});
    REQUIRE(gc->approximations.size() == 1);
    CHECK(gc->approximations[0].starts_with(
        "dc_link 4 modelled as constant injections"));
    CHECK(nc.demand_array.size() == 3);
    // the DC link's two ends: demands with their own uids past the
    // planning's (validate_case wants unique uids), the map recorded
    REQUIRE(gc->dc_link_ends.size() == 1);
    const auto& ends = gc->dc_link_ends[0];
    CHECK(ends.uid == gtopt::Uid {4});
    CHECK(ends.demand_a != ends.demand_b);
    std::set<gtopt::Uid> dem_uids;
    for (const auto& d : nc.demand_array) {
      dem_uids.insert(d.uid);
    }
    CHECK(dem_uids.size() == nc.demand_array.size());
    CHECK(dem_uids.contains(ends.demand_a));
    CHECK(dem_uids.contains(ends.demand_b));
    // the fingerprint: gtopt's own rows, never recomputed here
    CHECK(gtopt_case_sha256(*gc) == gc->network_sha256);
    CHECK_FALSE(gc->network_rows.empty());

    const auto lf = solve_load_flow(nc);
    REQUIRE_MESSAGE(lf.has_value(), gtopt::stab::test::error_of(lf));
    for (const auto& b : op->buses) {
      const auto i = static_cast<std::size_t>(b.uid - 1);
      CAPTURE(b.uid);
      CHECK(std::abs(std::abs(lf->v[i]) - b.vm) < 1e-8);
      CHECK(std::abs(std::arg(lf->v[i]) - b.va) < 1e-8);
    }
    // the machine Q is the point's (gtopt's acpf::split_bus_q), never
    // split here: per bus it sums to the re-solved reactive generation
    std::vector<double> bus_q(3, 0.0);
    std::vector<double> op_q(3, 0.0);
    for (std::size_t g = 0; g < nc.generator_array.size(); ++g) {
      const auto i = static_cast<std::size_t>(nc.generator_array[g].bus - 1);
      bus_q[i] += lf->s_gen[g].imag() * nc.options.sbase();
      op_q[i] += gc->q_machine[g];
      CHECK(nc.generator_array[g].qgen.value_or(-1e9)
            == doctest::Approx(gc->q_machine[g]));
    }
    for (std::size_t i = 0; i < 3; ++i) {
      CAPTURE(i);
      CHECK(bus_q[i] == doctest::Approx(op_q[i]).epsilon(1e-6));
    }
  }
}

TEST_CASE("gtopt case: a point of another network is refused")  // NOLINT
{
  auto op = read_operating_point(coh3_dir() / "op",
                                 {.scenario = 1, .stage = 1, .block = 1});
  REQUIRE(op.has_value());
  // the fingerprint is checked in gtopt_case_from_system; a changed
  // planning (one reactance) is another network
  const auto tmp = std::filesystem::temp_directory_path()
      / std::format("gtopt_coh3_{}", gtopt::platform::current_pid());
  std::filesystem::create_directories(tmp);
  std::ifstream in(coh3_dir() / "coh3.json");
  std::stringstream ss;
  ss << in.rdbuf();
  auto text = ss.str();
  text.replace(text.find("\"reactance\": 40"), 15, "\"reactance\": 41");
  std::ofstream(tmp / "coh3.json") << text;
  const auto gc = load_gtopt_case({(tmp / "coh3.json").string()},
                                  coh3_dir() / "op",
                                  {.scenario = 1, .stage = 1, .block = 1});
  REQUIRE_FALSE(gc.has_value());
  CHECK(gc.error().find("computed on network") != std::string::npos);
  std::filesystem::remove_all(tmp);
}

// Measurement on any planning (diagnostic, asserts only that it loads):
// GTOPT_COH_PLANNING=<json> GTOPT_COH_OP=<op dir> [GTOPT_COH_BLOCKS=N]
// prints, per block, the re-solve residual |ΔV| [p.u.] / Δθ [rad], the
// equal-split (former) vs capability-split machine Q [MVAr] (D8), and
// the buses beyond their summed Q limits (D7).
TEST_CASE("gtopt case: coherence measurement"
          * doctest::skip(  // NOLINT
              std::getenv("GTOPT_COH_PLANNING") == nullptr))
{
  const std::string plan = std::getenv("GTOPT_COH_PLANNING");
  const char* opd = std::getenv("GTOPT_COH_OP");
  REQUIRE(opd != nullptr);
  const char* nb = std::getenv("GTOPT_COH_BLOCKS");
  int blocks = 1;
  if (nb != nullptr) {
    const std::string_view sv {nb};
    (void)std::from_chars(sv.data(), sv.data() + sv.size(), blocks);
  }
  for (int block = 1; block <= blocks; ++block) {
    const OpKey key {.scenario = 1, .stage = 1, .block = block};
    const auto gc = load_gtopt_case({plan}, opd, key);
    if (!gc) {
      MESSAGE("block " << block << ": " << gc.error());
      continue;
    }
    const auto op = read_operating_point(opd, key);
    REQUIRE(op.has_value());
    const auto& nc = gc->network;
    const auto lf = solve_load_flow(nc);
    if (!lf) {
      MESSAGE("block " << block << ": load flow: " << lf.error());
      continue;
    }
    std::map<gtopt::Uid, std::size_t> pos;
    for (std::size_t i = 0; i < nc.bus_array.size(); ++i) {
      pos[nc.bus_array[i].uid] = i;
    }
    double dv = 0.0;
    double da = 0.0;
    for (const auto& b : op->buses) {
      const auto i = pos.at(b.uid);
      dv = std::max(dv, std::abs(std::abs(lf->v[i]) - b.vm));
      da = std::max(da, std::abs(std::arg(lf->v[i]) - b.va));
    }
    // the stability PF's own (equal) split vs gtopt's per-unit Q
    double d8_equal = 0.0;
    int over = 0;
    int op_over = 0;
    for (std::size_t g = 0; g < nc.generator_array.size(); ++g) {
      const double q_eq = lf->s_gen[g].imag() * nc.options.sbase();
      const auto& l = gc->q_limits[g];
      d8_equal = std::max(d8_equal, std::abs(q_eq - gc->q_machine[g]));
      over += (q_eq < l.qmin - 1e-6 || q_eq > l.qmax + 1e-6) ? 1 : 0;
      op_over +=
          (gc->q_machine[g] < l.qmin - 1e-6 || gc->q_machine[g] > l.qmax + 1e-6)
          ? 1
          : 0;
    }
    MESSAGE(std::format(
        "block {}: {} buses, {} lines ({} DC links left out), {} machines; "
        "re-solve max |dV| {:.3e} p.u., max |dtheta| {:.3e} rad; machine Q "
        "vs gtopt: stability's equal split max {:.4f} MVAr ({} machines "
        "outside their limits); gtopt's point: {} machines outside their "
        "limits",
        block,
        nc.bus_array.size(),
        nc.line_array.size(),
        gc->dc_links.size(),
        nc.generator_array.size(),
        dv,
        da,
        d8_equal,
        over,
        op_over));
  }
}

TEST_CASE(
    "gtopt case: shunt sign, tap side and shift sign (cross-tool)")  // NOLINT
{
  // the same 2-bus system written for each tool by hand: a 220 kV bus
  // with a 30 MVAr capacitor (gtopt Bus.shunt_q = stability b_shunt,
  // capacitive > 0) and a transformer with tap 1.05 and shift +5 deg at
  // bus_a (gtopt tap_ratio / phase_shift_deg = stability tap / shift)
  const std::string text = R"({
  "simulation": {
    "block_array": [{"uid": 1, "duration": 1}],
    "stage_array": [{"uid": 1, "first_block": 0, "count_block": 1}],
    "scenario_array": [{"uid": 1}]
  },
  "system": {
    "name": "conv",
    "bus_array": [{"uid": 1, "name": "b1", "voltage": 220},
                  {"uid": 2, "name": "b2", "voltage": 220, "shunt_q": 30}],
    "generator_array": [{"uid": 1, "name": "g1", "bus": 1, "pmax": 100,
                         "gcost": 1}],
    "line_array": [{"uid": 7, "name": "t12", "bus_a": 1, "bus_b": 2,
                    "voltage": 220, "resistance": 2.42, "reactance": 48.4,
                    "shunt_q": 10, "tap_ratio": 1.05, "phase_shift_deg": 5,
                    "tmax_ab": 200, "tmax_ba": 200}]
  }
})";
  auto planning = gtopt::parse_planning_json(text);
  const gtopt::PlanningOptionsLP options_lp(planning.options);
  gtopt::SimulationLP simulation_lp(planning.simulation, options_lp);
  gtopt::SystemLP system_lp(planning.system, simulation_lp);
  const auto& stage = simulation_lp.stages().front();

  constexpr double sb = 100.0;
  NetworkCase nc;
  nc.options.s_base = sb;
  nc.bus_array = {
      {.uid = 1, .name = "b1", .type = "slack", .voltage = 220.0},
      {.uid = 2, .name = "b2", .voltage = 220.0, .b_shunt = 30.0},
  };
  nc.line_array = {{
      .uid = 7,
      .name = "t12",
      .bus_a = 1,
      .bus_b = 2,
      .r = 2.42 / (220.0 * 220.0 / sb),
      .x = 48.4 / (220.0 * 220.0 / sb),
      .b = 10.0 / sb,
      .tap = 1.05,
      .shift = 5.0,
  }};
  nc.generator_array = {{.uid = 1, .bus = 1, .v_set = 1.0}};
  nc.demand_array = {{.uid = 1, .bus = 2, .p = 80.0, .q = 20.0}};

  // 1. the same fingerprint
  const auto fp = gtopt::acpf::network_fingerprint(system_lp, stage, sb);
  CHECK(stab_network_sha256(nc) == fp.sha256);

  // 2. the same physics: gtopt's network on 1 MVA, the same load
  const auto lf = solve_load_flow(nc);
  REQUIRE(lf.has_value());
  const auto net0 = gtopt::acpf::network_from_system(
      system_lp, stage, {.s_base_mva = 1.0, .pu_base_mva = sb});
  gtopt::acpf::Network net;
  net.slack = 0;
  net.v_slack = 1.0;
  net.s_load = {{0.0, 0.0}, {80.0, 20.0}};
  net.b_shunt = net0.b_shunt;
  net.v_set.assign(2, std::numeric_limits<double>::quiet_NaN());
  for (const auto& lb : net0.branches) {
    net.branches.push_back(lb.br);
  }
  const auto res = gtopt::acpf::solve(net, {.tolerance = 1e-12});
  REQUIRE(res.converged);
  for (std::size_t i = 0; i < 2; ++i) {
    CAPTURE(i);
    CHECK(std::abs(lf->v[i] - res.v[i]) < 1e-9);
  }
  // the capacitor raises |V| (capacitive > 0 in both), the shift leads
  // bus_a: opposite signs would move these
  CHECK(net0.b_shunt[1] == doctest::Approx(30.0));
  CHECK(net0.branches[0].br.tap == doctest::Approx(1.05));
  CHECK(net0.branches[0].br.from == 0);
}

TEST_CASE("gtopt case: --fingerprint of a stability case")  // NOLINT
{
  const auto net = (std::filesystem::path {GTOPT_DYN_CASES_DIR}
                    / "ieee9_classical" / "ieee9.json")
                       .string();
  const auto r = fingerprint({"--case", net, "--fingerprint"});
  CHECK(r.exit_code == 0);
  CHECK(r.json.find(R"("algorithm":"gtopt-network-v1")") != std::string::npos);
  const auto nc = load_network_case(net);
  REQUIRE(nc.has_value());
  CHECK(r.json.find(std::format(R"("network":"{}")", stab_network_sha256(*nc)))
        != std::string::npos);
  CHECK(r.json.find(R"("rows")") == std::string::npos);
  // --rows: the canonical rows too
  const auto rows = fingerprint({"--fingerprint", "--case", net, "--rows"});
  CHECK(rows.json.find(R"("rows":["bus 1 0 0 )") != std::string::npos);
  // load error: exit 1, the framework diagnostic shape
  const auto bad = fingerprint({"--fingerprint", "--case", "nope.json"});
  CHECK(bad.exit_code == 1);
  CHECK(bad.json.find(R"("ok":false)") != std::string::npos);
  CHECK(bad.json.find(R"("family":"fingerprint","rule":"load")")
        != std::string::npos);
  // usage errors: exit 2; no --fingerprint: not this command
  CHECK(fingerprint({"--fingerprint"}).exit_code == 2);
  CHECK(
      fingerprint({"--fingerprint", "--case", net, "--block", "1,2"}).exit_code
      == 2);
  CHECK_FALSE(fingerprint_command({"--case", net}).has_value());
}

TEST_CASE("gtopt case: --fingerprint of a gtopt case")  // NOLINT
{
  const auto plan = (coh3_dir() / "coh3.json").string();
  // a bare planning: its stage fingerprint
  const auto bare =
      fingerprint({"--fingerprint", "--gtopt-case", plan, "--block", "1,1,1"});
  CHECK(bare.exit_code == 0);
  // planning + operating point: the loaded stability network hashes the
  // same (option (a): no generated network.json to drift)
  const auto loaded = fingerprint({"--fingerprint",
                                   "--gtopt-case",
                                   plan,
                                   "--operating-point",
                                   (coh3_dir() / "op").string(),
                                   "--block",
                                   "1,1,2"});
  CHECK(loaded.exit_code == 0);
  CHECK(loaded.json == bare.json);
  const auto op = read_operating_point(coh3_dir() / "op",
                                       {.scenario = 1, .stage = 1, .block = 2});
  REQUIRE(op.has_value());
  CHECK(bare.json.find(op->network.substr(7)) != std::string::npos);
}

namespace gtopt_case_test
{
namespace
{

/// b1 = b2 by a closed coupler (X = 0), b2 - b3 a 220 kV line, a DC link
/// b1 - b3 (no reactance), g1 at b1, d1 at b3.  The run's AC check
/// stamps ties (`ac_check_tie_mode = floor`; gtopt >= 1.4.0 merges by
/// default), so the case keeps the tie as a DAE branch.
constexpr std::string_view k_zi_planning = R"({
  "options": {"model_options": {"tiny_reactance_mode": "tie",
                                 "ac_check_tie_mode": "floor"}},
  "simulation": {
    "block_array": [{"uid": 1, "duration": 1}],
    "stage_array": [{"uid": 1, "first_block": 0, "count_block": 1}],
    "scenario_array": [{"uid": 1}]
  },
  "system": {
    "name": "zi",
    "bus_array": [{"uid": 1, "name": "b1", "voltage": 220, "shunt_q": 5},
                  {"uid": 2, "name": "b2", "voltage": 220, "shunt_q": 7},
                  {"uid": 3, "name": "b3", "voltage": 220}],
    "generator_array": [{"uid": 1, "name": "g1", "bus": 1, "pmax": 100,
                         "gcost": 1, "vset": 1.0}],
    "demand_array": [{"uid": 1, "name": "d1", "bus": 3, "lmax": 50}],
    "line_array": [
      {"uid": 1, "name": "cpl", "bus_a": 1, "bus_b": 2, "voltage": 220,
       "reactance": 0, "tmax_ab": 100, "tmax_ba": 100},
      {"uid": 2, "name": "l23", "bus_a": 2, "bus_b": 3, "voltage": 220,
       "resistance": 4.84, "reactance": 48.4, "tmax_ab": 100,
       "tmax_ba": 100},
      {"uid": 3, "name": "hvdc", "bus_a": 1, "bus_b": 3, "tmax_ab": 20,
       "tmax_ba": 20}]
  }
})";

struct ZiCase
{
  gtopt::Planning planning;
  std::unique_ptr<gtopt::PlanningOptionsLP> options;
  std::unique_ptr<gtopt::SimulationLP> simulation;
  std::unique_ptr<gtopt::SystemLP> system;
};

/// Heap-held: the LP objects refer to the planning, which must not move.
std::unique_ptr<ZiCase> zi_case()
{
  auto z = std::make_unique<ZiCase>();
  z->planning = gtopt::parse_planning_json(k_zi_planning);
  z->options = std::make_unique<gtopt::PlanningOptionsLP>(z->planning.options);
  z->simulation = std::make_unique<gtopt::SimulationLP>(z->planning.simulation,
                                                        *z->options);
  z->system =
      std::make_unique<gtopt::SystemLP>(z->planning.system, *z->simulation);
  return z;
}

/// A hand-made point of the zi case (what gtopt would emit).
OperatingPoint zi_point(const ZiCase& z)
{
  const auto fp = gtopt::acpf::network_fingerprint(
      *z.system, z.simulation->stages().front(), 100.0);
  OperatingPoint op {
      .converged = true,
      .network = std::format("sha256:{}", fp.sha256),
  };
  op.buses = {
      {.uid = 1, .vm = 1.0, .va = 0.0, .slack = true, .b_shunt = 5.0},
      {.uid = 2, .vm = 1.0, .va = 0.0, .b_shunt = 7.0},
      {.uid = 3, .vm = 0.98, .va = -0.05},
  };
  op.generators = {{.uid = 1, .status = 1, .p = 50.0, .q = 10.0, .vset = 1.0}};
  op.demands = {{.uid = 1, .p = 30.0, .q = 5.0}};
  op.lines = {
      {.uid = 1, .in_service = true, .tap = 1.0, .shift_deg = 0.0},
      {.uid = 2, .in_service = true, .tap = 1.0, .shift_deg = 0.0},
  };
  op.dc_links = {{.uid = 3, .bus_a = 1, .bus_b = 3, .p_a = 20.0, .p_b = -19.5}};
  return op;
}

}  // namespace
}  // namespace gtopt_case_test

TEST_CASE("gtopt case: zero-impedance policy reaches the DAE")  // NOLINT
{
  const auto z = zi_case();
  const auto& stage = z->simulation->stages().front();
  const auto op = zi_point(*z);
  const auto line = [](const GtoptCase& gc, gtopt::Uid uid)
  {
    const auto it =
        std::ranges::find(gc.network.line_array, uid, &StabLine::uid);
    REQUIRE(it != gc.network.line_array.end());
    return *it;
  };
  SUBCASE("floor: |z| floored, never 1/(0 + 0j)")
  {
    // explicit: the run's default is `merge` in gtopt 1.5.0
    const auto gc = gtopt_case_from_system(
        *z->system,
        stage,
        op,
        {
            .zero_impedance = gtopt::acpf::ZeroImpedanceMode::floor,
            .allow_tie_mode_mismatch = true,
        });
    REQUIRE_MESSAGE(gc.has_value(), gtopt::stab::test::error_of(gc));
    const auto cpl = line(*gc, 1);
    CHECK(cpl.active.value_or(false));
    CHECK(cpl.x == doctest::Approx(gtopt::acpf::k_min_branch_z));
    CHECK(std::isfinite(std::abs(1.0 / std::complex<double> {cpl.r, cpl.x})));
    CHECK(gc->zero_impedance_lines == std::vector<gtopt::Uid> {1});
    CHECK(std::ranges::any_of(gc->approximations,
                              [](const auto& a)
                              { return a.starts_with("line 1 has zero"); }));
  }
  SUBCASE("open: out of the DAE")
  {
    const auto gc = gtopt_case_from_system(
        *z->system,
        stage,
        op,
        {
            .zero_impedance = gtopt::acpf::ZeroImpedanceMode::open,
            .allow_tie_mode_mismatch = true,
        });
    REQUIRE_MESSAGE(gc.has_value(), gtopt::stab::test::error_of(gc));
    CHECK_FALSE(line(*gc, 1).active.value_or(true));
  }
  SUBCASE("merge: one bus, shunts summed, the line re-ended")
  {
    const auto gc = gtopt_case_from_system(
        *z->system,
        stage,
        op,
        {
            .zero_impedance = gtopt::acpf::ZeroImpedanceMode::merge,
            .allow_tie_mode_mismatch = true,
        });
    REQUIRE_MESSAGE(gc.has_value(), gtopt::stab::test::error_of(gc));
    const auto& nc = gc->network;
    REQUIRE(nc.bus_array.size() == 2);
    CHECK(nc.bus_array[0].uid == gtopt::Uid {1});
    CHECK(nc.bus_array[0].type.value_or("") == "slack");
    CHECK(nc.bus_array[0].b_shunt.value_or(0.0) == doctest::Approx(12.0));
    CHECK(gc->merged_buses
          == std::vector<std::pair<gtopt::Uid, gtopt::Uid>> {{2, 1}});
    REQUIRE(nc.line_array.size() == 1);
    CHECK(nc.line_array[0].bus_a == gtopt::Uid {1});
    CHECK(nc.line_array[0].bus_b == gtopt::Uid {3});
    // the fingerprint is the network's, whatever the policy
    CHECK(gtopt_case_sha256(*gc) == gc->network_sha256);
  }
  SUBCASE("the run's tie mode by default, another one is an error")
  {
    // gtopt's AC check: `merge` in current versions (ac_check_tie_mode),
    // `floor` before it
    const auto run = gtopt_run_tie_mode(z->planning.options.model_options);
    const auto gc = gtopt_case_from_system(*z->system, stage, op, {});
    REQUIRE_MESSAGE(gc.has_value(), gtopt::stab::test::error_of(gc));
    CHECK_FALSE(std::ranges::any_of(
        gc->approximations,
        [](const auto& a) { return a.contains("ac_check_tie_mode"); }));
    const auto other = run == gtopt::acpf::ZeroImpedanceMode::merge
        ? gtopt::acpf::ZeroImpedanceMode::floor
        : gtopt::acpf::ZeroImpedanceMode::merge;
    const auto bad = gtopt_case_from_system(
        *z->system, stage, op, {.zero_impedance = other});
    REQUIRE_FALSE(bad.has_value());
    CHECK(bad.error().contains("ac_check_tie_mode"));
    const auto warned = gtopt_case_from_system(
        *z->system,
        stage,
        op,
        {.zero_impedance = other, .allow_tie_mode_mismatch = true});
    REQUIRE_MESSAGE(warned.has_value(), gtopt::stab::test::error_of(warned));
    CHECK(std::ranges::any_of(warned->approximations,
                              [](const auto& a)
                              { return a.contains("ac_check_tie_mode"); }));
    const auto same =
        gtopt_case_from_system(*z->system, stage, op, {.zero_impedance = run});
    CHECK(same.has_value());
  }
}

TEST_CASE("gtopt case: DC link ends get their own demand uids")  // NOLINT
{
  const auto z = zi_case();
  const auto gc = gtopt_case_from_system(
      *z->system, z->simulation->stages().front(), zi_point(*z), {});
  REQUIRE_MESSAGE(gc.has_value(), gtopt::stab::test::error_of(gc));
  REQUIRE(gc->dc_link_ends.size() == 1);
  const auto& e = gc->dc_link_ends[0];
  // the planning's demand is uid 1: the ends are 2 and 3
  CHECK(e.demand_a == gtopt::Uid {2});
  CHECK(e.demand_b == gtopt::Uid {3});
  const auto& d = gc->network.demand_array;
  REQUIRE(d.size() == 3);
  CHECK(d[1].uid == gtopt::Uid {2});
  CHECK(d[1].p == doctest::Approx(-20.0));
  CHECK(d[2].uid == gtopt::Uid {3});
  CHECK(d[2].p == doctest::Approx(19.5));
  CHECK(gc->approximations.back().find("(demand 2)") != std::string::npos);
}

TEST_CASE(
    "gtopt case: a missing column is an error, never a default")  // NOLINT
{
  // the fixture point with one column dropped
  const auto drop = [](std::string_view cls, std::string_view col)
  {
    const auto tmp =
        std::filesystem::temp_directory_path()
        / std::format(
            "gtopt_coh3_{}_{}_{}", cls, col, gtopt::platform::current_pid());
    std::filesystem::remove_all(tmp);
    std::filesystem::copy(coh3_dir() / "op", tmp);
    // the paths first: the loop replaces files in the directory
    std::vector<std::filesystem::path> files;
    for (const auto& e : std::filesystem::directory_iterator(tmp)) {
      files.push_back(e.path());
    }
    for (const auto& path : files) {
      const auto name = path.filename().string();
      if (!name.starts_with(std::format("ac_check_op_{}_s", cls))) {
        continue;
      }
      const auto t = gtopt::read_csv_strings_file(path);
      REQUIRE(t.has_value());
      const auto dropped = t->column(col);
      REQUIRE(dropped.has_value());
      const auto without = [&](std::vector<std::string> cells)
      {
        cells.erase(cells.begin()
                    + static_cast<std::ptrdiff_t>(dropped.value_or(0)));
        return cells;
      };
      std::vector<gtopt::CsvColumn> columns;
      for (auto& name : without(t->header)) {
        columns.push_back({
            .name = std::move(name),
            .kind = gtopt::CsvKind::text,
        });
      }
      gtopt::CsvTable table {std::move(columns)};
      for (const auto& row : t->rows) {
        table.add_row(without(row));
      }
      // written as plain CSV: the fixture tables are .csv.zst, and the
      // reader takes either, so drop the compression suffix
      auto out = path;
      if (out.extension() == ".zst" || out.extension() == ".gz") {
        std::filesystem::remove(out);
        out.replace_extension();
      }
      REQUIRE(table.write(out).has_value());
    }
    return tmp;
  };
  for (const auto& [cls, col] :
       {std::pair {"generator", "status"}, std::pair {"line", "in_service"}})
  {
    CAPTURE(cls);
    const auto dir = drop(cls, col);
    const auto op =
        read_operating_point(dir, {.scenario = 1, .stage = 1, .block = 1});
    REQUIRE_FALSE(op.has_value());
    CHECK(op.error().find(std::format("no column '{}'", col))
          != std::string::npos);
    std::filesystem::remove_all(dir);
  }
}

TEST_CASE("gtopt case: Parquet tables without Arrow")  // NOLINT
{
  if (parquet_available) {
    return;
  }
  const auto dir = std::filesystem::temp_directory_path()
      / std::format("gtopt_coh3_pq_{}", gtopt::platform::current_pid());
  std::filesystem::create_directories(dir);
  std::ofstream(dir / "ac_check_op_meta_s1_p1.parquet") << "PAR1";
  const auto op =
      read_operating_point(dir, {.scenario = 1, .stage = 1, .block = 1});
  REQUIRE_FALSE(op.has_value());
  CHECK(op.error().contains("requires Arrow"));
  std::filesystem::remove_all(dir);
}

TEST_CASE("gtopt case: parse_op_key")  // NOLINT
{
  const auto k = parse_op_key("1,2,3").value_or(OpKey {});
  CHECK(k.scenario == 1);
  CHECK(k.stage == 2);
  CHECK(k.block == 3);
  CHECK_FALSE(parse_op_key("1,2").has_value());
  CHECK_FALSE(parse_op_key("1,2,3,4").has_value());
  CHECK_FALSE(parse_op_key("a,b,c").has_value());
}

namespace
{

/// A gtopt_manifest.json with one network fingerprint (gtopt's JSON
/// writer: no hand-made JSON).
void write_manifest(const std::filesystem::path& dir, std::string_view mode)
{
  namespace jcs = gtopt::jcs;
  auto entry = jcs::JsonNode::make_object();
  entry.members.push_back({
      .first = "stage_uid",
      .second = jcs::JsonNode::make_int(1),
  });
  entry.members.push_back({
      .first = "zero_impedance_mode",
      .second = jcs::JsonNode::make_string(std::string {mode}),
  });
  auto fps = jcs::JsonNode::make_array();
  fps.items.push_back(std::move(entry));
  auto doc = jcs::JsonNode::make_object();
  doc.members.push_back({
      .first = "network_fingerprints",
      .second = std::move(fps),
  });
  std::filesystem::create_directories(dir);
  std::ofstream(dir / "gtopt_manifest.json") << jcs::write(doc);
}

}  // namespace

TEST_CASE("gtopt case: the run's tie mode from its manifest")  // NOLINT
{
  using gtopt::acpf::ZeroImpedanceMode;
  const auto root = std::filesystem::temp_directory_path()
      / std::format("stab-manifest-{}", gtopt::platform::current_pid());
  std::filesystem::remove_all(root);
  const auto op = root / "op";
  std::filesystem::create_directories(op);
  CHECK(gtopt_manifest_tie_mode(op, gtopt::Uid {1}).value_or(std::nullopt)
        == std::nullopt);
  // the manifest of the output directory, one level above the point
  write_manifest(root, "merge");
  const auto m = gtopt_manifest_tie_mode(op, gtopt::Uid {1});
  REQUIRE(m.has_value());
  CHECK(m.value_or(std::nullopt) == ZeroImpedanceMode::merge);
  CHECK(gtopt_manifest_tie_mode(op, gtopt::Uid {2})
            .value_or(ZeroImpedanceMode::open)
        == std::nullopt);
  write_manifest(op, "bogus");
  CHECK_FALSE(gtopt_manifest_tie_mode(op, gtopt::Uid {1}).has_value());
  std::filesystem::remove_all(root);

  // the recorded mode wins over the planning options, with a note
  const auto z = gtopt_case_test::zi_case();
  const auto& stage = z->simulation->stages().front();
  const auto point = gtopt_case_test::zi_point(*z);
  const auto opts_mode = gtopt_run_tie_mode(z->planning.options.model_options);
  const auto other = opts_mode == ZeroImpedanceMode::merge
      ? ZeroImpedanceMode::floor
      : ZeroImpedanceMode::merge;
  const auto gc =
      gtopt_case_from_system(*z->system, stage, point, {.run_tie_mode = other});
  REQUIRE_MESSAGE(gc.has_value(), gtopt::stab::test::error_of(gc));
  CHECK(std::ranges::any_of(gc->approximations,
                            [](const auto& a)
                            { return a.contains("the manifest's is used"); }));
  CHECK((gc->network.bus_array.size() == 2)
        == (other == ZeroImpedanceMode::merge));
}

TEST_CASE("gtopt case: commitment u = 0 becomes active = false")  // NOLINT
{
  // gtopt's operating point has g1 off (status 0, the commitment u = 0):
  // it stays in the stability case out of service (out_of_service.hpp:
  // off the load flow, its machine model resolves and is tripped at
  // t = 0), not dropped; off_units_inactive = false keeps the earlier
  // removal
  const auto z = zi_case();
  const auto& stage = z->simulation->stages().front();
  auto op = zi_point(*z);
  op.generators = {{.uid = 1, .status = 0, .p = 0.0, .q = 0.0, .vset = 1.0}};
  GtoptCaseOptions o {
      .zero_impedance = gtopt::acpf::ZeroImpedanceMode::floor,
      .allow_tie_mode_mismatch = true,
  };
  const auto gc = gtopt_case_from_system(*z->system, stage, op, o);
  REQUIRE_MESSAGE(gc.has_value(), gtopt::stab::test::error_of(gc));
  REQUIRE(gc->network.generator_array.size() == 1);
  const auto& g1 = gc->network.generator_array.front();
  CHECK(g1.uid == 1);
  CHECK(out_of_service(g1));
  CHECK(g1.pgen == 0.0);
  CHECK(g1.qgen.value_or(-1.0) == 0.0);
  CHECK_FALSE(g1.v_set.has_value());  // the point's vset is not taken
  REQUIRE(gc->q_limits.size() == 1);
  CHECK(gc->q_limits.front().qmin == 0.0);
  CHECK(gc->q_limits.front().qmax == 0.0);
  REQUIRE(gc->q_machine.size() == 1);
  CHECK(gc->q_machine.front() == 0.0);

  o.off_units_inactive = false;
  const auto removed = gtopt_case_from_system(*z->system, stage, op, o);
  REQUIRE_MESSAGE(removed.has_value(), gtopt::stab::test::error_of(removed));
  CHECK(removed->network.generator_array.empty());
  CHECK(removed->q_limits.empty());
  CHECK(removed->q_machine.empty());

  // a unit in service stays as before: no status written
  op.generators.front().status = 1;
  op.generators.front().p = 50.0;
  const auto on = gtopt_case_from_system(
      *z->system,
      stage,
      op,
      {
          .zero_impedance = gtopt::acpf::ZeroImpedanceMode::floor,
          .allow_tie_mode_mismatch = true,
      });
  REQUIRE_MESSAGE(on.has_value(), gtopt::stab::test::error_of(on));
  REQUIRE(on->network.generator_array.size() == 1);
  CHECK_FALSE(on->network.generator_array.front().active.has_value());
}

TEST_CASE("gtopt case: f_base and Demand.zip of the contract")  // NOLINT
{
  const auto build = [](std::string_view model_options, std::string_view zip)
  {
    std::string text {k_zi_planning};
    const auto mo = std::string {R"("model_options": {"tiny_reactance_mode": "tie")"};
    const auto at = text.find(mo);
    REQUIRE(at != std::string::npos);
    text.insert(at + mo.size(), model_options);
    const auto dm = std::string {R"("lmax": 50)"};
    const auto bt = text.find(dm);
    REQUIRE(bt != std::string::npos);
    text.insert(bt + dm.size(), zip);
    auto z = std::make_unique<ZiCase>();
    z->planning = gtopt::parse_planning_json(text);
    z->options =
        std::make_unique<gtopt::PlanningOptionsLP>(z->planning.options);
    z->simulation = std::make_unique<gtopt::SimulationLP>(
        z->planning.simulation, *z->options);
    z->system = std::make_unique<gtopt::SystemLP>(z->planning.system,
                                                  *z->simulation);
    return z;
  };
  SUBCASE("no f_base anywhere: 50 Hz; no zip: no record")
  {
    const auto z = build("", "");
    const auto gc = gtopt_case_from_system(
        *z->system, z->simulation->stages().front(), zi_point(*z), {});
    REQUIRE_MESSAGE(gc.has_value(), gtopt::stab::test::error_of(gc));
    CHECK(gc->network.options.fbase() == doctest::Approx(50.0));
    CHECK(gc->zip_loads.empty());
  }
  SUBCASE("the planning's f_base reaches the network (60 Hz)")
  {
    const auto z = build(R"(, "f_base": 60)", "");
    const auto gc = gtopt_case_from_system(
        *z->system, z->simulation->stages().front(), zi_point(*z), {});
    REQUIRE_MESSAGE(gc.has_value(), gtopt::stab::test::error_of(gc));
    CHECK(gc->network.options.fbase() == doctest::Approx(60.0));
    // the caller's wins, and the disagreement is recorded
    const auto over =
        gtopt_case_from_system(*z->system,
                               z->simulation->stages().front(),
                               zi_point(*z),
                               {.f_base = 50.0});
    REQUIRE_MESSAGE(over.has_value(), gtopt::stab::test::error_of(over));
    CHECK(over->network.options.fbase() == doctest::Approx(50.0));
    CHECK(std::ranges::any_of(over->approximations,
                              [](const auto& a)
                              { return a.contains("f_base"); }));
  }
  SUBCASE("a non-positive f_base is an error")
  {
    const auto z = build("", "");
    const auto gc = gtopt_case_from_system(*z->system,
                                           z->simulation->stages().front(),
                                           zi_point(*z),
                                           {.f_base = 0.0});
    REQUIRE_FALSE(gc.has_value());
    CHECK(gc.error().contains("f_base"));
  }
  SUBCASE("Demand.zip: shares verbatim, an all-zero triple is fixed PQ")
  {
    const auto z = build(
        "", R"(, "zip": {"pz": 0.3, "pi": 0.2, "pp": 0.5, "qz": 0, "qi": 0, "qp": 0})");
    const auto gc = gtopt_case_from_system(
        *z->system, z->simulation->stages().front(), zi_point(*z), {});
    REQUIRE_MESSAGE(gc.has_value(), gtopt::stab::test::error_of(gc));
    REQUIRE(gc->zip_loads.size() == 1);
    const auto& r = gc->zip_loads.front();
    CHECK(r.demand == gtopt::Uid {1});
    CHECK(*r.pz == doctest::Approx(0.3));
    CHECK(*r.pi == doctest::Approx(0.2));
    CHECK(*r.pp == doctest::Approx(0.5));
    CHECK(*r.qz == 0.0);
    CHECK(*r.qi == 0.0);
    CHECK(*r.qp == 1.0);
    // merged into a dyn.json: its own record for the demand wins
    DynamicSystem dyn {};
    CHECK(merge_zip_loads(dyn, gc->zip_loads) == 1);
    REQUIRE(dyn.zip_load_array.size() == 1);
    DynamicSystem own {};
    own.zip_load_array.push_back(
        {.uid = 9, .name = "own", .demand = 1, .pz = 1.0, .qz = 1.0});
    CHECK(merge_zip_loads(own, gc->zip_loads) == 0);
    CHECK(own.zip_load_array.front().name == "own");
  }
  SUBCASE("Demand.zip shares that do not sum to 1 are an error")
  {
    const auto z = build("", R"(, "zip": {"pz": 0.3, "pp": 0.3})");
    const auto gc = gtopt_case_from_system(
        *z->system, z->simulation->stages().front(), zi_point(*z), {});
    REQUIRE_FALSE(gc.has_value());
    CHECK(gc.error().contains("zip P"));
  }
}
