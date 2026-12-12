// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * Converter signal-source interface (signal_source.hpp): a block graph
 * with target "converter" bound to a REGC_A reads converter.<sig> and
 * drives converter.ipcmd / converter.iqcmd (the REEC_A/B ports).
 *  - declaration checks: device-scoped endpoints must match the target;
 *  - steady state: the controller initialises backward from the
 *    converter's initial commands (Vref, Pref by formula), zero residual,
 *    a run without events stays flat;
 *  - Jacobian vs finite differences (the signal gradients of Pe, Qe,
 *    Ip_out, Iq_out and the unknowns Vf, Ip, Iq), at the steady state and
 *    at a perturbed point;
 *  - a fault: the controller raises Iqcmd while |V| is low;
 *  - errors: no converter on the generator, two drivers of one sink.
 */
#include <algorithm>
#include <array>
#include <cmath>
#include <expected>
#include <memory>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt_stability/models/block_graph.hpp>
#include <gtopt_stability/models/inverter_dae.hpp>
#include <gtopt_stability/models/model_registry.hpp>
#include <gtopt_stability/models/signal_source.hpp>

#include "error_of.hpp"
#include "jacobian_fd.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::check_case;
using gtopt::stab::test::with_graph_devices;

namespace
{

struct Rc
{
  std::string name {};
  Uid generator {unknown_uid};
};

constexpr std::array<SignalDecl, 8> rc_in {{
    {.id = "vt", .unit = "p.u.", .endpoint = "converter.vt"},
    {.id = "vf", .unit = "p.u.", .endpoint = "converter.vf"},
    {.id = "qe", .unit = "p.u.", .endpoint = "converter.qe"},
    {.id = "pe", .unit = "p.u.", .endpoint = "converter.pe"},
    {.id = "iqo", .unit = "p.u.", .endpoint = "converter.iq_out"},
    {.id = "ipo", .unit = "p.u.", .endpoint = "converter.ip_out"},
    {.id = "vref", .unit = "p.u.", .endpoint = "init"},
    {.id = "pref", .unit = "p.u.", .endpoint = "init"},
}};
constexpr std::array<SignalDecl, 2> rc_out {{
    {.id = "iqcmd", .unit = "p.u.", .endpoint = "converter.iqcmd"},
    {.id = "ipcmd", .unit = "p.u.", .endpoint = "converter.ipcmd"},
}};
constexpr std::array<ParamDecl<Rc>, 1> k_q {{{.name = "k", .text = "0.1"}}};
constexpr std::array<ParamDecl<Rc>, 1> k_o {{{.name = "k", .text = "0.02"}}};
constexpr std::array<ParamDecl<Rc>, 1> k_v {{{.name = "k", .text = "0.05"}}};
constexpr std::array<ParamDecl<Rc>, 1> k_i {{{.name = "k", .text = "0.03"}}};
constexpr std::array<ParamDecl<Rc>, 2> lag_q {{
    {.name = "k", .text = "5"},
    {.name = "t", .text = "0.05"},
}};
constexpr std::array<ParamDecl<Rc>, 2> lag_p {{
    {.name = "k", .text = "2"},
    {.name = "t", .text = "0.1"},
}};
constexpr std::array<BlockDecl<Rc>, 8> rc_blocks {{
    {.id = "kq", .kernel = Kernel::gain, .params = k_q},
    {.id = "ko", .kernel = Kernel::gain, .params = k_o},
    {.id = "ev", .kernel = Kernel::sum, .signs = "+--+"},
    {.id = "lq", .kernel = Kernel::lag, .params = lag_q, .state = "iqc"},
    {.id = "kv", .kernel = Kernel::gain, .params = k_v},
    {.id = "ki", .kernel = Kernel::gain, .params = k_i},
    {.id = "ep", .kernel = Kernel::sum, .signs = "+-+-"},
    {.id = "lp", .kernel = Kernel::lag, .params = lag_p, .state = "ipc"},
}};
// iqcmd = 5·(vref − vt − 0.1·qe + 0.02·iq_out), lag 0.05 s
// ipcmd = 2·(pref − pe + 0.05·vf − 0.03·ip_out), lag 0.1 s
constexpr std::array<EdgeDecl, 16> rc_edges {{
    {.from = "qe", .to = "kq.in"},
    {.from = "iqo", .to = "ko.in"},
    {.from = "vref", .to = "ev.in"},
    {.from = "vt", .to = "ev.in2"},
    {.from = "kq.out", .to = "ev.in3"},
    {.from = "ko.out", .to = "ev.in4"},
    {.from = "ev.out", .to = "lq.in"},
    {.from = "lq.out", .to = "iqcmd"},
    {.from = "vf", .to = "kv.in"},
    {.from = "ipo", .to = "ki.in"},
    {.from = "pref", .to = "ep.in"},
    {.from = "pe", .to = "ep.in2"},
    {.from = "kv.out", .to = "ep.in3"},
    {.from = "ki.out", .to = "ep.in4"},
    {.from = "ep.out", .to = "lp.in"},
    {.from = "lp.out", .to = "ipcmd"},
}};
constexpr GraphDecl<Rc> rc_graph {.model = "rc",
                                  .target = "converter",
                                  .inputs = rc_in,
                                  .outputs = rc_out,
                                  .blocks = rc_blocks,
                                  .edges = rc_edges};
static_assert(graph_ok(rc_graph));

// the same declaration bound to a machine: every converter endpoint is a
// problem (6 inputs and 2 sinks)
constexpr GraphDecl<Rc> rc_on_machine {.model = "rcm",
                                       .inputs = rc_in,
                                       .outputs = rc_out,
                                       .blocks = rc_blocks,
                                       .edges = rc_edges};
static_assert(!graph_ok(rc_on_machine));

// a converter graph reading a machine quantity
constexpr std::array<SignalDecl, 2> mixed_in {{
    {.id = "vt", .endpoint = "converter.vt"},
    {.id = "dw", .endpoint = "machine.dw"},
}};
constexpr std::array<SignalDecl, 1> mixed_out {{
    {.id = "y", .endpoint = "slot.probe.y"},
}};
constexpr std::array<BlockDecl<Rc>, 2> mixed_blocks {{
    {.id = "s", .kernel = Kernel::sum, .signs = "++"},
    {.id = "l", .kernel = Kernel::lag, .params = lag_q, .state = "x"},
}};
constexpr std::array<EdgeDecl, 4> mixed_edges {{
    {.from = "vt", .to = "s.in"},
    {.from = "dw", .to = "s.in2"},
    {.from = "s.out", .to = "l.in"},
    {.from = "l.out", .to = "y"},
}};
constexpr GraphDecl<Rc> mixed_graph {.model = "mixed",
                                     .target = "converter",
                                     .inputs = mixed_in,
                                     .outputs = mixed_out,
                                     .blocks = mixed_blocks,
                                     .edges = mixed_edges};
static_assert(!graph_ok(mixed_graph));

template<class P>
int count_problems(const GraphDecl<P>& g)
{
  int n = 0;
  visit_graph_problems(g, [&n](std::string_view, std::string_view) { ++n; });
  return n;
}

const char* const k_net = R"({
  "options": {"s_base": 100, "f_base": 50},
  "bus_array": [
    {"uid": 1, "name": "B1", "type": "slack"},
    {"uid": 2, "name": "B2", "type": "pv"},
    {"uid": 3, "name": "B3", "type": "pq"}],
  "line_array": [
    {"uid": 1, "name": "L12", "bus_a": 1, "bus_b": 2, "r": 0.0, "x": 0.1},
    {"uid": 2, "name": "L23", "bus_a": 2, "bus_b": 3, "r": 0.01, "x": 0.05}],
  "generator_array": [
    {"uid": 1, "name": "G1", "bus": 1, "pgen": 0, "v_set": 1.0},
    {"uid": 2, "name": "PV2", "bus": 2, "pgen": 80, "v_set": 1.01}],
  "demand_array": [
    {"uid": 1, "name": "D3", "bus": 3, "p": 50, "q": 10}]
})";

/// Infinite bus at B1, the converter (WECC default data) at B2.
const char* const k_dyn = R"({
  "gencls_array": [{"uid": 1, "name": "inf", "generator": 1, "h": 0.0,
     "xdp": 0.0001}],
  "regca_array": [{"uid": 1, "name": "rg2", "generator": 2, "mbase": 100,
     "lvplsw": 1, "tg": 0.02, "rrpwr": 10, "brkpt": 0.9, "zerox": 0.4,
     "lvpl1": 1.22, "volim": 1.2, "lvpnt1": 0.8, "lvpnt0": 0.4,
     "iolim": -1.3, "tfltr": 0.02, "khv": 0.7, "iqrmax": 99,
     "iqrmin": -99}]})";

using Devs = std::vector<std::pair<const GraphDecl<Rc>*, Rc>>;

std::expected<std::unique_ptr<Simulation>, std::string> build(
    const Devs& devs, bool fault = false)
{
  auto net = parse_network_case(k_net);
  auto dyn = parse_dynamic_system(k_dyn);
  REQUIRE_MESSAGE(net.has_value(), gtopt::stab::test::error_of(net));
  REQUIRE_MESSAGE(dyn.has_value(), gtopt::stab::test::error_of(dyn));
  if (fault) {
    dyn->event_array.push_back({.uid = 1,
                                .name = "f",
                                .time = 0.1,
                                .type = "bus_fault",
                                .bus = 3,
                                .x = 0.05});
    dyn->event_array.push_back(
        {.uid = 2, .name = "c", .time = 0.2, .type = "clear_fault", .bus = 3});
  }
  return Simulation::build(*net, *dyn, with_graph_devices(devs));
}

RegcaDae& converter(Simulation& sim)
{
  for (const auto& d : sim.problem().devices()) {
    if (auto* r = dynamic_cast<RegcaDae*>(d.get())) {
      return *r;
    }
  }
  FAIL("no REGC_A device");
  throw std::logic_error("unreachable");
}

BlockDiagramDae& controller(Simulation& sim)
{
  for (const auto& d : sim.problem().devices()) {
    if (auto* r = dynamic_cast<BlockDiagramDae*>(d.get())) {
      return *r;
    }
  }
  FAIL("no controller device");
  throw std::logic_error("unreachable");
}

double value(const Simulation& s, std::string_view name)
{
  const int i = s.var_index(name);
  REQUIRE_MESSAGE(i >= 0, name);
  return s.initial_state()[static_cast<std::size_t>(i)];
}

}  // namespace

TEST_CASE("SignalSource: endpoint split and declaration scopes")  // NOLINT
{
  CHECK(split_endpoint("converter.pe").scope == "converter");
  CHECK(split_endpoint("converter.pe").signal == "pe");
  // the scope is everything before the last '.' (remote measurements)
  CHECK(split_endpoint("branch.12.p").scope == "branch.12");
  CHECK(split_endpoint("branch.12.p").signal == "p");
  CHECK(split_endpoint("init").scope.empty());
  CHECK(device_scope("converter.iqcmd") == "converter");
  CHECK(device_scope("machine.dw") == "machine");
  CHECK(device_scope("bus.f").empty());
  CHECK(device_scope("slot.pss.vs").empty());
  CHECK(is_sink_endpoint("converter.ipcmd"));
  CHECK_FALSE(is_sink_endpoint("converter.pe"));
  CHECK(is_source_endpoint("converter.ip_out"));
  CHECK_FALSE(is_source_endpoint("converter.ipcmd"));
  CHECK(count_problems(rc_graph) == 0);
  CHECK(count_problems(rc_on_machine) == 8);  // 6 sources + 2 sinks
  CHECK(count_problems(mixed_graph) == 1);  // machine.dw
}

TEST_CASE("SignalSource: converter controller steady state")  // NOLINT
{
  auto s = build({{&rc_graph, {.name = "rc2", .generator = 2}}});
  REQUIRE_MESSAGE(s.has_value(), gtopt::stab::test::error_of(s));
  auto& sim = **s;
  CHECK(sim.init_residual() < 1e-10);
  auto& rg = converter(sim);
  auto& rc = controller(sim);
  const auto z0 = sim.initial_state();
  // the commands start at the converter's initial set-points
  CHECK(value(sim, "rc2.iqc") == doctest::Approx(rg.iqcmd0()).epsilon(1e-14));
  CHECK(value(sim, "rc2.ipc") == doctest::Approx(rg.ipcmd0()).epsilon(1e-14));
  CHECK(rg.ipcmd(z0) == doctest::Approx(rg.ipcmd0()).epsilon(1e-14));
  CHECK(rg.iqcmd(z0) == doctest::Approx(rg.iqcmd0()).epsilon(1e-14));
  // backward initialisation: Vref and Pref by formula
  const double vt = rg.terminal_voltage(z0);
  const double vref_expected =
      vt + (0.1 * rg.qe(z0)) - (0.02 * rg.iq_out(z0)) + (rg.iqcmd0() / 5.0);
  const double pref_expected =
      rg.pe(z0) - (0.05 * vt) + (0.03 * rg.ip_out(z0)) + (rg.ipcmd0() / 2.0);
  CHECK(rc.init_value("vref") == doctest::Approx(vref_expected));
  CHECK(rc.init_value("pref") == doctest::Approx(pref_expected));
  CHECK(rg.pe(z0) == doctest::Approx(0.8).epsilon(1e-9));  // 80 MW / 100 MVA

  SUBCASE("signal values match the converter's own")
  {
    const std::span<const double> z {z0};
    const auto pe = rg.signal_value(rg.find_signal("pe"), z, false);
    const auto qe = rg.signal_value(rg.find_signal("qe"), z, false);
    const auto ipo = rg.signal_value(rg.find_signal("ip_out"), z, false);
    const auto iqo = rg.signal_value(rg.find_signal("iq_out"), z, false);
    REQUIRE((pe && qe && ipo && iqo));
    CHECK(pe->value == rg.pe(z));
    CHECK(qe->value == rg.qe(z));
    CHECK(ipo->value == rg.ip_out(z));
    CHECK(iqo->value == rg.iq_out(z));
    CHECK(rg.find_signal("efd") == -1);
    CHECK(rg.find_sink("pm") == -1);
    CHECK(rg.signal_is_unknown(rg.find_signal("vf")));
    CHECK_FALSE(rg.signal_is_unknown(rg.find_signal("pe")));
  }

  SUBCASE("Jacobian vs finite differences")
  {
    check_case(sim);
  }

  SUBCASE("no event: the run stays at the steady state")
  {
    SimulationOptions o;
    o.t_end = 1.0;
    o.output_dt = 0.1;
    Trajectory tr;
    const auto rep = sim.run(o, tr);
    REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
    const auto iqc = tr.series("rc2.iqc");
    REQUIRE_FALSE(iqc.empty());
    for (const double v : iqc) {
      CHECK(v == doctest::Approx(rg.iqcmd0()).epsilon(1e-9));
    }
  }
}

TEST_CASE("SignalSource: converter controller in a fault")  // NOLINT
{
  auto s = build({{&rc_graph, {.name = "rc2", .generator = 2}}}, true);
  REQUIRE_MESSAGE(s.has_value(), gtopt::stab::test::error_of(s));
  auto& sim = **s;
  const double iqc0 = converter(sim).iqcmd0();
  SimulationOptions o;
  o.t_end = 1.0;
  o.output_dt = 0.005;
  Trajectory tr;
  const auto rep = sim.run(o, tr);
  REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
  const auto iqc = tr.series("rc2.iqc");
  REQUIRE(iqc.size() == tr.t.size());
  REQUIRE_FALSE(iqc.empty());
  double iqc_max = iqc0;
  for (std::size_t k = 0; k < iqc.size(); ++k) {
    if (tr.t[k] > 0.1 && tr.t[k] < 0.2) {
      iqc_max = std::max(iqc_max, iqc[k]);
    }
  }
  const double iqc_end = iqc.back();
  // the dip raises the reactive current command [p.u. on mbase]
  CHECK(iqc_max > iqc0 + 0.1);
  // and it returns after the clearing
  CHECK(iqc_end == doctest::Approx(iqc0).epsilon(1e-3));
}

TEST_CASE("SignalSource: binding errors")  // NOLINT
{
  SUBCASE("a converter graph on a generator without a converter")
  {
    const auto s = build({{&rc_graph, {.name = "rc1", .generator = 1}}});
    REQUIRE_FALSE(s.has_value());
    CHECK(gtopt::stab::test::error_of(s).find("has no converter")
          != std::string::npos);
  }
  SUBCASE("two drivers of one converter sink")
  {
    const auto s = build({
        {&rc_graph, {.name = "rca", .generator = 2}},
        {&rc_graph, {.name = "rcb", .generator = 2}},
    });
    REQUIRE_FALSE(s.has_value());
    CHECK(gtopt::stab::test::error_of(s).find("already has a driver")
          != std::string::npos);
  }
}
