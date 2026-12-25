// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * LTCs and switched shunts (docs/ltc-shunts.md): the band controller of the
 * discrete voltage controls (`VoltageBand`: reset and integrate timers, limits,
 * blocking), the on-load tap changer and the switched shunts in a
 * three-bus case against an independent load flow (scipy, the numbers
 * in the comments: tap / step times exact, |V| to 2e-4 p.u.), the
 * exponential-recovery load against its closed form and finite
 * differences, `reset` bit-identity, the LTC load-flow option, the LTC
 * setpoint event and the validation rules.
 */
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <format>
#include <memory>
#include <print>
#include <span>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt_stability/case_files.hpp>
#include <gtopt_stability/dae_solver.hpp>
#include <gtopt_stability/models/discrete_control_dae.hpp>
#include <gtopt_stability/models/load_dae.hpp>
#include <gtopt_stability/simulation.hpp>
#include <gtopt_stability/validate_case.hpp>

#include "error_of.hpp"
#include "root_hover.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::error_of;
using gtopt::stab::test::fd_jacobian_mismatches;

namespace
{

/// B1 ideal source (1.0 p.u.) - two parallel lines (x 0.2) - B2 -
/// transformer T23 (x 0.05, tap at B2) - B3, load 80 + j30 MW/MVAr at B3
/// (exponential P ~ V, Q ~ V²).  Load flow: |V3| = 0.9442338688.  After
/// L12b opens: |V3| = 0.9014776473 at tap 1.00, 0.9091766712 (0.99),
/// 0.9169920519 (0.98), 0.9249258694 (0.97), 0.9329802209 (0.96),
/// 0.9411572177 (0.95).
constexpr const char* k_ltc_net = R"({
  "options": {"s_base": 100, "f_base": 50},
  "bus_array": [
    {"uid": 1, "name": "B1", "type": "slack"},
    {"uid": 2, "name": "B2", "type": "pq"},
    {"uid": 3, "name": "B3", "type": "pq"}],
  "line_array": [
    {"uid": 1, "name": "L12a", "bus_a": 1, "bus_b": 2, "r": 0, "x": 0.2},
    {"uid": 2, "name": "L12b", "bus_a": 1, "bus_b": 2, "r": 0, "x": 0.2},
    {"uid": 3, "name": "T23", "bus_a": 2, "bus_b": 3, "r": 0, "x": 0.05,
     "tap": 1.0}],
  "generator_array": [
    {"uid": 1, "name": "G1", "bus": 1, "pgen": 0, "v_set": 1.0}],
  "demand_array": [
    {"uid": 1, "name": "D3", "bus": 3, "p": 80, "q": 30},
    {"uid": 2, "name": "D1", "bus": 1, "p": 10, "q": 5}]
})";

/// The ideal source, the exponential load of D3 and a restorative load
/// on D1 (at the ideal-source bus: no effect on the network, it gives
/// the DAE its differential states), plus `extra` members.
std::string ltc_dyn(const std::string& extra, const std::string& events)
{
  return std::format(
      R"({{"gencls_array": [{{"uid": 1, "name": "inf", "generator": 1,
           "h": 0.0, "xdp": 0.0001}}],
         "exp_load_array": [{{"uid": 1, "name": "x3", "demand": 1,
           "np": 1, "nq": 2}}],
         "exp_recovery_load_array": [{{"uid": 1, "name": "r1",
           "demand": 2, "tp": 5, "tq": 3, "alpha_s": 0, "alpha_t": 2,
           "beta_s": 0, "beta_t": 2}}],
         {}
         "event_array": [{}]}})",
      extra,
      events);
}

constexpr const char* k_trip =
    R"({"uid": 1, "name": "trip", "time": 1.0, "type": "line_trip",
        "line": 2})";

constexpr const char* k_ltc =
    R"("ltc_array": [{"uid": 1, "name": "ltc3", "line": 3, "v_set": 0.95,
        "deadband": 0.01, "tap_min": 0.88, "tap_max": 1.2,
        "tap_step": 0.01, "delay_first": 30, "delay_next": 8}],)";

std::unique_ptr<Simulation> build_case(const std::string& net_text,
                                       const std::string& dyn_text,
                                       const BuildOptions& opts = {})
{
  auto net = parse_network_case(net_text);
  auto dyn = parse_dynamic_system(dyn_text);
  REQUIRE_MESSAGE(net.has_value(), error_of(net));
  REQUIRE_MESSAGE(dyn.has_value(), error_of(dyn));
  auto sim = Simulation::build(*net, *dyn, opts);
  REQUIRE_MESSAGE(sim.has_value(), error_of(sim));
  return std::move(*sim);
}

template<typename T>
T& device_of(Simulation& sim)
{
  for (const auto& d : sim.problem().devices()) {
    if (auto* p = dynamic_cast<T*>(d.get())) {
      return *p;
    }
  }
  FAIL("device not found");
  throw std::logic_error("unreachable");
}

/// |V| of bus `name` in the last sample.
double v_last(const Simulation& sim, const Trajectory& tr, const char* name)
{
  const auto ir =
      static_cast<std::size_t>(sim.var_index(std::string {name} + ".vr"));
  const auto ii =
      static_cast<std::size_t>(sim.var_index(std::string {name} + ".vi"));
  return std::hypot(tr.z.back()[ir], tr.z.back()[ii]);
}

std::vector<double> event_times(const Simulation& sim, const char* action)
{
  std::vector<double> t;
  for (const auto& e : sim.topology().events()) {
    if (e.action == action) {
      t.push_back(e.t);
    }
  }
  return t;
}

}  // namespace

TEST_CASE("VoltageBand: reset timer, jumps across the band")  // NOLINT
{
  VoltageBand b(VoltageBand::Params {
      .v_lo = 0.99,
      .v_hi = 1.01,
      .delay_first = 30.0,
      .delay_next = 8.0,
  });
  const VoltageBand::Movable mv {};
  b.start(0.0, 1.0, mv);
  CHECK(b.side() == 0);
  CHECK_FALSE(b.counting());
  CHECK(std::isinf(b.deadline()));
  // leaves the band downwards at t = 10: first step at 40
  b.on_edge(1, 10.0, 0.99, mv);
  CHECK(b.side() == -1);
  REQUIRE(b.counting());
  CHECK(b.deadline() == doctest::Approx(40.0));
  std::vector<double> g(4);
  b.roots(39.0, 0.95, g);
  CHECK(g[2] == doctest::Approx(-1.0));
  CHECK(g[3] == doctest::Approx(1.0));  // no blocking
  // a step at 40, still below: the next after delay_next
  b.stepped(40.0, 0.97, mv);
  CHECK(b.deadline() == doctest::Approx(48.0));
  // back inside at 45 (a jump, no crossing): the timer stops
  b.update(45.0, 1.0, mv);
  CHECK(b.side() == 0);
  CHECK_FALSE(b.counting());
  // below again at 50: the first delay again
  b.update(50.0, 0.95, mv);
  CHECK(b.deadline() == doctest::Approx(80.0));
  // a jump across the band (below -> above) restarts the first delay
  b.update(60.0, 1.05, mv);
  CHECK(b.side() == 1);
  CHECK(b.deadline() == doctest::Approx(90.0));
  // on the edge (within k_band_eps) the side is kept
  b.update(61.0, 1.01, mv);
  CHECK(b.side() == 1);
}

TEST_CASE("VoltageBand: integrate timer, limits and blocking")  // NOLINT
{
  VoltageBand b(VoltageBand::Params {
      .v_lo = 1.04,
      .v_hi = 1.06,
      .delay_first = 20.0,
      .delay_next = 20.0,
      .timer = BandTimer::integrate,
  });
  const VoltageBand::Movable mv {};
  b.start(0.0, 1.0, mv);  // below from t = 0
  REQUIRE(b.counting());
  CHECK(b.deadline() == doctest::Approx(20.0));
  b.update(5.0, 1.05, mv);  // 5 s counted, held inside
  CHECK_FALSE(b.counting());
  b.update(12.0, 1.0, mv);  // resumes: 15 s left
  CHECK(b.deadline() == doctest::Approx(27.0));
  // across the band the count runs on (OpenIPSL ULTC)
  b.update(14.0, 1.1, mv);
  CHECK(b.deadline() == doctest::Approx(27.0));
  b.stepped(27.0, 1.08, mv);
  CHECK(b.deadline() == doctest::Approx(47.0));

  SUBCASE("at its limit the device does not count")
  {
    VoltageBand c(b.params());
    c.start(0.0, 1.0, VoltageBand::Movable {.below = false});
    CHECK(c.side() == -1);
    CHECK_FALSE(c.counting());
    c.update(3.0, 1.0, VoltageBand::Movable {});  // a step frees it
    CHECK(c.deadline() == doctest::Approx(23.0));
  }
  SUBCASE("blocked below v_block")
  {
    auto p = b.params();
    p.v_block = 0.8;
    p.timer = BandTimer::reset;
    VoltageBand c(p);
    c.start(0.0, 0.7, mv);
    CHECK_FALSE(c.counting());
    std::vector<double> g(4);
    c.roots(0.0, 0.7, g);
    CHECK(g[3] == doctest::Approx(-0.1));
    c.on_edge(3, 2.0, 0.8, mv);  // recovers past v_block
    CHECK(c.deadline() == doctest::Approx(22.0));
  }
  CHECK(parse_band_timer("reset") == BandTimer::reset);
  CHECK(parse_band_timer("integrate") == BandTimer::integrate);
  CHECK_FALSE(parse_band_timer("hold").has_value());
}

TEST_CASE("LTC: tap times, positions and voltages vs the load flow")  // NOLINT
{
  auto sim = build_case(k_ltc_net, ltc_dyn(k_ltc, k_trip));
  CHECK(sim->init_residual() < 1e-10);
  auto& ltc = device_of<LtcDae>(*sim);
  CHECK(ltc.tap() == doctest::Approx(1.0));
  CHECK(ltc.band().side() == 0);  // 0.9442 in [0.94, 0.96]
  SimulationOptions opts;
  opts.t_end = 80.0;
  opts.output_dt = 1.0;
  Trajectory tr;
  auto rep = sim->run(opts, tr);
  REQUIRE_MESSAGE(rep.has_value(), error_of(rep));
  // V3 drops to 0.9015 at t = 1: steps at 1 + 30, then every 8 s, until
  // 0.9412 >= 0.94 at tap 0.95
  const auto t = event_times(*sim, "tap_down");
  REQUIRE(t.size() == 5);
  const std::vector<double> expect {31.0, 39.0, 47.0, 55.0, 63.0};
  for (std::size_t k = 0; k < t.size(); ++k) {
    CAPTURE(k);
    CHECK(t[k] == doctest::Approx(expect[k]).epsilon(1e-9));
  }
  CHECK(event_times(*sim, "tap_up").empty());
  CHECK(ltc.steps_down() == 5);
  CHECK(ltc.tap() == doctest::Approx(0.95).epsilon(1e-12));
  CHECK_FALSE(ltc.band().counting());
  CHECK(v_last(*sim, tr, "B3") == doctest::Approx(0.9411572177).epsilon(2e-4));
  // the tap ratio is in the trajectory
  const auto tap = tr.series("ltc3.tap");
  REQUIRE_FALSE(tap.empty());
  CHECK(tap.front() == doctest::Approx(1.0));
  CHECK(tap.back() == doctest::Approx(0.95));
  CHECK(tr.at(tr.column("ltc3.tap"), 35.0) == doctest::Approx(0.99));

  SUBCASE("reset: a second run is bit-identical")
  {
    REQUIRE((*sim).reset().has_value());
    CHECK(ltc.tap() == doctest::Approx(1.0));
    Trajectory tr2;
    auto rep2 = sim->run(opts, tr2);
    REQUIRE_MESSAGE(rep2.has_value(), error_of(rep2));
    REQUIRE(tr2.z.size() == tr.z.size());
    CHECK(tr2.z.back() == tr.z.back());
  }
}

TEST_CASE("LTC: timer integrate and the setpoint event")  // NOLINT
{
  SUBCASE("integrate: same steps here (|V| never re-enters)")
  {
    std::string ltc = k_ltc;
    const std::string key = R"("delay_next": 8)";
    ltc.replace(
        ltc.find(key), key.size(), R"("delay_next": 8, "timer": "integrate")");
    auto sim = build_case(k_ltc_net, ltc_dyn(ltc, k_trip));
    SimulationOptions opts;
    opts.t_end = 80.0;
    opts.output_dt = 1.0;
    Trajectory tr;
    REQUIRE(sim->run(opts, tr).has_value());
    CHECK(event_times(*sim, "tap_down").size() == 5);
  }
  SUBCASE("lowering v_set by 0.02 p.u. at t = 5 (V6 §5.1 style)")
  {
    // no trip; the band becomes [0.92, 0.94] and 0.9442 is above: one
    // step up at 5 + 30 s (tap 1.01 lowers |V3|)
    auto sim = build_case(k_ltc_net,
                          ltc_dyn(k_ltc,
                                  R"({"uid": 1, "name": "sp", "time": 5.0,
                    "type": "reference_change", "line": 3, "ref": "vref",
                    "value": -0.02, "mode": "delta"})"));
    auto& ltc = device_of<LtcDae>(*sim);
    CHECK(ltc.reference("vref").value_or(0.0) == doctest::Approx(0.95));
    SimulationOptions opts;
    opts.t_end = 40.0;
    opts.output_dt = 1.0;
    Trajectory tr;
    auto rep = sim->run(opts, tr);
    REQUIRE_MESSAGE(rep.has_value(), error_of(rep));
    CHECK(ltc.reference("vref").value_or(0.0) == doctest::Approx(0.93));
    const auto t = event_times(*sim, "tap_up");
    REQUIRE(t.size() == 1);
    CHECK(t[0] == doctest::Approx(35.0).epsilon(1e-9));
    CHECK(ltc.tap() == doctest::Approx(1.01));
    // reset restores the setpoint as built
    REQUIRE((*sim).reset().has_value());
    CHECK(ltc.reference("vref").value_or(0.0) == doctest::Approx(0.95));
  }
}

TEST_CASE("switched shunts: MSC and MSR steps vs the load flow")  // NOLINT
{
  SUBCASE("capacitor: two 20 MVAr steps after the trip")
  {
    // the load flow gives |V3| = 0.9442 < v_low = 0.95: the bank is
    // already below its band at t = 0, so the first delay runs from 0.
    // The trip at 1 s drops |V3| to 0.9015 but keeps it below (no side
    // change: the reset timer is not restarted).  In at 0 + 5 (0.9451,
    // still below), in at 5 + 3 (0.9931 in [0.95, 1.0])
    auto sim = build_case(k_ltc_net,
                          ltc_dyn(R"("switched_shunt_array": [{"uid": 1,
          "name": "msc3", "bus": 3, "b_step": 20, "steps": 3,
          "v_low": 0.95, "v_high": 1.0, "delay_first": 5,
          "delay_next": 3}],)",
                                  k_trip));
    {
      const auto& b = device_of<SwitchedShuntDae>(*sim).band();
      CHECK(b.side() == -1);
      REQUIRE(b.counting());
      CHECK(b.deadline() == doctest::Approx(5.0));
    }
    SimulationOptions opts;
    opts.t_end = 20.0;
    opts.output_dt = 0.5;
    Trajectory tr;
    auto rep = sim->run(opts, tr);
    REQUIRE_MESSAGE(rep.has_value(), error_of(rep));
    const auto t = event_times(*sim, "shunt_in");
    REQUIRE(t.size() == 2);
    CHECK(t[0] == doctest::Approx(5.0).epsilon(1e-9));
    CHECK(t[1] == doctest::Approx(8.0).epsilon(1e-9));
    auto& sh = device_of<SwitchedShuntDae>(*sim);
    CHECK(sh.steps_in() == 2);
    CHECK(tr.series("msc3.steps").back() == doctest::Approx(2.0));
    CHECK(v_last(*sim, tr, "B3")
          == doctest::Approx(0.9930800069).epsilon(2e-4));
  }
  SUBCASE("reactor: one step in from t = 0")
  {
    // 0.9442 > 0.93 from the start: a 20 MVAr reactor in at 5 s gives
    // 0.9180 in [0.90, 0.93]
    auto sim = build_case(k_ltc_net,
                          ltc_dyn(R"("switched_shunt_array": [{"uid": 1,
          "name": "msr3", "bus": 3, "b_step": -20, "steps": 2,
          "v_low": 0.90, "v_high": 0.93, "delay_first": 5}],)",
                                  ""));
    SimulationOptions opts;
    opts.t_end = 15.0;
    opts.output_dt = 0.5;
    Trajectory tr;
    auto rep = sim->run(opts, tr);
    REQUIRE_MESSAGE(rep.has_value(), error_of(rep));
    const auto t = event_times(*sim, "shunt_in");
    REQUIRE(t.size() == 1);
    CHECK(t[0] == doctest::Approx(5.0).epsilon(1e-9));
    CHECK(v_last(*sim, tr, "B3")
          == doctest::Approx(0.9180166162).epsilon(2e-4));
  }
}

TEST_CASE("LTC load flow: the taps that honour the setpoints")  // NOLINT
{
  // L12b out of service in the case: the constant-power load flow needs
  // tap 0.95 (|V3| 0.8902 at 1.00 ... 0.9403 at 0.95)
  std::string net = k_ltc_net;
  net.replace(net.find(R"("x": 0.2},
    {"uid": 3)"),
              std::string {R"("x": 0.2},)"}.size(),
              R"("x": 0.2, "active": false},)");
  auto parsed_net = parse_network_case(net);
  auto parsed_dyn = parse_dynamic_system(ltc_dyn(k_ltc, ""));
  REQUIRE_MESSAGE(parsed_net.has_value(), error_of(parsed_net));
  REQUIRE_MESSAGE(parsed_dyn.has_value(), error_of(parsed_dyn));
  std::vector<std::string> notes;
  auto adj = ltc_load_flow_case(*parsed_net, *parsed_dyn, {}, notes);
  REQUIRE_MESSAGE(adj.has_value(), error_of(adj));
  CHECK(adj->line_array[2].tap.value_or(0.0) == doctest::Approx(0.95));
  REQUIRE(notes.size() == 1);
  CHECK(notes[0].find("-5 steps") != std::string::npos);

  // default: fixed taps, the LTC acts from t = 0 (|V3| 0.8902 < 0.94)
  auto fixed = build_case(net, ltc_dyn(k_ltc, ""));
  CHECK(device_of<LtcDae>(*fixed).band().counting());
  // the option: the simulation starts at the setpoint, in steady state
  auto sim =
      build_case(net, ltc_dyn(k_ltc, ""), BuildOptions {.ltc_load_flow = true});
  auto& ltc = device_of<LtcDae>(*sim);
  CHECK(ltc.tap() == doctest::Approx(0.95));
  CHECK_FALSE(ltc.band().counting());
  CHECK(std::ranges::any_of(sim->warnings(),
                            [](const std::string& w)
                            { return w.find("LTC load flow") == 0; }));
  CHECK(sim->init_residual() < 1e-10);
}

TEST_CASE("exp_recovery_load: closed form after a voltage step")  // NOLINT
{
  // the source at B1 steps 1.0 -> 0.9 p.u. at t = 1: P = Ps − (Ps − Pt)
  // e^{−(t−1)/Tp}, Ps = 0.1 (alpha_s 0), Pt = 0.1·0.81 (alpha_t 2), Tp
  // = 5 s; Q alike with 0.05 and Tq = 3 s
  auto sim = build_case(k_ltc_net,
                        ltc_dyn("",
                                R"({"uid": 1, "name": "v", "time": 1.0,
                                    "type": "source_voltage", "bus": 1,
                                    "value": 0.9})"));
  auto& ld = device_of<ExpRecoveryLoadDae>(*sim);
  CHECK(ld.power(sim->initial_state()).real()
        == doctest::Approx(0.1).epsilon(1e-12));
  SimulationOptions opts;
  opts.t_end = 16.0;
  opts.output_dt = 0.5;
  opts.dae.rtol = 1e-7;
  opts.dae.atol = 1e-9;
  Trajectory tr;
  auto rep = sim->run(opts, tr);
  REQUIRE_MESSAGE(rep.has_value(), error_of(rep));
  double err = 0.0;
  for (std::size_t k = 0; k < tr.t.size(); ++k) {
    const double t = tr.t[k];
    if (t < 1.25) {
      continue;
    }
    const auto s = ld.power(tr.z[k]);
    const double p = 0.1 - (0.1 * 0.19 * std::exp(-(t - 1.0) / 5.0));
    const double q = 0.05 - (0.05 * 0.19 * std::exp(-(t - 1.0) / 3.0));
    err = std::max({err, std::abs(s.real() - p), std::abs(s.imag() - q)});
  }
  MESSAGE("max |S - closed form| = " << err << " p.u.");
  CHECK(err < 1e-6);
}

TEST_CASE("exp_recovery_load: Jacobian vs finite differences")  // NOLINT
{
  // the restorative load on D3 (a PQ bus): every mode
  auto sim =
      build_case(k_ltc_net,
                 R"({"gencls_array": [{"uid": 1, "name": "inf", "generator": 1,
           "h": 0.0, "xdp": 0.0001}],
         "exp_recovery_load_array": [{"uid": 1, "name": "r3",
           "demand": 1, "tp": 4, "tq": 2, "alpha_s": 0.5,
           "alpha_t": 1.7, "beta_s": 1.2, "beta_t": 2.5}]})");
  auto& pb = sim->problem();
  auto& ld = device_of<ExpRecoveryLoadDae>(*sim);
  std::vector<double> z(sim->initial_state().begin(),
                        sim->initial_state().end());
  at(std::span<double> {z}, ld.var_xp()) = 0.03;
  at(std::span<double> {z}, ld.var_xq()) = -0.02;
  const auto check = [&](double scale)
  {
    const auto ir = static_cast<std::size_t>(sim->var_index("B3.vr"));
    const auto ii = static_cast<std::size_t>(sim->var_index("B3.vi"));
    z[ir] *= scale;
    z[ii] *= scale;
    (void)pb.update_modes(0.0, z);
    std::vector<std::string> msgs;
    const int bad = fd_jacobian_mismatches(pb, z, 0.0, &msgs);
    for (const auto& m : msgs) {
      MESSAGE(m);
    }
    CHECK(bad == 0);
  };
  check(0.97);
  CHECK_FALSE(ld.low_voltage());
  check(0.5);  // below vlow: constant impedance
  CHECK(ld.low_voltage());
}

TEST_CASE("LTC and switched shunt: validation rules")  // NOLINT
{
  auto net = parse_network_case(k_ltc_net);
  REQUIRE(net);
  auto ok = parse_dynamic_system(ltc_dyn(k_ltc, k_trip));
  REQUIRE_MESSAGE(ok.has_value(), error_of(ok));
  CHECK(validate_case(*net, *ok).ok());
  auto bad = parse_dynamic_system(ltc_dyn(
      R"("ltc_array": [
        {"uid": 1, "name": "a", "line": 9, "v_set": 1, "deadband": 0.01,
         "tap_min": 0.9, "tap_max": 1.1, "tap_step": 0.01,
         "delay_first": 30, "timer": "hold"},
        {"uid": 2, "name": "b", "line": 3, "bus": 1, "v_set": 1,
         "deadband": 0.001, "tap_min": 1.05, "tap_max": 1.0,
         "tap_step": 0.01, "delay_first": -1, "direction": 2},
        {"uid": 3, "name": "c", "line": 3, "v_set": 1, "deadband": 0.01,
         "tap_min": 0.9, "tap_max": 1.1, "tap_step": 0.01,
         "delay_first": 30}],
      "switched_shunt_array": [
        {"uid": 1, "name": "s", "bus": 7, "b_step": 0, "steps": 0,
         "steps_on": 2, "v_low": 1.0, "v_high": 0.9,
         "delay_first": 5}],)",
      ""));
  REQUIRE_MESSAGE(bad.has_value(), error_of(bad));
  const auto r = validate_case(*net, *bad);
  CHECK(count_rule(r, "ref.line") == 1);
  CHECK(count_rule(r, "enum.timer") == 1);
  CHECK(count_rule(r, "enum.direction") == 1);
  CHECK(count_rule(r, "range.order") == 2);
  CHECK(count_rule(r, "ltc.initial_tap") == 1);
  CHECK(count_rule(r, "ltc.hunting") == 1);
  CHECK(count_rule(r, "unique.ltc") == 1);
  CHECK(count_rule(r, "ref.bus") == 1);
  CHECK(count_rule(r, "range.nonzero") == 1);
  CHECK(count_rule(r, "range.steps_on") == 1);
  CHECK(count_rule(r, "range.non_negative") >= 1);
  CHECK_FALSE(r.ok());
  // a restorative load and an exponential load on one demand
  auto both = parse_dynamic_system(
      R"({"gencls_array": [{"uid": 1, "name": "inf", "generator": 1,
           "h": 0.0, "xdp": 0.0001}],
         "exp_load_array": [{"uid": 1, "name": "x", "demand": 1, "np": 1,
           "nq": 2}],
         "exp_recovery_load_array": [{"uid": 1, "name": "r",
           "demand": 1, "tp": 0, "tq": 1, "alpha_s": 0, "alpha_t": 2,
           "beta_s": 0, "beta_t": 2}]})");
  REQUIRE(both);
  const auto rb = validate_case(*net, *both);
  CHECK(count_rule(rb, "unique.load_model") == 1);
  CHECK(count_rule(rb, "range.positive") >= 1);
  CHECK_FALSE(Simulation::build(*net, *both).has_value());
  // an LTC setpoint event on a line without an LTC
  auto ev = parse_dynamic_system(ltc_dyn(
      k_ltc,
      R"({"uid": 1, "name": "sp", "time": 5.0, "type": "reference_change",
          "line": 1, "ref": "vref", "value": 0.9})"));
  REQUIRE(ev);
  CHECK(count_rule(validate_case(*net, *ev), "ref.ltc") == 1);
}

TEST_CASE("Nordic A with LTCs: tap actions and long-term collapse (V6)"
          * doctest::test_suite("validation"))  // NOLINT
{
  // cases/stepss_nordic, V6 §4.2: fault at 4032 at 1.0 s cleared by
  // opening 4032-4044 at 1.1 s; the 22 LTC2 of the side-car act on the
  // distribution buses.  V6 (RAMSES): the LTCs start at about 35 s
  // (delay 29..31 s after the fault), the seven OELs act in the order
  // g12, g14, g7, g11, g6, g15, g16, and the system collapses in less
  // than 3 min.  This case has no governors (make_case.py), so the
  // collapse time is printed (WARN), the tap start is checked.
  const std::vector<std::filesystem::path> dyn_files {
      gtopt::stab::test::case_path("stepss_nordic/nordic_a.dyn.json"),
      gtopt::stab::test::case_path("stepss_nordic/nordic_a.ltc.dyn.json"),
  };
  auto net = load_network_case(
      gtopt::stab::test::case_path("stepss_nordic/nordic_a.net.json"));
  auto dyn = load_dynamic_files(dyn_files);
  REQUIRE_MESSAGE(net.has_value(), error_of(net));
  REQUIRE_MESSAGE(dyn.has_value(), error_of(dyn));
  REQUIRE(dyn->ltc_array.size() == 22);
  auto sim = Simulation::build(*net, *dyn);
  REQUIRE_MESSAGE(sim.has_value(), error_of(sim));
  SimulationOptions opts;
  opts.t_end = 200.0;
  opts.output_dt = 1.0;
  set_long_term(opts);
  Trajectory tr;
  auto rep = (*sim)->run(opts, tr);
  // a collapse may end the run early (the integrator fails at the nose)
  const double t_last = tr.t.empty() ? 0.0 : tr.t.back();
  std::println("Nordic A + LTC: run to {:.1f} s ({})",
               t_last,
               rep.has_value() ? "completed" : rep.error());
  const auto down = event_times(**sim, "tap_down");
  const auto up = event_times(**sim, "tap_up");
  std::println("Nordic A + LTC: {} taps down, {} up; first at {:.1f} s",
               down.size(),
               up.size(),
               down.empty() ? -1.0 : down.front());
  REQUIRE_FALSE(down.empty());
  // V6: the first tap actions at about 35 s (29 s after leaving the band
  // at the fault; the band is left at 1.0 s or later)
  CHECK(down.front() >= 29.0);
  CHECK(down.front() <= 42.0);
  // the OEL actions, in order (V6: g12, g14, g7, g11, g6, g15, g16)
  for (const auto& e : (*sim)->topology().events()) {
    if (e.device.starts_with("OEL")) {
      std::println("Nordic A + LTC: {:.1f} s {} {}", e.t, e.device, e.action);
    }
  }
  // V6: collapse (transmission |V| at 1041 below 0.7 p.u.) before 180 s
  const int cr = tr.column("1041.vr");
  const int ci = tr.column("1041.vi");
  REQUIRE(cr >= 0);
  REQUIRE(ci >= 0);
  double t_collapse = -1.0;
  for (std::size_t k = 0; k < tr.t.size(); ++k) {
    const double v = std::hypot(tr.z[k][static_cast<std::size_t>(cr)],
                                tr.z[k][static_cast<std::size_t>(ci)]);
    if (v < 0.7) {
      t_collapse = tr.t[k];
      break;
    }
  }
  std::println("Nordic A + LTC: |V1041| < 0.7 p.u. at {:.1f} s (V6 < 180 s)",
               t_collapse);
  const bool collapsed = (t_collapse > 0.0 && t_collapse < 180.0)
      || (!rep.has_value() && t_last < 180.0);
  WARN(collapsed);
}

TEST_CASE("OpenIPSL ULTC case: tap instants and voltages")  // NOLINT
{
  // cases/openipsl_ultc (OpenIPSL Tests.Branches.Generic.ULTC from its
  // steady state) against the independent scipy twin of the case
  // (reference/ultc_twin.py --xt 1e-4, the same 1e-4 p.u. transformer
  // reactance): five steps up every 20 s from the opening at 20 s to
  // the 1.1 limit, five down after the reclosing at 200 s
  const auto c = gtopt::stab::test::load_case(
      "openipsl_ultc/openipsl_ultc.json", "openipsl_ultc/ultc.dyn.json");
  CHECK(validate_case(c.net, c.dyn).ok());
  auto sim = Simulation::build(c.net, c.dyn);
  REQUIRE_MESSAGE(sim.has_value(), error_of(sim));
  CHECK((*sim)->init_residual() < 1e-10);
  SimulationOptions opts;
  opts.t_end = 350.0;
  opts.output_dt = 1.0;
  set_long_term(opts);
  Trajectory tr;
  auto rep = (*sim)->run(opts, tr);
  REQUIRE_MESSAGE(rep.has_value(), error_of(rep));
  const auto up = event_times(**sim, "tap_up");
  const auto down = event_times(**sim, "tap_down");
  REQUIRE(up.size() == 5);
  REQUIRE(down.size() == 5);
  for (std::size_t k = 0; k < 5; ++k) {
    CAPTURE(k);
    CHECK(up[k]
          == doctest::Approx(40.0 + (20.0 * static_cast<double>(k)))
                 .epsilon(1e-9));
    CHECK(down[k]
          == doctest::Approx(220.0 + (20.0 * static_cast<double>(k)))
                 .epsilon(1e-9));
  }
  const auto vm = [&](const char* bus, double t)
  {
    return std::hypot(tr.at(tr.column(std::format("{}.vr", bus)), t),
                      tr.at(tr.column(std::format("{}.vi", bus)), t));
  };
  // twin (x = 1e-4): |V3| 0.994730, |V4| 0.933828 p.u. at 199 s (m 1.1);
  // back to the load flow, |V3| 1.051953 p.u., at 349 s
  CHECK(vm("B3", 199.0) == doctest::Approx(0.994730).epsilon(2e-4));
  CHECK(vm("B4", 199.0) == doctest::Approx(0.933828).epsilon(2e-4));
  CHECK(vm("B3", 349.0) == doctest::Approx(1.051953).epsilon(2e-4));
  CHECK(tr.at(tr.column("ultc.tap"), 199.0) == doctest::Approx(1.1));
  CHECK(tr.at(tr.column("ultc.tap"), 349.0) == doctest::Approx(1.0375));
}

TEST_CASE("LTC: |V| hovering at a band edge holds the side")  // NOLINT
{
  // the band's own hysteresis (k_band_eps) already keeps the side; the
  // root was re-armed from the restart's sign, so a restart just inside
  // the edge after an upward crossing armed it on the wrong side
  auto sim = build_case(k_ltc_net, ltc_dyn(k_ltc, k_trip));
  auto& ltc = device_of<LtcDae>(*sim);
  auto& pb = sim->problem();
  CHECK(ltc.root_policy(0).kind == RootHold::hold);
  CHECK(ltc.root_policy(1).kind == RootHold::hold);
  CHECK(ltc.root_policy(2).kind == RootHold::no_hold);
  CHECK(ltc.root_policy(3).kind == RootHold::hold);
  CHECK(ltc.root_hold_sign(2) == 0);
  std::vector<double> z(sim->initial_state().begin(),
                        sim->initial_state().end());
  const auto ir = static_cast<std::size_t>(sim->var_index("B3.vr"));
  const auto ii = static_cast<std::size_t>(sim->var_index("B3.vi"));
  const double v_hi = ltc.band().params().v_hi;
  const auto place = [&](double x)
  {
    const double m0 = std::hypot(z[ir], z[ii]);
    z[ir] *= (v_hi + x) / m0;
    z[ii] *= (v_hi + x) / m0;
  };
  const int k = gtopt::stab::test::global_root(pb, &ltc, 0);
  gtopt::stab::test::check_hover_holds({
      .pb = &pb,
      .z = &z,
      .root = k,
      .place = place,
      .in_mode = [&] { return ltc.band().side() > 0; },
      .enter = 1e-6,
  });
  // above the band, a restart 0.1·mode_hold below the edge: masked above with
  // the hold, below (the restart's sign) without it
  place(1e-6);
  (void)pb.update_modes(0.0, z);
  REQUIRE(ltc.band().side() > 0);
  place(-1e-8);
  std::vector<double> g(static_cast<std::size_t>(pb.num_roots()));
  const auto i = static_cast<std::size_t>(k);
  for (const bool hold : {true, false}) {
    CAPTURE(hold);
    pb.roots(0.0, z, g);
    RootRearm ra;
    ra.arm(pb, 1e-7, 0.0, g, hold);
    CHECK((hold ? ra.offsets()[i] > 0.0 : ra.offsets()[i] < 0.0));
  }
}
