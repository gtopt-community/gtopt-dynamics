// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * IBR ride-through protection (protection.hpp `IbrProtection`): the
 * AT IBR 2026 (CNE) Art. 4-1 b, Figure 2 stay-connected zone of a GFL
 * IBR as data, the over-voltage requirement (1.1 < V <= 1.2 p.u. for
 * 1 s), the phase-jump trip (25 deg GFL, Art. 4-1 d; 30 deg GFM,
 * Art. 3-8) with its voltage supervision, and the input checks.
 *
 * The relay measures the ideal source bus B1, whose voltage and phase
 * the events set exactly, so the trip times follow from the curve:
 * T1 = 120 ms (NTSyCS Art. 5-40 c, >= 200 kV), T2 = T1 + 20 ms,
 * T3 = 1000 ms; the allowed duration below v is
 * t(v) = T2 + (T3 - T2)·v/0.8 [s] for v <= 0.8 p.u.
 */
#include <cmath>
#include <format>
#include <string>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt_stability/dae_solver.hpp>
#include <gtopt_stability/models/protection_dae.hpp>
#include <gtopt_stability/simulation.hpp>

#include "error_of.hpp"
#include "root_hover.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::error_of;

namespace
{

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

/// The AT IBR Figure 2 curve, one stage per 0.05 p.u. step (the upper
/// corner of each step: never trips inside the zone, at most 54 ms
/// late), and the over-voltage requirement.
std::string fig2_curves()
{
  std::string t;
  std::string v;
  for (int k = 1; k <= 16; ++k) {
    const double vk = 0.05 * k;
    const double tk = 0.14 + ((1.0 - 0.14) * vk / 0.8);
    t += std::format("{}{}", k == 1 ? "" : ", ", tk);
    v += std::format("{}{}", k == 1 ? "" : ", ", vk);
  }
  return std::format(
      R"("uv_t": [{}], "uv_v": [{}], "ov_t": [1.0, 0.0],
  "ov_v": [1.1, 1.2])",
      t,
      v);
}

std::string dyn(const std::string& relay, const std::string& events)
{
  return std::format(
      R"({{
  "gencls_array": [{{"uid": 1, "name": "inf", "generator": 1, "h": 0.0,
     "xdp": 0.0001}}],
  "regca_array": [{{"uid": 1, "name": "rg2", "generator": 2,
     "mbase": 100, "lvplsw": 0, "tg": 0.02, "rrpwr": 10, "brkpt": 0.9,
     "zerox": 0.4, "lvpl1": 1.22, "volim": 1.2, "lvpnt1": 0.8,
     "lvpnt0": 0.4, "iolim": -1.3, "tfltr": 0.02, "khv": 0.7,
     "iqrmax": 99, "iqrmin": -99}}],
  "ibr_protection_array": [{{"uid": 1, "name": "rt", "generator": 2,
     "bus": 1, {}}}],
  "event_array": [{}]}})",
      relay,
      events);
}

/// A source voltage step to `v` [p.u.] at 0.1 s, back to 1 at 0.1 + d.
std::string vstep(double v, double d)
{
  return std::format(
      R"({{"uid": 1, "name": "dip", "time": 0.1, "type": "source_voltage",
   "bus": 1, "value": {}}},
  {{"uid": 2, "name": "back", "time": {}, "type": "source_voltage",
   "bus": 1, "value": 1.0}})",
      v,
      0.1 + d);
}

std::string jump(double deg)
{
  return std::format(
      R"({{"uid": 1, "name": "ph", "time": 0.1, "type": "source_phase",
   "bus": 1, "value": {}}})",
      deg);
}

/// The time of the generator trip [s], or -1 without one.
double trip_time(const std::string& relay,
                 const std::string& events,
                 double t_end)
{
  auto net = parse_network_case(k_net);
  auto d = parse_dynamic_system(dyn(relay, events));
  REQUIRE_MESSAGE(net.has_value(), error_of(net));
  REQUIRE_MESSAGE(d.has_value(), error_of(d));
  auto sim = Simulation::build(*net, *d);
  REQUIRE_MESSAGE(sim.has_value(), error_of(sim));
  SimulationOptions o;
  o.t_end = t_end;
  o.output_dt = 0.01;
  Trajectory tr;
  auto rep = (*sim)->run(o, tr);
  REQUIRE_MESSAGE(rep.has_value(), error_of(rep));
  for (const auto& e : (*sim)->topology().events()) {
    if (e.action == "trip_generator") {
      CHECK(e.target == "PV2");
      return e.t;
    }
  }
  return -1.0;
}

std::string build_error(const std::string& relay)
{
  auto net = parse_network_case(k_net);
  auto d = parse_dynamic_system(dyn(relay, ""));
  REQUIRE((net && d));
  auto sim = Simulation::build(*net, *d);
  REQUIRE_FALSE(sim.has_value());
  return sim.error();
}

}  // namespace

TEST_CASE("IBR protection: AT IBR 2026 Figure 2 under-voltage zone")  // NOLINT
{
  const auto relay = fig2_curves() + R"(, "phase_jump_deg": 0)";
  // 0.32 p.u.: between two stages (0.30, 0.35), clear of the source
  // impedance drop
  SUBCASE("0.32 p.u. for 0.45 s is inside the zone: no trip")
  {
    // t(0.32) = 0.484 s
    CHECK(trip_time(relay, vstep(0.32, 0.45), 2.0) < 0.0);
  }
  SUBCASE("0.32 p.u. for 0.6 s leaves the zone: trip")
  {
    // the 0.35 p.u. stage: t(0.35) = 0.51625 s after the dip at 0.1 s
    // (2.6 ms after t(0.32), inside the one-step bound)
    CHECK(trip_time(relay, vstep(0.32, 0.6), 2.0)
          == doctest::Approx(0.1 + 0.51625).epsilon(1e-6));
  }
  SUBCASE("0.85 p.u. for ever is inside the zone")
  {
    CHECK(trip_time(relay, vstep(0.85, 5.0), 3.0) < 0.0);
  }
  SUBCASE("0.77 p.u. trips after t(0.8) = 1 s")
  {
    // between the 0.75 and 0.80 stages: a dip to exactly 0.75 p.u.
    // sits on the 0.75 stage level, and round-off of 1e-16 p.u. in the
    // source voltage decides whether that stage picks up
    CHECK(trip_time(relay, vstep(0.77, 5.0), 3.0)
          == doctest::Approx(1.1).epsilon(1e-6));
  }
}

TEST_CASE("IBR protection: over-voltage 1.1 < V <= 1.2 p.u. for 1 s")  // NOLINT
{
  const auto relay = fig2_curves() + R"(, "phase_jump_deg": 0)";
  CHECK(trip_time(relay, vstep(1.15, 0.8), 2.0) < 0.0);
  CHECK(trip_time(relay, vstep(1.15, 1.5), 2.0)
        == doctest::Approx(1.1).epsilon(1e-6));
  CHECK(trip_time(relay, vstep(1.25, 0.05), 1.0)
        == doctest::Approx(0.1).epsilon(1e-6));
}

TEST_CASE("IBR protection: phase jump 25 deg GFL, 30 deg GFM")  // NOLINT
{
  SUBCASE("GFL")
  {
    CHECK(trip_time(R"("forming": "gfl")", jump(20.0), 0.5) < 0.0);
    CHECK(trip_time(R"("forming": "gfl")", jump(28.0), 0.5)
          == doctest::Approx(0.1).epsilon(1e-6));
  }
  SUBCASE("GFM")
  {
    CHECK(trip_time(R"("forming": "gfm")", jump(28.0), 0.5) < 0.0);
    CHECK(trip_time(R"("forming": "gfm")", jump(35.0), 0.5)
          == doctest::Approx(0.1).epsilon(1e-6));
  }
  SUBCASE("explicit setting and disabled")
  {
    CHECK(trip_time(R"("phase_jump_deg": 10)", jump(15.0), 0.5)
          == doctest::Approx(0.1).epsilon(1e-6));
    CHECK(trip_time(R"("phase_jump_deg": 0, "uv_t": [5], "uv_v": [0.5])",
                    jump(60.0),
                    0.5)
          < 0.0);
  }
  SUBCASE("supervision: no trip while the voltage is collapsed")
  {
    // the jump happens at 0.4 p.u., below phase_jump_vmin = 0.5
    const std::string ev = R"({"uid": 1, "name": "dip", "time": 0.05,
       "type": "source_voltage", "bus": 1, "value": 0.4},
      {"uid": 2, "name": "ph", "time": 0.1, "type": "source_phase",
       "bus": 1, "value": 40}, {"uid": 3, "name": "back", "time": 0.3,
       "type": "source_voltage", "bus": 1, "value": 1.0})";
    CHECK(trip_time(R"("forming": "gfl")", ev, 0.6) < 0.0);
  }
}

TEST_CASE("IBR protection: input errors")  // NOLINT
{
  // the case validator rejects them before the relay builder
  CHECK(build_error(R"("uv_t": [0.1, 0.2], "uv_v": [0.5])")
            .find("uv_t has 2 points, uv_v has 1")
        != std::string::npos);
  CHECK(build_error(R"("forming": "vsm")").find("gfl | gfm")
        != std::string::npos);
  CHECK(build_error(R"("rocof_hz_s": -2)").find("rocof_hz_s: -2 must be in (0,")
        != std::string::npos);
  CHECK(build_error(R"("phase_jump_deg": 0)").find("no criterion")
        != std::string::npos);
}

TEST_CASE(
    "IBR ride-through: a voltage hovering at a curve level holds")  // NOLINT
{
  // No reset band for ride-through curves: the
  // condition root is held (Condition::hold, RootPolicy::held) with the
  // pickup state, so a restart off the hit inside the band masks it on
  // the condition's side.
  auto net = parse_network_case(k_net);
  auto d = parse_dynamic_system(R"({
  "gencls_array": [{"uid": 1, "name": "inf", "generator": 1, "h": 0.0,
     "xdp": 0.0001}],
  "regca_array": [{"uid": 1, "name": "rg2", "generator": 2,
     "mbase": 100, "lvplsw": 0, "tg": 0.02, "rrpwr": 10, "brkpt": 0.9,
     "zerox": 0.4, "lvpl1": 1.22, "volim": 1.2, "lvpnt1": 0.8,
     "lvpnt0": 0.4, "iolim": -1.3, "tfltr": 0.02, "khv": 0.7,
     "iqrmax": 99, "iqrmin": -99}],
  "ibr_protection_array": [{"uid": 1, "name": "rt", "generator": 2,
     "bus": 2, "uv_t": [0.5], "uv_v": [0.85], "phase_jump_deg": 0}]})");
  REQUIRE_MESSAGE(net.has_value(), error_of(net));
  REQUIRE_MESSAGE(d.has_value(), error_of(d));
  auto sim = Simulation::build(*net, *d);
  REQUIRE_MESSAGE(sim.has_value(), error_of(sim));
  auto& pb = (*sim)->problem();
  const RelayDae* rt = nullptr;
  for (const auto& dev : pb.devices()) {
    if (dev->model() == "ibr_protection") {
      rt = dynamic_cast<const RelayDae*>(dev.get());
    }
  }
  REQUIRE(rt != nullptr);
  REQUIRE(rt->stages().size() == 1);
  CHECK(rt->root_policy(0).kind == RootHold::hold);
  CHECK(rt->root_policy(1).kind == RootHold::no_hold);  // the timer
  std::vector<double> z((*sim)->initial_state().begin(),
                        (*sim)->initial_state().end());
  const auto ir = static_cast<std::size_t>((*sim)->var_index("B2.vr"));
  const auto ii = static_cast<std::size_t>((*sim)->var_index("B2.vi"));
  const auto place = [&](double x)
  {
    const double m0 = std::hypot(z[ir], z[ii]);
    z[ir] *= (0.85 + x) / m0;
    z[ii] *= (0.85 + x) / m0;
  };
  const auto picked = [&] { return rt->stages()[0].holds[0] != 0; };
  const int k = gtopt::stab::test::global_root(pb, rt, 0);
  // the relay's own dead band in update_modes is 1e-4 x scale: the
  // crossing and the exit go past it
  gtopt::stab::test::check_hover_holds({
      .pb = &pb,
      .z = &z,
      .root = k,
      .place = place,
      .in_mode = picked,
      .enter = -2e-4,
      .exit = 2e-4,  // past the relay's own 1e-4 dead band
  });
  // a restart off the hit with |V| back above the level by 0.1·mode_hold while
  // the condition holds: the hold masks it on the condition's side (−);
  // without it the restart's own sign (+) is the reference
  place(-2e-4);
  (void)pb.update_modes(0.0, z);
  REQUIRE(picked());
  place(1e-8);
  std::vector<double> g(static_cast<std::size_t>(pb.num_roots()));
  const auto i = static_cast<std::size_t>(k);
  for (const bool hold : {true, false}) {
    CAPTURE(hold);
    pb.roots(0.0, z, g);
    RootRearm ra;
    ra.arm(pb, 1e-7, 0.0, g, hold);
    CHECK((hold ? ra.offsets()[i] < 0.0 : ra.offsets()[i] > 0.0));
  }
}
