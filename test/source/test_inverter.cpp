// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * WECC REGC_A converter interface (`inverter_dae.hpp`): Jacobian vs
 * finite differences in every mode, rotation equivariance, flat start,
 * and the published block behaviour on a converter behind a line from
 * an infinite bus: LVPL + low-voltage active current management in a
 * fault, the Rrpwr recovery ramp after it, the high-voltage reactive
 * current management above Volim.
 */
#include <algorithm>
#include <array>
#include <cmath>
#include <format>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt_stability/models/inverter_dae.hpp>
#include <gtopt_stability/validate_case.hpp>

#include "error_of.hpp"
#include "root_hover.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::fd_jacobian_mismatches;
using gtopt::stab::test::rotation_check;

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

/// WECC default REGC_A data (EPRI 3002006525 Table 2-1).
std::string regca(double khv = 0.7, int lvplsw = 1)
{
  return std::format(
      R"({{"uid": 1, "name": "rg2", "generator": 2, "mbase": 100,
     "lvplsw": {}, "tg": 0.02, "rrpwr": 10, "brkpt": 0.9, "zerox": 0.4,
     "lvpl1": 1.22, "volim": 1.2, "lvpnt1": 0.8, "lvpnt0": 0.4,
     "iolim": -1.3, "tfltr": 0.02, "khv": {}, "iqrmax": 99,
     "iqrmin": -99}})",
      lvplsw,
      khv);
}

/// Infinite bus at B1 (GENCLS H = 0) and the converter at B2.
std::string dyn_infinite(const std::string& reg, const std::string& events)
{
  return R"({"gencls_array": [{"uid": 1, "name": "inf", "generator": 1,
     "h": 0.0, "xdp": 0.0001}], "regca_array": [)"
      + reg + "], \"event_array\": [" + events + "]}";
}

/// A GENROU at B1 instead (no anchor: the rotation must be neutral).
std::string dyn_machine(const std::string& reg)
{
  return R"({"genrou_array": [
    {"uid": 1, "name": "r1", "generator": 1, "mbase": 200, "td0p": 8.0,
     "td0pp": 0.03, "tq0p": 0.4, "tq0pp": 0.05, "h": 5.0, "d": 0.0,
     "xd": 1.8, "xq": 1.7, "xdp": 0.3, "xqp": 0.55, "xdpp": 0.25,
     "xl": 0.2, "ra": 0.003}], "regca_array": [)"
      + reg + "]}";
}

std::unique_ptr<Simulation> build(const std::string& dyn_text,
                                  double v_set = 1.01)
{
  auto net = parse_network_case(k_net);
  auto dyn = parse_dynamic_system(dyn_text);
  REQUIRE_MESSAGE(net.has_value(), gtopt::stab::test::error_of(net));
  net->generator_array.back().v_set = v_set;
  REQUIRE_MESSAGE(dyn.has_value(), gtopt::stab::test::error_of(dyn));
  auto sim = Simulation::build(*net, *dyn);
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  return std::move(*sim);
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

void check_fd_here(Simulation& sim, std::vector<double> z)
{
  auto& pb = sim.problem();
  (void)pb.update_modes(0.0, z);
  std::vector<std::string> msgs;
  const int bad = fd_jacobian_mismatches(pb, z, 0.0, &msgs);
  for (const auto& m : msgs) {
    MESSAGE(m);
  }
  CHECK(bad == 0);
}

/// Scale the B2 phasor (the converter bus) to magnitude `m`.
void set_vmag(Simulation& sim, std::vector<double>& z, double m)
{
  const auto ir = static_cast<std::size_t>(sim.var_index("B2.vr"));
  const auto ii = static_cast<std::size_t>(sim.var_index("B2.vi"));
  const double m0 = std::hypot(z[ir], z[ii]);
  z[ir] *= m / m0;
  z[ii] *= m / m0;
}

void set(Simulation& sim, std::vector<double>& z, const char* var, double v)
{
  const int i = sim.var_index(var);
  REQUIRE(i >= 0);
  z[static_cast<std::size_t>(i)] = v;
}

}  // namespace

TEST_CASE("REGC_A: steady state, schema, validation")  // NOLINT
{
  auto sim = build(dyn_infinite(regca(), ""));
  CHECK(sim->init_residual() < 1e-10);
  const auto& pb = sim->problem();
  std::vector<double> zdot(static_cast<std::size_t>(pb.size()));
  pb.derivatives(0.0, sim->initial_state(), zdot);
  CHECK(std::ranges::max(zdot, {}, [](double x) { return std::abs(x); })
        == doctest::Approx(0.0).epsilon(1e-12));
  auto& rg = converter(*sim);
  const auto z0 = sim->initial_state();
  // P = 80 MW, Q from the load flow, on mbase 100
  CHECK(rg.pe(z0) == doctest::Approx(0.8).epsilon(1e-9));
  CHECK(rg.ipcmd0() == doctest::Approx(0.8 / rg.terminal_voltage(z0)));
  CHECK(rg.mode(RegcaDae::k_vf_brkpt));
  CHECK_FALSE(rg.mode(RegcaDae::k_ip_lim));
  CHECK_FALSE(rg.mode(RegcaDae::k_v_volim));

  SUBCASE("validate_case")
  {
    auto net = parse_network_case(k_net);
    auto ok = parse_dynamic_system(dyn_infinite(regca(), ""));
    REQUIRE((net && ok));
    CHECK(validate_case(*net, *ok).ok());
    auto bad = parse_dynamic_system(dyn_infinite(
        R"({"uid": 1, "name": "rg2", "generator": 2, "lvplsw": 2,
            "tg": 0, "rrpwr": 10, "brkpt": 0.3, "zerox": 0.4,
            "lvpl1": 1.22, "volim": 1.2, "lvpnt1": 0.4, "lvpnt0": 0.4,
            "iolim": 0.1, "tfltr": 0.02, "khv": 0.7, "iqrmax": -1,
            "iqrmin": 1, "accel": 0.7})",
        ""));
    REQUIRE(bad.has_value());
    const auto r = validate_case(*net, *bad);
    CHECK_FALSE(r.ok());
    CHECK(count_rule(r, "enum.lvplsw") == 1);
    CHECK(count_rule(r, "range.order")
          == 2);  // brkpt <= zerox, lvpnt1 <= lvpnt0
    CHECK(count_rule(r, "range.bounds") == 1);  // iqrmin > iqrmax
    CHECK(count_rule(r, "ignored.accel") == 1);
    CHECK(count_rule(r, "range.sign") == 1);  // iolim > 0
    // an exciter on a converter is rejected
    auto exc = parse_dynamic_system(R"({"gencls_array": [{"uid": 1,
        "name": "inf", "generator": 1, "h": 0.0, "xdp": 0.0001}],
        "regca_array": [)" + regca() + R"(],
        "sexs_array": [{"uid": 1, "name": "e2", "generator": 2,
        "ta_tb": 0.2, "tb": 10, "k": 100, "te": 0.1, "emin": -3,
        "emax": 4}]})");
    REQUIRE(exc.has_value());
    CHECK(count_rule(validate_case(*net, *exc), "ref.dynamic_machine") == 1);
  }
}

TEST_CASE("REGC_A: Jacobian vs finite differences in every mode")  // NOLINT
{
  auto sim = build(dyn_infinite(regca(), ""));
  auto& rg = converter(*sim);
  const std::vector<double> z0(sim->initial_state().begin(),
                               sim->initial_state().end());
  using R = RegcaDae;

  SUBCASE("nominal")
  {
    check_fd_here(*sim, z0);
  }
  SUBCASE("Ip at the LVPL limit (linear region), LVACM linear")
  {
    auto z = z0;
    set_vmag(*sim, z, 0.62);
    set(*sim, z, "PV2.vf", 0.6);  // LVPL = 1.22·0.2/0.5 = 0.488, rising
    set(*sim, z, "PV2.ip", 0.488);
    (void)sim->problem().update_modes(0.0, z);
    CHECK(rg.mode(R::k_vf_zerox));
    CHECK_FALSE(rg.mode(R::k_vf_brkpt));
    CHECK(rg.mode(R::k_ip_lim));
    CHECK_FALSE(rg.mode(R::k_ip_rate));
    CHECK(rg.mode(R::k_v_lvpnt0));
    CHECK_FALSE(rg.mode(R::k_v_lvpnt1));
    check_fd_here(*sim, z);
    // below the limit, (Ipcmd − Ip)/Tg = 17 p.u./s: at the Rrpwr rate
    set(*sim, z, "PV2.ip", 0.45);
    (void)sim->problem().update_modes(0.0, z);
    CHECK_FALSE(rg.mode(R::k_ip_lim));
    CHECK(rg.mode(R::k_ip_rate));
    check_fd_here(*sim, z);
  }
  SUBCASE("Ip above the LVPL limit: the modes are read, Ip is not reset")
  {
    auto z = z0;
    set_vmag(*sim, z, 0.62);
    set(*sim, z, "PV2.vf", 0.6);  // LVPL = 0.488
    set(*sim, z, "PV2.ip", 0.6);  // above it, Ipcmd higher still
    const auto before = z;
    (void)sim->problem().update_modes(0.0, z);
    CHECK(rg.mode(R::k_ip_lim));
    CHECK_FALSE(rg.mode(R::k_ip_rate));
    CHECK(z == before);
    // the root of the LVPL region does reset it (non-windup)
    CHECK(rg.on_root(R::k_vf_brkpt, 0.0, z));  // now above Brkpt: no limit
    CHECK_FALSE(rg.mode(R::k_ip_lim));
    CHECK(z == before);
    CHECK(rg.on_root(R::k_vf_brkpt, 0.0, z));  // back in the linear region
    CHECK(rg.mode(R::k_ip_lim));
    CHECK(z[static_cast<std::size_t>(sim->var_index("PV2.ip"))]
          == doctest::Approx(0.488));
  }
  SUBCASE("Ip at its rate limit")
  {
    auto z = z0;
    set(*sim, z, "PV2.ip", 0.1);
    (void)sim->problem().update_modes(0.0, z);
    CHECK(rg.mode(R::k_ip_rate));
    check_fd_here(*sim, z);
  }
  SUBCASE("below Zerox: LVPL = 0, no active current")
  {
    auto z = z0;
    set_vmag(*sim, z, 0.3);
    set(*sim, z, "PV2.vf", 0.3);
    (void)sim->problem().update_modes(0.0, z);
    CHECK_FALSE(rg.mode(R::k_vf_zerox));
    CHECK(rg.mode(R::k_ip_lim));
    CHECK_FALSE(rg.mode(R::k_v_lvpnt0));
    CHECK(rg.ip_out(z) == 0.0);
    check_fd_here(*sim, z);
  }
  SUBCASE("HV management and the Iolim clamp")
  {
    auto z = z0;
    set_vmag(*sim, z, 1.3);
    (void)sim->problem().update_modes(0.0, z);
    CHECK(rg.mode(R::k_v_volim));
    CHECK_FALSE(rg.mode(R::k_iolim));
    check_fd_here(*sim, z);
    set(*sim, z, "PV2.iq", -1.5);
    set(*sim, z, "PV2.ip", 0.8);
    (void)sim->problem().update_modes(0.0, z);
    CHECK(rg.mode(R::k_iolim));
    CHECK(rg.iq_out(z) == doctest::Approx(-1.3));
    check_fd_here(*sim, z);
  }
  SUBCASE("Iq rate limits: up if Qgen0 > 0, down if Qgen0 < 0")
  {
    for (const double v_set : {1.01, 0.96}) {
      CAPTURE(v_set);
      auto s = build(dyn_infinite(regca(), ""), v_set);
      const auto& conv = converter(*s);
      std::vector<double> z(s->initial_state().begin(),
                            s->initial_state().end());
      const bool injects = v_set > 1.0;
      REQUIRE((conv.qe(z) > 0.0) == injects);
      const double iq = z[static_cast<std::size_t>(s->var_index("PV2.iq"))];
      set(*s, z, "PV2.iq", iq - 3.0);  // wants to rise at 150 p.u./s
      (void)s->problem().update_modes(0.0, z);
      CHECK(conv.mode(R::k_iq_rate_max) == injects);
      CHECK_FALSE(conv.mode(R::k_iq_rate_min));
      check_fd_here(*s, z);
      set(*s, z, "PV2.iq", iq + 3.0);  // and to fall
      (void)s->problem().update_modes(0.0, z);
      CHECK_FALSE(conv.mode(R::k_iq_rate_max));
      CHECK(conv.mode(R::k_iq_rate_min) == !injects);
      check_fd_here(*s, z);
    }
  }
  SUBCASE("LVPL off (Lvplsw = 0)")
  {
    auto off = build(dyn_infinite(regca(0.7, 0), ""));
    auto z = std::vector<double>(off->initial_state().begin(),
                                 off->initial_state().end());
    set_vmag(*off, z, 0.6);
    set(*off, z, "PV2.vf", 0.6);
    (void)off->problem().update_modes(0.0, z);
    CHECK_FALSE(converter(*off).mode(R::k_ip_lim));
    check_fd_here(*off, z);
  }
}

TEST_CASE("REGC_A: common rotation is neutral, flat start")  // NOLINT
{
  auto sim = build(dyn_machine(regca()));
  CHECK(sim->init_residual() < 1e-10);
  const auto& pb = sim->problem();
  const auto rc = rotation_check(pb, sim->initial_state(), 0.0, 0.7);
  CHECK(rc.r_norm > 0.5);
  CHECK(rc.phi_change < 1e-10);
  CHECK(rc.jr < 1e-7);
  std::vector<double> z(sim->initial_state().begin(),
                        sim->initial_state().end());
  set_vmag(*sim, z, 0.6);
  set(*sim, z, "PV2.vf", 0.6);
  (void)sim->problem().update_modes(0.0, z);
  const auto rc2 = rotation_check(pb, z, 0.0, -1.2);
  CHECK(rc2.phi_change < 1e-10);
  CHECK(rc2.jr < 1e-7);

  SimulationOptions opts;
  opts.t_end = 5.0;
  opts.output_dt = 0.5;
  Trajectory traj;
  auto rep = sim->run(opts, traj);
  REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
  double drift = 0.0;
  for (const auto& zs : traj.z) {
    for (std::size_t i = 0; i < zs.size(); ++i) {
      drift = std::max(drift, std::abs(zs[i] - traj.z.front()[i]));
    }
  }
  CHECK(drift < 1e-8);
}

TEST_CASE("REGC_A: fault, LVPL and the Rrpwr recovery ramp")  // NOLINT
{
  // |V2| ~ 0.3 in the fault: below Zerox and Lvpnt0
  auto sim = build(dyn_infinite(
      regca(),
      R"({"uid": 1, "name": "f", "time": 0.5, "type": "bus_fault", "bus": 2,
          "g": 30.0},
         {"uid": 2, "name": "c", "time": 0.65, "type": "clear_fault",
          "bus": 2})"));
  SimulationOptions opts;
  opts.t_end = 1.5;
  opts.output_dt = 0.002;
  opts.dae.h_max = 0.002;
  Trajectory traj;
  auto rep = sim->run(opts, traj);
  REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
  const int c_ip = traj.column("PV2.ip");
  const int c_vf = traj.column("PV2.vf");
  REQUIRE((c_ip >= 0 && c_vf >= 0));
  const auto v2 = traj.vmag("B2");
  const double ip0 = traj.at(c_ip, 0.4);
  CHECK(ip0 == doctest::Approx(0.8 / v2.front()).epsilon(1e-6));
  // in the fault: |V| < Zerox, the filtered voltage follows, LVPL = 0 and
  // Ip decays with Tg towards 0
  const auto k_f = static_cast<std::size_t>(std::lround(0.6 / 0.002));
  CHECK(v2[k_f] < 0.4);
  CHECK(traj.at(c_vf, 0.6) < 0.4);
  CHECK(traj.at(c_ip, 0.64) < 0.02 * ip0);
  // after clearing: Ip rises at Rrpwr = 10 p.u./s (Tg·Rrpwr << the step)
  double t_lo = -1.0;
  double t_hi = -1.0;
  for (std::size_t k = 0; k < traj.t.size(); ++k) {
    const double t = traj.t[k];
    const double ip = traj.z[k][static_cast<std::size_t>(c_ip)];
    if (t > 0.65 && t_lo < 0.0 && ip >= 0.2) {
      t_lo = t;
    }
    if (t > 0.65 && t_hi < 0.0 && ip >= 0.6) {
      t_hi = t;
    }
  }
  REQUIRE((t_lo > 0.0 && t_hi > t_lo));
  const double slope =
      (traj.at(c_ip, t_hi) - traj.at(c_ip, t_lo)) / (t_hi - t_lo);
  CHECK(slope == doctest::Approx(10.0).epsilon(0.03));
  // and settles back to the pre-fault point
  CHECK(traj.at(c_ip, 1.5) == doctest::Approx(ip0).epsilon(1e-4));
  CHECK(v2.back() == doctest::Approx(v2.front()).epsilon(1e-5));
}

TEST_CASE("REGC_A: high-voltage reactive current management")  // NOLINT
{
  // a capacitive step lifts |V2| above Volim = 1.2: with Khv the
  // converter absorbs Khv·(V − Volim) of reactive current and the
  // voltage settles lower than without it
  const std::string step =
      R"({"uid": 1, "name": "cap", "time": 0.2, "type": "load_step",
          "bus": 2, "g": 0.0, "b": 2.5})";
  std::array<double, 2> v_end {};
  for (int with = 0; with < 2; ++with) {
    auto sim = build(dyn_infinite(regca(with != 0 ? 0.7 : 0.0), step));
    SimulationOptions opts;
    opts.t_end = 1.0;
    opts.output_dt = 0.01;
    Trajectory traj;
    auto rep = sim->run(opts, traj);
    REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
    v_end[static_cast<std::size_t>(with)] = traj.vmag("B2").back();
    auto& rg = converter(*sim);
    const auto& z = traj.z.back();
    const double iq = z[static_cast<std::size_t>(traj.column("PV2.iq"))];
    CHECK(v_end[static_cast<std::size_t>(with)] > 1.2);
    // steady state: Iq back at the command, the output reduced by Khv
    CHECK(iq == doctest::Approx(rg.iqcmd0()).epsilon(1e-6));
    const double khv = with != 0 ? 0.7 : 0.0;
    CHECK(rg.iq_out(z)
          == doctest::Approx(
                 iq - (khv * (v_end[static_cast<std::size_t>(with)] - 1.2)))
                 .epsilon(1e-9));
    CHECK(rg.qe(z)
          == doctest::Approx(v_end[static_cast<std::size_t>(with)]
                             * rg.iq_out(z)));
  }
  CHECK(v_end[1] < v_end[0] - 0.01);
}

TEST_CASE("REGC_A: rate_convention andes limits Tg*dIp/dt")  // NOLINT
{
  // rrpwr = 0.2 with the ANDES convention is the WECC 10 p.u./s ramp
  // (0.2 / Tg); per record, or as the case default under options
  auto reg = regca();
  const auto pos = reg.find("\"rrpwr\": 10");
  REQUIRE(pos != std::string::npos);
  reg.replace(pos, std::string_view {"\"rrpwr\": 10"}.size(), "\"rrpwr\": 0.2");
  const std::string events =
      R"({"uid": 1, "name": "f", "time": 0.5, "type": "bus_fault", "bus": 2,
          "g": 30.0},
         {"uid": 2, "name": "c", "time": 0.65, "type": "clear_fault",
          "bus": 2})";
  const auto rec_andes =
      reg.substr(0, reg.size() - 1) + R"(, "rate_convention": "andes"})";
  auto opt_andes = dyn_infinite(reg, events);
  opt_andes.insert(1, R"("options": {"converter_rate_convention": "andes"}, )");
  for (const auto& dyn : {dyn_infinite(rec_andes, events), opt_andes}) {
    auto sim = build(dyn);
    SimulationOptions opts;
    opts.t_end = 1.5;
    opts.output_dt = 0.002;
    opts.dae.h_max = 0.002;
    Trajectory traj;
    auto rep = sim->run(opts, traj);
    REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
    const auto ip = traj.series("PV2.ip");
    // steepest recovery slope after the clearing
    double slope = 0.0;
    for (std::size_t k = 1; k < ip.size(); ++k) {
      if (traj.t[k] > 0.66) {
        slope =
            std::max(slope, (ip[k] - ip[k - 1]) / (traj.t[k] - traj.t[k - 1]));
      }
    }
    CHECK(slope == doctest::Approx(10.0).epsilon(0.03));
  }
  // an unknown convention: build error and validate_case error
  auto bad = reg.substr(0, reg.size() - 1) + R"(, "rate_convention": "x"})";
  auto net = parse_network_case(k_net);
  auto c = parse_dynamic_system(dyn_infinite(bad, ""));
  REQUIRE((net && c));
  CHECK(count_rule(validate_case(*net, *c), "enum.rate_convention") == 1);
  CHECK_FALSE(Simulation::build(*net, *c).has_value());
  auto o = parse_dynamic_system(R"({"options": {"converter_rate_convention":
      "x"}, )" + dyn_infinite(reg, "").substr(1));
  REQUIRE(o);
  CHECK(count_rule(validate_case(*net, *o), "enum.converter_rate_convention")
        == 1);
}

TEST_CASE("REGC_A: a threshold hovered at switches once")  // NOLINT
{
  // the ride-through thresholds of the converter (Lvpnt1, Volim on the
  // terminal |V|, Brkpt on the filtered Vf) at threshold
  // ± {0.1, 0.5, 0.9}·mode_hold for 200 points: RootPolicy::held, one
  // mode change, the mask held
  using R = RegcaDae;
  using gtopt::stab::test::global_root;
  struct Spec
  {
    const char* what;
    R::Root root;
    double threshold;
    bool active_entered;  ///< entering = the mode turns on
    bool vf;  ///< the quantity is PV2.vf (else the B2 |V|)
  };
  constexpr std::array specs {
      Spec {.what = "lvpnt1",
            .root = R::k_v_lvpnt1,
            .threshold = 0.8,
            .active_entered = false,
            .vf = false},
      Spec {.what = "lvpnt0",
            .root = R::k_v_lvpnt0,
            .threshold = 0.4,
            .active_entered = false,
            .vf = false},
      Spec {.what = "volim",
            .root = R::k_v_volim,
            .threshold = 1.2,
            .active_entered = true,
            .vf = false},
      Spec {.what = "brkpt",
            .root = R::k_vf_brkpt,
            .threshold = 0.9,
            .active_entered = false,
            .vf = true},
      Spec {.what = "zerox",
            .root = R::k_vf_zerox,
            .threshold = 0.4,
            .active_entered = false,
            .vf = true},
  };
  for (const auto& sp : specs) {
    CAPTURE(sp.what);
    auto sim = build(dyn_infinite(regca(), ""));
    auto& rg = converter(*sim);
    auto& pb = sim->problem();
    std::vector<double> z(sim->initial_state().begin(),
                          sim->initial_state().end());
    CHECK(rg.root_policy(sp.root).declared());
    gtopt::stab::test::Hover h {
        .pb = &pb,
        .z = &z,
        .root = global_root(pb, &rg, sp.root),
        .place =
            [&](double x)
        {
          if (sp.vf) {
            set(*sim, z, "PV2.vf", sp.threshold + x);
          } else {
            set_vmag(*sim, z, sp.threshold + x);
          }
        },
        .in_mode = [&] { return rg.mode(sp.root) == sp.active_entered; },
        .enter = sp.active_entered ? 1e-6 : -1e-6,
    };
    gtopt::stab::test::check_hover_holds(h);
    // without the hold the same hovering re-derives the mode every point
    CHECK(gtopt::stab::test::hover_toggles_without_hold(h) >= 19);
  }
  // the Ip limit and rate are redefined at each switch: not held
  auto sim = build(dyn_infinite(regca(), ""));
  auto& rg = converter(*sim);
  CHECK(rg.root_policy(R::k_ip_lim).kind == RootHold::no_hold);
  CHECK(rg.root_policy(R::k_ip_rate).kind == RootHold::no_hold);
  CHECK(rg.root_hold_sign(R::k_ip_lim) == 0);
  CHECK(rg.root_hold_sign(R::k_ip_rate) == 0);
}
