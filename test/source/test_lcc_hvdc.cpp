// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * Two-terminal LCC-HVDC quasi-steady-state model (`lcc_hvdc_dae.hpp`):
 * the load-flow operating point against the textbook converter
 * equations (Kundur ch. 10), validation, Jacobian vs finite differences,
 * the current-margin takeover by the inverter when the rectifier AC
 * voltage sags, VDCOL in a DC-voltage depression, a commutation failure
 * on an inverter AC fault, and blocking.
 */
#include <algorithm>
#include <cmath>
#include <format>
#include <memory>
#include <numbers>
#include <print>
#include <span>
#include <stdexcept>
#include <string>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt_stability/models/lcc_hvdc_dae.hpp>
#include <gtopt_stability/validate_case.hpp>

#include "error_of.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::fd_jacobian_mismatches;

namespace
{

/// B1 slack - L12 - B2 (rectifier, 500 MW taken), B4 slack - L34 - B3
/// (inverter, 490 MW delivered); both converters absorb 0.55 P of Q,
/// partly from their filters (the load-flow Q is the net).
const char* const k_lcc_net = R"({
  "options": {"s_base": 100, "f_base": 50},
  "bus_array": [
    {"uid": 1, "name": "B1", "type": "slack"},
    {"uid": 2, "name": "B2", "type": "pq"},
    {"uid": 3, "name": "B3", "type": "pq"},
    {"uid": 4, "name": "B4", "type": "slack"}],
  "line_array": [
    {"uid": 1, "name": "L12", "bus_a": 1, "bus_b": 2, "r": 0.001,
     "x": 0.02},
    {"uid": 2, "name": "L34", "bus_a": 4, "bus_b": 3, "r": 0.001,
     "x": 0.02}],
  "generator_array": [
    {"uid": 1, "name": "G1", "bus": 1, "pgen": 500, "v_set": 1.02},
    {"uid": 2, "name": "CR", "bus": 2, "pgen": -500, "qgen": 0},
    {"uid": 3, "name": "CI", "bus": 3, "pgen": 490, "qgen": 0},
    {"uid": 4, "name": "G4", "bus": 4, "pgen": -490, "v_set": 1.02}]
})";

std::string lcc_rec(const std::string& extra = "")
{
  return R"({"uid": 1, "name": "lcc", "generator_r": 2, "generator_i": 3,
     "sbase": 500, "l_dc": 0.05, "vd0_r": 1.3, "vd0_i": 1.3,
     "dx_r": 0.1, "dx_i": 0.1, "kp_r": 1.5, "ki_r": 20, "kp_i": 1.5,
     "ki_i": 20, "t_idm": 0.005, "t_vdm": 0.01)"
      + extra + "}";
}

std::string dyn_lcc(const std::string& rec, const std::string& events = "")
{
  return R"({"gencls_array": [
    {"uid": 1, "name": "inf1", "generator": 1, "h": 0.0, "xdp": 0.0001},
    {"uid": 4, "name": "inf4", "generator": 4, "h": 0.0, "xdp": 0.0001}],
    "lcc_hvdc_array": [)"
      + rec + "], \"event_array\": [" + events + "]}";
}

std::unique_ptr<Simulation> build_lcc(const std::string& dyn_text)
{
  auto net = parse_network_case(k_lcc_net);
  auto dyn = parse_dynamic_system(dyn_text);
  REQUIRE_MESSAGE(net.has_value(), gtopt::stab::test::error_of(net));
  REQUIRE_MESSAGE(dyn.has_value(), gtopt::stab::test::error_of(dyn));
  auto sim = Simulation::build(*net, *dyn);
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  return std::move(*sim);
}

LccHvdcDae& lcc_device(Simulation& sim)
{
  for (const auto& d : sim.problem().devices()) {
    if (auto* r = dynamic_cast<LccHvdcDae*>(d.get())) {
      return *r;
    }
  }
  FAIL("no lcc_hvdc device");
  throw std::logic_error("unreachable");
}

double zval(const Simulation& sim,
            std::span<const double> z,
            const std::string& name)
{
  const int i = sim.var_index(name);
  REQUIRE_MESSAGE(i >= 0, name);
  return z[static_cast<std::size_t>(i)];
}

double bus_vmag(const Simulation& sim,
                std::span<const double> z,
                const std::string& bus)
{
  return std::hypot(zval(sim, z, bus + ".vr"), zval(sim, z, bus + ".vi"));
}

struct LccRun
{
  std::unique_ptr<Simulation> sim;
  Trajectory traj;
};

LccRun run_lcc(const std::string& dyn_text, double t_end, double dt = 0.001)
{
  LccRun r {.sim = build_lcc(dyn_text), .traj = {}};
  SimulationOptions opts;
  opts.t_end = t_end;
  opts.output_dt = dt;
  opts.dae.h_max = 0.001;
  auto rep = r.sim->run(opts, r.traj);
  REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
  return r;
}

double at(const LccRun& r, const std::string& col, double t)
{
  const int c = r.traj.column(col);
  REQUIRE_MESSAGE(c >= 0, col);
  return r.traj.at(c, t);
}

}  // namespace

TEST_CASE("LCC-HVDC: operating point vs the converter equations")  // NOLINT
{
  auto sim = build_lcc(dyn_lcc(lcc_rec()));
  CHECK(sim->init_residual() < 1e-9);
  const auto& pb = sim->problem();
  std::vector<double> zdot(static_cast<std::size_t>(pb.size()));
  pb.derivatives(0.0, sim->initial_state(), zdot);
  CHECK(std::ranges::max(zdot, {}, [](double x) { return std::abs(x); })
        == doctest::Approx(0.0).epsilon(1e-9));
  const auto z = sim->initial_state();
  auto& dev = lcc_device(*sim);
  const double ui = bus_vmag(*sim, z, "B3");
  const double ur = bus_vmag(*sim, z, "B2");
  // inverter at γ_min = 17°: V_di = 1.3 U_i cos 17° − 0.1 I_d, P = 0.98
  const double cg = std::cos(17.0 * std::numbers::pi / 180.0);
  const double a = 1.3 * ui * cg;
  const double id = (a - std::sqrt((a * a) - (4.0 * 0.1 * 0.98))) / 0.2;
  CHECK(zval(*sim, z, "lcc.id") == doctest::Approx(id).epsilon(1e-9));
  CHECK(zval(*sim, z, "lcc.vdi")
        == doctest::Approx(a - (0.1 * id)).epsilon(1e-9));
  CHECK(zval(*sim, z, "lcc.vdr") == doctest::Approx(1.0 / id).epsilon(1e-9));
  CHECK(dev.r_dc()
        == doctest::Approx(((1.0 / id) - (a - (0.1 * id))) / id).epsilon(1e-9));
  // rectifier: cos α = (V_dr + dx I_d) / (vd0 U_r), between 5° and 150°
  const double ca = ((1.0 / id) + (0.1 * id)) / (1.3 * ur);
  CHECK(zval(*sim, z, "lcc.cos_alpha") == doctest::Approx(ca).epsilon(1e-9));
  const double alpha = std::acos(ca) * 180.0 / std::numbers::pi;
  MESSAGE(std::format(
      "I_d {:.4f}, alpha {:.2f} deg, r_dc {:.5f} p.u.", id, alpha, dev.r_dc()));
  CHECK(alpha > 5.0);
  CHECK(alpha < 40.0);
  // Q of the converter: √((vd0 U I)² − P²); the filters close the load
  // flow's Q = 0
  const double s_r = 1.3 * ur * id;
  const double qr = std::sqrt((s_r * s_r) - 1.0);
  CHECK(dev.filters()[0] * ur * ur == doctest::Approx(qr).epsilon(1e-6));
  CHECK(zval(*sim, z, "lcc.r.q") == doctest::Approx(0.0).epsilon(1e-9));
  CHECK(dev.site_mode(LccHvdcDae::s_cg) == -1);  // inverter at γ_min
  CHECK(dev.site_mode(LccHvdcDae::s_ca) == 0);

  SUBCASE("validate_case")
  {
    auto net = parse_network_case(k_lcc_net);
    auto ok = parse_dynamic_system(dyn_lcc(lcc_rec()));
    REQUIRE((net && ok));
    CHECK(validate_case(*net, *ok).ok());
    auto bad = parse_dynamic_system(dyn_lcc(
        R"({"uid": 1, "name": "lcc", "generator_r": 2, "generator_i": 2,
            "l_dc": 0, "kp_r": 0, "ki_r": 0, "kp_i": 1, "ki_i": 1,
            "mode": "x"})"));
    REQUIRE(bad.has_value());
    const auto r = validate_case(*net, *bad);
    CHECK_FALSE(r.ok());
    CHECK(count_rule(r, "ref.generator") == 1);
    CHECK(count_rule(r, "range.positive") >= 1);  // l_dc
    CHECK(count_rule(r, "enum.choice") == 1);
    CHECK(count_rule(r, "range.nonzero") == 1);  // rectifier gains
  }
  SUBCASE("a weak inverter tap is refused at build")
  {
    auto net = parse_network_case(k_lcc_net);
    auto dyn = parse_dynamic_system(dyn_lcc(lcc_rec(R"(, "vd0_r": 0.9)")));
    REQUIRE((net && dyn));
    auto s = Simulation::build(*net, *dyn);
    REQUIRE_FALSE(s.has_value());
    CHECK(s.error().find("alpha") != std::string::npos);
  }
}

TEST_CASE("LCC-HVDC: Jacobian vs finite differences")  // NOLINT
{
  auto sim = build_lcc(dyn_lcc(lcc_rec()));
  std::vector<double> z(sim->initial_state().begin(),
                        sim->initial_state().end());
  auto& pb = sim->problem();
  const auto fd = [&](const std::vector<double>& zz)
  {
    (void)pb.update_modes(0.0, zz);
    std::vector<std::string> msgs;
    const int bad = fd_jacobian_mismatches(pb, zz, 0.0, &msgs);
    for (const auto& m : msgs) {
      MESSAGE(m);
    }
    return bad;
  };
  CHECK(fd(z) == 0);
  // inverter in current control, rectifier at α_min, VDCOL active
  z[static_cast<std::size_t>(sim->var_index("lcc.xi"))] = 0.2;
  z[static_cast<std::size_t>(sim->var_index("lcc.xr"))] = 2.0;
  z[static_cast<std::size_t>(sim->var_index("lcc.vdm"))] = 0.6;
  CHECK(fd(z) == 0);
  auto& dev = lcc_device(*sim);
  CHECK(dev.site_mode(LccHvdcDae::s_cg) == 0);
  CHECK(dev.site_mode(LccHvdcDae::s_ca) == 1);
  CHECK(dev.site_mode(LccHvdcDae::s_vdcol) == 0);
}

TEST_CASE(
    "LCC-HVDC: rectifier AC sag, the inverter takes the current")  // NOLINT
{
  // the rectifier AC voltage drops 25 %: α hits α_min, the DC current
  // falls to the order less the margin, held by the inverter (γ > γ_min)
  const auto r = run_lcc(
      dyn_lcc(lcc_rec(),
              R"({"uid": 1, "name": "f", "time": 0.1, "type": "bus_fault",
          "bus": 2, "x": 0.06},
         {"uid": 2, "name": "c", "time": 0.6, "type": "clear_fault",
          "bus": 2})"),
      1.5);
  auto& dev = lcc_device(*r.sim);
  const double i0 = at(r, "lcc.id", 0.0);
  const double io = at(r, "lcc.io", 0.55);
  const double id = at(r, "lcc.id", 0.55);
  const double cg = at(r, "lcc.cos_gamma", 0.55);
  MESSAGE(std::format(
      "I_d {:.4f} -> {:.4f} (order {:.4f}), cos gamma {:.4f}", i0, id, io, cg));
  CHECK(id == doctest::Approx(io - 0.1).epsilon(2e-3));
  CHECK(cg < std::cos(17.0 * std::numbers::pi / 180.0) - 1e-3);
  // recovered after the clearing
  CHECK(at(r, "lcc.id", 1.5) == doctest::Approx(i0).epsilon(2e-3));
  CHECK(dev.site_mode(LccHvdcDae::s_cg) == -1);
}

TEST_CASE("LCC-HVDC: inverter fault, commutation failure and VDCOL")  // NOLINT
{
  const auto r = run_lcc(
      dyn_lcc(lcc_rec(R"(, "u_cf": 0.85, "t_cf": 0.05)"),
              R"({"uid": 1, "name": "f", "time": 0.1, "type": "bus_fault",
          "bus": 3, "x": 0.01},
         {"uid": 2, "name": "c", "time": 0.2, "type": "clear_fault",
          "bus": 3})"),
      1.5);
  double pi_min = 1e9;
  double vdm_min = 1e9;
  double io_min = 1e9;
  for (int k = 100; k <= 200; ++k) {
    const double t = k * 1e-3;
    pi_min = std::min(pi_min, std::abs(at(r, "lcc.i.p", t)));
    vdm_min = std::min(vdm_min, at(r, "lcc.vdm", t));
    io_min = std::min(io_min, at(r, "lcc.io", t));
  }
  MESSAGE(
      std::format("fault: min |P_i| {:.4f}, min V_dm {:.4f}, min I_o "
                  "{:.4f}",
                  pi_min,
                  vdm_min,
                  io_min));
  CHECK(pi_min < 1e-6);  // commutation failure: no inverter P
  CHECK(vdm_min < 0.4);
  CHECK(io_min == doctest::Approx(0.3).epsilon(1e-3));  // VDCOL floor
  CHECK_FALSE(lcc_device(*r.sim).commutation_failure());
  CHECK(at(r, "lcc.r.p", 1.5)
        == doctest::Approx(at(r, "lcc.r.p", 0.0)).epsilon(5e-3));
}

TEST_CASE("LCC-HVDC: block")  // NOLINT
{
  const auto r = run_lcc(dyn_lcc(lcc_rec(),
                                 R"({"uid": 1, "name": "b", "time": 0.1,
          "type": "hvdc_block", "generator": 2})"),
                         0.3);
  CHECK(std::abs(at(r, "lcc.id", 0.3)) < 1e-3);
  CHECK(std::abs(at(r, "lcc.r.p", 0.3)) < 1e-3);
}
