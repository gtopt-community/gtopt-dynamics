// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * Two-terminal VSC-HVDC RMS model (`hvdc_dae.hpp`): steady state at the
 * load-flow point, validation, Jacobian vs finite differences in the
 * limiter modes, rotation equivariance and flat start, P and DC voltage
 * reference steps, the current limit in an AC fault, pole / bipole
 * blocking, and the blocked DC circuit against the analytic series RLC
 * response.
 */
#include <algorithm>
#include <array>
#include <cmath>
#include <format>
#include <memory>
#include <numbers>
#include <print>
#include <stdexcept>
#include <string>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt_stability/dae_problem.hpp>
#include <gtopt_stability/models/hvdc_dae.hpp>
#include <gtopt_stability/validate_case.hpp>

#include "error_of.hpp"
#include "root_hover.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::case_path;
using gtopt::stab::test::compare;
using gtopt::stab::test::fd_jacobian_mismatches;
using gtopt::stab::test::load_case;
using gtopt::stab::test::read_xy;
using gtopt::stab::test::rotation_check;

namespace
{

/// Two AC islands (the Dynawo HVDC test layout): B1 slack - L12 - B2
/// (converter a, rectifier: 500 MW taken from B2) and B4 slack - L34 -
/// B3 (converter b, inverter: 495 MW, 5 MW of DC losses).
const char* const k_hvdc_net = R"({
  "options": {"s_base": 100, "f_base": 50},
  "bus_array": [
    {"uid": 1, "name": "B1", "type": "slack"},
    {"uid": 2, "name": "B2", "type": "pq"},
    {"uid": 3, "name": "B3", "type": "pq"},
    {"uid": 4, "name": "B4", "type": "slack"}],
  "line_array": [
    {"uid": 1, "name": "L12", "bus_a": 1, "bus_b": 2, "r": 0.00037,
     "x": 0.013},
    {"uid": 2, "name": "L34", "bus_a": 4, "bus_b": 3, "r": 0.00037,
     "x": 0.0093}],
  "generator_array": [
    {"uid": 1, "name": "G1", "bus": 1, "pgen": 500, "v_set": 1.05},
    {"uid": 2, "name": "CA", "bus": 2, "pgen": -500, "qgen": -150},
    {"uid": 3, "name": "CB", "bus": 3, "pgen": 495, "qgen": -150},
    {"uid": 4, "name": "G4", "bus": 4, "pgen": -495, "v_set": 1.03}]
})";

/// The RTE / Dynawo HvdcVsc tuning on a 1000 MVA converter base, with
/// optional extra fields (`extra` starts with a comma).
std::string hvdc_rec(const std::string& extra = "")
{
  return R"({"uid": 1, "name": "hv", "generator_a": 2, "generator_b": 3,
     "sbase": 1000, "c_dc_a": 0.168, "c_dc_b": 0.168, "in": 1.081,
     "kp_p": 0.4, "ki_p": 100, "t_mp": 0.0001, "dpref_max": 0.083333,
     "kp_dc": 40, "ki_dc": 20, "mode_a": "v", "mode_b": "v",
     "kp_ac": 0, "ki_ac": 33.5, "lambda": 0.1316, "t_mu": 0.01,
     "t_mq": 0.01, "t_q": 0.01, "qmax": 0.4, "qmin": -0.4)"
      + extra + "}";
}

std::string dyn_hvdc(const std::string& rec,
                     const std::string& events = "",
                     bool machine = false)
{
  // machine: GENROU at both slack buses (no infinite bus anywhere)
  const auto genrou = [](int g)
  {
    return std::format(
        R"({{"uid": {0}, "name": "r{0}", "generator": {0}, "mbase": 1000,
     "td0p": 8.0, "td0pp": 0.03, "tq0p": 0.4, "tq0pp": 0.05, "h": 5.0,
     "d": 0.0, "xd": 1.8, "xq": 1.7, "xdp": 0.3, "xqp": 0.55,
     "xdpp": 0.25, "xl": 0.2, "ra": 0.003}})",
        g);
  };
  std::string out = "{";
  if (machine) {
    out += R"("genrou_array": [)" + genrou(1) + ", " + genrou(4) + "], ";
  } else {
    out += R"("gencls_array": [{"uid": 1, "name": "inf1", "generator": 1,
     "h": 0.0, "xdp": 0.0001}, {"uid": 4, "name": "inf4", "generator": 4,
     "h": 0.0, "xdp": 0.0001}], )";
  }
  out +=
      R"("vsc_hvdc_array": [)" + rec + "], \"event_array\": [" + events + "]}";
  return out;
}

std::unique_ptr<Simulation> build_hvdc(const std::string& dyn_text,
                                       const char* net_text = k_hvdc_net)
{
  auto net = parse_network_case(net_text);
  auto dyn = parse_dynamic_system(dyn_text);
  REQUIRE_MESSAGE(net.has_value(), gtopt::stab::test::error_of(net));
  REQUIRE_MESSAGE(dyn.has_value(), gtopt::stab::test::error_of(dyn));
  auto sim = Simulation::build(*net, *dyn);
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  return std::move(*sim);
}

VscHvdcDae& hvdc_device(Simulation& sim)
{
  for (const auto& d : sim.problem().devices()) {
    if (auto* r = dynamic_cast<VscHvdcDae*>(d.get())) {
      return *r;
    }
  }
  FAIL("no vsc_hvdc device");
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

void set_var(const Simulation& sim,
             std::vector<double>& z,
             const std::string& name,
             double v)
{
  const int i = sim.var_index(name);
  REQUIRE_MESSAGE(i >= 0, name);
  z[static_cast<std::size_t>(i)] = v;
}

double bus_vmag(const Simulation& sim,
                std::span<const double> z,
                const std::string& bus)
{
  return std::hypot(zval(sim, z, bus + ".vr"), zval(sim, z, bus + ".vi"));
}

int check_fd(Simulation& sim, const std::vector<double>& z)
{
  auto& pb = sim.problem();
  (void)pb.update_modes(0.0, z);
  std::vector<std::string> msgs;
  const int bad = fd_jacobian_mismatches(pb, z, 0.0, &msgs);
  for (const auto& m : msgs) {
    MESSAGE(m);
  }
  return bad;
}

struct Run
{
  std::unique_ptr<Simulation> sim;
  Trajectory traj;
};

Run run_hvdc(const std::string& dyn_text, double t_end, double dt = 0.005)
{
  Run r {.sim = build_hvdc(dyn_text), .traj = {}};
  SimulationOptions opts;
  opts.t_end = t_end;
  opts.output_dt = dt;
  opts.dae.h_max = 0.002;
  auto rep = r.sim->run(opts, r.traj);
  REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
  return r;
}

double at(const Run& r, const std::string& col, double t)
{
  const int c = r.traj.column(col);
  REQUIRE_MESSAGE(c >= 0, col);
  return r.traj.at(c, t);
}

}  // namespace

TEST_CASE("VSC-HVDC: steady state at the load-flow point")  // NOLINT
{
  auto sim = build_hvdc(dyn_hvdc(hvdc_rec()));
  CHECK(sim->init_residual() < 1e-9);
  const auto& pb = sim->problem();
  std::vector<double> zdot(static_cast<std::size_t>(pb.size()));
  pb.derivatives(0.0, sim->initial_state(), zdot);
  CHECK(std::ranges::max(zdot, {}, [](double x) { return std::abs(x); })
        == doctest::Approx(0.0).epsilon(1e-9));
  const auto z0 = sim->initial_state();
  auto& dev = hvdc_device(*sim);
  // converter base 1000 MVA: the load-flow P / Q in p.u. of it
  CHECK(zval(*sim, z0, "hv.a.p") == doctest::Approx(-0.5).epsilon(1e-9));
  CHECK(zval(*sim, z0, "hv.b.p") == doctest::Approx(0.495).epsilon(1e-9));
  CHECK(zval(*sim, z0, "hv.a.q") == doctest::Approx(-0.15).epsilon(1e-9));
  CHECK(zval(*sim, z0, "hv.b.q") == doctest::Approx(-0.15).epsilon(1e-9));
  // b holds the DC voltage at its reference; the line resistance comes
  // from the 5 MW of load-flow losses: il = 0.495, Ua = 0.5 / 0.495
  CHECK(zval(*sim, z0, "hv.b.udc") == doctest::Approx(1.0).epsilon(1e-12));
  CHECK(zval(*sim, z0, "hv.a.udc")
        == doctest::Approx(0.5 / 0.495).epsilon(1e-9));
  CHECK(dev.r_dc()
        == doctest::Approx(((0.5 / 0.495) - 1.0) / 0.495).epsilon(1e-9));
  CHECK(dev.p_end() == 0);
  CHECK(dev.reference("pref").value_or(0.0)
        == doctest::Approx(-0.5).epsilon(1e-12));
  CHECK(dev.reference("vdc_ref").value_or(0.0) == doctest::Approx(1.0));
  // U mode: Uref = U0 + λ Q0
  CHECK(dev.reference("vref_a").value_or(0.0)
        == doctest::Approx(bus_vmag(*sim, z0, "B2") + (0.1316 * -0.15))
               .epsilon(1e-9));
  for (int s = 0; s < VscHvdcDae::k_sites; ++s) {
    CAPTURE(s);
    CHECK(dev.site_mode(s) == 0);
  }

  SUBCASE("validate_case: clean case, then structural errors")
  {
    auto net = parse_network_case(k_hvdc_net);
    auto ok = parse_dynamic_system(dyn_hvdc(hvdc_rec()));
    REQUIRE((net && ok));
    CHECK(validate_case(*net, *ok).ok());
    auto bad = parse_dynamic_system(dyn_hvdc(
        R"({"uid": 1, "name": "hv", "generator_a": 2, "generator_b": 2,
            "c_dc_a": -1, "c_dc_b": 0.1, "in": 0, "priority": "x",
            "mode_a": "w", "kp_p": 1, "ki_p": 1, "kp_dc": 0, "ki_dc": 0,
            "kp_ac": 0, "ki_ac": 1})"));
    REQUIRE(bad.has_value());
    const auto r = validate_case(*net, *bad);
    CHECK_FALSE(r.ok());
    CHECK(count_rule(r, "ref.generator") == 1);  // a == b
    CHECK(count_rule(r, "range.positive") == 2);  // c_dc_a, in
    CHECK(count_rule(r, "enum.choice") == 2);  // priority, mode_a
    CHECK(count_rule(r, "range.nonzero") == 1);  // no DC voltage control
  }
  SUBCASE("an inconsistent r_dc is refused with the MW figures")
  {
    auto net = parse_network_case(k_hvdc_net);
    auto dyn = parse_dynamic_system(dyn_hvdc(hvdc_rec(R"(, "r_dc": 0.05)")));
    REQUIRE((net && dyn));
    auto s = Simulation::build(*net, *dyn);
    REQUIRE_FALSE(s.has_value());
    CHECK(s.error().find("does not balance the DC circuit")
          != std::string::npos);
  }
  SUBCASE("the consistent r_dc is accepted")
  {
    const double r = ((0.5 / 0.495) - 1.0) / 0.495;
    auto s2 =
        build_hvdc(dyn_hvdc(hvdc_rec(std::format(R"(, "r_dc": {:.17g})", r))));
    CHECK(s2->init_residual() < 1e-9);
  }
  SUBCASE("P at end b, DC voltage at end a")
  {
    auto s2 = build_hvdc(dyn_hvdc(hvdc_rec(R"(, "p_end": "b")")));
    CHECK(s2->init_residual() < 1e-9);
    const auto z = s2->initial_state();
    CHECK(zval(*s2, z, "hv.a.udc") == doctest::Approx(1.0).epsilon(1e-12));
    CHECK(hvdc_device(*s2).reference("pref").value_or(0.0)
          == doctest::Approx(0.495).epsilon(1e-9));
  }
}

TEST_CASE("VSC-HVDC: Jacobian vs finite differences")  // NOLINT
{
  // every optional path on: PLL, inner lags, RL line, DeltaP band, Q
  // diagram, FRT current, frequency droop and POD (meters at both ends)
  const std::vector<std::pair<std::string, std::string>> variants {
      {"rte tuning", ""},
      {"pll + inner lags + RL line",
       R"(, "kp_pll": 2, "ki_pll": 1, "t_id": 0.01, "t_iq": 0.01,
          "l_dc": 0.02, "priority": "q")"},
      {"rte priority, DeltaP, diagram, iqmod",
       R"(, "priority": "rte", "kp_dp": 10, "ki_dp": 20, "ipmax": 2,
          "u_qmax": 1.1, "u_qmin": 0.85, "k_iqmod": 3.003,
          "r_comp": 0.012, "dc_imbalance_max": 0.1)"},
      {"Q mode, droop and POD",
       R"(, "mode_a": "q", "mode_b": "q", "kp_ac": 0.5, "ki_ac": 0,
          "k_f": 20, "f_db": 0.0002, "k_pod": 0.5, "tw_pod": 5,
          "t1_pod": 0.1, "t2_pod": 0.05, "dqref_max": 1)"},
  };
  for (const auto& [label, extra] : variants) {
    CAPTURE(label);
    auto sim = build_hvdc(dyn_hvdc(hvdc_rec(extra)));
    CHECK(sim->init_residual() < 1e-9);
    const std::vector<double> z0(sim->initial_state().begin(),
                                 sim->initial_state().end());
    CHECK(check_fd(*sim, z0) == 0);
    // off the operating point: integrators and DC voltages moved
    auto z = z0;
    set_var(*sim, z, "hv.xp", zval(*sim, z0, "hv.xp") + 0.05);
    set_var(*sim, z, "hv.xv", zval(*sim, z0, "hv.xv") - 0.03);
    set_var(*sim, z, "hv.a.udc", zval(*sim, z0, "hv.a.udc") + 0.02);
    set_var(*sim, z, "hv.b.xu", zval(*sim, z0, "hv.b.xu") + 0.05);
    CHECK(check_fd(*sim, z) == 0);
    // deep in the limits: large currents (current limiter, P / Q orders)
    set_var(*sim, z, "hv.xp", 3.0);
    set_var(*sim, z, "hv.xv", -3.0);
    set_var(*sim, z, "hv.a.xq", 2.0);
    set_var(*sim, z, "hv.b.xu", -2.0);
    set_var(*sim, z, "hv.b.udc", 0.9);
    (void)sim->problem().update_modes(0.0, z);
    CHECK(check_fd(*sim, z) == 0);
    int active = 0;
    for (int s = 0; s < VscHvdcDae::k_sites; ++s) {
      active += hvdc_device(*sim).site_mode(s) != 0 ? 1 : 0;
    }
    MESSAGE(std::format("{}: {} limiter sites active", label, active));
    CHECK(active > 0);
  }
}

TEST_CASE("VSC-HVDC: common rotation is neutral, flat start")  // NOLINT
{
  auto sim = build_hvdc(dyn_hvdc(
      hvdc_rec(R"(, "kp_pll": 2, "ki_pll": 1)"), "", /*machine=*/true));
  CHECK(sim->init_residual() < 1e-9);
  const auto& pb = sim->problem();
  const auto rc = rotation_check(pb, sim->initial_state(), 0.0, 0.7);
  CHECK(rc.r_norm > 0.5);
  CHECK(rc.phi_change < 1e-10);
  CHECK(rc.jr < 1e-7);
  SimulationOptions opts;
  opts.t_end = 2.0;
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

TEST_CASE("VSC-HVDC: P reference step")  // NOLINT
{
  // −0.5 -> −0.3 p.u. at 0.1 s, no ramp limit: the P end follows, the
  // DC voltage end delivers the new power less the losses, and the DC
  // voltage returns to its reference
  const auto r = run_hvdc(dyn_hvdc(hvdc_rec(R"(, "dpref_max": 0)"),
                                   R"({"uid": 1, "name": "s", "time": 0.1,
          "type": "reference_change", "generator": 2, "ref": "pref",
          "value": -0.3})"),
                          10.0);
  const double pa = at(r, "hv.a.p", 10.0);
  const double pb = at(r, "hv.b.p", 10.0);
  const double ub = at(r, "hv.b.udc", 10.0);
  const double ua = at(r, "hv.a.udc", 10.0);
  const double rdc = hvdc_device(*r.sim).r_dc();
  MESSAGE(std::format(
      "Pa {:.5f} Pb {:.5f} Ua {:.5f} Ub {:.5f} p.u.", pa, pb, ua, ub));
  // the DC voltage PI (kp 40, ki 20) leaves a ~2 s tail: 1e-4 at 10 s
  CHECK(pa == doctest::Approx(-0.3).epsilon(1e-6));
  CHECK(ub == doctest::Approx(1.0).epsilon(1e-4));
  // DC balance: il = Pb / Ub, Ua − Ub = r il, Pa = −il Ua
  const double il = pb / ub;
  CHECK(ua - ub == doctest::Approx(rdc * il).epsilon(1e-4));
  CHECK(-il * ua == doctest::Approx(pa).epsilon(1e-4));
  // the transient: P settles within 0.2 s of the step
  CHECK(std::abs(at(r, "hv.a.p", 0.3) + 0.3) < 0.01);
  // with the RTE 0.0833 p.u./s ramp the same step takes 2.4 s
  const auto ramp = run_hvdc(dyn_hvdc(hvdc_rec(),
                                      R"({"uid": 1, "name": "s", "time": 0.1,
          "type": "reference_change", "generator": 2, "ref": "pref",
          "value": -0.3})"),
                             3.0);
  CHECK(at(ramp, "hv.a.p", 1.3) == doctest::Approx(-0.4).epsilon(0.01));
  CHECK(at(ramp, "hv.a.p", 3.0) == doctest::Approx(-0.3).epsilon(1e-3));
}

TEST_CASE("VSC-HVDC: DC voltage reference step")  // NOLINT
{
  const auto r = run_hvdc(dyn_hvdc(hvdc_rec(),
                                   R"({"uid": 1, "name": "s", "time": 0.1,
          "type": "reference_change", "generator": 3, "ref": "vdc_ref",
          "value": 0.95})"),
                          10.0);
  const double ub = at(r, "hv.b.udc", 10.0);
  const double pa = at(r, "hv.a.p", 10.0);
  const double pb = at(r, "hv.b.p", 10.0);
  const double rdc = hvdc_device(*r.sim).r_dc();
  MESSAGE(std::format("Ub {:.5f}, Pa {:.5f}, Pb {:.5f} p.u.", ub, pa, pb));
  CHECK(ub == doctest::Approx(0.95).epsilon(1e-4));
  CHECK(pa == doctest::Approx(-0.5).epsilon(1e-6));
  // a lower DC voltage carries the same power with more current: more
  // losses, Pb = il Ub with il (Ub + r il) = 0.5
  const double il =
      (-ub + std::sqrt((ub * ub) + (4.0 * rdc * 0.5))) / (2.0 * rdc);
  CHECK(pb == doctest::Approx(il * ub).epsilon(1e-4));
  CHECK(pb < 0.495);
  // a PI with kp 40, ki 20 on a 0.168 s capacitor: within 0.5 % in 1 s
  CHECK(std::abs(at(r, "hv.b.udc", 1.1) - 0.95) < 5e-3);
}

TEST_CASE("VSC-HVDC: AC fault at the inverter, current limit")  // NOLINT
{
  // a solid fault at B3 (the DC voltage end) for 150 ms: the inverter
  // cannot deliver its power, the DC voltage rises, the rectifier's
  // DeltaP band controller cuts its power; the converter currents stay
  // within the rating throughout and the link recovers
  const std::string ev = R"({"uid": 1, "name": "f", "time": 0.1,
          "type": "bus_fault", "bus": 3, "x": 0.001},
         {"uid": 2, "name": "c", "time": 0.25, "type": "clear_fault",
          "bus": 3})";
  for (const std::string prio : {"d", "q", "rte"}) {
    CAPTURE(prio);
    const auto r =
        run_hvdc(dyn_hvdc(hvdc_rec(std::format(
                              R"(, "priority": "{}", "kp_dp": 10, "ki_dp": 20,
              "k_iqmod": 3.003, "dc_imbalance_max": 0.5)",
                              prio)),
                          ev),
                 10.0,
                 0.001);
    double imax = 0.0;
    double ubmax = 0.0;
    double vmin = 2.0;
    for (int k = 0; k <= 3000; ++k) {
      const double t = k * 0.001;
      for (const std::string e : {"a", "b"}) {
        imax = std::max(imax,
                        std::hypot(at(r, "hv." + e + ".id", t),
                                   at(r, "hv." + e + ".iq", t)));
      }
      ubmax = std::max(ubmax, at(r, "hv.b.udc", t));
      vmin = std::min(vmin, std::hypot(at(r, "B3.vr", t), at(r, "B3.vi", t)));
    }
    MESSAGE(std::format(
        "{}: max |i| {:.4f} p.u. (In 1.081), max Ub {:.4f}, min |V3| {:.4f}",
        prio,
        imax,
        ubmax,
        vmin));
    CHECK(imax <= 1.081 + 1e-6);
    CHECK(vmin < 0.1);
    CHECK(ubmax > 1.0);
    CHECK(ubmax < 1.3);
    // recovered: P and DC voltage back at their pre-fault values (the
    // DC voltage PI, kp 40 / ki 20, settles with a ~2 s tail)
    CHECK(at(r, "hv.a.p", 10.0) == doctest::Approx(-0.5).epsilon(1e-3));
    CHECK(at(r, "hv.b.udc", 10.0) == doctest::Approx(1.0).epsilon(1e-3));
  }
}

TEST_CASE(
    "VSC-HVDC: blocked DC circuit vs the analytic RLC response")  // NOLINT
{
  // bipole block at 0.1 s: both converters stop, the two capacitors
  // exchange charge through the line: L il'' + R il' + il / Ceq = 0
  // with Ceq = Ca Cb / (Ca + Cb), il(0) = il0, L il'(0) = Ua0 − Ub0 − R il0
  const double ca = 0.168;
  const double cb = 0.12;
  const double l = 0.05;
  const std::string rec = std::format(
      R"({{"uid": 1, "name": "hv", "generator_a": 2, "generator_b": 3,
     "sbase": 1000, "c_dc_a": {}, "c_dc_b": {}, "l_dc": {},
     "in": 1.081, "kp_p": 0.4, "ki_p": 100, "kp_dc": 40, "ki_dc": 20,
     "kp_ac": 0, "ki_ac": 33.5}})",
      ca,
      cb,
      l);
  const double t0 = 0.1;
  const auto r = run_hvdc(
      dyn_hvdc(rec,
               R"({"uid": 1, "name": "b", "time": 0.1, "type": "hvdc_block",
          "generator": 2})"),
      1.0,
      0.001);
  const double rdc = hvdc_device(*r.sim).r_dc();
  CHECK(hvdc_device(*r.sim).blocked_fraction() == doctest::Approx(1.0));
  const double il0 = at(r, "hv.il", t0);
  const double ua0 = at(r, "hv.a.udc", t0);
  const double ub0 = at(r, "hv.b.udc", t0);
  const double ceq = ca * cb / (ca + cb);
  const double alpha = rdc / (2.0 * l);
  const double w0sq = 1.0 / (l * ceq);
  REQUIRE(w0sq > alpha * alpha);
  const double wd = std::sqrt(w0sq - (alpha * alpha));
  const double di0 = (ua0 - ub0 - (rdc * il0)) / l;
  const auto il_of = [&](double s)
  {
    return std::exp(-alpha * s)
        * ((il0 * std::cos(wd * s))
           + (((di0 + (alpha * il0)) / wd) * std::sin(wd * s)));
  };
  // Ca Ua' = −il: Ua(s) = Ua0 − Q(s) / Ca, Q = ∫ il
  double q = 0.0;
  double err_i = 0.0;
  double err_u = 0.0;
  const int n = 900;
  const double h = 0.9 / n;
  double prev = il_of(0.0);
  for (int k = 1; k <= n; ++k) {
    const double s = k * h;
    const double cur = il_of(s);
    q += 0.5 * h * (prev + cur);
    prev = cur;
    err_i = std::max(err_i, std::abs(at(r, "hv.il", t0 + s) - cur));
    err_u =
        std::max(err_u, std::abs(at(r, "hv.a.udc", t0 + s) - (ua0 - (q / ca))));
    err_u =
        std::max(err_u, std::abs(at(r, "hv.b.udc", t0 + s) - (ub0 + (q / cb))));
    CHECK(std::abs(at(r, "hv.a.p", t0 + s)) < 1e-9);
  }
  std::println(
      "| VSC-HVDC blocked RLC | il | {:.2e} | Udc | {:.2e} |", err_i, err_u);
  CHECK(err_i < 1e-4);
  CHECK(err_u < 1e-4);
  // charge conserved: Ca Ua + Cb Ub + 0 (the line holds no charge)
  const double q0 = (ca * ua0) + (cb * ub0);
  CHECK((ca * at(r, "hv.a.udc", 1.0)) + (cb * at(r, "hv.b.udc", 1.0))
        == doctest::Approx(q0).epsilon(1e-6));
}

TEST_CASE("VSC-HVDC: pole block halves the transfer limit")  // NOLINT
{
  // P order 0.5 p.u. with In = 1.081: 60 % of the link out caps the
  // converter current at 0.432 p.u., the link runs current-limited
  const auto r = run_hvdc(dyn_hvdc(hvdc_rec(R"(, "dpref_max": 0)"),
                                   R"({"uid": 1, "name": "b", "time": 0.1,
          "type": "hvdc_block", "generator": 2, "fraction": 0.6})"),
                          2.0);
  const double pa = at(r, "hv.a.p", 2.0);
  const double ida = at(r, "hv.a.id", 2.0);
  const double iqa = at(r, "hv.a.iq", 2.0);
  MESSAGE(std::format("Pa {:.4f} id {:.4f} iq {:.4f}", pa, ida, iqa));
  CHECK(std::hypot(ida, iqa) <= (0.4 * 1.081) + 1e-5);
  // 0.5 p.u. needs about 0.5 / |V| of active current: more than 0.432,
  // so P is curtailed (d priority: the active current takes it all)
  CHECK(pa > -0.48);
  CHECK(pa < -0.35);
}

TEST_CASE("VSC-HVDC: Dynawo nrt HVDC benchmark")  // NOLINT
{
  // cases/dynawo_hvdc_vsc: RTE's HvdcVsc test (P, DC voltage and AC
  // voltage reference steps, a fault at converter 2); reference: Dynawo
  // 1.8 (IDA, rtol 1e-4)
  const std::string dir = "dynawo_hvdc_vsc/";
  auto c =
      load_case(dir + "dynawo_hvdc_vsc.json", dir + "dynawo_hvdc_vsc.dyn.json");
  auto sim = Simulation::build(c.net, c.dyn);
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  CHECK((*sim)->init_residual() < 1e-9);
  {
    const auto z0 = (*sim)->initial_state();
    // the load flow reproduces Dynawo's initial terminal voltages
    CHECK(bus_vmag(**sim, z0, "Conv1")
          == doctest::Approx(1.03714).epsilon(1e-5));
    CHECK(bus_vmag(**sim, z0, "Conv2")
          == doctest::Approx(1.01521).epsilon(1e-5));
  }
  SimulationOptions opts;
  opts.t_end = 10.0;
  opts.output_dt = 0.001;
  opts.dae.h_max = 0.001;
  Trajectory traj;
  auto rep = (*sim)->run(opts, traj);
  REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
  const auto ref_file = case_path(dir + "reference/dynawo_hvdc.csv");
  struct Sig
  {
    const char* label;
    std::size_t col;  ///< column of dynawo_hvdc.csv
    const char* var;
    double scale;  ///< reference -> gtopt units
    double tol;  ///< max error outside the switching instants [p.u.]
  };
  // P / Q: Dynawo SnRef 100 MVA -> converter base 1000 MVA; iq sign
  const std::array<Sig, 10> sigs {{
      {.label = "P1", .col = 3, .var = "hvdc.a.p", .scale = 0.1, .tol = 0.01},
      {.label = "Q1", .col = 4, .var = "hvdc.a.q", .scale = 0.1, .tol = 0.01},
      {.label = "id1", .col = 1, .var = "hvdc.a.id", .scale = 1.0, .tol = 0.01},
      {.label = "iq1",
       .col = 2,
       .var = "hvdc.a.iq",
       .scale = -1.0,
       .tol = 0.01},
      {.label = "Udc1",
       .col = 8,
       .var = "hvdc.a.udc",
       .scale = 1.0,
       .tol = 0.001},
      {.label = "P2", .col = 11, .var = "hvdc.b.p", .scale = 0.1, .tol = 0.01},
      {.label = "Q2", .col = 12, .var = "hvdc.b.q", .scale = 0.1, .tol = 0.01},
      {.label = "id2", .col = 9, .var = "hvdc.b.id", .scale = 1.0, .tol = 0.01},
      {.label = "iq2",
       .col = 10,
       .var = "hvdc.b.iq",
       .scale = -1.0,
       .tol = 0.01},
      {.label = "Udc2",
       .col = 16,
       .var = "hvdc.b.udc",
       .scale = 1.0,
       .tol = 0.001},
  }};
  // windows between the events (each starts 50 ms after one: the
  // reference is sampled at the solver's steps, sparse in the jumps)
  const std::array<std::pair<double, double>, 10> win {{
      {0.0, 1.0},
      {1.05, 2.0},
      {2.05, 3.0},
      {3.05, 4.0},
      {4.05, 5.0},
      {5.05, 6.0},
      {6.05, 7.0},
      {7.05, 8.0},
      {8.05, 9.0},
      {9.05, 10.0},
  }};
  std::println("| signal | max error | mean error | worst window |");
  for (const auto& s : sigs) {
    auto ref = read_xy(ref_file, 0, s.col);
    REQUIRE(ref.size() > 800);
    for (auto& [t, y] : ref) {
      y *= s.scale;
    }
    const int col = traj.column(s.var);
    REQUIRE_MESSAGE(col >= 0, s.var);
    double worst = 0.0;
    double mean = 0.0;
    std::size_t n = 0;
    std::size_t worst_w = 0;
    for (std::size_t w = 0; w < win.size(); ++w) {
      const auto e = compare(
          ref,
          [&](double t) { return traj.at(col, t); },
          win[w].first,
          win[w].second - 0.001);  // the next event's jump excluded
      if (e.max > worst) {
        worst = e.max;
        worst_w = w;
      }
      mean += e.mean * static_cast<double>(e.n);
      n += e.n;
    }
    mean /= static_cast<double>(std::max<std::size_t>(n, 1));
    std::println("| Dynawo HVDC {} | {:.2e} | {:.2e} | {:.2f}-{:.2f} s |",
                 s.label,
                 worst,
                 mean,
                 win[worst_w].first,
                 win[worst_w].second);
    CHECK_MESSAGE(worst < s.tol, s.label);
  }
}

namespace
{

struct SenRun
{
  double f_min_hz {0.0}, f_max_hz {0.0}, t_f_min {0.0};
  double spread_deg {0.0};  ///< max machine angle spread
  double v_min_kimal {0.0}, v_min_lo_aguirre {0.0};
  double t_recover {-1.0};  ///< after the event, both >= 0.9 p.u. from then
  double p_dc_end {0.0};  ///< HVDC inverter P at the end [MW]
  double v_end_kimal {0.0};
};

SenRun run_sen(const std::string& events,
               double t_end,
               double t_event,
               bool lcc = false)
{
  const std::string dir = "sen_kimal_hvdc/";
  auto c = load_case(
      dir + "sen_kimal_hvdc.json",
      dir + (lcc ? "sen_kimal_hvdc_lcc.dyn.json" : "sen_kimal_hvdc.dyn.json"));
  auto ev = parse_dynamic_system("{\"event_array\": [" + events + "]}");
  REQUIRE_MESSAGE(ev.has_value(), gtopt::stab::test::error_of(ev));
  c.dyn.event_array = ev->event_array;
  auto sim = Simulation::build(c.net, c.dyn);
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  CHECK((*sim)->init_residual() < 1e-8);
  SimulationOptions opts;
  opts.t_end = t_end;
  opts.output_dt = 0.005;
  opts.dae.h_max = 0.005;
  Trajectory traj;
  auto rep = (*sim)->run(opts, traj);
  REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
  // centre-of-inertia frequency (H mbase weights) and angle spread
  struct M
  {
    int dw, delta;
    double w;
  };
  std::vector<M> ms;
  for (const auto& g : c.dyn.genrou_array) {
    const auto gen = std::ranges::find_if(c.net.generator_array,
                                          [&](const auto& x)
                                          { return x.uid == g.generator; });
    REQUIRE(gen != c.net.generator_array.end());
    ms.push_back({.dw = traj.column(gen->name + ".dw"),
                  .delta = traj.column(gen->name + ".delta"),
                  .w = g.h * g.mbase.value_or(100.0)});
    REQUIRE((ms.back().dw >= 0 && ms.back().delta >= 0));
  }
  const auto vm = [&](const std::string& bus, std::size_t k)
  {
    return std::hypot(
        traj.z[k][static_cast<std::size_t>((*sim)->var_index(bus + ".vr"))],
        traj.z[k][static_cast<std::size_t>((*sim)->var_index(bus + ".vi"))]);
  };
  SenRun r {.f_min_hz = 1e9,
            .f_max_hz = -1e9,
            .v_min_kimal = 9.0,
            .v_min_lo_aguirre = 9.0};
  double wsum = 0.0;
  for (const auto& m : ms) {
    wsum += m.w;
  }
  for (std::size_t k = 0; k < traj.t.size(); ++k) {
    double dw = 0.0;
    double lo = 1e9;
    double hi = -1e9;
    for (const auto& m : ms) {
      dw += m.w * traj.z[k][static_cast<std::size_t>(m.dw)];
      const double d = traj.z[k][static_cast<std::size_t>(m.delta)];
      lo = std::min(lo, d);
      hi = std::max(hi, d);
    }
    const double f = 50.0 * (1.0 + (dw / wsum));
    if (f < r.f_min_hz) {
      r.f_min_hz = f;
      r.t_f_min = traj.t[k];
    }
    r.f_max_hz = std::max(r.f_max_hz, f);
    r.spread_deg = std::max(r.spread_deg, (hi - lo) * 180.0 / std::numbers::pi);
    const double vk = vm("Kimal", k);
    const double vl = vm("Lo Aguirre", k);
    if (traj.t[k] >= t_event) {
      r.v_min_kimal = std::min(r.v_min_kimal, vk);
      r.v_min_lo_aguirre = std::min(r.v_min_lo_aguirre, vl);
      if (vk < 0.9 || vl < 0.9) {
        r.t_recover = -1.0;
      } else if (r.t_recover < 0.0) {
        r.t_recover = traj.t[k] - t_event;
      }
    }
  }
  r.p_dc_end = 3000.0
      * traj.z.back()[static_cast<std::size_t>((*sim)->var_index(
          lcc ? "kimal_lo_aguirre.i.p" : "kimal_lo_aguirre.b.p"))];
  r.v_end_kimal = vm("Kimal", traj.t.size() - 1);
  return r;
}

/// Bipole block at Kimal with the special protection the reduced case
/// needs: 150 ms later 3000 MW of northern generation out (EDAG on G
/// Kimal) and 2300 MW of load shed at Lo Aguirre and Alto Jahuel (EDAC).
constexpr const char* k_bipole_sps =
    R"({"uid": 1, "name": "bipole", "time": 1.0, "type": "hvdc_block",
        "generator": 11},
       {"uid": 2, "name": "EDAG Kimal", "time": 1.15,
        "type": "generation_reduce", "generator": 1, "fraction": 0.857},
       {"uid": 3, "name": "EDAC Lo Aguirre", "time": 1.15,
        "type": "load_shed", "demand": 8, "fraction": 0.5},
       {"uid": 4, "name": "EDAC Alto Jahuel", "time": 1.15,
        "type": "load_shed", "demand": 9, "fraction": 0.5})";

void print_sen(const char* label, const SenRun& r)
{
  std::println(
      "| SEN {} | COI f min {:.3f} Hz at {:.2f} s, max {:.3f} Hz | angle "
      "spread {:.1f} deg | min |V| Kimal {:.3f}, Lo Aguirre {:.3f} p.u. | "
      ">= 0.9 p.u. after {:.3f} s | HVDC P end {:.0f} MW |",
      label,
      r.f_min_hz,
      r.t_f_min,
      r.f_max_hz,
      r.spread_deg,
      r.v_min_kimal,
      r.v_min_lo_aguirre,
      r.t_recover,
      r.p_dc_end);
}

}  // namespace

TEST_CASE("VSC-HVDC: reduced SEN with Kimal-Lo Aguirre")  // NOLINT
{
  // cases/sen_kimal_hvdc (README: data sources and approximations)
  SUBCASE("pole block at Kimal")
  {
    const auto r = run_sen(R"({"uid": 1, "name": "pole", "time": 1.0,
        "type": "hvdc_block", "generator": 11, "fraction": 0.5})",
                           15.0,
                           1.0);
    print_sen("pole block", r);
    CHECK(r.spread_deg < 180.0);
    // the remaining pole at its current limit: 0.5 In (1.1) U sbase
    CHECK(r.p_dc_end == doctest::Approx(0.5 * 1.1 * 3000.0).epsilon(0.03));
  }
  SUBCASE("bipole block at Kimal")
  {
    const auto r = run_sen(R"({"uid": 1, "name": "bipole", "time": 1.0,
        "type": "hvdc_block", "generator": 11})",
                           15.0,
                           1.0);
    print_sen("bipole block", r);
    CHECK(std::abs(r.p_dc_end) < 1.0);
    // without a special protection scheme the AC corridor cannot carry
    // the 3400 MW northern surplus: north and south pull apart
    CHECK(r.spread_deg > 360.0);
  }
  SUBCASE("bipole block at Kimal, EDAG + EDAC")
  {
    const auto r = run_sen(std::string {k_bipole_sps}, 15.0, 1.0);
    print_sen("bipole block + EDAG/EDAC", r);
    CHECK(r.spread_deg < 180.0);
    CHECK(r.f_min_hz > 48.5);
  }
  SUBCASE("LCC: pole block at Kimal")
  {
    const auto r = run_sen(R"({"uid": 1, "name": "pole", "time": 1.0,
        "type": "hvdc_block", "generator": 11, "fraction": 0.5})",
                           15.0,
                           1.0,
                           /*lcc=*/true);
    print_sen("LCC pole block", r);
    CHECK(r.spread_deg < 180.0);
    CHECK(r.p_dc_end > 1000.0);
    CHECK(r.p_dc_end < 1700.0);
  }
  SUBCASE("LCC: bipole block at Kimal")
  {
    const auto r = run_sen(R"({"uid": 1, "name": "bipole", "time": 1.0,
        "type": "hvdc_block", "generator": 11})",
                           15.0,
                           1.0,
                           /*lcc=*/true);
    print_sen("LCC bipole block", r);
    CHECK(std::abs(r.p_dc_end) < 1.0);
    CHECK(r.spread_deg > 360.0);
  }
  SUBCASE("LCC: bipole block at Kimal, EDAG + EDAC")
  {
    const auto r = run_sen(std::string {k_bipole_sps}, 15.0, 1.0, /*lcc=*/true);
    print_sen("LCC bipole block + EDAG/EDAC", r);
    CHECK(r.spread_deg < 180.0);
    CHECK(r.f_min_hz > 48.5);
  }
  SUBCASE("LCC: three-phase fault at Kimal, 100 ms")
  {
    const auto r = run_sen(R"({"uid": 1, "name": "f", "time": 1.0,
        "type": "bus_fault", "bus": 1, "x": 0.001},
       {"uid": 2, "name": "c", "time": 1.1, "type": "clear_fault",
        "bus": 1})",
                           10.0,
                           1.1,
                           /*lcc=*/true);
    print_sen("LCC fault at Kimal", r);
    CHECK(r.v_min_kimal < 0.2);
    CHECK(r.spread_deg < 180.0);
    CHECK(r.t_recover >= 0.0);
    CHECK(r.t_recover < 0.5);
    CHECK(r.p_dc_end == doctest::Approx(2881.0).epsilon(0.02));
  }
  SUBCASE("three-phase fault at Kimal, 100 ms")
  {
    const auto r = run_sen(R"({"uid": 1, "name": "f", "time": 1.0,
        "type": "bus_fault", "bus": 1, "x": 0.001},
       {"uid": 2, "name": "c", "time": 1.1, "type": "clear_fault",
        "bus": 1})",
                           10.0,
                           1.1);
    print_sen("fault at Kimal", r);
    CHECK(r.v_min_kimal < 0.2);
    CHECK(r.t_recover >= 0.0);
    CHECK(r.p_dc_end == doctest::Approx(2881.0).epsilon(0.02));
  }
}

TEST_CASE("VSC-HVDC: a limiter site hovering at its bound holds")  // NOLINT
{
  // the DC voltage reference clip at vdcref_max = 1 (the load-flow
  // reference): u = vdc_ref, hovering at the bound
  // ± {0.1, 0.5, 0.9}·mode_hold
  auto sim = build_hvdc(dyn_hvdc(hvdc_rec(R"(, "vdcref_max": 1.0)")));
  auto& dev = hvdc_device(*sim);
  auto& pb = sim->problem();
  const int local = (2 * VscHvdcDae::s_vref) + 1;  // hi − u
  CHECK(dev.root_policy(local).kind == RootHold::hold);
  CHECK(dev.root_hold_sign(local) == 1);  // free
  std::vector<double> z(sim->initial_state().begin(),
                        sim->initial_state().end());
  const gtopt::stab::test::Hover h {
      .pb = &pb,
      .z = &z,
      .root = gtopt::stab::test::global_root(pb, &dev, local),
      .place = [&](double x)
      { REQUIRE(dev.set_reference("vdc_ref", 1.0 + x).has_value()); },
      .in_mode = [&] { return dev.site_mode(VscHvdcDae::s_vref) > 0; },
      .enter = 1e-6,
  };
  gtopt::stab::test::check_hover_holds(h);
  // without the band the site decides at k_mode_eps = 1e-10, below the
  // noise: a mode change at every point
  CHECK(gtopt::stab::test::hover_toggles_without_hold(h) >= 19);
}
