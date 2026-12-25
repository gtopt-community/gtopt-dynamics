// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * Exponential, frequency-dependent load (`load_dae.hpp`): Jacobian vs
 * finite differences in every mode (exponential, constant impedance
 * below vlow and above vhigh, linear / power frequency forms), the
 * continuity at vhigh and the unset vhigh, rotation equivariance,
 * the voltage exponents along a fault, the bus frequency measurement
 * against the machine speed, and the frequency damping of kpf.  CIM5
 * induction motor: steady state, FD Jacobian, rotation, recovery after a
 * short fault and stall after a long one.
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
#include <gtopt_stability/dae_solver.hpp>
#include <gtopt_stability/models/control_dae.hpp>
#include <gtopt_stability/models/load_dae.hpp>
#include <gtopt_stability/validate_case.hpp>

#include "error_of.hpp"
#include "root_hover.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::fd_jacobian_mismatches;
using gtopt::stab::test::rotation_check;

namespace
{

const char* const k_load_net = R"({
  "options": {"s_base": 100, "f_base": 50},
  "bus_array": [
    {"uid": 1, "name": "B1", "type": "slack"},
    {"uid": 2, "name": "B2", "type": "pq"}],
  "line_array": [
    {"uid": 1, "name": "L12", "bus_a": 1, "bus_b": 2, "r": 0.01, "x": 0.1}],
  "generator_array": [
    {"uid": 1, "name": "G1", "bus": 1, "pgen": 0, "v_set": 1.02}],
  "demand_array": [
    {"uid": 1, "name": "D2", "bus": 2, "p": 80, "q": 30}]
})";

/// GENCLS (H = 3 s on 200 MVA, D = 0) at B1 and an exp_load on D2.
std::string dyn_load(const std::string& exp, const std::string& events = "")
{
  return R"({"gencls_array": [{"uid": 1, "name": "c1", "generator": 1,
     "mbase": 200, "h": 3.0, "xdp": 0.2}], "exp_load_array": [)"
      + exp + "], \"event_array\": [" + events + "]}";
}

std::string exp_load(double np,
                     double nq,
                     double kpf = 0.0,
                     double kqf = 0.0,
                     const char* form = "linear")
{
  return std::format(
      R"({{"uid": 1, "name": "x2", "demand": 1, "np": {}, "nq": {},
     "kpf": {}, "kqf": {}, "frequency_form": "{}"}})",
      np,
      nq,
      kpf,
      kqf,
      form);
}

std::unique_ptr<Simulation> build_load(const std::string& dyn_text)
{
  auto net = parse_network_case(k_load_net);
  auto dyn = parse_dynamic_system(dyn_text);
  REQUIRE_MESSAGE(net.has_value(), gtopt::stab::test::error_of(net));
  REQUIRE_MESSAGE(dyn.has_value(), gtopt::stab::test::error_of(dyn));
  auto sim = Simulation::build(*net, *dyn);
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  return std::move(*sim);
}

ExpLoadDae& exp_device(Simulation& sim)
{
  for (const auto& d : sim.problem().devices()) {
    if (auto* r = dynamic_cast<ExpLoadDae*>(d.get())) {
      return *r;
    }
  }
  FAIL("no exp_load device");
  throw std::logic_error("unreachable");
}

void check_fd_load(Simulation& sim, std::vector<double> z)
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

double vmag(const Simulation& sim, std::span<const double> z)
{
  const auto ir = static_cast<std::size_t>(sim.var_index("B2.vr"));
  const auto ii = static_cast<std::size_t>(sim.var_index("B2.vi"));
  return std::hypot(z[ir], z[ii]);
}

void scale_v2(const Simulation& sim, std::vector<double>& z, double m)
{
  const auto ir = static_cast<std::size_t>(sim.var_index("B2.vr"));
  const auto ii = static_cast<std::size_t>(sim.var_index("B2.vi"));
  const double m0 = std::hypot(z[ir], z[ii]);
  z[ir] *= m / m0;
  z[ii] *= m / m0;
}

constexpr const char* k_fault =
    R"({"uid": 1, "name": "f", "time": 0.2, "type": "bus_fault", "bus": 2,
        "g": 0.0, "b": -8.0},
       {"uid": 2, "name": "c", "time": 0.3, "type": "clear_fault",
        "bus": 2})";

}  // namespace

TEST_CASE("exp_load: steady state, schema, validation")  // NOLINT
{
  auto sim = build_load(dyn_load(exp_load(1.3, 2.0, 1.5, -0.5)));
  CHECK(sim->init_residual() < 1e-10);
  const auto z0 = sim->initial_state();
  auto& xl = exp_device(*sim);
  CHECK(xl.frequency_dependent());
  CHECK(xl.power(z0).real() == doctest::Approx(0.8).epsilon(1e-12));
  CHECK(xl.power(z0).imag() == doctest::Approx(0.3).epsilon(1e-12));
  CHECK(xl.frequency_deviation(z0) == doctest::Approx(0.0));
  // the shared measurement of (bus 2, tf): one washout state
  REQUIRE(xl.meter() != nullptr);
  CHECK(sim->var_index(xl.meter()->name() + ".theta") >= 0);
  // no frequency dependence: no measurement
  auto plain = build_load(dyn_load(exp_load(1.0, 2.0)));
  CHECK(exp_device(*plain).meter() == nullptr);
  for (const auto& d : plain->problem().devices()) {
    CHECK(d->model() != "bus_frequency");
  }

  auto net = parse_network_case(k_load_net);
  REQUIRE(net);
  auto ok = parse_dynamic_system(dyn_load(exp_load(1.0, 2.0)));
  REQUIRE(ok);
  CHECK(validate_case(*net, *ok).ok());
  auto bad = parse_dynamic_system(dyn_load(
      R"({"uid": 1, "name": "x", "demand": 7, "np": 1, "nq": 2,
          "tf": 0, "vlow": -1, "frequency_form": "cubic"},
         {"uid": 1, "name": "y", "demand": 1, "np": 1, "nq": 2})"));
  REQUIRE(bad);
  const auto r = validate_case(*net, *bad);
  CHECK(count_rule(r, "ref.demand") == 1);
  CHECK(count_rule(r, "enum.frequency_form") == 1);
  CHECK(count_rule(r, "unique.uid") == 1);
  CHECK(count_rule(r, "range.positive") >= 2);
  // a zip_load and an exp_load on one demand
  auto both = parse_dynamic_system(R"({"gencls_array": [{"uid": 1,
      "name": "c1", "generator": 1, "h": 3.0, "xdp": 0.2}],
      "zip_load_array": [{"uid": 1, "name": "z", "demand": 1}],
      "exp_load_array": [{"uid": 1, "name": "x", "demand": 1, "np": 1,
      "nq": 2}]})");
  REQUIRE(both);
  CHECK(count_rule(validate_case(*net, *both), "unique.load_model") == 1);
  CHECK_FALSE(Simulation::build(*net, *both).has_value());
}

TEST_CASE("exp_load: Jacobian vs finite differences in every mode")  // NOLINT
{
  for (const char* form : {"linear", "power"}) {
    CAPTURE(form);
    auto sim = build_load(dyn_load(exp_load(1.3, 2.4, 1.5, -0.7, form)));
    std::vector<double> z(sim->initial_state().begin(),
                          sim->initial_state().end());
    // off the steady state: a frequency deviation and another |V|
    REQUIRE(exp_device(*sim).meter() != nullptr);
    const auto ix = static_cast<std::size_t>(
        sim->var_index(exp_device(*sim).meter()->name() + ".theta"));
    z[ix] -= 0.01;
    scale_v2(*sim, z, 0.93);
    check_fd_load(*sim, z);
    CHECK_FALSE(exp_device(*sim).low_voltage());
    // below vlow: constant impedance, the frequency still acts
    scale_v2(*sim, z, 0.5);
    (void)sim->problem().update_modes(0.0, z);
    CHECK(exp_device(*sim).low_voltage());
    check_fd_load(*sim, z);
  }
}

TEST_CASE("exp_load: rotation equivariance and a flat start")  // NOLINT
{
  auto sim = build_load(dyn_load(exp_load(1.3, 2.0, 1.5, 0.5)));
  const auto& pb = sim->problem();
  const auto rc = rotation_check(pb, sim->initial_state(), 0.0, 0.9);
  CHECK(rc.phi_change < 1e-10);
  CHECK(rc.jr < 1e-7);
  std::vector<double> z(sim->initial_state().begin(),
                        sim->initial_state().end());
  scale_v2(*sim, z, 0.5);
  (void)sim->problem().update_modes(0.0, z);
  const auto rc2 = rotation_check(pb, z, 0.0, -2.0);
  CHECK(rc2.phi_change < 1e-10);
  CHECK(rc2.jr < 1e-7);

  SimulationOptions opts;
  opts.t_end = 3.0;
  opts.output_dt = 0.5;
  Trajectory traj;
  auto rep = sim->run(opts, traj);
  REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
  double drift = 0.0;
  for (std::size_t i = 0; i < traj.z.front().size(); ++i) {
    drift = std::max(drift, std::abs(traj.z.back()[i] - traj.z.front()[i]));
  }
  CHECK(drift < 1e-8);
}

TEST_CASE("exp_load: voltage exponents along a fault")  // NOLINT
{
  // np = 1.3, nq = 2.4: P/P0 = (V/V0)^1.3 above vlow = 0.7, constant
  // impedance at its vlow value below it
  auto sim = build_load(dyn_load(exp_load(1.3, 2.4), k_fault));
  SimulationOptions opts;
  opts.t_end = 0.6;
  opts.output_dt = 0.002;
  opts.dae.h_max = 0.002;
  Trajectory traj;
  auto rep = sim->run(opts, traj);
  REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
  auto& xl = exp_device(*sim);
  const double v0 = vmag(*sim, traj.z.front());
  double vmin = 2.0;
  int checked = 0;
  for (const auto& z : traj.z) {
    const double v = vmag(*sim, z);
    vmin = std::min(vmin, v);
    (void)sim->problem().update_modes(0.0, z);
    const auto s = xl.power(z);
    if (v >= 0.7) {
      CHECK(s.real() == doctest::Approx(0.8 * std::pow(v / v0, 1.3)));
      CHECK(s.imag() == doctest::Approx(0.3 * std::pow(v / v0, 2.4)));
    } else {
      const double k = (v / 0.7) * (v / 0.7);
      CHECK(s.real() == doctest::Approx(0.8 * std::pow(0.7 / v0, 1.3) * k));
      CHECK(s.imag() == doctest::Approx(0.3 * std::pow(0.7 / v0, 2.4) * k));
    }
    ++checked;
  }
  CHECK(checked > 200);
  CHECK(vmin < 0.6);  // the fault crosses vlow
}

TEST_CASE("exp_load: constant impedance above vhigh")  // NOLINT
{
  // np = 1.3, nq = 2.4; vhigh = 1.1 above the load-flow |V| of B2
  const auto with_vhigh = [](const char* vhigh)
  {
    return dyn_load(std::format(
        R"({{"uid": 1, "name": "x2", "demand": 1, "np": 1.3, "nq": 2.4,
           "kpf": 0, "kqf": 0, "frequency_form": "linear"{}}})",
        vhigh));
  };
  auto dyn = parse_dynamic_system(with_vhigh(R"(, "vhigh": 1.1)"));
  REQUIRE(dyn);
  REQUIRE(dyn->exp_load_array.size() == 1);
  CHECK(dyn->exp_load_array[0].vhigh.value_or(0.0) == doctest::Approx(1.1));

  auto sim = build_load(with_vhigh(R"(, "vhigh": 1.1)"));
  auto old = build_load(with_vhigh(""));
  auto& xl = exp_device(*sim);
  auto& xo = exp_device(*old);
  CHECK(xl.num_roots() == 2);
  CHECK(xo.num_roots() == 1);
  CHECK(sim->init_residual() < 1e-10);
  const double v0 = vmag(*sim, sim->initial_state());
  REQUIRE(v0 < 1.1);
  std::vector<double> z(sim->initial_state().begin(),
                        sim->initial_state().end());
  const auto power_at = [&](ExpLoadDae& d, Simulation& s, double m)
  {
    scale_v2(s, z, m);
    (void)s.problem().update_modes(0.0, z);
    return d.power(z);
  };

  SUBCASE("unset vhigh: the old model, no upper switch")
  {
    for (const double m : {0.9, 1.05, 1.3, 1.6}) {
      CAPTURE(m);
      const auto s = power_at(xo, *old, m);
      CHECK_FALSE(xo.high_voltage());
      CHECK(s.real() == doctest::Approx(0.8 * std::pow(m / v0, 1.3)));
      CHECK(s.imag() == doctest::Approx(0.3 * std::pow(m / v0, 2.4)));
    }
    // below vhigh both cases evaluate the same expressions, bit for bit
    scale_v2(*sim, z, 1.05);
    (void)sim->problem().update_modes(0.0, z);
    (void)old->problem().update_modes(0.0, z);
    CHECK((xl.current(z) == xo.current(z)));
  }

  SUBCASE("continuity at vhigh and P, Q ~ V^2 above it")
  {
    const double vh = 1.1;
    const auto below = power_at(xl, *sim, vh * (1.0 - 1e-10));
    CHECK_FALSE(xl.high_voltage());
    const auto above = power_at(xl, *sim, vh * (1.0 + 1e-10));
    CHECK(xl.high_voltage());
    CHECK(std::abs(above - below) < 1e-8);
    const double ph = 0.8 * std::pow(vh / v0, 1.3);
    const double qh = 0.3 * std::pow(vh / v0, 2.4);
    for (const double m : {1.15, 1.3, 1.6}) {
      CAPTURE(m);
      const auto s = power_at(xl, *sim, m);
      CHECK(xl.high_voltage());
      CHECK(s.real() == doctest::Approx(ph * (m / vh) * (m / vh)));
      CHECK(s.imag() == doctest::Approx(qh * (m / vh) * (m / vh)));
    }
    // the root functions: |V| - vlow and |V| - vhigh
    scale_v2(*sim, z, 1.3);
    std::array<double, 2> g {};
    xl.roots(0.0, z, g);
    CHECK(g[0] == doctest::Approx(1.3 - 0.7));
    CHECK(g[1] == doctest::Approx(1.3 - vh));
    // root 1 switches the upper mode only
    (void)sim->problem().update_modes(0.0, z);
    CHECK(xl.on_root(1, 0.0, z));
    CHECK_FALSE(xl.high_voltage());
    CHECK_FALSE(xl.low_voltage());
  }

  SUBCASE("Jacobian vs finite differences above vhigh")
  {
    scale_v2(*sim, z, 1.25);
    (void)sim->problem().update_modes(0.0, z);
    CHECK(xl.high_voltage());
    check_fd_load(*sim, z);
  }

  SUBCASE("validation: vhigh > vlow > 0")
  {
    auto net = parse_network_case(k_load_net);
    REQUIRE(net);
    auto bad = parse_dynamic_system(dyn_load(
        R"({"uid": 1, "name": "x", "demand": 1, "np": 1, "nq": 2,
            "vlow": 0.8, "vhigh": 0.8})"));
    REQUIRE(bad);
    CHECK(count_rule(validate_case(*net, *bad), "range.order") == 1);
    CHECK_FALSE(Simulation::build(*net, *bad).has_value());
    auto neg = parse_dynamic_system(dyn_load(
        R"({"uid": 1, "name": "x", "demand": 1, "np": 1, "nq": 2,
            "vhigh": -1})"));
    REQUIRE(neg);
    CHECK(count_rule(validate_case(*net, *neg), "range.positive") == 1);
  }
}

TEST_CASE("exp_load: a voltage hovering at vhigh switches once")  // NOLINT
{
  // The run's hold mechanism (DaeOptions::root_hold / mode_hold, band
  // root_rearm_tol = 1e-7, root scale 1): |V| prescribed at vhigh
  // ± {0.1, 0.5, 0.9}·tol, never on it
  auto sim = build_load(dyn_load(
      R"({"uid": 1, "name": "x2", "demand": 1, "np": 1.3, "nq": 2.4,
          "vhigh": 1.1})"));
  auto& pb = sim->problem();
  auto& xl = exp_device(*sim);
  // the global index of the load's vhigh root (local 1)
  int kh = -1;
  for (int k = 0; k < pb.num_roots(); ++k) {
    const auto [dev, local] = pb.root_owner(RootIdx {k});
    if (dev == &xl && local == 1) {
      kh = k;
    }
  }
  REQUIRE(kh >= 0);
  const auto ih = static_cast<std::size_t>(kh);
  std::vector<double> z(sim->initial_state().begin(),
                        sim->initial_state().end());
  std::vector<double> g(static_cast<std::size_t>(pb.num_roots()));
  const double vh = 1.1;
  const double tol = 1e-7;

  SUBCASE("with the hold: one switch, the root stays masked")
  {
    pb.set_mode_hold_tol(tol);
    int toggles = 0;
    // the crossing: above vhigh by more than the band
    scale_v2(*sim, z, vh + 1e-6);
    toggles += pb.update_modes(0.0, z) ? 1 : 0;
    CHECK(xl.high_voltage());
    CHECK(xl.root_hold_sign(1) == 1);
    CHECK(xl.root_hold_sign(0) == 1);  // above vlow
    // the restart: the projection moved |V| back below vhigh, in the band
    scale_v2(*sim, z, vh - (0.1 * tol));
    toggles += pb.update_modes(0.0, z) ? 1 : 0;
    CHECK(xl.high_voltage());
    pb.roots(0.0, z, g);
    RootRearm ra;
    ra.arm(pb, tol, 0.0, g, /*hold=*/true);
    CHECK(g[ih] > 0.0);  // masked with the mode's side
    CHECK(ra.masked() >= 1);
    // hovering inside the band: no mode change, no sign change, the
    // mask is never released (not re-armed)
    for (int i = 0; i < 200; ++i) {
      scale_v2(*sim, z, vh + gtopt::stab::test::hover_offset(i, tol));
      toggles += pb.update_modes(0.0, z) ? 1 : 0;
      pb.roots(0.0, z, g);
      ra.apply(g);
      CHECK(g[ih] > 0.0);
      ra.release(g);
      CHECK(ra.offsets()[ih] > 0.0);
    }
    CHECK(xl.high_voltage());
    CHECK(toggles == 1);
    CHECK(ra.masked() >= 1);
    // leaving the band below, just outside it: a genuine crossing back
    scale_v2(*sim, z, vh - (2.0 * tol));
    pb.roots(0.0, z, g);
    ra.apply(g);
    CHECK(g[ih] < 0.0);
    CHECK(pb.update_modes(0.0, z));
    CHECK_FALSE(xl.high_voltage());
    CHECK(xl.root_hold_sign(1) == -1);
    pb.set_mode_hold_tol(0.0);
  }

  SUBCASE("without the hold: the same hovering re-derives the mode")
  {
    pb.set_mode_hold_tol(0.0);
    int toggles = 0;
    for (int i = 0; i < 20; ++i) {
      scale_v2(*sim, z, vh + ((i % 2 == 0 ? 1.0 : -1.0) * 0.5 * tol));
      toggles += pb.update_modes(0.0, z) ? 1 : 0;
    }
    CHECK(toggles >= 19);  // why the hold matters
  }
}

TEST_CASE("exp_load: a voltage hovering at vlow switches once")  // NOLINT
{
  auto sim = build_load(dyn_load(exp_load(1.3, 2.4)));
  auto& pb = sim->problem();
  auto& xl = exp_device(*sim);
  int kl = -1;
  for (int k = 0; k < pb.num_roots(); ++k) {
    const auto [dev, local] = pb.root_owner(RootIdx {k});
    if (dev == &xl && local == 0) {
      kl = k;
    }
  }
  REQUIRE(kl >= 0);
  const auto il = static_cast<std::size_t>(kl);
  std::vector<double> z(sim->initial_state().begin(),
                        sim->initial_state().end());
  std::vector<double> g(static_cast<std::size_t>(pb.num_roots()));
  const double vl = 0.7;
  const double tol = 1e-7;
  pb.set_mode_hold_tol(tol);
  int toggles = 0;
  scale_v2(*sim, z, vl - 1e-6);  // the crossing down
  toggles += pb.update_modes(0.0, z) ? 1 : 0;
  CHECK(xl.low_voltage());
  CHECK(xl.root_hold_sign(0) == -1);
  scale_v2(*sim, z, vl + (0.1 * tol));  // projected back above, in the band
  toggles += pb.update_modes(0.0, z) ? 1 : 0;
  CHECK(xl.low_voltage());
  pb.roots(0.0, z, g);
  RootRearm ra;
  ra.arm(pb, tol, 0.0, g, /*hold=*/true);
  CHECK(g[il] < 0.0);
  for (int i = 0; i < 200; ++i) {
    scale_v2(*sim, z, vl + gtopt::stab::test::hover_offset(i, tol));
    toggles += pb.update_modes(0.0, z) ? 1 : 0;
    pb.roots(0.0, z, g);
    ra.apply(g);
    CHECK(g[il] < 0.0);
    ra.release(g);
    CHECK(ra.offsets()[il] < 0.0);
  }
  CHECK(toggles == 1);
  CHECK(xl.low_voltage());
  // leaving the band above, just outside it: a genuine crossing back
  scale_v2(*sim, z, vl + (2.0 * tol));
  pb.roots(0.0, z, g);
  ra.apply(g);
  CHECK(g[il] > 0.0);
  CHECK(pb.update_modes(0.0, z));
  CHECK_FALSE(xl.low_voltage());
  pb.set_mode_hold_tol(0.0);
}

TEST_CASE(
    "exp_recovery_load: a voltage hovering at vlow switches once")  // NOLINT
{
  // the same gap ExpLoad had: vlow re-derived from the sign
  auto net = parse_network_case(k_load_net);
  auto dyn = parse_dynamic_system(
      R"({"gencls_array": [{"uid": 1, "name": "c1", "generator": 1,
           "mbase": 200, "h": 3.0, "xdp": 0.2}],
          "exp_recovery_load_array": [{"uid": 1, "name": "r2",
           "demand": 1, "tp": 5, "tq": 3, "alpha_s": 0, "alpha_t": 2,
           "beta_s": 0, "beta_t": 2, "vlow": 0.7}]})");
  REQUIRE_MESSAGE(net.has_value(), gtopt::stab::test::error_of(net));
  REQUIRE_MESSAGE(dyn.has_value(), gtopt::stab::test::error_of(dyn));
  auto sim = Simulation::build(*net, *dyn);
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  ExpRecoveryLoadDae* rl = nullptr;
  for (const auto& d : (*sim)->problem().devices()) {
    if (auto* r = dynamic_cast<ExpRecoveryLoadDae*>(d.get())) {
      rl = r;
    }
  }
  REQUIRE(rl != nullptr);
  auto& pb = (*sim)->problem();
  std::vector<double> z((*sim)->initial_state().begin(),
                        (*sim)->initial_state().end());
  CHECK(rl->root_policy(0).kind == RootHold::hold);
  CHECK_FALSE(rl->low_voltage());
  CHECK(rl->root_hold_sign(0) == 1);
  const gtopt::stab::test::Hover h {
      .pb = &pb,
      .z = &z,
      .root = gtopt::stab::test::global_root(pb, rl, 0),
      .place = [&](double x) { scale_v2(**sim, z, 0.7 + x); },
      .in_mode = [&] { return rl->low_voltage(); },
      .enter = -1e-6,
  };
  gtopt::stab::test::check_hover_holds(h);
  CHECK(rl->root_hold_sign(0) == 1);  // back above vlow
  CHECK(gtopt::stab::test::hover_toggles_without_hold(h) >= 19);
}

TEST_CASE("zip_load: no root, hard or smooth pq_break")  // NOLINT
{
  // The PQBRAK break below vlow is no mode switch: hard is a C0 kink of
  // I(V) inside phi, smooth the C1 curve; neither registers a root, so
  // there is no hold policy to declare.  A root added later must declare
  // one (DaeDevice::root_policy, test_root_policy.cpp).
  for (const char* brk : {"hard", "smooth"}) {
    CAPTURE(brk);
    auto net = parse_network_case(k_load_net);
    auto dyn = parse_dynamic_system(std::format(
        R"({{"gencls_array": [{{"uid": 1, "name": "c1", "generator": 1,
             "mbase": 200, "h": 3.0, "xdp": 0.2}}],
            "zip_load_array": [{{"uid": 1, "name": "z2", "demand": 1,
             "pz": 0.2, "pi": 0.3, "pp": 0.5, "qz": 0.2, "qi": 0.3,
             "qp": 0.5, "pq_break": "{}"}}]}})",
        brk));
    REQUIRE_MESSAGE(net.has_value(), gtopt::stab::test::error_of(net));
    REQUIRE_MESSAGE(dyn.has_value(), gtopt::stab::test::error_of(dyn));
    auto sim = Simulation::build(*net, *dyn);
    REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
    int zips = 0;
    for (const auto& d : (*sim)->problem().devices()) {
      if (dynamic_cast<const ZipLoadDae*>(d.get()) != nullptr) {
        ++zips;
        CHECK(d->num_roots() == 0);
      }
    }
    CHECK(zips == 1);
  }
}

TEST_CASE("exp_load: every exponent form against the law")  // NOLINT
{
  // 0, 1, 2: the forms without a pow; 1.3: the general one.  P, Q and
  // the connected share change after the load flow and must be read at
  // each evaluation, not cached with the voltage factors
  for (const double np : {0.0, 1.0, 2.0, 1.3}) {
    for (const double nq : {0.0, 1.0, 2.0, 1.3}) {
      CAPTURE(np);
      CAPTURE(nq);
      auto sim = build_load(dyn_load(exp_load(np, nq)));
      auto& xl = exp_device(*sim);
      const std::vector<double> z0(sim->initial_state().begin(),
                                   sim->initial_state().end());
      const double v0 = vmag(*sim, z0);
      const auto check = [&](Complex s0, double share)
      {
        for (const double m : {0.5, 0.75, 0.95, 1.2}) {
          CAPTURE(m);
          auto z = z0;
          scale_v2(*sim, z, m);
          (void)sim->problem().update_modes(0.0, z);
          const double vx = std::max(m, 0.7);  // constant impedance below
          const double k = (m / vx) * (m / vx) * share;
          const auto s = xl.power(z);
          CHECK(s.real()
                == doctest::Approx(s0.real() * k * std::pow(vx / v0, np))
                       .epsilon(1e-12));
          CHECK(s.imag()
                == doctest::Approx(s0.imag() * k * std::pow(vx / v0, nq))
                       .epsilon(1e-12));
          check_fd_load(*sim, z);
        }
      };
      check(Complex {0.8, 0.3}, 1.0);
      xl.set_scale(0.6);
      check(Complex {0.8, 0.3}, 0.6);
      xl.set_operating_power(Complex {0.5, -0.1});
      check(Complex {0.5, -0.1}, 0.6);
    }
  }
}

TEST_CASE("zip_load: every share against the law, and its Jacobian")  // NOLINT
{
  struct Mix
  {
    double pz, pi, pp, qz, qi, qp;
  };
  for (const char* brk : {"hard", "smooth"}) {
    for (const auto& x :
         {
             Mix {.pz = 1.0, .pi = 0, .pp = 0, .qz = 1.0, .qi = 0, .qp = 0},
             Mix {.pz = 0, .pi = 1.0, .pp = 0, .qz = 1.0, .qi = 0, .qp = 0},
             Mix {.pz = 0, .pi = 0, .pp = 1.0, .qz = 0, .qi = 0, .qp = 1.0},
             Mix {.pz = 0.2,
                  .pi = 0.3,
                  .pp = 0.5,
                  .qz = 0.5,
                  .qi = 0.4,
                  .qp = 0.1},
         })
    {
      CAPTURE(brk);
      CAPTURE(x.pz);
      CAPTURE(x.pi);
      auto net = parse_network_case(k_load_net);
      auto dyn = parse_dynamic_system(std::format(
          R"({{"gencls_array": [{{"uid": 1, "name": "c1", "generator": 1,
             "mbase": 200, "h": 3.0, "xdp": 0.2}}],
            "zip_load_array": [{{"uid": 1, "name": "z2", "demand": 1,
             "pz": {}, "pi": {}, "pp": {}, "qz": {}, "qi": {},
             "qp": {}, "pq_break": "{}"}}]}})",
          x.pz,
          x.pi,
          x.pp,
          x.qz,
          x.qi,
          x.qp,
          brk));
      REQUIRE_MESSAGE(net.has_value(), gtopt::stab::test::error_of(net));
      REQUIRE_MESSAGE(dyn.has_value(), gtopt::stab::test::error_of(dyn));
      auto sim = Simulation::build(*net, *dyn);
      REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
      ZipLoadDae* load = nullptr;
      for (const auto& d : (*sim)->problem().devices()) {
        if (auto* p = dynamic_cast<ZipLoadDae*>(d.get())) {
          load = p;
        }
      }
      REQUIRE(load != nullptr);
      const std::vector<double> z0((*sim)->initial_state().begin(),
                                   (*sim)->initial_state().end());
      const double v0 = vmag(**sim, z0);
      constexpr double vlow = 0.7;
      // consumed share of P0 (Q0) at |V| = m
      const auto law = [&](double pz, double pi, double pp, double m)
      {
        const double u = m / vlow;
        double kp = 1.0;  // of the constant-power share
        double ki = m / v0;  // of the constant-current share
        if (m < vlow) {
          ki = (vlow / v0) * u * u;
          kp = u * u;
          if (std::string_view {brk} == "smooth") {
            kp = u >= 0.5 ? 1.0 - (2.0 * (u - 1.0) * (u - 1.0)) : 2.0 * u * u;
          }
        }
        return (pz * (m / v0) * (m / v0)) + (pi * ki) + (pp * kp);
      };
      for (const double share : {1.0, 0.4}) {
        load->set_scale(share);
        for (const double m : {0.2, 0.5, 0.95, 1.2}) {
          CAPTURE(m);
          auto z = z0;
          scale_v2(**sim, z, m);
          const auto ir = static_cast<std::size_t>((*sim)->var_index("B2.vr"));
          const auto ii = static_cast<std::size_t>((*sim)->var_index("B2.vi"));
          const Complex v {z[ir], z[ii]};
          const Complex s = v * std::conj(load->current(z));
          CHECK(s.real()
                == doctest::Approx(0.8 * share * law(x.pz, x.pi, x.pp, m))
                       .epsilon(1e-12));
          CHECK(s.imag()
                == doctest::Approx(0.3 * share * law(x.qz, x.qi, x.qp, m))
                       .epsilon(1e-12));
          check_fd_load(**sim, z);
        }
      }
    }
  }
}

TEST_CASE("exp_load: both roots declare the hold policy")  // NOLINT
{
  auto sim = build_load(dyn_load(
      R"({"uid": 1, "name": "x2", "demand": 1, "np": 1.3, "nq": 2.4,
          "vhigh": 1.1})"));
  auto& xl = exp_device(*sim);
  REQUIRE(xl.num_roots() == 2);
  for (int k = 0; k < 2; ++k) {
    CHECK(xl.root_policy(k).kind == RootHold::hold);
    CHECK_FALSE(xl.root_policy(k).reason.empty());
  }
}

TEST_CASE("exp_load: bus frequency and the kpf damping")  // NOLINT
{
  // a 10 MW load step on the classical machine (D = 0, no governor):
  // the frequency falls; the washout follows the machine speed, and a
  // positive kpf sheds load as it falls
  const std::string step =
      R"({"uid": 1, "name": "s", "time": 0.1, "type": "load_step",
          "bus": 2, "g": 0.1, "b": 0.0})";
  std::array<double, 2> dw_end {};
  for (int with = 0; with < 2; ++with) {
    const double kpf = with != 0 ? 2.0 : 0.0;
    auto sim = build_load(dyn_load(exp_load(1.0, 2.0, kpf, 1e-9), step));
    SimulationOptions opts;
    opts.t_end = 2.0;
    opts.output_dt = 0.01;
    Trajectory traj;
    auto rep = sim->run(opts, traj);
    REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
    const auto& z = traj.z.back();
    const double dw = z[static_cast<std::size_t>(traj.column("G1.dw"))];
    auto& xl = exp_device(*sim);
    const double df = xl.frequency_deviation(z);
    CHECK(dw < -1e-3);
    // washout of a ramping angle: Δf lags the speed by Tf·d(dw)/dt
    CHECK(df == doctest::Approx(dw).epsilon(0.02));
    const auto s = xl.power(z);
    const double v0 = vmag(*sim, traj.z.front());
    CHECK(s.real()
          == doctest::Approx(0.8 * (vmag(*sim, z) / v0) * (1.0 + (kpf * df))));
    dw_end[static_cast<std::size_t>(with)] = dw;
  }
  CHECK(dw_end[1] > dw_end[0]);  // less decline with kpf > 0
}

namespace
{

/// GENCLS at B1 and a CIM5 motor taking D2 (80 MW, 30 Mvar).
std::string dyn_motor(const std::string& extra,
                      const std::string& events,
                      double mbase = 110.0)
{
  return std::format(
             R"({{"gencls_array": [{{"uid": 1, "name": "c1", "generator": 1,
     "mbase": 1000, "h": 5.0, "xdp": 0.05}}], "cim5_array": [
     {{"uid": 1, "name": "m2", "demand": 1, "ra": 0.01, "xa": 0.1,
      "xm": 3.0, "r1": 0.03, "x1": 0.12, "mbase": {}, "h": 0.5)",
             mbase)
      + extra + "}], \"event_array\": [" + events + "]}";
}

const char* const k_double = R"(, "r2": 0.08, "x2": 0.05)";

MotorDae& motor(Simulation& sim)
{
  for (const auto& d : sim.problem().devices()) {
    if (auto* r = dynamic_cast<MotorDae*>(d.get())) {
      return *r;
    }
  }
  FAIL("no motor");
  throw std::logic_error("unreachable");
}

std::string motor_fault(double t_clear)
{
  return std::format(
      R"({{"uid": 1, "name": "f", "time": 0.2, "type": "bus_fault",
          "bus": 2, "g": 0.0, "b": -30.0}},
         {{"uid": 2, "name": "c", "time": {}, "type": "clear_fault",
          "bus": 2}})",
      t_clear);
}

}  // namespace

TEST_CASE("cim5: steady state, schema, validation")  // NOLINT
{
  for (const auto& extra : {std::string {}, std::string {k_double}}) {
    CAPTURE(extra);
    auto sim = build_load(dyn_motor(extra, ""));
    CHECK(sim->init_residual() < 1e-10);
    const auto z0 = sim->initial_state();
    auto& m = motor(*sim);
    CHECK(m.slip0() > 0.0);
    CHECK(m.slip0() < 0.1);
    CHECK(m.te(z0) == doctest::Approx(m.tm(z0)).epsilon(1e-12));
    // the load-flow S: motor + compensating shunt
    const Complex v = {z0[static_cast<std::size_t>(sim->var_index("B2.vr"))],
                       z0[static_cast<std::size_t>(sim->var_index("B2.vi"))]};
    const Complex s = v * std::conj(m.current(z0));
    CHECK(s.real() == doctest::Approx(0.8).epsilon(1e-9));
    CHECK(s.imag() == doctest::Approx(0.3).epsilon(1e-9));
    CHECK((sim->var_index("D2.e2.re") >= 0) == !extra.empty());
  }
  auto net = parse_network_case(k_load_net);
  REQUIRE(net);
  auto ok = parse_dynamic_system(dyn_motor(k_double, ""));
  REQUIRE(ok);
  CHECK(validate_case(*net, *ok).ok());
  auto bad = parse_dynamic_system(dyn_motor(
      R"(, "it": 3, "r2": 0.05, "x2": -1, "vi": 0.7, "pmult": 0)", ""));
  REQUIRE(bad);
  const auto r = validate_case(*net, *bad);
  CHECK(count_rule(r, "enum.it") == 1);
  CHECK(count_rule(r, "range.positive") >= 2);  // x2, pmult
  CHECK(count_rule(r, "ignored.vi") == 1);
  // a motor that cannot carry the load: build error
  auto weak = parse_dynamic_system(dyn_motor(R"(, "xm": 0.3, "x1": 2.0)", ""));
  REQUIRE(weak);
  CHECK_FALSE(Simulation::build(*net, *weak).has_value());
}

TEST_CASE("cim5: Jacobian vs finite differences")  // NOLINT
{
  for (const auto& extra :
       {std::string {},
        std::string {k_double},
        std::string {k_double} + R"(, "d": 2.0)",
        std::string {k_double} + R"(, "c1": 0.2, "c2": 0.3, "c3": 0.5)"})
  {
    CAPTURE(extra);
    auto sim = build_load(dyn_motor(extra, ""));
    std::vector<double> z(sim->initial_state().begin(),
                          sim->initial_state().end());
    const auto is = static_cast<std::size_t>(sim->var_index("D2.slip"));
    z[is] += 0.07;
    const auto ie = static_cast<std::size_t>(sim->var_index("D2.e1.re"));
    z[ie] += 0.03;
    scale_v2(*sim, z, 0.8);
    check_fd_load(*sim, z);
  }
}

TEST_CASE("cim5: rotation equivariance and a flat start")  // NOLINT
{
  auto sim = build_load(dyn_motor(k_double, ""));
  const auto& pb = sim->problem();
  const auto rc = rotation_check(pb, sim->initial_state(), 0.0, 1.1);
  CHECK(rc.phi_change < 1e-10);
  CHECK(rc.jr < 1e-7);
  std::vector<double> z(sim->initial_state().begin(),
                        sim->initial_state().end());
  z[static_cast<std::size_t>(sim->var_index("D2.slip"))] += 0.05;
  const auto rc2 = rotation_check(pb, z, 0.0, -2.3);
  CHECK(rc2.phi_change < 1e-10);
  CHECK(rc2.jr < 1e-7);
  SimulationOptions opts;
  opts.t_end = 3.0;
  opts.output_dt = 0.5;
  Trajectory traj;
  auto rep = sim->run(opts, traj);
  REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
  double drift = 0.0;
  for (std::size_t i = 0; i < traj.z.front().size(); ++i) {
    drift = std::max(drift, std::abs(traj.z.back()[i] - traj.z.front()[i]));
  }
  CHECK(drift < 1e-8);
}

TEST_CASE("cim5: Te hovering at Tm(0+) locked switches once")  // NOLINT
{
  // Prescribed-Te harness: at standstill (s = 1, e1 / e2 fixed) the
  // electrical torque Te = Re(e2 conj((V - e2) / zs)) is real-linear in
  // the bus voltage, so V = V0 + a·d puts Te exactly at any target.
  auto sim = build_load(dyn_motor(k_double, ""));
  auto& m = motor(*sim);
  auto& pb = sim->problem();
  CHECK(m.root_policy(0).kind == RootHold::hold);
  std::vector<double> z(sim->initial_state().begin(),
                        sim->initial_state().end());
  z[m.var_slip().pos()] = 1.0;
  const auto ir = static_cast<std::size_t>(sim->var_index("B2.vr"));
  const auto ii = static_cast<std::size_t>(sim->var_index("B2.vi"));
  const double vr0 = z[ir];
  const double vi0 = z[ii];
  const auto set_a = [&](double a)
  {
    z[ir] = vr0 * (1.0 - a);
    z[ii] = vi0 * (1.0 - a);
  };
  set_a(0.0);
  const double te0 = m.te(z);
  set_a(1.0);
  const double slope = m.te(z) - te0;  // Te(a) = te0 + a·slope
  REQUIRE(std::abs(slope) > 1e-3);
  const auto set_te = [&](double te) { set_a((te - te0) / slope); };
  // lock at V = 0 (Te < Tm(0+)), read Tm(0+) off the locked root
  set_a(1.0);
  (void)pb.update_modes(0.0, z);
  REQUIRE(m.locked());
  const int k = gtopt::stab::test::global_root(pb, &m, 0);
  std::vector<double> g(static_cast<std::size_t>(pb.num_roots()));
  pb.roots(0.0, z, g);
  const double tst = m.te(z) - g[static_cast<std::size_t>(k)];
  REQUIRE(tst > 0.0);
  // free again: Te above Tm(0+) by more than any band
  set_te(tst + 1e-3);
  (void)pb.update_modes(0.0, z);
  REQUIRE_FALSE(m.locked());
  const gtopt::stab::test::Hover h {
      .pb = &pb,
      .z = &z,
      .root = k,
      .place = [&](double x) { set_te(tst + x); },
      .in_mode = [&] { return m.locked(); },
      .enter = -1e-6,
  };
  gtopt::stab::test::check_hover_holds(h);
  CHECK(gtopt::stab::test::hover_toggles_without_hold(h) >= 19);
  // free, the speed root guards the state itself: never masked
  set_te(tst + 1e-3);
  (void)pb.update_modes(0.0, z);
  REQUIRE_FALSE(m.locked());
  CHECK(m.root_hold_sign(0) == 0);
}

TEST_CASE("cim5: a short fault recovers, a long one stalls")  // NOLINT
{
  // constant load torque, H = 0.5 s: the slip grows while the fault
  // removes the electrical torque; a 1 s fault takes it past the
  // breakdown slip, where the motor cannot re-accelerate
  std::array<double, 2> s_end {};
  std::array<double, 2> v_end {};
  for (int k = 0; k < 2; ++k) {
    const double t_clear = k == 0 ? 0.25 : 1.2;
    // mbase 60 MVA: loaded at 1.33 p.u., re-accelerates after a short
    // fault, locks at standstill after a long one
    auto sim = build_load(dyn_motor(k_double, motor_fault(t_clear), 60.0));
    SimulationOptions opts;
    opts.t_end = 4.0;
    opts.output_dt = 0.01;
    opts.dae.h_max = 0.01;
    Trajectory traj;
    auto rep = sim->run(opts, traj);
    REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
    auto& m = motor(*sim);
    s_end[static_cast<std::size_t>(k)] = m.slip(traj.z.back());
    v_end[static_cast<std::size_t>(k)] = vmag(*sim, traj.z.back());
    MESSAGE(std::format("clear {} s: slip {} -> {}, |V2| {}",
                        t_clear,
                        m.slip0(),
                        s_end[static_cast<std::size_t>(k)],
                        v_end[static_cast<std::size_t>(k)]));
    if (k == 0) {
      CHECK(s_end[0] == doctest::Approx(m.slip0()).epsilon(2e-2));
      CHECK_FALSE(m.locked());
    } else {
      CHECK(m.locked());
    }
  }
  CHECK(s_end[1] == doctest::Approx(1.0));  // stalled: locked rotor
  CHECK(v_end[1] < v_end[0] - 0.02);  // the stalled motor depresses |V|
}
