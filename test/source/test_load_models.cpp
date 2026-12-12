// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * Exponential, frequency-dependent load (`load_dae.hpp`): Jacobian vs
 * finite differences in every mode (exponential, constant impedance
 * below vlow, linear / power frequency forms), rotation equivariance,
 * the voltage exponents along a fault, the bus frequency measurement
 * against the machine speed, and the frequency damping of kpf.  CIM5
 * induction motor: steady state, FD Jacobian, rotation, recovery after a
 * short fault and stall after a long one.
 */
#include <algorithm>
#include <array>
#include <cmath>
#include <format>
#include <functional>
#include <memory>
#include <print>
#include <stdexcept>
#include <string>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt_stability/models/load_dae.hpp>
#include <gtopt_stability/validate_case.hpp>

#include "error_of.hpp"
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

TEST_CASE("exp_load: IEEE 14 frequency-dependent loads vs ANDES")  // NOLINT
{
  // ANDES 2.0.0 FLoad (P = P0 v^1.3 f^1.5, Q = Q0 v^2 f^0.5) on every
  // load, GENROU with constant Efd / Pm (swing "power", the ANDES
  // form), 30 MW shunt at bus 4 at 1.0 s; f4: ANDES adds a 1 ms lag
  const std::string dir = "andes_ieee14_fload/";
  const auto ref_file = case_path(dir + "reference/andes_fload_shunt_b4.csv");
  auto c = load_case(dir + "ieee14_fload.json", dir + "ieee14_fload.dyn.json");
  auto sim = Simulation::build(c.net, c.dyn);
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  CHECK((*sim)->init_residual() < 1e-8);
  SimulationOptions opts;
  opts.t_end = 5.0;
  opts.output_dt = 0.002;
  opts.dae.rtol = 1e-6;
  opts.dae.atol = 1e-8;
  opts.dae.h_max = 0.01;
  Trajectory traj;
  auto rep = (*sim)->run(opts, traj);
  REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
  const auto bus_v = [&](const char* b)
  {
    const int cr = traj.column(std::format("{}.vr", b));
    const int ci = traj.column(std::format("{}.vi", b));
    REQUIRE((cr >= 0 && ci >= 0));
    return [&traj, cr, ci](double t)
    { return std::hypot(traj.at(cr, t), traj.at(ci, t)); };
  };
  const auto col = [&](const std::string& name)
  {
    const int k = traj.column(name);
    REQUIRE_MESSAGE(k >= 0, name);
    return k;
  };
  // the load's frequency f = 1 + Δf, Δf from its washout state
  ExpLoadDae* load4 = nullptr;
  for (const auto& d : (*sim)->problem().devices()) {
    if (d->name() == "d4_1") {
      load4 = dynamic_cast<ExpLoadDae*>(d.get());
    }
  }
  REQUIRE(load4 != nullptr);
  const auto f4 = [&](double t)
  {
    std::vector<double> z(traj.z.front().size());
    for (std::size_t i = 0; i < z.size(); ++i) {
      z[i] = traj.at(static_cast<int>(i), t);
    }
    return 1.0 + load4->frequency_deviation(z);
  };
  const int w1 = col("g1_1.dw");
  const int w8 = col("g8_1.dw");
  struct Sig
  {
    const char* name;
    std::size_t ref_col;
    std::function<double(double)> value;
    double tol;
  };
  const std::array<Sig, 5> sigs {{
      {.name = "|V2|", .ref_col = 1, .value = bus_v("b2"), .tol = 1e-4},
      {.name = "|V4|", .ref_col = 2, .value = bus_v("b4"), .tol = 1e-4},
      {.name = "f4", .ref_col = 5, .value = f4, .tol = 3e-4},
      {.name = "w1",
       .ref_col = 7,
       .value = [&](double t) { return 1.0 + traj.at(w1, t); },
       .tol = 1e-5},
      {.name = "w8",
       .ref_col = 8,
       .value = [&](double t) { return 1.0 + traj.at(w8, t); },
       .tol = 1e-5},
  }};
  for (const auto& s : sigs) {
    CAPTURE(s.name);
    const auto ref = read_xy(ref_file, 0, s.ref_col);
    REQUIRE(ref.size() > 1000);
    double worst = 0.0;
    for (const auto& [t0, t1] :
         {std::pair {0.0, 0.999}, std::pair {1.006, 5.0}})
    {
      worst = std::max(worst, compare(ref, s.value, t0, t1).max);
    }
    std::println("| ANDES FLoad | {} | {:.2e} |", s.name, worst);
    CHECK(worst < s.tol);
  }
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

TEST_CASE("cim5: IEEE 14 motor recovery and stall vs ANDES Motor5")  // NOLINT
{
  // ANDES 2.0.0 Motor5 (PSAT double cage) at bus 4 with its load-flow
  // P, Q as a demand; fault x = 0.1 at bus 4 from 1.0 s, cleared at
  // 1.1 s (recovers) or 1.4 s (stalls; ANDES stops at 1.576 s on its
  // angle criterion)
  const std::string dir = "andes_ieee14_motor/";
  for (const char* tc : {"1.1", "1.4"}) {
    CAPTURE(tc);
    auto c =
        load_case(dir + "ieee14_motor.json", dir + "ieee14_motor.dyn.json");
    c.dyn.event_array[1].time = std::stod(tc);
    auto sim = Simulation::build(c.net, c.dyn);
    REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
    CHECK((*sim)->init_residual() < 1e-8);
    auto& m = motor(**sim);
    // the load-flow point is the motor's own: same slip, no shunt
    CHECK(m.slip0() == doctest::Approx(0.011761767631195524).epsilon(1e-6));
    CHECK(std::abs(m.b_comp()) < 1e-6);
    SimulationOptions opts;
    opts.t_end = std::string {tc} == "1.1" ? 4.0 : 1.57;
    opts.output_dt = 0.002;
    opts.dae.rtol = 1e-6;
    opts.dae.atol = 1e-8;
    opts.dae.h_max = 0.005;
    Trajectory traj;
    auto rep = (*sim)->run(opts, traj);
    REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
    const int cr = traj.column("b4.vr");
    const int ci = traj.column("b4.vi");
    const int cs = traj.column("m4.slip");
    const int cw = traj.column("g1_1.dw");
    REQUIRE((cr >= 0 && ci >= 0 && cs >= 0 && cw >= 0));
    const auto ref_file = case_path(
        std::format("{}reference/andes_motor5_fault_b4_clear{}.csv", dir, tc));
    struct Sig
    {
      const char* name;
      std::size_t ref_col;
      std::function<double(double)> value;
      double tol;
    };
    const std::array<Sig, 3> sigs {{
        {.name = "|V4|",
         .ref_col = 1,
         .value = [&](double t)
         { return std::hypot(traj.at(cr, t), traj.at(ci, t)); },
         .tol = 2e-3},
        {.name = "slip",
         .ref_col = 2,
         .value = [&](double t) { return traj.at(cs, t); },
         .tol = 2e-3},
        {.name = "w1",
         .ref_col = 6,
         .value = [&](double t) { return 1.0 + traj.at(cw, t); },
         .tol = 2e-4},
    }};
    const double t_clear = std::stod(tc);
    for (const auto& s : sigs) {
      CAPTURE(s.name);
      const auto ref = read_xy(ref_file, 0, s.ref_col);
      REQUIRE(ref.size() > 300);
      double worst = 0.0;
      for (const auto& [t0, t1] : {std::pair {0.0, 0.999},
                                   std::pair {1.006, t_clear - 0.001},
                                   std::pair {t_clear + 0.006, opts.t_end}})
      {
        worst = std::max(worst, compare(ref, s.value, t0, t1).max);
      }
      std::println(
          "| ANDES Motor5 clear {} | {} | {:.2e} |", tc, s.name, worst);
      CHECK(worst < s.tol);
    }
    if (std::string {tc} == "1.4") {
      CHECK(m.slip(traj.z.back()) > 0.25);  // stalled
    }
  }
}
