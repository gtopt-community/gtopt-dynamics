// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      test_ieeeg3.cpp
 * @brief     PSS/E IEEEG3 hydro governor-turbine (block graph): steady
 *            state, validation, the Jacobian in every limiter mode, a
 *            flat start, the step response against the analytic
 *            transfer function (limits inactive), the gate rate and
 *            position limits (non-windup), and the Kundur two-area case
 *            with G4 on IEEEG3 against the same unit on HYGOV.
 *
 * Model (PSS/E Model Library, IEEEG3; IEEE Committee Report 1973):
 *   err   = Pref − Δω − (σ·g + δ·TR·s/(1 + s·TR)·g)
 *   servo = err / (TG (1 + s TP)),   non-windup in [UC, UO]
 *   g     = servo / s,               non-windup in [PMIN, PMAX]
 *   PMECH = a23 (1 + (a11 − a13 a21/a23) s TW)/(1 + a11 s TW) · g
 *
 * The analytic reference is the state-space realisation of these
 * transfer functions, integrated here by RK4 (step 1e-4 s) with the
 * simulated Δω as input, so that the comparison isolates the governor.
 */
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <expected>
#include <format>
#include <functional>
#include <memory>
#include <print>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt_stability/models/model_registry.hpp>
#include <gtopt_stability/simulation.hpp>
#include <gtopt_stability/validate_case.hpp>

#include "error_of.hpp"
#include "jacobian_fd.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::check_each_mode;
using gtopt::stab::test::fd_jacobian_mismatches;
using gtopt::stab::test::load_case;
using gtopt::stab::test::LoadedCase;

namespace
{

constexpr std::string_view k_dev = "IEEEG3 102";

/// Typical IEEEG3 data: the ideal lossless turbine of the IEEE 1973
/// report (a11 0.5, a13 1, a21 1.5, a23 1), TW 1 s, the PSS/E typical
/// servo (TG 0.05 s, TP 0.04 s, ±0.1 p.u./s) and droops (σ 0.05, δ 0.3,
/// TR 5 s).
Ieeeg3 typical()
{
  return Ieeeg3 {
      .uid = 1,
      .name = std::string {k_dev},
      .generator = 2,
      .tg = 0.05,
      .tp = 0.04,
      .uo = 0.1,
      .uc = -0.1,
      .pmax = 1.0,
      .pmin = 0.0,
      .sigma = 0.05,
      .delta = 0.3,
      .tr = 5.0,
      .tw = 1.0,
      .a11 = 0.5,
      .a13 = 1.0,
      .a21 = 1.5,
      .a23 = 1.0,
  };
}

/// The PSD test 31 three-bus case (GENROU + SEXS at bus 102 against an
/// infinite bus), its HYGOV replaced by `g`; G102 at 80 MW (Pm0 0.8
/// p.u. on its 100 MVA).  h > 0 overrides the GENROU inertia.
LoadedCase ieeeg3_case(const Ieeeg3& g = typical(), double h = 0.0)
{
  auto c =
      load_case("psse_hygov/psse_hygov.json", "psse_hygov/psse_hygov.dyn.json");
  c.dyn.event_array.clear();
  c.dyn.hygov_array.clear();
  c.dyn.ieeeg3_array.push_back(g);
  for (auto& gen : c.net.generator_array) {
    if (gen.name == "G102") {
      gen.pgen = 80.0;
    }
  }
  if (h > 0.0) {
    c.dyn.genrou_array.front().h = h;
  }
  return c;
}

Event pref_step(gtopt::Uid uid, double time, double delta)
{
  return Event {
      .uid = uid,
      .name = std::format("pref{}", uid),
      .time = time,
      .type = "reference_change",
      .generator = 2,
      .ref = std::string {"pref"},
      .value = delta,
      .mode = std::string {"delta"},
  };
}

std::unique_ptr<Simulation> build(const LoadedCase& c)
{
  auto sim = Simulation::build(c.net, c.dyn);
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  return std::move(*sim);
}

double value(const Simulation& s, std::string_view name)
{
  const int i = s.var_index(name);
  REQUIRE_MESSAGE(i >= 0, name);
  return s.initial_state()[static_cast<std::size_t>(i)];
}

std::string var(std::string_view state)
{
  return std::format("{}.{}", k_dev, state);
}

const DaeDevice& device(const Simulation& sim, std::string_view name)
{
  for (const auto& d : sim.problem().devices()) {
    if (d->name() == name) {
      return *d;
    }
  }
  FAIL(std::format("no device {}", name));
  throw std::logic_error("unreachable");
}

int check_fd_at(Simulation& sim, const std::vector<double>& z)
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

Trajectory run(Simulation& sim,
               double t_end,
               double output_dt,
               bool tight = false)
{
  SimulationOptions opts;
  opts.t_end = t_end;
  opts.output_dt = output_dt;
  if (tight) {
    opts.dae.rtol = 1e-7;
    opts.dae.atol = 1e-9;
  }
  Trajectory traj;
  auto rep = sim.run(opts, traj);
  REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
  return traj;
}

int column(const Trajectory& traj, std::string_view name)
{
  const int c = traj.column(name);
  REQUIRE_MESSAGE(c >= 0, name);
  return c;
}

/// The analytic reference: deviations from the steady state of the
/// linear IEEEG3 (limits inactive), u(t) = Δpref(t) − Δω(t).
struct Reference
{
  std::vector<double> t {};
  std::vector<double> gate {};
  std::vector<double> pm {};
};

Reference reference(const Ieeeg3& p,
                    const std::function<double(double)>& u,
                    double t_end,
                    double h = 1e-4)
{
  // x = (servo v, gate g, dashpot x_d, water x_w), all deviations;
  // washout T x_d' = k g − x_d, out (k g − x_d)/T, k = δ TR, T = TR;
  // lead-lag T2 x_w' = a23 g − x_w, pm = (1 − a) x_w + a a23 g
  const double k = p.delta * p.tr;
  const double t1 = (p.a11 - (p.a13 * p.a21 / p.a23)) * p.tw;
  const double t2 = p.a11 * p.tw;
  const double a = t1 / t2;
  using X = std::array<double, 4>;
  const auto f = [&](double t, const X& x) -> X
  {
    const double fb = (p.sigma * x[1]) + (((k * x[1]) - x[2]) / p.tr);
    const double err = u(t) - fb;
    return {
        ((err / p.tg) - x[0]) / p.tp,
        x[0],
        ((k * x[1]) - x[2]) / p.tr,
        ((p.a23 * x[1]) - x[3]) / t2,
    };
  };
  Reference r;
  X x {};
  const auto n = static_cast<std::size_t>(std::llround(t_end / h));
  for (std::size_t i = 0; i <= n; ++i) {
    const double t = static_cast<double>(i) * h;
    r.t.push_back(t);
    r.gate.push_back(x[1]);
    r.pm.push_back(((1.0 - a) * x[3]) + (a * p.a23 * x[1]));
    const X k1 = f(t, x);
    X y {};
    for (std::size_t j = 0; j < 4; ++j) {
      y[j] = x[j] + (0.5 * h * k1[j]);
    }
    const X k2 = f(t + (0.5 * h), y);
    for (std::size_t j = 0; j < 4; ++j) {
      y[j] = x[j] + (0.5 * h * k2[j]);
    }
    const X k3 = f(t + (0.5 * h), y);
    for (std::size_t j = 0; j < 4; ++j) {
      y[j] = x[j] + (h * k3[j]);
    }
    const X k4 = f(t + h, y);
    for (std::size_t j = 0; j < 4; ++j) {
      x[j] += h / 6.0 * (k1[j] + (2.0 * k2[j]) + (2.0 * k3[j]) + k4[j]);
    }
  }
  return r;
}

double interp(const std::vector<double>& t,
              const std::vector<double>& y,
              double tq)
{
  const auto it = std::ranges::lower_bound(t, tq);
  if (it == t.begin()) {
    return y.front();
  }
  if (it == t.end()) {
    return y.back();
  }
  const auto i = static_cast<std::size_t>(it - t.begin());
  const double w = (tq - t[i - 1]) / (t[i] - t[i - 1]);
  return ((1.0 - w) * y[i - 1]) + (w * y[i]);
}

}  // namespace

TEST_CASE("IEEEG3: steady state, registry, validation")  // NOLINT
{
  const auto* kind = find_model_kind("ieeeg3");
  REQUIRE(kind != nullptr);
  CHECK(kind->build != nullptr);
  CHECK(kind->role == ModelRole::governor);
  CHECK(kind->validation == "analytic");
  CHECK(kind->array == "ieeeg3_array");

  SUBCASE("gate0 = Pm0/a23, Pref = σ·gate0, every derivative zero")
  {
    for (const double a23 : {1.0, 1.25}) {
      CAPTURE(a23);
      auto g = typical();
      g.a23 = a23;
      auto sim = build(ieeeg3_case(g));
      CHECK(sim->init_residual() < 1e-9);
      const auto& pb = sim->problem();
      std::vector<double> zdot(static_cast<std::size_t>(pb.size()));
      pb.derivatives(0.0, sim->initial_state(), zdot);
      CHECK(std::ranges::max(zdot, {}, [](double x) { return std::abs(x); })
            == doctest::Approx(0.0).epsilon(1e-10));
      const double gate0 = 0.8 / a23;
      CHECK(value(*sim, var("pm")) == doctest::Approx(0.8).epsilon(1e-8));
      CHECK(value(*sim, var("gate")) == doctest::Approx(gate0).epsilon(1e-8));
      CHECK(value(*sim, var("servo")) == doctest::Approx(0.0).scale(1.0));
      // the dashpot washout stores δ·TR·gate0, the water lag a23·gate0
      CHECK(value(*sim, var("xd"))
            == doctest::Approx(0.3 * 5.0 * gate0).epsilon(1e-8));
      CHECK(value(*sim, var("xw")) == doctest::Approx(0.8).epsilon(1e-8));
      const auto pref = device(*sim, k_dev).reference("pref");
      CHECK(pref.value_or(-1.0) == doctest::Approx(0.05 * gate0).epsilon(1e-8));
    }
  }

  SUBCASE("a gate outside [PMIN, PMAX] at the operating point is refused")
  {
    auto g = typical();
    g.pmax = 0.7;  // gate0 = 0.8
    auto sim = Simulation::build(ieeeg3_case(g).net, ieeeg3_case(g).dyn);
    CHECK_FALSE(sim.has_value());
  }

  SUBCASE("validate_case")
  {
    const auto c = ieeeg3_case();
    {
      const auto r = validate_case(c.net, c.dyn);
      CHECK_MESSAGE(r.ok(), error_text(r));
    }
    const auto rejected = [&](const std::function<void(Ieeeg3&)>& f)
    {
      auto bad = c;
      f(bad.dyn.ieeeg3_array.front());
      return !validate_case(bad.net, bad.dyn).ok();
    };
    CHECK(rejected([](Ieeeg3& g) { g.tg = 0.0; }));
    CHECK(rejected([](Ieeeg3& g) { g.tp = -0.1; }));
    CHECK(rejected([](Ieeeg3& g) { g.uo = 0.0; }));
    CHECK(rejected([](Ieeeg3& g) { g.uc = 0.1; }));  // closing: < 0
    CHECK(rejected([](Ieeeg3& g) { g.pmin = 1.5; }));  // > pmax
    CHECK(rejected([](Ieeeg3& g) { g.sigma = -0.05; }));
    CHECK(rejected(
        [](Ieeeg3& g)
        {
          g.sigma = 0.0;
          g.delta = 0.0;
        }));
    CHECK(rejected([](Ieeeg3& g) { g.tr = 0.0; }));
    CHECK(rejected([](Ieeeg3& g) { g.tw = 0.0; }));
    CHECK(rejected([](Ieeeg3& g) { g.a11 = 0.0; }));
    CHECK(rejected([](Ieeeg3& g) { g.a23 = 0.0; }));
    CHECK(rejected([](Ieeeg3& g) { g.a13 = std::nan(""); }));
    CHECK_FALSE(rejected([](Ieeeg3& g) { g.tp = 0.0; }));  // algebraic
    CHECK_FALSE(rejected([](Ieeeg3& g) { g.sigma = 0.0; }));  // isochronous
    {
      auto two = c;  // one governor per machine
      two.dyn.ieeeg3_array.push_back(typical());
      two.dyn.ieeeg3_array.back().uid = 2;
      CHECK_FALSE(validate_case(two.net, two.dyn).ok());
    }
  }
}

TEST_CASE("IEEEG3: Jacobian in every mode, flat start")  // NOLINT
{
  const auto c = ieeeg3_case();
  {
    auto sim = build(c);
    std::vector<double> z(sim->initial_state().begin(),
                          sim->initial_state().end());
    CHECK(check_fd_at(*sim, z) == 0);
    for (std::size_t i = 0; i < z.size(); ++i) {
      const double u = std::sin((1.3 * static_cast<double>(i)) + 0.7);
      z[i] += 0.005 * u * std::max(0.1, std::abs(z[i]));
    }
    CHECK(check_fd_at(*sim, z) == 0);
  }
  // the servo velocity limits [UC, UO] and the gate limits [PMIN, PMAX]
  // (non-windup, two roots each), forced on via their roots
  const int n = check_each_mode(
      [&] -> std::expected<std::unique_ptr<Simulation>, std::string>
      { return Simulation::build(c.net, c.dyn); },
      k_dev);
  CHECK(n >= 4);
  // no drift over 10 s flat
  auto sim = build(c);
  const auto traj = run(*sim, 10.0, 0.5);
  double drift = 0.0;
  for (const auto& zs : traj.z) {
    for (std::size_t i = 0; i < zs.size(); ++i) {
      drift = std::max(drift, std::abs(zs[i] - traj.z.front()[i]));
    }
  }
  CHECK(drift < 1e-8);
}

TEST_CASE("IEEEG3: step response vs the analytic transfer function")  // NOLINT
{
  // Pref step of 0.005 p.u. at 0.5 s, limits out of reach (UO / UC ±10,
  // PMAX 2); TR = 1 s so that the slow closed-loop pole of the dashpot,
  // σ/((σ + δ) TR) = 0.143 1/s, settles within the 60 s run.  H = 1e6
  // keeps Δω < 1e-5 and the reference takes the simulated Δω anyway.
  constexpr double k_step = 0.005;
  constexpr double k_t0 = 0.5;
  constexpr double k_end = 60.0;
  for (const double a21 : {1.5, 0.4}) {
    CAPTURE(a21);
    auto g = typical();
    g.uo = 10.0;
    g.uc = -10.0;
    g.pmax = 2.0;
    g.tr = 1.0;
    g.a21 = a21;
    auto c = ieeeg3_case(g, 1e6);
    c.dyn.event_array = {pref_step(1, k_t0, k_step)};
    auto sim = build(c);
    const double gate0 = value(*sim, var("gate"));
    const double pm0 = value(*sim, var("pm"));
    const auto traj = run(*sim, k_end, 0.002, /*tight=*/true);
    const int cg = column(traj, var("gate"));
    const int cp = column(traj, var("pm"));
    const int cw = column(traj, "G102.dw");
    double dw_max = 0.0;
    for (const auto& z : traj.z) {
      dw_max = std::max(dw_max, std::abs(z[static_cast<std::size_t>(cw)]));
    }
    CHECK(dw_max < 1e-5);
    const auto u = [&](double t)
    {
      const double tt = t + k_t0;
      return k_step - traj.at(cw, std::min(tt, k_end));
    };
    const auto ref = reference(g, u, k_end - k_t0);
    // the trajectory against the reference over the whole run
    double err_g = 0.0;
    double err_p = 0.0;
    double ref_pm_min = 0.0;
    double sim_pm_min = 0.0;
    for (int i = 0; i < 5950; ++i) {  // every 0.01 s of the 59.5 s
      const double t = k_t0 + (0.01 * i);
      const double rg = interp(ref.t, ref.gate, t - k_t0);
      const double rp = interp(ref.t, ref.pm, t - k_t0);
      const double sg = traj.at(cg, t) - gate0;
      const double sp = traj.at(cp, t) - pm0;
      err_g = std::max(err_g, std::abs(sg - rg));
      err_p = std::max(err_p, std::abs(sp - rp));
      ref_pm_min = std::min(ref_pm_min, rp);
      sim_pm_min = std::min(sim_pm_min, sp);
    }
    // the steady-state gain a23/σ (gate 1/σ)
    const double dg_end = traj.at(cg, k_end) - gate0;
    const double dp_end = traj.at(cp, k_end) - pm0;
    MESSAGE(std::format(
        "a21 {}: |Δgate − ref| {:.2e}, |ΔPm − ref| {:.2e}, ΔPm min {:.4e} "
        "(ref {:.4e}), ΔPm end {:.6f} (a23/σ·ΔPref {:.6f})",
        a21,
        err_g,
        err_p,
        sim_pm_min,
        ref_pm_min,
        dp_end,
        g.a23 / g.sigma * k_step));
    CHECK(err_g < 2e-4);
    CHECK(err_p < 3e-4);
    CHECK(dg_end == doctest::Approx(k_step / g.sigma).epsilon(2e-3));
    CHECK(dp_end == doctest::Approx(g.a23 / g.sigma * k_step).epsilon(2e-3));
    // the non-minimum-phase dip: PMECH first moves against the gate
    // when a13·a21/a11 > a23 (the water column's high-frequency gain
    // (a11 a23 − a13 a21)/a11 < 0; ideal turbine: −2), not otherwise
    if (g.a13 * g.a21 / g.a11 > g.a23) {
      CHECK(sim_pm_min < -1e-3);
      CHECK(sim_pm_min == doctest::Approx(ref_pm_min).epsilon(0.02));
      // the dip is over within a few a11·TW: PMECH back above pm0
      CHECK(traj.at(cp, k_t0 + (4.0 * g.a11 * g.tw)) > pm0);
    } else {
      CHECK(sim_pm_min > -1e-6);
    }
  }
}

TEST_CASE("IEEEG3: gate velocity and position limits, non-windup")  // NOLINT
{
  // δ = 0 (permanent droop only, err = Pref − σ·gate) and H = 1e6 (Δω ≈
  // 0): Pref +0.05 at 0.5 s, the gate wants 0.8 + 0.05/σ = 1.8 -> opens
  // at UO = 0.1 p.u./s and stops at PMAX = 1; Pref −0.05 at 10 s: the
  // gate leaves PMAX at once (non-windup: nothing integrated past the
  // limit), closes at UC = −0.1 p.u./s to 0.9 (the servo leaves UC
  // when σ (gate − 0.8)/TG < 0.1) and settles at 0.8 (τ = TG/σ = 1 s).
  auto g = typical();
  g.delta = 0.0;
  auto c = ieeeg3_case(g, 1e6);
  c.dyn.event_array = {pref_step(1, 0.5, 0.05), pref_step(2, 10.0, -0.05)};
  auto sim = build(c);
  const auto traj = run(*sim, 20.0, 0.01);
  const int cg = column(traj, var("gate"));
  const int cs = column(traj, var("servo"));
  double s_max = -1.0;
  double s_min = 1.0;
  double g_max = 0.0;
  for (const auto& z : traj.z) {
    s_max = std::max(s_max, z[static_cast<std::size_t>(cs)]);
    s_min = std::min(s_min, z[static_cast<std::size_t>(cs)]);
    g_max = std::max(g_max, z[static_cast<std::size_t>(cg)]);
  }
  MESSAGE(std::format("servo [{}, {}], gate max {}", s_min, s_max, g_max));
  // the velocity limits bind and hold the servo exactly on them
  CHECK(s_max == doctest::Approx(0.1).epsilon(1e-7));
  CHECK(s_min == doctest::Approx(-0.1).epsilon(1e-7));
  // opening at UO: 0.8 -> 1.0 in 2 s
  CHECK((traj.at(cg, 1.5) - traj.at(cg, 1.0))
        == doctest::Approx(0.05).epsilon(0.02));
  // PMAX binds, never exceeded
  CHECK(g_max <= 1.0 + 1e-7);
  CHECK(traj.at(cg, 5.0) == doctest::Approx(1.0).epsilon(1e-7));
  CHECK(traj.at(cg, 9.9) == doctest::Approx(1.0).epsilon(1e-7));
  // non-windup: the gate leaves PMAX within the servo lag (TP 0.04 s)
  CHECK(traj.at(cg, 10.3) < 1.0 - 1e-3);
  // closing at UC
  CHECK((traj.at(cg, 10.2) - traj.at(cg, 10.7))
        == doctest::Approx(0.05).epsilon(0.02));
  CHECK(traj.at(cg, 20.0) == doctest::Approx(0.8).epsilon(2e-3));
}

TEST_CASE("IEEEG3: PMIN binds")  // NOLINT
{
  {
    auto gl = typical();
    gl.delta = 0.0;
    gl.pmin = 0.5;
    gl.uc = -1.0;
    auto lo = ieeeg3_case(gl, 1e6);
    lo.dyn.event_array = {pref_step(1, 0.5, -0.05)};  // wants -0.2
    auto s = build(lo);
    const auto t2 = run(*s, 10.0, 0.01);
    const int c2 = column(t2, var("gate"));
    double g_min = 1.0;
    for (const auto& z : t2.z) {
      g_min = std::min(g_min, z[static_cast<std::size_t>(c2)]);
    }
    CHECK(g_min >= 0.5 - 1e-7);
    CHECK(t2.at(c2, 10.0) == doctest::Approx(0.5).epsilon(1e-7));
  }
}

TEST_CASE("IEEEG3: Kundur two-area, G4 hydro, load step vs HYGOV")  // NOLINT
{
  // cases/kundur_k2a/k2a_hydro_{ieeeg3,hygov}.dyn.json: G4 (700 MW on
  // 900 MVA) on IEEEG3 (σ 0.05, δ 0.3, TR 5 s, TW 1 s, ideal turbine)
  // or on HYGOV with the matching data (R 0.05, r 0.3, Tr 5 s, Tw 1 s,
  // At 1, qNL 0); G1-G3 TGOV1; +50 MW at bus 7 at 1 s.  Both share the
  // steady state (at rest h = 1, q = g: HYGOV's PMECH is the gate, as
  // IEEEG3's with a23 = 1) and the non-minimum-phase dip; the transients
  // differ (HYGOV's PI + filter vs IEEEG3's servo + dashpot).
  struct Out
  {
    double nadir {0.0};
    double t_nadir {0.0};
    double dw_end {0.0};
    double pm0 {0.0};
    double pm_min {0.0};
    double pm_end {0.0};
  };
  const auto simulate = [](std::string_view dyn) -> Out
  {
    const auto c = load_case("kundur_k2a/k2a.json",
                             std::format("kundur_k2a/{}.dyn.json", dyn));
    {
      const auto r = validate_case(c.net, c.dyn);
      CHECK_MESSAGE(r.ok(), error_text(r));
    }
    auto sim = build(c);
    CHECK(sim->init_residual() < 1e-8);
    const auto traj = run(*sim, 200.0, 0.05);
    const int cw = column(traj, "G1.dw");
    const int cp = column(traj, "G4.gov.pm");
    Out o;
    o.pm0 = traj.at(cp, 0.0);
    o.pm_min = o.pm0;
    for (std::size_t i = 0; i < traj.t.size(); ++i) {
      const double w = traj.z[i][static_cast<std::size_t>(cw)];
      if (w < o.nadir) {
        o.nadir = w;
        o.t_nadir = traj.t[i];
      }
      o.pm_min = std::min(o.pm_min, traj.z[i][static_cast<std::size_t>(cp)]);
    }
    o.dw_end = traj.at(cw, 200.0);
    o.pm_end = traj.at(cp, 200.0);
    std::println(
        "| Kundur G4 {} | nadir Δω {:.4e} p.u. at {:.2f} s | Δω(200 s) "
        "{:.4e} p.u. | Pm0 {:.4f} | Pm min {:.4f} | Pm(200 s) {:.4f} p.u. |",
        dyn,
        o.nadir,
        o.t_nadir,
        o.dw_end,
        o.pm0,
        o.pm_min,
        o.pm_end);
    return o;
  };
  const auto g3 = simulate("k2a_hydro_ieeeg3");
  const auto hy = simulate("k2a_hydro_hygov");
  // same operating point
  CHECK(g3.pm0 == doctest::Approx(hy.pm0).epsilon(1e-6));
  // the load slows the system; the hydro unit dips first (water inertia)
  CHECK(g3.nadir < -1e-4);
  CHECK(hy.nadir < -1e-4);
  CHECK(g3.pm_min < g3.pm0 - 1e-4);
  CHECK(hy.pm_min < hy.pm0 - 1e-4);
  // comparable nadirs (the TGOV1 units carry the first seconds)
  CHECK(g3.nadir == doctest::Approx(hy.nadir).epsilon(0.25));
  // the same droop: the same steady state
  CHECK(g3.dw_end == doctest::Approx(hy.dw_end).epsilon(0.01));
  CHECK(std::abs(g3.dw_end - hy.dw_end) < 5e-6);
  CHECK(g3.pm_end == doctest::Approx(hy.pm_end).epsilon(1e-3));
  CHECK(g3.pm_end > g3.pm0);
}
