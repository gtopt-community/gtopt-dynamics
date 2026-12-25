// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      test_swing_air_gap.cpp
 * @brief     The swing forms take the air-gap power Te = Pe + Ra·|I|²
 *            (ANDES, PSS/E); the *_terminal forms keep the terminal Pe
 *
 * OMIB (cases/psd_omib, GENCLS G102 against an infinite bus) with
 * Ra > 0 and D = 0: during a bolted fault at the machine bus V = 0, so
 * Pe = 0 while the stator current I = E'∠δ / (Ra + j·X'd) keeps |I|
 * constant and Te = Ra·|E'|² / (Ra² + X'd²) stays constant.  The speed
 * then follows a closed form: 2H·Δω' = Pm0 − Te (power) or Pm0 (power
 * terminal), Pm0 = Te0 = Pe0 + Ra·|I0|² (Pe0 in the terminal form); the
 * torque forms divide Pm0 by 1 + Δω (a scalar ODE, RK4 here).
 */
#include <cmath>
#include <complex>
#include <format>
#include <stdexcept>
#include <string>

#include <doctest/doctest.h>
#include <gtopt_stability/models/machine_dae.hpp>
#include <gtopt_stability/models/network_dae.hpp>
#include <gtopt_stability/simulation.hpp>
#include <gtopt_stability/validate_case.hpp>

#include "error_of.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::load_case;

namespace
{

constexpr double k_ra = 0.02;
constexpr double k_xdp = 0.2995;
constexpr double k_h = 3.148;
constexpr double k_t_fault = 1.0;
constexpr double k_t_end = 1.05;

const NetworkDae& swing_network(const Simulation& sim)
{
  for (const auto& d : sim.problem().devices()) {
    if (const auto* n = dynamic_cast<const NetworkDae*>(d.get())) {
      return *n;
    }
  }
  throw std::runtime_error("no network device");
}

int swing_var(const Simulation& sim, std::string_view what)
{
  for (const auto& n :
       {std::format("G102.{}", what), std::format("G102.gencls.{}", what)})
  {
    if (const int i = sim.var_index(n); i >= 0) {
      return i;
    }
  }
  return -1;
}

struct SwingRun
{
  double dw_end {0.0};  ///< Δω at k_t_end
  double pe0 {0.0};
  double i0_sq {0.0};  ///< |I0|² [p.u.]
  double e_sq {0.0};  ///< |E'|² [p.u.]
};

SwingRun run_omib(const std::string& form, double ra, bool fault)
{
  auto c = load_case("psd_omib/omib.json", "psd_omib/omib.dyn.json");
  for (auto& g : c.dyn.gencls_array) {
    if (g.generator == 102) {
      g.ra = ra;
      g.d = 0.0;
      g.swing = form;
    }
  }
  c.dyn.event_array.clear();
  if (fault) {
    c.dyn.event_array = {
        Event {.uid = 1,
               .name = "fault_102",
               .time = k_t_fault,
               .type = "bus_fault",
               .bus = 102,
               .g = 1e9},
    };
  }
  REQUIRE(validate_case(c.net, c.dyn).ok());
  auto sim = Simulation::build(c.net, c.dyn);
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  const int idw = swing_var(**sim, "dw");
  REQUIRE(idw >= 0);
  // the stator current and the EMF at t = 0 (mbase = s_base = 100)
  const auto& net = swing_network(**sim);
  const auto z0 = (*sim)->initial_state();
  const Complex i0 = net.branch_end(0, /*from=*/false, z0).i
      + net.branch_end(1, /*from=*/false, z0).i;
  const Complex v0 = net.branch_end(0, /*from=*/false, z0).v;
  const Complex e = v0 + (Complex {ra, k_xdp} * i0);
  SwingRun out {
      .pe0 = (v0 * std::conj(i0)).real(),
      .i0_sq = std::norm(i0),
      .e_sq = std::norm(e),
  };
  SimulationOptions opts;
  opts.t_end = k_t_end;
  opts.dae.rtol = 1e-10;
  opts.dae.atol = 1e-12;
  Trajectory traj;
  auto rep = (*sim)->run(opts, traj);
  REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
  REQUIRE_FALSE(traj.z.empty());
  CHECK(traj.t.back() == doctest::Approx(k_t_end));
  out.dw_end = traj.z.back()[static_cast<std::size_t>(idw)];
  return out;
}

/// Δω after `tau` of 2H·x' = pm/(1+x) − te (torque) by RK4.
double torque_dw(double pm, double te, double tau)
{
  constexpr int n = 20000;
  const double h = tau / n;
  const auto f = [&](double x)
  { return ((pm / (1.0 + x)) - te) / (2.0 * k_h); };
  double x = 0.0;
  for (int k = 0; k < n; ++k) {
    const double k1 = f(x);
    const double k2 = f(x + (0.5 * h * k1));
    const double k3 = f(x + (0.5 * h * k2));
    const double k4 = f(x + (h * k3));
    x += h * (k1 + (2.0 * k2) + (2.0 * k3) + k4) / 6.0;
  }
  return x;
}

}  // namespace

TEST_CASE("swing forms: parse, validate")  // NOLINT
{
  CHECK(parse_swing("pss_e") == SwingForm::pss_e);
  CHECK(parse_swing("torque") == SwingForm::torque);
  CHECK(parse_swing("power") == SwingForm::power);
  CHECK(parse_swing("torque_terminal") == SwingForm::torque_terminal);
  CHECK(parse_swing("power_terminal") == SwingForm::power_terminal);
  CHECK_FALSE(parse_swing("terminal").has_value());
  CHECK(swing_air_gap(SwingForm::pss_e));
  CHECK(swing_air_gap(SwingForm::torque));
  CHECK(swing_air_gap(SwingForm::power));
  CHECK_FALSE(swing_air_gap(SwingForm::torque_terminal));
  CHECK_FALSE(swing_air_gap(SwingForm::power_terminal));

  auto c = load_case("psd_omib/omib.json", "psd_omib/omib.dyn.json");
  for (const auto* f : {"torque_terminal", "power_terminal"}) {
    c.dyn.gencls_array[1].swing = std::string {f};
    CHECK(validate_case(c.net, c.dyn).ok());
  }
  c.dyn.gencls_array[1].swing = std::string {"terminal"};
  CHECK(count_rule(validate_case(c.net, c.dyn), "enum.swing") == 1);
  c.dyn.gencls_array[1].swing = std::string {"power"};
  c.dyn.options.swing = std::string {"air_gap"};
  CHECK(count_rule(validate_case(c.net, c.dyn), "enum.swing") == 1);
}

TEST_CASE("swing forms: air-gap Te during a bolted fault, Ra > 0")  // NOLINT
{
  const double tau = k_t_end - k_t_fault;
  const double te_fault = k_ra * (1.0 / ((k_ra * k_ra) + (k_xdp * k_xdp)));

  SUBCASE("power: 2H·Δω' = Te0 − Te, Te = Ra·|E'|²/|Z|²")
  {
    const auto r = run_omib("power", k_ra, /*fault=*/true);
    const double pm0 = r.pe0 + (k_ra * r.i0_sq);
    const double want = (pm0 - (te_fault * r.e_sq)) * tau / (2.0 * k_h);
    MESSAGE("power: dw " << r.dw_end << ", closed form " << want);
    CHECK(r.dw_end == doctest::Approx(want).epsilon(1e-6));
  }
  SUBCASE("power_terminal: 2H·Δω' = Pe0 (Pe = 0 in the fault)")
  {
    const auto r = run_omib("power_terminal", k_ra, /*fault=*/true);
    const double want = r.pe0 * tau / (2.0 * k_h);
    CHECK(r.dw_end == doctest::Approx(want).epsilon(1e-6));
  }
  SUBCASE("torque: 2H·Δω' = Te0/(1+Δω) − Te")
  {
    const auto r = run_omib("torque", k_ra, /*fault=*/true);
    const double pm0 = r.pe0 + (k_ra * r.i0_sq);
    const double want = torque_dw(pm0, te_fault * r.e_sq, tau);
    CHECK(r.dw_end == doctest::Approx(want).epsilon(1e-6));
  }
  SUBCASE("torque_terminal: 2H·Δω' = Pe0/(1+Δω)")
  {
    const auto r = run_omib("torque_terminal", k_ra, /*fault=*/true);
    const double want = torque_dw(r.pe0, 0.0, tau);
    CHECK(r.dw_end == doctest::Approx(want).epsilon(1e-6));
  }
  SUBCASE("the copper loss decelerates: power below power_terminal")
  {
    const auto a = run_omib("power", k_ra, /*fault=*/true);
    const auto b = run_omib("power_terminal", k_ra, /*fault=*/true);
    CHECK(a.dw_end < b.dw_end);
  }
}

TEST_CASE("swing forms: Ra = 0 or no event, the forms agree")  // NOLINT
{
  SUBCASE("Ra = 0: power and power_terminal are one model")
  {
    const auto a = run_omib("power", 0.0, /*fault=*/true);
    const auto b = run_omib("power_terminal", 0.0, /*fault=*/true);
    CHECK(a.dw_end == doctest::Approx(b.dw_end).epsilon(1e-12));
    const auto c = run_omib("torque", 0.0, /*fault=*/true);
    const auto d = run_omib("torque_terminal", 0.0, /*fault=*/true);
    CHECK(c.dw_end == doctest::Approx(d.dw_end).epsilon(1e-12));
  }
  SUBCASE("Ra > 0, no event: every form starts and stays in equilibrium")
  {
    for (const auto* f :
         {"pss_e", "torque", "power", "torque_terminal", "power_terminal"})
    {
      CAPTURE(f);
      const auto r = run_omib(f, k_ra, /*fault=*/false);
      CHECK(std::abs(r.dw_end) < 1e-10);
    }
  }
}
