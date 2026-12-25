// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * Power-swing blocking (68) and out-of-step tripping (78), literature
 * tier: the KCL-SEK example of IEEE PSRC WG D6, "Power Swing and
 * Out-of-Step Considerations on Transmission Lines" (2005), Appendix B
 * (cases/psrc_power_swing, README there).
 *
 * Four 147 MVA units at KCL (Z-KCL 0.340∠86.3° per unit, /4) send
 * 570 MW to SEK (Thévenin 0.014∠87.4°) over two 230 kV lines
 * (0.043∠81.7°).  A three-phase fault at KCL is cleared by tripping
 * 2L299; the relay at KCL on 2L295 has the PSRC concentric rectangles
 * (outer |R| < 0.05, −0.04 < X < 0.025; inner |R| < 0.02, −0.02 < X <
 * 0.017 p.u.), a 2-cycle timer and trip on the way in (TOWI).
 *
 * The expected times come from an independent scipy integration of the
 * same reduced system (reference/psrc_reference.py, rtol 1e-11,
 * crossings by brentq; reference/psrc_reference.json):
 *  - stable (cleared in 8 cycles, CCT 0.1499 s): swing detected at
 *    outer entry + 2 cycles = 1.35848 s, released at the outer exit
 *    1.42997 s, never in the inner rectangle, no trip;
 *  - unstable (10 cycles): swing detected at 1.27444 s, inner entry and
 *    TOWI trip at 1.37389 s, 2L295 opened.
 * And on every step after the clearing the apparent impedance equals
 * the two-source formula of PSRC eq. (2), Z = E_S·Z_T/(E_S − E_R) −
 * Z_S, with E_S the machine's EMF at its own angle.
 */
#include <algorithm>
#include <cmath>
#include <complex>
#include <memory>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>

#include <doctest/doctest.h>
#include <gtopt_stability/models/network_dae.hpp>
#include <gtopt_stability/models/protection_dae.hpp>
#include <gtopt_stability/simulation.hpp>
#include <gtopt_stability/validate_case.hpp>

#include "error_of.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::load_case;

namespace
{

/// Crossing times of psrc_reference.py vs gtopt: the solvers locate the
/// region roots on different interpolants (rtol 1e-9 here).
constexpr double k_tol_s = 5e-4;
constexpr std::string_view k_oos = "oos_2L295_KCL";

const NetworkDae& psrc_network(const Simulation& sim)
{
  for (const auto& d : sim.problem().devices()) {
    if (const auto* n = dynamic_cast<const NetworkDae*>(d.get())) {
      return *n;
    }
  }
  throw std::runtime_error("no network device");
}

double psrc_time(const Simulation& sim,
                 std::string_view device,
                 std::string_view action,
                 int nth = 1)
{
  int seen = 0;
  for (const auto& e : sim.topology().events()) {
    if (e.device == device && e.action == action && ++seen == nth) {
      return e.t;
    }
  }
  return -1.0;
}

struct PsrcRun
{
  std::unique_ptr<Simulation> sim {};
  double worst_rel {0.0};  ///< max |Z − Z_two-source| / |Z| after clearing
  int samples {0};
};

PsrcRun psrc_run(std::string_view dyn, double t_clear, double t_end)
{
  auto c = load_case("psrc_power_swing/psrc_kcl_sek.json",
                     std::string {"psrc_power_swing/"} + std::string {dyn});
  REQUIRE(validate_case(c.net, c.dyn).ok());
  auto sim = Simulation::build(c.net, c.dyn);
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  const auto& net = psrc_network(**sim);
  int idelta = (*sim)->var_index("KCL_G.delta");
  if (idelta < 0) {
    idelta = (*sim)->var_index("KCL_G.gencls.delta");
  }
  REQUIRE(idelta >= 0);
  // line order of the case: 2L295 (0), 2L299 (1), Z_SEK (2)
  const auto z0 = (*sim)->initial_state();
  const Complex z_s {0.005485246, 0.084822828};
  const Complex z_l {0.006207317, 0.042549609};
  const Complex z_r {0.000635082, 0.013985588};
  const Complex i_gen = net.branch_end(0, /*from=*/true, z0).i
      + net.branch_end(1, /*from=*/true, z0).i;
  const Complex e_s0 = net.branch_end(0, /*from=*/true, z0).v + (z_s * i_gen);
  const Complex e_r = net.branch_end(2, /*from=*/false, z0).v;
  const double delta0 = z0[static_cast<std::size_t>(idelta)];
  const Complex z_t = z_s + z_l + z_r;

  PsrcRun out;
  SimulationOptions opts;
  opts.t_end = t_end;
  opts.dae.rtol = 1e-9;
  opts.dae.atol = 1e-11;
  opts.on_step = [&](double t, std::span<const double> z)
  {
    // after the clearing, while 2L295 is still in service
    if (t < 1.0 + t_clear + 1e-9 || !net.branch(0).active) {
      return;
    }
    const auto e = net.branch_end(0, /*from=*/true, z);
    if (!(std::abs(e.i) > 1e-9)) {
      return;
    }
    const Complex zz = e.v / e.i;
    const double d = z[static_cast<std::size_t>(idelta)] - delta0;
    const Complex e_s = e_s0 * std::polar(1.0, d);
    const Complex z_an = (z_t * e_s / (e_s - e_r)) - z_s;
    out.worst_rel = std::max(out.worst_rel, std::abs(zz - z_an) / std::abs(zz));
    ++out.samples;
  };
  Trajectory traj;
  auto rep = (*sim)->run(opts, traj);
  REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
  out.sim = std::move(*sim);
  return out;
}

}  // namespace

TEST_CASE("PSRC D6 App. B: a stable swing is blocked, never tripped")  // NOLINT
{
  const auto r = psrc_run("psrc_stable.dyn.json", 8.0 / 60.0, 2.5);
  const auto& sim = *r.sim;
  CHECK(r.samples > 50);
  CHECK(r.worst_rel < 1e-6);
  MESSAGE("PSRC stable: max |Z - Z_two-source|/|Z| = " << r.worst_rel);
  // fault inception: Z jumps inside the inner rectangle (a fault)
  CHECK(psrc_time(sim, k_oos, "fault") == doctest::Approx(1.0));
  // first swing: outer entry 1.32515 s + 2 cycles; out at 1.42997 s
  CHECK(std::abs(psrc_time(sim, k_oos, "swing") - 1.3584783) < k_tol_s);
  CHECK(std::abs(psrc_time(sim, k_oos, "block") - 1.3584783) < k_tol_s);
  CHECK(std::abs(psrc_time(sim, k_oos, "unblock") - 1.4299692) < k_tol_s);
  // undamped (D = 0): the next swing, one period (0.933 s) later
  CHECK(std::abs(psrc_time(sim, k_oos, "swing", 2) - (2.25829 + (2.0 / 60.0)))
        < 2e-3);
  CHECK(psrc_time(sim, k_oos, "inner") < 0.0);
  CHECK(psrc_time(sim, k_oos, "trip") < 0.0);
  CHECK(psrc_time(sim, k_oos, "slip") < 0.0);
  CHECK(psrc_time(sim, "z1_2L295_KCL", "trip") < 0.0);
}

TEST_CASE("PSRC D6 App. B: an unstable swing trips on the way in")  // NOLINT
{
  const auto r = psrc_run("psrc_unstable.dyn.json", 10.0 / 60.0, 1.6);
  const auto& sim = *r.sim;
  CHECK(r.samples > 20);
  CHECK(r.worst_rel < 1e-6);
  MESSAGE("PSRC unstable: max |Z - Z_two-source|/|Z| = " << r.worst_rel);
  const double t_swing = psrc_time(sim, k_oos, "swing");
  const double t_inner = psrc_time(sim, k_oos, "inner");
  CHECK(std::abs(t_swing - 1.2744400) < k_tol_s);
  CHECK(std::abs(t_inner - 1.3738903) < k_tol_s);
  // travel outer -> inner 0.133 s (PSRC's study: about 0.29 s)
  CHECK(t_inner - t_swing > 2.0 / 60.0);
  CHECK(psrc_time(sim, k_oos, "trip") == doctest::Approx(t_inner));
  CHECK(psrc_time(sim, k_oos, "operate") == doctest::Approx(t_inner));
  bool opened = false;
  for (const auto& e : sim.topology().events()) {
    if (e.device == k_oos && e.action == "open_branch") {
      opened = e.target == "2L295";
      CHECK(e.t == doctest::Approx(t_inner));
    }
  }
  CHECK(opened);
  CHECK(psrc_time(sim, "z1_2L295_KCL", "trip") < 0.0);
}
