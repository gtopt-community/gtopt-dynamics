// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * Impedance protections, small end-to-end tier:
 *
 *  - Kundur two-area (cases/kundur_k2a, sixth-order machines with
 *    controls): a fault at B8 cleared by opening one L7-8 circuit; the
 *    apparent impedance at B7 of the other circuit against the
 *    inter-area angle δ_A − δ_B is a Möbius map, the two-machine locus
 *    Z = Z_T·u/(u − 1) − Z_S (u = |E_S/E_R|·e^{jδ}): the least-squares
 *    fit leaves < 5 % of the swing spread;
 *  - IEEE 39 (G 09 against the system through line 28-29): the OOS
 *    element trips on the way out of the first slip with zone 1 blocked
 *    by PSB, on the way in when so set; without PSB zone 1 trips on the
 *    swing; a stable swing is blocked and released without a trip;
 *  - OMIB (cases/psd_omib: GENCLS against an infinite bus through two
 *    lines): after one line trips, the apparent impedance at the
 *    machine end of the other equals the two-machine formula
 *    Z = Z_T·E_S/(E_S − E_R) − Z_S with E_S = |E'|∠δ(t) (the machine's
 *    own state), E_R the infinite bus, Z_S = j·x'd, Z_T = Z_S + j·x_L;
 *  - the input plumbing of the CLI: the records through the side-car
 *    JSON, the validator rules, and the build errors.
 */
#include <array>
#include <cmath>
#include <complex>
#include <format>
#include <numbers>
#include <span>
#include <stdexcept>
#include <string>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt_stability/models/network_dae.hpp>
#include <gtopt_stability/models/protection_dae.hpp>
#include <gtopt_stability/protection_library.hpp>
#include <gtopt_stability/simulation.hpp>
#include <gtopt_stability/validate_case.hpp>

#include "error_of.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::load_case;
using gtopt::stab::test::LoadedCase;

namespace
{

const NetworkDae& network_of(const Simulation& sim)
{
  for (const auto& d : sim.problem().devices()) {
    if (const auto* n = dynamic_cast<const NetworkDae*>(d.get())) {
      return *n;
    }
  }
  throw std::runtime_error("no network device");
}

double time_of(const Simulation& sim,
               std::string_view device,
               std::string_view action)
{
  for (const auto& e : sim.topology().events()) {
    if (e.device == device && e.action == action) {
      return e.t;
    }
  }
  return -1.0;
}

}  // namespace

TEST_CASE("OMIB: apparent impedance follows the two-machine formula")  // NOLINT
{
  auto c = load_case("psd_omib/omib.json", "psd_omib/omib.dyn.json");
  // line 2 (bus_a 101, bus_b 102), relay at the machine end B102
  c.dyn.distance_relay_array.push_back(DistanceRelay {
      .uid = 1,
      .name = "z1_102",
      .line = 2,
      .bus = 102,
      .zone = 1,
      .unit = "line",
      .reach = 0.8,
      .monitor = true,
  });
  c.dyn.power_swing_array.push_back(PowerSwingRelay {
      .uid = 1,
      .name = "psb_102",
      .line = 2,
      .bus = 102,
      .r_outer = 0.5,
      .r_inner = 0.3,
      .monitor = true,
  });
  REQUIRE(validate_case(c.net, c.dyn).ok());
  auto sim = Simulation::build(c.net, c.dyn);
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  const auto& net = network_of(**sim);
  int idelta = (*sim)->var_index("G102.delta");
  if (idelta < 0) {
    idelta = (*sim)->var_index("G102.gencls.delta");
  }
  REQUIRE(idelta >= 0);
  ImpedanceProbe probe((*sim)->problem());
  REQUIRE(probe.points().size() == 1);  // one line end, two elements
  CHECK(probe.points()[0].devices.size() == 2);

  // the machine's EMF and the infinite bus at t = 0 (both lines in)
  const auto z0 = (*sim)->initial_state();
  const double xdp = 0.2995;
  const Complex i_gen = net.branch_end(0, /*from=*/false, z0).i
      + net.branch_end(1, /*from=*/false, z0).i;
  const Complex e_s0 =
      net.branch_end(1, /*from=*/false, z0).v + (Complex {0, xdp} * i_gen);
  const Complex e_r = net.branch_end(1, /*from=*/true, z0).v;
  const double delta0 = z0[static_cast<std::size_t>(idelta)];
  const Complex z_s {0.0, xdp};
  const Complex z_t {0.0, xdp + 0.1};

  double worst = 0.0;
  int n = 0;
  SimulationOptions opts;
  opts.t_end = 4.0;
  opts.dae.rtol = 1e-9;
  opts.dae.atol = 1e-11;
  opts.on_step = [&](double t, std::span<const double> z)
  {
    probe.sample(t, z);
    if (t < 1.0 + 1e-9) {
      return;
    }
    const auto zz = probe.points()[0].zapp.value(z);
    REQUIRE(zz.has_value());
    const double d = z[static_cast<std::size_t>(idelta)] - delta0;
    const Complex e_s = e_s0 * std::polar(1.0, d);
    const Complex z_an = (z_t * e_s / (e_s - e_r)) - z_s;
    worst = std::max(worst, std::abs(*zz - z_an) / std::abs(z_an));
    ++n;
  };
  Trajectory traj;
  auto rep = (*sim)->run(opts, traj);
  REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
  CHECK(n > 50);
  CHECK(worst < 1e-6);
  MESSAGE("OMIB: max relative |Z - Z_two-machine| = " << worst << " over " << n
                                                      << " steps");
  // monitor elements log, never switch
  for (const auto& e : (*sim)->topology().events()) {
    CHECK((e.action != "open_branch" || e.device == "trip_L1"));
  }
  CHECK(time_of(**sim, "z1_102", "operate") < 0.0);  // a stable swing
}

TEST_CASE("impedance protections: side-car JSON and validator rules")  // NOLINT
{
  auto c = load_case("psd_omib/omib.json", "psd_omib/omib.dyn.json");
  const std::string side = R"({
    "distance_relay_array": [
      {"uid": 1, "name": "z1", "line": 2, "bus": 102, "zone": 1,
       "unit": "ohm", "reach": 10.0},
      {"uid": 2, "name": "z2", "line": 2, "bus": 101, "zone": 2,
       "shape": "quadrilateral", "x_reach": 1.2, "r_reach": 0.5,
       "unit": "line", "delay": 0.4, "power_swing": 1},
      {"uid": 3, "name": "z2b", "line": 1, "bus": 101, "zone": 2,
       "unit": "line", "reach": 1.2, "delay": 0.4}
    ],
    "power_swing_array": [
      {"uid": 1, "name": "psb", "line": 2, "bus": 102,
       "r_outer": 0.2, "r_inner": 0.3, "oos_trip": "sideways"}
    ],
    "teleprotection_array": [
      {"uid": 1, "name": "tp", "scheme": "pott", "local_zone": 1,
       "remote_zone": 1},
      {"uid": 2, "name": "tp_segments", "scheme": "pott", "local_zone": 1,
       "remote_zone": 3}
    ]
  })";
  auto dyn = parse_dynamic_system(side);
  REQUIRE_MESSAGE(dyn.has_value(), gtopt::stab::test::error_of(dyn));
  CHECK(dyn->distance_relay_array.size() == 3);
  CHECK(dyn->distance_relay_array[1].power_swing.value_or(0) == 1);
  c.dyn.distance_relay_array = dyn->distance_relay_array;
  c.dyn.power_swing_array = dyn->power_swing_array;
  c.dyn.teleprotection_array = dyn->teleprotection_array;
  const auto r = validate_case(c.net, c.dyn);
  CHECK_FALSE(r.ok());
  CHECK(count_rule(r, "protection.kv") == 1);  // ohm, bus 102 has no kV
  CHECK(count_rule(r, "range.order") == 1);  // r_inner >= r_outer
  CHECK(count_rule(r, "enum.protection") == 1);  // oos_trip
  CHECK(count_rule(r, "protection.same_end") == 1);  // psb at 102, zone 101
  CHECK(count_rule(r, "protection.teleprotection_ends") == 1);  // same bus
  // two ends on different lines (a circuit of series segments): warning
  CHECK(count_rule(r, "protection.teleprotection_lines") == 1);

  // the build refuses what the validator flags
  auto sim = Simulation::build(c.net, c.dyn);
  CHECK_FALSE(sim.has_value());

  // a relay end that is not an end of the line
  auto bad = c.dyn;
  bad.distance_relay_array = {DistanceRelay {
      .uid = 9, .name = "zx", .line = 2, .bus = 7, .reach = 0.1}};
  bad.power_swing_array.clear();
  bad.teleprotection_array.clear();
  CHECK(count_rule(validate_case(c.net, bad), "protection.relay_end") == 1);
  CHECK(count_rule(validate_case(c.net, bad), "ref.bus") == 1);
}

namespace
{

/// Least-squares Möbius map Z = (a·w + b)/(w + c) through (w_k, Z_k):
/// a·w + b − c·Z = Z·w, linear in (a, b, c) (normal equations).
struct Mobius
{
  Complex a {}, b {}, c {};
  [[nodiscard]] Complex operator()(Complex w) const
  {
    return ((a * w) + b) / (w + c);
  }
};

Mobius fit_mobius(const std::vector<Complex>& w, const std::vector<Complex>& z)
{
  std::array<std::array<Complex, 4>, 3> m {};  // [A^H A | A^H y]
  for (std::size_t k = 0; k < w.size(); ++k) {
    const std::array<Complex, 3> row {w[k], Complex {1.0, 0.0}, -z[k]};
    const Complex y = z[k] * w[k];
    for (std::size_t i = 0; i < 3; ++i) {
      for (std::size_t j = 0; j < 3; ++j) {
        m[i][j] += std::conj(row[i]) * row[j];
      }
      m[i][3] += std::conj(row[i]) * y;
    }
  }
  for (std::size_t p = 0; p < 3; ++p) {  // Gauss-Jordan, partial pivoting
    std::size_t piv = p;
    for (std::size_t i = p + 1; i < 3; ++i) {
      if (std::abs(m[i][p]) > std::abs(m[piv][p])) {
        piv = i;
      }
    }
    std::swap(m[p], m[piv]);
    for (std::size_t i = 0; i < 3; ++i) {
      if (i != p) {
        const Complex f = m[i][p] / m[p][p];
        for (std::size_t j = p; j < 4; ++j) {
          m[i][j] -= f * m[p][j];
        }
      }
    }
  }
  return Mobius {
      .a = m[0][3] / m[0][0], .b = m[1][3] / m[1][1], .c = m[2][3] / m[2][2]};
}

int delta_var(const Simulation& sim, const std::string& gen)
{
  for (const auto& n : {gen + ".delta", gen + ".gen.delta"}) {
    if (const int i = sim.var_index(n); i >= 0) {
      return i;
    }
  }
  return -1;
}

}  // namespace

TEST_CASE(
    "Kundur: inter-area swing after a tie-circuit trip follows the "
    "two-machine locus")  // NOLINT
{
  auto c = load_case("kundur_k2a/k2a.json", "kundur_k2a/k2a.dyn.json");
  // fault at B8 (the far end of the L7-8 circuits) for 0.1 s, cleared
  // together with the opening of one L7-8 circuit (uid 3)
  c.dyn.event_array = {
      Event {.uid = 1,
             .name = "fault_B8",
             .time = 1.0,
             .type = "bus_fault",
             .bus = 8,
             .g = 1e6},
      Event {.uid = 2,
             .name = "clear_B8",
             .time = 1.1,
             .type = "clear_fault",
             .bus = 8},
      Event {.uid = 3,
             .name = "trip_L7-8-1",
             .time = 1.1,
             .type = "line_trip",
             .line = 3},
  };
  // the remaining circuit L7-8-2 (uid 4), relay at B7: zones 1 / 2 in
  // ohm on the 230 kV base, PSB between blinders, all monitoring
  c.dyn.power_swing_array = {PowerSwingRelay {
      .uid = 1,
      .name = "psb_78_B7",
      .line = 4,
      .bus = 7,
      .unit = "line",
      .r_outer = 0.6,
      .r_inner = 0.3,
      .monitor = true,
  }};
  c.dyn.distance_relay_array = {
      DistanceRelay {.uid = 1,
                     .name = "z1_78_B7",
                     .line = 4,
                     .bus = 7,
                     .zone = 1,
                     .unit = "line",
                     .reach = 0.8,
                     .power_swing = 1,
                     .monitor = true},
      DistanceRelay {.uid = 2,
                     .name = "z2_78_B7",
                     .line = 4,
                     .bus = 7,
                     .zone = 2,
                     .unit = "line",
                     .reach = 1.2,
                     .power_swing = 1,
                     .delay = 0.4,
                     .monitor = true},
  };
  REQUIRE(validate_case(c.net, c.dyn).ok());
  auto sim = Simulation::build(c.net, c.dyn);
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  std::array<int, 4> id {};
  for (std::size_t g = 0; g < 4; ++g) {
    id[g] = delta_var(**sim, std::format("G{}", g + 1));
    REQUIRE(id[g] >= 0);
  }
  ImpedanceProbe probe((*sim)->problem());
  REQUIRE(probe.points().size() == 1);
  std::vector<Complex> w;
  std::vector<Complex> zs;
  SimulationOptions opts;
  opts.t_end = 8.0;
  opts.on_step = [&](double t, std::span<const double> z)
  {
    if (t < 1.15) {
      return;
    }
    const auto zz = probe.points()[0].zapp.value(z);
    REQUIRE(zz.has_value());
    const auto d = [&](std::size_t g)
    { return z[static_cast<std::size_t>(id[g])]; };
    const double dab = (0.5 * (d(0) + d(1))) - (0.5 * (d(2) + d(3)));
    w.push_back(std::polar(1.0, dab));
    zs.push_back(*zz);
  };
  Trajectory traj;
  auto rep = (*sim)->run(opts, traj);
  REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
  REQUIRE(zs.size() > 100);
  const auto m = fit_mobius(w, zs);
  double res = 0.0;
  double spread = 0.0;
  Complex mean {};
  for (const auto& z : zs) {
    mean += z / static_cast<double>(zs.size());
  }
  double dmin = 1e9;
  double dmax = -1e9;
  for (std::size_t k = 0; k < zs.size(); ++k) {
    res = std::max(res, std::abs(zs[k] - m(w[k])));
    spread = std::max(spread, std::abs(zs[k] - mean));
    dmin = std::min(dmin, std::arg(w[k]));
    dmax = std::max(dmax, std::arg(w[k]));
  }
  // two-machine parameters: Z = Z_T·u/(u − 1) − Z_S, u = −w/c
  const Complex z_s = -m.b / m.c;
  const Complex z_t = m.a + z_s;
  MESSAGE("Kundur: inter-area angle in ["
          << dmin * 180.0 / std::numbers::pi << ", "
          << dmax * 180.0 / std::numbers::pi << "] deg; |Z - Z_fit|max = "
          << res << " p.u., swing spread " << spread << " p.u.; Z_S = " << z_s
          << ", Z_T = " << z_t << ", |E_S/E_R| = " << 1.0 / std::abs(m.c));
  CHECK(res < 0.05 * spread);
  // the fitted sources are inductive and the tie lies between them
  CHECK(z_s.imag() > 0.0);
  CHECK(z_t.imag() > z_s.imag());
  // the fault at the far end is in zone 2 (not zone 1), which resets at
  // the clearing before its 0.4 s; the stable swing then trips nothing
  CHECK(time_of(**sim, "z2_78_B7", "pickup") == doctest::Approx(1.0));
  CHECK(time_of(**sim, "z2_78_B7", "reset") == doctest::Approx(1.1));
  CHECK(time_of(**sim, "z2_78_B7", "trip") < 0.0);
  CHECK(time_of(**sim, "z1_78_B7", "pickup") < 0.0);
  CHECK(time_of(**sim, "psb_78_B7", "slip") < 0.0);
}

namespace
{

/// IEEE 39 (cases/ieee39_ufls machines, GENCLS + TGOV1): a bolted fault at
/// bus 26 cleared after `t_clear` by opening line 26-29; G 09 (bus 38,
/// behind bus 29) swings against the system through line 28-29.
/// 0.15 s is unstable with these data (the ANDES IEEE 39 data give a
/// critical clearing time of 0.20-0.25 s: test_protection_distance_andes).
/// Relays at the bus-28 end of line 28-29: zone 1 (80 %), PSB/OOS.
LoadedCase ieee39_swing(double t_clear,
                        bool psb,
                        const std::string& oos,
                        bool trip)
{
  auto c = load_case("pf2gtopt_ieee39/IEEE_39.net.json",
                     "ieee39_ufls/ieee39_ufls.dyn.json");
  c.dyn.protection_files.clear();
  c.dyn.edac_array.clear();
  c.dyn.event_array = {
      Event {.uid = 1,
             .name = "fault_26",
             .time = 1.0,
             .type = "bus_fault",
             .bus = 26,
             .g = 1e6},
      Event {.uid = 2,
             .name = "clear_26",
             .time = 1.0 + t_clear,
             .type = "clear_fault",
             .bus = 26},
      Event {.uid = 3,
             .name = "open_26_29",
             .time = 1.0 + t_clear,
             .type = "line_trip",
             .line = 33},
  };
  c.dyn.power_swing_array = {
      PowerSwingRelay {.uid = 1,
                       .name = "oos_28_29",
                       .line = 34,
                       .bus = 28,
                       .r_outer = 0.15,
                       .r_inner = 0.05,
                       .x_outer = 0.12,
                       .x_inner = 0.08,
                       .t_psb = 0.03,
                       .oos_trip = oos,
                       .breaker_time = 0.05,
                       .monitor = !trip},
      PowerSwingRelay {.uid = 2,
                       .name = "psb_26_28",
                       .line = 32,
                       .bus = 26,
                       .r_outer = 0.15,
                       .r_inner = 0.05,
                       .x_outer = 0.12,
                       .x_inner = 0.08,
                       .monitor = true},
  };
  c.dyn.distance_relay_array = {
      DistanceRelay {.uid = 1,
                     .name = "z1_28_29",
                     .line = 34,
                     .bus = 28,
                     .zone = 1,
                     .unit = "line",
                     .reach = 0.8,
                     .power_swing = psb ? OptUid {1} : OptUid {},
                     .breaker_time = 0.05,
                     .monitor = !trip},
  };
  return c;
}

}  // namespace

TEST_CASE("IEEE 39: out-of-step trips, power-swing blocking holds")  // NOLINT
{
  const auto run = [](const LoadedCase& c, double t_end)
  {
    REQUIRE(validate_case(c.net, c.dyn).ok());
    auto sim = Simulation::build(c.net, c.dyn);
    REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
    SimulationOptions opts;
    opts.t_end = t_end;
    Trajectory traj;
    auto rep = (*sim)->run(opts, traj);
    REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
    return std::move(*sim);
  };
  SUBCASE("unstable (0.15 s): PSB blocks zone 1, OOS trips on the way out")
  {
    const auto sim =
        run(ieee39_swing(0.15, /*psb=*/true, "way_out", /*trip=*/true), 3.0);
    const double t_swing = time_of(*sim, "oos_28_29", "swing");
    const double t_inner = time_of(*sim, "oos_28_29", "inner");
    const double t_slip = time_of(*sim, "oos_28_29", "slip");
    MESSAGE("IEEE 39 unstable: swing " << t_swing << " s, inner " << t_inner
                                       << " s, slip " << t_slip << " s");
    // the impedance lands between the blinders at the clearing (1.15 s):
    // a swing t_psb later
    CHECK(t_swing == doctest::Approx(1.18).epsilon(1e-6));
    CHECK(t_inner > t_swing);
    CHECK(t_slip > t_inner);
    CHECK(time_of(*sim, "oos_28_29", "trip") == doctest::Approx(t_slip));
    CHECK(time_of(*sim, "oos_28_29", "operate")
          == doctest::Approx(t_slip + 0.05));
    // zone 1 never picks up: blocked from the swing detection on
    CHECK(time_of(*sim, "z1_28_29", "pickup") < 0.0);
    // the OOS trip opens 28-29: G 09 and bus 29 form an island
    int islands = 0;
    for (const auto& e : sim->topology().events()) {
      islands += e.action == "island" ? 1 : 0;
    }
    CHECK(islands == 2);
    // the other PSB element also sees the swing
    CHECK(time_of(*sim, "psb_26_28", "block") > 1.15);
  }
  SUBCASE("unstable, trip on the way in")
  {
    const auto sim =
        run(ieee39_swing(0.15, /*psb=*/true, "way_in", /*trip=*/true), 3.0);
    CHECK(time_of(*sim, "oos_28_29", "trip")
          == doctest::Approx(time_of(*sim, "oos_28_29", "inner")));
    CHECK(time_of(*sim, "oos_28_29", "slip") < 0.0);  // opened before
  }
  SUBCASE("without PSB the zone 1 trips on the swing")
  {
    const auto sim =
        run(ieee39_swing(0.15, /*psb=*/false, "none", /*trip=*/false), 3.0);
    const double t = time_of(*sim, "z1_28_29", "trip");
    MESSAGE("IEEE 39 without PSB: zone 1 of 28-29 trips at " << t << " s");
    CHECK(t > time_of(*sim, "oos_28_29", "inner"));
    CHECK(t < time_of(*sim, "oos_28_29", "slip"));
  }
  SUBCASE("stable (0.08 s): a swing is blocked, no slip, no trip")
  {
    const auto sim =
        run(ieee39_swing(0.08, /*psb=*/true, "way_out", /*trip=*/true), 3.0);
    CHECK(time_of(*sim, "oos_28_29", "swing") > 1.08);
    CHECK(time_of(*sim, "oos_28_29", "slip") < 0.0);
    CHECK(time_of(*sim, "oos_28_29", "trip") < 0.0);
    CHECK(time_of(*sim, "oos_28_29", "unblock") > 1.08);
    CHECK(time_of(*sim, "z1_28_29", "pickup") < 0.0);
  }
}
