// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * NTSyCS compliance metrics (ntsycs_metrics.hpp), unit tier:
 *
 *  - the Art. 5-39 formula against the exact ζ of a damped sinusoid,
 *    and the A1/A2 estimator on analytic traces (offset, phase, two
 *    frequencies, a 5 Hz ripple), both sides of ζ = 5 %;
 *  - synthetic |V| traces at each Art. 5-34 edge (0.70 p.u. at 50 ms,
 *    1 s below 0.80 p.u., 20 s to ±10 %);
 *  - frequency bands of Art. 3-10 and the Art. 5-35 minimum on ramps
 *    with exact dwell times;
 *  - the COI angle, the representative machine and a trip on a
 *    hand-built set;
 *  - the side-car options and their enums.
 */
#include <cmath>
#include <numbers>
#include <span>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt_stability/ntsycs_metrics.hpp>

using namespace gtopt::stab;

namespace
{

/// x(t) = c + A e^{−ζ ω_n (t − t0)} cos(ω_d (t − t0) + φ) for t >= t0.
std::vector<double> damped(std::span<const double> t,
                           double zeta,
                           double f_hz,
                           double c,
                           double a,
                           double phi,
                           double t0 = 0.0)
{
  const double wd = 2.0 * std::numbers::pi * f_hz;
  const double wn = wd / std::sqrt(1.0 - (zeta * zeta));
  std::vector<double> x(t.size());
  for (std::size_t k = 0; k < t.size(); ++k) {
    const double s = std::max(0.0, t[k] - t0);
    x[k] = c + (a * std::exp(-zeta * wn * s) * std::cos((wd * s) + phi));
  }
  return x;
}

std::vector<double> grid(double t_end, double dt)
{
  std::vector<double> t;
  const auto n = static_cast<std::size_t>(std::llround(t_end / dt));
  t.reserve(n + 1);
  for (std::size_t k = 0; k <= n; ++k) {
    t.push_back(static_cast<double>(k) * dt);
  }
  return t;
}

/// Piecewise-linear trace through (time, value) knots, sampled on t.
std::vector<double> knots(std::span<const double> t,
                          std::vector<std::pair<double, double>> pts)
{
  std::vector<double> x(t.size());
  for (std::size_t k = 0; k < t.size(); ++k) {
    if (t[k] <= pts.front().first) {
      x[k] = pts.front().second;
      continue;
    }
    if (t[k] >= pts.back().first) {
      x[k] = pts.back().second;
      continue;
    }
    for (std::size_t j = 1; j < pts.size(); ++j) {
      if (t[k] <= pts[j].first) {
        const auto [ta, xa] = pts[j - 1];
        const auto [tb, xb] = pts[j];
        x[k] = xa + ((xb - xa) * (t[k] - ta) / (tb - ta));
        break;
      }
    }
  }
  return x;
}

}  // namespace

TEST_CASE("NTSyCS Art. 5-39: the formula is the damping ratio")  // NOLINT
{
  for (const double z : {0.01, 0.03, 0.05, 0.1, 0.2, 0.4}) {
    // one period of e^{−σt}: R = exp(−2π ζ / sqrt(1 − ζ²))
    const double r =
        std::exp(-2.0 * std::numbers::pi * z / std::sqrt(1.0 - (z * z)));
    CAPTURE(z);
    CHECK(ntsycs_zeta(r) == doctest::Approx(z).epsilon(1e-12));
  }
  CHECK(ntsycs_zeta(1.0) == doctest::Approx(0.0));
  CHECK(ntsycs_zeta(1.2) < 0.0);  // a growing oscillation
}

TEST_CASE("NTSyCS Art. 5-39: A1/A2 on analytic damped sinusoids")  // NOLINT
{
  const auto t = grid(30.0, 0.01);
  for (const double f : {0.3, 0.6, 1.2}) {
    for (const double z : {0.02, 0.05, 0.1, 0.2}) {
      for (const double phi : {0.0, 1.0, 2.5}) {
        const auto x = damped(t, z, f, 350.0, 80.0, phi, 1.1);
        const auto d = damping_from_peaks(t, x, 1.1, 0.02, 0.1);
        CAPTURE(f);
        CAPTURE(z);
        CAPTURE(phi);
        REQUIRE(d.oscillating);
        // the 3-point parabola leaves an O(h^3) peak error
        CHECK(d.zeta == doctest::Approx(z).epsilon(2e-3));
        CHECK(1.0 / d.period_s == doctest::Approx(f).epsilon(1e-3));
        CHECK(d.pairs >= 1);
      }
    }
  }
  SUBCASE("both sides of the 5 % limit")
  {
    const auto lo = damping_from_peaks(
        t, damped(t, 0.049, 0.6, 0.0, 100.0, 0.3), 0.0, 0.02, 0.1);
    const auto hi = damping_from_peaks(
        t, damped(t, 0.051, 0.6, 0.0, 100.0, 0.3), 0.0, 0.02, 0.1);
    CHECK(lo.zeta < 0.05);
    CHECK(hi.zeta > 0.05);
  }
  SUBCASE("a 5 Hz ripple of 1 % is noise")
  {
    auto x = damped(t, 0.08, 0.6, 0.0, 100.0, 0.0);
    for (std::size_t k = 0; k < t.size(); ++k) {
      x[k] += 1.0 * std::sin(2.0 * std::numbers::pi * 5.0 * t[k]);
    }
    const auto d = damping_from_peaks(t, x, 0.0, 0.05, 0.1);
    REQUIRE(d.oscillating);
    CHECK(d.zeta == doctest::Approx(0.08).epsilon(0.05));
  }
  SUBCASE("an aperiodic decay has no A1/A2 pair")
  {
    std::vector<double> x(t.size());
    for (std::size_t k = 0; k < t.size(); ++k) {
      x[k] = 100.0 * std::exp(-t[k]);
    }
    const auto d = damping_from_peaks(t, x, 0.0, 0.02, 0.1);
    CHECK_FALSE(d.oscillating);
  }
  SUBCASE("an irregular first cycle is skipped")
  {
    // starts from 0 at t = 2 s (no kink at the start): sin-shaped
    auto x = damped(t, 0.1, 0.6, 0.0, 100.0, -std::numbers::pi / 2.0, 2.0);
    // a lone 0.5 s bump before the regular oscillation
    for (std::size_t k = 0; k < t.size(); ++k) {
      if (t[k] < 2.0) {
        x[k] = t[k] > 0.75 && t[k] < 1.25
            ? 150.0 * std::sin(std::numbers::pi * (t[k] - 0.75) / 0.5)
            : 0.0;
      }
    }
    const auto d = damping_from_peaks(t, x, 0.0, 0.02, 0.1);
    REQUIRE(d.oscillating);
    CHECK(d.skipped >= 1);
    CHECK(d.zeta == doctest::Approx(0.1).epsilon(5e-3));
  }
}

TEST_CASE("NTSyCS Art. 5-34: voltage recovery at the edges")  // NOLINT
{
  const auto t = grid(25.0, 1e-3);
  const NtsycsOptions o;
  const double tc = 1.0;  // fault
  const double tclr = 1.1;  // clearing
  const auto trace = [&](double v50, double t08, double t_set)
  {
    // 0.2 during the fault; v50 at clearing + 50 ms; 0.8 at t08; 0.95
    // until t_set, then 1.0 (final), band 0.1: out until V >= 0.9
    return knots(t,
                 {{0.0, 1.0},
                  {tc, 1.0},
                  {tc + 1e-6, 0.2},
                  {tclr, 0.2},
                  {tclr + 0.05, v50},
                  {t08, 0.8},
                  {t_set - 0.001, 0.85},
                  {t_set + 0.001, 0.95},
                  {t_set + 1.0, 1.0}});
  };
  SUBCASE("0.70 p.u. 50 ms after the clearing")
  {
    const auto ok = voltage_recovery(t, trace(0.701, 1.5, 5.0), tc, tclr, o);
    const auto bad = voltage_recovery(t, trace(0.699, 1.5, 5.0), tc, tclr, o);
    CHECK(ok.v_min_after == doctest::Approx(0.701).epsilon(1e-6));
    CHECK(bad.v_min_after == doctest::Approx(0.699).epsilon(1e-6));
    CHECK(ok.v_min_after >= o.v_min_pu);
    CHECK(bad.v_min_after < o.v_min_pu);
    CHECK(ok.t_v_min == doctest::Approx(tclr + 0.05).epsilon(1e-6));
  }
  SUBCASE("below 0.80 p.u. for 1 s")
  {
    // the stay below 0.8 starts at the clearing (0.2 -> rising)
    const auto ok =
        voltage_recovery(t, trace(0.75, tclr + 0.99, 5.0), tc, tclr, o);
    const auto bad =
        voltage_recovery(t, trace(0.75, tclr + 1.01, 5.0), tc, tclr, o);
    CHECK(ok.low_max_s == doctest::Approx(0.99).epsilon(1e-6));
    CHECK(bad.low_max_s == doctest::Approx(1.01).epsilon(1e-6));
    CHECK(ok.t_low_start == doctest::Approx(tclr).epsilon(1e-9));
  }
  SUBCASE("±10 % of the final value within 20 s")
  {
    const auto ok =
        voltage_recovery(t, trace(0.75, 1.5, tc + 19.9), tc, tclr, o);
    const auto bad =
        voltage_recovery(t, trace(0.75, 1.5, tc + 20.1), tc, tclr, o);
    CHECK(ok.v_final == doctest::Approx(1.0));
    // V crosses 0.9 in the middle of the 2 ms ramp 0.85 -> 0.95
    CHECK(ok.settle_s == doctest::Approx(19.9).epsilon(1e-6));
    CHECK(bad.settle_s == doctest::Approx(20.1).epsilon(1e-6));
    CHECK(ok.settled);
  }
  SUBCASE("a run that ends outside the band has not settled")
  {
    const auto r = voltage_recovery(
        t, knots(t, {{0.0, 1.0}, {24.5, 1.0}, {25.0, 0.5}}), tc, tclr, o);
    CHECK_FALSE(r.settled);
  }
}

TEST_CASE("NTSyCS Art. 5-34: a low voltage the run cuts short")  // NOLINT
{
  const NtsycsOptions o;
  // 0.75 p.u. from the fault on: after 0.5 s the 1 s limit is not reached
  // and not met either
  const auto t = grid(1.6, 1e-3);
  const auto low = knots(t, {{0.0, 1.0}, {1.0, 1.0}, {1.0 + 1e-9, 0.75}});
  const auto r = voltage_recovery(t, low, 1.0, 1.1, o);
  CHECK(r.low_max_s == doctest::Approx(0.5).epsilon(1e-3));
  CHECK(r.low_open);
  // back at 1.0 p.u. before the end: the stay is measured
  const auto back = knots(
      t, {{0.0, 1.0}, {1.0, 1.0}, {1.0 + 1e-9, 0.75}, {1.3, 0.75}, {1.4, 1.0}});
  CHECK_FALSE(voltage_recovery(t, back, 1.0, 1.1, o).low_open);
  // nothing after the clearing
  CHECK(voltage_recovery(t, back, 1.0, 2.0, o).low_open);
}

TEST_CASE("NTSyCS Art. 3-10 / 5-35: frequency dwell times")  // NOLINT
{
  const auto t = grid(40.0, 1e-3);
  SUBCASE("time in a band on a ramp is exact")
  {
    // 50 -> 52 Hz in 2 s from t = 1: 0.5 s in (51.5, 52]
    const auto f =
        knots(t, {{0.0, 50.0}, {1.0, 50.0}, {3.0, 52.0}, {40.0, 52.0}});
    CHECK(time_in_range(t, f, 1.0, 51.5, 52.0)
          == doctest::Approx(0.5 + 37.0).epsilon(1e-9));
    CHECK(time_in_range(t, f, 2.0, 50.0, 50.5)
          == doctest::Approx(0.0).epsilon(1e-9));
  }
  SUBCASE("the table: thermal 5 s in (51.5, 52], hydro 90 s, IBR 0")
  {
    const auto bands = ntsycs_frequency_bands();
    const auto* b = bands.data();
    for (const auto& x : bands) {
      if (x.lo_hz == 51.5) {
        b = &x;
      }
    }
    CHECK(b->allowed_s(FrequencyTechnology::thermal) == 5.0);
    CHECK(b->allowed_s(FrequencyTechnology::hydro) == 90.0);
    CHECK(b->allowed_s(FrequencyTechnology::ibr) == 0.0);
    CHECK(b->allowed_s(FrequencyTechnology::all) == 0.0);
    // 4.9 s vs 5.1 s at 51.8 Hz
    const auto f49 = knots(t,
                           {{0.0, 50.0},
                            {1.0, 50.0},
                            {1.0 + 1e-9, 51.8},
                            {5.9, 51.8},
                            {5.9 + 1e-9, 50.0}});
    const auto f51 = knots(t,
                           {{0.0, 50.0},
                            {1.0, 50.0},
                            {1.0 + 1e-9, 51.8},
                            {6.1, 51.8},
                            {6.1 + 1e-9, 50.0}});
    const double a = time_in_range(t, f49, 0.0, b->lo_hz, b->hi_hz);
    const double c = time_in_range(t, f51, 0.0, b->lo_hz, b->hi_hz);
    CHECK(a == doctest::Approx(4.9).epsilon(1e-3));
    CHECK(c == doctest::Approx(5.1).epsilon(1e-3));
    CHECK(a <= b->allowed_s(FrequencyTechnology::thermal));
    CHECK(c > b->allowed_s(FrequencyTechnology::thermal));
  }
  SUBCASE("the 48.30 Hz minimum")
  {
    // V-shaped dip to 48.2 Hz: 0.2 s below 48.3 for a 1 Hz/s slope pair
    const auto f =
        knots(t, {{0.0, 50.0}, {1.0, 50.0}, {2.8, 48.2}, {4.6, 50.0}});
    CHECK(time_in_range(t, f, 0.0, -1e9, 48.3)
          == doctest::Approx(0.2).epsilon(1e-6));
  }
}

TEST_CASE("NTSyCS Art. 5-43: COI angle on a hand-built set")  // NOLINT
{
  const std::vector<double> t {0.0, 1.0, 2.0, 3.0};
  std::vector<CoiMachine> m {
      {.name = "A", .hs = 100.0, .delta = {0.0, 0.1, 0.2, 0.3}},
      {.name = "B", .hs = 300.0, .delta = {0.4, 0.4, 0.4, 0.4}},
      {.name = "C", .hs = 600.0, .delta = {1.0, 1.0, 2.0, 3.0}, .t_out = 1.5},
      {.name = "D", .hs = 10.0, .delta = {0.75, 0.75, 0.75, 0.75}},
  };
  const auto c = coi_angles(t, m, 0.1);
  // t = 0: (0 + 120 + 600 + 7.5) / 1010
  CHECK(c.delta_coi[0] == doctest::Approx(727.5 / 1010.0));
  // t = 2: C tripped at 1.5 s: (20 + 120 + 7.5) / 410
  CHECK(c.delta_coi[2] == doctest::Approx(147.5 / 410.0));
  // closest to 0.7203 at t = 0 is D (0.75), but its H·S is 1 % of the
  // largest: the representative is C (1.0, |0.28|) vs B (|0.32|)
  CHECK(c.representative == 2);
  const auto c0 = coi_angles(t, m, 0.0);
  CHECK(c0.representative == 3);
  CHECK(std::isnan(c.dw_coi[0]));  // no speeds given
}

TEST_CASE("NTSyCS options from the side-car")  // NOLINT
{
  DynamicOptions o;
  auto d = ntsycs_options(o);
  REQUIRE(d.has_value());
  CHECK_FALSE(d->enabled);
  CHECK(d->v_min_pu == doctest::Approx(0.70));
  CHECK(d->v_min_delay_s == doctest::Approx(0.05));
  CHECK(d->v_low_pu == doctest::Approx(0.80));
  CHECK(d->v_low_max_s == doctest::Approx(1.0));
  CHECK(d->v_band == doctest::Approx(0.10));
  CHECK(d->v_settle_s == doctest::Approx(20.0));
  CHECK(d->zeta_min == doctest::Approx(0.05));
  CHECK(d->angle_max_deg == doctest::Approx(120.0));
  CHECK(d->f_min_hz == doctest::Approx(48.30));
  o.ntsycs = true;
  o.ntsycs_zeta_min = 0.1;
  o.ntsycs_damping_line = 7;
  o.ntsycs_angle_reference = "coi";
  o.ntsycs_f_technology = "thermal";
  d = ntsycs_options(o);
  REQUIRE(d.has_value());
  CHECK(d->enabled);
  CHECK(d->zeta_min == doctest::Approx(0.1));
  CHECK(d->damping_line.value_or(0) == 7);
  CHECK(d->angle_reference == AngleReference::coi);
  CHECK(d->technology == FrequencyTechnology::thermal);
  o.ntsycs_f_signals = "meters";
  CHECK_FALSE(ntsycs_options(o).has_value());
}
