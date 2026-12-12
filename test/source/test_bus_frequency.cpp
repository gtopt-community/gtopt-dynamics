// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * The shared bus-frequency formula (models/bus_frequency.hpp): wrap() is
 * the exact IEEE remainder by 2π, pinned at ±π, ±3π and a few ulp
 * around them, so the protection meter and the block graphs' `bus.f`
 * agree bit for bit after an angle crossing; angle gradient and the
 * washout deviation.
 */
#include <array>
#include <cmath>
#include <limits>
#include <numbers>

#include <doctest/doctest.h>
#include <gtopt_stability/models/bus_frequency.hpp>

using namespace gtopt::stab;
namespace bf = gtopt::stab::bus_frequency;

namespace
{

constexpr double k_pi = std::numbers::pi;
constexpr double k_two_pi = 2.0 * std::numbers::pi;

/// w is an exact remainder of x by 2π (the double): x = w + n·2π
/// exactly for an integer n (checked with one correctly rounded fma).
/// x/2π itself is not usable as a reference: its rounding can move a
/// near-tie such as 3π to the wrong n.
bool exact_remainder(double x, double w)
{
  const double n = std::nearbyint((x - w) / k_two_pi);
  return std::fma(n, k_two_pi, w) == x;
}

}  // namespace

TEST_CASE("bus_frequency::wrap is the exact remainder by 2π")  // NOLINT
{
  // ±π map to themselves (ties to even: n = 0)
  CHECK(bf::wrap(k_pi) == k_pi);
  CHECK(bf::wrap(-k_pi) == -k_pi);
  CHECK(bf::wrap(0.0) == 0.0);
  CHECK(bf::wrap(k_two_pi) == 0.0);
  // a few ulp around ±π: just inside stays, just outside goes to the
  // other end, exactly (Sterbenz: x − 2π is exact for x near π)
  double in = k_pi;
  double out = k_pi;
  for (int k = 0; k < 4; ++k) {
    in = std::nextafter(in, 0.0);
    out = std::nextafter(out, 4.0);
    CHECK(bf::wrap(in) == in);
    CHECK(bf::wrap(-in) == -in);
    CHECK(bf::wrap(out) == out - k_two_pi);
    CHECK(bf::wrap(-out) == -out + k_two_pi);
  }
  // ±3π and its neighbours: inside [−π, π] and equal to the exact
  // remainder
  for (const double base :
       std::array {3.0 * k_pi, -3.0 * k_pi, 5.0 * k_pi, 101.0 * k_pi})
  {
    double x = base;
    for (int k = 0; k < 3; ++k) {
      const double w = bf::wrap(x);
      CHECK(std::abs(w) <= k_pi);
      CHECK(exact_remainder(x, w));
      x = std::nextafter(x, std::numeric_limits<double>::infinity());
    }
  }
}

TEST_CASE("bus_frequency: angle gradient and washout deviation")  // NOLINT
{
  const auto a = bf::angle(0.6, 0.8);
  CHECK(a.theta == doctest::Approx(std::atan2(0.8, 0.6)));
  CHECK(a.d_vr == doctest::Approx(-0.8));  // −Vi/|V|², |V| = 1
  CHECK(a.d_vi == doctest::Approx(0.6));
  const auto z = bf::angle(0.0, 0.0);
  CHECK(z.d_vr == 0.0);
  CHECK(z.d_vi == 0.0);
  // θ just past π while the state is just below: the washout sees the
  // small difference, not 2π
  const double d = bf::washout(-k_pi + 0.01, k_pi - 0.01);
  CHECK(d == doctest::Approx(0.02));
  const double wb = 2.0 * k_pi * 50.0;
  CHECK(bf::deviation(0.02, 0.02, wb) == doctest::Approx(0.02 / (0.02 * wb)));
  CHECK(bf::deviation_gain(0.02, wb) == doctest::Approx(1.0 / (0.02 * wb)));
}
