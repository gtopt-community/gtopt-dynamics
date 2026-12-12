// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      bus_frequency.hpp
 * @brief     Bus frequency from the voltage angle: the one shared formula
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * Washout of the bus voltage angle (PSS/E BUSFREQ, PowerFactory ElmPhi):
 *
 *     θ = atan2(Vi, Vr),   d = wrap(θ − x) ∈ [−π, π],
 *     T_f x' = d,          Δf = d / (T_f ω_b)   [p.u.].
 *
 * The wrap lets θ cross ±π while x is unbounded.  Every consumer of a
 * bus frequency (the protection meter `FrequencyMeterDae`, the block
 * graphs' `bus.f` source) evaluates it through these functions so the
 * equations are identical.
 */

#pragma once

#include <cmath>
#include <numbers>

namespace gtopt::stab::bus_frequency
{

/// x wrapped to [−π, π]: the IEEE remainder x − n·2π, n = x/2π rounded
/// to nearest, ties to even (std::remainder is exact: no rounding error
/// for any |x|).  ±π (2π odd multiples) keep their sign.
[[nodiscard]] inline double wrap(double x) noexcept
{
  return std::remainder(x, 2.0 * std::numbers::pi);
}

/// Bus angle θ = atan2(Vi, Vr) and its gradient (0 at V = 0).
struct Angle
{
  double theta {0.0};
  double d_vr {0.0};
  double d_vi {0.0};
};

[[nodiscard]] inline Angle angle(double vr, double vi) noexcept
{
  const double m2 = (vr * vr) + (vi * vi);
  return {
      .theta = std::atan2(vi, vr),
      .d_vr = m2 > 0.0 ? -vi / m2 : 0.0,
      .d_vi = m2 > 0.0 ? vr / m2 : 0.0,
  };
}

/// d = wrap(θ − x): the washout state's right-hand side (T_f x' = d).
[[nodiscard]] inline double washout(double theta, double x) noexcept
{
  return wrap(theta - x);
}

/// Δf [p.u.] = d / (T_f ω_b); d(Δf)/dd = 1 / (T_f ω_b).
[[nodiscard]] inline double deviation(double d,
                                      double tf,
                                      double omega_b) noexcept
{
  return d / (tf * omega_b);
}
[[nodiscard]] inline double deviation_gain(double tf, double omega_b) noexcept
{
  return 1.0 / (tf * omega_b);
}

}  // namespace gtopt::stab::bus_frequency
