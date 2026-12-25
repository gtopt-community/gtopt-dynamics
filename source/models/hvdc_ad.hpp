// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      hvdc_ad.hpp
 * @brief     Forward-mode dual numbers of the HVDC link devices
 * @date      2026-12-08
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * Internal to source/models (the VSC and LCC links): one templated
 * evaluation gives the residual (S = double) and the exact Jacobian
 * (S = Ad<N>, N local columns).
 */

#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <type_traits>

namespace gtopt::stab::hvdc_ad
{

/// Hidden-friend operators: a double operand converts implicitly.
template<std::size_t N>
struct Ad
{
  double v {0.0};
  std::array<double, N> d {};

  Ad() = default;
  Ad(double x)  // NOLINT(google-explicit-constructor)
      : v(x)
  {
  }

  friend Ad operator+(const Ad& a, const Ad& b)
  {
    Ad r {a.v + b.v};
    for (std::size_t i = 0; i < N; ++i) {
      r.d[i] = a.d[i] + b.d[i];
    }
    return r;
  }
  friend Ad operator-(const Ad& a, const Ad& b)
  {
    Ad r {a.v - b.v};
    for (std::size_t i = 0; i < N; ++i) {
      r.d[i] = a.d[i] - b.d[i];
    }
    return r;
  }
  friend Ad operator-(const Ad& a)
  {
    Ad r {-a.v};
    for (std::size_t i = 0; i < N; ++i) {
      r.d[i] = -a.d[i];
    }
    return r;
  }
  friend Ad operator*(const Ad& a, const Ad& b)
  {
    Ad r {a.v * b.v};
    for (std::size_t i = 0; i < N; ++i) {
      r.d[i] = (a.d[i] * b.v) + (a.v * b.d[i]);
    }
    return r;
  }
  friend Ad operator/(const Ad& a, const Ad& b)
  {
    const double inv = 1.0 / b.v;
    Ad r {a.v * inv};
    for (std::size_t i = 0; i < N; ++i) {
      r.d[i] = (a.d[i] - (r.v * b.d[i])) * inv;
    }
    return r;
  }
};

template<std::size_t N>
Ad<N> apply(const Ad<N>& a, double f, double df)
{
  Ad<N> r {f};
  for (std::size_t i = 0; i < N; ++i) {
    r.d[i] = df * a.d[i];
  }
  return r;
}

template<std::size_t N>
Ad<N> sqrt(const Ad<N>& a)
{
  const double s = std::sqrt(a.v);
  return apply(a, s, 0.5 / s);
}
template<std::size_t N>
Ad<N> sin(const Ad<N>& a)
{
  return apply(a, std::sin(a.v), std::cos(a.v));
}
template<std::size_t N>
Ad<N> cos(const Ad<N>& a)
{
  return apply(a, std::cos(a.v), -std::sin(a.v));
}
inline double sqrt(double x)
{
  return std::sqrt(x);
}
inline double sin(double x)
{
  return std::sin(x);
}
inline double cos(double x)
{
  return std::cos(x);
}

inline double val(double x)
{
  return x;
}
template<std::size_t N>
double val(const Ad<N>& x)
{
  return x.v;
}

/// A local input: its value and (dual) unit seed in column `col`.
template<typename S>
S seed(double v, int col)
{
  if constexpr (std::is_same_v<S, double>) {
    (void)col;
    return v;
  } else {
    S r {v};
    if (col >= 0) {
      r.d[static_cast<std::size_t>(col)] = 1.0;
    }
    return r;
  }
}

/// The output of a limiter site in mode `m` (−1: `lo`, +1: `hi`, 0: `u`).
template<typename S>
S by_mode(int m, const S& u, const S& lo, const S& hi)
{
  if (m > 0) {
    return hi;
  }
  if (m < 0) {
    return lo;
  }
  return u;
}

/// The mode a free site enters from its root values (u − lo, hi − u).
inline int entered_mode(double glo, double ghi, double eps) noexcept
{
  if (glo < -eps) {
    return -1;
  }
  if (ghi < -eps) {
    return 1;
  }
  return 0;
}

/// √x with the argument floored at `floor` (> 0), a constant below it:
/// a Newton iterate off the consistent manifold may push a radicand
/// (S² − P², I_n² − i²) below zero, which must not reach the LU as NaN.
template<typename S>
S sqrt_floor(const S& x, double floor)
{
  if (val(x) < floor) {
    return S {std::sqrt(floor)};
  }
  return sqrt(x);
}

}  // namespace gtopt::stab::hvdc_ad
