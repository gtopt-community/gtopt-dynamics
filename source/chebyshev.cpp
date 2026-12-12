// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      chebyshev.cpp
 * @brief     Chebyshev–Gauss–Lobatto toolkit
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 */

#include <algorithm>
#include <cmath>
#include <numbers>

#include <gtopt_stability/chebyshev.hpp>

namespace gtopt::stab::cheb
{

std::vector<double> nodes(int n)
{
  if (n < 1) {
    return {-1.0};
  }
  std::vector<double> s(static_cast<std::size_t>(n) + 1);
  const double den = 2.0 * n;
  for (int j = 0; j <= n; ++j) {
    s[static_cast<std::size_t>(j)] =
        std::sin(std::numbers::pi * static_cast<double>((2 * j) - n) / den);
  }
  return s;
}

std::vector<double> diff_matrix(int n)
{
  if (n < 1) {
    return {0.0};
  }
  const auto m = static_cast<std::size_t>(n) + 1;
  const double den = 2.0 * n;
  // Trefethen's x_j = cos(πj/N) (descending); s_j = −x_j (ascending)
  std::vector<double> c(m);
  for (std::size_t j = 0; j < m; ++j) {
    c[j] = ((j == 0 || j == m - 1) ? 2.0 : 1.0) * ((j % 2 == 0) ? 1.0 : -1.0);
  }
  std::vector<double> d(m * m, 0.0);
  for (std::size_t i = 0; i < m; ++i) {
    double row = 0.0;
    for (std::size_t j = 0; j < m; ++j) {
      if (i != j) {
        const auto ip = static_cast<double>(i + j);
        const auto im = static_cast<double>(i) - static_cast<double>(j);
        const double dx = -2.0 * std::sin(std::numbers::pi * ip / den)
            * std::sin(std::numbers::pi * im / den);
        const double v = (c[i] / c[j]) / dx;
        d[(i * m) + j] = -v;  // d/ds = −d/dx
        row += -v;
      }
    }
    d[(i * m) + i] = -row;
  }
  return d;
}

std::vector<double> cos_table(int n)
{
  if (n < 1) {
    return {};
  }
  std::vector<double> cs(2 * static_cast<std::size_t>(n));
  for (int r = 0; r < 2 * n; ++r) {
    cs[static_cast<std::size_t>(r)] =
        std::cos(std::numbers::pi * static_cast<double>(r) / n);
  }
  return cs;
}

void coefficients(std::span<const double> f,
                  std::span<const double> cos_tab,
                  std::span<double> a)
{
  const auto m = f.size();
  const int n = static_cast<int>(m) - 1;
  std::ranges::fill(a, 0.0);
  if (n <= 0) {
    if (m == 1) {
      a[0] = f[0];
    }
    return;
  }
  // T_k(s_j) = cos(πk(N − j)/N) = cos(π·r/N), r = k(N − j) mod 2N: one
  // table of 2N cosines instead of (N+1)^2 cos calls
  for (int k = 0; k <= n; ++k) {
    double s = 0.0;
    for (int j = 0; j <= n; ++j) {
      double term = f[static_cast<std::size_t>(j)]
          * cos_tab[static_cast<std::size_t>((k * (n - j)) % (2 * n))];
      if (j == 0 || j == n) {
        term *= 0.5;
      }
      s += term;
    }
    double ak = 2.0 * s / n;
    if (k == 0 || k == n) {
      ak *= 0.5;
    }
    a[static_cast<std::size_t>(k)] = ak;
  }
}

std::vector<double> coefficients(std::span<const double> f)
{
  std::vector<double> a(f.size(), 0.0);
  coefficients(f, cos_table(static_cast<int>(f.size()) - 1), a);
  return a;
}

double clenshaw(std::span<const double> a, double s)
{
  double b1 = 0.0;
  double b2 = 0.0;
  for (std::size_t k = a.size(); k-- > 1;) {
    const double b0 = (2.0 * s * b1) - b2 + a[k];
    b2 = b1;
    b1 = b0;
  }
  return (s * b1) - b2 + (a.empty() ? 0.0 : a[0]);
}

}  // namespace gtopt::stab::cheb
