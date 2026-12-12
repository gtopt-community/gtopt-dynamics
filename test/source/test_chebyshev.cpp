// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
#include <algorithm>
#include <cmath>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt_stability/chebyshev.hpp>

using namespace gtopt::stab;

TEST_CASE("CGL nodes, differentiation matrix and Clenshaw")  // NOLINT
{
  for (const int n : {2, 3, 4, 7, 8, 12, 16}) {
    const auto s = cheb::nodes(n);
    const auto d = cheb::diff_matrix(n);
    const auto m = static_cast<std::size_t>(n) + 1;
    CHECK(s.front() == doctest::Approx(-1.0));
    CHECK(s.back() == doctest::Approx(1.0));
    for (std::size_t j = 1; j < m; ++j) {
      CHECK(s[j] > s[j - 1]);
    }
    // exact for every polynomial of degree <= n: f = s^k
    for (int k = 0; k <= n; ++k) {
      for (std::size_t i = 0; i < m; ++i) {
        double df = 0.0;
        for (std::size_t j = 0; j < m; ++j) {
          df += d[(i * m) + j] * std::pow(s[j], k);
        }
        const double exact = k == 0 ? 0.0 : k * std::pow(s[i], k - 1);
        CHECK(df == doctest::Approx(exact).epsilon(1e-9).scale(1.0));
      }
    }
    // coefficients + Clenshaw reproduce the interpolant
    std::vector<double> f(m);
    for (std::size_t j = 0; j < m; ++j) {
      f[j] = std::exp(s[j]) * std::sin(3.0 * s[j]);
    }
    const auto a = cheb::coefficients(f);
    for (std::size_t j = 0; j < m; ++j) {
      CHECK(cheb::clenshaw(a, s[j]) == doctest::Approx(f[j]).epsilon(1e-12));
    }
    // T_k itself has the unit coefficient k
    for (int k = 0; k <= n; ++k) {
      for (std::size_t j = 0; j < m; ++j) {
        f[j] = std::cos(k * std::acos(s[j]));
      }
      const auto ak = cheb::coefficients(f);
      for (int q = 0; q <= n; ++q) {
        CHECK(ak[static_cast<std::size_t>(q)]
              == doctest::Approx(q == k ? 1.0 : 0.0).scale(1.0));
      }
    }
  }
}

TEST_CASE(
    "Chebyshev toolkit: degree 0, exact symmetry, cached table")  // NOLINT
{
  SUBCASE("N < 1 does not divide by zero")
  {
    const auto s = cheb::nodes(0);
    REQUIRE(s.size() == 1);
    CHECK(s[0] == -1.0);
    const auto d = cheb::diff_matrix(0);
    REQUIRE(d.size() == 1);
    CHECK(d[0] == 0.0);
    CHECK(cheb::cos_table(0).empty());
    const std::vector<double> f {3.5};
    CHECK(cheb::coefficients(f) == std::vector<double> {3.5});
  }
  SUBCASE("nodes are exactly antisymmetric, the middle one exactly 0")
  {
    for (const int n : {4, 7, 8, 16}) {
      const auto s = cheb::nodes(n);
      const auto m = s.size();
      for (std::size_t j = 0; j < m; ++j) {
        CHECK(s[j] == -s[m - 1 - j]);
      }
      if (n % 2 == 0) {
        CHECK(s[m / 2] == 0.0);
      }
      CHECK(s.front() == -1.0);
      CHECK(s.back() == 1.0);
    }
  }
  SUBCASE("D is centro-antisymmetric and differentiates T_N to round-off")
  {
    for (const int n : {8, 16}) {
      const auto s = cheb::nodes(n);
      const auto d = cheb::diff_matrix(n);
      const auto m = s.size();
      double worst = 0.0;
      for (std::size_t i = 0; i < m; ++i) {
        for (std::size_t j = 0; j < m; ++j) {
          CHECK(d[(i * m) + j]
                == doctest::Approx(-d[((m - 1 - i) * m) + (m - 1 - j)])
                       .epsilon(1e-14));
        }
        // T_N(s) = cos(N acos s), T_N'(s) = N U_{N-1}(s); at the nodes
        double df = 0.0;
        for (std::size_t j = 0; j < m; ++j) {
          df += d[(i * m) + j] * std::cos(n * std::acos(s[j]));
        }
        const double th = std::acos(s[i]);
        // at the ends: T_N'(1) = N^2, T_N'(-1) = (-1)^(N+1) N^2
        double end_sign = 1.0;
        if (s[i] < 0.0 && n % 2 == 0) {
          end_sign = -1.0;
        }
        const double exact = std::abs(std::sin(th)) < 1e-12
            ? end_sign * n * n
            : n * std::sin(n * th) / std::sin(th);
        worst = std::max(worst, std::abs(df - exact) / (n * n));
      }
      CAPTURE(n);
      CHECK(worst < 1e-12);
    }
  }
  SUBCASE("the cached-table coefficients equal the one-shot ones")
  {
    for (const int n : {4, 9, 16}) {
      const auto s = cheb::nodes(n);
      std::vector<double> f(s.size());
      for (std::size_t j = 0; j < s.size(); ++j) {
        f[j] = std::exp(s[j]) * std::sin(3.0 * s[j]);
      }
      const auto a = cheb::coefficients(f);
      const auto tab = cheb::cos_table(n);
      std::vector<double> b(f.size(), -7.0);
      cheb::coefficients(f, tab, b);
      CHECK(a == b);
    }
  }
}
