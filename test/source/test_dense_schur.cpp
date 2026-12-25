// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <print>
#include <span>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt_stability/chebyshev.hpp>
#include <gtopt_stability/dense_schur.hpp>

using namespace gtopt::stab;

namespace
{

/// The N×N interior block of the CGL differentiation matrix (rows and
/// columns 1..N: the window start is known).
std::vector<double> interior_d(int n)
{
  const auto d = cheb::diff_matrix(n);
  const auto m1 = static_cast<std::size_t>(n) + 1;
  const auto un = static_cast<std::size_t>(n);
  std::vector<double> out(un * un);
  for (std::size_t i = 0; i < un; ++i) {
    for (std::size_t j = 0; j < un; ++j) {
      out[(i * un) + j] = d[((i + 1) * m1) + j + 1];
    }
  }
  return out;
}

/// max |A − Q T Qᵀ| / max|A| and max |QᵀQ − I|.
void check_schur(const std::vector<double>& a, int n)
{
  const auto so = dense::real_schur(a, n);
  REQUIRE(so.has_value());
  const auto s = so.value_or(dense::RealSchur {});
  const auto un = static_cast<std::size_t>(n);
  double amax = 0.0;
  for (const double v : a) {
    amax = std::max(amax, std::abs(v));
  }
  double rec = 0.0;
  double orth = 0.0;
  for (std::size_t i = 0; i < un; ++i) {
    for (std::size_t j = 0; j < un; ++j) {
      double qtq = 0.0;
      double qtqt = 0.0;
      for (std::size_t k = 0; k < un; ++k) {
        qtq += s.q[(k * un) + i] * s.q[(k * un) + j];
        for (std::size_t l = 0; l < un; ++l) {
          qtqt += s.q[(i * un) + k] * s.t[(k * un) + l] * s.q[(j * un) + l];
        }
      }
      orth = std::max(orth, std::abs(qtq - (i == j ? 1.0 : 0.0)));
      rec = std::max(rec, std::abs(qtqt - a[(i * un) + j]));
    }
  }
  CHECK(orth < 1e-13);
  CHECK(rec < 1e-13 * std::max(1.0, amax) * n);
  // quasi upper triangular, standardised 2×2 blocks
  for (std::size_t i = 1; i < un; ++i) {
    for (std::size_t j = 0; j + 1 < i; ++j) {
      CHECK(s.t[(i * un) + j] == 0.0);
    }
    if (s.block[i - 1] != 2) {
      CHECK(s.t[(i * un) + i - 1] == 0.0);
    }
  }
  for (std::size_t k = 0; k < un; ++k) {
    if (s.block[k] == 2) {
      REQUIRE(k + 1 < un);
      CHECK(s.block[k + 1] == 0);
      CHECK(s.t[(k * un) + k] == s.t[((k + 1) * un) + k + 1]);
      CHECK(s.t[(k * un) + k + 1] * s.t[((k + 1) * un) + k] < 0.0);
    }
  }
}

}  // namespace

TEST_CASE("Real Schur form of small dense matrices")  // NOLINT
{
  SUBCASE("triangular and diagonal input")
  {
    check_schur({2.0, 1.0, 0.0, 3.0}, 2);
    check_schur({1.0, 0.0, 0.0, 0.0, 5.0, 0.0, 0.0, 0.0, -2.0}, 3);
  }
  SUBCASE("rotation (complex pair) and a real 2x2")
  {
    check_schur({0.0, -1.0, 1.0, 0.0}, 2);
    check_schur({1.0, 2.0, 3.0, 4.0}, 2);
    check_schur({1.0, -5.0, 0.5, 1.0}, 2);
  }
  SUBCASE("non-symmetric dense matrices")
  {
    for (const int n : {3, 4, 5, 7, 10, 16}) {
      std::vector<double> a(static_cast<std::size_t>(n * n));
      for (std::size_t i = 0; i < a.size(); ++i) {
        a[i] = std::sin((1.7 * static_cast<double>(i)) + 0.3)
            + (0.2 * std::cos(static_cast<double>(i * i)));
      }
      check_schur(a, n);
    }
  }
  SUBCASE("rejects non-finite and bad sizes")
  {
    // named arrays: a braced list -> std::span needs P2447
    // (__cpp_lib_span_initializer_list), absent from MinGW's libstdc++
    const std::array nan_a {
        1.0,
        std::numeric_limits<double>::quiet_NaN(),
        0.0,
        1.0,
    };
    const std::array short_a {
        1.0,
        2.0,
        3.0,
    };
    CHECK_FALSE(dense::real_schur(nan_a, 2).has_value());
    CHECK_FALSE(dense::real_schur(short_a, 2).has_value());
    CHECK_FALSE(dense::real_schur(std::span<const double> {}, 0).has_value());
  }
}

TEST_CASE(
    "Schur of the CGL differentiation matrix: conditioning guard")  // NOLINT
{
  // The decoupled window solve uses the orthogonal Schur basis, never the
  // eigenvector basis: cond(Q) = 1 at every degree, while cond(V) of the
  // spectral D grows with N (printed for docs/dae-validation.md).
  std::println("| N | cond(V) eigenvectors | cond(Q) Schur | 2x2 blocks |");
  for (int n = 2; n <= 16; ++n) {
    const auto d = interior_d(n);
    check_schur(d, n);
    const auto so = dense::real_schur(d, n);
    REQUIRE(so.has_value());
    const auto s = so.value_or(dense::RealSchur {});
    std::size_t pairs = 0;
    for (const int b : s.block) {
      pairs += b == 2 ? 1 : 0;
    }
    // the interior CGL block is nonsingular with eigenvalues in the open
    // right half plane (A-stable collocation)
    const auto un = static_cast<std::size_t>(n);
    for (std::size_t k = 0; k < un; ++k) {
      CHECK(s.t[(k * un) + k] > 0.0);
    }
    const double cv = dense::eigenvector_condition(d, n);
    std::println("| {} | {:.2e} | 1 | {} |", n, cv, pairs);
    CHECK(cv >= 1.0);
  }
}
