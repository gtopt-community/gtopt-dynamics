// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
#include <cmath>
#include <cstddef>
#include <tuple>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt/sparse_lu.hpp>
#include <gtopt_stability/chebyshev.hpp>
#include <gtopt_stability/schur_window.hpp>

using namespace gtopt;
using namespace gtopt::stab;

namespace
{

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

/// Dense LU with partial pivoting: solves a x = b in place.
void dense_solve(std::vector<double> a, std::vector<double>& b)
{
  const std::size_t n = b.size();
  for (std::size_t c = 0; c < n; ++c) {
    std::size_t p = c;
    for (std::size_t r = c + 1; r < n; ++r) {
      if (std::abs(a[(r * n) + c]) > std::abs(a[(p * n) + c])) {
        p = r;
      }
    }
    REQUIRE(std::abs(a[(p * n) + c]) > 0.0);
    for (std::size_t j = 0; j < n; ++j) {
      std::swap(a[(p * n) + j], a[(c * n) + j]);
    }
    std::swap(b[p], b[c]);
    for (std::size_t r = c + 1; r < n; ++r) {
      const double f = a[(r * n) + c] / a[(c * n) + c];
      for (std::size_t j = c; j < n; ++j) {
        a[(r * n) + j] -= f * a[(c * n) + j];
      }
      b[r] -= f * b[c];
    }
  }
  for (std::size_t i = n; i-- > 0;) {
    double acc = b[i];
    for (std::size_t j = i + 1; j < n; ++j) {
      acc -= a[(i * n) + j] * b[j];
    }
    b[i] = acc / a[(i * n) + i];
  }
}

/// A small DAE-like Jacobian: a swing pair (δ' = ω, zero diagonal of J
/// at δ), a damped state, two algebraic unknowns.
struct Toy
{
  sparse_lu::Pattern pattern {};
  std::vector<double> j {};  ///< CSC values
  std::vector<Index> diag {};
  std::vector<double> mass {};
  std::vector<double> dense {};  ///< row-major J
};

Toy make_toy()
{
  constexpr Index n = 5;
  // (row, col, value)
  const std::vector<std::tuple<Index, Index, double>> e {
      {0, 0, 0.0},  // δ: structural zero on the diagonal of J
      {0, 1, -1.0},
      {1, 0, 0.8},
      {1, 1, 0.3},
      {1, 3, 0.5},
      {2, 2, 2.0},
      {2, 4, -0.7},
      {3, 0, -1.2},
      {3, 3, 4.0},
      {3, 4, 1.0},
      {4, 2, 0.4},
      {4, 3, -0.9},
      {4, 4, 3.0},
  };
  Toy t;
  sparse_lu::RawPatternBuilder pb(n);
  for (const auto& [r, c, v] : e) {
    pb.add(r, c);
  }
  IndexVector<Index> slot;
  t.pattern = pb.finish(slot);
  t.j.assign(static_cast<std::size_t>(t.pattern.nnz()), 0.0);
  const auto un = static_cast<std::size_t>(n);
  t.dense.assign(un * un, 0.0);
  t.diag.assign(static_cast<std::size_t>(n), -1);
  for (std::size_t k = 0; k < e.size(); ++k) {
    const auto& [r, c, v] = e[k];
    const auto q = static_cast<std::size_t>(slot[static_cast<Index>(k)]);
    t.j[q] = v;
    t.dense[(static_cast<std::size_t>(r) * un) + static_cast<std::size_t>(c)] =
        v;
    if (r == c) {
      t.diag[static_cast<std::size_t>(r)] = static_cast<Index>(q);
    }
  }
  t.mass = {1.0, 2.5, 0.7, 0.0, 0.0};
  return t;
}

}  // namespace

TEST_CASE(
    "Schur-decoupled window solve reproduces the coupled solve")  // NOLINT
{
  const auto toy = make_toy();
  const auto n = static_cast<std::size_t>(toy.pattern.n);
  for (const int nn : {2, 3, 4, 5, 8, 11, 16}) {
    for (const double s : {0.5, 20.0, 400.0}) {
      CAPTURE(nn);
      CAPTURE(s);
      const auto d = interior_d(nn);
      SchurWindowLu lu;
      REQUIRE(lu.setup(toy.pattern, toy.diag, toy.mass, d, nn, "builtin"));
      REQUIRE(lu.factor(toy.j, s));
      const auto un = static_cast<std::size_t>(nn);
      const std::size_t big = un * n;
      // coupled A = I⊗J + s D⊗M, node-major
      std::vector<double> a(big * big, 0.0);
      for (std::size_t jn = 0; jn < un; ++jn) {
        for (std::size_t kn = 0; kn < un; ++kn) {
          for (std::size_t p = 0; p < n; ++p) {
            const std::size_t row = (jn * n) + p;
            if (jn == kn) {
              for (std::size_t c = 0; c < n; ++c) {
                a[(row * big) + (kn * n) + c] += toy.dense[(p * n) + c];
              }
            }
            a[(row * big) + (kn * n) + p] +=
                s * d[(jn * un) + kn] * toy.mass[p];
          }
        }
      }
      std::vector<double> b(big);
      for (std::size_t i = 0; i < big; ++i) {
        b[i] = std::sin(0.37 * static_cast<double>(i + 1)) + 0.1;
      }
      auto x_ref = b;
      dense_solve(a, x_ref);
      auto x = b;
      REQUIRE(lu.solve(x));
      double xmax = 0.0;
      double err = 0.0;
      for (std::size_t i = 0; i < big; ++i) {
        xmax = std::max(xmax, std::abs(x_ref[i]));
        err = std::max(err, std::abs(x[i] - x_ref[i]));
      }
      CHECK(err <= 1e-12 * std::max(1.0, xmax));
      // residual of the decoupled solution in the coupled system
      double res = 0.0;
      for (std::size_t i = 0; i < big; ++i) {
        double acc = -b[i];
        for (std::size_t k = 0; k < big; ++k) {
          acc += a[(i * big) + k] * x[k];
        }
        res = std::max(res, std::abs(acc));
      }
      CHECK(res <= 1e-11 * std::max(1.0, s));
      // refactor reuse: a second factor with other values, same solves
      REQUIRE(lu.factor(toy.j, 2.0 * s));
      REQUIRE(lu.factor(toy.j, s));
      auto x2 = b;
      REQUIRE(lu.solve(x2));
      for (std::size_t i = 0; i < big; ++i) {
        CHECK(x2[i] == doctest::Approx(x[i]).epsilon(1e-13).scale(1.0));
      }
    }
  }
}

TEST_CASE("Schur window: the block count and the builtin backend")  // NOLINT
{
  const auto toy = make_toy();
  for (const int nn : {2, 4, 8, 16}) {
    SchurWindowLu lu;
    REQUIRE(
        lu.setup(toy.pattern, toy.diag, toy.mass, interior_d(nn), nn, "auto"));
    // CGL interior D of even N: N/2 complex pairs; odd N: one real root
    CHECK(lu.num_blocks() == static_cast<std::size_t>((nn + 1) / 2));
    REQUIRE(lu.factor(toy.j, 10.0));
    CHECK(lu.fill_nnz() > 0);
  }
  SchurWindowLu bad;
  CHECK_FALSE(bad.setup(
      toy.pattern, toy.diag, toy.mass, interior_d(4), 4, "nonexistent"));
}
