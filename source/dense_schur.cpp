// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      dense_schur.cpp
 * @brief     Real Schur form of a small dense matrix
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 */

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstddef>
#include <limits>
#include <span>
#include <utility>

#include <gtopt_stability/dense_schur.hpp>

namespace gtopt::stab::dense
{

namespace
{

/// Row-major view of an n×n matrix.
struct Mat
{
  std::span<double> a;
  std::size_t n;
  [[nodiscard]] double& operator()(std::size_t i, std::size_t j) const
  {
    return a[(i * n) + j];
  }
};

/// Householder vector v (v[0] = 1 implied in `beta` form) of x: P x =
/// ±||x|| e_1 with P = I − beta·v·vᵀ.  Returns beta (0 when x is
/// already a multiple of e_1).
double householder(std::span<double> x, std::span<double> v)
{
  double sigma = 0.0;
  for (std::size_t i = 1; i < x.size(); ++i) {
    sigma += x[i] * x[i];
  }
  v[0] = 1.0;
  for (std::size_t i = 1; i < x.size(); ++i) {
    v[i] = x[i];
  }
  if (sigma == 0.0) {
    return 0.0;
  }
  const double mu = std::sqrt((x[0] * x[0]) + sigma);
  const double v0 = x[0] <= 0.0 ? x[0] - mu : -sigma / (x[0] + mu);
  const double beta = 2.0 * v0 * v0 / (sigma + (v0 * v0));
  for (std::size_t i = 1; i < x.size(); ++i) {
    v[i] /= v0;
  }
  return beta;
}

/// H ← P H on rows r0..r0+k-1, columns c0..c1-1.
void apply_left(const Mat& h,
                std::span<const double> v,
                double beta,
                std::size_t r0,
                std::size_t c0,
                std::size_t c1)
{
  for (std::size_t j = c0; j < c1; ++j) {
    double s = 0.0;
    for (std::size_t i = 0; i < v.size(); ++i) {
      s += v[i] * h(r0 + i, j);
    }
    s *= beta;
    for (std::size_t i = 0; i < v.size(); ++i) {
      h(r0 + i, j) -= s * v[i];
    }
  }
}

/// H ← H P on columns c0..c0+k-1, rows r0..r1-1.
void apply_right(const Mat& h,
                 std::span<const double> v,
                 double beta,
                 std::size_t c0,
                 std::size_t r0,
                 std::size_t r1)
{
  for (std::size_t i = r0; i < r1; ++i) {
    double s = 0.0;
    for (std::size_t j = 0; j < v.size(); ++j) {
      s += h(i, c0 + j) * v[j];
    }
    s *= beta;
    for (std::size_t j = 0; j < v.size(); ++j) {
      h(i, c0 + j) -= s * v[j];
    }
  }
}

/// Rotation G = [c −s; s c] applied as T ← Gᵀ T G on rows / columns
/// (p, p+1), Q ← Q G.
void rotate(const Mat& t, const Mat& q, std::size_t p, double c, double s)
{
  const std::size_t n = t.n;
  for (std::size_t j = 0; j < n; ++j) {
    const double a = t(p, j);
    const double b = t(p + 1, j);
    t(p, j) = (c * a) + (s * b);
    t(p + 1, j) = (-s * a) + (c * b);
  }
  for (std::size_t i = 0; i < n; ++i) {
    const double a = t(i, p);
    const double b = t(i, p + 1);
    t(i, p) = (c * a) + (s * b);
    t(i, p + 1) = (-s * a) + (c * b);
    const double qa = q(i, p);
    const double qb = q(i, p + 1);
    q(i, p) = (c * qa) + (s * qb);
    q(i, p + 1) = (-s * qa) + (c * qb);
  }
}

/// Split (real eigenvalues) or standardise (complex pair) the 2×2
/// diagonal block at p.  Returns true for a complex pair.
bool settle_2x2(const Mat& t, const Mat& q, std::size_t p)
{
  const double a = t(p, p);
  const double b = t(p, p + 1);
  const double c = t(p + 1, p);
  const double d = t(p + 1, p + 1);
  const double half = 0.5 * (a - d);
  const double disc = (half * half) + (b * c);
  if (disc >= 0.0) {
    // eigenvalue λ, eigenvector (b, λ − a) or (λ − d, c): the larger one
    const double lam = (0.5 * (a + d))
        + std::copysign(std::sqrt(disc), half == 0.0 ? 1.0 : half);
    double x = b;
    double y = lam - a;
    if (std::hypot(lam - d, c) > std::hypot(x, y)) {
      x = lam - d;
      y = c;
    }
    const double r = std::hypot(x, y);
    if (r > 0.0) {
      rotate(t, q, p, x / r, y / r);
    }
    t(p + 1, p) = 0.0;
    return false;
  }
  // equal diagonal: cos2θ (a − d) + sin2θ (b + c) = 0
  const double theta = 0.5 * std::atan2(-(a - d), b + c);
  rotate(t, q, p, std::cos(theta), std::sin(theta));
  const double m = 0.5 * (t(p, p) + t(p + 1, p + 1));
  t(p, p) = m;
  t(p + 1, p + 1) = m;
  return true;
}

/// One Francis double-shift sweep on the active block [lo, hi] of the
/// Hessenberg `h` (full-matrix updates, Q accumulated).
void francis_step(const Mat& h,
                  const Mat& q,
                  std::size_t lo,
                  std::size_t hi,
                  bool exceptional)
{
  const std::size_t n = h.n;
  double s = h(hi - 1, hi - 1) + h(hi, hi);
  double t = (h(hi - 1, hi - 1) * h(hi, hi)) - (h(hi - 1, hi) * h(hi, hi - 1));
  if (exceptional) {
    // ad hoc shift (EISPACK hqr) to break a cycle
    const double w = std::abs(h(hi, hi - 1))
        + (hi >= lo + 2 ? std::abs(h(hi - 1, hi - 2)) : 0.0);
    s = 1.5 * w;
    t = w * w;
  }
  double x = (h(lo, lo) * h(lo, lo)) + (h(lo, lo + 1) * h(lo + 1, lo))
      - (s * h(lo, lo)) + t;
  double y = h(lo + 1, lo) * (h(lo, lo) + h(lo + 1, lo + 1) - s);
  double z = hi - lo >= 2 ? h(lo + 1, lo) * h(lo + 2, lo + 1) : 0.0;
  std::array<double, 3> xv {};
  std::array<double, 3> v {};
  for (std::size_t k = lo; k + 2 <= hi; ++k) {
    xv = {x, y, z};
    const double beta = householder(xv, v);
    const std::size_t c0 = k > lo ? k - 1 : lo;
    apply_left(h, v, beta, k, c0, n);
    apply_right(h, v, beta, k, 0, std::min(k + 4, hi + 1));
    apply_right(q, v, beta, k, 0, n);
    x = h(k + 1, k);
    y = h(k + 2, k);
    if (k + 3 <= hi) {
      z = h(k + 3, k);
    }
  }
  std::array<double, 2> xv2 {x, y};
  std::array<double, 2> v2 {};
  const double beta = householder(xv2, v2);
  const std::size_t k = hi - 1;
  apply_left(h, v2, beta, k, k > lo ? k - 1 : lo, n);
  apply_right(h, v2, beta, k, 0, hi + 1);
  apply_right(q, v2, beta, k, 0, n);
}

}  // namespace

std::optional<RealSchur> real_schur(std::span<const double> a, int n)
{
  if (n <= 0 || std::cmp_not_equal(a.size(), n * n)
      || !std::ranges::all_of(a, [](double v) { return std::isfinite(v); }))
  {
    return std::nullopt;
  }
  const auto un = static_cast<std::size_t>(n);
  RealSchur out;
  out.n = n;
  out.t.assign(a.begin(), a.end());
  out.q.assign(un * un, 0.0);
  for (std::size_t i = 0; i < un; ++i) {
    out.q[(i * un) + i] = 1.0;
  }
  const Mat h {.a = out.t, .n = un};
  const Mat q {.a = out.q, .n = un};
  // Hessenberg reduction
  std::vector<double> x(un);
  std::vector<double> v(un);
  for (std::size_t k = 0; k + 2 < un; ++k) {
    const std::size_t m = un - k - 1;
    for (std::size_t i = 0; i < m; ++i) {
      x[i] = h(k + 1 + i, k);
    }
    const std::span<double> xs(x.data(), m);
    const std::span<double> vs(v.data(), m);
    const double beta = householder(xs, vs);
    apply_left(h, vs, beta, k + 1, 0, un);
    apply_right(h, vs, beta, k + 1, 0, un);
    apply_right(q, vs, beta, k + 1, 0, un);
    for (std::size_t i = k + 2; i < un; ++i) {
      h(i, k) = 0.0;
    }
  }
  // Francis QR with deflation
  constexpr double eps = std::numeric_limits<double>::epsilon();
  out.block.assign(un, 1);
  std::size_t hi = un - 1;
  int iter = 0;
  int total = 0;
  while (true) {
    if (hi == 0) {
      break;
    }
    std::size_t lo = hi;
    while (lo > 0) {
      const double s = std::abs(h(lo - 1, lo - 1)) + std::abs(h(lo, lo));
      if (std::abs(h(lo, lo - 1)) <= eps * (s == 0.0 ? 1.0 : s)) {
        h(lo, lo - 1) = 0.0;
        break;
      }
      --lo;
    }
    if (lo == hi) {
      out.block[hi] = 1;
      --hi;
      iter = 0;
      continue;
    }
    if (lo + 1 == hi) {
      if (settle_2x2(h, q, hi - 1)) {
        out.block[hi - 1] = 2;
        out.block[hi] = 0;
      } else {
        out.block[hi - 1] = 1;
        out.block[hi] = 1;
      }
      if (hi < 2) {
        break;
      }
      hi -= 2;
      iter = 0;
      continue;
    }
    if (++total > 30 * n) {
      return std::nullopt;
    }
    ++iter;
    francis_step(h, q, lo, hi, iter % 11 == 10);
  }
  // exact quasi-triangular shape
  for (std::size_t i = 1; i < un; ++i) {
    for (std::size_t j = 0; j + 1 < i; ++j) {
      h(i, j) = 0.0;
    }
    if (out.block[i - 1] != 2) {
      h(i, i - 1) = 0.0;
    }
  }
  return out;
}

double eigenvector_condition(std::span<const double> a, int n)
{
  using C = std::complex<double>;
  const auto s = real_schur(a, n);
  if (!s) {
    return std::numeric_limits<double>::infinity();
  }
  const auto un = static_cast<std::size_t>(n);
  std::vector<C> lam;
  for (std::size_t k = 0; k < un; ++k) {
    const double tkk = s->t[(k * un) + k];
    if (s->block[k] == 1) {
      lam.emplace_back(tkk, 0.0);
    } else if (s->block[k] == 2) {
      const double im =
          std::sqrt(-s->t[(k * un) + k + 1] * s->t[((k + 1) * un) + k]);
      lam.emplace_back(tkk, im);
      lam.emplace_back(tkk, -im);
    }
  }
  // complex dense LU solve with partial pivoting, in place
  const auto lu_solve = [un](std::vector<C> m, std::vector<C>& b) -> bool
  {
    for (std::size_t c = 0; c < un; ++c) {
      std::size_t p = c;
      for (std::size_t r = c + 1; r < un; ++r) {
        if (std::abs(m[(r * un) + c]) > std::abs(m[(p * un) + c])) {
          p = r;
        }
      }
      if (!(std::abs(m[(p * un) + c]) > 0.0)) {
        return false;
      }
      for (std::size_t j = 0; j < un; ++j) {
        std::swap(m[(p * un) + j], m[(c * un) + j]);
      }
      std::swap(b[p], b[c]);
      for (std::size_t r = c + 1; r < un; ++r) {
        const C f = m[(r * un) + c] / m[(c * un) + c];
        for (std::size_t j = c; j < un; ++j) {
          m[(r * un) + j] -= f * m[(c * un) + j];
        }
        b[r] -= f * b[c];
      }
    }
    for (std::size_t i = un; i-- > 0;) {
      C acc = b[i];
      for (std::size_t j = i + 1; j < un; ++j) {
        acc -= m[(i * un) + j] * b[j];
      }
      b[i] = acc / m[(i * un) + i];
    }
    return true;
  };
  double anorm = 0.0;
  for (const double v : a) {
    anorm = std::max(anorm, std::abs(v));
  }
  std::vector<C> vmat(un * un);
  for (std::size_t k = 0; k < un; ++k) {
    std::vector<C> m(un * un);
    for (std::size_t i = 0; i < un; ++i) {
      for (std::size_t j = 0; j < un; ++j) {
        m[(i * un) + j] = a[(i * un) + j];
      }
      // perturbed shift: inverse iteration needs a nonsingular matrix
      m[(i * un) + i] -= lam[k] * (1.0 + 1e-13) + C(1e-13 * anorm, 0.0);
    }
    std::vector<C> x(un, C(1.0, 0.0));
    for (std::size_t i = 0; i < un; ++i) {
      x[i] = C(1.0 + (0.1 * static_cast<double>(i)), 0.0);
    }
    for (int it = 0; it < 3; ++it) {
      if (!lu_solve(m, x)) {
        return std::numeric_limits<double>::infinity();
      }
      double nrm = 0.0;
      for (const auto& c : x) {
        nrm += std::norm(c);
      }
      nrm = std::sqrt(nrm);
      for (auto& c : x) {
        c /= nrm;
      }
    }
    for (std::size_t i = 0; i < un; ++i) {
      vmat[(i * un) + k] = x[i];
    }
  }
  // ||V||_1 ||V⁻¹||_1, V⁻¹ column by column
  const auto norm1 = [un](const std::vector<C>& m)
  {
    double best = 0.0;
    for (std::size_t j = 0; j < un; ++j) {
      double s = 0.0;
      for (std::size_t i = 0; i < un; ++i) {
        s += std::abs(m[(i * un) + j]);
      }
      best = std::max(best, s);
    }
    return best;
  };
  std::vector<C> inv(un * un);
  for (std::size_t j = 0; j < un; ++j) {
    std::vector<C> e(un, C(0.0, 0.0));
    e[j] = 1.0;
    if (!lu_solve(vmat, e)) {
      return std::numeric_limits<double>::infinity();
    }
    for (std::size_t i = 0; i < un; ++i) {
      inv[(i * un) + j] = e[i];
    }
  }
  return norm1(vmat) * norm1(inv);
}

}  // namespace gtopt::stab::dense
