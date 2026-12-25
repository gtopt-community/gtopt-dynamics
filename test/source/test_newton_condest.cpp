// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      test_newton_condest.cpp
 * @brief     Hager–Higham condition estimate of the Newton matrix
 *            (`DaeLinearSolver::condest`, `DaeOptions::newton_condest`)
 *
 *  - known kappa: a diagonal (exact estimate) and the 6x6 Hilbert matrix
 *    against its closed-form inverse (the estimate is a lower bound of
 *    the dense kappa_1, within Higham's factor 3);
 *  - diagonal scaling D·M, D = diag(10^k): the estimate follows the dense
 *    kappa_1(D·M) and stays within kappa_1(M) / kappa_1(D) ..
 *    kappa_1(M) · kappa_1(D); D = |diag M|^-1 equilibrates a diagonal M
 *    to kappa 1;
 *  - the transpose solve on the factors of M (no extra factorization);
 *  - the option off: no estimate, no extra solve; on: the same trajectory
 *    bit for bit (bdf, trap, cheb on IEEE 9).
 */

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <memory>
#include <span>
#include <string>
#include <utility>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt/sparse_lu.hpp>
#include <gtopt_stability/dae_solver.hpp>
#include <gtopt_stability/run_output.hpp>
#include <gtopt_stability/simulation.hpp>

#include "error_of.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;
using gtopt::Index;
using gtopt::stab::test::load_case;

namespace
{

using Dense = std::vector<std::vector<double>>;

/// The CSC pattern of the nonzeros of `a` (row-major) and its values.
struct Csc
{
  gtopt::sparse_lu::Pattern pattern {};
  std::vector<double> values {};
};

Csc csc_of(const Dense& a)
{
  const auto n = static_cast<Index>(a.size());
  gtopt::sparse_lu::RawPatternBuilder pb(n);
  std::vector<std::pair<Index, double>> entries;
  for (Index c = 0; c < n; ++c) {
    for (Index r = 0; r < n; ++r) {
      const double v =
          a[static_cast<std::size_t>(r)][static_cast<std::size_t>(c)];
      if (v != 0.0) {
        entries.emplace_back(pb.add(r, c), v);
      }
    }
  }
  gtopt::IndexVector<Index> slot;
  Csc out {.pattern = pb.finish(slot), .values = {}};
  out.values.assign(static_cast<std::size_t>(out.pattern.nnz()), 0.0);
  for (const auto& [k, v] : entries) {
    out.values[static_cast<std::size_t>(slot[k])] = v;
  }
  return out;
}

/// ||A||_1: the largest column sum of |a_ij|.
double norm1(const Dense& a)
{
  double best = 0.0;
  for (std::size_t c = 0; c < a.size(); ++c) {
    double s = 0.0;
    for (const auto& row : a) {
      s += std::abs(row[c]);
    }
    best = std::max(best, s);
  }
  return best;
}

double binom(int n, int k)
{
  if (k < 0 || k > n) {
    return 0.0;
  }
  double r = 1.0;
  for (int i = 1; i <= k; ++i) {
    r = r * (n - k + i) / i;
  }
  return std::round(r);
}

/// The n x n Hilbert matrix and its exact inverse (integer entries):
/// (H^-1)_ij = (-1)^(i+j) (i+j-1) C(n+i-1, n-j) C(n+j-1, n-i)
/// C(i+j-2, i-1)^2, i, j from 1.
std::pair<Dense, Dense> hilbert(int n)
{
  const auto un = static_cast<std::size_t>(n);
  Dense h(un, std::vector<double>(un));
  Dense inv(un, std::vector<double>(un));
  for (int i = 1; i <= n; ++i) {
    for (int j = 1; j <= n; ++j) {
      const auto ui = static_cast<std::size_t>(i - 1);
      const auto uj = static_cast<std::size_t>(j - 1);
      h[ui][uj] = 1.0 / (i + j - 1);
      const double c = binom(i + j - 2, i - 1);
      inv[ui][uj] = (((i + j) % 2 == 0) ? 1.0 : -1.0) * (i + j - 1)
          * binom(n + i - 1, n - j) * binom(n + j - 1, n - i) * c * c;
    }
  }
  return {h, inv};
}

/// diag(d)·A and its inverse A^-1·diag(1/d).
std::pair<Dense, Dense> row_scaled(const Dense& a,
                                   const Dense& inv,
                                   std::span<const double> d)
{
  Dense da = a;
  Dense dinv = inv;
  for (std::size_t i = 0; i < a.size(); ++i) {
    for (std::size_t j = 0; j < a.size(); ++j) {
      da[i][j] *= d[i];
      dinv[i][j] /= d[j];
    }
  }
  return {da, dinv};
}

/// The estimate of the builtin LU on `a`.
CondEstimate estimate(const Dense& a)
{
  const auto m = csc_of(a);
  DaeLinearSolver lu;
  lu.set_conditioning({.condest = true});
  REQUIRE(lu.setup(m.pattern, "builtin").has_value());
  auto f = lu.factor(m.values);
  REQUIRE_MESSAGE(f.has_value(), gtopt::stab::test::error_of(f));
  auto e = lu.condest();
  REQUIRE_MESSAGE(e.has_value(), gtopt::stab::test::error_of(e));
  return *e;
}

}  // namespace

TEST_CASE("condest: a diagonal is estimated exactly")  // NOLINT
{
  const std::vector<double> d {1.0, -0.1, 1e-2, 4.0, -1e-3, 0.5};
  Dense a(d.size(), std::vector<double>(d.size(), 0.0));
  for (std::size_t i = 0; i < d.size(); ++i) {
    a[i][i] = d[i];
  }
  const auto e = estimate(a);
  // kappa_1 = max |d| / min |d| = 4 / 1e-3
  CHECK(e.norm == doctest::Approx(4.0).epsilon(1e-15));
  CHECK(e.inv_norm == doctest::Approx(1e3).epsilon(1e-13));
  CHECK(e.kappa == doctest::Approx(4e3).epsilon(1e-13));
  CHECK(e.solves >= 3);
  CHECK(e.solves <= 13);  // 1 + 1 + 2 * (5 - 1) + 1 + 1 at most
}

TEST_CASE("condest: Hilbert 6 within the Hager-Higham bounds")  // NOLINT
{
  const auto [h, inv] = hilbert(6);
  // the closed-form inverse is the inverse
  double off = 0.0;
  for (std::size_t i = 0; i < 6; ++i) {
    for (std::size_t j = 0; j < 6; ++j) {
      double s = 0.0;
      for (std::size_t k = 0; k < 6; ++k) {
        s += h[i][k] * inv[k][j];
      }
      off = std::max(off, std::abs(s - (i == j ? 1.0 : 0.0)));
    }
  }
  REQUIRE(off < 1e-8);
  const double exact = norm1(h) * norm1(inv);
  CHECK(exact == doctest::Approx(2.9070279e7).epsilon(1e-6));
  const auto e = estimate(h);
  CHECK(e.norm == doctest::Approx(norm1(h)).epsilon(1e-14));
  // a lower bound (up to the roundoff of the solves, kappa ~ 3e7 x eps)
  CHECK(e.kappa <= exact * (1.0 + 1e-7));
  // Higham (1988): in practice exact or within a factor 3
  CHECK(e.kappa >= exact / 3.0);
  MESSAGE("Hilbert 6: estimate ",
          e.kappa,
          ", dense kappa_1 ",
          exact,
          ", ",
          e.solves,
          " solves");
}

TEST_CASE("condest: diagonal scaling D·M behaves as theory says")  // NOLINT
{
  const auto [h, inv] = hilbert(5);
  const double kappa_h = norm1(h) * norm1(inv);
  for (int k = 1; k <= 3; ++k) {
    // D = diag(10^(k·i)): kappa_1(D) = 10^(4k)
    std::vector<double> d(5);
    for (std::size_t i = 0; i < 5; ++i) {
      d[i] = std::pow(10.0, k * static_cast<double>(i));
    }
    const double kappa_d = d.back() / d.front();
    const auto [dh, dinv] = row_scaled(h, inv, d);
    const double exact = norm1(dh) * norm1(dinv);
    const auto e = estimate(dh);
    CAPTURE(k);
    CHECK(e.kappa <= exact * (1.0 + 1e-6));
    CHECK(e.kappa >= exact / 3.0);
    // submultiplicativity both ways
    CHECK(exact <= kappa_d * kappa_h * (1.0 + 1e-12));
    CHECK(exact >= kappa_h / kappa_d * (1.0 - 1e-12));
    // the badly row-scaled matrix is worse conditioned than M
    CHECK(e.kappa > kappa_h);
  }

  SUBCASE("D = |diag M|^-1 equilibrates a diagonal M to kappa 1")
  {
    const std::vector<double> m {3.0, -2e-4, 7e3, 0.25};
    Dense a(m.size(), std::vector<double>(m.size(), 0.0));
    std::vector<double> dd(m.size());
    for (std::size_t i = 0; i < m.size(); ++i) {
      a[i][i] = m[i];
      dd[i] = 1.0 / std::abs(m[i]);
    }
    CHECK(estimate(a).kappa == doctest::Approx(7e3 / 2e-4).epsilon(1e-12));
    Dense id_inv(m.size(), std::vector<double>(m.size(), 0.0));
    const auto da = row_scaled(a, id_inv, dd).first;
    CHECK(estimate(da).kappa == doctest::Approx(1.0).epsilon(1e-14));
  }
}

TEST_CASE("solve_transpose: on the factors of M, no factorization")  // NOLINT
{
  const Dense a {
      {4.0, 1.0, 0.0, 2.0},
      {0.5, 3.0, 1.0, 0.0},
      {0.0, -1.0, 5.0, 1.0},
      {1.0, 0.0, 2.0, 6.0},
  };
  const auto m = csc_of(a);
  DaeLinearSolver lu;

  SUBCASE("before a factor, after a failed one; condest needs the option")
  {
    REQUIRE(lu.setup(m.pattern, "builtin").has_value());
    std::vector<double> b {1.0, 2.0, 3.0, 4.0};
    CHECK_FALSE(lu.solve_transpose(b).has_value());
    REQUIRE(lu.factor(m.values).has_value());
    CHECK(lu.solve_transpose(b).has_value());
    CHECK_FALSE(lu.condest().has_value());  // condest off: no ||M||_1
    std::vector<double> zero(m.values.size(), 0.0);
    REQUIRE_FALSE(lu.factor(zero).has_value());
    CHECK_FALSE(lu.solve_transpose(b).has_value());
  }
  SUBCASE("A^T x = b, A x = b unchanged; no factorization added")
  {
    lu.set_conditioning({.condest = true});
    REQUIRE(lu.setup(m.pattern, "builtin").has_value());
    REQUIRE(lu.factor(m.values).has_value());
    const std::vector<double> b {1.0, -2.0, 0.5, 3.0};
    for (const bool transpose : {true, false, true}) {
      std::vector<double> x = b;
      REQUIRE((transpose ? lu.solve_transpose(x) : lu.solve(x)).has_value());
      double res = 0.0;
      for (std::size_t i = 0; i < 4; ++i) {
        double s = 0.0;
        for (std::size_t j = 0; j < 4; ++j) {
          s += (transpose ? a[j][i] : a[i][j]) * x[j];
        }
        res = std::max(res, std::abs(s - b[i]));
      }
      CAPTURE(transpose);
      CHECK(res < 1e-14);
    }
    const auto st = lu.lu_stats();
    CHECK(st.factors + st.refactors == 1);
    const auto e = lu.condest();
    REQUIRE(e.has_value());
    CHECK(lu.lu_stats().factors + lu.lu_stats().refactors == 1);
    CHECK(lu.lu_stats().solves
          == st.solves + e.value_or(CondEstimate {}).solves);
    // a new factor: M^T of the new values
    auto a2 = a;
    a2[0][3] = -7.0;
    const auto m2 = csc_of(a2);
    REQUIRE(lu.factor(m2.values).has_value());
    std::vector<double> x = b;
    REQUIRE(lu.solve_transpose(x).has_value());
    double res = 0.0;
    for (std::size_t i = 0; i < 4; ++i) {
      double s = 0.0;
      for (std::size_t j = 0; j < 4; ++j) {
        s += a2[j][i] * x[j];
      }
      res = std::max(res, std::abs(s - b[i]));
    }
    CHECK(res < 1e-14);
  }
}

TEST_CASE("ConditionStats: min, max, median, event of the max")  // NOLINT
{
  ConditionStats c;
  CHECK(c.median() == doctest::Approx(0.0));
  c.add(10.0, 0.1, "jacobian");
  c.add(1e6, 0.5, "alpha");
  c.add(100.0, 0.9, "jacobian");
  CHECK(c.count == 3);
  CHECK(c.min == doctest::Approx(10.0));
  CHECK(c.max == doctest::Approx(1e6));
  CHECK(c.t_max == doctest::Approx(0.5));
  CHECK(c.event_max == "alpha");
  // the bin of 100: [10^2.0, 10^2.1), centre 10^2.05
  CHECK(c.median() == doctest::Approx(std::pow(10.0, 2.05)));
  CHECK(c.quantile(1.0) <= c.max);
  CHECK(c.quantile(0.0) >= c.min);
}

TEST_CASE(
    "newton_condest: off adds nothing, on keeps the trajectory")  // NOLINT
{
  const auto c =
      load_case("ieee9_classical/ieee9.json", "ieee9_classical/ieee9.dyn.json");
  for (const char* solver : {"bdf", "trap", "cheb"}) {
    CAPTURE(solver);
    struct Run
    {
      Trajectory traj {};
      RunReport rep {};
      RunOutput out {};
    };
    const auto run = [&](bool on)
    {
      auto sim = Simulation::build(c.net, c.dyn);
      REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
      SimulationOptions opts;
      opts.solver = solver;
      opts.t_end = 2.0;
      opts.output_dt = 0.01;
      opts.dae.newton_condest = on;
      Run r;
      auto rep = (*sim)->run(opts, r.traj);
      REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
      r.rep = *rep;
      r.out = make_run_output(c.net, **sim, opts, *rep);
      return r;
    };
    const auto off = run(false);
    const auto on = run(true);
    const auto& so = off.rep.stats;
    const auto& sn = on.rep.stats;
    // off: nothing estimated, nothing solved for it
    CHECK(so.condition.count == 0);
    CHECK(so.condition.failures == 0);
    CHECK(so.condition.solves == 0);
    CHECK_FALSE(off.out.newton_condition.has_value());
    // the Newton iteration is the same: same counts, same samples
    CHECK(sn.steps == so.steps);
    CHECK(sn.newton_iters == so.newton_iters);
    CHECK(sn.solves == so.solves);
    CHECK(sn.factorizations == so.factorizations);
    REQUIRE(on.traj.z.size() == off.traj.z.size());
    bool identical = true;
    for (std::size_t k = 0; k < off.traj.z.size(); ++k) {
      identical = identical && on.traj.z[k] == off.traj.z[k];
    }
    CHECK(identical);
    // on: one estimate per factorization of the integrator
    CHECK(sn.condition.count > 0);
    CHECK(sn.condition.count + sn.condition.failures == sn.factorizations);
    CHECK(sn.condition.solves >= 3 * sn.condition.count);
    CHECK(sn.condition.min >= 1.0 - 1e-9);  // ||M|| ||M^-1 x|| >= ||x||
    CHECK(sn.condition.max >= sn.condition.median());
    CHECK(sn.condition.median() >= sn.condition.min);
    CHECK_FALSE(sn.condition.event_max.empty());
    REQUIRE(on.out.newton_condition.has_value());
    CHECK(on.out.newton_condition.value_or(NewtonConditionOut {}).kappa_max
          == doctest::Approx(sn.condition.max));
    CHECK(run_output_json(on.out).contains("\"kappa_max\""));
    MESSAGE(solver,
            ": kappa_1 min ",
            sn.condition.min,
            " median ",
            sn.condition.median(),
            " max ",
            sn.condition.max,
            " at t = ",
            sn.condition.t_max,
            " (",
            sn.condition.event_max,
            "), ",
            sn.condition.count,
            " estimates");
  }
}
