// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      test_fgmres.cpp
 * @brief     FGMRES (`fgmres.hpp`) and the BDF Newton-Krylov path
 *            (`DaeOptions::newton_krylov`)
 *
 *  - an exact LU preconditioner converges in one iteration;
 *  - a stale LU (a newer matrix of the same pattern) in a bounded number;
 *  - M^-1 A = diag with 4 distinct values (rho(I − M^-1 A) = 3: the
 *    simplified Newton diverges): at most 4 iterations;
 *  - no preconditioner: finite termination within n, and restarts;
 *  - b = 0, max_iter reached, bad options / sizes, a failing
 *    preconditioner;
 *  - bdf on IEEE 9: off is the direct solve of before (no Krylov stats);
 *    on runs, records its iterations and follows the same trajectory to
 *    the integration tolerance.
 */

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <random>
#include <span>
#include <string>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt/sparse_lu.hpp>
#include <gtopt_stability/dae_solver.hpp>
#include <gtopt_stability/fgmres.hpp>
#include <gtopt_stability/simulation.hpp>

#include "error_of.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;
using gtopt::Index;
using gtopt::stab::test::load_case;

namespace
{

namespace lu = gtopt::sparse_lu;

constexpr std::size_t ux(Index i) noexcept
{
  return static_cast<std::size_t>(i);
}

struct Csc
{
  lu::Pattern pattern {};
  std::vector<double> values {};
};

/// Nonsymmetric, diagonally dominant n x n (CSC, diagonal stored).
Csc dominant(Index n, std::uint32_t seed)
{
  std::mt19937 rng(seed);
  std::uniform_real_distribution<double> val(-1.0, 1.0);
  std::uniform_real_distribution<double> unit(0.0, 1.0);
  std::vector<double> a(ux(n) * ux(n), 0.0);
  for (Index r = 0; r < n; ++r) {
    double sum = 0.0;
    for (Index c = 0; c < n; ++c) {
      if (r != c && unit(rng) < 0.3) {
        a[(ux(r) * ux(n)) + ux(c)] = val(rng);
        sum += std::abs(a[(ux(r) * ux(n)) + ux(c)]);
      }
    }
    a[(ux(r) * ux(n)) + ux(r)] = sum + 1.0;
  }
  Csc m;
  m.pattern.n = n;
  m.pattern.col_ptr.push_back(0);
  for (Index c = 0; c < n; ++c) {
    for (Index r = 0; r < n; ++r) {
      const double v = a[(ux(r) * ux(n)) + ux(c)];
      if (v != 0.0) {
        m.pattern.row_idx.push_back(r);
        m.values.push_back(v);
      }
    }
    m.pattern.col_ptr.push_back(m.pattern.row_idx.size());
  }
  return m;
}

FgmresMatvec matvec(const Csc& m)
{
  return [&m](std::span<const double> x, std::span<double> y)
  {
    std::ranges::fill(y, 0.0);
    for (Index c = 0; c < m.pattern.n; ++c) {
      for (Index q = m.pattern.col_ptr[c]; q < m.pattern.col_ptr[c + 1]; ++q) {
        y[ux(m.pattern.row_idx[q])] += m.values[ux(q)] * x[ux(c)];
      }
    }
    return true;
  };
}

std::vector<double> random_rhs(std::size_t n, std::uint32_t seed)
{
  std::mt19937 rng(seed);
  std::uniform_real_distribution<double> val(-1.0, 1.0);
  std::vector<double> b(n);
  for (auto& v : b) {
    v = val(rng);
  }
  return b;
}

/// ||b − A x||_2 / ||b||_2, independently of fgmres
double rel_residual(const Csc& m,
                    std::span<const double> x,
                    std::span<const double> b)
{
  std::vector<double> ax(b.size(), 0.0);
  (void)matvec(m)(x, ax);
  double rn = 0.0;
  double bn = 0.0;
  for (std::size_t i = 0; i < b.size(); ++i) {
    rn += (b[i] - ax[i]) * (b[i] - ax[i]);
    bn += b[i] * b[i];
  }
  return std::sqrt(rn / bn);
}

/// The builtin LU of `m` as a preconditioner (owned by the caller).
struct Lu
{
  lu::SymbolicPtr sym {};
  std::vector<lu::Numeric> num {};

  explicit Lu(const Csc& m)
  {
    auto s = lu::analyze(lu::Backend::builtin, m.pattern);
    REQUIRE(s.has_value());
    sym = *s;
    num.emplace_back(sym);
    REQUIRE(num.front().factor(m.values).has_value());
  }
  FgmresPrecond precond()
  {
    return [this](std::span<double> v)
    { return num.front().solve(v).has_value(); };
  }
};

}  // namespace

TEST_CASE("fgmres: an exact LU converges in one iteration")  // NOLINT
{
  for (const Index n : {1, 7, 40}) {
    CAPTURE(n);
    const auto m = dominant(n, 3U);
    Lu lu_m(m);
    const auto b = random_rhs(ux(n), 4U);
    std::vector<double> x(ux(n), 0.0);
    FgmresWorkspace ws;
    const auto r =
        fgmres(b, x, matvec(m), lu_m.precond(), FgmresOptions {}, ws);
    REQUIRE_MESSAGE(r.has_value(), gtopt::stab::test::error_of(r));
    CHECK(r->converged);
    CHECK(r->iterations == 1);
    CHECK(r->restarts == 0);
    CHECK(r->residual <= 1e-12);
    CHECK(rel_residual(m, x, b) == doctest::Approx(r->residual).epsilon(1e-6));
  }
}

TEST_CASE("fgmres: a stale LU converges in a bounded number")  // NOLINT
{
  const auto m0 = dominant(60, 8U);
  Lu stale(m0);
  for (const double drift : {0.01, 0.1, 0.5}) {
    CAPTURE(drift);
    auto m1 = m0;
    std::mt19937 rng(9U);
    std::uniform_real_distribution<double> unit(-1.0, 1.0);
    for (auto& v : m1.values) {
      v *= 1.0 + (drift * unit(rng));
    }
    const auto b = random_rhs(60, 10U);
    std::vector<double> x(60, 0.0);
    FgmresWorkspace ws;
    const auto r = fgmres(b,
                          x,
                          matvec(m1),
                          stale.precond(),
                          FgmresOptions {
                              .restart = 60,
                              .max_iter = 100,
                              .rtol = 1e-10,
                          },
                          ws);
    REQUIRE(r.has_value());
    CHECK(r->converged);
    CHECK(r->iterations >= 2);
    CHECK(r->iterations <= 40);
    CHECK(r->restarts == 0);
    CHECK(rel_residual(m1, x, b) <= 1e-9);
  }
}

TEST_CASE("fgmres: rho(I - M^-1 A) = 3, at most 4 iterations")  // NOLINT
{
  // A = A0·D, D = diag(1, 2, 3, 4, 1, 2, ...): M^-1 A = D with 4 distinct
  // eigenvalues; Richardson's error grows 3x per step, GMRES ends in 4
  const auto m0 = dominant(24, 12U);
  Lu stale(m0);
  auto m1 = m0;
  for (Index c = 0; c < m1.pattern.n; ++c) {
    const double dc = 1.0 + static_cast<double>(c % 4);
    for (Index q = m1.pattern.col_ptr[c]; q < m1.pattern.col_ptr[c + 1]; ++q) {
      m1.values[ux(q)] *= dc;
    }
  }
  const auto b = random_rhs(24, 13U);
  std::vector<double> x(24, 0.0);
  FgmresWorkspace ws;
  const auto r = fgmres(
      b, x, matvec(m1), stale.precond(), FgmresOptions {.rtol = 1e-10}, ws);
  REQUIRE(r.has_value());
  CHECK(r->converged);
  CHECK(r->iterations <= 5);  // 4 in exact arithmetic
  CHECK(rel_residual(m1, x, b) <= 1e-9);
}

TEST_CASE(
    "fgmres: unpreconditioned, finite termination and restarts")  // NOLINT
{
  const auto m = dominant(10, 21U);
  const FgmresPrecond none = [](std::span<double>) { return true; };
  const auto b = random_rhs(10, 22U);
  SUBCASE("full GMRES: at most n iterations")
  {
    std::vector<double> x(10, 0.0);
    FgmresWorkspace ws;
    const auto r = fgmres(b,
                          x,
                          matvec(m),
                          none,
                          FgmresOptions {.restart = 10, .rtol = 1e-10},
                          ws);
    REQUIRE(r.has_value());
    CHECK(r->converged);
    CHECK(r->iterations <= 10);
    CHECK(rel_residual(m, x, b) <= 1e-9);
  }
  SUBCASE("restart 2")
  {
    std::vector<double> x(10, 0.0);
    FgmresWorkspace ws;
    const auto r = fgmres(b,
                          x,
                          matvec(m),
                          none,
                          FgmresOptions {
                              .restart = 2,
                              .max_iter = 400,
                              .rtol = 1e-10,
                          },
                          ws);
    REQUIRE(r.has_value());
    CHECK(r->converged);
    CHECK(r->restarts >= 1);
    CHECK(rel_residual(m, x, b) <= 1e-9);
    // the workspace is reused: same sizes, no new vectors
    const auto cap = ws.v.capacity();
    std::vector<double> y(10, 0.0);
    REQUIRE(fgmres(b,
                   y,
                   matvec(m),
                   none,
                   FgmresOptions {
                       .restart = 2,
                       .max_iter = 400,
                       .rtol = 1e-10,
                   },
                   ws)
                .has_value());
    CHECK(ws.v.capacity() == cap);
  }
  SUBCASE("max_iter reached: not converged, the residual reported")
  {
    std::vector<double> x(10, 0.0);
    FgmresWorkspace ws;
    const auto r = fgmres(b,
                          x,
                          matvec(m),
                          none,
                          FgmresOptions {
                              .restart = 1,
                              .max_iter = 1,
                              .rtol = 1e-14,
                          },
                          ws);
    REQUIRE(r.has_value());
    CHECK_FALSE(r->converged);
    CHECK(r->iterations == 1);
    CHECK(r->residual > 1e-14);
    CHECK(r->residual < 1.0);  // one minimal-residual step helps
    CHECK(rel_residual(m, x, b) == doctest::Approx(r->residual).epsilon(1e-6));
  }
}

TEST_CASE("fgmres: trivial and invalid calls")  // NOLINT
{
  const auto m = dominant(5, 30U);
  const FgmresPrecond none = [](std::span<double>) { return true; };
  FgmresWorkspace ws;
  SUBCASE("b = 0: x = 0, converged, no iteration")
  {
    const std::vector<double> b(5, 0.0);
    std::vector<double> x(5, 1.0);
    const auto r = fgmres(b, x, matvec(m), none, FgmresOptions {}, ws);
    REQUIRE(r.has_value());
    CHECK(r->converged);
    CHECK(r->iterations == 0);
    CHECK(std::ranges::all_of(x, [](double v) { return v == 0.0; }));
  }
  SUBCASE("an exact initial guess takes no iteration")
  {
    const std::vector<double> xs {1.0, -2.0, 0.5, 3.0, -1.0};
    std::vector<double> b(5, 0.0);
    (void)matvec(m)(xs, b);
    auto x = xs;
    const auto r = fgmres(b, x, matvec(m), none, FgmresOptions {}, ws);
    REQUIRE(r.has_value());
    CHECK(r->converged);
    CHECK(r->iterations == 0);
  }
  SUBCASE("bad options and sizes")
  {
    const auto b = random_rhs(5, 1U);
    std::vector<double> x(5, 0.0);
    CHECK_FALSE(fgmres(b, x, matvec(m), none, FgmresOptions {.restart = 0}, ws)
                    .has_value());
    CHECK_FALSE(fgmres(b, x, matvec(m), none, FgmresOptions {.max_iter = 0}, ws)
                    .has_value());
    CHECK_FALSE(fgmres(b, x, matvec(m), none, FgmresOptions {.rtol = -1.0}, ws)
                    .has_value());
    std::vector<double> short_x(4, 0.0);
    CHECK_FALSE(
        fgmres(b, short_x, matvec(m), none, FgmresOptions {}, ws).has_value());
  }
  SUBCASE("a failing preconditioner is an error")
  {
    const auto b = random_rhs(5, 2U);
    std::vector<double> x(5, 0.0);
    const FgmresPrecond fail = [](std::span<double>) { return false; };
    const auto r = fgmres(b, x, matvec(m), fail, FgmresOptions {}, ws);
    REQUIRE_FALSE(r.has_value());
    CHECK(r.error().contains("preconditioner"));
  }
}

TEST_CASE("newton_krylov: bdf off is the direct solve, on converges")  // NOLINT
{
  const auto c =
      load_case("ieee9_classical/ieee9.json", "ieee9_classical/ieee9.dyn.json");
  struct Run
  {
    Trajectory traj {};
    RunReport rep {};
  };
  const auto run = [&](bool on, double window)
  {
    auto sim = Simulation::build(c.net, c.dyn);
    REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
    SimulationOptions opts;
    opts.solver = "bdf";
    opts.t_end = 2.0;
    opts.output_dt = 0.01;
    opts.dae.newton_krylov = on;
    opts.dae.newton_krylov_alpha_window = window;
    Run r;
    auto rep = (*sim)->run(opts, r.traj);
    REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
    r.rep = *rep;
    return r;
  };
  const auto base = run(false, 4.0);
  // off with another window: the window is read only with the option
  const auto off = run(false, 9.0);
  const auto on = run(true, 4.0);
  const auto& sb = base.rep.stats;
  const auto& so = off.rep.stats;
  const auto& sn = on.rep.stats;
  CHECK(so.krylov_solves == 0);
  CHECK(so.krylov_iters == 0);
  CHECK(so.steps == sb.steps);
  CHECK(so.factorizations == sb.factorizations);
  CHECK(so.newton_iters == sb.newton_iters);
  REQUIRE(off.traj.z.size() == base.traj.z.size());
  bool identical = true;
  for (std::size_t k = 0; k < base.traj.z.size(); ++k) {
    identical = identical && off.traj.z[k] == base.traj.z[k];
  }
  CHECK(identical);
  // on: every Newton iteration is an FGMRES solve
  CHECK(sn.krylov_solves == sn.solves);
  CHECK(sn.krylov_iters >= sn.krylov_solves);
  CHECK(sn.krylov_max_iters >= 1);
  CHECK(sn.krylov_max_iters <= 50);
  CHECK(sn.krylov_max_residual >= 0.0);
  // the same output grid, the same physics to the integration tolerance
  REQUIRE(on.traj.z.size() == base.traj.z.size());
  double diff = 0.0;
  for (std::size_t k = 0; k < base.traj.z.size(); ++k) {
    for (std::size_t i = 0; i < base.traj.z[k].size(); ++i) {
      diff = std::max(diff, std::abs(on.traj.z[k][i] - base.traj.z[k][i]));
    }
  }
  CHECK(diff <= 1e-2);
  MESSAGE("newton_krylov ieee9: factorizations ",
          sn.factorizations,
          " (direct ",
          sb.factorizations,
          "), fgmres iterations ",
          sn.krylov_iters,
          " / ",
          sn.krylov_solves,
          " solves, max ",
          sn.krylov_max_iters,
          ", max diff ",
          diff);
}
