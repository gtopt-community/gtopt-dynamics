// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      test_lu_scaling.cpp
 * @brief     Diagonal scaling of the Newton matrix before the builtin LU
 *            (`DaeOptions::lu_scaling`, `LuScaling`)
 *
 *  - none vs row (and weights): the same Newton steps, bit for bit, on
 *    the OpenIPSL SMIB (ESAC7B, fault) and IEEE 9 (bdf, trap, cheb): the
 *    scale factors are powers of two, the factors an exact rescaling;
 *  - a high-gain row (K_A = 1e4) against a tiny static pivot: none and
 *    row both refuse it (the relative pivot test is invariant under row
 *    scaling), weights accepts it in error-weighted units and solves;
 *    a gain row that hides element growth: none passes, row reports it;
 *  - the condition estimate of a row-scaled D·M is that of M (within the
 *    power-of-two rounding), unscaled it grows with D;
 *  - the roundoff floor (s_i) is unchanged: bit-identical runs with it;
 *  - no allocation after the first factor.
 */

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt/sparse_lu.hpp>
#include <gtopt_stability/dae_solver.hpp>
#include <gtopt_stability/simulation.hpp>

#include "alloc_counter.hpp"
#include "error_of.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;
using gtopt::Index;
using gtopt::stab::test::load_case;
using gtopt::stab::test::LoadedCase;

namespace
{

using LsDense = std::vector<std::vector<double>>;

struct LsCsc
{
  gtopt::sparse_lu::Pattern pattern {};
  std::vector<double> values {};
};

LsCsc ls_csc_of(const LsDense& a)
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
  LsCsc out {.pattern = pb.finish(slot), .values = {}};
  out.values.assign(static_cast<std::size_t>(out.pattern.nnz()), 0.0);
  for (const auto& [k, v] : entries) {
    out.values[static_cast<std::size_t>(slot[k])] = v;
  }
  return out;
}

/// A builtin LU of `a` with `scaling` (and `w` as the column weights).
struct LsLu
{
  DaeLinearSolver lu {};
  LsCsc m {};
};

void ls_setup(LsLu& s,
              const LsDense& a,
              LuScaling scaling,
              bool condest = false)
{
  s.m = ls_csc_of(a);
  s.lu.set_conditioning({.condest = condest, .scaling = scaling});
  REQUIRE(s.lu.setup(s.m.pattern, "builtin").has_value());
}

/// max_i |(A x - b)_i| / max(|b|, |A| |x|)_i
double ls_rel_residual(const LsDense& a,
                       std::span<const double> x,
                       std::span<const double> b)
{
  double worst = 0.0;
  for (std::size_t i = 0; i < a.size(); ++i) {
    double s = 0.0;
    double mag = std::abs(b[i]);
    for (std::size_t j = 0; j < a.size(); ++j) {
      s += a[i][j] * x[j];
      mag += std::abs(a[i][j] * x[j]);
    }
    worst = std::max(worst, std::abs(s - b[i]) / mag);
  }
  return worst;
}

struct LsRun
{
  Trajectory traj {};
  SolverStats stats {};
};

LsRun ls_run(const LoadedCase& c,
             const char* solver,
             double t_end,
             const DaeOptions& dae)
{
  auto sim = Simulation::build(c.net, c.dyn);
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  SimulationOptions opts;
  opts.solver = solver;
  opts.t_end = t_end;
  opts.output_dt = 0.01;
  opts.dae = dae;
  LsRun r;
  auto rep = (*sim)->run(opts, r.traj);
  REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
  r.stats = rep->stats;
  return r;
}

/// Largest |a - b| over the samples (inf on a shape mismatch).
double ls_max_diff(const Trajectory& a, const Trajectory& b)
{
  if (a.z.size() != b.z.size()) {
    return std::numeric_limits<double>::infinity();
  }
  double m = 0.0;
  for (std::size_t k = 0; k < a.z.size(); ++k) {
    if (a.z[k].size() != b.z[k].size()) {
      return std::numeric_limits<double>::infinity();
    }
    for (std::size_t i = 0; i < a.z[k].size(); ++i) {
      m = std::max(m, std::abs(a.z[k][i] - b.z[k][i]));
    }
  }
  return m;
}

}  // namespace

TEST_CASE("lu_scaling: names")  // NOLINT
{
  for (const auto s : {LuScaling::none, LuScaling::row, LuScaling::weights}) {
    CHECK(parse_lu_scaling(lu_scaling_name(s)) == s);
  }
  CHECK_FALSE(parse_lu_scaling("rows").has_value());
  CHECK(DaeOptions {}.lu_scaling == LuScaling::none);
  CHECK(newton_lu_conditioning(DaeOptions {}).scaling == LuScaling::none);
}

TEST_CASE("lu_scaling: none vs row, the same Newton steps")  // NOLINT
{
  struct Case
  {
    const char* name;
    LoadedCase c;
    const char* solver;
    double t_end;
  };
  const auto smib = load_case("openipsl_esac7b/openipsl_esac7b.json",
                              "openipsl_esac7b/openipsl_esac7b.dyn.json");
  const auto ieee9 =
      load_case("ieee9_classical/ieee9.json", "ieee9_classical/ieee9.dyn.json");
  const std::vector<Case> cases {
      {.name = "SMIB ESAC7B", .c = smib, .solver = "bdf", .t_end = 3.0},
      {.name = "IEEE 9", .c = ieee9, .solver = "bdf", .t_end = 2.0},
      {.name = "IEEE 9", .c = ieee9, .solver = "trap", .t_end = 2.0},
      {.name = "IEEE 9", .c = ieee9, .solver = "cheb", .t_end = 2.0},
  };
  for (const auto& k : cases) {
    CAPTURE(k.name);
    CAPTURE(k.solver);
    DaeOptions dae;
    const auto none = ls_run(k.c, k.solver, k.t_end, dae);
    dae.lu_scaling = LuScaling::row;
    const auto row = ls_run(k.c, k.solver, k.t_end, dae);
    dae.lu_scaling = LuScaling::weights;
    const auto wts = ls_run(k.c, k.solver, k.t_end, dae);
    // the spec: identical to 1e-12; powers of two make it exact
    CHECK(ls_max_diff(none.traj, row.traj) <= 1e-12);
    CHECK(row.traj.z == none.traj.z);
    CHECK(ls_max_diff(none.traj, wts.traj) <= 1e-12);
    for (const auto* s : {&row.stats, &wts.stats}) {
      CHECK(s->steps == none.stats.steps);
      CHECK(s->newton_iters == none.stats.newton_iters);
      CHECK(s->factorizations == none.stats.factorizations);
      CHECK(s->rejected_newton == none.stats.rejected_newton);
    }
  }
}

TEST_CASE("lu_scaling: a high-gain row against a tiny static pivot")  // NOLINT
{
  // An exciter-like pair: unknown 0 (VR) with a tiny self term eps, its
  // row driven by K_A = 1e4 times unknown 1 (VC).  The relative pivot
  // test of row 0, |eps| > 1e-12 · max(eps, K_A) = 1e-8, fails for eps =
  // 1e-9 whatever the row scale.
  constexpr double eps = 1e-9;
  constexpr double ka = 1e4;
  const LsDense a {{eps, ka}, {0.0, 1.0}};
  const std::vector<double> b {1.0, 2.0};

  SUBCASE("none and row: tiny pivot (row scaling cannot rescue it)")
  {
    for (const auto sc : {LuScaling::none, LuScaling::row}) {
      CAPTURE(lu_scaling_name(sc));
      LsLu s;
      s.lu.set_threshold_fallback(false);  // the strict static order
      ls_setup(s, a, sc);
      const auto r = s.lu.factor(s.m.values);
      REQUIRE_FALSE(r.has_value());
      CHECK(gtopt::stab::test::error_of(r).contains("pivot below the"));
    }
  }
  SUBCASE("weights: VR's tolerance 1e3 x VC's, accepted and solved")
  {
    // w = 1/tol: tol(VR) = 1e-2, tol(VC) = 1e-5; D_c = 2^-7, 2^-17 and
    // row 0's test reads eps·2^-7 = 7.8e-12 > 1e-12 · K_A·2^-17 = 7.6e-14
    LsLu s;
    ls_setup(s, a, LuScaling::weights);
    const std::vector<double> w {1e2, 1e5};
    s.lu.set_column_weights(w);
    const auto r = s.lu.factor(s.m.values);
    REQUIRE_MESSAGE(r.has_value(), gtopt::stab::test::error_of(r));
    CHECK(s.lu.col_scale()[0] == doctest::Approx(std::ldexp(1.0, -7)));
    CHECK(s.lu.col_scale()[1] == doctest::Approx(std::ldexp(1.0, -17)));
    std::vector<double> x = b;
    REQUIRE(s.lu.solve(x).has_value());
    CHECK(x[1] == doctest::Approx(2.0).epsilon(1e-15));
    CHECK(x[0] == doctest::Approx((1.0 - (ka * 2.0)) / eps).epsilon(1e-14));
    CHECK(ls_rel_residual(a, x, b) < 1e-15);
  }
  SUBCASE("a gain row that hides element growth: row reports it")
  {
    // [[1e-5, 1e4], [1, 1]]: u22 = 1 - 1e4 / 1e-5 = -1e9.  Unscaled
    // max|U| / max|A| = 1e9 / 1e4 = 1e5 passes growth_limit 1e8; per
    // row, |u22| / max|row 1| = 1e9 fails: x1 comes from a cancellation
    // 1e9 times its row's terms
    const LsDense g {{1e-5, 1e4}, {1.0, 1.0}};
    LsLu none;
    ls_setup(none, g, LuScaling::none);
    CHECK(none.lu.factor(none.m.values).has_value());
    LsLu row;
    row.lu.set_threshold_fallback(false);  // the growth failure is the SUT
    ls_setup(row, g, LuScaling::row);
    const auto r = row.lu.factor(row.m.values);
    REQUIRE_FALSE(r.has_value());
    CHECK(gtopt::stab::test::error_of(r).contains("element growth"));
    CHECK(gtopt::stab::test::error_of(r).contains("(lu_scaling row)"));
  }
}

TEST_CASE("lu_scaling: kappa of a row-scaled D·M is that of M")  // NOLINT
{
  // Hilbert 5 and D = diag(10^(3i)): kappa_1(D·H) = 6.8e14 unscaled; the
  // row equilibration of D·H and of H differ by a diagonal in (1/2, 2),
  // so their kappas within a factor 4 (12 with the estimator's 3)
  LsDense h(5, std::vector<double>(5));
  LsDense dh = h;
  for (std::size_t i = 0; i < 5; ++i) {
    for (std::size_t j = 0; j < 5; ++j) {
      h[i][j] = 1.0 / static_cast<double>(i + j + 1);
      dh[i][j] = h[i][j] * std::pow(10.0, 3.0 * static_cast<double>(i));
    }
  }
  const auto kappa = [](const LsDense& a, LuScaling sc)
  {
    LsLu s;
    ls_setup(s, a, sc, /*condest=*/true);
    REQUIRE(s.lu.factor(s.m.values).has_value());
    const auto e = s.lu.condest();
    REQUIRE_MESSAGE(e.has_value(), gtopt::stab::test::error_of(e));
    return e->kappa;
  };
  const double h_row = kappa(h, LuScaling::row);
  const double dh_row = kappa(dh, LuScaling::row);
  const double dh_none = kappa(dh, LuScaling::none);
  CHECK(dh_row <= 12.0 * h_row);
  CHECK(dh_row >= h_row / 12.0);
  CHECK(dh_none > 1e6 * dh_row);
  MESSAGE("kappa_1 H5 row ", h_row, ", D·H5 row ", dh_row, ", none ", dh_none);
}

TEST_CASE("lu_scaling: the roundoff floor is unchanged")  // NOLINT
{
  // s_i = sum_j |J_ij z_j| / |J_ii| is invariant under S = D_r J D_c
  // with z' = D_c^-1 z: the floor and the weights are those of none
  const auto c =
      load_case("ieee9_classical/ieee9.json", "ieee9_classical/ieee9.dyn.json");
  DaeOptions dae;
  dae.roundoff_factor = 1e3;
  dae.newton_noise_floor = true;
  dae.algebraic_weight_floor = true;
  dae.roundoff_stats = true;
  const auto none = ls_run(c, "bdf", 2.0, dae);
  for (const auto sc : {LuScaling::row, LuScaling::weights}) {
    CAPTURE(lu_scaling_name(sc));
    dae.lu_scaling = sc;
    const auto s = ls_run(c, "bdf", 2.0, dae);
    CHECK(ls_max_diff(none.traj, s.traj) <= 1e-12);
    CHECK(s.stats.newton_iters == none.stats.newton_iters);
    CHECK(s.stats.roundoff_all.count == none.stats.roundoff_all.count);
    CHECK(s.stats.roundoff_all.max
          == doctest::Approx(none.stats.roundoff_all.max));
  }
}

TEST_CASE("lu_scaling: no allocation after the first factor")  // NOLINT
{
  const LsDense a {
      {4.0, 1e4, 0.0, 2.0},
      {0.5, 3.0, 1.0, 0.0},
      {0.0, -1.0, 5e-3, 1.0},
      {1.0, 0.0, 2.0, 6e2},
  };
  for (const auto sc : {LuScaling::row, LuScaling::weights}) {
    CAPTURE(lu_scaling_name(sc));
    LsLu s;
    ls_setup(s, a, sc, /*condest=*/true);
    const std::vector<double> w {1e4, 1e2, 1e6, 1.0};
    std::vector<double> x {1.0, 2.0, 3.0, 4.0};
    s.lu.set_column_weights(w);
    REQUIRE(s.lu.factor(s.m.values).has_value());
    REQUIRE(s.lu.solve(x).has_value());
    REQUIRE(s.lu.condest().has_value());  // first: its scratch
    gtopt::stab::test::alloc_counter_start();
    s.lu.set_column_weights(w);
    const bool f = s.lu.factor(s.m.values).has_value();
    const bool v = s.lu.solve(x).has_value();
    const bool t = s.lu.solve_transpose(x).has_value();
    const bool k = s.lu.condest().has_value();
    const auto counts = gtopt::stab::test::alloc_counter_stop();
    CHECK(f);
    CHECK(v);
    CHECK(t);
    CHECK(k);
    CHECK(counts.calls == 0);
  }
}

TEST_CASE("lu_scaling: the scaled solves are the unscaled ones")  // NOLINT
{
  const LsDense a {
      {4.0, 1e4, 0.0, 2.0},
      {0.5, 3.0, 1.0, 0.0},
      {0.0, -1.0, 5e-3, 1.0},
      {1.0, 0.0, 2.0, 6e2},
  };
  const std::vector<double> b {1.0, -2.0, 0.5, 3.0};
  std::vector<std::vector<double>> sol;
  std::vector<std::vector<double>> sol_t;
  for (const auto sc : {LuScaling::none, LuScaling::row, LuScaling::weights}) {
    LsLu s;
    ls_setup(s, a, sc, /*condest=*/true);
    s.lu.set_column_weights(std::vector<double> {1e4, 1e2, 1e6, 1.0});
    REQUIRE(s.lu.factor(s.m.values).has_value());
    auto x = b;
    REQUIRE(s.lu.solve(x).has_value());
    CHECK(ls_rel_residual(a, x, b) < 1e-15);
    auto y = b;
    REQUIRE(s.lu.solve_transpose(y).has_value());
    LsDense at(4, std::vector<double>(4));
    for (std::size_t i = 0; i < 4; ++i) {
      for (std::size_t j = 0; j < 4; ++j) {
        at[i][j] = a[j][i];
      }
    }
    CHECK(ls_rel_residual(at, y, b) < 1e-15);
    sol.push_back(x);
    sol_t.push_back(y);
  }
  // powers of two: the same solution bit for bit
  CHECK(sol[1] == sol[0]);
  CHECK(sol[2] == sol[0]);
}
