// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      test_lu_stabilization.cpp
 * @brief     The stabilized builtin LU in the integrators
 *            (`DaeOptions::lu_refine`, `lu_pivot_perturbation`,
 *            `lu_block_pivots`; `SolverStats::lu`, `DaeProblem::
 *            block_pivot_starts`)
 *
 *  - the pivot pairs of a problem: every bus's (Vr, Vi) and every
 *    machine's (delta, omega), adjacent in the LU order, increasing and
 *    disjoint; bad declarations throw;
 *  - DaeLinearSolver: a zero static pivot fails the plain factor; the
 *    perturbation (with refinement, or with the caller refining) and the
 *    2x2 pivot of its pair factor it; the refined solve is exact; the
 *    tally counts perturbations, block pivots, refined solves, berr and
 *    the growth; refinement with scaling solves M, not the scaled matrix;
 *  - the integrators on IEEE 9 (through the fault): off records the
 *    growth only (reading it changes no factor); each option on keeps
 *    the trajectory to the integration tolerance and fills its stats and
 *    the report.
 */

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <type_traits>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt/sparse_lu.hpp>
#include <gtopt_stability/bdf_solver.hpp>
#include <gtopt_stability/chebyshev_solver.hpp>
#include <gtopt_stability/dae_problem.hpp>
#include <gtopt_stability/dae_solver.hpp>
#include <gtopt_stability/run_output.hpp>
#include <gtopt_stability/simulation.hpp>
#include <gtopt_stability/trapezoidal_solver.hpp>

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

struct Mat
{
  lu::Pattern pattern {};
  std::vector<double> values {};
};

/// CSC of a dense row-major matrix, the diagonal always stored.
Mat from_dense(Index n, const std::vector<double>& a)
{
  Mat m;
  m.pattern.n = n;
  m.pattern.col_ptr.push_back(0);
  for (Index c = 0; c < n; ++c) {
    for (Index r = 0; r < n; ++r) {
      const double v = a[(ux(r) * ux(n)) + ux(c)];
      if (v != 0.0 || r == c) {
        m.pattern.row_idx.push_back(r);
        m.values.push_back(v);
      }
    }
    m.pattern.col_ptr.push_back(m.pattern.row_idx.size());
  }
  return m;
}

/// [[0, 1, 0, 0], [1, 1, 0, 0], [0, 0, 2, 1], [0, 0, 1, 3]]: the static
/// pivot of row 0 is an exact zero, the 2x2 block of rows 0..1 is fine.
Mat zero_pivot()
{
  return from_dense(4,
                    {
                        0.0,
                        1.0,
                        0.0,
                        0.0,  //
                        1.0,
                        1.0,
                        0.0,
                        0.0,  //
                        0.0,
                        0.0,
                        2.0,
                        1.0,  //
                        0.0,
                        0.0,
                        1.0,
                        3.0,
                    });
}

/// A x with A of `m` (CSC)
std::vector<double> times(const Mat& m, const std::vector<double>& x)
{
  std::vector<double> y(x.size(), 0.0);
  for (Index c = 0; c < m.pattern.n; ++c) {
    for (Index q = m.pattern.col_ptr[c]; q < m.pattern.col_ptr[c + 1]; ++q) {
      y[ux(m.pattern.row_idx[q])] += m.values[ux(q)] * x[ux(c)];
    }
  }
  return y;
}

double max_abs_diff(std::span<const double> a, std::span<const double> b)
{
  double d = 0.0;
  for (std::size_t i = 0; i < a.size(); ++i) {
    d = std::max(d, std::abs(a[i] - b[i]));
  }
  return d;
}

const std::vector<double> k_x {1.0, -2.0, 0.5, 4.0};

/// bit-for-bit equality of two doubles (not an approximate comparison)
bool same_bits(double a, double b) noexcept
{
  return std::bit_cast<std::uint64_t>(a) == std::bit_cast<std::uint64_t>(b);
}

}  // namespace

TEST_CASE("DaeProblem: the 2x2 pivot pairs of the LU order")  // NOLINT
{
  const auto c =
      load_case("ieee9_classical/ieee9.json", "ieee9_classical/ieee9.dyn.json");
  auto sim = Simulation::build(c.net, c.dyn);
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  const auto& p = (*sim)->problem();
  const auto starts = p.block_pivot_starts();
  const auto lu_of_var = p.lu_of_var();
  const auto n = lu_of_var.size();
  std::vector<std::size_t> var_of_lu(n, 0);
  for (std::size_t i = 0; i < n; ++i) {
    var_of_lu[static_cast<std::size_t>(lu_of_var[i])] = i;
  }
  REQUIRE_FALSE(starts.empty());
  // increasing, disjoint, inside [0, n - 2]
  for (std::size_t i = 0; i < starts.size(); ++i) {
    CHECK(starts[i] >= 0);
    CHECK(ux(starts[i]) + 1 < n);
    if (i > 0) {
      CHECK(starts[i] >= starts[i - 1] + 2);
    }
  }
  // every pair is (Vr, Vi) of a bus or (delta, dw) of a machine
  const auto ends_with = [](const std::string& s, std::string_view suf)
  { return s.ends_with(suf); };
  int buses = 0;
  int machines = 0;
  for (const Index k : starts) {
    const auto& a = p.vars()[var_of_lu[ux(k)]].name;
    const auto& b = p.vars()[var_of_lu[ux(k) + 1]].name;
    CAPTURE(a);
    CAPTURE(b);
    const bool bus = ends_with(a, ".vr") && ends_with(b, ".vi")
        && a.substr(0, a.size() - 3) == b.substr(0, b.size() - 3);
    const bool machine = ends_with(a, ".delta") && ends_with(b, ".dw")
        && a.substr(0, a.size() - 6) == b.substr(0, b.size() - 3);
    CHECK((bus || machine));
    buses += bus ? 1 : 0;
    machines += machine ? 1 : 0;
  }
  CHECK(buses == static_cast<int>(c.net.bus_array.size()));
  // IEEE 9: three machines, each one pair
  CHECK(machines == 3);
}

TEST_CASE("DaeProblem: declare_pivot_pair rejects bad unknowns")  // NOLINT
{
  DaeProblem p;
  const auto a = p.add_var("a", VarKind::differential);
  const auto b = p.add_var("b", VarKind::algebraic);
  CHECK_NOTHROW(p.declare_pivot_pair(a, b));
  CHECK_THROWS_AS(p.declare_pivot_pair(a, a), std::invalid_argument);
  CHECK_THROWS_AS(p.declare_pivot_pair(a, VarIdx {7}), std::invalid_argument);
}

TEST_CASE("DaeLinearSolver: a zero static pivot and its remedies")  // NOLINT
{
  const auto m = zero_pivot();
  const auto b = times(m, k_x);

  SUBCASE("plain: the factor fails, nothing tallied but the factor")
  {
    DaeLinearSolver s;
    LuTally t;
    s.set_tally(&t);
    s.set_threshold_fallback(false);  // the strict static order, no rescue
    REQUIRE(s.setup(m.pattern, "builtin").has_value());
    CHECK_FALSE(s.factor(m.values).has_value());
    CHECK(t.factors == 0);
    CHECK(t.perturbations == 0);
  }
  SUBCASE("perturbation without refinement: setup refuses")
  {
    DaeLinearSolver s;
    s.set_conditioning(LuConditioning {.pivot_perturbation = true});
    const auto r = s.setup(m.pattern, "builtin");
    REQUIRE_FALSE(r.has_value());
    CHECK(r.error().contains("refine"));
  }
  SUBCASE("perturbation with the caller refining: factors, one perturbed")
  {
    DaeLinearSolver s;
    LuTally t;
    s.set_tally(&t);
    s.set_conditioning(LuConditioning {
        .pivot_perturbation = true,
        .caller_refines = true,
    });
    REQUIRE(s.setup(m.pattern, "builtin").has_value());
    REQUIRE(s.factor(m.values).has_value());
    CHECK(t.factors == 1);
    CHECK(t.perturbations == 1);
    CHECK(t.perturbed_factors == 1);
    CHECK(t.refined_solves == 0);
    CHECK(t.growth_max > 0.0);
  }
  SUBCASE("perturbation + refinement: the solve is exact")
  {
    DaeLinearSolver s;
    LuTally t;
    s.set_tally(&t);
    s.set_conditioning(LuConditioning {
        .refine = 3,
        .pivot_perturbation = true,
    });
    REQUIRE(s.setup(m.pattern, "builtin").has_value());
    REQUIRE(s.factor(m.values).has_value());
    auto x = b;
    REQUIRE(s.solve_step(x).has_value());
    CHECK(max_abs_diff(x, k_x) <= 1e-12);
    CHECK(t.perturbations == 1);
    CHECK(t.refined_solves == 1);
    CHECK(t.refine_steps >= 1);
    CHECK(t.refine_steps_max <= 3);
    CHECK(t.berr_max >= 0.0);
    CHECK(t.berr_max <= 1e-14);
    // the perturbed factors alone were off by about sqrt(eps)
    CHECK(t.berr_initial_max > t.berr_max);
    // only the Newton step solve is refined: not the plain solve (the
    // FGMRES preconditioner, condest), not the transpose solve
    auto xp = b;
    REQUIRE(s.solve(xp).has_value());
    std::vector<double> xt {1.0, 2.0, 3.0, 4.0};
    REQUIRE(s.solve_transpose(xt).has_value());
    CHECK(t.refined_solves == 1);
    // the plain solve is the perturbed factors' answer: off by ~sqrt(eps)
    CHECK(max_abs_diff(xp, k_x) > max_abs_diff(x, k_x));
  }
  SUBCASE("a 2x2 pivot on the declared pair: exact without refinement")
  {
    DaeLinearSolver s;
    LuTally t;
    s.set_tally(&t);
    s.set_block_pivot_starts(std::vector<Index> {0, 2});
    s.set_conditioning(LuConditioning {.block_pivots = true});
    REQUIRE(s.setup(m.pattern, "builtin").has_value());
    REQUIRE(s.factor(m.values).has_value());
    CHECK(t.block_pivots == 1);  // rows 2..3 pass the scalar test
    CHECK(t.perturbations == 0);
    auto x = b;
    REQUIRE(s.solve(x).has_value());
    CHECK(max_abs_diff(x, k_x) <= 1e-14);
    CHECK(t.refined_solves == 0);
  }
  SUBCASE("starts given but block_pivots off: scalar pivots, fails")
  {
    DaeLinearSolver s;
    s.set_threshold_fallback(false);
    s.set_block_pivot_starts(std::vector<Index> {0});
    REQUIRE(s.setup(m.pattern, "builtin").has_value());
    CHECK_FALSE(s.factor(m.values).has_value());
  }
}

TEST_CASE("DaeLinearSolver: refinement solves M under row scaling")  // NOLINT
{
  // rows of very different magnitude: the row scaling factors D_r·M; the
  // refinement runs on the scaled matrix, the answer is that of M
  const auto m = from_dense(4,
                            {
                                4e6,
                                1e6,
                                0.0,
                                0.0,  //
                                1.0,
                                3.0,
                                1.0,
                                0.0,  //
                                0.0,
                                1e-4,
                                5e-4,
                                1e-4,  //
                                0.0,
                                0.0,
                                2.0,
                                7.0,
                            });
  const auto b = times(m, k_x);
  for (const int refine : {0, 2}) {
    CAPTURE(refine);
    DaeLinearSolver s;
    LuTally t;
    s.set_tally(&t);
    s.set_conditioning(LuConditioning {
        .scaling = LuScaling::row,
        .refine = refine,
    });
    REQUIRE(s.setup(m.pattern, "builtin").has_value());
    REQUIRE(s.factor(m.values).has_value());
    auto x = b;
    REQUIRE(s.solve_step(x).has_value());
    CHECK(max_abs_diff(x, k_x) <= 1e-9);
    CHECK(t.refined_solves == (refine > 0 ? 1 : 0));
    CHECK(t.factors == 1);
    CHECK(t.growth_last == doctest::Approx(t.growth_max));
  }
}

TEST_CASE("DaeLinearSolver: refinement does not change a factor")  // NOLINT
{
  // the same factors with and without refinement: growth equal, and the
  // refined answer at least as good as the plain one
  const auto m = from_dense(4,
                            {
                                3.0,
                                1.0,
                                0.0,
                                1.0,  //
                                1.0,
                                4.0,
                                1.0,
                                0.0,  //
                                0.0,
                                1.0,
                                5.0,
                                1.0,  //
                                1.0,
                                0.0,
                                1.0,
                                6.0,
                            });
  const auto b = times(m, k_x);
  LuTally t0;
  LuTally t1;
  DaeLinearSolver s0;
  DaeLinearSolver s1;
  s0.set_tally(&t0);
  s1.set_tally(&t1);
  s1.set_conditioning(LuConditioning {.refine = 2});
  REQUIRE(s0.setup(m.pattern, "builtin").has_value());
  REQUIRE(s1.setup(m.pattern, "builtin").has_value());
  REQUIRE(s0.factor(m.values).has_value());
  REQUIRE(s1.factor(m.values).has_value());
  CHECK(same_bits(t0.growth_max, t1.growth_max));
  auto x0 = b;
  auto x1 = b;
  REQUIRE(s0.solve_step(x0).has_value());
  REQUIRE(s1.solve_step(x1).has_value());
  CHECK(max_abs_diff(x1, k_x) <= max_abs_diff(x0, k_x) + 1e-14);
  CHECK(t0.refined_solves == 0);
  CHECK(t0.berr_max == doctest::Approx(-1.0));
  CHECK(t1.refined_solves == 1);
  // no tally: nothing recorded anywhere, the solve the same
  DaeLinearSolver s2;
  s2.set_conditioning(LuConditioning {.refine = 2});
  REQUIRE(s2.setup(m.pattern, "builtin").has_value());
  REQUIRE(s2.factor(m.values).has_value());
  auto x2 = b;
  REQUIRE(s2.solve_step(x2).has_value());
  CHECK(x2 == x1);
}

// The integrators' LUs hold &m_stats_.lu (set_tally): an integrator that
// could be moved or copied would leave them pointing at the old object.
static_assert(!std::is_move_constructible_v<BdfSolver>);
static_assert(!std::is_move_assignable_v<BdfSolver>);
static_assert(!std::is_copy_constructible_v<BdfSolver>);
static_assert(!std::is_copy_assignable_v<BdfSolver>);
static_assert(!std::is_move_constructible_v<TrapezoidalSolver>);
static_assert(!std::is_move_assignable_v<TrapezoidalSolver>);
static_assert(!std::is_copy_constructible_v<TrapezoidalSolver>);
static_assert(!std::is_copy_assignable_v<TrapezoidalSolver>);
static_assert(!std::is_move_constructible_v<ChebyshevSolver>);
static_assert(!std::is_move_assignable_v<ChebyshevSolver>);
static_assert(!std::is_copy_constructible_v<ChebyshevSolver>);
static_assert(!std::is_copy_assignable_v<ChebyshevSolver>);
static_assert(!std::is_move_constructible_v<DaeSolverBackend>);
static_assert(!std::is_copy_constructible_v<DaeSolverBackend>);

TEST_CASE("lu_stats_shown: the flag or any option")  // NOLINT
{
  DaeOptions o;
  CHECK_FALSE(lu_stats_shown(o));
  o.lu_stats = true;
  CHECK(lu_stats_shown(o));
  o = {};
  o.lu_refine = 1;
  CHECK(lu_stats_shown(o));
  o = {};
  o.lu_pivot_perturbation = true;
  CHECK(lu_stats_shown(o));
  o = {};
  o.lu_block_pivots = true;
  CHECK(lu_stats_shown(o));
  o = {};
  o.newton_krylov = true;
  CHECK(lu_stats_shown(o));
  o = {};
  o.newton_condest = true;  // not an LU-stabilization option
  CHECK_FALSE(lu_stats_shown(o));
}

TEST_CASE("DaeLinearSolver: condest is the same with refinement on")  // NOLINT
{
  // condest's solves (M and M^T) are never refined: the same factors give
  // the same estimate bit for bit, and the tally sees no refined solve
  const auto m = from_dense(4,
                            {
                                // clang-format off
                                3.0, 1.0, 0.0, 1.0,
                                1e-3, 4.0, 1.0, 0.0,
                                0.0, 1.0, 5e2, 1.0,
                                1.0, 0.0, 1.0, 6.0,
                                // clang-format on
                            });
  const auto estimate = [&](int refine, bool perturb)
  {
    DaeLinearSolver s;
    LuTally t;
    s.set_tally(&t);
    s.set_conditioning(LuConditioning {
        .condest = true,
        .refine = refine,
        .pivot_perturbation = perturb,
    });
    REQUIRE(s.setup(m.pattern, "builtin").has_value());
    REQUIRE(s.factor(m.values).has_value());
    const auto e = s.condest();
    REQUIRE_MESSAGE(e.has_value(), gtopt::stab::test::error_of(e));
    CHECK(t.refined_solves == 0);
    return *e;
  };
  const auto off = estimate(0, false);
  for (const int refine : {1, 3}) {
    CAPTURE(refine);
    const auto on = estimate(refine, false);
    CHECK(same_bits(on.kappa, off.kappa));
    CHECK(same_bits(on.inv_norm, off.inv_norm));
    CHECK(same_bits(on.norm, off.norm));
    CHECK(on.solves == off.solves);
  }
  // nothing to perturb here: the same estimate with the perturbation on
  const auto pert = estimate(2, true);
  CHECK(same_bits(pert.kappa, off.kappa));
  CHECK(off.kappa >= 1.0);
}

TEST_CASE("lu stabilization: off is the run of before, on converges")  // NOLINT
{
  const auto c =
      load_case("ieee9_classical/ieee9.json", "ieee9_classical/ieee9.dyn.json");
  struct Run
  {
    Trajectory traj {};
    RunReport rep {};
    RunOutput out {};
  };
  struct Opt
  {
    int refine {0};
    bool perturb {false};
    bool blocks {false};
    bool krylov {false};
    bool stats {false};
  };
  const auto run = [&](const char* solver, Opt o)
  {
    auto sim = Simulation::build(c.net, c.dyn);
    REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
    SimulationOptions opts;
    opts.solver = solver;
    opts.t_end = 1.5;  // the fault at 1.0, cleared at 1.083
    opts.output_dt = 0.01;
    opts.dae.lu_refine = o.refine;
    opts.dae.lu_pivot_perturbation = o.perturb;
    opts.dae.lu_block_pivots = o.blocks;
    opts.dae.newton_krylov = o.krylov;
    opts.dae.lu_stats = o.stats;
    Run r;
    auto rep = (*sim)->run(opts, r.traj);
    REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
    r.rep = *rep;
    r.out = make_run_output(c.net, **sim, opts, *rep);
    return r;
  };
  const auto diff = [](const Run& a, const Run& b)
  {
    REQUIRE(a.traj.z.size() == b.traj.z.size());
    double d = 0.0;
    for (std::size_t k = 0; k < a.traj.z.size(); ++k) {
      d = std::max(d, max_abs_diff(a.traj.z[k], b.traj.z[k]));
    }
    return d;
  };
  for (const char* solver : {"bdf", "trap", "cheb"}) {
    CAPTURE(solver);
    const auto off = run(solver, {});
    const auto& so = off.rep.stats;
    // off: the growth is read (builtin), nothing else happens
    CHECK(so.lu.factors > 0);
    CHECK(so.lu.growth_max > 0.0);
    CHECK(so.lu.perturbations == 0);
    CHECK(so.lu.block_pivots == 0);
    CHECK(so.lu.refined_solves == 0);
    CHECK(so.lu.berr_max == doctest::Approx(-1.0));
    // off: the output of before, no LU numbers shown
    CHECK_FALSE(so.lu.shown);
    CHECK_FALSE(off.out.newton_linear.has_value());
    CHECK_FALSE(run_output_json(off.out).contains("lu_growth_max"));
    // --lu-stats alone: the numbers shown, the run unchanged bit for bit
    {
      const auto st = run(solver, {.stats = true});
      CHECK(st.rep.stats.lu.shown);
      REQUIRE(st.out.newton_linear.has_value());
      CHECK(run_output_json(st.out).contains("\"lu_growth_max\""));
      CHECK(st.out.newton_linear.value_or(NewtonLinearOut {}).lu_growth_max
            == doctest::Approx(so.lu.growth_max));
      CHECK(st.rep.stats.factorizations == so.factorizations);
      REQUIRE(st.traj.z.size() == off.traj.z.size());
      bool identical = true;
      for (std::size_t k = 0; k < off.traj.z.size(); ++k) {
        identical = identical && st.traj.z[k] == off.traj.z[k];
      }
      CHECK(identical);
    }
    // the factors seen are the integrator's (bdf/trap: one LU)
    if (std::string {solver} != "cheb") {
      CHECK(so.lu.factors == so.factorizations);
    }

    // refinement
    {
      const auto on = run(solver, {.refine = 2});
      const auto& sn = on.rep.stats;
      CHECK(sn.lu.shown);  // on by itself with --lu-refine
      CHECK(sn.lu.refined_solves > 0);
      if (std::string {solver} != "cheb") {
        CHECK(sn.lu.refined_solves == sn.solves);
      }
      CHECK(sn.lu.refine_steps_max <= 2);
      CHECK(sn.lu.berr_max >= 0.0);
      CHECK(sn.lu.berr_max <= 1e-10);
      CHECK(diff(on, off) <= 1e-2);
      REQUIRE(on.out.newton_linear.has_value());
      CHECK(on.out.newton_linear.value_or(NewtonLinearOut {}).lu_refined_solves
            == sn.lu.refined_solves);
    }
    // perturbation (with refinement): nothing to perturb
    {
      const auto on = run(solver, {.refine = 1, .perturb = true});
      const auto& sn = on.rep.stats;
      CHECK(sn.lu.shown);
      CHECK(sn.lu.perturbations == 0);
      CHECK(diff(on, off) <= 1e-2);
    }
    // block pivots: the same trajectory
    {
      const auto on = run(solver, {.blocks = true});
      const auto& sn = on.rep.stats;
      CHECK(sn.lu.perturbations == 0);
      CHECK(sn.lu.shown);
      CHECK(on.out.newton_linear.has_value());
      CHECK(sn.lu.refined_solves == 0);
      CHECK(sn.lu.block_pivots >= 0);
      if (std::string {solver} == "cheb") {
        CHECK(sn.lu.block_pivots == 0);  // cheb ignores the option
      }
      CHECK(diff(on, off) <= 1e-2);
    }
  }
}

TEST_CASE(
    "lu stabilization: perturbation under FGMRES needs no refine")  // NOLINT
{
  const auto c =
      load_case("ieee9_classical/ieee9.json", "ieee9_classical/ieee9.dyn.json");
  auto sim = Simulation::build(c.net, c.dyn);
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  SimulationOptions opts;
  opts.solver = "bdf";
  opts.t_end = 0.5;
  opts.output_dt = 0.01;
  opts.dae.newton_krylov = true;
  opts.dae.lu_pivot_perturbation = true;  // caller_refines: FGMRES
  Trajectory traj;
  auto rep = (*sim)->run(opts, traj);
  REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
  CHECK(rep->stats.lu.shown);  // --newton-krylov shows the numbers
  CHECK(rep->stats.krylov_solves > 0);
  CHECK(rep->stats.lu.refined_solves == 0);
  CHECK(rep->stats.lu.perturbations == 0);
}
