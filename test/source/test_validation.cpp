// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * Validation against published trajectories and cross-checks between the
 * three integrators:
 *
 *  - flat start (no event): every solver stays at the equilibrium;
 *  - PSS/E references of PowerSimulationsDynamics.jl (BSD-3): OMIB
 *    GENCLS line trip, GENROU with / without saturation, GENROU + SEXS;
 *  - PowerFactory reference of TOPS (MIT): Kundur two-area, fault at B1;
 *  - IEEE 9-bus classical vs an independent Kron-reduced RK4 integrator;
 *  - convergence: trapezoidal step halving, BDF tolerance sweep,
 *    Chebyshev degree sweep on a fixed window.
 *
 * Every case prints one table row (solver, errors, wall time, Newton
 * iterations, steps / windows) used by docs/dae-validation.md.
 */
#include <array>
#include <cmath>
#include <format>
#include <numbers>
#include <print>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt/sparse_lu.hpp>

#include "error_of.hpp"
#include "ieee9_kron.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::case_path;
using gtopt::stab::test::compare;
using gtopt::stab::test::ErrStats;
using gtopt::stab::test::load_case;
using gtopt::stab::test::read_xy;

namespace
{

constexpr double k_deg = 180.0 / std::numbers::pi;

struct Run
{
  Trajectory traj {};
  RunReport rep {};
};

Run run_case(const std::string& net,
             const std::string& dyn,
             const SimulationOptions& opts,
             bool drop_events = false)
{
  auto c = load_case(net, dyn);
  if (drop_events) {
    c.dyn.event_array.clear();
  }
  auto sim = Simulation::build(c.net, c.dyn);
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  CHECK((*sim)->init_residual() < 1e-8);
  Run r;
  auto rep = (*sim)->run(opts, r.traj);
  REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
  r.rep = *rep;
  return r;
}

SimulationOptions opts_for(std::string_view solver, double t_end)
{
  SimulationOptions o;
  o.solver = solver;
  o.t_end = t_end;
  o.output_dt = 0.005;
  o.dae.rtol = 1e-6;
  o.dae.atol = 1e-8;
  o.dae.h_fixed = 0.005;
  o.dae.h_max = 0.05;
  o.dae.cheb_window_max = 0.2;
  return o;
}

void print_row(std::string_view what,
               std::string_view solver,
               const ErrStats& e,
               const RunReport& rep,
               const std::string& unit)
{
  const auto& s = rep.stats;
  std::println("| {} | {} | {:.2e} | {:.2e} {} | {:.3f} | {} | {} | {} | {} |",
               what,
               solver,
               e.max,
               e.mean,
               unit,
               rep.wall_seconds,
               s.newton_iters,
               s.steps,
               s.rejected_error + s.rejected_newton,
               s.factorizations);
}

/// Error of a trajectory column against a time series (same units).
ErrStats err_vs(const Trajectory& tr,
                const std::string& col,
                const std::vector<std::pair<double, double>>& ref,
                double scale,
                double t0,
                double t1)
{
  const int c = tr.column(col);
  REQUIRE_MESSAGE(c >= 0, col);
  return compare(ref, [&](double t) { return scale * tr.at(c, t); }, t0, t1);
}

/// Max |a − b| of one column of two runs on the output grid.
double cross_err(const Trajectory& a,
                 const Trajectory& b,
                 const std::string& col)
{
  const int ca = a.column(col);
  const int cb = b.column(col);
  double e = 0.0;
  for (std::size_t k = 0; k < a.t.size(); ++k) {
    e = std::max(
        e, std::abs(a.z[k][static_cast<std::size_t>(ca)] - b.at(cb, a.t[k])));
  }
  return e;
}

constexpr std::array<std::string_view, 3> k_solvers {"bdf", "trap", "cheb"};

}  // namespace

TEST_CASE("Flat start stays at the equilibrium")  // NOLINT
{
  for (const auto& solver : k_solvers) {
    CAPTURE(solver);
    auto r = run_case("kundur_k2a/k2a.json",
                      "kundur_k2a/k2a.dyn.json",
                      opts_for(solver, 2.0),
                      /*drop_events=*/true);
    double drift = 0.0;
    for (const auto& name : {"G1.dw", "G2.dw", "G3.dw", "G4.dw"}) {
      for (const double v : r.traj.series(name)) {
        drift = std::max(drift, std::abs(v));
      }
    }
    for (int g = 1; g <= 4; ++g) {
      const auto d = r.traj.series(std::format("G{}.delta", g));
      drift = std::max(drift, std::abs(d.back() - d.front()));
    }
    CHECK(drift < 1e-7);
  }
}

TEST_CASE("PSD Test01: OMIB GENCLS line trip vs PSS/E")  // NOLINT
{
  const auto ref =
      read_xy(case_path("psd_omib/reference/Test01_delta.csv"), 0, 1);
  REQUIRE(ref.size() > 1000);
  std::println(
      "\n| case | solver | max err | mean err | wall s | Newton | "
      "steps | rejected | LU |");
  for (const auto& solver : k_solvers) {
    auto r = run_case(
        "psd_omib/omib.json", "psd_omib/omib.dyn.json", opts_for(solver, 20.0));
    auto e = err_vs(r.traj, "G102.delta", ref, k_deg, 0.0, 20.0);
    e.max /= k_deg;
    e.mean /= k_deg;
    print_row("OMIB δ", solver, e, r.rep, "rad");
    CHECK(e.max < 2e-3);
  }
}

TEST_CASE("PSD GENROU (sat / no sat) and SEXS vs PSS/E")  // NOLINT
{
  struct C
  {
    std::string dyn;
    std::string ref;
  };
  for (const auto& c :
       {C {.dyn = "psd_three_bus/genrou.dyn.json", .ref = "TEST_GENROU.csv"},
        C {.dyn = "psd_three_bus/genrou_nosat.dyn.json",
           .ref = "TEST_GENROU_NO_SAT.csv"}})
  {
    const auto ref =
        read_xy(case_path("psd_three_bus/reference/" + c.ref), 0, 1);
    REQUIRE(ref.size() > 1000);
    for (const auto& solver : k_solvers) {
      auto r = run_case(
          "psd_three_bus/three_bus.json", c.dyn, opts_for(solver, 20.0));
      auto e = err_vs(r.traj, "G102.delta", ref, k_deg, 0.0, 20.0);
      e.max /= k_deg;
      e.mean /= k_deg;
      print_row(c.ref, solver, e, r.rep, "rad");
      CHECK(e.max < 5e-3);
    }
  }
  const auto path = case_path("psd_three_bus/reference/SEXS_RESULTS.csv");
  const auto v_ref = read_xy(path, 0, 1);
  const auto vf_ref = read_xy(path, 0, 6);
  for (const auto& solver : k_solvers) {
    auto r = run_case("psd_three_bus/three_bus.json",
                      "psd_three_bus/sexs.dyn.json",
                      opts_for(solver, 20.0));
    const auto vm = r.traj.vmag("B102");
    const int ce = r.traj.column("G102.sexs.efd");
    REQUIRE(ce >= 0);
    std::vector<double> tt(r.traj.t);
    auto vm_at = [&](double t)
    {
      const auto it = std::ranges::upper_bound(tt, t);
      const auto k = static_cast<std::size_t>(std::clamp<std::ptrdiff_t>(
          it - tt.begin(), 1, static_cast<std::ptrdiff_t>(tt.size()) - 1));
      const double s = (t - tt[k - 1]) / (tt[k] - tt[k - 1]);
      return ((1.0 - s) * vm[k - 1]) + (s * vm[k]);
    };
    // the algebraic V jumps at the trip: the reference holds both the
    // pre- and the post-event row at t = 1, so skip that instant
    auto both = [](ErrStats a, const ErrStats& b)
    {
      const double sum = (a.mean * static_cast<double>(a.n))
          + (b.mean * static_cast<double>(b.n));
      a.max = std::max(a.max, b.max);
      a.n += b.n;
      a.mean = a.n > 0 ? sum / static_cast<double>(a.n) : 0.0;
      return a;
    };
    const auto ev = both(compare(v_ref, vm_at, 0.0, 0.999),
                         compare(v_ref, vm_at, 1.001, 20.0));
    const auto ef =
        compare(vf_ref, [&](double t) { return r.traj.at(ce, t); }, 0.0, 20.0);
    print_row("SEXS V102", solver, ev, r.rep, "pu");
    print_row("SEXS Efd", solver, ef, r.rep, "pu");
    CHECK(ev.max < 1e-2);  // PSD's own criterion vs PSS/E
    CHECK(ef.max < 1e-2);
  }
}

TEST_CASE("Kundur two-area vs PowerFactory (TOPS reference)")  // NOLINT
{
  const auto path = case_path("kundur_k2a/reference/powerfactory_k2a.csv");
  for (const auto& solver : k_solvers) {
    auto r = run_case("kundur_k2a/k2a.json",
                      "kundur_k2a/k2a.dyn.json",
                      opts_for(solver, 10.0));
    ErrStats worst_d;
    ErrStats worst_w;
    for (int g = 1; g <= 4; ++g) {
      // δ = unwrap(phi + π/2), Δω = speed − 1 (TOPS validation_functions)
      auto phi = read_xy(path, 0, static_cast<std::size_t>(g));
      double prev = 0.0;
      double shift = 0.0;
      for (std::size_t k = 0; k < phi.size(); ++k) {
        double v = phi[k].second + (std::numbers::pi / 2.0) + shift;
        if (k > 0) {
          while (v - prev > std::numbers::pi) {
            v -= 2.0 * std::numbers::pi;
            shift -= 2.0 * std::numbers::pi;
          }
          while (v - prev < -std::numbers::pi) {
            v += 2.0 * std::numbers::pi;
            shift += 2.0 * std::numbers::pi;
          }
        }
        phi[k].second = v;
        prev = v;
      }
      auto spd = read_xy(path, 0, static_cast<std::size_t>(g) + 4);
      for (auto& [t, v] : spd) {
        v -= 1.0;
      }
      const auto ed =
          err_vs(r.traj, std::format("G{}.delta", g), phi, 1.0, 0.0, 10.0);
      const auto ew =
          err_vs(r.traj, std::format("G{}.dw", g), spd, 1.0, 0.0, 10.0);
      if (ed.max > worst_d.max) {
        worst_d = ed;
      }
      if (ew.max > worst_w.max) {
        worst_w = ew;
      }
    }
    print_row("k2a δ (worst G)", solver, worst_d, r.rep, "rad");
    print_row("k2a Δω (worst G)", solver, worst_w, r.rep, "pu");
    CHECK(worst_d.mean < 0.02);  // TOPS' acceptance criterion
    CHECK(worst_w.max < 2e-3);
  }
}

TEST_CASE("Kundur fault clearing on every LU backend")  // NOLINT
{
  // The consistent reinit at the fault clearing gives a matrix whose
  // KLU block-triangular form (fixed at analyze) has a numerically zero
  // transversal: KLU calls it singular although cond = 78.  The rescue
  // backend must take that factorization and leave the rest to KLU.
  for (const auto b : {gtopt::sparse_lu::Backend::klu,
                       gtopt::sparse_lu::Backend::eigen,
                       gtopt::sparse_lu::Backend::superlu})
  {
    if (!gtopt::sparse_lu::is_available(b)) {
      continue;
    }
    for (const auto& solver : k_solvers) {
      // reference: the same integrator on the default backend
      const auto ref = run_case("kundur_k2a/k2a.json",
                                "kundur_k2a/k2a.dyn.json",
                                opts_for(solver, 2.0));
      const int g1 = ref.traj.column("G1.delta");
      REQUIRE(g1 >= 0);
      auto o = opts_for(solver, 2.0);
      o.dae.linear_solver = gtopt::sparse_lu::backend_name(b);
      CAPTURE(o.dae.linear_solver);
      CAPTURE(solver);
      const auto r =
          run_case("kundur_k2a/k2a.json", "kundur_k2a/k2a.dyn.json", o);
      CHECK(r.rep.linear_backend.contains(o.dae.linear_solver));
      CHECK(r.traj.at(g1, 2.0)
            == doctest::Approx(ref.traj.at(g1, 2.0)).epsilon(1e-6));
    }
  }
}

TEST_CASE("IEEE 9-bus classical vs Kron-reduced RK4")  // NOLINT
{
  auto c =
      load_case("ieee9_classical/ieee9.json", "ieee9_classical/ieee9.dyn.json");
  auto lf = solve_load_flow(c.net);
  REQUIRE_MESSAGE(lf.has_value(), gtopt::stab::test::error_of(lf));
  const auto kron = gtopt::stab::test::Ieee9Kron::build(c, *lf);
  // RK4, h = 1e-4, steps aligned with 1.0 and 1.083; a sample every 50
  std::vector<std::pair<double, double>> ref21;
  std::vector<std::pair<double, double>> ref31;
  kron.simulate(1.0,
                1.083,
                3.0,
                1e-4,
                50,
                [&](double t, std::span<const double> d)
                {
                  ref21.emplace_back(t, d[1] - d[0]);
                  ref31.emplace_back(t, d[2] - d[0]);
                });
  for (const auto& solver : k_solvers) {
    auto r = run_case("ieee9_classical/ieee9.json",
                      "ieee9_classical/ieee9.dyn.json",
                      opts_for(solver, 3.0));
    const int c1 = r.traj.column("G1.delta");
    const int c2 = r.traj.column("G2.delta");
    const int c3 = r.traj.column("G3.delta");
    const auto e21 = compare(
        ref21,
        [&](double tq) { return r.traj.at(c2, tq) - r.traj.at(c1, tq); },
        0.0,
        3.0);
    const auto e31 = compare(
        ref31,
        [&](double tq) { return r.traj.at(c3, tq) - r.traj.at(c1, tq); },
        0.0,
        3.0);
    const ErrStats worst = e21.max > e31.max ? e21 : e31;
    print_row("IEEE9 δij vs RK4", solver, worst, r.rep, "rad");
    CHECK(worst.max < 5e-3);
  }
}

TEST_CASE("A vs B and convergence studies"
          * doctest::test_suite("validation"))  // NOLINT
{
  const std::string net = "kundur_k2a/k2a.json";
  const std::string dyn = "kundur_k2a/k2a.dyn.json";
  const double t_end = 5.0;
  auto tight = opts_for("bdf", t_end);
  tight.dae.rtol = 1e-8;
  tight.dae.atol = 1e-10;
  tight.dae.h_max = 0.01;
  const auto ref = run_case(net, dyn, tight);
  const std::string col = "G1.delta";
  std::println(
      "\n| study | setting | max |δ1 − δ1_ref| rad | wall s | Newton | "
      "steps |");
  for (const double rtol : {1e-3, 1e-4, 1e-5, 1e-6}) {
    auto o = opts_for("bdf", t_end);
    o.dae.rtol = rtol;
    o.dae.atol = rtol * 1e-2;
    const auto r = run_case(net, dyn, o);
    std::println("| bdf | rtol {:.0e} | {:.2e} | {:.3f} | {} | {} |",
                 rtol,
                 cross_err(r.traj, ref.traj, col),
                 r.rep.wall_seconds,
                 r.rep.stats.newton_iters,
                 r.rep.stats.steps);
  }
  double prev = 0.0;
  for (const double h : {0.01, 0.005, 0.0025, 0.00125}) {
    auto o = opts_for("trap", t_end);
    o.dae.h_fixed = h;
    o.dae.trap_newton_tol = 1e-5;
    const auto r = run_case(net, dyn, o);
    const double e = cross_err(r.traj, ref.traj, col);
    std::println("| trap | h {} | {:.2e} (ratio {:.2f}) | {:.3f} | {} | {} |",
                 h,
                 e,
                 prev > 0.0 ? prev / e : 0.0,
                 r.rep.wall_seconds,
                 r.rep.stats.newton_iters,
                 r.rep.stats.steps);
    prev = e;
  }
  for (const int deg : {4, 6, 8, 10, 12}) {
    auto o = opts_for("cheb", t_end);
    o.dae.cheb_fixed = true;
    o.dae.cheb_degree = deg;
    o.dae.cheb_max_degree = 16;
    o.dae.cheb_window = 0.1;
    o.dae.cheb_newton_tol = 1e-3;
    const auto r = run_case(net, dyn, o);
    std::println("| cheb | N {} H 0.1 | {:.2e} | {:.3f} | {} | {} |",
                 deg,
                 cross_err(r.traj, ref.traj, col),
                 r.rep.wall_seconds,
                 r.rep.stats.newton_iters,
                 r.rep.stats.steps);
  }
  for (const auto& solver : k_solvers) {
    const auto r = run_case(net, dyn, opts_for(solver, t_end));
    std::println("| A vs B | {} default | {:.2e} | {:.3f} | {} | {} |",
                 solver,
                 cross_err(r.traj, ref.traj, col),
                 r.rep.wall_seconds,
                 r.rep.stats.newton_iters,
                 r.rep.stats.steps);
  }
}

namespace
{

/// The smallest wall time of `reps` identical runs (the timing tables
/// of docs/dae-validation.md; the trajectories are identical).
Run run_min(const std::string& net,
            const std::string& dyn,
            const SimulationOptions& o,
            int reps = 3)
{
  Run best = run_case(net, dyn, o);
  for (int k = 1; k < reps; ++k) {
    auto r = run_case(net, dyn, o);
    if (r.rep.wall_seconds < best.rep.wall_seconds) {
      best = std::move(r);
    }
  }
  return best;
}

}  // namespace

TEST_CASE("Work-precision: BDF vs coupled and Schur Chebyshev"
          * doctest::test_suite("validation"))  // NOLINT
{
  struct Case
  {
    std::string name, net, dyn, col;
    double t_end;
  };
  const std::array cases {
      Case {.name = "Kundur",
            .net = "kundur_k2a/k2a.json",
            .dyn = "kundur_k2a/k2a.dyn.json",
            .col = "G1.delta",
            .t_end = 5.0},
      Case {.name = "IEEE 9",
            .net = "ieee9_classical/ieee9.json",
            .dyn = "ieee9_classical/ieee9.dyn.json",
            .col = "G2.delta",
            .t_end = 3.0},
  };
  std::println(
      "\n| case | solver | rtol | max err rad | wall ms | Newton | "
      "steps | LU |");
  for (const auto& c : cases) {
    auto tight = opts_for("bdf", c.t_end);
    tight.dae.rtol = 1e-10;
    tight.dae.atol = 1e-12;
    tight.dae.h_max = 0.005;
    const auto ref = run_case(c.net, c.dyn, tight);
    for (const std::string_view variant : {"bdf", "cheb coupled", "cheb schur"})
    {
      for (const double rtol : {1e-3, 1e-4, 1e-6, 1e-8}) {
        auto o =
            opts_for(variant.starts_with("cheb") ? "cheb" : "bdf", c.t_end);
        o.dae.rtol = rtol;
        o.dae.atol = rtol * 1e-2;
        o.dae.cheb_linear = variant == "cheb coupled" ? "coupled" : "schur";
        // integrator cost only: the output projection is a fixed cost per
        // sample, the same for every integrator
        o.consistent_output = false;
        const auto r = run_min(c.net, c.dyn, o);
        const double e = cross_err(r.traj, ref.traj, c.col);
        std::println("| {} | {} | {:.0e} | {:.2e} | {:.1f} | {} | {} | {} |",
                     c.name,
                     variant,
                     rtol,
                     e,
                     1e3 * r.rep.wall_seconds,
                     r.rep.stats.newton_iters,
                     r.rep.stats.steps,
                     r.rep.stats.factorizations);
        CHECK(e < 1e-1);
      }
    }
  }
}

TEST_CASE(
    "Schur and coupled Chebyshev windows give the same trajectory")  // NOLINT
{
  // Same windows, same Newton iterates up to round-off: the decoupled
  // solve is an exact similarity of the coupled simplified-Newton matrix.
  auto o = opts_for("cheb", 2.0);
  o.dae.cheb_fixed = true;
  o.dae.cheb_window = 0.05;
  o.dae.cheb_degree = 8;
  const auto a = run_case("kundur_k2a/k2a.json", "kundur_k2a/k2a.dyn.json", o);
  o.dae.cheb_linear = "coupled";
  const auto b = run_case("kundur_k2a/k2a.json", "kundur_k2a/k2a.dyn.json", o);
  CHECK(a.rep.stats.steps == b.rep.stats.steps);
  for (const auto* col : {"G1.delta", "G2.delta", "G3.dw", "G4.delta"}) {
    CAPTURE(col);
    CHECK(cross_err(a.traj, b.traj, col) < 1e-9);
  }
}

TEST_CASE(
    "LU backend selection: gtopt-lu by default, others only by name")  // NOLINT
{
  using gtopt::sparse_lu::Backend;
  CHECK(resolve_lu_backend("").value_or(Backend::klu) == Backend::builtin);
  CHECK(resolve_lu_backend("auto").value_or(Backend::klu) == Backend::builtin);
  CHECK(resolve_lu_backend("gtopt-lu").value_or(Backend::klu)
        == Backend::builtin);
  CHECK(resolve_lu_backend("gtopt_lu").value_or(Backend::klu)
        == Backend::builtin);
  CHECK(resolve_lu_backend("builtin").value_or(Backend::klu)
        == Backend::builtin);  // legacy name of the same backend
  CHECK_FALSE(resolve_lu_backend("pivoting").has_value());
  CHECK_FALSE(resolve_lu_backend("nonexistent").has_value());
  CHECK(DaeOptions {}.linear_solver == "gtopt-lu");
  for (const auto& solver : k_solvers) {
    CAPTURE(solver);
    const auto r = run_case("kundur_k2a/k2a.json",
                            "kundur_k2a/k2a.dyn.json",
                            opts_for(solver, 1.5));
    CHECK(r.rep.linear_backend == "gtopt-lu");
  }
  // the old node-major coupled window has zero pivots (D_jj = 0 at the
  // middle node of an even N): the strict static order must fail
  // loudly and name the option, never switch backend
  auto o = opts_for("cheb", 1.5);
  o.dae.cheb_linear = "coupled";
  o.dae.cheb_coupled_node_major = true;
  o.dae.cheb_degree = 8;
  o.dae.cheb_adapt_degree = false;
  o.dae.lu_threshold_fallback = false;
  auto c = load_case("kundur_k2a/k2a.json", "kundur_k2a/k2a.dyn.json");
  auto sim = Simulation::build(c.net, c.dyn);
  REQUIRE(sim.has_value());
  Trajectory tr;
  const auto rep = (*sim)->run(o, tr);
  REQUIRE_FALSE(rep.has_value());
  CHECK(rep.error().contains("--lu klu|eigen|superlu"));
  CHECK(rep.error().contains("gtopt-lu"));
  // default: the builtin re-pivots the zero pivots itself (threshold
  // fallback, still builtin) and the run completes
  o.dae.lu_threshold_fallback = true;
  {
    auto sim_fb = Simulation::build(c.net, c.dyn);
    REQUIRE(sim_fb.has_value());
    Trajectory tr_fb;
    const auto rep_fb = (*sim_fb)->run(o, tr_fb);
    CHECK(rep_fb.has_value());
    CHECK((rep_fb && rep_fb->linear_backend == "gtopt-lu"));
  }
  o.dae.lu_threshold_fallback = false;
  // the reversed unknown-major order factors with builtin
  o.dae.cheb_coupled_node_major = false;
  auto sim2 = Simulation::build(c.net, c.dyn);
  REQUIRE(sim2.has_value());
  Trajectory tr2;
  CHECK((*sim2)->run(o, tr2).has_value());
}

TEST_CASE("Dense output satisfies the algebraic constraints")  // NOLINT
{
  // Kundur, fault on and cleared: every output sample (interpolated
  // between steps) is projected onto phi_alg = 0; the raw interpolant
  // leaves a network current-balance residual of order 1e-2 p.u.
  for (const auto& solver : k_solvers) {
    CAPTURE(solver);
    for (const bool consistent : {false, true}) {
      auto o = opts_for(solver, 3.0);
      o.consistent_output = consistent;
      o.check_output_residual = true;
      const auto r =
          run_case("kundur_k2a/k2a.json", "kundur_k2a/k2a.dyn.json", o);
      std::println("| {} | consistent_output {} | max |phi_alg| {:.2e} |",
                   solver,
                   consistent,
                   r.rep.output_residual);
      CHECK(r.rep.output_residual >= 0.0);
      if (consistent) {
        CHECK(r.rep.output_residual < 1e-9);
      }
    }
  }
}
