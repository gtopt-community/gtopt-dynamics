// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * Algebraic solves across a kink of phi and voltage collapse
 * (`robust_algebraic_newton`, `AlgebraicCollapse`):
 *
 *  - toy problems: a continuous, piecewise-linear current balance (a
 *    load's constant-power / constant-impedance break, PSS/E PQBRAK)
 *    whose root a simplified Newton 2-cycles around (solvable: the
 *    output projection's rescue finds it), and a fold with no root (the
 *    re-initialisation stops with the `k_no_algebraic_solution` kind);
 *  - the three Kundur two-area twins of cases/kundur_edac/collapse
 *    (README.md there): (a) the output projection at V9 = 0.70 just
 *    after the PQBRAK break, a solvable point; (b) the re-initialisation
 *    after UFLS stage 1, past the fold (no solution); (c) G4 tripped,
 *    the trajectory reaches the fold at V9 = 0.70 and the step fails;
 *  - the oracle maps a collapse to an insecure contingency.
 */
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <expected>
#include <format>
#include <limits>
#include <memory>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <daw/json/daw_json_link.h>
#include <doctest/doctest.h>
#include <gtopt_stability/dae_solver.hpp>
#include <gtopt_stability/json/json_oracle_detail.hpp>
#include <gtopt_stability/models/control_dae.hpp>
#include <gtopt_stability/oracle_plugin.hpp>
#include <gtopt_stability/simulation.hpp>
#include <gtopt_stability/stability_env.hpp>

#include "error_of.hpp"
#include "jacobian_fd.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::case_path;
using gtopt::stab::test::check_fd;
using gtopt::stab::test::k_all_dyn;
using gtopt::stab::test::k_all_net;
using gtopt::stab::test::load_case;

namespace
{

/// One "bus" B9 (unknowns B9.vr, B9.vi) and a differential x' = 0.  The
/// vr row is continuous and piecewise linear with a kink at vr = k:
///
///   f(v) = f_k + a (v − k)   (v < k),   f_k + b (v − k)   (v >= k),
///
/// the vi row is vi = 0.  a, b of the same sign with a root on one side:
/// solvable; of opposite signs with f_k != 0: a fold, no root.
class Kink final : public DaeDevice
{
public:
  Kink(double k, double fk, double a, double b)
      : m_k_(k)
      , m_fk_(fk)
      , m_a_(a)
      , m_b_(b)
  {
  }
  [[nodiscard]] std::string_view model() const noexcept override
  {
    return "kink";
  }
  [[nodiscard]] const std::string& name() const noexcept override
  {
    return m_name_;
  }
  void declare(DaeProblem& problem) override
  {
    m_x_ = problem.add_var("x", VarKind::differential, 1.0);
    m_vr_ = problem.add_var("B9.vr", VarKind::algebraic, 0.0);
    m_vi_ = problem.add_var("B9.vi", VarKind::algebraic, 0.0);
  }
  void residual(double /*t*/,
                std::span<const double> z,
                std::span<double> phi) const override
  {
    const double v = z[m_vr_.pos()];
    phi[m_vr_.pos()] += m_fk_ + (slope(v) * (v - m_k_));
    phi[m_vi_.pos()] += z[m_vi_.pos()];
  }
  void jacobian(double /*t*/,
                std::span<const double> z,
                JacobianSink& jac) const override
  {
    jac.add_unsymmetric(eq_of(m_x_), m_x_, 0.0);
    jac.add_unsymmetric(eq_of(m_vr_), m_vr_, slope(z[m_vr_.pos()]));
    jac.add_unsymmetric(eq_of(m_vi_), m_vi_, 1.0);
  }
  [[nodiscard]] std::expected<void, std::string> initialize(
      std::span<double> /*z*/) override
  {
    return {};
  }

private:
  [[nodiscard]] double slope(double v) const noexcept
  {
    return v < m_k_ ? m_a_ : m_b_;
  }

  std::string m_name_ {"kink"};
  double m_k_, m_fk_, m_a_, m_b_;
  VarIdx m_x_ {}, m_vr_ {}, m_vi_ {};
};

std::unique_ptr<DaeProblem> make_kink(double fk, double a, double b)
{
  auto p = std::make_unique<DaeProblem>();
  p->add_device(std::make_unique<Kink>(0.7, fk, a, b));
  auto r = p->finalize({}, {});
  REQUIRE_MESSAGE(r.has_value(), gtopt::stab::test::error_of(r));
  return p;
}

/// Index of the unknown `name` (the toy problems' B9.vr).
std::size_t var_pos(const DaeProblem& p, std::string_view name)
{
  const auto& vars = p.vars();
  for (std::size_t i = 0; i < vars.size(); ++i) {
    if (vars[i].name == name) {
      return i;
    }
  }
  FAIL("no unknown ", name);
  return 0;
}

/// The Kundur twin of cases/kundur_edac/collapse (`net`, `dyn` there).
std::unique_ptr<Simulation> kundur_twin(const std::string& net,
                                        const std::string& dyn)
{
  const auto c =
      load_case("kundur_edac/collapse/" + net, "kundur_edac/collapse/" + dyn);
  auto sim = Simulation::build(c.net, c.dyn);
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  return std::move(*sim);
}

}  // namespace

TEST_CASE("robust Newton: a kink the simplified Newton 2-cycles on")  // NOLINT
{
  // f = 0.01 + (v − 0.7) below the kink, 0.01 + 0.4 (v − 0.7) above:
  // the root is v = 0.69, below; the slope above (0.4) extrapolates to
  // 0.675.  From v = 0.701 the projector factors the upper slope once
  // and keeps it: 0.701 -> 0.675 -> 0.7125 -> 0.675 ... with |f| = 0.015
  // (one refresh per sample, already taken at the start)
  auto p = make_kink(0.01, 1.0, 0.4);
  const auto n = static_cast<std::size_t>(p->size());
  const auto vr = var_pos(*p, "B9.vr");
  AlgebraicProjector proj;
  REQUIRE(proj.setup(*p, "builtin", 1e-10).has_value());
  std::vector<double> z(n, 0.0);
  z[vr] = 0.701;
  auto r = proj.project(0.0, z);
  REQUIRE_MESSAGE(r.has_value(), gtopt::stab::test::error_of(r));
  CHECK(proj.rescues() == 1);
  CHECK(z[vr] == doctest::Approx(0.69).epsilon(1e-12));
  CHECK(algebraic_residual(*p, 0.0, z) <= 1e-10);
  CHECK_FALSE(proj.collapse().has_value());

  SUBCASE("robust_algebraic_newton itself: two full steps")
  {
    std::vector<double> z2(n, 0.0);
    z2[vr] = 0.701;
    DaeLinearSolver lu;
    REQUIRE(lu.setup(p->pattern(), "builtin").has_value());
    auto rr = robust_algebraic_newton(*p, 0.0, z2, lu);
    REQUIRE(rr.has_value());
    CHECK(rr->converged);
    CHECK_FALSE(rr->stalled);
    CHECK(rr->iterations == 2);
    CHECK(z2[vr] == doctest::Approx(0.69).epsilon(1e-12));
  }
}

TEST_CASE("robust Newton: a fold has no solution, the kind says so")  // NOLINT
{
  // f = −0.014 + (v − 0.7) below, −0.014 − (v − 0.7) above: f < 0
  // everywhere (the lower piece's root 0.714 is above the kink, the
  // upper's 0.686 below it; the slopes have opposite signs, the map folds
  // at the kink).  Full Newton 2-cycles 0.686 <-> 0.714; damped Newton
  // closes on the kink, where |f| = 0.014 is the least residual.
  auto p = make_kink(-0.014, 1.0, -1.0);
  const auto n = static_cast<std::size_t>(p->size());
  const auto vr = var_pos(*p, "B9.vr");
  std::vector<double> z(n, 0.0);
  z[vr] = 0.69;
  std::vector<double> zdot(n, 0.0);
  DaeLinearSolver lu;
  REQUIRE(lu.setup(p->pattern(), "builtin").has_value());
  AlgebraicCollapse c;
  auto r = reinit_algebraic(*p, 1.5, z, zdot, lu, nullptr, {}, &c);
  REQUIRE_FALSE(r.has_value());
  const auto& e = r.error();
  CHECK(is_no_algebraic_solution(e));
  CHECK(e.contains("voltage collapse at t = 1.500000 s, bus B9"));
  CHECK(c.t == doctest::Approx(1.5));
  CHECK(c.bus == "B9");
  CHECK(c.row == "B9.vr");
  CHECK(c.vm == doctest::Approx(0.7).epsilon(1e-3));
  CHECK(c.residual == doctest::Approx(0.014).epsilon(1e-2));
  CHECK(c.vmin_bus == "B9");
  // a non-smooth fold: the Jacobian at the stall is regular (slopes ±1,
  // the vi row 1), not the near-singular J of a smooth nose
  CHECK(c.evidence == CollapseEvidence::regular);
  CHECK(c.sigma_min == doctest::Approx(1.0).epsilon(1e-6));
  CHECK(c.sigma_bus_share == doctest::Approx(1.0));
  CHECK(e.contains("regular, a non-smooth fold"));
  MESSAGE(e);

  SUBCASE("a solver failure is not of the kind")
  {
    CHECK_FALSE(is_no_algebraic_solution(
        "algebraic re-initialisation did not converge at t = 1"));
    CHECK_FALSE(is_no_algebraic_solution(
        "bdf: step size 4.1e-13 below h_min at t = 4.2"));
  }
}

TEST_CASE(
    "Kundur twin (a): the output projection across L2's PQBRAK break")  // NOLINT
{
  // loads x0.7, G1 = G2 = 450 MW, G4 = 750 MW, G3 the slack, G2 out
  // (PQ bus, tripped at t = 0), G1 tripped at 1 s, UFLS off; ZIP loads
  // P constant power, Q constant impedance.  Area 1 has no unit after
  // the trip: B7 at 0.39 p.u., L1 constant impedance (below vlow = 0.7);
  // B9 rises through 0.7 at t = 5.3175 s on the BDF interpolant and at
  // 5.3411 s on the projected samples (L2 back to constant power).
  // The sample at 5.33 s starts at V9 = 0.700004: the simplified Newton
  // factors the constant-power side, lands at V9 = 0.697 and oscillates
  // 0.696 <-> 0.745 with a growing residual (2e-3 -> 4e-2 in 10
  // iterations); Newton with a fresh Jacobian converges in <= 3 at every
  // sample (gdb on the batch binary).  The point is solvable: the run
  // without the projection reaches 10 s.  Before the fix: "output
  // projection at t = 5.33: the algebraic residual did not fall below
  // 1e-10 in 10 iterations".
  auto sim =
      kundur_twin("k2a_l07_g2out.json", "g1trip_g2out_zip_pq_qz.dyn.json");
  SimulationOptions opts;
  opts.t_end = 6.0;
  opts.output_dt = 0.01;
  opts.check_output_residual = true;
  opts.output_projection_tol = 1e-10;  // the bound that failed
  Trajectory traj;
  auto rep = sim->run(opts, traj);
  REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
  CHECK_FALSE(sim->last_collapse().has_value());
  CHECK(rep->output_residual <= 1e-10);
  // the samples around the break are consistent and B9 crosses 0.7.
  // The samples are projected (phi_alg = 0 at the interpolated states):
  // 0.699107 (5.30), 0.699692 (5.33), 0.699902 (5.34), 0.700798 (5.35),
  // the same on the commit that added this test and on every
  // batch since; 5.34 lies before the projected crossing (5.3411 s), so
  // the check above 0.7 is at 5.35.
  const auto v9 = traj.vmag("B9");
  REQUIRE(v9.size() == traj.t.size());
  for (std::size_t k = 0; k < v9.size(); ++k) {
    if (std::abs(traj.t[k] - 5.30) < 1e-9) {
      CHECK(v9[k] < 0.7);
    }
    if (std::abs(traj.t[k] - 5.35) < 1e-9) {
      CHECK(v9[k] > 0.7);
    }
  }
}

TEST_CASE("Kundur twin (b): UFLS stage 1 past the fold, a collapse")  // NOLINT
{
  // loads x0.5, G1 = G2 = G4 = 350 MW, G2 out, G1 tripped at 1 s, UFLS
  // on (edac.json); P constant power, Q constant impedance.  Stage 1 of
  // both loads picks up at 3.854 s (49.3 Hz), trips at 3.954 s and
  // sheds 5 % at 4.0338 s (+0.08 s breaker).  V7 = 0.677 there (L1
  // constant impedance); after the shedding the constant-impedance
  // equations have their root at V7 = 0.714 (above vlow: L1 would be
  // constant power) and the constant-power ones at V7 = 0.677 (below
  // vlow): neither piece has a root on its own side, and det J changes
  // sign across the break (−1 on the impedance side, +1 on the power
  // side, the reinit matrix at the 2-cycle points).  Newton 2-cycles
  // 0.6744 <-> 0.7139 for 40 iterations.  No solution near the
  // trajectory: a voltage collapse, not a solver failure.  Before the
  // fix: "algebraic re-initialisation did not converge at t =
  // 4.033792997899035".
  auto sim =
      kundur_twin("k2a_l05_g2out.json", "g1trip_g2out_zip_pq_qz_edac.dyn.json");
  SimulationOptions opts;
  opts.t_end = 6.0;
  opts.output_dt = 0.01;
  Trajectory traj;
  auto rep = sim->run(opts, traj);
  REQUIRE_FALSE(rep.has_value());
  const auto& e = rep.error();
  MESSAGE(e);
  CHECK(is_no_algebraic_solution(e));
  CHECK(e.contains("algebraic re-initialisation"));
  REQUIRE(sim->last_collapse().has_value());
  const auto c = sim->last_collapse().value_or(AlgebraicCollapse {});
  CHECK(c.t == doctest::Approx(4.0337930).epsilon(1e-6));
  CHECK(c.residual > 1e-6);
  CHECK_FALSE(c.vmin_bus.empty());
  CHECK(c.vmin < 0.75);
  // the shedding happened (the collapse is its re-initialisation)
  double shed = 0.0;
  for (const auto& ev : sim->topology().events()) {
    if (ev.action == "shed_load") {
      shed += ev.amount_mw;
    }
  }
  CHECK(shed > 0.0);
}

TEST_CASE(
    "Kundur twin (c): G4 trip, the trajectory reaches the fold")  // NOLINT
{
  // loads x0.7, G1 = G2 = 450 MW, G4 = 750 MW, G4 tripped at 1 s
  // instead of G1, UFLS on; P and Q constant power.  L2 at B9 runs as
  // constant impedance (V9 0.21 .. 0.69) and V9 rises to 0.7 at
  // 4.20076 s: past it L2 is constant power, and that branch has no
  // solution there (forcing L2 constant power from 4.19 s: bdf h_min at
  // 4.17 s; constant impedance: V9 goes on to 0.81).  The bdf Newton
  // 2-cycles across the break (iterate 0.7008 -> 0.6973) and the step
  // falls below h_min; the worst unknown it names, fm_B9.rocof, is the
  // frequency meter's derivative, not a chattering root (3 duplicate
  // crossings in the whole run, all at 1.01 - 1.05 s).  Before the fix:
  // "bdf: step size 4.129e-13 below h_min at t = 4.200763685 (5 Newton
  // and 0 error-test rejections in a row; last: Newton, worst unknown
  // 'fm_B9.rocof')".
  auto sim = kundur_twin("k2a_l07.json", "g4trip_zip_pq_qp_edac.dyn.json");
  SimulationOptions opts;
  opts.t_end = 6.0;
  opts.output_dt = 0.01;
  Trajectory traj;
  auto rep = sim->run(opts, traj);
  REQUIRE_FALSE(rep.has_value());
  const auto& e = rep.error();
  MESSAGE(e);
  CHECK(is_no_algebraic_solution(e));
  CHECK(e.contains("h_min"));  // the solver's own message follows
  REQUIRE(sim->last_collapse().has_value());
  const auto c = sim->last_collapse().value_or(AlgebraicCollapse {});
  CHECK(c.t == doctest::Approx(4.20076).epsilon(1e-4));
  CHECK(c.residual > 1e-6);
}

TEST_CASE("output projection: the verdict does not depend on it")  // NOLINT
{
  // twins (a), (b), (c): the same outcome, instant and steps with the
  // samples projected, not projected (SimulationOptions::project_samples)
  // and with no samples at all
  struct Case
  {
    std::string net;
    std::string dyn;
    bool collapses {false};
  };
  const std::vector<Case> cases {
      {.net = "k2a_l07_g2out.json", .dyn = "g1trip_g2out_zip_pq_qz.dyn.json"},
      {.net = "k2a_l05_g2out.json",
       .dyn = "g1trip_g2out_zip_pq_qz_edac.dyn.json",
       .collapses = true},
      {.net = "k2a_l07.json",
       .dyn = "g4trip_zip_pq_qp_edac.dyn.json",
       .collapses = true},
  };
  for (const auto& k : cases) {
    CAPTURE(k.dyn);
    std::vector<double> t_end;
    std::vector<long> steps;
    for (const int mode : {0, 1, 2}) {
      CAPTURE(mode);
      auto sim = kundur_twin(k.net, k.dyn);
      SimulationOptions opts;
      opts.t_end = 6.0;
      opts.output_dt = 0.01;
      opts.project_samples = mode == 0;
      opts.record_trajectory = mode != 2;
      long n = 0;
      opts.on_step = [&n](double, std::span<const double>) { ++n; };
      Trajectory traj;
      const auto rep = sim->run(opts, traj);
      CHECK(rep.has_value() == !k.collapses);
      CHECK(sim->last_collapse().has_value() == k.collapses);
      if (rep) {
        CHECK((rep->output.newton_iters > 0) == (mode == 0));
      }
      t_end.push_back(
          sim->last_collapse().value_or(AlgebraicCollapse {.t = 6.0}).t);
      steps.push_back(n);
    }
    CHECK(t_end[1] == t_end[0]);
    CHECK(t_end[2] == t_end[0]);
    CHECK(steps[1] == steps[0]);
    CHECK(steps[2] == steps[0]);
  }
}

TEST_CASE("output projection: tolerance and who still needs it")  // NOLINT
{
  const auto run = [](double tol, bool project, bool residual)
  {
    auto sim =
        kundur_twin("k2a_l07_g2out.json", "g1trip_g2out_zip_pq_qz.dyn.json");
    SimulationOptions opts;
    opts.t_end = 6.0;
    opts.output_dt = 0.01;
    opts.output_projection_tol = tol;
    opts.project_samples = project;
    opts.check_output_residual = residual;
    Trajectory traj;
    auto rep = sim->run(opts, traj);
    REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
    return std::pair {std::move(*rep), std::move(traj)};
  };
  const auto [tight, zt] = run(1e-10, true, true);
  const auto [loose, zl] = run(1e-6, true, true);
  CHECK(tight.output_residual <= 1e-10);
  CHECK(loose.output_residual <= 1e-6);
  CHECK(loose.output.newton_iters <= tight.output.newton_iters);
  CHECK(loose.stats.steps == tight.stats.steps);  // output only
  const auto vt = zt.vmag("B9");
  const auto vl = zl.vmag("B9");
  REQUIRE(vt.size() == vl.size());
  double diff = 0.0;
  for (std::size_t s = 0; s < vt.size(); ++s) {
    diff = std::max(diff, std::abs(vt[s] - vl[s]));
  }
  MESSAGE("|V9| with 1e-6 against 1e-10: ", diff, " p.u.");
  CHECK(diff < 1e-4);
  // the residual is that of a projected sample even when not asked for
  const auto [checked, zc] = run(1e-10, false, true);
  CHECK(checked.output_residual <= 1e-10);
  // refused: no tolerance
  SimulationOptions bad;
  bad.output_projection_tol = 0.0;
  CHECK_THROWS_AS(validate(bad.dae, bad), std::invalid_argument);
}

TEST_CASE("oracle: a voltage collapse is an insecure outcome")  // NOLINT
{
  // twin (b) through the env: no E_SOLVE, the contingency is insecure,
  // with the voltage margin of a collapsed bus (|V| = 0)
  const auto c = load_case("kundur_edac/collapse/k2a_l05_g2out.json",
                           "kundur_edac/collapse/"
                           "g1trip_g2out_zip_pq_qz_edac.dyn.json");
  auto env = StabilityEnv::build(c.net, c.dyn);
  REQUIRE_MESSAGE(env.has_value(), gtopt::stab::test::error_of(env));
  REQUIRE((*env)->initialize().has_value());
  OracleOptions o;
  o.t_end = 6.0;
  o.stop.on = false;
  auto r = (*env)->solve({}, o);
  REQUIRE_MESSAGE(r.has_value(), gtopt::stab::test::error_of(r));
  CHECK_FALSE(r->stable);
  CHECK(r->stats.collapses == 1);
  CHECK(r->voltage.value == doctest::Approx(-o.criteria.voltage_pu));
  CHECK(r->voltage.t > 4.03);  // stage 1's shedding (4.0338 s standalone)
  CHECK(r->voltage.t < 4.04);
  CHECK(r->voltage.where[0] != gtopt::unknown_uid);
  // the cause: a voltage collapse, not a loss of synchronism
  CHECK(r->cause == InsecureCause::voltage_collapse);
  CHECK(insecure_cause_name(r->cause) == "voltage_collapse");
  REQUIRE(r->collapse.has_value());
  const auto ci = r->collapse.value_or(CollapseInfo {});
  CHECK(ci.contingency == 0);
  CHECK(ci.t == doctest::Approx(r->voltage.t));
  CHECK(ci.bus == r->voltage.where[0]);
  CHECK(ci.vmin_bus != gtopt::unknown_uid);
  CHECK(ci.vmin < 0.75);
  CHECK(ci.vm > 0.0);
  // σ_min(∂g/∂y) at the stall is always computed: the evidence is set
  CHECK(ci.sigma_min >= 0.0);
  CHECK(ci.evidence != CollapseEvidence::unknown);
  MESSAGE("twin (b): sigma_min ",
          ci.sigma_min,
          " p.u., ",
          collapse_evidence_name(ci.evidence));
  const auto detail = insecure_detail(*r);
  MESSAGE(detail);
  const auto d = daw::json::from_json<OracleDetailCollapse>(detail);
  CHECK(d.cause == "voltage_collapse");
  CHECK(d.contingency == 0);
  CHECK(d.t == doctest::Approx(ci.t));
  CHECK(d.bus == ci.bus);
  CHECK(d.vm == doctest::Approx(ci.vm));
  CHECK(d.vmin_bus == ci.vmin_bus);
  CHECK(d.vmin == doctest::Approx(ci.vmin));
  CHECK(d.collapses == 1);
}

TEST_CASE(
    "oracle detail JSON: the other causes, stable, the longest")  // NOLINT
{
  OracleResult r;
  CHECK(insecure_detail(r).empty());  // stable: ""
  CHECK(insecure_detail_cause(r).empty());
  r.stable = false;
  r.angle = Margin {
      .value = -0.5,
      .unit = "rad",
      .contingency = 2,
      .where = {1, 3},
      .t = 2.31,
  };
  r.cause = InsecureCause::loss_of_synchronism;
  const auto m = daw::json::from_json<OracleDetailMargin>(insecure_detail(r));
  CHECK(m.cause == "loss_of_synchronism");
  CHECK(m.contingency == 2);
  CHECK(m.margin == doctest::Approx(-0.5));
  CHECK(m.t == doctest::Approx(2.31));
  CHECK(m.uid_a == 1);
  CHECK(m.uid_b == 3);
  const auto c =
      daw::json::from_json<OracleDetailCause>(insecure_detail_cause(r));
  CHECK(c.cause == "loss_of_synchronism");

  // the longest objects (largest integers, 17-digit doubles, the longest
  // cause names) fit 256 bytes, the size docs/stability-env.md asks for
  constexpr double wide = -1.2345678901234567e-300;
  constexpr int big = std::numeric_limits<int>::min();
  constexpr gtopt::Uid big_uid = std::numeric_limits<gtopt::Uid>::min();
  r.angle = Margin {
      .value = wide,
      .contingency = big,
      .where = {big_uid, big_uid},
      .t = wide,
  };
  const auto longest_margin = insecure_detail(r);
  r.cause = InsecureCause::voltage_collapse;
  r.collapse = CollapseInfo {
      .contingency = big,
      .t = wide,
      .bus = big_uid,
      .vm = wide,
      .vmin_bus = big_uid,
      .vmin = wide,
  };
  r.stats.collapses = big;
  const auto longest_collapse = insecure_detail(r);
  MESSAGE(longest_margin);
  MESSAGE(longest_collapse);
  CHECK(longest_margin.size() < 256);
  CHECK(longest_collapse.size() < 256);
  CHECK(daw::json::from_json<OracleDetailCollapse>(longest_collapse).vmin
        == doctest::Approx(wide));
}

TEST_CASE("oracle C ABI: the cause of an insecure result in err")  // NOLINT
{
  // twin (b) through the C table: GTOPT_ORACLE_OK, stable = 0, and the
  // err buffer holds the cause as a JSON object (insecure_detail), read
  // back with the same daw_json_link contracts gtopt uses
  const auto net =
      case_path("kundur_edac/collapse/k2a_l05_g2out.json").string();
  const auto dyn =
      case_path("kundur_edac/collapse/g1trip_g2out_zip_pq_qz_edac.dyn.json")
          .string();
  const std::array<const char*, 2> files {net.c_str(), dyn.c_str()};
  const auto& ops = *oracle_ops_table();
  gtopt_oracle_options co {};
  gtopt_oracle_options_init(&co);
  // the case's own events are the contingency here (G2 out at t = 0, G1
  // tripped at 1 s): the default (0) clears them, which leaves a secure
  // steady state and no cause to report
  co.case_events = 1;
  void* env = nullptr;
  std::array<char, 512> err {};
  REQUIRE_MESSAGE(
      ops.create(files.data(), files.size(), &co, &env, err.data(), err.size())
          == GTOPT_ORACLE_OK,
      std::string {err.data()});
  gtopt_oracle_solve_options so {};
  gtopt_oracle_solve_options_init(&so);
  so.t_end = 6.0;
  so.early_stop = 0;
  // solve with an err buffer of `len` bytes (of 512, prefilled with 'x')
  int solves = 0;  // the three buffer sizes below all ran
  const auto solve_into = [&](std::size_t len)
  {
    ++solves;
    gtopt_oracle_result out {};
    err.fill('x');
    const auto st = ops.solve(env, nullptr, 0, &so, &out, err.data(), len);
    CHECK(st == GTOPT_ORACLE_OK);
    CHECK(out.stable == 0);
    CHECK(out.voltage.value == doctest::Approx(-so.voltage_pu));
    const std::string_view sv {err.data(), std::min(len, err.size())};
    return std::string {sv.substr(0, sv.find('\0'))};
  };
  const auto full = solve_into(err.size());
  MESSAGE(full);
  REQUIRE(full.starts_with('{'));
  const auto d = daw::json::from_json<OracleDetailCollapse>(full);
  CHECK(d.cause == "voltage_collapse");
  CHECK(d.contingency == 0);
  CHECK(d.t > 4.03);
  CHECK(d.t < 4.04);
  CHECK(d.bus != gtopt::unknown_uid);
  CHECK(d.vmin_bus != gtopt::unknown_uid);
  CHECK(d.vmin < 0.75);
  CHECK(d.collapses == 1);
  // a buffer too small for the object: the cause alone, valid JSON
  const auto brief = solve_into(full.size());
  CHECK(daw::json::from_json<OracleDetailCause>(brief).cause
        == "voltage_collapse");
  // too small even for that: "", never a truncated object
  CHECK(solve_into(8).empty());
  CHECK(solves == 3);
  ops.destroy(env);
}

namespace
{

/// k_all (jacobian_fd.hpp) with its ZIP load z4 (demand D4 at B4: P 0.3
/// Z, 0.3 I, 0.4 P; Q 0.5 Z, 0.2 I, 0.3 P) on the given pq_break.
std::unique_ptr<Simulation> k_all_zip(std::string_view pq_break)
{
  std::string dyn {k_all_dyn};
  const std::string old {R"("qp": 0.3})"};
  const auto at = dyn.find(old);
  REQUIRE(at != std::string::npos);
  dyn.replace(at,
              old.size(),
              std::format(R"("qp": 0.3, "pq_break": "{}"}})", pq_break));
  auto net = parse_network_case(k_all_net);
  auto dy = parse_dynamic_system(dyn);
  REQUIRE_MESSAGE(net.has_value(), gtopt::stab::test::error_of(net));
  REQUIRE_MESSAGE(dy.has_value(), gtopt::stab::test::error_of(dy));
  auto sim = Simulation::build(*net, *dy);
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  return std::move(*sim);
}

/// z with every bus voltage scaled so that |V(B4)| = target.
std::vector<double> with_b4_at(const Simulation& sim, double target)
{
  const auto& pb = sim.problem();
  std::vector<double> z(sim.initial_state().begin(), sim.initial_state().end());
  const auto vr = var_pos(pb, "B4.vr");
  const auto vi = var_pos(pb, "B4.vi");
  const double s = target / std::hypot(z[vr], z[vi]);
  for (std::size_t i = 0; i < z.size(); ++i) {
    const auto& nm = pb.var(static_cast<int>(i)).name;
    if (nm.ends_with(".vr") || nm.ends_with(".vi")) {
      z[i] *= s;
    }
  }
  return z;
}

const LoadDevice& load_d4(const Simulation& sim)
{
  for (const auto& d : sim.problem().devices()) {
    if (d->name() == "D4") {
      if (const auto* l = dynamic_cast<const LoadDevice*>(d.get())) {
        return *l;
      }
    }
  }
  FAIL("no load D4");
  throw std::logic_error("unreachable");
}

}  // namespace

TEST_CASE(
    "ZIP load pq_break = smooth: analytic Jacobian across the band")  // NOLINT
{
  // |V(B4)| / vlow on both sides of each break of the C¹ curve (0.5 and
  // 1) and inside: the analytic Jacobian matches centred differences
  auto smooth = k_all_zip("smooth");
  auto hard = k_all_zip("hard");
  for (const double x : {0.3, 0.49, 0.51, 0.75, 0.99, 1.01, 1.2}) {
    CAPTURE(x);
    check_fd(smooth->problem(), with_b4_at(*smooth, x * 0.7), 0.0);
    check_fd(hard->problem(), with_b4_at(*hard, x * 0.7), 0.0);
  }
}

TEST_CASE("ZIP load pq_break = smooth: the PQBRAK curve, C1")  // NOLINT
{
  auto smooth = k_all_zip("smooth");
  auto hard = k_all_zip("hard");
  const auto& ls = load_d4(*smooth);
  const auto& lh = load_d4(*hard);
  const auto i_at = [](const Simulation& sim, const LoadDevice& l, double v)
  { return l.current(with_b4_at(sim, v)); };
  // above vlow the two forms are the same model, bit for bit
  for (const double v : {0.7, 0.8, 1.0, 1.1}) {
    const auto a = i_at(*smooth, ls, v);
    const auto b = i_at(*hard, lh, v);
    CHECK(a.real() == b.real());
    CHECK(a.imag() == b.imag());
  }
  // continuous at vlow and at vlow / 2 (C¹: the Jacobian test above)
  for (const double v : {0.7, 0.35}) {
    CAPTURE(v);
    const auto lo = i_at(*smooth, ls, v * (1.0 - 1e-9));
    const auto hi = i_at(*smooth, ls, v * (1.0 + 1e-9));
    CHECK(std::abs(lo - hi) <= 1e-7 * std::abs(hi));
  }
  // the constant-power share draws more than the hard switch's constant
  // impedance below vlow (k(x) = 1 − 2(x − 1)² > x² on (0, 1))
  CHECK(std::abs(i_at(*smooth, ls, 0.5)) > std::abs(i_at(*hard, lh, 0.5)));
}

namespace
{

/// Twin `net` + `dyn` with pq_break = smooth: what happens, reported
/// (diag: the batch records the outcome; nothing asserted on it).
void report_smooth_twin(const std::string& net, const std::string& dyn)
{
  auto sim = kundur_twin(net, dyn);
  SimulationOptions opts;
  opts.t_end = 6.0;
  opts.output_dt = 0.01;
  Trajectory traj;
  auto rep = sim->run(opts, traj);
  double vmin = 2.0;
  std::string vmin_bus;
  double vmin_t = 0.0;
  for (const auto* bus : {"B7", "B9"}) {
    const auto v = traj.vmag(bus);
    for (std::size_t k = 0; k < v.size() && k < traj.t.size(); ++k) {
      if (v[k] < vmin) {
        vmin = v[k];
        vmin_bus = bus;
        vmin_t = traj.t[k];
      }
    }
  }
  const double t_last = traj.t.empty() ? 0.0 : traj.t.back();
  if (rep) {
    MESSAGE(
        std::format("{} + {} (smooth PQBRAK): COMPLETED to {} s; "
                    "min |V| {:.4f} p.u. at {} t = {:.2f} s: the hard "
                    "switch's collapse was an artifact of the kink",
                    net,
                    dyn,
                    t_last,
                    vmin,
                    vmin_bus,
                    vmin_t));
  } else if (sim->last_collapse()) {
    const auto c = sim->last_collapse().value_or(AlgebraicCollapse {});
    MESSAGE(
        std::format("{} + {} (smooth PQBRAK): COLLAPSE at t = {:.6f} s, "
                    "bus {} |V| {:.4f}, lowest {} {:.4f}: physical "
                    "(no solution on the C1 curve either)",
                    net,
                    dyn,
                    c.t,
                    c.bus,
                    c.vm,
                    c.vmin_bus,
                    c.vmin));
  } else {
    MESSAGE(
        std::format("{} + {} (smooth PQBRAK): FAILED (not a collapse) "
                    "after {} s: {}",
                    net,
                    dyn,
                    t_last,
                    rep.error()));
  }
}

}  // namespace

TEST_CASE("Kundur twins (b), (c) with pq_break = smooth: outcome"  // NOLINT
          * doctest::test_suite("diag"))
{
  SUBCASE("(b) G1 trip, UFLS stage 1")
  {
    report_smooth_twin("k2a_l05_g2out.json",
                       "g1trip_g2out_zip_pq_qz_edac_smooth.dyn.json");
  }
  SUBCASE("(c) G4 trip")
  {
    report_smooth_twin("k2a_l07.json", "g4trip_zip_pq_qp_edac_smooth.dyn.json");
  }
}

namespace
{

/// Five buses as a linear current balance: G1–G2–G3 meshed, the converter
/// terminal P tied to G1 by `y_p` and a load bus L tied to G3 by `y_l`
/// (0: the branch is open, a tripped line writes zeros).
class Grid final : public DaeDevice
{
public:
  Grid(double y_p, double y_l)
      : m_y_p_(y_p)
      , m_y_l_(y_l)
  {
  }
  [[nodiscard]] std::string_view model() const noexcept override
  {
    return "network";
  }
  [[nodiscard]] const std::string& name() const noexcept override
  {
    return m_name_;
  }
  void declare(DaeProblem& problem) override
  {
    for (std::size_t i = 0; i < k_buses.size(); ++i) {
      m_vr_[i] = problem.add_var(
          std::format("{}.vr", k_buses[i]), VarKind::algebraic, 0.0);
      m_vi_[i] = problem.add_var(
          std::format("{}.vi", k_buses[i]), VarKind::algebraic, 0.0);
    }
  }
  void residual(double /*t*/,
                std::span<const double> z,
                std::span<double> phi) const override
  {
    for (const auto& [a, b, y] : edges()) {
      for (const auto& v : {m_vr_, m_vi_}) {
        const double d = y * (z[v[a].pos()] - z[v[b].pos()]);
        phi[v[a].pos()] += d;
        phi[v[b].pos()] -= d;
      }
    }
  }
  void jacobian(double /*t*/,
                std::span<const double> /*z*/,
                JacobianSink& jac) const override
  {
    for (std::size_t i = 0; i < k_buses.size(); ++i) {
      jac.add_unsymmetric(eq_of(m_vr_[i]), m_vr_[i], 1.0);
      jac.add_unsymmetric(eq_of(m_vi_[i]), m_vi_[i], 1.0);
    }
    for (const auto& [a, b, y] : edges()) {
      for (const auto& v : {m_vr_, m_vi_}) {
        jac.add_unsymmetric(eq_of(v[a]), v[b], -y);
        jac.add_unsymmetric(eq_of(v[b]), v[a], -y);
      }
    }
  }
  [[nodiscard]] std::expected<void, std::string> initialize(
      std::span<double> /*z*/) override
  {
    return {};
  }
  [[nodiscard]] VarIdx vr(std::size_t bus) const { return m_vr_[bus]; }
  [[nodiscard]] VarIdx vi(std::size_t bus) const { return m_vi_[bus]; }

  static constexpr std::array<std::string_view, 5> k_buses {
      "G1",
      "G2",
      "G3",
      "P",
      "L",
  };
  static constexpr std::size_t k_p = 3;
  static constexpr std::size_t k_l = 4;

private:
  struct Edge
  {
    std::size_t a, b;
    double y;
  };
  [[nodiscard]] std::array<Edge, 5> edges() const
  {
    return {{
        {.a = 0, .b = 1, .y = 10.0},
        {.a = 1, .b = 2, .y = 10.0},
        {.a = 0, .b = 2, .y = 10.0},
        {.a = 0, .b = k_p, .y = m_y_p_},
        {.a = 2, .b = k_l, .y = m_y_l_},
    }};
  }

  std::string m_name_ {"grid"};
  double m_y_p_, m_y_l_;
  std::array<VarIdx, 5> m_vr_ {}, m_vi_ {};
};

/// A current source at bus P of `grid` (unknowns conv.ir, conv.ii)
/// whose model name is `model`.
class Source final : public DaeDevice
{
public:
  Source(const Grid& grid, std::string model)
      : m_grid_(grid)
      , m_model_(std::move(model))
  {
  }
  [[nodiscard]] std::string_view model() const noexcept override
  {
    return m_model_;
  }
  [[nodiscard]] const std::string& name() const noexcept override
  {
    return m_name_;
  }
  void declare(DaeProblem& problem) override
  {
    m_ir_ = problem.add_var("conv.ir", VarKind::algebraic, 0.0);
    m_ii_ = problem.add_var("conv.ii", VarKind::algebraic, 0.0);
  }
  void residual(double /*t*/,
                std::span<const double> z,
                std::span<double> phi) const override
  {
    phi[m_ir_.pos()] += z[m_ir_.pos()] - 1.0;
    phi[m_ii_.pos()] += z[m_ii_.pos()];
    phi[m_grid_.vr(Grid::k_p).pos()] -= z[m_ir_.pos()];
    phi[m_grid_.vi(Grid::k_p).pos()] -= z[m_ii_.pos()];
  }
  void jacobian(double /*t*/,
                std::span<const double> /*z*/,
                JacobianSink& jac) const override
  {
    jac.add_unsymmetric(eq_of(m_ir_), m_ir_, 1.0);
    jac.add_unsymmetric(eq_of(m_ii_), m_ii_, 1.0);
    jac.add_unsymmetric(eq_of(m_grid_.vr(Grid::k_p)), m_ir_, -1.0);
    jac.add_unsymmetric(eq_of(m_grid_.vi(Grid::k_p)), m_ii_, -1.0);
  }
  [[nodiscard]] std::expected<void, std::string> initialize(
      std::span<double> /*z*/) override
  {
    return {};
  }

private:
  const Grid& m_grid_;
  std::string m_model_;
  std::string m_name_ {"conv"};
  VarIdx m_ir_ {}, m_ii_ {};
};

/// The diagnosis of the five-bus toy with |V| = 1 everywhere except bus
/// `low` at `v_low`, the source at P of model `model`.
AlgebraicCollapse toy_collapse(double y_p,
                               double y_l,
                               std::string_view model,
                               std::size_t low,
                               double v_low)
{
  DaeProblem p;
  auto& grid =
      dynamic_cast<Grid&>(p.add_device(std::make_unique<Grid>(y_p, y_l)));
  p.add_device(std::make_unique<Source>(grid, std::string {model}));
  auto r = p.finalize({}, {});
  REQUIRE_MESSAGE(r.has_value(), gtopt::stab::test::error_of(r));
  std::vector<double> z(static_cast<std::size_t>(p.size()), 0.0);
  for (std::size_t b = 0; b < Grid::k_buses.size(); ++b) {
    z[grid.vr(b).pos()] = b == low ? v_low : 1.0;
  }
  return describe_algebraic_collapse(p, 2.0, z);
}

}  // namespace

TEST_CASE(
    "collapse kind: converter terminal at zero and islanded bus")  // NOLINT
{
  SUBCASE("a converter drives its own connected terminal to zero")
  {
    const auto c = toy_collapse(5.0, 5.0, "regca", Grid::k_p, 0.0);
    CHECK(c.kind == CollapseKind::ibr_terminal_zero);
    CHECK(c.vmin_bus == "P");
    CHECK(c.device == "regca 'conv'");
    CHECK(c.island_buses == 5);
    const auto m = c.message("re-initialisation");
    CHECK(is_no_algebraic_solution(m));
    CHECK(m.contains("converter terminal at zero voltage"));
    CHECK(m.contains("regca 'conv'"));
    CHECK_FALSE(m.contains("voltage collapse at"));
  }
  SUBCASE("the same terminal at 0.5 p.u. is a voltage collapse")
  {
    const auto c = toy_collapse(5.0, 5.0, "regca", Grid::k_p, 0.5);
    CHECK(c.kind == CollapseKind::voltage_collapse);
    CHECK(c.device == "regca 'conv'");
  }
  SUBCASE("a zero bus without a converter is a voltage collapse")
  {
    const auto c = toy_collapse(5.0, 5.0, "zip", Grid::k_p, 0.0);
    CHECK(c.kind == CollapseKind::voltage_collapse);
    CHECK(c.device.empty());
  }
  SUBCASE("a load bus cut off from the main island")
  {
    const auto c = toy_collapse(5.0, 0.0, "regca", Grid::k_l, 0.6);
    CHECK(c.kind == CollapseKind::islanded_bus);
    CHECK(c.vmin_bus == "L");
    CHECK(c.island_buses == 1);
    const auto m = c.message("re-initialisation");
    CHECK(is_no_algebraic_solution(m));
    CHECK(m.contains("islanded bus"));
  }
  SUBCASE("an islanded converter terminal at zero: the converter is named")
  {
    const auto c = toy_collapse(0.0, 5.0, "regcb", Grid::k_p, 0.0);
    CHECK(c.kind == CollapseKind::ibr_terminal_zero);
    CHECK(c.device == "regcb 'conv'");
    CHECK(c.island_buses == 1);
  }
  SUBCASE("names")
  {
    CHECK(collapse_kind_name(CollapseKind::ibr_terminal_zero)
          == "ibr_terminal_zero");
    CHECK(collapse_kind_name(CollapseKind::islanded_bus) == "islanded_bus");
    CHECK(insecure_cause_name(InsecureCause::ibr_terminal_zero)
          == "ibr_terminal_zero");
    CHECK(insecure_cause_name(InsecureCause::islanded_bus) == "islanded_bus");
    CHECK(is_converter_model("regca"));
    CHECK(is_converter_model("vsc_hvdc"));
    CHECK_FALSE(is_converter_model("genrou"));
  }
}
