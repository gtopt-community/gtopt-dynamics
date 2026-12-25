// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      test_collapse_sigma_min.cpp
 * @brief     σ_min(∂g/∂y), the Löf–Smed–Andersson–Hill voltage stability
 *            index (IEEE TPWRS 7(1), 1992), and its evidence in the
 *            collapse classifier
 *
 * A two-bus toy: a constant-PQ load S = P + jQ at bus B2 fed from a 1∠0
 * source through a reactance X.  With I(V) = (1 − V)/(jX) − S̄/V̄ the
 * Jacobian of the current balance is the real form of dV -> a·dV +
 * b·dV̄, a = j/X, b = S̄/V̄², whose singular values are |a| ± |b|:
 *
 *   σ_min = |1/X − |S|/|V|²|,   σ_max = 1/X + |S|/|V|²,
 *
 * and on the upper branch (Q = 0) |V|² = (1 + √(1 − 4P²X²))/2: σ_min ->
 * 0 at the nose P_max = 1/(2X), |V|² = 1/2.  Past the nose the
 * re-initialisation stalls on a near-singular Jacobian (a smooth fold:
 * J^T·phi = 0 with phi != 0 at the least-residual point), unlike a
 * non-smooth fold (test_engine_collapse.cpp, the kink: regular).
 */

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <expected>
#include <limits>
#include <memory>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt_stability/dae_solver.hpp>
#include <gtopt_stability/run_output.hpp>
#include <gtopt_stability/simulation.hpp>

#include "error_of.hpp"
#include "jacobian_fd.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::load_case;

namespace
{

/// Bus B2 (unknowns B2.vr, B2.vi) with a constant-PQ load fed from 1∠0
/// through jX, and a differential x' = 0.  Rows: Im(I) on vr, Re(I) on
/// vi (the static-pivot order of docs/solvers-dae.md: diagonal 1/X,
/// −1/X at no load).
class TwoBusPq final : public DaeDevice
{
public:
  TwoBusPq(double x, double p, double q)
      : m_xl_(x)
      , m_p_(p)
      , m_q_(q)
  {
  }
  void set_load(double p, double q) noexcept
  {
    m_p_ = p;
    m_q_ = q;
  }
  [[nodiscard]] std::string_view model() const noexcept override
  {
    return "two_bus_pq";
  }
  [[nodiscard]] const std::string& name() const noexcept override
  {
    return m_name_;
  }
  void declare(DaeProblem& problem) override
  {
    m_x_ = problem.add_var("x", VarKind::differential, 1.0);
    m_vr_ = problem.add_var("B2.vr", VarKind::algebraic, 1.0);
    m_vi_ = problem.add_var("B2.vi", VarKind::algebraic, 0.0);
  }
  void residual(double /*t*/,
                std::span<const double> z,
                std::span<double> phi) const override
  {
    const double vr = z[m_vr_.pos()];
    const double vi = z[m_vi_.pos()];
    const double m = (vr * vr) + (vi * vi);
    const double a = (m_p_ * vr) + (m_q_ * vi);
    const double b = (m_p_ * vi) - (m_q_ * vr);
    phi[m_vr_.pos()] += (-(1.0 - vr) / m_xl_) - (b / m);  // Im I
    phi[m_vi_.pos()] += (-vi / m_xl_) - (a / m);  // Re I
  }
  void jacobian(double /*t*/,
                std::span<const double> z,
                JacobianSink& jac) const override
  {
    const double vr = z[m_vr_.pos()];
    const double vi = z[m_vi_.pos()];
    const double m = (vr * vr) + (vi * vi);
    const double m2 = m * m;
    const double a = (m_p_ * vr) + (m_q_ * vi);
    const double b = (m_p_ * vi) - (m_q_ * vr);
    jac.add_unsymmetric(eq_of(m_x_), m_x_, 0.0);
    jac.add_unsymmetric(eq_of(m_vr_),
            m_vr_,
            (1.0 / m_xl_) + (((m_q_ * m) + (2.0 * b * vr)) / m2));
    jac.add_unsymmetric(eq_of(m_vr_), m_vi_, -((m_p_ * m) - (2.0 * b * vi)) / m2);
    jac.add_unsymmetric(eq_of(m_vi_), m_vr_, -((m_p_ * m) - (2.0 * a * vr)) / m2);
    jac.add_unsymmetric(eq_of(m_vi_),
            m_vi_,
            (-1.0 / m_xl_) - (((m_q_ * m) - (2.0 * a * vi)) / m2));
  }
  [[nodiscard]] std::expected<void, std::string> initialize(
      std::span<double> /*z*/) override
  {
    return {};
  }

private:
  std::string m_name_ {"two_bus_pq"};
  double m_xl_, m_p_, m_q_;
  VarIdx m_x_ {}, m_vr_ {}, m_vi_ {};
};

constexpr double k_x = 0.5;  ///< P_max = 1/(2X) = 1 p.u.

struct Toy
{
  std::unique_ptr<DaeProblem> problem {};
  TwoBusPq* device {nullptr};
  std::size_t vr {0};
  std::size_t vi {0};
};

Toy make_toy(double p)
{
  Toy t;
  t.problem = std::make_unique<DaeProblem>();
  auto dev = std::make_unique<TwoBusPq>(k_x, p, 0.0);
  t.device = dev.get();
  t.problem->add_device(std::move(dev));
  auto r = t.problem->finalize({}, {});
  REQUIRE_MESSAGE(r.has_value(), gtopt::stab::test::error_of(r));
  const auto& vars = t.problem->vars();
  for (std::size_t i = 0; i < vars.size(); ++i) {
    if (vars[i].name == "B2.vr") {
      t.vr = i;
    } else if (vars[i].name == "B2.vi") {
      t.vi = i;
    }
  }
  return t;
}

/// The upper-branch solution of P (Q = 0): |V|² = (1 + √(1 − 4P²X²))/2,
/// sin δ = P·X/|V|, V = |V|∠−δ.
std::vector<double> upper_branch(const Toy& t, double p)
{
  const double v2 = (1.0 + std::sqrt(1.0 - (4.0 * p * p * k_x * k_x))) / 2.0;
  const double v = std::sqrt(v2);
  const double d = std::asin(p * k_x / v);
  std::vector<double> z(static_cast<std::size_t>(t.problem->size()), 0.0);
  z[t.vr] = v * std::cos(d);
  z[t.vi] = -v * std::sin(d);
  return z;
}

}  // namespace

TEST_CASE(
    "sigma_min: the two-bus PV nose, against the analytic value")  // NOLINT
{
  auto toy = make_toy(0.5);
  SUBCASE("the toy's Jacobian matches finite differences")
  {
    const auto z = upper_branch(toy, 0.5);
    gtopt::stab::test::check_fd(*toy.problem, z, 0.0);
  }
  double prev = std::numeric_limits<double>::infinity();
  for (const double f : {0.5, 0.9, 0.99, 0.9999, 0.999999}) {
    CAPTURE(f);
    const double p = f / (2.0 * k_x);
    toy.device->set_load(p, 0.0);
    const auto z = upper_branch(toy, p);
    REQUIRE(algebraic_residual(*toy.problem, 0.0, z) < 1e-12);
    const double v2 = (z[toy.vr] * z[toy.vr]) + (z[toy.vi] * z[toy.vi]);
    const double s_min = std::abs((1.0 / k_x) - (p / v2));
    const double s_max = (1.0 / k_x) + (p / v2);
    const auto sm = algebraic_sigma_min(*toy.problem, 0.0, z);
    REQUIRE_MESSAGE(sm.has_value(), gtopt::stab::test::error_of(sm));
    CHECK(sm->converged);
    CHECK_FALSE(sm->singular);
    CHECK(sm->sigma_min == doctest::Approx(s_min).epsilon(1e-6));
    CHECK(sm->sigma_max == doctest::Approx(s_max).epsilon(1e-6));
    // the singular vector lives on the bus voltage
    CHECK(sm->bus_share == doctest::Approx(1.0));
    CHECK((sm->var == toy.vr || sm->var == toy.vi));
    // -> 0 at the nose, like √(1 − (P/P_max)²)
    CHECK(sm->sigma_min < prev);
    prev = sm->sigma_min;
    MESSAGE("P/P_max ",
            f,
            ": sigma_min ",
            sm->sigma_min,
            " (analytic ",
            s_min,
            "), sigma_max ",
            sm->sigma_max,
            ", ",
            sm->iterations,
            " iterations");
  }
  CHECK(prev < k_sigma_near_singular_pu);
  // healthy load: far above the near-singular threshold
  toy.device->set_load(0.5, 0.0);
  const auto healthy =
      algebraic_sigma_min(*toy.problem, 0.0, upper_branch(toy, 0.5));
  REQUIRE(healthy.has_value());
  CHECK(healthy.value_or(SigmaMinResult {}).sigma_min
        > 100.0 * k_sigma_near_singular_pu);
}

TEST_CASE("sigma_min: classifier evidence past the nose")  // NOLINT
{
  // the load steps past the nose (1.2 P_max) from the nose point: the
  // re-initialisation finds no solution, and the stall sits on a
  // near-singular Jacobian (σ_min ~ 3e-4 p.u., σ_max ~ 4)
  for (const double f : {1.05, 1.2, 1.5}) {
    CAPTURE(f);
    auto toy = make_toy(f / (2.0 * k_x));
    const auto n = static_cast<std::size_t>(toy.problem->size());
    std::vector<double> z(n, 0.0);
    z[toy.vr] = 0.5;  // the nose: |V| = 1/√2 at −45°
    z[toy.vi] = -0.5;
    std::vector<double> zdot(n, 0.0);
    DaeLinearSolver lu;
    REQUIRE(lu.setup(toy.problem->pattern(), "builtin").has_value());
    AlgebraicCollapse c;
    auto r = reinit_algebraic(*toy.problem, 1.0, z, zdot, lu, nullptr, {}, &c);
    REQUIRE_FALSE(r.has_value());
    const auto& e = r.error();
    CHECK(is_no_algebraic_solution(e));
    CHECK(c.bus == "B2");
    CHECK(c.kind == CollapseKind::voltage_collapse);
    CHECK(c.evidence == CollapseEvidence::near_singular);
    CHECK(c.sigma_min >= 0.0);
    CHECK(c.sigma_min <= k_sigma_near_singular_pu);
    CHECK(c.sigma_max == doctest::Approx(4.0).epsilon(0.05));
    CHECK(c.sigma_bus_share == doctest::Approx(1.0));
    CHECK((c.sigma_var == "B2.vr" || c.sigma_var == "B2.vi"));
    CHECK(e.contains("near-singular, a fold of the algebraic equations"));
    MESSAGE(e);
  }
}

TEST_CASE(
    "sigma_min: unscaled, whatever the integrator's lu_scaling")  // NOLINT
{
  // the estimator factors its own unscaled reinit matrix: the same
  // samples with none, row and weights
  auto toy = make_toy(0.9);
  const auto z = upper_branch(toy, 0.9);
  const auto base = algebraic_sigma_min(*toy.problem, 0.0, z);
  REQUIRE(base.has_value());
  const double s0 = base.value_or(SigmaMinResult {}).sigma_min;
  // a scaled LU on the same problem does not change it
  for (const auto sc : {LuScaling::row, LuScaling::weights}) {
    DaeLinearSolver scaled;
    scaled.set_conditioning({.scaling = sc});
    REQUIRE(scaled.setup(toy.problem->pattern(), "builtin").has_value());
    std::vector<double> vals(
        static_cast<std::size_t>(toy.problem->pattern().nnz()));
    toy.problem->assemble(AssemblyMode::algebraic_reinit, 0.0, z, 0.0, vals);
    REQUIRE(scaled.factor(vals).has_value());
    const auto again = algebraic_sigma_min(*toy.problem, 0.0, z);
    REQUIRE(again.has_value());
    CHECK(again.value_or(SigmaMinResult {}).sigma_min == s0);
  }
}

TEST_CASE("sigma_min trajectory: IEEE 9, off adds nothing")  // NOLINT
{
  const auto c =
      load_case("ieee9_classical/ieee9.json", "ieee9_classical/ieee9.dyn.json");
  struct Run
  {
    Trajectory traj {};
    RunReport rep {};
    RunOutput out {};
  };
  const auto run = [&](bool on, LuScaling sc)
  {
    auto sim = Simulation::build(c.net, c.dyn);
    REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
    SimulationOptions opts;
    opts.t_end = 2.0;
    opts.output_dt = 0.05;
    opts.sigma_min_trajectory = on;
    opts.dae.lu_scaling = sc;
    Run r;
    auto rep = (*sim)->run(opts, r.traj);
    REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
    r.rep = *rep;
    r.out = make_run_output(c.net, **sim, opts, *rep);
    return r;
  };
  const auto off = run(false, LuScaling::none);
  const auto on = run(true, LuScaling::none);
  const auto& r_off = off.rep;
  const auto& r_on = on.rep;
  const auto& o_off = off.out;
  const auto& o_on = on.out;
  const auto& t_off = off.traj;
  const auto& t_on = on.traj;
  CHECK(r_off.sigma_min.empty());
  CHECK_FALSE(o_off.sigma_min.has_value());
  CHECK(t_on.z == t_off.z);  // sampling σ_min leaves the run alone
  CHECK(r_on.stats.newton_iters == r_off.stats.newton_iters);
  // t = 0 and every output sample
  CHECK(r_on.sigma_min.size() == t_on.t.size());
  CHECK(r_on.sigma_min_failures == 0);
  double lo = std::numeric_limits<double>::infinity();
  for (const auto& s : r_on.sigma_min) {
    CHECK(s.sigma_min > 0.0);
    CHECK(s.sigma_max >= s.sigma_min);
    lo = std::min(lo, s.sigma_min);
  }
  REQUIRE(o_on.sigma_min.has_value());
  const auto so = o_on.sigma_min.value_or(SigmaMinOut {});
  CHECK(so.samples == static_cast<gtopt::Int>(r_on.sigma_min.size()));
  CHECK(so.sigma_min_min == doctest::Approx(lo));
  CHECK(run_output_json(o_on).contains("\"sigma_min_min\""));
  MESSAGE("IEEE 9: sigma_min first ",
          so.sigma_min_first,
          ", min ",
          so.sigma_min_min,
          " at t = ",
          so.t_min,
          " ('",
          so.var_min,
          "'), last ",
          so.sigma_min_last);
  // the integrator's scaling does not reach the index
  const auto row = run(true, LuScaling::row);
  const auto& r_row = row.rep;
  REQUIRE(r_row.sigma_min.size() == r_on.sigma_min.size());
  bool same = true;
  for (std::size_t k = 0; k < r_on.sigma_min.size(); ++k) {
    same = same && r_row.sigma_min[k].sigma_min == r_on.sigma_min[k].sigma_min;
  }
  CHECK(same);
}
