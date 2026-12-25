// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * `reinit_algebraic` on LU factors kept from earlier calls
 * (`ReinitFactors`): no factorization while they contract, the same
 * solution, and the path without kept factors, counted, where they do not
 * (near a fold, no solution).
 */
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <format>
#include <memory>
#include <set>
#include <span>
#include <string>
#include <string_view>
#include <tuple>
#include <utility>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt_stability/dae_solver.hpp>
#include <gtopt_stability/simulation.hpp>

#include "error_of.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::load_case;

namespace
{

/// x' = 1 and one algebraic law of y in x: `mild` y + 0.1·sin(y) = x,
/// `fold` y² = x (two solutions for x > 0, a double one at 0, none below).
class ScalarLaw final : public DaeDevice
{
public:
  enum class Law : std::uint8_t
  {
    mild,
    fold,
  };
  explicit ScalarLaw(Law law)
      : m_law_(law)
  {
  }
  [[nodiscard]] std::string_view model() const noexcept override
  {
    return "scalar_law";
  }
  [[nodiscard]] const std::string& name() const noexcept override
  {
    return m_name_;
  }
  void declare(DaeProblem& problem) override
  {
    m_x_ = problem.add_var("x", VarKind::differential, 1.0);
    m_y_ = problem.add_var("y", VarKind::algebraic, 0.0);
  }
  void residual(double /*t*/,
                std::span<const double> z,
                std::span<double> phi) const override
  {
    const double y = z[m_y_.pos()];
    phi[m_x_.pos()] += -1.0;
    phi[m_y_.pos()] +=
        (m_law_ == Law::mild ? y + (0.1 * std::sin(y)) : y * y) - z[m_x_.pos()];
  }
  void jacobian(double /*t*/,
                std::span<const double> z,
                JacobianSink& jac) const override
  {
    const double y = z[m_y_.pos()];
    jac.add_unsymmetric(eq_of(m_x_), m_x_, 0.0);
    jac.add_unsymmetric(
        eq_of(m_y_),
        m_y_,
        m_law_ == Law::mild ? 1.0 + (0.1 * std::cos(y)) : 2.0 * y);
    jac.add_unsymmetric(eq_of(m_y_), m_x_, -1.0);
  }
  [[nodiscard]] std::expected<void, std::string> initialize(
      std::span<double> /*z*/) override
  {
    return {};
  }

private:
  std::string m_name_ {"law"};
  Law m_law_;
  VarIdx m_x_ {};
  VarIdx m_y_ {};
};

struct Scalar
{
  std::unique_ptr<DaeProblem> problem {std::make_unique<DaeProblem>()};
  DaeLinearSolver lu {};
  SolverStats stats {};
  std::vector<double> z {0.0, 0.0};
  std::vector<double> zdot {0.0, 0.0};

  explicit Scalar(ScalarLaw::Law law)
  {
    problem->add_device(std::make_unique<ScalarLaw>(law));
    auto r = problem->finalize({}, {});
    REQUIRE_MESSAGE(r.has_value(), gtopt::stab::test::error_of(r));
    REQUIRE(lu.setup(problem->pattern(), "builtin").has_value());
  }
  std::expected<int, std::string> solve(double x, double y, ReinitFactors* kept)
  {
    z = {x, y};
    return reinit_algebraic(
        *problem, 0.0, z, zdot, lu, &stats, {}, nullptr, kept);
  }
};

}  // namespace

TEST_CASE("reinit_algebraic: kept factors serve the next calls")  // NOLINT
{
  Scalar s(ScalarLaw::Law::mild);
  ReinitFactors kept;
  REQUIRE(s.solve(0.3, 0.3, &kept).has_value());
  CHECK(kept.valid);
  const long first = s.stats.factorizations;
  CHECK(first >= 1);
  // small jumps, as after most mode changes: the factors contract
  for (const double x : {0.31, 0.32, 0.30}) {
    CAPTURE(x);
    REQUIRE(s.solve(x, s.z[1], &kept).has_value());
    CHECK(s.z[1] + (0.1 * std::sin(s.z[1])) == doctest::Approx(x));
    CHECK(algebraic_residual(*s.problem, 0.0, s.z) < ReinitOptions {}.tol);
  }
  CHECK(s.stats.factorizations == first);
  CHECK(s.stats.solves > first);
  CHECK(s.stats.newton_iters == s.stats.solves);
  // the rows changed: factored again
  kept.invalidate();
  REQUIRE(s.solve(0.31, 0.30, &kept).has_value());
  CHECK(s.stats.factorizations > first);
  CHECK(kept.fallbacks == 0);
  // a consistent start takes no iteration and no factorization
  const long before = s.stats.factorizations;
  kept.invalidate();
  const auto none = s.solve(0.31, s.z[1], &kept);
  CHECK(none.value_or(-1) == 0);
  CHECK(s.stats.factorizations == before);
}

TEST_CASE("reinit_algebraic: accept_tol holds on kept factors")  // NOLINT
{
  Scalar s(ScalarLaw::Law::mild);
  ReinitFactors kept;
  REQUIRE(s.solve(0.3, 0.3, &kept).has_value());
  // residual ~ 5e-11: between tol (1e-11) and accept_tol (1e-10)
  s.z[1] += 5e-11;
  const auto start = s.z;
  const auto r = reinit_algebraic(*s.problem,
                                  0.0,
                                  s.z,
                                  s.zdot,
                                  s.lu,
                                  nullptr,
                                  ReinitOptions {.accept_tol = 1e-10},
                                  nullptr,
                                  &kept);
  CHECK(r.value_or(-1) == 0);
  CHECK(s.z == start);
  const auto again = s.solve(start[0], start[1], &kept);
  CHECK(again.value_or(-1) > 0);
}

TEST_CASE("reinit_algebraic: near a fold the kept factors give way")  // NOLINT
{
  // y² = 1e-8 from y = 1: Newton only halves y per iteration, no factors
  // reduce the residual tenfold: today's path from the same start
  Scalar plain(ScalarLaw::Law::fold);
  REQUIRE(plain.solve(1e-8, 1.0, nullptr).has_value());
  Scalar s(ScalarLaw::Law::fold);
  ReinitFactors kept;
  REQUIRE(s.solve(1e-8, 1.0, &kept).has_value());
  CHECK(kept.fallbacks == 1);
  CHECK_FALSE(kept.valid);
  CHECK(s.z == plain.z);  // bit for bit
  CHECK(s.zdot == plain.zdot);
}

TEST_CASE("reinit_algebraic: a residual of roundoff is the solution")  // NOLINT
{
  // tolerances below the roundoff of the law: Newton reaches the floor
  // (an ulp of y) and neither test can hold there
  constexpr ReinitOptions tight {.tol = 1e-30, .step_tol = 1e-30};
  Scalar s(ScalarLaw::Law::mild);
  int at_floor = 0;
  for (int k = 1; k <= 20; ++k) {
    const double x = (0.05 * k) + 0.013;
    CAPTURE(x);
    s.z = {x, x};
    const auto r =
        reinit_algebraic(*s.problem, 0.0, s.z, s.zdot, s.lu, &s.stats, tight);
    REQUIRE_MESSAGE(r.has_value(), gtopt::stab::test::error_of(r));
    const double res = algebraic_residual(*s.problem, 0.0, s.z);
    CHECK(res < 1e-15);
    at_floor += res > tight.tol ? 1 : 0;
  }
  CHECK(at_floor > 0);
  // no solution stays an error
  Scalar none(ScalarLaw::Law::fold);
  none.z = {-0.5, 1.0};
  const auto r = reinit_algebraic(
      *none.problem, 0.0, none.z, none.zdot, none.lu, &none.stats, tight);
  REQUIRE_FALSE(r.has_value());
  CHECK(is_no_algebraic_solution(r.error()));
}

TEST_CASE("reinit_algebraic: no solution, the same verdict")  // NOLINT
{
  Scalar plain(ScalarLaw::Law::fold);
  const auto a = plain.solve(-0.5, 1.0, nullptr);
  REQUIRE_FALSE(a.has_value());
  Scalar s(ScalarLaw::Law::fold);
  ReinitFactors kept;
  // factors of a healthy point first
  REQUIRE(s.solve(1.0, 0.9, &kept).has_value());
  const auto b = s.solve(-0.5, 1.0, &kept);
  REQUIRE_FALSE(b.has_value());
  CHECK(is_no_algebraic_solution(a.error()));
  CHECK(a.error() == b.error());
  CHECK(kept.fallbacks >= 1);
  CHECK(s.z == plain.z);
}

namespace
{

/// A stage's shed: relay, stage, load, amount [MW].
using KeepShed = std::tuple<std::string, int, std::string, double>;

struct KeepRun
{
  RunReport rep {};
  Trajectory traj {};
  std::vector<std::pair<std::string, double>> log {};  ///< in order
  std::set<std::pair<std::string, int>> operated {};  ///< relay, stage
  std::vector<KeepShed> shed {};  ///< sorted

  /// Added in the order of `shed`: stages of one instant may operate in
  /// either order, which must not round the sum differently.
  [[nodiscard]] double shed_mw() const
  {
    double sum = 0.0;
    for (const auto& s : shed) {
      sum += std::get<3>(s);
    }
    return sum;
  }
};

KeepRun keep_run(const std::string& net,
                 const std::string& dyn,
                 double t_end,
                 bool keep)
{
  const auto c = load_case(net, dyn);
  auto sim = Simulation::build(c.net, c.dyn);
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  SimulationOptions opts;
  opts.t_end = t_end;
  opts.output_dt = 0.05;
  opts.dae.reinit.keep_factors = keep;
  KeepRun r;
  auto rep = (*sim)->run(opts, r.traj);
  REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
  r.rep = *rep;
  for (const auto& e : (*sim)->topology().events()) {
    r.log.emplace_back(e.device + "/" + e.action, e.t);
    if (e.action == "operate") {
      r.operated.emplace(e.device, e.stage);
    } else if (e.action == "shed_load") {
      r.shed.emplace_back(e.device, e.stage, e.target, e.amount_mw);
    }
  }
  std::ranges::sort(r.shed);
  return r;
}

std::string keep_text(const KeepRun& r)
{
  std::string out = "operated:";
  for (const auto& [relay, stage] : r.operated) {
    out += std::format(" [{} stage {}]", relay, stage);
  }
  out += "; shed:";
  for (const auto& [relay, stage, load, mw] : r.shed) {
    out += std::format(" [{} stage {}: {} {} MW]", relay, stage, load, mw);
  }
  return out + std::format("; total {} MW", r.shed_mw());
}

}  // namespace

TEST_CASE("Simulation: keep_factors, fewer LU and the same stages")  // NOLINT
{
  // IEEE 39 with UFLS: relay roots, switching and a unit trip.  Not the
  // same sequence of pickups and resets: the meter of Load 29 grazes the
  // reset of its stage 5 (59.5199 Hz against 59.52 Hz at 3.501 s), and
  // without the kept factors rtol x (1 + 1e-9) alone already gives the
  // 110 re-initialisations that the kept factors give, instead of 107.
  // The stages that operate and the load they shed must be the same,
  // exactly.
  const std::string net = "pf2gtopt_ieee39/IEEE_39.net.json";
  const std::string dyn = "ieee39_ufls/ieee39_ufls.dyn.json";
  const auto off = keep_run(net, dyn, 10.0, /*keep=*/false);
  const auto on = keep_run(net, dyn, 10.0, /*keep=*/true);
  CHECK(off.rep.reinit_fallbacks == 0);
  CHECK(on.rep.reinit.factorizations < off.rep.reinit.factorizations);
  CHECK_FALSE(off.operated.empty());
  CHECK_FALSE(off.shed.empty());
  if (on.operated != off.operated || on.shed != off.shed) {
    MESSAGE("keep_factors off: ", keep_text(off));
    MESSAGE("keep_factors on: ", keep_text(on));
  }
  CHECK(on.operated == off.operated);
  CHECK(on.shed == off.shed);
  CHECK(on.shed_mw() == off.shed_mw());
}

TEST_CASE("Simulation: keep_factors, the same run")  // NOLINT
{
  // Kundur with a special protection scheme: a line opens at 1.0 s, the
  // scheme trips G1 at 1.1 s and sheds load at 1.2 s, and the scheduled
  // reclose at 1.6 s is refused.  No relay hovers at its threshold: each
  // circuit carries about 200 MW before the trip, 50 MW below the 250 MW
  // of the scheme (cases/kundur_sps/README.md); its flow after the trip
  // is above 250 MW by a margin not measured, and once operated the
  // scheme no longer watches it.  The margins of the limits (SEXS,
  // TGOV1, STAB1) are unmeasured.
  const std::string net = "kundur_k2a/k2a.json";
  const std::string dyn = "kundur_sps/k2a_sps.dyn.json";
  const auto off = keep_run(net, dyn, 2.0, /*keep=*/false);
  const auto on = keep_run(net, dyn, 2.0, /*keep=*/true);
  CHECK(off.rep.reinit_fallbacks == 0);
  // the switchings drop the factors: refactored within the run
  CHECK(on.rep.reinit.factorizations > 1);
  CHECK(on.rep.reinit.factorizations <= off.rep.reinit.factorizations);
  CHECK(on.rep.reinits == off.rep.reinits);
  CHECK_FALSE(off.log.empty());
  REQUIRE(on.log.size() == off.log.size());
  for (std::size_t i = 0; i < on.log.size(); ++i) {
    CHECK(on.log[i].first == off.log[i].first);
    CHECK(on.log[i].second == doctest::Approx(off.log[i].second).epsilon(1e-6));
  }
  REQUIRE(on.traj.z.size() == off.traj.z.size());
  double diff = 0.0;
  for (std::size_t s = 0; s < on.traj.z.size(); ++s) {
    for (std::size_t i = 0; i < on.traj.z[s].size(); ++i) {
      diff = std::max(diff, std::abs(on.traj.z[s][i] - off.traj.z[s][i]));
    }
  }
  CHECK(diff < 1e-6);
}

TEST_CASE("continue_logic_roots: relays without a restart")  // NOLINT
{
  // IEEE 39 with under-frequency load shedding: most roots are pick-ups
  // and resets.  At rtol 1e-6 the same stages operate with and without
  // the restarts.
  struct Run
  {
    RunReport rep {};
    std::vector<std::string> operated {};
  };
  const auto run = [](bool go_on)
  {
    const auto c = load_case("pf2gtopt_ieee39/IEEE_39.net.json",
                             "ieee39_ufls/ieee39_ufls.dyn.json");
    auto sim = Simulation::build(c.net, c.dyn);
    REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
    SimulationOptions opts;
    opts.t_end = 10.0;
    opts.record_trajectory = false;
    opts.dae.rtol = 1e-6;
    opts.dae.atol = 1e-8;
    opts.dae.continue_logic_roots = go_on;
    Trajectory tr;
    auto rep = (*sim)->run(opts, tr);
    REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
    Run r {.rep = *rep};
    for (const auto& e : (*sim)->topology().events()) {
      if (e.action == "operate") {
        r.operated.push_back(e.device + "/" + std::to_string(e.stage));
      }
    }
    std::ranges::sort(r.operated);
    return r;
  };
  CHECK_FALSE(DaeOptions {}.continue_logic_roots);
  const auto off = run(false);
  const auto on = run(true);
  CHECK(off.rep.continued_roots == 0);
  CHECK(on.rep.continued_roots > 0);
  CHECK(on.rep.reinits < off.rep.reinits);
  CHECK(on.rep.stats.steps < off.rep.stats.steps);
  CHECK_FALSE(on.operated.empty());
  CHECK(on.operated == off.operated);
}
