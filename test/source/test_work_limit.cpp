// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      test_work_limit.cpp
 * @brief     The deterministic work limit of a run (work_limit.hpp)
 *
 *  - `WorkMeter`: each bound, the window change, the whole-run bound;
 *  - a relay that switches every 2·d seconds of simulated time beside the
 *    every-model case: a wide d finishes, a narrow one ends the run as
 *    "not evaluated" at the same instant every time, naming the device,
 *    with every solver;
 *  - a run that is not evaluated is no collapse, and the next is clean.
 */
#include <cstddef>
#include <expected>
#include <memory>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>

#include <doctest/doctest.h>
#include <gtopt_stability/models/model_registry.hpp>
#include <gtopt_stability/work_limit.hpp>

#include "error_of.hpp"
#include "jacobian_fd.hpp"

using namespace gtopt::stab;

namespace
{

/// x' = -s, s = ±1 switched where s·x = -d: x runs between -d and +d and
/// one root crosses every 2·d seconds.
class Relay final : public DaeDevice
{
public:
  explicit Relay(double d)
      : m_d_(d)
  {
  }
  [[nodiscard]] std::string_view model() const noexcept override
  {
    return "relay";
  }
  [[nodiscard]] const std::string& name() const noexcept override
  {
    return m_name_;
  }
  void declare(DaeProblem& problem) override
  {
    m_x_ = problem.add_var("rly.x", VarKind::differential, 1.0);
  }
  void residual(double /*t*/,
                std::span<const double> /*z*/,
                std::span<double> phi) const override
  {
    row(phi, eq_of(m_x_)) += m_s_;
  }
  void jacobian(double /*t*/,
                std::span<const double> /*z*/,
                JacobianSink& jac) const override
  {
    jac.add_unsymmetric(eq_of(m_x_), m_x_, 0.0);
  }
  [[nodiscard]] std::expected<void, std::string> initialize(
      std::span<double> z) override
  {
    at(z, m_x_) = 0.0;
    m_s_ = 1.0;
    return {};
  }
  [[nodiscard]] int num_roots() const noexcept override { return 1; }
  void roots(double /*t*/,
             std::span<const double> z,
             std::span<double> g) const override
  {
    g[0] = (m_s_ * at(z, m_x_)) + m_d_;
  }
  bool on_root(int /*k*/, double /*t*/, std::span<double> /*z*/) override
  {
    m_s_ = -m_s_;
    return true;
  }
  [[nodiscard]] RootPolicy root_policy(int /*k*/) const override
  {
    return RootPolicy::not_held("own hysteresis: 2 d wide");
  }

private:
  double m_d_;
  double m_s_ {1.0};
  VarIdx m_x_ {};
  std::string m_name_ {"rly"};
};

std::expected<std::unique_ptr<Simulation>, std::string> relay_case(double d)
{
  BuildOptions bo;
  bo.extra_controllers =
      [d](ControllerBuild& cb) -> std::expected<void, std::string>
  {
    cb.problem->add_device(std::make_unique<Relay>(d));
    return {};
  };
  return gtopt::stab::test::build_k_all(bo);
}

}  // namespace

TEST_CASE("WorkMeter: a bound per window of simulated time")  // NOLINT
{
  const WorkLimit limit {
      .window = 0.1,
      .max_steps = 3,
      .max_roots = 4,
      .max_restarts = 2,
      .max_root_repeats = 3,
  };
  SUBCASE("steps: the bound plus what the largest step needs")
  {
    // h_cap 0.1 s: 2 more steps in a window of 0.1 s
    WorkMeter m {limit, 2, 0.1, 1.0};
    for (int k = 0; k < 5; ++k) {
      m.step(0.01);
    }
    CHECK_FALSE(m.exceeded());
    m.step(0.02);
    REQUIRE(m.exceeded());
    const auto hit = m.hit().value_or(WorkLimitHit {});
    CHECK(hit.kind == WorkKind::steps);
    CHECK(hit.count == 6);
    CHECK(hit.bound == 5);
    CHECK(hit.t == doctest::Approx(0.02));
    CHECK(hit.window == doctest::Approx(0.1));
    CHECK_FALSE(m.busiest_root().has_value());
  }
  SUBCASE("a new window starts from zero")
  {
    WorkMeter m {limit, 2, 0.1, 1.0};
    for (int w = 0; w < 10; ++w) {
      const double t = (0.1 * w) + 0.05;
      for (int k = 0; k < 5; ++k) {
        m.step(t);
      }
      m.restart(t);
      m.restart(t);
      m.root(t, 0);
      m.root(t, 0);
      m.root(t, 0);
      m.root(t, 1);
    }
    CHECK_FALSE(m.exceeded());
    CHECK(m.crossings(0) == 3);
    CHECK(m.busiest_root().value_or(9) == 0);
  }
  SUBCASE("restarts")
  {
    WorkMeter m {limit, 1, 0.1, 1.0};
    m.restart(0.0);
    m.restart(0.0);
    CHECK_FALSE(m.exceeded());
    m.restart(0.0);
    CHECK((m.hit() && m.hit()->kind == WorkKind::restarts));
  }
  SUBCASE("one root, then all of them")
  {
    WorkMeter one {limit, 4, 0.1, 1.0};
    for (int k = 0; k < 4; ++k) {
      one.root(0.01, 2);
    }
    CHECK((one.hit() && one.hit()->kind == WorkKind::root_repeats));
    CHECK(one.busiest_root().value_or(9) == 2);
    WorkMeter all {limit, 4, 0.1, 1.0};
    for (std::size_t k = 0; k < 5; ++k) {
      all.root(0.01, k % 4);
    }
    CHECK((all.hit() && all.hit()->kind == WorkKind::roots));
  }
  SUBCASE("the first bound passed is the one reported")
  {
    WorkMeter m {limit, 1, 0.1, 1.0};
    for (int k = 0; k < 3; ++k) {
      m.restart(0.01);
    }
    for (int k = 0; k < 9; ++k) {
      m.root(0.02, 0);
    }
    const auto hit = m.hit().value_or(WorkLimitHit {});
    CHECK(hit.kind == WorkKind::restarts);
    CHECK(hit.t == doctest::Approx(0.01));
  }
  SUBCASE("off: only the roots of the whole run")
  {
    auto off = limit;
    off.on = false;
    WorkMeter m {off, 1, 0.1, 20.0};  // 1000 per second: 20000
    for (int k = 0; k < 20000; ++k) {
      m.step(0.0);
      m.restart(0.0);
      m.root(0.0, 0);
    }
    CHECK_FALSE(m.exceeded());
    m.root(0.0, 0);
    const auto hit = m.hit().value_or(WorkLimitHit {});
    CHECK(hit.kind == WorkKind::run_roots);
    CHECK(hit.bound == 20000);
    CHECK(hit.window == 0.0);
    CHECK(hit.message().contains(k_not_evaluated));
    CHECK(hit.message().contains("in the run"));
  }
}

TEST_CASE("Work limit: a relay that chatters ends the run")  // NOLINT
{
  for (const auto* solver : {"bdf", "trap", "cheb"}) {
    CAPTURE(solver);
    SimulationOptions opts;
    opts.solver = solver;
    opts.t_end = 0.2;
    opts.record_trajectory = false;
    opts.work.max_root_repeats = 40;
    Trajectory tr;
    // a crossing every 0.02 s: 5 per window, the run finishes
    auto wide = relay_case(1e-2);
    REQUIRE_MESSAGE(wide.has_value(), gtopt::stab::test::error_of(wide));
    const auto ok = (*wide)->run(opts, tr);
    REQUIRE_MESSAGE(ok.has_value(), gtopt::stab::test::error_of(ok));
    CHECK_FALSE((*wide)->last_work_limit().has_value());
    // a crossing every 1e-3 s: the 41st at t = 0.0405 s (the first after
    // half a cycle)
    auto narrow = relay_case(5e-4);
    REQUIRE_MESSAGE(narrow.has_value(), gtopt::stab::test::error_of(narrow));
    const auto bad = (*narrow)->run(opts, tr);
    REQUIRE_FALSE(bad.has_value());
    CHECK(bad.error().contains(k_not_evaluated));
    CHECK(bad.error().contains("relay 'rly', root 0"));
    CHECK_FALSE((*narrow)->last_collapse().has_value());
    REQUIRE((*narrow)->last_work_limit().has_value());
    const auto hit = (*narrow)->last_work_limit().value_or(WorkLimitHit {});
    CHECK(hit.kind == WorkKind::root_repeats);
    CHECK(hit.device == "rly");
    CHECK(hit.model == "relay");
    CHECK(hit.root == 0);
    CHECK(hit.root_count == 41);
    CHECK(hit.t == doctest::Approx(0.0405).epsilon(1e-4));
    // the same instant again, bit for bit
    REQUIRE((**narrow).reset().has_value());
    const auto twice = (*narrow)->run(opts, tr);
    REQUIRE_FALSE(twice.has_value());
    CHECK(twice.error() == bad.error());
    CHECK(((*narrow)->last_work_limit()
           && (*narrow)->last_work_limit()->t == hit.t));
    // off: it finishes, and the last run's limit is forgotten
    REQUIRE((**narrow).reset().has_value());
    auto off = opts;
    off.work.on = false;
    const auto free = (*narrow)->run(off, tr);
    CHECK_MESSAGE(free.has_value(), gtopt::stab::test::error_of(free));
    CHECK_FALSE((*narrow)->last_work_limit().has_value());
  }
}

TEST_CASE("Work limit: the steps of a run that does not advance")  // NOLINT
{
  auto sim = gtopt::stab::test::build_k_all({});
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  SimulationOptions opts;
  opts.t_end = 0.5;
  opts.work.max_steps = 1;
  opts.work.window = 0.5;
  opts.dae.h_max = 0.5;  // 2 more steps allowed
  Trajectory tr;
  const auto rep = (*sim)->run(opts, tr);
  REQUIRE_FALSE(rep.has_value());
  const auto hit = (*sim)->last_work_limit().value_or(WorkLimitHit {});
  CHECK(hit.kind == WorkKind::steps);
  CHECK(hit.count == 4);
  CHECK(hit.device.empty());
  CHECK(hit.root == -1);
}

TEST_CASE("Work limit: invalid bounds are refused")  // NOLINT
{
  SimulationOptions opts;
  CHECK_NOTHROW(validate(opts.dae, opts));
  opts.work.window = 0.0;
  CHECK_THROWS_AS(validate(opts.dae, opts), std::invalid_argument);
  opts.work = {};
  opts.work.max_root_repeats = 0;
  CHECK_THROWS_AS(validate(opts.dae, opts), std::invalid_argument);
  opts.work.on = false;  // not read
  CHECK_NOTHROW(validate(opts.dae, opts));
}
