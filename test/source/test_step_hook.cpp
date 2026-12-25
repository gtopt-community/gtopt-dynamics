// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * DaeDevice::on_step_accepted / max_step (delay(), lastvalue()):
 *  - the call sequence on BDF, trapezoidal and Chebyshev: one call at t0,
 *    one per accepted step (per window node for Chebyshev), never on a
 *    rejected step, and two at every root / event instant (before and
 *    after the switch), in non-decreasing time;
 *  - a delay device on x'(t) = −x(t − T), x = 1 for t <= 0, against the
 *    closed form on [0, 3T] (method of steps), with every step <= T;
 *  - a device that does not observe steps changes nothing (the rest of
 *    the suite stays bit-identical: the driver evaluates nothing extra).
 */
#include <algorithm>
#include <cmath>
#include <expected>
#include <memory>
#include <string>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt_stability/models/model_registry.hpp>

#include "error_of.hpp"
#include "jacobian_fd.hpp"

using namespace gtopt::stab;

namespace
{

/// Records every hook call; no unknowns.
class Recorder final : public DaeDevice
{
public:
  [[nodiscard]] std::string_view model() const noexcept override
  {
    return "recorder";
  }
  [[nodiscard]] const std::string& name() const noexcept override
  {
    return m_name_;
  }
  void declare(DaeProblem& /*problem*/) override {}
  void residual(double /*t*/,
                std::span<const double> /*z*/,
                std::span<double> /*phi*/) const override
  {
  }
  void jacobian(double /*t*/,
                std::span<const double> /*z*/,
                JacobianSink& /*jac*/) const override
  {
  }
  [[nodiscard]] std::expected<void, std::string> initialize(
      std::span<double> /*z*/) override
  {
    return {};
  }
  [[nodiscard]] bool observes_steps() const noexcept override { return true; }
  void on_step_accepted(double t,
                        std::span<const double> z,
                        std::span<const double> zdot) override
  {
    m_times_.push_back(t);
    m_sizes_ok_ = m_sizes_ok_ && z.size() == zdot.size() && !z.empty();
  }

  [[nodiscard]] const std::vector<double>& times() const noexcept
  {
    return m_times_;
  }
  [[nodiscard]] bool sizes_ok() const noexcept { return m_sizes_ok_; }

private:
  std::vector<double> m_times_ {};
  bool m_sizes_ok_ {true};
  std::string m_name_ {"rec"};
};

/// x'(t) = −x(t − T), x(t) = 1 for t <= 0: the delayed value from the
/// accepted history (cubic Hermite on z and z' of the hook).
class Delay final : public DaeDevice
{
public:
  explicit Delay(double tau)
      : m_tau_(tau)
  {
  }
  [[nodiscard]] std::string_view model() const noexcept override
  {
    return "delay";
  }
  [[nodiscard]] const std::string& name() const noexcept override
  {
    return m_name_;
  }
  void declare(DaeProblem& problem) override
  {
    m_x_ = problem.add_var("dde.x", VarKind::differential, 1.0);
  }
  void residual(double t,
                std::span<const double> /*z*/,
                std::span<double> phi) const override
  {
    row(phi, eq_of(m_x_)) += past(t - m_tau_);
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
    at(z, m_x_) = 1.0;
    return {};
  }
  [[nodiscard]] bool observes_steps() const noexcept override { return true; }
  void on_step_accepted(double t,
                        std::span<const double> z,
                        std::span<const double> zdot) override
  {
    const double x = at(z, m_x_);
    const double xd = at(zdot, m_x_);
    if (!m_t_.empty() && m_t_.back() == t) {
      m_v_.back() = x;
      m_d_.back() = xd;
    } else {
      m_t_.push_back(t);
      m_v_.push_back(x);
      m_d_.push_back(xd);
    }
  }
  [[nodiscard]] double max_step() const noexcept override { return m_tau_; }

  /// x(s) for s <= the last accepted time.
  [[nodiscard]] double past(double s) const
  {
    if (s <= 0.0 || m_t_.size() < 2) {
      return 1.0;
    }
    const auto it = std::ranges::upper_bound(m_t_, s);
    if (it == m_t_.end()) {
      m_beyond_ = std::max(m_beyond_, s - m_t_.back());
      return m_v_.back();
    }
    const auto k = static_cast<std::size_t>(it - m_t_.begin());
    const std::size_t a = k - 1;
    const double h = m_t_[k] - m_t_[a];
    const double u = (s - m_t_[a]) / h;
    const double h00 = (((2.0 * u) - 3.0) * u * u) + 1.0;
    const double h10 = (((u - 2.0) * u) + 1.0) * u;
    const double h01 = (3.0 - (2.0 * u)) * u * u;
    const double h11 = (u - 1.0) * u * u;
    // x' jumps at t = 0 (history slope 0, then −1): the right derivative
    const double d0 = m_t_[a] == 0.0 ? -1.0 : m_d_[a];
    return (h00 * m_v_[a]) + (h10 * h * d0) + (h01 * m_v_[k])
        + (h11 * h * m_d_[k]);
  }

  /// History read past its end (must be 0).
  [[nodiscard]] double beyond() const noexcept { return m_beyond_; }

private:
  mutable double m_beyond_ {0.0};
  double m_tau_;
  std::string m_name_ {"dde"};
  VarIdx m_x_ {};
  std::vector<double> m_t_ {}, m_v_ {}, m_d_ {};
};

/// x on [0, 3T] by the method of steps.
double dde_exact(double t, double tau)
{
  if (t <= tau) {
    return 1.0 - t;
  }
  if (t <= 2.0 * tau) {
    const double u = t - tau;
    return (1.0 - tau) - u + (u * u / 2.0);
  }
  const double u = t - (2.0 * tau);
  const double x2 = 1.0 - (2.0 * tau) + (tau * tau / 2.0);
  return x2 - (((1.0 - tau) * u) - (u * u / 2.0) + (u * u * u / 6.0));
}

}  // namespace

TEST_CASE("Accepted-step hook: call sequence on every solver")  // NOLINT
{
  for (const auto* solver : {"bdf", "trap", "cheb"}) {
    CAPTURE(solver);
    auto net = parse_network_case(gtopt::stab::test::k_all_net);
    auto dyn = parse_dynamic_system(gtopt::stab::test::k_all_dyn);
    REQUIRE(net.has_value());
    REQUIRE(dyn.has_value());
    dyn->event_array.push_back({.uid = 1,
                                .name = "f",
                                .time = 0.2,
                                .type = "bus_fault",
                                .bus = 4,
                                .x = 0.02});
    dyn->event_array.push_back(
        {.uid = 2, .name = "c", .time = 0.3, .type = "clear_fault", .bus = 4});
    Recorder* rec = nullptr;
    BuildOptions bo;
    bo.extra_controllers =
        [&](ControllerBuild& cb) -> std::expected<void, std::string>
    {
      auto r = std::make_unique<Recorder>();
      rec = r.get();
      cb.problem->add_device(std::move(r));
      return {};
    };
    auto sim = Simulation::build(*net, *dyn, bo);
    REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
    REQUIRE(rec != nullptr);
    SimulationOptions opts;
    opts.solver = solver;
    opts.t_end = 1.0;
    Trajectory tr;
    const auto rep = (*sim)->run(opts, tr);
    REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
    const auto& ts = rec->times();
    CHECK(rec->sizes_ok());
    REQUIRE_FALSE(ts.empty());
    CHECK(ts.front() == 0.0);  // the t0 seed
    CHECK(ts.back() == doctest::Approx(1.0));
    CHECK(std::ranges::is_sorted(ts));
    long dup = 0;
    for (std::size_t i = 1; i < ts.size(); ++i) {
      dup += ts[i] == ts[i - 1] ? 1 : 0;
    }
    // one pre- and one post-switch call per root and per event instant
    CHECK(dup == rep->mode_events + rep->scheduled_events);
    CHECK(rep->scheduled_events == 2);
    const long calls = static_cast<long>(ts.size());
    const long extra = 1L + static_cast<long>(rep->mode_events)
        + static_cast<long>(rep->scheduled_events);
    if (std::string_view {solver} == "cheb") {
      // every node of every accepted window, one per damping step
      CHECK(calls > extra + rep->stats.steps + rep->stats.be_steps);
    } else {
      // one per accepted step; rejected steps never call
      CHECK(calls == extra + rep->stats.steps);
    }
  }
}

TEST_CASE("Accepted-step hook: delay device x' = -x(t - T)")  // NOLINT
{
  constexpr double tau = 0.1;
  for (const auto* solver : {"bdf", "trap", "cheb"}) {
    CAPTURE(solver);
    auto net = parse_network_case(gtopt::stab::test::k_all_net);
    auto dyn = parse_dynamic_system(gtopt::stab::test::k_all_dyn);
    REQUIRE(net.has_value());
    REQUIRE(dyn.has_value());
    Delay* dde = nullptr;
    BuildOptions bo;
    bo.extra_controllers =
        [&](ControllerBuild& cb) -> std::expected<void, std::string>
    {
      auto d = std::make_unique<Delay>(tau);
      dde = d.get();
      cb.problem->add_device(std::move(d));
      return {};
    };
    auto sim = Simulation::build(*net, *dyn, bo);
    REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
    SimulationOptions opts;
    opts.solver = solver;
    opts.t_end = 3.0 * tau;
    opts.output_dt = 0.01;
    opts.dae.rtol = 1e-7;
    opts.dae.atol = 1e-9;
    Trajectory tr;
    const auto rep = (*sim)->run(opts, tr);
    REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
    CHECK(rep->stats.h_max_used <= tau * (1.0 + 1e-12));
    CHECK(dde->beyond() == 0.0);
    const auto x = tr.series("dde.x");
    REQUIRE(x.size() == tr.t.size());
    double err = 0.0;
    for (std::size_t i = 0; i < x.size(); ++i) {
      err = std::max(err, std::abs(x[i] - dde_exact(tr.t[i], tau)));
    }
    CAPTURE(err);
    CHECK(err < (std::string_view {solver} == "trap" ? 1e-4 : 1e-5));
  }
}
