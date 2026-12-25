// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * Invariants of the device models and the DAE assembly:
 *  - steady-state initial residual < 1e-12 on every shipped case;
 *  - consistent re-initialisation after a scheduled event: algebraic rows
 *    of phi vanish, differential states are untouched, z' = −phi/m;
 *  - the limiter state machines (NonWindup, OutputClamp);
 *  - fault / load-step shunts are independent (clear_fault keeps a load
 *    step);
 *  - a device that changes its Jacobian sequence after `finalize` is
 *    caught (no out-of-bounds scatter).
 */
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt_stability/models/control_dae.hpp>
#include <gtopt_stability/models/network_dae.hpp>

#include "error_of.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::load_case;

namespace
{

std::vector<std::pair<std::string, std::string>> shipped_cases()
{
  return {
      {"psd_omib/omib.json", "psd_omib/omib.dyn.json"},
      {"psd_three_bus/three_bus.json", "psd_three_bus/genrou.dyn.json"},
      {"psd_three_bus/three_bus.json", "psd_three_bus/genrou_nosat.dyn.json"},
      {"psd_three_bus/three_bus.json", "psd_three_bus/sexs.dyn.json"},
      {"kundur_k2a/k2a.json", "kundur_k2a/k2a.dyn.json"},
      {"ieee9_classical/ieee9.json", "ieee9_classical/ieee9.dyn.json"},
  };
}

double max_abs(const std::vector<double>& v)
{
  double m = 0.0;
  for (const double x : v) {
    m = std::max(m, std::abs(x));
  }
  return m;
}

/// One differential unknown x' = −x; with `extra` set after finalize its
/// jacobian() emits one entry more than recorded.
class ShiftyDevice final : public DaeDevice
{
public:
  void set_extra(bool on) noexcept { m_extra_ = on; }
  [[nodiscard]] std::string_view model() const noexcept override
  {
    return "shifty";
  }
  [[nodiscard]] const std::string& name() const noexcept override
  {
    return m_name_;
  }
  void declare(DaeProblem& problem) override
  {
    m_x_ = problem.add_var("x", VarKind::differential, 1.0);
  }
  void residual(double /*t*/,
                std::span<const double> z,
                std::span<double> phi) const override
  {
    phi[0] += z[0];
  }
  void jacobian(double /*t*/,
                std::span<const double> /*z*/,
                JacobianSink& jac) const override
  {
    jac.add_unsymmetric(eq_of(m_x_), m_x_, 1.0);
    if (m_extra_) {
      jac.add_unsymmetric(eq_of(m_x_), m_x_, 1.0);
    }
  }
  [[nodiscard]] std::expected<void, std::string> initialize(
      std::span<double> /*z*/) override
  {
    return {};
  }

private:
  std::string m_name_ {"s"};
  VarIdx m_x_ {};
  bool m_extra_ {false};
};

}  // namespace

TEST_CASE("Steady-state initial residual below 1e-12 on every case")  // NOLINT
{
  for (const auto& [n, d] : shipped_cases()) {
    CAPTURE(d);
    const auto c = load_case(n, d);
    auto sim = Simulation::build(c.net, c.dyn);
    REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
    CHECK((*sim)->init_residual() < 1e-12);
    // and the consistent derivatives vanish (flat start)
    const auto& pb = (*sim)->problem();
    std::vector<double> zdot(static_cast<std::size_t>(pb.size()));
    pb.derivatives(0.0, (*sim)->initial_state(), zdot);
    CHECK(max_abs(zdot) < 1e-10);
  }
}

TEST_CASE("Consistent re-initialisation after a fault")  // NOLINT
{
  // Kundur: apply the B1 fault to the steady state and reinitialise.
  auto c = load_case("kundur_k2a/k2a.json", "kundur_k2a/k2a.dyn.json");
  auto& ev = c.dyn.event_array;
  REQUIRE(ev.size() == 2);
  ev[0].time = 0.0;  // fault at once; clearing stays at 1.1 s
  auto sim = Simulation::build(c.net, c.dyn);
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  SimulationOptions opts;
  opts.t_end = 0.05;
  opts.output_dt = 0.01;
  Trajectory traj;
  auto rep = (*sim)->run(opts, traj);
  REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
  CHECK(rep->scheduled_events == 1);

  // The samples are the integrator's dense output.  Its algebraic rows
  // are NOT error-controlled (BDF masks them out of the LTE), so the
  // network residual at an interpolated sample is only bounded loosely;
  // the restart points themselves are consistent (reinit test below).
  // Pins a finding about the LU.
  auto& pb = (*sim)->problem();
  REQUIRE(traj.z.size() >= 2);
  double alg = 0.0;
  for (std::size_t s = 1; s < traj.z.size(); ++s) {
    std::vector<double> phi(traj.z[s].size());
    pb.phi(traj.t[s], traj.z[s], phi);
    for (int i = 0; i < pb.size(); ++i) {
      if (!pb.is_differential(VarIdx {i})) {
        alg = std::max(alg, std::abs(phi[static_cast<std::size_t>(i)]));
      }
    }
  }
  MESSAGE("max algebraic residual at interpolated samples: " << alg);
  CHECK(alg < 0.1);
  // a bolted fault collapses the faulted bus voltage
  CHECK(traj.vmag("B1").at(1) < 0.05);
}

TEST_CASE("reinit_algebraic: algebraic rows vanish, states frozen")  // NOLINT
{
  auto c = load_case("kundur_k2a/k2a.json", "kundur_k2a/k2a.dyn.json");
  auto sim = Simulation::build(c.net, c.dyn);
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  auto& pb = (*sim)->problem();
  std::vector<double> z((*sim)->initial_state().begin(),
                        (*sim)->initial_state().end());
  // disturb every unknown, then reinitialise the algebraic ones
  for (std::size_t i = 0; i < z.size(); ++i) {
    z[i] += 1e-3 * std::sin(static_cast<double>(i) + 0.5);
  }
  const std::vector<double> before = z;
  std::vector<double> zdot(z.size());
  DaeLinearSolver lu;
  REQUIRE(lu.setup(pb.pattern(), "builtin").has_value());
  auto r = reinit_algebraic(pb, 0.0, z, zdot, lu, nullptr);
  REQUIRE_MESSAGE(r.has_value(), gtopt::stab::test::error_of(r));
  std::vector<double> phi(z.size());
  pb.phi(0.0, z, phi);
  for (int i = 0; i < pb.size(); ++i) {
    const auto u = static_cast<std::size_t>(i);
    CAPTURE(pb.var(i).name);
    if (pb.is_differential(VarIdx {i})) {
      CHECK(z[u] == before[u]);  // frozen bit for bit
      CHECK(zdot[u] == doctest::Approx(-phi[u] / pb.mass(i)));
    } else {
      CHECK(std::abs(phi[u]) < 1e-10);
      CHECK(zdot[u] == 0.0);
    }
  }
}

TEST_CASE("NonWindup and OutputClamp mode machines")  // NOLINT
{
  SUBCASE("non-windup: hit max, release when the drive turns")
  {
    NonWindup lim {.vmin = -1.0, .vmax = 2.0};
    std::vector<double> g(2);
    lim.roots(1.5, 0.3, g);
    CHECK(g[0] == doctest::Approx(0.5));  // vmax − x
    CHECK(g[1] == doctest::Approx(2.5));  // x − vmin
    double x = 2.0001;
    CHECK(lim.on_root(0, x, 0.3));
    CHECK(lim.mode == 1);
    CHECK(x == 2.0);  // snapped on the bound
    lim.roots(x, 0.4, g);
    CHECK(g[0] == doctest::Approx(0.4));  // released when f < 0
    CHECK(lim.on_root(0, x, -1e-3));
    CHECK(lim.free());
  }
  SUBCASE("non-windup: update from scratch")
  {
    NonWindup lim {.vmin = 0.0, .vmax = 1.0};
    CHECK(lim.update(1.0, 0.1));  // at max, pushed up
    CHECK(lim.mode == 1);
    CHECK_FALSE(lim.update(1.0, 0.2));  // stays
    CHECK(lim.update(1.0, -0.1));  // released
    CHECK(lim.free());
    CHECK(lim.update(0.0, -0.1));  // at min, pushed down
    CHECK(lim.mode == -1);
    CHECK_FALSE(lim.update(0.5, 0.0));  // f == 0 keeps the mode
  }
  SUBCASE("output clamp")
  {
    OutputClamp c {.vmin = -0.1, .vmax = 0.1};
    std::vector<double> g(2);
    c.roots(0.05, g);
    CHECK(g[0] == doctest::Approx(0.05));
    CHECK(c.on_root(0));
    CHECK(c.mode == 1);
    c.roots(0.2, g);
    CHECK(g[0] == doctest::Approx(0.1));  // u − vmax: released below
    CHECK(c.update(0.0));
    CHECK(c.mode == 0);
    CHECK(c.update(-0.3));
    CHECK(c.mode == -1);
    CHECK_FALSE(c.update(-0.3));
  }
  SUBCASE("output clamp: the decision of a root survives its restart")
  {
    // the OEL2C 'inv' clamp (VINVMIN = 0): a root engaged it at min on
    // the far side, and the consistent restart moved u back above the
    // bound by 5e-10 (SEXS, t = 7.04 s)
    const double band = 1e-7;
    OutputClamp c {.vmin = 0.0, .vmax = 99.0};
    CHECK(c.on_root(1));
    CHECK(c.mode == -1);
    CHECK_FALSE(c.update(5e-10, band));  // kept: inside the band
    CHECK(c.mode == -1);
    CHECK(c.update(5e-10));  // band 0: re-derived (the behaviour before)
    CHECK(c.mode == 0);
    // free with u on its bound by rounding (a pinned input): kept free
    CHECK_FALSE(c.update(99.0 + 1e-14, band));
    CHECK(c.mode == 0);
    CHECK_FALSE(c.update(-1e-14, band));
    CHECK(c.mode == 0);
    // clearly past the band: re-derived as before
    CHECK(c.update(99.0 + 2e-7, band));
    CHECK(c.mode == 1);
    CHECK_FALSE(c.update(99.0 - 5e-8, band));  // at max, inside: kept
    CHECK(c.update(99.0 - 2e-7, band));
    CHECK(c.mode == 0);
    CHECK(c.update(-2e-7, band));
    CHECK(c.mode == -1);
  }
}

TEST_CASE("Fault and load-step shunts are independent")  // NOLINT
{
  DaeContext ctx;
  ctx.bus = {
      {.vr = VarIdx {0}, .vi = VarIdx {1}},
      {.vr = VarIdx {2}, .vi = VarIdx {3}},
  };
  ctx.v0 = {Complex {1.0, 0.0}, Complex {1.0, 0.0}};
  NetworkDae net(ctx, {}, {Complex {0.0, 0.5}, Complex {}});
  const Complex step {0.3, -0.1};
  net.add_load_step(0, step);
  net.add_fault(0, Complex {1e6, 0.0});
  net.add_fault(0, Complex {1.0, 0.0});
  CHECK(net.shunt(0) == Complex {0.0, 0.5} + Complex {1e6 + 1.0, 0.0} + step);
  net.clear_fault(0);  // regression: used to drop the load step too
  CHECK(net.shunt(0) == Complex {0.0, 0.5} + step);
  CHECK(net.shunt(1) == Complex {});
}

TEST_CASE("A Jacobian sequence change after finalize is caught")  // NOLINT
{
  DaeProblem pb;
  auto dev = std::make_unique<ShiftyDevice>();
  auto* d = dev.get();
  pb.add_device(std::move(dev));
  REQUIRE(pb.finalize({}, {}).has_value());
  std::vector<double> v(static_cast<std::size_t>(pb.pattern().nnz()));
  const std::vector<double> z {1.0};
  pb.assemble(AssemblyMode::step, 0.0, z, 2.0, v);
  CHECK(v[0] == doctest::Approx(3.0));  // dphi/dx + alpha·m
  d->set_extra(/*on=*/true);
  CHECK_THROWS_AS(pb.assemble(AssemblyMode::step, 0.0, z, 2.0, v),
                  std::logic_error);
}
