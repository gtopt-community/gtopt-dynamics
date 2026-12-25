// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * The shared bus-frequency measurement device (BusFrequencyDae) and its
 * bank: one device per (bus, T_f, T_w); steady state; the washout of a
 * ramping angle reads the frequency of the ramp; the optional lag; the
 * Jacobian against finite differences; invariance under the common
 * rotation of the bus phasors and the angle state.
 */
#include <cmath>
#include <format>
#include <memory>
#include <numbers>
#include <stdexcept>
#include <string>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt_stability/dae_problem.hpp>
#include <gtopt_stability/models/bus_frequency_dae.hpp>
#include <gtopt_stability/models/context.hpp>

#include "jacobian_fd.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::rotate_state;

namespace
{

/// Declares the two bus unknowns "b<k>.vr", "b<k>.vi" (algebraic, rows
/// vr − Vr0, vi − Vi0) so that the meters have a bus to read.
class BusStub final : public DaeDevice
{
public:
  BusStub(DaeContext& ctx, int nb)
      : m_ctx_(ctx)
      , m_nb_(nb)
  {
  }
  [[nodiscard]] std::string_view model() const noexcept override
  {
    return "bus_stub";
  }
  [[nodiscard]] const std::string& name() const noexcept override
  {
    return m_name_;
  }
  void declare(DaeProblem& problem) override
  {
    m_ctx_.bus.clear();
    for (int k = 0; k < m_nb_; ++k) {
      const auto vr =
          problem.add_var(std::format("b{}.vr", k), VarKind::algebraic, 0.0);
      const auto vi =
          problem.add_var(std::format("b{}.vi", k), VarKind::algebraic, 0.0);
      m_ctx_.bus.push_back({.vr = vr, .vi = vi});
    }
  }
  void residual(double /*t*/,
                std::span<const double> z,
                std::span<double> phi) const override
  {
    for (std::size_t k = 0; k < m_ctx_.bus.size(); ++k) {
      const auto& bv = m_ctx_.bus[k];
      row(phi, eq_of(bv.vr)) += at(z, bv.vr) - m_ctx_.v0[k].real();
      row(phi, eq_of(bv.vi)) += at(z, bv.vi) - m_ctx_.v0[k].imag();
    }
  }
  void jacobian(double /*t*/,
                std::span<const double> /*z*/,
                JacobianSink& jac) const override
  {
    for (const auto& bv : m_ctx_.bus) {
      jac.add_unsymmetric(eq_of(bv.vr), bv.vr, 1.0);
      jac.add_unsymmetric(eq_of(bv.vi), bv.vi, 1.0);
    }
  }
  [[nodiscard]] std::expected<void, std::string> initialize(
      std::span<double> z) override
  {
    for (std::size_t k = 0; k < m_ctx_.bus.size(); ++k) {
      at(z, m_ctx_.bus[k].vr) = m_ctx_.v0[k].real();
      at(z, m_ctx_.bus[k].vi) = m_ctx_.v0[k].imag();
    }
    return {};
  }

private:
  DaeContext& m_ctx_;
  int m_nb_ {0};
  std::string m_name_ {"buses"};
};

struct Rig
{
  DaeContext ctx {};
  DaeProblem pb {};
  std::unique_ptr<BusFrequencyBank> bank {};

  explicit Rig(std::vector<Complex> v0)
  {
    ctx.v0 = std::move(v0);
    pb.add_device(
        std::make_unique<BusStub>(ctx, static_cast<int>(ctx.v0.size())));
    bank = std::make_unique<BusFrequencyBank>(ctx, pb);
  }
  [[nodiscard]] std::vector<double> init()
  {
    REQUIRE(pb.finalize({}, {}).has_value());
    std::vector<double> z(static_cast<std::size_t>(pb.size()), 0.0);
    for (const auto& d : pb.devices()) {
      REQUIRE(d->initialize(z).has_value());
    }
    return z;
  }
};

}  // namespace

TEST_CASE("BusFrequencyDae: one device per (bus, Tf, Tw)")  // NOLINT
{
  Rig r({Complex {1.0, 0.2}, Complex {0.9, -0.3}});
  const auto& a = r.bank->get(0, 0.02);
  CHECK(&r.bank->get(0, 0.02) == &a);  // shared, not a copy
  CHECK(&r.bank->get(0, 0.05) != &a);
  CHECK(&r.bank->get(1, 0.02) != &a);
  CHECK(&r.bank->get(0, 0.02, 0.01) != &a);
  CHECK(r.bank->get(0, 0.02, 0.01).var_y().has_value());
  CHECK_FALSE(a.var_y().has_value());
  CHECK(r.pb.devices().size() == 5);  // stub + 4 meters
  CHECK_THROWS_AS((void)r.bank->get(0, 0.0), std::invalid_argument);
  CHECK_THROWS_AS((void)r.bank->get(0, 0.02, -1.0), std::invalid_argument);
}

TEST_CASE("BusFrequencyDae: steady state, ramp, lag, Jacobian")  // NOLINT
{
  Rig r({Complex {1.0, 0.2}, Complex {-0.95, -0.1}});
  const double tf = 0.02;
  const double tw = 0.05;
  const auto& m0 = r.bank->get(0, tf);
  const auto& m1 = r.bank->get(1, tf, tw);  // θ near ±π
  auto z = r.init();
  std::vector<double> phi(z.size());
  r.pb.phi(0.0, z, phi);
  for (const double p : phi) {
    CHECK(std::abs(p) < 1e-14);  // initialised at the steady state
  }
  CHECK(m0.deviation(z).value == 0.0);
  CHECK(m1.deviation(z).value == 0.0);

  // a ramping angle θ' = ω_b Δf: the washout settles at x = θ − T_f ω_b
  // Δf, where it reads Δf and its row holds with x' = ω_b Δf
  const double df = 0.004;
  const double wb = r.ctx.omega_b();
  for (const auto* m : {&m0, &m1}) {
    const auto& bv = r.ctx.bus_vars(m->bus());
    const double th = std::atan2(z[bv.vi.pos()], z[bv.vr.pos()]);
    // bus 1 sits near −π (the rotation test below crosses it)
    z[m->var_x().pos()] = th - (tf * wb * df);
  }
  CHECK(m0.deviation(z).value == doctest::Approx(df).epsilon(1e-12));
  // the lag of bus 1 reads its own state until it follows
  CHECK(m1.deviation(z).value == 0.0);
  r.pb.phi(0.0, z, phi);
  const auto eq = [&](VarIdx v) { return phi[v.pos()]; };
  CHECK(eq(m0.var_x()) == doctest::Approx(-tf * wb * df).epsilon(1e-12));
  // T_w y' = Δf_raw − y: phi = y − Δf_raw
  REQUIRE(m1.var_y().has_value());
  const VarIdx y1 = m1.var_y().value();
  CHECK(eq(y1) == doctest::Approx(-df));
  z[y1.pos()] = df;
  CHECK(m1.deviation(z).value == doctest::Approx(df));

  // Jacobian vs finite differences, off the steady state
  z[r.ctx.bus_vars(0).vr.pos()] *= 0.97;
  z[r.ctx.bus_vars(1).vi.pos()] += 0.05;
  gtopt::stab::test::check_fd(r.pb, z, 0.0);
  // the gradient of the reading too
  for (const auto* m : {&m0, &m1}) {
    const auto g = m->deviation(z);
    for (std::size_t k = 0; k < g.n; ++k) {
      auto zp = z;
      auto zm = z;
      const double h = 1e-7;
      zp[g.col[k].pos()] += h;
      zm[g.col[k].pos()] -= h;
      const double fd =
          (m->deviation(zp).value - m->deviation(zm).value) / (2.0 * h);
      CHECK(g.d[k] == doctest::Approx(fd).epsilon(1e-6));
    }
  }
}

TEST_CASE("BusFrequencyDae: invariant under the common rotation")  // NOLINT
{
  Rig r({Complex {1.0, 0.2}, Complex {-0.95, -0.1}});
  const auto& m0 = r.bank->get(0, 0.02);
  const auto& m1 = r.bank->get(1, 0.03, 0.05);
  auto z = r.init();
  // off the steady state (a frequency deviation on both)
  z[m0.var_x().pos()] -= 0.01;
  z[m1.var_x().pos()] += 0.02;
  REQUIRE(m1.var_y().has_value());
  const VarIdx y1 = m1.var_y().value();
  z[y1.pos()] = 0.003;
  for (const double th : {0.7, -1.2, 3.0, std::numbers::pi}) {
    CAPTURE(th);
    const auto zr = rotate_state(r.pb, z, th);
    // the readings do not move (the wrap absorbs a crossing of ±π)
    CHECK(m0.deviation(zr).value
          == doctest::Approx(m0.deviation(z).value).epsilon(1e-12));
    CHECK(m1.deviation(zr).value
          == doctest::Approx(m1.deviation(z).value).epsilon(1e-12));
    // the meter rows are unchanged (the stub rows are not rotation
    // invariant by design: they pin the voltage, so only compare ours)
    std::vector<double> f0(z.size());
    std::vector<double> f1(z.size());
    r.pb.phi(0.0, z, f0);
    r.pb.phi(0.0, zr, f1);
    for (const auto v : {m0.var_x(), m1.var_x(), y1}) {
      CHECK(f1[v.pos()] == doctest::Approx(f0[v.pos()]).epsilon(1e-12));
    }
  }
}
