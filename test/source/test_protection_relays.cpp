// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * Relay stage logic (models/protection_dae.hpp), unit tier, on a
 * prescribed signal s(t) = 1 − 0.4·sin(π t) on [0, 1] (1 after):
 * s < 0.8 holds on (1/6, 5/6) s exactly, 2/3 s.
 *
 *  - a stage with delay 0.5 s picks up at 1/6 s and trips at 2/3 s; the
 *    breaker (0.1 s) operates at 23/30 s;
 *  - a stage with delay 0.7 s resets at 5/6 s without tripping (the signal
 *    returns before the delay);
 *  - an inverse-time stage trips when ∫ 1/T(M) dt reaches 1.
 *
 * Root location: Illinois on the BDF interpolant (rtol 1e-9): the pickup
 * and reset instants are checked to 1e-6 s, the timer instants (linear in
 * t) to 1e-9 s.
 */
#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <memory>
#include <numbers>
#include <string>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt_stability/dae_solver.hpp>
#include <gtopt_stability/models/network_dae.hpp>
#include <gtopt_stability/models/protection_dae.hpp>
#include <gtopt_stability/switching.hpp>

#include "error_of.hpp"

using namespace gtopt::stab;

namespace
{

/// Algebraic s = u(t) (the prescribed signal).
class Signal final : public DaeDevice
{
public:
  [[nodiscard]] std::string_view model() const noexcept override
  {
    return "signal";
  }
  [[nodiscard]] const std::string& name() const noexcept override
  {
    return m_name_;
  }
  Signal() = default;
  explicit Signal(std::function<double(double)> u)
      : m_u_(std::move(u))
  {
  }
  [[nodiscard]] static double dip(double t)
  {
    return t <= 1.0 ? 1.0 - (0.4 * std::sin(std::numbers::pi * t)) : 1.0;
  }
  [[nodiscard]] double u(double t) const { return m_u_(t); }
  void declare(DaeProblem& problem) override
  {
    m_s_ = problem.add_var("s", VarKind::algebraic, 0.0);
    m_c_ = problem.add_var("clock", VarKind::differential, 1.0);
  }
  void residual(double t,
                std::span<const double> z,
                std::span<double> phi) const override
  {
    row(phi, eq_of(m_s_)) += at(z, m_s_) - u(t);
    row(phi, eq_of(m_c_)) += -1.0;
  }
  void jacobian(double /*t*/,
                std::span<const double> /*z*/,
                JacobianSink& jac) const override
  {
    jac.add_unsymmetric(eq_of(m_s_), m_s_, 1.0);
  }
  [[nodiscard]] std::expected<void, std::string> initialize(
      std::span<double> z) override
  {
    at(z, m_s_) = u(0.0);
    return {};
  }
  [[nodiscard]] VarIdx var() const noexcept { return m_s_; }

private:
  std::string m_name_ {"signal"};
  std::function<double(double)> m_u_ {&Signal::dip};
  VarIdx m_s_ {};
  VarIdx m_c_ {};
};

struct Rig
{
  DaeContext ctx {};
  std::unique_ptr<NetworkDae> net {};
  DaeProblem problem {};
  std::unique_ptr<TopologyManager> topo {};
  Signal* signal {nullptr};
  int roots {0};  ///< located root times (mode events) of the last run
  double h_max {0.01};  ///< largest BDF step [s]
  double root_rearm_tol {DaeOptions {}.root_rearm_tol};

  explicit Rig(std::function<double(double)> u = &Signal::dip)
  {
    net = std::make_unique<NetworkDae>(
        ctx, std::vector<NetBranch> {}, std::vector<Complex> {});
    topo = std::make_unique<TopologyManager>(problem, *net, ctx, 0);
    auto s = std::make_unique<Signal>(std::move(u));
    signal = s.get();
    problem.add_device(std::move(s));
  }

  RelayStage stage(double delay, double breaker, double dropout = 0.0) const
  {
    RelayStage st {.delay = delay, .breaker_time = breaker};
    st.conditions.push_back(Condition {
        .measure =
            Measure {
                .kind = Measure::Kind::var_affine,
                .var = signal->var(),
                .label = "s",
            },
        .threshold = 0.8,
        .below = true,
        .dropout = dropout,
    });
    return st;
  }

  /// A stage on s with any threshold / sense / dropout.
  [[nodiscard]] RelayStage stage_at(double threshold,
                                    bool below,
                                    double dropout,
                                    double delay) const
  {
    RelayStage st {.delay = delay};
    st.conditions.push_back(Condition {
        .measure =
            Measure {
                .kind = Measure::Kind::var_affine,
                .var = signal->var(),
                .label = "s",
            },
        .threshold = threshold,
        .below = below,
        .dropout = dropout,
    });
    return st;
  }

  void add(std::string name, RelayStage st)
  {
    std::vector<RelayStage> v;
    v.push_back(std::move(st));
    problem.add_device(std::make_unique<RelayDae>(
        "test_relay", std::move(name), std::move(v), *topo));
  }

  /// The driver loop of Simulation::run, reduced.
  void run(double t_end)
  {
    auto fin = problem.finalize({}, {});
    REQUIRE_MESSAGE(fin.has_value(), gtopt::stab::test::error_of(fin));
    DaeOptions o;
    o.rtol = 1e-9;
    o.atol = 1e-11;
    o.h_max = h_max;
    o.root_rearm_tol = root_rearm_tol;
    o.error_on_algebraic = true;
    auto solver = make_dae_solver("bdf");
    REQUIRE(solver->setup(problem, o).has_value());
    DaeLinearSolver lu;
    REQUIRE(lu.setup(problem.pattern(), "builtin").has_value());
    const auto n = static_cast<std::size_t>(problem.size());
    std::vector<double> z(n, 0.0);
    std::vector<double> zdot(n, 0.0);
    REQUIRE(problem.initialize(z).has_value());
    const auto restart = [&](double t)
    {
      for (int round = 0; round < 10; ++round) {
        auto r = reinit_algebraic(problem, t, z, zdot, lu);
        REQUIRE_MESSAGE(r.has_value(), gtopt::stab::test::error_of(r));
        if (!topo->has_pending()) {
          break;
        }
        REQUIRE(topo->apply(t, z).has_value());
      }
      solver->reinit(t, z, zdot);
    };
    restart(0.0);
    double t = 0.0;
    while (t < t_end - 1e-12) {
      auto r = solver->advance(t_end, {});
      REQUIRE_MESSAGE(r.has_value(), gtopt::stab::test::error_of(r));
      t = r->t;
      if (r->root) {
        ++roots;
        const auto zm = solver->state_mut();
        (void)problem.on_root(r->root_index.value(), t, zm);
        for (const RootIdx k : r->also_roots) {  // as Simulation::run
          (void)problem.on_root(k, t, zm);
        }
        z.assign(zm.begin(), zm.end());
        if (topo->has_pending()) {
          REQUIRE(topo->apply(t, z).has_value());
        }
        restart(t);
      }
    }
  }

  [[nodiscard]] double time_of(std::string_view device,
                               std::string_view action) const
  {
    for (const auto& e : topo->events()) {
      if (e.device == device && e.action == action) {
        return e.t;
      }
    }
    return -1.0;
  }

  /// Every instant of `action` of `device`, in order.
  [[nodiscard]] std::vector<double> times_of(std::string_view device,
                                             std::string_view action) const
  {
    std::vector<double> out;
    for (const auto& e : topo->events()) {
      if (e.device == device && e.action == action) {
        out.push_back(e.t);
      }
    }
    return out;
  }
};

/// Path of the hysteresis tests, in units of the band d: 2 (outside),
/// −1 (picked up), 0.5 (back past the threshold but inside the band),
/// −1, 2 (beyond the band); cosine blends over 0.2 s segments, 2 after.
double rb_band_path(double t)
{
  constexpr std::array<double, 5> g {2.0, -1.0, 0.5, -1.0, 2.0};
  if (!(t < 0.8)) {
    return 2.0;
  }
  const auto k = static_cast<std::size_t>(std::max(0.0, t) / 0.2);
  const double tau = (t - (0.2 * static_cast<double>(k))) / 0.2;
  const double w = 0.5 * (1.0 - std::cos(std::numbers::pi * tau));
  return g.at(k) + ((g.at(k + 1) - g.at(k)) * w);
}

}  // namespace

TEST_CASE("relay: pickup, intentional delay and breaker time")  // NOLINT
{
  Rig rig;
  rig.add("trips", rig.stage(0.5, 0.1));
  rig.run(1.5);
  const double t_pu = 1.0 / 6.0;
  CHECK(rig.time_of("trips", "pickup") == doctest::Approx(t_pu).epsilon(1e-6));
  // the delay timer is linear in t: located to the root tolerance
  CHECK(std::abs(rig.time_of("trips", "trip")
                 - (rig.time_of("trips", "pickup") + 0.5))
        < 1e-9);
  CHECK(std::abs(rig.time_of("trips", "operate")
                 - (rig.time_of("trips", "trip") + 0.1))
        < 1e-9);
  CHECK(rig.time_of("trips", "reset") < 0.0);
  CHECK(rig.problem.devices().size() == 2);
}

TEST_CASE(
    "relay: a signal that returns before the delay does not trip")  // NOLINT
{
  Rig rig;
  rig.add("rides", rig.stage(0.7, 0.0));
  rig.run(1.5);
  CHECK(rig.time_of("rides", "pickup")
        == doctest::Approx(1.0 / 6.0).epsilon(1e-6));
  CHECK(rig.time_of("rides", "reset")
        == doctest::Approx(5.0 / 6.0).epsilon(1e-6));
  CHECK(rig.time_of("rides", "trip") < 0.0);
  CHECK(rig.time_of("rides", "operate") < 0.0);
}

TEST_CASE(
    "relay: zero delay and zero breaker time act at the crossing")  // NOLINT
{
  Rig rig;
  rig.add("instant", rig.stage(0.0, 0.0));
  rig.run(1.0);
  const double t = rig.time_of("instant", "pickup");
  CHECK(t == doctest::Approx(1.0 / 6.0).epsilon(1e-6));
  CHECK(rig.time_of("instant", "trip") == t);
  CHECK(rig.time_of("instant", "operate") == t);
}

TEST_CASE("relay: a picked-up stage resets at its dropout value")  // NOLINT
{
  // s = 1 - 0.4 sin(pi t): below 0.8 on (1/6, 5/6); with a 0.1
  // differential the stage resets only when s is back above 0.9
  Rig rig;
  rig.add("hyst", rig.stage(0.9, 0.0, 0.1));
  rig.add("plain", rig.stage(0.9, 0.0));
  rig.run(1.5);
  const double t_reset = 1.0 - (std::asin(0.25) / std::numbers::pi);
  CHECK(rig.time_of("hyst", "pickup")
        == doctest::Approx(1.0 / 6.0).epsilon(1e-6));
  CHECK(rig.time_of("hyst", "reset") == doctest::Approx(t_reset).epsilon(1e-6));
  CHECK(rig.time_of("plain", "reset")
        == doctest::Approx(5.0 / 6.0).epsilon(1e-6));
  // neither delay runs out (pickup + 0.9 s > the reset)
  CHECK(rig.time_of("hyst", "trip") < 0.0);
  CHECK(rig.time_of("plain", "trip") < 0.0);
}

TEST_CASE(
    "relay: a signal back between threshold and dropout keeps the stage "
    "picked up")  // NOLINT
{
  // the dropout value 1.1 is never reached: the 0.9 s delay runs out
  // although s is back above the 0.8 threshold from 5/6 s on
  Rig rig;
  rig.add("held", rig.stage(0.9, 0.0, 0.3));
  rig.run(1.5);
  const double t_pu = rig.time_of("held", "pickup");
  CHECK(t_pu == doctest::Approx(1.0 / 6.0).epsilon(1e-6));
  CHECK(rig.time_of("held", "reset") < 0.0);
  CHECK(std::abs(rig.time_of("held", "trip") - (t_pu + 0.9)) < 1e-9);
}

TEST_CASE("relay: an operated stage stops watching its conditions")  // NOLINT
{
  // operates at the crossing (1/6 s); the return above 0.8 at 5/6 s is
  // no longer a root (a done stage has constant root functions)
  Rig rig;
  rig.add("once", rig.stage(0.0, 0.0));
  rig.run(1.5);
  CHECK(rig.time_of("once", "operate")
        == doctest::Approx(1.0 / 6.0).epsilon(1e-6));
  CHECK(rig.roots == 1);

  // relay_watch_operated: the return is a root again, same operation
  Rig old;
  auto st = old.stage(0.0, 0.0);
  st.watch_operated = true;
  old.add("once", std::move(st));
  old.run(1.5);
  CHECK(old.time_of("once", "operate")
        == doctest::Approx(1.0 / 6.0).epsilon(1e-6));
  CHECK(old.roots == 2);
  CHECK(old.topo->events().size() == rig.topo->events().size());
}

TEST_CASE("relay: two stages of one device run independently")  // NOLINT
{
  Rig rig;
  std::vector<RelayStage> st;
  st.push_back(rig.stage(0.5, 0.0));
  st.push_back(rig.stage(0.7, 0.0));
  st.back().number = 2;
  st.back().conditions.front().threshold = 0.7;  // s < 0.7: (0.25, 0.75)
  rig.problem.add_device(std::make_unique<RelayDae>(
      "test_relay", "two", std::move(st), *rig.topo));
  rig.run(1.5);
  int trips = 0;
  int resets = 0;
  for (const auto& e : rig.topo->events()) {
    trips += e.action == "trip" ? 1 : 0;
    resets += (e.action == "reset" && e.stage == 2) ? 1 : 0;
  }
  CHECK(trips == 1);  // stage 1 only: stage 2 holds 0.5 s < 0.7 s
  CHECK(resets == 1);
}

TEST_CASE("relay: equal thresholds on one signal cross together")  // NOLINT
{
  // two relays watching the same signal with the same threshold have
  // identical root functions: both crossings are reported at the same
  // instant, so both pick up and both reset (s < 0.8 for 2/3 s < 0.7 s)
  Rig rig;
  rig.add("a", rig.stage(0.7, 0.0));
  rig.add("b", rig.stage(0.7, 0.0));
  rig.run(1.5);
  for (const auto* dev : {"a", "b"}) {
    CAPTURE(dev);
    CHECK(rig.time_of(dev, "pickup") == doctest::Approx(1.0 / 6.0));
    CHECK(rig.time_of(dev, "reset") == doctest::Approx(5.0 / 6.0));
    CHECK(rig.time_of(dev, "trip") < 0.0);
  }
}

TEST_CASE("relay: inverse time integrates 1/T(M)")  // NOLINT
{
  // under-voltage style: M = 0.8/s, T = tms·k/(M − 1); with tms = 0.05
  // the integral reaches 1 before the signal returns
  Rig rig;
  auto st = rig.stage(0.0, 0.0);
  st.inverse = true;
  st.tms = 0.05;
  rig.add("inverse", std::move(st));
  rig.run(1.5);
  const double t_pu = rig.time_of("inverse", "pickup");
  const double t_tr = rig.time_of("inverse", "trip");
  REQUIRE(t_pu > 0.0);
  REQUIRE(t_tr > t_pu);
  // reference: ∫_{1/6}^{t} (0.8/u(τ) − 1)/0.05 dτ = 1 by quadrature
  double acc = 0.0;
  double tt = 1.0 / 6.0;
  constexpr double h = 1e-6;
  while (acc < 1.0 && tt < 1.0) {
    const double m0 = 0.8 / Signal::dip(tt);
    const double m1 = 0.8 / Signal::dip(tt + h);
    acc += 0.5 * h * ((m0 - 1.0) + (m1 - 1.0)) / 0.05;
    tt += h;
  }
  CHECK(t_tr == doctest::Approx(tt).epsilon(1e-4));
}

// A real reverse crossing shortly after the pickup is never masked by
// the root re-arm band: a meter that dips below the threshold for
// ~0.33 ms (a Gaussian notch of 0.02 below 0.81, threshold 0.8) picks
// the stage up and resets it, with and without the band.
TEST_CASE("relay: a reset 0.33 ms after the pickup still fires")  // NOLINT
{
  const auto notch = [](double t)
  {
    const double x = (t - 0.1005) / 2e-4;
    return 0.81 - (0.02 * std::exp(-x * x));
  };
  // crossings of 0.8 at 0.1005 ± 2e-4·sqrt(ln 2)
  const double half = 2e-4 * std::sqrt(std::numbers::ln2);
  for (const double band : {1e-7, 0.0}) {
    CAPTURE(band);
    Rig rig(notch);
    rig.h_max = 1e-4;
    rig.root_rearm_tol = band;
    rig.add("notch", rig.stage(0.01, 0.0));
    rig.run(0.2);
    CHECK(rig.time_of("notch", "pickup")
          == doctest::Approx(0.1005 - half).epsilon(1e-6));
    CHECK(rig.time_of("notch", "reset")
          == doctest::Approx(0.1005 + half).epsilon(1e-6));
    CHECK(rig.time_of("notch", "trip") < 0.0);
    CHECK(rig.roots == 2);
  }
}

// Pickup / reset hysteresis of every threshold relay type, with its
// default band (models/protection_dae.hpp: frequency 0.02 Hz, RoCoF
// 0.10 Hz/s, voltage reset ratios 1.05 / 0.95).  The measure follows
// rb_band_path: s = threshold + σ·d·g(t), σ = +1 for an "under" stage
// (operates below), −1 for an "over" one, so g < 0 is the operate side
// and g = 1 the dropout value.  With the band: one pickup (g crosses 0
// down) and one reset (g crosses 1 up, at 0.6 + 0.2·τa); the excursion
// to g = 0.5 (back past the threshold, inside the band) does not reset.
// With dropout 0 (the behaviour before the band): reset at every
// return across the threshold, two pickups and two resets.
// τa = acos(−1/3)/π (blend weight 2/3), τb = acos(1/3)/π (weight 1/3).
TEST_CASE("relay: reset band of each relay type")  // NOLINT
{
  struct Type
  {
    const char* name;
    double threshold;
    bool below;
    double band;
  };
  const std::array types {
      Type {
          .name = "UF [Hz]",
          .threshold = 59.3,
          .below = true,
          .band = k_relay_f_dropout_hz,
      },
      Type {
          .name = "OF [Hz]",
          .threshold = 61.5,
          .below = false,
          .band = k_relay_f_dropout_hz,
      },
      Type {
          .name = "UV [p.u.]",
          .threshold = 0.8,
          .below = true,
          .band = voltage_dropout(k_relay_uv_reset_ratio, 0.8),
      },
      Type {
          .name = "OV [p.u.]",
          .threshold = 1.1,
          .below = false,
          .band = voltage_dropout(k_relay_ov_reset_ratio, 1.1),
      },
      Type {
          .name = "RoCoF falling [Hz/s]",
          .threshold = -0.6,
          .below = true,
          .band = k_relay_rocof_dropout_hz_s,
      },
      Type {
          .name = "RoCoF rising [Hz/s]",
          .threshold = 0.6,
          .below = false,
          .band = k_relay_rocof_dropout_hz_s,
      },
  };

  const double ta = std::acos(-1.0 / 3.0) / std::numbers::pi;
  const double tb = std::acos(1.0 / 3.0) / std::numbers::pi;
  for (const auto& ty : types) {
    CAPTURE(ty.name);
    REQUIRE(ty.band > 0.0);
    const double sigma = ty.below ? 1.0 : -1.0;
    const double th = ty.threshold;
    const double d = ty.band;
    Rig rig([th, sigma, d](double t)
            { return th + (sigma * d * rb_band_path(t)); });
    rig.add("band", rig.stage_at(th, ty.below, d, 5.0));
    rig.add("zero", rig.stage_at(th, ty.below, 0.0, 5.0));
    rig.run(1.0);

    const auto bp = rig.times_of("band", "pickup");
    const auto br = rig.times_of("band", "reset");
    REQUIRE(bp.size() == 1);
    REQUIRE(br.size() == 1);
    CHECK(bp[0] == doctest::Approx(0.2 * ta).epsilon(1e-6));
    CHECK(br[0] == doctest::Approx(0.6 + (0.2 * ta)).epsilon(1e-6));

    const auto zp = rig.times_of("zero", "pickup");
    const auto zr = rig.times_of("zero", "reset");
    REQUIRE(zp.size() == 2);
    REQUIRE(zr.size() == 2);
    CHECK(zp[0] == doctest::Approx(0.2 * ta).epsilon(1e-6));
    CHECK(zr[0] == doctest::Approx(0.2 + (0.2 * ta)).epsilon(1e-6));
    CHECK(zp[1] == doctest::Approx(0.4 + (0.2 * tb)).epsilon(1e-6));
    CHECK(zr[1] == doctest::Approx(0.6 + (0.2 * tb)).epsilon(1e-6));
    // nothing trips (5 s delay)
    CHECK(rig.time_of("band", "trip") < 0.0);
    CHECK(rig.time_of("zero", "trip") < 0.0);
  }
}

// The band holds a definite-time timer: picked up at 0.2·τa, the stage
// trips after its 0.5 s delay although the measure went back past the
// threshold (g = 0.5) on the way; with dropout 0 the same excursion
// resets the timer and the 0.5 s never run out.
TEST_CASE("relay: the band keeps a definite-time timer running")  // NOLINT
{
  const double th = 59.3;
  const double d = k_relay_f_dropout_hz;
  Rig rig([th, d](double t) { return th + (d * rb_band_path(t)); });
  rig.add("band", rig.stage_at(th, /*below=*/true, d, 0.5));
  rig.add("zero", rig.stage_at(th, /*below=*/true, 0.0, 0.5));
  rig.run(1.0);
  const double ta = std::acos(-1.0 / 3.0) / std::numbers::pi;
  const double t_pu = rig.time_of("band", "pickup");
  CHECK(t_pu == doctest::Approx(0.2 * ta).epsilon(1e-6));
  CHECK(std::abs(rig.time_of("band", "trip") - (t_pu + 0.5)) < 1e-9);
  CHECK(rig.time_of("zero", "trip") < 0.0);
}
