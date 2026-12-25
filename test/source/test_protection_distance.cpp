// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * Impedance protections (models/protection_dae.hpp), unit tier:
 *
 *  - the zone characteristics (mho with offset, quadrilateral, blinders,
 *    reverse) against points on, inside and outside their boundaries;
 *  - a distance zone on a prescribed impedance path Z(t): pickup at the
 *    analytic crossing, trip after the zone time;
 *  - power-swing blocking: a slow path (Δt between the blinders >
 *    t_psb) is a swing and blocks the zone; a fast one is a fault and
 *    the zone trips; the unblock timer;
 *  - out-of-step: trip on the way in (inner entry of a detected swing)
 *    and on the way out (exit on the far side), and no trip for a
 *    stable swing that returns;
 *  - teleprotection: POTT and zone acceleration with the channel time,
 *    and no trip when the remote permissive drops first.
 *
 * Paths are linear in t, so every crossing time is analytic; the
 * condition roots are located on the BDF interpolant (checked to 1e-6
 * s), the timers exactly (1e-9 s).
 */
#include <cmath>
#include <complex>
#include <format>
#include <functional>
#include <memory>
#include <numbers>
#include <string>
#include <string_view>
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

constexpr double k_deg = std::numbers::pi / 180.0;

using Path = std::function<Complex(double)>;

/// Algebraic impedance paths Z_k(t) = zr_k + j·zi_k (prescribed).
class Paths final : public DaeDevice
{
public:
  explicit Paths(std::vector<Path> p)
      : m_p_(std::move(p))
  {
  }
  [[nodiscard]] std::string_view model() const noexcept override
  {
    return "paths";
  }
  [[nodiscard]] const std::string& name() const noexcept override
  {
    return m_name_;
  }
  void declare(DaeProblem& problem) override
  {
    for (std::size_t k = 0; k < m_p_.size(); ++k) {
      m_r_.push_back(
          problem.add_var(std::format("zr{}", k), VarKind::algebraic, 0.0));
      m_i_.push_back(
          problem.add_var(std::format("zi{}", k), VarKind::algebraic, 0.0));
    }
    m_c_ = problem.add_var("clock", VarKind::differential, 1.0);
  }
  void residual(double t,
                std::span<const double> z,
                std::span<double> phi) const override
  {
    for (std::size_t k = 0; k < m_p_.size(); ++k) {
      const Complex v = m_p_[k](t);
      row(phi, eq_of(m_r_[k])) += at(z, m_r_[k]) - v.real();
      row(phi, eq_of(m_i_[k])) += at(z, m_i_[k]) - v.imag();
    }
    row(phi, eq_of(m_c_)) += -1.0;
  }
  void jacobian(double /*t*/,
                std::span<const double> /*z*/,
                JacobianSink& jac) const override
  {
    for (std::size_t k = 0; k < m_p_.size(); ++k) {
      jac.add_unsymmetric(eq_of(m_r_[k]), m_r_[k], 1.0);
      jac.add_unsymmetric(eq_of(m_i_[k]), m_i_[k], 1.0);
    }
  }
  [[nodiscard]] std::expected<void, std::string> initialize(
      std::span<double> z) override
  {
    for (std::size_t k = 0; k < m_p_.size(); ++k) {
      at(z, m_r_[k]) = m_p_[k](0.0).real();
      at(z, m_i_[k]) = m_p_[k](0.0).imag();
    }
    return {};
  }
  [[nodiscard]] ApparentImpedance zapp(std::size_t k) const
  {
    return ApparentImpedance {
        .kind = ApparentImpedance::Kind::vars,
        .zr = m_r_[k],
        .zi = m_i_[k],
        .label = std::format("path{}", k),
    };
  }

private:
  std::string m_name_ {"paths"};
  std::vector<Path> m_p_;
  std::vector<VarIdx> m_r_ {};
  std::vector<VarIdx> m_i_ {};
  VarIdx m_c_ {};
};

/// A mho zone at angle 90 deg (circle through 0 and j·reach).
ImpedanceRegion mho90(double reach)
{
  return ImpedanceRegion {
      .shape = ImpedanceRegion::Shape::mho,
      .angle = 90.0 * k_deg,
      .reach = reach,
  };
}

/// Vertical blinders (angle 90 deg) at R = ±rb.
ImpedanceRegion blinders(double rb)
{
  return ImpedanceRegion {
      .shape = ImpedanceRegion::Shape::blinders,
      .angle = 90.0 * k_deg,
      .r_blind = rb,
  };
}

struct Rig
{
  DaeContext ctx {};
  std::unique_ptr<NetworkDae> net {};
  DaeProblem problem {};
  std::unique_ptr<TopologyManager> topo {};
  Paths* paths {nullptr};

  explicit Rig(std::vector<Path> p)
  {
    net = std::make_unique<NetworkDae>(
        ctx, std::vector<NetBranch> {}, std::vector<Complex> {});
    topo = std::make_unique<TopologyManager>(problem, *net, ctx, 0);
    auto d = std::make_unique<Paths>(std::move(p));
    paths = d.get();
    problem.add_device(std::move(d));
  }

  PowerSwingDae* swing(PowerSwingDae::Data d)
  {
    auto dev = std::make_unique<PowerSwingDae>(std::move(d), *topo);
    auto* p = dev.get();
    problem.add_device(std::move(dev));
    return p;
  }

  /// A zone on path k (region reg), blocked by `psb` when given.
  RelayDae* zone(std::string name,
                 std::size_t k,
                 ImpedanceRegion reg,
                 double delay,
                 const PowerSwingDae* psb = nullptr)
  {
    RelayStage s {.delay = delay};
    s.conditions.push_back(Condition {
        .measure =
            Measure {
                .kind = Measure::Kind::impedance,
                .zapp = paths->zapp(k),
                .region = reg,
                .label = "Z in zone",
            },
        .threshold = 0.0,
        .below = true,
    });
    if (psb != nullptr) {
      s.conditions.push_back(Condition {
          .measure =
              Measure {
                  .kind = Measure::Kind::flag,
                  .flag = psb->blocking_flag(),
                  .label = "psb",
              },
          .threshold = 0.5,
          .below = true,
      });
    }
    std::vector<RelayStage> v;
    v.push_back(std::move(s));
    auto dev = std::make_unique<RelayDae>(
        "distance_relay", std::move(name), std::move(v), *topo);
    auto* p = dev.get();
    problem.add_device(std::move(dev));
    return p;
  }

  void tele(TeleprotectionDae::Data d)
  {
    problem.add_device(
        std::make_unique<TeleprotectionDae>(std::move(d), *topo));
  }

  /// The driver loop of Simulation::run, reduced (as test_protection_relays).
  void run(double t_end)
  {
    auto fin = problem.finalize({}, {});
    REQUIRE_MESSAGE(fin.has_value(), gtopt::stab::test::error_of(fin));
    DaeOptions o;
    o.rtol = 1e-9;
    o.atol = 1e-11;
    o.h_max = 0.01;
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
        const auto zm = solver->state_mut();
        (void)problem.on_root(r->root_index.value(), t, zm);
        for (const RootIdx k : r->also_roots) {
          (void)problem.on_root(k, t, zm);
        }
        z.assign(zm.begin(), zm.end());
        restart(t);
      }
    }
  }

  [[nodiscard]] double time_of(std::string_view device,
                               std::string_view action,
                               int nth = 1) const
  {
    int seen = 0;
    for (const auto& e : topo->events()) {
      if (e.device == device && e.action == action && ++seen == nth) {
        return e.t;
      }
    }
    return -1.0;
  }
};

/// Z moving along the R axis at X = x0 from r0 at speed v [p.u./s]
/// (v < 0: to the left).
Path along_r(double r0, double v, double x0 = 0.0)
{
  return [=](double t) { return Complex {r0 + (v * t), x0}; };
}

}  // namespace

TEST_CASE("impedance regions: mho, quadrilateral, blinders")  // NOLINT
{
  SUBCASE("mho through the origin and reach at 75 deg")
  {
    const ImpedanceRegion m {
        .shape = ImpedanceRegion::Shape::mho,
        .angle = 75.0 * k_deg,
        .reach = 2.0,
    };
    const Complex c = std::polar(1.0, 75.0 * k_deg);
    CHECK(m.g(c) == doctest::Approx(-1.0));  // centre: −radius / radius
    CHECK(m.g(2.0 * c) == doctest::Approx(0.0).epsilon(1e-12));  // reach
    CHECK(std::abs(m.g(Complex {0.0, 0.0})) < 1e-12);  // through 0
    CHECK(m.g(2.1 * c) > 0.0);
    CHECK(m.g(1.9 * c) < 0.0);
    // a point on the circle off the diameter: c + r·e^{jθ}
    CHECK(std::abs(m.g(c + std::polar(1.0, 0.3))) < 1e-12);
    // behind the relay: outside (directional)
    CHECK(m.g(-0.1 * c) > 0.0);
  }
  SUBCASE("offset mho reaches behind the relay; reverse flips it")
  {
    ImpedanceRegion m {
        .shape = ImpedanceRegion::Shape::mho,
        .angle = 90.0 * k_deg,
        .reach = 1.0,
        .offset = 0.25,
    };
    CHECK(std::abs(m.g(Complex {0.0, -0.25})) < 1e-12);
    CHECK(m.g(Complex {0.0, -0.2}) < 0.0);
    CHECK(m.g(Complex {0.0, 0.0}) < 0.0);
    m.reverse = true;  // the region of −Z
    CHECK(m.g(Complex {0.0, -0.9}) < 0.0);
    CHECK(m.g(Complex {0.0, 0.9}) > 0.0);
  }
  SUBCASE("quadrilateral: reactance line, blinders, directional line")
  {
    const ImpedanceRegion q {
        .shape = ImpedanceRegion::Shape::quadrilateral,
        .angle = 90.0 * k_deg,  // vertical blinders: lateral = R
        .x_reach = 1.0,
        .r_right = 0.5,
        .r_left = 0.3,
        .dir = 15.0 * k_deg,
    };
    CHECK(q.g(Complex {0.1, 0.5}) < 0.0);
    CHECK(std::abs(q.g(Complex {0.1, 1.0})) < 1e-12);  // on X = x_reach
    CHECK(q.g(Complex {0.1, 1.01}) > 0.0);
    CHECK(std::abs(q.g(Complex {0.5, 0.5})) < 1e-12);  // right blinder
    CHECK(q.g(Complex {0.51, 0.5}) > 0.0);
    CHECK(std::abs(q.g(Complex {-0.3, 0.5})) < 1e-12);  // left blinder
    CHECK(q.g(Complex {-0.31, 0.5}) > 0.0);
    // directional line at −15 deg: (0.4, −0.4·tan15) is on it
    const double xd = -0.4 * std::tan(15.0 * k_deg);
    CHECK(std::abs(q.g(Complex {0.4, xd})) < 1e-12);
    CHECK(q.g(Complex {0.4, xd - 0.01}) > 0.0);
    CHECK(q.g(Complex {0.4, xd + 0.01}) < 0.0);
  }
  SUBCASE("blinders tilted with the line angle; reactance limits")
  {
    ImpedanceRegion b {
        .shape = ImpedanceRegion::Shape::blinders,
        .angle = 80.0 * k_deg,
        .r_blind = 1.0,
    };
    // the blinder crosses the R axis at ±r_blind
    CHECK(std::abs(b.g(Complex {1.0, 0.0})) < 1e-12);
    CHECK(std::abs(b.g(Complex {-1.0, 0.0})) < 1e-12);
    // and runs parallel to the line: (1, 0) + s·e^{j80°}
    CHECK(std::abs(b.g(Complex {1.0, 0.0} + std::polar(3.0, 80.0 * k_deg)))
          < 1e-12);
    CHECK(b.lateral(Complex {2.0, 0.0}) > 0.0);  // right side
    CHECK(b.lateral(Complex {-2.0, 0.0}) < 0.0);
    b.x_limit = 2.0;
    CHECK(b.g(Complex {0.0, 1.9}) < 0.0);
    CHECK(b.g(Complex {0.0, 2.1}) > 0.0);
  }
}

TEST_CASE("distance zone: pickup at the crossing, trip after the zone time")
// NOLINT
{
  // Z = j(2 − t): enters the 90° mho of reach 1 at t = 1
  Rig rig({[](double t) { return Complex {0.0, 2.0 - t}; }});
  rig.zone("z2", 0, mho90(1.0), 0.3);
  rig.run(2.0);
  CHECK(rig.time_of("z2", "pickup") == doctest::Approx(1.0).epsilon(1e-6));
  CHECK(
      std::abs(rig.time_of("z2", "trip") - (rig.time_of("z2", "pickup") + 0.3))
      < 1e-9);
  CHECK(rig.time_of("z2", "operate") >= 0.0);
}

TEST_CASE(
    "power-swing blocking: slow path is a swing, fast path a fault")  // NOLINT
{
  // blinders at R = ±2 (outer) and ±1 (inner); zone: mho 90° of reach 2
  // shifted to the path X = 0.5 (Z inside the zone while |R| < ~0.87)
  const auto data = [](std::string n, const ApparentImpedance& za)
  {
    return PowerSwingDae::Data {
        .name = std::move(n),
        .zapp = za,
        .outer = blinders(2.0),
        .inner = blinders(1.0),
        .t_psb = 0.05,
    };
  };
  SUBCASE("slow: Δt = 0.5 s > t_psb, the zone is blocked")
  {
    // R from 3 at −2 p.u./s: outer at 0.5 s, inner at 1.0 s
    Rig rig({along_r(3.0, -2.0, 0.5)});
    auto* psb = rig.swing(data("psb", rig.paths->zapp(0)));
    rig.zone("z1", 0, mho90(2.0), 0.0, psb);
    rig.run(1.4);
    CHECK(rig.time_of("psb", "swing") == doctest::Approx(0.55).epsilon(1e-6));
    CHECK(rig.time_of("psb", "block") == doctest::Approx(0.55).epsilon(1e-6));
    CHECK(rig.time_of("psb", "inner") == doctest::Approx(1.0).epsilon(1e-6));
    CHECK(rig.time_of("psb", "fault") < 0.0);
    CHECK(rig.time_of("z1", "trip") < 0.0);  // blocked
    CHECK(psb->blocking());
    CHECK(psb->swings() == 1);
  }
  SUBCASE("fast: Δt = 0.02 s < t_psb, the zone trips")
  {
    // R from 3 at −50 p.u./s: outer at 0.02 s, inner at 0.04 s
    Rig rig({along_r(3.0, -50.0, 0.5)});
    auto* psb = rig.swing(data("psb", rig.paths->zapp(0)));
    rig.zone("z1", 0, mho90(2.0), 0.0, psb);
    rig.run(0.1);
    CHECK(rig.time_of("psb", "fault") == doctest::Approx(0.04).epsilon(1e-6));
    CHECK(rig.time_of("psb", "swing") < 0.0);
    CHECK(rig.time_of("z1", "trip") > 0.0);
    CHECK_FALSE(psb->blocking());
  }
  SUBCASE("a jump inside the inner region at an event is a fault")
  {
    // load at R = 3; a fault event moves Z to 0.1 + 0.5j across the
    // restart (no root is seen): update_modes takes it from outside
    // straight to the fault phase, no swing is timed
    Rig rig({along_r(3.0, 0.0, 0.5)});
    auto* psb = rig.swing(data("psb", rig.paths->zapp(0)));
    rig.run(0.1);
    REQUIRE(psb->phase() == PowerSwingDae::Phase::outside);
    std::vector<double> z(static_cast<std::size_t>(rig.problem.size()), 0.0);
    const auto za = rig.paths->zapp(0);
    at(std::span<double> {z}, za.zr) = 0.1;
    at(std::span<double> {z}, za.zi) = 0.5;
    (void)psb->update_modes(0.1, z);
    CHECK(psb->phase() == PowerSwingDae::Phase::fault);
    CHECK(rig.time_of("psb", "fault") == doctest::Approx(0.1));
    CHECK_FALSE(psb->blocking());
    // back between the blinders (fault cleared): timed as a new swing
    at(std::span<double> {z}, za.zr) = 1.5;
    (void)psb->update_modes(0.2, z);
    CHECK(psb->phase() == PowerSwingDae::Phase::band);
    CHECK(psb->swings() == 0);
  }
  SUBCASE("unblock timer")
  {
    Rig rig({along_r(3.0, -2.0, 0.5)});
    auto d = data("psb", rig.paths->zapp(0));
    d.t_unblock = 0.3;
    auto* psb = rig.swing(std::move(d));
    rig.zone("z1", 0, mho90(2.0), 0.0, psb);
    rig.run(1.4);
    CHECK(rig.time_of("psb", "unblock") == doctest::Approx(0.85).epsilon(1e-6));
    CHECK_FALSE(psb->blocking());
    // the zone, free again from 0.85 s, picks up when Z enters it
    // (R = √0.75 on X = 0.5)
    CHECK(rig.time_of("z1", "pickup")
          == doctest::Approx((3.0 - std::sqrt(0.75)) / 2.0).epsilon(1e-6));
  }
}

TEST_CASE("out-of-step: way in, way out, stable swing")  // NOLINT
{
  const auto data = [](const ApparentImpedance& za, PowerSwingDae::Oos oos)
  {
    return PowerSwingDae::Data {
        .name = "oos",
        .zapp = za,
        .outer = blinders(2.0),
        .inner = blinders(1.0),
        .t_psb = 0.05,
        .oos = oos,
        .breaker_time = 0.04,
    };
  };
  SUBCASE("way out: the slip completes on the far side")
  {
    // R from 3 to −3 at −2 p.u./s: outer exit on the left at 2.5 s
    Rig rig({along_r(3.0, -2.0, 0.5)});
    auto* p = rig.swing(data(rig.paths->zapp(0), PowerSwingDae::Oos::way_out));
    rig.run(3.2);
    CHECK(rig.time_of("oos", "slip") == doctest::Approx(2.5).epsilon(1e-6));
    CHECK(rig.time_of("oos", "trip") == doctest::Approx(2.5).epsilon(1e-6));
    CHECK(std::abs(rig.time_of("oos", "operate")
                   - (rig.time_of("oos", "trip") + 0.04))
          < 1e-9);
    CHECK(p->slips() == 1);
    CHECK_FALSE(p->blocking());  // released at the exit
    CHECK(rig.time_of("oos", "unblock") == doctest::Approx(2.5).epsilon(1e-6));
  }
  SUBCASE("way in: trip when the detected swing enters the inner region")
  {
    Rig rig({along_r(3.0, -2.0, 0.5)});
    (void)rig.swing(data(rig.paths->zapp(0), PowerSwingDae::Oos::way_in));
    rig.run(3.2);
    CHECK(rig.time_of("oos", "trip") == doctest::Approx(1.0).epsilon(1e-6));
    CHECK(rig.time_of("oos", "slip") == doctest::Approx(2.5).epsilon(1e-6));
  }
  SUBCASE("stable swing: back out on the entry side, no trip")
  {
    // R = 3 − 4t + 2t² ... use a V: in at −2 p.u./s, turn at R = 0.5
    Rig rig({[](double t)
             {
               const double r =
                   t < 1.25 ? 3.0 - (2.0 * t) : 0.5 + (2.0 * (t - 1.25));
               return Complex {r, 0.5};
             }});
    auto* p = rig.swing(data(rig.paths->zapp(0), PowerSwingDae::Oos::way_out));
    rig.run(3.0);
    CHECK(p->swings() == 1);
    CHECK(p->slips() == 0);
    CHECK(rig.time_of("oos", "trip") < 0.0);
    // out of the outer region at 1.25 + 0.75 = 2.0 s: unblocked
    CHECK(rig.time_of("oos", "unblock") == doctest::Approx(2.0).epsilon(1e-6));
  }
  SUBCASE("two slips: one trip, two slips counted")
  {
    // R = 3 cos 2t: right to left (exit at acos(−2/3)/2 = 1.15 s), then
    // left to right (exit at (2π − acos(2/3))/2 = 2.72 s)
    Rig rig({[](double t) { return Complex {3.0 * std::cos(2.0 * t), 0.5}; }});
    auto* p = rig.swing(data(rig.paths->zapp(0), PowerSwingDae::Oos::way_out));
    rig.run(3.2);
    CHECK(rig.time_of("oos", "slip", 1)
          == doctest::Approx(std::acos(-2.0 / 3.0) / 2.0).epsilon(1e-6));
    CHECK(rig.time_of("oos", "slip", 2)
          == doctest::Approx(((2.0 * std::numbers::pi) - std::acos(2.0 / 3.0))
                             / 2.0)
                 .epsilon(1e-6));
    CHECK(p->slips() == 2);
    CHECK(rig.time_of("oos", "trip", 2) < 0.0);
  }
}

TEST_CASE("power swing: asymmetric rectangles and concentric mho")  // NOLINT
{
  SUBCASE("rectangle with its own bottom reactance limit (PSRC D6 App. B)")
  {
    // inner rectangle of PSRC D6 App. B: |R| < 0.02, -0.02 < X < 0.017
    ImpedanceRegion r = blinders(0.02);
    r.x_limit = 0.017;
    r.x_bottom = -0.02;
    CHECK(r.g(Complex {0.0, 0.0}) < 0.0);
    CHECK(r.g(Complex {0.0, 0.0169}) < 0.0);
    CHECK(r.g(Complex {0.0, 0.0171}) > 0.0);
    CHECK(r.g(Complex {0.0, -0.0199}) < 0.0);
    CHECK(r.g(Complex {0.0, -0.0201}) > 0.0);
    // the bottom edge itself is the boundary (g = 0), the top too
    CHECK(std::abs(r.g(Complex {0.0, -0.02})) < 1e-12);
    CHECK(std::abs(r.g(Complex {0.01, 0.017})) < 1e-12);
    // without x_bottom the limits stay symmetric (|X| < x_limit)
    r.x_bottom.reset();
    CHECK(r.g(Complex {0.0, -0.0169}) < 0.0);
    CHECK(r.g(Complex {0.0, -0.0171}) > 0.0);
  }
  SUBCASE("swing below the R axis: the bottom limits decide the band")
  {
    // Z = (0.1 − 0.1 t) − 0.03 j: inside the outer rectangle (bottom
    // −0.04) from R = 0.05 (t = 0.5 s), never inside the inner one
    // (bottom −0.02): a swing, blocked, no OOS trip
    Rig rig({[](double t) { return Complex {0.1 - (0.1 * t), -0.03}; }});
    ImpedanceRegion outer = blinders(0.05);
    outer.x_limit = 0.025;
    outer.x_bottom = -0.04;
    ImpedanceRegion inner = blinders(0.02);
    inner.x_limit = 0.017;
    inner.x_bottom = -0.02;
    auto* p = rig.swing(PowerSwingDae::Data {
        .name = "psb",
        .zapp = rig.paths->zapp(0),
        .outer = outer,
        .inner = inner,
        .t_psb = 2.0 / 60.0,
        .oos = PowerSwingDae::Oos::way_in,
    });
    rig.run(1.6);
    CHECK(rig.time_of("psb", "swing")
          == doctest::Approx(0.5 + (2.0 / 60.0)).epsilon(1e-6));
    CHECK(rig.time_of("psb", "inner") < 0.0);
    CHECK(rig.time_of("psb", "trip") < 0.0);
    // R = −0.05 at t = 1.5 s: out on the far side without the inner
    // region (no slip counted)
    CHECK(rig.time_of("psb", "unblock") == doctest::Approx(1.5).epsilon(1e-6));
    CHECK(p->slips() == 0);
  }
  SUBCASE("concentric mho: swing between the circles, OOS on the way in")
  {
    // circles at 90 deg: outer through 0 and j·2 (centre j, radius 1),
    // inner through 0 and j·1 (centre 0.5j, radius 0.5); Z = (2 − t) +
    // 0.5j enters the outer at R = √0.75 and the inner at R = 0.5
    Rig rig({along_r(2.0, -1.0, 0.5)});
    (void)rig.swing(PowerSwingDae::Data {
        .name = "oos",
        .zapp = rig.paths->zapp(0),
        .outer = mho90(2.0),
        .inner = mho90(1.0),
        .t_psb = 0.05,
        .oos = PowerSwingDae::Oos::way_in,
    });
    rig.run(2.0);
    const double t_out = 2.0 - std::sqrt(0.75);
    CHECK(rig.time_of("oos", "swing")
          == doctest::Approx(t_out + 0.05).epsilon(1e-6));
    CHECK(rig.time_of("oos", "inner") == doctest::Approx(1.5).epsilon(1e-6));
    CHECK(rig.time_of("oos", "trip") == doctest::Approx(1.5).epsilon(1e-6));
  }
  SUBCASE("concentric mho: a fast crossing is a fault")
  {
    Rig rig({along_r(2.0, -50.0, 0.5)});
    auto* p = rig.swing(PowerSwingDae::Data {
        .name = "psb",
        .zapp = rig.paths->zapp(0),
        .outer = mho90(2.0),
        .inner = mho90(1.0),
        .t_psb = 0.05,
    });
    rig.run(0.1);
    CHECK(rig.time_of("psb", "fault") == doctest::Approx(0.03).epsilon(1e-6));
    CHECK(rig.time_of("psb", "swing") < 0.0);
    CHECK_FALSE(p->blocking());
  }
}

TEST_CASE("teleprotection: POTT and zone acceleration")  // NOLINT
{
  // local end: Z = j(2 − t) enters the zone-2 mho (reach 1.2) at 0.8 s
  // remote end: Z = j(2 − 2t) enters its mho (reach 1.2) at 0.4 s and
  // its zone 1 (reach 0.5) at 0.75 s
  const auto local = [](double t) { return Complex {0.0, 2.0 - t}; };
  const auto remote = [](double t) { return Complex {0.0, 2.0 - (2.0 * t)}; };
  SUBCASE("POTT: trip at max(local pickup, remote pickup + channel)")
  {
    Rig rig({local, remote});
    auto* z2l = rig.zone("z2_local", 0, mho90(1.2), 0.4);
    auto* z2r = rig.zone("z2_remote", 1, mho90(1.2), 0.4);
    rig.tele(TeleprotectionDae::Data {
        .name = "pott",
        .scheme = TeleprotectionDae::Scheme::pott,
        .local = z2l,
        .remote = z2r,
        .channel_time = 0.02,
        .breaker_time = 0.03,
        .stage = 2,
    });
    rig.run(1.1);
    CHECK(rig.time_of("pott", "send") == doctest::Approx(0.4).epsilon(1e-6));
    CHECK(std::abs(rig.time_of("pott", "receive")
                   - (rig.time_of("pott", "send") + 0.02))
          < 1e-9);
    // the local zone picks up later (0.8 s): it decides
    CHECK(rig.time_of("pott", "trip") == doctest::Approx(0.8).epsilon(1e-6));
    CHECK(std::abs(rig.time_of("pott", "operate")
                   - (rig.time_of("pott", "trip") + 0.03))
          < 1e-9);
    // before the local zone 2's own 0.4 s (1.2 s, after the run)
    CHECK(rig.time_of("z2_local", "trip") < 0.0);
  }
  SUBCASE("POTT: the channel decides when the local zone is first")
  {
    Rig rig({remote, local});  // swap: local enters at 0.4 s
    auto* z2l = rig.zone("z2_local", 0, mho90(1.2), 0.6);
    auto* z2r = rig.zone("z2_remote", 1, mho90(1.2), 0.4);
    rig.tele(TeleprotectionDae::Data {
        .name = "pott",
        .scheme = TeleprotectionDae::Scheme::pott,
        .local = z2l,
        .remote = z2r,
        .channel_time = 0.02,
    });
    rig.run(1.1);
    // remote pickup at 0.8 s + 0.02 s channel
    CHECK(rig.time_of("pott", "trip") == doctest::Approx(0.82).epsilon(1e-6));
  }
  SUBCASE("zone acceleration: remote zone 1 trip + channel")
  {
    Rig rig({local, remote});
    auto* z2l = rig.zone("z2_local", 0, mho90(1.2), 0.4);
    auto* z1r = rig.zone("z1_remote", 1, mho90(0.5), 0.0);
    rig.tele(TeleprotectionDae::Data {
        .name = "accel",
        .scheme = TeleprotectionDae::Scheme::acceleration,
        .local = z2l,
        .remote = z1r,
        .channel_time = 0.02,
    });
    rig.run(1.1);
    CHECK(rig.time_of("z1_remote", "trip")
          == doctest::Approx(0.75).epsilon(1e-6));
    // local zone 2 picked up at 0.8 s; the latched signal arrived at 0.77
    CHECK(rig.time_of("accel", "receive")
          == doctest::Approx(0.77).epsilon(1e-6));
    CHECK(rig.time_of("accel", "trip") == doctest::Approx(0.8).epsilon(1e-6));
  }
  SUBCASE("POTT: no trip when the remote permissive drops first")
  {
    // remote passes through its zone between 0.4 and 0.6 s and leaves
    const auto through = [](double t)
    {
      return Complex {0.0, t < 0.5 ? 2.0 - (2.0 * t) : 1.0 + (2.0 * (t - 0.5))};
    };
    Rig rig({local, through});
    auto* z2l = rig.zone("z2_local", 0, mho90(1.2), 0.4);
    auto* z2r = rig.zone("z2_remote", 1, mho90(1.2), 0.4);
    rig.tele(TeleprotectionDae::Data {
        .name = "pott",
        .scheme = TeleprotectionDae::Scheme::pott,
        .local = z2l,
        .remote = z2r,
    });
    rig.run(1.1);
    CHECK(rig.time_of("pott", "drop") == doctest::Approx(0.6).epsilon(1e-6));
    CHECK(rig.time_of("pott", "trip") < 0.0);
  }
}
