// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      test_nonwindup_entry.cpp
 * @brief     NonWindup: a bound entered at its root stays entered, and a
 *            release leaves no state beyond the bound to re-fire
 *
 * WECC 240 (SEXS 'exc', 103 duplicate crossings without the holds, 116
 * with them): the clamped efd drifts beyond EMAX by roundoff (1e-14 to
 * 7e-14), so after the release the free bound root vmax − x started
 * negative and crossed again as efd moved back in; the entry taken on
 * that inward crossing was undone by the restart's update (the drive
 * pointed inside), and the unmasked root fired once more.  Now the
 * entry needs a drive that does not point inside by more than the
 * release threshold of `update`, and the release puts x back on its
 * bound.  Unit tier: the mode machine.  Solver tier: the exc lag of a
 * SEXS, T x' = K·y(t) − x within [EMIN, EMAX] with a slowly varying
 * input and the clamped state drifting outward as the roundoff did,
 * driven by the reduced loop of Simulation::run: one hit per entry and
 * one per release at both bounds, with and without the holds; an
 * integrator grazing each bound (the drive exactly 0 there).
 */

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <expected>
#include <functional>
#include <limits>
#include <memory>
#include <numbers>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt_stability/dae_problem.hpp>
#include <gtopt_stability/dae_solver.hpp>
#include <gtopt_stability/models/control_dae.hpp>

#include "error_of.hpp"

using namespace gtopt::stab;

namespace
{

/// The input and the limited state: y = in(t) (algebraic), T x' = K·y −
/// c·x within [vmin, vmax] (c = 1: the SEXS exc lag; c = 0: an
/// integrator).  Clamped, T x' = drift outward (0: exact; > 0 emulates
/// the roundoff drift of a clamped state coupled to a network).
class NwToy final : public DaeDevice
{
public:
  struct Spec
  {
    double vmin {0.7};
    double vmax {1.3};
    double t {0.1};  ///< time constant [s]
    double k {1.0};
    double c {1.0};  ///< 1: lag, 0: integrator
    double drift {0.0};  ///< T x' when clamped, outward
    double x0 {1.0};
    std::function<double(double)> in {};
  };

  explicit NwToy(Spec s)
      : m_s_(std::move(s))
  {
    m_nw_.vmin = m_s_.vmin;
    m_nw_.vmax = m_s_.vmax;
  }
  [[nodiscard]] std::string_view model() const noexcept override
  {
    return "nw_toy";
  }
  [[nodiscard]] const std::string& name() const noexcept override
  {
    return m_name_;
  }
  void declare(DaeProblem& problem) override
  {
    m_y_ = problem.add_var("nw.y", VarKind::algebraic);
    m_x_ = problem.add_var("nw.x", VarKind::differential, m_s_.t);
  }
  void residual(double t,
                std::span<const double> z,
                std::span<double> phi) const override
  {
    row(phi, eq_of(m_y_)) += at(z, m_y_) - m_s_.in(t);
    if (m_nw_.free()) {
      row(phi, eq_of(m_x_)) -= drive(z);
    } else {
      row(phi, eq_of(m_x_)) -= static_cast<double>(m_nw_.mode) * m_s_.drift;
    }
  }
  void jacobian(double /*t*/,
                std::span<const double> /*z*/,
                JacobianSink& jac) const override
  {
    const double on = m_nw_.free() ? 1.0 : 0.0;
    jac.add_unsymmetric(eq_of(m_y_), m_y_, 1.0);
    jac.add_unsymmetric(eq_of(m_x_), m_y_, -on * m_s_.k);
    jac.add_unsymmetric(eq_of(m_x_), m_x_, on * m_s_.c);
  }
  [[nodiscard]] std::expected<void, std::string> initialize(
      std::span<double> z) override
  {
    at(z, m_y_) = m_s_.in(0.0);
    at(z, m_x_) = m_s_.x0;
    m_nw_.mode = 0;
    return {};
  }
  [[nodiscard]] int num_roots() const noexcept override { return 2; }
  void roots(double /*t*/,
             std::span<const double> z,
             std::span<double> g) const override
  {
    m_nw_.roots(at(z, m_x_), drive(z), g);
  }
  bool on_root(int k, double /*t*/, std::span<double> z) override
  {
    const double f = drive(z);
    return m_nw_.on_root(k, at(z, m_x_), f, mode_hold_tol(), roundoff_factor());
  }
  bool update_modes(double /*t*/, std::span<const double> z) override
  {
    return m_nw_.update(
        at(z, m_x_), drive(z), mode_hold_tol(), roundoff_factor());
  }
  [[nodiscard]] int root_hold_sign(int /*k*/) const override
  {
    return m_nw_.hold_sign();
  }
  [[nodiscard]] RootPolicy root_policy(int /*k*/) const override
  {
    return NonWindup::policy();
  }
  [[nodiscard]] int mode() const noexcept { return m_nw_.mode; }
  [[nodiscard]] VarIdx var_x() const noexcept { return m_x_; }
  [[nodiscard]] VarIdx var_y() const noexcept { return m_y_; }

private:
  [[nodiscard]] double drive(std::span<const double> z) const
  {
    return (m_s_.k * at(z, m_y_)) - (m_s_.c * at(z, m_x_));
  }

  std::string m_name_ {"nw"};
  Spec m_s_ {};
  NonWindup m_nw_ {};
  VarIdx m_y_ {};
  VarIdx m_x_ {};
};

struct Hit
{
  double t {0.0};
  int root {0};
  int mode_after {0};
};

struct ToyRun
{
  std::vector<Hit> hits {};
  int switches {0};  ///< mode changes over the run
  int final_mode {0};
  double x_end {0.0};
  double x_max {-1e30};  ///< over the solver returns (roots, end)
  double x_min {1e30};
};

/// The driver loop of Simulation::run, reduced; `tol`: the re-arm band
/// and the mode-hold band (Simulation::run: mode_hold ? root_rearm_tol :
/// 0), 0 = neither.
ToyRun run_toy(const NwToy::Spec& s,
               double t_end,
               double tol,
               const char* solver_name = "bdf",
               EventState event_state = EventState::consistent)
{
  DaeProblem problem;
  auto dev = std::make_unique<NwToy>(s);
  auto* toy = dev.get();
  problem.add_device(std::move(dev));
  auto fin = problem.finalize({}, {});
  REQUIRE_MESSAGE(fin.has_value(), gtopt::stab::test::error_of(fin));
  problem.set_mode_hold_tol(tol);
  DaeOptions o;
  o.rtol = 1e-8;
  o.atol = 1e-10;
  o.h_max = 0.01;
  o.root_rearm_tol = tol;
  o.event_state = event_state;
  auto solver = make_dae_solver(solver_name);
  REQUIRE(solver->setup(problem, o).has_value());
  DaeLinearSolver lu;
  REQUIRE(lu.setup(problem.pattern(), "builtin").has_value());
  const auto n = static_cast<std::size_t>(problem.size());
  std::vector<double> z(n, 0.0);
  std::vector<double> zdot(n, 0.0);
  REQUIRE(problem.initialize(z).has_value());
  // as Simulation::run: the restart after a root under consistent
  // starts from the event projector's state (ReinitOptions::accept_tol)
  const auto restart = [&](double t, bool at_root = false)
  {
    ReinitOptions ro;
    if (at_root && event_state == EventState::consistent) {
      ro.accept_tol = k_event_projection_tol;
    }
    auto r = reinit_algebraic(problem, t, z, zdot, lu, nullptr, ro);
    REQUIRE_MESSAGE(r.has_value(), gtopt::stab::test::error_of(r));
    solver->reinit(t, z, zdot);
  };
  restart(0.0);
  ToyRun out;
  const auto ix = toy->var_x().pos();
  double t = 0.0;
  while (t < t_end - 1e-12) {
    auto r = solver->advance(t_end, {});
    REQUIRE_MESSAGE(r.has_value(), gtopt::stab::test::error_of(r));
    t = r->t;
    const auto st = solver->state();
    out.x_max = std::max(out.x_max, st[ix]);
    out.x_min = std::min(out.x_min, st[ix]);
    if (r->root) {
      const int before = toy->mode();
      const auto zm = solver->state_mut();
      std::vector<RootIdx> ks {r->root_index.value()};
      ks.insert(ks.end(), r->also_roots.begin(), r->also_roots.end());
      for (const RootIdx k : ks) {  // as Simulation::run
        (void)problem.on_root(k, t, zm);
        out.hits.push_back({.t = t, .root = k.value_of(), .mode_after = 0});
      }
      z.assign(zm.begin(), zm.end());
      restart(t, /*at_root=*/true);
      out.hits.back().mode_after = toy->mode();
      out.switches += toy->mode() != before ? 1 : 0;
    }
  }
  out.final_mode = toy->mode();
  out.x_end = solver->state()[ix];
  return out;
}

/// Hits of `root`, in order.
std::vector<Hit> hits_of(const ToyRun& r, int root)
{
  std::vector<Hit> v;
  for (const auto& h : r.hits) {
    if (h.root == root) {
      v.push_back(h);
    }
  }
  return v;
}

}  // namespace

TEST_CASE("NonWindup: entry and release agree with update")  // NOLINT
{
  SUBCASE("an entry with the drive inside is refused, x back on the bound")
  {
    NonWindup lim {.vmin = 0.0, .vmax = 3.0};
    double x = 3.0 + 3e-14;  // beyond by the clamped drift, moving in
    CHECK_FALSE(lim.on_root(0, x, -1.9e-5));
    CHECK(lim.free());
    CHECK(x == 3.0);
    // moving in from inside (the far side of an inward crossing): left
    x = 3.0 - 1e-14;
    CHECK_FALSE(lim.on_root(0, x, -1.9e-5));
    CHECK(x == 3.0 - 1e-14);
    // the same at the lower bound
    x = -2e-14;
    CHECK_FALSE(lim.on_root(1, x, 4e-6));
    CHECK(lim.free());
    CHECK(x == 0.0);
  }
  SUBCASE("an entry is never undone by the restart's update")
  {
    for (const double band : {0.0, 1e-7}) {
      CAPTURE(band);
      const double tol = NonWindup::release_tol(3.0, band);
      // the floor scales with max(1, |x|): at the lower bound (x ≈ 0) it
      // is 1/3 of the upper one's when the band does not dominate
      const double tol_lo = NonWindup::release_tol(0.0, band);
      // outward, tangent (graze: f == 0), and inside within the threshold
      for (const double s : {1.0, 0.0, -0.5}) {
        const double f = s > 0.0 ? 0.2 : s * tol;
        const double f_lo = s > 0.0 ? 0.2 : s * tol_lo;
        CAPTURE(f);
        CAPTURE(f_lo);
        NonWindup up {.vmin = 0.0, .vmax = 3.0};
        double x = 3.0 + 1e-12;
        CHECK(up.on_root(0, x, f, band));
        CHECK(up.mode == 1);
        CHECK(x == 3.0);
        CHECK_FALSE(up.update(x, f, band));
        CHECK(up.mode == 1);
        NonWindup lo {.vmin = 0.0, .vmax = 3.0};
        x = -1e-12;
        CHECK(lo.on_root(1, x, -f_lo, band));
        CHECK(lo.mode == -1);
        CHECK(x == 0.0);
        CHECK_FALSE(lo.update(x, -f_lo, band));
        CHECK(lo.mode == -1);
      }
      // a refused entry is not re-taken by the update
      NonWindup up {.vmin = 0.0, .vmax = 3.0};
      double x = 3.0;
      CHECK_FALSE(up.on_root(0, x, -2.0 * tol, band));
      CHECK_FALSE(up.update(x, -2.0 * tol, band));
      CHECK(up.free());
    }
  }
  SUBCASE("the release puts a drifted state back on its bound")
  {
    NonWindup lim {.vmin = 0.0, .vmax = 3.0};
    double x = 3.0;
    REQUIRE(lim.on_root(0, x, 0.1));
    x = 3.0 + 4e-14;  // the clamped drift
    CHECK(lim.on_root(0, x, -1e-9));
    CHECK(lim.free());
    CHECK(x == 3.0);
    // the free bound root starts at 0, not below it: no inward crossing
    std::vector<double> g(2);
    lim.roots(x, -1e-9, g);
    CHECK(g[0] == 0.0);
    // a release root crossed with the drive still outward frees nothing
    REQUIRE(lim.on_root(0, x, 0.1));
    CHECK_FALSE(lim.on_root(0, x, 1e-9));
    CHECK(lim.mode == 1);
    // the lower bound
    NonWindup lo {.vmin = 0.0, .vmax = 3.0};
    x = 0.0;
    REQUIRE(lo.on_root(1, x, -0.1));
    x = -4e-14;
    CHECK(lo.on_root(1, x, 1e-9));
    CHECK(lo.free());
    CHECK(x == 0.0);
  }
  SUBCASE("the roundoff floor of the release threshold")
  {
    CHECK(NonWindup::release_tol(0.5, 0.0) > 0.0);
    CHECK(NonWindup::release_tol(0.5, 0.0) < 1e-12);
    CHECK(NonWindup::release_tol(3.0, 0.0)
          == doctest::Approx(3.0 * NonWindup::release_tol(1.0, 0.0)));
    CHECK(NonWindup::release_tol(3.0, 1e-7) == 1e-7);
    // band 0: a drive at rest by rounding keeps the bound
    NonWindup lim {.vmin = 0.0, .vmax = 3.0, .mode = 1};
    CHECK_FALSE(lim.update(3.0, -1e-15, 0.0));
    CHECK(lim.mode == 1);
    CHECK(lim.update(3.0, -1e-6, 0.0));
    CHECK(lim.free());
  }
}

TEST_CASE(
    "NonWindup: the release floor takes the c of --roundoff-factor")  // NOLINT
{
  constexpr double eps = std::numeric_limits<double>::epsilon();
  SUBCASE("one default c, never 0 when unset")
  {
    static_assert(k_default_roundoff_factor == 1e3);
    CHECK(roundoff_factor_or_default(0.0) == k_default_roundoff_factor);
    CHECK(roundoff_factor_or_default(-1.0) == k_default_roundoff_factor);
    CHECK(roundoff_factor_or_default(1e4) == 1e4);
    CHECK(DaeOptions {}.roundoff_factor == 0.0);  // unset
  }
  SUBCASE("unset: the floor of before, bit for bit (1e3)")
  {
    for (const double x : {0.0, 0.5, -1.0, 3.0, -250.0}) {
      CAPTURE(x);
      // the expression of before (constexpr k_c = 1e3)
      const double before =
          std::max(0.0, 1e3 * eps * std::max(1.0, std::abs(x)));
      CHECK(NonWindup::release_tol(x, 0.0) == before);
      CHECK(NonWindup::release_tol(x, 0.0, 0.0) == before);
      CHECK(NonWindup::release_tol(x, 0.0, k_default_roundoff_factor)
            == before);
    }
  }
  SUBCASE("set: the option's c, the band still the larger")
  {
    CHECK(NonWindup::release_tol(3.0, 0.0, 1e4) == 1e4 * eps * 3.0);
    CHECK(NonWindup::release_tol(0.5, 0.0, 1e4) == 1e4 * eps);
    CHECK(NonWindup::release_tol(3.0, 1e-7, 1e4) == 1e-7);
    // a drive inside by 1e-12 at |x| = 3: released with c = 1e3 (floor
    // 6.7e-13), kept with c = 1e4 (floor 6.7e-12)
    NonWindup a {.vmin = 0.0, .vmax = 3.0, .mode = 1};
    NonWindup b = a;
    CHECK(a.update(3.0, -1e-12, 0.0, 1e3));
    CHECK(a.free());
    CHECK_FALSE(b.update(3.0, -1e-12, 0.0, 1e4));
    CHECK(b.mode == 1);
    // the entry test of on_root uses the same c
    NonWindup e {.vmin = 0.0, .vmax = 3.0};
    double x = 3.0;
    CHECK(e.on_root(0, x, -1e-12, 0.0, 1e4));
    CHECK(e.mode == 1);
    NonWindup r {.vmin = 0.0, .vmax = 3.0};
    x = 3.0;
    CHECK_FALSE(r.on_root(0, x, -1e-12, 0.0, 1e3));
    CHECK(r.free());
  }
  SUBCASE("devices: the default, and the run's c through DaeProblem")
  {
    DaeProblem problem;
    auto dev =
        std::make_unique<NwToy>(NwToy::Spec {.in = [](double) { return 1.0; }});
    const auto* toy = dev.get();
    problem.add_device(std::move(dev));
    CHECK(toy->roundoff_factor() == k_default_roundoff_factor);
    problem.set_roundoff_factor(1e4);
    CHECK(toy->roundoff_factor() == 1e4);
    problem.set_roundoff_factor(0.0);  // unset: the default, not 0
    CHECK(toy->roundoff_factor() == k_default_roundoff_factor);
  }
}

TEST_CASE("NonWindup: one hit per entry and per release")  // NOLINT
{
  // the SEXS exc lag, T = 0.1 s, under y = 1 + 0.5·sin(πt) within [0.7,
  // 1.3]: per 2 s period it enters EMAX (x reaches 1.3, t ≈ 0.3) and is
  // released when y falls below 1.3 (t = 0.7952), then enters EMIN and
  // is released when y rises above 0.7 (t = 1.7952).  The clamped state
  // drifts outward at 1e-12 /s as the coupled one did in WECC 240.
  NwToy::Spec s;
  s.in = [](double t) { return 1.0 + (0.5 * std::sin(std::numbers::pi * t)); };
  s.drift = 1e-13;
  for (const double tol : {1e-7, 0.0}) {
    CAPTURE(tol);
    const auto r = run_toy(s, 4.0, tol);
    const auto up = hits_of(r, 0);
    const auto lo = hits_of(r, 1);
    // two periods: entry and release at each bound, twice
    REQUIRE(up.size() == 4);
    REQUIRE(lo.size() == 4);
    for (std::size_t i = 0; i < up.size(); ++i) {
      CAPTURE(i);
      CHECK(up[i].mode_after == (i % 2 == 0 ? 1 : 0));
      CHECK(lo[i].mode_after == (i % 2 == 0 ? -1 : 0));
    }
    // the releases where the drive turns: y = 1.3 falling, 0.7 rising
    const double t_rel = 1.0 - (std::asin(0.6) / std::numbers::pi);
    CHECK(up[1].t == doctest::Approx(t_rel).epsilon(1e-5));
    CHECK(up[3].t == doctest::Approx(t_rel + 2.0).epsilon(1e-5));
    CHECK(lo[1].t == doctest::Approx(t_rel + 1.0).epsilon(1e-5));
    CHECK(lo[3].t == doctest::Approx(t_rel + 3.0).epsilon(1e-5));
    // no crossing handled twice
    for (std::size_t i = 1; i < r.hits.size(); ++i) {
      CHECK(r.hits[i].t - r.hits[i - 1].t > 1e-3);
    }
    CHECK(r.switches == 8);
    CHECK(r.final_mode == 0);
    // within the bounds up to the located root's far side
    CHECK(r.x_max <= 1.3 + 1e-7);
    CHECK(r.x_min >= 0.7 - 1e-7);
  }
}

TEST_CASE("NonWindup: an integrator grazing its bound")  // NOLINT
{
  // x' = ±a·(t1 − t) from x(0) = bound ∓ a·t1²/2: x touches the bound at
  // t1 with the drive exactly 0 there.  A touch the roots see beyond the
  // bound after the peak (drive inside) is refused: one hit, no switch;
  // one they see before it is an entry and its release (two switches,
  // the release 1e-7 / a s later at most, when the drive leaves the
  // band); one they do not see is none.  Either way the state never
  // winds up: x(t_end) is the free solution.
  constexpr double a = 0.01;
  constexpr double t1 = 0.5;
  constexpr double t_end = 1.0;
  for (const int side : {1, -1}) {
    CAPTURE(side);
    NwToy::Spec s;
    s.vmin = 0.0;
    s.vmax = 1.0;
    s.t = 1.0;
    s.c = 0.0;
    const double bound = side > 0 ? s.vmax : s.vmin;
    const auto sg = static_cast<double>(side);
    s.x0 = bound - (sg * a * t1 * t1 / 2.0);
    s.in = [sg](double t) { return sg * a * (t1 - t); };
    for (const double tol : {1e-7, 0.0}) {
      CAPTURE(tol);
      const auto r = run_toy(s, t_end, tol);
      const auto h = hits_of(r, side > 0 ? 0 : 1);
      CHECK(h.size() <= 2);
      CHECK(r.switches % 2 == 0);
      CHECK(r.switches <= 2);
      CHECK(hits_of(r, side > 0 ? 1 : 0).empty());
      CHECK(r.final_mode == 0);
      const double t_free = t_end - t1;
      const double x_free = bound - (sg * a * t_free * t_free / 2.0);
      CHECK(std::abs(r.x_end - x_free) < 1e-7);
    }
  }
}

TEST_CASE(
    "NonWindup: the release is decided on the consistent state")  // NOLINT
{
  // the toy of "one hit per entry and per release": with the step's
  // interpolant the release root is located where the interpolated drive
  // crosses 0, 3.7e-5 s before the consistent one (the algebraic input
  // interpolated after an order-1 restart); the restart's consistent
  // state has the drive still outward, update_modes re-enters and the
  // root fires again (3 hits per release).  event_state consistent
  // decides on the projected state: one hit per entry and per release,
  // bdf and trap.
  NwToy::Spec s;
  s.in = [](double t) { return 1.0 + (0.5 * std::sin(std::numbers::pi * t)); };
  s.drift = 1e-13;
  for (const char* solver : {"bdf", "trap"}) {
    CAPTURE(solver);
    const auto r = run_toy(s, 4.0, 1e-7, solver, EventState::consistent);
    CHECK(hits_of(r, 0).size() == 4);
    CHECK(hits_of(r, 1).size() == 4);
    CHECK(r.switches == 8);
  }
  // the interpolant: the path before, more than one hit per release
  const auto old = run_toy(s, 4.0, 1e-7, "bdf", EventState::interpolant);
  CHECK(hits_of(old, 0).size() > 4);
  CHECK(old.switches == 8);
  CHECK(parse_event_state("consistent") == EventState::consistent);
  CHECK(parse_event_state("interpolant") == EventState::interpolant);
  CHECK_FALSE(parse_event_state("projected").has_value());
  CHECK(DaeOptions {}.event_state == EventState::interpolant);
}

TEST_CASE(
    "reinit_algebraic: a start within accept_tol is not re-solved")  // NOLINT
{
  // the restart after a root under event_state consistent starts from
  // the event projector's state (residual <= k_event_projection_tol):
  // no Newton iteration moves the algebraic unknowns the modes were
  // decided on; without accept_tol the same start is solved to tol
  NwToy::Spec s;
  s.in = [](double /*t*/) { return 1.0; };
  DaeProblem problem;
  auto dev = std::make_unique<NwToy>(s);
  auto* toy = dev.get();
  problem.add_device(std::move(dev));
  auto fin = problem.finalize({}, {});
  REQUIRE_MESSAGE(fin.has_value(), gtopt::stab::test::error_of(fin));
  DaeLinearSolver lu;
  REQUIRE(lu.setup(problem.pattern(), "builtin").has_value());
  const auto n = static_cast<std::size_t>(problem.size());
  const auto iy = toy->var_y().pos();
  constexpr double k_off = 5e-11;  // within 1e-10, above tol 1e-11
  for (const double accept : {0.0, k_event_projection_tol}) {
    CAPTURE(accept);
    std::vector<double> z(n, 0.0);
    std::vector<double> zdot(n, 0.0);
    REQUIRE(problem.initialize(z).has_value());
    z[iy] += k_off;
    ReinitOptions ro;
    ro.accept_tol = accept;
    auto r = reinit_algebraic(problem, 0.0, z, zdot, lu, nullptr, ro);
    REQUIRE_MESSAGE(r.has_value(), gtopt::stab::test::error_of(r));
    if (accept > 0.0) {
      CHECK(r.value_or(-1) == 0);
      CHECK(z[iy] == 1.0 + k_off);
    } else {
      CHECK(r.value_or(-1) >= 1);
      CHECK(std::abs(z[iy] - 1.0) < 1e-11);
    }
  }
  CHECK(ReinitOptions {}.accept_tol == 0.0);
}

TEST_CASE("NonWindup: a drive within the roundoff floor is zero")  // NOLINT
{
  // zero never switches a mode: a release needs f <= −r, r = the
  // roundoff floor c·eps·max(1, |x|) (a decision floor, not a band),
  // and the release root f + r (at max; −f + r at min) is located where
  // the drive leaves the floor, so its far side always releases
  for (const double c : {k_default_roundoff_factor, 1e2}) {
    CAPTURE(c);
    const double r = NonWindup::release_tol(3.0, 0.0, c);
    NonWindup up {.vmin = 0.0, .vmax = 3.0};
    double x = 3.0;
    REQUIRE(up.on_root(0, x, 0.1, 0.0, c));
    std::vector<double> g(2);
    up.roots(x, -r, g, c);
    CHECK(g[0] == 0.0);  // the root sits where f = −r
    CHECK(g[1] == 1.0);
    CHECK_FALSE(up.on_root(0, x, 0.0, 0.0, c));  // exactly zero
    CHECK_FALSE(up.on_root(0, x, -0.5 * r, 0.0, c));  // within the floor
    CHECK(up.mode == 1);
    CHECK(up.on_root(0, x, -r, 0.0, c));  // the root's far side
    CHECK(up.free());
    NonWindup lo {.vmin = 0.0, .vmax = 3.0};
    x = 0.0;
    REQUIRE(lo.on_root(1, x, -0.1, 0.0, c));
    const double rl = NonWindup::release_tol(0.0, 0.0, c);
    lo.roots(x, rl, g, c);
    CHECK(g[0] == 1.0);
    CHECK(g[1] == 0.0);
    CHECK_FALSE(lo.on_root(1, x, 0.0, 0.0, c));
    CHECK_FALSE(lo.on_root(1, x, 0.5 * rl, 0.0, c));
    CHECK(lo.on_root(1, x, rl, 0.0, c));
    CHECK(lo.free());
    // a clamped state drifted beyond its bound: the release puts it back,
    // moving a lag's drive (f = u − x) outward by the drift, so the
    // decision reads the drive at the bound (release_margin)
    NonWindup dr {.vmin = 0.0, .vmax = 3.0};
    x = 3.0;
    REQUIRE(dr.on_root(0, x, 0.1, 0.0, c));
    constexpr double k_drift = 4.85e-13;  // the toy's, 0.49 s at bound
    x = 3.0 + k_drift;
    CHECK(dr.release_margin(x, c) == doctest::Approx(r + k_drift));
    dr.roots(x, -(r + k_drift), g, c);
    CHECK(std::abs(g[0]) < 1e-15);  // the sum f + r + drift rounds
    CHECK_FALSE(dr.on_root(0, x, -(r + (0.5 * k_drift)), 0.0, c));
    CHECK(x == 3.0 + k_drift);  // no release: left where it is
    CHECK(dr.on_root(0, x, -(r + k_drift), 0.0, c));
    CHECK(dr.free());
    CHECK(x == 3.0);
    // the restart's update on the snapped drive keeps it free
    CHECK_FALSE(dr.update(x, -(r + k_drift) + k_drift, 0.0, c));
    CHECK(dr.free());
    // floor off (EventState::interpolant): the behaviour before, the
    // release root is f and a zero drive releases
    NonWindup off {.vmin = 0.0, .vmax = 3.0};
    x = 3.0;
    REQUIRE(off.on_root(0, x, 0.1, 0.0, c, /*floor=*/false));
    x = 3.0 + k_drift;
    off.roots(x, -1e-15, g, c, /*floor=*/false);
    CHECK(g[0] == -1e-15);
    CHECK(off.on_root(0, x, 0.0, 0.0, c, /*floor=*/false));
    CHECK(off.free());
    CHECK(x == 3.0);
  }
  // devices: off outside a run (Simulation::run turns it on under
  // EventState::consistent)
  NwToy::Spec s;
  s.in = [](double /*t*/) { return 1.0; };
  NwToy toy {s};
  CHECK_FALSE(toy.release_floor());
  DaeProblem problem;
  auto dev = std::make_unique<NwToy>(s);
  auto* d = dev.get();
  problem.add_device(std::move(dev));
  problem.set_release_floor(/*on=*/true);
  CHECK(d->release_floor());
  problem.set_release_floor(/*on=*/false);
  CHECK_FALSE(d->release_floor());
}
