// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * Core DAE helpers on toy problems: root location when g lands exactly on
 * 0, the loud failure of a chattering re-initialisation, and the output
 * projection onto the algebraic constraints.
 */
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <memory>
#include <span>
#include <string>
#include <utility>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt_stability/dae_solver.hpp>

#include "error_of.hpp"

using namespace gtopt::stab;

namespace
{

/// x' = 1 (differential), y = 2·x (algebraic); one root g = x − c and a
/// mode that may flip at every `update_modes`.
class Ramp final : public DaeDevice
{
public:
  explicit Ramp(double c, bool chatter)
      : m_c_(c)
      , m_chatter_(chatter)
  {
  }
  [[nodiscard]] std::string_view model() const noexcept override
  {
    return "ramp";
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
    const auto x = m_x_.pos();
    const auto y = m_y_.pos();
    phi[x] += -1.0;
    phi[y] += z[y] - (2.0 * z[x]);
  }
  void jacobian(double /*t*/,
                std::span<const double> /*z*/,
                JacobianSink& jac) const override
  {
    jac.add_unsymmetric(eq_of(m_x_), m_x_, 0.0);
    jac.add_unsymmetric(eq_of(m_y_), m_y_, 1.0);
    jac.add_unsymmetric(eq_of(m_y_), m_x_, -2.0);
  }
  [[nodiscard]] std::expected<void, std::string> initialize(
      std::span<double> z) override
  {
    z[m_y_.pos()] = 2.0 * z[m_x_.pos()];
    return {};
  }
  [[nodiscard]] int num_roots() const noexcept override { return 1; }
  void roots(double /*t*/,
             std::span<const double> z,
             std::span<double> g) const override
  {
    g[0] = z[m_x_.pos()] - m_c_;
  }
  bool update_modes(double /*t*/, std::span<const double> /*z*/) override
  {
    return m_chatter_;
  }

private:
  std::string m_name_ {"ramp"};
  double m_c_;
  bool m_chatter_;
  VarIdx m_x_ {};
  VarIdx m_y_ {};
};

std::unique_ptr<DaeProblem> make_problem(double c, bool chatter)
{
  auto p = std::make_unique<DaeProblem>();
  p->add_device(std::make_unique<Ramp>(c, chatter));
  auto r = p->finalize({}, {});
  REQUIRE_MESSAGE(r.has_value(), gtopt::stab::test::error_of(r));
  return p;
}

/// x' = 1 and one root per entry of `c`: g_k = x − c_k (rising) or
/// c_k − x (falling) or (x − c_k)^3 (rising, flat at the root); counts
/// the on_root calls per local root.
class MultiRoot final : public DaeDevice
{
public:
  enum class Shape : std::uint8_t
  {
    rising,
    falling,
    cubic,
  };
  MultiRoot(std::string name, std::vector<double> c, Shape shape)
      : m_name_(std::move(name))
      , m_c_(std::move(c))
      , m_shape_(shape)
      , m_hits_(m_c_.size(), 0)
  {
  }
  [[nodiscard]] std::string_view model() const noexcept override
  {
    return "multi_root";
  }
  [[nodiscard]] const std::string& name() const noexcept override
  {
    return m_name_;
  }
  void declare(DaeProblem& problem) override
  {
    m_x_ = problem.add_var(m_name_ + ".x", VarKind::differential, 1.0);
  }
  void residual(double /*t*/,
                std::span<const double> /*z*/,
                std::span<double> phi) const override
  {
    phi[m_x_.pos()] += -1.0;
  }
  void jacobian(double /*t*/,
                std::span<const double> /*z*/,
                JacobianSink& jac) const override
  {
    jac.add_unsymmetric(eq_of(m_x_), m_x_, 0.0);
  }
  [[nodiscard]] std::expected<void, std::string> initialize(
      std::span<double> /*z*/) override
  {
    return {};
  }
  [[nodiscard]] int num_roots() const noexcept override
  {
    return static_cast<int>(m_c_.size());
  }
  void roots(double /*t*/,
             std::span<const double> z,
             std::span<double> g) const override
  {
    ++m_root_evals_;
    const double x = z[m_x_.pos()];
    for (std::size_t k = 0; k < m_c_.size(); ++k) {
      const double e = x - m_c_[k];
      switch (m_shape_) {
        case Shape::falling:
          g[k] = -e;
          break;
        case Shape::cubic:
          g[k] = e * e * e;
          break;
        case Shape::rising:
          g[k] = e;
          break;
      }
    }
  }
  bool on_root(int k, double /*t*/, std::span<double> /*z*/) override
  {
    ++m_hits_[static_cast<std::size_t>(k)];
    return true;
  }
  [[nodiscard]] bool root_continuous(int /*k*/) const override
  {
    return m_continuous_;
  }
  [[nodiscard]] int root_hold_sign(int /*k*/) const override { return m_hold_; }
  /// RootRearm reference: the far side (true) or the restart's sign
  void set_continuous(bool c) noexcept { m_continuous_ = c; }
  /// The side where the mode holds (DaeDevice::root_hold_sign)
  void set_hold_sign(int s) noexcept { m_hold_ = s; }
  /// Every root is of the device's logic (DaeDevice::root_is_logic)
  void set_logic(bool on) noexcept { m_logic_ = on; }
  [[nodiscard]] bool root_is_logic(int /*k*/) const override
  {
    return m_logic_;
  }
  /// Calls of `roots` so far
  [[nodiscard]] int root_evals() const noexcept { return m_root_evals_; }
  [[nodiscard]] const std::vector<int>& hits() const noexcept
  {
    return m_hits_;
  }

private:
  std::string m_name_;
  std::vector<double> m_c_;
  Shape m_shape_;
  std::vector<int> m_hits_;
  mutable int m_root_evals_ {0};
  VarIdx m_x_ {};
  bool m_continuous_ {true};
  bool m_logic_ {false};
  int m_hold_ {0};
};

/// Root functions of `p` at x (every device's x = the same ramp value).
std::vector<double> roots_at(const DaeProblem& p, double x)
{
  std::vector<double> z(static_cast<std::size_t>(p.size()), x);
  std::vector<double> g(static_cast<std::size_t>(p.num_roots()));
  p.roots(0.0, z, g);
  return g;
}

/// z(t) = t for every unknown (all devices ramp together).
void ramp_interp(double t, std::span<double> z)
{
  std::ranges::fill(z, t);
}

std::unique_ptr<DaeProblem> make_roots(
    std::vector<std::unique_ptr<MultiRoot>> devs)
{
  auto p = std::make_unique<DaeProblem>();
  for (auto& d : devs) {
    p->add_device(std::move(d));
  }
  auto r = p->finalize({}, {});
  REQUIRE_MESSAGE(r.has_value(), gtopt::stab::test::error_of(r));
  return p;
}

std::unique_ptr<MultiRoot> mr(std::string name,
                              std::vector<double> c,
                              MultiRoot::Shape s = MultiRoot::Shape::rising)
{
  return std::make_unique<MultiRoot>(std::move(name), std::move(c), s);
}

}  // namespace

TEST_CASE("locate_root reports a g that lands exactly on 0")  // NOLINT
{
  const auto pp = make_problem(0.5, /*chatter=*/false);
  const auto& p = *pp;
  // interpolant: x(t) = t, y = 2t
  const Interpolant interp = [](double t, std::span<double> z)
  {
    z[0] = t;
    z[1] = 2.0 * t;
  };
  SUBCASE("g(t1) == 0 exactly")
  {
    const std::vector<double> g0 {-0.25};
    const std::vector<double> g1 {0.0};
    const auto hit = locate_root(p, interp, 0.25, g0, 0.5, g1, 1e-12);
    REQUIRE(hit.has_value());
    CHECK(hit.value_or(RootHit {}).t == doctest::Approx(0.5));
    CHECK(hit.value_or(RootHit {}).index == RootIdx {0});
  }
  SUBCASE("the next step starting at 0 does not report it again")
  {
    const std::vector<double> g0 {0.0};
    const std::vector<double> g1 {0.25};
    CHECK_FALSE(locate_root(p, interp, 0.5, g0, 0.75, g1, 1e-12));
  }
  SUBCASE("an ordinary crossing")
  {
    const std::vector<double> g0 {-0.25};
    const std::vector<double> g1 {0.25};
    const auto hit = locate_root(p, interp, 0.25, g0, 0.75, g1, 1e-12);
    REQUIRE(hit.has_value());
    CHECK(hit.value_or(RootHit {}).t == doctest::Approx(0.5).epsilon(1e-9));
  }
}

TEST_CASE("reinit_algebraic fails loudly on mode chatter")  // NOLINT
{
  for (const bool chatter : {false, true}) {
    CAPTURE(chatter);
    auto pp = make_problem(0.5, chatter);
    auto& p = *pp;
    DaeLinearSolver lu;
    REQUIRE(lu.setup(p.pattern(), "builtin"));
    std::vector<double> z {0.3, 0.0};
    std::vector<double> zdot(2);
    const auto r = reinit_algebraic(p, 0.0, z, zdot, lu);
    if (chatter) {
      REQUIRE_FALSE(r.has_value());
      CHECK(r.error().contains("chatter"));
    } else {
      REQUIRE(r.has_value());
      CHECK(z[1] == doctest::Approx(0.6));
    }
  }
}

TEST_CASE("AlgebraicProjector restores the algebraic constraints")  // NOLINT
{
  auto pp = make_problem(0.5, /*chatter=*/false);
  auto& p = *pp;
  AlgebraicProjector proj;
  REQUIRE(proj.setup(p, "builtin"));
  std::vector<double> z {0.4, 0.0};  // y inconsistent
  CHECK(algebraic_residual(p, 0.0, z) == doctest::Approx(0.8));
  const auto it = proj.project(0.0, z);
  REQUIRE(it.has_value());
  CHECK(it.value_or(-1) >= 1);
  CHECK(z[0] == 0.4);  // differential unknown untouched
  CHECK(z[1] == doctest::Approx(0.8));
  CHECK(algebraic_residual(p, 0.0, z) < 1e-12);
  // already consistent: no iteration, the factorisation is kept
  CHECK(proj.project(0.0, z).value_or(-1) == 0);
  CHECK(proj.stats().factorizations == 1);
}

TEST_CASE(
    "DaeLinearSolver: builtin errors name --lu, no silent switch")  // NOLINT
{
  // a zero diagonal: the strict static order (threshold fallback off)
  // must refuse it with the hint, and no other backend may take over
  gtopt::sparse_lu::RawPatternBuilder pb(2);
  pb.add(0, 1);
  pb.add(1, 0);
  gtopt::IndexVector<gtopt::Index> slot;
  const auto pat = pb.finish(slot);
  DaeLinearSolver lu;
  lu.set_threshold_fallback(/*on=*/false);
  const auto r = lu.setup(pat, "builtin");
  REQUIRE_FALSE(r.has_value());
  CHECK(r.error().contains("--lu klu|eigen|superlu"));
  CHECK(lu.backend() == gtopt::sparse_lu::Backend::builtin);

  // default: the builtin re-pivots it itself (threshold pivoting, still
  // the builtin backend) and solves it
  DaeLinearSolver fb;
  CHECK(fb.threshold_fallback());
  REQUIRE(fb.setup(pat, "builtin").has_value());
  CHECK(fb.backend() == gtopt::sparse_lu::Backend::builtin);
  const std::vector<double> v {2.0, 4.0};  // [[0, 4], [2, 0]]
  REQUIRE(fb.factor(v).has_value());
  std::vector<double> x {8.0, 6.0};
  REQUIRE(fb.solve(x).has_value());
  CHECK(x[0] == doctest::Approx(3.0));
  CHECK(x[1] == doctest::Approx(2.0));
  CHECK(fb.rescues() == 0);
}

TEST_CASE("locate_root ordering: earliest wins, ties and also")  // NOLINT
{
  const Interpolant ramp = ramp_interp;
  using S = MultiRoot::Shape;
  const double ttol = 1e-12;
  SUBCASE("two crossings in one step: the earliest, whatever its index")
  {
    std::vector<std::unique_ptr<MultiRoot>> v;
    v.push_back(mr("a", {0.6, 0.4}));
    const auto p = make_roots(std::move(v));
    const auto g0 = roots_at(*p, 0.0);
    const auto g1 = roots_at(*p, 1.0);
    const auto hit = locate_root(*p, ramp, 0.0, g0, 1.0, g1, ttol);
    REQUIRE(hit.has_value());
    const RootHit h = hit.value_or(RootHit {});
    CHECK(h.index == RootIdx {1});
    CHECK(h.t == doctest::Approx(0.4).epsilon(1e-10));
    CHECK(h.also.empty());  // root 0 crosses later: next step
  }
  SUBCASE("an exact tie: the lowest index, the other in also")
  {
    std::vector<std::unique_ptr<MultiRoot>> v;
    v.push_back(mr("a", {0.7, 0.5}));
    v.push_back(mr("b", {0.5}, S::falling));
    const auto p = make_roots(std::move(v));
    const auto g0 = roots_at(*p, 0.0);
    const auto g1 = roots_at(*p, 1.0);
    const auto hit = locate_root(*p, ramp, 0.0, g0, 1.0, g1, ttol);
    REQUIRE(hit.has_value());
    const RootHit h = hit.value_or(RootHit {});
    CHECK(h.index == RootIdx {1});
    CHECK(h.t == doctest::Approx(0.5).epsilon(1e-10));
    REQUIRE(h.also.size() == 1);
    CHECK(h.also[0] == RootIdx {2});
  }
  SUBCASE("a root sitting on 0 at the step start is not reported")
  {
    std::vector<std::unique_ptr<MultiRoot>> v;
    v.push_back(mr("a", {0.0, 0.5}));
    const auto p = make_roots(std::move(v));
    const auto g0 = roots_at(*p, 0.0);
    REQUIRE(g0[0] == 0.0);
    const auto g1 = roots_at(*p, 1.0);
    const auto hit = locate_root(*p, ramp, 0.0, g0, 1.0, g1, ttol);
    REQUIRE(hit.has_value());
    const RootHit h = hit.value_or(RootHit {});
    CHECK(h.index == RootIdx {1});
    CHECK(h.also.empty());
  }
  SUBCASE("a flat (cubic) crossing is located within ttol")
  {
    std::vector<std::unique_ptr<MultiRoot>> v;
    v.push_back(mr("a", {0.3}, S::cubic));
    const auto p = make_roots(std::move(v));
    const auto g0 = roots_at(*p, 0.0);
    const auto g1 = roots_at(*p, 1.0);
    const auto hit = locate_root(*p, ramp, 0.0, g0, 1.0, g1, ttol);
    REQUIRE(hit.has_value());
    const RootHit h = hit.value_or(RootHit {});
    CHECK(h.t >= 0.3);  // far side
    CHECK(h.t - 0.3 < 1e-6);
  }
  SUBCASE("no crossing, and the scratch overload gives the same hit")
  {
    std::vector<std::unique_ptr<MultiRoot>> v;
    v.push_back(mr("a", {2.0, 0.25, 0.75}));
    const auto p = make_roots(std::move(v));
    const auto g0 = roots_at(*p, 0.0);
    const auto g_mid = roots_at(*p, 0.1);
    CHECK_FALSE(locate_root(*p, ramp, 0.0, g0, 0.1, g_mid, ttol));
    const auto g1 = roots_at(*p, 1.0);
    RootScratch scratch;
    const auto a = locate_root(*p, ramp, 0.0, g0, 1.0, g1, ttol, scratch);
    const auto b = locate_root(*p, ramp, 0.0, g0, 1.0, g1, ttol);
    REQUIRE(a.has_value());
    REQUIRE(b.has_value());
    const RootHit ha = a.value_or(RootHit {});
    const RootHit hb = b.value_or(RootHit {});
    CHECK(ha.t == hb.t);
    CHECK(ha.index == hb.index);
    CHECK(ha.index == RootIdx {1});
  }
}

TEST_CASE(
    "DaeProblem root dispatch across devices with 0, 2, 1 roots")  // NOLINT
{
  std::vector<std::unique_ptr<MultiRoot>> v;
  v.push_back(mr("none", {}));
  v.push_back(mr("two", {0.1, 0.2}));
  v.push_back(mr("none2", {}));
  v.push_back(mr("one", {0.3}));
  v.push_back(mr("none3", {}));
  std::vector<const MultiRoot*> devs;
  devs.reserve(v.size());
  for (const auto& d : v) {
    devs.push_back(d.get());
  }
  auto pp = make_roots(std::move(v));
  auto& p = *pp;
  REQUIRE(p.num_roots() == 3);
  const std::vector<std::pair<std::string, int>> expect {
      {"two", 0}, {"two", 1}, {"one", 0}};
  std::vector<double> z(static_cast<std::size_t>(p.size()), 0.0);
  for (int k = 0; k < 3; ++k) {
    const auto [dev, local] = p.root_owner(RootIdx {k});
    REQUIRE(dev != nullptr);
    CHECK(dev->name() == expect[static_cast<std::size_t>(k)].first);
    CHECK(local == expect[static_cast<std::size_t>(k)].second);
    CHECK(p.on_root(RootIdx {k}, 0.0, z));
  }
  CHECK(devs[1]->hits() == std::vector<int> {1, 1});
  CHECK(devs[3]->hits() == std::vector<int> {1});
  // out of range: no owner, no dispatch
  const auto [none, local] = p.root_owner(RootIdx {3});
  CHECK(none == nullptr);
  CHECK(local == -1);
  CHECK_FALSE(p.on_root(RootIdx {3}, 0.0, z));
  CHECK_FALSE(p.on_root(RootIdx {-1}, 0.0, z));
}

TEST_CASE("locate_root evaluates only the device that crosses")  // NOLINT
{
  using S = MultiRoot::Shape;
  std::vector<std::unique_ptr<MultiRoot>> v;
  v.push_back(mr("far", {5.0, 6.0}));
  v.push_back(mr("none", {}));
  v.push_back(mr("cross", {7.0, 0.3}, S::cubic));
  v.push_back(mr("same_time", {0.3}, S::falling));
  std::vector<const MultiRoot*> devs;
  devs.reserve(v.size());
  for (const auto& d : v) {
    devs.push_back(d.get());
  }
  const auto p = make_roots(std::move(v));
  const auto g0 = roots_at(*p, 0.0);
  const auto g1 = roots_at(*p, 1.0);
  std::vector<int> before;
  before.reserve(devs.size());
  for (const auto* d : devs) {
    before.push_back(d->root_evals());
  }
  RootScratch scratch;
  const auto hit =
      locate_root(*p, ramp_interp, 0.0, g0, 1.0, g1, 1e-12, scratch);
  REQUIRE(hit.has_value());
  const RootHit h = hit.value_or(RootHit {});
  CHECK(h.t == doctest::Approx(0.3).epsilon(1e-6));
  // once, at the hit; the crossing devices during the search too
  CHECK(devs[0]->root_evals() == before[0] + 1);
  CHECK(devs[2]->root_evals() > before[2] + 2);
  CHECK(devs[3]->root_evals() > before[3] + 1);
  // every root function at the hit, for RootRearm and `also`
  const auto g_hit = roots_at(*p, h.t);
  CHECK(scratch.g == g_hit);
  // the owner's entries only
  std::vector<double> g(static_cast<std::size_t>(p->num_roots()), -9.0);
  const std::vector<double> z(static_cast<std::size_t>(p->size()), 1.0);
  p->roots_of_owner(RootIdx {3}, 0.0, z, g);
  CHECK(g == std::vector<double> {-9.0, -9.0, g1[2], g1[3], -9.0});
  p->roots_of_owner(RootIdx {5}, 0.0, z, g);  // out of range: nothing
  CHECK(g[4] == -9.0);
}

TEST_CASE("differential_mask agrees with is_differential")  // NOLINT
{
  const auto pp = make_problem(0.5, /*chatter=*/false);
  const auto mask = pp->differential_mask();
  REQUIRE(std::cmp_equal(mask.size(), pp->size()));
  for (int i = 0; i < pp->size(); ++i) {
    CHECK((mask[static_cast<std::size_t>(i)] != 0)
          == pp->is_differential(VarIdx {i}));
  }
  CHECK(mask[0] == 1);  // x
  CHECK(mask[1] == 0);  // y
}

TEST_CASE("ReinitOptions: the defaults are the old constants")  // NOLINT
{
  const ReinitOptions d {};
  CHECK(d.tol == 1e-11);
  CHECK(d.step_tol == 1e-14);
  CHECK(d.max_iter == 40);
  CHECK(d.max_rounds == 8);
  // the round limit is the option's (one round: a chatter fails at once)
  auto pp = make_problem(0.5, /*chatter=*/true);
  DaeLinearSolver lu;
  REQUIRE(lu.setup(pp->pattern(), "builtin"));
  std::vector<double> z {0.3, 0.0};
  std::vector<double> zdot(2);
  const auto r = reinit_algebraic(
      *pp, 0.0, z, zdot, lu, nullptr, ReinitOptions {.max_rounds = 1});
  REQUIRE_FALSE(r.has_value());
  CHECK(r.error().contains("after 1 rounds"));
  // a loose tolerance converges without a Newton step from a consistent z
  std::vector<double> zc {0.3, 0.6};
  const auto rc = reinit_algebraic(
      *make_problem(0.5, /*chatter=*/false), 0.0, zc, zdot, lu, nullptr, {});
  REQUIRE(rc.has_value());
  CHECK(rc.value_or(-1) == 0);
}

TEST_CASE(
    "RootRearm: the crossing just handled is not reported again")  // NOLINT
{
  std::vector<std::unique_ptr<MultiRoot>> v;
  v.push_back(mr("a", {0.5}));  // g = x − 0.5 (scale 1)
  MultiRoot* dev = v.front().get();
  const auto p = make_roots(std::move(v));
  const double tol = 1e-7;
  const Interpolant ramp = ramp_interp;
  SUBCASE("restart on the near side (projection): masked, no new root")
  {
    RootRearm ra;
    const std::vector<double> hit {1e-12};  // located: far side, g > 0
    ra.note_hit(0.5, hit);
    std::vector<double> g {-1e-11};  // the restart moved it back
    ra.arm(*p, tol, 0.5, g);
    CHECK(g[0] > 0.0);  // seen with the far-side sign
    CHECK(ra.masked() == 1);
    // the first step wobbles inside the band: no sign change
    auto g1 = std::vector<double> {-5e-8};
    ra.apply(g1);
    CHECK(g1[0] > 0.0);
    RootScratch sc;
    sc.offset = ra.offsets();
    CHECK_FALSE(locate_root(*p, ramp, 0.5, g, 0.5 + 5e-8, g1, 1e-15, sc));
    // leaving the band on its own side releases the mask
    std::vector<double> g2 {2e-7};
    ra.apply(g2);
    ra.release(g2);
    CHECK(g2[0] == doctest::Approx(2e-7));
    CHECK(ra.offsets()[0] == 0.0);
  }
  SUBCASE("a real reverse crossing is reported at the band edge")
  {
    RootRearm ra;
    const std::vector<double> hit {1e-12};
    ra.note_hit(0.5, hit);
    std::vector<double> g {1e-12};
    ra.arm(*p, tol, 0.5, g);
    // x falls back to 0.4: g = −0.1, far beyond the band
    std::vector<double> g1 {-0.1};
    ra.apply(g1);
    CHECK(g1[0] < 0.0);
    RootScratch sc;
    sc.offset = ra.offsets();
    const Interpolant fall = [](double t, std::span<double> z)
    { std::ranges::fill(z, 1.0 - t); };  // x = 1 − t: 0.5 at t = 0.5
    const auto h = locate_root(*p, fall, 0.5, g, 0.6, g1, 1e-15, sc);
    REQUIRE(h.has_value());
    // located where g = −tol: x = 0.5 − 1e-7, t = 0.5 + 1e-7
    CHECK(h.value_or(RootHit {}).t == doctest::Approx(0.5 + tol).epsilon(1e-9));
  }
  SUBCASE("a restart that does not follow a root keeps g's own sign")
  {
    RootRearm ra;
    std::vector<double> g {-3e-8};
    ra.arm(*p, tol, 1.0, g);
    CHECK(g[0] < -tol);
    std::vector<double> far {0.2};
    ra.arm(*p, tol, 2.0, far);
    CHECK(far[0] == doctest::Approx(0.2));  // outside the band: unmasked
  }
  SUBCASE("a root the device may redefine: the restart's sign counts")
  {
    dev->set_continuous(/*c=*/false);  // a limiter's release condition
    RootRearm ra;
    const std::vector<double> hit {1e-12};
    ra.note_hit(0.5, hit);
    std::vector<double> g {-1e-11};
    ra.arm(*p, tol, 0.5, g);
    CHECK(g[0] < -tol);
    std::vector<double> clear {-0.3};  // redefined, clear of zero
    ra.note_hit(0.6, hit);
    ra.arm(*p, tol, 0.6, clear);
    CHECK(clear[0] == doctest::Approx(-0.3));  // never a lasting offset
    CHECK(ra.offsets()[0] == 0.0);
  }
  SUBCASE("a mode switch of a non-continuous root un-masks it at once")
  {
    dev->set_continuous(/*c=*/false);
    RootRearm ra;
    std::vector<double> g0 {-1e-11};
    ra.arm(*p, tol, 0.0, g0);
    CHECK(g0[0] < -tol);  // masked (restart sign)
    std::vector<double> z(static_cast<std::size_t>(p->size()), 0.5);
    const auto gen = p->root_generation(RootIdx {0});
    CHECK(p->on_root(RootIdx {0}, 0.5, z));  // MultiRoot switches mode
    CHECK(p->root_generation(RootIdx {0}) == gen + 1);
    std::vector<double> g1 {-1e-11};
    ra.arm(*p, tol, 0.5, g1);
    CHECK(g1[0] == doctest::Approx(-1e-11));  // redefined: never masked
    CHECK(ra.offsets()[0] == 0.0);
    std::vector<double> g2 {-1e-11};
    ra.arm(*p, tol, 0.6, g2);  // no switch since: masked again
    CHECK(g2[0] < -tol);
  }
  SUBCASE("a continuous root keeps its generation across its crossing")
  {
    std::vector<double> z(static_cast<std::size_t>(p->size()), 0.5);
    const auto gen = p->root_generation(RootIdx {0});
    CHECK(p->on_root(RootIdx {0}, 0.5, z));
    CHECK(p->root_generation(RootIdx {0}) == gen);
  }
  SUBCASE("rel_tol 0: no band, the behaviour before")
  {
    RootRearm ra;
    const std::vector<double> hit {1e-12};
    ra.note_hit(0.5, hit);
    std::vector<double> g {-1e-11};
    ra.arm(*p, 0.0, 0.5, g);
    CHECK(g[0] == doctest::Approx(-1e-11));
    CHECK(ra.masked() == 0);
  }
}

TEST_CASE("RootRearm: a root pinned on its surface never chatters")  // NOLINT
{
  // a clamp whose input an upstream clamp with the same limit pins on
  // its bound: g = vmax − u is identically 0 up to rounding, and its
  // device redefines it at every mode switch (OEL2C v3 → v2 → v1)
  std::vector<std::unique_ptr<MultiRoot>> v;
  v.push_back(mr("a", {0.5}));
  MultiRoot* dev = v.front().get();
  dev->set_continuous(/*c=*/false);
  dev->set_hold_sign(1);  // positive while the mode holds
  const auto p = make_roots(std::move(v));
  const double tol = 1e-7;
  const Interpolant ramp = ramp_interp;
  // rounding noise around the surface, far inside the band
  const std::vector<double> noise {-1e-16, 2e-16, -3e-16, 1e-16, 0.0, -1e-16};
  const auto crossings = [&](RootRearm& ra, std::vector<double> g0)
  {
    RootScratch sc;
    sc.offset = ra.offsets();
    int n = 0;
    double t = 1.0;
    for (const double raw : noise) {
      std::vector<double> g1 {raw};
      ra.apply(g1);
      if (locate_root(*p, ramp, t, g0, t + 1e-3, g1, 1e-15, sc)) {
        ++n;
      }
      ra.release(g1);
      g0 = g1;
      t += 1e-3;
    }
    return n;
  };
  SUBCASE("an exact zero at the restart is masked with the mode's side")
  {
    RootRearm ra;
    std::vector<double> g {0.0};
    ra.arm(*p, tol, 1.0, g);
    CHECK(g[0] == doctest::Approx(tol));
    CHECK(ra.masked() == 1);
    CHECK(crossings(ra, g) == 0);
  }
  SUBCASE("a root just redefined by a mode switch is masked too")
  {
    RootRearm ra;
    std::vector<double> g0 {0.3};
    ra.arm(*p, tol, 0.0, g0);
    std::vector<double> z(static_cast<std::size_t>(p->size()), 0.5);
    CHECK(p->on_root(RootIdx {0}, 1.0, z));  // bumps the generation
    std::vector<double> g {-2e-16};  // near side of the new function
    ra.arm(*p, tol, 1.0, g);
    CHECK(g[0] > 0.0);  // the new mode's side
    CHECK(crossings(ra, g) == 0);
  }
  SUBCASE("the other side: a mode that holds while g < 0")
  {
    dev->set_hold_sign(-1);
    RootRearm ra;
    std::vector<double> g {1e-16};
    ra.arm(*p, tol, 1.0, g);
    CHECK(g[0] < -tol + 1e-15);
    CHECK(crossings(ra, g) == 0);
  }
  SUBCASE("a real crossing still counts, at the band edge")
  {
    RootRearm ra;
    std::vector<double> g {0.0};
    ra.arm(*p, tol, 0.5, g);
    std::vector<double> g1 {-0.1};
    ra.apply(g1);
    RootScratch sc;
    sc.offset = ra.offsets();
    const Interpolant fall = [](double t, std::span<double> z)
    { std::ranges::fill(z, 1.0 - t); };  // g = 0.5 − t
    const auto h = locate_root(*p, fall, 0.5, g, 0.6, g1, 1e-15, sc);
    REQUIRE(h.has_value());
    CHECK(h.value_or(RootHit {}).t == doctest::Approx(0.5 + tol).epsilon(1e-9));
  }
  SUBCASE("root_hold off: the behaviour before, the noise crosses")
  {
    RootRearm ra;
    std::vector<double> g {0.0};
    ra.arm(*p, tol, 1.0, g, /*hold=*/false);
    CHECK(g[0] == 0.0);  // an exact zero: never masked
    CHECK(ra.masked() == 0);
    CHECK(crossings(ra, g) > 0);
  }
}

TEST_CASE("DaeProblem: the mode hold band reaches every device")  // NOLINT
{
  std::vector<std::unique_ptr<MultiRoot>> v;
  v.push_back(mr("a", {0.5}));
  v.push_back(mr("b", {0.7}));
  const MultiRoot* a = v[0].get();
  const MultiRoot* b = v[1].get();
  const auto p = make_roots(std::move(v));
  CHECK(a->mode_hold_tol() == 0.0);  // the default: the behaviour before
  p->set_mode_hold_tol(1e-7);
  CHECK(a->mode_hold_tol() == doctest::Approx(1e-7));
  CHECK(b->mode_hold_tol() == doctest::Approx(1e-7));
  p->set_mode_hold_tol(0.0);
  CHECK(b->mode_hold_tol() == 0.0);
  CHECK(DaeOptions {}.mode_hold);
  CHECK(DaeOptions {}.root_hold);
}

TEST_CASE("DaeProblem: root_is_logic asks the owner of the root")  // NOLINT
{
  std::vector<std::unique_ptr<MultiRoot>> devs;
  devs.push_back(mr("a", {0.1, 0.2}));
  devs.push_back(mr("b", {0.3}));
  devs.back()->set_logic(/*on=*/true);
  const auto p = make_roots(std::move(devs));
  CHECK_FALSE(p->root_is_logic(RootIdx {0}));
  CHECK_FALSE(p->root_is_logic(RootIdx {1}));
  CHECK(p->root_is_logic(RootIdx {2}));
  CHECK_FALSE(p->root_is_logic(RootIdx {3}));
}

TEST_CASE("continue_after_root: the step that contains it stands")  // NOLINT
{
  // x' = 1 from 0 to 1: with and without roots the accepted points are
  // the same, bit for bit
  const std::vector<double> z0 {0.0};
  const std::vector<double> zdot0 {1.0};
  struct Out
  {
    std::vector<double> hits {};
    std::vector<long> steps {};  ///< accepted steps at each hit
    std::vector<double> ends {};  ///< end points of the observed spans
    double x {0.0};
    long total {0};
  };
  const auto run = [&](std::vector<double> c)
  {
    std::vector<std::unique_ptr<MultiRoot>> devs;
    devs.push_back(mr("a", std::move(c)));
    auto p = make_roots(std::move(devs));
    auto solver = make_dae_solver("bdf");
    REQUIRE(solver != nullptr);
    DaeOptions opts;
    opts.linear_solver = "builtin";
    REQUIRE(solver->setup(*p, opts).has_value());
    solver->reinit(0.0, z0, zdot0);
    Out out;
    double last = 0.0;
    const StepObserver observer =
        [&](double t_old, double t_new, const DaeSolverBackend& s)
    {
      CHECK(t_old == last);  // the spans join: none twice, none missing
      CHECK(s.state()[0] == doctest::Approx(t_new));
      last = t_new;
      out.ends.push_back(t_new);
    };
    while (solver->time() < 1.0 - 1e-9) {
      const auto r = solver->advance(1.0, observer);
      REQUIRE_MESSAGE(r.has_value(), gtopt::stab::test::error_of(r));
      if (!r->root) {
        break;
      }
      out.hits.push_back(r->t);
      out.steps.push_back(solver->stats().steps);
      (void)p->on_root(r->root_index.value(), r->t, solver->state_mut());
      REQUIRE(solver->continue_after_root());
    }
    out.x = solver->state()[0];
    out.total = solver->stats().steps;
    return out;
  };
  const auto plain = run({});
  const auto two = run({0.6, 0.60001});  // both in one step
  REQUIRE(two.hits.size() == 2);
  CHECK(two.hits[0] == doctest::Approx(0.6).epsilon(1e-6));
  CHECK(two.hits[1] == doctest::Approx(0.60001).epsilon(1e-6));
  CHECK(two.hits[0] < two.hits[1]);
  CHECK(two.steps[0] == two.steps[1]);
  CHECK(two.total == plain.total);
  CHECK(two.x == plain.x);
  CHECK(two.ends.size() == plain.ends.size() + 2);
}

TEST_CASE("continue_after_root: the other solvers restart")  // NOLINT
{
  CHECK_FALSE(make_dae_solver("trap")->continue_after_root());
  CHECK_FALSE(make_dae_solver("cheb")->continue_after_root());
}
