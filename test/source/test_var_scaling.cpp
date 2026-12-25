// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      test_var_scaling.cpp
 * @brief     Characteristic scaling of the unknowns (`DaeOptions::
 *            var_scaling`, `VarScaling::nominal`): z̃ = z/s, one tolerance,
 *            the Newton matrix R·J·S
 *
 *  - names, the power-of-two rounding, the overrides (by unknown and by
 *    "<model>.<state>"), the weights of z̃ written for z;
 *  - the declared scales: Δω 1e-2 p.u. and the PSS1A G07 chain of the
 *    IEEE 39 TR-18 (f, ll, ll_d, w, vss: the probe's 0.01, 0.083, 37.5,
 *    0.2 to powers of two);
 *  - the PSS1A G07 block of the Newton matrix (the probe of
 *    stability_numerics/probe_block_scaling.py): kappa unscaled 2e5–1.4e6
 *    (kappa_1), column-only J·S WORSE (4e6–1.3e8), R·J·S about 30–60
 *    (kappa_2 65–70 with the exact scales) whatever h;
 *  - option off: bit-identical whatever scales are declared; nominal with
 *    --lu-scaling row: bit-identical to nominal (R·J·S is equilibrated);
 *  - SMIB (ESAC7B fault) and IEEE 9: none and nominal trajectories agree
 *    to 1e-8 at tight tolerances;
 *  - a Δω-like state near 0: one atol is sloppy (none) or wasted (none,
 *    atol tightened), nominal with one tolerance is right;
 *  - a root on a small state: the threshold stays in physical units, the
 *    root fires at the same time under both;
 *  - IEEE 39 TR-18 small-signal: eigenvalues, participation factors and
 *    mode shapes invariant, the TR-18 comparison passes under nominal.
 */

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstddef>
#include <format>
#include <limits>
#include <memory>
#include <numbers>
#include <span>
#include <string>
#include <utility>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt/sparse_lu.hpp>
#include <gtopt_stability/dae_solver.hpp>
#include <gtopt_stability/simulation.hpp>
#include <gtopt_stability/small_signal.hpp>

#include "error_of.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;
using gtopt::Index;
using gtopt::stab::test::error_of;
using gtopt::stab::test::load_case;
using gtopt::stab::test::LoadedCase;

namespace
{

using VsDense = std::vector<std::vector<double>>;

struct VsCsc
{
  gtopt::sparse_lu::Pattern pattern {};
  std::vector<double> values {};
};

VsCsc vs_csc_of(const VsDense& a)
{
  const auto n = static_cast<Index>(a.size());
  gtopt::sparse_lu::RawPatternBuilder pb(n);
  std::vector<std::pair<Index, double>> entries;
  for (Index c = 0; c < n; ++c) {
    for (Index r = 0; r < n; ++r) {
      // the diagonal always (a structural pivot even when 0)
      const double v =
          a[static_cast<std::size_t>(r)][static_cast<std::size_t>(c)];
      if (v != 0.0 || r == c) {
        entries.emplace_back(pb.add(r, c), v);
      }
    }
  }
  gtopt::IndexVector<Index> slot;
  VsCsc out {.pattern = pb.finish(slot), .values = {}};
  out.values.assign(static_cast<std::size_t>(out.pattern.nnz()), 0.0);
  for (const auto& [k, v] : entries) {
    out.values[static_cast<std::size_t>(slot[k])] = v;
  }
  return out;
}

/// kappa_1 estimate of `a` factored with `c` (`scales`: the D_c of
/// var_scaling).
double vs_kappa(const VsDense& a,
                const LuConditioning& c,
                std::span<const double> scales = {})
{
  auto m = vs_csc_of(a);
  DaeLinearSolver lu;
  auto cc = c;
  cc.condest = true;
  lu.set_conditioning(cc);
  REQUIRE(lu.setup(m.pattern, "builtin").has_value());
  if (!scales.empty()) {
    lu.set_variable_scales(scales);
  }
  const auto f = lu.factor(m.values);
  REQUIRE_MESSAGE(f.has_value(), error_of(f));
  const auto e = lu.condest();
  REQUIRE_MESSAGE(e.has_value(), error_of(e));
  return e->kappa;
}

/// Exact kappa_1 of a small dense matrix (Gauss-Jordan inverse with
/// partial pivoting).
double vs_exact_kappa1(VsDense a)
{
  const std::size_t n = a.size();
  const auto norm1 = [n](const VsDense& m)
  {
    double best = 0.0;
    for (std::size_t j = 0; j < n; ++j) {
      double s = 0.0;
      for (std::size_t i = 0; i < n; ++i) {
        s += std::abs(m[i][j]);
      }
      best = std::max(best, s);
    }
    return best;
  };
  const double na = norm1(a);
  VsDense inv(n, std::vector<double>(n, 0.0));
  for (std::size_t i = 0; i < n; ++i) {
    inv[i][i] = 1.0;
  }
  for (std::size_t k = 0; k < n; ++k) {
    std::size_t p = k;
    for (std::size_t i = k + 1; i < n; ++i) {
      if (std::abs(a[i][k]) > std::abs(a[p][k])) {
        p = i;
      }
    }
    std::swap(a[k], a[p]);
    std::swap(inv[k], inv[p]);
    const double d = a[k][k];
    for (std::size_t j = 0; j < n; ++j) {
      a[k][j] /= d;
      inv[k][j] /= d;
    }
    for (std::size_t i = 0; i < n; ++i) {
      if (i == k) {
        continue;
      }
      const double f = a[i][k];
      for (std::size_t j = 0; j < n; ++j) {
        a[i][j] -= f * a[k][j];
        inv[i][j] -= f * inv[k][j];
      }
    }
  }
  return na * norm1(inv);
}

/// The unknown named `name` (REQUIRE: present).
VarIdx vs_var(const DaeProblem& p, const std::string& name)
{
  for (int i = 0; i < p.size(); ++i) {
    if (p.var(i).name == name) {
      return VarIdx {i};
    }
  }
  FAIL("no unknown ", name);
  return VarIdx {0};
}

struct VsRun
{
  Trajectory traj {};
  SolverStats stats {};
};

VsRun vs_run(const LoadedCase& c,
             const char* solver,
             double t_end,
             const DaeOptions& dae)
{
  auto sim = Simulation::build(c.net, c.dyn);
  REQUIRE_MESSAGE(sim.has_value(), error_of(sim));
  SimulationOptions opts;
  opts.solver = solver;
  opts.t_end = t_end;
  opts.output_dt = 0.01;
  opts.dae = dae;
  VsRun r;
  auto rep = (*sim)->run(opts, r.traj);
  REQUIRE_MESSAGE(rep.has_value(), error_of(rep));
  r.stats = rep->stats;
  return r;
}

/// max over columns of max_k |a − b| / max(max_k |a|, floor): the
/// deviation relative to each column's own size (inf on a shape
/// mismatch).
double vs_rel_diff(const Trajectory& a, const Trajectory& b, double floor)
{
  if (a.z.size() != b.z.size() || a.z.empty()) {
    return std::numeric_limits<double>::infinity();
  }
  const std::size_t nc = a.z.front().size();
  double worst = 0.0;
  for (std::size_t i = 0; i < nc; ++i) {
    double mag = floor;
    double d = 0.0;
    for (std::size_t k = 0; k < a.z.size(); ++k) {
      if (a.z[k].size() != nc || b.z[k].size() != nc) {
        return std::numeric_limits<double>::infinity();
      }
      mag = std::max(mag, std::abs(a.z[k][i]));
      d = std::max(d, std::abs(a.z[k][i] - b.z[k][i]));
    }
    worst = std::max(worst, d / mag);
  }
  return worst;
}

// ---- toy problems ----------------------------------------------------------

constexpr double k_vs_omega = 2.0 * std::numbers::pi;  ///< 1 Hz
/// the Δω-like state's drive: 10 Hz (its own dynamics, faster than the
/// others', which a properly weighted error test must resolve)
constexpr double k_vs_omega_d = 20.0 * std::numbers::pi;
constexpr double k_vs_dev_amp = 1e-4;  ///< the Δω-like state's drive
constexpr double k_vs_big_amp = 10.0;  ///< a high-gain controller state

/// The amplitude of x' = −x + a sin(ωt) on its periodic solution: the
/// characteristic scale of x.
double vs_amp(double a, double w)
{
  return a / std::hypot(1.0, w);
}

/// The periodic solution of x' = −x + a sin(ωt): a/(1+ω²)(sin − ω cos).
double vs_periodic(double a, double w, double t)
{
  return a / (1.0 + (w * w)) * (std::sin(w * t) - (w * std::cos(w * t)));
}

/// Three first-order lags driven by sines, on their periodic solutions:
/// d (a Δω-like deviation driven at 10 Hz, amplitude 1.6e-6), p (an
/// absolute O(1) state around 1, 1 Hz) and w (a high-gain state around
/// 0, 1 Hz, amplitude 1.6); each declares its amplitude as its scale (p:
/// 1, the excursion of an absolute state, not |p0|).
class VsLags final : public DaeDevice
{
public:
  [[nodiscard]] std::string_view model() const noexcept override
  {
    return "vs_lags";
  }
  [[nodiscard]] const std::string& name() const noexcept override
  {
    return m_name_;
  }
  void declare(DaeProblem& problem) override
  {
    m_d_ = problem.add_var("lags.d", VarKind::differential, 1.0);
    m_p_ = problem.add_var("lags.p", VarKind::differential, 1.0);
    m_w_ = problem.add_var("lags.w", VarKind::differential, 1.0);
    problem.set_var_scale(m_d_, vs_amp(k_vs_dev_amp, k_vs_omega_d));
    problem.set_var_scale(m_w_, vs_amp(k_vs_big_amp, k_vs_omega));
  }
  void residual(double t,
                std::span<const double> z,
                std::span<double> phi) const override
  {
    const double s = std::sin(k_vs_omega * t);
    const double sd = std::sin(k_vs_omega_d * t);
    row(phi, eq_of(m_d_)) += at(z, m_d_) - (k_vs_dev_amp * sd);
    row(phi, eq_of(m_p_)) += at(z, m_p_) - 1.0 - (0.5 * s);
    row(phi, eq_of(m_w_)) += at(z, m_w_) - (k_vs_big_amp * s);
  }
  void jacobian(double /*t*/,
                std::span<const double> /*z*/,
                JacobianSink& jac) const override
  {
    jac.add_unsymmetric(eq_of(m_d_), m_d_, 1.0);
    jac.add_unsymmetric(eq_of(m_p_), m_p_, 1.0);
    jac.add_unsymmetric(eq_of(m_w_), m_w_, 1.0);
  }
  [[nodiscard]] std::expected<void, std::string> initialize(
      std::span<double> z) override
  {
    at(z, m_d_) = exact_d(0.0);
    at(z, m_p_) = exact_p(0.0);
    at(z, m_w_) = exact_w(0.0);
    return {};
  }
  [[nodiscard]] static double exact_d(double t)
  {
    return vs_periodic(k_vs_dev_amp, k_vs_omega_d, t);
  }
  [[nodiscard]] static double exact_p(double t)
  {
    return 1.0 + vs_periodic(0.5, k_vs_omega, t);
  }
  [[nodiscard]] static double exact_w(double t)
  {
    return vs_periodic(k_vs_big_amp, k_vs_omega, t);
  }
  [[nodiscard]] VarIdx d() const noexcept { return m_d_; }
  [[nodiscard]] VarIdx p() const noexcept { return m_p_; }
  [[nodiscard]] VarIdx w() const noexcept { return m_w_; }

private:
  std::string m_name_ {"lags"};
  VarIdx m_d_ {}, m_p_ {}, m_w_ {};
};

/// x = a·sin(t) (a = 1e-3, scale 1e-3) with a root at x = a/2 (a
/// threshold in physical units: t* = π/6), plus an O(1) state.
class VsRootToy final : public DaeDevice
{
public:
  static constexpr double k_amp = 1e-3;

  [[nodiscard]] std::string_view model() const noexcept override
  {
    return "vs_root";
  }
  [[nodiscard]] const std::string& name() const noexcept override
  {
    return m_name_;
  }
  void declare(DaeProblem& problem) override
  {
    m_x_ = problem.add_var("root.x", VarKind::differential, 1.0);
    m_y_ = problem.add_var("root.y", VarKind::differential, 1.0);
    problem.set_var_scale(m_x_, k_amp);
  }
  void residual(double t,
                std::span<const double> z,
                std::span<double> phi) const override
  {
    row(phi, eq_of(m_x_)) += -k_amp * std::cos(t);
    row(phi, eq_of(m_y_)) += at(z, m_y_) - 2.0;
  }
  void jacobian(double /*t*/,
                std::span<const double> /*z*/,
                JacobianSink& jac) const override
  {
    jac.add_unsymmetric(eq_of(m_x_), m_x_, 0.0);
    jac.add_unsymmetric(eq_of(m_y_), m_y_, 1.0);
  }
  [[nodiscard]] std::expected<void, std::string> initialize(
      std::span<double> z) override
  {
    at(z, m_x_) = 0.0;
    at(z, m_y_) = 1.0;
    return {};
  }
  [[nodiscard]] int num_roots() const noexcept override { return 1; }
  void roots(double /*t*/,
             std::span<const double> z,
             std::span<double> g) const override
  {
    g[0] = (0.5 * k_amp) - at(z, m_x_);
  }
  [[nodiscard]] double root_scale(int /*k*/) const override { return k_amp; }
  [[nodiscard]] RootPolicy root_policy(int /*k*/) const override
  {
    return RootPolicy::not_held("one-shot test threshold");
  }
  bool on_root(int /*k*/, double t, std::span<double> /*z*/) override
  {
    if (m_t_hit_ < 0.0) {
      m_t_hit_ = t;
    }
    return false;
  }
  [[nodiscard]] double t_hit() const noexcept { return m_t_hit_; }

private:
  std::string m_name_ {"root"};
  VarIdx m_x_ {}, m_y_ {};
  double m_t_hit_ {-1.0};
};

/// Integrate a finalized one-device problem with bdf to t_end; `at_step`
/// gets (t, z) at every accepted step.  Returns the solver stats.
template<class F>
SolverStats vs_integrate(DaeProblem& problem,
                         const DaeOptions& o,
                         double t_end,
                         F at_step)
{
  const auto n = static_cast<std::size_t>(problem.size());
  std::vector<double> z(n, 0.0);
  std::vector<double> zdot(n, 0.0);
  REQUIRE(problem.initialize(z).has_value());
  problem.derivatives(0.0, z, zdot);
  auto solver = make_dae_solver("bdf");
  const auto su = solver->setup(problem, o);
  REQUIRE_MESSAGE(su.has_value(), error_of(su));
  solver->reinit(0.0, z, zdot);
  const StepObserver obs =
      [&](double /*t_old*/, double t_new, const DaeSolverBackend& s)
  { at_step(t_new, s.state()); };
  double t = 0.0;
  while (t < t_end - 1e-12) {
    auto r = solver->advance(t_end, obs);
    REQUIRE_MESSAGE(r.has_value(), error_of(r));
    t = r->t;
    if (r->root) {
      const auto zm = solver->state_mut();
      (void)problem.on_root(r->root_index.value(), t, zm);
      z.assign(zm.begin(), zm.end());
      problem.derivatives(t, z, zdot);
      solver->reinit(t, z, zdot);
    }
  }
  return solver->stats();
}

struct VsLagErrors
{
  double d {0.0};  ///< max |error| / amplitude
  double p {0.0};
  double w {0.0};
  long steps {0};
};

VsLagErrors vs_lag_errors(const DaeOptions& o)
{
  DaeProblem problem;
  auto dev = std::make_unique<VsLags>();
  const auto* lags = dev.get();
  problem.add_device(std::move(dev));
  REQUIRE(problem.finalize({}, {}).has_value());
  VsLagErrors e;
  const double ad = vs_amp(k_vs_dev_amp, k_vs_omega_d);
  const double ap = vs_amp(0.5, k_vs_omega);
  const double aw = vs_amp(k_vs_big_amp, k_vs_omega);
  const auto st = vs_integrate(
      problem,
      o,
      3.0,
      [&](double t, std::span<const double> z)
      {
        e.d =
            std::max(e.d, std::abs(at(z, lags->d()) - VsLags::exact_d(t)) / ad);
        e.p =
            std::max(e.p, std::abs(at(z, lags->p()) - VsLags::exact_p(t)) / ap);
        e.w =
            std::max(e.w, std::abs(at(z, lags->w()) - VsLags::exact_w(t)) / aw);
      });
  e.steps = st.steps;
  return e;
}

double vs_root_time(VarScaling vs)
{
  DaeProblem problem;
  auto dev = std::make_unique<VsRootToy>();
  const auto* toy = dev.get();
  problem.add_device(std::move(dev));
  REQUIRE(problem.finalize({}, {}).has_value());
  DaeOptions o;
  o.rtol = 1e-8;
  o.atol = 1e-10;
  o.h_max = 0.05;
  o.var_scaling = vs;
  (void)vs_integrate(
      problem, o, 1.0, [](double /*t*/, std::span<const double> /*z*/) {});
  return toy->t_hit();
}

}  // namespace

TEST_CASE("var_scaling: names, power-of-two scales, weights")  // NOLINT
{
  for (const auto s : {VarScaling::none, VarScaling::nominal}) {
    CHECK(parse_var_scaling(var_scaling_name(s)) == s);
  }
  CHECK_FALSE(parse_var_scaling("nominals").has_value());
  CHECK(DaeOptions {}.var_scaling == VarScaling::none);
  // the test hook: none with nominal's weights (atol·s_i)
  CHECK_FALSE(DaeOptions {}.scaled_atol);
  CHECK(weight_scaling(DaeOptions {}) == VarScaling::none);
  CHECK(weight_scaling(DaeOptions {.scaled_atol = true})
        == VarScaling::nominal);
  CHECK(weight_scaling(DaeOptions {.var_scaling = VarScaling::nominal})
        == VarScaling::nominal);
  CHECK_FALSE(newton_lu_conditioning(DaeOptions {}).var_scaling);

  CHECK(scale_pow2(1.0) == 1.0);
  CHECK(scale_pow2(0.25) == 0.25);
  // rounded down: the power of two at or below s
  CHECK(scale_pow2(1e-2) == std::ldexp(1.0, -7));  // 0.64·2^-6
  CHECK(scale_pow2(37.5) == 32.0);
  CHECK(scale_pow2(0.2) == 0.125);  // not 0.25: never above s
  CHECK(scale_pow2(1.5) == 1.0);  // ESAC7B VRI's ki·s_u·T_c
  CHECK(scale_pow2(0x1p-3) == 0x1p-3);  // a power of two is exact
  CHECK(scale_pow2(0.0) == 1.0);
  CHECK(scale_pow2(-3.0) == 1.0);
  CHECK(scale_pow2(std::numeric_limits<double>::quiet_NaN()) == 1.0);
  CHECK(scale_pow2(1e300) == k_scale_max);

  DaeProblem p;
  auto dev = std::make_unique<VsLags>();
  p.add_device(std::move(dev));
  REQUIRE(p.finalize({}, {}).has_value());
  const std::vector<double> z {3e-5, 1.2, -4.0};
  std::vector<double> w_none(3);
  std::vector<double> w_old(3);
  std::vector<double> w_nom(3);
  p.error_weights(z, 1e-4, 1e-6, VarScaling::none, w_none);
  DaeProblem::error_weights(z, 1e-4, 1e-6, w_old);
  CHECK(w_none == w_old);  // bit for bit
  p.error_weights(z, 1e-4, 1e-6, VarScaling::nominal, w_nom);
  for (std::size_t i = 0; i < 3; ++i) {
    const double s = p.var_scale(VarIdx {static_cast<int>(i)});
    // the weight of z̃ = z/s on dz̃ = dz/s: |dz| w_i = |dz̃| / (rtol |z̃| +
    // atol), exactly
    const double wt = 1.0 / ((1e-4 * std::abs(z[i] / s)) + 1e-6);
    CHECK(w_nom[i] * s == wt);
  }
  CHECK(p.var_scale(VarIdx {0}) == std::ldexp(1.0, -20));  // 1.59e-6
  CHECK(p.var_scale(VarIdx {1}) == 1.0);
  CHECK(p.var_scale(VarIdx {2}) == 1.0);  // 1.57
}

TEST_CASE("var_scaling: overrides by unknown and by model.state")  // NOLINT
{
  DaeProblem p;
  p.add_device(std::make_unique<VsLags>());
  REQUIRE(p.finalize({}, {}).has_value());
  const std::vector<VarScaleOverride> by_model {
      {.key = "vs_lags.p", .scale = 4.0},
      {.key = "lags.w", .scale = 0.5},
  };
  REQUIRE(p.apply_var_scale_overrides(by_model).has_value());
  CHECK(p.var_scale(VarIdx {1}) == 4.0);
  CHECK(p.var_scale(VarIdx {2}) == 0.5);
  CHECK(p.var_scale(VarIdx {0}) == std::ldexp(1.0, -20));
  // a new set starts from the declared scales
  REQUIRE(p.apply_var_scale_overrides({}).has_value());
  CHECK(p.var_scale(VarIdx {1}) == 1.0);
  CHECK(p.var_scale(VarIdx {2}) == 1.0);
  const std::vector<VarScaleOverride> unknown {
      {.key = "vs_lags.q", .scale = 2.0}};
  const auto r = p.apply_var_scale_overrides(unknown);
  REQUIRE_FALSE(r.has_value());
  CHECK(error_of(r).contains("vs_lags.q"));
  const std::vector<VarScaleOverride> bad {{.key = "lags.p", .scale = 0.0}};
  CHECK_FALSE(p.apply_var_scale_overrides(bad).has_value());
  CHECK(p.var_scale(VarIdx {1}) == 1.0);  // nothing applied
}

TEST_CASE(
    "var_scaling: an override by name reaches the network unknowns")  // NOLINT
{
  // the bus unknowns "<bus>.vr" / "<bus>.vi" belong to no device: an
  // override by their name is applied like a device unknown's
  const auto c =
      load_case("ieee9_classical/ieee9.json", "ieee9_classical/ieee9.dyn.json");
  auto sim = Simulation::build(c.net, c.dyn);
  REQUIRE_MESSAGE(sim.has_value(), error_of(sim));
  auto& p = (*sim)->problem();
  int bus = -1;
  for (int i = 0; i < p.size() && bus < 0; ++i) {
    if (p.var(i).name.ends_with(".vr")) {
      bus = i;
    }
  }
  REQUIRE(bus >= 0);
  const std::vector<VarScaleOverride> o {
      {.key = p.var(bus).name, .scale = 0.25},
  };
  const auto r = p.apply_var_scale_overrides(o);
  REQUIRE_MESSAGE(r.has_value(), error_of(r));
  CHECK(p.var_scale(VarIdx {bus}) == 0.25);
  // and through a run's options, under nominal
  DaeOptions dae;
  dae.var_scaling = VarScaling::nominal;
  dae.var_scale_overrides = o;
  CHECK(vs_run(c, "bdf", 0.2, dae).traj.z.size() > 1);
}

TEST_CASE("var_scaling: the LU factors R·M·S and solves exactly")  // NOLINT
{
  const VsDense a {
      {4.0, 1e4, 0.0, 2.0},
      {0.5, 3.0, 1.0, 0.0},
      {0.0, -1.0, 5e-3, 1.0},
      {1.0, 0.0, 2.0, 6e2},
  };
  const std::vector<double> b {1.0, -2.0, 0.5, 3.0};
  const std::vector<double> s {std::ldexp(1.0, -7), 32.0, 0.25, 1.0};
  auto m = vs_csc_of(a);
  DaeLinearSolver none;
  REQUIRE(none.setup(m.pattern, "builtin").has_value());
  REQUIRE(none.factor(m.values).has_value());
  std::vector<double> x0 = b;
  REQUIRE(none.solve(x0).has_value());
  for (const auto row : {LuScaling::none, LuScaling::row}) {
    CAPTURE(lu_scaling_name(row));
    DaeLinearSolver lu;
    lu.set_conditioning({.scaling = row, .var_scaling = true});
    REQUIRE(lu.setup(m.pattern, "builtin").has_value());
    lu.set_variable_scales(s);
    REQUIRE(lu.factor(m.values).has_value());
    CHECK(lu.factored_matrix() == "R*M*S");
    REQUIRE(lu.col_scale().size() == s.size());
    for (std::size_t i = 0; i < s.size(); ++i) {
      CHECK(lu.col_scale()[i] == s[i]);
      CHECK(lu.row_scale()[i] > 0.0);
    }
    std::vector<double> x = b;
    REQUIRE(lu.solve(x).has_value());
    for (std::size_t i = 0; i < x.size(); ++i) {
      CHECK(x[i] == doctest::Approx(x0[i]).epsilon(1e-13));
    }
  }
  DaeLinearSolver plain;
  CHECK(plain.factored_matrix() == "M");
}

TEST_CASE(
    "var_scaling: declared scales of the TR-18 machine and PSS1A")  // NOLINT
{
  const auto c = load_case("ieee39_tr18/ieee39_tr18.net.json",
                           "ieee39_tr18/ieee39_tr18.dyn.json");
  auto sim = Simulation::build(c.net, c.dyn);
  REQUIRE_MESSAGE(sim.has_value(), error_of(sim));
  const auto& p = (*sim)->problem();
  CHECK(p.var_scale(vs_var(p, "G07.dw")) == std::ldexp(1.0, -7));
  CHECK(p.var_scale(vs_var(p, "G07.delta")) == 1.0);
  // the probe's nominal scales, exact along the chain and rounded once to
  // the power of two at or below them when stored: Δω 1e-2; f, ll states
  // 1e-2 -> 2^-7; ll_d 1e-2/a1 = 0.083 -> 2^-4; ll output 50·1e-2 = 0.5
  // (||H_ll|| = T1·T3/(T2·T4) = 50); w KS·T5·0.5 = 37.5 -> 32; vss 0.2
  // (VSTMAX) -> 0.125
  CHECK(p.var_scale(vs_var(p, "G07.pss.f")) == std::ldexp(1.0, -7));
  CHECK(p.var_scale(vs_var(p, "G07.pss.f_d")) == std::ldexp(1.0, -7));
  CHECK(p.var_scale(vs_var(p, "G07.pss.ll")) == std::ldexp(1.0, -7));
  CHECK(p.var_scale(vs_var(p, "G07.pss.ll_d")) == std::ldexp(1.0, -4));
  CHECK(p.var_scale(vs_var(p, "G07.pss.w")) == 32.0);
  CHECK(p.var_scale(vs_var(p, "G07.pss.vss")) == 0.125);
}

TEST_CASE(
    "var_scaling: the PSS1A G07 block, R·J·S against J and J·S")  // NOLINT
{
  // the block of J = dphi/dz + M/h on (ll, ll_d, w, vss) of the TR-18
  // G07 PSS, read from the assembled Jacobian
  const auto c = load_case("ieee39_tr18/ieee39_tr18.net.json",
                           "ieee39_tr18/ieee39_tr18.dyn.json");
  auto sim = Simulation::build(c.net, c.dyn);
  REQUIRE_MESSAGE(sim.has_value(), error_of(sim));
  const auto& p = (*sim)->problem();
  const std::vector<VarIdx> vars {
      vs_var(p, "G07.pss.ll"),
      vs_var(p, "G07.pss.ll_d"),
      vs_var(p, "G07.pss.w"),
      vs_var(p, "G07.pss.vss"),
  };
  const auto& pat = p.pattern();
  std::vector<double> jv(static_cast<std::size_t>(pat.nnz()));
  p.jacobian_phi(0.0, (*sim)->initial_state(), jv);
  const auto lu_of = p.lu_of_var();
  const std::size_t n = vars.size();
  VsDense jphi(n, std::vector<double>(n, 0.0));
  std::vector<double> mass(n);
  std::vector<double> s(n);
  for (std::size_t jj = 0; jj < n; ++jj) {
    const auto col = static_cast<Index>(lu_of[vars[jj].pos()]);
    mass[jj] = p.mass(static_cast<int>(vars[jj].pos()));
    s[jj] = p.var_scale(vars[jj]);
    for (Index q = pat.col_ptr[col]; q < pat.col_ptr[col + 1]; ++q) {
      for (std::size_t ii = 0; ii < n; ++ii) {
        if (pat.row_idx[q] == static_cast<Index>(lu_of[vars[ii].pos()])) {
          jphi[ii][jj] = jv[static_cast<std::size_t>(q)];
        }
      }
    }
  }
  // the probe's matrix (G07: T1 .2, T2 .02, T3 .5, T4 .1, T5 = T6 = 10,
  // KS 7.5): q = b2/a2 = 50, k = KS·T5 = 75
  const VsDense probe {
      {0.0, -1.0, 0.0, 0.0},
      {1.0, 0.12, 0.0, 0.0},
      {3675.0, 397.5, 1.0, 0.0},
      {367.5, 39.75, 0.1, 1.0},
  };
  for (std::size_t i = 0; i < n; ++i) {
    for (std::size_t j = 0; j < n; ++j) {
      CAPTURE(i);
      CAPTURE(j);
      CHECK(jphi[i][j] == doctest::Approx(probe[i][j]).epsilon(1e-9));
    }
  }
  CHECK(mass[0] == doctest::Approx(1.0));
  CHECK(mass[1] == doctest::Approx(0.002));
  CHECK(mass[2] == doctest::Approx(10.0));
  CHECK(mass[3] == 0.0);

  // the probe's exact scales and R = 1/row max of J·S: kappa_1 of R·J·S
  // (kappa_2 67–70 in the probe), independent of h
  const std::vector<double> s_exact {1e-2, 1e-2 / 0.12, 37.5, 0.2};
  const std::vector<double> k1_exact {39.5, 40.225, 46.531, 56.225};
  const std::vector<double> hs {1e-5, 1e-3, 1e-2, 1e-1};
  for (std::size_t k = 0; k < hs.size(); ++k) {
    const double h = hs[k];
    CAPTURE(h);
    VsDense j = jphi;
    for (std::size_t i = 0; i < n; ++i) {
      j[i][i] += mass[i] / h;
    }
    // exact R·J·S (probe numbers, kappa_1)
    VsDense rjs = j;
    for (std::size_t i = 0; i < n; ++i) {
      double mx = 0.0;
      for (std::size_t jj = 0; jj < n; ++jj) {
        rjs[i][jj] *= s_exact[jj];
        mx = std::max(mx, std::abs(rjs[i][jj]));
      }
      for (std::size_t jj = 0; jj < n; ++jj) {
        rjs[i][jj] /= mx;
      }
    }
    CHECK(vs_exact_kappa1(rjs) == doctest::Approx(k1_exact[k]).epsilon(0.01));
    // the LU: unscaled, column-only (J·S, internal to this test: not an
    // option) and nominal R·J·S with the declared power-of-two scales
    VsDense js = j;
    for (std::size_t i = 0; i < n; ++i) {
      for (std::size_t jj = 0; jj < n; ++jj) {
        js[i][jj] *= s[jj];
      }
    }
    const double k_none = vs_kappa(j, {});
    const double k_col = vs_kappa(js, {});
    const double k_nom = vs_kappa(j, {.var_scaling = true}, s);
    MESSAGE(std::format("h {:g}: kappa_1 J {:.3e}, J·S {:.3e}, R·J·S {:.1f}",
                        h,
                        k_none,
                        k_col,
                        k_nom));
    CHECK(k_none > 1e5);
    CHECK(k_none < 2e6);
    CHECK(k_col > 2.0 * k_none);  // S alone is worse
    CHECK(k_nom < 100.0);  // 29–40 exact (powers of two)
    CHECK(k_nom > 5.0);
  }
}

TEST_CASE("var_scaling: off is bit-identical whatever the scales")  // NOLINT
{
  const auto c =
      load_case("ieee9_classical/ieee9.json", "ieee9_classical/ieee9.dyn.json");
  DaeOptions dae;
  const auto plain = vs_run(c, "bdf", 2.0, dae);
  // every unknown overridden to 1e-3: read only under nominal
  auto sim = Simulation::build(c.net, c.dyn);
  REQUIRE_MESSAGE(sim.has_value(), error_of(sim));
  for (const auto& v : (*sim)->problem().vars()) {
    dae.var_scale_overrides.push_back({.key = v.name, .scale = 1e-3});
  }
  for (const char* solver : {"bdf", "trap", "cheb"}) {
    CAPTURE(solver);
    DaeOptions d0;
    const auto a = vs_run(c, solver, 2.0, d0);
    const auto b = vs_run(c, solver, 2.0, dae);
    CHECK(b.traj.z == a.traj.z);
    CHECK(b.stats.steps == a.stats.steps);
    CHECK(b.stats.newton_iters == a.stats.newton_iters);
  }
  CHECK(plain.traj.z.size() > 1);
}

TEST_CASE("var_scaling: nominal with lu_scaling row is nominal")  // NOLINT
{
  // R·J·S is already row-equilibrated: the row pass is the identity
  const auto c =
      load_case("ieee9_classical/ieee9.json", "ieee9_classical/ieee9.dyn.json");
  DaeOptions dae;
  dae.var_scaling = VarScaling::nominal;
  dae.newton_condest = true;
  const auto nom = vs_run(c, "bdf", 2.0, dae);
  dae.lu_scaling = LuScaling::row;
  const auto row = vs_run(c, "bdf", 2.0, dae);
  CHECK(row.traj.z == nom.traj.z);
  CHECK(row.stats.newton_iters == nom.stats.newton_iters);
  CHECK(nom.stats.condition.matrix == "R*M*S");
  CHECK(row.stats.condition.matrix == "R*M*S");
}

TEST_CASE("var_scaling: nominal is invariant at its own tolerance")  // NOLINT
{
  // A (asserted).  Under nominal the absolute tolerance of unknown i is
  // atol·s_i; none with the same per-unknown tolerance (scaled_atol, the
  // test hook) integrates the same error test unscaled (J, not R·J·S).
  // Each run at rtol = atol = 1e-10 is compared, column by column, with
  // one reference of the same case (bdf, none, the tightest tolerance of
  // {1e-13, 1e-12, 1e-11} that completes): nominal's error is at most 2
  // times that of none at the same tolerance, plus rtol of the column's
  // size (columns followed to roundoff).  The factor 2 is the spread of
  // the realised error of two runs that both pass the same error test,
  // fixed before any run.
  // B (info, the bench): error vs steps of none and nominal at the same
  // scalar tolerance, 1e-6 / 1e-8 / 1e-10.
  // C (info): nominal vs plain none at one scalar tolerance (nominal is
  // looser by design where s_i > 1, tighter where s_i < 1).
  const auto smib = load_case("openipsl_esac7b/openipsl_esac7b.json",
                              "openipsl_esac7b/openipsl_esac7b.dyn.json");
  const auto ieee9 =
      load_case("ieee9_classical/ieee9.json", "ieee9_classical/ieee9.dyn.json");
  struct Case
  {
    const char* name;
    const LoadedCase* c;
    const char* solver;
    double t_end;
  };
  const std::vector<Case> cases {
      {.name = "SMIB ESAC7B", .c = &smib, .solver = "bdf", .t_end = 3.0},
      {.name = "IEEE 9", .c = &ieee9, .solver = "bdf", .t_end = 2.0},
      {.name = "IEEE 9", .c = &ieee9, .solver = "trap", .t_end = 2.0},
  };
  const auto base = [](double tol)
  {
    DaeOptions dae;
    dae.rtol = tol;
    dae.atol = tol;
    dae.h_fixed = 1e-3;
    // ESAC7B's VR at tight tolerances: Newton corrections at roundoff
    // (DaeOptions roundoff floor), the same in every run
    dae.roundoff_factor = 1e3;
    dae.newton_noise_floor = true;
    return dae;
  };
  // max over the samples of |a − ref| in column i
  const auto col_err =
      [](const Trajectory& a, const Trajectory& ref, std::size_t i)
  {
    double e = 0.0;
    for (std::size_t j = 0; j < ref.z.size(); ++j) {
      e = std::max(e, std::abs(a.z[j][i] - ref.z[j][i]));
    }
    return e;
  };
  for (const auto& k : cases) {
    CAPTURE(k.name);
    CAPTURE(k.solver);
    Trajectory ref;
    bool have_ref = false;
    double ref_rtol = 0.0;
    for (const double r : {1e-13, 1e-12, 1e-11}) {
      auto sim = Simulation::build(k.c->net, k.c->dyn);
      REQUIRE_MESSAGE(sim.has_value(), error_of(sim));
      SimulationOptions opts;
      opts.solver = "bdf";
      opts.t_end = k.t_end;
      opts.output_dt = 0.01;
      opts.dae = base(r);
      Trajectory tr;
      if ((*sim)->run(opts, tr).has_value()) {
        ref = std::move(tr);
        have_ref = true;
        ref_rtol = r;
        break;
      }
    }
    REQUIRE(have_ref);
    const std::size_t nc = ref.z.front().size();
    // A: nominal vs none with atol·s_i
    auto dae = base(1e-10);
    dae.scaled_atol = true;
    const auto same = vs_run(*k.c, k.solver, k.t_end, dae);
    dae.scaled_atol = false;
    const auto none = vs_run(*k.c, k.solver, k.t_end, dae);
    dae.var_scaling = VarScaling::nominal;
    const auto nom = vs_run(*k.c, k.solver, k.t_end, dae);
    REQUIRE(same.traj.z.size() == ref.z.size());
    REQUIRE(none.traj.z.size() == ref.z.size());
    REQUIRE(nom.traj.z.size() == ref.z.size());
    double worst = 0.0;  // max over columns of err_nom / limit
    std::string worst_col;
    double worst_c = 0.0;  // C: err_nom / (2 err_none + floor), info
    std::string worst_c_col;
    for (std::size_t i = 0; i < nc; ++i) {
      double mag = 0.0;
      for (const auto& row : ref.z) {
        mag = std::max(mag, std::abs(row[i]));
      }
      const double e_same = col_err(same.traj, ref, i);
      const double e_none = col_err(none.traj, ref, i);
      const double e_nom = col_err(nom.traj, ref, i);
      const double limit = (2.0 * e_same) + (dae.rtol * mag);
      const std::string col =
          i < ref.names.size() ? ref.names[i] : std::string {};
      CAPTURE(col);
      CHECK(e_nom <= limit);
      if (limit > 0.0 && e_nom / limit > worst) {
        worst = e_nom / limit;
        worst_col = col;
      }
      const double lc = (2.0 * e_none) + (dae.rtol * mag);
      if (lc > 0.0 && e_nom / lc > worst_c) {
        worst_c = e_nom / lc;
        worst_c_col = col;
      }
    }
    MESSAGE(std::format(
        "{} {}: reference rtol {:g}; A worst err_nom / (2 err_none(atol·s) + "
        "rtol·|z|) {:.3f} ({}); C (info) vs plain none {:.3f} ({}); steps "
        "none(atol·s) {} / nominal {} / none {}",
        k.name,
        k.solver,
        ref_rtol,
        worst,
        worst_col,
        worst_c,
        worst_c_col,
        same.stats.steps,
        nom.stats.steps,
        none.stats.steps));
    // B: work-precision at one scalar tolerance (info)
    for (const double tol : {1e-6, 1e-8, 1e-10}) {
      std::string line;
      for (const auto vs : {VarScaling::none, VarScaling::nominal}) {
        auto d = base(tol);
        d.var_scaling = vs;
        const auto r = vs_run(*k.c, k.solver, k.t_end, d);
        double e = 0.0;
        if (r.traj.z.size() == ref.z.size()) {
          for (std::size_t i = 0; i < nc; ++i) {
            e = std::max(e, col_err(r.traj, ref, i));
          }
        }
        line += std::format(" {}: max err {:.3e}, {} steps;",
                            var_scaling_name(vs),
                            e,
                            r.stats.steps);
      }
      MESSAGE(std::format(
          "{} {} work-precision tol {:g}:{}", k.name, k.solver, tol, line));
    }
  }
}

TEST_CASE("var_scaling: one tolerance for a deviation state near 0")  // NOLINT
{
  // d (10 Hz, amplitude 1.6e-6 around 0), p (O(1)), w (amplitude 1.6
  // around 0), one rtol = atol = 1e-6 for all
  DaeOptions o;
  o.rtol = 1e-6;
  o.atol = 1e-6;
  o.h_max = 0.05;
  const auto none = vs_lag_errors(o);
  o.var_scaling = VarScaling::nominal;
  const auto nom = vs_lag_errors(o);
  const double atol_nom = o.atol;  // o.atol is reassigned for tight below
  // none with nominal's per-unknown tolerance atol·s_i (scaled_atol)
  o.var_scaling = VarScaling::none;
  o.scaled_atol = true;
  const auto same = vs_lag_errors(o);
  o.scaled_atol = false;
  // the single atol d needs for every unknown: nominal's smallest
  // absolute tolerance, atol·s_d (s_d the power of two at or below d's
  // amplitude), so that every weight of this run is at least nominal's
  o.var_scaling = VarScaling::none;
  o.atol = 1e-6 * scale_pow2(vs_amp(k_vs_dev_amp, k_vs_omega_d));
  const auto tight = vs_lag_errors(o);
  MESSAGE(std::format(
      "none: d {:.2e} p {:.2e} w {:.2e} ({} steps); nominal: d {:.2e} p "
      "{:.2e} w {:.2e} ({} steps); none atol·s_d: d {:.2e} p {:.2e} w "
      "{:.2e} ({} steps)",
      none.d,
      none.p,
      none.w,
      none.steps,
      nom.d,
      nom.p,
      nom.w,
      nom.steps,
      tight.d,
      tight.p,
      tight.w,
      tight.steps));
  // none, one atol: the steps follow p and w (d's error is below atol
  // whatever its size), d's 10 Hz is not resolved: sloppy
  CHECK(none.d > 10.0 * nom.d);
  CHECK(none.d > 10.0 * none.p);
  // nominal, one tolerance: every state within the accumulated weighted
  // tolerance of its own size.  Per step the local error of x is at most
  // rtol·|x| + atol·s_x (s_x its scale); over the n accepted steps, with
  // no contraction assumed, |error_x| <= n·(rtol·max|x| + atol·s_x),
  // and e.x is |error_x| / amp_x.  d's bound is n·(rtol + atol·s_d /
  // amp_d)·amp_d: relative to rtol·max|d|, whatever p and w do.
  const auto bound = [&](double max_abs, double amp, double s)
  {
    return static_cast<double>(nom.steps)
        * ((o.rtol * max_abs) + (atol_nom * s)) / amp;
  };
  const double ad = vs_amp(k_vs_dev_amp, k_vs_omega_d);
  const double ap = vs_amp(0.5, k_vs_omega);
  const double aw = vs_amp(k_vs_big_amp, k_vs_omega);
  CHECK(nom.d <= bound(ad, ad, scale_pow2(ad)));
  CHECK(nom.p <= bound(1.0 + ap, ap, 1.0));
  CHECK(nom.w <= bound(aw, aw, scale_pow2(aw)));
  // invariance (the IEEE 9 / ESAC7B test applied here): nominal against
  // none at the same per-unknown tolerance atol·s_i, both against the
  // exact periodic solution; per column err_nom <= 2·err_same +
  // rtol·max|x| / amp (e.x is in units of the amplitude: max|d| = amp_d,
  // max|w| = amp_w, max|p| = 1 + amp_p)
  MESSAGE(
      std::format("none at atol·s_i: d {:.2e} p {:.2e} w {:.2e} ({} "
                  "steps)",
                  same.d,
                  same.p,
                  same.w,
                  same.steps));
  CHECK(nom.d <= (2.0 * same.d) + o.rtol);
  CHECK(nom.p <= (2.0 * same.p) + (o.rtol * (1.0 + ap) / ap));
  CHECK(nom.w <= (2.0 * same.w) + o.rtol);
  // none with the atol d needs (every weight at least nominal's): INFO
  // only.  The global error is not monotone in the local tolerance --
  // tolerance proportionality holds only asymptotically and the two runs
  // take different step and order sequences -- so "every weight >=
  // nominal's => error <= 2x nominal's" is not a valid claim (here
  // tight's p/w error is ~5x nominal's in more steps).  Invariance is
  // asserted above.
  MESSAGE(
      std::format("tight / nominal (info): steps {} / {}, d {:.2f}, p "
                  "{:.2f}, w {:.2f}",
                  tight.steps,
                  nom.steps,
                  tight.d / nom.d,
                  tight.p / nom.p,
                  tight.w / nom.w));
}

TEST_CASE("var_scaling: a root threshold stays in physical units")  // NOLINT
{
  const double t_none = vs_root_time(VarScaling::none);
  const double t_nom = vs_root_time(VarScaling::nominal);
  const double t_star = std::numbers::pi / 6.0;  // a sin t = a/2
  CHECK(std::abs(t_none - t_star) < 1e-6);
  CHECK(std::abs(t_nom - t_star) < 1e-6);
  CHECK(std::abs(t_nom - t_none) < 1e-6);
}

TEST_CASE(
    "var_scaling: IEEE 39 TR-18 eigenvalues, participations and shapes "
    "invariant")  // NOLINT
{
  const auto c = load_case("ieee39_tr18/ieee39_tr18.net.json",
                           "ieee39_tr18/ieee39_tr18.dyn.json");
  auto sim = Simulation::build(c.net, c.dyn);
  REQUIRE_MESSAGE(sim.has_value(), error_of(sim));
  const auto& p = (*sim)->problem();
  SmallSignalOptions o {.method = EigenMethod::dense};
  const auto none = small_signal(p, 0.0, (*sim)->initial_state(), o);
  REQUIRE_MESSAGE(none.has_value(), error_of(none));
  o.var_scaling = VarScaling::nominal;
  const auto nom = small_signal(p, 0.0, (*sim)->initial_state(), o);
  REQUIRE_MESSAGE(nom.has_value(), error_of(nom));
  // the common angle's double zero comes out as a complex pair (one mode)
  // or as two real ones, by roundoff: the other modes are the same number,
  // and none of them is unstable
  for (const auto* r : {&*none, &*nom}) {
    const auto zeros = std::ranges::count_if(r->modes, &Mode::reference);
    CHECK(zeros >= 1);
    CHECK(zeros <= 2);
    CHECK(r->modes.back().reference);
    for (const auto& m : r->modes) {
      CAPTURE(m.lambda);
      CHECK(m.damping >= 0.0);
      CHECK(m.reference == (std::abs(m.lambda) < 1e-3));
    }
    SmallSignalOptions low;
    low.damping_max = 0.05;
    CHECK(select_modes(*r, low).empty());
  }
  CHECK(std::ranges::count(nom->modes, false, &Mode::reference)
        == std::ranges::count(none->modes, false, &Mode::reference));
  CHECK(nom->a == none->a);  // the physical A is reported

  SmallSignalOptions sel;
  sel.electromechanical_only = true;
  const auto em = select_modes(*none, sel);
  REQUIRE(em.size() == 9);
  for (const auto i : em) {
    const auto& a = none->modes[i];
    // the nominal mode nearest a
    const auto& b = *std::ranges::min_element(
        nom->modes,
        {},
        [&](const Mode& m) { return std::abs(m.lambda - a.lambda); });
    CAPTURE(a.lambda);
    CHECK(std::abs(b.lambda - a.lambda) <= 1e-8 * std::abs(a.lambda));
    REQUIRE(b.participation.size() == a.participation.size());
    REQUIRE(b.right.size() == a.right.size());
    double dp = 0.0;
    double dv = 0.0;
    for (std::size_t k = 0; k < a.participation.size(); ++k) {
      dp = std::max(dp, std::abs(b.participation[k] - a.participation[k]));
      dv = std::max(dv, std::abs(b.right[k] - a.right[k]));
    }
    CHECK(dp <= 1e-7);  // Σ p = 1: absolute
    CHECK(dv <= 1e-7);  // unit 2-norm, largest component real: physical
    CHECK(b.electromechanical);
  }
  // the TR-18 comparison under nominal (test_ieee39_tr18.cpp's G07 and
  // G01 modes, 0.1 %)
  for (const auto& [re, im] : {std::pair {-2.563322933, 8.670568436},
                               std::pair {-0.498524914, 3.682175460}})
  {
    const std::complex<double> lr {re, im};
    const auto& m = *std::ranges::min_element(
        nom->modes, {}, [&](const Mode& x) { return std::abs(x.lambda - lr); });
    CHECK(std::abs((m.lambda.imag() / im) - 1.0) < 1e-3);
    CHECK(std::abs(m.damping - (-re / std::abs(lr))) < 1e-3);
  }
}

TEST_CASE("var_scaling: nominal with the roundoff floor")  // NOLINT
{
  // ESAC7B at the tolerances that stalled before the floor:
  // VR's Newton corrections are roundoff.  Under nominal the floor is
  // c·eps·max(s_i, σ_i) in z (c·eps·max(1, σ_i/s_i) in z̃): the larger of
  // the characteristic scale and the term magnitude wins; the algebraic
  // weight floor competes with atol·s_i.  Both runs complete and agree.
  const auto c = load_case("openipsl_esac7b/openipsl_esac7b.json",
                           "openipsl_esac7b/openipsl_esac7b.dyn.json");
  DaeOptions dae;
  dae.rtol = 1e-9;
  dae.atol = 1e-11;
  dae.h_max = 5e-3;
  dae.roundoff_factor = 1e3;
  dae.newton_noise_floor = true;
  dae.algebraic_weight_floor = true;
  dae.roundoff_stats = true;
  const auto none = vs_run(c, "bdf", 1.0, dae);
  dae.var_scaling = VarScaling::nominal;
  const auto nom = vs_run(c, "bdf", 1.0, dae);
  const double d = vs_rel_diff(none.traj, nom.traj, 1e-2);
  MESSAGE(
      std::format("ESAC7B floor: none {} steps, nominal {} steps, "
                  "deviation {:.2e}; roundoff samples {} / {}",
                  none.stats.steps,
                  nom.stats.steps,
                  d,
                  none.stats.roundoff_all.count,
                  nom.stats.roundoff_all.count));
  CHECK(d <= 1e-7);
  CHECK(nom.stats.roundoff_all.count > 0);
}
