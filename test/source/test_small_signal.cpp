// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * Small-signal analysis (small_signal.hpp), unit tier:
 *
 *  - a linear test DAE with a known reduced state matrix A = A1 − B D⁻¹ C
 *    (the algebraic elimination through the re-initialisation LU) and a
 *    system with known eigenvalues (dense and shift-invert Arnoldi);
 *  - participation factors summing to 1, ψ v = 1, ψ A = λ ψ, |v| = 1;
 *  - SMIB classical machine (psd_omib) against the analytic swing
 *    eigenvalues 2H s² + D s + ω_b K_s = 0;
 *  - Kundur two-area (TOPS data): dense and Arnoldi agree on every
 *    electromechanical mode, and linearising at t > 0 before the event
 *    gives the t = 0 modes;
 *  - the CSV / Parquet writers.
 */
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <complex>
#include <filesystem>
#include <format>
#include <memory>
#include <numbers>
#include <print>
#include <string>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt/csv_table_writer.hpp>
#include <gtopt_stability/dae_problem.hpp>
#include <gtopt_stability/simulation.hpp>
#include <gtopt_stability/small_signal.hpp>
#include <gtopt_stability/trajectory_output.hpp>

#include "error_of.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::error_of;
using gtopt::stab::test::load_case;

namespace
{

/// x' = A1 x + B y (masses m), 0 = C x + D y: three states, two
/// algebraic unknowns, all coefficients constant.
class LinearDae final : public DaeDevice
{
public:
  using M3 = std::array<std::array<double, 3>, 3>;
  using M32 = std::array<std::array<double, 2>, 3>;
  using M23 = std::array<std::array<double, 3>, 2>;
  using M2 = std::array<std::array<double, 2>, 2>;

  LinearDae(M3 a1, M32 b, M23 c, M2 d, std::array<double, 3> mass)
      : m_a1_(a1)
      , m_b_(b)
      , m_c_(c)
      , m_d_(d)
      , m_mass_(mass)
  {
  }
  [[nodiscard]] std::string_view model() const noexcept override
  {
    return "linear";
  }
  [[nodiscard]] const std::string& name() const noexcept override
  {
    return m_name_;
  }
  void declare(DaeProblem& problem) override
  {
    for (std::size_t i = 0; i < 3; ++i) {
      m_x_[i] = problem.add_var(
          std::format("x{}", i), VarKind::differential, m_mass_[i]);
    }
    for (std::size_t i = 0; i < 2; ++i) {
      m_y_[i] = problem.add_var(std::format("y{}", i), VarKind::algebraic, 0.0);
    }
  }
  void residual(double /*t*/,
                std::span<const double> z,
                std::span<double> phi) const override
  {
    for (std::size_t i = 0; i < 3; ++i) {
      double f = 0.0;
      for (std::size_t j = 0; j < 3; ++j) {
        f += m_a1_[i][j] * z[m_x_[j].pos()];
      }
      for (std::size_t j = 0; j < 2; ++j) {
        f += m_b_[i][j] * z[m_y_[j].pos()];
      }
      phi[m_x_[i].pos()] += -m_mass_[i] * f;
    }
    for (std::size_t i = 0; i < 2; ++i) {
      double g = 0.0;
      for (std::size_t j = 0; j < 3; ++j) {
        g += m_c_[i][j] * z[m_x_[j].pos()];
      }
      for (std::size_t j = 0; j < 2; ++j) {
        g += m_d_[i][j] * z[m_y_[j].pos()];
      }
      phi[m_y_[i].pos()] += g;
    }
  }
  void jacobian(double /*t*/,
                std::span<const double> /*z*/,
                JacobianSink& jac) const override
  {
    for (std::size_t i = 0; i < 3; ++i) {
      for (std::size_t j = 0; j < 3; ++j) {
        jac.add_unsymmetric(eq_of(m_x_[i]), m_x_[j], -m_mass_[i] * m_a1_[i][j]);
      }
      for (std::size_t j = 0; j < 2; ++j) {
        jac.add_unsymmetric(eq_of(m_x_[i]), m_y_[j], -m_mass_[i] * m_b_[i][j]);
      }
    }
    for (std::size_t i = 0; i < 2; ++i) {
      for (std::size_t j = 0; j < 3; ++j) {
        jac.add_unsymmetric(eq_of(m_y_[i]), m_x_[j], m_c_[i][j]);
      }
      for (std::size_t j = 0; j < 2; ++j) {
        jac.add_unsymmetric(eq_of(m_y_[i]), m_y_[j], m_d_[i][j]);
      }
    }
  }
  [[nodiscard]] std::expected<void, std::string> initialize(
      std::span<double> /*z*/) override
  {
    return {};
  }

private:
  std::string m_name_ {"lin"};
  M3 m_a1_;
  M32 m_b_;
  M23 m_c_;
  M2 m_d_;
  std::array<double, 3> m_mass_;
  std::array<VarIdx, 3> m_x_ {};
  std::array<VarIdx, 2> m_y_ {};
};

std::unique_ptr<DaeProblem> linear_problem(const LinearDae::M3& a1,
                                           const LinearDae::M32& b,
                                           const LinearDae::M23& c,
                                           const LinearDae::M2& d)
{
  auto p = std::make_unique<DaeProblem>();
  p->add_device(std::make_unique<LinearDae>(
      a1, b, c, d, std::array<double, 3> {2.0, 1.0, 0.5}));
  auto r = p->finalize({}, {});
  REQUIRE_MESSAGE(r.has_value(), error_of(r));
  return p;
}

bool has_eigenvalue(const SmallSignalResult& r, Complex l, double tol)
{
  return std::ranges::any_of(
      r.modes, [&](const Mode& m) { return std::abs(m.lambda - l) < tol; });
}

/// Σ p = 1, ψ v = 1, |v| = 1 and ψ A = λ ψ (A column-major).
void check_mode_algebra(const Mode& m, std::span<const double> a, double tol)
{
  const std::size_t n = m.right.size();
  REQUIRE(m.left.size() == n);
  REQUIRE(m.participation.size() == n);
  Complex sum {};
  Complex psi_v {};
  double nv = 0.0;
  for (std::size_t k = 0; k < n; ++k) {
    sum += m.participation[k];
    psi_v += m.left[k] * m.right[k];
    nv += std::norm(m.right[k]);
  }
  CHECK(sum.real() == doctest::Approx(1.0).epsilon(tol));
  CHECK(std::abs(sum.imag()) < tol);
  CHECK(psi_v.real() == doctest::Approx(1.0).epsilon(tol));
  CHECK(std::abs(psi_v.imag()) < tol);
  CHECK(std::sqrt(nv) == doctest::Approx(1.0).epsilon(1e-12));
  if (!a.empty()) {
    // ψ A − λ ψ = 0 (left) and A v − λ v = 0 (right)
    double lres = 0.0;
    double rres = 0.0;
    double scale = 0.0;
    for (std::size_t j = 0; j < n; ++j) {
      Complex lj = -m.lambda * m.left[j];
      Complex rj = -m.lambda * m.right[j];
      for (std::size_t i = 0; i < n; ++i) {
        lj += m.left[i] * a[(j * n) + i];
        rj += a[(i * n) + j] * m.right[i];
        scale = std::max(scale, std::abs(a[(j * n) + i]));
      }
      lres = std::max(lres, std::abs(lj));
      rres = std::max(rres, std::abs(rj));
    }
    double lnorm = 0.0;
    for (const auto& x : m.left) {
      lnorm = std::max(lnorm, std::abs(x));
    }
    CHECK(rres < 1e-9 * std::max(1.0, scale));
    CHECK(lres < 1e-9 * std::max(1.0, scale) * std::max(1.0, lnorm));
  }
}

}  // namespace

TEST_CASE("Small-signal: state matrix of a linear DAE with known A")  // NOLINT
{
  const LinearDae::M3 a1 {{
      {-1.0, 0.5, 0.0},
      {0.2, -2.0, 1.0},
      {0.0, 0.3, -0.7},
  }};
  const LinearDae::M32 b {{
      {1.0, 0.0},
      {0.0, 2.0},
      {-1.0, 0.5},
  }};
  const LinearDae::M23 c {{
      {0.4, 0.0, -1.0},
      {0.0, 1.5, 0.2},
  }};
  const LinearDae::M2 d {{
      {2.0, 0.5},
      {-0.3, 1.0},
  }};
  auto p = linear_problem(a1, b, c, d);
  const std::vector<double> z(static_cast<std::size_t>(p->size()), 0.0);
  auto sm = state_matrix(*p, 0.0, z);
  REQUIRE_MESSAGE(sm.has_value(), error_of(sm));
  REQUIRE(sm->states.size() == 3);
  // A = A1 − B D⁻¹ C (the masses cancel: phi_x = −m (A1 x + B y))
  const double det = (d[0][0] * d[1][1]) - (d[0][1] * d[1][0]);
  const LinearDae::M2 dinv {{
      {d[1][1] / det, -d[0][1] / det},
      {-d[1][0] / det, d[0][0] / det},
  }};
  for (std::size_t i = 0; i < 3; ++i) {
    for (std::size_t j = 0; j < 3; ++j) {
      double e = a1[i][j];
      for (std::size_t k = 0; k < 2; ++k) {
        for (std::size_t l = 0; l < 2; ++l) {
          e -= b[i][k] * dinv[k][l] * c[l][j];
        }
      }
      CHECK(sm->a[(j * 3) + i] == doctest::Approx(e).epsilon(1e-13));
    }
  }
  CHECK(sm->factorizations == 1);
  CHECK(sm->solves == 3);

  // the dense analysis on the same point: every mode's algebra
  auto r = small_signal(*p, 0.0, z, {.method = EigenMethod::dense});
  REQUIRE_MESSAGE(r.has_value(), error_of(r));
  CHECK(r->a == sm->a);
  for (const auto& m : r->modes) {
    check_mode_algebra(m, r->a, 1e-12);
  }
}

TEST_CASE(
    "Small-signal: a non-finite Jacobian entry is an error naming the "
    "states")  // NOLINT
{
  // a NaN in A1(1, 2): LAPACK only said "illegal value" (dgeevx info -4);
  // the state matrix must refuse it and name the row and column
  const LinearDae::M3 a1 {{
      {-1.0, 0.5, 0.0},
      {0.2, -2.0, std::nan("")},
      {0.0, 0.3, -0.7},
  }};
  const LinearDae::M32 b {{
      {1.0, 0.0},
      {0.0, 2.0},
      {-1.0, 0.5},
  }};
  const LinearDae::M23 c {{
      {0.4, 0.0, -1.0},
      {0.0, 1.5, 0.2},
  }};
  const LinearDae::M2 d {{
      {2.0, 0.5},
      {-0.3, 1.0},
  }};
  auto p = linear_problem(a1, b, c, d);
  const std::vector<double> z(static_cast<std::size_t>(p->size()), 0.0);
  auto sm = state_matrix(*p, 0.0, z);
  REQUIRE_FALSE(sm.has_value());
  const auto msg = error_of(sm);
  CHECK(msg.find("row 'x1'") != std::string::npos);
  CHECK(msg.find("non-finite") != std::string::npos);
  auto r = small_signal(*p, 0.0, z, {.method = EigenMethod::dense});
  REQUIRE_FALSE(r.has_value());
  CHECK(error_of(r).find("row 'x1'") != std::string::npos);
}

TEST_CASE("Small-signal: known eigenvalues, dense and Arnoldi")  // NOLINT
{
  // x' = A0 x − b y + b cᵀ x, 0 = y − cᵀ x: the elimination gives A0
  // exactly, eigenvalues −1 ± 2j and −3
  const LinearDae::M3 a0 {{
      {-1.0, 2.0, 0.0},
      {-2.0, -1.0, 0.0},
      {0.0, 0.0, -3.0},
  }};
  const std::array<double, 3> bv {0.5, -1.0, 2.0};
  const std::array<double, 3> cv {1.0, 0.25, -0.5};
  LinearDae::M3 a1 = a0;
  for (std::size_t i = 0; i < 3; ++i) {
    for (std::size_t j = 0; j < 3; ++j) {
      a1[i][j] += bv[i] * cv[j];
    }
  }
  const LinearDae::M32 b {{
      {-bv[0], 0.0},
      {-bv[1], 0.0},
      {-bv[2], 0.0},
  }};
  const LinearDae::M23 c {{
      {-cv[0], -cv[1], -cv[2]},
      {0.0, 0.0, 0.0},
  }};
  const LinearDae::M2 d {{
      {1.0, 0.0},
      {0.0, 1.0},
  }};
  auto p = linear_problem(a1, b, c, d);
  const std::vector<double> z(static_cast<std::size_t>(p->size()), 0.0);

  SUBCASE("dense")
  {
    auto r = small_signal(*p, 0.0, z, {.method = EigenMethod::dense});
    REQUIRE_MESSAGE(r.has_value(), error_of(r));
    // one of each conjugate pair: −1 + 2j and −3
    REQUIRE(r->modes.size() == 2);
    CHECK(has_eigenvalue(*r, Complex {-1.0, 2.0}, 1e-12));
    CHECK(has_eigenvalue(*r, Complex {-3.0, 0.0}, 1e-12));
    for (const auto& m : r->modes) {
      check_mode_algebra(m, r->a, 1e-12);
      if (m.lambda.imag() > 0.0) {
        CHECK(m.freq_hz == doctest::Approx(2.0 / (2.0 * std::numbers::pi)));
        CHECK(m.damping == doctest::Approx(1.0 / std::sqrt(5.0)));
      } else {
        CHECK(m.damping == doctest::Approx(1.0));
      }
    }
    // ascending damping
    CHECK(r->modes.front().damping <= r->modes.back().damping);
  }
  SUBCASE("arnoldi: the mode nearest the shift")
  {
    SmallSignalOptions o;
    o.method = EigenMethod::arnoldi;
    o.shift_hz = {2.0 / (2.0 * std::numbers::pi)};
    o.modes_per_shift = 1;
    o.krylov_dim = 3;
    auto r = small_signal(*p, 0.0, z, o);
    REQUIRE_MESSAGE(r.has_value(), error_of(r));
    REQUIRE(!r->modes.empty());
    CHECK(has_eigenvalue(*r, Complex {-1.0, 2.0}, 1e-10));
    auto dense = small_signal(*p, 0.0, z, {.method = EigenMethod::dense});
    REQUIRE_MESSAGE(dense.has_value(), error_of(dense));
    for (const auto& m : r->modes) {
      CHECK(m.residual < 1e-12);
      check_mode_algebra(m, dense->a, 1e-9);
    }
  }
}

TEST_CASE("Small-signal: the reference mode and what is not one")  // NOLINT
{
  const auto dense = [](const LinearDae::M3& a)
  {
    auto p = linear_problem(a, {}, {}, {{{1.0, 0.0}, {0.0, 1.0}}});
    const std::vector<double> z(static_cast<std::size_t>(p->size()), 0.0);
    auto r = small_signal(*p, 0.0, z, {.method = EigenMethod::dense});
    REQUIRE_MESSAGE(r.has_value(), error_of(r));
    return std::move(*r);
  };
  SUBCASE("a slow unstable mode is reported as one")
  {
    // far below any fixed 1e-6, and exact in a diagonal matrix
    const auto r = dense({{
        {1e-9, 0.0, 0.0},
        {0.0, -1.0, 0.0},
        {0.0, 0.0, -2.0},
    }});
    REQUIRE(r.modes.size() == 3);
    CHECK_FALSE(r.modes.front().reference);
    CHECK(r.modes.front().damping == doctest::Approx(-1.0));
  }
  SUBCASE("a zero that roundoff makes positive is the reference")
  {
    // a machine with a governor and no infinite bus: the angle's zero, and
    // 1e-16 left of the terms that cancel in w' / delta (λ = +2.5e-14)
    const auto r = dense({{
        {0.0, 377.0, 0.0},
        {1e-16, 0.0, 1.0},
        {0.0, -3.0, -2.0},
    }});
    REQUIRE(r.modes.size() == 2);
    CHECK(has_eigenvalue(r, Complex {-1.0, std::numbers::sqrt2}, 1e-12));
    CHECK_FALSE(r.modes.front().reference);
    CHECK(r.modes.back().reference);
    CHECK(r.modes.back().damping == 0.0);
  }
  SUBCASE("a repeated time constant is not a zero")
  {
    const auto r = dense({{
        {-0.1, 1.0e5, 0.0},
        {0.0, -0.1, 0.0},
        {0.0, 0.0, -2.0},
    }});
    REQUIRE(r.modes.size() == 3);
    for (const auto& m : r.modes) {
      CHECK_FALSE(m.reference);
      CHECK(m.damping == doctest::Approx(1.0));
    }
  }
}

TEST_CASE(
    "Small-signal: PencilSolver solves the complex shifted system")  // NOLINT
{
  // the rotor-angle row has J_ii = 0: at Re sigma = 0 its pivot is
  // purely imaginary, which the row rotation turns real
  const LinearDae::M3 a1 {{
      {0.0, 377.0, 0.0},
      {-0.1, -0.05, 0.3},
      {0.0, 0.2, -1.0},
  }};
  const LinearDae::M32 b {{
      {0.0, 0.0},
      {1.0, 0.0},
      {0.0, 1.0},
  }};
  const LinearDae::M23 c {{
      {1.0, 0.0, 0.0},
      {0.0, 0.0, 1.0},
  }};
  const LinearDae::M2 d {{
      {-5.0, 1.0},
      {1.0, -4.0},
  }};
  auto p = linear_problem(a1, b, c, d);
  const auto& pat = p->pattern();
  const auto n = static_cast<std::size_t>(pat.n);
  const std::vector<double> z(n, 0.0);
  std::vector<double> jv(static_cast<std::size_t>(pat.nnz()));
  p->jacobian_phi(0.0, z, jv);
  std::vector<double> mass(n, 0.0);
  for (int i = 0; i < p->size(); ++i) {
    if (p->is_differential(VarIdx {i})) {
      mass[static_cast<std::size_t>(
          p->lu_of_var()[static_cast<std::size_t>(i)])] = p->mass(i);
    }
  }
  for (const bool transpose : {false, true}) {
    PencilSolver ps;
    auto s = ps.setup(pat, transpose, "builtin");
    REQUIRE_MESSAGE(s.has_value(), error_of(s));
    const Complex sigma {0.0, 2.0 * std::numbers::pi * 1.1};
    auto f = ps.factor(jv, mass, sigma);
    REQUIRE_MESSAGE(f.has_value(), error_of(f));
    std::vector<Complex> x(n);
    for (std::size_t i = 0; i < n; ++i) {
      x[i] =
          Complex {1.0 + static_cast<double>(i), -0.5 * static_cast<double>(i)};
    }
    const auto b0 = x;
    auto r = ps.solve(x);
    REQUIRE_MESSAGE(r.has_value(), error_of(r));
    CHECK(r.value_or(1.0) < 1e-13);
    // check (J + σM) x = b (or the transpose) directly
    std::vector<Complex> y(n);
    for (gtopt::Index cc = 0; cc < pat.n; ++cc) {
      for (gtopt::Index q = pat.col_ptr[cc]; q < pat.col_ptr[cc + 1]; ++q) {
        const auto rr = static_cast<std::size_t>(pat.row_idx[q]);
        const auto uc = static_cast<std::size_t>(cc);
        const double v = jv[static_cast<std::size_t>(q)];
        if (transpose) {
          y[uc] += v * x[rr];
        } else {
          y[rr] += v * x[uc];
        }
      }
    }
    for (std::size_t i = 0; i < n; ++i) {
      y[i] += sigma * mass[i] * x[i];
      CHECK(std::abs(y[i] - b0[i]) < 1e-12);
    }
  }
}

TEST_CASE(
    "Small-signal: SMIB classical machine vs the analytic swing mode")  // NOLINT
{
  // psd_omib: G102 GENCLS (H 3.148 s, D 2, x'd 0.2995, power swing) on
  // two parallel 0.1 p.u. lines to B101, held by G101 (H = 0: an
  // infinite bus at V1).  P = 0.5 p.u., V1 = 1.05, V2 = 1.04.
  auto c = load_case("psd_omib/omib.json", "psd_omib/omib.dyn.json");
  c.dyn.event_array.clear();
  auto sim = Simulation::build(c.net, c.dyn);
  REQUIRE_MESSAGE(sim.has_value(), error_of(sim));
  const double xl = 0.05;
  const double v1 = 1.05;
  const double v2 = 1.04;
  const double th = std::asin(0.5 * xl / (v1 * v2));
  const Complex V1 {v1, 0.0};
  const Complex V2 = std::polar(v2, th);
  const Complex I2 = (V2 - V1) / Complex {0.0, xl};  // G102's injection
  const Complex E2 = V2 + (Complex {0.0, 0.2995} * I2);
  // G101 (H = 0) is an ideal voltage source at its bus: its x'd does
  // not enter the swing path.
  const Complex E1 = V1;
  const double x = 0.2995 + xl;
  const double ks =
      std::abs(E1) * std::abs(E2) * std::cos(std::arg(E2) - std::arg(E1)) / x;
  const double h = 3.148;
  const double dd = 2.0;
  const double wb = 2.0 * std::numbers::pi * 60.0;
  const double disc = (8.0 * h * wb * ks) - (dd * dd);
  REQUIRE(disc > 0.0);
  const Complex expected {-dd / (4.0 * h), std::sqrt(disc) / (4.0 * h)};

  const auto& prob = (*sim)->problem();
  const auto z0 = (*sim)->initial_state();
  auto r = small_signal(prob, 0.0, z0, {.method = EigenMethod::dense});
  REQUIRE_MESSAGE(r.has_value(), error_of(r));
  // states: G102's δ and Δω (G101, H = 0, is an ideal source)
  REQUIRE(r->states.size() == 2);
  std::println("SMIB swing mode: analytic {:.6f}{:+.6f}j",
               expected.real(),
               expected.imag());
  REQUIRE(r->modes.size() == 1);
  const Mode* swing = &r->modes.front();
  std::println("  gtopt-dynamics {:.6f}{:+.6f}j  f {:.4f} Hz  zeta {:.4f}",
               swing->lambda.real(),
               swing->lambda.imag(),
               swing->freq_hz,
               swing->damping);
  CHECK(swing->lambda.real() == doctest::Approx(expected.real()).epsilon(1e-6));
  CHECK(swing->lambda.imag() == doctest::Approx(expected.imag()).epsilon(1e-6));
  CHECK(swing->electromechanical);
  check_mode_algebra(*swing, r->a, 1e-10);
  // a second-order mode: δ and Δω participate half each
  for (const auto& p : swing->participation) {
    CHECK(p.real() == doctest::Approx(0.5).epsilon(1e-9));
  }

  SUBCASE("arnoldi finds the same mode")
  {
    SmallSignalOptions o;
    o.method = EigenMethod::arnoldi;
    o.shift_hz = {1.5};
    o.modes_per_shift = 1;
    o.krylov_dim = 3;
    auto ra = small_signal(prob, 0.0, z0, o);
    REQUIRE_MESSAGE(ra.has_value(), error_of(ra));
    REQUIRE(!ra->modes.empty());
    const auto& m = ra->modes.front();
    CHECK(std::abs(m.lambda - swing->lambda) < 1e-9);
    CHECK(m.residual < 1e-12);
    check_mode_algebra(m, r->a, 1e-8);
    for (std::size_t k = 0; k < m.participation.size(); ++k) {
      CHECK(std::abs(m.participation[k] - swing->participation[k]) < 1e-8);
    }
  }

  SUBCASE("arnoldi asking for more modes than the system has")
  {
    // default shifts and 12 modes per shift on a 2-state system: the
    // Krylov space fills with the pencil's infinite eigenvalues (the
    // algebraic directions), which must not come back as modes
    SmallSignalOptions o;
    o.method = EigenMethod::arnoldi;
    auto ra = small_signal(prob, 0.0, z0, o);
    REQUIRE_MESSAGE(ra.has_value(), error_of(ra));
    REQUIRE(ra->modes.size() == 1);
    CHECK(std::abs(ra->modes.front().lambda - swing->lambda) < 1e-8);
    for (const auto& m : ra->modes) {
      CHECK(std::abs(m.lambda) < 1e3);
    }
  }
}

TEST_CASE(
    "Small-signal: Kundur two-area, dense vs Arnoldi and t > 0")  // NOLINT
{
  auto c = load_case("kundur_k2a/k2a.json", "kundur_k2a/k2a.dyn.json");
  auto sim = Simulation::build(c.net, c.dyn);
  REQUIRE_MESSAGE(sim.has_value(), error_of(sim));
  const auto& prob = (*sim)->problem();
  const auto z0 = (*sim)->initial_state();
  auto dense = small_signal(prob, 0.0, z0, {.method = EigenMethod::dense});
  REQUIRE_MESSAGE(dense.has_value(), error_of(dense));
  SmallSignalOptions sel;
  sel.electromechanical_only = true;
  const auto em = select_modes(*dense, sel);
  // four machines: two local modes and one inter-area mode
  REQUIRE(em.size() == 3);
  std::println("Kundur k2a (TOPS data, PSS on): electromechanical modes");
  for (const auto i : em) {
    const auto& m = dense->modes[i];
    std::println("  {:.5f}{:+.5f}j  f {:.4f} Hz  zeta {:.4f}  EM ratio {:.2f}",
                 m.lambda.real(),
                 m.lambda.imag(),
                 m.freq_hz,
                 m.damping,
                 m.em_ratio);
    check_mode_algebra(m, dense->a, 1e-9);
    CHECK(m.residual < 1e-12);
  }
  // the inter-area mode is the slowest: ~0.5–0.7 Hz
  const auto slowest = std::ranges::min(
      em,
      [&](std::size_t a, std::size_t b)
      { return dense->modes[a].freq_hz < dense->modes[b].freq_hz; });
  CHECK(dense->modes[slowest].freq_hz > 0.4);
  CHECK(dense->modes[slowest].freq_hz < 0.8);

  SUBCASE("arnoldi finds every electromechanical mode")
  {
    SmallSignalOptions o;
    o.method = EigenMethod::arnoldi;
    auto ar = small_signal(prob, 0.0, z0, o);
    REQUIRE_MESSAGE(ar.has_value(), error_of(ar));
    for (const auto i : em) {
      const auto& md = dense->modes[i];
      const auto it = std::ranges::find_if(
          ar->modes,
          [&](const Mode& m) { return std::abs(m.lambda - md.lambda) < 1e-7; });
      REQUIRE(it != ar->modes.end());
      CHECK(it->electromechanical);
      CHECK(it->residual < 1e-10);
      double dp = 0.0;
      for (std::size_t k = 0; k < md.participation.size(); ++k) {
        dp = std::max(dp, std::abs(it->participation[k] - md.participation[k]));
      }
      CHECK(dp < 1e-6);
    }
  }
  SUBCASE("linearising at t = 0.5 s (before the fault) gives the same modes")
  {
    SimulationOptions run;
    run.dae.rtol = 1e-8;
    run.dae.atol = 1e-10;
    auto at = small_signal_at(**sim, 0.5, run, {.method = EigenMethod::dense});
    REQUIRE_MESSAGE(at.has_value(), error_of(at));
    CHECK(at->t == doctest::Approx(0.5));
    for (const auto i : em) {
      CHECK(has_eigenvalue(*at, dense->modes[i].lambda, 1e-5));
    }
  }
}

TEST_CASE("Small-signal: modes, participation and shapes files")  // NOLINT
{
  auto c = load_case("psd_omib/omib.json", "psd_omib/omib.dyn.json");
  c.dyn.event_array.clear();
  auto sim = Simulation::build(c.net, c.dyn);
  REQUIRE_MESSAGE(sim.has_value(), error_of(sim));
  auto r = small_signal((*sim)->problem(),
                        0.0,
                        (*sim)->initial_state(),
                        {.method = EigenMethod::dense});
  REQUIRE_MESSAGE(r.has_value(), error_of(r));
  SmallSignalOptions sel;
  sel.f_min_hz = 0.1;
  const auto idx = select_modes(*r, sel);
  REQUIRE(idx.size() == 1);
  const auto dir =
      std::filesystem::temp_directory_path()
      / std::format(
          "ss_out_{}",
          std::chrono::steady_clock::now().time_since_epoch().count());
  for (const bool parquet : {false, true}) {
    auto w = write_small_signal(*r, idx, dir, parquet);
    if (parquet && !parquet_available) {
      CHECK(error_of(w).contains("requires Arrow"));
      continue;
    }
    REQUIRE_MESSAGE(w.has_value(), error_of(w));
    const std::string ext = parquet ? ".parquet" : ".csv";
    CHECK(std::filesystem::exists(dir / ("modes" + ext)));
    CHECK(std::filesystem::exists(dir / ("participation" + ext)));
    CHECK(std::filesystem::exists(dir / ("mode_shapes" + ext)));
    CHECK(std::filesystem::exists(dir / ("state_matrix" + ext)));
  }
  // the state matrix: every non-zero entry of A, (row, col) in state order
  {
    auto amat = gtopt::read_csv_strings_file(dir / "state_matrix.csv");
    REQUIRE_MESSAGE(amat.has_value(), error_of(amat));
    const std::size_t nx = r->states.size();
    REQUIRE(r->a.size() == nx * nx);
    const auto nonzero = static_cast<std::size_t>(
        std::ranges::count_if(r->a, [](double v) { return v != 0.0; }));
    REQUIRE(amat->rows.size() == nonzero);
    for (std::size_t q = 0; q < amat->rows.size(); ++q) {
      const auto i = static_cast<std::size_t>(std::stoi(amat->at(q, "row")));
      const auto j = static_cast<std::size_t>(std::stoi(amat->at(q, "col")));
      REQUIRE(i < nx);
      REQUIRE(j < nx);
      CHECK(amat->at(q, "row_state") == r->states[i].name);
      CHECK(amat->at(q, "col_state") == r->states[j].name);
      CHECK(std::stod(amat->at(q, "value"))
            == doctest::Approx(r->a[(j * nx) + i]).epsilon(1e-12));
    }
  }
  // without a dense A (the Arnoldi method): no state_matrix file
  {
    auto ra = *r;
    ra.a.clear();
    const auto dir_a = dir / "arnoldi";
    auto w = write_small_signal(ra, idx, dir_a, /*parquet=*/false);
    REQUIRE_MESSAGE(w.has_value(), error_of(w));
    CHECK(std::filesystem::exists(dir_a / "modes.csv"));
    CHECK_FALSE(std::filesystem::exists(dir_a / "state_matrix.csv"));
  }
  auto modes = gtopt::read_csv_strings_file(dir / "modes.csv");
  REQUIRE_MESSAGE(modes.has_value(), error_of(modes));
  REQUIRE(modes->rows.size() == 1);
  CHECK(std::stod(modes->at(0, "freq_hz"))
        == doctest::Approx(r->modes[idx[0]].freq_hz));
  CHECK(modes->at(0, "electromechanical") == "1");
  auto part = gtopt::read_csv_strings_file(dir / "participation.csv");
  REQUIRE_MESSAGE(part.has_value(), error_of(part));
  CHECK(part->rows.size() == r->states.size());
  double sum = 0.0;
  for (std::size_t i = 0; i < part->rows.size(); ++i) {
    sum += std::stod(part->at(i, "p_re"));
  }
  CHECK(sum == doctest::Approx(1.0).epsilon(1e-9));
  auto shapes = gtopt::read_csv_strings_file(dir / "mode_shapes.csv");
  REQUIRE_MESSAGE(shapes.has_value(), error_of(shapes));
  CHECK(shapes->rows.size() == 1);  // G102 (G101 is an ideal source)
  std::filesystem::remove_all(dir);

  CHECK(parse_eigen_method("dense") == EigenMethod::dense);
  CHECK(parse_eigen_method("arnoldi") == EigenMethod::arnoldi);
  CHECK(parse_eigen_method("auto") == EigenMethod::automatic);
  CHECK_FALSE(parse_eigen_method("qr").has_value());
}
