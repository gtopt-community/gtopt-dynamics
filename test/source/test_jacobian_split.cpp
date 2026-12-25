// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * The S/K split of the DAE Jacobian, by construction.
 *
 * Every device writes its dphi/dz entries through
 * `JacobianSink::add_symmetric` (the reciprocal coupling) or
 * `add_unsymmetric` (one direction only, the complete - greppable - list
 * of the deliberate asymmetries).  `DaeProblem::assemble_split` assembles
 * J = dphi/dz + alpha·M together with S = 0.5·(J + Jᵀ) and
 * K = 0.5·(J − Jᵀ) in the same emission pass; these tests pin the
 * identities against the assembled values: J = S + K exactly (the halves
 * are exact in binary), S exactly symmetric, K exactly skew with a zero
 * diagonal, and S/K equal to the dense 0.5·(J ± Jᵀ) reference.  The k2a
 * case exercises the real devices; the toy problems exercise the masking
 * corners (the one-sided symmetric half sets `skew_dirty`, S stays
 * exact, K documents the deviation).
 */
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <filesystem>
#include <memory>
#include <span>
#include <string>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <vector>

#include <doctest/doctest.h>
#include <gtlu/sparse_lu.hpp>
#include <gtopt_stability/dae_solver.hpp>

#include "error_of.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;
using gtopt::Index;

namespace
{

/// Two differential unknowns with a reciprocal coupling (x1 <-> x2, the
/// symmetric part) read by one algebraic y (one-way, the asymmetric
/// part): J = [[1, -2, 0], [-2, 1, 0], [-1, 0, 1]] on the phi block.
class MutualCascade final : public DaeDevice
{
public:
  [[nodiscard]] std::string_view model() const noexcept override
  {
    return "mutual_cascade";
  }
  [[nodiscard]] const std::string& name() const noexcept override
  {
    return m_name_;
  }
  void declare(DaeProblem& problem) override
  {
    m_x1_ = problem.add_var("x1", VarKind::differential, 1.0);
    m_x2_ = problem.add_var("x2", VarKind::differential, 2.0);
    m_y_ = problem.add_var("y", VarKind::algebraic, 0.0);
  }
  void residual(double /*t*/,
                std::span<const double> z,
                std::span<double> phi) const override
  {
    phi[m_x1_.pos()] += z[m_x1_.pos()] - (2.0 * z[m_x2_.pos()]);
    phi[m_x2_.pos()] += z[m_x2_.pos()] - (2.0 * z[m_x1_.pos()]);
    phi[m_y_.pos()] += z[m_y_.pos()] - z[m_x1_.pos()];
  }
  void jacobian(double /*t*/,
                std::span<const double> /*z*/,
                JacobianSink& jac) const override
  {
    jac.add_unsymmetric(eq_of(m_x1_), m_x1_, 1.0);
    jac.add_unsymmetric(eq_of(m_x2_), m_x2_, 1.0);
    jac.add_symmetric(eq_of(m_x1_), m_x2_, -2.0);
    jac.add_unsymmetric(eq_of(m_y_), m_y_, 1.0);
    jac.add_unsymmetric(eq_of(m_y_), m_x1_, -1.0);
  }
  [[nodiscard]] std::expected<void, std::string> initialize(
      std::span<double> /*z*/) override
  {
    return {};
  }

private:
  std::string m_name_ {"mc"};
  VarIdx m_x1_ {};
  VarIdx m_x2_ {};
  VarIdx m_y_ {};
};

/// A problem of three `MutualCascade`-style unknowns, assembled and
/// split; the dense references are built from the assembled J itself.
struct SplitToy
{
  DaeProblem problem {};
  std::vector<double> a {};
  std::vector<double> s {};
  std::vector<double> k {};

  explicit SplitToy(bool frozen_x2 = false)
  {
    problem.add_device(std::make_unique<MutualCascade>());
    REQUIRE(problem.finalize({}, {}).has_value());
    if (frozen_x2) {
      problem.freeze_var(VarIdx {1}, 0.0);
    }
    const auto nnz_s =
        static_cast<std::size_t>(problem.split_pattern_s().col_ptr[problem.size()]);
    const auto nnz_k =
        problem.split_pattern_k().col_ptr.empty()
            ? std::size_t {0}
            : static_cast<std::size_t>(
                  problem.split_pattern_k().col_ptr[problem.size()]);
    a.assign(static_cast<std::size_t>(problem.pattern().col_ptr[problem.size()]),
             0.0);
    s.assign(nnz_s, 0.0);
    k.assign(nnz_k, 0.0);
    const std::vector<double> z(static_cast<std::size_t>(problem.size()), 0.0);
    problem.assemble_split(AssemblyMode::step,
                           0.0,
                           z,
                           3.0,
                           a,
                           s,
                           k);
  }

  /// The assembled J dense (unknown order).
  [[nodiscard]] std::vector<double> dense_a() const
  {
    const auto n = static_cast<std::size_t>(problem.size());
    std::vector<double> d(n * n, 0.0);
    for (Index c = 0; c < problem.size(); ++c) {
      const auto var = static_cast<std::size_t>(
          problem.var_of_lu(c));
      for (Index q = problem.pattern().col_ptr[c];
           q < problem.pattern().col_ptr[c + 1];
           ++q) {
        const auto row = static_cast<std::size_t>(
            problem.var_of_lu(problem.pattern().row_idx[q]));
        d[row * n + var] = a[static_cast<std::size_t>(q)];
      }
    }
    return d;
  }
};

}  // namespace

TEST_CASE("S/K split: exact identities on the toy problem")  // NOLINT
{
  SplitToy toy {};
  REQUIRE(!toy.problem.skew_dirty());
  const auto n = static_cast<std::size_t>(toy.problem.size());
  const auto a = toy.dense_a();

  // the split patterns in unknown order
  std::vector<double> sd(n * n, 0.0);
  std::vector<double> kd(n * n, 0.0);
  for (Index c = 0; c < toy.problem.size(); ++c) {
    const auto var = static_cast<std::size_t>(
        toy.problem.var_of_lu(c));
    for (Index q = toy.problem.split_pattern_s().col_ptr[c];
         q < toy.problem.split_pattern_s().col_ptr[c + 1];
         ++q) {
      const auto row = static_cast<std::size_t>(
          toy.problem.var_of_lu(toy.problem.split_pattern_s().row_idx[q]));
      sd[row * n + var] = toy.s[static_cast<std::size_t>(q)];
    }
    if (!toy.problem.split_pattern_k().col_ptr.empty()) {
      for (Index q = toy.problem.split_pattern_k().col_ptr[c];
           q < toy.problem.split_pattern_k().col_ptr[c + 1];
           ++q) {
        const auto row = static_cast<std::size_t>(
            toy.problem.var_of_lu(toy.problem.split_pattern_k().row_idx[q]));
        kd[row * n + var] = toy.k[static_cast<std::size_t>(q)];
      }
    }
  }

  for (std::size_t i = 0; i < n; ++i) {
    for (std::size_t j = 0; j < n; ++j) {
      const auto aij = a[i * n + j];
      // J = S + K exactly: the halves are exact in binary
      CHECK(sd[i * n + j] + kd[i * n + j] == aij);
      // S = 0.5·(J + Jᵀ), K = 0.5·(J − Jᵀ) (the toy values are dyadic:
      // the references are exact too)
      CHECK(sd[i * n + j] == 0.5 * (aij + a[j * n + i]));
      CHECK(kd[i * n + j] == 0.5 * (aij - a[j * n + i]));
      if (i == j) {
        CHECK(kd[i * n + j] == 0.0);
      }
    }
  }
  // mass terms: x1 (m = 1) and x2 (m = 2) carry alpha·M on the diagonal
  CHECK(a[0 * n + 0] == 1.0 + 3.0);
  CHECK(a[1 * n + 1] == 1.0 + 6.0);
  CHECK(a[2 * n + 2] == 1.0);  // algebraic y: no mass term
}

TEST_CASE("S/K split: one-sided masking is flagged, S stays exact")  // NOLINT
{
  SplitToy frozen {true};
  REQUIRE(frozen.problem.skew_dirty());
  const auto n = static_cast<std::size_t>(frozen.problem.size());
  const auto a = frozen.dense_a();
  // S = 0.5·(J + Jᵀ) holds even where the masking broke the pair
  for (Index c = 0; c < frozen.problem.size(); ++c) {
    const auto var =
        static_cast<std::size_t>(frozen.problem.var_of_lu(c));
    for (Index q = frozen.problem.split_pattern_s().col_ptr[c];
         q < frozen.problem.split_pattern_s().col_ptr[c + 1];
         ++q) {
      const auto row = static_cast<std::size_t>(
          frozen.problem.var_of_lu(
              frozen.problem.split_pattern_s().row_idx[q]));
      const double sij = frozen.s[static_cast<std::size_t>(q)];
      CHECK(sij == 0.5 * (a[row * n + var] + a[var * n + row]));
    }
  }
}

TEST_CASE("S/K split: cen, the optional real grid" * doctest::skip(  // NOLINT
              std::getenv("GTOPT_DYN_CEN_NET") == nullptr))
{
  // Optional: the SEN case lives outside the repository.  With
  // GTOPT_DYN_CEN_NET / GTOPT_DYN_CEN_DYN pointing at its files this
  // checks the identities sparse (n = 11987: no dense reference).
  const char* net_env = std::getenv("GTOPT_DYN_CEN_NET");
  const char* dyn_env = std::getenv("GTOPT_DYN_CEN_DYN");
  REQUIRE(net_env != nullptr);
  REQUIRE(dyn_env != nullptr);
  auto net = load_network_case(std::filesystem::path {net_env});
  auto dyn = load_dynamic_system(std::filesystem::path {dyn_env});
  REQUIRE_MESSAGE(net.has_value(), gtopt::stab::test::error_of(net));
  REQUIRE_MESSAGE(dyn.has_value(), gtopt::stab::test::error_of(dyn));
  auto sim = Simulation::build(*net, *dyn);
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  auto& pb = (*sim)->problem();
  const auto n = pb.size();
  CAPTURE(n);
  const auto nnz_a = static_cast<std::size_t>(pb.pattern().col_ptr[n]);
  const auto nnz_s =
      static_cast<std::size_t>(pb.split_pattern_s().col_ptr[n]);
  const auto nnz_k = pb.split_pattern_k().col_ptr.empty()
      ? std::size_t {0}
      : static_cast<std::size_t>(pb.split_pattern_k().col_ptr[n]);
  CAPTURE(nnz_a);
  CAPTURE(nnz_s);
  CAPTURE(nnz_k);

  std::vector<double> a(nnz_a, 0.0);
  std::vector<double> s(nnz_s, 0.0);
  std::vector<double> k(nnz_k, 0.0);
  const std::vector<double> z((*sim)->initial_state().begin(),
                              (*sim)->initial_state().end());
  pb.assemble_split(AssemblyMode::step, 0.0, z, 200.0, a, s, k);

  // A's values by (row, col) in LU coordinates, for the reference
  std::unordered_map<long long, double> aval;
  for (Index c = 0; c < n; ++c) {
    for (Index q = pb.pattern().col_ptr[c]; q < pb.pattern().col_ptr[c + 1];
         ++q) {
      aval[(static_cast<long long>(pb.pattern().row_idx[static_cast<std::size_t>(q)])
            << 32)
           | static_cast<long long>(c)] =
          a[static_cast<std::size_t>(q)];
    }
  }
  auto a_at = [&](long long r, long long c) -> double {
    const auto it = aval.find((r << 32) | c);
    return it == aval.end() ? 0.0 : it->second;
  };
  double scale = 0.0;
  for (const double v : a) {
    scale = std::max(scale, std::abs(v));
  }
  const double tol = 8.0 * std::numeric_limits<double>::epsilon() * scale;
  CAPTURE(scale);
  long checked = 0;
  // NOTE: a_at is keyed by LU coordinates (the patterns are LU-ordered);
  // no var_of conversion on the lookup path.
  auto check_pattern = [&](const gtlu::Pattern& pat,
                           const std::vector<double>& vals,
                           bool skew) {
    for (Index c = 0; c < n; ++c) {
      for (Index q = pat.col_ptr[c]; q < pat.col_ptr[c + 1]; ++q) {
        const Index qr = pat.row_idx[static_cast<std::size_t>(q)];
        const double v = vals[static_cast<std::size_t>(q)];
        const double arc = a_at(static_cast<long long>(qr),
                                static_cast<long long>(c));
        const double acr = a_at(static_cast<long long>(c),
                                static_cast<long long>(qr));
        if (skew) {
          CHECK(std::abs(v - 0.5 * (arc - acr)) <= tol);
        } else {
          CHECK(std::abs(v - 0.5 * (arc + acr)) <= tol);
        }
        ++checked;
      }
    }
  };
  check_pattern(pb.split_pattern_s(), s, false);
  if (nnz_k > 0) {
    check_pattern(pb.split_pattern_k(), k, true);
  }
  // J = S + K exactly, at A's own positions
  for (Index c = 0; c < n; ++c) {
    for (Index q = pb.pattern().col_ptr[c]; q < pb.pattern().col_ptr[c + 1];
         ++q) {
      const double arc = a[static_cast<std::size_t>(q)];
      double ssum = 0.0;
      for (Index q2 = pb.split_pattern_s().col_ptr[c];
           q2 < pb.split_pattern_s().col_ptr[c + 1];
           ++q2) {
        if (pb.split_pattern_s().row_idx[static_cast<std::size_t>(q2)]
            == pb.pattern().row_idx[static_cast<std::size_t>(q)]) {
          ssum = s[static_cast<std::size_t>(q2)];
          break;
        }
      }
      double ksum = 0.0;
      if (nnz_k > 0) {
        for (Index q2 = pb.split_pattern_k().col_ptr[c];
             q2 < pb.split_pattern_k().col_ptr[c + 1];
             ++q2) {
          if (pb.split_pattern_k().row_idx[static_cast<std::size_t>(q2)]
              == pb.pattern().row_idx[static_cast<std::size_t>(q)]) {
            ksum = k[static_cast<std::size_t>(q2)];
            break;
          }
        }
      }
      // mismo redondeo de absorcion que en el test k2a (ver alli)
      CHECK(std::abs(arc - (ssum + ksum)) <= tol);
    }
  }
  CHECK(checked > 0);
}

TEST_CASE("S/K split: k2a, the real devices")  // NOLINT
{
  auto c = gtopt::stab::test::load_case("kundur_k2a/k2a.json",
                                        "kundur_k2a/k2a.dyn.json");
  auto sim = Simulation::build(c.net, c.dyn);
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  auto& pb = (*sim)->problem();
  const auto n = pb.size();
  CAPTURE(n);
  const auto nnz_a =
      static_cast<std::size_t>(pb.pattern().col_ptr[n]);
  const auto nnz_s =
      static_cast<std::size_t>(pb.split_pattern_s().col_ptr[n]);
  const auto nnz_k = pb.split_pattern_k().col_ptr.empty()
      ? std::size_t {0}
      : static_cast<std::size_t>(pb.split_pattern_k().col_ptr[n]);
  CAPTURE(nnz_a);
  CAPTURE(nnz_s);
  CAPTURE(nnz_k);
  // the asymmetric share: K holds the symmetrised unsymmetric entries
  CHECK(nnz_k < nnz_a);

  std::vector<double> a(nnz_a, 0.0);
  std::vector<double> s(nnz_s, 0.0);
  std::vector<double> k(nnz_k, 0.0);
  const std::vector<double> z((*sim)->initial_state().begin(),
                              (*sim)->initial_state().end());
  // a BDF-like leading coefficient
  pb.assemble_split(AssemblyMode::step, 0.0, z, 200.0, a, s, k);
  REQUIRE(!pb.skew_dirty());
  {
    // bisect: the split's A must equal a plain assemble
    std::vector<double> a2(nnz_a, 0.0);
    pb.assemble(AssemblyMode::step, 0.0, z, 200.0, a2);
    for (std::size_t i = 0; i < nnz_a; ++i) {
      if (a[i] != a2[i]) {
        std::fprintf(stderr,
                     "A-SPLIT-MISMATCH slot %zu: split %.17g plain %.17g\n",
                     i,
                     a[i],
                     a2[i]);
        CHECK(false);
        break;
      }
    }
  }

  // dense references in unknown order (n = 82: dense is trivial)
  const auto nu = static_cast<std::size_t>(n);
  std::vector<double> ad(nu * nu, 0.0);
  std::vector<double> sd(nu * nu, 0.0);
  std::vector<double> kd(nu * nu, 0.0);
  for (Index c = 0; c < n; ++c) {
    const auto var =
        static_cast<std::size_t>(pb.var_of_lu(c));
    for (Index q = pb.pattern().col_ptr[c]; q < pb.pattern().col_ptr[c + 1];
         ++q) {
      const auto row =
          static_cast<std::size_t>(pb.var_of_lu(pb.pattern().row_idx[q]));
      ad[row * nu + var] = a[static_cast<std::size_t>(q)];
    }
    for (Index q = pb.split_pattern_s().col_ptr[c];
         q < pb.split_pattern_s().col_ptr[c + 1];
         ++q) {
      const auto row = static_cast<std::size_t>(
          pb.var_of_lu(pb.split_pattern_s().row_idx[q]));
      sd[row * nu + var] = s[static_cast<std::size_t>(q)];
    }
    if (nnz_k > 0) {
      for (Index q = pb.split_pattern_k().col_ptr[c];
           q < pb.split_pattern_k().col_ptr[c + 1];
           ++q) {
        const auto row = static_cast<std::size_t>(
            pb.var_of_lu(pb.split_pattern_k().row_idx[q]));
        kd[row * nu + var] = k[static_cast<std::size_t>(q)];
      }
    }
  }

  double scale = 0.0;
  for (const double v : ad) {
    scale = std::max(scale, std::abs(v));
  }
  CAPTURE(scale);
  const double tol = 4.0 * std::numeric_limits<double>::epsilon() * scale;
  for (std::size_t i = 0; i < nu; ++i) {
    for (std::size_t j = 0; j < nu; ++j) {
      // J = S + K: las mitades son exactas, pero la suma final
      // redondea cuando el espejo absorbe (|a_cr| >> |a_rc|); las
      // identidades contra 0.5·(J ± Jᵀ) son exactas (el half no cambia
      // el redondeo de la suma)
      CHECK(std::abs(ad[i * nu + j] - (sd[i * nu + j] + kd[i * nu + j]))
            <= tol);
      CHECK(std::abs(sd[i * nu + j] - 0.5 * (ad[i * nu + j] + ad[j * nu + i]))
            <= tol);
      CHECK(std::abs(kd[i * nu + j] - 0.5 * (ad[i * nu + j] - ad[j * nu + i]))
            <= tol);
    }
  }
  // S exactly symmetric, K exactly skew (the halves land in the same
  // order on both sides), K's diagonal exactly 0
  for (std::size_t i = 0; i < nu; ++i) {
    for (std::size_t j = 0; j < nu; ++j) {
      CHECK(sd[i * nu + j] == sd[j * nu + i]);
      CHECK(kd[i * nu + j] == -kd[j * nu + i]);
    }
  }
}
