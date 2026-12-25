// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * exciter_field_vl: analytic Jacobian vs central finite differences with
 * the ESAC1A and EXAC1 parameter sets (OpenIPSL PSS/E SMIB tests) on
 * GENROU 2 of the synthetic every-model case, at several operating
 * points: the steady state and a perturbed point (VE free), and each
 * root of the device forced (VE = VEMAX = 1e3, VE = 0, the regulator
 * limits, the take-over gates), unperturbed and perturbed.
 *
 * Every entry is compared with a sweep of central-difference steps
 * h = s·max(1, |z_j|), s = 1e-3 .. 1e-8 (fd_sweep_mismatches, the
 * checker of check_fd, there with k_fd_steps = 1e-4 .. 1e-7 at 1e-5):
 * it passes when one step agrees to 1e-6 relative; a wrong analytic
 * entry agrees at no step.  One fixed step cannot serve every
 * entry: with VE forced to its 1e3 bound, VFE = (KE + SE(VE))·VE is
 * ~6e4 and the rows that read it through the rate feedback (ESAC1A VA,
 * EXAC1 VR) are ~4e6 (EXAC1's forced gates feed ±1e4 into VR: the same),
 * so the centred difference at h = 1e-6 carries a rounding error of
 * ~eps·|phi_i| / h ≈ 1e-4..1e-3 absolute (the 1.2e-5..7.5e-5 relative
 * mismatches check_fd had with that fixed step), shrinking as h grows to
 * 1e-3, where FD and analytic agree to ~1e-7.  At a kink (VE = 0: EFD = VE
 * below, VE·FEX(KC·IFD/VE) = 0 above) the analytic entry is one of the
 * one-sided differences, as in check_fd.
 *
 * The checker itself: at that VE = 1e3 point it passes where its old
 * fixed step alone fails, and it catches +1e-3 relative injected in one
 * analytic entry (the VA row's largest, and the exciter_field_vl entry
 * d (VE − s) / d s at the steady state), that entry alone.
 */
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <expected>
#include <format>
#include <memory>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt_stability/dae_problem.hpp>
#include <gtopt_stability/simulation.hpp>

#include "error_of.hpp"
#include "jacobian_fd.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;

namespace
{

/// k_all with ESAC1A (`exac1` false) or EXAC1 on GENROU 2 (its IEEET1
/// and STAB1 removed), the OpenIPSL PSS/E SMIB parameters
/// (cases/openipsl_psse/{esac1a,exac1}.dyn.json).
std::expected<std::unique_ptr<Simulation>, std::string> build_ac1(bool exac1)
{
  auto net = parse_network_case(gtopt::stab::test::k_all_net);
  auto dyn = parse_dynamic_system(gtopt::stab::test::k_all_dyn);
  REQUIRE(net.has_value());
  REQUIRE(dyn.has_value());
  std::erase_if(dyn->ieeet1_array,
                [](const auto& e) { return e.generator == Uid {2}; });
  std::erase_if(dyn->stab1_array,
                [](const auto& e) { return e.generator == Uid {2}; });
  if (exac1) {
    dyn->exac1_array.push_back({
        .uid = Uid {1},
        .name = "ac",
        .generator = Uid {2},
        .tr = 0.004,
        .tb = 0.004,
        .tc = 0.004,
        .ka = 400.0,
        .ta = 0.02,
        .vrmax = 9.0,
        .vrmin = -5.43,
        .te = 0.8,
        .kf = 0.03,
        .tf = 1.0,
        .kc = 0.2,
        .kd = 0.48,
        .ke = 1.0,
        .e1 = 5.25,
        .se1 = 0.03,
        .e2 = 7.0,
        .se2 = 0.1,
    });
  } else {
    dyn->esac1a_array.push_back({
        .uid = Uid {1},
        .name = "ac",
        .generator = Uid {2},
        .tr = 0.04,
        .tb = 2.0,
        .tc = 10.0,
        .ka = 400.0,
        .ta = 0.02,
        .vamax = 9.0,
        .vamin = -5.34,
        .te = 0.8,
        .kf = 0.03,
        .tf = 1.0,
        .kc = 0.2,
        .kd = 0.48,
        .ke = 1.0,
        .e1 = 5.25,
        .se1 = 0.03,
        .e2 = 7.0,
        .se2 = 0.1,
        .vrmax = 3.0,
        .vrmin = -3.0,
    });
  }
  return Simulation::build(*net, *dyn);
}

/// The sweep of this test: wider than k_fd_steps, at 1e-6 relative.
constexpr std::array<double, 6> k_wide_steps {
    1e-3, 1e-4, 1e-5, 1e-6, 1e-7, 1e-8};

/// Entries of jacobian_phi at (0, z) that no step of k_wide_steps
/// matches to `rel` (one-sided at a kink), listed as MESSAGEs.
int sweep_mismatches(const DaeProblem& pb, std::vector<double> z, double rel)
{
  const auto jac = gtopt::stab::test::dense_jacobian(pb, z, 0.0);
  const auto bad = gtopt::stab::test::fd_sweep_mismatches(
      pb, jac, std::move(z), 0.0, rel, /*kinks=*/true, k_wide_steps);
  for (std::size_t m = 0; m < std::min<std::size_t>(bad.size(), 20); ++m) {
    const auto& e = bad[m];
    MESSAGE(std::format("d phi[{}] / d {}: analytic {} fd(h=1e-6) {}{}",
                        pb.var(static_cast<int>(e.row)).name,
                        pb.var(static_cast<int>(e.col)).name,
                        e.analytic,
                        e.fd,
                        e.in_pattern ? "" : " (not in pattern)"));
  }
  return static_cast<int>(bad.size());
}

/// Index of the unknown called `name` (-1: none).
int var_named(const DaeProblem& pb, std::string_view name)
{
  for (int i = 0; i < pb.size(); ++i) {
    if (pb.var(i).name == name) {
      return i;
    }
  }
  return -1;
}

/// Deterministic pseudo-random relative moves of size `scale`.
void perturb(std::vector<double>& z, double scale)
{
  for (std::size_t i = 0; i < z.size(); ++i) {
    z[i] += scale * std::sin((1.7 * static_cast<double>(i)) + 0.3)
        * std::max(0.1, std::abs(z[i]));
  }
}

constexpr double k_rel = 1e-6;

void check_ac1(bool exac1)
{
  CAPTURE(exac1);
  // VE free: the steady state and a perturbed point (modes re-evaluated)
  {
    auto sim = build_ac1(exac1);
    REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
    auto& pb = (*sim)->problem();
    std::vector<double> z((*sim)->initial_state().begin(),
                          (*sim)->initial_state().end());
    CHECK(sweep_mismatches(pb, z, k_rel) == 0);
    perturb(z, 0.003);
    (void)pb.update_modes(0.0, z);
    CHECK(sweep_mismatches(pb, z, k_rel) == 0);
  }
  // each root of the device forced: the VE limits (VE = VEMAX = 1e3,
  // VE = 0) and the regulator's; at the forced point and perturbed in
  // the same mode
  auto s0 = build_ac1(exac1);
  REQUIRE_MESSAGE(s0.has_value(), gtopt::stab::test::error_of(s0));
  const int nr = (*s0)->problem().num_roots();
  int forced = 0;
  for (int k = 0; k < nr; ++k) {
    auto sim = build_ac1(exac1);
    REQUIRE(sim.has_value());
    auto& pb = (*sim)->problem();
    const auto [dev, local] = pb.root_owner(RootIdx {k});
    REQUIRE(dev != nullptr);
    if (dev->name() != "ac") {
      continue;
    }
    CAPTURE(local);
    std::vector<double> z((*sim)->initial_state().begin(),
                          (*sim)->initial_state().end());
    if (!pb.on_root(RootIdx {k}, 0.0, z)) {
      continue;
    }
    ++forced;
    CHECK(sweep_mismatches(pb, z, k_rel) == 0);
    perturb(z, 1e-3);
    CHECK(sweep_mismatches(pb, z, k_rel) == 0);
  }
  // ESAC1A: VA (2), VE (2); EXAC1: VR (2), VE (2); the release roots
  // that do not switch from the initial mode are skipped
  CHECK(forced >= 3);
}

}  // namespace

TEST_CASE("exciter_field_vl: Jacobian vs central FD, ESAC1A / EXAC1")  // NOLINT
{
  SUBCASE("ESAC1A")
  {
    check_ac1(/*exac1=*/false);
  }
  SUBCASE("EXAC1")
  {
    check_ac1(/*exac1=*/true);
  }
}

TEST_CASE(  // NOLINT
    "FD Jacobian checker: rounding passes, an injected error is caught")
{
  using gtopt::stab::test::dense_jacobian;
  using gtopt::stab::test::fd_sweep_mismatches;
  // ESAC1A with VE forced to its upper root, VE = VEMAX = 1e3: the VA
  // row carries terms of ~4e6
  auto s0 = build_ac1(/*exac1=*/false);
  REQUIRE_MESSAGE(s0.has_value(), gtopt::stab::test::error_of(s0));
  const int nr = (*s0)->problem().num_roots();
  bool found = false;
  for (int k = 0; k < nr && !found; ++k) {
    auto sim = build_ac1(/*exac1=*/false);
    REQUIRE(sim.has_value());
    auto& pb = (*sim)->problem();
    const auto [dev, local] = pb.root_owner(RootIdx {k});
    REQUIRE(dev != nullptr);
    std::vector<double> z((*sim)->initial_state().begin(),
                          (*sim)->initial_state().end());
    const int ve = var_named(pb, "ac.ve");
    REQUIRE(ve >= 0);
    if (dev->name() != "ac" || !pb.on_root(RootIdx {k}, 0.0, z)
        || std::abs(z[static_cast<std::size_t>(ve)] - 1e3) > 1e-9)
    {
      continue;
    }
    found = true;
    const auto jac = dense_jacobian(pb, z, 0.0);
    // the checker of check_fd / fd_jacobian_mismatches: clean
    CHECK(fd_sweep_mismatches(pb, jac, z, 0.0, 1e-5, /*kinks=*/true).empty());
    // the old fixed step alone flags the rounding of the VA row
    constexpr std::array<double, 1> fixed {1e-6};
    CHECK_FALSE(
        fd_sweep_mismatches(pb, jac, z, 0.0, 1e-5, /*kinks=*/true, fixed)
            .empty());
    // +1e-3 relative on the largest off-diagonal entry of the VA row:
    // caught, alone
    const int va = var_named(pb, "ac.va");
    REQUIRE(va >= 0);
    const auto n = jac.n;
    const auto r = static_cast<std::size_t>(va);
    std::size_t c_max = 0;
    for (std::size_t c = 0; c < n; ++c) {
      if (c != r
          && std::abs(jac.val[(r * n) + c])
              > std::abs(jac.val[(r * n) + c_max]))
      {
        c_max = c;
      }
    }
    REQUIRE(std::abs(jac.val[(r * n) + c_max]) > 1.0);
    auto wrong = jac;
    wrong.val[(r * n) + c_max] *= 1.0 + 1e-3;
    const auto bad =
        fd_sweep_mismatches(pb, wrong, z, 0.0, 1e-5, /*kinks=*/true);
    REQUIRE(bad.size() == 1);
    CHECK(bad.front().row == r);
    CHECK(bad.front().col == c_max);
  }
  CHECK(found);
  // VE free (steady state): +1e-3 on the exciter_field_vl entry
  // d (VE − s) / d s = −1 is caught
  auto sim = build_ac1(/*exac1=*/false);
  REQUIRE(sim.has_value());
  const auto& pb = (*sim)->problem();
  std::vector<double> z((*sim)->initial_state().begin(),
                        (*sim)->initial_state().end());
  const int ve = var_named(pb, "ac.ve");
  const int ves = var_named(pb, "ac.ve_s");
  REQUIRE(ve >= 0);
  REQUIRE(ves >= 0);
  auto jac = dense_jacobian(pb, z, 0.0);
  CHECK(fd_sweep_mismatches(pb, jac, z, 0.0, 1e-5, /*kinks=*/true).empty());
  const std::size_t k =
      (static_cast<std::size_t>(ve) * jac.n) + static_cast<std::size_t>(ves);
  CHECK(jac.val[k] == doctest::Approx(-1.0));
  jac.val[k] *= 1.0 + 1e-3;
  const auto bad = fd_sweep_mismatches(pb, jac, z, 0.0, 1e-5, /*kinks=*/true);
  REQUIRE(bad.size() == 1);
  CHECK(bad.front().row == static_cast<std::size_t>(ve));
  CHECK(bad.front().col == static_cast<std::size_t>(ves));
}
