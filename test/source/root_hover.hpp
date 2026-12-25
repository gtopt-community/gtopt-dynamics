// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      root_hover.hpp
 * @brief     The hover test of a held root (RootPolicy::held)
 *
 * The template of test_load_models.cpp ("exp_load: a voltage hovering at
 * vhigh switches once") for any device: the deciding quantity of one
 * root is placed at its threshold + x (`place`), crosses into the mode,
 * is projected back by 0.1·tol · scale (a restart), then hovers at
 * ±{0.1, 0.5, 0.9}·tol · scale with alternating signs for 200 points,
 * never on the threshold itself.  With the hold (`DaeOptions::root_hold`
 * mask, `mode_hold_tol` = tol = 1e-7): one mode change, the root masked
 * with the mode's side all along, and one genuine exit just outside the
 * band (2·tol, or `Hover::exit`) is a crossing again.  Without it
 * (`mode_hold_tol` 0) the same hovering re-derives the mode every point.
 */

#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <functional>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt_stability/dae_problem.hpp>
#include <gtopt_stability/dae_solver.hpp>

namespace gtopt::stab::test
{

/// Global index of local root `local` of device `dev` (−1: none).
inline int global_root(const DaeProblem& pb, const DaeDevice* dev, int local)
{
  for (int k = 0; k < pb.num_roots(); ++k) {
    const auto [d, l] = pb.root_owner(RootIdx {k});
    if (d == dev && l == local) {
      return k;
    }
  }
  return -1;
}

struct Hover
{
  DaeProblem* pb {nullptr};
  std::vector<double>* z {nullptr};
  int root {-1};  ///< global root index
  /// Put the deciding quantity at threshold + x (x in the root's units).
  std::function<void(double)> place {};
  /// The device's mode of this root (true: entered).
  std::function<bool()> in_mode {};
  /// Signed offset that enters the mode, relative to the root scale
  /// (e.g. −1e-6 for a low-voltage mode).  Its magnitude must exceed the
  /// device's own update band.
  double enter {1e-6};
  double tol {1e-7};
  /// Magnitude of the genuine exit, relative to the root scale, on the
  /// side opposite to `enter` (0: 2·tol, just outside the band; a device
  /// with a wider band of its own needs more, e.g. a relay's 1e-4).
  double exit {0.0};
};

/// Hover point n inside the band of half-width `tol`: ±k·tol with k
/// cycling over {0.1, 0.5, 0.9} and the sign alternating, never on the
/// threshold itself (no reliance on roundoff at an exact zero).
[[nodiscard]] inline double hover_offset(int n, double tol) noexcept
{
  constexpr std::array<double, 3> k_frac {0.1, 0.5, 0.9};
  const double sign = n % 2 == 0 ? 1.0 : -1.0;
  return sign * k_frac[static_cast<std::size_t>(n % 3)] * tol;
}

/// With the hold: one mode change, the mask held with the mode's side,
/// a genuine exit detected.  The mode-hold band is cleared at the end.
inline void check_hover_holds(const Hover& h)
{
  auto& pb = *h.pb;
  auto& z = *h.z;
  REQUIRE(h.root >= 0);
  const auto i = static_cast<std::size_t>(h.root);
  const RootIdx k {h.root};
  const double s = pb.root_scale(k);
  const double dir = h.enter > 0.0 ? 1.0 : -1.0;
  CHECK(pb.root_policy(k).kind == RootHold::hold);
  std::vector<double> g(static_cast<std::size_t>(pb.num_roots()));
  pb.set_mode_hold_tol(h.tol);
  int toggles = 0;
  bool mode = h.in_mode();
  REQUIRE_FALSE(mode);
  const auto step = [&](double x)
  {
    h.place(x * s);
    (void)pb.update_modes(0.0, z);
    if (h.in_mode() != mode) {
      mode = !mode;
      ++toggles;
    }
  };
  step(h.enter);  // the crossing
  REQUIRE(h.in_mode());
  const int side = pb.root_hold_sign(k);
  REQUIRE(side != 0);
  step(-dir * 0.1 * h.tol);  // the restart projected back, in the band
  CHECK(h.in_mode());
  pb.roots(0.0, z, g);
  RootRearm ra;
  ra.arm(pb, h.tol, 0.0, g, /*hold=*/true);
  CHECK(g[i] * side > 0.0);  // masked with the mode's side
  for (int n = 0; n < 200; ++n) {
    step(hover_offset(n, h.tol));
    pb.roots(0.0, z, g);
    ra.apply(g);
    CHECK(g[i] * side > 0.0);
    ra.release(g);
    CHECK(ra.offsets()[i] * side > 0.0);  // never released
  }
  CHECK(toggles == 1);
  CHECK(h.in_mode());
  // leaving the band on the other side: a genuine crossing
  const double out = h.exit > 0.0 ? h.exit : 2.0 * h.tol;
  h.place(-dir * out * s);
  pb.roots(0.0, z, g);
  ra.apply(g);
  CHECK(g[i] * side < 0.0);
  (void)pb.update_modes(0.0, z);
  CHECK_FALSE(h.in_mode());
  pb.set_mode_hold_tol(0.0);
}

/// Without the hold (`mode_hold_tol` 0): mode changes over 20 points
/// alternating at ± 0.5·tol · scale (from the entered mode).
inline int hover_toggles_without_hold(const Hover& h)
{
  auto& pb = *h.pb;
  auto& z = *h.z;
  const double s = pb.root_scale(RootIdx {h.root});
  pb.set_mode_hold_tol(0.0);
  h.place(h.enter * s);
  (void)pb.update_modes(0.0, z);
  bool mode = h.in_mode();
  int toggles = 0;
  const double dir = h.enter > 0.0 ? 1.0 : -1.0;
  for (int n = 0; n < 20; ++n) {
    h.place((n % 2 == 0 ? -dir : dir) * 0.5 * h.tol * s);
    (void)pb.update_modes(0.0, z);
    if (h.in_mode() != mode) {
      mode = !mode;
      ++toggles;
    }
  }
  return toggles;
}

}  // namespace gtopt::stab::test
