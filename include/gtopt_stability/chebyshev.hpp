// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      chebyshev.hpp
 * @brief     Chebyshev–Gauss–Lobatto nodes, differentiation, coefficients
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * On s ∈ [−1, 1] with the N+1 CGL nodes in ASCENDING order,
 * s_j = −cos(πj/N) (s_0 = −1 is the window start, s_N = 1 its end).
 * The differentiation matrix follows Trefethen, "Spectral Methods in
 * MATLAB" (SIAM 2000), program cheb.m, with the sign flipped for the
 * ascending order and the diagonal from the negative-sum trick.
 */

#pragma once

#include <span>
#include <vector>

namespace gtopt::stab::cheb
{

/// s_j = −cos(πj/N) = sin(π(2j − N)/(2N)), j = 0..N (the sine form is
/// exactly antisymmetric, s_{N/2} = 0).  N < 1 gives the single node
/// {−1} (no division by N = 0).
[[nodiscard]] std::vector<double> nodes(int n);

/// (N+1)×(N+1) row-major D with (D f)_i = f'(s_i) for the degree-N
/// interpolant of f at the nodes.  The node differences use
/// x_i − x_j = −2 sin(π(i+j)/(2N)) sin(π(i−j)/(2N)) (no cancellation
/// near the ends).  N < 1: the 1×1 zero matrix.
[[nodiscard]] std::vector<double> diff_matrix(int n);

/// cos(πr/N), r = 0..2N−1: the table of `coefficients` for degree N
/// (built once per degree by the solver).  Empty for N < 1.
[[nodiscard]] std::vector<double> cos_table(int n);

/// Chebyshev coefficients a_k (f = Σ a_k T_k(s)) of the interpolant of
/// the nodal values f_j (ascending nodes), k = 0..N.
[[nodiscard]] std::vector<double> coefficients(std::span<const double> f);

/// As above into `a` (size N+1) with the degree's `cos_table(N)`: no
/// allocation.
void coefficients(std::span<const double> f,
                  std::span<const double> cos_tab,
                  std::span<double> a);

/// Σ a_k T_k(s) by Clenshaw's recurrence.
[[nodiscard]] double clenshaw(std::span<const double> a, double s);

}  // namespace gtopt::stab::cheb
