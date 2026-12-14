// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      dense_schur.hpp
 * @brief     Real Schur form of a small dense matrix (window decoupling)
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * The decoupled Chebyshev window solve (RADAU5-style, Hairer & Wanner,
 * "Solving ODEs II", §IV.8) transforms the coupled Newton matrix
 * I⊗J + s·D⊗M with a similarity of the N×N differentiation matrix D.
 * An eigen-decomposition D = V Λ V⁻¹ would decouple it completely, but
 * the eigenvectors of the spectral D grow ill-conditioned with N
 * (`eigenvector_condition`, measured in docs/dae-validation.md).  The
 * real Schur form D = Q T Qᵀ uses an orthogonal Q instead (cond 1 at
 * every N): T is quasi upper triangular, so the window becomes a block
 * back-substitution over N/2..N systems of the BDF matrix's size.
 *
 * Small dense kernels only (N <= 16): Householder Hessenberg reduction
 * and Francis double-shift QR (Golub & Van Loan, "Matrix Computations",
 * 4th ed., Alg. 7.4.2, 7.5.1, 7.5.2), each 2×2 block standardised to
 * equal diagonal entries (complex pair a ± i·sqrt(-bc), bc < 0).
 */

#pragma once

#include <optional>
#include <span>
#include <vector>

namespace gtopt::stab::dense
{

/// A = Q T Qᵀ, row-major n×n.  `block[k]` is 1 for a 1×1 diagonal block
/// at k, 2 for the first row of a 2×2 block (complex pair; standardised:
/// T(k,k) == T(k+1,k+1), T(k,k+1)·T(k+1,k) < 0) and 0 for its second.
struct RealSchur
{
  int n {0};
  std::vector<double> q {};
  std::vector<double> t {};
  std::vector<int> block {};
};

/// The real Schur form of the row-major n×n `a`; nullopt when the QR
/// iteration does not converge (30·n sweeps) or `a` is not finite.
[[nodiscard]] std::optional<RealSchur> real_schur(std::span<const double> a,
                                                  int n);

/// 1-norm condition number of the eigenvector matrix of `a` (columns
/// normalised to unit 2-norm), from complex inverse iteration on the
/// Schur eigenvalues; +inf when it cannot be formed.  For the docs and
/// the conditioning guard of the tests: the solver never inverts V.
[[nodiscard]] double eigenvector_condition(std::span<const double> a, int n);

}  // namespace gtopt::stab::dense
