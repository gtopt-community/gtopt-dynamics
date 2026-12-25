// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      lapack_dense.hpp
 * @brief     The few dense LAPACK eigen-routines of the small-signal module
 * @date      2026-12-08
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * Thin wrappers over the system LAPACK (BSD, a declared gtopt dependency,
 * `liblapack-dev`): no LAPACKE, the Fortran entry points are declared in
 * lapack_dense.cpp.  Matrices are column-major (LAPACK's layout).
 *
 *  - `eig_real`: dgeevx (balancing 'B'), eigenvalues with right and left
 *    eigenvectors of a real n×n matrix (the dense state matrix A);
 *  - `ComplexSchur`: zgees + ztrsen + ztrevc, the complex Schur form of
 *    the small Krylov–Schur Rayleigh quotient, its reordering and the
 *    eigenvectors of its leading block.
 *
 * `lapack_available()` is false in a build without LAPACK; every call
 * then returns an error that says so (the time-domain engine does not
 * need LAPACK).
 */

#pragma once

#include <complex>
#include <cstddef>
#include <expected>
#include <span>
#include <string>
#include <vector>

namespace gtopt::stab::lapack
{

using Complex = std::complex<double>;

/// The build links LAPACK (GTOPT_STAB_HAVE_LAPACK).
[[nodiscard]] bool lapack_available() noexcept;

/// Eigen-decomposition of a real square matrix.
struct RealEig
{
  std::size_t n {0};
  std::vector<Complex> lambda {};
  /// Column j: the right eigenvector of lambda[j] (A v = λ v), unit
  /// 2-norm, column-major n×n.
  std::vector<Complex> right {};
  /// Column j: the left eigenvector u of lambda[j] (uᴴ A = λ uᴴ), unit
  /// 2-norm.
  std::vector<Complex> left {};
  /// Reciprocal condition numbers of the eigenvalues (dgeevx RCONDE);
  /// empty unless requested.
  std::vector<double> rconde {};
  /// 1-norm of the balanced matrix (dgeevx ABNRM), the one `rconde` is of:
  /// eps·norm/rconde[j] is the roundoff of lambda[j].
  double norm {0.0};
};

/// dgeevx of @p a (column-major n×n, overwritten): balancing 'B', right
/// and left eigenvectors, the eigenvalue condition numbers when
/// @p condition.
[[nodiscard]] std::expected<RealEig, std::string> eig_real(
    std::size_t n, std::vector<double> a, bool condition = false);

/// Complex Schur form S = Q T Qᴴ of a small dense complex matrix, with
/// the reordering of a selected cluster to the leading block.
struct ComplexSchur
{
  std::size_t n {0};
  std::vector<Complex> t {};  ///< upper triangular, column-major n×n
  std::vector<Complex> q {};  ///< unitary, column-major n×n

  /// zgees of @p s (column-major n×n).
  [[nodiscard]] static std::expected<ComplexSchur, std::string> of(
      std::size_t n, std::span<const Complex> s);
  /// Move the eigenvalues with select[i] != 0 to the leading block
  /// (ztrsen, Q updated).
  [[nodiscard]] std::expected<void, std::string> reorder(
      std::span<const int> select);
  /// Eigenvectors of the leading k×k block of T (ztrevc 'R'):
  /// column-major k×k, column j for T(j, j).
  [[nodiscard]] std::expected<std::vector<Complex>, std::string>
  leading_eigenvectors(std::size_t k) const;
  [[nodiscard]] Complex diag(std::size_t i) const { return t[(i * n) + i]; }
};

}  // namespace gtopt::stab::lapack
