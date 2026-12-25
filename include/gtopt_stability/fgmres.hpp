// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      fgmres.hpp
 * @brief     Restarted, right-preconditioned flexible GMRES (FGMRES)
 * @date      2026-12-10
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * Y. Saad, "A flexible inner-outer preconditioned GMRES algorithm", SIAM
 * J. Sci. Comput. 14(2), 1993: A x = b with x = x0 + Z y, z_j = M^-1 v_j
 * kept (so M may change between iterations), the Arnoldi basis V by
 * modified Gram–Schmidt, the least-squares problem of the Hessenberg
 * matrix by Givens rotations, restarted every `restart` iterations.  The
 * Newton use (`DaeOptions::newton_krylov`): A the Newton matrix at the
 * current alpha, M^-1 the LU factors of an older one (a frozen
 * factorization of the dishonest Newton); with M = A the first
 * iteration is exact.  Arioli, Duff, Gratton and Pralet (2007): FGMRES
 * preconditioned by a perturbed / stale LU is backward stable under mild
 * conditions, and converges where the simplified Newton (Richardson on
 * M^-1 A) diverges (rho(I − M^-1 A) > 1).
 */

#pragma once

#include <expected>
#include <functional>
#include <span>
#include <string>
#include <vector>

namespace gtopt::stab
{

struct FgmresOptions
{
  /// Krylov vectors per cycle (memory 2·restart·n doubles); >= 1.
  int restart {20};
  /// Iterations (matrix products) over all cycles; >= 1.
  int max_iter {50};
  /// Converged when ||b − A x||_2 <= rtol · ||b||_2 (the true residual,
  /// recomputed at every restart and at the end).
  double rtol {1e-8};
};

struct FgmresResult
{
  int iterations {0};  ///< matrix products of the Arnoldi steps
  int restarts {0};  ///< cycles after the first
  /// ||b − A x||_2 / ||b||_2 of the returned x (0 for b = 0)
  double residual {0.0};
  bool converged {false};
};

/// The vectors of one solve, sized by `fgmres` on first use and reused
/// (no allocation while n and `restart` stay the same).
struct FgmresWorkspace
{
  std::vector<double> v {};  ///< (restart + 1) x n, Arnoldi basis
  std::vector<double> z {};  ///< restart x n, preconditioned directions
  std::vector<double> h {};  ///< (restart + 1) x restart, Hessenberg
  std::vector<double> cs {}, sn {}, g {}, y {};  ///< Givens, rhs, coefficients
  std::vector<double> r {};  ///< n, residual
};

/// y = A x (x and y of size n, distinct); false: the product failed.
using FgmresMatvec =
    std::function<bool(std::span<const double> x, std::span<double> y)>;
/// v := M^-1 v in place; false: the preconditioner failed.
using FgmresPrecond = std::function<bool(std::span<double> v)>;

/// Solve A x = b; `x` holds the initial guess on entry (zeros for a
/// Newton correction) and the last iterate on exit, converged or not
/// (the GMRES residual does not grow from cycle to cycle).  Errors: bad
/// options or sizes, a failed product or preconditioner application (x
/// then holds the last complete cycle's iterate).
[[nodiscard]] std::expected<FgmresResult, std::string> fgmres(
    std::span<const double> b,
    std::span<double> x,
    const FgmresMatvec& apply_a,
    const FgmresPrecond& apply_m,
    const FgmresOptions& opts,
    FgmresWorkspace& ws);

}  // namespace gtopt::stab
