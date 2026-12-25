// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      schur_window.hpp
 * @brief     Decoupled solve of the Chebyshev window Newton system
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * The simplified-Newton matrix of a Chebyshev window with N collocation
 * nodes is A = I⊗J + s·D⊗M (n unknowns per node, J = dphi/dz frozen at
 * the window start, M the diagonal mass, s = 2/H, D the N×N interior
 * block of the CGL differentiation matrix).  As in RADAU5 (Hairer &
 * Wanner, "Solving ODEs II", §IV.8) the node coupling is removed with a
 * similarity of D, here its real Schur form D = Q T Qᵀ (dense_schur.hpp;
 * Q orthogonal, so no conditioning is lost at any N, unlike the
 * eigenvector basis):
 *
 *   (Qᵀ⊗I) A (Q⊗I) = I⊗J + s·T⊗M,
 *
 * quasi upper triangular in the node index.  A solve is then
 *
 *   y = (Qᵀ⊗I) r,  block back-substitution over T's diagonal blocks,
 *   x = (Q⊗I) z,
 *
 * where a 1×1 block k needs J + s·T_kk·M (the BDF matrix's pattern, n×n)
 * and a 2×2 block (a complex pair, standardised: equal diagonal) the
 * real 2n×2n form of J + s·(a ± ib)·M, stored with the two copies of
 * each unknown interleaved so the gtopt-lu keeps the problem's order.
 * Each block system is analysed once and refactored with its pivot
 * sequence when J or s change; the window costs N/2..N factorisations
 * of the BDF size instead of one of size N·n with dense N×N blocks.
 */

#pragma once

#include <cstddef>
#include <expected>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include <gtopt/sparse_lu.hpp>
#include <gtopt_stability/dae_solver.hpp>
#include <gtopt_stability/dense_schur.hpp>

namespace gtopt::stab
{

class SchurWindowLu
{
public:
  /// `base`: the n×n pattern of J (and of J + c·M); `diag_lu[p]` the CSC
  /// slot of (p, p) and `mass_lu[p]` the mass of LU position p; `d` the
  /// row-major nn×nn matrix to decouple; `backend` as in
  /// `DaeLinearSolver::setup`.
  [[nodiscard]] std::expected<void, std::string> setup(
      const sparse_lu::Pattern& base,
      std::span<const Index> diag_lu,
      std::span<const double> mass_lu,
      std::span<const double> d,
      int nn,
      std::string_view backend,
      sparse_lu::SymbolicCache* cache = nullptr,
      bool threshold_fallback = true);
  /// Factor every diagonal block for J (CSC values of `base`) and s.
  [[nodiscard]] std::expected<void, std::string> factor(
      std::span<const double> jvals, double s);
  /// Solve A x = r in place; r node-major (nn blocks of n, LU order).
  [[nodiscard]] std::expected<void, std::string> solve(std::span<double> r);
  /// Before `setup`: the extras of every block LU (`LuConditioning`).
  void set_conditioning(const LuConditioning& c) noexcept
  {
    m_conditioning_ = c;
  }
  /// Before `setup`: the `LuTally` of every block LU (nullptr: none).
  void set_tally(LuTally* tally) noexcept { m_tally_ = tally; }
  /// `LuScaling::weights`: the error weights w (n, LU order) as the D_c
  /// of every block's next factor (a complex-pair block: each w_p on both
  /// of its interleaved copies).
  void set_column_weights(std::span<const double> w_lu);
  /// `LuConditioning::var_scaling`, after `setup`: the scales s (n, LU
  /// order) as the D_c of every block (a complex-pair block: each s_p on
  /// both of its interleaved copies).
  void set_variable_scales(std::span<const double> s_lu);
  /// After `factor`: the condition estimate of every block into `stats`
  /// (`record_condition`, event "window"); nothing when condest is off.
  void record_condition(SolverStats& stats, double t);

  [[nodiscard]] const dense::RealSchur& schur() const noexcept
  {
    return m_schur_;
  }
  /// Largest nnz(L+U) over the block systems.
  [[nodiscard]] std::size_t fill_nnz() const noexcept;
  /// Block systems (1×1 and 2×2 blocks of T).
  [[nodiscard]] std::size_t num_blocks() const noexcept
  {
    return m_blocks_.size();
  }

private:
  struct Block
  {
    std::size_t k {0};  ///< first node row of T
    bool pair {false};
    DaeLinearSolver lu {};
  };

  std::size_t m_n_ {0};
  std::size_t m_nn_ {0};
  std::size_t m_nnz_ {0};
  double m_s_ {0.0};
  dense::RealSchur m_schur_ {};
  std::vector<Index> m_diag_lu_ {};
  std::vector<double> m_mass_ {};
  // the interleaved 2n pattern and the slots of its entries
  sparse_lu::Pattern m_pair_pattern_ {};
  std::vector<Index> m_slot_a_ {}, m_slot_b_ {};  ///< per base CSC slot
  std::vector<Index> m_slot_u_ {}, m_slot_l_ {};  ///< per LU p (mass > 0)
  std::vector<Block> m_blocks_ {};
  LuConditioning m_conditioning_ {};
  LuTally* m_tally_ {nullptr};
  // workspaces
  std::vector<double> m_vals_ {}, m_pair_vals_ {}, m_y_ {}, m_rhs2_ {};
  std::vector<double> m_w2_ {};  ///< interleaved weights (pair blocks)
};

}  // namespace gtopt::stab
