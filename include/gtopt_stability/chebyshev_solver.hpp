// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      chebyshev_solver.hpp
 * @brief     Window-wise Chebyshev–Gauss–Lobatto collocation for F(t,z,z')=0
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * Each window [t0, t0+H] carries one polynomial of degree N per unknown,
 * collocated at the N+1 CGL nodes; node 0 is the (consistent) window
 * start.  The N·n nodal unknowns Z_1..Z_N solve
 *
 *     M·(2/H) Σ_k D_jk Z_k + phi(t_j, Z_j) = 0,      j = 1..N,
 *
 * by Newton on the whole window.  The Newton matrix is
 * I⊗J + (2/H)·D_sub⊗M (D_sub: D without its first column); with the
 * simplified Newton J is frozen at the window start (the exact Kronecker
 * sum), otherwise per-node Jacobians are used.
 *
 * Linear algebra (`DaeOptions::cheb_linear`):
 *
 *  - "schur" (default): the simplified-Newton matrix is decoupled with
 *    the real Schur form D_sub = Q T Qᵀ (schur_window.hpp, RADAU5-style):
 *    ceil(N/2) systems of the BDF matrix's size (n, or 2n for a complex
 *    pair), each analysed once per degree and refactored when H or J
 *    change.  The exact (per-node Jacobian) Newton keeps the coupled LU.
 *  - "coupled": one LU of the whole N·n window (the previous path).
 *
 * The coupled pattern I⊗P(J) ∪ D_sub⊗P(M) is ordered unknown-major with
 * the nodes reversed (window end first): the D_sub block of each
 * differential unknown is then contiguous, and the reversed CGL block has
 * no vanishing pivot (min |pivot| / max |D_sub| >= 0.05 up to N = 16,
 * while the node-major order hits D_jj = 0 for every even N), so gtopt's
 * gtopt-lu factors it (`cheb_coupled_node_major` restores
 * the old node-major order).
 *
 * Properties (docs/chebyshev-dae.md): CGL collocation is the implicit RK
 * method with Clenshaw–Curtis weights: stiffly accurate (y at the window
 * end satisfies g = 0), A-stable, not L-stable; window-end order N+1
 * (N odd) / N+2 (N even); spectral within a smooth window.  After every
 * restart a few backward-Euler steps damp the algebraic jump.
 *
 * Adaptivity: the tail |a_{N−1}| + |a_N| of the Chebyshev coefficients
 * (error-weighted RMS over the differential unknowns) is the error
 * estimate; H follows err ∝ H^{N+1}, N moves by 2 between the bounds
 * from the observed decay rate (Chebfun-style chopping, Aurentz &
 * Trefethen 2017).  Dense output is the Chebyshev series (Clenshaw),
 * which also drives the root location of the events.
 */

#pragma once

#include <map>
#include <memory>
#include <optional>
#include <vector>

#include <gtopt_stability/dae_solver.hpp>
#include <gtopt_stability/schur_window.hpp>

namespace gtopt::stab
{

class ChebyshevSolver final : public DaeSolverBackend
{
public:
  /// Pinned: its LUs hold &m_stats_.lu (`DaeLinearSolver::set_tally`).
  ChebyshevSolver() = default;
  ChebyshevSolver(const ChebyshevSolver&) = delete;
  ChebyshevSolver& operator=(const ChebyshevSolver&) = delete;
  ChebyshevSolver(ChebyshevSolver&&) = delete;
  ChebyshevSolver& operator=(ChebyshevSolver&&) = delete;
  ~ChebyshevSolver() override = default;

  [[nodiscard]] std::string_view name() const noexcept override
  {
    return "cheb";
  }
  [[nodiscard]] std::expected<void, std::string> setup(
      DaeProblem& problem, const DaeOptions& opts) override;
  void reinit(double t,
              std::span<const double> z,
              std::span<const double> zdot) override;
  void step_nodes(double t_new, std::vector<double>& out) const override;
  [[nodiscard]] std::expected<AdvanceResult, std::string> advance(
      double t_stop, const StepObserver& observer) override;
  [[nodiscard]] double time() const noexcept override { return m_t_; }
  [[nodiscard]] std::span<const double> state() const noexcept override
  {
    return m_z_;
  }
  [[nodiscard]] std::span<double> state_mut() noexcept override { return m_z_; }
  void interpolate(double t, std::span<double> z) const override;
  [[nodiscard]] const SolverStats& stats() const noexcept override
  {
    return m_stats_;
  }

private:
  /// Per-degree structures: nodes, D, the window pattern and its LU.
  struct Degree
  {
    int n {0};
    std::vector<double> s {};
    std::vector<double> d {};  ///< (n+1)^2 row-major on [−1, 1]
    std::vector<double> cos_tab {};  ///< cheb::cos_table(n)
    sparse_lu::Pattern pattern {};
    IndexVector<Index> slot {};
    /// coupled LU position of node-major unknown (j, p) = j·n + p
    std::vector<Index> perm {};
    DaeLinearSolver lu {};  ///< coupled window LU (set up on first use)
    bool coupled_ready {false};
    std::optional<SchurWindowLu> schur {};  ///< decoupled ("schur")
    double h_fact {0.0};  ///< H of the current factorization
    bool factored {false};
  };

  enum class WindowResult : std::uint8_t
  {
    accepted,
    error_fail,
    newton_fail,
  };

  [[nodiscard]] std::expected<Degree*, std::string> degree(int n);
  [[nodiscard]] std::expected<WindowResult, std::string> window(double h);
  [[nodiscard]] std::expected<void, std::string> assemble_window(
      Degree& dg, double h, std::span<const double> x, bool exact);
  [[nodiscard]] std::expected<bool, std::string> be_step(double h);
  [[nodiscard]] std::expected<void, std::string> ensure_coupled(
      Degree& dg) const;
  [[nodiscard]] std::expected<void, std::string> solve_window(
      Degree& dg, bool exact, std::span<double> rhs);
  [[nodiscard]] bool use_schur() const noexcept
  {
    return m_opts_.cheb_linear != "coupled";
  }

  DaeProblem* m_problem_ {nullptr};
  DaeOptions m_opts_ {};
  SolverStats m_stats_ {};
  /// &m_stats_.lu (set by `setup`), for the LUs made in const methods
  LuTally* m_lu_tally_ {nullptr};
  std::size_t m_n_ {0};
  std::size_t m_nnz_ {0};

  double m_t_ {0.0};
  std::vector<double> m_z_ {}, m_zdot_ {};
  int m_deg_ {8};
  double m_h_ {0.02};
  int m_be_left_ {0};
  double m_last_err_ {0.0};
  double m_last_rho_ {0.5};
  int m_last_iters_ {0};

  std::map<int, std::unique_ptr<Degree>> m_degrees_ {};
  std::vector<double> m_j0_ {};  ///< frozen dphi/dz at the window start
  bool m_j0_valid_ {false};

  // backward-Euler damping steps
  DaeLinearSolver m_be_lu_ {};
  std::vector<double> m_be_vals_ {};
  std::vector<double> m_be_jphi_ {};  ///< dphi/dz (combine never aliases)

  // dense output of the last window
  double m_win_t0_ {0.0}, m_win_h_ {0.0};
  bool m_win_linear_ {true};
  std::vector<double> m_win_z0_ {}, m_win_z1_ {};
  std::vector<std::vector<double>> m_coef_ {};  ///< per unknown

  std::vector<std::uint8_t> m_err_mask_ {};
  std::vector<Index> m_diag_lu_ {};  ///< CSC slot of (p, p), LU order
  std::vector<double> m_mass_lu_ {};  ///< mass, LU order
  std::vector<double> m_perm_buf_ {};
  /// one analysis per Schur block pattern (n and 2n), shared by degrees
  sparse_lu::SymbolicCache m_lu_cache_ {8};
  std::vector<double> m_w_ {}, m_g_old_ {}, m_g_new_ {};
  /// m_w_ in LU order (`LuScaling::weights`; empty otherwise)
  std::vector<double> m_w_lu_ {};
  /// `VarScaling::nominal`: s in LU order (empty under none)
  std::vector<double> m_scale_lu_ {};
  /// `LuScaling::weights`: m_w_ as the D_c of the next factors (Schur
  /// blocks, Euler steps; the coupled window takes the row part only)
  void pass_column_weights();
  RootScratch m_root_scratch_ {};  ///< locate_root, no per-step allocation
  RootRearm m_rearm_ {};  ///< root masks after a restart (IDA's rule)
};

}  // namespace gtopt::stab
