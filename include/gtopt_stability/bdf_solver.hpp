// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      bdf_solver.hpp
 * @brief     Variable-order variable-step BDF (orders 1–5) for F(t,z,z')=0
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * The IDA / DASSL design on gtopt's sparse LU:
 *
 *  - variable-coefficient BDF: z'_{n+1} = alpha·z_{n+1} + beta with the
 *    exact Lagrange weights of the last k+1 points (no interpolation of
 *    history after a step change);
 *  - predictor: the polynomial through the last k+1 accepted points;
 *  - local error: LTE ≈ c_k(t)·||z − z_pred|| over the differential
 *    unknowns (IDA `suppressalg`), weights 1/(rtol|z| + atol);
 *  - order / step: estimates at k−1, k, k+1 (divided differences of the
 *    history), the order allowing the largest step wins; changes only
 *    after k+1 steps at constant order;
 *  - dishonest Newton: dphi/dz is kept until a convergence failure;
 *    J = dphi/dz + alpha_ref·M is refactored only when alpha drifts out
 *    of [0.6, 1.67]·alpha_ref; with a stale alpha the update is scaled by
 *    2/(1 + alpha/alpha_ref) (IDA);
 *  - restart at order 1 after events and roots, from consistent z, z'.
 */

#pragma once

#include <deque>
#include <optional>
#include <vector>

#include <gtopt_stability/dae_solver.hpp>
#include <gtopt_stability/fgmres.hpp>

namespace gtopt::stab
{

class BdfSolver final : public DaeSolverBackend
{
public:
  /// Pinned: its LUs hold &m_stats_.lu (`DaeLinearSolver::set_tally`).
  BdfSolver() = default;
  BdfSolver(const BdfSolver&) = delete;
  BdfSolver& operator=(const BdfSolver&) = delete;
  BdfSolver(BdfSolver&&) = delete;
  BdfSolver& operator=(BdfSolver&&) = delete;
  ~BdfSolver() override = default;

  [[nodiscard]] std::string_view name() const noexcept override
  {
    return "bdf";
  }
  [[nodiscard]] std::expected<void, std::string> setup(
      DaeProblem& problem, const DaeOptions& opts) override;
  void reinit(double t,
              std::span<const double> z,
              std::span<const double> zdot) override;
  [[nodiscard]] std::expected<AdvanceResult, std::string> advance(
      double t_stop, const StepObserver& observer) override;
  [[nodiscard]] bool continue_after_root() override;
  [[nodiscard]] double time() const noexcept override { return m_t_; }
  [[nodiscard]] std::span<const double> state() const noexcept override
  {
    return m_z_;
  }
  [[nodiscard]] std::span<double> state_mut() noexcept override { return m_z_; }
  void interpolate(double t, std::span<double> z) const override;
  [[nodiscard]] std::string history_past_reinit() const override;
  void resume(double t,
              std::span<const double> z,
              const SolverStats& stats) override;
  [[nodiscard]] const SolverStats& stats() const noexcept override
  {
    return m_stats_;
  }

  /// LTE factor of the current step (exposed for tests): with
  /// E = z_corr − z_pred, LTE ≈ factor·E for order k on nodes
  /// t_new > hist[0] > hist[1] > ...
  [[nodiscard]] static double lte_factor(int k,
                                         double t_new,
                                         std::span<const double> hist);

private:
  struct Point
  {
    double t {0.0};
    std::vector<double> z {};
    bool virtual_point {false};
  };

  enum class TryResult : std::uint8_t
  {
    accepted,
    error_fail,
    newton_fail,
  };

  [[nodiscard]] std::expected<TryResult, std::string> try_step(double h);
  [[nodiscard]] std::expected<bool, std::string> refresh_jacobian(
      double t, std::span<const double> z, double alpha);
  /// The part of an accepted step from @p t_old to m_t_: the first root
  /// in it, else the observer.  A result ends `advance`.
  [[nodiscard]] std::optional<AdvanceResult> finish_step(
      double t_old, const StepObserver& observer);
  void predict(int k, double t_new, std::span<double> out) const;
  void select_order_and_step(double h, double err);
  [[nodiscard]] double dd_norm(int q) const;  ///< ||q-th divided diff||
  [[nodiscard]] int real_points() const noexcept;
  void make_virtual_point(double h);
  /// m_w_ from m_z_ (DaeProblem::error_weights), then the floor of
  /// `DaeOptions::algebraic_weight_floor` when on.
  void compute_weights();
  /// m_row_scale_ (s_i of the algebraic unknowns) from m_jphi_ at z.
  void update_row_scale(std::span<const double> z);
  /// wrms of m_dz_ with each |dz_i| deflated by c·eps·s_i (iterate z).
  [[nodiscard]] double deflated_norm(std::span<const double> z) const;
  /// |dz_i| / (eps·s_i) of the algebraic unknowns into `sketch`.
  void record_roundoff(DecadeSketch& sketch) const;
  /// `LuScaling::weights`: m_w_ (LU order) as the next factor's D_c.
  void pass_column_weights();
  /// `DaeOptions::newton_krylov`: m_rhs_ := M(alpha)^-1 m_rhs_ by FGMRES
  /// on m_kvalues_ (the Newton matrix at the current alpha), the frozen
  /// LU as preconditioner.
  [[nodiscard]] std::expected<void, std::string> krylov_solve();

  DaeProblem* m_problem_ {nullptr};
  DaeOptions m_opts_ {};
  DaeLinearSolver m_lu_ {};
  SolverStats m_stats_ {};
  std::size_t m_n_ {0};

  double m_t_ {0.0};
  std::vector<double> m_z_ {};
  std::vector<double> m_zdot0_ {};  ///< at the last restart
  std::deque<Point> m_hist_ {};  ///< newest first (m_hist_[0] = (m_t_, m_z_))
  int m_k_ {1};
  int m_steps_at_k_ {0};
  double m_h_ {0.0};
  int m_fail_count_ {0};

  // Newton matrix state
  std::vector<double> m_jphi_ {};  ///< stored dphi/dz (CSC)
  std::vector<double> m_values_ {};
  bool m_jphi_current_ {false};  ///< evaluated in this step attempt
  bool m_have_jphi_ {false};
  double m_alpha_ref_ {0.0};
  bool m_factored_ {false};
  /// local error estimate of the last tried step (error-weighted)
  double m_last_err_ {0.0};
  /// The unknown with the largest weighted Newton update (Newton
  /// failure) or local error (error-test failure) of the last rejected
  /// step, named when the step falls below h_min (npos: none).
  std::size_t m_worst_ {static_cast<std::size_t>(-1)};
  int m_newton_rejects_ {0};
  int m_error_rejects_ {0};

  std::vector<std::uint8_t> m_err_mask_ {};
  std::vector<double> m_w_ {};
  /// DaeOptions roundoff floor: mechanisms on (their switches; c =
  /// roundoff_factor_or_default(roundoff_factor))
  bool m_noise_floor_ {false};
  bool m_weight_floor_ {false};
  /// s_i of each algebraic unknown (0: none or differential); empty when
  /// no roundoff mechanism and no roundoff_stats
  std::vector<double> m_row_scale_ {};
  /// `VarScaling::nominal`: s_i per unknown (empty under none)
  std::vector<double> m_scale_ {};
  std::vector<std::size_t> m_var_of_lu_ {};  ///< unknown of each LU index
  std::vector<double> m_w_lu_ {};  ///< m_w_ in LU order (weights scaling)
  // `DaeOptions::newton_krylov` (empty when off)
  std::vector<double> m_kvalues_ {};  ///< M(alpha) in CSC order
  std::vector<double> m_kx_ {};  ///< FGMRES iterate
  FgmresWorkspace m_kws_ {};
  // scratch
  std::vector<double> m_zpred_ {}, m_beta_ {}, m_res_ {}, m_rhs_ {}, m_dz_ {},
      m_g_old_ {}, m_g_new_ {};
  // interpolation of the last step: newest points
  std::vector<Point> m_interp_ {};
  RootScratch m_root_scratch_ {};  ///< locate_root, no per-step allocation
  /// `EventState::consistent`: projects the hit's algebraic unknowns
  /// (`locate_event`); unused under `interpolant`
  AlgebraicProjector m_event_proj_ {};
  bool m_event_consistent_ {false};
  /// `continue_after_root`: m_t_ is a root inside the last step, whose
  /// rest (up to m_hist_.front()) the next `advance` finishes first
  bool m_tail_ {false};
  RootRearm m_rearm_ {};  ///< root masks after a restart (IDA's rule)
};

}  // namespace gtopt::stab
