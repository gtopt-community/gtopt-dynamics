// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      trapezoidal_solver.hpp
 * @brief     Fixed-step implicit trapezoidal rule (simultaneous, VDHN)
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * The PowerFactory-RMS / ANDES baseline: z' at the new point is
 * 2/h (z_{n+1} − z_n) − z'_n on the differential rows, the algebraic
 * rows are solved simultaneously; Newton with a very dishonest Jacobian
 * (kept across steps, refreshed only on slow convergence).  The first
 * `post_event_be_steps` steps after every restart are backward Euler,
 * which damps the trapezoidal ringing of the algebraic unknowns after a
 * discontinuity.  Dense output: cubic Hermite on the differential
 * unknowns, linear on the algebraic ones.
 */

#pragma once

#include <vector>

#include <gtopt_stability/dae_solver.hpp>

namespace gtopt::stab
{

class TrapezoidalSolver final : public DaeSolverBackend
{
public:
  /// Pinned: its LUs hold &m_stats_.lu (`DaeLinearSolver::set_tally`).
  TrapezoidalSolver() = default;
  TrapezoidalSolver(const TrapezoidalSolver&) = delete;
  TrapezoidalSolver& operator=(const TrapezoidalSolver&) = delete;
  TrapezoidalSolver(TrapezoidalSolver&&) = delete;
  TrapezoidalSolver& operator=(TrapezoidalSolver&&) = delete;
  ~TrapezoidalSolver() override = default;

  [[nodiscard]] std::string_view name() const noexcept override
  {
    return "trap";
  }
  [[nodiscard]] std::expected<void, std::string> setup(
      DaeProblem& problem, const DaeOptions& opts) override;
  void reinit(double t,
              std::span<const double> z,
              std::span<const double> zdot) override;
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
  /// One step of length h (backward Euler when `be`); false when Newton
  /// failed (state unchanged).
  [[nodiscard]] std::expected<bool, std::string> step(double h, bool be);

  DaeProblem* m_problem_ {nullptr};
  DaeOptions m_opts_ {};
  DaeLinearSolver m_lu_ {};
  SolverStats m_stats_ {};
  std::size_t m_n_ {0};

  double m_t_ {0.0};
  std::vector<double> m_z_ {}, m_zdot_ {};
  double m_t_prev_ {0.0};
  std::vector<double> m_z_prev_ {}, m_zdot_prev_ {};
  int m_be_left_ {0};

  std::vector<double> m_jphi_ {}, m_values_ {};
  bool m_have_jphi_ {false};
  double m_alpha_ref_ {0.0};
  bool m_factored_ {false};

  std::vector<double> m_w_ {}, m_res_ {}, m_rhs_ {}, m_dz_ {}, m_beta_ {},
      m_g_old_ {}, m_g_new_ {};
  std::vector<double> m_w_lu_ {};  ///< m_w_ in LU order (weights scaling)
  RootScratch m_root_scratch_ {};  ///< locate_root, no per-step allocation
  /// `EventState::consistent`: projects the hit's algebraic unknowns
  /// (`locate_event`); unused under `interpolant`
  AlgebraicProjector m_event_proj_ {};
  bool m_event_consistent_ {false};
  RootRearm m_rearm_ {};  ///< root masks after a restart (IDA's rule)
};

}  // namespace gtopt::stab
