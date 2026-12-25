// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      trapezoidal_solver.cpp
 * @brief     Fixed-step implicit trapezoidal rule
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 */

#include <algorithm>
#include <cmath>
#include <format>

#include <gtopt_stability/trapezoidal_solver.hpp>

namespace gtopt::stab
{

std::expected<void, std::string> TrapezoidalSolver::setup(
    DaeProblem& problem, const DaeOptions& opts)
{
  m_problem_ = &problem;
  m_opts_ = opts;
  m_n_ = static_cast<std::size_t>(problem.size());
  {
    auto cond = newton_lu_conditioning(opts);
    m_lu_.set_conditioning(cond);
  }
  m_lu_.set_block_pivot_starts(problem.block_pivot_starts());
  m_lu_.set_tally(&m_stats_.lu);
  m_lu_.set_threshold_fallback(opts.lu_threshold_fallback);
  if (auto r = m_lu_.setup(
          problem.pattern(), opts.linear_solver, opts.symbolic_cache);
      !r)
  {
    return r;
  }
  if (opts.var_scaling == VarScaling::nominal) {
    std::vector<double> s_lu(m_n_, 1.0);
    problem.var_scales_lu(s_lu);
    m_lu_.set_variable_scales(s_lu);
  }
  m_event_consistent_ =
      opts.event_state == EventState::consistent && problem.num_roots() > 0;
  if (m_event_consistent_) {
    if (auto r = m_event_proj_.setup(problem,
                                     opts.linear_solver,
                                     k_event_projection_tol,
                                     opts.symbolic_cache);
        !r)
    {
      return r;
    }
  }
  const auto nnz = static_cast<std::size_t>(problem.pattern().nnz());
  m_jphi_.assign(nnz, 0.0);
  m_values_.assign(nnz, 0.0);
  for (auto* v : {&m_w_, &m_res_, &m_rhs_, &m_dz_, &m_beta_}) {
    v->assign(m_n_, 0.0);
  }
  m_w_lu_.assign(opts.lu_scaling == LuScaling::weights ? m_n_ : 0, 0.0);
  m_stats_ = {};
  m_stats_.system_size = m_n_;
  m_stats_.lu.shown = lu_stats_shown(opts);
  return {};
}

void TrapezoidalSolver::reinit(double t,
                               std::span<const double> z,
                               std::span<const double> zdot)
{
  m_t_ = t;
  m_z_.assign(z.begin(), z.end());
  m_zdot_.assign(zdot.begin(), zdot.end());
  m_t_prev_ = t;
  m_z_prev_ = m_z_;
  m_zdot_prev_ = m_zdot_;
  m_be_left_ = m_opts_.post_event_be_steps;
  m_have_jphi_ = false;
  m_factored_ = false;
  m_g_old_.assign(static_cast<std::size_t>(m_problem_->num_roots()), 0.0);
  m_problem_->roots(t, m_z_, m_g_old_);
  // a switch before the restart may have changed the rows: the event
  // projection refactors at its next use
  m_event_proj_.invalidate();
  m_rearm_.arm(
      *m_problem_, m_opts_.root_rearm_tol, t, m_g_old_, m_opts_.root_hold);
  m_root_scratch_.offset = m_rearm_.offsets();
}

std::expected<bool, std::string> TrapezoidalSolver::step(double h, bool be)
{
  const double t_new = m_t_ + h;
  const double alpha = be ? 1.0 / h : 2.0 / h;
  for (std::size_t i = 0; i < m_n_; ++i) {
    m_beta_[i] = be ? -m_z_[i] / h : (-alpha * m_z_[i]) - m_zdot_[i];
  }
  m_problem_->error_weights(
      m_z_, m_opts_.rtol, m_opts_.atol, weight_scaling(m_opts_), m_w_);

  // predictor: explicit Euler on the differential unknowns
  std::vector<double> z(m_z_);
  for (std::size_t i = 0; i < m_n_; ++i) {
    z[i] += h * m_zdot_[i];
  }
  const std::vector<double> z0(z);

  bool fresh = false;
  const auto refactor = [&](bool new_jac) -> std::expected<void, std::string>
  {
    const bool jac = new_jac || !m_have_jphi_;
    if (jac) {
      m_problem_->jacobian_phi(t_new, z, m_jphi_);
      ++m_stats_.jac_evals;
      m_have_jphi_ = true;
      fresh = true;
    }
    m_problem_->combine(m_jphi_, alpha, m_values_);
    if (!m_w_lu_.empty()) {
      m_problem_->to_lu(m_w_, m_w_lu_);
      m_lu_.set_column_weights(m_w_lu_);
    }
    if (auto r = m_lu_.factor(m_values_, "trap_step"); !r) {
      return std::unexpected(r.error());
    }
    ++m_stats_.factorizations;
    m_stats_.lu_nnz = std::max(m_stats_.lu_nnz, m_lu_.fill_nnz());
    record_condition(m_lu_, m_stats_, t_new, jac ? "jacobian" : "alpha");
    m_alpha_ref_ = alpha;
    m_factored_ = true;
    return {};
  };
  if (!m_factored_ || std::abs((alpha / m_alpha_ref_) - 1.0) > 1e-12) {
    if (auto r = refactor(/*new_jac=*/false); !r) {
      return std::unexpected(r.error());
    }
  }
  for (int attempt = 0; attempt < 2; ++attempt) {
    bool converged = false;
    for (int m = 0; m < k_fixed_newton_max_iter; ++m) {
      for (std::size_t i = 0; i < m_n_; ++i) {
        m_dz_[i] = (alpha * z[i]) + m_beta_[i];
      }
      m_problem_->residual(t_new, z, m_dz_, m_res_);
      for (auto& r : m_res_) {
        r = -r;
      }
      m_problem_->to_lu(m_res_, m_rhs_);
      if (auto r = m_lu_.solve_step(m_rhs_); !r) {
        return std::unexpected(r.error());
      }
      ++m_stats_.solves;
      ++m_stats_.newton_iters;
      m_problem_->from_lu(m_rhs_, m_dz_);
      for (std::size_t i = 0; i < m_n_; ++i) {
        z[i] += m_dz_[i];
      }
      const double nrm = wrms_norm(m_dz_, m_w_);
      if (!std::isfinite(nrm)) {
        break;
      }
      if (nrm <= m_opts_.trap_newton_tol) {
        converged = true;
        break;
      }
      if (m >= 3 && !fresh) {
        break;  // slow with a stale Jacobian: refresh
      }
    }
    if (converged) {
      m_t_prev_ = m_t_;
      m_z_prev_ = m_z_;
      m_zdot_prev_ = m_zdot_;
      for (std::size_t i = 0; i < m_n_; ++i) {
        m_zdot_[i] = m_problem_->differential_mask()[i] != 0
            ? (alpha * z[i]) + m_beta_[i]
            : 0.0;
      }
      m_t_ = t_new;
      m_z_ = std::move(z);
      return true;
    }
    if (fresh) {
      break;
    }
    z = z0;
    if (auto r = refactor(/*new_jac=*/true); !r) {
      return std::unexpected(r.error());
    }
  }
  return false;
}

std::expected<AdvanceResult, std::string> TrapezoidalSolver::advance(
    double t_stop, const StepObserver& observer)
{
  const auto nr = static_cast<std::size_t>(m_problem_->num_roots());
  m_g_new_.assign(nr, 0.0);
  const double h0 = m_opts_.h_fixed;
  while (t_stop - m_t_ > 1e-12 * std::max(1.0, std::abs(t_stop))) {
    double h = std::min(h0, t_stop - m_t_);
    if (t_stop - m_t_ < 1.0001 * h0) {
      h = t_stop - m_t_;
    }
    const bool be = m_be_left_ > 0;
    const double t_old = m_t_;
    // Newton failure: substep (halve) a few times
    double hs = h;
    bool ok = false;
    for (int cut = 0; cut < 8 && !ok; ++cut) {
      auto r = step(hs, be);
      if (!r) {
        return std::unexpected(r.error());
      }
      ok = *r;
      if (!ok) {
        ++m_stats_.rejected_newton;
        hs *= 0.5;
      }
    }
    if (!ok) {
      return std::unexpected(
          std::format("trap: Newton failed at t = {:.9f}", m_t_));
    }
    if (be) {
      --m_be_left_;
      ++m_stats_.be_steps;
    }
    ++m_stats_.steps;
    m_stats_.h_max_used = std::max(m_stats_.h_max_used, hs);
    m_stats_.h_min_used =
        m_stats_.h_min_used == 0.0 ? hs : std::min(m_stats_.h_min_used, hs);
    if (nr > 0) {
      m_problem_->roots(m_t_, m_z_, m_g_new_);
      m_rearm_.apply(m_g_new_);
      const Interpolant interp = [this](double t, std::span<double> z)
      { interpolate(t, z); };
      const auto hit =
          locate_event(*m_problem_,
                       interp,
                       m_event_consistent_ ? &m_event_proj_ : nullptr,
                       t_old,
                       m_g_old_,
                       m_t_,
                       m_g_new_,
                       root_time_tol(m_t_),
                       m_root_scratch_,
                       m_z_);
      if (hit) {
        m_t_ = hit->t;
        ++m_stats_.roots;
        m_rearm_.note_hit(m_t_, m_root_scratch_.g);
        if (observer) {
          observer(t_old, m_t_, *this);
        }
        return AdvanceResult {.t = m_t_,
                              .root = true,
                              .root_index = hit->index,
                              .also_roots = hit->also};
      }
      m_rearm_.release(m_g_new_);
      m_g_old_ = m_g_new_;
    }
    if (observer) {
      observer(t_old, m_t_, *this);
    }
    if (stop_requested()) {
      return AdvanceResult {.t = m_t_, .root = false, .root_index = {}};
    }
  }
  m_t_ = t_stop;
  return AdvanceResult {.t = m_t_, .root = false, .root_index = {}};
}

void TrapezoidalSolver::interpolate(double t, std::span<double> z) const
{
  const double h = m_t_ - m_t_prev_;
  if (h <= 0.0) {
    std::ranges::copy(m_z_, z.begin());
    return;
  }
  const double s = (t - m_t_prev_) / h;
  const double h00 = ((2.0 * s * s * s) - (3.0 * s * s)) + 1.0;
  const double h10 = ((s * s * s) - (2.0 * s * s)) + s;
  const double h01 = (-2.0 * s * s * s) + (3.0 * s * s);
  const double h11 = (s * s * s) - (s * s);
  for (std::size_t i = 0; i < m_n_; ++i) {
    if (m_problem_->differential_mask()[i] != 0) {
      z[i] = (h00 * m_z_prev_[i]) + (h10 * h * m_zdot_prev_[i])
          + (h01 * m_z_[i]) + (h11 * h * m_zdot_[i]);
    } else {
      z[i] = ((1.0 - s) * m_z_prev_[i]) + (s * m_z_[i]);
    }
  }
}

}  // namespace gtopt::stab
