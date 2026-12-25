// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      bdf_solver.cpp
 * @brief     Variable-order variable-step BDF
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 */

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <format>
#include <limits>
#include <span>
#include <string>
#include <utility>

#include <gtopt_stability/bdf_solver.hpp>

namespace gtopt::stab
{

namespace
{

/// Index of the largest |v[i]·w[i]| (mask: only the set entries); npos
/// for an empty or all-masked vector.
std::size_t bdf_worst(std::span<const double> v,
                      std::span<const double> w,
                      std::span<const std::uint8_t> mask)
{
  auto best = static_cast<std::size_t>(-1);
  double big = -1.0;
  for (std::size_t i = 0; i < v.size(); ++i) {
    if (!mask.empty() && mask[i] == 0) {
      continue;
    }
    const double x = std::abs(v[i] * w[i]);
    if (x > big) {
      big = x;
      best = i;
    }
  }
  return best;
}
/// Lagrange basis values at t of the nodes `x`.
void bdf_lagrange(std::span<const double> x, double t, std::span<double> l)
{
  for (std::size_t j = 0; j < x.size(); ++j) {
    double v = 1.0;
    for (std::size_t m = 0; m < x.size(); ++m) {
      if (m != j) {
        v *= (t - x[m]) / (x[j] - x[m]);
      }
    }
    l[j] = v;
  }
}
double harmonic(int q)
{
  double s = 0.0;
  for (int j = 1; j <= q; ++j) {
    s += 1.0 / j;
  }
  return s;
}
double factorial(int q)
{
  double f = 1.0;
  for (int j = 2; j <= q; ++j) {
    f *= j;
  }
  return f;
}
}  // namespace

std::expected<void, std::string> BdfSolver::setup(DaeProblem& problem,
                                                  const DaeOptions& opts)
{
  m_problem_ = &problem;
  m_opts_ = opts;
  m_opts_.max_order = std::clamp(opts.max_order, 1, 5);
  m_n_ = static_cast<std::size_t>(problem.size());
  {
    auto cond = newton_lu_conditioning(opts);
    // FGMRES corrects every solve: a perturbed pivot needs no refinement
    cond.caller_refines = opts.newton_krylov;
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
  m_scale_.clear();
  if (opts.var_scaling == VarScaling::nominal) {
    // z̃ = z/s: the LU's columns, the weights' atol and the floor
    std::vector<double> s_lu(m_n_, 1.0);
    problem.var_scales_lu(s_lu);
    m_lu_.set_variable_scales(s_lu);
    m_scale_.assign(m_n_, 1.0);
    for (std::size_t i = 0; i < m_n_; ++i) {
      m_scale_[i] = problem.var_scale(VarIdx {static_cast<int>(i)});
    }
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
  m_err_mask_.assign(m_n_, 0);
  for (std::size_t i = 0; i < m_n_; ++i) {
    m_err_mask_[i] =
        (opts.error_on_algebraic || problem.differential_mask()[i] != 0) ? 1
                                                                         : 0;
  }
  // c unset (0): k_default_roundoff_factor, the c of every roundoff floor
  // (the non-windup release floor too); the switches turn them on
  m_noise_floor_ = opts.newton_noise_floor;
  m_weight_floor_ = opts.algebraic_weight_floor;
  m_row_scale_.clear();
  m_var_of_lu_.clear();
  if (m_noise_floor_ || m_weight_floor_ || opts.roundoff_stats) {
    m_row_scale_.assign(m_n_, 0.0);
    m_var_of_lu_.assign(m_n_, 0);
    const auto lu_of_var = problem.lu_of_var();
    for (std::size_t i = 0; i < m_n_; ++i) {
      m_var_of_lu_[static_cast<std::size_t>(lu_of_var[i])] = i;
    }
  }
  for (auto* v : {&m_zpred_, &m_beta_, &m_res_, &m_rhs_, &m_dz_, &m_w_}) {
    v->assign(m_n_, 0.0);
  }
  m_w_lu_.assign(opts.lu_scaling == LuScaling::weights ? m_n_ : 0, 0.0);
  m_kvalues_.assign(opts.newton_krylov ? nnz : 0, 0.0);
  m_kx_.assign(opts.newton_krylov ? m_n_ : 0, 0.0);
  m_stats_ = {};
  m_stats_.system_size = m_n_;
  m_stats_.lu.shown = lu_stats_shown(opts);
  return {};
}

void BdfSolver::reinit(double t,
                       std::span<const double> z,
                       std::span<const double> zdot)
{
  m_t_ = t;
  m_z_.assign(z.begin(), z.end());
  m_zdot0_.assign(zdot.begin(), zdot.end());
  m_hist_.clear();
  m_hist_.push_back({.t = t, .z = m_z_, .virtual_point = false});
  m_k_ = 1;
  m_steps_at_k_ = 0;
  m_fail_count_ = 0;
  m_have_jphi_ = false;
  m_factored_ = false;
  m_tail_ = false;
  // initial step: h_init, reduced when z' is large in the error norm
  compute_weights();
  const double nd = wrms_norm(m_zdot0_, m_w_, m_err_mask_);
  double h = m_opts_.h_init;
  if (nd > 0.0) {
    h = std::min(h, 0.5 / nd);
  }
  m_h_ = std::max(h, 1e3 * m_opts_.h_min);
  m_g_old_.assign(static_cast<std::size_t>(m_problem_->num_roots()), 0.0);
  m_problem_->roots(t, m_z_, m_g_old_);
  // a switch before the restart may have changed the rows: the event
  // projection refactors at its next use
  m_event_proj_.invalidate();
  m_rearm_.arm(
      *m_problem_, m_opts_.root_rearm_tol, t, m_g_old_, m_opts_.root_hold);
  m_root_scratch_.offset = m_rearm_.offsets();
  m_interp_.clear();
  m_interp_.push_back(m_hist_.front());
}

std::string BdfSolver::history_past_reinit() const
{
  // `reinit` drops the step history, the Jacobian and the step size; the
  // re-arm masks come from the restart itself.  What stays is the numeric
  // LU, whose pivots depend on earlier matrices only in the cases below,
  // and the row scales of the roundoff options.
  if (m_lu_.backend() != sparse_lu::Backend::builtin) {
    return "the linear solver keeps the pivots of earlier matrices";
  }
  if (m_lu_.lu_stats().threshold_fallbacks > 0) {
    return "a factorization fell back to threshold pivoting";
  }
  if (!m_row_scale_.empty()) {
    return "a roundoff option keeps the row scales of the last Jacobian";
  }
  return {};
}

void BdfSolver::resume(double t,
                       std::span<const double> z,
                       const SolverStats& stats)
{
  m_t_ = t;
  m_z_.assign(z.begin(), z.end());
  m_stats_ = stats;
}

int BdfSolver::real_points() const noexcept
{
  return static_cast<int>(std::ranges::count_if(
      m_hist_, [](const Point& p) { return !p.virtual_point; }));
}

void BdfSolver::make_virtual_point(double h)
{
  while (m_hist_.size() > 1) {
    m_hist_.pop_back();
  }
  Point p {.t = m_t_ - h, .z = m_z_, .virtual_point = true};
  for (std::size_t i = 0; i < m_n_; ++i) {
    p.z[i] -= h * m_zdot0_[i];
  }
  m_hist_.push_back(std::move(p));
}

double BdfSolver::lte_factor(int k, double t_new, std::span<const double> hist)
{
  double pred = 1.0;
  for (int j = 0; j <= k; ++j) {
    pred *= t_new - hist[static_cast<std::size_t>(j)];
  }
  double wp = 1.0;
  double alpha = 0.0;
  for (int j = 0; j < k; ++j) {
    const double d = t_new - hist[static_cast<std::size_t>(j)];
    wp *= d;
    alpha += 1.0 / d;
  }
  const double corr = wp / alpha;
  return corr / std::abs(pred - corr);
}

void BdfSolver::predict(int k, double t_new, std::span<double> out) const
{
  std::vector<double> x(static_cast<std::size_t>(k) + 1);
  for (std::size_t j = 0; j < x.size(); ++j) {
    x[j] = m_hist_[j].t;
  }
  std::vector<double> l(x.size());
  bdf_lagrange(x, t_new, l);
  std::ranges::fill(out, 0.0);
  for (std::size_t j = 0; j < x.size(); ++j) {
    const auto& zj = m_hist_[j].z;
    for (std::size_t i = 0; i < m_n_; ++i) {
      out[i] += l[j] * zj[i];
    }
  }
}

std::expected<bool, std::string> BdfSolver::refresh_jacobian(
    double t, std::span<const double> z, double alpha)
{
  m_problem_->jacobian_phi(t, z, m_jphi_);
  ++m_stats_.jac_evals;
  if (!m_row_scale_.empty()) {
    update_row_scale(z);
    if (m_weight_floor_) {
      compute_weights();  // this attempt's Newton test sees the new floor
    }
  }
  m_have_jphi_ = true;
  m_jphi_current_ = true;
  m_problem_->combine(m_jphi_, alpha, m_values_);
  pass_column_weights();
  if (auto r = m_lu_.factor(m_values_, "bdf_jacobian"); !r) {
    return std::unexpected(r.error());
  }
  ++m_stats_.factorizations;
  m_stats_.lu_nnz = std::max(m_stats_.lu_nnz, m_lu_.fill_nnz());
  record_condition(m_lu_, m_stats_, t, "jacobian");
  m_alpha_ref_ = alpha;
  m_factored_ = true;
  return true;
}

std::expected<void, std::string> BdfSolver::krylov_solve()
{
  const auto& p = m_problem_->pattern();
  const FgmresMatvec apply_a =
      [this, &p](std::span<const double> x, std::span<double> y)
  {
    // y = M(alpha) x, CSC (LU order)
    std::ranges::fill(y, 0.0);
    for (Index c = 0; c < p.n; ++c) {
      const double xc = x[static_cast<std::size_t>(c)];
      for (Index q = p.col_ptr[c]; q < p.col_ptr[c + 1]; ++q) {
        y[static_cast<std::size_t>(p.row_idx[q])] +=
            m_kvalues_[static_cast<std::size_t>(q)] * xc;
      }
    }
    return true;
  };
  std::string error;
  const FgmresPrecond apply_m = [this, &error](std::span<double> v)
  {
    auto r = m_lu_.solve(v);  // the frozen factors (scaling inside)
    if (!r) {
      error = std::move(r.error());
    }
    return r.has_value();
  };
  std::ranges::fill(m_kx_, 0.0);
  const auto res = fgmres(m_rhs_,
                          m_kx_,
                          apply_a,
                          apply_m,
                          FgmresOptions {
                              .restart = m_opts_.newton_krylov_restart,
                              .max_iter = m_opts_.newton_krylov_max_iter,
                              .rtol = m_opts_.newton_krylov_tol,
                          },
                          m_kws_);
  if (!res) {
    return std::unexpected(error.empty()
                               ? res.error()
                               : std::format("{}: {}", res.error(), error));
  }
  ++m_stats_.krylov_solves;
  m_stats_.krylov_iters += res->iterations;
  m_stats_.krylov_max_iters =
      std::max(m_stats_.krylov_max_iters, res->iterations);
  if (!res->converged) {
    ++m_stats_.krylov_unconverged;
  }
  m_stats_.krylov_max_residual =
      std::max(m_stats_.krylov_max_residual, res->residual);
  std::ranges::copy(m_kx_, m_rhs_.begin());
  return {};
}

void BdfSolver::compute_weights()
{
  m_problem_->error_weights(
      m_z_, m_opts_.rtol, m_opts_.atol, weight_scaling(m_opts_), m_w_);
  if (!m_weight_floor_) {
    return;
  }
  const double ceps = roundoff_factor_or_default(m_opts_.roundoff_factor)
      * std::numeric_limits<double>::epsilon();
  for (std::size_t i = 0; i < m_n_; ++i) {
    // nominal: atol and the floor in z̃ units, c·eps·max(1, s_term/s_i)
    const double s_i = m_scale_.empty() ? 1.0 : m_scale_[i];
    const double term =
        m_scale_.empty() ? m_row_scale_[i] : std::max(m_row_scale_[i], s_i);
    const double floor_i = ceps * term;
    if (floor_i > m_opts_.atol * s_i) {
      m_w_[i] = 1.0 / ((m_opts_.rtol * std::abs(m_z_[i])) + floor_i);
    }
  }
}

void BdfSolver::pass_column_weights()
{
  if (m_w_lu_.empty()) {
    return;
  }
  m_problem_->to_lu(m_w_, m_w_lu_);
  m_lu_.set_column_weights(m_w_lu_);
}

void BdfSolver::update_row_scale(std::span<const double> z)
{
  // s_i needs no change under `DaeOptions::lu_scaling`: with S = D_r J
  // D_c and z' = D_c^-1 z, sum_j |S_ij z'_j| / |S_ii| = s_i / dc_i, i.e.
  // s_i again in the units of z_i (D_r cancels, D_c cancels with z')
  const auto& p = m_problem_->pattern();
  const auto diff = m_problem_->differential_mask();
  std::vector<double> sum(m_n_, 0.0);
  std::vector<double> diag(m_n_, 0.0);
  for (Index col = 0; col < p.n; ++col) {
    const std::size_t j = m_var_of_lu_[static_cast<std::size_t>(col)];
    for (Index q = p.col_ptr[col]; q < p.col_ptr[col + 1]; ++q) {
      const auto row = p.row_idx[q];
      const std::size_t i = m_var_of_lu_[static_cast<std::size_t>(row)];
      const double a = m_jphi_[static_cast<std::size_t>(q)];
      sum[i] += std::abs(a * z[j]);
      if (row == col) {
        diag[i] = std::abs(a);
      }
    }
  }
  for (std::size_t i = 0; i < m_n_; ++i) {
    m_row_scale_[i] = (diff[i] == 0 && diag[i] > 0.0) ? sum[i] / diag[i] : 0.0;
  }
}

double BdfSolver::deflated_norm(std::span<const double> z) const
{
  const double ceps = roundoff_factor_or_default(m_opts_.roundoff_factor)
      * std::numeric_limits<double>::epsilon();
  const auto diff = m_problem_->differential_mask();
  double acc = 0.0;
  for (std::size_t i = 0; i < m_n_; ++i) {
    double s_i = diff[i] != 0 ? std::abs(z[i]) : m_row_scale_[i];
    if (!m_scale_.empty()) {
      // nominal: the floor in z̃ units is c·eps·max(1, s_term / s_i)
      s_i = std::max(s_i, m_scale_[i]);
    }
    const double d = std::max(0.0, std::abs(m_dz_[i]) - (ceps * s_i));
    acc += (d * m_w_[i]) * (d * m_w_[i]);
  }
  return m_n_ == 0 ? 0.0 : std::sqrt(acc / static_cast<double>(m_n_));
}

void BdfSolver::record_roundoff(DecadeSketch& sketch) const
{
  const double eps = std::numeric_limits<double>::epsilon();
  const auto diff = m_problem_->differential_mask();
  for (std::size_t i = 0; i < m_n_; ++i) {
    if (diff[i] == 0 && m_row_scale_[i] > 0.0) {
      sketch.add(std::abs(m_dz_[i]) / (eps * m_row_scale_[i]));
    }
  }
}

std::expected<BdfSolver::TryResult, std::string> BdfSolver::try_step(double h)
{
  const int k = m_k_;
  const double t_new = m_t_ + h;
  predict(k, t_new, m_zpred_);

  // corrector weights on x0 = t_new, x_j = hist[j-1]
  std::vector<double> x(static_cast<std::size_t>(k) + 1);
  x[0] = t_new;
  for (int j = 1; j <= k; ++j) {
    x[static_cast<std::size_t>(j)] = m_hist_[static_cast<std::size_t>(j - 1)].t;
  }
  double alpha = 0.0;
  for (int j = 1; j <= k; ++j) {
    alpha += 1.0 / (t_new - x[static_cast<std::size_t>(j)]);
  }
  std::ranges::fill(m_beta_, 0.0);
  for (int j = 1; j <= k; ++j) {
    double num = 1.0;
    double den = 1.0;
    for (int m = 0; m <= k; ++m) {
      if (m == j) {
        continue;
      }
      if (m >= 1) {
        num *= t_new - x[static_cast<std::size_t>(m)];
      }
      den *= x[static_cast<std::size_t>(j)] - x[static_cast<std::size_t>(m)];
    }
    const double aj = num / den;
    const auto& zj = m_hist_[static_cast<std::size_t>(j - 1)].z;
    for (std::size_t i = 0; i < m_n_; ++i) {
      m_beta_[i] += aj * zj[i];
    }
  }

  compute_weights();
  m_jphi_current_ = false;
  std::vector<double> z(m_zpred_);
  // refactorization window of alpha / alpha_ref: IDA's, or the wider one
  // FGMRES affords (`newton_krylov_alpha_window`)
  const bool krylov = m_opts_.newton_krylov;
  const double window = std::max(m_opts_.newton_krylov_alpha_window, 1.67);
  const double ratio_lo = krylov ? 1.0 / window : 0.6;
  const double ratio_hi = krylov ? window : 1.67;

  for (int attempt = 0; attempt < 2; ++attempt) {
    if (!m_have_jphi_) {
      if (auto r = refresh_jacobian(t_new, z, alpha); !r) {
        return std::unexpected(r.error());
      }
    } else if (!m_factored_ || alpha / m_alpha_ref_ < ratio_lo
               || alpha / m_alpha_ref_ > ratio_hi)
    {
      m_problem_->combine(m_jphi_, alpha, m_values_);
      pass_column_weights();
      if (auto r = m_lu_.factor(m_values_, "bdf_alpha"); !r) {
        return std::unexpected(r.error());
      }
      ++m_stats_.factorizations;
      record_condition(m_lu_, m_stats_, t_new, "alpha");
      m_alpha_ref_ = alpha;
      m_factored_ = true;
    }
    const double ratio = alpha / m_alpha_ref_;
    // with FGMRES the matrix is exact in alpha: no IDA correction
    const double scale =
        !krylov && std::abs(ratio - 1.0) > 1e-12 ? 2.0 / (1.0 + ratio) : 1.0;
    if (krylov) {
      m_problem_->combine(m_jphi_, alpha, m_kvalues_);
    }
    bool converged = false;
    double old = 0.0;
    for (int m = 0; m < m_opts_.newton_max_iter; ++m) {
      for (std::size_t i = 0; i < m_n_; ++i) {
        m_dz_[i] = (alpha * z[i]) + m_beta_[i];  // z'
      }
      m_problem_->residual(t_new, z, m_dz_, m_res_);
      for (auto& r : m_res_) {
        r = -r;
      }
      m_problem_->to_lu(m_res_, m_rhs_);
      if (auto r = krylov ? krylov_solve() : m_lu_.solve_step(m_rhs_); !r) {
        return std::unexpected(r.error());
      }
      ++m_stats_.solves;
      ++m_stats_.newton_iters;
      m_problem_->from_lu(m_rhs_, m_dz_);
      for (std::size_t i = 0; i < m_n_; ++i) {
        m_dz_[i] *= scale;
        z[i] += m_dz_[i];
      }
      const double nrm = wrms_norm(m_dz_, m_w_);
      if (!std::isfinite(nrm)) {
        break;
      }
      if (m_opts_.roundoff_stats) {
        record_roundoff(m_stats_.roundoff_all);
      }
      if (m_noise_floor_
          && deflated_norm(z) <= k_newton_first_frac * m_opts_.newton_tol)
      {
        converged = true;  // the correction is roundoff
        break;
      }
      if (m == 0) {
        old = nrm;
        if (nrm <= k_newton_first_frac * m_opts_.newton_tol) {
          converged = true;
          break;
        }
        continue;
      }
      const double rate = std::pow(nrm / old, 1.0 / m);
      if (rate > 0.9) {
        break;
      }
      if (nrm * rate / (1.0 - rate) <= m_opts_.newton_tol) {
        converged = true;
        break;
      }
    }
    if (converged) {
      if (m_opts_.roundoff_stats) {
        record_roundoff(m_stats_.roundoff_last);
      }
      // local error test
      for (std::size_t i = 0; i < m_n_; ++i) {
        m_dz_[i] = z[i] - m_zpred_[i];
      }
      std::vector<double> hist_t;
      hist_t.reserve(m_hist_.size());
      for (const auto& p : m_hist_) {
        hist_t.push_back(p.t);
      }
      const double err =
          lte_factor(k, t_new, hist_t) * wrms_norm(m_dz_, m_w_, m_err_mask_);
      m_last_err_ = err;
      // !(err <= 1.0): a NaN error estimate is a rejection, not an
      // acceptance — an accepted NaN would stay in the history forever;
      // the same for a state the Newton iterations left non-finite in a
      // component the error test does not weigh
      if (!(err <= 1.0)
          || !std::ranges::all_of(z, [](double v) { return std::isfinite(v); }))
      {
        return TryResult::error_fail;
      }
      // accept
      m_hist_.push_front({.t = t_new, .z = z, .virtual_point = false});
      if (real_points() >= 2) {
        std::erase_if(m_hist_, [](const Point& p) { return p.virtual_point; });
      }
      while (m_hist_.size() > 7) {
        m_hist_.pop_back();
      }
      m_t_ = t_new;
      m_z_ = std::move(z);
      m_interp_.assign(
          m_hist_.begin(),
          m_hist_.begin()
              + std::min<std::ptrdiff_t>(
                  k + 1, static_cast<std::ptrdiff_t>(m_hist_.size())));
      ++m_stats_.order_count[static_cast<std::size_t>(k)];
      select_order_and_step(h, err);
      return TryResult::accepted;
    }
    m_worst_ = bdf_worst(m_dz_, m_w_, {});
    if (m_jphi_current_) {
      break;
    }
    // stale Jacobian: refresh at the predictor and retry once
    z = m_zpred_;
    if (auto r = refresh_jacobian(t_new, z, alpha); !r) {
      return std::unexpected(r.error());
    }
  }
  return TryResult::newton_fail;
}

double BdfSolver::dd_norm(int q) const
{
  // q-th divided difference over the newest q+1 points
  const auto np = static_cast<std::size_t>(q) + 1;
  std::vector<std::vector<double>> dd;
  dd.reserve(np);
  for (std::size_t j = 0; j < np; ++j) {
    dd.push_back(m_hist_[j].z);
  }
  for (std::size_t lev = 1; lev < np; ++lev) {
    for (std::size_t j = 0; j + lev < np; ++j) {
      const double dt = m_hist_[j].t - m_hist_[j + lev].t;
      for (std::size_t i = 0; i < m_n_; ++i) {
        dd[j][i] = (dd[j][i] - dd[j + 1][i]) / dt;
      }
    }
  }
  return wrms_norm(dd[0], m_w_, m_err_mask_);
}

void BdfSolver::select_order_and_step(double h, double err)
{
  ++m_steps_at_k_;
  const int k = m_k_;
  const int reals = real_points();
  struct Cand
  {
    int q;
    double hq;
  };
  const auto h_of = [h](int q, double e)
  { return h * std::pow(1.0 / (2.0 * std::max(e, 1e-10)), 1.0 / (q + 1)); };
  Cand best {.q = k, .hq = h_of(k, err)};
  if (m_steps_at_k_ >= k + 1) {
    const auto est = [&](int q)
    {
      // equal-step LTE of order q: q! h^{q+1} / H_q · ||DD_{q+1}||
      return factorial(q) * std::pow(h, q + 1) / harmonic(q) * dd_norm(q + 1);
    };
    if (k > 1 && reals >= k + 1) {
      const Cand c {.q = k - 1, .hq = h_of(k - 1, est(k - 1))};
      if (c.hq > best.hq) {
        best = c;
      }
    }
    if (k < m_opts_.max_order && reals >= k + 3) {
      const Cand c {.q = k + 1, .hq = h_of(k + 1, est(k + 1))};
      if (c.hq > 1.1 * best.hq) {
        best = c;
      }
    }
  }
  if (best.q != k) {
    m_k_ = best.q;
    m_steps_at_k_ = 0;
  }
  const double r = best.hq / h;
  double hn = h;
  if (r < 1.0) {
    hn = h * std::max(0.5, r);
  } else if (r >= 1.5) {
    hn = h * std::min(2.0, r);
  }
  m_h_ = std::min(hn, m_opts_.h_max);
  m_fail_count_ = 0;
}

bool BdfSolver::continue_after_root()
{
  // as reinit: the root functions at the root, with their masks
  m_g_old_.assign(static_cast<std::size_t>(m_problem_->num_roots()), 0.0);
  m_problem_->roots(m_t_, m_z_, m_g_old_);
  m_rearm_.arm(
      *m_problem_, m_opts_.root_rearm_tol, m_t_, m_g_old_, m_opts_.root_hold);
  m_root_scratch_.offset = m_rearm_.offsets();
  m_tail_ = true;
  return true;
}

std::optional<AdvanceResult> BdfSolver::finish_step(
    double t_old, const StepObserver& observer)
{
  if (const auto nr = static_cast<std::size_t>(m_problem_->num_roots()); nr > 0)
  {
    m_g_new_.assign(nr, 0.0);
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
  return std::nullopt;
}

std::expected<AdvanceResult, std::string> BdfSolver::advance(
    double t_stop, const StepObserver& observer)
{
  if (m_tail_) {
    // the rest of the step a logic root stopped in (continue_after_root)
    m_tail_ = false;
    const double t_hit = m_t_;
    m_t_ = m_hist_.front().t;
    m_z_ = m_hist_.front().z;
    if (auto end = finish_step(t_hit, observer)) {
      return *end;
    }
  }
  while (t_stop - m_t_ > 1e-12 * std::max(1.0, std::abs(t_stop))) {
    double h = std::min(m_h_, m_opts_.h_max);
    const double rem = t_stop - m_t_;
    if (rem <= 1.05 * h) {
      h = rem;
    }
    if (real_points() == 1) {
      make_virtual_point(h);
    }
    m_k_ = std::min(m_k_, static_cast<int>(m_hist_.size()) - 1);
    const double t_old = m_t_;
    auto r = try_step(h);
    if (!r) {
      return std::unexpected(r.error());
    }
    if (*r == TryResult::accepted) {
      m_newton_rejects_ = 0;
      m_error_rejects_ = 0;
      ++m_stats_.steps;
      m_stats_.h_max_used = std::max(m_stats_.h_max_used, h);
      m_stats_.h_min_used =
          m_stats_.h_min_used == 0.0 ? h : std::min(m_stats_.h_min_used, h);
      if (auto end = finish_step(t_old, observer)) {
        return *end;
      }
      continue;
    }
    ++m_fail_count_;
    if (*r == TryResult::error_fail) {
      ++m_error_rejects_;
      ++m_stats_.rejected_error;
      const double err = m_last_err_;
      // a non-finite estimate has no order information: shrink blindly
      double f = std::isfinite(err)
          ? std::max(0.2, 0.9 * std::pow(err, -1.0 / (m_k_ + 1)))
          : 0.2;
      if (m_fail_count_ >= 2) {
        m_k_ = 1;
        m_steps_at_k_ = 0;
        f = std::min(f, 0.25);
      }
      m_h_ = h * f;
    } else {
      ++m_newton_rejects_;
      ++m_stats_.rejected_newton;
      m_h_ = h * 0.25;
    }
    if (m_h_ < m_opts_.h_min) {
      const auto& vars = m_problem_->vars();
      return std::unexpected(std::format(
          "bdf: step size {:.3e} below h_min at t = {:.9f} ({} Newton and {} "
          "error-test rejections in a row; last: {}, worst unknown '{}')",
          m_h_,
          m_t_,
          m_newton_rejects_,
          m_error_rejects_,
          *r == TryResult::error_fail ? "error test" : "Newton",
          m_worst_ < vars.size() ? vars[m_worst_].name : std::string {"?"}));
    }
  }
  m_t_ = t_stop;
  return AdvanceResult {.t = m_t_, .root = false, .root_index = {}};
}

void BdfSolver::interpolate(double t, std::span<double> z) const
{
  if (m_interp_.size() <= 1) {
    std::ranges::copy(m_z_, z.begin());
    return;
  }
  std::vector<double> x(m_interp_.size());
  for (std::size_t j = 0; j < x.size(); ++j) {
    x[j] = m_interp_[j].t;
  }
  std::vector<double> l(x.size());
  bdf_lagrange(x, t, l);
  std::ranges::fill(z, 0.0);
  for (std::size_t j = 0; j < x.size(); ++j) {
    for (std::size_t i = 0; i < m_n_; ++i) {
      z[i] += l[j] * m_interp_[j].z[i];
    }
  }
}

}  // namespace gtopt::stab
