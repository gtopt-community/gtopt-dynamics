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
#include <format>
#include <limits>

#include <gtopt_stability/bdf_solver.hpp>

namespace gtopt::stab
{

namespace
{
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
  if (auto r = m_lu_.setup(
          problem.pattern(), opts.linear_solver, opts.symbolic_cache);
      !r)
  {
    return r;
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
  for (auto* v : {&m_zpred_, &m_beta_, &m_res_, &m_rhs_, &m_dz_, &m_w_}) {
    v->assign(m_n_, 0.0);
  }
  m_stats_ = {};
  m_stats_.system_size = m_n_;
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
  // initial step: h_init, reduced when z' is large in the error norm
  DaeProblem::error_weights(m_z_, m_opts_.rtol, m_opts_.atol, m_w_);
  const double nd = wrms_norm(m_zdot0_, m_w_, m_err_mask_);
  double h = m_opts_.h_init;
  if (nd > 0.0) {
    h = std::min(h, 0.5 / nd);
  }
  m_h_ = std::max(h, 1e3 * m_opts_.h_min);
  m_g_old_.assign(static_cast<std::size_t>(m_problem_->num_roots()), 0.0);
  m_problem_->roots(t, m_z_, m_g_old_);
  m_rearm_.arm(*m_problem_, m_opts_.root_rearm_tol, t, m_g_old_);
  m_root_scratch_.offset = m_rearm_.offsets();
  m_interp_.clear();
  m_interp_.push_back(m_hist_.front());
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
  m_have_jphi_ = true;
  m_jphi_current_ = true;
  m_problem_->combine(m_jphi_, alpha, m_values_);
  if (auto r = m_lu_.factor(m_values_); !r) {
    return std::unexpected(r.error());
  }
  ++m_stats_.factorizations;
  m_stats_.lu_nnz = std::max(m_stats_.lu_nnz, m_lu_.fill_nnz());
  m_alpha_ref_ = alpha;
  m_factored_ = true;
  return true;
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

  DaeProblem::error_weights(m_z_, m_opts_.rtol, m_opts_.atol, m_w_);
  m_jphi_current_ = false;
  std::vector<double> z(m_zpred_);

  for (int attempt = 0; attempt < 2; ++attempt) {
    if (!m_have_jphi_) {
      if (auto r = refresh_jacobian(t_new, z, alpha); !r) {
        return std::unexpected(r.error());
      }
    } else if (!m_factored_ || alpha / m_alpha_ref_ < 0.6
               || alpha / m_alpha_ref_ > 1.67)
    {
      m_problem_->combine(m_jphi_, alpha, m_values_);
      if (auto r = m_lu_.factor(m_values_); !r) {
        return std::unexpected(r.error());
      }
      ++m_stats_.factorizations;
      m_alpha_ref_ = alpha;
      m_factored_ = true;
    }
    const double ratio = alpha / m_alpha_ref_;
    const double scale =
        std::abs(ratio - 1.0) > 1e-12 ? 2.0 / (1.0 + ratio) : 1.0;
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
      if (auto r = m_lu_.solve(m_rhs_); !r) {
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
      if (m == 0) {
        old = nrm;
        if (nrm <= 1e-4 * m_opts_.newton_tol) {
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
          || !std::ranges::all_of(
              z, [](double v) { return std::isfinite(v); }))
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

std::expected<AdvanceResult, std::string> BdfSolver::advance(
    double t_stop, const StepObserver& observer)
{
  const auto nr = static_cast<std::size_t>(m_problem_->num_roots());
  m_g_new_.assign(nr, 0.0);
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
      ++m_stats_.steps;
      m_stats_.h_max_used = std::max(m_stats_.h_max_used, h);
      m_stats_.h_min_used =
          m_stats_.h_min_used == 0.0 ? h : std::min(m_stats_.h_min_used, h);
      if (nr > 0) {
        m_problem_->roots(m_t_, m_z_, m_g_new_);
        m_rearm_.apply(m_g_new_);
        const Interpolant interp = [this](double t, std::span<double> z)
        { interpolate(t, z); };
        const auto hit = locate_root(*m_problem_,
                                     interp,
                                     t_old,
                                     m_g_old_,
                                     m_t_,
                                     m_g_new_,
                                     root_time_tol(m_t_),
                                     m_root_scratch_);
        if (hit) {
          interpolate(hit->t, m_z_);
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
      continue;
    }
    ++m_fail_count_;
    if (*r == TryResult::error_fail) {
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
      ++m_stats_.rejected_newton;
      m_h_ = h * 0.25;
    }
    if (m_h_ < m_opts_.h_min) {
      return std::unexpected(std::format(
          "bdf: step size {:.3e} below h_min at t = {:.9f}", m_h_, m_t_));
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
