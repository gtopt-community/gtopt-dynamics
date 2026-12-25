// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      chebyshev_solver.cpp
 * @brief     Window-wise Chebyshev–Gauss–Lobatto collocation
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 */

#include <algorithm>
#include <cmath>
#include <format>

#include <gtopt_stability/chebyshev.hpp>
#include <gtopt_stability/chebyshev_solver.hpp>

namespace gtopt::stab
{

std::expected<void, std::string> ChebyshevSolver::setup(DaeProblem& problem,
                                                        const DaeOptions& opts)
{
  m_problem_ = &problem;
  m_opts_ = opts;
  m_opts_.cheb_min_degree = std::max(2, opts.cheb_min_degree);
  m_opts_.cheb_max_degree = std::clamp(
      opts.cheb_max_degree, m_opts_.cheb_min_degree, k_cheb_degree_cap);
  m_opts_.cheb_degree = std::clamp(
      opts.cheb_degree, m_opts_.cheb_min_degree, m_opts_.cheb_max_degree);
  m_n_ = static_cast<std::size_t>(problem.size());
  m_nnz_ = static_cast<std::size_t>(problem.pattern().nnz());
  m_j0_.assign(m_nnz_, 0.0);
  m_be_vals_.assign(m_nnz_, 0.0);
  m_be_jphi_.assign(m_nnz_, 0.0);
  m_lu_tally_ = &m_stats_.lu;
  m_be_lu_.set_conditioning(newton_lu_conditioning(opts));
  m_be_lu_.set_tally(m_lu_tally_);
  m_be_lu_.set_threshold_fallback(opts.lu_threshold_fallback);
  if (auto r = m_be_lu_.setup(
          problem.pattern(), opts.linear_solver, opts.symbolic_cache);
      !r)
  {
    return r;
  }
  if (opts.var_scaling == VarScaling::nominal) {
    // z̃ = z/s: the columns of the Euler and Schur-block LUs (the coupled
    // window takes the row equilibration only)
    m_scale_lu_.assign(m_n_, 1.0);
    problem.var_scales_lu(m_scale_lu_);
    m_be_lu_.set_variable_scales(m_scale_lu_);
  } else {
    m_scale_lu_.clear();
  }
  m_err_mask_.assign(m_n_, 0);
  for (std::size_t i = 0; i < m_n_; ++i) {
    m_err_mask_[i] =
        (opts.error_on_algebraic || problem.differential_mask()[i] != 0) ? 1
                                                                         : 0;
  }
  m_w_.assign(m_n_, 0.0);
  m_w_lu_.assign(opts.lu_scaling == LuScaling::weights ? m_n_ : 0, 0.0);
  // diagonal slots and masses in LU order (the Schur blocks' J + c·M)
  const auto lu_of = problem.lu_of_var();
  const auto diag = problem.diag_slot();
  m_diag_lu_.assign(m_n_, -1);
  m_mass_lu_.assign(m_n_, 0.0);
  for (std::size_t i = 0; i < m_n_; ++i) {
    const auto p = static_cast<std::size_t>(lu_of[i]);
    m_diag_lu_[p] = diag[i];
    m_mass_lu_[p] = problem.mass(static_cast<int>(i));
  }
  if (opts.cheb_linear != "schur" && opts.cheb_linear != "coupled") {
    return std::unexpected(
        std::format("cheb_linear must be 'schur' or 'coupled' (got '{}')",
                    opts.cheb_linear));
  }
  m_degrees_.clear();
  m_stats_ = {};
  m_stats_.lu.shown = lu_stats_shown(opts);
  return {};
}

std::expected<ChebyshevSolver::Degree*, std::string> ChebyshevSolver::degree(
    int n)
{
  if (const auto it = m_degrees_.find(n); it != m_degrees_.end()) {
    return it->second.get();
  }
  auto dg = std::make_unique<Degree>();
  dg->n = n;
  dg->s = cheb::nodes(n);
  dg->d = cheb::diff_matrix(n);
  dg->cos_tab = cheb::cos_table(n);
  const auto& bp = m_problem_->pattern();
  const auto nb = static_cast<Index>(m_n_);
  // coupled LU order: unknown-major, nodes reversed (window end first),
  // or the old node-major one
  dg->perm.resize(m_n_ * static_cast<std::size_t>(n));
  const auto flat = [&](Index j, Index p)
  {
    return (static_cast<std::size_t>(j) * m_n_) + static_cast<std::size_t>(p);
  };
  for (Index j = 0; j < n; ++j) {
    for (Index p = 0; p < nb; ++p) {
      dg->perm[flat(j, p)] = m_opts_.cheb_coupled_node_major
          ? (j * nb) + p
          : (p * n) + (n - 1 - j);
    }
  }
  const auto at = [&](Index j, Index p) { return dg->perm[flat(j, p)]; };
  sparse_lu::RawPatternBuilder pb(nb * n);
  for (int j = 0; j < n; ++j) {
    for (Index c = 0; c < nb; ++c) {
      for (Index q = bp.col_ptr[c]; q < bp.col_ptr[c + 1]; ++q) {
        pb.add(at(j, bp.row_idx[q]), at(j, c));
      }
    }
  }
  const auto lu_of = m_problem_->lu_of_var();
  for (int j = 0; j < n; ++j) {
    for (std::size_t i = 0; i < m_n_; ++i) {
      if (m_problem_->differential_mask()[i] == 0) {
        continue;
      }
      const Index p = lu_of[i];
      for (int k = 0; k < n; ++k) {
        if (k != j) {
          pb.add(at(j, p), at(k, p));
        }
      }
    }
  }
  dg->pattern = pb.finish(dg->slot);
  if (dg->pattern.col_ptr.empty()) {
    return std::unexpected(std::string {"invalid Chebyshev window pattern"});
  }
  if (use_schur()) {
    const auto un = static_cast<std::size_t>(n);
    const auto m1 = un + 1;
    std::vector<double> dsub(un * un);
    for (std::size_t j = 0; j < un; ++j) {
      for (std::size_t k = 0; k < un; ++k) {
        dsub[(j * un) + k] = dg->d[((j + 1) * m1) + k + 1];
      }
    }
    dg->schur.emplace();
    dg->schur->set_conditioning(newton_lu_conditioning(m_opts_));
    dg->schur->set_tally(m_lu_tally_);
    if (auto r = dg->schur->setup(bp,
                                  m_diag_lu_,
                                  m_mass_lu_,
                                  dsub,
                                  n,
                                  m_opts_.linear_solver,
                                  &m_lu_cache_,
                                  m_opts_.lu_threshold_fallback);
        !r)
    {
      return std::unexpected(r.error());
    }
    if (!m_scale_lu_.empty()) {
      dg->schur->set_variable_scales(m_scale_lu_);
    }
  }
  auto* raw = dg.get();
  m_degrees_.emplace(n, std::move(dg));
  return raw;
}

void ChebyshevSolver::reinit(double t,
                             std::span<const double> z,
                             std::span<const double> zdot)
{
  m_t_ = t;
  m_z_.assign(z.begin(), z.end());
  m_zdot_.assign(zdot.begin(), zdot.end());
  m_be_left_ = m_opts_.cheb_post_event_be_steps;
  m_j0_valid_ = false;
  for (auto& [n, dg] : m_degrees_) {
    dg->factored = false;
  }
  m_h_ = m_opts_.cheb_window;
  m_deg_ = m_opts_.cheb_degree;
  m_win_t0_ = t;
  m_win_h_ = 0.0;
  m_win_linear_ = true;
  m_win_z0_ = m_z_;
  m_coef_.clear();
  m_g_old_.assign(static_cast<std::size_t>(m_problem_->num_roots()), 0.0);
  m_problem_->roots(t, m_z_, m_g_old_);
  m_rearm_.arm(
      *m_problem_, m_opts_.root_rearm_tol, t, m_g_old_, m_opts_.root_hold);
  m_root_scratch_.offset = m_rearm_.offsets();
}

std::expected<void, std::string> ChebyshevSolver::ensure_coupled(
    Degree& dg) const
{
  if (dg.coupled_ready) {
    return {};
  }
  dg.lu.set_conditioning(newton_lu_conditioning(m_opts_));
  dg.lu.set_tally(m_lu_tally_);
  dg.lu.set_threshold_fallback(m_opts_.lu_threshold_fallback);
  if (auto r = dg.lu.setup(dg.pattern, m_opts_.linear_solver); !r) {
    return std::unexpected(r.error());
  }
  dg.coupled_ready = true;
  return {};
}

std::expected<void, std::string> ChebyshevSolver::solve_window(
    Degree& dg, bool exact, std::span<double> rhs)
{
  if (!exact && use_schur()) {
    if (!dg.schur) {
      return std::unexpected(std::string {"Schur window LU not set up"});
    }
    return dg.schur->solve(rhs);
  }
  m_perm_buf_.resize(rhs.size());
  for (std::size_t i = 0; i < rhs.size(); ++i) {
    m_perm_buf_[static_cast<std::size_t>(dg.perm[i])] = rhs[i];
  }
  if (auto r = dg.lu.solve_step(m_perm_buf_); !r) {
    return r;
  }
  for (std::size_t i = 0; i < rhs.size(); ++i) {
    rhs[i] = m_perm_buf_[static_cast<std::size_t>(dg.perm[i])];
  }
  return {};
}

void ChebyshevSolver::pass_column_weights()
{
  if (!m_w_lu_.empty()) {
    m_problem_->to_lu(m_w_, m_w_lu_);
  }
}

std::expected<void, std::string> ChebyshevSolver::assemble_window(
    Degree& dg, double h, std::span<const double> x, bool exact)
{
  const int n = dg.n;
  if (!exact && use_schur()) {
    if (!dg.schur) {
      return std::unexpected(std::string {"Schur window LU not set up"});
    }
    pass_column_weights();
    if (!m_w_lu_.empty()) {
      dg.schur->set_column_weights(m_w_lu_);
    }
    if (auto r = dg.schur->factor(m_j0_, 2.0 / h); !r) {
      return std::unexpected(r.error());
    }
    m_stats_.factorizations += static_cast<long>(dg.schur->num_blocks());
    dg.schur->record_condition(m_stats_, m_t_);
    m_stats_.lu_nnz = std::max(m_stats_.lu_nnz, dg.schur->fill_nnz());
    m_stats_.system_size = std::max(m_stats_.system_size, 2 * m_n_);
    dg.h_fact = h;
    dg.factored = true;
    return {};
  }
  if (auto r = ensure_coupled(dg); !r) {
    return r;
  }
  const auto nnzb = static_cast<Index>(m_nnz_);
  const auto m1 = static_cast<std::size_t>(n) + 1;
  std::vector<double> values(static_cast<std::size_t>(dg.pattern.nnz()), 0.0);
  std::vector<double> jac(m_nnz_);
  const double scale = 2.0 / h;
  const auto diag = m_problem_->diag_slot();
  const auto put = [&](Index e, double v)
  { values[static_cast<std::size_t>(dg.slot[e])] += v; };
  for (int j = 0; j < n; ++j) {
    std::span<const double> jj = m_j0_;
    if (exact) {
      const double tj =
          m_t_ + (0.5 * h * (dg.s[static_cast<std::size_t>(j) + 1] + 1.0));
      m_problem_->jacobian_phi(
          tj, x.subspan(static_cast<std::size_t>(j) * m_n_, m_n_), jac);
      ++m_stats_.jac_evals;
      jj = jac;
    }
    const Index off = j * nnzb;
    for (Index q = 0; q < nnzb; ++q) {
      put(off + q, jj[static_cast<std::size_t>(q)]);
    }
    const double djj = dg.d[((static_cast<std::size_t>(j) + 1) * m1)
                            + static_cast<std::size_t>(j) + 1];
    for (std::size_t i = 0; i < m_n_; ++i) {
      const double mi = m_problem_->mass(static_cast<int>(i));
      if (mi > 0.0) {
        put(off + diag[i], scale * djj * mi);
      }
    }
  }
  Index e = n * nnzb;
  for (int j = 0; j < n; ++j) {
    for (std::size_t i = 0; i < m_n_; ++i) {
      const double mi = m_problem_->mass(static_cast<int>(i));
      if (m_problem_->differential_mask()[i] == 0) {
        continue;
      }
      for (int k = 0; k < n; ++k) {
        if (k != j) {
          put(e++,
              scale * mi
                  * dg.d[((static_cast<std::size_t>(j) + 1) * m1)
                         + static_cast<std::size_t>(k) + 1]);
        }
      }
    }
  }
  if (auto r = dg.lu.factor(values, "cheb_window"); !r) {
    return std::unexpected(r.error());
  }
  ++m_stats_.factorizations;
  record_condition(dg.lu, m_stats_, m_t_, exact ? "window_exact" : "window");
  m_stats_.lu_nnz = std::max(m_stats_.lu_nnz, dg.lu.fill_nnz());
  m_stats_.system_size =
      std::max(m_stats_.system_size, static_cast<std::size_t>(n) * m_n_);
  if (!exact) {
    dg.h_fact = h;
    dg.factored = true;
  } else if (!use_schur()) {
    dg.factored = false;  // the simplified factors were overwritten
  }
  return {};
}

std::expected<ChebyshevSolver::WindowResult, std::string>
ChebyshevSolver::window(double h)
{
  auto dgr = degree(m_deg_);
  if (!dgr) {
    return std::unexpected(dgr.error());
  }
  Degree& dg = **dgr;
  const int n = dg.n;
  const auto un = static_cast<std::size_t>(n);
  const auto m1 = un + 1;
  const double t0 = m_t_;
  const double scale = 2.0 / h;
  std::vector<double> tj(m1);
  for (std::size_t j = 0; j < m1; ++j) {
    tj[j] = t0 + (0.5 * h * (dg.s[j] + 1.0));
  }
  m_problem_->error_weights(
      m_z_, m_opts_.rtol, m_opts_.atol, weight_scaling(m_opts_), m_w_);

  std::vector<double> x0(un * m_n_);
  for (std::size_t j = 0; j < un; ++j) {
    for (std::size_t i = 0; i < m_n_; ++i) {
      x0[(j * m_n_) + i] = m_z_[i] + ((tj[j + 1] - t0) * m_zdot_[i]);
    }
  }
  std::vector<double> x(x0);
  std::vector<double> res(m_n_);
  std::vector<double> zd(m_n_);
  std::vector<double> rhs(un * m_n_);
  std::vector<double> blk(m_n_);
  std::vector<double> dx(un * m_n_);
  std::vector<double> wall(un * m_n_);
  for (std::size_t j = 0; j < un; ++j) {
    std::ranges::copy(m_w_,
                      wall.begin() + static_cast<std::ptrdiff_t>(j * m_n_));
  }

  // modes: 0 simplified (stale J0 ok), 1 simplified fresh J0, 2 exact
  const int first_mode = m_opts_.cheb_simplified_newton ? 0 : 2;
  bool converged = false;
  int iters = 0;
  for (int mode = first_mode; mode <= 2 && !converged; ++mode) {
    if (mode == 1 && !m_opts_.cheb_simplified_newton) {
      continue;
    }
    x = x0;
    const bool exact = mode == 2;
    if (!exact) {
      if (mode == 1 || !m_j0_valid_) {
        m_problem_->jacobian_phi(t0, m_z_, m_j0_);
        ++m_stats_.jac_evals;
        m_j0_valid_ = true;
        dg.factored = false;
      }
      // the factorisation of H_fact serves a window of length H while
      // |H_fact / H − 1| <= cheb_refactor_tol (simplified Newton with a
      // slightly stale 2/H; 0 = refactor on any change)
      if (!dg.factored
          || std::abs((dg.h_fact / h) - 1.0) > m_opts_.cheb_refactor_tol)
      {
        if (auto r = assemble_window(dg, h, x, /*exact=*/false); !r) {
          return std::unexpected(r.error());
        }
      }
    }
    double old = 0.0;
    for (int m = 0; m < k_fixed_newton_max_iter; ++m) {
      if (exact) {
        if (auto r = assemble_window(dg, h, x, /*exact=*/true); !r) {
          return std::unexpected(r.error());
        }
      }
      for (std::size_t j = 0; j < un; ++j) {
        // z' at node j+1 from all nodes (node 0 = window start)
        for (std::size_t i = 0; i < m_n_; ++i) {
          double s = dg.d[(j + 1) * m1] * m_z_[i];
          for (std::size_t k = 0; k < un; ++k) {
            s += dg.d[((j + 1) * m1) + k + 1] * x[(k * m_n_) + i];
          }
          zd[i] = scale * s;
        }
        m_problem_->residual(
            tj[j + 1],
            std::span<const double> {x}.subspan(j * m_n_, m_n_),
            zd,
            res);
        for (auto& r : res) {
          r = -r;
        }
        m_problem_->to_lu(res, blk);
        std::ranges::copy(blk,
                          rhs.begin() + static_cast<std::ptrdiff_t>(j * m_n_));
      }
      if (auto r = solve_window(dg, exact, rhs); !r) {
        return std::unexpected(r.error());
      }
      ++m_stats_.solves;
      ++m_stats_.newton_iters;
      ++iters;
      for (std::size_t j = 0; j < un; ++j) {
        m_problem_->from_lu(
            std::span<const double> {rhs}.subspan(j * m_n_, m_n_),
            std::span<double> {dx}.subspan(j * m_n_, m_n_));
      }
      for (std::size_t q = 0; q < x.size(); ++q) {
        x[q] += dx[q];
      }
      const double nrm = wrms_norm(dx, wall);
      if (!std::isfinite(nrm)) {
        break;
      }
      if (nrm <= m_opts_.cheb_newton_tol) {
        converged = true;
        break;
      }
      if (m > 0 && nrm > 0.9 * old) {
        break;
      }
      old = nrm;
    }
  }
  m_last_iters_ = iters;
  if (!converged) {
    m_j0_valid_ = false;
    return WindowResult::newton_fail;
  }

  // error: tail of the Chebyshev coefficients
  std::vector<double> f(m1);
  std::vector<double> tail(m_n_, 0.0);
  std::vector<double> tail_lo(m_n_, 0.0);
  std::vector<std::vector<double>> coef(m_n_);
  for (std::size_t i = 0; i < m_n_; ++i) {
    f[0] = m_z_[i];
    for (std::size_t j = 0; j < un; ++j) {
      f[j + 1] = x[(j * m_n_) + i];
    }
    coef[i].resize(m1);
    cheb::coefficients(f, dg.cos_tab, coef[i]);
    tail[i] = std::abs(coef[i][un - 1]) + std::abs(coef[i][un]);
    if (n >= 4) {
      tail_lo[i] = std::abs(coef[i][un - 3]) + std::abs(coef[i][un - 2]);
    }
  }
  const double err = wrms_norm(tail, m_w_, m_err_mask_);
  const double err_lo = wrms_norm(tail_lo, m_w_, m_err_mask_);
  m_last_err_ = err;
  m_last_rho_ =
      err_lo > 0.0 ? std::clamp(std::sqrt(err / err_lo), 0.05, 0.99) : 0.5;
  // !(err <= 1.0): a NaN tail (a contaminated window) is rejected like an
  // error above 1; cheb_fixed keeps its "accept every window" semantics
  if (!(err <= 1.0) && !m_opts_.cheb_fixed) {
    return WindowResult::error_fail;
  }
  // a state the Newton iterations left non-finite is garbage under any
  // error test, cheb_fixed included
  if (!std::ranges::all_of(std::span<const double> {x}.subspan(
                               static_cast<std::ptrdiff_t>((un - 1) * m_n_)),
                           [](double v) { return std::isfinite(v); }))
  {
    return WindowResult::error_fail;
  }
  // accept
  m_coef_ = std::move(coef);
  m_win_t0_ = t0;
  m_win_h_ = h;
  m_win_linear_ = false;
  m_t_ = t0 + h;
  std::copy(x.begin() + static_cast<std::ptrdiff_t>((un - 1) * m_n_),
            x.end(),
            m_z_.begin());
  m_problem_->derivatives(m_t_, m_z_, m_zdot_);
  ++m_stats_
        .order_count[static_cast<std::size_t>(std::min(n, k_cheb_degree_cap))];
  return WindowResult::accepted;
}

void ChebyshevSolver::step_nodes(double t_new, std::vector<double>& out) const
{
  out.clear();
  if (!m_win_linear_ && !m_coef_.empty() && m_coef_.front().size() > 1) {
    const auto s = cheb::nodes(static_cast<int>(m_coef_.front().size()) - 1);
    const double eps = 1e-12 * std::max(1.0, std::abs(t_new));
    for (std::size_t j = 1; j < s.size(); ++j) {  // node 0 = window start
      const double tj = m_win_t0_ + (0.5 * m_win_h_ * (s[j] + 1.0));
      if (tj < t_new - eps) {
        out.push_back(tj);
      }
    }
  }
  out.push_back(t_new);
}

std::expected<bool, std::string> ChebyshevSolver::be_step(double h)
{
  const double t_new = m_t_ + h;
  const double alpha = 1.0 / h;
  m_problem_->error_weights(
      m_z_, m_opts_.rtol, m_opts_.atol, weight_scaling(m_opts_), m_w_);
  std::vector<double> z(m_z_);
  std::vector<double> zd(m_n_);
  std::vector<double> res(m_n_);
  std::vector<double> rhs(m_n_);
  std::vector<double> dz(m_n_);
  for (int m = 0; m < 20; ++m) {
    m_problem_->jacobian_phi(t_new, z, m_be_jphi_);
    ++m_stats_.jac_evals;
    m_problem_->combine(m_be_jphi_, alpha, m_be_vals_);
    pass_column_weights();
    if (!m_w_lu_.empty()) {
      m_be_lu_.set_column_weights(m_w_lu_);
    }
    if (auto r = m_be_lu_.factor(m_be_vals_, "cheb_be"); !r) {
      return std::unexpected(r.error());
    }
    ++m_stats_.factorizations;
    record_condition(m_be_lu_, m_stats_, t_new, "be_step");
    for (std::size_t i = 0; i < m_n_; ++i) {
      zd[i] = alpha * (z[i] - m_z_[i]);
    }
    m_problem_->residual(t_new, z, zd, res);
    for (auto& r : res) {
      r = -r;
    }
    m_problem_->to_lu(res, rhs);
    if (auto r = m_be_lu_.solve_step(rhs); !r) {
      return std::unexpected(r.error());
    }
    ++m_stats_.solves;
    ++m_stats_.newton_iters;
    m_problem_->from_lu(rhs, dz);
    for (std::size_t i = 0; i < m_n_; ++i) {
      z[i] += dz[i];
    }
    if (wrms_norm(dz, m_w_) <= m_opts_.cheb_newton_tol) {
      m_win_t0_ = m_t_;
      m_win_h_ = h;
      m_win_linear_ = true;
      m_win_z0_ = m_z_;
      m_t_ = t_new;
      m_z_ = std::move(z);
      m_win_z1_ = m_z_;
      m_problem_->derivatives(m_t_, m_z_, m_zdot_);
      return true;
    }
  }
  return false;
}

std::expected<AdvanceResult, std::string> ChebyshevSolver::advance(
    double t_stop, const StepObserver& observer)
{
  const auto nr = static_cast<std::size_t>(m_problem_->num_roots());
  m_g_new_.assign(nr, 0.0);
  std::vector<double> zt(m_n_);
  while (t_stop - m_t_ > 1e-12 * std::max(1.0, std::abs(t_stop))) {
    const double rem = t_stop - m_t_;
    const double t_old = m_t_;
    if (m_be_left_ > 0) {
      const double hb = std::min(m_opts_.cheb_be_step, rem);
      auto r = be_step(hb);
      if (!r) {
        return std::unexpected(r.error());
      }
      if (!*r) {
        return std::unexpected(
            std::format("cheb: damping step failed at t = {:.9f}", m_t_));
      }
      --m_be_left_;
      ++m_stats_.be_steps;
    } else {
      double h = std::min(m_h_, m_opts_.cheb_window_max);
      if (rem <= 1.05 * h) {
        h = rem;
      }
      auto r = window(h);
      if (!r) {
        return std::unexpected(r.error());
      }
      const int n = m_deg_;
      if (*r == WindowResult::newton_fail) {
        ++m_stats_.rejected_newton;
        m_h_ = h * 0.5;
      } else if (*r == WindowResult::error_fail) {
        ++m_stats_.rejected_error;
        if (!std::isfinite(m_last_err_)) {
          m_h_ = h * 0.5;  // garbage estimate: shrink blindly
        } else if (m_opts_.cheb_adapt_degree && n + 2 <= m_opts_.cheb_max_degree
                   && m_last_rho_ < 0.8)
        {
          m_deg_ = n + 2;
          m_h_ = h;
        } else {
          m_h_ = h
              * std::clamp(
                     std::pow(0.25 / m_last_err_, 1.0 / (n + 1)), 0.2, 0.7);
        }
      } else {
        ++m_stats_.steps;
        m_stats_.h_max_used = std::max(m_stats_.h_max_used, h);
        m_stats_.h_min_used =
            m_stats_.h_min_used == 0.0 ? h : std::min(m_stats_.h_min_used, h);
        const double fgrow = std::clamp(
            std::pow(0.25 / std::max(m_last_err_, 1e-14), 1.0 / (n + 1)),
            0.5,
            2.0);
        // a small growth keeps H (and the window factorisations)
        const bool freeze = fgrow >= 1.0 && fgrow <= m_opts_.cheb_h_freeze;
        if (m_opts_.cheb_fixed) {
          m_h_ = m_opts_.cheb_window;
        } else {
          m_h_ = freeze ? h : h * fgrow;
        }
        if (m_opts_.cheb_adapt_degree && !m_opts_.cheb_fixed) {
          if (m_last_err_ > 0.25 && n + 2 <= m_opts_.cheb_max_degree) {
            m_deg_ = n + 2;
          } else if (m_last_err_ < 1e-4 && n - 2 >= m_opts_.cheb_min_degree) {
            m_deg_ = n - 2;
          }
        }
        if (m_last_iters_ > 4) {
          m_j0_valid_ = false;  // slow: refresh J0 at the next window
        }
      }
      if (*r != WindowResult::accepted) {
        if (m_h_ < m_opts_.h_min) {
          return std::unexpected(std::format(
              "cheb: window {:.3e} below h_min at t = {:.9f}", m_h_, m_t_));
        }
        continue;
      }
    }
    // roots: sign changes between successive sample points of the step
    if (nr > 0) {
      const Interpolant interp = [this](double t, std::span<double> z)
      { interpolate(t, z); };
      const int samples = m_win_linear_ ? 1 : std::max(4, m_deg_);
      std::vector<double> ga(m_g_old_);
      double ta = t_old;
      std::optional<RootHit> hit;
      for (int q = 1; q <= samples && !hit; ++q) {
        const double tb = t_old + ((m_t_ - t_old) * q / samples);
        if (q == samples) {
          m_problem_->roots(m_t_, m_z_, m_g_new_);
          m_rearm_.apply(m_g_new_);
        } else {
          interpolate(tb, zt);
          m_problem_->roots(tb, zt, m_g_new_);
          m_rearm_.apply(m_g_new_);
        }
        hit = locate_root(*m_problem_,
                          interp,
                          ta,
                          ga,
                          tb,
                          m_g_new_,
                          root_time_tol(tb),
                          m_root_scratch_);
        ga = m_g_new_;
        ta = tb;
      }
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
  }
  m_t_ = t_stop;
  return AdvanceResult {.t = m_t_, .root = false, .root_index = {}};
}

void ChebyshevSolver::interpolate(double t, std::span<double> z) const
{
  if (m_win_h_ <= 0.0) {
    std::ranges::copy(m_z_, z.begin());
    return;
  }
  if (m_win_linear_) {
    const double s = (t - m_win_t0_) / m_win_h_;
    // the end point of a damping step is the state right after it
    for (std::size_t i = 0; i < m_n_; ++i) {
      z[i] = ((1.0 - s) * m_win_z0_[i]) + (s * m_win_z1_[i]);
    }
    return;
  }
  const double s = (2.0 * (t - m_win_t0_) / m_win_h_) - 1.0;
  for (std::size_t i = 0; i < m_n_; ++i) {
    z[i] = cheb::clenshaw(m_coef_[i], s);
  }
}

}  // namespace gtopt::stab
