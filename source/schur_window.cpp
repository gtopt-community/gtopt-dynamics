// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      schur_window.cpp
 * @brief     Decoupled solve of the Chebyshev window Newton system
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 */

#include <algorithm>
#include <format>
#include <ranges>
#include <span>
#include <vector>

#include <gtopt_stability/schur_window.hpp>

namespace gtopt::stab
{

std::expected<void, std::string> SchurWindowLu::setup(
    const sparse_lu::Pattern& base,
    std::span<const Index> diag_lu,
    std::span<const double> mass_lu,
    std::span<const double> d,
    int nn,
    std::string_view backend,
    sparse_lu::SymbolicCache* cache,
    bool threshold_fallback)
{
  m_n_ = static_cast<std::size_t>(base.n);
  m_nn_ = static_cast<std::size_t>(nn);
  m_nnz_ = static_cast<std::size_t>(base.nnz());
  m_s_ = 0.0;
  if (diag_lu.size() != m_n_ || mass_lu.size() != m_n_) {
    return std::unexpected(std::string {"Schur window: size mismatch"});
  }
  auto schur = dense::real_schur(d, nn);
  if (!schur) {
    return std::unexpected(std::format(
        "Schur window: the QR iteration did not converge (N = {})", nn));
  }
  m_schur_ = std::move(*schur);
  m_diag_lu_.assign(diag_lu.begin(), diag_lu.end());
  m_mass_.assign(mass_lu.begin(), mass_lu.end());

  bool any_pair = false;
  for (std::size_t k = 0; k < m_nn_; ++k) {
    any_pair = any_pair || m_schur_.block[k] == 2;
  }
  if (any_pair) {
    // 2n pattern, the two copies of each unknown interleaved
    const auto n = static_cast<Index>(m_n_);
    sparse_lu::RawPatternBuilder pb(2 * n);
    std::vector<Index> ea(m_nnz_);
    std::vector<Index> eb(m_nnz_);
    for (Index c = 0; c < n; ++c) {
      for (Index q = base.col_ptr[c]; q < base.col_ptr[c + 1]; ++q) {
        const Index r = base.row_idx[q];
        const auto uq = static_cast<std::size_t>(q);
        ea[uq] = pb.add(2 * r, 2 * c);
        eb[uq] = pb.add((2 * r) + 1, (2 * c) + 1);
      }
    }
    std::vector<Index> eu(m_n_, -1);
    std::vector<Index> el(m_n_, -1);
    for (Index p = 0; p < n; ++p) {
      const auto up = static_cast<std::size_t>(p);
      if (m_mass_[up] != 0.0) {
        eu[up] = pb.add(2 * p, (2 * p) + 1);
        el[up] = pb.add((2 * p) + 1, 2 * p);
      }
    }
    IndexVector<Index> slot;
    m_pair_pattern_ = pb.finish(slot);
    if (m_pair_pattern_.col_ptr.empty()) {
      return std::unexpected(std::string {"Schur window: invalid pattern"});
    }
    const auto at = [&](Index e) { return e < 0 ? Index {-1} : slot[e]; };
    m_slot_a_.resize(m_nnz_);
    m_slot_b_.resize(m_nnz_);
    for (std::size_t q = 0; q < m_nnz_; ++q) {
      m_slot_a_[q] = at(ea[q]);
      m_slot_b_[q] = at(eb[q]);
    }
    m_slot_u_.resize(m_n_);
    m_slot_l_.resize(m_n_);
    for (std::size_t p = 0; p < m_n_; ++p) {
      m_slot_u_[p] = at(eu[p]);
      m_slot_l_[p] = at(el[p]);
    }
    m_pair_vals_.assign(static_cast<std::size_t>(m_pair_pattern_.nnz()), 0.0);
  }

  m_blocks_.clear();
  for (std::size_t k = 0; k < m_nn_;) {
    const bool pair = m_schur_.block[k] == 2;
    Block b;
    b.k = k;
    b.pair = pair;
    m_blocks_.push_back(std::move(b));
    k += pair ? 2 : 1;
  }
  for (auto& b : m_blocks_) {
    b.lu.set_conditioning(m_conditioning_);
    b.lu.set_tally(m_tally_);
    b.lu.set_threshold_fallback(threshold_fallback);
    if (auto r = b.lu.setup(b.pair ? m_pair_pattern_ : base, backend, cache);
        !r)
    {
      return r;
    }
  }
  m_vals_.assign(m_nnz_, 0.0);
  m_y_.assign(m_nn_ * m_n_, 0.0);
  m_rhs2_.assign(2 * m_n_, 0.0);
  m_w2_.assign(
      any_pair && m_conditioning_.scaling == LuScaling::weights ? 2 * m_n_ : 0,
      1.0);
  return {};
}

void SchurWindowLu::set_column_weights(std::span<const double> w_lu)
{
  if (w_lu.size() != m_n_) {
    return;
  }
  for (std::size_t p = 0; p < m_n_ && !m_w2_.empty(); ++p) {
    m_w2_[2 * p] = w_lu[p];
    m_w2_[(2 * p) + 1] = w_lu[p];
  }
  for (auto& b : m_blocks_) {
    if (!b.pair) {
      b.lu.set_column_weights(w_lu);
    } else if (!m_w2_.empty()) {
      b.lu.set_column_weights(m_w2_);
    }
  }
}

void SchurWindowLu::set_variable_scales(std::span<const double> s_lu)
{
  if (s_lu.size() != m_n_) {
    return;
  }
  std::vector<double> s2(2 * m_n_, 1.0);
  for (std::size_t p = 0; p < m_n_; ++p) {
    s2[2 * p] = s_lu[p];
    s2[(2 * p) + 1] = s_lu[p];
  }
  for (auto& b : m_blocks_) {
    b.lu.set_variable_scales(b.pair ? std::span<const double> {s2} : s_lu);
  }
}

std::expected<void, std::string> SchurWindowLu::factor(
    std::span<const double> jvals, double s)
{
  const auto& t = m_schur_.t;
  const std::size_t nn = m_nn_;
  for (auto& b : m_blocks_) {
    const std::size_t k = b.k;
    if (!b.pair) {
      std::ranges::copy(jvals, m_vals_.begin());
      const double c = s * t[(k * nn) + k];
      for (std::size_t p = 0; p < m_n_; ++p) {
        m_vals_[static_cast<std::size_t>(m_diag_lu_[p])] += c * m_mass_[p];
      }
      if (auto r = b.lu.factor(m_vals_, "cheb_schur"); !r) {
        return std::unexpected(std::format(
            "Chebyshev Schur block {} (real, N = {}): {}", k, nn, r.error()));
      }
      continue;
    }
    const double t11 = s * t[(k * nn) + k];
    const double t12 = s * t[(k * nn) + k + 1];
    const double t21 = s * t[((k + 1) * nn) + k];
    const double t22 = s * t[((k + 1) * nn) + k + 1];
    std::ranges::fill(m_pair_vals_, 0.0);
    for (std::size_t q = 0; q < m_nnz_; ++q) {
      m_pair_vals_[static_cast<std::size_t>(m_slot_a_[q])] = jvals[q];
      m_pair_vals_[static_cast<std::size_t>(m_slot_b_[q])] = jvals[q];
    }
    for (std::size_t p = 0; p < m_n_; ++p) {
      const double m = m_mass_[p];
      if (m == 0.0) {
        continue;
      }
      const auto qd = static_cast<std::size_t>(m_diag_lu_[p]);
      m_pair_vals_[static_cast<std::size_t>(m_slot_a_[qd])] += t11 * m;
      m_pair_vals_[static_cast<std::size_t>(m_slot_b_[qd])] += t22 * m;
      m_pair_vals_[static_cast<std::size_t>(m_slot_u_[p])] = t12 * m;
      m_pair_vals_[static_cast<std::size_t>(m_slot_l_[p])] = t21 * m;
    }
    if (auto r = b.lu.factor(m_pair_vals_, "cheb_schur_pair"); !r) {
      return std::unexpected(
          std::format("Chebyshev Schur block {} (complex pair, N = {}): {}",
                      k,
                      nn,
                      r.error()));
    }
  }
  m_s_ = s;
  return {};
}

void SchurWindowLu::record_condition(SolverStats& stats, double t)
{
  for (auto& b : m_blocks_) {
    gtopt::stab::record_condition(b.lu, stats, t, "window");
  }
}

std::expected<void, std::string> SchurWindowLu::solve(std::span<double> r)
{
  const std::size_t n = m_n_;
  const std::size_t nn = m_nn_;
  const auto& q = m_schur_.q;
  const auto& t = m_schur_.t;
  // y = (Qᵀ⊗I) r
  std::ranges::fill(m_y_, 0.0);
  for (std::size_t j = 0; j < nn; ++j) {
    const double* rj = r.data() + (j * n);
    for (std::size_t k = 0; k < nn; ++k) {
      const double qjk = q[(j * nn) + k];
      if (qjk == 0.0) {
        continue;
      }
      double* yk = m_y_.data() + (k * n);
      for (std::size_t p = 0; p < n; ++p) {
        yk[p] += qjk * rj[p];
      }
    }
  }
  // block back-substitution: z overwrites y, last block first
  const auto couple = [&](std::size_t row, std::size_t from)
  {
    // y_row -= s Σ_{l >= from} T(row, l) M z_l
    double* yr = m_y_.data() + (row * n);
    for (std::size_t l = from; l < nn; ++l) {
      const double c = m_s_ * t[(row * nn) + l];
      if (c == 0.0) {
        continue;
      }
      const double* zl = m_y_.data() + (l * n);
      for (std::size_t p = 0; p < n; ++p) {
        yr[p] -= c * m_mass_[p] * zl[p];
      }
    }
  };
  for (auto& b : std::views::reverse(m_blocks_)) {
    const std::size_t k = b.k;
    const std::size_t end = k + (b.pair ? 2 : 1);
    couple(k, end);
    if (!b.pair) {
      if (auto res =
              b.lu.solve_step(std::span<double> {m_y_}.subspan(k * n, n));
          !res)
      {
        return res;
      }
      continue;
    }
    couple(k + 1, end);
    double* y1 = m_y_.data() + (k * n);
    double* y2 = m_y_.data() + ((k + 1) * n);
    for (std::size_t p = 0; p < n; ++p) {
      m_rhs2_[2 * p] = y1[p];
      m_rhs2_[(2 * p) + 1] = y2[p];
    }
    if (auto res = b.lu.solve_step(m_rhs2_); !res) {
      return res;
    }
    for (std::size_t p = 0; p < n; ++p) {
      y1[p] = m_rhs2_[2 * p];
      y2[p] = m_rhs2_[(2 * p) + 1];
    }
  }
  // x = (Q⊗I) z
  std::ranges::fill(r, 0.0);
  for (std::size_t j = 0; j < nn; ++j) {
    double* rj = r.data() + (j * n);
    for (std::size_t k = 0; k < nn; ++k) {
      const double qjk = q[(j * nn) + k];
      if (qjk == 0.0) {
        continue;
      }
      const double* zk = m_y_.data() + (k * n);
      for (std::size_t p = 0; p < n; ++p) {
        rj[p] += qjk * zk[p];
      }
    }
  }
  return {};
}

std::size_t SchurWindowLu::fill_nnz() const noexcept
{
  std::size_t best = 0;
  for (const auto& b : m_blocks_) {
    best = std::max(best, b.lu.fill_nnz());
  }
  return best;
}

}  // namespace gtopt::stab
