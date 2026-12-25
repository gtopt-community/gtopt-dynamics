// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      network_dae.cpp
 * @brief     Network algebraic block
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 */

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <format>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <utility>

#include <gtopt_stability/models/network_dae.hpp>
#include <gtopt_stability/playback.hpp>

namespace gtopt::stab
{

namespace
{

/// Y_ft != Y_tf: a phase shifter, whatever its status or tap.
[[nodiscard]] bool shifts_phase(const NetBranch& br) noexcept
{
  return br.pi.yft != br.pi.ytf || (br.spec && br.spec->shift != 0.0);
}

}  // namespace

NetworkDae::NetworkDae(const DaeContext& ctx,
                       std::vector<NetBranch> branches,
                       std::vector<Complex> y_shunt)
    : m_ctx_(ctx)
    , m_branches_(std::move(branches))
    , m_y_shunt_(std::move(y_shunt))
    , m_y_fault_(m_y_shunt_.size(), Complex {})
    , m_y_step_(m_y_shunt_.size(), Complex {})
    , m_y_switched_(m_y_shunt_.size(), Complex {})
{
  build_admittance();
}

std::array<Complex, 4> split_branch_blocks(const acpf::BranchBlocks& pi,
                                           double alpha,
                                           Complex y_point,
                                           Complex z_extra) noexcept
{
  if (pi.ys == Complex {}) {
    // no series element (a zero-impedance branch left open): nothing
    // to split
    return {pi.yff, pi.yft, pi.ytf, pi.ytt};
  }
  const double a = std::clamp(alpha, 0.0, 1.0);
  const Complex z = 1.0 / pi.ys;
  const Complex zb = (1.0 - a) * z;
  // the two-port on the series side of the tap, the point eliminated:
  // with y_a = 1/z_a, y_b = 1/z_b, Y_pp = y_a + y_b + y_p,
  // Y'ff = y_a(y_b + y_p)/Y_pp, Y'ft = −y_a·y_b/Y_pp, Y'tt = y_b(y_a +
  // y_p)/Y_pp, written with impedances so that z_a = 0 or z_b = 0 is no
  // division
  Complex yff {};
  Complex yft {};
  Complex ytt {};
  if (!std::isfinite(std::abs(z_extra))) {
    ytt = y_point / (1.0 + (zb * y_point));
  } else {
    const Complex za = (a * z) + z_extra;
    const Complex d = za + zb + (za * zb * y_point);
    yff = (1.0 + (zb * y_point)) / d;
    yft = -1.0 / d;
    ytt = (1.0 + (za * y_point)) / d;
  }
  const Complex jb {0.0, pi.b_to};  // b/2, series side
  const Complex t = pi.t;
  return {
      (yff + jb) / std::norm(t),
      yft / std::conj(t),
      yft / t,
      ytt + jb,
  };
}

std::array<Complex, 4> NetworkDae::blocks(const NetBranch& br)
{
  if (!br.active) {
    return {Complex {}, Complex {}, Complex {}, Complex {}};
  }
  if (br.modified) {
    return br.y_mod;
  }
  return {br.pi.yff, br.pi.yft, br.pi.ytf, br.pi.ytt};
}

Complex NetworkDae::shunt(int b) const
{
  const auto i = static_cast<std::size_t>(b);
  // faults before load steps: with no load step the sum is the one of
  // the static + fault shunts bit for bit (adding +0.0); likewise the
  // switched shunts
  return m_y_shunt_[i] + m_y_fault_[i] + m_y_step_[i] + m_y_switched_[i];
}

void NetworkDae::build_admittance()
{
  const auto nb = m_y_shunt_.size();
  // guard rails of the flat rows: the kernels index z and phi directly
  if (m_ctx_.bus.size() < nb) {
    throw std::logic_error(
        std::format("NetworkDae: {} bus unknown pairs for {} buses",
                    m_ctx_.bus.size(),
                    nb));
  }
  for (std::size_t b = 0; b < nb; ++b) {
    if (m_ctx_.bus[b].vi.pos() != m_ctx_.bus[b].vr.pos() + 1) {
      throw std::logic_error(std::format(
          "NetworkDae: Vi of bus {} must be the unknown after its Vr", b));
    }
  }
  std::vector<std::vector<int>> cols(nb);
  for (const auto& br : m_branches_) {
    if (br.from < 0 || br.to < 0 || std::cmp_greater_equal(br.from, nb)
        || std::cmp_greater_equal(br.to, nb))
    {
      throw std::logic_error(std::format(
          "NetworkDae: branch {}-{} outside the {} buses", br.from, br.to, nb));
    }
    if (br.from != br.to) {
      cols[static_cast<std::size_t>(br.from)].push_back(br.to);
      cols[static_cast<std::size_t>(br.to)].push_back(br.from);
    }
  }
  auto& y = m_y_;
  y = {};
  y.row.reserve(nb + 1);
  y.row.push_back(0);
  for (std::size_t b = 0; b < nb; ++b) {
    auto& c = cols[b];
    std::ranges::sort(c);
    const auto dup = std::ranges::unique(c);
    c.erase(dup.begin(), dup.end());
    y.bus.push_back(static_cast<int>(b));
    y.bus.insert(y.bus.end(), c.begin(), c.end());
    y.row.push_back(static_cast<int>(y.bus.size()));
  }
  const auto entry = [&](int i, int j) -> int
  {
    const auto first = y.row[static_cast<std::size_t>(i)];
    if (i == j) {
      return first;
    }
    const auto end = y.row[static_cast<std::size_t>(i) + 1];
    const auto it =
        std::lower_bound(y.bus.begin() + first + 1, y.bus.begin() + end, j);
    return static_cast<int>(it - y.bus.begin());
  };
  const auto nnz = y.bus.size();
  y.vr.resize(nnz);
  y.mirror.resize(nnz);
  y.one_way.assign(nnz, 0);
  y.g.assign(nnz, 0.0);
  y.b.assign(nnz, 0.0);
  for (std::size_t b = 0; b < nb; ++b) {
    for (int q = y.row[b]; q < y.row[b + 1]; ++q) {
      const auto uq = static_cast<std::size_t>(q);
      y.vr[uq] = static_cast<int>(m_ctx_.bus_vars(y.bus[uq]).vr.pos());
      y.mirror[uq] = entry(y.bus[uq], static_cast<int>(b));
    }
  }
  // the ends of each bus, by branch (a counting sort)
  y.end_row.assign(nb + 1, 0);
  for (const auto& br : m_branches_) {
    ++y.end_row[static_cast<std::size_t>(br.from) + 1];
    ++y.end_row[static_cast<std::size_t>(br.to) + 1];
  }
  for (std::size_t b = 0; b < nb; ++b) {
    y.end_row[b + 1] += y.end_row[b];
  }
  y.end.resize(2 * m_branches_.size());
  y.end_current.resize(y.end.size());
  y.shunt_g.assign(nb, 0.0);
  y.shunt_b.assign(nb, 0.0);
  std::vector<int> next(y.end_row.begin(), y.end_row.end() - 1);
  for (std::size_t k = 0; k < m_branches_.size(); ++k) {
    const auto& br = m_branches_[k];
    for (const bool from : {true, false}) {
      const int own = from ? br.from : br.to;
      const int other = from ? br.to : br.from;
      const int q = entry(own, other);
      const auto e =
          static_cast<std::size_t>(next[static_cast<std::size_t>(own)]++);
      y.end[e] = {
          .branch = static_cast<int>(k),
          .from = from,
          .other = q,
      };
      y.end_current[e] = {
          .from_vr = static_cast<int>(m_ctx_.bus_vars(br.from).vr.pos()),
          .to_vr = static_cast<int>(m_ctx_.bus_vars(br.to).vr.pos()),
      };
      // a property of the branch, never of its status: an open phase
      // shifter that closes later needs its two blocks
      if (shifts_phase(br)) {
        y.one_way[static_cast<std::size_t>(q)] = 1;
      }
    }
  }
  for (std::size_t b = 0; b < nb; ++b) {
    restamp_bus(static_cast<int>(b));
  }
}

void NetworkDae::restamp_bus(int b)
{
  auto& y = m_y_;
  const auto ub = static_cast<std::size_t>(b);
  const auto diag = static_cast<std::size_t>(y.row[ub]);
  for (int q = y.row[ub]; q < y.row[ub + 1]; ++q) {
    y.g[static_cast<std::size_t>(q)] = 0.0;
    y.b[static_cast<std::size_t>(q)] = 0.0;
  }
  const auto add = [&y](std::size_t q, Complex v)
  {
    y.g[q] += v.real();
    y.b[q] += v.imag();
  };
  for (int e = y.end_row[ub]; e < y.end_row[ub + 1]; ++e) {
    const auto& end = y.end[static_cast<std::size_t>(e)];
    const auto v = blocks(m_branches_[static_cast<std::size_t>(end.branch)]);
    add(diag, end.from ? v[0] : v[3]);
    add(static_cast<std::size_t>(end.other), end.from ? v[1] : v[2]);
    const Complex yf = end.from ? v[0] : v[2];
    const Complex yt = end.from ? v[1] : v[3];
    auto& c = y.end_current[static_cast<std::size_t>(e)];
    c.gf = yf.real();
    c.bf = yf.imag();
    c.gt = yt.real();
    c.bt = yt.imag();
  }
  const Complex ys = shunt(b);
  add(diag, ys);
  y.shunt_g[ub] = ys.real();
  y.shunt_b[ub] = ys.imag();
  ++m_revision_;
}

void NetworkDae::restamp_branch(int k)
{
  const auto& br = m_branches_[static_cast<std::size_t>(k)];
  restamp_bus(br.from);
  if (br.to != br.from) {
    restamp_bus(br.to);
  }
}

void NetworkDae::residual(double /*t*/,
                          std::span<const double> z,
                          std::span<double> phi) const
{
  // I = Y V, bus by bus: the ends of its branches in branch order, each
  // Y_f·V_from then Y_t·V_to, and its shunts last.  The real balance is
  // the row of Vi, the imaginary one the row of Vr (BusVars::kcl_re /
  // kcl_im)
  const auto& y = m_y_;
  const auto nb = m_y_shunt_.size();
  for (std::size_t b = 0; b < nb; ++b) {
    const auto own =
        static_cast<std::size_t>(y.vr[static_cast<std::size_t>(y.row[b])]);
    double re = phi[own + 1];
    double im = phi[own];
    const auto add = [&](double g, double s, std::size_t at)
    {
      const double vr = z[at];
      const double vi = z[at + 1];
      re += (g * vr) - (s * vi);
      im += (g * vi) + (s * vr);
    };
    const auto end = static_cast<std::size_t>(y.end_row[b + 1]);
    for (auto e = static_cast<std::size_t>(y.end_row[b]); e < end; ++e) {
      const auto& c = y.end_current[e];
      add(c.gf, c.bf, static_cast<std::size_t>(c.from_vr));
      add(c.gt, c.bt, static_cast<std::size_t>(c.to_vr));
    }
    add(y.shunt_g[b], y.shunt_b[b], own);
    phi[own + 1] = re;
    phi[own] = im;
  }
}

void NetworkDae::override_residual(double t,
                                   std::span<const double> z,
                                   std::span<double> phi) const
{
  for (std::size_t k = 0; k < m_infinite_.size(); ++k) {
    if (m_source_on_[k] == 0) {
      continue;
    }
    const auto& bv = m_ctx_.bus_vars(m_infinite_[k]);
    const Complex e = ideal_source_voltage(k, t);
    row(phi, eq_of(bv.vr)) = at(z, bv.vr) - e.real();
    row(phi, eq_of(bv.vi)) = at(z, bv.vi) - e.imag();
  }
}

void NetworkDae::jacobian(double /*t*/,
                          std::span<const double> /*z*/,
                          JacobianSink& jac) const
{
  // The entries of Y, symmetric by construction: block (i, j) of a pair
  // of buses without a phase shifter is written with add_symmetric, whose
  // mirrors are the four entries of block (j, i).
  const auto& y = m_y_;
  const auto block = [&](std::size_t q, const BusVars& bi, const BusVars& bj)
  {
    // the four one-way entries of block (i, j).  grep landmark: with the
    // diagonal below, the network's add_unsymmetric list
    jac.add_unsymmetric(bi.kcl_re(), bj.vr, y.g[q]);
    jac.add_unsymmetric(bi.kcl_re(), bj.vi, -y.b[q]);
    jac.add_unsymmetric(bi.kcl_im(), bj.vr, y.b[q]);
    jac.add_unsymmetric(bi.kcl_im(), bj.vi, y.g[q]);
  };
  for (std::size_t b = 0; b < m_y_shunt_.size(); ++b) {
    const auto& bi = m_ctx_.bus_vars(static_cast<int>(b));
    const auto diag = static_cast<std::size_t>(y.row[b]);
    // the bus's own 2x2: one reciprocal pair (Vr's column in Vi's row and
    // vice versa) and the two true diagonals
    jac.add_symmetric(bi.kcl_re(), bi.vr, y.g[diag]);
    jac.add_unsymmetric(bi.kcl_re(), bi.vi, -y.b[diag]);
    jac.add_unsymmetric(bi.kcl_im(), bi.vr, y.b[diag]);
    const auto end = static_cast<std::size_t>(y.row[b + 1]);
    for (auto q = diag + 1; q < end; ++q) {
      if (std::cmp_less(y.bus[q], b)) {
        continue;  // written with the row of the other bus
      }
      const auto& bj = m_ctx_.bus_vars(y.bus[q]);
      if (y.one_way[q] != 0) {
        block(q, bi, bj);
        block(static_cast<std::size_t>(y.mirror[q]), bj, bi);
        continue;
      }
      jac.add_symmetric(bi.kcl_re(), bj.vr, y.g[q]);
      jac.add_symmetric(bi.kcl_re(), bj.vi, -y.b[q]);
      jac.add_symmetric(bi.kcl_im(), bj.vr, y.b[q]);
      jac.add_symmetric(bi.kcl_im(), bj.vi, y.g[q]);
    }
  }
  for (std::size_t k = 0; k < m_infinite_.size(); ++k) {
    const auto& bv = m_ctx_.bus_vars(m_infinite_[k]);
    const double one = m_source_on_[k] != 0 ? 1.0 : 0.0;
    jac.add_override(eq_of(bv.vr), bv.vr, one);
    jac.add_override(eq_of(bv.vi), bv.vi, one);
  }
}

std::expected<void, std::string> NetworkDae::initialize(std::span<double> /*z*/)
{
  return {};  // the builder writes the load-flow voltages
}

void NetworkDae::add_ideal_source(int b)
{
  if (std::ranges::contains(m_infinite_, b)) {
    return;
  }
  m_infinite_.push_back(b);
  m_source_on_.push_back(0);
  m_e_infinite_.push_back(m_ctx_.v0[static_cast<std::size_t>(b)]);
  m_source_.emplace_back();
  m_play_.emplace_back();
}

void NetworkDae::set_ideal_source(DaeProblem& problem, int b, bool on)
{
  const auto it = std::ranges::find(m_infinite_, b);
  if (it == m_infinite_.end()) {
    throw std::logic_error(std::format(
        "NetworkDae::set_ideal_source: bus {} has no ideal source", b));
  }
  auto& state =
      m_source_on_[static_cast<std::size_t>(it - m_infinite_.begin())];
  if ((state != 0) == on) {
    return;
  }
  state = on ? 1 : 0;
  const auto& bv = m_ctx_.bus_vars(b);
  problem.set_override_row(eq_of(bv.vr), on);
  problem.set_override_row(eq_of(bv.vi), on);
  ++m_revision_;
}

std::optional<std::size_t> NetworkDae::ideal_source(int b) const
{
  const auto it = std::ranges::find(m_infinite_, b);
  const auto k = static_cast<std::size_t>(it - m_infinite_.begin());
  if (it == m_infinite_.end() || m_source_on_[k] == 0) {
    return std::nullopt;
  }
  return k;
}

Complex NetworkDae::ideal_source_voltage(std::size_t k, double t) const
{
  const Complex e0 = m_play_[k] != nullptr
      ? m_play_[k]->voltage(t, m_e_infinite_[k])
      : m_e_infinite_[k];
  const auto& s = m_source_[k];
  if (s.scale == 1.0 && s.df_hz == 0.0 && s.phase0 == 0.0) {
    return e0;
  }
  const double ang = s.phase0 + (2.0 * std::numbers::pi * s.df_hz * (t - s.t0));
  return e0 * s.scale * std::polar(1.0, ang);
}

bool NetworkDae::set_source_voltage(int b, double vmag)
{
  const auto k = ideal_source(b);
  if (!k) {
    return false;
  }
  const double e0 = std::abs(m_e_infinite_[*k]);
  m_source_[*k].scale = e0 > 0.0 ? vmag / e0 : 1.0;
  return true;
}

bool NetworkDae::shift_source_phase(int b, double dphi)
{
  const auto k = ideal_source(b);
  if (!k) {
    return false;
  }
  m_source_[*k].phase0 += dphi;
  return true;
}

bool NetworkDae::set_source_frequency(int b, double f_hz, double t)
{
  const auto k = ideal_source(b);
  if (!k) {
    return false;
  }
  const double f_base = m_ctx_.omega_b() / (2.0 * std::numbers::pi);
  auto& s = m_source_[*k];
  s.phase0 += 2.0 * std::numbers::pi * s.df_hz * (t - s.t0);
  s.t0 = t;
  s.df_hz = f_hz - f_base;
  return true;
}

void NetworkDae::set_playback(int b, std::shared_ptr<const PlaybackWaveform> w)
{
  const auto it = std::ranges::find(m_infinite_, b);
  if (it == m_infinite_.end()) {
    throw std::logic_error(
        std::format("NetworkDae::set_playback: bus {} is no ideal source", b));
  }
  m_play_[static_cast<std::size_t>(std::distance(m_infinite_.begin(), it))] =
      std::move(w);
}

Complex NetworkDae::source_voltage(int b, double t) const
{
  const auto k = ideal_source(b);
  return k ? ideal_source_voltage(*k, t) : Complex {};
}

double NetworkDae::max_step() const noexcept
{
  double h = std::numeric_limits<double>::infinity();
  for (const auto& w : m_play_) {
    if (w != nullptr) {
      h = std::min(h, w->max_step());
    }
  }
  return h;
}

void NetworkDae::set_infinite_voltages(std::span<const Complex> v)
{
  for (std::size_t k = 0; k < m_infinite_.size(); ++k) {
    m_e_infinite_[k] = v[static_cast<std::size_t>(m_infinite_[k])];
  }
}

void NetworkDae::set_branch_active(int k, bool on)
{
  auto& br = m_branches_[static_cast<std::size_t>(k)];
  if (br.active == on) {
    return;
  }
  br.active = on;
  restamp_branch(k);
}

void NetworkDae::set_branch_blocks(int k, const std::array<Complex, 4>& y)
{
  auto& br = m_branches_[static_cast<std::size_t>(k)];
  if (!shifts_phase(br) && y[1] != y[2]) {
    throw std::logic_error(std::format(
        "NetworkDae::set_branch_blocks: branch {} has no phase shift, its "
        "event blocks ft and tf must be equal",
        k));
  }
  br.modified = true;
  br.y_mod = y;
  restamp_branch(k);
}

void NetworkDae::restore_branch(int k)
{
  auto& br = m_branches_[static_cast<std::size_t>(k)];
  if (!br.modified) {
    return;
  }
  br.modified = false;
  br.y_mod = {};
  restamp_branch(k);
}

void NetworkDae::add_fault(int b, Complex y)
{
  m_y_fault_[static_cast<std::size_t>(b)] += y;
  restamp_bus(b);
}

void NetworkDae::clear_fault(int b)
{
  m_y_fault_[static_cast<std::size_t>(b)] = Complex {};
  restamp_bus(b);
}

void NetworkDae::add_load_step(int b, Complex y)
{
  m_y_step_[static_cast<std::size_t>(b)] += y;
  restamp_bus(b);
}

bool NetworkDae::set_branch_tap(int k, double tap)
{
  auto& br = m_branches_[static_cast<std::size_t>(k)];
  if (!br.spec) {
    return false;
  }
  br.spec->tap = tap;
  br.pi = acpf::branch_blocks(*br.spec, br.zero);
  restamp_branch(k);
  return true;
}

double NetworkDae::branch_tap(int k) const
{
  const auto& br = m_branches_[static_cast<std::size_t>(k)];
  return br.spec ? br.spec->tap : 1.0;
}

void NetworkDae::add_switched_shunt(int b, Complex y)
{
  m_y_switched_[static_cast<std::size_t>(b)] += y;
  restamp_bus(b);
}

NetworkDae::EventState NetworkDae::event_state() const
{
  EventState s {
      .y_fault = m_y_fault_,
      .y_step = m_y_step_,
      .source = m_source_,
      .y_switched = m_y_switched_,
  };
  s.active.reserve(m_branches_.size());
  s.modified.reserve(m_branches_.size());
  s.y_mod.reserve(m_branches_.size());
  s.tap.reserve(m_branches_.size());
  for (const auto& br : m_branches_) {
    s.active.push_back(br.active ? 1 : 0);
    s.modified.push_back(br.modified ? 1 : 0);
    s.y_mod.push_back(br.y_mod);
    s.tap.push_back(br.spec ? br.spec->tap : 1.0);
  }
  return s;
}

void NetworkDae::restore_event_state(const EventState& s)
{
  // only what an event moved is restamped: an untouched row keeps its
  // values, and a restamped one gets the same bits from the same state
  for (std::size_t k = 0; k < m_branches_.size(); ++k) {
    auto& br = m_branches_[k];
    const bool active = s.active[k] != 0;
    const bool modified = s.modified[k] != 0;
    const bool same_blocks = modified == br.modified && s.y_mod[k] == br.y_mod;
    const bool same_tap = !br.spec || br.spec->tap == s.tap[k];
    if (active == br.active && same_blocks && same_tap) {
      continue;
    }
    br.active = active;
    br.modified = modified;
    br.y_mod = s.y_mod[k];
    if (same_tap || !set_branch_tap(static_cast<int>(k), s.tap[k])) {
      restamp_branch(static_cast<int>(k));
    }
  }
  for (std::size_t b = 0; b < m_y_shunt_.size(); ++b) {
    if (m_y_fault_[b] == s.y_fault[b] && m_y_step_[b] == s.y_step[b]
        && m_y_switched_[b] == s.y_switched[b])
    {
      continue;
    }
    m_y_fault_[b] = s.y_fault[b];
    m_y_step_[b] = s.y_step[b];
    m_y_switched_[b] = s.y_switched[b];
    restamp_bus(static_cast<int>(b));
  }
  m_source_ = s.source;
}

std::vector<std::vector<int>> NetworkDae::adjacency() const
{
  std::vector<std::vector<int>> adj(m_y_shunt_.size());
  for (const auto& br : m_branches_) {
    adj[static_cast<std::size_t>(br.from)].push_back(br.to);
    adj[static_cast<std::size_t>(br.to)].push_back(br.from);
  }
  return adj;
}

NetworkDae::BranchEnd NetworkDae::branch_end(int k,
                                             bool from,
                                             std::span<const double> z) const
{
  const auto& br = m_branches_[static_cast<std::size_t>(k)];
  const auto y = blocks(br);
  BranchEnd e {
      .y_own = from ? y[0] : y[3],
      .y_other = from ? y[1] : y[2],
      .own = from ? br.from : br.to,
      .other = from ? br.to : br.from,
  };
  e.v = DaeContext::voltage(z, m_ctx_.bus_vars(e.own));
  e.i = (e.y_own * e.v)
      + (e.y_other * DaeContext::voltage(z, m_ctx_.bus_vars(e.other)));
  return e;
}

Complex NetworkDae::from_current(int k, std::span<const double> z) const
{
  return branch_end(k, /*from=*/true, z).i;
}

}  // namespace gtopt::stab
