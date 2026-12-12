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

#include <gtopt_stability/models/network_dae.hpp>

namespace gtopt::stab
{

NetworkDae::NetworkDae(const DaeContext& ctx,
                       std::vector<NetBranch> branches,
                       std::vector<Complex> y_shunt)
    : m_ctx_(ctx)
    , m_branches_(std::move(branches))
    , m_y_shunt_(std::move(y_shunt))
    , m_y_fault_(m_y_shunt_.size(), Complex {})
    , m_y_step_(m_y_shunt_.size(), Complex {})
{
}

std::array<Complex, 4> NetworkDae::blocks(const NetBranch& br)
{
  if (!br.active) {
    return {Complex {}, Complex {}, Complex {}, Complex {}};
  }
  return {br.pi.yff, br.pi.yft, br.pi.ytf, br.pi.ytt};
}

Complex NetworkDae::shunt(int b) const
{
  const auto i = static_cast<std::size_t>(b);
  // faults before load steps: with no load step the sum is the one of
  // the static + fault shunts bit for bit (adding +0.0)
  return m_y_shunt_[i] + m_y_fault_[i] + m_y_step_[i];
}

void NetworkDae::stamp_residual(std::span<const double> z,
                                std::span<double> phi,
                                int i,
                                int j,
                                Complex y) const
{
  const auto& bi = m_ctx_.bus_vars(i);
  const Complex iy = y * DaeContext::voltage(z, m_ctx_.bus_vars(j));
  row(phi, bi.kcl_re()) += iy.real();
  row(phi, bi.kcl_im()) += iy.imag();
}

void NetworkDae::stamp_jacobian(JacobianSink& jac,
                                int i,
                                int j,
                                Complex y) const
{
  const auto& bi = m_ctx_.bus_vars(i);
  const auto& bj = m_ctx_.bus_vars(j);
  jac.add(bi.kcl_re(), bj.vr, y.real());
  jac.add(bi.kcl_re(), bj.vi, -y.imag());
  jac.add(bi.kcl_im(), bj.vr, y.imag());
  jac.add(bi.kcl_im(), bj.vi, y.real());
}

void NetworkDae::residual(double /*t*/,
                          std::span<const double> z,
                          std::span<double> phi) const
{
  for (const auto& br : m_branches_) {
    const auto y = blocks(br);
    stamp_residual(z, phi, br.from, br.from, y[0]);
    stamp_residual(z, phi, br.from, br.to, y[1]);
    stamp_residual(z, phi, br.to, br.from, y[2]);
    stamp_residual(z, phi, br.to, br.to, y[3]);
  }
  for (std::size_t b = 0; b < m_y_shunt_.size(); ++b) {
    const int ib = static_cast<int>(b);
    stamp_residual(z, phi, ib, ib, shunt(ib));
  }
}

void NetworkDae::override_residual(double /*t*/,
                                   std::span<const double> z,
                                   std::span<double> phi) const
{
  for (std::size_t k = 0; k < m_infinite_.size(); ++k) {
    const auto& bv = m_ctx_.bus_vars(m_infinite_[k]);
    const Complex e = m_e_infinite_[k];
    row(phi, eq_of(bv.vr)) = at(z, bv.vr) - e.real();
    row(phi, eq_of(bv.vi)) = at(z, bv.vi) - e.imag();
  }
}

void NetworkDae::jacobian(double /*t*/,
                          std::span<const double> /*z*/,
                          JacobianSink& jac) const
{
  for (const auto& br : m_branches_) {
    const auto y = blocks(br);
    stamp_jacobian(jac, br.from, br.from, y[0]);
    stamp_jacobian(jac, br.from, br.to, y[1]);
    stamp_jacobian(jac, br.to, br.from, y[2]);
    stamp_jacobian(jac, br.to, br.to, y[3]);
  }
  for (std::size_t b = 0; b < m_y_shunt_.size(); ++b) {
    const int ib = static_cast<int>(b);
    stamp_jacobian(jac, ib, ib, shunt(ib));
  }
  for (const int b : m_infinite_) {
    const auto& bv = m_ctx_.bus_vars(b);
    jac.add_override(eq_of(bv.vr), bv.vr, 1.0);
    jac.add_override(eq_of(bv.vi), bv.vi, 1.0);
  }
}

std::expected<void, std::string> NetworkDae::initialize(std::span<double> /*z*/)
{
  return {};  // the builder writes the load-flow voltages
}

void NetworkDae::set_infinite_bus(DaeProblem& problem, int b)
{
  const auto& bv = m_ctx_.bus_vars(b);
  problem.mark_override_row(eq_of(bv.vr));
  problem.mark_override_row(eq_of(bv.vi));
  m_infinite_.push_back(b);
  m_e_infinite_.push_back(m_ctx_.v0[static_cast<std::size_t>(b)]);
}

void NetworkDae::set_infinite_voltages(std::span<const Complex> v)
{
  for (std::size_t k = 0; k < m_infinite_.size(); ++k) {
    m_e_infinite_[k] = v[static_cast<std::size_t>(m_infinite_[k])];
  }
}

void NetworkDae::set_branch_active(int k, bool on)
{
  m_branches_[static_cast<std::size_t>(k)].active = on;
}

void NetworkDae::add_fault(int b, Complex y)
{
  m_y_fault_[static_cast<std::size_t>(b)] += y;
}

void NetworkDae::clear_fault(int b)
{
  m_y_fault_[static_cast<std::size_t>(b)] = Complex {};
}

void NetworkDae::add_load_step(int b, Complex y)
{
  m_y_step_[static_cast<std::size_t>(b)] += y;
}

NetworkDae::EventState NetworkDae::event_state() const
{
  EventState s {.y_fault = m_y_fault_, .y_step = m_y_step_};
  s.active.reserve(m_branches_.size());
  for (const auto& br : m_branches_) {
    s.active.push_back(br.active ? 1 : 0);
  }
  return s;
}

void NetworkDae::restore_event_state(const EventState& s)
{
  for (std::size_t k = 0; k < m_branches_.size(); ++k) {
    m_branches_[k].active = s.active[k] != 0;
  }
  m_y_fault_ = s.y_fault;
  m_y_step_ = s.y_step;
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
