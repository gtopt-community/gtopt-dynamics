// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      bus_frequency_dae.cpp
 * @brief     Shared bus-frequency measurement
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 */

#include <format>
#include <stdexcept>
#include <utility>

#include <gtopt_stability/models/bus_frequency.hpp>
#include <gtopt_stability/models/bus_frequency_dae.hpp>
#include <gtopt_stability/switching.hpp>

namespace gtopt::stab
{

BusFrequencyDae::BusFrequencyDae(const DaeContext& ctx, Data d)
    : m_ctx_(ctx)
    , m_d_(std::move(d))
{
  if (!(m_d_.tf > 0.0) || !(m_d_.tw >= 0.0)) {
    throw std::invalid_argument(std::format(
        "bus frequency '{}': needs T_f > 0 and T_w >= 0 (got {}, {})",
        m_d_.name,
        m_d_.tf,
        m_d_.tw));
  }
}

void BusFrequencyDae::declare(DaeProblem& problem)
{
  m_x_ = problem.add_var(m_d_.name + ".theta", VarKind::differential, m_d_.tf);
  if (m_d_.tw > 0.0) {
    const VarIdx df =
        problem.add_var(m_d_.name + ".df", VarKind::differential, m_d_.tw);
    problem.set_var_scale(df, k_scale_deviation_pu);  // Δf; θ: 1 rad
    m_y_ = df;
  }
}

BusFrequencyDae::Measure BusFrequencyDae::raw(std::span<const double> z) const
{
  const auto& bv = m_ctx_.bus_vars(m_d_.bus);
  const auto a = bus_frequency::angle(at(z, bv.vr), at(z, bv.vi));
  const double d = bus_frequency::washout(a.theta, at(z, m_x_));
  const double k = bus_frequency::deviation_gain(m_d_.tf, m_ctx_.omega_b());
  return {
      .value = bus_frequency::deviation(d, m_d_.tf, m_ctx_.omega_b()),
      .col = {bv.vr, bv.vi, m_x_},
      .d = {k * a.d_vr, k * a.d_vi, -k},
      .n = 3,
  };
}

BusFrequencyDae::Measure BusFrequencyDae::deviation(
    std::span<const double> z) const
{
  if (m_y_) {
    return {.value = at(z, m_y_.value()),
            .col = {m_y_.value()},
            .d = {1.0},
            .n = 1};
  }
  return raw(z);
}

void BusFrequencyDae::residual(double /*t*/,
                               std::span<const double> z,
                               std::span<double> phi) const
{
  const auto& bv = m_ctx_.bus_vars(m_d_.bus);
  const auto a = bus_frequency::angle(at(z, bv.vr), at(z, bv.vi));
  // T_f x' = wrap(θ − x)
  row(phi, eq_of(m_x_)) -= bus_frequency::washout(a.theta, at(z, m_x_));
  if (m_y_) {  // T_w y' = Δf_raw − y
    const VarIdx y = m_y_.value();
    row(phi, eq_of(y)) += at(z, y) - raw(z).value;
  }
}

void BusFrequencyDae::jacobian(double /*t*/,
                               std::span<const double> z,
                               JacobianSink& jac) const
{
  const auto& bv = m_ctx_.bus_vars(m_d_.bus);
  const auto a = bus_frequency::angle(at(z, bv.vr), at(z, bv.vi));
  const EqIdx ex = eq_of(m_x_);
  jac.add_unsymmetric(ex, bv.vr, -a.d_vr);
  jac.add_unsymmetric(ex, bv.vi, -a.d_vi);
  jac.add_unsymmetric(ex, m_x_, 1.0);
  if (m_y_) {
    const VarIdx y = m_y_.value();
    const auto m = raw(z);
    for (std::size_t i = 0; i < m.n; ++i) {
      jac.add_unsymmetric(eq_of(y), m.col[i], -m.d[i]);
    }
    jac.add_unsymmetric(eq_of(y), y, 1.0);
  }
}

void BusFrequencyDae::reset_state(std::span<double> z) const
{
  const auto& bv = m_ctx_.bus_vars(m_d_.bus);
  at(z, m_x_) = bus_frequency::angle(at(z, bv.vr), at(z, bv.vi)).theta;
  if (m_y_) {
    at(z, m_y_.value()) = 0.0;
  }
}

std::expected<void, std::string> BusFrequencyDae::initialize(
    std::span<double> z)
{
  reset_state(z);
  return {};
}

const BusFrequencyDae& BusFrequencyBank::get(int bus, double tf, double tw)
{
  const auto key = std::tuple {bus, tf, tw};
  if (const auto it = m_dev_.find(key); it != m_dev_.end()) {
    return *it->second;
  }
  std::string name = tw > 0.0 ? std::format("bus_f.{}.tf{}.tw{}", bus, tf, tw)
                              : std::format("bus_f.{}.tf{}", bus, tf);
  auto dev = std::make_unique<BusFrequencyDae>(
      m_ctx_,
      BusFrequencyDae::Data {
          .name = std::move(name), .bus = bus, .tf = tf, .tw = tw});
  const auto* p = dev.get();  // owned by the problem from here on
  m_problem_.add_device(std::move(dev));
  if (m_topology_ != nullptr) {
    m_topology_->add_bus_device(
        narrow_idx<DeviceTag>(m_problem_.devices().size() - 1),
        bus,
        [p](std::span<double> z) { p->reset_state(z); });
  }
  m_dev_.emplace(key, p);
  return *p;
}

}  // namespace gtopt::stab
