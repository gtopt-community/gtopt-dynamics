// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      bus_frequency_dae.hpp
 * @brief     Shared bus-frequency measurement (bus.f / bus.df endpoints)
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * One device per (bus, T_f, T_w), created on demand by
 * `BusFrequencyBank::get` when a consumer references it (block-graph
 * controllers, loads, relays), so every consumer of the same measurement
 * reads the same unknowns.  The math is bus_frequency.hpp's (PSS/E
 * FRQDET / BUSFREQ, ANDES BusFreq):
 *
 *     θ = atan2(Vi, Vr),  T_f x' = wrap(θ − x),  Δf_raw = wrap(θ − x)/(T_f ω_b)
 *     T_w > 0:  T_w y' = Δf_raw − y,  Δf = y;   T_w = 0:  Δf = Δf_raw
 *     f = 1 + Δf  [p.u.]
 *
 * The washout state is an angle (named "<name>.theta"): a common
 * rotation of all angles leaves Δf unchanged.
 */

#pragma once

#include <array>
#include <map>
#include <memory>
#include <span>
#include <string>
#include <tuple>

#include <gtopt_stability/dae_problem.hpp>
#include <gtopt_stability/models/context.hpp>

namespace gtopt::stab
{

class TopologyManager;

class BusFrequencyDae final : public DaeDevice
{
public:
  struct Data
  {
    std::string name {};
    int bus {0};
    double tf {0.02};  ///< washout [s] (> 0)
    double tw {0.0};  ///< output lag [s] (0 = none)
  };
  /// Δf [p.u.] and its sparse gradient (Vr, Vi, x; or y with the lag).
  struct Measure
  {
    double value {0.0};
    std::array<VarIdx, 3> col {};
    std::array<double, 3> d {};
    std::size_t n {0};
  };

  BusFrequencyDae(const DaeContext& ctx, Data d);

  [[nodiscard]] std::string_view model() const noexcept override
  {
    return "bus_frequency";
  }
  [[nodiscard]] const std::string& name() const noexcept override
  {
    return m_d_.name;
  }
  void declare(DaeProblem& problem) override;
  void residual(double t,
                std::span<const double> z,
                std::span<double> phi) const override;
  void jacobian(double t,
                std::span<const double> z,
                JacobianSink& jac) const override;
  [[nodiscard]] std::expected<void, std::string> initialize(
      std::span<double> z) override;

  [[nodiscard]] int bus() const noexcept { return m_d_.bus; }
  [[nodiscard]] double tf() const noexcept { return m_d_.tf; }
  [[nodiscard]] double tw() const noexcept { return m_d_.tw; }
  /// Δf at z [p.u.] with its gradient.
  [[nodiscard]] Measure deviation(std::span<const double> z) const;
  /// The washout state (an angle) and the lag state (with T_w > 0).
  [[nodiscard]] VarIdx var_x() const noexcept { return m_x_; }
  [[nodiscard]] MaybeVar var_y() const noexcept { return m_y_; }
  /// Steady state at the bus angle in z (initialisation, re-energised
  /// bus).
  void reset_state(std::span<double> z) const;

private:
  [[nodiscard]] Measure raw(std::span<const double> z) const;

  const DaeContext& m_ctx_;
  Data m_d_;
  VarIdx m_x_ {};
  MaybeVar m_y_ {};
};

/// The bus-frequency devices of a problem, one per (bus, T_f, T_w).
class BusFrequencyBank
{
public:
  /// `topology` (optional): each device is registered as a bus device
  /// (switched out with its bus, reset when the bus comes back).
  BusFrequencyBank(const DaeContext& ctx,
                   DaeProblem& problem,
                   TopologyManager* topology = nullptr) noexcept
      : m_ctx_(ctx)
      , m_problem_(problem)
      , m_topology_(topology)
  {
  }
  /// The device of (bus, tf, tw), added to the problem on first use.
  [[nodiscard]] const BusFrequencyDae& get(int bus, double tf, double tw = 0.0);
  [[nodiscard]] std::size_t size() const noexcept { return m_dev_.size(); }

private:
  const DaeContext& m_ctx_;
  DaeProblem& m_problem_;
  TopologyManager* m_topology_ {nullptr};
  std::map<std::tuple<int, double, double>, const BusFrequencyDae*> m_dev_ {};
};

}  // namespace gtopt::stab
