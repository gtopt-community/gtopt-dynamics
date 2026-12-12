// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      network_dae.hpp
 * @brief     Network algebraic block: Y-bus current balance, faults, trips
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * Rows sum_j Y_kj V_j − I_inj,k = 0 in rectangular coordinates (the
 * devices subtract their injections).  Y is stamped from branch pi
 * models (MATPOWER convention, tap and shift at `from`), bus shunts and
 * the event shunts (faults, load steps).  Every branch always stamps its
 * four blocks, a tripped one with zeros, so the Jacobian pattern never
 * changes with the topology.  An infinite bus (ideal source) replaces
 * its two rows by V − E = 0 (`add_override`).
 */

#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include <gtopt/ac_power_flow.hpp>
#include <gtopt_stability/models/context.hpp>

namespace gtopt::stab
{

struct NetBranch
{
  int from {0};
  int to {0};
  /// gtopt's π stamp (acpf::branch_blocks: the one stamp of the power
  /// flow, the AC-OPF and this DAE)
  acpf::BranchBlocks pi {};
  bool active {true};
};

class NetworkDae final : public DaeDevice
{
public:
  NetworkDae(const DaeContext& ctx,
             std::vector<NetBranch> branches,
             std::vector<Complex> y_shunt);

  [[nodiscard]] std::string_view model() const noexcept override
  {
    return "network";
  }
  [[nodiscard]] const std::string& name() const noexcept override
  {
    return m_name_;
  }

  /// Declares nothing (the bus unknowns are created by the builder).
  void declare(DaeProblem& /*problem*/) override {}
  void residual(double t,
                std::span<const double> z,
                std::span<double> phi) const override;
  void override_residual(double t,
                         std::span<const double> z,
                         std::span<double> phi) const override;
  void jacobian(double t,
                std::span<const double> z,
                JacobianSink& jac) const override;
  [[nodiscard]] std::expected<void, std::string> initialize(
      std::span<double> z) override;

  /// Make bus `b` an ideal voltage source held at its load-flow voltage
  /// (before `DaeProblem::finalize`).
  void set_infinite_bus(DaeProblem& problem, int b);
  /// The ideal sources' voltages from a new load flow (by bus index).
  void set_infinite_voltages(std::span<const Complex> v);

  // ---- events --------------------------------------------------------
  void set_branch_active(int k, bool on);
  /// Apply a fault shunt y at bus b (added to any fault already there).
  void add_fault(int b, Complex y);
  /// Remove every fault shunt of bus b (load steps stay).
  void clear_fault(int b);
  /// Add a constant-admittance load step y at bus b (permanent).
  void add_load_step(int b, Complex y);

  /// What the events change: branch status, fault and load-step shunts
  /// (saved after the build, restored by `Simulation::reset`).
  struct EventState
  {
    std::vector<std::uint8_t> active {};
    std::vector<Complex> y_fault {};
    std::vector<Complex> y_step {};
  };
  [[nodiscard]] EventState event_state() const;
  void restore_event_state(const EventState& s);

  [[nodiscard]] std::size_t num_branches() const noexcept
  {
    return m_branches_.size();
  }
  [[nodiscard]] const NetBranch& branch(int k) const
  {
    return m_branches_[static_cast<std::size_t>(k)];
  }
  /// Branch admittance blocks (ff, ft, tf, tt); zeros when tripped.
  [[nodiscard]] static std::array<Complex, 4> blocks(const NetBranch& br);
  /// Total shunt of bus b (static + faults + load steps).
  [[nodiscard]] Complex shunt(int b) const;
  /// Bus adjacency (for the LU order).
  [[nodiscard]] std::vector<std::vector<int>> adjacency() const;
  /// Current flowing into branch k at its `from` (system base).
  [[nodiscard]] Complex from_current(int k, std::span<const double> z) const;

  /// One end of a branch: the end voltage, the current into the branch
  /// there and its (linear) dependence on the two end voltages, I =
  /// y_own·V_own + y_other·V_other (zeros when the branch is open).
  struct BranchEnd
  {
    Complex v {};
    Complex i {};
    Complex y_own {};
    Complex y_other {};
    int own {0};  ///< bus index of this end
    int other {0};
  };
  /// The `from` (true) or `to` end of branch k at z: the one branch-end
  /// evaluation of the block-graph branch.* inputs, the protections'
  /// line power and the switching checks (from_current).  The π stamp
  /// itself is gtopt's (acpf::branch_blocks); gtopt has no rectangular
  /// branch-end flow with derivatives yet (acopf::detail::end_eval is
  /// polar, P/Q only): a candidate to move next to branch_blocks.
  [[nodiscard]] BranchEnd branch_end(int k,
                                     bool from,
                                     std::span<const double> z) const;

private:
  void stamp_residual(std::span<const double> z,
                      std::span<double> phi,
                      int i,
                      int j,
                      Complex y) const;
  void stamp_jacobian(JacobianSink& jac, int i, int j, Complex y) const;

  const DaeContext& m_ctx_;
  std::string m_name_ {"network"};
  std::vector<NetBranch> m_branches_;
  std::vector<Complex> m_y_shunt_;  ///< static shunts by bus
  std::vector<Complex> m_y_fault_;  ///< fault shunts by bus
  std::vector<Complex> m_y_step_;  ///< load-step shunts by bus
  std::vector<int> m_infinite_ {};  ///< ideal-source buses
  std::vector<Complex> m_e_infinite_ {};
};

}  // namespace gtopt::stab
