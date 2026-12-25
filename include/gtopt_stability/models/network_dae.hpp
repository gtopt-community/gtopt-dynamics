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
 * the event shunts (faults, load steps).  The sum is kept as one sparse
 * bus admittance matrix with an entry for every branch, a tripped one
 * with zeros, so the Jacobian pattern never changes with the topology;
 * an event restamps only the rows of the buses it touches.  An infinite bus
 * (ideal source) replaces its two rows by V − E = 0 (`add_override`).
 */

#pragma once

#include <array>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <gtopt/ac_power_flow.hpp>
#include <gtopt_stability/models/context.hpp>

namespace gtopt::stab
{

class PlaybackWaveform;

struct NetBranch
{
  int from {0};
  int to {0};
  /// gtopt's π stamp (acpf::branch_blocks: the one stamp of the power
  /// flow, the AC-OPF and this DAE)
  acpf::BranchBlocks pi {};
  bool active {true};
  /// the blocks of an event that changes the branch in place (a fault
  /// along it, an open pole: `split_branch_blocks`), used instead of
  /// `pi` while set
  bool modified {false};
  std::array<Complex, 4> y_mod {};
  /// The branch data `pi` was stamped from and the zero-impedance policy
  /// (`set_branch_tap` restamps it with another tap; unset: the tap of
  /// this branch cannot change)
  std::optional<acpf::Branch> spec {};
  acpf::ZeroImpedanceMode zero {acpf::ZeroImpedanceMode::floor};
};

/// The blocks (ff, ft, tf, tt) of the π branch @p pi whose series
/// impedance z is split at @p alpha ∈ [0, 1] from `from` (series side of
/// the tap), with a shunt @p y_point to earth at that point and
/// @p z_extra in series between `from` and the point; the point is
/// eliminated (Kron), so no node is added and the Jacobian pattern stays.
/// The charging stays at the ends, as in the π.  y_point = 0 and
/// z_extra = 0 give the π's own blocks; an infinite z_extra opens the
/// series path on the `from` side of the point.  This is how the RMS
/// engine puts a fault at a point along a line (y_point = 1/Z_Δ) and an
/// open pole (z_extra = the open-pole impedance) on the
/// positive-sequence network.
[[nodiscard]] std::array<Complex, 4> split_branch_blocks(
    const acpf::BranchBlocks& pi,
    double alpha,
    Complex y_point,
    Complex z_extra = {}) noexcept;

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

  /// The entries depend on the switching state only (they are Y).
  [[nodiscard]] std::optional<std::uint64_t> constant_jacobian_revision()
      const noexcept override
  {
    return m_revision_;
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

  /// Bus `b` may be an ideal voltage source held at its load-flow voltage
  /// (before `DaeProblem::finalize`; once per bus).  Whether it is one is
  /// a property of the operating point (an unmodelled unit at the slack
  /// bus): `set_ideal_source`, off until then.
  void add_ideal_source(int b);
  /// Switch the ideal source of bus `b` (`add_ideal_source` first): on,
  /// V − E = 0 replaces the two current balances of the bus.
  void set_ideal_source(DaeProblem& problem, int b, bool on);
  /// The ideal sources' voltages from a new load flow (by bus index).
  void set_infinite_voltages(std::span<const Complex> v);
  /// Infinite bus `b`'s source magnitude := `vmag` [p.u.] (event
  /// source_voltage, the angle kept).  False: `b` is not an ideal source.
  bool set_source_voltage(int b, double vmag);
  /// Infinite bus `b`'s source frequency := `f_hz` from time `t` (event
  /// source_frequency): its angle advances by 2π·(f − f_base)·(t − t0),
  /// continuous at `t`.  False: `b` is not an ideal source.
  bool set_source_frequency(int b, double f_hz, double t);
  /// Infinite bus `b`'s source angle jumps by `dphi` [rad] (event
  /// source_phase).  False: `b` is not an ideal source.
  bool shift_source_phase(int b, double dphi);
  /// The ideal source voltage of the k-th infinite bus at time t: its
  /// load-flow voltage (or its playback's), then the source_* events.
  [[nodiscard]] Complex ideal_source_voltage(std::size_t k, double t) const;
  /// Drive the ideal source of bus `b` (add_ideal_source first) with a
  /// recorded voltage: E(t) = w.voltage(t, E_lf) (playback.hpp).
  void set_playback(int b, std::shared_ptr<const PlaybackWaveform> w);
  /// The source voltage of ideal-source bus `b` at `t` (its load-flow
  /// voltage, or the playback's).
  [[nodiscard]] Complex source_voltage(int b, double t) const;
  /// The smallest `PlaybackWaveform::max_step` (+inf: none).
  [[nodiscard]] double max_step() const noexcept override;

  // ---- events --------------------------------------------------------
  void set_branch_active(int k, bool on);
  /// Branch k stamps @p y (ff, ft, tf, tt) instead of its π while
  /// energised (a line fault, an open pole); `restore_branch` undoes it.
  /// Throws std::logic_error for ft != tf on a reciprocal branch (no
  /// phase shift): its Jacobian entries were recorded as symmetric.
  void set_branch_blocks(int k, const std::array<Complex, 4>& y);
  /// Branch k back to its π.
  void restore_branch(int k);
  /// Apply a fault shunt y at bus b (added to any fault already there).
  void add_fault(int b, Complex y);
  /// Remove every fault shunt of bus b (load steps stay).
  void clear_fault(int b);
  /// Add a constant-admittance load step y at bus b (permanent).
  void add_load_step(int b, Complex y);
  /// Branch k's tap ratio := `tap` (an on-load tap changer): its π
  /// blocks restamped by acpf::branch_blocks from `NetBranch::spec`.
  /// False: the branch has no spec.
  bool set_branch_tap(int k, double tap);
  /// Branch k's current tap ratio (1 without a spec).
  [[nodiscard]] double branch_tap(int k) const;
  /// Add a switched-shunt step y at bus b (a mechanically switched
  /// capacitor or reactor; y < 0 removes one).
  void add_switched_shunt(int b, Complex y);

  /// An ideal source's event changes: magnitude scale, frequency offset
  /// [Hz] since `t0` and the angle accumulated before it [rad].
  struct SourceState
  {
    double scale {1.0};
    double df_hz {0.0};
    double t0 {0.0};
    double phase0 {0.0};
  };
  /// What the events change: branch status, fault and load-step shunts
  /// (saved after the build, restored by `Simulation::reset`).
  struct EventState
  {
    std::vector<std::uint8_t> active {};
    std::vector<std::uint8_t> modified {};
    std::vector<std::array<Complex, 4>> y_mod {};
    std::vector<Complex> y_fault {};
    std::vector<Complex> y_step {};
    std::vector<SourceState> source {};
    std::vector<double> tap {};  ///< by branch (on-load tap changers)
    std::vector<Complex> y_switched {};  ///< switched shunts by bus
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
  /// Branch admittance blocks (ff, ft, tf, tt); zeros when tripped,
  /// the event's blocks while modified.
  [[nodiscard]] static std::array<Complex, 4> blocks(const NetBranch& br);
  /// Total shunt of bus b (static + faults + load steps + switched).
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
  /// The bus admittance matrix Y (branches + shunts), by rows, the
  /// diagonal entry first in each row and then the neighbours by bus.
  /// The structure holds every branch and never changes; `restamp_bus`
  /// recomputes a row from the branches and shunts of the bus, always in
  /// the same order, so a value depends on the switching state only and
  /// never on the events that led to it (the bit-identity of `reset`).
  struct BusAdmittance
  {
    std::vector<int> row {};  ///< first entry of bus b (and the end)
    std::vector<int> bus {};  ///< column bus of an entry
    std::vector<int> vr {};  ///< position of its Vr (Vi is the next one)
    std::vector<int> mirror {};  ///< entry (j, i) of entry (i, j)
    /// a phase shifter joins i and j: Y_ij != Y_ji, two one-way blocks
    std::vector<std::uint8_t> one_way {};
    std::vector<double> g {};
    std::vector<double> b {};
    /// The branch ends at bus b: end_row[b] .. end_row[b + 1], by branch
    struct End
    {
      int branch {0};
      bool from {false};
      int other {0};  ///< entry of the bus at the other end
    };
    std::vector<int> end_row {};
    std::vector<End> end {};
    /// What an end adds to the current balance of its bus, Y_f·V_from
    /// then Y_t·V_to: its row of the branch's blocks.  The balances are
    /// summed branch by branch from these, not as rows of Y, so that a
    /// result does not depend on how Y is stored: g and b above, already
    /// summed over parallel branches, round differently.
    struct EndCurrent
    {
      int from_vr {0};  ///< position of Vr of the branch's from bus
      int to_vr {0};
      double gf {0.0}, bf {0.0};
      double gt {0.0}, bt {0.0};
    };
    std::vector<EndCurrent> end_current {};  ///< parallel to `end`
    std::vector<double> shunt_g {};  ///< by bus, every shunt summed
    std::vector<double> shunt_b {};
  };
  void build_admittance();
  void restamp_bus(int b);
  /// The rows of both ends of branch k.
  void restamp_branch(int k);

  const DaeContext& m_ctx_;
  std::string m_name_ {"network"};
  std::vector<NetBranch> m_branches_;
  std::vector<Complex> m_y_shunt_;  ///< static shunts by bus
  std::vector<Complex> m_y_fault_;  ///< fault shunts by bus
  std::vector<Complex> m_y_step_;  ///< load-step shunts by bus
  std::vector<Complex> m_y_switched_;  ///< switched shunts by bus
  BusAdmittance m_y_ {};
  std::uint64_t m_revision_ {0};  ///< bumped when an entry of Y may change
  /// The source of bus `b` when it is on; nullopt otherwise.
  [[nodiscard]] std::optional<std::size_t> ideal_source(int b) const;

  std::vector<int> m_infinite_ {};  ///< buses with an ideal source
  std::vector<std::uint8_t> m_source_on_ {};  ///< by ideal source
  std::vector<Complex> m_e_infinite_ {};
  std::vector<SourceState> m_source_ {};
  /// the playback of each ideal source (nullptr: fixed voltage)
  std::vector<std::shared_ptr<const PlaybackWaveform>> m_play_ {};
};

}  // namespace gtopt::stab
