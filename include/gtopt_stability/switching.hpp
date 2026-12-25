// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      switching.hpp
 * @brief     Dynamic topology during a simulation: switching, islands, log
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * `TopologyManager` owns the switchable state of one simulation: branch
 * status (through `NetworkDae`), generator connection, load shedding and
 * the electrical islands.  Scheduled events and protection devices post
 * `SwitchAction`s; the simulation driver applies them at the event
 * instant (`apply`), then re-initialises the algebraic unknowns
 * consistently (`reinit_algebraic`) and restarts the integrator.
 *
 * Fixed pattern.  Nothing here changes the Jacobian pattern: a tripped
 * branch stamps zeros, a switched-out device emits zero entries and its
 * unknowns are frozen (`DaeProblem::set_device_active`), a de-energised
 * bus has its two rows replaced by V = 0 (`DaeProblem::freeze_var`).  The
 * LU's symbolic analysis is therefore reused across every switch; each
 * switch only refactors (numeric factorization on the same pattern).
 *
 * Islands.  After every switch the buses are partitioned by the active
 * branches (union-find, O(branches)).  An island with a connected machine
 * or an ideal source is energised and keeps simulating: the network
 * phasors rotate at the nominal frequency, so a separated island needs no
 * angle reference of its own (each machine's δ is measured against the
 * nominal-frequency frame and its Δω against the nominal speed).  An
 * island without any source is de-energised: its bus voltages are frozen
 * at 0, every device on it is switched out, its load is reported as lost
 * and the island is flagged in the event log — a de-energised island is a
 * result, never a solver failure.  When a branch closes onto a
 * de-energised island the island is re-energised: its buses are thawed
 * from the voltage of the closing end and its devices switched back in.
 *
 * Imbalance.  When a split creates new energised islands the log records
 * each island's mechanical power Σ Pm, the load at the pre-switch voltages
 * Σ P_load and their difference [MW] (losses not included).
 */

#pragma once

#include <cstdint>
#include <expected>
#include <functional>
#include <span>
#include <string>
#include <vector>

#include <gtopt_stability/dae_problem.hpp>

namespace gtopt::stab
{

class NetworkDae;
class MachineDae;
class LoadDevice;
struct DaeContext;

/// One requested switching operation.
struct SwitchAction
{
  enum class Kind : std::uint8_t
  {
    open_branch,
    close_branch,
    trip_generator,  ///< disconnect the machine (states frozen)
    reduce_generation,  ///< mechanical power to `fraction` of its value
    shed_load,  ///< disconnect `fraction` of the load's initial P
    reconnect_load,  ///< reconnect all the shed load
    /// refuse every later close of branch `target` (reclose blocking of
    /// a special protection scheme): logged as "close_blocked"
    block_reclose,
  };
  Kind kind {Kind::open_branch};
  int target {-1};  ///< branch / generator / demand index of the case
  double fraction {1.0};
  std::string source {};  ///< device or event that asked for it
  int stage {-1};  ///< relay / scheme stage (-1: none)
};

/// One line of the switching / protection event log.
struct SwitchingEvent
{
  double t {0.0};  ///< [s]
  std::string device {};  ///< relay, scheme or scheduled event
  int stage {-1};
  /// "open_branch", "close_branch", "trip_generator",
  /// "reduce_generation", "shed_load", "reconnect_load",
  /// "block_reclose", "close_blocked", "pickup",
  /// "reset", "trip", "island", "island_deenergised", "island_energised"
  std::string action {};
  std::string target {};  ///< element name
  double amount_mw {0.0};  ///< shed / tripped / lost [MW]
  std::string detail {};
};

/// One electrical island (after the last switch).
struct IslandInfo
{
  int id {0};
  std::vector<int> buses {};
  int machines {0};  ///< connected machines (+ ideal sources)
  bool energised {true};
  double p_mech_mw {0.0};  ///< Σ Pm of its machines at the split [MW]
  double p_load_mw {0.0};  ///< Σ load P at the split [MW]
};

class TopologyManager
{
public:
  TopologyManager(DaeProblem& problem,
                  NetworkDae& network,
                  const DaeContext& ctx,
                  int num_buses);

  // ---- registry (Simulation::build) ---------------------------------
  /// A generator of the case, registered once per record of
  /// `generator_array` and in that order (the generator index of every
  /// SwitchAction is the record's position): `machine` null for a fixed
  /// injection (`device` then the injection's LoadDevice), an ideal
  /// source (`infinite` true) or a converter
  /// (`converter` true: REGC_A, a GFM or an SVC with its device, or an
  /// HVDC terminal without one, switched through its link).
  void add_generator(std::string name,
                     int bus,
                     MaybeIdx<DeviceTag> device,
                     MachineDae* machine,
                     bool infinite,
                     bool converter = false);
  /// A demand of the case and its device.
  void add_demand(std::string name,
                  int bus,
                  DeviceIdx device,
                  LoadDevice* load);

  // ---- operating point (Simulation::bind_point) ----------------------
  /// Generator g holds its bus as an ideal source at this point (an
  /// unmodelled unit at the slack bus) or not.
  void set_generator_infinite(int g, bool on);
  /// The fixed injection of generator g (no dynamic model) / the load of
  /// demand d carries power at this point.  Off (zero power, or the ideal
  /// source is on): its device is switched out, its unknowns frozen at
  /// @p z.  It injects nothing either way; switched out it costs nothing,
  /// its voltage thresholds do not restart the integrator, and a motor
  /// needs no steady state at zero power.
  void set_injection_present(int g, bool on, std::span<const double> z);
  void set_demand_present(int d, bool on, std::span<const double> z);

  /// A device bound to one bus (meters, relays): switched out with its
  /// bus; `on_energise` (optional) re-initialises it when the bus comes
  /// back.
  void add_bus_device(DeviceIdx device,
                      int bus,
                      std::function<void(std::span<double>)> on_energise = {});
  /// The branch names (log).
  void set_branch_names(std::vector<std::string> names);
  /// First island partition at the initial point (not logged); true
  /// when an island without a source was frozen.
  bool initialize(std::span<double> z);

  // ---- actions ------------------------------------------------------
  void post(SwitchAction a) { m_pending_.push_back(std::move(a)); }
  [[nodiscard]] bool has_pending() const noexcept
  {
    return !m_pending_.empty();
  }
  /// Apply the posted actions at (t, z), then refresh the islands.
  /// Returns true when rows changed beyond branch admittances (devices
  /// switched, buses frozen / thawed): the caller refreshes any stale
  /// factorization.
  [[nodiscard]] std::expected<bool, std::string> apply(double t,
                                                       std::span<double> z);
  /// Record a relay / scheme event without a switching action.
  void log(SwitchingEvent e) { m_log_.push_back(std::move(e)); }

  // ---- state --------------------------------------------------------
  [[nodiscard]] const std::vector<SwitchingEvent>& events() const noexcept
  {
    return m_log_;
  }
  [[nodiscard]] const std::vector<IslandInfo>& islands() const noexcept
  {
    return m_islands_;
  }
  /// Island id of each bus (after the last refresh).
  [[nodiscard]] std::span<const int> bus_island() const noexcept
  {
    return m_bus_island_;
  }
  [[nodiscard]] bool bus_energised(int b) const
  {
    return m_bus_live_[static_cast<std::size_t>(b)] != 0;
  }
  [[nodiscard]] bool generator_connected(int g) const
  {
    return m_gens_[static_cast<std::size_t>(g)].connected;
  }
  /// Connected share of demand d's initial load (1 = none shed).
  [[nodiscard]] double demand_scale(int d) const;
  /// Total load shed so far by actions (not counting de-energised) [MW].
  [[nodiscard]] double shed_mw() const noexcept { return m_shed_mw_; }
  /// Load lost in de-energised islands so far [MW].
  [[nodiscard]] double lost_mw() const noexcept { return m_lost_mw_; }
  [[nodiscard]] int num_generators() const noexcept
  {
    return static_cast<int>(m_gens_.size());
  }
  [[nodiscard]] int num_demands() const noexcept
  {
    return static_cast<int>(m_loads_.size());
  }
  [[nodiscard]] const std::string& demand_name(int d) const
  {
    return m_loads_[static_cast<std::size_t>(d)].name;
  }
  [[nodiscard]] const std::string& generator_name(int g) const
  {
    return m_gens_[static_cast<std::size_t>(g)].name;
  }
  [[nodiscard]] int demand_bus(int d) const
  {
    return m_loads_[static_cast<std::size_t>(d)].bus;
  }
  [[nodiscard]] int generator_bus(int g) const
  {
    return m_gens_[static_cast<std::size_t>(g)].bus;
  }
  /// Initial load P of demand d [MW].
  [[nodiscard]] double demand_p0_mw(int d) const;
  /// A `block_reclose` action reached branch k: later closes are refused.
  [[nodiscard]] bool close_blocked(int k) const
  {
    const auto u = static_cast<std::size_t>(k);
    return u < m_close_blocked_.size() && m_close_blocked_[u] != 0;
  }

  /// Island partition from the current branch status (no device change;
  /// tests and `apply`).
  [[nodiscard]] std::vector<int> partition() const;

  /// The machine of generator g (nullptr: an ideal source or none).
  [[nodiscard]] const MachineDae* generator_machine(int g) const
  {
    return m_gens_[static_cast<std::size_t>(g)].machine;
  }

  /// Everything the actions change, here and in the machines / loads
  /// they act on (connection, pm and load scales, islands, log, MW
  /// counters): saved after the build, restored by `Simulation::reset`.
  struct State
  {
    std::vector<std::uint8_t> gen_connected {};
    std::vector<double> pm_scale {};
    std::vector<std::uint8_t> load_dead {};
    std::vector<double> load_scale {};
    std::vector<SwitchAction> pending {};
    std::vector<SwitchingEvent> log {};
    std::vector<IslandInfo> islands {};
    std::vector<int> bus_island {};
    std::vector<std::uint8_t> bus_live {};
    std::vector<std::uint8_t> close_blocked {};
    double shed_mw {0.0};
    double lost_mw {0.0};
    bool initialised {false};
  };
  [[nodiscard]] State state() const;
  void restore(const State& s);

private:
  struct Gen
  {
    std::string name {};
    int bus {0};
    MaybeIdx<DeviceTag> device {};
    MachineDae* machine {nullptr};
    bool infinite {false};
    bool converter {false};  ///< converter / SVC, no machine
    bool connected {true};
    bool present {true};  ///< `set_injection_present`
  };
  struct Load
  {
    std::string name {};
    int bus {0};
    DeviceIdx device {};
    LoadDevice* load {nullptr};
    bool dead {false};  ///< in a de-energised island
    bool present {true};  ///< `set_demand_present`
  };
  struct BusDevice
  {
    DeviceIdx device {};
    int bus {0};
    std::function<void(std::span<double>)> on_energise {};
  };

  [[nodiscard]] std::expected<bool, std::string> apply_one(
      const SwitchAction& a, double t, std::span<double> z);
  [[nodiscard]] bool refresh_islands(double t, std::span<double> z);
  [[nodiscard]] double load_p_mw(const Load& l,
                                 std::span<const double> z) const;
  [[nodiscard]] std::string branch_name(int k) const;
  /// `partition` into @p out with caller-owned scratch (no allocation
  /// once the buffers hold the bus count).
  void partition_into(std::vector<int>& out,
                      std::vector<int>& parent,
                      std::vector<int>& root_label) const;
  /// Hands the bus lists of `m_islands_` back to the pool.
  void recycle_islands();

  DaeProblem* m_problem_;
  NetworkDae* m_network_;
  const DaeContext* m_ctx_;
  int m_num_buses_ {0};
  std::vector<Gen> m_gens_ {};
  std::vector<Load> m_loads_ {};
  std::vector<BusDevice> m_bus_devices_ {};
  std::vector<std::string> m_branch_names_ {};
  std::vector<SwitchAction> m_pending_ {};
  std::vector<SwitchingEvent> m_log_ {};
  std::vector<IslandInfo> m_islands_ {};
  std::vector<int> m_bus_island_ {};
  std::vector<std::uint8_t> m_bus_live_ {};
  /// branches whose closing is blocked (sized on the first block)
  std::vector<std::uint8_t> m_close_blocked_ {};
  // `refresh_islands` scratch: a rebound point and a reset re-run it at
  // the initial point without allocating (sizes kept between calls; the
  // island bus lists circulate through the pool)
  std::vector<int> m_sc_parent_ {};
  std::vector<int> m_sc_root_label_ {};
  std::vector<int> m_sc_label_ {};
  std::vector<int> m_sc_sources_ {};
  std::vector<std::uint8_t> m_sc_live_ {};
  std::vector<std::uint8_t> m_sc_fresh_ {};
  std::vector<IslandInfo> m_sc_islands_ {};
  std::vector<std::vector<int>> m_bus_list_pool_ {};
  double m_shed_mw_ {0.0};
  double m_lost_mw_ {0.0};
  bool m_initialised_ {false};
};

}  // namespace gtopt::stab
