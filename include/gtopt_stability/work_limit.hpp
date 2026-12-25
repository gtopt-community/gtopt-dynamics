// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      work_limit.hpp
 * @brief     Deterministic work limit of one simulation run
 *
 * A device that switches at every step (chatter), or a step size that
 * collapses without reaching `h_min`, makes a run last for ever while the
 * simulated time stands still.  The limit counts what the run does per
 * interval of SIMULATED time — accepted steps, located roots, restarts
 * and the crossings of one root — and ends the run when a count passes
 * its bound.  No wall time: the same case ends at the same instant on
 * every machine.
 *
 * A run ended by the limit has no verdict: it is "not evaluated", neither
 * stable nor unstable (`Simulation::last_work_limit`).
 */
#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace gtopt::stab
{

/// The bounds, per `window` of simulated time (`SimulationOptions::work`).
/// They are far above any run that advances and only end one that does not.
struct WorkLimit
{
  /// Off: only the bound on the roots of the whole run is left.
  bool on {true};
  double window {0.1};  ///< [s] of simulated time
  /// Accepted steps in a window, on top of those a fixed or capped step
  /// needs (2·window / largest step).
  long max_steps {20000};
  long max_roots {5000};  ///< root handlings in a window, all devices
  long max_restarts {5000};  ///< consistent restarts in a window
  /// Crossings of ONE root in a window: the chatter of one device.
  long max_root_repeats {500};
};

enum class WorkKind : std::uint8_t
{
  steps,
  roots,
  restarts,
  root_repeats,
  run_roots,  ///< the roots of the whole run
};

/// "steps", "roots", "restarts", "root_repeats", "run_roots".
[[nodiscard]] std::string_view work_kind_name(WorkKind k) noexcept;

/// Why and where a run was ended by its work limit.
struct WorkLimitHit
{
  WorkKind kind {WorkKind::steps};
  double t {0.0};  ///< instant the count passed the bound [s]
  long count {0};
  long bound {0};
  double window {0.0};  ///< [s]; 0: the whole run
  /// The device whose root crossed most often in the window (empty: no
  /// root crossed in it), that root and its crossings.
  std::string device {};
  std::string model {};
  int root {-1};  ///< local root of the device
  long root_count {0};

  /// "not evaluated: work limit at t = ... s: ..." (one line, contains
  /// `k_not_evaluated`).
  [[nodiscard]] std::string message() const;
};

/// Every error text of a run ended by its work limit contains this.
inline constexpr std::string_view k_not_evaluated = "not evaluated: work limit";

/// Counts the work of one run per window [k·window, (k+1)·window).
class WorkMeter
{
public:
  /// @p h_cap: the largest step the solver may take [s]; @p t_end [s].
  WorkMeter(const WorkLimit& limit,
            std::size_t num_roots,
            double h_cap,
            double t_end);

  void step(double t) noexcept;
  void restart(double t) noexcept;
  void root(double t, std::size_t k);

  [[nodiscard]] bool exceeded() const noexcept { return m_hit_.has_value(); }
  /// The first bound passed (device names left to the caller).
  [[nodiscard]] const std::optional<WorkLimitHit>& hit() const noexcept
  {
    return m_hit_;
  }
  /// Global index of the root that crossed most often in the current
  /// window (the first one among equals); empty: none did.
  [[nodiscard]] std::optional<std::size_t> busiest_root() const;
  /// Crossings of root @p k in the window of its last crossing.
  [[nodiscard]] long crossings(std::size_t k) const { return m_count_.at(k); }

private:
  void enter(double t) noexcept;
  void check(WorkKind kind, double t, long count, long bound) noexcept;

  WorkLimit m_limit_ {};
  long m_max_steps_ {0};
  long m_max_run_roots_ {0};
  long m_index_ {-1};  ///< current window
  long m_steps_ {0};
  long m_roots_ {0};
  long m_restarts_ {0};
  long m_run_roots_ {0};
  /// per root: crossings in the window `m_in_window_` holds
  std::vector<long> m_count_ {};
  std::vector<long> m_in_window_ {};
  std::optional<WorkLimitHit> m_hit_ {};
};

}  // namespace gtopt::stab
