// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      event_horizon.hpp
 * @brief     Events against the end of a run
 * @date      2026-12-23
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * `Simulation::run` applies the events before `t_end` and ignores the
 * others: a run too short for its events simulates another disturbance
 * than the one asked for.  The time-domain entry points (`gtopt_dyn`,
 * `StabilityEnv::solve`) refuse it with `check_event_horizon`.
 */

#pragma once

#include <algorithm>
#include <expected>
#include <span>
#include <string>

#include <gtopt_stability/dynamic.hpp>

namespace gtopt::stab
{

/// Two instants of a run to `t_end` closer than this are the same [s].
[[nodiscard]] constexpr double run_time_tolerance(double t_end) noexcept
{
  return 1e-9 * std::max(1.0, t_end);
}

/// An event at `time` is applied by a run to `t_end` (strictly before its
/// end: at the end itself nothing of its effect would be simulated).
[[nodiscard]] constexpr bool event_within_run(double time,
                                              double t_end) noexcept
{
  return time < t_end - run_time_tolerance(t_end);
}

/// Every event lies before the end of a run to `t_end`; the error names
/// the ones that do not, with their times.
[[nodiscard]] std::expected<void, std::string> check_event_horizon(
    std::span<const Event> events, double t_end);

}  // namespace gtopt::stab
