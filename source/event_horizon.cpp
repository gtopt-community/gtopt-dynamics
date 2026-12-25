// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      event_horizon.cpp
 * @brief     Events against the end of a run
 * @date      2026-12-23
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 */

#include <expected>
#include <format>
#include <span>
#include <string>

#include <gtopt_stability/event_horizon.hpp>

namespace gtopt::stab
{

std::expected<void, std::string> check_event_horizon(
    std::span<const Event> events, double t_end)
{
  std::string late;
  for (const auto& e : events) {
    if (!event_within_run(e.time, t_end)) {
      late += std::format("{}'{}' ({}) at {} s",
                          late.empty() ? "" : ", ",
                          e.name,
                          e.type,
                          e.time);
    }
  }
  if (late.empty()) {
    return {};
  }
  return std::unexpected(std::format(
      "the run ends at t_end = {} s, not after its event(s) {}: they would "
      "not be simulated (a longer horizon, or remove them)",
      t_end,
      late));
}

}  // namespace gtopt::stab
