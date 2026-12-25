// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      out_of_service.cpp
 * @brief     Generators out of service (out_of_service.hpp)
 * @date      2026-12-09
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 */

#include <algorithm>
#include <format>
#include <string_view>

#include <gtopt_stability/out_of_service.hpp>

namespace gtopt::stab
{

bool any_out_of_service(const NetworkCase& nc) noexcept
{
  return std::ranges::any_of(nc.generator_array,
                             [](const StabGenerator& g)
                             { return out_of_service(g); });
}

namespace
{

/// A "pv" / "slack" bus of @p nc that no unit holds (has a `v_set`).
bool oos_unheld_voltage_bus(const NetworkCase& nc, const StabBus& b) noexcept
{
  const std::string_view type =
      b.type ? std::string_view {*b.type} : std::string_view {};
  return (type == "pv" || type == "slack")
      && std::ranges::none_of(nc.generator_array,
                              [&](const StabGenerator& g)
                              { return g.bus == b.uid && g.v_set; });
}

}  // namespace

bool out_of_service_pending(const NetworkCase& nc) noexcept
{
  bool any = false;
  for (const auto& g : nc.generator_array) {
    if (!out_of_service(g)) {
      continue;
    }
    any = true;
    if (g.pgen != 0.0 || !g.qgen || *g.qgen != 0.0 || g.v_set) {
      return true;
    }
  }
  return any
      && std::ranges::any_of(nc.bus_array,
                             [&](const StabBus& b)
                             { return oos_unheld_voltage_bus(nc, b); });
}

void apply_out_of_service(NetworkCase& nc)
{
  for (auto& g : nc.generator_array) {
    if (out_of_service(g)) {
      g.pgen = 0.0;
      g.qgen = 0.0;
      g.v_set.reset();
    }
  }
  for (auto& b : nc.bus_array) {
    if (oos_unheld_voltage_bus(nc, b)) {
      b.type = "pq";  // a slack moves to the island's largest unit
    }
  }
}

Name out_of_service_event_name(const StabGenerator& g)
{
  return std::format("out_of_service_{}", g.name);
}

void append_out_of_service_trips(const NetworkCase& nc,
                                 std::vector<Event>& events)
{
  for (const auto& g : nc.generator_array) {
    if (out_of_service(g)) {
      events.push_back({
          .uid = g.uid,
          .name = out_of_service_event_name(g),
          .time = 0.0,
          .type = "generator_trip",
          .generator = static_cast<Int>(g.uid),
      });
    }
  }
}

}  // namespace gtopt::stab
