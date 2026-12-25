// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      out_of_service.hpp
 * @brief     Generators out of service: the one path of every entry point
 * @date      2026-12-09
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * A generator with `active = false` (`StabGenerator::active`) is out of
 * service: in the load flow at 0 MW / 0 MVAr without a voltage set-point
 * (its bus becomes PQ when no other unit holds it), and its machine
 * model, which still initialises at that zero point, is tripped at
 * t = 0.  `Simulation::build` / `rebind` (the CLI, `--check`, the
 * oracle's `StabilityEnv`) and the gtopt projections (`gtopt_case`,
 * `project_dispatch`) all go through these functions, so a unit out of
 * service never spins at 0 MW by accident.  A unit online at 0 MW
 * (synchronous condenser, spinning reserve) keeps `active` unset or
 * true; the validator warns about it (`status.online_zero_mw`).
 */

#pragma once

#include <vector>

#include <gtopt_stability/dynamic.hpp>
#include <gtopt_stability/network.hpp>

namespace gtopt::stab
{

/// True when @p g is out of service (`active` set to false).
[[nodiscard]] constexpr bool out_of_service(const StabGenerator& g) noexcept
{
  return g.active.has_value() && !*g.active;
}

/// True when any generator of @p nc is out of service.
[[nodiscard]] bool any_out_of_service(const NetworkCase& nc) noexcept;

/// True when @p nc has out-of-service generators that
/// apply_out_of_service would still change (P, Q or `v_set` left, or a
/// "pv" / "slack" bus no unit holds): false for a case without them and
/// for one already applied.
[[nodiscard]] bool out_of_service_pending(const NetworkCase& nc) noexcept;

/// Takes the out-of-service generators off the load flow in place: P, Q
/// and the voltage set-point of each go (P = Q = 0, no `v_set`), and a
/// "pv" / "slack" bus that no unit holds any more becomes "pq" (an
/// island without a slack then takes its largest voltage-holding unit,
/// `slack.auto`).  Idempotent.
void apply_out_of_service(NetworkCase& nc);

/// The name of the t = 0 trip event of an out-of-service generator.
[[nodiscard]] Name out_of_service_event_name(const StabGenerator& g);

/// Appends a `generator_trip` at t = 0 to @p events for every
/// out-of-service generator of @p nc, in `generator_array` order.
void append_out_of_service_trips(const NetworkCase& nc,
                                 std::vector<Event>& events);

}  // namespace gtopt::stab
