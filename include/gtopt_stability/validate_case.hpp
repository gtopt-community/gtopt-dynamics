// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      validate_case.hpp
 * @brief     Tier-1 semantic validation of a stability case (always on)
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * The gtopt `validate_planning` pattern: after the JSON parse and before
 * any model is built, the check families below run on the network case
 * and its dynamic side-car and collect EVERY issue (never first-error-
 * only).  Families:
 *
 *  - `network`: options, buses, lines, generators, demands (finite values,
 *    one slack, existing buses, no zero impedance, tap > 0, unique uids);
 *  - `machines`: GENCLS / GENROU / sixth order ranges and orderings
 *    (H > 0, X > X' > X'' > Xl, T'0 > T''0 > 0, S(1.0) <= S(1.2)), one
 *    machine model per generator, only the slack without a model; a
 *    suspect stator resistance warns (ra > 0.05 p.u. or ra >= X''d);
 *  - `controllers`: SEXS / IEEET1 / TGOV1 / STAB1 ranges (positive time
 *    constants where the model divides by them, limiter min < max), the
 *    driven machine exists and is dynamic, at most one exciter, governor
 *    and PSS per machine, a PSS needs an exciter;
 *  - `loads`: ZIP shares finite and summing to 1, one per demand;
 *  - `names`: unique non-empty bus and device names (they prefix the
 *    unknowns and the trajectory columns);
 *  - `events`: a known type, its bus / line exists, finite time >= 0 and
 *    inside the horizon when given, a fault cleared only after it.
 *
 * Every family is O(size of the case): the cheap, default-on tier.  The
 * detailed diagnostics are the Python tools (tier 2).
 *
 * The families are registered on gtopt's `CheckRegistry<CaseView>`
 * (gtopt/validation/check_registry.hpp) and run by gtopt's `run_checks`;
 * findings are gtopt `Diagnostic`s (family = the registry name, rule,
 * element_class = the array, uid, name, field, value), so the reports
 * (`validation_result_to_json`, `gtopt_dyn --check`) are gtopt's.
 */

#pragma once

#include <cstddef>
#include <optional>
#include <string>
#include <string_view>

#include <gtopt/validation/check_registry.hpp>
#include <gtopt/validation/diagnostic.hpp>
#include <gtopt_stability/dynamic.hpp>
#include <gtopt_stability/network.hpp>

namespace gtopt::stab
{

struct ValidateOptions
{
  /// Simulation horizon [s]: events at or after it are errors (unset: no
  /// horizon check).
  std::optional<double> t_end {};
};

/// Read-only inputs of the check families.
struct CaseView
{
  const NetworkCase& net;
  const DynamicSystem& dyn;
  const ValidateOptions& opts;
};

/// The registry of the stability case checks.
using CaseCheckRegistry = CheckRegistry<CaseView>;

/// The stability check families, in their fixed report order (all
/// cheap).
[[nodiscard]] const CaseCheckRegistry& case_check_registry();

/// Add one finding about element `uid` / `name` of `array`; its message
/// is "<array>[uid=<uid> '<name>'].<field>: <message> [<rule>]" (the
/// text of the build error).  The family is stamped by the runner.
void add_finding(ValidationResult& r,
                 Severity severity,
                 std::string_view rule,
                 std::string_view array,
                 Uid uid,
                 std::string_view name,
                 std::string_view field,
                 std::string value,
                 std::string_view message);

/// Number of findings of `rule` (both severities).
[[nodiscard]] std::size_t count_rule(const ValidationResult& r,
                                     std::string_view rule);

/// The errors, one per line ("" when none).
[[nodiscard]] std::string error_text(const ValidationResult& r);

/// The result of a case that could not be loaded: one error, family
/// "load", rule "load.parse", the loader's message.
[[nodiscard]] ValidationResult load_error_result(std::string message);

/// Run every family on the case (see the file comment).  Never throws
/// on bad data; never stops at the first issue.
[[nodiscard]] ValidationResult validate_case(const NetworkCase& nc,
                                             const DynamicSystem& dyn,
                                             const ValidateOptions& opts = {});

}  // namespace gtopt::stab
