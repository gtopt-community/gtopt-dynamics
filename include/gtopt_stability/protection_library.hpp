// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      protection_library.hpp
 * @brief     Protection library files (merged by uid) and their validation
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * The scheme settings (EDAC / EDAG / ERAG tables, relay stages) may live
 * in separate `ProtectionLibrary` JSON files named by the side-car's
 * `protection_files` (relative to the side-car), so gtopt can read the
 * same file (docs/gtopt-integration.md §7.6).  Merge rule (§4.1):
 *
 *  - one definition per uid and array;
 *  - a uid defined again (side-car or another library) is an error
 *    unless both records are identical in canonical form (their
 *    daw_json_link serialisation), so file order never changes a value;
 *  - a value changes only through an explicit `ProtectionOverride` of the
 *    side-car (the instance file), applied after the merge;
 *  - every record's source file and every override (old and new value,
 *    file, reason) are appended to `provenance_array`.
 *
 * `validate_protections` is the "protections" family of `validate_case`:
 * every reference resolves (a dangling uid is an error, rule
 * "ref.<kind>"), thresholds are finite and in range (delays >= 0, shares
 * in (0, 1], pole-slip angle in (0, 180) deg, frequency thresholds
 * positive, RoCoF thresholds non-zero), each relay has a condition and a
 * measurement, unique uids per array, and the total EDAC share of one
 * demand does not exceed 1.
 */

#pragma once

#include <expected>
#include <filesystem>
#include <string>
#include <string_view>

#include <gtopt_stability/dynamic.hpp>
#include <gtopt_stability/validate_case.hpp>

namespace gtopt::stab
{

/// Merge `lib`, read from `source`, into `dyn` (see the file comment):
/// an error lists every conflicting duplicate uid.
[[nodiscard]] std::expected<void, std::string> merge_protection_library(
    DynamicSystem& dyn, const ProtectionLibrary& lib, std::string_view source);

/// Apply the side-car's `protection_override_array` (`instance` names
/// the side-car in the provenance); an error for an unknown array,
/// record or field.
[[nodiscard]] std::expected<void, std::string> apply_protection_overrides(
    DynamicSystem& dyn, std::string_view instance);

[[nodiscard]] std::expected<ProtectionLibrary, std::string>
parse_protection_library(std::string text);
[[nodiscard]] std::expected<ProtectionLibrary, std::string>
load_protection_library(const std::filesystem::path& path);

/// Load and merge every `dyn.protection_files` entry (relative paths
/// against the side-car's directory), then apply the overrides; records
/// the provenance when there is any file or override.
[[nodiscard]] std::expected<void, std::string> merge_protection_files(
    DynamicSystem& dyn, const std::filesystem::path& sidecar);

/// The "protections" check family (see the file comment).
void validate_protections(ValidationResult& sink, const CaseView& view);

}  // namespace gtopt::stab
