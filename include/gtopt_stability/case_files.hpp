// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      case_files.hpp
 * @brief     A case as a file set: gtopt's merge_by_uid over the files
 * @date      2026-12-07
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * A stability case is a set of network files and a set of dynamic files
 * (machines, controls, events, protections), each set merged in order
 * with gtopt's one rule (`gtopt::merge_by_uid`, the rule of
 * `gtopt --dump-case`): an element has one definition per array (an
 * identical repeat is dropped, a different one is a `uid_conflict`), one
 * name on two uids of one array from two files is a `name_conflict`,
 * other members are merged field by field.  Every conflict is reported
 * (naming both files) and the case is not loaded.  The merged document
 * is then read with the strict typed parser, as one file is.
 *
 * File references of a dynamic file (`network`, `protection_files`) are
 * made absolute against that file's directory before the merge, so the
 * files of a set may live in different directories; a protection
 * library listed by several files is merged once.  One file is read
 * exactly as before (`load_network_case` / `load_dynamic_system`).
 */

#pragma once

#include <cstdint>
#include <expected>
#include <filesystem>
#include <span>
#include <string>

#include <gtopt_stability/dynamic.hpp>
#include <gtopt_stability/network.hpp>

namespace gtopt::stab
{

/// Which kind of file set (only the file references differ).
enum class CaseFileKind : std::uint8_t
{
  network,
  dynamic,
};

/// The merged text of @p files (JCS member order, the inputs' number
/// tokens), or every merge issue, one per line.
[[nodiscard]] std::expected<std::string, std::string> merge_case_file_set(
    std::span<const std::filesystem::path> files, CaseFileKind kind);

/// The network of @p files (one file: `load_network_case`).
[[nodiscard]] std::expected<NetworkCase, std::string> load_network_files(
    std::span<const std::filesystem::path> files);

/// The dynamic system of @p files, protection libraries merged (one
/// file: `load_dynamic_system`).
[[nodiscard]] std::expected<DynamicSystem, std::string> load_dynamic_files(
    std::span<const std::filesystem::path> files);

}  // namespace gtopt::stab
