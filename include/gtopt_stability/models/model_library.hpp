// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      model_library.hpp
 * @brief     The bundled model library: default location, the raw
 *            JsonModelDefs and the process-wide ModelLoader
 * @date      2026-12-15
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * The 32 controller models (all but REPC_A, still hooked to C++) live
 * as data in the model library (docs/models-json.md):
 * `library/models/<Package>/<model>.json`, one gtopt-stab-models/1
 * document per model.  The engine loads the whole tree by default and
 * the registry builds the devices from it (the compiled GraphDecl
 * tables are gone).  The holder is process-wide and never destroyed —
 * the same lifetime the constexpr tables had; the CompiledGraph views
 * of the registry-built devices point into its ModelLoader.
 */

#pragma once

#include <expected>
#include <filesystem>
#include <string>

#include <gtopt_stability/json/json_models.hpp>
#include <gtopt_stability/models/model_loader.hpp>

namespace gtopt::stab
{

/// Where the bundled library lives.  Resolution order:
///  1. the `GTOPT_STAB_LIBRARY` environment variable (a directory);
///  2. the `GTOPT_DYN_LIBRARY_DIR` compile definition: the CMake cache
///     path of the same name (default: the source tree's
///     `library/models`; an installer passes its own copy).
[[nodiscard]] std::expected<std::filesystem::path, std::string>
default_library_dir();

/// Every models.json of a library tree (recursive, path-sorted).
[[nodiscard]] std::expected<std::vector<std::filesystem::path>, std::string>
library_files(const std::filesystem::path& dir);

/// The process-wide bundled library: the raw per-model definitions (as
/// written in the files, layout and meta included) and the strict
/// loader over the whole tree.  Loaded once on first use, never
/// destroyed.  An error (a missing directory, a file the strict loader
/// rejects) is sticky and names the cause.
[[nodiscard]] std::expected<ModelLoader*, std::string> bundled_library();

/// The raw definition of one bundled model (nullptr: not in the
/// library).
[[nodiscard]] const JsonModelDef* library_model_def(std::string_view name);

/// Every bundled model name, sorted (the registry order for dumps).
[[nodiscard]] std::vector<std::string_view> bundled_model_names();

}  // namespace gtopt::stab
