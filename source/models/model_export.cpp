// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      model_export.cpp
 * @brief     dump_models_json: the compiled block graphs as a models.json
 *            document (model_registry.hpp)
 * @date      2026-12-14
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 */

#include <algorithm>
#include <expected>
#include <format>
#include <span>
#include <string>
#include <string_view>

#include <daw/json/daw_json_link.h>
#include <gtopt_stability/json/json_models.hpp>
#include <gtopt_stability/models/model_loader.hpp>
#include <gtopt_stability/models/model_registry.hpp>

namespace gtopt::stab
{

std::expected<std::string, std::string> dump_models_json(
    std::span<const std::string_view> names)
{
  for (const auto name : names) {
    const auto* kind = find_model_kind(name);
    if (kind == nullptr) {
      return std::unexpected(std::format("unknown model '{}'", name));
    }
    if (kind->model_json == nullptr) {
      return std::unexpected(
          std::format("model '{}' is not a block graph", name));
    }
  }
  JsonModelFile file {.format = std::string {k_models_format}};
  for (const auto& kind : model_registry()) {
    if (kind.model_json == nullptr) {
      continue;
    }
    if (!names.empty() && std::ranges::find(names, kind.name) == names.end()) {
      continue;
    }
    kind.model_json(file.model_array.emplace_back());
  }
  namespace opts = daw::json::options;
  auto out =
      daw::json::to_json(file,
                         opts::output_flags<opts::SerializationFormat::Pretty,
                                            opts::IndentationType::Space2>);
  out += '\n';
  return out;
}

}  // namespace gtopt::stab
