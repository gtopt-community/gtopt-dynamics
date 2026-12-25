// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      library.cpp
 * @brief     DSL library parsing, merging and lookup
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 */

#include <format>
#include <utility>

#include <gtopt/compressed_text_file.hpp>
#include <gtopt/json/json_parse_policy.hpp>
#include <gtopt_stability/dsl/library.hpp>
#include <gtopt_stability/json/json_dsl.hpp>

namespace gtopt::stab::dsl
{

std::expected<DslLibrary, std::string> parse_dsl_library(std::string text)
{
  try {
    auto f = daw::json::from_json<DslLibraryFile>(gtopt::json_document(text),
                                                  gtopt::StrictParsePolicy);
    return std::move(f.dsl_library);
  } catch (const daw::json::json_exception& e) {
    return std::unexpected(std::format(
        "DSL library JSON: {} near '{}'",
        e.reason(),
        std::string_view {e.parse_location() != nullptr ? e.parse_location()
                                                        : ""}
            .substr(0, 40)));
  }
}

std::expected<DslLibrary, std::string> load_dsl_library(
    const std::filesystem::path& path)
{
  auto text = gtopt::read_text_file(gtopt::resolve_json_file(path));
  if (!text) {
    return std::unexpected(text.error());
  }
  auto lib = parse_dsl_library(std::move(*text));
  if (!lib) {
    return std::unexpected(std::format("{}: {}", path.string(), lib.error()));
  }
  return lib;
}

bool same_content(const DslBlockDef& a, const DslBlockDef& b)
{
  DslBlockDef x = a;
  DslBlockDef y = b;
  x.provenance.reset();
  y.provenance.reset();
  return daw::json::to_json(x) == daw::json::to_json(y);
}

std::expected<void, std::string> DslLibrarySet::add(DslLibrary lib)
{
  for (auto& def : lib.block_def_array) {
    const auto key = def.key();
    if (const auto it = m_defs_.find(key); it != m_defs_.end()) {
      if (!same_content(it->second, def)) {
        return std::unexpected(std::format(
            "DSL library collision: '{}' is defined twice with different "
            "content (library '{}')",
            key,
            lib.name.value_or("?")));
      }
      continue;
    }
    m_by_name_.emplace(def.name, key);
    m_defs_.emplace(key, std::move(def));
  }
  return {};
}

std::expected<const DslBlockDef*, std::string> DslLibrarySet::find(
    std::string_view name, std::string_view version) const
{
  if (!version.empty()) {
    const auto it = m_defs_.find(std::format("{}@{}", name, version));
    if (it == m_defs_.end()) {
      return std::unexpected(
          std::format("DSL model '{}@{}' not in the library", name, version));
    }
    return &it->second;
  }
  const auto [b, e] = m_by_name_.equal_range(std::string(name));
  if (b == e) {
    return std::unexpected(
        std::format("DSL model '{}' not in the library", name));
  }
  if (std::next(b) != e) {
    return std::unexpected(std::format(
        "DSL model '{}' has several versions in the library: give one",
        name));
  }
  return &m_defs_.at(b->second);
}

std::expected<const DslBlockDef*, std::string> DslLibrarySet::find_ref(
    std::string_view ref) const
{
  const auto at = ref.rfind('@');
  if (at == std::string_view::npos) {
    return find(ref);
  }
  return find(ref.substr(0, at), ref.substr(at + 1));
}

}  // namespace gtopt::stab::dsl
