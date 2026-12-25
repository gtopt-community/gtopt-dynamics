// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      case_files.cpp
 * @brief     A case as a file set (gtopt::merge_by_uid)
 * @date      2026-12-07
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 */

#include <algorithm>
#include <format>
#include <set>
#include <string>
#include <string_view>
#include <tuple>
#include <utility>
#include <vector>

#include <gtopt/compressed_text_file.hpp>
#include <gtopt/gtopt_json_io.hpp>
#include <gtopt/json_canonical.hpp>
#include <gtopt/merge_by_uid.hpp>
#include <gtopt_stability/case_files.hpp>
#include <gtopt_stability/playback.hpp>
#include <gtopt_stability/protection_library.hpp>
#include <gtopt_stability/simulation.hpp>

namespace gtopt::stab
{

namespace
{

/// @p ref made absolute against @p dir (an absolute one unchanged).
std::string cf_absolute(const std::string& ref,
                        const std::filesystem::path& dir)
{
  const std::filesystem::path p {ref};
  return p.is_relative() ? (dir / p).lexically_normal().string() : ref;
}

/// The file references of a dynamic file, made absolute.
void cf_absolute_refs(jcs::JsonNode& doc, const std::filesystem::path& file)
{
  const auto dir = std::filesystem::absolute(file).parent_path();
  if (auto* n = doc.find("network"); n != nullptr && n->is_string()) {
    n->text = cf_absolute(n->text, dir);
  }
  if (auto* a = doc.find("protection_files"); a != nullptr && a->is_array()) {
    for (auto& item : a->items) {
      if (item.is_string()) {
        item.text = cf_absolute(item.text, dir);
      }
    }
  }
  if (auto* a = doc.find("playback_array"); a != nullptr && a->is_array()) {
    for (auto& item : a->items) {
      if (auto* f = item.find("file"); f != nullptr && f->is_string()) {
        f->text = cf_absolute(f->text, dir);
      }
    }
  }
}

std::string cf_issues(const CaseMerger& m)
{
  std::string out;
  for (const auto& i : m.issues()) {
    if (!out.empty()) {
      out += '\n';
    }
    out += std::format("merge_by_uid {} at {}{}{}: {} ({}{}{})",
                       to_string(i.kind),
                       i.path.empty() ? std::string {"(root)"} : i.path,
                       i.uid.empty() ? "" : " uid ",
                       i.uid,
                       i.message,
                       i.first_file,
                       i.second_file.empty() ? "" : ", ",
                       i.second_file);
  }
  return out;
}

}  // namespace

std::expected<std::string, std::string> merge_case_file_set(
    std::span<const std::filesystem::path> files, CaseFileKind kind)
{
  // annotation arrays are appended verbatim: their `uid` names the
  // element a record describes, so it may repeat (one line repaired
  // twice, line_data + z_floor; a bus and a line with one uid).  gtopt
  // lists network_repair_array among its defaults in recent
  // versions; the explicit list keeps older ones working.
  MergeByUidOptions merge_opts;
  if (!std::ranges::contains(merge_opts.annotation_arrays,
                             std::string {"network_repair_array"}))
  {
    merge_opts.annotation_arrays.emplace_back("network_repair_array");
  }
  CaseMerger merger {std::move(merge_opts)};
  for (const auto& f : files) {
    auto text = read_text_file(resolve_json_file(f));
    if (!text) {
      return std::unexpected(std::format("{}: {}", f.string(), text.error()));
    }
    auto doc = jcs::parse(*text);
    if (!doc || !doc->is_object()) {
      // the merger records it (invalid_json) with the rule's message
      std::ignore = merger.add_text(*text, f.string());
      continue;
    }
    if (kind == CaseFileKind::dynamic) {
      cf_absolute_refs(*doc, f);
    }
    merger.add(std::move(*doc), f.string());
  }
  if (!merger.ok()) {
    return std::unexpected(cf_issues(merger));
  }
  return merger.merged_text();
}

std::expected<NetworkCase, std::string> load_network_files(
    std::span<const std::filesystem::path> files)
{
  if (files.empty()) {
    return std::unexpected(std::string {"no network file"});
  }
  if (files.size() == 1) {
    return load_network_case(files.front());
  }
  auto text = merge_case_file_set(files, CaseFileKind::network);
  if (!text) {
    return std::unexpected(text.error());
  }
  auto r = parse_network_case(std::move(*text));
  if (!r) {
    return std::unexpected(
        std::format("the merged network files: {}", r.error()));
  }
  return r;
}

std::expected<DynamicSystem, std::string> load_dynamic_files(
    std::span<const std::filesystem::path> files)
{
  if (files.empty()) {
    return std::unexpected(std::string {"no dynamic file"});
  }
  if (files.size() == 1) {
    return load_dynamic_system(files.front());
  }
  auto text = merge_case_file_set(files, CaseFileKind::dynamic);
  if (!text) {
    return std::unexpected(text.error());
  }
  auto r = parse_dynamic_system(std::move(*text));
  if (!r) {
    return std::unexpected(
        std::format("the merged dynamic files: {}", r.error()));
  }
  // a library listed by several files: once (paths are absolute now)
  std::set<std::string, std::less<>> seen;
  std::erase_if(r->protection_files,
                [&](const auto& f) { return !seen.insert(f).second; });
  if (auto m = merge_protection_files(*r, files.front()); !m) {
    return std::unexpected(m.error());
  }
  // playback series files: absolute after the merge (cf_absolute_refs)
  if (auto m = load_playback_files(*r, files.front()); !m) {
    return std::unexpected(m.error());
  }
  return r;
}

}  // namespace gtopt::stab
