// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      library.hpp
 * @brief     DSL model library (block definitions) and the case-side
 *            instances (DSL models, composite frames)
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * Library / instance split (like a gtopt model library merged from
 * several JSON files):
 *
 *  - a **library file** (`{"dsl_library": {...}}`, schema
 *    `gtopt-dsl-library/1`, written by pf2gtopt) holds block
 *    definitions keyed by `name` + `version` (a content hash: equal
 *    definitions of different studies get the same key), each with its
 *    provenance.  Composite definitions reference their sub-blocks as
 *    `name@version`.  One library serves several cases;
 *  - the **case** (`*.dyn.json`) only instantiates: `dsl_model_array`
 *    (an ElmDsl: model name / version and parameter values) and
 *    `dsl_frame_array` (an ElmComp: frame name / version and what fills
 *    each slot, by uid).
 *
 * `DslLibrarySet::add` merges libraries and fails loudly when two
 * entries share `name@version` with different content.
 *
 * Diagram element ids are local to their definition: `$self` is the
 * definition's own boundary, `b<k>` its elements.  Signal sides
 * (`from_side` / `to_side`) are PowerFactory's `iconfrom` / `iconto`:
 * 1 = an input port, 2 = an output port (0 = the input of a block).
 */

#pragma once

#include <expected>
#include <filesystem>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include <gtopt/basic_types.hpp>

namespace gtopt::stab::dsl
{

/// One element of a composite diagram.
struct DslElement
{
  std::string id {};  ///< "b<k>" (local)
  std::string type {};  ///< ref, sum, mul, div, from, goto, slot, const
  std::optional<std::string> name {};
  std::optional<std::string> def {};  ///< ref: "name@version"
  std::optional<std::string> display {};
  std::optional<std::string> tag {};  ///< from / goto
  std::vector<std::string> params {};  ///< ref: parent names, positional
  std::vector<std::string> states {};
  std::vector<std::string> internals {};
  std::vector<std::string> up_limits {};
  std::vector<std::string> low_limits {};
  std::vector<std::string> signs {};  ///< sum: per port "+", "-" or ""
  std::vector<std::string> inputs {};  ///< slot
  std::vector<std::string> outputs {};  ///< slot
  std::optional<std::string> filter {};  ///< slot class filter
  std::optional<double> value {};  ///< const
};

/// A wire between two ports.
struct DslSignal
{
  std::string name {};
  std::string from {};  ///< "$self" or "b<k>"
  int from_port {-1};
  int from_side {-1};
  std::string to {};
  int to_port {-1};
  int to_side {-1};
};

struct DslDefProvenance
{
  std::optional<std::string> source_file {};
  std::vector<std::string> source_ids {};
};

struct DslBlockDef
{
  std::string name {};
  std::string version {};
  std::string kind {};  ///< primitive, composite, frame
  std::optional<bool> is_macro {};
  std::optional<bool> exported {};  ///< false: name-only DGS row
  std::vector<std::string> inputs {};
  std::vector<std::string> outputs {};
  std::vector<std::string> states {};
  std::vector<std::string> params {};
  std::vector<std::string> internals {};
  std::vector<std::string> up_limit_params {};
  std::vector<std::string> low_limit_params {};
  std::vector<std::string> up_limit_inputs {};
  std::vector<std::string> low_limit_inputs {};
  std::vector<std::string> equations {};
  std::vector<DslElement> block_array {};
  std::vector<DslSignal> signal_array {};
  std::optional<DslDefProvenance> provenance {};

  [[nodiscard]] std::string key() const { return name + "@" + version; }
};

struct DslLibraryProvenance
{
  std::optional<std::string> source_format {};
  std::optional<std::string> source_version {};
  std::optional<std::string> source_file {};
  std::optional<std::string> powerfactory {};
};

struct DslLibrary
{
  std::optional<std::string> schema {};
  std::optional<std::string> name {};
  std::optional<DslLibraryProvenance> provenance {};
  std::vector<DslLibraryProvenance> sources {};  ///< merged libraries
  std::vector<DslBlockDef> block_def_array {};
};

/// The library file root: {"dsl_library": {...}}.
struct DslLibraryFile
{
  DslLibrary dsl_library {};
};

// ---- case-side instances --------------------------------------------------

struct DslParam
{
  std::string name {};
  double value {0.0};
};

struct DslArray
{
  std::string source {};  ///< "matrix", "matrix2", "oarrmat:<k>"
  std::optional<std::string> name {};
  int rows {0};
  int cols {0};
  std::vector<double> values {};  ///< row-major
};

/// An ElmDsl: one DSL model with its parameter values.
struct DslModelInstance
{
  Uid uid {unknown_uid};
  std::string name {};
  std::string model {};  ///< block definition name ("" = not exported)
  std::optional<std::string> version {};  ///< "" / unset: the only one
  std::optional<bool> out_of_service {};
  std::optional<std::string> source_id {};
  std::vector<DslParam> parameter_array {};
  std::optional<std::string> parameter_source {};
  std::vector<DslArray> array_array {};
};

/// What fills one slot of a frame.
struct DslSlotFill
{
  std::string slot {};  ///< slot name in the frame definition
  std::optional<std::string> element_class {};  ///< ElmSym, ElmDsl, ...
  std::optional<std::string> element {};  ///< element name
  std::optional<Uid> dsl_model {};  ///< DslModelInstance uid
  std::optional<Uid> generator {};  ///< generator uid
  std::optional<Uid> bus {};  ///< bus uid (measurements)
};

/// An ElmComp: a frame with its slots filled.
struct DslFrameInstance
{
  Uid uid {unknown_uid};
  std::string name {};
  std::string frame {};
  std::optional<std::string> version {};
  std::optional<bool> out_of_service {};
  std::optional<std::string> source_id {};
  std::vector<DslSlotFill> slot_array {};
};

// ---- library set ------------------------------------------------------------

/// Block definitions of one or more merged libraries.
class DslLibrarySet
{
public:
  /// Merge a library; error on a `name@version` with different content.
  [[nodiscard]] std::expected<void, std::string> add(DslLibrary lib);
  /// A definition by "name@version", or by name alone when exactly one
  /// version exists.
  [[nodiscard]] std::expected<const DslBlockDef*, std::string> find(
      std::string_view name, std::string_view version = {}) const;
  /// By a reference "name@version" (the `def` of a ref element).
  [[nodiscard]] std::expected<const DslBlockDef*, std::string> find_ref(
      std::string_view ref) const;
  [[nodiscard]] const std::map<std::string, DslBlockDef>& defs() const noexcept
  {
    return m_defs_;
  }

private:
  std::map<std::string, DslBlockDef> m_defs_ {};  ///< by name@version
  std::multimap<std::string, std::string> m_by_name_ {};
};

[[nodiscard]] std::expected<DslLibrary, std::string> parse_dsl_library(
    std::string text);
[[nodiscard]] std::expected<DslLibrary, std::string> load_dsl_library(
    const std::filesystem::path& path);
/// Content equality of two definitions (provenance ignored).
[[nodiscard]] bool same_content(const DslBlockDef& a, const DslBlockDef& b);

}  // namespace gtopt::stab::dsl
