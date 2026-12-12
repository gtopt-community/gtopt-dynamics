// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      schema.hpp
 * @brief     Machine-readable registry of the input contracts (GUI forms)
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * `make_schema_registry()` walks the daw_json_link contracts of the
 * network case (`NetworkCase`) and of the dynamic side-car
 * (`DynamicSystem`) at compile time: one `SchemaModel` per array (or
 * object) member, one `SchemaField` per contract member, with the JSON
 * type, whether the parser requires it, and the default of a
 * value-initialised element.  Units, bounds, references and descriptions
 * come from a small metadata table in `schema.cpp` (by field name, with
 * per-model overrides); a model or field the table does not know still
 * appears, typed, so a new model is editable without GUI changes.
 *
 * `gtopt_stab --dump-schema` prints the registry (pretty JSON through
 * daw_json_link); the committed copy `schema/registry.json` is checked
 * against it by the doctest suite (`test_schema.cpp`).
 */

#pragma once

#include <map>
#include <optional>
#include <string>
#include <string_view>

#include <gtopt_stability/network.hpp>

namespace gtopt::stab
{

using gtopt::Int;

/// One member of a contract.
struct SchemaField
{
  Name name {};
  /// "number" | "integer" | "string" | "boolean", or a list / object of
  /// scalars: "array<string>" | "array<number>" | "array<integer>",
  /// "map<string>" | "map<number>" | "map<integer>"
  Name type {};
  bool required {false};  ///< non-nullable member: the parser needs it
  OptReal default_number {};  ///< value-initialised element (number)
  OptName default_string {};  ///< value-initialised element (string)
  OptBool default_bool {};  ///< value-initialised element (boolean)
  OptName unit {};
  OptReal minimum {};
  OptReal maximum {};
  OptName reference {};  ///< uid of a "bus" | "line" | "generator" | "demand"
  std::optional<Array<Name>> choices {};  ///< accepted strings
  OptName description {};
};

/// A signal a device model reads (`source`) or writes (`sink`):
/// `machine.<sig>`, `network.<sig>`, `slot.<role>.<sig>`, `init`, `const`.
struct SchemaSignal
{
  Name id {};
  OptName label {};
  OptName unit {};
  OptName source {};  ///< inputs only
  OptName sink {};  ///< outputs only
  OptBool optional {};  ///< 0 when the source slot is empty
  /// slot input solved at initialisation while no producer drives it
  /// (REEC Pref / Qext under a plant controller)
  OptBool init_fallback {};
  OptName param {};  ///< bus.f: the filter time constant (field / number)
  /// bus.* / branch.*: the field holding the uid of the measured bus
  /// (absent or 0: the bus of the device; branch.*: the measured end,
  /// absent or 0: the from end)
  OptName bus {};
  /// branch.*: the field holding the uid of the measured line
  OptName branch {};
  OptName select {};  ///< source "select": the integer field choosing it
  /// select: value → source endpoint ("1": "machine.dw", ...)
  std::optional<std::map<Name, Name>> choices {};
};

/// Limits of a block: field names of the model or numbers as text.
struct SchemaBlockLimits
{
  OptName min {};
  OptName max {};
  OptName kind {};  ///< "windup" | "nonwindup" | "output"
};

/// One block of a controller diagram (closed type vocabulary, see
/// gui/docs/block-graph-schema.md).
struct SchemaBlock
{
  Name id {};  ///< stable: keys saved layouts and DGS matches
  Name type {};  ///< gain | sum | lag | lead_lag | washout | ...
  OptName label {};
  OptName signs {};  ///< sum blocks: one sign per input
  std::optional<Array<Name>> inputs {};  ///< sum / mult inputs, in order
  /// block parameter -> model field name, or "=expression" (display)
  std::map<Name, Name> params {};
  std::optional<SchemaBlockLimits> limits {};
  OptName state {};  ///< engine unknown carried by the block output
};

/// A signal wire: ports "<block>.<port>" or model input / output ids.
struct SchemaEdge
{
  Name from {};
  Name to {};
  OptName state {};
};

/// Block graph of a device model, emitted as `models[].blocks`.
struct SchemaBlockGraph
{
  Int version {1};
  OptName reference {};  ///< published drawing it follows
  Array<SchemaSignal> inputs {};
  Array<SchemaSignal> outputs {};
  Array<SchemaBlock> blocks {};
  Array<SchemaEdge> edges {};
};

/// One array (or object) member of a document root.
struct SchemaModel
{
  Name name {};  ///< "sexs" (the key without "_array")
  Name key {};  ///< JSON key: "sexs_array" | "options"
  Name kind {};  ///< "array" | "object"
  /// machine | exciter | governor | pss | ibr | load | event | options |
  /// bus | branch | generator | demand | controller | other
  Name role {};
  OptName attach {};  ///< member holding the owner uid (generator, demand)
  OptName description {};
  /// what the model was validated against (ModelKind::validation)
  OptName validation {};
  Array<SchemaField> fields {};
  /// Controller block diagram; absent until the model declares one.
  std::optional<SchemaBlockGraph> blocks {};
};

struct SchemaDocument
{
  Name name {};  ///< "network" | "dynamic"
  Name suffix {};  ///< file suffix: ".json" | ".dyn.json"
  Array<SchemaModel> models {};
};

struct SchemaRegistry
{
  Name format {"gtopt-stability-schema"};
  Int version {1};
  Array<SchemaDocument> documents {};
};

/// Block graph of a model by registry name ("sexs"), or nullopt.
/// Stub today; it will return the model's `ModelKind::graph`
/// (models/block_graph.hpp, device-model interface) once that lands.
[[nodiscard]] std::optional<SchemaBlockGraph> schema_block_graph(
    std::string_view model);

/// The registry of the compiled contracts.
[[nodiscard]] SchemaRegistry make_schema_registry();

/// `make_schema_registry()` as pretty JSON (2-space indent, final '\n').
[[nodiscard]] std::string dump_schema_json();

}  // namespace gtopt::stab
