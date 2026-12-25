// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      json_models.hpp
 * @brief     daw-json-link contracts of `models.json` (the runtime model
 *            registry, design: docs/design/modelos-como-datos.md §3)
 * @date      2026-12-11
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * The parsed form keeps the JSON shape verbatim (strings where the
 * runtime form wants kernel / limit names); the loader converts it into
 * a `RuntimeGraph`, checking names against the closed vocabularies.
 * A block parameter binds a kernel parameter name to a CON name
 * (string) or a literal number — the runtime replacement of
 * `ParamDecl<P>`'s field getter.
 *
 * A model may derive from another (`base`): it then carries
 * `param_overrides` (per block of the resolved base) and may extend the
 * inherited topology with additional blocks/edges/signals (added, never
 * redeclared — an id collision with the base is a load error), plus an
 * optional graphic `layout` (docs/models-json.md).
 * The layout is declarative: position/size/icon/label/color/rotation per
 * block, waypoints/label per edge, a canvas per model; the engine never
 * reads it.
 */

#pragma once

#include <optional>
#include <string>
#include <utility>
#include <variant>
#include <vector>

#include <daw/json/daw_json_link.h>

namespace gtopt::stab
{

/// A block parameter value: the name of a CON of the record or a number.
using ModelParamValue = std::variant<std::string, double>;
using ModelParamList = std::vector<std::pair<std::string, ModelParamValue>>;
/// Parameter overrides of a derived model: block id -> {param -> value}.
/// Same value vocabulary as JsonModelBlock::params (a CON name or a number).
using ModelParamOverrides = std::vector<std::pair<std::string, ModelParamList>>;

struct JsonModelBlock
{
  std::string id {};
  std::string kernel {};
  ModelParamList params {};
  std::optional<std::string> limit {};  ///< windup | nonwindup | output
  std::optional<ModelParamValue> lim_min {};
  std::optional<ModelParamValue> lim_max {};
  std::optional<std::string> state {};
  std::optional<std::string> signs {};
  std::optional<std::string> label {};
  std::optional<ModelParamValue> init_state {};
  std::optional<std::string> init_from {};
};

/// One instance of another model inside this one (composition,
/// docs/models-json.md): the instance's input/output signals become
/// ports, referenced from this model's edges as "<instance id>.<signal
/// id>"; `params` are per-instance parameter overrides of the
/// instantiated model — the same shape as a derived model's
/// param_overrides (block id of the instantiated model -> {kernel
/// parameter -> CON name or number}).
struct JsonModelInstance
{
  std::string id {};
  std::string model {};  ///< the instantiated model's name
  /// Per-instance parameter overrides (empty: the submodel binds its
  /// own CONs and literals verbatim).
  ModelParamOverrides params {};
};

/// One waypoint of an edge polyline (the graphic layer).
struct JsonLayoutPoint
{
  double x {};
  double y {};
};

/// The drawing canvas of a model's block diagram.
struct JsonModelCanvas
{
  double w {};
  double h {};
  std::optional<double> grid {};  ///< snap pitch of the auto placement
};

/// Per-block graphic layer: position/size of the box, its icon (a key of
/// the canonical registry, docs/models-json.md), the label the diagram
/// draws (default: the block id), its color and rotation.  Everything is
/// optional: absent members are auto-placed / defaulted by the exporter,
/// and a derived model inherits the base's values per field.
struct JsonBlockLayout
{
  std::string id {};  ///< a block of the (resolved) model
  std::optional<double> x {};
  std::optional<double> y {};
  std::optional<double> w {};
  std::optional<double> h {};
  std::optional<std::string> icon {};  ///< canonical key (free string here)
  std::optional<std::string> label {};
  std::optional<std::string> color {};  ///< #rrggbb or a named palette color
  std::optional<int> rot {};  ///< 0 | 90 | 180 | 270
};

/// Per-edge graphic layer: the polyline waypoints and the label.
struct JsonEdgeLayout
{
  std::string from {};  ///< an edge of the (resolved) model, (from, to)
  std::string to {};
  std::optional<std::vector<JsonLayoutPoint>> points {};  ///< waypoints
  std::optional<std::string> label {};
};

/// The graphic layer of one model: canvas plus per-block and per-edge
/// entries.  Purely declarative: the engine never reads it (the compiled
/// graph is bit-identical with and without it).
struct JsonModelLayout
{
  std::optional<JsonModelCanvas> canvas {};
  std::vector<JsonBlockLayout> blocks {};
  std::vector<JsonEdgeLayout> edges {};
};

struct JsonModelSignal
{
  std::string id {};
  std::optional<std::string> label {};
  std::optional<std::string> unit {};
  std::string endpoint {};
  std::optional<bool> optional {};  ///< slot input: 0 when the slot is empty
  std::optional<ModelParamValue> param {};
  std::optional<std::string> select {};
  std::vector<std::string> choices {};
  std::optional<std::string> bus {};
  std::optional<std::string> branch {};
  std::optional<bool> init_fallback {};
};

struct JsonModelEdge
{
  std::string from {};
  std::string to {};
  std::optional<std::string> state {};
};

/// One reference of a model's meta: the source of the equations (the
/// PSS/E manual section, the IEEE 421.5 section, a WECC guide, an
/// OpenIPSL page), with its link.
struct JsonModelReference
{
  std::string title {};  ///< "PSS/E Model Library", "IEEE Std 421.5-2016"
  std::optional<std::string> section {};  ///< "§7.1 (ESST1A)", "S7S1"
  std::optional<std::string> url {};  ///< https://... (OpenIPSL, case data)
};

/// Per-model documentation metadata (docs/library): the README
/// and the catalog of tools/model_library are generated from these
/// fields; the engine ignores them (the compiled graph is bit-identical
/// with and without them).  tools/model_library check requires them for
/// a committed library model; the loader only bounds their sizes.
struct JsonModelMeta
{
  std::optional<std::string> description {};  ///< what the model is and does
  /// Who implemented / ported the model in gtopt-dynamics (OpenIPSL
  /// style: name, lab, institution).
  std::vector<std::string> authors {};
  std::vector<JsonModelReference> references {};
  std::optional<std::string> updated {};  ///< ISO date of the last update
  /// Validation state: the label and the tolerance class of
  /// the reference it was compared with, when verified.
  std::optional<std::string> validation {};
};

struct JsonModelDef
{
  std::string model {};
  /// What the model was validated against.  Required for a model that
  /// declares its own blocks; a derived model may omit it (the base's
  /// reference is inherited) or set its own.
  std::optional<std::string> reference {};
  std::optional<std::string> base {};  ///< derived model: name of the base
  std::optional<std::string> target {};
  std::vector<JsonModelSignal> inputs {};
  std::vector<JsonModelSignal> outputs {};
  std::vector<JsonModelBlock> blocks {};
  std::vector<JsonModelEdge> edges {};
  /// Instances of other models inside this one (composition); a
  /// derived model may declare additional instances on top of the
  /// base's, never repeat one.
  std::vector<JsonModelInstance> instances {};
  /// Only with `base`: parameter overrides per block of the resolved base
  /// (block id -> {kernel parameter name -> CON name or number}).
  ModelParamOverrides param_overrides {};
  std::optional<JsonModelLayout> layout {};  ///< graphic layer
  std::optional<JsonModelMeta> meta {};  ///< documentation metadata
  std::optional<std::string> fanout {};  ///< native hook (none supported yet)
  std::optional<std::string> init_finish {};  ///< native hook (none yet)
};

struct JsonModelFile
{
  std::string format {};  ///< "gtopt-stab-models/1"
  std::vector<JsonModelDef> model_array {};
};

}  // namespace gtopt::stab

namespace daw::json
{

using gtopt::stab::JsonBlockLayout;
using gtopt::stab::JsonEdgeLayout;
using gtopt::stab::JsonLayoutPoint;
using gtopt::stab::JsonModelBlock;
using gtopt::stab::JsonModelCanvas;
using gtopt::stab::JsonModelDef;
using gtopt::stab::JsonModelEdge;
using gtopt::stab::JsonModelFile;
using gtopt::stab::JsonModelInstance;
using gtopt::stab::JsonModelLayout;
using gtopt::stab::JsonModelMeta;
using gtopt::stab::JsonModelReference;
using gtopt::stab::JsonModelSignal;
using gtopt::stab::ModelParamList;
using gtopt::stab::ModelParamOverrides;
using gtopt::stab::ModelParamValue;

using jvtl_ModelParamValue = json_variant_type_list<std::string, double>;

/// The {param: value} object of one param_overrides entry (an anonymous
/// json_key_value: the member name exists only on the outer mapping).
using jvov_ModelParamList =
    json_key_value_no_name<ModelParamList,
                           json_variant_no_name<ModelParamValue,
                                                jvtl_ModelParamValue>,
                           std::string>;

template<>
struct json_data_contract<JsonModelBlock>
{
  using type = json_member_list<
      json_string<"id", std::string>,
      json_string<"kernel", std::string>,
      json_key_value_null<
          "params",
          ModelParamList,
          json_variant_no_name<ModelParamValue, jvtl_ModelParamValue>,
          std::string>,
      json_string_null<"limit", std::optional<std::string>>,
      json_variant_null<"lim_min",
                        std::optional<ModelParamValue>,
                        jvtl_ModelParamValue>,
      json_variant_null<"lim_max",
                        std::optional<ModelParamValue>,
                        jvtl_ModelParamValue>,
      json_string_null<"state", std::optional<std::string>>,
      json_string_null<"signs", std::optional<std::string>>,
      json_string_null<"label", std::optional<std::string>>,
      json_variant_null<"init_state",
                        std::optional<ModelParamValue>,
                        jvtl_ModelParamValue>,
      json_string_null<"init_from", std::optional<std::string>>>;

  constexpr static auto to_json_data(gtopt::stab::JsonModelBlock const& v)
  {
    return std::forward_as_tuple(v.id,
                                 v.kernel,
                                 v.params,
                                 v.limit,
                                 v.lim_min,
                                 v.lim_max,
                                 v.state,
                                 v.signs,
                                 v.label,
                                 v.init_state,
                                 v.init_from);
  }
};

template<>
struct json_data_contract<JsonModelSignal>
{
  using type =
      json_member_list<json_string<"id", std::string>,
                       json_string_null<"label", std::optional<std::string>>,
                       json_string_null<"unit", std::optional<std::string>>,
                       json_string<"endpoint", std::string>,
                       json_bool_null<"optional", std::optional<bool>>,
                       json_variant_null<"param",
                                         std::optional<ModelParamValue>,
                                         jvtl_ModelParamValue>,
                       json_string_null<"select", std::optional<std::string>>,
                       json_array_null<"choices", std::vector<std::string>>,
                       json_string_null<"bus", std::optional<std::string>>,
                       json_string_null<"branch", std::optional<std::string>>,
                       json_bool_null<"init_fallback", std::optional<bool>>>;

  constexpr static auto to_json_data(gtopt::stab::JsonModelSignal const& v)
  {
    return std::forward_as_tuple(v.id,
                                 v.label,
                                 v.unit,
                                 v.endpoint,
                                 v.optional,
                                 v.param,
                                 v.select,
                                 v.choices,
                                 v.bus,
                                 v.branch,
                                 v.init_fallback);
  }
};

template<>
struct json_data_contract<JsonLayoutPoint>
{
  using type = json_member_list<json_number<"x", double>,
                                json_number<"y", double>>;

  constexpr static auto to_json_data(gtopt::stab::JsonLayoutPoint const& v)
  {
    return std::forward_as_tuple(v.x, v.y);
  }
};

template<>
struct json_data_contract<JsonModelCanvas>
{
  using type =
      json_member_list<json_number<"w", double>,
                       json_number<"h", double>,
                       json_number_null<"grid", std::optional<double>>>;

  constexpr static auto to_json_data(gtopt::stab::JsonModelCanvas const& v)
  {
    return std::forward_as_tuple(v.w, v.h, v.grid);
  }
};

template<>
struct json_data_contract<JsonBlockLayout>
{
  using type =
      json_member_list<json_string<"id", std::string>,
                       json_number_null<"x", std::optional<double>>,
                       json_number_null<"y", std::optional<double>>,
                       json_number_null<"w", std::optional<double>>,
                       json_number_null<"h", std::optional<double>>,
                       json_string_null<"icon", std::optional<std::string>>,
                       json_string_null<"label", std::optional<std::string>>,
                       json_string_null<"color", std::optional<std::string>>,
                       json_number_null<"rot", std::optional<int>>>;

  constexpr static auto to_json_data(gtopt::stab::JsonBlockLayout const& v)
  {
    return std::forward_as_tuple(
        v.id, v.x, v.y, v.w, v.h, v.icon, v.label, v.color, v.rot);
  }
};

template<>
struct json_data_contract<JsonEdgeLayout>
{
  using type =
      json_member_list<json_string<"from", std::string>,
                       json_string<"to", std::string>,
                       json_array_null<"points",
                                       std::vector<JsonLayoutPoint>>,
                       json_string_null<"label", std::optional<std::string>>>;

  constexpr static auto to_json_data(gtopt::stab::JsonEdgeLayout const& v)
  {
    return std::forward_as_tuple(v.from, v.to, v.points, v.label);
  }
};

template<>
struct json_data_contract<JsonModelLayout>
{
  using type =
      json_member_list<json_class_null<"canvas", std::optional<JsonModelCanvas>>,
                       json_array_null<"blocks", std::vector<JsonBlockLayout>>,
                       json_array_null<"edges", std::vector<JsonEdgeLayout>>>;

  constexpr static auto to_json_data(gtopt::stab::JsonModelLayout const& v)
  {
    return std::forward_as_tuple(v.canvas, v.blocks, v.edges);
  }
};

template<>
struct json_data_contract<JsonModelEdge>
{
  using type =
      json_member_list<json_string<"from", std::string>,
                       json_string<"to", std::string>,
                       json_string_null<"state", std::optional<std::string>>>;

  constexpr static auto to_json_data(gtopt::stab::JsonModelEdge const& v)
  {
    return std::forward_as_tuple(v.from, v.to, v.state);
  }
};

template<>
struct json_data_contract<JsonModelInstance>
{
  using type = json_member_list<
      json_string<"id", std::string>,
      json_string<"model", std::string>,
      json_key_value_null<"params",
                          ModelParamOverrides,
                          jvov_ModelParamList,
                          std::string>>;

  constexpr static auto to_json_data(gtopt::stab::JsonModelInstance const& v)
  {
    return std::forward_as_tuple(v.id, v.model, v.params);
  }
};

template<>
struct json_data_contract<JsonModelReference>
{
  using type = json_member_list<
      json_string<"title", std::string>,
      json_string_null<"section", std::optional<std::string>>,
      json_string_null<"url", std::optional<std::string>>>;

  constexpr static auto to_json_data(
      gtopt::stab::JsonModelReference const& v)
  {
    return std::forward_as_tuple(v.title, v.section, v.url);
  }
};

template<>
struct json_data_contract<JsonModelMeta>
{
  using type = json_member_list<
      json_string_null<"description", std::optional<std::string>>,
      json_array_null<"authors", std::vector<std::string>>,
      json_array_null<"references", std::vector<JsonModelReference>>,
      json_string_null<"updated", std::optional<std::string>>,
      json_string_null<"validation", std::optional<std::string>>>;

  constexpr static auto to_json_data(gtopt::stab::JsonModelMeta const& v)
  {
    return std::forward_as_tuple(
        v.description, v.authors, v.references, v.updated, v.validation);
  }
};

template<>
struct json_data_contract<JsonModelDef>
{
  using type = json_member_list<
      json_string<"model", std::string>,
      json_string_null<"reference", std::optional<std::string>>,
      json_string_null<"base", std::optional<std::string>>,
      json_string_null<"target", std::optional<std::string>>,
      json_array_null<"inputs", std::vector<JsonModelSignal>>,
      json_array_null<"outputs", std::vector<JsonModelSignal>>,
      json_array_null<"blocks", std::vector<JsonModelBlock>>,
      json_array_null<"edges", std::vector<JsonModelEdge>>,
      json_array_null<"instances", std::vector<JsonModelInstance>>,
      json_key_value_null<"param_overrides",
                          ModelParamOverrides,
                          jvov_ModelParamList,
                          std::string>,
      json_class_null<"layout", std::optional<JsonModelLayout>>,
      json_class_null<"meta", std::optional<JsonModelMeta>>,
      json_string_null<"fanout", std::optional<std::string>>,
      json_string_null<"init_finish", std::optional<std::string>>>;

  constexpr static auto to_json_data(gtopt::stab::JsonModelDef const& v)
  {
    return std::forward_as_tuple(v.model,
                                 v.reference,
                                 v.base,
                                 v.target,
                                 v.inputs,
                                 v.outputs,
                                 v.blocks,
                                 v.edges,
                                 v.instances,
                                 v.param_overrides,
                                 v.layout,
                                 v.meta,
                                 v.fanout,
                                 v.init_finish);
  }
};

template<>
struct json_data_contract<JsonModelFile>
{
  using type = json_member_list<json_string<"format", std::string>,
                                json_array<"model_array", JsonModelDef>>;

  constexpr static auto to_json_data(gtopt::stab::JsonModelFile const& v)
  {
    return std::forward_as_tuple(v.format, v.model_array);
  }
};

}  // namespace daw::json
