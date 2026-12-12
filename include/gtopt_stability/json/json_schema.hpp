// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      json_schema.hpp
 * @brief     daw_json_link contracts of the schema registry
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 */

#pragma once

#include <daw/json/daw_json_link.h>
#include <gtopt/json/json_basic_types.hpp>
#include <gtopt_stability/schema.hpp>

namespace daw::json
{
template<>
struct json_data_contract<gtopt::stab::SchemaField>
{
  using type = json_member_list<
      json_string<"name", Name>,
      json_string<"type", Name>,
      json_bool<"required", bool>,
      json_number_null<"default_number", OptReal>,
      json_string_null<"default_string", OptName>,
      json_bool_null<"default_bool", OptBool>,
      json_string_null<"unit", OptName>,
      json_number_null<"minimum", OptReal>,
      json_number_null<"maximum", OptReal>,
      json_string_null<"reference", OptName>,
      json_array_null<"choices", std::optional<gtopt::Array<Name>>, Name>,
      json_string_null<"description", OptName>>;

  constexpr static auto to_json_data(gtopt::stab::SchemaField const& v)
  {
    return std::forward_as_tuple(v.name,
                                 v.type,
                                 v.required,
                                 v.default_number,
                                 v.default_string,
                                 v.default_bool,
                                 v.unit,
                                 v.minimum,
                                 v.maximum,
                                 v.reference,
                                 v.choices,
                                 v.description);
  }
};

template<>
struct json_data_contract<gtopt::stab::SchemaSignal>
{
  using type =
      json_member_list<json_string<"id", Name>,
                       json_string_null<"label", OptName>,
                       json_string_null<"unit", OptName>,
                       json_string_null<"source", OptName>,
                       json_string_null<"sink", OptName>,
                       json_bool_null<"optional", OptBool>,
                       json_bool_null<"init_fallback", OptBool>,
                       json_string_null<"param", OptName>,
                       json_string_null<"bus", OptName>,
                       json_string_null<"branch", OptName>,
                       json_string_null<"select", OptName>,
                       json_key_value_null<"choices",
                                           std::optional<std::map<Name, Name>>,
                                           Name>>;

  constexpr static auto to_json_data(gtopt::stab::SchemaSignal const& v)
  {
    return std::forward_as_tuple(v.id,
                                 v.label,
                                 v.unit,
                                 v.source,
                                 v.sink,
                                 v.optional,
                                 v.init_fallback,
                                 v.param,
                                 v.bus,
                                 v.branch,
                                 v.select,
                                 v.choices);
  }
};

template<>
struct json_data_contract<gtopt::stab::SchemaBlockLimits>
{
  using type = json_member_list<json_string_null<"min", OptName>,
                                json_string_null<"max", OptName>,
                                json_string_null<"kind", OptName>>;

  constexpr static auto to_json_data(gtopt::stab::SchemaBlockLimits const& v)
  {
    return std::forward_as_tuple(v.min, v.max, v.kind);
  }
};

template<>
struct json_data_contract<gtopt::stab::SchemaBlock>
{
  using type = json_member_list<
      json_string<"id", Name>,
      json_string<"type", Name>,
      json_string_null<"label", OptName>,
      json_string_null<"signs", OptName>,
      json_array_null<"inputs", std::optional<gtopt::Array<Name>>, Name>,
      json_key_value<"params", std::map<Name, Name>, Name>,
      json_class_null<"limits", std::optional<gtopt::stab::SchemaBlockLimits>>,
      json_string_null<"state", OptName>>;

  constexpr static auto to_json_data(gtopt::stab::SchemaBlock const& v)
  {
    return std::forward_as_tuple(
        v.id, v.type, v.label, v.signs, v.inputs, v.params, v.limits, v.state);
  }
};

template<>
struct json_data_contract<gtopt::stab::SchemaEdge>
{
  using type = json_member_list<json_string<"from", Name>,
                                json_string<"to", Name>,
                                json_string_null<"state", OptName>>;

  constexpr static auto to_json_data(gtopt::stab::SchemaEdge const& v)
  {
    return std::forward_as_tuple(v.from, v.to, v.state);
  }
};

template<>
struct json_data_contract<gtopt::stab::SchemaBlockGraph>
{
  using type =
      json_member_list<json_number<"version", gtopt::Int>,
                       json_string_null<"reference", OptName>,
                       json_array<"inputs", gtopt::stab::SchemaSignal>,
                       json_array<"outputs", gtopt::stab::SchemaSignal>,
                       json_array<"blocks", gtopt::stab::SchemaBlock>,
                       json_array<"edges", gtopt::stab::SchemaEdge>>;

  constexpr static auto to_json_data(gtopt::stab::SchemaBlockGraph const& v)
  {
    return std::forward_as_tuple(
        v.version, v.reference, v.inputs, v.outputs, v.blocks, v.edges);
  }
};

template<>
struct json_data_contract<gtopt::stab::SchemaModel>
{
  using type = json_member_list<
      json_string<"name", Name>,
      json_string<"key", Name>,
      json_string<"kind", Name>,
      json_string<"role", Name>,
      json_string_null<"attach", OptName>,
      json_string_null<"description", OptName>,
      json_string_null<"validation", OptName>,
      json_array<"fields", gtopt::stab::SchemaField>,
      json_class_null<"blocks", std::optional<gtopt::stab::SchemaBlockGraph>>>;

  constexpr static auto to_json_data(gtopt::stab::SchemaModel const& v)
  {
    return std::forward_as_tuple(v.name,
                                 v.key,
                                 v.kind,
                                 v.role,
                                 v.attach,
                                 v.description,
                                 v.validation,
                                 v.fields,
                                 v.blocks);
  }
};

template<>
struct json_data_contract<gtopt::stab::SchemaDocument>
{
  using type = json_member_list<json_string<"name", Name>,
                                json_string<"suffix", Name>,
                                json_array<"models", gtopt::stab::SchemaModel>>;

  constexpr static auto to_json_data(gtopt::stab::SchemaDocument const& v)
  {
    return std::forward_as_tuple(v.name, v.suffix, v.models);
  }
};

template<>
struct json_data_contract<gtopt::stab::SchemaRegistry>
{
  using type =
      json_member_list<json_string<"format", Name>,
                       json_number<"version", gtopt::Int>,
                       json_array<"documents", gtopt::stab::SchemaDocument>>;

  constexpr static auto to_json_data(gtopt::stab::SchemaRegistry const& v)
  {
    return std::forward_as_tuple(v.format, v.version, v.documents);
  }
};

}  // namespace daw::json
