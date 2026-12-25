// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      json_dsl.hpp
 * @brief     daw_json_link contracts of the DSL library and instances
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * Member order = struct member order (daw builds the aggregates in
 * contract order).
 */

#pragma once

#include <daw/json/daw_json_link.h>
#include <gtopt/json/json_basic_types.hpp>
#include <gtopt_stability/dsl/library.hpp>

namespace daw::json
{


template<>
struct json_data_contract<gtopt::stab::dsl::DslElement>
{
  using S = std::vector<std::string>;
  using type =
      json_member_list<json_string<"id", std::string>,
                       json_string<"type", std::string>,
                       json_string_null<"name", std::optional<std::string>>,
                       json_string_null<"def", std::optional<std::string>>,
                       json_string_null<"display", std::optional<std::string>>,
                       json_string_null<"tag", std::optional<std::string>>,
                       json_array_null<"params", S, std::string>,
                       json_array_null<"states", S, std::string>,
                       json_array_null<"internals", S, std::string>,
                       json_array_null<"up_limits", S, std::string>,
                       json_array_null<"low_limits", S, std::string>,
                       json_array_null<"signs", S, std::string>,
                       json_array_null<"inputs", S, std::string>,
                       json_array_null<"outputs", S, std::string>,
                       json_string_null<"filter", std::optional<std::string>>,
                       json_number_null<"value", std::optional<double>>>;

  constexpr static auto to_json_data(gtopt::stab::dsl::DslElement const& v)
  {
    return std::forward_as_tuple(v.id,
                                 v.type,
                                 v.name,
                                 v.def,
                                 v.display,
                                 v.tag,
                                 v.params,
                                 v.states,
                                 v.internals,
                                 v.up_limits,
                                 v.low_limits,
                                 v.signs,
                                 v.inputs,
                                 v.outputs,
                                 v.filter,
                                 v.value);
  }
};

template<>
struct json_data_contract<gtopt::stab::dsl::DslSignal>
{
  using type = json_member_list<json_string<"name", std::string>,
                                json_string<"from", std::string>,
                                json_number<"from_port", int>,
                                json_number<"from_side", int>,
                                json_string<"to", std::string>,
                                json_number<"to_port", int>,
                                json_number<"to_side", int>>;

  constexpr static auto to_json_data(gtopt::stab::dsl::DslSignal const& v)
  {
    return std::forward_as_tuple(
        v.name, v.from, v.from_port, v.from_side, v.to, v.to_port, v.to_side);
  }
};

template<>
struct json_data_contract<gtopt::stab::dsl::DslDefProvenance>
{
  using type = json_member_list<
      json_string_null<"source_file", std::optional<std::string>>,
      json_array_null<"source_ids", std::vector<std::string>, std::string>>;

  constexpr static auto to_json_data(
      gtopt::stab::dsl::DslDefProvenance const& v)
  {
    return std::forward_as_tuple(v.source_file, v.source_ids);
  }
};

template<>
struct json_data_contract<gtopt::stab::dsl::DslBlockDef>
{
  using S = std::vector<std::string>;
  using type = json_member_list<
      json_string<"name", std::string>,
      json_string<"version", std::string>,
      json_string<"kind", std::string>,
      json_bool_null<"is_macro", std::optional<bool>>,
      json_bool_null<"exported", std::optional<bool>>,
      json_array_null<"inputs", S, std::string>,
      json_array_null<"outputs", S, std::string>,
      json_array_null<"states", S, std::string>,
      json_array_null<"params", S, std::string>,
      json_array_null<"internals", S, std::string>,
      json_array_null<"up_limit_params", S, std::string>,
      json_array_null<"low_limit_params", S, std::string>,
      json_array_null<"up_limit_inputs", S, std::string>,
      json_array_null<"low_limit_inputs", S, std::string>,
      json_array_null<"equations", S, std::string>,
      json_array_null<"block_array",
                      std::vector<gtopt::stab::dsl::DslElement>,
                      gtopt::stab::dsl::DslElement>,
      json_array_null<"signal_array",
                      std::vector<gtopt::stab::dsl::DslSignal>,
                      gtopt::stab::dsl::DslSignal>,
      json_class_null<"provenance",
                      std::optional<gtopt::stab::dsl::DslDefProvenance>>>;

  constexpr static auto to_json_data(gtopt::stab::dsl::DslBlockDef const& v)
  {
    return std::forward_as_tuple(v.name,
                                 v.version,
                                 v.kind,
                                 v.is_macro,
                                 v.exported,
                                 v.inputs,
                                 v.outputs,
                                 v.states,
                                 v.params,
                                 v.internals,
                                 v.up_limit_params,
                                 v.low_limit_params,
                                 v.up_limit_inputs,
                                 v.low_limit_inputs,
                                 v.equations,
                                 v.block_array,
                                 v.signal_array,
                                 v.provenance);
  }
};

template<>
struct json_data_contract<gtopt::stab::dsl::DslLibraryProvenance>
{
  using O = std::optional<std::string>;
  using type = json_member_list<json_string_null<"source_format", O>,
                                json_string_null<"source_version", O>,
                                json_string_null<"source_file", O>,
                                json_string_null<"powerfactory", O>>;

  constexpr static auto to_json_data(
      gtopt::stab::dsl::DslLibraryProvenance const& v)
  {
    return std::forward_as_tuple(
        v.source_format, v.source_version, v.source_file, v.powerfactory);
  }
};

template<>
struct json_data_contract<gtopt::stab::dsl::DslLibrary>
{
  using P = gtopt::stab::dsl::DslLibraryProvenance;
  using type = json_member_list<
      json_string_null<"schema", std::optional<std::string>>,
      json_string_null<"name", std::optional<std::string>>,
      json_class_null<"provenance", std::optional<P>>,
      json_array_null<"sources", std::vector<P>, P>,
      json_array_null<"block_def_array",
                      std::vector<gtopt::stab::dsl::DslBlockDef>,
                      gtopt::stab::dsl::DslBlockDef>>;

  constexpr static auto to_json_data(gtopt::stab::dsl::DslLibrary const& v)
  {
    return std::forward_as_tuple(
        v.schema, v.name, v.provenance, v.sources, v.block_def_array);
  }
};

template<>
struct json_data_contract<gtopt::stab::dsl::DslLibraryFile>
{
  using type = json_member_list<
      json_class<"dsl_library", gtopt::stab::dsl::DslLibrary>>;

  constexpr static auto to_json_data(gtopt::stab::dsl::DslLibraryFile const& v)
  {
    return std::forward_as_tuple(v.dsl_library);
  }
};

template<>
struct json_data_contract<gtopt::stab::dsl::DslParam>
{
  using type = json_member_list<json_string<"name", std::string>,
                                json_number<"value", double>>;

  constexpr static auto to_json_data(gtopt::stab::dsl::DslParam const& v)
  {
    return std::forward_as_tuple(v.name, v.value);
  }
};

template<>
struct json_data_contract<gtopt::stab::dsl::DslArray>
{
  using type = json_member_list<
      json_string<"source", std::string>,
      json_string_null<"name", std::optional<std::string>>,
      json_number<"rows", int>,
      json_number<"cols", int>,
      json_array_null<"values", std::vector<double>, double>>;

  constexpr static auto to_json_data(gtopt::stab::dsl::DslArray const& v)
  {
    return std::forward_as_tuple(v.source, v.name, v.rows, v.cols, v.values);
  }
};

template<>
struct json_data_contract<gtopt::stab::dsl::DslModelInstance>
{
  using O = std::optional<std::string>;
  using type = json_member_list<
      json_number<"uid", gtopt::Uid>,
      json_string<"name", std::string>,
      json_string<"model", std::string>,
      json_string_null<"version", O>,
      json_bool_null<"out_of_service", std::optional<bool>>,
      json_string_null<"source_id", O>,
      json_array_null<"parameter_array",
                      std::vector<gtopt::stab::dsl::DslParam>,
                      gtopt::stab::dsl::DslParam>,
      json_string_null<"parameter_source", O>,
      json_array_null<"array_array",
                      std::vector<gtopt::stab::dsl::DslArray>,
                      gtopt::stab::dsl::DslArray>>;

  constexpr static auto to_json_data(
      gtopt::stab::dsl::DslModelInstance const& v)
  {
    return std::forward_as_tuple(v.uid,
                                 v.name,
                                 v.model,
                                 v.version,
                                 v.out_of_service,
                                 v.source_id,
                                 v.parameter_array,
                                 v.parameter_source,
                                 v.array_array);
  }
};

template<>
struct json_data_contract<gtopt::stab::dsl::DslSlotFill>
{
  using O = std::optional<std::string>;
  using U = std::optional<gtopt::Uid>;
  using type = json_member_list<json_string<"slot", std::string>,
                                json_string_null<"element_class", O>,
                                json_string_null<"element", O>,
                                json_number_null<"dsl_model", U>,
                                json_number_null<"generator", U>,
                                json_number_null<"bus", U>>;

  constexpr static auto to_json_data(gtopt::stab::dsl::DslSlotFill const& v)
  {
    return std::forward_as_tuple(
        v.slot, v.element_class, v.element, v.dsl_model, v.generator, v.bus);
  }
};

template<>
struct json_data_contract<gtopt::stab::dsl::DslFrameInstance>
{
  using O = std::optional<std::string>;
  using type = json_member_list<
      json_number<"uid", gtopt::Uid>,
      json_string<"name", std::string>,
      json_string<"frame", std::string>,
      json_string_null<"version", O>,
      json_bool_null<"out_of_service", std::optional<bool>>,
      json_string_null<"source_id", O>,
      json_array_null<"slot_array",
                      std::vector<gtopt::stab::dsl::DslSlotFill>,
                      gtopt::stab::dsl::DslSlotFill>>;

  constexpr static auto to_json_data(
      gtopt::stab::dsl::DslFrameInstance const& v)
  {
    return std::forward_as_tuple(v.uid,
                                 v.name,
                                 v.frame,
                                 v.version,
                                 v.out_of_service,
                                 v.source_id,
                                 v.slot_array);
  }
};

}  // namespace daw::json
