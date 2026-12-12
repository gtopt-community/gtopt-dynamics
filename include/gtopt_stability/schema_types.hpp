// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      schema_types.hpp
 * @brief     JSON type name of a daw_json_link contract member (schema walker)
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * Scalars map to "number" | "integer" | "string" | "boolean"; a list of
 * scalars to "array<scalar>"; an object of name -> scalar (json_key_value)
 * to "map<scalar>"; anything else is "unsupported" (the schema test
 * fails on it, so a new member kind is never silently dropped).
 */

#pragma once

#include <string_view>

#include <daw/json/daw_json_link.h>

namespace gtopt::stab::detail
{

/// The wrapped member of a nullable member, else the member itself.
template<typename M>
struct schema_unwrap
{
  using type = M;
};

template<typename M>
  requires(M::expected_type == daw::json::JsonParseTypes::Null)
struct schema_unwrap<M>
{
  using type = M::member_type;
};

template<typename M>
using schema_unwrap_t = schema_unwrap<M>::type;

/// Scalar JSON type of an element/value member ("" when not a scalar).
template<typename E>
[[nodiscard]] constexpr std::string_view schema_scalar_name()
{
  constexpr auto kind = E::expected_type;
  if constexpr (kind == daw::json::JsonParseTypes::Real) {
    return "number";
  } else if constexpr (kind == daw::json::JsonParseTypes::Signed
                       || kind == daw::json::JsonParseTypes::Unsigned)
  {
    return "integer";
  } else if constexpr (kind == daw::json::JsonParseTypes::StringRaw
                       || kind == daw::json::JsonParseTypes::StringEscaped)
  {
    return "string";
  } else {
    return "";
  }
}

template<typename M>
[[nodiscard]] constexpr std::string_view schema_type_name()
{
  using U = schema_unwrap_t<M>;
  constexpr auto kind = U::expected_type;
  if constexpr (kind == daw::json::JsonParseTypes::Array) {
    // a list of scalars: "array<string>" | "array<number>" | "array<integer>"
    constexpr auto e = schema_scalar_name<typename U::json_element_t>();
    if constexpr (e == "string") {
      return "array<string>";
    } else if constexpr (e == "number") {
      return "array<number>";
    } else if constexpr (e == "integer") {
      return "array<integer>";
    } else {
      return "unsupported";
    }
  } else if constexpr (kind == daw::json::JsonParseTypes::KeyValue) {
    // an object of name -> scalar: "map<string>" | "map<number>"
    constexpr auto e = schema_scalar_name<typename U::json_element_t>();
    if constexpr (e == "string") {
      return "map<string>";
    } else if constexpr (e == "number") {
      return "map<number>";
    } else if constexpr (e == "integer") {
      return "map<integer>";
    } else {
      return "unsupported";
    }
  } else if constexpr (kind == daw::json::JsonParseTypes::Real) {
    return "number";
  } else if constexpr (kind == daw::json::JsonParseTypes::Signed
                       || kind == daw::json::JsonParseTypes::Unsigned)
  {
    return "integer";
  } else if constexpr (kind == daw::json::JsonParseTypes::Bool) {
    return "boolean";
  } else if constexpr (kind == daw::json::JsonParseTypes::StringRaw
                       || kind == daw::json::JsonParseTypes::StringEscaped)
  {
    return "string";
  } else {
    return "unsupported";
  }
}

}  // namespace gtopt::stab::detail
