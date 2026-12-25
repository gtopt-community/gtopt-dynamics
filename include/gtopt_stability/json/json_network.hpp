// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      json_network.hpp
 * @brief     daw_json_link contracts of the stability network case
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 */

#pragma once

#include <daw/json/daw_json_link.h>
#include <gtopt/json/json_basic_types.hpp>
#include <gtopt_stability/network.hpp>

namespace daw::json
{
template<>
struct json_data_contract<gtopt::stab::CaseOptions>
{
  using type = json_member_list<json_string_null<"name", OptName>,
                                json_number_null<"s_base", OptReal>,
                                json_number_null<"f_base", OptReal>,
                                json_string_null<"zero_impedance", OptName>>;

  constexpr static auto to_json_data(gtopt::stab::CaseOptions const& v)
  {
    return std::forward_as_tuple(v.name, v.s_base, v.f_base, v.zero_impedance);
  }
};

template<>
struct json_data_contract<gtopt::stab::StabBus>
{
  using type = json_member_list<json_number<"uid", Uid>,
                                json_string<"name", Name>,
                                json_string_null<"type", OptName>,
                                json_number_null<"voltage", OptReal>,
                                json_number_null<"g_shunt", OptReal>,
                                json_number_null<"b_shunt", OptReal>,
                                json_number_null<"vm", OptReal>,
                                json_number_null<"va_deg", OptReal>>;

  constexpr static auto to_json_data(gtopt::stab::StabBus const& v)
  {
    return std::forward_as_tuple(
        v.uid, v.name, v.type, v.voltage, v.g_shunt, v.b_shunt, v.vm, v.va_deg);
  }
};

template<>
struct json_data_contract<gtopt::stab::StabLine>
{
  using type = json_member_list<json_number<"uid", Uid>,
                                json_string<"name", Name>,
                                json_bool_null<"active", OptBool>,
                                json_number<"bus_a", Uid>,
                                json_number<"bus_b", Uid>,
                                json_number<"r", Real>,
                                json_number<"x", Real>,
                                json_number_null<"b", OptReal>,
                                json_number_null<"tap", OptReal>,
                                json_number_null<"shift", OptReal>>;

  constexpr static auto to_json_data(gtopt::stab::StabLine const& v)
  {
    return std::forward_as_tuple(v.uid,
                                 v.name,
                                 v.active,
                                 v.bus_a,
                                 v.bus_b,
                                 v.r,
                                 v.x,
                                 v.b,
                                 v.tap,
                                 v.shift);
  }
};

template<>
struct json_data_contract<gtopt::stab::StabGenerator>
{
  using type = json_member_list<json_number<"uid", Uid>,
                                json_string<"name", Name>,
                                json_bool_null<"active", OptBool>,
                                json_number<"bus", Uid>,
                                json_number<"pgen", Real>,
                                json_number_null<"qgen", OptReal>,
                                json_number_null<"v_set", OptReal>,
                                json_number_null<"qmin", OptReal>,
                                json_number_null<"qmax", OptReal>>;

  constexpr static auto to_json_data(gtopt::stab::StabGenerator const& v)
  {
    return std::forward_as_tuple(v.uid,
                                 v.name,
                                 v.active,
                                 v.bus,
                                 v.pgen,
                                 v.qgen,
                                 v.v_set,
                                 v.qmin,
                                 v.qmax);
  }
};

template<>
struct json_data_contract<gtopt::stab::StabDemand>
{
  using type = json_member_list<json_number<"uid", Uid>,
                                json_string<"name", Name>,
                                json_number<"bus", Uid>,
                                json_number<"p", Real>,
                                json_number<"q", Real>>;

  constexpr static auto to_json_data(gtopt::stab::StabDemand const& v)
  {
    return std::forward_as_tuple(v.uid, v.name, v.bus, v.p, v.q);
  }
};

template<>
struct json_data_contract<gtopt::stab::NetworkCase>
{
  using type =
      json_member_list<json_class_null<"options", gtopt::stab::CaseOptions>,
                       json_array_null<"bus_array",
                                       gtopt::Array<gtopt::stab::StabBus>,
                                       gtopt::stab::StabBus>,
                       json_array_null<"line_array",
                                       gtopt::Array<gtopt::stab::StabLine>,
                                       gtopt::stab::StabLine>,
                       json_array_null<"generator_array",
                                       gtopt::Array<gtopt::stab::StabGenerator>,
                                       gtopt::stab::StabGenerator>,
                       json_array_null<"demand_array",
                                       gtopt::Array<gtopt::stab::StabDemand>,
                                       gtopt::stab::StabDemand>>;

  constexpr static auto to_json_data(gtopt::stab::NetworkCase const& v)
  {
    return std::forward_as_tuple(v.options,
                                 v.bus_array,
                                 v.line_array,
                                 v.generator_array,
                                 v.demand_array);
  }
};

}  // namespace daw::json
