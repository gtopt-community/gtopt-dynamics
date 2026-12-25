// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      json_network_map.hpp
 * @brief     daw_json_link contracts of the reduced <-> full network map
 * @date      2026-12-09
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 */

#pragma once

#include <daw/json/daw_json_link.h>
#include <gtopt/json/json_basic_types.hpp>
#include <gtopt_stability/network_projection.hpp>

namespace daw::json
{
template<>
struct json_data_contract<gtopt::stab::MapBus>
{
  using type =
      json_member_list<json_number<"full_uid", gtopt::Uid>,
                       json_number<"reduced_uid", gtopt::Uid>,
                       json_bool_null<"representative", gtopt::OptBool>>;

  constexpr static auto to_json_data(gtopt::stab::MapBus const& v)
  {
    return std::forward_as_tuple(v.full_uid, v.reduced_uid, v.representative);
  }
};

template<>
struct json_data_contract<gtopt::stab::MapLine>
{
  using type = json_member_list<json_number<"full_uid", gtopt::Uid>,
                                json_number_null<"reduced_uid", gtopt::OptUid>,
                                json_bool_null<"pst", gtopt::OptBool>>;

  constexpr static auto to_json_data(gtopt::stab::MapLine const& v)
  {
    return std::forward_as_tuple(v.full_uid, v.reduced_uid, v.pst);
  }
};

template<>
struct json_data_contract<gtopt::stab::MapElement>
{
  using type = json_member_list<json_number<"full_uid", gtopt::Uid>,
                                json_number<"reduced_uid", gtopt::Uid>,
                                json_number_null<"share", gtopt::OptReal>>;

  constexpr static auto to_json_data(gtopt::stab::MapElement const& v)
  {
    return std::forward_as_tuple(v.full_uid, v.reduced_uid, v.share);
  }
};

template<>
struct json_data_contract<gtopt::stab::NetworkMap>
{
  using type =
      json_member_list<json_string_null<"name", gtopt::OptName>,
                       json_string_null<"full_network", gtopt::OptName>,
                       json_string_null<"reduced_network", gtopt::OptName>,
                       json_array_null<"bus_array",
                                       gtopt::Array<gtopt::stab::MapBus>,
                                       gtopt::stab::MapBus>,
                       json_array_null<"line_array",
                                       gtopt::Array<gtopt::stab::MapLine>,
                                       gtopt::stab::MapLine>,
                       json_array_null<"generator_array",
                                       gtopt::Array<gtopt::stab::MapElement>,
                                       gtopt::stab::MapElement>,
                       json_array_null<"demand_array",
                                       gtopt::Array<gtopt::stab::MapElement>,
                                       gtopt::stab::MapElement>>;

  constexpr static auto to_json_data(gtopt::stab::NetworkMap const& v)
  {
    return std::forward_as_tuple(v.name,
                                 v.full_network,
                                 v.reduced_network,
                                 v.bus_array,
                                 v.line_array,
                                 v.generator_array,
                                 v.demand_array);
  }
};

}  // namespace daw::json
