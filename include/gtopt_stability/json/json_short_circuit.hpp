// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      json_short_circuit.hpp
 * @brief     daw_json_link contracts of the short-circuit side-car
 * @date      2026-12-08
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 */

#pragma once

#include <daw/json/daw_json_link.h>
#include <gtopt/json/json_basic_types.hpp>
#include <gtopt_stability/short_circuit_data.hpp>

namespace daw::json
{

template<>
struct json_data_contract<gtopt::stab::ScLine>
{
  using type = json_member_list<json_number<"uid", Uid>,
                                json_string<"name", Name>,
                                json_number<"line", Uid>,
                                json_number_null<"r0", OptReal>,
                                json_number_null<"x0", OptReal>,
                                json_number_null<"b0", OptReal>>;

  constexpr static auto to_json_data(gtopt::stab::ScLine const& v)
  {
    return std::forward_as_tuple(v.uid, v.name, v.line, v.r0, v.x0, v.b0);
  }
};

template<>
struct json_data_contract<gtopt::stab::ScTransformer>
{
  using type = json_member_list<json_number<"uid", Uid>,
                                json_string<"name", Name>,
                                json_number<"line", Uid>,
                                json_number_null<"sn_mva", OptReal>,
                                json_number_null<"xt", OptReal>,
                                json_string_null<"vector_group", OptName>,
                                json_number_null<"r0", OptReal>,
                                json_number_null<"x0", OptReal>,
                                json_number_null<"rn_a", OptReal>,
                                json_number_null<"xn_a", OptReal>,
                                json_number_null<"rn_b", OptReal>,
                                json_number_null<"xn_b", OptReal>,
                                json_bool_null<"oltc", OptBool>,
                                json_number_null<"pt", OptReal>>;

  constexpr static auto to_json_data(gtopt::stab::ScTransformer const& v)
  {
    return std::forward_as_tuple(v.uid,
                                 v.name,
                                 v.line,
                                 v.sn_mva,
                                 v.xt,
                                 v.vector_group,
                                 v.r0,
                                 v.x0,
                                 v.rn_a,
                                 v.xn_a,
                                 v.rn_b,
                                 v.xn_b,
                                 v.oltc,
                                 v.pt);
  }
};

template<>
struct json_data_contract<gtopt::stab::ScTransformer3w>
{
  using type = json_member_list<json_number<"uid", Uid>,
                                json_string<"name", Name>,
                                json_number<"line_a", Uid>,
                                json_number<"line_b", Uid>,
                                json_number<"line_c", Uid>,
                                json_number<"x_ab", Real>,
                                json_number<"x_ac", Real>,
                                json_number<"x_bc", Real>>;

  constexpr static auto to_json_data(gtopt::stab::ScTransformer3w const& v)
  {
    return std::forward_as_tuple(
        v.uid, v.name, v.line_a, v.line_b, v.line_c, v.x_ab, v.x_ac, v.x_bc);
  }
};

template<>
struct json_data_contract<gtopt::stab::ScMachine>
{
  using type = json_member_list<json_number<"uid", Uid>,
                                json_string<"name", Name>,
                                json_number_null<"generator", OptUid>,
                                json_number_null<"bus", OptUid>,
                                json_string_null<"kind", OptName>,
                                json_bool_null<"active", OptBool>,
                                json_number_null<"sn_mva", OptReal>,
                                json_number_null<"un_kv", OptReal>,
                                json_number_null<"xdpp", OptReal>,
                                json_number_null<"ra", OptReal>,
                                json_number_null<"x2", OptReal>,
                                json_number_null<"x0", OptReal>,
                                json_number_null<"cos_phi", OptReal>,
                                json_number_null<"pg", OptReal>,
                                json_number_null<"unit_transformer", OptUid>,
                                json_number_null<"rn", OptReal>,
                                json_number_null<"xn", OptReal>,
                                json_number_null<"s_sc_max_mva", OptReal>,
                                json_number_null<"s_sc_min_mva", OptReal>,
                                json_number_null<"rx", OptReal>,
                                json_number_null<"x0x", OptReal>,
                                json_number_null<"r0x0", OptReal>,
                                json_number_null<"lrc", OptReal>,
                                json_number_null<"p_rated_mw", OptReal>,
                                json_number_null<"pole_pairs", OptInt>,
                                json_number_null<"k", OptReal>,
                                json_number_null<"kappa", OptReal>,
                                json_number_null<"k_dv", OptReal>,
                                json_number_null<"poi", OptUid>>;

  constexpr static auto to_json_data(gtopt::stab::ScMachine const& v)
  {
    return std::forward_as_tuple(v.uid,
                                 v.name,
                                 v.generator,
                                 v.bus,
                                 v.kind,
                                 v.active,
                                 v.sn_mva,
                                 v.un_kv,
                                 v.xdpp,
                                 v.ra,
                                 v.x2,
                                 v.x0,
                                 v.cos_phi,
                                 v.pg,
                                 v.unit_transformer,
                                 v.rn,
                                 v.xn,
                                 v.s_sc_max_mva,
                                 v.s_sc_min_mva,
                                 v.rx,
                                 v.x0x,
                                 v.r0x0,
                                 v.lrc,
                                 v.p_rated_mw,
                                 v.pole_pairs,
                                 v.k,
                                 v.kappa,
                                 v.k_dv,
                                 v.poi);
  }
};

template<>
struct json_data_contract<gtopt::stab::ScrGroup>
{
  using type =
      json_member_list<json_number<"uid", Uid>,
                       json_string<"name", Name>,
                       json_array_null<"machines", gtopt::Array<Uid>, Uid>>;

  constexpr static auto to_json_data(gtopt::stab::ScrGroup const& v)
  {
    return std::forward_as_tuple(v.uid, v.name, v.machines);
  }
};

template<>
struct json_data_contract<gtopt::stab::ShortCircuitData>
{
  using type = json_member_list<
      json_array_null<"sc_line_array",
                      gtopt::Array<gtopt::stab::ScLine>,
                      gtopt::stab::ScLine>,
      json_array_null<"sc_transformer_array",
                      gtopt::Array<gtopt::stab::ScTransformer>,
                      gtopt::stab::ScTransformer>,
      json_array_null<"sc_transformer3w_array",
                      gtopt::Array<gtopt::stab::ScTransformer3w>,
                      gtopt::stab::ScTransformer3w>,
      json_array_null<"sc_machine_array",
                      gtopt::Array<gtopt::stab::ScMachine>,
                      gtopt::stab::ScMachine>,
      json_array_null<"scr_group_array",
                      gtopt::Array<gtopt::stab::ScrGroup>,
                      gtopt::stab::ScrGroup>>;

  constexpr static auto to_json_data(gtopt::stab::ShortCircuitData const& v)
  {
    return std::forward_as_tuple(v.sc_line_array,
                                 v.sc_transformer_array,
                                 v.sc_transformer3w_array,
                                 v.sc_machine_array,
                                 v.scr_group_array);
  }
};

}  // namespace daw::json
