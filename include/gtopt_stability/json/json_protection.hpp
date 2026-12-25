// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      json_protection.hpp
 * @brief     daw_json_link contracts of the protection records
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 */

#pragma once

#include <daw/json/daw_json_link.h>
#include <gtopt/json/json_basic_types.hpp>
#include <gtopt_stability/protection.hpp>

namespace daw::json
{

template<>
struct json_data_contract<gtopt::stab::FrequencyMeter>
{
  using type = json_member_list<json_number<"uid", Uid>,
                                json_string<"name", Name>,
                                json_number<"bus", Uid>,
                                json_number_null<"tf", OptReal>,
                                json_number_null<"t_rocof", OptReal>>;

  constexpr static auto to_json_data(gtopt::stab::FrequencyMeter const& v)
  {
    return std::forward_as_tuple(v.uid, v.name, v.bus, v.tf, v.t_rocof);
  }
};

template<>
struct json_data_contract<gtopt::stab::FrequencyRelay>
{
  using type =
      json_member_list<json_number<"uid", Uid>,
                       json_string<"name", Name>,
                       json_number_null<"bus", OptUid>,
                       json_number_null<"generator", OptUid>,
                       json_number_null<"f_hz", OptReal>,
                       json_number_null<"f_dropout_hz", OptReal>,
                       json_string_null<"mode", OptName>,
                       json_number_null<"rocof_hz_s", OptReal>,
                       json_number_null<"rocof_dropout_hz_s", OptReal>,
                       json_number_null<"delay", OptReal>,
                       json_number_null<"breaker_time", OptReal>,
                       json_array_null<"shed_demand", Array<Uid>, Uid>,
                       json_number_null<"shed_fraction", OptReal>,
                       json_array_null<"trip_generator", Array<Uid>, Uid>,
                       json_array_null<"open_line", Array<Uid>, Uid>>;

  constexpr static auto to_json_data(gtopt::stab::FrequencyRelay const& v)
  {
    return std::forward_as_tuple(v.uid,
                                 v.name,
                                 v.bus,
                                 v.generator,
                                 v.f_hz,
                                 v.f_dropout_hz,
                                 v.mode,
                                 v.rocof_hz_s,
                                 v.rocof_dropout_hz_s,
                                 v.delay,
                                 v.breaker_time,
                                 v.shed_demand,
                                 v.shed_fraction,
                                 v.trip_generator,
                                 v.open_line);
  }
};

template<>
struct json_data_contract<gtopt::stab::VoltageRelay>
{
  using type =
      json_member_list<json_number<"uid", Uid>,
                       json_string<"name", Name>,
                       json_number<"bus", Uid>,
                       json_number<"v_pu", Real>,
                       json_string_null<"mode", OptName>,
                       json_number_null<"reset_ratio", OptReal>,
                       json_string_null<"curve", OptName>,
                       json_number_null<"tms", OptReal>,
                       json_number_null<"k", OptReal>,
                       json_number_null<"alpha", OptReal>,
                       json_number_null<"delay", OptReal>,
                       json_number_null<"breaker_time", OptReal>,
                       json_array_null<"shed_demand", Array<Uid>, Uid>,
                       json_number_null<"shed_fraction", OptReal>,
                       json_array_null<"trip_generator", Array<Uid>, Uid>,
                       json_array_null<"open_line", Array<Uid>, Uid>>;

  constexpr static auto to_json_data(gtopt::stab::VoltageRelay const& v)
  {
    return std::forward_as_tuple(v.uid,
                                 v.name,
                                 v.bus,
                                 v.v_pu,
                                 v.mode,
                                 v.reset_ratio,
                                 v.curve,
                                 v.tms,
                                 v.k,
                                 v.alpha,
                                 v.delay,
                                 v.breaker_time,
                                 v.shed_demand,
                                 v.shed_fraction,
                                 v.trip_generator,
                                 v.open_line);
  }
};

template<>
struct json_data_contract<gtopt::stab::IbrProtection>
{
  using type = json_member_list<json_number<"uid", Uid>,
                                json_string<"name", Name>,
                                json_number<"generator", Uid>,
                                json_number_null<"bus", OptUid>,
                                json_string_null<"forming", OptName>,
                                json_array_null<"uv_t", Array<Real>, Real>,
                                json_array_null<"uv_v", Array<Real>, Real>,
                                json_array_null<"ov_t", Array<Real>, Real>,
                                json_array_null<"ov_v", Array<Real>, Real>,
                                json_array_null<"uf_t", Array<Real>, Real>,
                                json_array_null<"uf_hz", Array<Real>, Real>,
                                json_array_null<"of_t", Array<Real>, Real>,
                                json_array_null<"of_hz", Array<Real>, Real>,
                                json_number_null<"rocof_hz_s", OptReal>,
                                json_number_null<"rocof_delay", OptReal>,
                                json_number_null<"phase_jump_deg", OptReal>,
                                json_number_null<"phase_jump_tf", OptReal>,
                                json_number_null<"phase_jump_vmin", OptReal>,
                                json_number_null<"breaker_time", OptReal>>;

  constexpr static auto to_json_data(gtopt::stab::IbrProtection const& v)
  {
    return std::forward_as_tuple(v.uid,
                                 v.name,
                                 v.generator,
                                 v.bus,
                                 v.forming,
                                 v.uv_t,
                                 v.uv_v,
                                 v.ov_t,
                                 v.ov_v,
                                 v.uf_t,
                                 v.uf_hz,
                                 v.of_t,
                                 v.of_hz,
                                 v.rocof_hz_s,
                                 v.rocof_delay,
                                 v.phase_jump_deg,
                                 v.phase_jump_tf,
                                 v.phase_jump_vmin,
                                 v.breaker_time);
  }
};

template<>
struct json_data_contract<gtopt::stab::GeneratorProtection>
{
  using type = json_member_list<json_number<"uid", Uid>,
                                json_string<"name", Name>,
                                json_number<"generator", Uid>,
                                json_number_null<"over_speed_hz", OptReal>,
                                json_number_null<"under_speed_hz", OptReal>,
                                json_number_null<"f_dropout_hz", OptReal>,
                                json_number_null<"pole_slip_deg", OptReal>,
                                json_number_null<"efd_max", OptReal>,
                                json_number_null<"efd_min", OptReal>,
                                json_number_null<"delay", OptReal>,
                                json_number_null<"breaker_time", OptReal>>;

  constexpr static auto to_json_data(gtopt::stab::GeneratorProtection const& v)
  {
    return std::forward_as_tuple(v.uid,
                                 v.name,
                                 v.generator,
                                 v.over_speed_hz,
                                 v.under_speed_hz,
                                 v.f_dropout_hz,
                                 v.pole_slip_deg,
                                 v.efd_max,
                                 v.efd_min,
                                 v.delay,
                                 v.breaker_time);
  }
};

template<>
struct json_data_contract<gtopt::stab::Edac>
{
  using type = json_member_list<json_number<"uid", Uid>,
                                json_string<"name", Name>,
                                json_string_null<"scheme", OptName>,
                                json_number<"stage", Int>,
                                json_number_null<"demand", OptUid>,
                                json_number_null<"bus", OptUid>,
                                json_number_null<"meter_bus", OptUid>,
                                json_number_null<"f_hz", OptReal>,
                                json_number_null<"f_dropout_hz", OptReal>,
                                json_number_null<"rocof_hz_s", OptReal>,
                                json_number_null<"rocof_dropout_hz_s", OptReal>,
                                json_number_null<"delay", OptReal>,
                                json_number_null<"breaker_time", OptReal>,
                                json_number<"shed_fraction", Real>>;

  constexpr static auto to_json_data(gtopt::stab::Edac const& v)
  {
    return std::forward_as_tuple(v.uid,
                                 v.name,
                                 v.scheme,
                                 v.stage,
                                 v.demand,
                                 v.bus,
                                 v.meter_bus,
                                 v.f_hz,
                                 v.f_dropout_hz,
                                 v.rocof_hz_s,
                                 v.rocof_dropout_hz_s,
                                 v.delay,
                                 v.breaker_time,
                                 v.shed_fraction);
  }
};

template<>
struct json_data_contract<gtopt::stab::Edag>
{
  using type = json_member_list<json_number<"uid", Uid>,
                                json_string<"name", Name>,
                                json_string_null<"mode", OptName>,
                                json_string<"trigger", Name>,
                                json_number_null<"bus", OptUid>,
                                json_number_null<"f_hz", OptReal>,
                                json_number_null<"f_dropout_hz", OptReal>,
                                json_string_null<"f_mode", OptName>,
                                json_number_null<"rocof_hz_s", OptReal>,
                                json_number_null<"rocof_dropout_hz_s", OptReal>,
                                json_number_null<"line", OptUid>,
                                json_number_null<"p_mw", OptReal>,
                                json_number_null<"delay", OptReal>,
                                json_number_null<"breaker_time", OptReal>,
                                json_array_null<"generators", Array<Uid>, Uid>,
                                json_number_null<"fraction", OptReal>>;

  constexpr static auto to_json_data(gtopt::stab::Edag const& v)
  {
    return std::forward_as_tuple(v.uid,
                                 v.name,
                                 v.mode,
                                 v.trigger,
                                 v.bus,
                                 v.f_hz,
                                 v.f_dropout_hz,
                                 v.f_mode,
                                 v.rocof_hz_s,
                                 v.rocof_dropout_hz_s,
                                 v.line,
                                 v.p_mw,
                                 v.delay,
                                 v.breaker_time,
                                 v.generators,
                                 v.fraction);
  }
};

template<>
struct json_data_contract<gtopt::stab::DistanceRelay>
{
  using type = json_member_list<json_number<"uid", Uid>,
                                json_string<"name", Name>,
                                json_number<"line", Uid>,
                                json_number_null<"bus", OptUid>,
                                json_number_null<"zone", OptInt>,
                                json_string_null<"shape", OptName>,
                                json_string_null<"direction", OptName>,
                                json_string_null<"unit", OptName>,
                                json_number_null<"reach", OptReal>,
                                json_number_null<"offset", OptReal>,
                                json_number_null<"angle_deg", OptReal>,
                                json_number_null<"x_reach", OptReal>,
                                json_number_null<"r_reach", OptReal>,
                                json_number_null<"r_reach_left", OptReal>,
                                json_number_null<"dir_deg", OptReal>,
                                json_number_null<"power_swing", OptUid>,
                                json_number_null<"delay", OptReal>,
                                json_number_null<"breaker_time", OptReal>,
                                json_array_null<"open_line", Array<Uid>, Uid>,
                                json_bool_null<"monitor", OptBool>>;

  constexpr static auto to_json_data(gtopt::stab::DistanceRelay const& v)
  {
    return std::forward_as_tuple(v.uid,
                                 v.name,
                                 v.line,
                                 v.bus,
                                 v.zone,
                                 v.shape,
                                 v.direction,
                                 v.unit,
                                 v.reach,
                                 v.offset,
                                 v.angle_deg,
                                 v.x_reach,
                                 v.r_reach,
                                 v.r_reach_left,
                                 v.dir_deg,
                                 v.power_swing,
                                 v.delay,
                                 v.breaker_time,
                                 v.open_line,
                                 v.monitor);
  }
};

template<>
struct json_data_contract<gtopt::stab::PowerSwingRelay>
{
  using type = json_member_list<json_number<"uid", Uid>,
                                json_string<"name", Name>,
                                json_number<"line", Uid>,
                                json_number_null<"bus", OptUid>,
                                json_string_null<"unit", OptName>,
                                json_string_null<"shape", OptName>,
                                json_number<"r_outer", Real>,
                                json_number<"r_inner", Real>,
                                json_number_null<"x_outer", OptReal>,
                                json_number_null<"x_inner", OptReal>,
                                json_number_null<"x_outer_bottom", OptReal>,
                                json_number_null<"x_inner_bottom", OptReal>,
                                json_number_null<"offset_outer", OptReal>,
                                json_number_null<"offset_inner", OptReal>,
                                json_number_null<"angle_deg", OptReal>,
                                json_number_null<"t_psb", OptReal>,
                                json_number_null<"t_unblock", OptReal>,
                                json_bool_null<"block", OptBool>,
                                json_string_null<"oos_trip", OptName>,
                                json_number_null<"delay", OptReal>,
                                json_number_null<"breaker_time", OptReal>,
                                json_array_null<"open_line", Array<Uid>, Uid>,
                                json_bool_null<"monitor", OptBool>>;

  constexpr static auto to_json_data(gtopt::stab::PowerSwingRelay const& v)
  {
    return std::forward_as_tuple(v.uid,
                                 v.name,
                                 v.line,
                                 v.bus,
                                 v.unit,
                                 v.shape,
                                 v.r_outer,
                                 v.r_inner,
                                 v.x_outer,
                                 v.x_inner,
                                 v.x_outer_bottom,
                                 v.x_inner_bottom,
                                 v.offset_outer,
                                 v.offset_inner,
                                 v.angle_deg,
                                 v.t_psb,
                                 v.t_unblock,
                                 v.block,
                                 v.oos_trip,
                                 v.delay,
                                 v.breaker_time,
                                 v.open_line,
                                 v.monitor);
  }
};

template<>
struct json_data_contract<gtopt::stab::Teleprotection>
{
  using type = json_member_list<json_number<"uid", Uid>,
                                json_string<"name", Name>,
                                json_string<"scheme", Name>,
                                json_number<"local_zone", Uid>,
                                json_number<"remote_zone", Uid>,
                                json_number_null<"channel_time", OptReal>,
                                json_number_null<"delay", OptReal>,
                                json_number_null<"breaker_time", OptReal>,
                                json_array_null<"open_line", Array<Uid>, Uid>,
                                json_bool_null<"monitor", OptBool>>;

  constexpr static auto to_json_data(gtopt::stab::Teleprotection const& v)
  {
    return std::forward_as_tuple(v.uid,
                                 v.name,
                                 v.scheme,
                                 v.local_zone,
                                 v.remote_zone,
                                 v.channel_time,
                                 v.delay,
                                 v.breaker_time,
                                 v.open_line,
                                 v.monitor);
  }
};

template<>
struct json_data_contract<gtopt::stab::SpecialProtection>
{
  using type = json_member_list<json_number<"uid", Uid>,
                                json_string<"name", Name>,
                                json_string_null<"arm_mode", OptName>,
                                json_number_null<"delay", OptReal>,
                                json_number_null<"channel_time", OptReal>,
                                json_number_null<"breaker_time", OptReal>,
                                json_bool_null<"one_shot", OptBool>,
                                json_bool_null<"monitor", OptBool>>;

  constexpr static auto to_json_data(gtopt::stab::SpecialProtection const& v)
  {
    return std::forward_as_tuple(v.uid,
                                 v.name,
                                 v.arm_mode,
                                 v.delay,
                                 v.channel_time,
                                 v.breaker_time,
                                 v.one_shot,
                                 v.monitor);
  }
};

template<>
struct json_data_contract<gtopt::stab::SchemeCondition>
{
  using type = json_member_list<json_number<"uid", Uid>,
                                json_string<"name", Name>,
                                json_number<"scheme", Uid>,
                                json_string_null<"role", OptName>,
                                json_number_null<"group", OptInt>,
                                json_string<"kind", Name>,
                                json_number_null<"bus", OptUid>,
                                json_number_null<"bus_b", OptUid>,
                                json_number_null<"line", OptUid>,
                                json_string_null<"mode", OptName>,
                                json_number_null<"value", OptReal>,
                                json_number_null<"dropout", OptReal>,
                                json_bool_null<"signed_flow", OptBool>>;

  constexpr static auto to_json_data(gtopt::stab::SchemeCondition const& v)
  {
    return std::forward_as_tuple(v.uid,
                                 v.name,
                                 v.scheme,
                                 v.role,
                                 v.group,
                                 v.kind,
                                 v.bus,
                                 v.bus_b,
                                 v.line,
                                 v.mode,
                                 v.value,
                                 v.dropout,
                                 v.signed_flow);
  }
};

template<>
struct json_data_contract<gtopt::stab::SchemeAction>
{
  using type = json_member_list<json_number<"uid", Uid>,
                                json_string<"name", Name>,
                                json_number<"scheme", Uid>,
                                json_string<"kind", Name>,
                                json_array_null<"elements", Array<Uid>, Uid>,
                                json_number_null<"fraction", OptReal>,
                                json_number_null<"delay", OptReal>>;

  constexpr static auto to_json_data(gtopt::stab::SchemeAction const& v)
  {
    return std::forward_as_tuple(
        v.uid, v.name, v.scheme, v.kind, v.elements, v.fraction, v.delay);
  }
};

template<>
struct json_data_contract<gtopt::stab::ProtectionOverride>
{
  using type = json_member_list<json_number<"uid", Uid>,
                                json_string<"array", Name>,
                                json_number<"record", Uid>,
                                json_string<"field", Name>,
                                json_number<"value", Real>,
                                json_string_null<"reason", OptName>>;

  constexpr static auto to_json_data(gtopt::stab::ProtectionOverride const& v)
  {
    return std::forward_as_tuple(
        v.uid, v.array, v.record, v.field, v.value, v.reason);
  }
};

template<>
struct json_data_contract<gtopt::stab::ProtectionLibrary>
{
  using type = json_member_list<
      json_number_null<"version", OptInt>,
      json_array_null<"frequency_meter_array",
                      gtopt::Array<gtopt::stab::FrequencyMeter>,
                      gtopt::stab::FrequencyMeter>,
      json_array_null<"frequency_relay_array",
                      gtopt::Array<gtopt::stab::FrequencyRelay>,
                      gtopt::stab::FrequencyRelay>,
      json_array_null<"voltage_relay_array",
                      gtopt::Array<gtopt::stab::VoltageRelay>,
                      gtopt::stab::VoltageRelay>,
      json_array_null<"generator_protection_array",
                      gtopt::Array<gtopt::stab::GeneratorProtection>,
                      gtopt::stab::GeneratorProtection>,
      json_array_null<"ibr_protection_array",
                      gtopt::Array<gtopt::stab::IbrProtection>,
                      gtopt::stab::IbrProtection>,
      json_array_null<"edac_array",
                      gtopt::Array<gtopt::stab::Edac>,
                      gtopt::stab::Edac>,
      json_array_null<"edag_array",
                      gtopt::Array<gtopt::stab::Edag>,
                      gtopt::stab::Edag>,
      json_array_null<"distance_relay_array",
                      gtopt::Array<gtopt::stab::DistanceRelay>,
                      gtopt::stab::DistanceRelay>,
      json_array_null<"power_swing_array",
                      gtopt::Array<gtopt::stab::PowerSwingRelay>,
                      gtopt::stab::PowerSwingRelay>,
      json_array_null<"teleprotection_array",
                      gtopt::Array<gtopt::stab::Teleprotection>,
                      gtopt::stab::Teleprotection>,
      json_array_null<"special_protection_array",
                      gtopt::Array<gtopt::stab::SpecialProtection>,
                      gtopt::stab::SpecialProtection>,
      json_array_null<"scheme_condition_array",
                      gtopt::Array<gtopt::stab::SchemeCondition>,
                      gtopt::stab::SchemeCondition>,
      json_array_null<"scheme_action_array",
                      gtopt::Array<gtopt::stab::SchemeAction>,
                      gtopt::stab::SchemeAction>>;

  constexpr static auto to_json_data(gtopt::stab::ProtectionLibrary const& v)
  {
    return std::forward_as_tuple(v.version,
                                 v.frequency_meter_array,
                                 v.frequency_relay_array,
                                 v.voltage_relay_array,
                                 v.generator_protection_array,
                                 v.ibr_protection_array,
                                 v.edac_array,
                                 v.edag_array,
                                 v.distance_relay_array,
                                 v.power_swing_array,
                                 v.teleprotection_array,
                                 v.special_protection_array,
                                 v.scheme_condition_array,
                                 v.scheme_action_array);
  }
};

}  // namespace daw::json
