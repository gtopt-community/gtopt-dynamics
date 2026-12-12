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
struct json_data_contract<gtopt::stab::GeneratorProtection>
{
  using type = json_member_list<json_number<"uid", Uid>,
                                json_string<"name", Name>,
                                json_number<"generator", Uid>,
                                json_number_null<"over_speed_hz", OptReal>,
                                json_number_null<"under_speed_hz", OptReal>,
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
                                 v.line,
                                 v.p_mw,
                                 v.delay,
                                 v.breaker_time,
                                 v.generators,
                                 v.fraction);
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
      json_array_null<"edac_array",
                      gtopt::Array<gtopt::stab::Edac>,
                      gtopt::stab::Edac>,
      json_array_null<"edag_array",
                      gtopt::Array<gtopt::stab::Edag>,
                      gtopt::stab::Edag>>;

  constexpr static auto to_json_data(gtopt::stab::ProtectionLibrary const& v)
  {
    return std::forward_as_tuple(v.version,
                                 v.frequency_meter_array,
                                 v.frequency_relay_array,
                                 v.voltage_relay_array,
                                 v.generator_protection_array,
                                 v.edac_array,
                                 v.edag_array);
  }
};

}  // namespace daw::json
