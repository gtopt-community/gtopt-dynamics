// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      json_run_output.hpp
 * @brief     daw_json_link contracts of the run summary
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 */

#pragma once

#include <daw/json/daw_json_link.h>
#include <gtopt/json/json_basic_types.hpp>
#include <gtopt_stability/run_output.hpp>

namespace daw::json
{
template<>
struct json_data_contract<gtopt::stab::BusPointOut>
{
  using type = json_member_list<json_number<"uid", Uid>,
                                json_string<"name", Name>,
                                json_string<"type", Name>,
                                json_number<"vm", Real>,
                                json_number<"va_deg", Real>>;

  constexpr static auto to_json_data(gtopt::stab::BusPointOut const& v)
  {
    return std::forward_as_tuple(v.uid, v.name, v.type, v.vm, v.va_deg);
  }
};

template<>
struct json_data_contract<gtopt::stab::GeneratorPointOut>
{
  using type = json_member_list<json_number<"uid", Uid>,
                                json_string<"name", Name>,
                                json_number<"bus", Uid>,
                                json_number<"p_mw", Real>,
                                json_number<"q_mvar", Real>>;

  constexpr static auto to_json_data(gtopt::stab::GeneratorPointOut const& v)
  {
    return std::forward_as_tuple(v.uid, v.name, v.bus, v.p_mw, v.q_mvar);
  }
};

template<>
struct json_data_contract<gtopt::stab::RunPhases>
{
  using type = json_member_list<json_number<"load_s", Real>,
                                json_number<"build_s", Real>,
                                json_number<"integrate_s", Real>,
                                json_number<"write_s", Real>>;

  constexpr static auto to_json_data(gtopt::stab::RunPhases const& v)
  {
    return std::forward_as_tuple(v.load_s, v.build_s, v.integrate_s, v.write_s);
  }
};

template<>
struct json_data_contract<gtopt::stab::RootEventOut>
{
  using type = json_member_list<json_string<"device", Name>,
                                json_string<"model", Name>,
                                json_number<"root", gtopt::Int>,
                                json_number<"count", gtopt::Int>,
                                json_number<"duplicates", gtopt::Int>>;

  constexpr static auto to_json_data(gtopt::stab::RootEventOut const& v)
  {
    return std::forward_as_tuple(
        v.device, v.model, v.root, v.count, v.duplicates);
  }
};

template<>
struct json_data_contract<gtopt::stab::LimitViolationOut>
{
  using type = json_member_list<json_string<"device", Name>,
                                json_string<"model", Name>,
                                json_number<"count", gtopt::Int>,
                                json_number<"max_overshoot", Real>>;

  constexpr static auto to_json_data(gtopt::stab::LimitViolationOut const& v)
  {
    return std::forward_as_tuple(v.device, v.model, v.count, v.max_overshoot);
  }
};

template<>
struct json_data_contract<gtopt::stab::RunOutput>
{
  using type = json_member_list<
      json_string<"solver", Name>,
      json_string<"linear_backend", Name>,
      json_number<"t_end", Real>,
      json_number<"wall_seconds", Real>,
      json_number<"init_residual", Real>,
      json_number<"unknowns", gtopt::Int>,
      json_number<"load_flow_iterations", gtopt::Int>,
      json_number<"load_flow_mismatch", Real>,
      json_number<"load_flow_tolerance", Real>,
      json_string<"load_flow_start", Name>,
      json_number<"load_flow_dv_operating_point", Real>,
      json_number<"steps", gtopt::Int>,
      json_number<"rejected_error", gtopt::Int>,
      json_number<"rejected_newton", gtopt::Int>,
      json_number<"newton_iters", gtopt::Int>,
      json_number<"jac_evals", gtopt::Int>,
      json_number<"factorizations", gtopt::Int>,
      json_number<"roots", gtopt::Int>,
      json_number<"scheduled_events", gtopt::Int>,
      json_number<"mode_events", gtopt::Int>,
      json_number<"reinits", gtopt::Int>,
      json_number<"root_duplicates", gtopt::Int>,
      json_array<"buses", gtopt::stab::BusPointOut>,
      json_array<"generators", gtopt::stab::GeneratorPointOut>,
      json_array<"root_events", gtopt::stab::RootEventOut>,
      json_array<"limit_violations", gtopt::stab::LimitViolationOut>,
      json_class_null<"phases", std::optional<gtopt::stab::RunPhases>>>;

  constexpr static auto to_json_data(gtopt::stab::RunOutput const& v)
  {
    return std::forward_as_tuple(v.solver,
                                 v.linear_backend,
                                 v.t_end,
                                 v.wall_seconds,
                                 v.init_residual,
                                 v.unknowns,
                                 v.load_flow_iterations,
                                 v.load_flow_mismatch,
                                 v.load_flow_tolerance,
                                 v.load_flow_start,
                                 v.load_flow_dv_operating_point,
                                 v.steps,
                                 v.rejected_error,
                                 v.rejected_newton,
                                 v.newton_iters,
                                 v.jac_evals,
                                 v.factorizations,
                                 v.roots,
                                 v.scheduled_events,
                                 v.mode_events,
                                 v.reinits,
                                 v.root_duplicates,
                                 v.buses,
                                 v.generators,
                                 v.root_events,
                                 v.limit_violations,
                                 v.phases);
  }
};

}  // namespace daw::json
