// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      json_oracle.hpp
 * @brief     daw-json-link contracts of the oracle request and verdict
 * @date      2026-12-13
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * The request document is self-identifying (`format`) and embeds the
 * network case and the dynamic system contracts verbatim, so an oracle
 * input is a network case + a dyn.json side-car + the models.json file
 * reference + the contingency + the horizon in one JSON.  Only the
 * demands differ: they carry the optional `zip` shares of the gtopt
 * contract.  The verdict renders with daw's pretty serializer
 * (oracle_verdict_to_json).
 */

#pragma once

#include <optional>
#include <ranges>
#include <string>
#include <tuple>
#include <vector>

#include <daw/json/daw_json_link.h>

#include <gtopt_stability/json/json_dynamic.hpp>
#include <gtopt_stability/json/json_network.hpp>
#include <gtopt_stability/oracle.hpp>

namespace gtopt::stab
{

/// The `zip` of one demand: shares of constant impedance / current /
/// power of its load-flow P and Q (each triple sums to 1).
struct ZipShares
{
  OptReal pz {}, pi {}, pp {};
  OptReal qz {}, qi {}, qp {};
};

/// A demand of the oracle system: the side-car demand fields + `zip`.
struct OracleDemand
{
  Uid uid {unknown_uid};
  Name name {};
  Uid bus {unknown_uid};
  Real p {0.0};  ///< [MW] consumed
  Real q {0.0};  ///< [MVAr] consumed
  std::optional<ZipShares> zip {};  ///< unset: constant power
};

/// The `system` member: a network case; the demands are the oracle's.
struct OracleNetwork
{
  CaseOptions options {};
  Array<StabBus> bus_array {};
  Array<StabLine> line_array {};
  Array<StabGenerator> generator_array {};
  Array<OracleDemand> demand_array {};
};

/// The `options` member: everything is optional (the request's defaults
/// win; `record_trajectories` adds the sampled trajectory to the
/// verdict, `output_dt` its sampling interval).
struct OracleFileOptions
{
  OptName solver {};
  OptReal rtol {}, atol {};
  std::optional<bool> record_trajectories {};
  OptReal output_dt {};
  OptReal angle_spread_rad {}, nadir_hz {}, rocof_hz_s {}, rocof_window_s {},
      voltage_pu {}, voltage_recovery_s {};
  OptBool early_stop {};
};

/// The oracle request document (`gtopt-stab-oracle/1`).
struct OracleRequestFile
{
  std::string format {};  ///< "gtopt-stab-oracle/1"
  std::optional<std::string> models_file {};  ///< a models.json (when the
                                              ///< instances need one)
  OracleNetwork system {};
  DynamicSystem dynamics {};  ///< machines, load models, dyn options
  std::vector<ModelInstance> model_instance_array {};
  std::vector<Event> contingency {};  ///< element uids, like the side-car
  std::optional<double> horizon_t {};  ///< [s] (default 10)
  OracleFileOptions options {};
};

/// One metric of the verdict (a signed margin per criterion).
struct MetricOut
{
  Name name {};  ///< angle_spread | nadir | rocof | voltage
  Name verdict {};  ///< pass | fail | not_evaluated
  Name unit {};  ///< rad | Hz | Hz/s | p.u.
  /// The signed margin (>= 0 met, < 0 violated); null when the run did
  /// not measure the criterion (`verdict` = not_evaluated).
  std::optional<double> margin {};
  double criterion {0.0};  ///< the threshold it is measured against
  std::vector<Uid> where {};  ///< the uids that set it (empty: none seen)
  double t {0.0};  ///< [s] when it is reached
};

/// The cost of the evaluation.
struct StatsOut
{
  long steps {0};
  long newton_iters {0};
  long factorizations {0};
  long mode_events {0};
  double t_final {0.0};  ///< [s]
  int stopped_early {0};  ///< the run ended by the early stop
};

/// The verdict document (`gtopt-stab-oracle-result/1`).
struct OracleVerdictOut
{
  Name format {"gtopt-stab-oracle-result/1"};
  bool stable {false};
  std::vector<MetricOut> metrics {};
  double shed_mw {0.0};
  double tripped_mw {0.0};
  StatsOut stats {};
  std::optional<Trajectory> trajectories {};  ///< only when requested
};

}  // namespace gtopt::stab

namespace daw::json
{

using gtopt::stab::MetricOut;
using gtopt::stab::OracleDemand;
using gtopt::stab::OracleFileOptions;
using gtopt::stab::OracleNetwork;
using gtopt::stab::OracleRequestFile;
using gtopt::stab::OracleVerdictOut;
using gtopt::stab::StatsOut;
using gtopt::stab::ZipShares;

template<>
struct json_data_contract<ZipShares>
{
  using type = json_member_list<json_number_null<"pz", gtopt::OptReal>,
                                json_number_null<"pi", gtopt::OptReal>,
                                json_number_null<"pp", gtopt::OptReal>,
                                json_number_null<"qz", gtopt::OptReal>,
                                json_number_null<"qi", gtopt::OptReal>,
                                json_number_null<"qp", gtopt::OptReal>>;

  constexpr static auto to_json_data(gtopt::stab::ZipShares const& v)
  {
    return std::forward_as_tuple(v.pz, v.pi, v.pp, v.qz, v.qi, v.qp);
  }
};

template<>
struct json_data_contract<OracleDemand>
{
  using type = json_member_list<json_number<"uid", gtopt::Uid>,
                                json_string<"name", gtopt::Name>,
                                json_number<"bus", gtopt::Uid>,
                                json_number<"p", gtopt::Real>,
                                json_number<"q", gtopt::Real>,
                                json_class_null<"zip",
                                                std::optional<ZipShares>>>;

  constexpr static auto to_json_data(gtopt::stab::OracleDemand const& v)
  {
    return std::forward_as_tuple(v.uid, v.name, v.bus, v.p, v.q, v.zip);
  }
};

template<>
struct json_data_contract<OracleNetwork>
{
  using type = json_member_list<
      json_class_null<"options", gtopt::stab::CaseOptions>,
      json_array_null<"bus_array", std::vector<gtopt::stab::StabBus>>,
      json_array_null<"line_array", std::vector<gtopt::stab::StabLine>>,
      json_array_null<"generator_array",
                      std::vector<gtopt::stab::StabGenerator>>,
      json_array_null<"demand_array", std::vector<OracleDemand>>>;

  constexpr static auto to_json_data(gtopt::stab::OracleNetwork const& v)
  {
    return std::forward_as_tuple(v.options,
                                 v.bus_array,
                                 v.line_array,
                                 v.generator_array,
                                 v.demand_array);
  }
};

template<>
struct json_data_contract<gtopt::stab::ModelInstance>
{
  using type =
      json_member_list<json_number<"uid", gtopt::Uid>,
                       json_string<"name", gtopt::Name>,
                       json_number<"generator", gtopt::Uid>,
                       json_string<"model", gtopt::Name>,
                       json_string_null<"role", gtopt::OptName>,
                       json_key_value_null<"params",
                                           std::map<gtopt::Name, gtopt::Real>,
                                           gtopt::Real>>;

  constexpr static auto to_json_data(gtopt::stab::ModelInstance const& v)
  {
    return std::forward_as_tuple(
        v.uid, v.name, v.generator, v.model, v.role, v.params);
  }
};

template<>
struct json_data_contract<OracleFileOptions>
{
  using type = json_member_list<
      json_string_null<"solver", gtopt::OptName>,
      json_number_null<"rtol", gtopt::OptReal>,
      json_number_null<"atol", gtopt::OptReal>,
      json_bool_null<"record_trajectories", std::optional<bool>>,
      json_number_null<"output_dt", gtopt::OptReal>,
      json_number_null<"angle_spread_rad", gtopt::OptReal>,
      json_number_null<"nadir_hz", gtopt::OptReal>,
      json_number_null<"rocof_hz_s", gtopt::OptReal>,
      json_number_null<"rocof_window_s", gtopt::OptReal>,
      json_number_null<"voltage_pu", gtopt::OptReal>,
      json_number_null<"voltage_recovery_s", gtopt::OptReal>,
      json_bool_null<"early_stop", gtopt::OptBool>>;

  constexpr static auto to_json_data(gtopt::stab::OracleFileOptions const& v)
  {
    return std::forward_as_tuple(v.solver,
                                 v.rtol,
                                 v.atol,
                                 v.record_trajectories,
                                 v.output_dt,
                                 v.angle_spread_rad,
                                 v.nadir_hz,
                                 v.rocof_hz_s,
                                 v.rocof_window_s,
                                 v.voltage_pu,
                                 v.voltage_recovery_s,
                                 v.early_stop);
  }
};

template<>
struct json_data_contract<OracleRequestFile>
{
  using type = json_member_list<
      json_string<"format", std::string>,
      json_string_null<"models_file", std::optional<std::string>>,
      json_class<"system", OracleNetwork>,
      json_class_null<"dynamics", gtopt::stab::DynamicSystem>,
      json_array_null<"model_instance_array",
                      std::vector<gtopt::stab::ModelInstance>>,
      json_array_null<"contingency", std::vector<gtopt::stab::Event>>,
      json_number_null<"horizon_t", std::optional<double>>,
      json_class_null<"options", OracleFileOptions>>;

  constexpr static auto to_json_data(gtopt::stab::OracleRequestFile const& v)
  {
    return std::forward_as_tuple(v.format,
                                 v.models_file,
                                 v.system,
                                 v.dynamics,
                                 v.model_instance_array,
                                 v.contingency,
                                 v.horizon_t,
                                 v.options);
  }
};

template<>
struct json_data_contract<MetricOut>
{
  using type =
      json_member_list<json_string<"name", gtopt::Name>,
                       json_string<"verdict", gtopt::Name>,
                       json_string<"unit", gtopt::Name>,
                       json_number_null<"margin", std::optional<double>>,
                       json_number<"criterion", double>,
                       json_link<"where", std::vector<gtopt::Uid>>,
                       json_number<"t", double>>;

  constexpr static auto to_json_data(gtopt::stab::MetricOut const& v)
  {
    return std::forward_as_tuple(
        v.name, v.verdict, v.unit, v.margin, v.criterion, v.where, v.t);
  }
};

template<>
struct json_data_contract<StatsOut>
{
  using type = json_member_list<json_number<"steps", long>,
                                json_number<"newton_iters", long>,
                                json_number<"factorizations", long>,
                                json_number<"mode_events", long>,
                                json_number<"t_final", double>,
                                json_number<"stopped_early", int>>;

  constexpr static auto to_json_data(gtopt::stab::StatsOut const& v)
  {
    return std::forward_as_tuple(v.steps,
                                 v.newton_iters,
                                 v.factorizations,
                                 v.mode_events,
                                 v.t_final,
                                 v.stopped_early);
  }
};

template<>
struct json_data_contract<gtopt::stab::Trajectory>
{
  using type =
      json_member_list<json_link<"names", std::vector<std::string>>,
                       json_link<"t", std::vector<double>>,
                       json_link<"z", std::vector<std::vector<double>>>>;

  static auto to_json_data(gtopt::stab::Trajectory const& v)
  {
    return std::tuple<const std::vector<std::string>&,
                      const std::vector<double>&,
                      std::vector<std::vector<double>>> {
        v.names,
        v.t,
        v.z | std::ranges::to<std::vector<std::vector<double>>>(),
    };
  }
};

template<>
struct json_data_contract<OracleVerdictOut>
{
  using type = json_member_list<
      json_string<"format", gtopt::Name>,
      json_bool<"stable", bool>,
      json_link<"metrics", std::vector<MetricOut>>,
      json_number<"shed_mw", double>,
      json_number<"tripped_mw", double>,
      json_class<"stats", StatsOut>,
      json_class_null<"trajectories", std::optional<gtopt::stab::Trajectory>>>;

  constexpr static auto to_json_data(gtopt::stab::OracleVerdictOut const& v)
  {
    return std::forward_as_tuple(v.format,
                                 v.stable,
                                 v.metrics,
                                 v.shed_mw,
                                 v.tripped_mw,
                                 v.stats,
                                 v.trajectories);
  }
};

}  // namespace daw::json
