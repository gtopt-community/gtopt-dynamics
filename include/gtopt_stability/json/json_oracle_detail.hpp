// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      json_oracle_detail.hpp
 * @brief     daw_json_link contracts of the oracle's insecurity detail
 * @date      2026-12-09
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * The JSON object `insecure_detail` writes into the C ABI's `solve` err
 * buffer on an insecure GTOPT_ORACLE_OK (docs/stability-env.md §6; a
 * stable result writes "", no object): one of
 *  - a voltage collapse, `OracleDetailCollapse`;
 *  - another cause, `OracleDetailMargin` (the margin it names);
 *  - `{"cause": ...}` alone, `OracleDetailCause`, when the full object
 *    does not fit the caller's buffer.
 * A host parses it with these same contracts.
 */

#pragma once

#include <string>

#include <daw/json/daw_json_link.h>
#include <gtopt/basic_types.hpp>

namespace gtopt::stab
{

/// The cause alone (the full object did not fit the buffer).
struct OracleDetailCause
{
  std::string cause {};
};

/// cause = "voltage_collapse", "ibr_terminal_zero" or "islanded_bus"
/// (`CollapseInfo`); `device`: the converter of ibr_terminal_zero, else
/// "".
struct OracleDetailCollapse
{
  std::string cause {};
  int contingency {-1};
  double t {0.0};  ///< [s]
  Uid bus {unknown_uid};
  double vm {0.0};  ///< [p.u.]
  Uid vmin_bus {unknown_uid};
  double vmin {0.0};  ///< [p.u.]
  int collapses {0};
  std::string device {};
};

/// Any other cause: the margin it names (`Margin`).
struct OracleDetailMargin
{
  std::string cause {};
  int contingency {-1};
  double margin {0.0};  ///< in the criterion's unit
  double t {0.0};  ///< [s]
  Uid uid_a {unknown_uid};
  Uid uid_b {unknown_uid};
};

/// cause = "not_evaluated": a criterion the run did not measure
/// (`NotEvaluated`).
struct OracleDetailNotEvaluated
{
  std::string cause {};
  int contingency {-1};
  std::string criterion {};
};

}  // namespace gtopt::stab

namespace daw::json
{

template<>
struct json_data_contract<gtopt::stab::OracleDetailCause>
{
  using type = json_member_list<json_string<"cause", std::string>>;

  static auto to_json_data(gtopt::stab::OracleDetailCause const& v)
  {
    return std::forward_as_tuple(v.cause);
  }
};

template<>
struct json_data_contract<gtopt::stab::OracleDetailCollapse>
{
  using type = json_member_list<json_string<"cause", std::string>,
                                json_number<"contingency", int>,
                                json_number<"t", double>,
                                json_number<"bus", gtopt::Uid>,
                                json_number<"vm", double>,
                                json_number<"vmin_bus", gtopt::Uid>,
                                json_number<"vmin", double>,
                                json_number<"collapses", int>,
                                json_string<"device", std::string>>;

  static auto to_json_data(gtopt::stab::OracleDetailCollapse const& v)
  {
    return std::forward_as_tuple(v.cause,
                                 v.contingency,
                                 v.t,
                                 v.bus,
                                 v.vm,
                                 v.vmin_bus,
                                 v.vmin,
                                 v.collapses,
                                 v.device);
  }
};

template<>
struct json_data_contract<gtopt::stab::OracleDetailMargin>
{
  using type = json_member_list<json_string<"cause", std::string>,
                                json_number<"contingency", int>,
                                json_number<"margin", double>,
                                json_number<"t", double>,
                                json_number<"uid_a", gtopt::Uid>,
                                json_number<"uid_b", gtopt::Uid>>;

  static auto to_json_data(gtopt::stab::OracleDetailMargin const& v)
  {
    return std::forward_as_tuple(
        v.cause, v.contingency, v.margin, v.t, v.uid_a, v.uid_b);
  }
};

template<>
struct json_data_contract<gtopt::stab::OracleDetailNotEvaluated>
{
  using type = json_member_list<json_string<"cause", std::string>,
                                json_number<"contingency", int>,
                                json_string<"criterion", std::string>>;

  static auto to_json_data(gtopt::stab::OracleDetailNotEvaluated const& v)
  {
    return std::forward_as_tuple(v.cause, v.contingency, v.criterion);
  }
};

}  // namespace daw::json
