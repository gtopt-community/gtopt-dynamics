// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      short_circuit_io.cpp
 * @brief     Short-circuit side-car reader and report writer
 * @date      2026-12-08
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 */

#include <cmath>
#include <format>
#include <optional>
#include <string>
#include <vector>

#include <daw/json/daw_json_link.h>
#include <gtopt/compressed_text_file.hpp>
#include <gtopt/json/json_parse_policy.hpp>
#include <gtopt_stability/json/json_short_circuit.hpp>
#include <gtopt_stability/json/json_text.hpp>
#include <gtopt_stability/short_circuit.hpp>

namespace gtopt::stab
{
namespace
{

/// One result row as JSON (complex impedances split, ∞ as null).
struct ScBusOut
{
  Uid bus {unknown_uid};
  std::string name {};
  std::string fault {};
  double un_kv {0.0};
  double c {0.0};
  double ikss_ka {0.0};
  double ikss_pf_ka {0.0};
  double ike_ka {0.0};
  double ip_ka {0.0};
  double ib_ka {0.0};
  double ith_ka {0.0};
  double skss_mva {0.0};
  double kappa {0.0};
  double rx {0.0};
  OptReal r1_ohm {};
  OptReal x1_ohm {};
  OptReal r2_ohm {};
  OptReal x2_ohm {};
  OptReal r0_ohm {};
  OptReal x0_ohm {};
  Int ibr_iterations {0};
};

struct ScrPoiOut
{
  Uid bus {unknown_uid};
  std::string name {};
  double un_kv {0.0};
  double s_sc_mva {0.0};
  double p_mw {0.0};
  double scr {0.0};
  double k_mw {0.0};
  double q_shunt_mvar {0.0};
  double escr {0.0};
  double miescr {0.0};
  std::string escr_mode {};
  bool compliant {true};
  Array<Uid> machines {};
};

struct ScrGroupOut
{
  Uid uid {unknown_uid};
  std::string name {};
  double p_mw {0.0};
  double wscr {0.0};
  double cscr {0.0};
  double cs_sc_mva {0.0};
  Array<Uid> pois {};
};

struct ScReportOut
{
  std::string sc_case {};
  std::string ibr_mode {};
  double tk {0.0};
  double tmin {0.0};
  double seconds {0.0};
  Array<ScBusOut> results {};
  Array<ScrPoiOut> scr_pois {};
  Array<ScrGroupOut> scr_groups {};
  Array<std::string> warnings {};
};

OptReal finite(double v)
{
  return std::isfinite(v) ? OptReal {v} : OptReal {};
}

}  // namespace
}  // namespace gtopt::stab

namespace daw::json
{
template<>
struct json_data_contract<gtopt::stab::ScBusOut>
{
  using type = json_member_list<json_number<"bus", Uid>,
                                json_string<"name", std::string>,
                                json_string<"fault", std::string>,
                                json_number<"un_kv", double>,
                                json_number<"c", double>,
                                json_number<"ikss_ka", double>,
                                json_number<"ikss_pf_ka", double>,
                                json_number<"ike_ka", double>,
                                json_number<"ip_ka", double>,
                                json_number<"ib_ka", double>,
                                json_number<"ith_ka", double>,
                                json_number<"skss_mva", double>,
                                json_number<"kappa", double>,
                                json_number<"rx", double>,
                                json_number_null<"r1_ohm", OptReal>,
                                json_number_null<"x1_ohm", OptReal>,
                                json_number_null<"r2_ohm", OptReal>,
                                json_number_null<"x2_ohm", OptReal>,
                                json_number_null<"r0_ohm", OptReal>,
                                json_number_null<"x0_ohm", OptReal>,
                                json_number<"ibr_iterations", Int>>;

  constexpr static auto to_json_data(gtopt::stab::ScBusOut const& v)
  {
    return std::forward_as_tuple(v.bus,
                                 v.name,
                                 v.fault,
                                 v.un_kv,
                                 v.c,
                                 v.ikss_ka,
                                 v.ikss_pf_ka,
                                 v.ike_ka,
                                 v.ip_ka,
                                 v.ib_ka,
                                 v.ith_ka,
                                 v.skss_mva,
                                 v.kappa,
                                 v.rx,
                                 v.r1_ohm,
                                 v.x1_ohm,
                                 v.r2_ohm,
                                 v.x2_ohm,
                                 v.r0_ohm,
                                 v.x0_ohm,
                                 v.ibr_iterations);
  }
};

template<>
struct json_data_contract<gtopt::stab::ScrPoiOut>
{
  using type = json_member_list<json_number<"bus", Uid>,
                                json_string<"name", std::string>,
                                json_number<"un_kv", double>,
                                json_number<"s_sc_mva", double>,
                                json_number<"p_mw", double>,
                                json_number<"scr", double>,
                                json_number<"k_mw", double>,
                                json_number<"q_shunt_mvar", double>,
                                json_number<"escr", double>,
                                json_number<"miescr", double>,
                                json_string<"escr_mode", std::string>,
                                json_bool<"compliant", bool>,
                                json_array<"machines", Uid>>;

  constexpr static auto to_json_data(gtopt::stab::ScrPoiOut const& v)
  {
    return std::forward_as_tuple(v.bus,
                                 v.name,
                                 v.un_kv,
                                 v.s_sc_mva,
                                 v.p_mw,
                                 v.scr,
                                 v.k_mw,
                                 v.q_shunt_mvar,
                                 v.escr,
                                 v.miescr,
                                 v.escr_mode,
                                 v.compliant,
                                 v.machines);
  }
};

template<>
struct json_data_contract<gtopt::stab::ScrGroupOut>
{
  using type = json_member_list<json_number<"uid", Uid>,
                                json_string<"name", std::string>,
                                json_number<"p_mw", double>,
                                json_number<"wscr", double>,
                                json_number<"cscr", double>,
                                json_number<"cs_sc_mva", double>,
                                json_array<"pois", Uid>>;

  constexpr static auto to_json_data(gtopt::stab::ScrGroupOut const& v)
  {
    return std::forward_as_tuple(
        v.uid, v.name, v.p_mw, v.wscr, v.cscr, v.cs_sc_mva, v.pois);
  }
};

template<>
struct json_data_contract<gtopt::stab::ScReportOut>
{
  using type =
      json_member_list<json_string<"sc_case", std::string>,
                       json_string<"ibr_mode", std::string>,
                       json_number<"tk", double>,
                       json_number<"tmin", double>,
                       json_number<"seconds", double>,
                       json_array<"results", gtopt::stab::ScBusOut>,
                       json_array<"scr_pois", gtopt::stab::ScrPoiOut>,
                       json_array<"scr_groups", gtopt::stab::ScrGroupOut>,
                       json_array<"warnings", std::string>>;

  constexpr static auto to_json_data(gtopt::stab::ScReportOut const& v)
  {
    return std::forward_as_tuple(v.sc_case,
                                 v.ibr_mode,
                                 v.tk,
                                 v.tmin,
                                 v.seconds,
                                 v.results,
                                 v.scr_pois,
                                 v.scr_groups,
                                 v.warnings);
  }
};
}  // namespace daw::json

namespace gtopt::stab
{

std::expected<ShortCircuitData, std::string> parse_short_circuit_data(
    std::string text)
{
  if (auto ok = require_utf8(text); !ok) {
    return std::unexpected(std::move(ok.error()));
  }
  try {
    return daw::json::from_json<ShortCircuitData>(gtopt::json_document(text),
                                                  gtopt::StrictParsePolicy);
  } catch (const daw::json::json_exception& e) {
    return std::unexpected(std::format(
        "JSON: {} near '{}'",
        e.reason(),
        std::string_view {e.parse_location() != nullptr ? e.parse_location()
                                                        : ""}
            .substr(0, 40)));
  }
}

std::expected<ShortCircuitData, std::string> load_short_circuit_data(
    const std::string& path)
{
  auto text = gtopt::read_text_file(gtopt::resolve_json_file(path));
  if (!text) {
    return std::unexpected(text.error());
  }
  auto r = parse_short_circuit_data(std::move(*text));
  if (!r) {
    return std::unexpected(std::format("{}: {}", path, r.error()));
  }
  return r;
}

std::expected<ShortCircuitData, std::string> load_short_circuit_files(
    const std::vector<std::string>& paths)
{
  ShortCircuitData data;
  for (const auto& p : paths) {
    auto d = load_short_circuit_data(p);
    if (!d) {
      return std::unexpected(d.error());
    }
    const auto append = [](auto& to, auto& from)
    { to.insert(to.end(), from.begin(), from.end()); };
    append(data.sc_line_array, d->sc_line_array);
    append(data.sc_transformer_array, d->sc_transformer_array);
    append(data.sc_transformer3w_array, d->sc_transformer3w_array);
    append(data.sc_machine_array, d->sc_machine_array);
    append(data.scr_group_array, d->scr_group_array);
  }
  return data;
}

std::string short_circuit_report_json(const ShortCircuitReport& r)
{
  ScReportOut out;
  out.sc_case = r.sc_case;
  out.ibr_mode = r.ibr_mode;
  out.tk = r.tk;
  out.tmin = r.tmin;
  out.seconds = r.seconds;
  out.warnings = r.warnings;
  for (const auto& b : r.results) {
    out.results.push_back({
        .bus = b.bus,
        .name = b.name,
        .fault = std::string {fault_type_name(b.fault)},
        .un_kv = b.un_kv,
        .c = b.c,
        .ikss_ka = b.ikss_ka,
        .ikss_pf_ka = b.ikss_pf_ka,
        .ike_ka = b.ike_ka,
        .ip_ka = b.ip_ka,
        .ib_ka = b.ib_ka,
        .ith_ka = b.ith_ka,
        .skss_mva = b.skss_mva,
        .kappa = b.kappa,
        .rx = std::isfinite(b.rx) ? b.rx : 0.0,
        .r1_ohm = finite(b.z1_ohm.real()),
        .x1_ohm = finite(b.z1_ohm.imag()),
        .r2_ohm = finite(b.z2_ohm.real()),
        .x2_ohm = finite(b.z2_ohm.imag()),
        .r0_ohm = finite(b.z0_ohm.real()),
        .x0_ohm =
            finite(b.z0_ohm.real()) ? finite(b.z0_ohm.imag()) : OptReal {},
        .ibr_iterations = b.ibr_iterations,
    });
  }
  if (r.scr) {
    for (const auto& p : r.scr->pois) {
      out.scr_pois.push_back({
          .bus = p.bus,
          .name = p.name,
          .un_kv = p.un_kv,
          .s_sc_mva = p.s_sc_mva,
          .p_mw = p.p_mw,
          .scr = p.scr,
          .k_mw = p.k_mw,
          .q_shunt_mvar = p.q_shunt_mvar,
          .escr = p.escr,
          .miescr = p.miescr,
          .escr_mode = std::string {escr_mode_name(r.scr->escr_mode)},
          .compliant = p.compliant,
          .machines = p.machines,
      });
    }
    for (const auto& g : r.scr->groups) {
      out.scr_groups.push_back({
          .uid = g.uid,
          .name = g.name,
          .p_mw = g.p_mw,
          .wscr = g.wscr,
          .cscr = g.cscr,
          .cs_sc_mva = g.cs_sc_mva,
          .pois = g.pois,
      });
    }
  }
  namespace opts = daw::json::options;
  auto text =
      daw::json::to_json(out,
                         opts::output_flags<opts::SerializationFormat::Pretty,
                                            opts::IndentationType::Space2>);
  text += '\n';
  return text;
}

}  // namespace gtopt::stab
