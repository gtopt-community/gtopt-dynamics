// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      protection_library.cpp
 * @brief     Protection library files and the "protections" check family
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 */

#include <algorithm>
#include <cmath>
#include <flat_map>
#include <flat_set>
#include <format>
#include <limits>
#include <string_view>
#include <type_traits>
#include <utility>
#include <vector>

#include <gtopt/compressed_text_file.hpp>
#include <gtopt/json/json_parse_policy.hpp>
#include <gtopt_stability/json/json_protection.hpp>
#include <gtopt_stability/json/json_text.hpp>
#include <gtopt_stability/protection_library.hpp>

namespace gtopt::stab
{

namespace
{

/// Canonical form of a record: its daw_json_link serialisation (members
/// in contract order, numbers in shortest round-trip form).
template<class T>
std::expected<std::string, std::string> pl_canonical(const T& r)
{
  // daw serialization throws on a string it cannot encode; an uncaught
  // throw here terminated the process (fuzz_protection_library).  Invalid
  // UTF-8 never gets here: the parsers refuse it (require_utf8), because
  // daw over-reads such a string before it throws.
  try {
    return daw::json::to_json(r);
  } catch (const daw::json::json_exception& e) {
    return std::unexpected(std::format("{}", e.reason()));
  }
}

template<class T>
void pl_merge(std::string_view array,
              Array<T>& dst,
              const Array<T>& src,
              std::string_view source,
              std::vector<std::string>& conflicts,
              std::vector<Uid>& added)
{
  for (const auto& r : src) {
    const auto it = std::ranges::find(dst, r.uid, &T::uid);
    if (it == dst.end()) {
      dst.push_back(r);
      added.push_back(r.uid);
      continue;
    }
    const auto a = pl_canonical(*it);
    const auto b = pl_canonical(r);
    if (!a || !b) {
      conflicts.push_back(
          std::format("{} uid {} from '{}' cannot be compared with its earlier "
                      "definition: {} (is a string field valid UTF-8?)",
                      array,
                      r.uid,
                      source,
                      a ? b.error() : a.error()));
    } else if (*a != *b) {
      conflicts.push_back(std::format(
          "{} uid {} is defined again in '{}' with other content (one "
          "definition per uid; change a value with a protection_override "
          "in the side-car)",
          array,
          r.uid,
          source));
    }
  }
}

void pl_note_source(DynamicSystem& dyn,
                    std::string_view array,
                    const std::vector<Uid>& uids,
                    std::string_view source)
{
  for (const auto u : uids) {
    dyn.provenance_array.push_back(Provenance {
        .array = Name {array},
        .uid = u,
        .notes = {std::format("source: {}", source)},
    });
  }
}

/// Set numeric `field` of record r; false when r has no such field.
template<class T>
bool pl_set(T& r, std::string_view field, double v, double& old)
{
  bool ok = false;
  const auto set = [&](auto& member)
  {
    using M = std::remove_cvref_t<decltype(member)>;
    if constexpr (std::is_same_v<M, double>) {
      old = member;
      member = v;
    } else {
      old = member.value_or(std::numeric_limits<double>::quiet_NaN());
      member = v;
    }
    ok = true;
  };
  // each accessor is SFINAE-friendly (decltype return): a record without
  // the member makes it non-invocable, never a hard error
  const auto field_of = [&](std::string_view name, auto get)
  {
    if constexpr (std::is_invocable_v<decltype(get), T&>) {
      if (field == name) {
        set(get(r));
      }
    }
  };
  field_of("f_hz",
           [](auto& x) -> std::add_lvalue_reference_t<decltype(x.f_hz)>
           { return x.f_hz; });
  field_of("f_dropout_hz",
           [](auto& x) -> std::add_lvalue_reference_t<decltype(x.f_dropout_hz)>
           { return x.f_dropout_hz; });
  field_of("rocof_hz_s",
           [](auto& x) -> std::add_lvalue_reference_t<decltype(x.rocof_hz_s)>
           { return x.rocof_hz_s; });
  field_of("delay",
           [](auto& x) -> std::add_lvalue_reference_t<decltype(x.delay)>
           { return x.delay; });
  field_of("breaker_time",
           [](auto& x) -> std::add_lvalue_reference_t<decltype(x.breaker_time)>
           { return x.breaker_time; });
  field_of("shed_fraction",
           [](auto& x) -> std::add_lvalue_reference_t<decltype(x.shed_fraction)>
           { return x.shed_fraction; });
  field_of("v_pu",
           [](auto& x) -> std::add_lvalue_reference_t<decltype(x.v_pu)>
           { return x.v_pu; });
  field_of("tf",
           [](auto& x) -> std::add_lvalue_reference_t<decltype(x.tf)>
           { return x.tf; });
  field_of("t_rocof",
           [](auto& x) -> std::add_lvalue_reference_t<decltype(x.t_rocof)>
           { return x.t_rocof; });
  field_of("tms",
           [](auto& x) -> std::add_lvalue_reference_t<decltype(x.tms)>
           { return x.tms; });
  field_of("k",
           [](auto& x) -> std::add_lvalue_reference_t<decltype(x.k)>
           { return x.k; });
  field_of("alpha",
           [](auto& x) -> std::add_lvalue_reference_t<decltype(x.alpha)>
           { return x.alpha; });
  field_of("over_speed_hz",
           [](auto& x) -> std::add_lvalue_reference_t<decltype(x.over_speed_hz)>
           { return x.over_speed_hz; });
  field_of(
      "under_speed_hz",
      [](auto& x) -> std::add_lvalue_reference_t<decltype(x.under_speed_hz)>
      { return x.under_speed_hz; });
  field_of("pole_slip_deg",
           [](auto& x) -> std::add_lvalue_reference_t<decltype(x.pole_slip_deg)>
           { return x.pole_slip_deg; });
  field_of("efd_max",
           [](auto& x) -> std::add_lvalue_reference_t<decltype(x.efd_max)>
           { return x.efd_max; });
  field_of("efd_min",
           [](auto& x) -> std::add_lvalue_reference_t<decltype(x.efd_min)>
           { return x.efd_min; });
  field_of("p_mw",
           [](auto& x) -> std::add_lvalue_reference_t<decltype(x.p_mw)>
           { return x.p_mw; });
  field_of("fraction",
           [](auto& x) -> std::add_lvalue_reference_t<decltype(x.fraction)>
           { return x.fraction; });
  return ok;
}

template<class T>
std::expected<void, std::string> pl_override(Array<T>& a,
                                             const ProtectionOverride& o,
                                             DynamicSystem& dyn,
                                             std::string_view instance)
{
  const auto it = std::ranges::find(a, o.record, &T::uid);
  if (it == a.end()) {
    return std::unexpected(
        std::format("protection_override {}: {} has no record uid {}",
                    o.uid,
                    o.array,
                    o.record));
  }
  double old = 0.0;
  if (!pl_set(*it, o.field, o.value, old)) {
    return std::unexpected(
        std::format("protection_override {}: {} has no numeric field '{}'",
                    o.uid,
                    o.array,
                    o.field));
  }
  dyn.provenance_array.push_back(Provenance {
      .array = o.array,
      .uid = o.record,
      .notes = {std::format("override {}: {} -> {} ({}, override uid {}{}{})",
                            o.field,
                            old,
                            o.value,
                            instance,
                            o.uid,
                            o.reason ? ": " : "",
                            o.reason.value_or(""))},
  });
  return {};
}

std::string pl_lower(std::string_view s)
{
  std::string out(s);
  std::ranges::transform(
      out,
      out.begin(),
      [](unsigned char c)
      { return static_cast<char>(c >= 'A' && c <= 'Z' ? c - 'A' + 'a' : c); });
  return out;
}

/// The checks of one protection record.
class PlElement
{
public:
  PlElement(ValidationResult& sink,
            std::string_view array,
            Uid uid,
            std::string_view name)
      : m_sink_(&sink)
      , m_array_(array)
      , m_uid_(uid)
      , m_name_(name)
  {
  }

  void error(std::string_view rule,
             std::string_view field,
             std::string_view message,
             std::string value = {}) const
  {
    add(Severity::error, rule, field, message, std::move(value));
  }
  void warning(std::string_view rule,
               std::string_view field,
               std::string_view message) const
  {
    add(Severity::warning, rule, field, message, {});
  }

  /// v (if set) finite and inside [lo, hi] (open ends when `open`).
  void range(std::string_view field,
             const OptReal& v,
             double lo,
             double hi,
             bool open_lo,
             bool open_hi) const
  {
    if (!v) {
      return;
    }
    const double x = *v;
    if (!std::isfinite(x)) {
      error("range.finite", field, std::format("{} is not finite", x));
      return;
    }
    const bool bad_lo = open_lo ? !(x > lo) : !(x >= lo);
    const bool bad_hi = open_hi ? !(x < hi) : !(x <= hi);
    if (bad_lo || bad_hi) {
      error("range.protection",
            field,
            std::format("{} must be in {}{}, {}{}",
                        x,
                        open_lo ? '(' : '[',
                        lo,
                        hi,
                        open_hi ? ')' : ']'),
            std::format("{}", x));
    }
  }

  void ref(std::string_view kind,
           std::string_view field,
           const std::flat_set<Uid>& known,
           Uid uid) const
  {
    if (!known.contains(uid)) {
      error(std::format("ref.{}", kind),
            field,
            std::format("{} uid {} does not exist", kind, uid),
            std::format("{}", uid));
    }
  }
  void ref(std::string_view kind,
           std::string_view field,
           const std::flat_set<Uid>& known,
           const OptUid& uid) const
  {
    if (uid) {
      ref(kind, field, known, *uid);
    }
  }
  void refs(std::string_view kind,
            std::string_view field,
            const std::flat_set<Uid>& known,
            const Array<Uid>& uids) const
  {
    for (const auto u : uids) {
      ref(kind, field, known, u);
    }
  }

private:
  void add(Severity s,
           std::string_view rule,
           std::string_view field,
           std::string_view message,
           std::string value) const
  {
    add_finding(*m_sink_,
                s,
                rule,
                m_array_,
                m_uid_,
                m_name_,
                field,
                std::move(value),
                message);
  }

  ValidationResult* m_sink_;
  std::string_view m_array_;
  Uid m_uid_;
  std::string_view m_name_;
};

template<class T>
void pl_unique(ValidationResult& sink,
               std::string_view array,
               const Array<T>& a)
{
  std::flat_set<Uid> seen;
  for (const auto& r : a) {
    if (!seen.insert(r.uid).second) {
      PlElement(sink, array, r.uid, r.name)
          .error("uid.duplicate", "uid", std::format("uid {} repeated", r.uid));
    }
  }
}

constexpr double k_inf = 1e300;

void pl_timing(const PlElement& e, const OptReal& delay, const OptReal& brk)
{
  e.range("delay", delay, 0.0, k_inf, /*open_lo=*/false, /*open_hi=*/true);
  e.range("breaker_time", brk, 0.0, k_inf, /*open_lo=*/false, /*open_hi=*/true);
}

void pl_mode(const PlElement& e,
             std::string_view field,
             const OptName& v,
             std::string_view a,
             std::string_view b)
{
  if (v) {
    const auto m = pl_lower(*v);
    if (m != a && m != b) {
      e.error("enum.protection",
              field,
              std::format("'{}' is not {} | {}", *v, a, b),
              *v);
    }
  }
}

void pl_rocof(const PlElement& e, const OptReal& r)
{
  if (r && std::isfinite(*r) && *r == 0.0) {
    e.error("range.protection",
            "rocof_hz_s",
            "0 Hz/s: give a signed threshold (negative: falling frequency)");
  } else {
    e.range("rocof_hz_s", r, -k_inf, k_inf, /*open_lo=*/true, /*open_hi=*/true);
  }
}

}  // namespace

std::expected<void, std::string> merge_protection_library(
    DynamicSystem& dyn, const ProtectionLibrary& lib, std::string_view source)
{
  std::vector<std::string> conflicts;
  const auto one = [&](std::string_view array, auto& dst, const auto& src)
  {
    std::vector<Uid> added;
    pl_merge(array, dst, src, source, conflicts, added);
    pl_note_source(dyn, array, added, source);
  };
  one("frequency_meter_array",
      dyn.frequency_meter_array,
      lib.frequency_meter_array);
  one("frequency_relay_array",
      dyn.frequency_relay_array,
      lib.frequency_relay_array);
  one("voltage_relay_array", dyn.voltage_relay_array, lib.voltage_relay_array);
  one("generator_protection_array",
      dyn.generator_protection_array,
      lib.generator_protection_array);
  one("edac_array", dyn.edac_array, lib.edac_array);
  one("edag_array", dyn.edag_array, lib.edag_array);
  if (!conflicts.empty()) {
    std::string msg;
    for (const auto& c : conflicts) {
      msg += msg.empty() ? c : "\n" + c;
    }
    return std::unexpected(std::move(msg));
  }
  return {};
}

std::expected<void, std::string> apply_protection_overrides(
    DynamicSystem& dyn, std::string_view instance)
{
  for (const auto& o : dyn.protection_override_array) {
    std::expected<void, std::string> r;
    if (o.array == "frequency_meter_array") {
      r = pl_override(dyn.frequency_meter_array, o, dyn, instance);
    } else if (o.array == "frequency_relay_array") {
      r = pl_override(dyn.frequency_relay_array, o, dyn, instance);
    } else if (o.array == "voltage_relay_array") {
      r = pl_override(dyn.voltage_relay_array, o, dyn, instance);
    } else if (o.array == "generator_protection_array") {
      r = pl_override(dyn.generator_protection_array, o, dyn, instance);
    } else if (o.array == "edac_array") {
      r = pl_override(dyn.edac_array, o, dyn, instance);
    } else if (o.array == "edag_array") {
      r = pl_override(dyn.edag_array, o, dyn, instance);
    } else {
      r = std::unexpected(std::format(
          "protection_override {}: unknown array '{}'", o.uid, o.array));
    }
    if (!r) {
      return r;
    }
  }
  return {};
}

std::expected<ProtectionLibrary, std::string> parse_protection_library(
    std::string text)
{
  if (auto ok = require_utf8(text); !ok) {
    return std::unexpected(std::move(ok.error()));
  }
  try {
    return daw::json::from_json<ProtectionLibrary>(gtopt::json_document(text),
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

std::expected<ProtectionLibrary, std::string> load_protection_library(
    const std::filesystem::path& path)
{
  auto text = gtopt::read_text_file(gtopt::resolve_json_file(path));
  if (!text) {
    return std::unexpected(text.error());
  }
  auto r = parse_protection_library(std::move(*text));
  if (!r) {
    return std::unexpected(std::format("{}: {}", path.string(), r.error()));
  }
  return r;
}

std::expected<void, std::string> merge_protection_files(
    DynamicSystem& dyn, const std::filesystem::path& sidecar)
{
  if (dyn.protection_files.empty() && dyn.protection_override_array.empty()) {
    return {};
  }
  const auto instance = sidecar.filename().string();
  // the side-car's own records first
  {
    const ProtectionLibrary own {
        .frequency_meter_array = std::move(dyn.frequency_meter_array),
        .frequency_relay_array = std::move(dyn.frequency_relay_array),
        .voltage_relay_array = std::move(dyn.voltage_relay_array),
        .generator_protection_array = std::move(dyn.generator_protection_array),
        .edac_array = std::move(dyn.edac_array),
        .edag_array = std::move(dyn.edag_array),
    };
    dyn.frequency_meter_array.clear();
    dyn.frequency_relay_array.clear();
    dyn.voltage_relay_array.clear();
    dyn.generator_protection_array.clear();
    dyn.edac_array.clear();
    dyn.edag_array.clear();
    if (auto r = merge_protection_library(dyn, own, instance); !r) {
      return std::unexpected(
          std::format("{}: {}", sidecar.string(), r.error()));
    }
  }
  for (const auto& f : dyn.protection_files) {
    std::filesystem::path p {f};
    if (p.is_relative()) {
      p = sidecar.parent_path() / p;
    }
    auto lib = load_protection_library(p);
    if (!lib) {
      return std::unexpected(lib.error());
    }
    if (auto r = merge_protection_library(dyn, *lib, f); !r) {
      return std::unexpected(r.error());
    }
  }
  return apply_protection_overrides(dyn, instance);
}

void validate_protections(ValidationResult& sink, const CaseView& view)
{
  const auto& nc = view.net;
  const auto& dyn = view.dyn;
  std::flat_set<Uid> buses;
  std::flat_set<Uid> lines;
  std::flat_set<Uid> gens;
  std::flat_set<Uid> demands;
  for (const auto& b : nc.bus_array) {
    buses.insert(b.uid);
  }
  for (const auto& l : nc.line_array) {
    lines.insert(l.uid);
  }
  for (const auto& g : nc.generator_array) {
    gens.insert(g.uid);
  }
  for (const auto& d : nc.demand_array) {
    demands.insert(d.uid);
  }
  // machines: generators with a dynamic model (speed, angle, Efd)
  std::flat_set<Uid> machines;
  for (const auto& m : dyn.gencls_array) {
    if (m.h > 0.0) {
      machines.insert(m.generator);
    }
  }
  for (const auto& m : dyn.genrou_array) {
    machines.insert(m.generator);
  }
  for (const auto& m : dyn.gensal_array) {
    machines.insert(m.generator);
  }
  for (const auto& m : dyn.sixth_array) {
    machines.insert(m.generator);
  }

  pl_unique(sink, "frequency_meter_array", dyn.frequency_meter_array);
  pl_unique(sink, "frequency_relay_array", dyn.frequency_relay_array);
  pl_unique(sink, "voltage_relay_array", dyn.voltage_relay_array);
  pl_unique(sink, "generator_protection_array", dyn.generator_protection_array);
  pl_unique(sink, "edac_array", dyn.edac_array);
  pl_unique(sink, "edag_array", dyn.edag_array);

  for (const auto& m : dyn.frequency_meter_array) {
    const PlElement e(sink, "frequency_meter_array", m.uid, m.name);
    e.ref("bus", "bus", buses, m.bus);
    e.range("tf", m.tf, 0.0, k_inf, /*open_lo=*/true, /*open_hi=*/true);
    e.range(
        "t_rocof", m.t_rocof, 0.0, k_inf, /*open_lo=*/true, /*open_hi=*/true);
  }
  const auto actions = [&](const PlElement& e,
                           const Array<Uid>& shed,
                           const OptReal& frac,
                           const Array<Uid>& trip,
                           const Array<Uid>& open)
  {
    e.refs("demand", "shed_demand", demands, shed);
    e.refs("generator", "trip_generator", gens, trip);
    e.refs("line", "open_line", lines, open);
    e.range(
        "shed_fraction", frac, 0.0, 1.0, /*open_lo=*/true, /*open_hi=*/false);
    if (shed.empty() && trip.empty() && open.empty()) {
      e.warning("protection.no_action",
                "shed_demand",
                "no action (shed_demand, trip_generator, open_line): the "
                "relay only logs");
    }
  };
  for (const auto& r : dyn.frequency_relay_array) {
    const PlElement e(sink, "frequency_relay_array", r.uid, r.name);
    if (r.bus.has_value() == r.generator.has_value()) {
      e.error(
          "protection.measure", "bus", "give exactly one of bus, generator");
    }
    e.ref("bus", "bus", buses, r.bus);
    if (r.generator) {
      e.ref("generator", "generator", gens, *r.generator);
      if (gens.contains(*r.generator) && !machines.contains(*r.generator)) {
        e.error("protection.machine",
                "generator",
                std::format("generator {} has no machine model (no speed)",
                            *r.generator));
      }
      if (r.rocof_hz_s) {
        e.error("protection.measure",
                "rocof_hz_s",
                "a RoCoF stage needs a bus measurement ('bus')");
      }
    }
    if (!r.f_hz && !r.rocof_hz_s) {
      e.error("protection.condition", "f_hz", "needs f_hz and/or rocof_hz_s");
    }
    e.range("f_hz", r.f_hz, 0.0, k_inf, /*open_lo=*/true, /*open_hi=*/true);
    e.range("f_dropout_hz",
            r.f_dropout_hz,
            0.0,
            k_inf,
            /*open_lo=*/false,
            /*open_hi=*/true);
    pl_rocof(e, r.rocof_hz_s);
    pl_mode(e, "mode", r.mode, "under", "over");
    pl_timing(e, r.delay, r.breaker_time);
    actions(e, r.shed_demand, r.shed_fraction, r.trip_generator, r.open_line);
  }
  for (const auto& r : dyn.voltage_relay_array) {
    const PlElement e(sink, "voltage_relay_array", r.uid, r.name);
    e.ref("bus", "bus", buses, r.bus);
    e.range("v_pu",
            OptReal {r.v_pu},
            0.0,
            k_inf,
            /*open_lo=*/true,
            /*open_hi=*/true);
    pl_mode(e, "mode", r.mode, "under", "over");
    pl_mode(e, "curve", r.curve, "definite", "inverse");
    e.range("tms", r.tms, 0.0, k_inf, /*open_lo=*/true, /*open_hi=*/true);
    e.range("k", r.k, 0.0, k_inf, /*open_lo=*/true, /*open_hi=*/true);
    e.range("alpha", r.alpha, 0.0, k_inf, /*open_lo=*/true, /*open_hi=*/true);
    pl_timing(e, r.delay, r.breaker_time);
    actions(e, r.shed_demand, r.shed_fraction, r.trip_generator, r.open_line);
  }
  for (const auto& r : dyn.generator_protection_array) {
    const PlElement e(sink, "generator_protection_array", r.uid, r.name);
    e.ref("generator", "generator", gens, r.generator);
    if (gens.contains(r.generator) && !machines.contains(r.generator)) {
      e.error("protection.machine",
              "generator",
              std::format("generator {} has no machine model", r.generator));
    }
    if (!r.over_speed_hz && !r.under_speed_hz && !r.pole_slip_deg && !r.efd_max
        && !r.efd_min)
    {
      e.error("protection.condition",
              "over_speed_hz",
              "no criterion (over/under speed, pole slip, Efd limits)");
    }
    e.range("over_speed_hz",
            r.over_speed_hz,
            0.0,
            k_inf,
            /*open_lo=*/true,
            /*open_hi=*/true);
    e.range("under_speed_hz",
            r.under_speed_hz,
            0.0,
            k_inf,
            /*open_lo=*/true,
            /*open_hi=*/true);
    e.range("pole_slip_deg",
            r.pole_slip_deg,
            0.0,
            180.0,
            /*open_lo=*/true,
            /*open_hi=*/true);
    if (r.efd_min && r.efd_max && *r.efd_min >= *r.efd_max) {
      e.error("range.order", "efd_min", "efd_min must be < efd_max");
    }
    pl_timing(e, r.delay, r.breaker_time);
  }
  // total EDAC share per demand
  std::flat_map<Uid, double> share;
  for (const auto& r : dyn.edac_array) {
    const PlElement e(sink, "edac_array", r.uid, r.name);
    if (r.demand.has_value() == r.bus.has_value()) {
      e.error("protection.target", "demand", "give exactly one of demand, bus");
    }
    e.ref("demand", "demand", demands, r.demand);
    e.ref("bus", "bus", buses, r.bus);
    e.ref("bus", "meter_bus", buses, r.meter_bus);
    if (!r.f_hz && !r.rocof_hz_s) {
      e.error("protection.condition", "f_hz", "needs f_hz and/or rocof_hz_s");
    }
    e.range("f_hz", r.f_hz, 0.0, k_inf, /*open_lo=*/true, /*open_hi=*/true);
    e.range("f_dropout_hz",
            r.f_dropout_hz,
            0.0,
            k_inf,
            /*open_lo=*/false,
            /*open_hi=*/true);
    pl_rocof(e, r.rocof_hz_s);
    e.range("shed_fraction",
            OptReal {r.shed_fraction},
            0.0,
            1.0,
            /*open_lo=*/true,
            /*open_hi=*/false);
    pl_timing(e, r.delay, r.breaker_time);
    if (r.stage < 1) {
      e.error("range.protection", "stage", "stage numbers start at 1");
    }
    const auto add = [&](Uid d) { share[d] += r.shed_fraction; };
    if (r.demand) {
      add(*r.demand);
    } else if (r.bus.has_value()) {
      const Uid bus = *r.bus;
      for (const auto& d : nc.demand_array) {
        if (d.bus == bus) {
          add(d.uid);
        }
      }
    }
  }
  for (const auto& [d, s] : share) {
    if (s > 1.0 + 1e-9) {
      PlElement(sink, "edac_array", d, "")
          .error(
              "edac.total_share",
              "shed_fraction",
              std::format("the EDAC stages shed {} of demand {} (> 1)", s, d));
    }
  }
  for (const auto& r : dyn.edag_array) {
    const PlElement e(sink, "edag_array", r.uid, r.name);
    pl_mode(e, "mode", r.mode, "trip", "reduce");
    pl_mode(e, "f_mode", r.f_mode, "under", "over");
    const auto t = pl_lower(r.trigger);
    if (t == "frequency") {
      if (!r.bus) {
        e.error("event.missing_ref", "bus", "a frequency trigger needs 'bus'");
      }
      if (!r.f_hz && !r.rocof_hz_s) {
        e.error("protection.condition", "f_hz", "needs f_hz and/or rocof_hz_s");
      }
    } else if (t == "line_flow" || t == "line_open") {
      if (!r.line) {
        e.error("event.missing_ref", "line", std::format("{} needs 'line'", t));
      }
      if (t == "line_flow" && !r.p_mw) {
        e.error("protection.condition", "p_mw", "line_flow needs 'p_mw'");
      }
    } else {
      e.error("enum.protection",
              "trigger",
              std::format("'{}' is not frequency | line_flow | line_open",
                          r.trigger),
              r.trigger);
    }
    e.ref("bus", "bus", buses, r.bus);
    e.ref("line", "line", lines, r.line);
    e.refs("generator", "generators", gens, r.generators);
    if (r.generators.empty()) {
      e.error("protection.target", "generators", "no generators to act on");
    }
    if (pl_lower(r.mode.value_or("trip")) == "reduce") {
      for (const auto g : r.generators) {
        if (gens.contains(g) && !machines.contains(g)) {
          e.error(
              "protection.machine",
              "generators",
              std::format("reduce needs a machine model (generator {})", g));
        }
      }
    }
    e.range("f_hz", r.f_hz, 0.0, k_inf, /*open_lo=*/true, /*open_hi=*/true);
    e.range("f_dropout_hz",
            r.f_dropout_hz,
            0.0,
            k_inf,
            /*open_lo=*/false,
            /*open_hi=*/true);
    pl_rocof(e, r.rocof_hz_s);
    e.range("p_mw", r.p_mw, 0.0, k_inf, /*open_lo=*/true, /*open_hi=*/true);
    e.range(
        "fraction", r.fraction, 0.0, 1.0, /*open_lo=*/true, /*open_hi=*/false);
    pl_timing(e, r.delay, r.breaker_time);
  }
}

}  // namespace gtopt::stab
