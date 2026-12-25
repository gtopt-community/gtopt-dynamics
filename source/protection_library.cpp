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
  field_of(
      "rocof_dropout_hz_s",
      [](auto& x) -> std::add_lvalue_reference_t<decltype(x.rocof_dropout_hz_s)>
      { return x.rocof_dropout_hz_s; });
  field_of("reset_ratio",
           [](auto& x) -> std::add_lvalue_reference_t<decltype(x.reset_ratio)>
           { return x.reset_ratio; });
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
  field_of("reach",
           [](auto& x) -> std::add_lvalue_reference_t<decltype(x.reach)>
           { return x.reach; });
  field_of("offset",
           [](auto& x) -> std::add_lvalue_reference_t<decltype(x.offset)>
           { return x.offset; });
  field_of("angle_deg",
           [](auto& x) -> std::add_lvalue_reference_t<decltype(x.angle_deg)>
           { return x.angle_deg; });
  field_of("x_reach",
           [](auto& x) -> std::add_lvalue_reference_t<decltype(x.x_reach)>
           { return x.x_reach; });
  field_of("r_reach",
           [](auto& x) -> std::add_lvalue_reference_t<decltype(x.r_reach)>
           { return x.r_reach; });
  field_of("r_reach_left",
           [](auto& x) -> std::add_lvalue_reference_t<decltype(x.r_reach_left)>
           { return x.r_reach_left; });
  field_of("dir_deg",
           [](auto& x) -> std::add_lvalue_reference_t<decltype(x.dir_deg)>
           { return x.dir_deg; });
  field_of("r_outer",
           [](auto& x) -> std::add_lvalue_reference_t<decltype(x.r_outer)>
           { return x.r_outer; });
  field_of("r_inner",
           [](auto& x) -> std::add_lvalue_reference_t<decltype(x.r_inner)>
           { return x.r_inner; });
  field_of("x_outer",
           [](auto& x) -> std::add_lvalue_reference_t<decltype(x.x_outer)>
           { return x.x_outer; });
  field_of("x_inner",
           [](auto& x) -> std::add_lvalue_reference_t<decltype(x.x_inner)>
           { return x.x_inner; });
  field_of(
      "x_outer_bottom",
      [](auto& x) -> std::add_lvalue_reference_t<decltype(x.x_outer_bottom)>
      { return x.x_outer_bottom; });
  field_of(
      "x_inner_bottom",
      [](auto& x) -> std::add_lvalue_reference_t<decltype(x.x_inner_bottom)>
      { return x.x_inner_bottom; });
  field_of("offset_outer",
           [](auto& x) -> std::add_lvalue_reference_t<decltype(x.offset_outer)>
           { return x.offset_outer; });
  field_of("offset_inner",
           [](auto& x) -> std::add_lvalue_reference_t<decltype(x.offset_inner)>
           { return x.offset_inner; });
  field_of("t_psb",
           [](auto& x) -> std::add_lvalue_reference_t<decltype(x.t_psb)>
           { return x.t_psb; });
  field_of("t_unblock",
           [](auto& x) -> std::add_lvalue_reference_t<decltype(x.t_unblock)>
           { return x.t_unblock; });
  field_of("channel_time",
           [](auto& x) -> std::add_lvalue_reference_t<decltype(x.channel_time)>
           { return x.channel_time; });
  field_of("value",
           [](auto& x) -> std::add_lvalue_reference_t<decltype(x.value)>
           { return x.value; });
  field_of("dropout",
           [](auto& x) -> std::add_lvalue_reference_t<decltype(x.dropout)>
           { return x.dropout; });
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

/// The relay end of an impedance element: `bus` (default the line's
/// bus_a) must be one of the line's ends; also checks that the "ohm"
/// unit has the bus's kV.
void pl_relay_end(const PlElement& e,
                  const NetworkCase& nc,
                  Uid line,
                  const OptUid& bus,
                  const OptName& unit)
{
  const auto lit = std::ranges::find(nc.line_array, line, &StabLine::uid);
  if (lit == nc.line_array.end()) {
    return;  // ref.line already reported
  }
  const Uid end = bus.value_or(lit->bus_a);
  if (end != lit->bus_a && end != lit->bus_b) {
    e.error("protection.relay_end",
            "bus",
            std::format("bus {} is not an end of line {} ({}, {})",
                        end,
                        line,
                        lit->bus_a,
                        lit->bus_b),
            std::format("{}", end));
    return;
  }
  if (std::hypot(lit->r, lit->x) <= 0.0) {
    e.error("protection.line_impedance",
            "line",
            std::format("line {} has zero series impedance", line));
  }
  if (unit && pl_lower(*unit) == "ohm") {
    const auto bit = std::ranges::find(nc.bus_array, end, &StabBus::uid);
    if (bit != nc.bus_array.end() && bit->voltage.value_or(0.0) <= 0.0) {
      e.error("protection.kv",
              "unit",
              std::format("unit 'ohm' needs the voltage [kV] of bus {}", end));
    }
  }
}

void pl_unit(const PlElement& e, const OptName& unit)
{
  if (unit) {
    const auto u = pl_lower(*unit);
    if (u != "pu" && u != "ohm" && u != "line") {
      e.error("enum.protection",
              "unit",
              std::format("'{}' is not pu | ohm | line", *unit),
              *unit);
    }
  }
}

void validate_impedance_protections(ValidationResult& sink,
                                    const CaseView& view,
                                    const std::flat_set<Uid>& lines)
{
  const auto& nc = view.net;
  const auto& dyn = view.dyn;
  pl_unique(sink, "distance_relay_array", dyn.distance_relay_array);
  pl_unique(sink, "power_swing_array", dyn.power_swing_array);
  pl_unique(sink, "teleprotection_array", dyn.teleprotection_array);
  std::flat_set<Uid> buses;
  for (const auto& b : nc.bus_array) {
    buses.insert(b.uid);
  }
  // (line, relay bus) of each element, for the same-end rules
  const auto end_of = [&](Uid line, const OptUid& bus) -> std::pair<Uid, Uid>
  {
    const auto it = std::ranges::find(nc.line_array, line, &StabLine::uid);
    return {line,
            bus.value_or(it != nc.line_array.end() ? it->bus_a : unknown_uid)};
  };
  std::flat_map<Uid, std::pair<Uid, Uid>> psb_end;
  for (const auto& r : dyn.power_swing_array) {
    const PlElement e(sink, "power_swing_array", r.uid, r.name);
    e.ref("line", "line", lines, r.line);
    e.ref("bus", "bus", buses, r.bus);
    pl_unit(e, r.unit);
    pl_relay_end(e, nc, r.line, r.bus, r.unit);
    e.range("r_outer",
            OptReal {r.r_outer},
            0.0,
            k_inf,
            /*open_lo=*/true,
            /*open_hi=*/true);
    e.range("r_inner",
            OptReal {r.r_inner},
            0.0,
            k_inf,
            /*open_lo=*/true,
            /*open_hi=*/true);
    if (std::isfinite(r.r_inner) && std::isfinite(r.r_outer)
        && !(r.r_inner < r.r_outer))
    {
      e.error("range.order", "r_inner", "r_inner must be < r_outer");
    }
    if (r.x_outer.has_value() != r.x_inner.has_value()) {
      e.error("protection.condition",
              "x_outer",
              "give both x_outer and x_inner or neither");
    }
    e.range(
        "x_outer", r.x_outer, 0.0, k_inf, /*open_lo=*/true, /*open_hi=*/true);
    e.range(
        "x_inner", r.x_inner, 0.0, k_inf, /*open_lo=*/true, /*open_hi=*/true);
    if (r.x_outer && r.x_inner && !(*r.x_inner < *r.x_outer)) {
      e.error("range.order", "x_inner", "x_inner must be < x_outer");
    }
    pl_mode(e, "shape", r.shape, "blinders", "mho");
    const bool mho = pl_lower(r.shape.value_or("blinders")) == "mho";
    // reactance bottoms (PSRC D6 App. B rectangles): below the top, the
    // inner one inside the outer one
    const auto bottom =
        [&](std::string_view field, const OptReal& xb, const OptReal& top)
    {
      if (!xb) {
        return;
      }
      if (!top) {
        e.error("protection.condition",
                field,
                std::format("{} needs its top limit ({})",
                            field,
                            field.substr(0, field.size() - 7)));
      } else if (std::isfinite(*xb) && !(*xb < *top)) {
        e.error("range.order",
                field,
                std::format("{} must be below the top limit", field));
      }
    };
    bottom("x_outer_bottom", r.x_outer_bottom, r.x_outer);
    bottom("x_inner_bottom", r.x_inner_bottom, r.x_inner);
    if (r.x_outer && r.x_inner) {
      const double ob = r.x_outer_bottom.value_or(-*r.x_outer);
      const double ib = r.x_inner_bottom.value_or(-*r.x_inner);
      if (std::isfinite(ob) && std::isfinite(ib) && !(ob < ib)) {
        e.error("range.order",
                "x_inner_bottom",
                "the inner bottom limit must be above the outer one");
      }
    }
    e.range("offset_outer",
            r.offset_outer,
            0.0,
            k_inf,
            /*open_lo=*/false,
            /*open_hi=*/true);
    e.range("offset_inner",
            r.offset_inner,
            0.0,
            k_inf,
            /*open_lo=*/false,
            /*open_hi=*/true);
    if (mho) {
      if (r.offset_inner.value_or(0.0) > r.offset_outer.value_or(0.0)) {
        e.error("range.order",
                "offset_inner",
                "offset_inner must be <= offset_outer (inner circle inside "
                "the outer one)");
      }
      if (r.x_outer || r.x_inner || r.x_outer_bottom || r.x_inner_bottom) {
        e.warning("protection.unused",
                  "x_outer",
                  "shape 'mho' ignores the reactance limits x_*");
      }
    } else if (r.offset_outer || r.offset_inner) {
      e.warning("protection.unused",
                "offset_outer",
                "shape 'blinders' ignores offset_outer / offset_inner");
    }
    e.range("angle_deg",
            r.angle_deg,
            0.0,
            180.0,
            /*open_lo=*/true,
            /*open_hi=*/true);
    e.range("t_psb", r.t_psb, 0.0, k_inf, /*open_lo=*/true, /*open_hi=*/true);
    e.range("t_unblock",
            r.t_unblock,
            0.0,
            k_inf,
            /*open_lo=*/true,
            /*open_hi=*/true);
    if (r.oos_trip) {
      const auto m = pl_lower(*r.oos_trip);
      if (m != "none" && m != "way_in" && m != "way_out") {
        e.error("enum.protection",
                "oos_trip",
                std::format("'{}' is not none | way_in | way_out", *r.oos_trip),
                *r.oos_trip);
      }
    }
    e.refs("line", "open_line", lines, r.open_line);
    pl_timing(e, r.delay, r.breaker_time);
    if (!r.block.value_or(true)
        && pl_lower(r.oos_trip.value_or("none")) == "none")
    {
      e.warning("protection.no_action",
                "block",
                "neither blocking nor out-of-step tripping: the element only "
                "logs");
    }
    psb_end.emplace(r.uid, end_of(r.line, r.bus));
  }
  std::flat_map<Uid, std::pair<Uid, Uid>> zone_end;
  for (const auto& r : dyn.distance_relay_array) {
    const PlElement e(sink, "distance_relay_array", r.uid, r.name);
    e.ref("line", "line", lines, r.line);
    e.ref("bus", "bus", buses, r.bus);
    pl_unit(e, r.unit);
    pl_relay_end(e, nc, r.line, r.bus, r.unit);
    pl_mode(e, "shape", r.shape, "mho", "quadrilateral");
    pl_mode(e, "direction", r.direction, "forward", "reverse");
    if (r.zone && *r.zone < 1) {
      e.error("range.protection", "zone", "zone numbers start at 1");
    }
    const auto shape = pl_lower(r.shape.value_or("mho"));
    if (shape == "mho") {
      if (!r.reach) {
        e.error("protection.condition", "reach", "a mho zone needs 'reach'");
      }
      e.range("reach", r.reach, 0.0, k_inf, /*open_lo=*/true, /*open_hi=*/true);
      e.range(
          "offset", r.offset, 0.0, k_inf, /*open_lo=*/false, /*open_hi=*/true);
    } else if (shape == "quadrilateral") {
      if (!r.x_reach || !r.r_reach) {
        e.error("protection.condition",
                "x_reach",
                "a quadrilateral zone needs 'x_reach' and 'r_reach'");
      }
      e.range(
          "x_reach", r.x_reach, 0.0, k_inf, /*open_lo=*/true, /*open_hi=*/true);
      e.range(
          "r_reach", r.r_reach, 0.0, k_inf, /*open_lo=*/true, /*open_hi=*/true);
      e.range("r_reach_left",
              r.r_reach_left,
              0.0,
              k_inf,
              /*open_lo=*/true,
              /*open_hi=*/true);
      e.range("dir_deg",
              r.dir_deg,
              0.0,
              90.0,
              /*open_lo=*/false,
              /*open_hi=*/true);
    }
    e.range("angle_deg",
            r.angle_deg,
            0.0,
            180.0,
            /*open_lo=*/true,
            /*open_hi=*/true);
    e.refs("line", "open_line", lines, r.open_line);
    pl_timing(e, r.delay, r.breaker_time);
    if (r.power_swing) {
      const auto it = psb_end.find(*r.power_swing);
      if (it == psb_end.end()) {
        e.error(
            "ref.power_swing",
            "power_swing",
            std::format("power_swing uid {} does not exist", *r.power_swing),
            std::format("{}", *r.power_swing));
      } else if (it->second != end_of(r.line, r.bus)) {
        e.error("protection.same_end",
                "power_swing",
                std::format("power_swing {} is not at this zone's line end",
                            *r.power_swing));
      }
    }
    zone_end.emplace(r.uid, end_of(r.line, r.bus));
  }
  for (const auto& r : dyn.teleprotection_array) {
    const PlElement e(sink, "teleprotection_array", r.uid, r.name);
    pl_mode(e, "scheme", OptName {r.scheme}, "pott", "acceleration");
    const auto loc = zone_end.find(r.local_zone);
    const auto rem = zone_end.find(r.remote_zone);
    if (loc == zone_end.end()) {
      e.error("ref.distance_relay",
              "local_zone",
              std::format("distance_relay uid {} does not exist", r.local_zone),
              std::format("{}", r.local_zone));
    }
    if (rem == zone_end.end()) {
      e.error(
          "ref.distance_relay",
          "remote_zone",
          std::format("distance_relay uid {} does not exist", r.remote_zone),
          std::format("{}", r.remote_zone));
    }
    if (loc != zone_end.end() && rem != zone_end.end()) {
      if (loc->second.second == rem->second.second) {
        e.error("protection.teleprotection_ends",
                "remote_zone",
                "local_zone and remote_zone are at the same bus: they must "
                "be at the two ends of the protected circuit");
      } else if (loc->second.first != rem->second.first) {
        // a circuit modelled as series segments: its two ends are on
        // different lines; allowed, but name it
        e.warning("protection.teleprotection_lines",
                  "remote_zone",
                  std::format("local_zone (line {}) and remote_zone (line "
                              "{}) are on different lines: check that they "
                              "are the two ends of one circuit",
                              loc->second.first,
                              rem->second.first));
      }
    }
    e.range("channel_time",
            r.channel_time,
            0.0,
            k_inf,
            /*open_lo=*/false,
            /*open_hi=*/true);
    e.refs("line", "open_line", lines, r.open_line);
    pl_timing(e, r.delay, r.breaker_time);
  }
}

/// The special protection schemes (`special_protection_array`) and their
/// condition / action rows.
void validate_special_protections(ValidationResult& sink,
                                  const CaseView& view,
                                  const std::flat_set<Uid>& buses,
                                  const std::flat_set<Uid>& lines,
                                  const std::flat_set<Uid>& gens,
                                  const std::flat_set<Uid>& demands,
                                  const std::flat_set<Uid>& machines)
{
  const auto& dyn = view.dyn;
  pl_unique(sink, "special_protection_array", dyn.special_protection_array);
  pl_unique(sink, "scheme_condition_array", dyn.scheme_condition_array);
  pl_unique(sink, "scheme_action_array", dyn.scheme_action_array);
  std::flat_set<Uid> schemes;
  for (const auto& r : dyn.special_protection_array) {
    schemes.insert(r.uid);
    const PlElement e(sink, "special_protection_array", r.uid, r.name);
    pl_mode(e, "arm_mode", r.arm_mode, "initial", "continuous");
    e.range("channel_time",
            r.channel_time,
            0.0,
            k_inf,
            /*open_lo=*/false,
            /*open_hi=*/true);
    pl_timing(e, r.delay, r.breaker_time);
    const auto mine = [&](const auto& row) { return row.scheme == r.uid; };
    const bool trigger = std::ranges::any_of(
        dyn.scheme_condition_array,
        [&](const SchemeCondition& c)
        { return mine(c) && pl_lower(c.role.value_or("trigger")) != "arm"; });
    if (!trigger) {
      e.error("protection.condition",
              "uid",
              "no trigger condition (scheme_condition_array) names this "
              "scheme");
    }
    if (!r.monitor.value_or(false)
        && std::ranges::none_of(dyn.scheme_action_array, mine))
    {
      e.warning("protection.no_action",
                "uid",
                "no action (scheme_action_array) names this scheme: it "
                "only logs");
    }
  }
  for (const auto& c : dyn.scheme_condition_array) {
    const PlElement e(sink, "scheme_condition_array", c.uid, c.name);
    e.ref("special_protection", "scheme", schemes, c.scheme);
    pl_mode(e, "role", c.role, "trigger", "arm");
    pl_mode(e, "mode", c.mode, "over", "under");
    if (c.group && *c.group < 1) {
      e.error("range.protection", "group", "group numbers start at 1");
    }
    e.ref("bus", "bus", buses, c.bus);
    e.ref("bus", "bus_b", buses, c.bus_b);
    e.ref("line", "line", lines, c.line);
    e.range(
        "dropout", c.dropout, 0.0, k_inf, /*open_lo=*/false, /*open_hi=*/true);
    const auto k = pl_lower(c.kind);
    const auto need = [&](std::string_view field, bool has)
    {
      if (!has) {
        e.error("event.missing_ref",
                field,
                std::format("kind '{}' needs '{}'", k, field));
      }
    };
    const bool valued = k != "line_open" && k != "line_closed";
    if (k == "frequency" || k == "rocof" || k == "voltage") {
      need("bus", c.bus.has_value());
    } else if (k == "line_flow" || k == "line_open" || k == "line_closed") {
      need("line", c.line.has_value());
      if (k == "line_flow" && c.bus && c.line) {
        const auto& nc = view.net;
        const auto it =
            std::ranges::find(nc.line_array, *c.line, &StabLine::uid);
        if (it != nc.line_array.end() && *c.bus != it->bus_a
            && *c.bus != it->bus_b)
        {
          e.error(
              "protection.relay_end",
              "bus",
              std::format("bus {} is not an end of line {}", *c.bus, *c.line),
              std::format("{}", *c.bus));
        }
      }
    } else if (k == "angle_difference") {
      need("bus", c.bus.has_value());
      need("bus_b", c.bus_b.has_value());
    } else {
      e.error("enum.protection",
              "kind",
              std::format("'{}' is not frequency | rocof | voltage | "
                          "line_flow | line_open | line_closed | "
                          "angle_difference",
                          c.kind),
              c.kind);
    }
    if (valued) {
      need("value", c.value.has_value());
    }
    if (k == "rocof") {
      pl_rocof(e, c.value);
    } else if (k == "frequency" || k == "voltage") {
      e.range("value", c.value, 0.0, k_inf, /*open_lo=*/true, /*open_hi=*/true);
    } else if (k == "line_flow" && !c.signed_flow.value_or(false)) {
      e.range(
          "value", c.value, 0.0, k_inf, /*open_lo=*/false, /*open_hi=*/true);
    } else if (k == "angle_difference") {
      e.range("value",
              c.value,
              -180.0,
              180.0,
              /*open_lo=*/false,
              /*open_hi=*/false);
    }
  }
  for (const auto& a : dyn.scheme_action_array) {
    const PlElement e(sink, "scheme_action_array", a.uid, a.name);
    e.ref("special_protection", "scheme", schemes, a.scheme);
    const auto k = pl_lower(a.kind);
    if (k == "trip_generator" || k == "reduce_generation") {
      e.refs("generator", "elements", gens, a.elements);
      if (k == "reduce_generation") {
        for (const auto g : a.elements) {
          if (gens.contains(g) && !machines.contains(g)) {
            e.error("protection.machine",
                    "elements",
                    std::format(
                        "reduce_generation needs a machine model (generator "
                        "{})",
                        g));
          }
        }
      }
    } else if (k == "shed_load") {
      e.refs("demand", "elements", demands, a.elements);
    } else if (k == "open_line" || k == "block_reclose") {
      e.refs("line", "elements", lines, a.elements);
    } else {
      e.error("enum.protection",
              "kind",
              std::format("'{}' is not trip_generator | reduce_generation | "
                          "shed_load | open_line | block_reclose",
                          a.kind),
              a.kind);
    }
    if (a.elements.empty()) {
      e.error("protection.target", "elements", "no elements to act on");
    }
    e.range(
        "fraction", a.fraction, 0.0, 1.0, /*open_lo=*/true, /*open_hi=*/false);
    e.range("delay", a.delay, 0.0, k_inf, /*open_lo=*/false, /*open_hi=*/true);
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
  one("ibr_protection_array",
      dyn.ibr_protection_array,
      lib.ibr_protection_array);
  one("edac_array", dyn.edac_array, lib.edac_array);
  one("edag_array", dyn.edag_array, lib.edag_array);
  one("distance_relay_array",
      dyn.distance_relay_array,
      lib.distance_relay_array);
  one("power_swing_array", dyn.power_swing_array, lib.power_swing_array);
  one("teleprotection_array",
      dyn.teleprotection_array,
      lib.teleprotection_array);
  one("special_protection_array",
      dyn.special_protection_array,
      lib.special_protection_array);
  one("scheme_condition_array",
      dyn.scheme_condition_array,
      lib.scheme_condition_array);
  one("scheme_action_array", dyn.scheme_action_array, lib.scheme_action_array);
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
    } else if (o.array == "ibr_protection_array") {
      r = pl_override(dyn.ibr_protection_array, o, dyn, instance);
    } else if (o.array == "edac_array") {
      r = pl_override(dyn.edac_array, o, dyn, instance);
    } else if (o.array == "edag_array") {
      r = pl_override(dyn.edag_array, o, dyn, instance);
    } else if (o.array == "distance_relay_array") {
      r = pl_override(dyn.distance_relay_array, o, dyn, instance);
    } else if (o.array == "power_swing_array") {
      r = pl_override(dyn.power_swing_array, o, dyn, instance);
    } else if (o.array == "teleprotection_array") {
      r = pl_override(dyn.teleprotection_array, o, dyn, instance);
    } else if (o.array == "special_protection_array") {
      r = pl_override(dyn.special_protection_array, o, dyn, instance);
    } else if (o.array == "scheme_condition_array") {
      r = pl_override(dyn.scheme_condition_array, o, dyn, instance);
    } else if (o.array == "scheme_action_array") {
      r = pl_override(dyn.scheme_action_array, o, dyn, instance);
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
        .ibr_protection_array = std::move(dyn.ibr_protection_array),
        .edac_array = std::move(dyn.edac_array),
        .edag_array = std::move(dyn.edag_array),
        .distance_relay_array = std::move(dyn.distance_relay_array),
        .power_swing_array = std::move(dyn.power_swing_array),
        .teleprotection_array = std::move(dyn.teleprotection_array),
        .special_protection_array = std::move(dyn.special_protection_array),
        .scheme_condition_array = std::move(dyn.scheme_condition_array),
        .scheme_action_array = std::move(dyn.scheme_action_array),
    };
    dyn.frequency_meter_array.clear();
    dyn.frequency_relay_array.clear();
    dyn.voltage_relay_array.clear();
    dyn.generator_protection_array.clear();
    dyn.ibr_protection_array.clear();
    dyn.edac_array.clear();
    dyn.edag_array.clear();
    dyn.distance_relay_array.clear();
    dyn.power_swing_array.clear();
    dyn.teleprotection_array.clear();
    dyn.special_protection_array.clear();
    dyn.scheme_condition_array.clear();
    dyn.scheme_action_array.clear();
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
  for (const auto& m : dyn.genroe_array) {
    machines.insert(m.generator);
  }
  for (const auto& m : dyn.gensae_array) {
    machines.insert(m.generator);
  }
  for (const auto& m : dyn.sixth_array) {
    machines.insert(m.generator);
  }

  pl_unique(sink, "frequency_meter_array", dyn.frequency_meter_array);
  pl_unique(sink, "frequency_relay_array", dyn.frequency_relay_array);
  pl_unique(sink, "voltage_relay_array", dyn.voltage_relay_array);
  pl_unique(sink, "generator_protection_array", dyn.generator_protection_array);
  pl_unique(sink, "ibr_protection_array", dyn.ibr_protection_array);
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
    e.range("rocof_dropout_hz_s",
            r.rocof_dropout_hz_s,
            0.0,
            k_inf,
            /*open_lo=*/false,
            /*open_hi=*/true);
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
    // reset ratio (IEC 60255-127): >= 1 for an under-voltage stage
    // (resets above the pickup), in (0, 1] for an over-voltage one
    if (pl_lower(r.mode.value_or("under")) == "over") {
      e.range("reset_ratio",
              r.reset_ratio,
              0.0,
              1.0,
              /*open_lo=*/true,
              /*open_hi=*/false);
    } else {
      e.range("reset_ratio",
              r.reset_ratio,
              1.0,
              k_inf,
              /*open_lo=*/false,
              /*open_hi=*/true);
    }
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
    e.range("f_dropout_hz",
            r.f_dropout_hz,
            0.0,
            k_inf,
            /*open_lo=*/false,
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
  for (const auto& r : dyn.ibr_protection_array) {
    const PlElement e(sink, "ibr_protection_array", r.uid, r.name);
    e.ref("generator", "generator", gens, r.generator);
    e.ref("bus", "bus", buses, r.bus);
    const auto forming = pl_lower(r.forming.value_or("gfl"));
    if (forming != "gfl" && forming != "gfm") {
      e.error("enum.forming",
              "forming",
              std::format("'{}' is not gfl | gfm", forming),
              forming);
    }
    // a curve: as many durations as levels, durations >= 0, levels > 0
    const auto curve = [&](std::string_view ft,
                           std::string_view fx,
                           const Array<Real>& t,
                           const Array<Real>& x)
    {
      if (t.size() != x.size()) {
        e.error("protection.curve",
                ft,
                std::format(
                    "{} has {} points, {} has {}", ft, t.size(), fx, x.size()));
        return;
      }
      for (std::size_t k = 0; k < t.size(); ++k) {
        e.range(ft, t[k], 0.0, k_inf, /*open_lo=*/false, /*open_hi=*/true);
        e.range(fx, x[k], 0.0, k_inf, /*open_lo=*/true, /*open_hi=*/true);
      }
    };
    curve("uv_t", "uv_v", r.uv_t, r.uv_v);
    curve("ov_t", "ov_v", r.ov_t, r.ov_v);
    curve("uf_t", "uf_hz", r.uf_t, r.uf_hz);
    curve("of_t", "of_hz", r.of_t, r.of_hz);
    e.range("rocof_hz_s",
            r.rocof_hz_s,
            0.0,
            k_inf,
            /*open_lo=*/true,
            /*open_hi=*/true);
    e.range("rocof_delay",
            r.rocof_delay,
            0.0,
            k_inf,
            /*open_lo=*/false,
            /*open_hi=*/true);
    e.range("phase_jump_deg",
            r.phase_jump_deg,
            -k_inf,
            180.0,
            /*open_lo=*/true,
            /*open_hi=*/true);
    e.range("phase_jump_tf",
            r.phase_jump_tf,
            0.0,
            k_inf,
            /*open_lo=*/true,
            /*open_hi=*/true);
    e.range("phase_jump_vmin",
            r.phase_jump_vmin,
            0.0,
            k_inf,
            /*open_lo=*/false,
            /*open_hi=*/true);
    pl_timing(e, OptReal {}, r.breaker_time);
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
    e.range("rocof_dropout_hz_s",
            r.rocof_dropout_hz_s,
            0.0,
            k_inf,
            /*open_lo=*/false,
            /*open_hi=*/true);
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
    e.range("rocof_dropout_hz_s",
            r.rocof_dropout_hz_s,
            0.0,
            k_inf,
            /*open_lo=*/false,
            /*open_hi=*/true);
    e.range("p_mw", r.p_mw, 0.0, k_inf, /*open_lo=*/true, /*open_hi=*/true);
    e.range(
        "fraction", r.fraction, 0.0, 1.0, /*open_lo=*/true, /*open_hi=*/false);
    pl_timing(e, r.delay, r.breaker_time);
  }
  validate_impedance_protections(sink, view, lines);
  validate_special_protections(
      sink, view, buses, lines, gens, demands, machines);
}

}  // namespace gtopt::stab
