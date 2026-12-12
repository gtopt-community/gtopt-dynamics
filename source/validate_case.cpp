// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      validate_case.cpp
 * @brief     Tier-1 semantic validation of a stability case
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 */

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <flat_map>
#include <flat_set>
#include <format>
#include <iterator>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <gtopt/validation/check_runner.hpp>
#include <gtopt_stability/models/model_registry.hpp>
#include <gtopt_stability/network_util.hpp>
#include <gtopt_stability/protection_library.hpp>
#include <gtopt_stability/validate_case.hpp>

namespace gtopt::stab
{

void add_finding(ValidationResult& r,
                 Severity severity,
                 std::string_view rule,
                 std::string_view array,
                 Uid uid,
                 std::string_view name,
                 std::string_view field,
                 std::string value,
                 std::string_view message)
{
  r.add(Diagnostic {
      .severity = severity,
      .meta =
          DiagnosticMeta {
              .rule = std::string {rule},
              .element_class = std::string {array},
              .uid =
                  uid == unknown_uid ? std::string {} : std::format("{}", uid),
              .name = std::string {name},
              .field = std::string {field},
              .value = std::move(value),
          },
      .message = std::format("{}[uid={} '{}'].{}: {} [{}]",
                             array,
                             uid,
                             name,
                             field,
                             message,
                             rule),
  });
}

std::size_t count_rule(const ValidationResult& r, std::string_view rule)
{
  const auto in = [rule](const std::vector<DiagnosticMeta>& m)
  {
    return static_cast<std::size_t>(
        std::ranges::count(m, rule, &DiagnosticMeta::rule));
  };
  return in(r.error_meta) + in(r.warning_meta);
}

std::string error_text(const ValidationResult& r)
{
  std::string out;
  for (const auto& e : r.errors) {
    if (!out.empty()) {
      out += '\n';
    }
    out += e;
  }
  return out;
}

ValidationResult load_error_result(std::string message)
{
  ValidationResult r;
  r.add_error(std::move(message),
              DiagnosticMeta {.family = "load", .rule = "load.parse"});
  return r;
}

namespace
{

std::string vc_lower(std::string_view s)
{
  std::string out(s);
  std::ranges::transform(
      out,
      out.begin(),
      [](unsigned char c)
      { return static_cast<char>(c >= 'A' && c <= 'Z' ? c - 'A' + 'a' : c); });
  return out;
}

/// The checks of one element: each finding names the array, the
/// element's uid and name, the field, the value and the rule.
class Element
{
public:
  Element(ValidationResult& sink,
          std::string_view array,
          Uid uid,
          std::string_view name)
      : m_sink_(&sink)
      , m_array_(array)
      , m_uid_(uid)
      , m_name_(name)
  {
  }

  void report(Severity s,
              std::string_view rule,
              std::string_view field,
              std::string value,
              std::string_view message) const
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
  void error(std::string_view rule,
             std::string_view field,
             std::string_view message,
             std::string value = {}) const
  {
    report(Severity::error, rule, field, std::move(value), message);
  }
  void warning(std::string_view rule,
               std::string_view field,
               std::string_view message,
               std::string value = {}) const
  {
    report(Severity::warning, rule, field, std::move(value), message);
  }

  /// False (and an error) when v is NaN or Inf.
  [[nodiscard]] bool finite(std::string_view field, double v) const
  {
    if (std::isfinite(v)) {
      return true;
    }
    error("range.finite",
          field,
          std::format("{} is not a finite number", v),
          std::format("{}", v));
    return false;
  }
  [[nodiscard]] bool finite(std::string_view field, const OptReal& v) const
  {
    return !v || finite(field, *v);
  }
  /// An error when v is NaN or Inf.
  void require_finite(std::string_view field, double v) const
  {
    (void)finite(field, v);
  }
  void require_finite(std::string_view field, const OptReal& v) const
  {
    (void)finite(field, v);
  }
  /// v > 0 (and finite).
  void positive(std::string_view field, double v) const
  {
    if (finite(field, v) && !(v > 0.0)) {
      error("range.positive",
            field,
            std::format("{} must be > 0", v),
            std::format("{}", v));
    }
  }
  void positive(std::string_view field, const OptReal& v) const
  {
    if (v) {
      positive(field, *v);
    }
  }
  /// v >= 0 (and finite).
  void non_negative(std::string_view field, double v) const
  {
    if (finite(field, v) && v < 0.0) {
      error("range.non_negative",
            field,
            std::format("{} must be >= 0", v),
            std::format("{}", v));
    }
  }
  void non_negative(std::string_view field, const OptReal& v) const
  {
    if (v) {
      non_negative(field, *v);
    }
  }
  /// a >= b, both finite: an ordering whose equality is a legal
  /// degenerate model (X'd = X''d: no subtransient effect, X_q = X'_q: no
  /// q-axis transient, T' = T'': no separation of the two time scales).
  /// PSS/E and PowerFactory accept these data (WECC 179 has X_q = X'_q).
  void greater_eq(std::string_view fa,
                  double a,
                  std::string_view fb,
                  double b) const
  {
    if (std::isfinite(a) && std::isfinite(b) && !(a >= b)) {
      error("range.order",
            fa,
            std::format("{} must be >= {} = {}", a, fb, b),
            std::format("{}", a));
    }
  }
  /// a > b, both finite: only where equality makes the model singular or
  /// undefined (X''d = X_l divides by zero in the GENROU flux split;
  /// E2 = E1 leaves the saturation curve undefined).
  void greater(std::string_view fa,
               double a,
               std::string_view fb,
               double b) const
  {
    if (std::isfinite(a) && std::isfinite(b) && !(a > b)) {
      error("range.order",
            fa,
            std::format("{} must be > {} = {}", a, fb, b),
            std::format("{}", a));
    }
  }
  /// lo <= hi, both finite (limiter bounds; lo = hi is a fixed output).
  void bounds(std::string_view flo,
              double lo,
              std::string_view fhi,
              double hi) const
  {
    if (finite(flo, lo) && finite(fhi, hi) && !(lo <= hi)) {
      error("range.bounds",
            flo,
            std::format("{} must be <= {} = {}", lo, fhi, hi),
            std::format("{}", lo));
    }
  }
  /// A swing form name, when given.
  void swing(const OptName& s) const
  {
    if (s && *s != "pss_e" && *s != "torque" && *s != "power") {
      error("enum.swing",
            "swing",
            std::format("'{}' is not pss_e | torque | power", *s),
            *s);
    }
  }

private:
  ValidationResult* m_sink_;
  std::string_view m_array_;
  Uid m_uid_;
  std::string_view m_name_;
};

/// T' >= T'' of one machine axis.  X'' = X' is PSS/E's "no damper"
/// (dyr files then give T'' = 999 or another placeholder): the damper
/// state decouples exactly (its weights (X' - X'')/(X' - Xl)^2 and
/// (X'' - Xl)/(X' - Xl) are 0 and 1), so T'' only has to be positive
/// and a T' < T'' is a warning, not an error.
void damper_order(const Element& e,
                  std::string_view ftp,
                  double tp,
                  std::string_view ftpp,
                  double tpp,
                  double xp,
                  double xpp)
{
  if (!(std::isfinite(tp) && std::isfinite(tpp)) || tp >= tpp) {
    return;
  }
  if (xp == xpp) {
    e.warning("degenerate.damper",
              ftpp,
              std::format("{} = {} > {} = {}, but X'' = X' = {}: no damper "
                          "winding on this axis, {} is not used",
                          ftpp,
                          tpp,
                          ftp,
                          tp,
                          xp,
                          ftpp),
              std::format("{}", tpp));
    return;
  }
  e.greater_eq(ftp, tp, ftpp, tpp);
}

/// Duplicate uids of one array.
template<typename T>
void vc_unique_uids(ValidationResult& sink,
                    std::string_view array,
                    const Array<T>& a)
{
  std::flat_set<Uid> seen;
  for (const auto& e : a) {
    if (!seen.insert(e.uid).second) {
      Element(sink, array, e.uid, e.name)
          .error(
              "unique.uid", "uid", "duplicate uid", std::format("{}", e.uid));
    }
  }
}

/// Uid -> position of an array (the first one on duplicates).
template<typename T>
std::flat_map<Uid, std::size_t> vc_index(const Array<T>& a)
{
  std::flat_map<Uid, std::size_t> m;
  for (std::size_t i = 0; i < a.size(); ++i) {
    m.try_emplace(a[i].uid, i);
  }
  return m;
}

/// `suspect.ra` warns above this stator resistance [p.u. machine base].
constexpr double k_ra_suspect = 0.05;

/// `unmodeled_share` warns above this share of the scheduled MW.
constexpr double k_unmodeled_share_warn = 0.2;

struct MachineInfo
{
  int models {0};  ///< machine models naming the generator
  bool infinite {false};  ///< GENCLS with H = 0
  bool converter {false};  ///< REGC_A (no rotor: no exciter / governor)
  int exciters {0};
  int governors {0};
  int pss {0};
};

class CaseValidator
{
public:
  CaseValidator(const CaseView& v, ValidationResult& sink)
      : m_nc_(&v.net)
      , m_dyn_(&v.dyn)
      , m_opts_(&v.opts)
      , m_sink_(&sink)
      , m_bus_(vc_index(v.net.bus_array))
      , m_line_(vc_index(v.net.line_array))
      , m_gen_(vc_index(v.net.generator_array))
      , m_demand_(vc_index(v.net.demand_array))
      , m_machine_(v.net.generator_array.size())
  {
    // machine models per generator (pure: the families diagnose)
    const auto count = [&](Uid gen, bool infinite)
    {
      if (const auto it = m_gen_.find(gen); it != m_gen_.end()) {
        auto& m = m_machine_[it->second];
        ++m.models;
        m.infinite = m.infinite || infinite;
      }
    };
    for (const auto& p : m_dyn_->gencls_array) {
      // infinite_inertia keeps a device (with states), h = 0 alone none
      count(p.generator, p.h == 0.0 && !p.infinite_inertia.value_or(false));
    }
    for (const auto& p : m_dyn_->genrou_array) {
      count(p.generator, false);
    }
    for (const auto& p : m_dyn_->gensal_array) {
      count(p.generator, false);
    }
    for (const auto& p : m_dyn_->sixth_array) {
      count(p.generator, false);
    }
    for (const auto& p : m_dyn_->csvgn1_array) {
      count(p.generator, false);
    }
    for (const auto& p : m_dyn_->regca_array) {
      count(p.generator, false);
      if (const auto it = m_gen_.find(p.generator); it != m_gen_.end()) {
        m_machine_[it->second].converter = true;
      }
    }
  }

  // ---- network ---------------------------------------------------------
  void network()
  {
    const auto& o = m_nc_->options;
    const Element opt(*m_sink_, "options", unknown_uid, o.name.value_or(""));
    opt.positive("s_base", o.s_base);
    opt.positive("f_base", o.f_base);

    vc_unique_uids(*m_sink_, "bus_array", m_nc_->bus_array);
    vc_unique_uids(*m_sink_, "line_array", m_nc_->line_array);
    vc_unique_uids(*m_sink_, "generator_array", m_nc_->generator_array);
    vc_unique_uids(*m_sink_, "demand_array", m_nc_->demand_array);
    if (m_nc_->bus_array.empty()) {
      Element(*m_sink_, "bus_array", unknown_uid, "")
          .error("count.bus", "uid", "the case has no bus");
    }
    for (const auto& b : m_nc_->bus_array) {
      const Element e(*m_sink_, "bus_array", b.uid, b.name);
      if (b.type) {
        const auto t = vc_lower(*b.type);
        if (t != "slack" && t != "pv" && t != "pq") {
          e.error("enum.bus_type",
                  "type",
                  std::format("'{}' is not slack | pv | pq", *b.type));
        }
      }
      e.require_finite("voltage", b.voltage);
      e.positive("vm", b.vm);
      e.require_finite("va_deg", b.va_deg);
      if (b.vm.has_value() != b.va_deg.has_value()) {
        e.error("range.operating_point",
                b.vm ? "va_deg" : "vm",
                "give both vm and va_deg (the operating point's voltage)");
      }
      e.require_finite("g_shunt", b.g_shunt);
      e.require_finite("b_shunt", b.b_shunt);
    }
    islands();
    for (const auto& l : m_nc_->line_array) {
      const Element e(*m_sink_, "line_array", l.uid, l.name);
      const bool a = bus_ref(e, "bus_a", l.bus_a);
      const bool b = bus_ref(e, "bus_b", l.bus_b);
      if (a && b && l.bus_a == l.bus_b) {
        e.error("ref.loop",
                "bus_b",
                std::format("{} equals bus_a (a loop)", l.bus_b));
      }
      const bool fr = e.finite("r", l.r);
      const bool fx = e.finite("x", l.x);
      if (fr && fx && zero_impedance(l) && !m_nc_->options.zero_impedance) {
        e.error("range.impedance",
                "x",
                "zero series impedance (|z| < 1e-9 p.u.): set "
                "options.zero_impedance (floor | open)");
      }
      if (fr && l.r < 0.0) {
        e.warning("range.sign", "r", std::format("{} is negative", l.r));
      }
      e.require_finite("b", l.b);
      e.positive("tap", l.tap);
      e.require_finite("shift", l.shift);
    }
    for (const auto& g : m_nc_->generator_array) {
      const Element e(*m_sink_, "generator_array", g.uid, g.name);
      (void)bus_ref(e, "bus", g.bus);
      e.require_finite("pgen", g.pgen);
      e.require_finite("qgen", g.qgen);
      e.positive("v_set", g.v_set);
      e.require_finite("qmin", g.qmin);
      e.require_finite("qmax", g.qmax);
      if (g.qmin && g.qmax && *g.qmin > *g.qmax) {
        e.error("range.bounds",
                "qmin",
                std::format("qmin {} > qmax {}", *g.qmin, *g.qmax));
      }
    }
    for (const auto& d : m_nc_->demand_array) {
      const Element e(*m_sink_, "demand_array", d.uid, d.name);
      (void)bus_ref(e, "bus", d.bus);
      e.require_finite("p", d.p);
      e.require_finite("q", d.q);
    }
  }

  /// One slack per island (connected component of the energised
  /// lines): two slack buses in one island is an error; an island with
  /// none takes its largest voltage-holding unit's bus (a warning), and
  /// one with no such unit has no source (an error).
  void islands()
  {
    const auto& nc = *m_nc_;
    const Element opt(*m_sink_, "options", unknown_uid, "");
    const auto mode = zero_impedance_mode(nc.options);
    if (!mode) {
      opt.error("enum.zero_impedance", "zero_impedance", mode.error());
      return;
    }
    if (nc.bus_array.empty()) {
      return;
    }
    const auto isl = bus_islands(nc, *mode);
    const auto ni = static_cast<std::size_t>(isl.count);
    std::vector<int> slacks(ni, 0);
    std::vector<int> holders(ni, 0);
    std::vector<std::size_t> first(ni, nc.bus_array.size());
    std::vector<int> size(ni, 0);
    for (std::size_t i = 0; i < nc.bus_array.size(); ++i) {
      const auto k = static_cast<std::size_t>(isl.of_bus[i]);
      first[k] = std::min(first[k], i);
      ++size[k];
      const auto& t = nc.bus_array[i].type;
      if (t && vc_lower(*t) == "slack") {
        ++slacks[k];
      }
    }
    for (const auto& g : nc.generator_array) {
      const auto it = std::ranges::find(nc.bus_array, g.bus, &StabBus::uid);
      if (it == nc.bus_array.end() || !g.v_set) {
        continue;
      }
      if (it->type && vc_lower(*it->type) == "pq") {
        continue;
      }
      const auto i = static_cast<std::size_t>(it - nc.bus_array.begin());
      ++holders[static_cast<std::size_t>(isl.of_bus[i])];
    }
    for (std::size_t k = 0; k < ni; ++k) {
      const auto& b = nc.bus_array[first[k]];
      const Element e(*m_sink_, "bus_array", b.uid, b.name);
      if (slacks[k] > 1) {
        e.error("count.slack",
                "type",
                std::format("{} buses of type 'slack' in the island of {} "
                            "buses of this bus (one per island)",
                            slacks[k],
                            size[k]),
                std::format("{}", slacks[k]));
      } else if (slacks[k] == 0 && holders[k] == 0) {
        e.error("count.slack",
                "type",
                std::format("the island of {} buses of this bus has no slack "
                            "bus and no voltage-holding generator",
                            size[k]),
                "0");
      } else if (slacks[k] == 0) {
        e.warning("slack.auto",
                  "type",
                  std::format("the island of {} buses of this bus has no "
                              "slack bus: its largest voltage-holding "
                              "generator's bus takes it",
                              size[k]));
      }
    }
  }

  [[nodiscard]] bool bus_ref(const Element& e,
                             std::string_view field,
                             Uid uid) const
  {
    if (!m_bus_.contains(uid)) {
      e.error("ref.bus", field, std::format("bus uid {} does not exist", uid));
      return false;
    }
    return true;
  }

  // ---- machines ----------------------------------------------------------
  /// The generator a machine model animates; nullptr (and an error) when
  /// it does not exist.
  MachineInfo* machine_ref(const Element& e, Uid gen)
  {
    const auto it = m_gen_.find(gen);
    if (it == m_gen_.end()) {
      e.error("ref.generator",
              "generator",
              std::format("generator uid {} does not exist", gen));
      return nullptr;
    }
    return &m_machine_[it->second];
  }

  static void machine_common(const Element& e,
                             const OptReal& mbase,
                             const OptReal& cosn,
                             const OptReal& d,
                             const OptReal& ra,
                             const OptName& swing)
  {
    e.positive("mbase", mbase);
    e.positive("cosn", cosn);
    if (cosn && std::isfinite(*cosn) && *cosn > 1.0) {
      e.error("range.max",
              "cosn",
              std::format("{} is a power factor above 1", *cosn),
              std::format("{}", *cosn));
    }
    e.require_finite("d", d);
    if (d && std::isfinite(*d) && *d < 0.0) {
      e.warning("range.sign", "d", std::format("{} is negative damping", *d));
    }
    e.non_negative("ra", ra);
    e.swing(swing);
  }

  /// A suspect stator resistance (warning): ra above 0.05 p.u. machine
  /// base (typical ra is 0.001 to 0.01), or not below the reactance the
  /// stator current sees (X''d, X'd of the classical model): a swapped or
  /// mistyped field.
  static void ra_suspect(const Element& e,
                         const OptReal& ra,
                         std::string_view xname,
                         double x)
  {
    if (!ra || !std::isfinite(*ra) || *ra <= 0.0) {
      return;
    }
    if (*ra > k_ra_suspect) {
      e.warning(
          "suspect.ra",
          "ra",
          std::format(
              "{} p.u. is a large stator resistance (> {})", *ra, k_ra_suspect),
          std::format("{}", *ra));
    } else if (std::isfinite(x) && *ra >= x) {
      e.warning("suspect.ra",
                "ra",
                std::format("{} p.u. is not below {} = {}", *ra, xname, x),
                std::format("{}", *ra));
    }
  }

  void machines()
  {
    vc_unique_uids(*m_sink_, "gencls_array", m_dyn_->gencls_array);
    vc_unique_uids(*m_sink_, "genrou_array", m_dyn_->genrou_array);
    vc_unique_uids(*m_sink_, "gensal_array", m_dyn_->gensal_array);
    vc_unique_uids(*m_sink_, "sixth_array", m_dyn_->sixth_array);
    for (const auto& p : m_dyn_->gencls_array) {
      const Element e(*m_sink_, "gencls_array", p.uid, p.name);
      (void)machine_ref(e, p.generator);
      machine_common(e, p.mbase, p.cosn, p.d, p.ra, p.swing);
      ra_suspect(e, p.ra, "xdp", p.xdp);
      e.non_negative("h", p.h);  // 0 = infinite bus
      e.positive("xdp", p.xdp);
      // two meanings of "H = 0": gtopt's fixed terminal voltage (xdp
      // unused) and PSS/E's infinite-inertia EMF behind xdp
      const bool inf_inertia = p.infinite_inertia.value_or(false);
      if (p.h == 0.0 && !inf_inertia
          && (p.xdp > 1e-3 || p.ra.value_or(0.0) > 0.0))
      {
        e.warning("semantics.infinite_bus",
                  "h",
                  std::format("h = 0 with a source impedance (xdp = {}): "
                              "gtopt holds the terminal voltage and ignores "
                              "it; for PSS/E's H = 0 (an EMF of infinite "
                              "inertia behind xdp) set infinite_inertia: true",
                              p.xdp),
                  "0");
      }
      if (inf_inertia && p.h > 0.0) {
        e.warning("ignored.h",
                  "h",
                  "infinite_inertia: true, h is not used",
                  std::format("{}", p.h));
      }
    }
    for (const auto& p : m_dyn_->genrou_array) {
      const Element e(*m_sink_, "genrou_array", p.uid, p.name);
      (void)machine_ref(e, p.generator);
      machine_common(e, p.mbase, p.cosn, p.d, p.ra, p.swing);
      ra_suspect(e, p.ra, "xdpp", p.xdpp);
      e.positive("h", p.h);
      e.positive("td0pp", p.td0pp);
      e.positive("tq0pp", p.tq0pp);
      // X'' = X' is PSS/E's "no damper" (dyr files then carry T'' = 999):
      // the damper state decouples exactly, its T'' does not matter
      damper_order(e, "td0p", p.td0p, "td0pp", p.td0pp, p.xdp, p.xdpp);
      damper_order(e, "tq0p", p.tq0p, "tq0pp", p.tq0pp, p.xqp, p.xdpp);
      e.non_negative("xl", p.xl);
      // xd >= xdp >= xdpp > xl (equal: no transient / subtransient
      // effect; xdpp = xl divides by zero in (X''d − Xl)/(X'd − Xl))
      e.greater_eq("xd", p.xd, "xdp", p.xdp);
      e.greater_eq("xdp", p.xdp, "xdpp", p.xdpp);
      e.greater("xdpp", p.xdpp, "xl", p.xl);
      e.greater_eq("xq", p.xq, "xqp", p.xqp);
      // the stator takes X''q = X''d (PSS/E GENROU requires it)
      e.greater_eq("xqp", p.xqp, "xdpp", p.xdpp);
      e.non_negative("s10", p.s10);
      e.non_negative("s12", p.s12);
      saturation(e, p.s10, p.s12);
    }
    for (const auto& p : m_dyn_->gensal_array) {
      const Element e(*m_sink_, "gensal_array", p.uid, p.name);
      (void)machine_ref(e, p.generator);
      machine_common(e, p.mbase, p.cosn, p.d, p.ra, p.swing);
      ra_suspect(e, p.ra, "xdpp", p.xdpp);
      e.positive("h", p.h);
      e.positive("td0pp", p.td0pp);
      e.positive("tq0pp", p.tq0pp);
      damper_order(e, "td0p", p.td0p, "td0pp", p.td0pp, p.xdp, p.xdpp);
      e.non_negative("xl", p.xl);
      e.greater_eq("xd", p.xd, "xdp", p.xdp);
      e.greater_eq("xdp", p.xdp, "xdpp", p.xdpp);
      e.greater("xdpp", p.xdpp, "xl", p.xl);
      // q axis: subtransient only (X''q = X''d); xq = xdpp: no q-axis
      // subtransient effect
      e.greater_eq("xq", p.xq, "xdpp", p.xdpp);
      e.non_negative("s10", p.s10);
      e.non_negative("s12", p.s12);
      saturation(e, p.s10, p.s12);
    }
    for (const auto& p : m_dyn_->sixth_array) {
      const Element e(*m_sink_, "sixth_array", p.uid, p.name);
      (void)machine_ref(e, p.generator);
      machine_common(e, p.mbase, p.cosn, p.d, OptReal {}, p.swing);
      e.positive("h", p.h);
      e.positive("td0pp", p.td0pp);
      e.positive("tq0pp", p.tq0pp);
      // Anderson-Fouad: no (X − X') denominators, every equality is a
      // legal degenerate axis
      e.greater_eq("td0p", p.td0p, "td0pp", p.td0pp);
      e.greater_eq("tq0p", p.tq0p, "tq0pp", p.tq0pp);
      e.positive("xdpp", p.xdpp);
      e.greater_eq("xd", p.xd, "xdp", p.xdp);
      e.greater_eq("xdp", p.xdp, "xdpp", p.xdpp);
      e.greater_eq("xq", p.xq, "xqp", p.xqp);
      e.greater_eq("xqp", p.xqp, "xdpp", p.xdpp);
    }
    // one model per generator; a generator without one is the slack's
    // infinite bus
    for (std::size_t g = 0; g < m_machine_.size(); ++g) {
      const auto& gen = m_nc_->generator_array[g];
      const Element e(*m_sink_, "generator_array", gen.uid, gen.name);
      if (m_machine_[g].models > 1) {
        e.error(
            "unique.machine_model",
            "uid",
            std::format("{} machine models name this generator (one allowed)",
                        m_machine_[g].models));
      }
      if (m_machine_[g].models == 0 && !on_slack(gen.bus)
          && unmodeled_is_error())
      {
        e.error("ref.machine_model",
                "uid",
                "no machine model (only the slack bus may be an infinite "
                "bus; options.unmodeled_generator selects a fixed injection)");
      }
    }
    unmodeled_share();
  }

  /// Share of the scheduled generation (MW) that `constant_power`
  /// turns into fixed P and Q injections.  Those units hold their
  /// voltage in the load flow (PV) but give no voltage support in the
  /// simulation: above `k_unmodeled_share_warn` the operating point can
  /// be statically unstable (the CEN SEN flat run, 65 %: a real
  /// eigenvalue +1.28 /s with machines without AVR).
  void unmodeled_share()
  {
    const auto& u = m_dyn_->options.unmodeled_generator;
    if (!u || vc_lower(*u) != "constant_power") {
      return;
    }
    double total = 0.0;
    double unmodeled = 0.0;
    int count = 0;
    for (std::size_t g = 0; g < m_machine_.size(); ++g) {
      const auto& gen = m_nc_->generator_array[g];
      const double p = std::max(gen.pgen, 0.0);
      total += p;
      if (m_machine_[g].models == 0 && !on_slack(gen.bus)) {
        unmodeled += p;
        ++count;
      }
    }
    if (total <= 0.0 || unmodeled <= k_unmodeled_share_warn * total) {
      return;
    }
    const Element opt(*m_sink_, "options", unknown_uid, "");
    opt.warning(
        "share.unmodeled_constant_power",
        "unmodeled_generator",
        std::format(
            "{} unmodeled generators carry {:.0f} of {:.0f} MW ({:.0f} %) as "
            "constant-power injections: they give no voltage support in the "
            "simulation and the operating point may be statically unstable; "
            "use constant_current until inverter (REGC_A) or machine models "
            "exist for them",
            count,
            unmodeled,
            total,
            100.0 * unmodeled / total),
        std::format("{:.3f}", unmodeled / total));
  }

  // ---- converters (inverter-based resources) -----------------------------
  /// The checks REEC_A and REEC_B share: the converter reference (one
  /// electrical control per REGC_A, `per_gen` counts both arrays), the
  /// flags, the time constants and the limits.
  template<typename P>
  void reec_common(const Element& e,
                   const P& p,
                   std::string_view model,
                   std::flat_map<Uid, int>& per_gen)
  {
    const auto* m = machine_ref(e, p.generator);
    if (m != nullptr && !m->converter) {
      e.error(
          "ref.converter",
          "generator",
          std::format("generator uid {} has no REGC_A converter", p.generator));
    }
    if (++per_gen[p.generator] == 2) {
      e.error("ref.duplicate_controller",
              "generator",
              std::format("generator uid {} has two electrical controls "
                          "(REEC_A / REEC_B records), this one a {}",
                          p.generator,
                          model));
    }
    for (const auto& [f, v] : {std::pair {"pfflag", p.pfflag},
                               std::pair {"vflag", p.vflag},
                               std::pair {"qflag", p.qflag},
                               std::pair {"pqflag", p.pqflag}})
    {
      if (v && *v != 0 && *v != 1) {
        e.error(std::format("enum.{}", f),
                f,
                std::format("{} is not 0 | 1", *v),
                std::format("{}", *v));
      }
    }
    // the lags of the graph need T > 0 (no pass-through form)
    e.positive("trv", p.trv);
    e.positive("tp", p.tp);
    e.positive("tiq", p.tiq);
    e.positive("tpord", p.tpord);
    e.positive("tpfilt", p.tpfilt);
    e.positive("imax", p.imax);
    e.non_negative("kqv", p.kqv);
    e.bounds("vdip", p.vdip, "vup", p.vup);
    e.bounds("dbd1", p.dbd1, "dbd2", p.dbd2);
    e.bounds("iql1", p.iql1, "iqh1", p.iqh1);
    e.bounds("qmin", p.qmin, "qmax", p.qmax);
    e.bounds("vmin", p.vmin, "vmax", p.vmax);
    e.bounds("pmin", p.pmin, "pmax", p.pmax);
    if (p.dpmin > 0.0 || p.dpmax < 0.0) {
      e.error("range.bounds", "dpmin", "needs dPmin <= 0 <= dPmax");
    }
    // Vref0 = 0: the initial filtered voltage (PSS/E)
    if (std::isfinite(p.vref0) && p.vref0 != 0.0 && p.vref0 < 0.5) {
      e.warning("range.vref0",
                "vref0",
                std::format("{} p.u. is an unusually low voltage reference "
                            "of the dip injection (0 means the initial "
                            "voltage)",
                            p.vref0),
                std::format("{}", p.vref0));
    }
    e.non_negative("t_track", p.t_track);
    e.non_negative("exit_hyst", p.exit_hyst);
    if (const auto rc = p.rate_convention.value_or("wecc");
        rc != "wecc" && rc != "andes")
    {
      e.error("enum.rate_convention",
              "rate_convention",
              std::format("'{}' is not wecc | andes", rc),
              rc);
    }
    for (const auto& [f, x] : {std::pair {"kqp", p.kqp},
                               std::pair {"kqi", p.kqi},
                               std::pair {"kvp", p.kvp},
                               std::pair {"kvi", p.kvi}})
    {
      e.require_finite(f, x);
    }
  }

  /// REEC_A / REEC_B electrical controls: on a REGC_A, one per converter.
  void reec()
  {
    vc_unique_uids(*m_sink_, "reeca_array", m_dyn_->reeca_array);
    vc_unique_uids(*m_sink_, "reecb_array", m_dyn_->reecb_array);
    const bool thld_error = m_dyn_->options.reec_thld.value_or("") == "error";
    std::flat_map<Uid, int> per_gen;
    for (const auto& p : m_dyn_->reeca_array) {
      const Element e(*m_sink_, "reeca_array", p.uid, p.name);
      reec_common(e, p, "REEC_A", per_gen);
      if (p.pflag && *p.pflag != 0 && *p.pflag != 1) {
        e.error("enum.pflag",
                "pflag",
                std::format("{} is not 0 | 1", *p.pflag),
                std::format("{}", *p.pflag));
      }
      if (p.pflag.value_or(0) == 1) {
        e.error("model.unsupported",
                "pflag",
                "PFLAG = 1 (Pref times the drive-train speed) needs a drive "
                "train model, which is not implemented",
                "1");
      }
      e.require_finite("vref1", p.vref1);
      // the VDL tables: voltages non-decreasing
      const std::array vq {p.vq1, p.vq2, p.vq3, p.vq4};
      const std::array vp {p.vp1, p.vp2, p.vp3, p.vp4};
      for (std::size_t k = 1; k < 4; ++k) {
        e.greater_eq(std::format("vq{}", k + 1),
                     vq[k],
                     std::format("vq{}", k),
                     vq[k - 1]);
        e.greater_eq(std::format("vp{}", k + 1),
                     vp[k],
                     std::format("vp{}", k),
                     vp[k - 1]);
      }
      // Thld / Thld2: not modelled, treated as 0 (docs/model-blocks.md)
      for (const auto& [f, v] :
           {std::pair {"thld", p.thld}, std::pair {"thld2", p.thld2}})
      {
        if (v && *v != 0.0) {
          const auto msg = std::format(
              "{} = {} s is not modelled, treated as 0: a documented "
              "difference with PSS/E (options.reec_thld = error refuses it)",
              f,
              *v);
          if (thld_error) {
            e.error("model.unsupported", f, msg, std::format("{}", *v));
          } else {
            e.warning("ignored.thld", f, msg, std::format("{}", *v));
          }
        }
      }
    }
    for (const auto& p : m_dyn_->reecb_array) {
      const Element e(*m_sink_, "reecb_array", p.uid, p.name);
      reec_common(e, p, "REEC_B", per_gen);
    }
  }

  /// The bus uid of a load-flow generator (unknown_uid: none).
  [[nodiscard]] Uid generator_bus(Uid gen) const
  {
    const auto& ga = m_nc_->generator_array;
    const auto it = std::ranges::find(ga, gen, &StabGenerator::uid);
    return it == ga.end() ? unknown_uid : it->bus;
  }

  /// REPC_A plant controllers: the REECs they drive (each by one REPC at
  /// most, warned across islands), the regulated bus, the measured line
  /// and its end, the flags and the time constants.
  void repc()
  {
    vc_unique_uids(*m_sink_, "repca_array", m_dyn_->repca_array);
    // REEC record uid -> its generator
    std::flat_map<Uid, Uid> reec_gen;
    for (const auto& r : m_dyn_->reeca_array) {
      reec_gen.emplace(r.uid, r.generator);
    }
    for (const auto& r : m_dyn_->reecb_array) {
      reec_gen.emplace(r.uid, r.generator);
    }
    std::optional<Islands> isl;
    if (const auto mode = zero_impedance_mode(m_nc_->options); mode) {
      isl = bus_islands(*m_nc_, *mode);
    }
    const auto island = [&](Uid bus) -> int
    {
      const auto it = m_bus_.find(bus);
      return isl && it != m_bus_.end() ? isl->of_bus[it->second] : -1;
    };
    std::flat_map<Uid, std::pair<Uid, std::string>> driven;  // REEC -> REPC
    for (const auto& p : m_dyn_->repca_array) {
      const Element e(*m_sink_, "repca_array", p.uid, p.name);
      const auto* m = machine_ref(e, p.generator);
      if (m != nullptr && !m->converter) {
        e.error("ref.converter",
                "generator",
                std::format("generator uid {} has no REGC_A converter",
                            p.generator));
      }
      // the REECs: named, or those of its own generator
      std::vector<Uid> targets(p.reec.begin(), p.reec.end());
      if (targets.empty()) {
        for (const auto& [u, g] : reec_gen) {
          if (g == p.generator) {
            targets.push_back(u);
          }
        }
        if (targets.empty() && m != nullptr) {
          e.error("ref.reec",
                  "reec",
                  std::format("no REEC_A / REEC_B on generator uid {} to "
                              "drive (name them in 'reec')",
                              p.generator));
        }
      }
      const Uid own_bus = generator_bus(p.generator);
      for (const Uid u : targets) {
        const auto it = reec_gen.find(u);
        if (it == reec_gen.end()) {
          e.error("ref.reec",
                  "reec",
                  std::format("uid {} is no REEC_A / REEC_B record", u),
                  std::format("{}", u));
          continue;
        }
        if (const auto [d, fresh] =
                driven.try_emplace(u, std::pair {p.uid, p.name});
            !fresh)
        {
          e.error("ref.duplicate_controller",
                  "reec",
                  std::format("REEC uid {} is already driven by REPC_A '{}' "
                              "(uid {}): one plant controller per unit",
                              u,
                              d->second.second,
                              d->second.first),
                  std::format("{}", u));
        }
        const int ia = island(own_bus);
        const int ib = island(generator_bus(it->second));
        if (ia >= 0 && ib >= 0 && ia != ib) {
          e.warning("topology.island",
                    "reec",
                    std::format("REEC uid {} (generator {}) is on another "
                                "island than generator {}",
                                u,
                                it->second,
                                p.generator),
                    std::format("{}", u));
        }
      }
      if (const auto share = p.share.value_or("equal");
          share != "equal" && share != "init")
      {
        e.error("enum.share",
                "share",
                std::format("'{}' is not equal | init", share),
                share);
      }
      for (const auto& [f, v] : {std::pair {"vcflag", p.vcflag},
                                 std::pair {"refflag", p.refflag},
                                 std::pair {"fflag", p.fflag}})
      {
        if (v && *v != 0 && *v != 1) {
          e.error(std::format("enum.{}", f),
                  f,
                  std::format("{} is not 0 | 1", *v),
                  std::format("{}", *v));
        }
      }
      // the regulated bus, the measured line and its end
      Uid busr = p.busr.value_or(0);
      if (busr != 0) {
        (void)bus_ref(e, "busr", busr);
      } else {
        busr = own_bus;
      }
      const auto& la = m_nc_->line_array;
      const auto lit = std::ranges::find(la, p.line, &StabLine::uid);
      if (lit == la.end()) {
        e.error("ref.line",
                "line",
                std::format("line uid {} does not exist (REPC_A needs the "
                            "measured line)",
                            p.line),
                std::format("{}", p.line));
      } else {
        Uid end = p.line_end.value_or(0);
        if (end != 0 && end != lit->bus_a && end != lit->bus_b) {
          e.error("ref.line_end",
                  "line_end",
                  std::format("bus uid {} is not an end of line {} ({} - {})",
                              end,
                              p.line,
                              lit->bus_a,
                              lit->bus_b),
                  std::format("{}", end));
        } else {
          if (end == 0) {
            end = lit->bus_a;
          }
          if (busr != unknown_uid && end != busr) {
            e.warning("topology.measurement",
                      "line_end",
                      std::format("the regulated bus {} is not the measured "
                                  "end {} of line {}: Vcomp uses V of bus {} "
                                  "and the current at bus {} (OpenIPSL / "
                                  "PSS/E assume one point)",
                                  busr,
                                  end,
                                  p.line,
                                  busr,
                                  end),
                      std::format("{}", end));
          }
        }
      }
      if (p.refflag.value_or(1) == 0 && p.vref != 0.0) {
        e.warning("ignored.vref",
                  "vref",
                  "vref is the plant voltage setpoint: ignored with "
                  "refflag = 0 (Q control)",
                  std::format("{}", p.vref));
      }
      e.positive("tfltr", p.tfltr);
      e.positive("tfv", p.tfv);
      e.non_negative("tft", p.tft);
      e.positive("tp", p.tp);
      e.positive("tg", p.tg);
      e.positive("tf_meter", p.tf_meter);
      e.non_negative("t_track", p.t_track);
      e.non_negative("exit_hyst", p.exit_hyst);
      e.non_negative("vfrz", p.vfrz);
      e.bounds("emin", p.emin, "emax", p.emax);
      e.bounds("dbd1", p.dbd1, "dbd2", p.dbd2);
      e.bounds("qmin", p.qmin, "qmax", p.qmax);
      e.bounds("fdbd1", p.fdbd1, "fdbd2", p.fdbd2);
      e.bounds("femin", p.femin, "femax", p.femax);
      e.bounds("pmin", p.pmin, "pmax", p.pmax);
      for (const auto& [f, x] : {std::pair {"kp", p.kp},
                                 std::pair {"ki", p.ki},
                                 std::pair {"kpg", p.kpg},
                                 std::pair {"kig", p.kig},
                                 std::pair {"rc", p.rc},
                                 std::pair {"xc", p.xc},
                                 std::pair {"kc", p.kc},
                                 std::pair {"ddn", p.ddn},
                                 std::pair {"dup", p.dup},
                                 std::pair {"vref", p.vref}})
      {
        e.require_finite(f, x);
      }
    }
  }

  void converters()
  {
    vc_unique_uids(*m_sink_, "regca_array", m_dyn_->regca_array);
    for (const auto& p : m_dyn_->regca_array) {
      const Element e(*m_sink_, "regca_array", p.uid, p.name);
      (void)machine_ref(e, p.generator);
      e.positive("mbase", p.mbase);
      if (p.lvplsw && *p.lvplsw != 0 && *p.lvplsw != 1) {
        e.error("enum.lvplsw",
                "lvplsw",
                std::format("{} is not 0 | 1", *p.lvplsw),
                std::format("{}", *p.lvplsw));
      }
      if (p.rate_convention && *p.rate_convention != "wecc"
          && *p.rate_convention != "andes")
      {
        e.error("enum.rate_convention",
                "rate_convention",
                std::format("'{}' is not wecc | andes", *p.rate_convention),
                *p.rate_convention);
      }
      e.positive("tg", p.tg);
      e.positive("tfltr", p.tfltr);
      e.positive("rrpwr", p.rrpwr);
      e.non_negative("zerox", p.zerox);
      e.greater("brkpt", p.brkpt, "zerox", p.zerox);
      e.non_negative("lvpl1", p.lvpl1);
      e.non_negative("lvpnt0", p.lvpnt0);
      e.greater("lvpnt1", p.lvpnt1, "lvpnt0", p.lvpnt0);
      e.positive("volim", p.volim);
      e.non_negative("khv", p.khv);
      e.bounds("iqrmin", p.iqrmin, "iqrmax", p.iqrmax);
      if (std::isfinite(p.iolim) && p.iolim > 0.0) {
        e.warning("range.sign",
                  "iolim",
                  std::format("{} is positive: the HV management then "
                              "forces a reactive injection",
                              p.iolim),
                  std::format("{}", p.iolim));
      }
      if (p.accel) {
        e.warning("ignored.accel",
                  "accel",
                  "PSS/E network-solution factor: not used by the DAE",
                  std::format("{}", *p.accel));
      }
    }
    reec();
    repc();
    // shunt FACTS: CSVGN1 static var compensator
    vc_unique_uids(*m_sink_, "csvgn1_array", m_dyn_->csvgn1_array);
    for (const auto& p : m_dyn_->csvgn1_array) {
      const Element e(*m_sink_, "csvgn1_array", p.uid, p.name);
      (void)machine_ref(e, p.generator);
      e.positive("mbase", p.mbase);
      if (p.k == 0.0) {
        e.error("range.nonzero", "k", "regulator gain K must not be 0", "0");
      }
      e.non_negative("t1", p.t1);
      e.non_negative("t2", p.t2);
      e.non_negative("t3", p.t3);
      e.non_negative("t4", p.t4);
      e.positive("t5", p.t5);
      if (p.t3 + p.t4 <= 0.0) {
        e.error("range.lead_lag",
                "t3",
                "T3 + T4 must be > 0 (the lead-lag needs a lag)",
                std::format("{}", p.t3 + p.t4));
      } else if (p.t3 * p.t4 == 0.0 && p.t1 * p.t2 != 0.0) {
        e.error("range.lead_lag",
                "t1",
                "with T3 T4 = 0 the lead-lag needs T1 T2 = 0 (proper)",
                std::format("{}", p.t1 * p.t2));
      }
      e.non_negative("rmin", p.rmin);
      e.non_negative("cbase", p.cbase);
      e.bounds("vmin", p.vmin, "vmax", p.vmax);
    }
  }

  [[nodiscard]] bool unmodeled_is_error() const
  {
    const auto& u = m_dyn_->options.unmodeled_generator;
    return !u || vc_lower(*u) == "error";
  }

  [[nodiscard]] bool on_slack(Uid bus) const
  {
    const auto it = m_bus_.find(bus);
    if (it == m_bus_.end()) {
      return false;
    }
    const auto& t = m_nc_->bus_array[it->second].type;
    return t && vc_lower(*t) == "slack";
  }

  /// PSS/E quadratic saturation through (1.0, S10) and (1.2, S12).
  static void saturation(const Element& e,
                         const OptReal& s10,
                         const OptReal& s12)
  {
    const double a = s10.value_or(0.0);
    const double b = s12.value_or(0.0);
    if (!std::isfinite(a) || !std::isfinite(b) || a <= 0.0) {
      return;  // S(1.0) = 0: no saturation
    }
    if (b < a) {
      e.error("range.saturation",
              "s12",
              std::format("S(1.2) = {} must be >= S(1.0) = {}", b, a));
    } else if (b < 1.2 * a) {
      e.warning("range.saturation",
                "s12",
                std::format("S(1.2) = {} < 1.2·S(1.0): the quadratic's "
                            "threshold A is negative",
                            b));
    }
  }

  // ---- controllers -------------------------------------------------------
  /// The machine a controller drives: it must exist, have a machine
  /// model and not be an infinite bus.
  MachineInfo* controlled(const Element& e, Uid gen)
  {
    auto* m = machine_ref(e, gen);
    if (m == nullptr) {
      return nullptr;
    }
    if (m->models == 0 || m->infinite || m->converter) {
      e.error("ref.dynamic_machine",
              "generator",
              std::format("generator uid {} has no dynamic machine", gen));
      return nullptr;
    }
    return m;
  }

  /// Models of the schema without a DAE (the registry's contract-only
  /// rows): one error per array that has records.
  void not_simulated() const
  {
    for (const auto* k : contract_only_models()) {
      if (const auto n = k->contract_records(*m_dyn_); n > 0) {
        const Element e(*m_sink_, k->array, unknown_uid, "");
        e.error("model.unsupported",
                "uid",
                std::format("model {} is not implemented (schema contract "
                            "only, no DAE): {} record(s)",
                            k->name,
                            n));
      }
    }
  }

  void controllers()
  {
    not_simulated();
    {
      const Element opt(*m_sink_, "options", unknown_uid, "");
      const auto& o = m_dyn_->options;
      if (o.unmodeled_generator) {
        const auto u = vc_lower(*o.unmodeled_generator);
        if (u != "error" && u != "constant_power" && u != "constant_current"
            && u != "constant_impedance")
        {
          opt.error("enum.unmodeled_generator",
                    "unmodeled_generator",
                    std::format("'{}': expected error, constant_power, "
                                "constant_current or constant_impedance",
                                *o.unmodeled_generator));
        }
      }
      opt.swing(o.swing);
      opt.non_negative("relay_f_dropout_hz", o.relay_f_dropout_hz);
      if (o.ieeeg1_engine && *o.ieeeg1_engine != "native"
          && *o.ieeeg1_engine != "graph")
      {
        opt.error(
            "enum.ieeeg1_engine",
            "ieeeg1_engine",
            std::format("'{}': expected native or graph", *o.ieeeg1_engine));
      }
      if (o.reec_thld && *o.reec_thld != "warning" && *o.reec_thld != "error") {
        opt.error("enum.reec_thld",
                  "reec_thld",
                  std::format("'{}': expected warning or error", *o.reec_thld));
      }
      if (o.converter_rate_convention && *o.converter_rate_convention != "wecc"
          && *o.converter_rate_convention != "andes")
      {
        opt.error("enum.converter_rate_convention",
                  "converter_rate_convention",
                  std::format("'{}': expected wecc or andes",
                              *o.converter_rate_convention));
      }
      if (o.frequency_reference) {
        const auto f = vc_lower(*o.frequency_reference);
        if (f != "synchronous" && f != "coi") {
          opt.error("enum.frequency_reference",
                    "frequency_reference",
                    std::format("'{}': expected synchronous or coi",
                                *o.frequency_reference));
        }
      }
    }
    vc_unique_uids(*m_sink_, "sexs_array", m_dyn_->sexs_array);
    vc_unique_uids(*m_sink_, "ieeet1_array", m_dyn_->ieeet1_array);
    vc_unique_uids(*m_sink_, "tgov1_array", m_dyn_->tgov1_array);
    vc_unique_uids(*m_sink_, "stab1_array", m_dyn_->stab1_array);
    for (const auto& p : m_dyn_->sexs_array) {
      const Element e(*m_sink_, "sexs_array", p.uid, p.name);
      if (auto* m = controlled(e, p.generator)) {
        ++m->exciters;
      }
      e.non_negative("ta_tb", p.ta_tb);
      e.positive("tb", p.tb);
      e.positive("te", p.te);
      e.positive("k", p.k);
      e.bounds("emin", p.emin, "emax", p.emax);
    }
    for (const auto& p : m_dyn_->ieeet1_array) {
      const Element e(*m_sink_, "ieeet1_array", p.uid, p.name);
      if (auto* m = controlled(e, p.generator)) {
        ++m->exciters;
      }
      e.non_negative("tr", p.tr);
      e.positive("ka", p.ka);
      e.positive("ta", p.ta);
      e.positive("te", p.te);
      e.positive("tf", p.tf);
      e.non_negative("kf", p.kf);
      e.require_finite("ke", p.ke);
      e.bounds("vrmin", p.vrmin, "vrmax", p.vrmax);
      if ((p.sat_a || p.sat_b) && (p.e1 || p.se1 || p.e2 || p.se2)) {
        e.error("range.saturation",
                "sat_a",
                "E1/SE1/E2/SE2 and sat_a/sat_b are exclusive");
      }
      if (p.sat_a.has_value() != p.sat_b.has_value()) {
        e.error("range.saturation", "sat_a", "sat_a needs sat_b (and back)");
      }
      e.require_finite("sat_a", p.sat_a);
      e.require_finite("sat_b", p.sat_b);
      const int given = static_cast<int>(p.e1.has_value())
          + static_cast<int>(p.se1.has_value())
          + static_cast<int>(p.e2.has_value())
          + static_cast<int>(p.se2.has_value());
      if (given != 0 && given != 4) {
        e.error("range.saturation",
                "e1",
                "saturation needs all of e1, se1, e2, se2 (or none)");
      } else if (given == 4) {
        const double e1 = p.e1.value_or(0.0);
        const double e2 = p.e2.value_or(0.0);
        const double se1 = p.se1.value_or(0.0);
        const double se2 = p.se2.value_or(0.0);
        e.positive("e1", e1);
        e.greater("e2", e2, "e1", e1);
        e.non_negative("se1", se1);
        e.non_negative("se2", se2);
        if (std::isfinite(se1) && std::isfinite(se2) && se2 < se1) {
          e.error("range.saturation",
                  "se2",
                  std::format("SE(E2) = {} must be >= SE(E1) = {}", se2, se1));
        }
      }
    }
    for (const auto& p : m_dyn_->ieeeg1_array) {
      const Element e(*m_sink_, "ieeeg1_array", p.uid, p.name);
      if (auto* m = controlled(e, p.generator)) {
        ++m->governors;
      }
      if (p.ibus2.value_or(0) != 0 || p.im2.value_or(0) != 0) {
        e.error("model.unsupported",
                "ibus2",
                "a second (low-pressure) machine is not supported");
      }
      const double k_lp = p.k2.value_or(0.0) + p.k4.value_or(0.0)
          + p.k6.value_or(0.0) + p.k8.value_or(0.0);
      if (k_lp > 0.0) {
        e.warning("ignored.k2",
                  "k2",
                  "K2 + K4 + K6 + K8 feed the second machine's shaft, which "
                  "is not modelled: that power is dropped",
                  std::format("{}", k_lp));
      }
      e.require_finite("k", p.k);
      e.non_negative("t1", p.t1);
      e.non_negative("t2", p.t2);
      if (p.t1 == 0.0 && p.t2 > 0.0) {
        e.error("range.proper",
                "t2",
                "lead T2 > 0 needs a lag T1 > 0 (K (1 + T2 s)/(1 + T1 s))");
      }
      e.positive("t3", p.t3);
      e.positive("uo", p.uo);
      e.positive("uc", -p.uc);  // closing rate limit, negative
      e.bounds("pmin", p.pmin, "pmax", p.pmax);
      e.non_negative("t4", p.t4);
      e.non_negative("t5", p.t5);
      e.non_negative("t6", p.t6);
      e.non_negative("t7", p.t7);
      e.non_negative("k1", p.k1);
      e.non_negative("k3", p.k3);
      e.non_negative("k5", p.k5);
      e.non_negative("k7", p.k7);
      const double k_hp =
          p.k1 + p.k3.value_or(0.0) + p.k5.value_or(0.0) + p.k7.value_or(0.0);
      if (!(k_hp > 0.0)) {
        e.error("range.positive",
                "k1",
                "K1 + K3 + K5 + K7 must be > 0 (no turbine power)");
      }
    }
    for (const auto& p : m_dyn_->tgov5_array) {
      const Element e(*m_sink_, "tgov5_array", p.uid, p.name);
      if (auto* m = controlled(e, p.generator)) {
        ++m->governors;
      }
      const double k_lp = p.k2.value_or(0.0) + p.k4.value_or(0.0)
          + p.k6.value_or(0.0) + p.k8.value_or(0.0);
      if (k_lp > 0.0) {
        e.warning("ignored.k2",
                  "k2",
                  "K2 + K4 + K6 + K8 feed the second machine's shaft, which "
                  "is not modelled: that power is dropped",
                  std::format("{}", k_lp));
      }
      e.require_finite("k", p.k);
      e.non_negative("t1", p.t1);
      e.non_negative("t2", p.t2);
      if (p.t1 == 0.0 && p.t2 > 0.0) {
        e.error("range.proper",
                "t2",
                "lead T2 > 0 needs a lag T1 > 0 (K (1 + T2 s)/(1 + T1 s))");
      }
      e.positive("t3", p.t3);
      e.positive("uo", p.uo);
      e.positive("uc", -p.uc);  // closing rate limit, negative
      e.bounds("vmin", p.vmin, "vmax", p.vmax);
      for (const auto& [f, x] : {std::pair {"t4", p.t4},
                                 std::pair {"cb", p.cb},
                                 std::pair {"ti", p.ti},
                                 std::pair {"tr", p.tr},
                                 std::pair {"tr1", p.tr1},
                                 std::pair {"td", p.td},
                                 std::pair {"tf", p.tf},
                                 std::pair {"tw", p.tw},
                                 std::pair {"tmw", p.tmw},
                                 std::pair {"dpe", p.dpe},
                                 std::pair {"k1", p.k1}})
      {
        e.non_negative(f, x);
      }
      for (const auto& [f, x] : {std::pair {"t5", p.t5},
                                 std::pair {"t6", p.t6},
                                 std::pair {"t7", p.t7},
                                 std::pair {"k3", p.k3},
                                 std::pair {"k5", p.k5},
                                 std::pair {"k7", p.k7}})
      {
        e.non_negative(f, x);
      }
      const double k_hp =
          p.k1 + p.k3.value_or(0.0) + p.k5.value_or(0.0) + p.k7.value_or(0.0);
      if (!(k_hp > 0.0)) {
        e.error("range.positive",
                "k1",
                "K1 + K3 + K5 + K7 must be > 0 (no turbine power)");
      }
      e.positive("cb", p.cb);
      e.positive("ki", p.ki);  // the integrator fixes PT0 = PSP0
      if (p.tr > 0.0 && !(p.tr1 > 0.0)) {
        e.error("range.proper",
                "tr1",
                "lead TR > 0 needs a lag TR1 > 0 (improper controller)");
      }
      e.bounds("cmin", p.cmin, "cmax", p.cmax);
      e.bounds("lmin", p.lmin, "lmax", p.lmax);
      e.non_negative("lmin", p.lmin);  // Po0 > 0 ⇔ PT0 > 0
      if (p.rmin > 0.0 || p.rmax < 0.0) {
        e.error("range.bounds", "rmin", "needs RMIN <= 0 <= RMAX");
      }
      for (const auto& [f, x] : {std::pair {"k9", p.k9},
                                 std::pair {"k10", p.k10},
                                 std::pair {"k11", p.k11},
                                 std::pair {"k12", p.k12},
                                 std::pair {"k13", p.k13},
                                 std::pair {"k14", p.k14},
                                 std::pair {"c1", p.c1},
                                 std::pair {"c2", p.c2},
                                 std::pair {"c3", p.c3},
                                 std::pair {"b", p.b},
                                 std::pair {"kl", p.kl},
                                 std::pair {"kmw", p.kmw}})
      {
        e.require_finite(f, x);
      }
      if (!(p.k14 > 0.0)) {
        e.error("range.positive",
                "k14",
                "K14 must be > 0 (the load reference Po is undetermined)");
      }
      // PT0² − (C3 + K13·KMW·Pe0)·PT0 − K13·KL·ms0 = 0: with
      // K13·KL < 0 both roots can be positive (two steady states)
      if (p.k13 * p.kl < 0.0) {
        e.error("model.unsupported",
                "k13",
                "K13·KL < 0: the boiler steady state can have two positive "
                "throttle pressures; not supported");
      }
    }
    for (const auto& p : m_dyn_->ggov1_array) {
      const Element e(*m_sink_, "ggov1_array", p.uid, p.name);
      if (auto* m = controlled(e, p.generator)) {
        ++m->governors;
      }
      const int rsel = p.rselect.value_or(1);
      if (rsel < -2 || rsel > 1) {
        e.error("enum.rselect",
                "rselect",
                std::format("rselect = {}: 1 (electrical power), 0 (none), "
                            "-1 (governor output), -2 (valve stroke)",
                            rsel));
      }
      if (const int f = p.flag.value_or(1); f != 0 && f != 1) {
        e.error("enum.flag", "flag", std::format("flag = {}: 0 or 1", f));
      }
      if (const auto ll = p.load_limiter.value_or("pss_e");
          ll != "pss_e" && ll != "nonwindup")
      {
        e.error("enum.load_limiter",
                "load_limiter",
                std::format("'{}' is not pss_e | nonwindup", ll));
      }
      // parts of PSS/E GGOV1 not modelled: an error, never a silent change
      const auto unsupported =
          [&](std::string_view f, double v, bool bad, std::string_view why)
      {
        if (bad) {
          e.error("model.unsupported",
                  f,
                  std::format("{} = {}: {}", f, v, why),
                  std::format("{}", v));
        }
      };
      e.require_finite("kdgov", p.kdgov);
      e.positive("tdgov", p.tdgov.value_or(1.0));
      e.non_negative("trate", p.trate);
      const double kimw = p.kimw.value_or(0.0);
      unsupported("kimw",
                  kimw,
                  kimw != 0.0 && !(p.r > 0.0),
                  "the load controller is limited to ±1.1 R: it needs a "
                  "droop r > 0");
      const double teng = p.teng.value_or(0.0);
      unsupported("teng",
                  teng,
                  teng > 0.0,
                  "the transport delay is not "
                  "modelled (0 only)");
      const double dm = p.dm.value_or(0.0);
      unsupported("dm",
                  dm,
                  dm < 0.0,
                  "Dm < 0 (speed-power exponent) is not "
                  "modelled");
      for (const auto& [n, v] :
           {std::pair {"rup", p.rup}, std::pair {"rdown", p.rdown}})
      {
        if (v.has_value()) {
          e.warning("ignored.rate",
                    n,
                    "the load-limit rate is not modelled (as OpenIPSL)",
                    std::format("{}", v.value_or(0.0)));
        }
      }
      e.non_negative("r", p.r);
      e.non_negative("tpelec", p.tpelec);
      e.bounds("minerr", p.minerr, "maxerr", p.maxerr);
      e.require_finite("kpgov", p.kpgov);
      e.non_negative("kigov", p.kigov);
      e.bounds("vmin", p.vmin, "vmax", p.vmax);
      e.positive("tact", p.tact);
      e.positive("kturb", p.kturb);
      e.non_negative("wfnl", p.wfnl);
      e.positive("tb", p.tb);  // the lead-lag Tc / Tb
      e.non_negative("tc", p.tc);
      e.non_negative("tfload", p.tfload);
      e.require_finite("kpload", p.kpload);
      e.non_negative("kiload", p.kiload);
      e.require_finite("ldref", p.ldref);
      e.bounds("rclose", p.rclose, "ropen", p.ropen);
      e.require_finite("aset", p.aset);
      e.non_negative("ka", p.ka);
      e.positive("ta", p.ta);
      e.non_negative("db", p.db);
      e.non_negative("tsa", p.tsa);
      e.positive("tsb", p.tsb);
      e.positive("delt", p.delt.value_or(0.005));
    }
    for (const auto& p : m_dyn_->hygov_array) {
      const Element e(*m_sink_, "hygov_array", p.uid, p.name);
      if (auto* m = controlled(e, p.generator)) {
        ++m->governors;
      }
      e.non_negative("r_perm", p.r_perm);
      e.positive("r_temp", p.r_temp);
      e.positive("tr", p.tr);
      e.positive("tf", p.tf);
      e.positive("tg", p.tg);
      e.positive("velm", p.velm);
      e.bounds("gmin", p.gmin, "gmax", p.gmax);
      e.non_negative("gmin", p.gmin);
      e.positive("tw", p.tw);
      e.positive("at", p.at);
      e.non_negative("dturb", p.dturb);
      e.non_negative("qnl", p.qnl);
    }
    for (const auto& p : m_dyn_->tgov1_array) {
      const Element e(*m_sink_, "tgov1_array", p.uid, p.name);
      if (auto* m = controlled(e, p.generator)) {
        ++m->governors;
      }
      e.positive("r", p.r);
      e.positive("t1", p.t1);
      e.non_negative("t2", p.t2);
      e.positive("t3", p.t3);
      e.bounds("vmin", p.vmin, "vmax", p.vmax);
      e.non_negative("dt", p.dt);
    }
    for (const auto& p : m_dyn_->ieeest_array) {
      const Element e(*m_sink_, "ieeest_array", p.uid, p.name);
      if (auto* m = controlled(e, p.generator)) {
        ++m->pss;
      }
      const int ics = p.ics.value_or(1);
      if (ics < 1 || ics > 5) {
        e.error("enum.ics",
                "ics",
                std::format("ICS = {}: supported 1 (speed), 2 (bus frequency), "
                            "3 (electrical power), 4 (accelerating power), 5 "
                            "(terminal voltage)",
                            ics));
      }
      if (p.ib.value_or(0) != 0) {
        e.error("model.unsupported",
                "ib",
                std::format("IB = {}: a remote input bus is not supported "
                            "(0: the machine's own bus)",
                            *p.ib));
      }
      for (const auto& [n, v] : {std::pair {"a1", p.a1},
                                 std::pair {"a2", p.a2},
                                 std::pair {"a3", p.a3},
                                 std::pair {"a4", p.a4},
                                 std::pair {"a5", p.a5},
                                 std::pair {"a6", p.a6},
                                 std::pair {"t1", p.t1},
                                 std::pair {"t2", p.t2},
                                 std::pair {"t3", p.t3},
                                 std::pair {"t4", p.t4},
                                 std::pair {"t5", p.t5}})
      {
        e.non_negative(n, v);
      }
      e.positive("t6", p.t6);
      e.require_finite("ks", p.ks);
      e.bounds("lsmin", p.lsmin, "lsmax", p.lsmax);
      e.non_negative("vcu", p.vcu.value_or(0.0));
      e.non_negative("vcl", p.vcl.value_or(0.0));
      // proper transfer functions: numerator order <= denominator order
      const auto order = [](double a, double b)
      {
        if (b > 0.0) {
          return 2;
        }
        return a > 0.0 ? 1 : 0;
      };
      if (order(p.a5, p.a6) > std::max(order(p.a1, p.a2), order(p.a3, p.a4))) {
        e.error("range.proper",
                "a6",
                "filter (1 + A5 s + A6 s²) over a lower-order denominator "
                "(1 + A1 s + A2 s²)(1 + A3 s + A4 s²)");
      }
      const int nll = (p.t1 > 0.0 ? 1 : 0) + (p.t3 > 0.0 ? 1 : 0);
      const int dll = (p.t2 > 0.0 ? 1 : 0) + (p.t4 > 0.0 ? 1 : 0);
      if (nll > dll) {
        e.error("range.proper",
                "t1",
                "lead-lags (1 + T1 s)(1 + T3 s)/((1 + T2 s)(1 + T4 s)) with "
                "more leads than lags");
      }
    }
    for (const auto& p : m_dyn_->stab1_array) {
      const Element e(*m_sink_, "stab1_array", p.uid, p.name);
      if (auto* m = controlled(e, p.generator)) {
        ++m->pss;
      }
      e.require_finite("k_t", p.k_t);
      e.positive("t", p.t);
      e.non_negative("t1_t3", p.t1_t3);
      e.non_negative("t2_t4", p.t2_t4);
      e.positive("t3", p.t3);
      e.positive("t4", p.t4);
      e.non_negative("hlim", p.hlim);  // 0: output fixed at 0
    }
    for (const auto& p : m_dyn_->esac7b_array) {
      const Element e(*m_sink_, "esac7b_array", p.uid, p.name);
      if (auto* m = controlled(e, p.generator)) {
        ++m->exciters;
      }
      e.non_negative("tr", p.tr);
      e.require_finite("kpr", p.kpr);
      e.non_negative("kir", p.kir);
      if (p.kpr == 0.0 && p.kir == 0.0) {
        e.error("range.positive",
                "kpr",
                "KPR = KIR = 0: the voltage regulator has no gain");
      }
      e.non_negative("kdr", p.kdr);
      e.positive("tdr", p.tdr);
      e.bounds("vrmin", p.vrmin, "vrmax", p.vrmax);
      e.require_finite("kpa", p.kpa);
      e.non_negative("kia", p.kia);
      if (p.kpa == 0.0 && p.kia == 0.0) {
        e.error("range.positive",
                "kpa",
                "KPA = KIA = 0: the field-current regulator has no gain");
      }
      e.bounds("vamin", p.vamin, "vamax", p.vamax);
      e.positive("kp", p.kp);
      e.non_negative("kl", p.kl);
      e.positive("te", p.te);
      e.non_negative("kc", p.kc);
      e.non_negative("kd", p.kd);
      e.require_finite("ke", p.ke);
      e.require_finite("kf1", p.kf1);
      e.require_finite("kf2", p.kf2);
      e.non_negative("kf3", p.kf3);
      e.positive("tf3", p.tf3);
      e.require_finite("vemin", p.vemin);
      e.require_finite("vfemax", p.vfemax);
      e.non_negative("e1", p.e1);
      e.non_negative("se1", p.se1);
      e.non_negative("e2", p.e2);
      e.non_negative("se2", p.se2);
    }
    for (const auto& p : m_dyn_->pidgov_array) {
      const Element e(*m_sink_, "pidgov_array", p.uid, p.name);
      if (auto* m = controlled(e, p.generator)) {
        ++m->governors;
      }
      if (const int f = p.feedback_flag.value_or(1); f != 0 && f != 1) {
        e.error("enum.feedback_flag",
                "feedback_flag",
                std::format("feedback_flag = {}: 0 (power) or 1 (gate)", f));
      }
      e.positive("rperm", p.rperm);  // Pref from the droop path
      e.positive("treg", p.treg);
      e.require_finite("kp", p.kp);
      e.non_negative("ki", p.ki);
      e.non_negative("kd", p.kd);
      e.positive("ta", p.ta);
      e.positive("tb", p.tb);
      e.non_negative("dturb", p.dturb);
      if (p.g0 < 0.0 || p.g0 >= p.g1 || p.g1 >= p.g2 || p.g2 >= 1.0) {
        e.error("range.order",
                "g1",
                std::format("gate breakpoints need 0 <= G0 < G1 < G2 < 1 "
                            "(got {}, {}, {})",
                            p.g0,
                            p.g1,
                            p.g2));
      }
      e.non_negative("p1", p.p1);
      e.non_negative("p2", p.p2);
      e.non_negative("p3", p.p3);
      e.bounds("gmin", p.gmin, "gmax", p.gmax);
      e.positive("atw", p.atw);
      e.positive("tw", p.tw);
      e.bounds("velmin", p.velmin, "velmax", p.velmax);
    }
    for (const auto& p : m_dyn_->esst4b_array) {
      const Element e(*m_sink_, "esst4b_array", p.uid, p.name);
      if (auto* m = controlled(e, p.generator)) {
        ++m->exciters;
      }
      e.non_negative("tr", p.tr);
      e.require_finite("kpr", p.kpr);
      e.non_negative("kir", p.kir);
      if (p.kpr == 0.0 && p.kir == 0.0) {
        e.error("range.positive",
                "kpr",
                "KPR = KIR = 0: the voltage regulator has no gain");
      }
      e.bounds("vrmin", p.vrmin, "vrmax", p.vrmax);
      e.non_negative("ta", p.ta);
      e.require_finite("kpm", p.kpm);
      e.non_negative("kim", p.kim);
      if (p.kpm == 0.0 && p.kim == 0.0) {
        e.error("range.positive",
                "kpm",
                "KPM = KIM = 0: the inner field-voltage loop has no gain");
      }
      e.bounds("vmmin", p.vmmin, "vmmax", p.vmmax);
      e.non_negative("kg", p.kg);
      e.positive("kp", p.kp);  // VE > 0 (IN = KC·IFD/VE)
      e.non_negative("ki", p.ki);
      e.positive("vbmax", p.vbmax.value_or(99.0));
      e.non_negative("kc", p.kc);
      e.non_negative("xl", p.xl);
      e.require_finite("thetap", p.thetap.value_or(0.0));
    }
    for (const auto& p : m_dyn_->pss2a_array) {
      const Element e(*m_sink_, "pss2a_array", p.uid, p.name);
      if (auto* m = controlled(e, p.generator)) {
        ++m->pss;
      }
      for (const auto& [n, ics] : {std::pair {"ics1", p.ics1.value_or(1)},
                                   std::pair {"ics2", p.ics2.value_or(3)}})
      {
        if (ics < 1 || ics > 5) {
          e.error("enum.ics",
                  n,
                  std::format("{} = {}: supported 1 (speed), 2 (bus "
                              "frequency), 3 (electrical power), 4 "
                              "(accelerating power), 5 (terminal voltage)",
                              n,
                              ics));
        }
      }
      for (const auto& [n, ib] : {std::pair {"ib1", p.ib1.value_or(0)},
                                  std::pair {"ib2", p.ib2.value_or(0)}})
      {
        if (ib != 0) {
          e.error("model.unsupported",
                  n,
                  std::format("{} = {}: a remote input bus is not supported "
                              "(0: the machine's own bus)",
                              n,
                              ib));
        }
      }
      const int m = p.m.value_or(5);
      const int n = p.n.value_or(1);
      if (m < 0 || n < 0 || n > 4 || m * n > 8) {
        e.error("range.rtf",
                "m",
                std::format("ramp-tracking filter M = {}, N = {}: needs M, N "
                            ">= 0, N <= 4 and M·N <= 8",
                            m,
                            n));
      }
      if (m * n > 0) {
        e.positive("t9", p.t9);
      }
      for (const auto& [f, v] : {std::pair {"tw1", p.tw1},
                                 std::pair {"tw2", p.tw2},
                                 std::pair {"t6", p.t6},
                                 std::pair {"tw3", p.tw3},
                                 std::pair {"tw4", p.tw4},
                                 std::pair {"t7", p.t7},
                                 std::pair {"t8", p.t8},
                                 std::pair {"t9", p.t9},
                                 std::pair {"t1", p.t1},
                                 std::pair {"t2", p.t2},
                                 std::pair {"t3", p.t3},
                                 std::pair {"t4", p.t4},
                                 std::pair {"t10", p.t10.value_or(0.0)},
                                 std::pair {"t11", p.t11.value_or(0.0)}})
      {
        e.non_negative(f, v);
      }
      e.require_finite("ks1", p.ks1);
      e.require_finite("ks2", p.ks2);
      e.require_finite("ks3", p.ks3);
      // each lead-lag (1 + T_lead s)/(1 + T_lag s) proper
      for (const auto& [lead, lag, tl, tg] :
           {std::tuple {"t1", "t2", p.t1, p.t2},
            std::tuple {"t3", "t4", p.t3, p.t4},
            std::tuple {
                "t10", "t11", p.t10.value_or(0.0), p.t11.value_or(0.0)}})
      {
        if (tl > 0.0 && !(tg > 0.0)) {
          e.error("range.proper",
                  lead,
                  std::format("lead {} > 0 needs a lag {} > 0", lead, lag));
        }
      }
      e.bounds("vstmin", p.vstmin, "vstmax", p.vstmax);
      if (p.vsi1min.has_value() && p.vsi1max.has_value()) {
        e.bounds("vsi1min",
                 p.vsi1min.value_or(0.0),
                 "vsi1max",
                 p.vsi1max.value_or(0.0));
      }
      if (p.vsi2min.has_value() && p.vsi2max.has_value()) {
        e.bounds("vsi2min",
                 p.vsi2min.value_or(0.0),
                 "vsi2max",
                 p.vsi2max.value_or(0.0));
      }
    }
    for (std::size_t g = 0; g < m_machine_.size(); ++g) {
      const auto& m = m_machine_[g];
      const auto& gen = m_nc_->generator_array[g];
      const Element e(*m_sink_, "generator_array", gen.uid, gen.name);
      if (m.exciters > 1) {
        e.error("unique.exciter",
                "uid",
                std::format("{} exciters drive this machine (one allowed)",
                            m.exciters));
      }
      if (m.governors > 1) {
        e.error("unique.governor",
                "uid",
                std::format("{} governors drive this machine (one allowed)",
                            m.governors));
      }
      if (m.pss > 1) {
        e.error("unique.pss",
                "uid",
                std::format("{} PSSs drive this machine (one allowed)", m.pss));
      }
      if (m.pss > 0 && m.exciters == 0) {
        e.error("ref.exciter",
                "uid",
                "a PSS drives this machine but it has no exciter");
      }
    }
  }

  // ---- loads -----------------------------------------------------------
  void loads()
  {
    vc_unique_uids(*m_sink_, "zip_load_array", m_dyn_->zip_load_array);
    std::flat_set<Uid> seen;
    for (const auto& z : m_dyn_->zip_load_array) {
      const Element e(*m_sink_, "zip_load_array", z.uid, z.name);
      if (!m_demand_.contains(z.demand)) {
        e.error("ref.demand",
                "demand",
                std::format("demand uid {} does not exist", z.demand));
      } else if (!seen.insert(z.demand).second) {
        e.error("unique.zip_load",
                "demand",
                std::format("demand uid {} has another zip_load", z.demand));
      }
      const auto triple = [&](std::string_view f,
                              const OptReal& sz,
                              const OptReal& si,
                              const OptReal& sp)
      {
        const bool ok = e.finite(std::format("{}z", f), sz)
            && e.finite(std::format("{}i", f), si)
            && e.finite(std::format("{}p", f), sp);
        if (!ok) {
          return;
        }
        const double sum =
            sz.value_or(1.0) + si.value_or(0.0) + sp.value_or(0.0);
        if (std::abs(sum - 1.0) > 1e-6) {
          e.error("range.zip_sum",
                  std::format("{}z", f),
                  std::format("{}z + {}i + {}p = {} must be 1", f, f, f, sum));
        }
      };
      triple("p", z.pz, z.pi, z.pp);
      triple("q", z.qz, z.qi, z.qp);
    }
    vc_unique_uids(*m_sink_, "exp_load_array", m_dyn_->exp_load_array);
    for (const auto& x : m_dyn_->exp_load_array) {
      const Element e(*m_sink_, "exp_load_array", x.uid, x.name);
      if (!m_demand_.contains(x.demand)) {
        e.error("ref.demand",
                "demand",
                std::format("demand uid {} does not exist", x.demand));
      } else if (!seen.insert(x.demand).second) {
        e.error("unique.load_model",
                "demand",
                std::format("demand uid {} has another load model", x.demand));
      }
      (void)e.finite("np", x.np);
      (void)e.finite("nq", x.nq);
      (void)e.finite("kpf", x.kpf);
      (void)e.finite("kqf", x.kqf);
      e.positive("tf", x.tf);
      e.positive("vlow", x.vlow);
      if (x.frequency_form && *x.frequency_form != "linear"
          && *x.frequency_form != "power")
      {
        e.error("enum.frequency_form",
                "frequency_form",
                std::format("'{}' is not linear | power", *x.frequency_form));
      }
    }
    vc_unique_uids(*m_sink_, "cim5_array", m_dyn_->cim5_array);
    for (const auto& m : m_dyn_->cim5_array) {
      const Element e(*m_sink_, "cim5_array", m.uid, m.name);
      if (!m_demand_.contains(m.demand)) {
        e.error("ref.demand",
                "demand",
                std::format("demand uid {} does not exist", m.demand));
      } else if (!seen.insert(m.demand).second) {
        e.error("unique.load_model",
                "demand",
                std::format("demand uid {} has another load model", m.demand));
      }
      if (m.it && *m.it != 1 && *m.it != 2) {
        e.error("enum.it",
                "it",
                std::format("{} is not 1 | 2", *m.it),
                std::format("{}", *m.it));
      }
      e.non_negative("ra", m.ra);
      e.positive("xa", m.xa);
      e.positive("xm", m.xm);
      e.positive("r1", m.r1);
      e.positive("x1", m.x1);
      e.non_negative("r2", m.r2);
      if (m.r2.value_or(0.0) > 0.0) {
        e.positive("x2", m.x2.has_value() ? *m.x2 : 0.0);
      }
      e.non_negative("mbase", m.mbase);
      e.positive("pmult", m.pmult);
      e.positive("h", m.h);
      (void)e.finite("d", m.d);
      (void)e.finite("c1", m.c1);
      (void)e.finite("c2", m.c2);
      (void)e.finite("c3", m.c3);
      const auto ignored = [&](std::string_view f, const OptReal& v)
      {
        if (v && *v != 0.0) {
          e.warning(std::format("ignored.{}", f),
                    f,
                    "not modelled by the CIM5 device",
                    std::format("{}", *v));
        }
      };
      ignored("e1", m.e1);
      ignored("se1", m.se1);
      ignored("e2", m.e2);
      ignored("se2", m.se2);
      ignored("vi", m.vi);
      ignored("ti", m.ti);
      ignored("tb", m.tb);
      ignored("tnom", m.tnom);
    }
  }

  // ---- names -----------------------------------------------------------
  /// Bus names prefix "<bus>.vr"; generator and controller names prefix
  /// their states: a duplicate makes two unknowns (and two trajectory
  /// columns) share a name.
  void names()
  {
    std::flat_set<std::string> bus_names;
    for (const auto& b : m_nc_->bus_array) {
      const Element e(*m_sink_, "bus_array", b.uid, b.name);
      if (b.name.empty()) {
        e.error("name.empty", "name", "empty name");
      } else if (!bus_names.insert(b.name).second) {
        e.error("unique.name", "name", "duplicate bus name");
      }
    }
    std::flat_set<std::string> dev;
    const auto device =
        [&](std::string_view array, Uid uid, const std::string& n)
    {
      const Element e(*m_sink_, array, uid, n);
      if (n.empty()) {
        e.error("name.empty", "name", "empty name");
      } else if (!dev.insert(n).second) {
        e.error("unique.name",
                "name",
                "duplicate device name (state names would collide)");
      }
    };
    for (std::size_t g = 0; g < m_machine_.size(); ++g) {
      if (m_machine_[g].models > 0 && !m_machine_[g].infinite) {
        const auto& gen = m_nc_->generator_array[g];
        device("generator_array", gen.uid, gen.name);
      }
    }
    for (const auto& p : m_dyn_->sexs_array) {
      device("sexs_array", p.uid, p.name);
    }
    for (const auto& p : m_dyn_->ieeet1_array) {
      device("ieeet1_array", p.uid, p.name);
    }
    for (const auto& p : m_dyn_->tgov1_array) {
      device("tgov1_array", p.uid, p.name);
    }
    for (const auto& p : m_dyn_->stab1_array) {
      device("stab1_array", p.uid, p.name);
    }
  }

  // ---- events ----------------------------------------------------------
  void events()
  {
    vc_unique_uids(*m_sink_, "event_array", m_dyn_->event_array);
    // fault state per bus while walking the events in time order
    std::vector<std::size_t> order(m_dyn_->event_array.size());
    for (std::size_t i = 0; i < order.size(); ++i) {
      order[i] = i;
    }
    std::ranges::stable_sort(
        order, {}, [&](std::size_t i) { return m_dyn_->event_array[i].time; });
    std::flat_map<Uid, double> faulted;  // bus uid -> fault time
    for (const std::size_t i : order) {
      const auto& ev = m_dyn_->event_array[i];
      const Element e(*m_sink_, "event_array", ev.uid, ev.name);
      if (e.finite("time", ev.time)) {
        if (ev.time < 0.0) {
          e.error(
              "event.time", "time", std::format("{} must be >= 0", ev.time));
        }
        if (m_opts_->t_end && ev.time > *m_opts_->t_end) {
          e.error("event.horizon",
                  "time",
                  std::format("{} is after the horizon t_end = {}",
                              ev.time,
                              *m_opts_->t_end));
        }
      }
      for (const auto& [f, v] : {std::pair {"g", ev.g},
                                 std::pair {"b", ev.b},
                                 std::pair {"r", ev.r},
                                 std::pair {"x", ev.x}})
      {
        e.require_finite(f, v);
      }
      const auto t = vc_lower(ev.type);
      const bool on_bus =
          t == "bus_fault" || t == "clear_fault" || t == "load_step";
      const bool on_line = t == "line_trip" || t == "line_close";
      const bool on_gen = t == "generator_trip" || t == "generation_reduce";
      const bool on_demand = t == "load_shed" || t == "load_reconnect";
      const bool on_ref = t == "reference_change";
      if (!on_bus && !on_line && !on_gen && !on_demand && !on_ref) {
        e.error("enum.event_type",
                "type",
                std::format("'{}' is not bus_fault | clear_fault | load_step | "
                            "line_trip | line_close | generator_trip | "
                            "generation_reduce | load_shed | load_reconnect | "
                            "reference_change",
                            ev.type));
        continue;
      }
      if (on_ref) {
        reference_event(e, ev);
        continue;
      }
      if (on_gen || on_demand) {
        switching_event(e, ev, t, on_gen);
        continue;
      }
      if (on_bus) {
        if (!ev.bus) {
          e.error(
              "event.missing_ref", "bus", std::format("a {} needs 'bus'", t));
          continue;
        }
        const Uid bus {*ev.bus};
        if (!bus_ref(e, "bus", bus)) {
          continue;
        }
        if (t == "bus_fault") {
          faulted.insert_or_assign(bus, ev.time);
        } else if (t == "clear_fault") {
          const auto it = faulted.find(bus);
          if (it == faulted.end()) {
            e.error(
                "event.clear_without_fault",
                "bus",
                std::format("clears bus {} which has no earlier fault", bus));
          } else {
            if (!(ev.time > it->second)) {
              e.error(
                  "event.clear_order",
                  "time",
                  std::format(
                      "{} must be after the fault at {}", ev.time, it->second));
            }
            faulted.erase(it);
          }
        }
        if (t != "clear_fault") {
          admittance(e, ev);
        }
      } else {
        if (!ev.line) {
          e.error(
              "event.missing_ref", "line", std::format("a {} needs 'line'", t));
          continue;
        }
        const Uid line {*ev.line};
        if (!m_line_.contains(line)) {
          e.error("ref.line",
                  "line",
                  std::format("line uid {} does not exist", line));
        }
      }
    }
  }

  /// reference_change: the generator, the reference name, a finite
  /// value, the mode (the device that owns the reference: build time)
  void reference_event(const Element& e, const Event& ev) const
  {
    if (!ev.generator) {
      e.error("event.missing_ref",
              "generator",
              "a reference_change needs 'generator'");
    } else if (!m_gen_.contains(Uid {*ev.generator})) {
      e.error("ref.generator",
              "generator",
              std::format("generator uid {} does not exist", *ev.generator));
    }
    const auto ref = vc_lower(ev.ref.value_or(""));
    // vref / pref: exciters, governors, REECs; ref / plant_pref: the
    // REPC_A plant references (Vref or Qref by refflag, Plant_pref)
    if (ref != "vref" && ref != "pref" && ref != "ref" && ref != "plant_pref") {
      e.error("enum.ref",
              "ref",
              std::format("'{}' is not vref | pref | ref | plant_pref",
                          ev.ref.value_or("")));
    }
    if (!ev.value) {
      e.error(
          "event.missing_value", "value", "a reference_change needs 'value'");
    } else {
      e.require_finite("value", ev.value);
    }
    if (const auto mode = vc_lower(ev.mode.value_or("absolute"));
        mode != "absolute" && mode != "delta")
    {
      e.error("enum.mode",
              "mode",
              std::format("'{}' is not absolute | delta", mode));
    }
  }

  /// generator_trip / generation_reduce / load_shed / load_reconnect
  void switching_event(const Element& e,
                       const Event& ev,
                       const std::string& t,
                       bool on_gen) const
  {
    const auto& ref = on_gen ? ev.generator : ev.demand;
    const std::string_view field = on_gen ? "generator" : "demand";
    if (!ref) {
      e.error(
          "event.missing_ref", field, std::format("a {} needs '{}'", t, field));
    } else if (!(on_gen ? m_gen_ : m_demand_).contains(Uid {*ref})) {
      e.error(std::format("ref.{}", field),
              field,
              std::format("{} uid {} does not exist", field, *ref));
    }
    if (ev.fraction
        && (!std::isfinite(*ev.fraction) || !(*ev.fraction > 0.0)
            || *ev.fraction > 1.0))
    {
      e.error("range.fraction",
              "fraction",
              std::format("{} must be in (0, 1]", *ev.fraction));
    }
  }

  static void admittance(const Element& e, const Event& ev)
  {
    const bool gb = ev.g || ev.b;
    const bool rx = ev.r || ev.x;
    if (gb && rx) {
      e.warning("event.admittance", "r", "both g/b and r/x given: g/b is used");
    }
    if (!gb && rx && ev.r.value_or(0.0) == 0.0 && ev.x.value_or(0.0) == 0.0) {
      e.error("event.admittance",
              "x",
              "zero fault impedance (r = x = 0): leave both unset for "
              "a bolted fault");
    }
  }

private:
  const NetworkCase* m_nc_;
  const DynamicSystem* m_dyn_;
  const ValidateOptions* m_opts_;
  ValidationResult* m_sink_;
  std::flat_map<Uid, std::size_t> m_bus_;
  std::flat_map<Uid, std::size_t> m_line_;
  std::flat_map<Uid, std::size_t> m_gen_;
  std::flat_map<Uid, std::size_t> m_demand_;
  std::vector<MachineInfo> m_machine_;
};

}  // namespace

const CaseCheckRegistry& case_check_registry()
{
  static const CaseCheckRegistry registry = []
  {
    CaseCheckRegistry r;
    const auto fam = [&r](std::string name,
                          std::string description,
                          void (CaseValidator::*pass)())
    {
      r.add(
          std::move(name),
          [pass](ValidationResult& out, const CaseView& v)
          { (CaseValidator(v, out).*pass)(); },
          CheckCost::cheap,
          std::move(description));
    };
    fam("network",
        "options, buses, lines, generators, demands",
        &CaseValidator::network);
    fam("machines",
        "machine model ranges, orderings and assignment",
        &CaseValidator::machines);
    fam("converters", "REGC_A ranges and refs", &CaseValidator::converters);
    fam("controllers",
        "exciters, governors, PSS: ranges and refs",
        &CaseValidator::controllers);
    fam("loads", "ZIP and exponential loads", &CaseValidator::loads);
    fam("names", "unique bus and device names", &CaseValidator::names);
    fam("events", "event types, refs and times", &CaseValidator::events);
    r.add("protections",
          validate_protections,
          CheckCost::cheap,
          "meters, relays, EDAC/EDAG: refs and thresholds");
    return r;
  }();
  return registry;
}

ValidationResult validate_case(const NetworkCase& nc,
                               const DynamicSystem& dyn,
                               const ValidateOptions& opts)
{
  // gtopt's runner: serial (a stability case is small), findings merged
  // in registration order with the family stamped on each
  CaseView view {.net = nc, .dyn = dyn, .opts = opts};
  return run_checks(
      case_check_registry(), view, CheckRunOptions {.threads = 1});
}

}  // namespace gtopt::stab
