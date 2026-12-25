// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      gtopt_case.cpp
 * @brief     A stability case from a gtopt planning and its AC operating
 *            point
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 */

#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <format>
#include <initializer_list>
#include <map>
#include <memory>
#include <numbers>
#include <optional>
#include <ranges>
#include <set>
#include <string>
#include <system_error>
#include <tuple>
#include <utility>
#include <variant>
#include <vector>

#include <daw/json/daw_json_link.h>
#include <gtopt/ac_check.hpp>
#include <gtopt/ac_network.hpp>
#include <gtopt/array_index_traits.hpp>
#include <gtopt/bus_lp.hpp>
#include <gtopt/compressed_text_file.hpp>
#include <gtopt/csv_table_writer.hpp>
#include <gtopt/demand_lp.hpp>
#include <gtopt/generator_lp.hpp>
#include <gtopt/gtopt_json_io.hpp>
#include <gtopt/json_canonical.hpp>
#include <gtopt/line_lp.hpp>
#include <gtopt/planning.hpp>
#include <gtopt/planning_options_lp.hpp>
#include <gtopt/sha256.hpp>
#include <gtopt/simulation_lp.hpp>
#include <gtopt/stage_lp.hpp>
#include <gtopt/system_lp.hpp>
#include <gtopt/table_access.hpp>
#include <gtopt_stability/gtopt_case.hpp>
#include <gtopt_stability/simulation.hpp>

namespace gtopt::stab
{
namespace
{

constexpr double gc_nan = std::numeric_limits<double>::quiet_NaN();
constexpr double gc_inf = std::numeric_limits<double>::infinity();

/// One `ac_check_op_<cls>_*` table as columns by name.
class OpTable
{
public:
  OpTable(ArrowTable t, std::string name)
      : m_table_(std::move(t))
      , m_name_(std::move(name))
  {
  }

  [[nodiscard]] const std::string& name() const { return m_name_; }

  /// The first of @p cols the table lacks (empty: it has them all).  A
  /// missing column is an error, never a default (review P0-E).
  [[nodiscard]] std::string missing(
      std::initializer_list<std::string_view> cols) const
  {
    for (const auto c : cols) {
      if (!m_table_.has(c)) {
        return std::string {c};
      }
    }
    return {};
  }

  /// The first of @p cols that is null (or not a number) at @p row.
  [[nodiscard]] std::string null_at(
      std::int64_t row, std::initializer_list<std::string_view> cols) const
  {
    for (const auto c : cols) {
      if (std::isnan(num(row, c))) {
        return std::string {c};
      }
    }
    return {};
  }

  [[nodiscard]] std::int64_t rows() const { return m_table_.num_rows(); }

  /// Number at (@p row, @p col); NaN when null or absent.
  [[nodiscard]] double num(std::int64_t row, std::string_view col) const
  {
    return m_table_.number(row, col).value_or(gc_nan);
  }

  [[nodiscard]] int integer(std::int64_t row, std::string_view col) const
  {
    const double v = num(row, col);
    return std::isnan(v) ? -1 : static_cast<int>(std::lround(v));
  }

  [[nodiscard]] std::string text(std::int64_t row, std::string_view col) const
  {
    return m_table_.text(row, col).value_or(std::string {});
  }

  /// The row belongs to block @p k.
  [[nodiscard]] bool in(std::int64_t row, const OpKey& k) const
  {
    return integer(row, "scenario") == k.scenario
        && integer(row, "stage") == k.stage && integer(row, "block") == k.block;
  }

private:
  TableView m_table_;
  std::string m_name_;
};

/// "column X missing in T" / "null X in row r of T", or empty.
std::string gc_check(const OpTable& t,
                     std::int64_t r,
                     std::initializer_list<std::string_view> nonnull)
{
  if (const auto c = t.null_at(r, nonnull); !c.empty()) {
    return std::format(
        "operating point table '{}': '{}' is null in row {}", t.name(), c, r);
  }
  return {};
}

/// Every `ac_check_op_<cls>_*` table of @p dir (one per scene / phase).
std::expected<std::vector<OpTable>, std::string> gc_read_tables(
    const std::filesystem::path& dir, std::string_view cls)
{
  const auto prefix = std::format("ac_check_op_{}_s", cls);
  std::set<std::string> stems;
  std::error_code ec;
  for (const auto& e : std::filesystem::directory_iterator(dir, ec)) {
    const auto name = e.path().filename().string();
    if (name.starts_with(prefix)) {
      stems.insert(name);
    }
  }
  if (ec) {
    return std::unexpected(
        std::format("cannot list '{}': {}", dir.string(), ec.message()));
  }
  std::vector<OpTable> out;
  std::set<std::string> done;
  for (const auto& name : stems) {
    const auto pos = name.find(".parquet");
    if (pos != std::string::npos) {
      const auto stem = name.substr(0, pos);
      if (!done.insert(stem).second) {
        continue;
      }
      auto t = parquet_read_table(dir / stem);
      if (!t) {
        return std::unexpected(t.error());
      }
      out.emplace_back(*t, stem);
    } else if (name.contains(".csv")) {
      const auto stem = name.substr(0, name.find(".csv"));
      if (!done.insert(stem).second) {
        continue;
      }
      auto t = read_csv_table_file(dir / name);
      if (!t) {
        return std::unexpected(t.error());
      }
      out.emplace_back(*t, stem);
    }
  }
  if (out.empty()) {
    return std::unexpected(
        std::format("no {}* table in '{}' (run gtopt with "
                    "model_options.ac_check_emit_operating_points = true)",
                    prefix,
                    dir.string()));
  }
  return out;
}

Uid gc_uid(const OpTable& t, std::int64_t r)
{
  return Uid {t.integer(r, "uid")};
}

/// Bus uid of a gtopt element reference.
Uid gc_bus_uid(const SystemLP& system, const SingleId& id)
{
  if (const auto* u = std::get_if<Uid>(&id)) {
    return *u;
  }
  for (const auto& b : system.elements<BusLP>()) {
    if (b.bus().name == std::get<Name>(id)) {
      return b.uid();
    }
  }
  return Uid {unknown_uid};
}

}  // namespace

std::expected<OperatingPoint, std::string> read_operating_point(
    const std::filesystem::path& dir, const OpKey& key)
{
  OperatingPoint op {.key = key};
  bool found = false;
  auto meta = gc_read_tables(dir, "meta");
  if (!meta) {
    return std::unexpected(meta.error());
  }
  for (const auto& t : *meta) {
    if (const auto c =
            t.missing({"scenario", "stage", "block", "converged", "network"});
        !c.empty())
    {
      return std::unexpected(std::format(
          "operating point table '{}' has no column '{}'", t.name(), c));
    }
    for (std::int64_t r = 0; r < t.rows(); ++r) {
      if (t.in(r, key)) {
        if (const auto e = gc_check(t, r, {"converged"}); !e.empty()) {
          return std::unexpected(e);
        }
        found = true;
        op.converged = t.integer(r, "converged") == 1;
        op.network = t.text(r, "network");
      }
    }
  }
  if (!found) {
    return std::unexpected(
        std::format("no operating point of scenario {} stage {} block {} "
                    "in '{}'",
                    key.scenario,
                    key.stage,
                    key.block,
                    dir.string()));
  }
  // every column a class needs must be there; `fn` returns an error
  // text for a null value (empty: fine)
  const auto each = [&](std::string_view cls,
                        std::initializer_list<std::string_view> cols,
                        auto&& fn) -> std::expected<void, std::string>
  {
    auto tables = gc_read_tables(dir, cls);
    if (!tables) {
      return std::unexpected(tables.error());
    }
    for (const auto& t : *tables) {
      if (const auto c = t.missing({"scenario", "stage", "block"}); !c.empty())
      {
        return std::unexpected(std::format(
            "operating point table '{}' has no column '{}'", t.name(), c));
      }
      if (const auto c = t.missing(cols); !c.empty()) {
        return std::unexpected(
            std::format("operating point table '{}' has no column '{}' "
                        "(written by an older gtopt?)",
                        t.name(),
                        c));
      }
      for (std::int64_t r = 0; r < t.rows(); ++r) {
        if (t.in(r, key)) {
          if (const auto e = fn(t, r); !e.empty()) {
            return std::unexpected(e);
          }
        }
      }
    }
    return {};
  };
  if (auto e = each("bus",
                    {"uid", "vm", "va", "slack", "b_shunt"},
                    [&](const OpTable& t, std::int64_t r) -> std::string
                    {
                      if (auto err = gc_check(
                              t, r, {"uid", "vm", "va", "slack", "b_shunt"});
                          !err.empty())
                      {
                        return err;
                      }
                      op.buses.push_back({
                          .uid = gc_uid(t, r),
                          .vm = t.num(r, "vm"),
                          .va = t.num(r, "va"),
                          .slack = t.integer(r, "slack") == 1,
                          .b_shunt = t.num(r, "b_shunt"),
                      });
                      return {};
                    });
      !e)
  {
    return std::unexpected(e.error());
  }
  if (auto e = each(
          "generator",
          {"uid", "status", "p", "q", "vset"},
          [&](const OpTable& t, std::int64_t r) -> std::string
          {
            if (auto err = gc_check(t, r, {"uid", "status"}); !err.empty()) {
              return err;
            }
            // a unit in service needs its P and Q (vset is
            // null for a PQ unit)
            if (t.integer(r, "status") != 0) {
              if (auto err = gc_check(t, r, {"p", "q"}); !err.empty()) {
                return err;
              }
            }
            op.generators.push_back({
                .uid = gc_uid(t, r),
                .status = t.integer(r, "status"),
                .p = t.num(r, "p"),
                .q = t.num(r, "q"),
                .vset = t.num(r, "vset"),
            });
            return {};
          });
      !e)
  {
    return std::unexpected(e.error());
  }
  if (auto e = each("demand",
                    {"uid", "p", "q"},
                    [&](const OpTable& t, std::int64_t r) -> std::string
                    {
                      if (auto err = gc_check(t, r, {"uid", "p", "q"});
                          !err.empty()) {
                        return err;
                      }
                      op.demands.push_back({
                          .uid = gc_uid(t, r),
                          .p = t.num(r, "p"),
                          .q = t.num(r, "q"),
                      });
                      return {};
                    });
      !e)
  {
    return std::unexpected(e.error());
  }
  // DC links: a point without the dclink table has none; the loader
  // refuses it when the planning has an active DC link
  if (gc_read_tables(dir, "dclink").has_value()) {
    if (auto e = each("dclink",
                      {"uid", "bus_a", "bus_b", "p_a", "p_b"},
                      [&](const OpTable& t, std::int64_t r) -> std::string
                      {
                        if (auto err = gc_check(
                                t, r, {"uid", "bus_a", "bus_b", "p_a", "p_b"});
                            !err.empty())
                        {
                          return err;
                        }
                        op.dc_links.push_back({
                            .uid = gc_uid(t, r),
                            .bus_a = Uid {t.integer(r, "bus_a")},
                            .bus_b = Uid {t.integer(r, "bus_b")},
                            .p_a = t.num(r, "p_a"),
                            .p_b = t.num(r, "p_b"),
                        });
                        return {};
                      });
        !e)
    {
      return std::unexpected(e.error());
    }
  }
  if (auto e = each("line",
                    {"uid", "in_service", "tap", "shift_deg"},
                    [&](const OpTable& t, std::int64_t r) -> std::string
                    {
                      if (auto err = gc_check(
                              t, r, {"uid", "in_service", "tap", "shift_deg"});
                          !err.empty())
                      {
                        return err;
                      }
                      op.lines.push_back({
                          .uid = gc_uid(t, r),
                          .in_service = t.integer(r, "in_service") == 1,
                          .tap = t.num(r, "tap"),
                          .shift_deg = t.num(r, "shift_deg"),
                          .p_lp = t.num(r, "p_lp"),
                          .p_ac = t.num(r, "p_ac"),
                      });
                      return {};
                    });
      !e)
  {
    return std::unexpected(e.error());
  }
  return op;
}

namespace
{

/// An older gtopt has no `AcCheckConfig::tie_mode` (its AC
/// check always floors) nor `LineBranch::tie`.
/// TODO(gtopt.lock): drop both bridges when the pinned gtopt has both.
template<class Config>
[[nodiscard]] acpf::ZeroImpedanceMode gc_config_tie_mode(const Config& cfg)
{
  if constexpr (requires { cfg.tie_mode; }) {
    return cfg.tie_mode;
  } else {
    return acpf::ZeroImpedanceMode::floor;
  }
}

/// The LP treats the branch as a zero-impedance tie, or |z| is below
/// the stamp floor (gtopt's flag: no threshold of our own).
template<class Branch>
[[nodiscard]] bool gc_is_tie_branch(const Branch& lb)
{
  if constexpr (requires { lb.tie; }) {
    return lb.tie || acpf::is_zero_impedance(lb.br);
  } else {
    return acpf::is_zero_impedance(lb.br);
  }
}

}  // namespace

acpf::ZeroImpedanceMode gtopt_run_tie_mode(const ModelOptions& mo)
{
  return gc_config_tie_mode(AcCheckConfig::from(mo));
}

std::expected<std::optional<acpf::ZeroImpedanceMode>, std::string>
gtopt_manifest_tie_mode(const std::filesystem::path& dir, Uid stage_uid)
{
  for (const auto& d : {dir, dir.parent_path()}) {
    const auto path = d / "gtopt_manifest.json";
    std::error_code ec;
    if (d.empty() || !std::filesystem::is_regular_file(path, ec)) {
      continue;
    }
    auto text = read_text_file(path);
    if (!text) {
      return std::unexpected(
          std::format("{}: {}", path.string(), text.error()));
    }
    // gtopt's JSON library (its manifest writer has no reader)
    const auto doc = jcs::parse(*text);
    if (!doc) {
      return std::unexpected(std::format("{}: {}", path.string(), doc.error()));
    }
    const auto* fps = doc->find("network_fingerprints");
    if (fps == nullptr || !fps->is_array()) {
      return std::nullopt;
    }
    for (const auto& e : fps->items) {
      const auto* st = e.find("stage_uid");
      const auto* mode = e.find("zero_impedance_mode");
      if (st == nullptr || mode == nullptr || !mode->is_string()
          || st->text != std::to_string(static_cast<long long>(stage_uid)))
      {
        continue;
      }
      // TODO(gtopt.lock): parse_zero_impedance_mode of the pinned gtopt
      std::optional<acpf::ZeroImpedanceMode> m;
      for (const auto z : {acpf::ZeroImpedanceMode::floor,
                           acpf::ZeroImpedanceMode::open,
                           acpf::ZeroImpedanceMode::merge})
      {
        if (acpf::zero_impedance_mode_name(z) == mode->text) {
          m = z;
        }
      }
      if (!m) {
        return std::unexpected(std::format(
            "{}: unknown zero_impedance_mode '{}'", path.string(), mode->text));
      }
      return m;
    }
    return std::nullopt;
  }
  return std::nullopt;
}

std::expected<GtoptCase, std::string> gtopt_case_from_system(
    const SystemLP& system,
    const StageLP& stage,
    const OperatingPoint& op,
    const GtoptCaseOptions& case_options)
{
  GtoptCase out;
  // the zero-impedance policy: the run's, unless asked otherwise
  // the run's: as its manifest records it, else from the planning
  const auto options_mode =
      gtopt_run_tie_mode(system.options().model_options());
  const auto run_mode = case_options.run_tie_mode.value_or(options_mode);
  if (run_mode != options_mode) {
    out.approximations.push_back(std::format(
        "the run's manifest records ac_check_tie_mode '{}', the planning "
        "options give '{}': the manifest's is used",
        acpf::zero_impedance_mode_name(run_mode),
        acpf::zero_impedance_mode_name(options_mode)));
  }
  const auto& options = case_options;
  const auto mode = options.zero_impedance.value_or(run_mode);
  if (mode != run_mode) {
    const auto msg = std::format(
        "zero-impedance mode '{}' differs from the run's ac_check_tie_mode "
        "'{}' the operating point was solved with",
        acpf::zero_impedance_mode_name(mode),
        acpf::zero_impedance_mode_name(run_mode));
    if (!options.allow_tie_mode_mismatch) {
      return std::unexpected(msg);
    }
    out.approximations.push_back(msg);
  }
  const auto fp = acpf::network_fingerprint(system, stage, options.pu_base_mva);
  out.network_sha256 = fp.sha256;
  if (op.network != std::format("sha256:{}", fp.sha256)) {
    return std::unexpected(std::format(
        "the operating point was computed on network '{}', the planning "
        "stage {} is 'sha256:{}'",
        op.network,
        stage.uid(),
        fp.sha256));
  }
  if (!op.converged) {
    return std::unexpected(std::format(
        "the operating point of scenario {} stage {} block {} did not "
        "converge in gtopt's AC check",
        op.key.scenario,
        op.key.stage,
        op.key.block));
  }
  // the fingerprint rows: gtopt's own, never recomputed here
  out.network_rows = acpf::network_rows(system, stage, options.pu_base_mva);
  const auto net =
      acpf::network_from_system(system,
                                stage,
                                {
                                    .s_base_mva = options.s_base,
                                    .pu_base_mva = options.pu_base_mva,
                                    .zero_impedance = mode,
                                });
  const auto& uids = net.buses.uids();
  // `merge`: a bus joined to others by zero-impedance branches is its
  // group's representative bus (the smallest index)
  const auto rep_uid = [&](Uid u) -> Uid
  {
    if (net.bus_map.empty()) {
      return u;
    }
    const int i = net.buses(SingleId {u});
    return i < 0 ? u
                 : uids[static_cast<std::size_t>(
                       net.bus_map[static_cast<std::size_t>(i)])];
  };
  auto& nc = out.network;
  nc.options.s_base = options.s_base;
  // the frequency base: the caller's, else the planning's
  // `model_options.f_base`, else 50 Hz — never a silent 50 for a 60 Hz
  // system whose planning says so
  const auto& plan_f = system.options().model_options().f_base;
  const double f_base = options.f_base.value_or(plan_f.value_or(50.0));
  if (!(f_base > 0.0) || !std::isfinite(f_base)) {
    return std::unexpected(std::format("f_base = {} Hz must be > 0", f_base));
  }
  if (options.f_base && plan_f && *plan_f != *options.f_base) {
    out.approximations.push_back(
        std::format("f_base {:g} Hz given by the caller overrides the "
                    "planning's model_options.f_base {:g} Hz",
                    *options.f_base,
                    *plan_f));
  }
  nc.options.f_base = f_base;
  nc.options.name = std::string {system.name()};

  // buses: the energised ones of the point (merged into their
  // representative under `merge`: shunts summed, slack kept)
  std::map<Uid, const OperatingPoint::Bus*> op_bus;
  for (const auto& b : op.buses) {
    op_bus[b.uid] = &b;
  }
  std::map<Uid, std::size_t> bus_pos;
  for (const auto& bus : system.elements<BusLP>()) {
    const auto it = op_bus.find(bus.uid());
    if (it == op_bus.end() || rep_uid(bus.uid()) != bus.uid()) {
      continue;
    }
    bus_pos[bus.uid()] = nc.bus_array.size();
    nc.bus_array.push_back({
        .uid = bus.uid(),
        .name = bus.bus().name,
        .type = OptName {"pq"},
        .voltage = bus.bus().voltage,
        .b_shunt = 0.0,
    });
  }
  for (const auto& b : op.buses) {
    const auto it = bus_pos.find(rep_uid(b.uid));
    if (it == bus_pos.end()) {
      continue;
    }
    auto& nb = nc.bus_array[it->second];
    nb.b_shunt = nb.b_shunt.value_or(0.0) + b.b_shunt;
    if (b.slack) {
      nb.type = "slack";
    }
    if (b.uid != nb.uid) {
      out.merged_buses.emplace_back(b.uid, nb.uid);
    } else {
      // the point's voltage: the stability load flow starts there and
      // only repairs it (LoadFlowPoint::dv_operating_point)
      nb.vm = b.vm;
      nb.va_deg = b.va * 180.0 / std::numbers::pi;
    }
  }
  // generators in service: P / Q / vset of the point (Q per unit is
  // gtopt's acpf::split_bus_q: never split here), capability limits
  std::map<Uid, const GeneratorLP*> gen_of;
  for (const auto& g : system.elements<GeneratorLP>()) {
    gen_of[g.uid()] = &g;
  }
  for (const auto& og : op.generators) {
    if (og.status == 0 && !options.off_units_inactive) {
      continue;
    }
    const auto it = gen_of.find(og.uid);
    if (it == gen_of.end()) {
      return std::unexpected(std::format(
          "operating point generator {} is not in the planning", og.uid));
    }
    const auto& gen = it->second->generator();
    const Uid bus = rep_uid(gc_bus_uid(system, gen.bus));
    if (!bus_pos.contains(bus)) {
      continue;  // on a de-energised bus
    }
    if (og.status == 0) {
      // committed off (u = 0): in the case, out of service
      // (out_of_service.hpp), no Q capability
      nc.generator_array.push_back({
          .uid = og.uid,
          .name = gen.name,
          .active = false,
          .bus = bus,
          .pgen = 0.0,
          .qgen = 0.0,
      });
      out.q_limits.push_back({.uid = og.uid, .qmin = 0.0, .qmax = 0.0});
      out.q_machine.push_back(0.0);
      continue;
    }
    nc.generator_array.push_back({
        .uid = og.uid,
        .name = gen.name,
        .bus = bus,
        .pgen = og.p,
        .qgen = og.q,
        .v_set = std::isnan(og.vset) ? OptReal {} : OptReal {og.vset},
    });
    if (!std::isnan(og.vset)) {
      auto& type = nc.bus_array[bus_pos.at(bus)].type;
      if (type.value_or("pq") == "pq") {
        type = "pv";
      }
    }
    const double smax = gen.smax.value_or(gc_nan);
    const double cap = std::isnan(smax)
        ? gc_inf
        : std::sqrt(std::max((smax * smax) - (og.p * og.p), 0.0));
    out.q_limits.push_back({
        .uid = og.uid,
        .qmin = gen.qmin.value_or(-cap),
        .qmax = gen.qmax.value_or(cap),
    });
    // the capability splits the bus Q in the stability load flow the
    // way gtopt split it (acpf::split_bus_q on the same ranges)
    const auto& ql = out.q_limits.back();
    auto& ng = nc.generator_array.back();
    ng.qmin = std::isfinite(ql.qmin) ? OptReal {ql.qmin} : OptReal {};
    ng.qmax = std::isfinite(ql.qmax) ? OptReal {ql.qmax} : OptReal {};
    out.q_machine.push_back(og.q);
  }
  // demands
  std::map<Uid, const DemandLP*> dem_of;
  Uid max_demand {0};
  for (const auto& d : system.elements<DemandLP>()) {
    dem_of[d.uid()] = &d;
    max_demand = std::max(max_demand, d.uid());
  }
  for (const auto& od : op.demands) {
    const auto it = dem_of.find(od.uid);
    if (it == dem_of.end()) {
      return std::unexpected(std::format(
          "operating point demand {} is not in the planning", od.uid));
    }
    const auto& dem = it->second->demand();
    const Uid bus = rep_uid(gc_bus_uid(system, dem.bus));
    if (!bus_pos.contains(bus)) {
      continue;
    }
    nc.demand_array.push_back({
        .uid = od.uid,
        .name = dem.name,
        .bus = bus,
        .p = od.p,
        .q = od.q,
    });
    // the load's voltage dependency: gtopt's ZipLoad, where an
    // all-zero triple is the fixed PQ load
    if (dem.zip) {
      const auto& z = *dem.zip;
      const auto triple = [&](double zz, double ii, double pp, char axis)
          -> std::expected<std::array<double, 3>, std::string>
      {
        const double sum = zz + ii + pp;
        if (zz == 0.0 && ii == 0.0 && pp == 0.0) {
          return std::array<double, 3> {0.0, 0.0, 1.0};
        }
        if (zz < 0.0 || ii < 0.0 || pp < 0.0 || std::abs(sum - 1.0) > 1e-6) {
          return std::unexpected(
              std::format("demand {} '{}': zip {} shares {:g} / {:g} / {:g} "
                          "must be >= 0 and sum to 1",
                          od.uid,
                          dem.name,
                          axis,
                          zz,
                          ii,
                          pp));
        }
        return std::array<double, 3> {zz, ii, pp};
      };
      const auto p3 = triple(z.pz, z.pi, z.pp, 'P');
      if (!p3) {
        return std::unexpected(p3.error());
      }
      const auto q3 = triple(z.qz, z.qi, z.qp, 'Q');
      if (!q3) {
        return std::unexpected(q3.error());
      }
      out.zip_loads.push_back({
          .uid = od.uid,
          .name = dem.name,
          .demand = od.uid,
          .pz = (*p3)[0],
          .pi = (*p3)[1],
          .pp = (*p3)[2],
          .qz = (*q3)[0],
          .qi = (*q3)[1],
          .qp = (*q3)[2],
      });
    }
  }
  // branches: gtopt's own stamp data, the point's status / tap / shift;
  // a zero-impedance branch takes the impedance the policy stamps
  // (acpf::stamped_impedance: floored, or open), never 1/(0 + 0j)
  std::map<Uid, const OperatingPoint::Line*> op_line;
  for (const auto& l : op.lines) {
    op_line[l.uid] = &l;
  }
  const auto& lines = system.elements<LineLP>();
  std::set<std::size_t> ac_lines;
  for (const auto& lb : net.branches) {
    ac_lines.insert(lb.line);
    const auto& line = lines[lb.line];
    const Uid a = uids[static_cast<std::size_t>(lb.br.from)];
    const Uid b = uids[static_cast<std::size_t>(lb.br.to)];
    const auto it = op_line.find(line.uid());
    bool on = it != op_line.end() && it->second->in_service
        && bus_pos.contains(a) && bus_pos.contains(b);
    const auto z = acpf::stamped_impedance(lb.br, mode);
    if (gc_is_tie_branch(lb)) {
      out.zero_impedance_lines.push_back(line.uid());
      if (std::abs(z) == 0.0) {
        on = false;  // `open`: no series element
      }
      out.approximations.push_back(
          std::format("line {} has zero impedance: {} ({})",
                      line.uid(),
                      std::abs(z) == 0.0
                          ? "open, out of the DAE"
                          : std::format("stamped as x = {:g} p.u.", z.imag()),
                      acpf::zero_impedance_mode_name(mode)));
    }
    nc.line_array.push_back({
        .uid = line.uid(),
        .name = line.line().name,
        .active = on,
        .bus_a = a,
        .bus_b = b,
        .r = z.real(),
        .x = z.imag(),
        .b = lb.br.b,
        .tap = it != op_line.end() ? it->second->tap : lb.br.tap,
        .shift = it != op_line.end() ? it->second->shift_deg
                                     : lb.br.shift * 180.0 / std::numbers::pi,
    });
  }
  if (mode == acpf::ZeroImpedanceMode::merge && net.zero_impedance_branches > 0)
  {
    out.approximations.push_back(
        std::format("{} zero-impedance branches merged their buses ({} "
                    "buses folded into a representative)",
                    net.zero_impedance_branches,
                    out.merged_buses.size()));
  }
  // DC links: constant injections at both ends (never dropped), each end
  // a demand with its own derived uid past the planning's demands
  std::set<Uid> seen_dc;
  Uid next_uid = max_demand;
  for (const auto& dc : op.dc_links) {
    seen_dc.insert(dc.uid);
    out.dc_links.push_back(dc.uid);
    GtoptCase::DcEnds ends {
        .uid = dc.uid, .bus_a = dc.bus_a, .bus_b = dc.bus_b};
    for (const auto& [bus, p, end] : {std::tuple {dc.bus_a, dc.p_a, 'a'},
                                      std::tuple {dc.bus_b, dc.p_b, 'b'}})
    {
      const Uid at = rep_uid(bus);
      if (!bus_pos.contains(at)) {
        continue;
      }
      next_uid = Uid {next_uid + 1};
      (end == 'a' ? ends.demand_a : ends.demand_b) = next_uid;
      nc.demand_array.push_back({
          .uid = next_uid,
          .name = std::format("dc_link {} end {}", dc.uid, end),
          .bus = at,
          .p = -p,
          .q = 0.0,
      });
    }
    out.dc_link_ends.push_back(ends);
    out.approximations.push_back(std::format(
        "dc_link {} modelled as constant injections: {:.6f} MW at bus {} "
        "(demand {}), {:.6f} MW at bus {} (demand {}) (Q = 0)",
        dc.uid,
        dc.p_a,
        dc.bus_a,
        ends.demand_a,
        dc.p_b,
        dc.bus_b,
        ends.demand_b));
  }
  for (std::size_t k = 0; k < lines.size(); ++k) {
    if (!ac_lines.contains(k) && lines[k].is_active(stage)
        && !seen_dc.contains(lines[k].uid()))
    {
      // a line left out of the AC branches: a DC link, or a merged
      // zero-impedance branch (not a link at all)
      const auto& l = lines[k].line();
      const Uid a = gc_bus_uid(system, l.bus_a);
      const Uid b = gc_bus_uid(system, l.bus_b);
      if (rep_uid(a) == rep_uid(b)) {
        continue;
      }
      return std::unexpected(std::format(
          "DC link {} has no flow in the operating point (an older point "
          "without the dclink table?): it would be dropped",
          lines[k].uid()));
    }
  }
  return out;
}

std::expected<GtoptCase, std::string> load_gtopt_case(
    const std::vector<std::string>& planning_files,
    const std::filesystem::path& op_dir,
    const OpKey& key,
    const GtoptCaseOptions& options)
{
  // several planning files: gtopt's merge_by_uid (the rule of
  // `gtopt --dump-case`; on files the legacy merge accepts, the same
  // Planning)
  auto planning =
      parse_planning_files(planning_files, {}, {}, PlanningMergeRule::by_uid);
  if (!planning) {
    return std::unexpected(planning.error());
  }
  auto op = read_operating_point(op_dir, key);
  if (!op) {
    return std::unexpected(op.error());
  }
  const PlanningOptionsLP options_lp(planning->options);
  SimulationLP simulation_lp(planning->simulation, options_lp);
  const SystemLP system_lp(planning->system, simulation_lp);
  const auto& stages = simulation_lp.stages();
  const auto it = std::ranges::find_if(
      stages, [&](const auto& s) { return s.uid() == key.stage; });
  if (it == stages.end()) {
    return std::unexpected(
        std::format("stage {} is not in the planning", key.stage));
  }
  // the p.u. base of gtopt's AC check: the one the point was solved on
  auto opts = options;
  opts.pu_base_mva =
      AcCheckConfig::from(planning->options.model_options).base_mva;
  if (!opts.run_tie_mode) {
    auto recorded = gtopt_manifest_tie_mode(op_dir, key.stage);
    if (!recorded) {
      return std::unexpected(recorded.error());
    }
    opts.run_tie_mode = *recorded;
  }
  return gtopt_case_from_system(system_lp, *it, *op, opts);
}

std::size_t merge_zip_loads(DynamicSystem& dyn,
                            const std::vector<ZipLoad>& zips)
{
  std::size_t added = 0;
  for (const auto& z : zips) {
    if (std::ranges::any_of(dyn.zip_load_array,
                            [&](const ZipLoad& r)
                            { return r.demand == z.demand; }))
    {
      continue;  // the dyn.json's own record wins
    }
    dyn.zip_load_array.push_back(z);
    ++added;
  }
  return added;
}

std::vector<acpf::NetworkRow> stab_network_rows(const NetworkCase& nc)
{
  // gtopt's row builders on the case's own base: no unit conversion here
  const double sb = nc.options.sbase();
  std::vector<acpf::NetworkRow> buses;
  for (const auto& b : nc.bus_array) {
    // b_shunt is already MVAr at 1 p.u.
    buses.push_back(acpf::bus_row_per_unit(
        b.uid, b.b_shunt.value_or(0.0), b.voltage.value_or(0.0), 1.0));
  }
  std::ranges::sort(buses, {}, &acpf::NetworkRow::uid);
  std::vector<acpf::NetworkRow> lines;
  for (const auto& l : nc.line_array) {
    lines.push_back(acpf::branch_row_per_unit(
        l.uid,
        l.bus_a,
        l.bus_b,
        {
            .r = l.r,
            .x = l.x,
            .tap = l.tap.value_or(1.0),
            .b = l.b.value_or(0.0),
            .shift = l.shift.value_or(0.0) * std::numbers::pi / 180.0,
        },
        sb));
  }
  std::ranges::sort(lines, {}, &acpf::NetworkRow::uid);
  buses.insert(buses.end(), lines.begin(), lines.end());
  return buses;
}

std::string network_rows_sha256(const std::vector<acpf::NetworkRow>& rows)
{
  std::string text {acpf::k_network_fingerprint_header};
  text += '\n';
  for (const auto& row : rows) {
    text += acpf::canonical_row(row);
    text += '\n';
  }
  return sha256_hex(std::string_view {text});
}

std::string stab_network_sha256(const NetworkCase& nc)
{
  return network_rows_sha256(stab_network_rows(nc));
}

std::string gtopt_case_sha256(const GtoptCase& gc)
{
  return network_rows_sha256(gc.network_rows);
}

namespace
{

struct GcFingerprintOut
{
  std::string algorithm {};
  std::string network {};
  std::optional<std::vector<std::string>> rows {};
};

struct GcDiagnosticOut
{
  std::string severity {"error"};
  std::string family {"fingerprint"};
  std::string rule {"load"};
  std::string message {};
};

struct GcErrorOut
{
  bool ok {false};
  std::vector<GcDiagnosticOut> errors {};
};

}  // namespace
}  // namespace gtopt::stab

namespace daw::json
{
template<>
struct json_data_contract<gtopt::stab::GcFingerprintOut>
{
  using type =
      json_member_list<json_string<"algorithm", std::string>,
                       json_string<"network", std::string>,
                       json_array_null<"rows",
                                       std::optional<std::vector<std::string>>,
                                       std::string>>;
  static auto to_json_data(const gtopt::stab::GcFingerprintOut& v)
  {
    return std::forward_as_tuple(v.algorithm, v.network, v.rows);
  }
};

template<>
struct json_data_contract<gtopt::stab::GcDiagnosticOut>
{
  using type = json_member_list<json_string<"severity", std::string>,
                                json_string<"family", std::string>,
                                json_string<"rule", std::string>,
                                json_string<"message", std::string>>;
  static auto to_json_data(const gtopt::stab::GcDiagnosticOut& v)
  {
    return std::forward_as_tuple(v.severity, v.family, v.rule, v.message);
  }
};

template<>
struct json_data_contract<gtopt::stab::GcErrorOut>
{
  using type =
      json_member_list<json_bool<"ok">,
                       json_array<"errors", gtopt::stab::GcDiagnosticOut>>;
  static auto to_json_data(const gtopt::stab::GcErrorOut& v)
  {
    return std::forward_as_tuple(v.ok, v.errors);
  }
};
}  // namespace daw::json

namespace gtopt::stab
{
namespace
{

FingerprintResult gc_fail(int code, std::string_view rule, std::string message)
{
  GcErrorOut out;
  out.errors.push_back(
      {.rule = std::string {rule}, .message = std::move(message)});
  return {.exit_code = code, .json = daw::json::to_json(out) + "\n"};
}

FingerprintResult gc_ok(std::string hex,
                        const std::vector<acpf::NetworkRow>* rows)
{
  GcFingerprintOut out {
      .algorithm = "gtopt-network-v1",
      .network = std::move(hex),
  };
  if (rows != nullptr) {
    out.rows.emplace();
    for (const auto& r : *rows) {
      out.rows->push_back(acpf::canonical_row(r));
    }
  }
  return {.exit_code = 0, .json = daw::json::to_json(out) + "\n"};
}

}  // namespace

std::optional<OpKey> parse_op_key(std::string_view text)
{
  std::array<int, 3> k {};
  std::size_t n = 0;
  for (const auto part : std::views::split(text, ',')) {
    const std::string_view p {part.begin(), part.end()};
    if (n >= 3
        || std::from_chars(p.data(), p.data() + p.size(), k[n]).ec
            != std::errc {})
    {
      return std::nullopt;
    }
    ++n;
  }
  if (n != 3) {
    return std::nullopt;
  }
  return OpKey {.scenario = k[0], .stage = k[1], .block = k[2]};
}

FingerprintResult run_fingerprint(const FingerprintRequest& req)
{
  if (!req.case_path.empty() == !req.gtopt_case_path.empty()) {
    return gc_fail(
        2, "usage", "--fingerprint needs exactly one of --case, --gtopt-case");
  }
  if (!req.case_path.empty()) {
    auto nc = load_network_case(req.case_path);
    if (!nc) {
      return gc_fail(1, "load", nc.error());
    }
    const auto rows = stab_network_rows(*nc);
    return gc_ok(stab_network_sha256(*nc), req.rows ? &rows : nullptr);
  }
  if (!req.op_dir.empty()) {
    auto gc = load_gtopt_case({req.gtopt_case_path}, req.op_dir, req.key);
    if (!gc) {
      return gc_fail(1, "load", gc.error());
    }
    return gc_ok(gtopt_case_sha256(*gc),
                 req.rows ? &gc->network_rows : nullptr);
  }
  // a bare planning: its own stage fingerprint
  try {
    auto planning = parse_planning_files({req.gtopt_case_path});
    if (!planning) {
      return gc_fail(1, "load", planning.error());
    }
    const PlanningOptionsLP options_lp(planning->options);
    SimulationLP simulation_lp(planning->simulation, options_lp);
    const SystemLP system_lp(planning->system, simulation_lp);
    const auto& stages = simulation_lp.stages();
    const auto it = std::ranges::find_if(
        stages, [&](const auto& s) { return s.uid() == req.key.stage; });
    if (it == stages.end()) {
      return gc_fail(
          1,
          "load",
          std::format("stage {} is not in the planning", req.key.stage));
    }
    const double base =
        AcCheckConfig::from(planning->options.model_options).base_mva;
    const auto rows = acpf::network_rows(system_lp, *it, base);
    return gc_ok(acpf::network_fingerprint(system_lp, *it, base).sha256,
                 req.rows ? &rows : nullptr);
  } catch (const std::exception& e) {
    return gc_fail(1, "load", e.what());
  }
}

std::optional<FingerprintResult> fingerprint_command(
    const std::vector<std::string_view>& args)
{
  if (std::ranges::find(args, std::string_view {"--fingerprint"}) == args.end())
  {
    return std::nullopt;
  }
  FingerprintRequest req;
  for (std::size_t i = 0; i < args.size(); ++i) {
    const auto a = args[i];
    if (a == "--fingerprint") {
      continue;
    }
    if (a == "--rows") {
      req.rows = true;
      continue;
    }
    if (i + 1 >= args.size()) {
      return gc_fail(2, "usage", std::format("missing value for {}", a));
    }
    const auto v = args[++i];
    if (a == "--case") {
      req.case_path = v;
    } else if (a == "--gtopt-case") {
      req.gtopt_case_path = v;
    } else if (a == "--operating-point") {
      req.op_dir = v;
    } else if (a == "--block") {
      const auto key = parse_op_key(v);
      if (!key) {
        return gc_fail(
            2, "usage", std::format("--block wants s,t,b, got '{}'", v));
      }
      req.key = *key;
    } else {
      return gc_fail(
          2, "usage", std::format("unknown option {} with --fingerprint", a));
    }
  }
  return run_fingerprint(req);
}

}  // namespace gtopt::stab
