// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      network_projection.cpp
 * @brief     Reduced -> full network projection
 * @date      2026-12-09
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 */

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstddef>
#include <format>
#include <limits>
#include <map>
#include <numbers>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <vector>

#include <gtopt/ac_power_flow.hpp>
#include <gtopt/compressed_text_file.hpp>
#include <gtopt/json/json_parse_policy.hpp>
#include <gtopt_stability/gtopt_case.hpp>
#include <gtopt_stability/json/json_network_map.hpp>
#include <gtopt_stability/json/json_text.hpp>
#include <gtopt_stability/network_projection.hpp>
#include <gtopt_stability/network_util.hpp>
#include <gtopt_stability/out_of_service.hpp>

// ---- report JSON (NaN -> null through optionals) ---------------------

namespace gtopt::stab::np_json
{
namespace
{
struct Corridor
{
  Uid reduced_uid {unknown_uid};
  Int members {0};
  OptReal p_reduced_mw {};
  Real p_full_mw {0.0};
  OptReal error_mw {};
  OptReal error_pct {};
};

struct Injection
{
  Uid reduced_bus {unknown_uid};
  Real gen_reduced_mw {0.0};
  Real gen_full_mw {0.0};
  Real load_reduced_mw {0.0};
  Real load_full_mw {0.0};
};

struct Voltage
{
  Uid reduced_bus {unknown_uid};
  Uid full_bus {unknown_uid};
  Real vm_reduced_pu {0.0};
  Real vm_full_pu {0.0};
  Real dvm_pu {0.0};
  Real dva_deg {0.0};
};

struct Report
{
  Real max_error_mw {0.0};
  Real rms_error_mw {0.0};
  Real max_error_pct {0.0};
  Uid worst_corridor {unknown_uid};
  Real max_injection_error_mw {0.0};
  Real max_dvm_pu {0.0};
  Real max_dva_deg {0.0};
  Real losses_full_mw {0.0};
  OptReal losses_reduced_mw {};
  Real slack_redispatch_mw {0.0};
  /// set only with a distributed slack (single: omitted, as before)
  OptName slack_distribution {};
  OptReal distributed_mw {};
  OptInt slack_iterations {};
  Int lf_iterations {0};
  Real lf_mismatch_pu {0.0};
  Array<Corridor> corridor_array {};
  Array<Injection> injection_array {};
  Array<Voltage> voltage_array {};
  Array<Name> notes {};
};
}  // namespace
}  // namespace gtopt::stab::np_json

namespace daw::json
{
template<>
struct json_data_contract<gtopt::stab::np_json::Corridor>
{
  using T = gtopt::stab::np_json::Corridor;
  using type =
      json_member_list<json_number<"reduced_uid", gtopt::Uid>,
                       json_number<"members", gtopt::Int>,
                       json_number_null<"p_reduced_mw", gtopt::OptReal>,
                       json_number<"p_full_mw", gtopt::Real>,
                       json_number_null<"error_mw", gtopt::OptReal>,
                       json_number_null<"error_pct", gtopt::OptReal>>;

  constexpr static auto to_json_data(T const& v)
  {
    return std::forward_as_tuple(v.reduced_uid,
                                 v.members,
                                 v.p_reduced_mw,
                                 v.p_full_mw,
                                 v.error_mw,
                                 v.error_pct);
  }
};

template<>
struct json_data_contract<gtopt::stab::np_json::Injection>
{
  using T = gtopt::stab::np_json::Injection;
  using type = json_member_list<json_number<"reduced_bus", gtopt::Uid>,
                                json_number<"gen_reduced_mw", gtopt::Real>,
                                json_number<"gen_full_mw", gtopt::Real>,
                                json_number<"load_reduced_mw", gtopt::Real>,
                                json_number<"load_full_mw", gtopt::Real>>;

  constexpr static auto to_json_data(T const& v)
  {
    return std::forward_as_tuple(v.reduced_bus,
                                 v.gen_reduced_mw,
                                 v.gen_full_mw,
                                 v.load_reduced_mw,
                                 v.load_full_mw);
  }
};

template<>
struct json_data_contract<gtopt::stab::np_json::Voltage>
{
  using T = gtopt::stab::np_json::Voltage;
  using type = json_member_list<json_number<"reduced_bus", gtopt::Uid>,
                                json_number<"full_bus", gtopt::Uid>,
                                json_number<"vm_reduced_pu", gtopt::Real>,
                                json_number<"vm_full_pu", gtopt::Real>,
                                json_number<"dvm_pu", gtopt::Real>,
                                json_number<"dva_deg", gtopt::Real>>;

  constexpr static auto to_json_data(T const& v)
  {
    return std::forward_as_tuple(v.reduced_bus,
                                 v.full_bus,
                                 v.vm_reduced_pu,
                                 v.vm_full_pu,
                                 v.dvm_pu,
                                 v.dva_deg);
  }
};

template<>
struct json_data_contract<gtopt::stab::np_json::Report>
{
  using T = gtopt::stab::np_json::Report;
  using type = json_member_list<
      json_number<"max_error_mw", gtopt::Real>,
      json_number<"rms_error_mw", gtopt::Real>,
      json_number<"max_error_pct", gtopt::Real>,
      json_number<"worst_corridor", gtopt::Uid>,
      json_number<"max_injection_error_mw", gtopt::Real>,
      json_number<"max_dvm_pu", gtopt::Real>,
      json_number<"max_dva_deg", gtopt::Real>,
      json_number<"losses_full_mw", gtopt::Real>,
      json_number_null<"losses_reduced_mw", gtopt::OptReal>,
      json_number<"slack_redispatch_mw", gtopt::Real>,
      json_string_null<"slack_distribution", gtopt::OptName>,
      json_number_null<"distributed_mw", gtopt::OptReal>,
      json_number_null<"slack_iterations", gtopt::OptInt>,
      json_number<"lf_iterations", gtopt::Int>,
      json_number<"lf_mismatch_pu", gtopt::Real>,
      json_array<"corridor_array", gtopt::stab::np_json::Corridor>,
      json_array<"injection_array", gtopt::stab::np_json::Injection>,
      json_array<"voltage_array", gtopt::stab::np_json::Voltage>,
      json_array<"notes", gtopt::Name>>;

  constexpr static auto to_json_data(T const& v)
  {
    return std::forward_as_tuple(v.max_error_mw,
                                 v.rms_error_mw,
                                 v.max_error_pct,
                                 v.worst_corridor,
                                 v.max_injection_error_mw,
                                 v.max_dvm_pu,
                                 v.max_dva_deg,
                                 v.losses_full_mw,
                                 v.losses_reduced_mw,
                                 v.slack_redispatch_mw,
                                 v.slack_distribution,
                                 v.distributed_mw,
                                 v.slack_iterations,
                                 v.lf_iterations,
                                 v.lf_mismatch_pu,
                                 v.corridor_array,
                                 v.injection_array,
                                 v.voltage_array,
                                 v.notes);
  }
};
}  // namespace daw::json

namespace gtopt::stab
{

namespace
{

constexpr double np_deg = 180.0 / std::numbers::pi;

[[nodiscard]] OptReal np_opt(double v) noexcept
{
  return std::isfinite(v) ? OptReal {v} : OptReal {};
}

/// full bus uid -> reduced bus uid, after the map checks.
struct NpGroups
{
  std::unordered_map<Uid, Uid> of {};

  [[nodiscard]] Uid at(Uid full_bus) const
  {
    const auto it = of.find(full_bus);
    return it == of.end() ? unknown_uid : it->second;
  }
};

[[nodiscard]] std::expected<NpGroups, std::string> np_groups(
    const NetworkCase& full,
    const NetworkMap& map,
    const ReducedDispatch& dispatch,
    std::vector<std::string>& notes)
{
  std::set<Uid> full_buses;
  for (const auto& b : full.bus_array) {
    full_buses.insert(b.uid);
  }
  std::set<Uid> reduced_buses;
  for (const auto& b : dispatch.buses) {
    reduced_buses.insert(b.uid);
  }
  NpGroups g;
  for (const auto& e : map.bus_array) {
    if (!full_buses.contains(e.full_uid)) {
      // a bus the full case merged (zero-impedance ties) or dropped
      // (a dead island): nothing of the network sits on it
      notes.push_back(std::format(
          "network map: bus {} not in the full network, skipped", e.full_uid));
      continue;
    }
    if (!reduced_buses.empty() && !reduced_buses.contains(e.reduced_uid)) {
      return std::unexpected(
          std::format("network map: bus {} maps to reduced bus {}, which "
                      "the dispatch does not have",
                      e.full_uid,
                      e.reduced_uid));
    }
    if (!g.of.try_emplace(e.full_uid, e.reduced_uid).second) {
      return std::unexpected(
          std::format("network map: bus {} is mapped twice", e.full_uid));
    }
  }
  for (const auto& b : full.bus_array) {
    if (!g.of.contains(b.uid)) {
      return std::unexpected(std::format(
          "network map: full bus {} ('{}') has no reduced bus", b.uid, b.name));
    }
  }
  return g;
}

/// Members of each reduced element, by ascending full uid.
using NpMembers = std::map<Uid, std::vector<const MapElement*>>;

[[nodiscard]] std::expected<NpMembers, std::string> np_members(
    const Array<MapElement>& entries,
    const std::set<Uid>& full_uids,
    std::string_view kind)
{
  NpMembers out;
  std::set<Uid> seen;
  for (const auto& e : entries) {
    if (!full_uids.contains(e.full_uid)) {
      return std::unexpected(std::format(
          "network map: {} {} is not in the full network", kind, e.full_uid));
    }
    if (!seen.insert(e.full_uid).second) {
      return std::unexpected(
          std::format("network map: {} {} is mapped twice", kind, e.full_uid));
    }
    out[e.reduced_uid].push_back(&e);
  }
  for (auto& [r, v] : out) {
    std::ranges::sort(v, {}, &MapElement::full_uid);
    const auto n_share = std::ranges::count_if(
        v, [](const auto* e) { return e->share.has_value(); });
    if (n_share != 0 && std::cmp_not_equal(n_share, v.size())) {
      return std::unexpected(
          std::format("network map: reduced {} {}: either every member "
                      "gives a share or none",
                      kind,
                      r));
    }
  }
  return out;
}

struct NpWeights
{
  std::vector<double> w {};
  std::string rule {};
};

/// The allocation rule of §4.7: share, else base P pro rata, else equal.
[[nodiscard]] std::expected<NpWeights, std::string> np_weights(
    const std::vector<const MapElement*>& members,
    const std::vector<double>& base_p,
    std::string_view kind,
    Uid reduced,
    std::vector<std::string>& notes)
{
  NpWeights out;
  const auto n = members.size();
  out.w.assign(n, 0.0);
  if (n == 1) {
    out.w[0] = 1.0;
    out.rule = "one";
    return out;
  }
  if (members.front()->share) {
    double sum = 0.0;
    for (const auto* e : members) {
      sum += e->share.value_or(0.0);
    }
    if (!(sum > 0.0)) {
      return std::unexpected(std::format(
          "network map: reduced {} {}: shares sum to {}", kind, reduced, sum));
    }
    if (std::abs(sum - 1.0) > 1e-9) {
      notes.push_back(
          std::format("reduced {} {}: shares sum to {:.12g}, normalised",
                      kind,
                      reduced,
                      sum));
    }
    for (std::size_t i = 0; i < n; ++i) {
      out.w[i] = members[i]->share.value_or(0.0) / sum;
    }
    out.rule = "share";
    return out;
  }
  double sum = 0.0;
  bool nonneg = true;
  for (const double p : base_p) {
    sum += p;
    nonneg = nonneg && p >= 0.0;
  }
  if (nonneg && sum > 0.0) {
    for (std::size_t i = 0; i < n; ++i) {
      out.w[i] = base_p[i] / sum;
    }
    out.rule = "base";
    return out;
  }
  std::ranges::fill(out.w, 1.0 / static_cast<double>(n));
  out.rule = "equal";
  return out;
}

template<class T>
[[nodiscard]] std::expected<T, std::string> np_parse(std::string text)
{
  if (auto ok = require_utf8(text); !ok) {
    return std::unexpected(std::move(ok.error()));
  }
  try {
    return daw::json::from_json<T>(gtopt::json_document(text),
                                   gtopt::StrictParsePolicy);
  } catch (const daw::json::json_exception& e) {
    return std::unexpected(std::format("JSON: {}", e.reason()));
  }
}

}  // namespace

// ---- map I/O ----------------------------------------------------------

std::expected<NetworkMap, std::string> parse_network_map(std::string text)
{
  return np_parse<NetworkMap>(std::move(text));
}

std::expected<NetworkMap, std::string> load_network_map(
    const std::filesystem::path& path)
{
  auto text = gtopt::read_text_file(gtopt::resolve_json_file(path));
  if (!text) {
    return std::unexpected(text.error());
  }
  auto r = parse_network_map(std::move(*text));
  if (!r) {
    return std::unexpected(std::format("{}: {}", path.string(), r.error()));
  }
  return r;
}

std::string network_map_json(const NetworkMap& map)
{
  return daw::json::to_json(map);
}

// ---- dispatch ---------------------------------------------------------

ReducedDispatch dispatch_from_operating_point(const OperatingPoint& op,
                                              const NetworkCase& reduced,
                                              ReducedFlow flow)
{
  ReducedDispatch d;
  const auto gen_ix = uid_index(reduced.generator_array);
  const auto dem_ix = uid_index(reduced.demand_array);
  const auto line_ix = uid_index(reduced.line_array);
  for (const auto& b : op.buses) {
    d.buses.push_back({
        .uid = b.uid,
        .vm = b.vm,
        .va_deg = b.va * np_deg,
    });
  }
  for (const auto& g : op.generators) {
    const auto it = gen_ix.find(g.uid);
    d.units.push_back({
        .uid = g.uid,
        .bus = it == gen_ix.end()
            ? unknown_uid
            : reduced.generator_array[static_cast<std::size_t>(it->second)].bus,
        .status = g.status,
        .p = g.p,
        .q = g.q,
        .vset = g.vset,
    });
  }
  for (const auto& l : op.demands) {
    const auto it = dem_ix.find(l.uid);
    d.loads.push_back({
        .uid = l.uid,
        .bus = it == dem_ix.end()
            ? unknown_uid
            : reduced.demand_array[static_cast<std::size_t>(it->second)].bus,
        .p = l.p,
        .q = l.q,
    });
  }
  for (const auto& l : op.lines) {
    const auto it = line_ix.find(l.uid);
    ReducedDispatch::Branch br {
        .uid = l.uid,
        .in_service = l.in_service,
        .tap = l.tap,
        .shift_deg = l.shift_deg,
    };
    if (const double p = flow == ReducedFlow::lp ? l.p_lp : l.p_ac;
        std::isfinite(p))
    {
      br.p_ab = p;
    }
    if (it != line_ix.end()) {
      const auto& rl = reduced.line_array[static_cast<std::size_t>(it->second)];
      br.bus_a = rl.bus_a;
      br.bus_b = rl.bus_b;
    }
    d.branches.push_back(br);
  }
  return d;
}

std::expected<ReducedDispatch, std::string> dispatch_from_case(
    const NetworkCase& reduced, const LoadFlowPoint* lf)
{
  ReducedDispatch d;
  const double sb = reduced.options.sbase();
  if (lf != nullptr
      && (lf->v.size() != reduced.bus_array.size()
          || lf->s_gen.size() != reduced.generator_array.size()))
  {
    return std::unexpected(
        "dispatch_from_case: the load flow is not the "
        "reduced case's");
  }
  for (std::size_t i = 0; i < reduced.bus_array.size(); ++i) {
    const auto& b = reduced.bus_array[i];
    ReducedDispatch::Bus db {.uid = b.uid};
    if (lf != nullptr) {
      db.vm = std::abs(lf->v[i]);
      db.va_deg = std::arg(lf->v[i]) * np_deg;
    } else if (b.vm && b.va_deg) {
      db.vm = *b.vm;
      db.va_deg = *b.va_deg;
    }
    d.buses.push_back(db);
  }
  for (std::size_t g = 0; g < reduced.generator_array.size(); ++g) {
    const auto& gen = reduced.generator_array[g];
    ReducedDispatch::Unit u {
        .uid = gen.uid,
        .bus = gen.bus,
        .status = out_of_service(gen) ? 0 : 1,
        .p = gen.pgen,
        .q = gen.qgen.value_or(std::numeric_limits<double>::quiet_NaN()),
        .vset = gen.v_set.value_or(std::numeric_limits<double>::quiet_NaN()),
    };
    if (lf != nullptr) {
      u.p = lf->s_gen[g].real() * sb;
      u.q = lf->s_gen[g].imag() * sb;
    }
    d.units.push_back(u);
  }
  for (const auto& l : reduced.demand_array) {
    d.loads.push_back({.uid = l.uid, .bus = l.bus, .p = l.p, .q = l.q});
  }
  std::vector<BranchFlow> flows;
  if (lf != nullptr) {
    auto f = branch_flows(reduced, *lf);
    if (!f) {
      return std::unexpected(f.error());
    }
    flows = std::move(*f);
    double losses = 0.0;
    for (const auto& bf : flows) {
      losses += bf.p_from + bf.p_to;
    }
    d.losses_mw = losses;
  }
  for (std::size_t k = 0; k < reduced.line_array.size(); ++k) {
    const auto& l = reduced.line_array[k];
    ReducedDispatch::Branch br {
        .uid = l.uid,
        .bus_a = l.bus_a,
        .bus_b = l.bus_b,
        .in_service = l.active.value_or(true),
        .tap = l.tap.value_or(1.0),
        .shift_deg = l.shift,
    };
    if (!flows.empty()) {
      br.p_ab = flows[k].p_from;
    }
    d.branches.push_back(br);
  }
  return d;
}

// ---- flows ------------------------------------------------------------

std::expected<std::vector<BranchFlow>, std::string> branch_flows(
    const NetworkCase& nc, const LoadFlowPoint& lf)
{
  const auto zero = zero_impedance_mode(nc.options);
  if (!zero) {
    return std::unexpected(zero.error());
  }
  if (lf.v.size() != nc.bus_array.size()) {
    return std::unexpected("branch_flows: the load flow is not the case's");
  }
  const auto ix = uid_index(nc.bus_array);
  const double sb = nc.options.sbase();
  std::vector<BranchFlow> out;
  out.reserve(nc.line_array.size());
  for (const auto& l : nc.line_array) {
    BranchFlow f {.uid = l.uid};
    const auto ia = ix.find(l.bus_a);
    const auto ib = ix.find(l.bus_b);
    if (ia == ix.end() || ib == ix.end()) {
      return std::unexpected(
          std::format("branch_flows: line {} has an unknown bus", l.uid));
    }
    if (line_energised(l, *zero)) {
      const auto pi =
          acpf::branch_blocks(acpf_branch(l, ia->second, ib->second),
                              zero->value_or(acpf::ZeroImpedanceMode::floor));
      const auto vf = lf.v[static_cast<std::size_t>(ia->second)];
      const auto vt = lf.v[static_cast<std::size_t>(ib->second)];
      const auto i_f = (pi.yff * vf) + (pi.yft * vt);
      const auto i_t = (pi.ytf * vf) + (pi.ytt * vt);
      const auto s_f = vf * std::conj(i_f) * sb;
      const auto s_t = vt * std::conj(i_t) * sb;
      f.p_from = s_f.real();
      f.q_from = s_f.imag();
      f.p_to = s_t.real();
      f.q_to = s_t.imag();
    }
    out.push_back(f);
  }
  return out;
}

// ---- projection -------------------------------------------------------

std::expected<ProjectedCase, std::string> project_dispatch(
    const NetworkCase& full,
    const NetworkMap& map,
    const ReducedDispatch& dispatch,
    const ProjectionOptions& options)
{
  if (map.full_network) {
    const auto sha = stab_network_sha256(full);
    if (*map.full_network != sha) {
      return std::unexpected(
          std::format("network map: built for full network {}, given {}",
                      *map.full_network,
                      sha));
    }
  }
  ProjectedCase out;
  out.network.options = full.options;
  auto& notes = out.notes;
  auto groups = np_groups(full, map, dispatch, notes);
  if (!groups) {
    return std::unexpected(groups.error());
  }

  // buses: the full ones, started at their group's voltage
  std::unordered_map<Uid, const ReducedDispatch::Bus*> rbus;
  for (const auto& b : dispatch.buses) {
    rbus.try_emplace(b.uid, &b);
  }
  for (const auto& b : full.bus_array) {
    auto nb = b;
    const auto it = rbus.find(groups->at(b.uid));
    if (options.warm_start && it != rbus.end() && std::isfinite(it->second->vm)
        && std::isfinite(it->second->va_deg))
    {
      nb.vm = it->second->vm;
      nb.va_deg = it->second->va_deg;
    } else {
      nb.vm.reset();
      nb.va_deg.reset();
    }
    out.network.bus_array.push_back(std::move(nb));
  }

  // branches: corridor state and the controllable PSTs' solved angles
  std::unordered_map<Uid, const ReducedDispatch::Branch*> rbr;
  for (const auto& b : dispatch.branches) {
    rbr.try_emplace(b.uid, &b);
  }
  std::unordered_map<Uid, const MapLine*> line_entry;
  for (const auto& e : map.line_array) {
    if (!line_entry.try_emplace(e.full_uid, &e).second) {
      return std::unexpected(
          std::format("network map: line {} is mapped twice", e.full_uid));
    }
  }
  {
    std::set<Uid> full_lines;
    for (const auto& l : full.line_array) {
      full_lines.insert(l.uid);
    }
    for (const auto& e : map.line_array) {
      if (!full_lines.contains(e.full_uid)) {
        // e.g. a DC link of the planning (not a branch of the full case)
        notes.push_back(
            std::format("network map: line {} not in the full network, skipped",
                        e.full_uid));
      }
    }
  }
  std::map<Uid, int> members_of;  // corridor -> members
  std::set<Uid> corridor_with_pst;
  for (const auto& l : full.line_array) {
    auto nl = l;
    const Uid ga = groups->at(l.bus_a);
    const Uid gb = groups->at(l.bus_b);
    const auto it = line_entry.find(l.uid);
    const MapLine* e = it == line_entry.end() ? nullptr : it->second;
    if (e == nullptr || !e->reduced_uid) {
      if (ga != gb) {
        return std::unexpected(std::format(
            "network map: line {} joins reduced buses {} and {} but has no "
            "corridor",
            l.uid,
            ga,
            gb));
      }
      if (e != nullptr && e->pst.value_or(false)) {
        return std::unexpected(std::format(
            "network map: line {} is a pst without a corridor", l.uid));
      }
      out.network.line_array.push_back(std::move(nl));
      continue;
    }
    const Uid r = *e->reduced_uid;
    const auto rit = rbr.find(r);
    if (rit == rbr.end()) {
      return std::unexpected(std::format(
          "network map: line {} maps to corridor {}, which the dispatch "
          "does not have",
          l.uid,
          r));
    }
    const auto& cor = *rit->second;
    const bool on_corridor = (ga == cor.bus_a && gb == cor.bus_b)
        || (ga == cor.bus_b && gb == cor.bus_a);
    if (cor.bus_a == cor.bus_b || !on_corridor) {
      return std::unexpected(std::format(
          "network map: line {} ({} -> {} in reduced buses {} -> {}) is not "
          "on corridor {} ({} -> {})",
          l.uid,
          l.bus_a,
          l.bus_b,
          ga,
          gb,
          r,
          cor.bus_a,
          cor.bus_b));
    }
    const bool forward = ga == cor.bus_a;
    ++members_of[r];
    if (!cor.in_service) {
      nl.active = false;
    }
    if (e->pst.value_or(false)) {
      if (!cor.shift_deg) {
        return std::unexpected(std::format(
            "line {} is the controllable PST of corridor {}, and the "
            "dispatch has no solved angle for it (never 0 by default)",
            l.uid,
            r));
      }
      nl.shift = forward ? *cor.shift_deg : -*cor.shift_deg;
      corridor_with_pst.insert(r);
      out.pst_lines.push_back(l.uid);
    } else if (std::abs(l.shift.value_or(0.0)) > 0.0) {
      notes.push_back(std::format(
          "line {}: fixed phase shift {:g} deg of the full network kept",
          l.uid,
          l.shift.value_or(0.0)));
    }
    out.network.line_array.push_back(std::move(nl));
  }
  // a solved angle must land on a PST; a single-member PST corridor is
  // the element itself, so it also takes the corridor's tap
  for (const auto& b : dispatch.branches) {
    const bool shifted = b.shift_deg && std::abs(*b.shift_deg) > 1e-12;
    if (!members_of.contains(b.uid)) {
      if (b.in_service && b.p_ab && std::abs(*b.p_ab) > 1e-9) {
        notes.push_back(
            std::format("corridor {} carries {:g} MW and has no full members",
                        b.uid,
                        *b.p_ab));
      }
      if (shifted) {
        return std::unexpected(std::format(
            "corridor {} has a solved phase shift of {:g} deg and no full "
            "members to carry it",
            b.uid,
            *b.shift_deg));
      }
      continue;
    }
    if (shifted && !corridor_with_pst.contains(b.uid)) {
      return std::unexpected(std::format(
          "corridor {} has a solved phase shift of {:g} deg and no member "
          "marked pst in the network map",
          b.uid,
          *b.shift_deg));
    }
  }
  for (auto& nl : out.network.line_array) {
    if (!std::ranges::contains(out.pst_lines, nl.uid)) {
      continue;
    }
    const auto* e = line_entry.at(nl.uid);
    const auto& cor = *rbr.at(e->reduced_uid.value_or(unknown_uid));
    if (members_of.at(cor.uid) == 1 && groups->at(nl.bus_a) == cor.bus_a) {
      nl.tap = cor.tap;
    }
  }

  // units
  std::set<Uid> full_gens;
  for (const auto& g : full.generator_array) {
    full_gens.insert(g.uid);
  }
  auto gmem = np_members(map.generator_array, full_gens, "generator");
  if (!gmem) {
    return std::unexpected(gmem.error());
  }
  const auto fgen_ix = uid_index(full.generator_array);
  struct GenState
  {
    bool on {false};
    double p {0.0};
    double q {std::numeric_limits<double>::quiet_NaN()};
    double vset {std::numeric_limits<double>::quiet_NaN()};
  };
  std::unordered_map<Uid, GenState> gstate;
  std::set<Uid> dispatched_units;
  for (const auto& u : dispatch.units) {
    dispatched_units.insert(u.uid);
    const auto mit = gmem->find(u.uid);
    if (mit == gmem->end()) {
      if (u.status != 0 && std::abs(u.p) > options.balance_tol_mw) {
        return std::unexpected(
            std::format("reduced unit {} produces {:g} MW and has no full "
                        "members in the network map",
                        u.uid,
                        u.p));
      }
      continue;
    }
    const auto& members = mit->second;
    std::vector<double> base;
    for (const auto* e : members) {
      const auto& fg = full.generator_array[static_cast<std::size_t>(
          fgen_ix.at(e->full_uid))];
      base.push_back(fg.pgen);
      if (u.bus != unknown_uid && groups->at(fg.bus) != u.bus) {
        return std::unexpected(std::format(
            "network map: generator {} sits in reduced bus {}, its reduced "
            "unit {} in {}",
            e->full_uid,
            groups->at(fg.bus),
            u.uid,
            u.bus));
      }
    }
    if (u.status == 0) {
      for (const auto* e : members) {
        out.units.push_back({
            .full_uid = e->full_uid,
            .reduced_uid = u.uid,
            .rule = "off",
        });
      }
      continue;
    }
    auto w = np_weights(members, base, "generator", u.uid, notes);
    if (!w) {
      return std::unexpected(w.error());
    }
    for (std::size_t i = 0; i < members.size(); ++i) {
      const double p = w->w[i] * u.p;
      gstate[members[i]->full_uid] = {
          .on = true,
          .p = p,
          .q = w->w[i] * u.q,
          .vset = u.vset,
      };
      out.units.push_back({
          .full_uid = members[i]->full_uid,
          .reduced_uid = u.uid,
          .weight = w->w[i],
          .p = p,
          .rule = w->rule,
      });
    }
  }
  for (const auto& [r, members] : *gmem) {
    if (dispatched_units.contains(r)) {
      continue;
    }
    notes.push_back(std::format(
        "reduced unit {} is not in the dispatch: its {} member(s) are off",
        r,
        members.size()));
    for (const auto* e : members) {
      out.units.push_back(
          {.full_uid = e->full_uid, .reduced_uid = r, .rule = "off"});
    }
  }
  std::set<Uid> mapped_gens;
  for (const auto& e : map.generator_array) {
    mapped_gens.insert(e.full_uid);
  }
  for (const auto& g : full.generator_array) {
    if (!mapped_gens.contains(g.uid)) {
      if (!options.keep_unmapped) {
        return std::unexpected(std::format(
            "network map: full generator {} ('{}') has no reduced unit",
            g.uid,
            g.name));
      }
      notes.push_back(std::format(
          "generator {} unmapped: kept at its base {:g} MW", g.uid, g.pgen));
      out.units.push_back({.full_uid = g.uid,
                           .reduced_uid = unknown_uid,
                           .weight = 1.0,
                           .p = g.pgen,
                           .rule = "unmapped"});
      out.network.generator_array.push_back(g);
      continue;
    }
    const auto it = gstate.find(g.uid);
    if (it == gstate.end() || !it->second.on) {
      // committed off: out of service (u = 0 -> active = false), or out
      // of the case
      if (options.off_units_inactive) {
        auto off = g;
        off.active = false;
        out.network.generator_array.push_back(std::move(off));
      }
      continue;
    }
    auto ng = g;
    if (out_of_service(ng)) {
      ng.active.reset();  // committed on by the dispatch
    }
    ng.pgen = it->second.p;
    if (std::isfinite(it->second.vset)) {
      ng.v_set = it->second.vset;
    }
    if (!ng.v_set && std::isfinite(it->second.q)) {
      ng.qgen = it->second.q;
    }
    out.network.generator_array.push_back(std::move(ng));
  }

  // demands
  std::set<Uid> full_dems;
  for (const auto& d : full.demand_array) {
    full_dems.insert(d.uid);
  }
  auto dmem = np_members(map.demand_array, full_dems, "demand");
  if (!dmem) {
    return std::unexpected(dmem.error());
  }
  const auto fdem_ix = uid_index(full.demand_array);
  std::unordered_map<Uid, std::pair<double, double>> dstate;
  for (const auto& ld : dispatch.loads) {
    const auto mit = dmem->find(ld.uid);
    if (mit == dmem->end()) {
      if (std::abs(ld.p) > options.balance_tol_mw
          || std::abs(ld.q) > options.balance_tol_mw)
      {
        return std::unexpected(
            std::format("reduced demand {} takes {:g} MW and has no full "
                        "members in the network map",
                        ld.uid,
                        ld.p));
      }
      continue;
    }
    const auto& members = mit->second;
    std::vector<double> base;
    for (const auto* e : members) {
      const auto& fd =
          full.demand_array[static_cast<std::size_t>(fdem_ix.at(e->full_uid))];
      base.push_back(fd.p);
      if (ld.bus != unknown_uid && groups->at(fd.bus) != ld.bus) {
        return std::unexpected(std::format(
            "network map: demand {} sits in reduced bus {}, its reduced "
            "demand {} in {}",
            e->full_uid,
            groups->at(fd.bus),
            ld.uid,
            ld.bus));
      }
    }
    auto w = np_weights(members, base, "demand", ld.uid, notes);
    if (!w) {
      return std::unexpected(w.error());
    }
    for (std::size_t i = 0; i < members.size(); ++i) {
      dstate[members[i]->full_uid] = {w->w[i] * ld.p, w->w[i] * ld.q};
      out.loads.push_back({
          .full_uid = members[i]->full_uid,
          .reduced_uid = ld.uid,
          .weight = w->w[i],
          .p = w->w[i] * ld.p,
          .rule = w->rule,
      });
    }
  }
  std::set<Uid> mapped_dems;
  for (const auto& e : map.demand_array) {
    mapped_dems.insert(e.full_uid);
  }
  for (const auto& d : full.demand_array) {
    auto nd = d;
    if (!mapped_dems.contains(d.uid)) {
      if (!options.keep_unmapped) {
        return std::unexpected(std::format(
            "network map: full demand {} ('{}') has no reduced demand",
            d.uid,
            d.name));
      }
      notes.push_back(std::format(
          "demand {} unmapped: kept at its base {:g} MW", d.uid, d.p));
      out.loads.push_back({.full_uid = d.uid,
                           .reduced_uid = unknown_uid,
                           .weight = 1.0,
                           .p = d.p,
                           .rule = "unmapped"});
    } else if (const auto it = dstate.find(d.uid); it != dstate.end()) {
      nd.p = it->second.first;
      nd.q = it->second.second;
    } else {
      // mapped, but its reduced demand is not in the dispatch: no load
      nd.p = 0.0;
      nd.q = 0.0;
      notes.push_back(std::format(
          "demand {}: its reduced demand is not in the dispatch, 0 MW", d.uid));
    }
    out.network.demand_array.push_back(std::move(nd));
  }
  // the off units' P, Q and v_set go, and a bus only they held is PQ
  if (any_out_of_service(out.network)) {
    apply_out_of_service(out.network);
  }
  return out;
}

// ---- report -----------------------------------------------------------

std::expected<ProjectionReport, std::string> projection_report(
    const ProjectedCase& projected,
    const LoadFlowPoint& full_lf,
    const NetworkMap& map,
    const ReducedDispatch& dispatch,
    const ProjectionOptions& options)
{
  const auto& nc = projected.network;
  auto flows = branch_flows(nc, full_lf);
  if (!flows) {
    return std::unexpected(flows.error());
  }
  if (full_lf.s_gen.size() != nc.generator_array.size()) {
    return std::unexpected(
        "projection_report: the load flow is not the projected case's");
  }
  std::unordered_map<Uid, Uid> group;
  for (const auto& e : map.bus_array) {
    group.try_emplace(e.full_uid, e.reduced_uid);
  }
  const auto g_of = [&](Uid b)
  {
    const auto it = group.find(b);
    return it == group.end() ? unknown_uid : it->second;
  };
  ProjectionReport rep;
  rep.notes = projected.notes;
  const double sb = nc.options.sbase();

  // corridors
  std::unordered_map<Uid, const MapLine*> line_entry;
  for (const auto& e : map.line_array) {
    line_entry.try_emplace(e.full_uid, &e);
  }
  std::unordered_map<Uid, std::pair<int, double>> cor_sum;
  for (std::size_t k = 0; k < nc.line_array.size(); ++k) {
    const auto& l = nc.line_array[k];
    const auto it = line_entry.find(l.uid);
    if (it == line_entry.end() || !it->second->reduced_uid) {
      continue;
    }
    const Uid r = it->second->reduced_uid.value_or(unknown_uid);
    const auto cit =
        std::ranges::find(dispatch.branches, r, &ReducedDispatch::Branch::uid);
    if (cit == dispatch.branches.end()) {
      continue;
    }
    const bool forward = g_of(l.bus_a) == cit->bus_a;
    auto& [n, p] = cor_sum[r];
    ++n;
    p += forward ? (*flows)[k].p_from : (*flows)[k].p_to;
  }
  double sum_sq = 0.0;
  int n_known = 0;
  for (const auto& b : dispatch.branches) {
    const auto it = cor_sum.find(b.uid);
    if (it == cor_sum.end()) {
      continue;
    }
    CorridorMismatch c {
        .reduced_uid = b.uid,
        .members = it->second.first,
        .p_reduced = b.p_ab.value_or(std::numeric_limits<double>::quiet_NaN()),
        .p_full = it->second.second,
    };
    c.error_mw = c.p_full - c.p_reduced;
    if (std::isfinite(c.error_mw)) {
      ++n_known;
      sum_sq += c.error_mw * c.error_mw;
      if (std::abs(c.error_mw) > rep.max_error_mw) {
        rep.max_error_mw = std::abs(c.error_mw);
        rep.worst_corridor = b.uid;
      }
      if (std::abs(c.p_reduced) >= options.min_flow_mw) {
        c.error_pct = 100.0 * std::abs(c.error_mw) / std::abs(c.p_reduced);
        rep.max_error_pct = std::max(rep.max_error_pct, c.error_pct);
      }
    }
    rep.corridors.push_back(c);
  }
  rep.rms_error_mw =
      n_known > 0 ? std::sqrt(sum_sq / static_cast<double>(n_known)) : 0.0;

  // injections per reduced bus (scheduled, before the load flow)
  std::map<Uid, InjectionBalance> inj;
  const auto touch = [&](Uid rb) -> InjectionBalance&
  {
    auto& e = inj[rb];
    e.reduced_bus = rb;
    return e;
  };
  std::unordered_map<Uid, Uid> unit_bus;
  for (const auto& u : dispatch.units) {
    unit_bus[u.uid] = u.bus;
  }
  std::unordered_map<Uid, Uid> load_bus;
  for (const auto& l : dispatch.loads) {
    load_bus[l.uid] = l.bus;
  }
  const auto fgen_ix = uid_index(nc.generator_array);
  for (const auto& a : projected.units) {
    if (a.rule == "off") {
      continue;
    }
    const auto it = fgen_ix.find(a.full_uid);
    if (it == fgen_ix.end()) {
      continue;
    }
    const Uid rb =
        g_of(nc.generator_array[static_cast<std::size_t>(it->second)].bus);
    touch(rb).gen_full += a.p;
  }
  for (const auto& u : dispatch.units) {
    if (u.status == 0) {
      continue;
    }
    Uid rb = u.bus;
    if (rb == unknown_uid) {
      const auto ait =
          std::ranges::find(projected.units, u.uid, &Allocation::reduced_uid);
      if (ait == projected.units.end()) {
        continue;
      }
      const auto it = fgen_ix.find(ait->full_uid);
      if (it == fgen_ix.end()) {
        continue;
      }
      rb = g_of(nc.generator_array[static_cast<std::size_t>(it->second)].bus);
    }
    touch(rb).gen_reduced += u.p;
  }
  const auto fdem_ix = uid_index(nc.demand_array);
  for (const auto& a : projected.loads) {
    const auto it = fdem_ix.find(a.full_uid);
    if (it == fdem_ix.end()) {
      continue;
    }
    const Uid rb =
        g_of(nc.demand_array[static_cast<std::size_t>(it->second)].bus);
    touch(rb).load_full += a.p;
  }
  for (const auto& l : dispatch.loads) {
    Uid rb = l.bus;
    if (rb == unknown_uid) {
      const auto ait =
          std::ranges::find(projected.loads, l.uid, &Allocation::reduced_uid);
      if (ait == projected.loads.end()) {
        continue;
      }
      const auto it = fdem_ix.find(ait->full_uid);
      if (it == fdem_ix.end()) {
        continue;
      }
      rb = g_of(nc.demand_array[static_cast<std::size_t>(it->second)].bus);
    }
    touch(rb).load_reduced += l.p;
  }
  for (auto& [rb, e] : inj) {
    rep.max_injection_error_mw =
        std::max({rep.max_injection_error_mw,
                  std::abs(e.gen_full - e.gen_reduced),
                  std::abs(e.load_full - e.load_reduced)});
    rep.injections.push_back(e);
  }

  // voltages of the representative buses, angles relative to the group
  // of the full slack
  const auto bus_ix = uid_index(nc.bus_array);
  std::unordered_map<Uid, Uid> rep_of;  // reduced bus -> full bus
  for (const auto& e : map.bus_array) {
    if (e.representative.value_or(false) && bus_ix.contains(e.full_uid)) {
      rep_of[e.reduced_uid] = e.full_uid;
    }
  }
  for (const auto& e : map.bus_array) {
    if (e.full_uid == e.reduced_uid && bus_ix.contains(e.full_uid)) {
      rep_of.try_emplace(e.reduced_uid, e.full_uid);
    }
  }
  const int slack_ix = full_lf.slacks.empty() ? -1 : full_lf.slacks.front();
  if (slack_ix < 0) {
    return std::unexpected("projection_report: the load flow has no slack");
  }
  const auto& slack_bus = nc.bus_array[static_cast<std::size_t>(slack_ix)];
  const Uid ref_group = g_of(slack_bus.uid);
  const auto rb_it =
      std::ranges::find(dispatch.buses, ref_group, &ReducedDispatch::Bus::uid);
  double ref_full = std::arg(full_lf.v[static_cast<std::size_t>(slack_ix)]);
  if (const auto it = rep_of.find(ref_group); it != rep_of.end()) {
    ref_full =
        std::arg(full_lf.v[static_cast<std::size_t>(bus_ix.at(it->second))]);
  }
  const bool have_ref =
      rb_it != dispatch.buses.end() && std::isfinite(rb_it->va_deg);
  for (const auto& b : dispatch.buses) {
    const auto it = rep_of.find(b.uid);
    if (it == rep_of.end() || !std::isfinite(b.vm)) {
      continue;
    }
    const auto v = full_lf.v[static_cast<std::size_t>(bus_ix.at(it->second))];
    VoltageMismatch vmm {
        .reduced_bus = b.uid,
        .full_bus = it->second,
        .vm_reduced = b.vm,
        .vm_full = std::abs(v),
    };
    vmm.dvm = vmm.vm_full - vmm.vm_reduced;
    if (have_ref && std::isfinite(b.va_deg)) {
      vmm.dva_deg =
          ((std::arg(v) - ref_full) * np_deg) - (b.va_deg - rb_it->va_deg);
      // wrap to (-180, 180]
      vmm.dva_deg = std::remainder(vmm.dva_deg, 360.0);
    }
    rep.max_dvm = std::max(rep.max_dvm, std::abs(vmm.dvm));
    rep.max_dva_deg = std::max(rep.max_dva_deg, std::abs(vmm.dva_deg));
    rep.voltages.push_back(vmm);
  }

  // losses and the slack's take
  for (const auto& f : *flows) {
    rep.losses_full_mw += f.p_from + f.p_to;
  }
  rep.losses_reduced_mw = dispatch.losses_mw;
  for (const int s : full_lf.slacks) {
    const Uid sbus = nc.bus_array[static_cast<std::size_t>(s)].uid;
    for (std::size_t g = 0; g < nc.generator_array.size(); ++g) {
      if (nc.generator_array[g].bus == sbus) {
        rep.slack_redispatch_mw +=
            (full_lf.s_gen[g].real() * sb) - nc.generator_array[g].pgen;
      }
    }
  }
  rep.lf_iterations = full_lf.iterations;
  rep.lf_mismatch = full_lf.mismatch;
  for (const auto& n : full_lf.notes) {
    rep.notes.push_back(n);
  }
  return rep;
}

std::optional<SlackDistribution> parse_slack_distribution(
    std::string_view name) noexcept
{
  if (name == "single") {
    return SlackDistribution::single;
  }
  if (name == "pro_rata") {
    return SlackDistribution::pro_rata;
  }
  if (name == "participation") {
    return SlackDistribution::participation;
  }
  return std::nullopt;
}

std::string_view slack_distribution_name(SlackDistribution mode) noexcept
{
  switch (mode) {
    case SlackDistribution::single:
      return "single";
    case SlackDistribution::pro_rata:
      return "pro_rata";
    case SlackDistribution::participation:
      return "participation";
  }
  return "single";
}

namespace
{

/// The participation weights by generator index (0: not participating).
[[nodiscard]] std::expected<std::vector<double>, std::string> np_slack_weights(
    const NetworkCase& nc, const ProjectionOptions& options)
{
  std::vector<double> w(nc.generator_array.size(), 0.0);
  std::unordered_map<Uid, double> listed;
  if (options.slack_distribution == SlackDistribution::participation) {
    if (options.participation.empty()) {
      return std::unexpected(
          "slack distribution 'participation': no participating units");
    }
    for (const auto& e : options.participation) {
      if (!std::isfinite(e.weight) || e.weight < 0.0) {
        return std::unexpected(std::format(
            "slack participation of unit {}: weight {:g} is not >= 0",
            e.unit,
            e.weight));
      }
      if (!listed.try_emplace(e.unit, e.weight).second) {
        return std::unexpected(
            std::format("slack participation: unit {} listed twice", e.unit));
      }
    }
    const auto gix = uid_index(nc.generator_array);
    for (const auto& e : options.participation) {
      if (!gix.contains(e.unit)) {
        return std::unexpected(std::format(
            "slack participation: unit {} is not in the full network", e.unit));
      }
    }
  }
  double total = 0.0;
  for (std::size_t g = 0; g < nc.generator_array.size(); ++g) {
    const auto& gen = nc.generator_array[g];
    if (out_of_service(gen)) {
      continue;
    }
    if (options.slack_distribution == SlackDistribution::pro_rata) {
      w[g] = std::max(gen.pgen, 0.0);
    } else if (const auto it = listed.find(gen.uid); it != listed.end()) {
      w[g] = it->second;
    }
    total += w[g];
  }
  if (!(total > 0.0)) {
    return std::unexpected(std::format(
        "slack distribution '{}': the in-service participating units weigh 0",
        slack_distribution_name(options.slack_distribution)));
  }
  for (auto& x : w) {
    x /= total;
  }
  return w;
}

/// The slack units' P after the load flow − their scheduled P [MW].
[[nodiscard]] double np_slack_take(const NetworkCase& nc,
                                   const LoadFlowPoint& lf) noexcept
{
  const double sb = nc.options.sbase();
  double d = 0.0;
  for (const int s : lf.slacks) {
    const Uid sbus = nc.bus_array[static_cast<std::size_t>(s)].uid;
    for (std::size_t g = 0; g < nc.generator_array.size(); ++g) {
      if (nc.generator_array[g].bus == sbus && g < lf.s_gen.size()) {
        d += (lf.s_gen[g].real() * sb) - nc.generator_array[g].pgen;
      }
    }
  }
  return d;
}

}  // namespace

std::expected<ProjectionResult, std::string> project_and_solve(
    const NetworkCase& full,
    const NetworkMap& map,
    const ReducedDispatch& dispatch,
    const ProjectionOptions& options)
{
  ProjectionResult res;
  auto pc = project_dispatch(full, map, dispatch, options);
  if (!pc) {
    return std::unexpected(pc.error());
  }
  res.projected = std::move(*pc);
  auto& nc = res.projected.network;
  auto lf = solve_load_flow(nc, options.load_flow);
  if (!lf) {
    return std::unexpected(
        std::format("projected full network: load flow: {}", lf.error()));
  }
  double distributed = 0.0;
  int iterations = 1;
  if (options.slack_distribution != SlackDistribution::single) {
    if (lf->slacks.size() != 1) {
      return std::unexpected(
          std::format("slack distribution '{}': the projected full network "
                      "has {} islands (one only)",
                      slack_distribution_name(options.slack_distribution),
                      lf->slacks.size()));
    }
    auto w = np_slack_weights(nc, options);
    if (!w) {
      return std::unexpected(w.error());
    }
    auto lf_opt = options.load_flow;
    bool converged = false;
    for (;;) {
      const double d = np_slack_take(nc, *lf);
      if (std::abs(d) <= options.slack_tol_mw) {
        converged = true;
        break;
      }
      if (iterations >= options.slack_max_iterations) {
        break;
      }
      // every participant (the slack's own share included) takes its
      // part of the slack's redispatch; the slack's pgen is only a guess
      for (std::size_t g = 0; g < nc.generator_array.size(); ++g) {
        nc.generator_array[g].pgen += d * (*w)[g];
      }
      distributed += d;
      lf_opt.v_start = lf->v;
      lf = solve_load_flow(nc, lf_opt);
      ++iterations;
      if (!lf) {
        return std::unexpected(
            std::format("projected full network: load flow {} of the slack "
                        "distribution: {}",
                        iterations,
                        lf.error()));
      }
    }
    if (!converged) {
      return std::unexpected(std::format(
          "slack distribution '{}': the slack still takes {:g} MW after {} "
          "load flows",
          slack_distribution_name(options.slack_distribution),
          np_slack_take(nc, *lf),
          iterations));
    }
  }
  res.load_flow = std::move(*lf);
  auto rep =
      projection_report(res.projected, res.load_flow, map, dispatch, options);
  if (!rep) {
    return std::unexpected(rep.error());
  }
  res.report = std::move(*rep);
  res.report.slack_distribution = options.slack_distribution;
  res.report.distributed_mw = distributed;
  res.report.slack_iterations = iterations;
  return res;
}

std::string projection_report_json(const ProjectionReport& r)
{
  np_json::Report out {
      .max_error_mw = r.max_error_mw,
      .rms_error_mw = r.rms_error_mw,
      .max_error_pct = r.max_error_pct,
      .worst_corridor = r.worst_corridor,
      .max_injection_error_mw = r.max_injection_error_mw,
      .max_dvm_pu = r.max_dvm,
      .max_dva_deg = r.max_dva_deg,
      .losses_full_mw = r.losses_full_mw,
      .losses_reduced_mw = np_opt(r.losses_reduced_mw),
      .slack_redispatch_mw = r.slack_redispatch_mw,
      .lf_iterations = r.lf_iterations,
      .lf_mismatch_pu = r.lf_mismatch,
  };
  if (r.slack_distribution != SlackDistribution::single) {
    out.slack_distribution =
        Name {slack_distribution_name(r.slack_distribution)};
    out.distributed_mw = r.distributed_mw;
    out.slack_iterations = r.slack_iterations;
  }
  for (const auto& c : r.corridors) {
    out.corridor_array.push_back({
        .reduced_uid = c.reduced_uid,
        .members = c.members,
        .p_reduced_mw = np_opt(c.p_reduced),
        .p_full_mw = c.p_full,
        .error_mw = np_opt(c.error_mw),
        .error_pct = np_opt(c.error_pct),
    });
  }
  for (const auto& e : r.injections) {
    out.injection_array.push_back({
        .reduced_bus = e.reduced_bus,
        .gen_reduced_mw = e.gen_reduced,
        .gen_full_mw = e.gen_full,
        .load_reduced_mw = e.load_reduced,
        .load_full_mw = e.load_full,
    });
  }
  for (const auto& v : r.voltages) {
    out.voltage_array.push_back({
        .reduced_bus = v.reduced_bus,
        .full_bus = v.full_bus,
        .vm_reduced_pu = v.vm_reduced,
        .vm_full_pu = v.vm_full,
        .dvm_pu = v.dvm,
        .dva_deg = v.dva_deg,
    });
  }
  out.notes.assign(r.notes.begin(), r.notes.end());
  namespace opts = daw::json::options;
  auto text =
      daw::json::to_json(out,
                         opts::output_flags<opts::SerializationFormat::Pretty,
                                            opts::IndentationType::Space2>);
  text += '\n';
  return text;
}

}  // namespace gtopt::stab
