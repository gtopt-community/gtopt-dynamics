// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      simulation.cpp
 * @brief     Case loading, load flow, DAE build and the event driver
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 */

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <complex>
#include <cstdint>
#include <format>
#include <limits>
#include <numbers>
#include <optional>
#include <span>
#include <stdexcept>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <vector>

#include <gtopt/ac_network.hpp>
#include <gtopt/ac_power_flow.hpp>
#include <gtopt/compressed_text_file.hpp>
#include <gtopt/csv_table_writer.hpp>
#include <gtopt/json/json_parse_policy.hpp>
#include <gtopt_stability/json/json_dynamic.hpp>
#include <gtopt_stability/json/json_network.hpp>
#include <gtopt_stability/json/json_text.hpp>
#include <gtopt_stability/models/block_diagram_dae.hpp>
#include <gtopt_stability/models/bus_frequency_dae.hpp>
#include <gtopt_stability/models/context.hpp>
#include <gtopt_stability/models/control_dae.hpp>
#include <gtopt_stability/models/governor_dae.hpp>
#include <gtopt_stability/models/inverter_dae.hpp>
#include <gtopt_stability/models/load_dae.hpp>
#include <gtopt_stability/models/machine_dae.hpp>
#include <gtopt_stability/models/model_registry.hpp>
#include <gtopt_stability/models/network_dae.hpp>
#include <gtopt_stability/models/protection_dae.hpp>
#include <gtopt_stability/models/svc_dae.hpp>
#include <gtopt_stability/network_util.hpp>
#include <gtopt_stability/protection_library.hpp>
#include <gtopt_stability/simulation.hpp>
#include <gtopt_stability/validate_case.hpp>
#include <spdlog/spdlog.h>

namespace gtopt::stab
{

namespace
{

/// The case text through gtopt's file layer: the path sandbox, and a
/// `.json.gz` / `.json.zst` variant decompressed in memory.
std::expected<std::string, std::string> sim_read_file(
    const std::filesystem::path& path)
{
  return gtopt::read_text_file(gtopt::resolve_json_file(path));
}

template<typename T>
std::expected<T, std::string> sim_parse(std::string text)
{
  if (auto ok = require_utf8(text); !ok) {
    return std::unexpected(std::move(ok.error()));
  }
  try {
    return daw::json::from_json<T>(gtopt::json_document(text),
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

double sim_or(const OptReal& v, double def)
{
  return v.value_or(def);
}

template<typename Vec>
int sim_index_of(const Vec& uids, Uid uid)
{
  const auto it = std::ranges::find(uids, uid);
  return it == uids.end() ? -1 : static_cast<int>(it - uids.begin());
}

std::string sim_lower(std::string_view s)
{
  std::string out(s);
  std::ranges::transform(out,
                         out.begin(),
                         [](unsigned char c)
                         { return static_cast<char>(std::tolower(c)); });
  return out;
}

enum class UnmodeledGenerator : std::uint8_t
{
  error,
  constant_power,
  constant_current,
  constant_impedance,
};

std::expected<UnmodeledGenerator, std::string> parse_unmodeled(const OptName& v)
{
  const auto s = sim_lower(v.value_or("error"));
  if (s == "error") {
    return UnmodeledGenerator::error;
  }
  if (s == "constant_power") {
    return UnmodeledGenerator::constant_power;
  }
  if (s == "constant_current") {
    return UnmodeledGenerator::constant_current;
  }
  if (s == "constant_impedance") {
    return UnmodeledGenerator::constant_impedance;
  }
  return std::unexpected(std::format(
      "options.unmodeled_generator '{}': expected error, constant_power, "
      "constant_current or constant_impedance",
      s));
}

/// Side-car checks that do not need the network: schema version and
/// records the simulator cannot honour.
std::expected<void, std::string> check_dynamic_system(const DynamicSystem& dyn)
{
  if (dyn.version.value_or(1) > k_dyn_schema_version) {
    return std::unexpected(
        std::format("dyn.json schema version {} is newer than {} (supported)",
                    dyn.version.value_or(1),
                    k_dyn_schema_version));
  }
  // the registry knows which schema models have no DAE yet
  if (const auto errs = contract_only_errors(dyn); !errs.empty()) {
    std::string msg;
    for (const auto& e : errs) {
      msg += msg.empty() ? e : "\n" + e;
    }
    return std::unexpected(msg);
  }
  for (const auto& p : dyn.ieeet1_array) {
    const bool quad = p.e1 || p.se1 || p.e2 || p.se2;
    const bool expo = p.sat_a || p.sat_b;
    if (quad && expo) {
      return std::unexpected(std::format(
          "IEEET1 '{}': E1/SE1/E2/SE2 and sat_a/sat_b are exclusive", p.name));
    }
  }
  return {};
}

}  // namespace

ValidationResult check_case(
    const std::expected<NetworkCase, std::string>& net,
    const std::expected<DynamicSystem, std::string>& dyn)
{
  if (!net) {
    return load_error_result(net.error());
  }
  if (!dyn) {
    return load_error_result(dyn.error());
  }
  if (auto r = check_dynamic_system(*dyn); !r) {
    return load_error_result(r.error());
  }
  return validate_case(*net, *dyn);
}

ValidationResult check_case(
    const std::expected<NetworkCase, std::string>& net,
    const std::expected<DynamicSystem, std::string>& dyn,
    const CheckOptions& opts,
    const BuildOptions& build_opts)
{
  auto r = check_case(net, dyn);
  if (!r.ok() || !opts.load_flow) {
    return r;
  }
  const auto add = [&r](Severity sev,
                        std::string_view family,
                        std::string_view rule,
                        std::string_view array,
                        Uid uid,
                        std::string_view field,
                        std::string value,
                        std::string_view message)
  {
    add_finding(r, sev, rule, array, uid, "", field, std::move(value), message);
    auto& meta = sev == Severity::error ? r.error_meta : r.warning_meta;
    if (!meta.empty()) {
      meta.back().family = std::string {family};
    }
  };
  auto sim = Simulation::build(*net, *dyn, build_opts);
  if (!sim) {
    // which stage failed: the load flow alone tells
    if (auto lf = solve_load_flow(*net, build_opts.load_flow); !lf) {
      add(Severity::error,
          "network",
          "lf.no_convergence",
          "bus_array",
          unknown_uid,
          "",
          "",
          lf.error());
    } else {
      add(Severity::error,
          "machines",
          "init.failed",
          "",
          unknown_uid,
          "",
          "",
          sim.error());
    }
    return r;
  }
  const auto& lf = (*sim)->load_flow();
  if (lf.used_fallback(build_opts.load_flow)) {
    // the bus of the largest mismatch: where the tolerance is lost
    const auto* worst = lf.mismatch_bus >= 0
            && std::cmp_less(lf.mismatch_bus, net->bus_array.size())
        ? &net->bus_array[static_cast<std::size_t>(lf.mismatch_bus)]
        : nullptr;
    add(Severity::warning,
        "network",
        "lf.tolerance",
        "bus_array",
        worst != nullptr ? worst->uid : unknown_uid,
        "",
        std::format("{:.2e}", lf.mismatch),
        std::format("tolerance {:.0e} not reached, accepted at {:.0e} (max "
                    "injection mismatch {:.2e} p.u.{})",
                    build_opts.load_flow.tolerance,
                    lf.tolerance,
                    lf.mismatch,
                    worst != nullptr ? std::format(" at bus '{}'", worst->name)
                                     : std::string {}));
  }
  for (const auto& q : lf.q_beyond_limits) {
    add(Severity::warning,
        "network",
        "lf.q_limits",
        "bus_array",
        q.bus,
        "type",
        std::format("{:.3f}", q.q_mvar),
        std::format("reactive generation {:.3f} MVAr outside its units' "
                    "range [{:.3f}, {:.3f}] MVAr",
                    q.q_mvar,
                    q.qmin_mvar,
                    q.qmax_mvar));
  }
  const double res = (*sim)->init_residual();
  if (res > opts.init_residual_warning) {
    add(res > opts.init_residual_error ? Severity::error : Severity::warning,
        "machines",
        "init.residual",
        "",
        unknown_uid,
        "",
        std::format("{:.2e}", res),
        std::format("max |F(0, z0, 0)| = {:.2e}: the initial point is not "
                    "an equilibrium",
                    res));
  }
  return r;
}

std::expected<NetworkCase, std::string> parse_network_case(std::string text)
{
  return sim_parse<NetworkCase>(std::move(text));
}

std::expected<DynamicSystem, std::string> parse_dynamic_system(std::string text)
{
  return sim_parse<DynamicSystem>(std::move(text));
}

std::expected<NetworkCase, std::string> load_network_case(
    const std::filesystem::path& path)
{
  auto text = sim_read_file(path);
  if (!text) {
    return std::unexpected(text.error());
  }
  auto r = parse_network_case(std::move(*text));
  if (!r) {
    return std::unexpected(std::format("{}: {}", path.string(), r.error()));
  }
  return r;
}

std::expected<DynamicSystem, std::string> load_dynamic_system(
    const std::filesystem::path& path)
{
  auto text = sim_read_file(path);
  if (!text) {
    return std::unexpected(text.error());
  }
  auto r = parse_dynamic_system(std::move(*text));
  if (!r) {
    return std::unexpected(std::format("{}: {}", path.string(), r.error()));
  }
  if (auto m = merge_protection_files(*r, path); !m) {
    return std::unexpected(m.error());
  }
  return r;
}

// ---- load flow -------------------------------------------------------

namespace
{

/// Flat magnitudes (PV / slack at their set-points) with the angles of
/// the branch phase shifts accumulated along a BFS tree from the slack
/// (MATPOWER: θ_to = θ_from − shift at no load).  Buses off the slack
/// island keep θ = 0.
///
/// TODO(lock bump): temporary duplicate of gtopt's
/// `acpf::ColdStart::shifted` (gtopt feat/acpf-shifted-start,
/// dc04ef2d60); delete it and use the gtopt one once the lock includes
/// that commit.
std::vector<std::complex<double>> shifted_flat_start(const acpf::Network& net)
{
  const auto nb = static_cast<std::size_t>(net.num_buses());
  std::vector<std::vector<std::pair<int, double>>> adj(nb);
  for (const auto& br : net.branches) {
    adj[static_cast<std::size_t>(br.from)].emplace_back(br.to, -br.shift);
    adj[static_cast<std::size_t>(br.to)].emplace_back(br.from, br.shift);
  }
  std::vector<double> theta(nb, 0.0);
  std::vector<char> seen(nb, 0);
  std::vector<int> stack {net.slack};
  seen[static_cast<std::size_t>(net.slack)] = 1;
  while (!stack.empty()) {
    const auto u = static_cast<std::size_t>(stack.back());
    stack.pop_back();
    for (const auto& [v, d] : adj[u]) {
      const auto uv = static_cast<std::size_t>(v);
      if (seen[uv] == 0) {
        seen[uv] = 1;
        theta[uv] = theta[u] + d;
        stack.push_back(v);
      }
    }
  }
  std::vector<std::complex<double>> v(nb);
  for (std::size_t i = 0; i < nb; ++i) {
    double mag = 1.0;
    if (std::cmp_equal(i, net.slack)) {
      mag = net.v_slack;
    } else if (std::isfinite(net.v_set[i])) {
      mag = net.v_set[i];
    }
    v[i] = std::polar(mag, theta[i]);
  }
  return v;
}

}  // namespace

namespace
{
/// max |scheduled + computed net injection| over the buses whose
/// injection is specified: P at PV buses, P and Q at PQ buses (the
/// computed injection is -s_load there) [p.u.], and its bus (local
/// index; -1: none).
struct LfMismatch
{
  double value {0.0};
  int bus {-1};
};

LfMismatch load_flow_mismatch(const acpf::Network& net, const acpf::Result& res)
{
  LfMismatch m;
  const auto keep = [&](double d, int b)
  {
    if (d > m.value) {
      m.value = d;
      m.bus = b;
    }
  };
  const auto nb = std::min(net.s_load.size(), res.s_bus.size());
  for (std::size_t i = 0; i < nb; ++i) {
    const int b = static_cast<int>(i);
    if (b == net.slack || !std::isfinite(std::abs(res.s_bus[i]))) {
      continue;
    }
    const auto d = res.s_bus[i] + net.s_load[i];
    keep(std::abs(d.real()), b);
    if (!net.is_pv(b)) {
      keep(std::abs(d.imag()), b);
    }
  }
  return m;
}
}  // namespace

std::string_view lf_start_name(LfStart s) noexcept
{
  switch (s) {
    case LfStart::given:
      return "given";
    case LfStart::flat:
      return "flat";
    case LfStart::shifted:
      return "shifted";
    case LfStart::dc:
      return "dc";
  }
  return "given";
}

std::optional<LfFallbackMode> parse_lf_fallback_mode(
    std::string_view name) noexcept
{
  if (name == "stall") {
    return LfFallbackMode::stall;
  }
  if (name == "exhaust") {
    return LfFallbackMode::exhaust;
  }
  return std::nullopt;
}

/// The caches of a load flow: what only depends on the structure (the
/// bus index, the islands, the adjacency, the units per bus; rebuilt
/// when the buses, the line ends, their energised state or the
/// zero-impedance mode change), the per-point scratch and one acpf
/// workspace per island.  Every buffer keeps its capacity, so a point
/// of the same structure allocates nothing once warmed up.
struct LoadFlowWorkspace::Impl
{
  using C = std::complex<double>;
  struct LineKey
  {
    Uid a {unknown_uid};
    Uid b {unknown_uid};
    bool on {false};
    bool operator==(const LineKey&) const = default;
  };

  // the structure
  bool have_structure {false};
  std::optional<acpf::ZeroImpedanceMode> zero_key {};
  std::vector<Uid> bus_uids {};
  std::vector<LineKey> line_keys {};
  std::unordered_map<Uid, int> bus_index {};
  Islands islands {};
  std::vector<std::vector<std::size_t>> island_buses {};
  std::vector<int> local {};
  std::vector<std::vector<std::size_t>> adj {};  ///< over every line
  std::vector<int> gens_key {};  ///< the generators' buses of `gens_of`
  std::vector<std::size_t> gens_begin {};  ///< CSR: bus -> generators
  std::vector<std::size_t> gens_of {};

  // per point
  std::vector<C> s_gen_part {};
  std::vector<C> demand {};
  std::vector<C> consumed {};
  std::vector<C> s_bus {};
  std::vector<C> v_op {};
  std::vector<double> b_shunt {};
  std::vector<double> g_shunt {};
  std::vector<double> v_set {};
  std::vector<double> v_slack {};
  std::vector<double> q_lo {};
  std::vector<double> q_hi {};
  std::vector<double> angle {};
  std::vector<int> slack_of {};
  std::vector<int> gen_bus {};
  std::vector<std::uint8_t> is_slack {};
  std::vector<std::uint8_t> known {};
  std::vector<std::optional<double>> gen_q_fixed {};
  std::vector<std::pair<int, int>> line_ends {};
  std::vector<std::size_t> queue {};
  std::vector<std::pair<double, double>> ranges {};
  std::vector<double> split_q {};  ///< acpf::split_bus_q's parts

  // per island
  std::vector<acpf::Network> nets {};
  std::vector<acpf::Workspace> solvers {};
  acpf::Result res {};
  acpf::Result fallback {};  ///< a start's fallback solve (stall mode)
  std::vector<C> v_warm {};
  std::vector<C> v_start_op {};
};

LoadFlowWorkspace::LoadFlowWorkspace()
    : m_impl_(std::make_unique<Impl>())
{
}

LoadFlowWorkspace::~LoadFlowWorkspace() = default;
LoadFlowWorkspace::LoadFlowWorkspace(LoadFlowWorkspace&&) noexcept = default;
LoadFlowWorkspace& LoadFlowWorkspace::operator=(LoadFlowWorkspace&&) noexcept =
    default;

std::expected<void, std::string> LoadFlowWorkspace::solve(
    const NetworkCase& nc, const LoadFlowOptions& lf_opts, LoadFlowPoint& lf)
{
  using C = std::complex<double>;
  constexpr double nan = std::numeric_limits<double>::quiet_NaN();
  constexpr double inf = std::numeric_limits<double>::infinity();
  auto& m = *m_impl_;
  const double sb = nc.options.sbase();
  const auto nb = nc.bus_array.size();
  const auto zero_parsed = zero_impedance_mode(nc.options);
  if (!zero_parsed) {
    return std::unexpected(zero_parsed.error());
  }
  const std::optional<acpf::ZeroImpedanceMode> zero_mode = *zero_parsed;

  // the structure: kept while the buses, the line ends, their energised
  // state and the zero-impedance mode stay
  bool same = m.have_structure && m.zero_key == zero_mode
      && m.bus_uids.size() == nb && m.line_keys.size() == nc.line_array.size();
  for (std::size_t i = 0; same && i < nb; ++i) {
    same = m.bus_uids[i] == nc.bus_array[i].uid;
  }
  for (std::size_t li = 0; same && li < nc.line_array.size(); ++li) {
    const auto& l = nc.line_array[li];
    same = m.line_keys[li]
        == Impl::LineKey {
            .a = l.bus_a,
            .b = l.bus_b,
            .on = line_energised(l, zero_mode),
        };
  }
  const bool rebuilt = !same;
  if (rebuilt) {
    m.have_structure = false;  // until the whole structure is built
    m.zero_key = zero_mode;
    m.bus_uids.clear();
    for (const auto& b : nc.bus_array) {
      m.bus_uids.push_back(b.uid);
    }
    m.line_keys.clear();
    for (const auto& l : nc.line_array) {
      m.line_keys.push_back({
          .a = l.bus_a,
          .b = l.bus_b,
          .on = line_energised(l, zero_mode),
      });
    }
    m.bus_index = uid_index(nc.bus_array);
    m.islands = bus_islands(nc, zero_mode);
  }
  const auto& bus_index = m.bus_index;
  const auto bus_of = [&](Uid uid) -> std::expected<int, std::string>
  {
    const auto it = bus_index.find(uid);
    if (it == bus_index.end()) {
      return std::unexpected(std::format("unknown bus uid {}", uid));
    }
    return it->second;
  };
  const auto& islands = m.islands;
  const auto island_of = [&](std::size_t i)
  { return static_cast<std::size_t>(islands.of_bus[i]); };
  const auto ni = static_cast<std::size_t>(islands.count);

  lf.v.clear();
  lf.s_gen.clear();
  lf.slacks.clear();
  lf.starts.clear();
  lf.start = LfStart::given;
  lf.iterations = 0;
  lf.solves = 0;
  lf.total_iterations = 0;
  lf.mismatch = 0.0;
  lf.mismatch_bus = -1;
  lf.tolerance = 0.0;
  lf.dv_operating_point = 0.0;
  lf.q_beyond_limits.clear();
  lf.notes.clear();
  // per bus: the scheduled part of the net load (generation taken out),
  // the demand, the shunts and the PV set-points
  auto& s_gen_part = m.s_gen_part;
  auto& demand = m.demand;
  auto& b_shunt = m.b_shunt;
  auto& g_shunt = m.g_shunt;
  auto& v_set = m.v_set;
  auto& slack_of = m.slack_of;  // one slack per island
  s_gen_part.assign(nb, C {});
  demand.assign(nb, C {});
  b_shunt.assign(nb, 0.0);
  g_shunt.assign(nb, 0.0);
  v_set.assign(nb, nan);
  slack_of.assign(ni, -1);
  for (std::size_t i = 0; i < nb; ++i) {
    const auto& b = nc.bus_array[i];
    b_shunt[i] = sim_or(b.b_shunt, 0.0) / sb;
    g_shunt[i] = sim_or(b.g_shunt, 0.0) / sb;
    if (b.type && sim_lower(*b.type) == "slack") {
      auto& s = slack_of[island_of(i)];
      if (s >= 0) {
        return std::unexpected(
            std::format("more than one slack bus in one island ('{}' and '{}')",
                        nc.bus_array[static_cast<std::size_t>(s)].name,
                        b.name));
      }
      s = static_cast<int>(i);
    }
  }
  for (const auto& d : nc.demand_array) {
    auto b = bus_of(d.bus);
    if (!b) {
      return std::unexpected(b.error());
    }
    demand[static_cast<std::size_t>(*b)] += C {d.p, d.q} / sb;
  }
  auto& gen_bus = m.gen_bus;
  gen_bus.clear();
  for (const auto& g : nc.generator_array) {
    auto b = bus_of(g.bus);
    if (!b) {
      return std::unexpected(b.error());
    }
    gen_bus.push_back(*b);
  }
  // an island without a slack bus: its largest voltage-controlling unit
  // takes the slack (an energised island needs an angle reference)
  for (std::size_t k = 0; k < ni; ++k) {
    if (slack_of[k] >= 0) {
      continue;
    }
    int best = -1;
    double p_best = -inf;
    for (std::size_t g = 0; g < gen_bus.size(); ++g) {
      const auto ub = static_cast<std::size_t>(gen_bus[g]);
      const auto& gen = nc.generator_array[g];
      const auto& bus = nc.bus_array[ub];
      const bool pq = bus.type && sim_lower(*bus.type) == "pq";
      if (island_of(ub) == k && gen.v_set && !pq && gen.pgen > p_best) {
        best = gen_bus[g];
        p_best = gen.pgen;
      }
    }
    std::size_t first = 0;
    std::size_t count = 0;
    for (std::size_t i = 0; i < nb; ++i) {
      if (island_of(i) == k) {
        first = count == 0 ? i : first;
        ++count;
      }
    }
    if (best < 0) {
      return std::unexpected(std::format(
          "island of {} buses (bus '{}') has no slack bus and no "
          "voltage-controlling generator: no source holds its voltage",
          count,
          nc.bus_array[first].name));
    }
    slack_of[k] = best;
    lf.notes.push_back(std::format(
        "island of {} buses (bus '{}') has no slack bus: '{}' takes it",
        count,
        nc.bus_array[first].name,
        nc.bus_array[static_cast<std::size_t>(best)].name));
  }
  auto& is_slack = m.is_slack;
  auto& v_slack = m.v_slack;
  is_slack.assign(nb, 0);
  v_slack.assign(ni, 1.0);
  for (const int s : slack_of) {
    is_slack[static_cast<std::size_t>(s)] = 1;
  }
  // the scheduled Q [p.u.] of a unit that does not hold the voltage
  auto& gen_q_fixed = m.gen_q_fixed;
  gen_q_fixed.clear();
  for (std::size_t g = 0; g < nc.generator_array.size(); ++g) {
    const auto& gen = nc.generator_array[g];
    const auto ub = static_cast<std::size_t>(gen_bus[g]);
    const auto& bus = nc.bus_array[ub];
    const bool pq = bus.type && sim_lower(*bus.type) == "pq";
    if (is_slack[ub] != 0) {
      // a unit at the slack bus without a set-point keeps its scheduled Q
      gen_q_fixed.push_back(gen.v_set || !gen.qgen
                                ? std::nullopt
                                : std::optional<double> {*gen.qgen / sb});
      if (gen.v_set) {
        v_slack[island_of(ub)] = *gen.v_set;
      }
      continue;
    }
    if (gen.v_set && !pq) {
      gen_q_fixed.emplace_back();
      v_set[ub] = *gen.v_set;
      s_gen_part[ub] -= C {gen.pgen / sb, 0.0};
    } else {
      gen_q_fixed.emplace_back(gen.qgen.value_or(0.0) / sb);
      s_gen_part[ub] -= C {gen.pgen, gen.qgen.value_or(0.0)} / sb;
    }
  }
  // the voltage-holding units' reactive ranges [p.u.] per bus (the
  // Q-limit hook: acpf's PV -> PQ switching on their sums)
  auto& q_lo = m.q_lo;
  auto& q_hi = m.q_hi;
  q_lo.assign(nb, 0.0);
  q_hi.assign(nb, 0.0);
  for (std::size_t g = 0; g < nc.generator_array.size(); ++g) {
    if (gen_q_fixed[g]) {
      continue;
    }
    const auto& gen = nc.generator_array[g];
    const auto ub = static_cast<std::size_t>(gen_bus[g]);
    q_lo[ub] += gen.qmin ? *gen.qmin / sb : -inf;
    q_hi[ub] += gen.qmax ? *gen.qmax / sb : inf;
  }

  lf.v.assign(nb, C {});
  lf.slacks.assign(slack_of.begin(), slack_of.end());
  auto& s_bus = m.s_bus;
  auto& consumed = m.consumed;
  s_bus.assign(nb, C {});
  consumed.assign(demand.begin(), demand.end());
  double tol = lf_opts.tolerance;
  // the energised lines' end buses, once (not per island)
  auto& line_ends = m.line_ends;
  line_ends.clear();
  for (const auto& l : nc.line_array) {
    const auto a = bus_of(l.bus_a);
    const auto b = bus_of(l.bus_b);
    if (!a || !b) {
      return std::unexpected(!a ? a.error() : b.error());
    }
    line_ends.emplace_back(*a, *b);
  }
  if (rebuilt) {
    // the structure's remaining caches: the adjacency (every line), the
    // buses of every island (in bus order) and their local numbers
    m.adj.assign(nb, {});
    for (const auto& [a, b] : line_ends) {
      m.adj[static_cast<std::size_t>(a)].push_back(static_cast<std::size_t>(b));
      m.adj[static_cast<std::size_t>(b)].push_back(static_cast<std::size_t>(a));
    }
    m.island_buses.assign(ni, {});
    for (std::size_t i = 0; i < nb; ++i) {
      m.island_buses[island_of(i)].push_back(i);
    }
    m.local.assign(nb, -1);
    for (const auto& buses : m.island_buses) {
      for (std::size_t j = 0; j < buses.size(); ++j) {
        m.local[buses[j]] = static_cast<int>(j);
      }
    }
    m.have_structure = true;
  }
  const auto& local = m.local;
  // the operating point's voltage (StabBus::vm / va_deg, e.g. gtopt's
  // point: its angles, |V| at the set-points).  Buses without one (added
  // or merged by a converter) take the set-point (else 1 p.u.) and the
  // angle of the nearest bus that gives one; no bus gives one: no
  // operating point (the shifted start)
  auto& v_op = m.v_op;
  v_op.clear();
  if (std::ranges::any_of(nc.bus_array,
                          [](const StabBus& b) { return b.vm && b.va_deg; }))
  {
    v_op.assign(nb, C {});
    auto& known = m.known;
    auto& queue = m.queue;
    known.assign(nb, 0);
    queue.clear();
    for (std::size_t i = 0; i < nb; ++i) {
      const auto& b = nc.bus_array[i];
      if (b.vm && b.va_deg) {
        v_op[i] = std::polar(*b.vm, *b.va_deg * std::numbers::pi / 180.0);
        known[i] = 1;
        queue.push_back(i);
      }
    }
    auto& angle = m.angle;
    angle.assign(nb, 0.0);
    for (std::size_t i = 0; i < nb; ++i) {
      angle[i] = std::arg(v_op[i]);
    }
    for (std::size_t q = 0; q < queue.size(); ++q) {
      const auto u = queue[q];
      for (const auto w : m.adj[u]) {
        if (known[w] == 0) {
          known[w] = 1;
          angle[w] = angle[u];
          queue.push_back(w);
        }
      }
    }
    for (std::size_t i = 0; i < nb; ++i) {
      const auto& b = nc.bus_array[i];
      if (!(b.vm && b.va_deg)) {
        const double mag = std::isfinite(v_set[i]) ? v_set[i] : 1.0;
        v_op[i] = std::polar(mag, angle[i]);
      }
    }
  }

  const bool warm = lf_opts.v_start.size() == nb;
  const bool stall_mode = lf_opts.fallback_mode == LfFallbackMode::stall;
  const double fallback_tol = lf_opts.fallback_tolerance;
  if (m.nets.size() < ni) {
    m.nets.resize(ni);
  }
  if (m.solvers.size() < ni) {
    m.solvers.resize(ni);
  }
  lf.starts.assign(ni, LfStart::given);
  int start_island = -1;  // the island of the reported mismatch
  for (std::size_t k = 0; k < ni; ++k) {
    // the island as its own acpf network (local bus numbers)
    const auto& buses = m.island_buses[k];
    const auto n = buses.size();
    acpf::Network& net = m.nets[k];
    net.slack = local[static_cast<std::size_t>(slack_of[k])];
    net.v_slack = v_slack[k];
    net.s_load.assign(n, {});
    net.b_shunt.assign(n, 0.0);
    net.v_set.assign(n, nan);
    for (std::size_t j = 0; j < n; ++j) {
      net.b_shunt[j] = b_shunt[buses[j]];
      net.v_set[j] = v_set[buses[j]];
    }
    net.q_min.clear();
    net.q_max.clear();
    if (lf_opts.q_limits) {
      net.q_min.assign(n, -inf);
      net.q_max.assign(n, inf);
      for (std::size_t j = 0; j < n; ++j) {
        if (net.is_pv(static_cast<int>(j))) {
          net.q_min[j] = q_lo[buses[j]];
          net.q_max[j] = q_hi[buses[j]];
        }
      }
    }
    net.branches.clear();
    for (std::size_t li = 0; li < nc.line_array.size(); ++li) {
      const auto& l = nc.line_array[li];
      if (!line_energised(l, zero_mode)) {
        continue;
      }
      const auto [a, b] = line_ends[li];
      if (island_of(static_cast<std::size_t>(a)) != k) {
        continue;
      }
      if (zero_impedance(l) && !zero_mode) {
        return std::unexpected(std::format(
            "line '{}': zero impedance (options.zero_impedance: floor | "
            "open)",
            l.name));
      }
      net.branches.push_back(acpf_branch(l,
                                         local[static_cast<std::size_t>(a)],
                                         local[static_cast<std::size_t>(b)]));
    }
    acpf::Result& res = m.res;
    auto& v_warm = m.v_warm;
    auto& v_start_op = m.v_start_op;
    v_start_op.clear();
    if (warm) {
      for (const auto i : buses) {
        v_start_op.push_back(lf_opts.v_start[i]);
      }
    } else if (!v_op.empty()) {
      for (const auto i : buses) {
        v_start_op.push_back(v_op[i]);
      }
    }
    acpf::Options opts;
    opts.q_limits = lf_opts.q_limits;
    opts.v_start = v_start_op;
    const int max_iterations = opts.max_iterations;
    // no start given (no operating point in the case, no warm start)
    // and vector-group shifts (Yd 30°, 150°: whole subnetworks at a
    // fixed angle offset): the shifted start first, never the flat one
    // known to fail there (CEN SEN).  Without them (none, or a few
    // degrees of a phase shifter) acpf's flat start, then the shifted
    constexpr double vector_group_shift = 15.0 * std::numbers::pi / 180.0;
    const bool given = !opts.v_start.empty();
    const bool shifted_first = !given
        && std::ranges::any_of(
            net.branches,
            [](const acpf::Branch& br)
            { return std::abs(br.shift) >= vector_group_shift; });
    // acpf goes straight to Newton (no sweep first) with a PV bus, a
    // distributed slack or a phase shift: its iterates then do not
    // depend on the tolerance or the iteration cap (the stall probe)
    bool newton_only = net.distributed();
    for (std::size_t j = 0; !newton_only && j < n; ++j) {
      newton_only = net.is_pv(static_cast<int>(j));
    }
    newton_only = newton_only
        || std::ranges::any_of(net.branches,
                               [](const acpf::Branch& br)
                               { return br.shift != 0.0; });
    auto& solver = m.solvers[k];
    LfStart attempt = LfStart::given;
    const auto counted = [&] -> const acpf::Result&
    {
      const auto& r = solver.solve(net, opts);
      ++lf.solves;
      lf.total_iterations += r.iterations;
      return r;
    };
    // one start, stall mode: the fallback first (converged at iterate
    // k), then the target probed with the iteration cap k + w, + w while
    // the best mismatch still decreases (w = stall_window).  Newton's iterates
    // do not depend on the tolerance, so a target met is exhaust's result from
    // that start and a stalled one accepts exactly exhaust's fallback result
    // from it.  With q_limits (switching rounds depend on the
    // tolerance) or a sweep first: one probe with the full cap.
    // a start that fails: acpf's result (its message)
    const auto stall_start = [&] -> const acpf::Result*
    {
      opts.tolerance = fallback_tol;
      const auto& r_fb = counted();
      if (!r_fb.converged) {
        opts.tolerance = tol;
        return &r_fb;
      }
      m.fallback = r_fb;
      opts.tolerance = tol;
      const bool capped = newton_only && !opts.q_limits;
      const int window = std::max(lf_opts.stall_window, 1);
      int cap = capped ? m.fallback.iterations + window : max_iterations;
      double prev = m.fallback.max_mismatch;
      const acpf::Result* out = &m.fallback;
      while (true) {
        opts.max_iterations = std::min(cap, max_iterations);
        const auto& r_t = counted();
        if (r_t.converged) {
          out = &r_t;
          break;
        }
        if (cap >= max_iterations || !(r_t.max_mismatch < prev)) {
          break;  // stalled: the fallback
        }
        prev = r_t.max_mismatch;
        cap += window;
      }
      opts.max_iterations = max_iterations;
      opts.tolerance = tol;
      return out;
    };
    // the starts in their fixed order: the given (or flat), the
    // shifted, the DC; round 0 only (later rounds: the warm start)
    const auto solve_from_starts = [&](int round) -> const acpf::Result&
    {
      const bool probe = stall_mode && tol < fallback_tol;
      opts.tolerance = tol;
      attempt = given ? LfStart::given : LfStart::flat;
      if (round == 0 && shifted_first) {
        v_warm = shifted_flat_start(net);
        opts.v_start = v_warm;
        attempt = LfStart::shifted;
      }
      const auto start = opts.v_start;
      const auto cold = opts.cold_start;
      const acpf::Result* r = nullptr;
      const auto one = [&]
      {
        if (probe) {
          r = stall_start();
          return r->converged;
        }
        r = &counted();
        return r->converged;
      };
      bool ok = one();
      if (!ok && round == 0) {
        if (!shifted_first) {
          // a given or flat start that fails: the shifted one (the
          // shifts summed along a spanning tree; the DC start carries
          // no shift injections)
          v_warm = shifted_flat_start(net);
          opts.v_start = v_warm;
          attempt = LfStart::shifted;
          ok = one();
        }
        if (!ok) {
          // wide angle spreads of long corridors: the DC angles
          opts.v_start = {};
          opts.cold_start = acpf::ColdStart::dc;
          attempt = LfStart::dc;
          ok = one();
        }
        if (!ok) {
          opts.v_start = start;
          opts.cold_start = cold;
        }
      }
      if (probe && r == &m.fallback) {
        tol = fallback_tol;  // the target was not reached
      }
      return *r;
    };
    for (int round = 0; round < 30; ++round) {
      for (std::size_t j = 0; j < n; ++j) {
        net.s_load[j] = s_gen_part[buses[j]] + consumed[buses[j]];
      }
      const bool probe = stall_mode && tol < fallback_tol;
      const acpf::Result* r = &solve_from_starts(round);
      if (!r->converged && tol < fallback_tol && !probe) {
        tol = fallback_tol;
        r = &solve_from_starts(round);
      }
      if (round == 0) {
        lf.starts[k] = attempt;
      }
      if (!r->converged) {
        return std::unexpected(
            ni > 1 ? std::format("load flow did not converge (island of bus "
                                 "'{}'): {}",
                                 nc.bus_array[buses.front()].name,
                                 r->message)
                   : std::format("load flow did not converge: {}", r->message));
      }
      res = *r;
      v_warm = res.v;  // later rounds: warm start
      opts.v_start = v_warm;
      // constant-conductance shunts (acpf models only b_shunt): fold
      // G|V|^2 into the load and repeat until it settles
      double change = 0.0;
      for (std::size_t j = 0; j < n; ++j) {
        const auto i = buses[j];
        const C c = demand[i] + (g_shunt[i] * std::norm(res.v[j]));
        change = std::max(change, std::abs(c - consumed[i]));
        consumed[i] = c;
      }
      if (change < 1e-13) {
        break;
      }
    }
    lf.iterations = std::max(lf.iterations, res.iterations);
    if (const auto mm = load_flow_mismatch(net, res); mm.value > lf.mismatch) {
      lf.mismatch = mm.value;
      lf.mismatch_bus =
          static_cast<int>(buses[static_cast<std::size_t>(mm.bus)]);
      start_island = static_cast<int>(k);
    }
    for (std::size_t j = 0; j < n; ++j) {
      lf.v[buses[j]] = res.v[j];
      s_bus[buses[j]] = res.s_bus[j];
    }
  }
  if (!lf.starts.empty()) {
    lf.start =
        lf.starts[start_island >= 0 ? static_cast<std::size_t>(start_island)
                                    : 0];
  }
  lf.tolerance = tol;
  if (!v_op.empty()) {
    for (std::size_t i = 0; i < nb; ++i) {
      const auto& b = nc.bus_array[i];
      if (!(b.vm && b.va_deg)) {
        continue;  // filled in, not the point's
      }
      lf.dv_operating_point =
          std::max(lf.dv_operating_point, std::abs(lf.v[i] - v_op[i]));
    }
  }

  // the units of every bus (CSR, kept while the generators' buses stay)
  if (m.gens_key != gen_bus) {
    m.gens_key.assign(gen_bus.begin(), gen_bus.end());
    m.gens_begin.assign(nb + 1, 0);
    for (const int b : gen_bus) {
      ++m.gens_begin[static_cast<std::size_t>(b) + 1];
    }
    for (std::size_t i = 0; i < nb; ++i) {
      m.gens_begin[i + 1] += m.gens_begin[i];
    }
    m.gens_of.assign(gen_bus.size(), 0);
    auto fill = m.gens_begin;
    for (std::size_t g = 0; g < gen_bus.size(); ++g) {
      m.gens_of[fill[static_cast<std::size_t>(gen_bus[g])]++] = g;
    }
  }
  // generator outputs: bus generation = s_bus + consumed load
  lf.s_gen.assign(nc.generator_array.size(), {});
  auto& ranges = m.ranges;
  for (std::size_t i = 0; i < nb; ++i) {
    const std::span<const std::size_t> gens {
        m.gens_of.data() + m.gens_begin[i],
        m.gens_begin[i + 1] - m.gens_begin[i],
    };
    if (gens.empty()) {
      continue;
    }
    // the PQ generators' scheduled injection is not a load here
    const C total = s_bus[i] + consumed[i];
    double p_sched = 0.0;
    // units with a scheduled Q keep it; the voltage-holding ones (PV /
    // slack) split the rest at one fraction of their ranges (gtopt's
    // acpf::split_bus_q, the split of the AC check's operating point;
    // unbounded ranges: equal parts)
    double q_fixed = 0.0;
    ranges.clear();
    for (const auto g : gens) {
      const auto& gen = nc.generator_array[g];
      p_sched += gen.pgen / sb;
      if (gen_q_fixed[g]) {
        q_fixed += *gen_q_fixed[g];
      } else {
        ranges.emplace_back(gen.qmin ? *gen.qmin / sb : -inf,
                            gen.qmax ? *gen.qmax / sb : inf);
      }
    }
    const double residual = total.imag() - q_fixed;
    // the span overload: the parts into a reused buffer (no allocation)
    auto& split_q = m.split_q;
    split_q.resize(ranges.size());
    if (!ranges.empty() && acpf::split_bus_q(residual, ranges, split_q)) {
      double lo = 0.0;
      double hi = 0.0;
      for (const auto& [l, h] : ranges) {
        lo += l;
        hi += h;
      }
      lf.q_beyond_limits.push_back({
          .bus = nc.bus_array[i].uid,
          .q_mvar = residual * sb,
          .qmin_mvar = lo * sb,
          .qmax_mvar = hi * sb,
      });
    }
    // no voltage-holding unit: every unit takes an equal part of the
    // (round-off) residual on top of its scheduled Q
    const double q_share = residual / static_cast<double>(gens.size());
    std::size_t free_k = 0;
    for (const auto g : gens) {
      const double pg = nc.generator_array[g].pgen / sb;
      const double p = std::abs(p_sched) > 1e-12
          ? total.real() * (pg / p_sched)
          : total.real() / static_cast<double>(gens.size());
      const auto& fixed = gen_q_fixed[g];
      double q = 0.0;
      if (fixed) {
        q = ranges.empty() ? *fixed + q_share : *fixed;
      } else {
        q = split_q[free_k++];
      }
      lf.s_gen[g] = {p, q};
    }
  }
  return {};
}

std::expected<LoadFlowPoint, std::string> solve_load_flow(
    const NetworkCase& nc, const LoadFlowOptions& lf_opts)
{
  LoadFlowWorkspace ws;
  LoadFlowPoint lf;
  if (auto r = ws.solve(nc, lf_opts, lf); !r) {
    return std::unexpected(std::move(r.error()));
  }
  return lf;
}

// ---- trajectory ------------------------------------------------------

int Trajectory::column(std::string_view name) const
{
  const auto it = std::ranges::find(names, name);
  return it == names.end() ? -1 : static_cast<int>(it - names.begin());
}

std::vector<double> Trajectory::series(std::string_view name) const
{
  const int c = column(name);
  std::vector<double> out;
  if (c < 0) {
    return out;
  }
  out.reserve(z.size());
  for (const auto& row : z) {
    out.push_back(row[static_cast<std::size_t>(c)]);
  }
  return out;
}

std::vector<double> Trajectory::vmag(std::string_view bus) const
{
  const auto vr = series(std::format("{}.vr", bus));
  const auto vi = series(std::format("{}.vi", bus));
  std::vector<double> out(vr.size());
  for (std::size_t k = 0; k < vr.size() && k < vi.size(); ++k) {
    out[k] = std::hypot(vr[k], vi[k]);
  }
  return out;
}

double Trajectory::at(int col, double tq) const
{
  if (t.empty() || col < 0) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  const auto c = static_cast<std::size_t>(col);
  if (tq <= t.front()) {
    return z.front()[c];
  }
  if (tq >= t.back()) {
    return z.back()[c];
  }
  const auto it = std::ranges::upper_bound(t, tq);
  const auto k = static_cast<std::size_t>(it - t.begin());
  const double t0 = t[k - 1];
  const double t1 = t[k];
  const double s = t1 > t0 ? (tq - t0) / (t1 - t0) : 1.0;
  return ((1.0 - s) * z[k - 1][c]) + (s * z[k][c]);
}

std::expected<void, std::string> Trajectory::write_csv(
    const std::filesystem::path& path,
    const std::vector<std::string>& columns) const
{
  const auto& cols = columns.empty() ? names : columns;
  std::vector<int> idx;
  std::vector<CsvRows::Column> header {{"t", CsvRows::Kind::real}};
  for (const auto& c : cols) {
    const int k = column(c);
    if (k < 0) {
      return std::unexpected(std::format("no column '{}'", c));
    }
    idx.push_back(k);
    header.emplace_back(c, CsvRows::Kind::real);
  }
  CsvRows rows(std::move(header));
  for (std::size_t s = 0; s < t.size(); ++s) {
    rows.real(t[s]);
    for (const int k : idx) {
      rows.real(z[s][static_cast<std::size_t>(k)]);
    }
  }
  return rows.write(path);
}

// ---- simulation ------------------------------------------------------

Simulation::Simulation() = default;
Simulation::~Simulation() = default;

int Simulation::var_index(std::string_view name) const
{
  const auto& v = m_problem_.vars();
  for (std::size_t i = 0; i < v.size(); ++i) {
    if (v[i].name == name) {
      return static_cast<int>(i);
    }
  }
  return -1;
}

namespace
{

/// The hand-written controllers (BuildOptions::controllers = legacy):
/// the reference the block-graph engine is compared with bit for bit.
template<class MachineFor>
std::expected<void, std::string> build_legacy_controllers(
    const DynamicSystem& dyn,
    const DaeContext& ctx,
    DaeProblem& pb,
    const MachineFor& machine_for,
    std::vector<std::pair<Uid, DaeDevice*>>& controllers)
{
  std::vector<std::pair<Uid, SexsDae*>> sexs_of;
  std::vector<std::pair<Uid, Ieeet1Dae*>> ieeet1_of;
  for (const auto& p : dyn.sexs_array) {
    auto m = machine_for(p.generator, p.name);
    if (!m) {
      return std::unexpected(m.error());
    }
    auto dev = std::make_unique<SexsDae>(ctx, p, **m);
    sexs_of.emplace_back(p.generator, dev.get());
    controllers.emplace_back(p.generator, dev.get());
    pb.add_device(std::move(dev));
  }
  for (const auto& p : dyn.ieeet1_array) {
    auto m = machine_for(p.generator, p.name);
    if (!m) {
      return std::unexpected(m.error());
    }
    auto dev = std::make_unique<Ieeet1Dae>(ctx, p, **m);
    ieeet1_of.emplace_back(p.generator, dev.get());
    controllers.emplace_back(p.generator, dev.get());
    pb.add_device(std::move(dev));
  }
  for (const auto& p : dyn.tgov1_array) {
    auto m = machine_for(p.generator, p.name);
    if (!m) {
      return std::unexpected(m.error());
    }
    auto dev = std::make_unique<Tgov1Dae>(ctx, p, **m);
    controllers.emplace_back(p.generator, dev.get());
    pb.add_device(std::move(dev));
  }
  for (const auto& p : dyn.hygov_array) {
    auto m = machine_for(p.generator, p.name);
    if (!m) {
      return std::unexpected(m.error());
    }
    auto dev = std::make_unique<HygovDae>(ctx, p, **m);
    controllers.emplace_back(p.generator, dev.get());
    pb.add_device(std::move(dev));
  }
  for (const auto& p : dyn.ieeeg1_array) {
    auto m = machine_for(p.generator, p.name);
    if (!m) {
      return std::unexpected(m.error());
    }
    auto dev = std::make_unique<Ieeeg1Dae>(ctx, p, **m);
    controllers.emplace_back(p.generator, dev.get());
    pb.add_device(std::move(dev));
  }
  for (const auto& p : dyn.stab1_array) {
    auto m = machine_for(p.generator, p.name);
    if (!m) {
      return std::unexpected(m.error());
    }
    auto dev = std::make_unique<Stab1Dae>(ctx, p, **m);
    auto* pss = dev.get();
    pb.add_device(std::move(dev));  // declares the unknowns
    const VarIdx vs = pss->var_vs();
    bool linked = false;
    for (auto& [uid, e] : sexs_of) {
      if (uid == p.generator) {
        e->connect_vs(vs);
        linked = true;
      }
    }
    for (auto& [uid, e] : ieeet1_of) {
      if (uid == p.generator) {
        e->connect_vs(vs);
        linked = true;
      }
    }
    if (!linked) {
      return std::unexpected(
          std::format("STAB1 '{}': its generator has no exciter", p.name));
    }
  }

  return {};
}

void append_load_flow_warnings(const LoadFlowPoint& lf,
                               const LoadFlowOptions& opts,
                               double sbase,
                               std::vector<std::string>& out)
{
  for (const auto& n : lf.notes) {
    out.push_back("load flow: " + n);
  }
  for (const auto& q : lf.q_beyond_limits) {
    out.push_back(std::format(
        "load flow: bus {} reactive generation {:.3f} MVAr outside its "
        "units' range [{:.3f}, {:.3f}] MVAr",
        q.bus,
        q.q_mvar,
        q.qmin_mvar,
        q.qmax_mvar));
  }
  if (lf.used_fallback(opts)) {
    out.push_back(std::format(
        "load flow: tolerance {:.0e} not reached, accepted at {:.0e} "
        "(max injection mismatch {:.2e} p.u. = {:.2e} MVA); the initial "
        "state carries that error",
        opts.tolerance,
        lf.tolerance,
        lf.mismatch,
        lf.mismatch * sbase));
  }
}

[[nodiscard]] bool same_blocks(const acpf::BranchBlocks& a,
                               const acpf::BranchBlocks& b) noexcept
{
  return a.ys == b.ys && a.t == b.t && a.b_from == b.b_from && a.b_to == b.b_to;
}

}  // namespace

std::expected<std::unique_ptr<Simulation>, std::string> Simulation::build(
    const NetworkCase& nc,
    const DynamicSystem& dyn,
    const BuildOptions& build_opts)
{
  if (auto r = check_dynamic_system(dyn); !r) {
    return std::unexpected(r.error());
  }
  auto sim = std::make_unique<Simulation>();
  // tier-1 validation: every issue at once, before any model is built
  const auto checked = validate_case(nc, dyn);
  if (!checked.ok()) {
    return std::unexpected(
        std::format("invalid case:\n{}", error_text(checked)));
  }
  sim->m_warnings_ = checked.warnings;
  sim->m_case_warnings_ = sim->m_warnings_.size();
  sim->m_lf_opts_ = build_opts.load_flow;
  if (auto r = sim->m_lf_ws_.solve(nc, build_opts.load_flow, sim->m_lf_); !r) {
    return std::unexpected(std::move(r.error()));
  }
  append_load_flow_warnings(
      sim->m_lf_, build_opts.load_flow, nc.options.sbase(), sim->m_warnings_);
  const double sb = nc.options.sbase();
  sim->m_ctx_ = std::make_unique<DaeContext>();
  auto& ctx = *sim->m_ctx_;
  ctx.s_base = sb;
  ctx.f_base = nc.options.fbase();
  ctx.v0 = sim->m_lf_.v;
  auto& pb = sim->m_problem_;
  const auto nb = nc.bus_array.size();

  for (const auto& b : nc.bus_array) {
    sim->m_bus_uids_.push_back(b.uid);
  }
  sim->m_bus_index_ = uid_index(nc.bus_array);
  for (const auto& l : nc.line_array) {
    sim->m_line_uids_.push_back(l.uid);
  }
  const auto bus_of = [&](Uid uid)
  {
    const auto it = sim->m_bus_index_.find(uid);
    return it == sim->m_bus_index_.end() ? -1 : it->second;
  };

  // bus unknowns (algebraic)
  ctx.bus.resize(nb);
  for (std::size_t i = 0; i < nb; ++i) {
    const auto& name = nc.bus_array[i].name;
    ctx.bus[i].vr = pb.add_var(name + ".vr", VarKind::algebraic, 0.0);
    ctx.bus[i].vi = pb.add_var(name + ".vi", VarKind::algebraic, 0.0);
  }

  // network
  const auto zero_parsed = zero_impedance_mode(nc.options);
  if (!zero_parsed) {
    return std::unexpected(zero_parsed.error());
  }
  const std::optional<acpf::ZeroImpedanceMode> zero_mode = *zero_parsed;
  std::vector<NetBranch> branches;
  for (const auto& l : nc.line_array) {
    const int a = bus_of(l.bus_a);
    const int b = bus_of(l.bus_b);
    if (a < 0 || b < 0) {
      return std::unexpected(std::format("line '{}': unknown bus", l.name));
    }
    if (zero_impedance(l) && !zero_mode) {
      return std::unexpected(std::format(
          "line '{}': zero impedance (options.zero_impedance: floor | open)",
          l.name));
    }
    branches.push_back(NetBranch {
        .from = a,
        .to = b,
        .pi = acpf::branch_blocks(
            acpf_branch(l, a, b),
            zero_mode.value_or(acpf::ZeroImpedanceMode::floor)),
        .active = line_energised(l, zero_mode),
    });
    sim->m_shape_.line_ends.emplace_back(l.bus_a, l.bus_b);
    sim->m_shape_.line_pi.push_back(branches.back().pi);
  }
  sim->m_shape_.sbase = sb;
  sim->m_shape_.fbase = ctx.f_base;
  sim->m_shape_.zero_mode = zero_mode;
  sim->m_shape_.bus_uid = sim->m_bus_uids_;
  sim->m_shape_.slacks = sim->m_lf_.slacks;
  std::ranges::sort(sim->m_shape_.slacks);
  std::vector<std::complex<double>> y_shunt(nb);
  for (std::size_t i = 0; i < nb; ++i) {
    const auto& b = nc.bus_array[i];
    y_shunt[i] =
        std::complex<double> {sim_or(b.g_shunt, 0.0), sim_or(b.b_shunt, 0.0)}
        / sb;
  }
  sim->m_shape_.bus_shunt = y_shunt;
  {
    auto net = std::make_unique<NetworkDae>(
        ctx, std::move(branches), std::move(y_shunt));
    sim->m_network_ = net.get();
    pb.add_device(std::move(net));
  }
  sim->m_topology_ = std::make_unique<TopologyManager>(
      pb, *sim->m_network_, ctx, static_cast<int>(nb));
  // shared bus-frequency measurements, created on first reference
  sim->m_freq_ =
      std::make_unique<BusFrequencyBank>(ctx, pb, sim->m_topology_.get());
  {
    std::vector<std::string> names;
    names.reserve(nc.line_array.size());
    for (const auto& l : nc.line_array) {
      names.push_back(l.name);
    }
    sim->m_topology_->set_branch_names(std::move(names));
  }
  const auto last_device = [&pb]
  {
    return MaybeIdx<DeviceTag> {narrow_idx<DeviceTag>(pb.devices().size() - 1)};
  };

  // loads
  sim->m_shape_.demand_device.assign(nc.demand_array.size(), nullptr);
  sim->m_shape_.demand_fixed_p.assign(nc.demand_array.size(), std::nullopt);
  for (const auto& d : nc.demand_array) {
    sim->m_shape_.demand_bus.push_back(d.bus);
    const auto di = sim->m_shape_.demand_bus.size() - 1;
    const auto record = [&]
    { sim->m_shape_.demand_device[di] = pb.devices().back().get(); };
    const int b = bus_of(d.bus);
    ZipLoadDae::Data data {
        .name = d.name,
        .bus = b,
        .s0 = std::complex<double> {d.p, d.q} / sb,
    };
    for (const auto& z : dyn.zip_load_array) {
      if (z.demand == d.uid) {
        data.pz = sim_or(z.pz, 1.0);
        data.pi = sim_or(z.pi, 0.0);
        data.pp = sim_or(z.pp, 0.0);
        data.qz = sim_or(z.qz, 1.0);
        data.qi = sim_or(z.qi, 0.0);
        data.qp = sim_or(z.qp, 0.0);
      }
    }
    sim->m_demand_uids_.push_back(d.uid);
    const ExpLoad* xl = nullptr;
    for (const auto& x : dyn.exp_load_array) {
      if (x.demand == d.uid) {
        if (xl != nullptr) {
          return std::unexpected(
              std::format("demand '{}': more than one exp_load", d.name));
        }
        xl = &x;
      }
    }
    const Cim5* mot = nullptr;
    for (const auto& m : dyn.cim5_array) {
      if (m.demand == d.uid) {
        if (mot != nullptr || xl != nullptr
            || std::ranges::any_of(dyn.zip_load_array,
                                   [&](const ZipLoad& z)
                                   { return z.demand == d.uid; }))
        {
          return std::unexpected(
              std::format("demand '{}': more than one load model", d.name));
        }
        mot = &m;
      }
    }
    if (mot != nullptr) {
      if (data.s0.real() <= 0.0) {
        return std::unexpected(std::format(
            "cim5 '{}': demand '{}' has no active power", mot->name, d.name));
      }
      const double mb_given = mot->mbase.value_or(0.0);
      const double mb =
          mb_given > 0.0 ? mb_given : mot->pmult.value_or(1.0) * d.p;
      const bool dbl = mot->r2.value_or(0.0) > 0.0;
      auto dev = std::make_unique<MotorDae>(ctx,
                                            MotorDae::Data {
                                                .name = d.name,
                                                .bus = b,
                                                .s0 = data.s0,
                                                .mbase = mb,
                                                .ra = mot->ra,
                                                .xa = mot->xa,
                                                .xm = mot->xm,
                                                .r1 = mot->r1,
                                                .x1 = mot->x1,
                                                .double_cage = dbl,
                                                .r2 = mot->r2.value_or(0.0),
                                                .x2 = mot->x2.value_or(0.0),
                                                .h = mot->h,
                                                .d = mot->d.value_or(0.0),
                                                .c1 = mot->c1.value_or(1.0),
                                                .c2 = mot->c2.value_or(0.0),
                                                .c3 = mot->c3.value_or(0.0),
                                            });
      auto* load = dev.get();
      pb.add_device(std::move(dev));
      record();
      if (!(mb_given > 0.0)) {
        sim->m_shape_.demand_fixed_p[di] = d.p;
      }
      sim->m_topology_->add_demand(d.name, b, last_device(), load);
      continue;
    }
    if (xl != nullptr) {
      if (std::ranges::any_of(dyn.zip_load_array,
                              [&](const ZipLoad& z)
                              { return z.demand == d.uid; }))
      {
        return std::unexpected(std::format(
            "demand '{}': both a zip_load and an exp_load", d.name));
      }
      const auto form = xl->frequency_form.value_or("linear");
      if (form != "linear" && form != "power") {
        return std::unexpected(std::format(
            "exp_load '{}': frequency_form '{}' is not linear | power",
            xl->name,
            form));
      }
      if (std::abs(data.s0) > 0.0) {
        // the shared measurement of (bus, tf), only when it is read
        const double tf = xl->tf.value_or(0.02);
        const BusFrequencyDae* meter = nullptr;
        if (xl->kpf.value_or(0.0) != 0.0 || xl->kqf.value_or(0.0) != 0.0) {
          if (!(tf > 0.0)) {
            return std::unexpected(std::format(
                "exp_load '{}': tf = {} must be > 0", xl->name, tf));
          }
          meter = &sim->m_freq_->get(b, tf);
        }
        auto dev =
            std::make_unique<ExpLoadDae>(ctx,
                                         ExpLoadDae::Data {
                                             .name = d.name,
                                             .bus = b,
                                             .s0 = data.s0,
                                             .np = xl->np,
                                             .nq = xl->nq,
                                             .kpf = xl->kpf.value_or(0.0),
                                             .kqf = xl->kqf.value_or(0.0),
                                             .power_form = form == "power",
                                             .tf = tf,
                                             .vlow = xl->vlow.value_or(0.7),
                                             .meter = meter,
                                         });
        auto* load = dev.get();
        pb.add_device(std::move(dev));
        record();
        sim->m_topology_->add_demand(d.name, b, last_device(), load);
      } else {
        sim->m_topology_->add_demand(d.name, b, {}, nullptr);
      }
      continue;
    }
    if (std::abs(data.s0) > 0.0) {
      auto dev = std::make_unique<ZipLoadDae>(ctx, data);
      auto* load = dev.get();
      pb.add_device(std::move(dev));
      record();
      sim->m_topology_->add_demand(d.name, b, last_device(), load);
    } else {
      sim->m_topology_->add_demand(d.name, b, {}, nullptr);
    }
  }

  // machines
  const auto unmodeled = parse_unmodeled(dyn.options.unmodeled_generator);
  if (!unmodeled) {
    return std::unexpected(unmodeled.error());
  }
  std::vector<MachineDae*> machine_of(nc.generator_array.size(), nullptr);
  std::vector<int> infinite;
  sim->m_shape_.gen_device.assign(nc.generator_array.size(), nullptr);
  sim->m_shape_.gen_sign.assign(nc.generator_array.size(), 1.0);
  sim->m_shape_.gen_inj_zero.assign(nc.generator_array.size(), 0);
  for (std::size_t g = 0; g < nc.generator_array.size(); ++g) {
    const auto& gen = nc.generator_array[g];
    sim->m_shape_.gen_bus.push_back(gen.bus);
    const int b = bus_of(gen.bus);
    const auto common = [&](const OptReal& mbase,
                            const OptReal& cosn,
                            double h,
                            const OptReal& d,
                            double ra,
                            const OptName& swing,
                            std::string_view def_swing)
        -> std::expected<MachineDae::Common, std::string>
    {
      // the record's own form, else the case default, else the model's
      const auto sw = parse_swing(
          swing.value_or(dyn.options.swing.value_or(std::string {def_swing})));
      if (!sw) {
        return std::unexpected(
            std::format("generator '{}': unknown swing form", gen.name));
      }
      return MachineDae::Common {
          .name = gen.name,
          .bus = b,
          .mbase = mbase.value_or(sb),
          .cosn = cosn.value_or(1.0),
          .h = h,
          .d = d.value_or(0.0),
          .ra = ra,
          .swing = *sw,
          .s0 = sim->m_lf_.s_gen[g],
      };
    };
    std::unique_ptr<MachineDae> m;
    bool is_infinite = false;
    int count = 0;
    for (const auto& p : dyn.gencls_array) {
      if (p.generator != gen.uid) {
        continue;
      }
      ++count;
      const bool inf_inertia = p.infinite_inertia.value_or(false);
      if (p.h <= 0.0 && !inf_inertia) {
        is_infinite = true;  // gtopt h = 0: fixed terminal voltage
        continue;
      }
      auto c = common(p.mbase,
                      p.cosn,
                      inf_inertia ? 1.0 : p.h,
                      p.d,
                      sim_or(p.ra, 0.0),
                      p.swing,
                      "pss_e");
      if (!c) {
        return std::unexpected(c.error());
      }
      c->infinite_inertia = inf_inertia;
      m = std::make_unique<GenclsDae>(ctx, std::move(*c), p.xdp);
    }
    for (const auto& p : dyn.genrou_array) {
      if (p.generator != gen.uid) {
        continue;
      }
      ++count;
      auto c = common(
          p.mbase, p.cosn, p.h, p.d, sim_or(p.ra, 0.0), p.swing, "pss_e");
      if (!c) {
        return std::unexpected(c.error());
      }
      m = std::make_unique<GenrouDae>(ctx, std::move(*c), p);
    }
    for (const auto& p : dyn.gensal_array) {
      if (p.generator != gen.uid) {
        continue;
      }
      ++count;
      auto c = common(
          p.mbase, p.cosn, p.h, p.d, sim_or(p.ra, 0.0), p.swing, "pss_e");
      if (!c) {
        return std::unexpected(c.error());
      }
      m = std::make_unique<GensalDae>(ctx, std::move(*c), p);
    }
    for (const auto& p : dyn.sixth_array) {
      if (p.generator != gen.uid) {
        continue;
      }
      ++count;
      auto c = common(p.mbase, p.cosn, p.h, p.d, 0.0, p.swing, "torque");
      if (!c) {
        return std::unexpected(c.error());
      }
      m = std::make_unique<SixthDae>(ctx, std::move(*c), p);
    }
    for (const auto& p : dyn.csvgn1_array) {
      if (p.generator != gen.uid) {
        continue;
      }
      ++count;
      if (count == 1) {
        pb.add_device(
            std::make_unique<SvcDae>(ctx,
                                     SvcDae::Data {
                                         .name = gen.name,
                                         .bus = b,
                                         .s0 = sim->m_lf_.s_gen[g],
                                         .k = p.k,
                                         .t1 = p.t1,
                                         .t2 = p.t2,
                                         .t3 = p.t3,
                                         .t4 = p.t4,
                                         .t5 = p.t5,
                                         .rmin = p.rmin,
                                         .vmax = p.vmax,
                                         .vmin = p.vmin,
                                         .cbase = p.cbase,
                                         .mbase = p.mbase.value_or(sb),
                                     }));
        sim->m_shape_.gen_device[g] = pb.devices().back().get();
      }
    }
    for (const auto& p : dyn.regca_array) {
      if (p.generator != gen.uid) {
        continue;
      }
      ++count;
      if (count == 1) {
        auto rec = p;
        if (!rec.rate_convention) {
          rec.rate_convention = dyn.options.converter_rate_convention;
        }
        pb.add_device(std::make_unique<RegcaDae>(ctx,
                                                 std::move(rec),
                                                 gen.name,
                                                 b,
                                                 p.mbase.value_or(sb),
                                                 sim->m_lf_.s_gen[g]));
        sim->m_shape_.gen_device[g] = pb.devices().back().get();
      }
    }
    if (count > 1) {
      return std::unexpected(
          std::format("generator '{}': more than one machine model", gen.name));
    }
    if (m == nullptr && count == 1 && !is_infinite) {
      continue;  // a converter (REGC_A) or an SVC (CSVGN1), no machine
    }
    if (count == 0) {
      if (!std::ranges::contains(sim->m_lf_.slacks, b)) {
        if (*unmodeled == UnmodeledGenerator::error) {
          return std::unexpected(std::format(
              "generator '{}' has no machine model (only the slack may be an "
              "infinite bus; options.unmodeled_generator selects a fixed "
              "injection instead)",
              gen.name));
        }
        // fixed injection at the load-flow value: a negative ZIP load
        const auto s_inj = sim->m_lf_.s_gen[g];
        MaybeIdx<DeviceTag> inj_dev {};
        if (std::abs(s_inj) > 0.0) {
          const bool p = *unmodeled == UnmodeledGenerator::constant_power;
          const bool c = *unmodeled == UnmodeledGenerator::constant_current;
          pb.add_device(
              std::make_unique<ZipLoadDae>(ctx,
                                           ZipLoadDae::Data {
                                               .name = gen.name + ".inj",
                                               .bus = b,
                                               .s0 = -s_inj,
                                               .pz = p || c ? 0.0 : 1.0,
                                               .pi = c ? 1.0 : 0.0,
                                               .pp = p ? 1.0 : 0.0,
                                               .qz = p || c ? 0.0 : 1.0,
                                               .qi = c ? 1.0 : 0.0,
                                               .qp = p ? 1.0 : 0.0,
                                           }));
          inj_dev = last_device();
          sim->m_shape_.gen_device[g] = pb.devices().back().get();
          sim->m_shape_.gen_sign[g] = -1.0;
        } else {
          sim->m_shape_.gen_inj_zero[g] = 1;
        }
        sim->m_topology_->add_generator(
            gen.name, b, inj_dev, nullptr, /*infinite=*/false);
        continue;
      }
      is_infinite = true;
    }
    if (is_infinite) {
      if (std::ranges::find(infinite, b) == infinite.end()) {
        infinite.push_back(b);
      }
      sim->m_topology_->add_generator(
          gen.name, b, {}, nullptr, /*infinite=*/true);
      continue;
    }
    machine_of[g] = m.get();
    auto* machine = m.get();
    sim->m_shape_.gen_device[g] = machine;
    pb.add_device(std::move(m));
    sim->m_topology_->add_generator(
        gen.name, b, last_device(), machine, /*infinite=*/false);
  }
  for (const auto& gen : nc.generator_array) {
    sim->m_gen_uids_.push_back(gen.uid);
  }
  for (const int b : infinite) {
    sim->m_network_->set_infinite_bus(pb, b);
  }

  // controls: exciters, governors, PSSs (after their machines)
  const auto machine_for =
      [&](Uid gen_uid,
          std::string_view what) -> std::expected<MachineDae*, std::string>
  {
    for (std::size_t g = 0; g < nc.generator_array.size(); ++g) {
      if (nc.generator_array[g].uid == gen_uid && machine_of[g] != nullptr) {
        return machine_of[g];
      }
    }
    return std::unexpected(
        std::format("{}: generator uid {} has no machine", what, gen_uid));
  };
  const auto converter_for =
      [&](Uid gen_uid,
          std::string_view what) -> std::expected<RegcaDae*, std::string>
  {
    for (std::size_t g = 0; g < nc.generator_array.size(); ++g) {
      if (nc.generator_array[g].uid != gen_uid) {
        continue;
      }
      if (auto* c = dynamic_cast<RegcaDae*>(sim->m_shape_.gen_device[g])) {
        return c;
      }
    }
    return std::unexpected(
        std::format("{}: generator uid {} has no converter", what, gen_uid));
  };
  if (build_opts.controllers == ControllerImpl::block_graph) {
    ControllerBuild cb {
        .ctx = &ctx,
        .problem = &pb,
        .bus_frequency = sim->m_freq_.get(),
        .machine_for = machine_for,
        .converter_for = converter_for,
        .bus_index = bus_of,
        .branch_index =
            [line_index = uid_index(nc.line_array)](Uid uid)
        {
          const auto it = line_index.find(uid);
          return it == line_index.end() ? -1 : it->second;
        },
        .network = sim->m_network_,
    };
    if (auto r = build_controllers(dyn, cb); !r) {
      return std::unexpected(r.error());
    }
    if (build_opts.extra_controllers) {
      if (auto r = build_opts.extra_controllers(cb); !r) {
        return std::unexpected(r.error());
      }
    }
    if (auto r = link_controllers(cb); !r) {
      return std::unexpected(r.error());
    }
    sim->m_controllers_ = std::move(cb.controllers);
    if (build_opts.pi_sliding) {
      for (const auto& d : pb.devices()) {
        if (auto* g = dynamic_cast<BlockDiagramDae*>(d.get())) {
          g->set_pi_sliding(/*on=*/true);
        }
      }
    }
  } else if (auto r = build_legacy_controllers(
                 dyn, ctx, pb, machine_for, sim->m_controllers_);
             !r)
  {
    return std::unexpected(r.error());
  }

  // protections: frequency meters, relays, EDAC / EDAG / ERAG schemes
  {
    std::vector<std::string> bus_names;
    for (const auto& b : nc.bus_array) {
      bus_names.push_back(b.name);
    }
    ProtectionBuild prb {
        .ctx = &ctx,
        .problem = &pb,
        .topology = sim->m_topology_.get(),
        .network = sim->m_network_,
        .bus_uids = sim->m_bus_uids_,
        .line_uids = sim->m_line_uids_,
        .gen_uids = sim->m_gen_uids_,
        .demand_uids = sim->m_demand_uids_,
        .machine_of = machine_of,
        .bus_names = bus_names,
        .bus_frequency = sim->m_freq_.get(),
    };
    if (auto r = build_protections(dyn, prb); !r) {
      return std::unexpected(r.error());
    }
  }

  // events (validated now, applied in run)
  for (const auto& g : dyn.tgov5_array) {
    if (g.td > 0.0) {
      sim->m_pade_delays_.emplace_back(g.name, g.td);
    }
  }
  for (const auto& ev : dyn.event_array) {
    if (ev.type == "reference_change") {
      if (auto r = sim->reference_devices(ev); !r) {
        return std::unexpected(r.error());
      }
    }
    sim->m_events_.push_back(ev);
  }
  std::ranges::stable_sort(sim->m_events_, {}, &Event::time);

  if (auto r = pb.finalize(ctx.bus, sim->m_network_->adjacency()); !r) {
    return std::unexpected(r.error());
  }

  // what the events change, as built: `reset` restores it
  sim->m_switch0_ = pb.switch_state();
  sim->m_net0_ = sim->m_network_->event_state();
  sim->m_topo0_ = sim->m_topology_->state();
  if (auto r = sim->initial_point(); !r) {
    return std::unexpected(r.error());
  }
  return sim;
}

std::expected<void, std::string> Simulation::initial_point()
{
  auto& pb = m_problem_;
  const auto& ctx = *m_ctx_;
  auto& z = m_z0_;
  z.assign(static_cast<std::size_t>(pb.size()), 0.0);
  for (std::size_t i = 0; i < ctx.bus.size(); ++i) {
    at(std::span<double> {z}, ctx.bus[i].vr) = ctx.v0[i].real();
    at(std::span<double> {z}, ctx.bus[i].vi) = ctx.v0[i].imag();
  }
  if (auto r = pb.initialize(z); !r) {
    return std::unexpected(r.error());
  }
  auto& phi = m_phi_init_;  // kept: a rebound point allocates nothing here
  phi.assign(z.size(), 0.0);
  pb.phi(0.0, z, phi);
  double res = 0.0;
  for (const double v : phi) {
    res = std::max(res, std::abs(v));
  }
  m_init_residual_ = res;
  (void)m_topology_->initialize(z);
  (void)pb.update_modes(0.0, z);
  m_ready_ = true;
  return {};
}

std::expected<void, std::string> Simulation::reset()
{
  m_problem_.restore_switch_state(m_switch0_);
  m_network_->restore_event_state(m_net0_);
  m_topology_->restore(m_topo0_);
  m_extra_events_.clear();
  return initial_point();
}

std::expected<bool, std::string> Simulation::rebind(
    const NetworkCase& nc, std::span<const std::complex<double>> v_start)
{
  if (v_start.empty()) {
    return rebind(nc, m_lf_opts_);
  }
  m_lf_warm_opts_.tolerance = m_lf_opts_.tolerance;
  m_lf_warm_opts_.fallback_tolerance = m_lf_opts_.fallback_tolerance;
  m_lf_warm_opts_.q_limits = m_lf_opts_.q_limits;
  m_lf_warm_opts_.fallback_mode = m_lf_opts_.fallback_mode;
  m_lf_warm_opts_.stall_window = m_lf_opts_.stall_window;
  m_lf_warm_opts_.v_start.assign(v_start.begin(), v_start.end());
  return rebind(nc, m_lf_warm_opts_);
}

std::expected<bool, std::string> Simulation::rebind(
    const NetworkCase& nc, const LoadFlowOptions& lf_opts)
{
  m_rebind_refusal_.clear();
  const auto refuse = [&](std::string why) -> std::expected<bool, std::string>
  {
    m_rebind_refusal_ = std::move(why);
    return false;
  };
  const auto& sh = m_shape_;
  const double sb = nc.options.sbase();
  if (sb != sh.sbase || nc.options.fbase() != sh.fbase) {
    return refuse("other sbase or fbase");
  }
  const auto zero_parsed = zero_impedance_mode(nc.options);
  if (!zero_parsed) {
    return std::unexpected(zero_parsed.error());
  }
  if (*zero_parsed != sh.zero_mode) {
    return refuse("other options.zero_impedance");
  }
  if (nc.bus_array.size() != sh.bus_uid.size()
      || nc.line_array.size() != sh.line_ends.size()
      || nc.generator_array.size() != sh.gen_bus.size()
      || nc.demand_array.size() != sh.demand_bus.size())
  {
    return refuse("other element counts");
  }
  for (std::size_t i = 0; i < nc.bus_array.size(); ++i) {
    const auto& b = nc.bus_array[i];
    if (b.uid != sh.bus_uid[i]
        || std::complex<double> {sim_or(b.g_shunt, 0.0), sim_or(b.b_shunt, 0.0)}
                / sb
            != sh.bus_shunt[i])
    {
      return refuse(std::format("bus '{}': other uid or shunt", b.name));
    }
  }
  const auto bus_of = [&](Uid uid)
  {
    const auto it = m_bus_index_.find(uid);
    return it == m_bus_index_.end() ? -1 : it->second;
  };
  for (std::size_t k = 0; k < nc.line_array.size(); ++k) {
    const auto& l = nc.line_array[k];
    if (l.uid != m_line_uids_[k]
        || std::pair {l.bus_a, l.bus_b} != sh.line_ends[k])
    {
      return refuse(std::format("line '{}': other uid or ends", l.name));
    }
    const auto pi = acpf::branch_blocks(
        acpf_branch(l, bus_of(l.bus_a), bus_of(l.bus_b)),
        sh.zero_mode.value_or(acpf::ZeroImpedanceMode::floor));
    if (!same_blocks(pi, sh.line_pi[k])) {
      return refuse(std::format("line '{}': other parameters", l.name));
    }
  }
  for (std::size_t g = 0; g < nc.generator_array.size(); ++g) {
    const auto& gen = nc.generator_array[g];
    if (gen.uid != m_gen_uids_[g] || gen.bus != sh.gen_bus[g]) {
      return refuse(std::format("generator '{}': other uid or bus", gen.name));
    }
  }
  for (std::size_t i = 0; i < nc.demand_array.size(); ++i) {
    const auto& d = nc.demand_array[i];
    if (d.uid != m_demand_uids_[i] || d.bus != sh.demand_bus[i]) {
      return refuse(std::format("demand '{}': other uid or bus", d.name));
    }
    const std::complex<double> s0 {d.p / sb, d.q / sb};
    if ((std::abs(s0) > 0.0) != (sh.demand_device[i] != nullptr)) {
      return refuse(
          std::format("demand '{}': its load appears or goes", d.name));
    }
    if (const auto& fixed = sh.demand_fixed_p[i]; fixed && *fixed != d.p) {
      return refuse(std::format(
          "demand '{}': a CIM5 sized from P (no mbase) at another P", d.name));
    }
  }

  // into the scratch point: a refusal below leaves m_lf_ as it was
  if (auto r = m_lf_ws_.solve(nc, lf_opts, m_lf_next_); !r) {
    return std::unexpected(std::move(r.error()));
  }
  const auto* lf = &m_lf_next_;
  if (!std::ranges::is_permutation(lf->slacks, sh.slacks)) {
    return refuse("other slack buses");
  }
  for (std::size_t g = 0; g < sh.gen_device.size(); ++g) {
    const bool zero = std::abs(lf->s_gen[g]) == 0.0;
    if (sh.gen_inj_zero[g] != 0 && !zero) {
      return refuse(std::format("generator '{}': its fixed injection appears",
                                nc.generator_array[g].name));
    }
    if (sh.gen_sign[g] < 0.0 && zero) {
      return refuse(std::format("generator '{}': its fixed injection goes",
                                nc.generator_array[g].name));
    }
  }
  // a device that cannot take its new power (an SVC with P != 0) refuses
  // before anything changes: check them all on a dry pass first
  for (std::size_t g = 0; g < sh.gen_device.size(); ++g) {
    if (const auto* dev = sh.gen_device[g]; dev != nullptr
        && !dev->accepts_operating_power(sh.gen_sign[g] * lf->s_gen[g]))
    {
      return refuse(std::format("generator '{}': its model takes no such power",
                                nc.generator_array[g].name));
    }
  }

  // the point: nothing below refuses
  m_problem_.restore_switch_state(m_switch0_);
  m_network_->restore_event_state(m_net0_);
  m_topology_->restore(m_topo0_);
  for (std::size_t g = 0; g < sh.gen_device.size(); ++g) {
    if (auto* dev = sh.gen_device[g]; dev != nullptr) {
      dev->set_operating_power(sh.gen_sign[g] * lf->s_gen[g]);
    }
  }
  for (std::size_t i = 0; i < sh.demand_device.size(); ++i) {
    if (auto* dev = sh.demand_device[i]; dev != nullptr) {
      const auto& d = nc.demand_array[i];
      dev->set_operating_power(std::complex<double> {d.p, d.q} / sb);
    }
  }
  for (std::size_t k = 0; k < nc.line_array.size(); ++k) {
    const bool on = line_energised(nc.line_array[k], sh.zero_mode);
    m_network_->set_branch_active(static_cast<int>(k), on);
    m_net0_.active[k] = on ? 1 : 0;  // the pristine state of this point
  }
  m_warnings_.resize(m_case_warnings_);
  append_load_flow_warnings(*lf, lf_opts, sb, m_warnings_);
  std::swap(m_lf_, m_lf_next_);
  std::ranges::copy(m_lf_.v, m_ctx_->v0.begin());
  m_network_->set_infinite_voltages(m_ctx_->v0);
  m_extra_events_.clear();
  if (auto r = initial_point(); !r) {
    return std::unexpected(r.error());
  }
  return true;
}

void Simulation::set_extra_events(std::vector<Event> events)
{
  m_extra_events_ = std::move(events);
}

std::pair<VarIdx, VarIdx> Simulation::bus_vars(int b) const
{
  const auto& bv = m_ctx_->bus[static_cast<std::size_t>(b)];
  return {bv.vr, bv.vi};
}

std::expected<std::vector<DaeDevice*>, std::string>
Simulation::reference_devices(const Event& ev) const
{
  if (!ev.generator || !ev.ref || !ev.value || !std::isfinite(*ev.value)) {
    return std::unexpected(
        std::format("event '{}': a reference_change needs 'generator', "
                    "'ref' and a finite 'value'",
                    ev.name));
  }
  const auto mode = ev.mode.value_or("absolute");
  if (mode != "absolute" && mode != "delta") {
    return std::unexpected(std::format(
        "event '{}': mode '{}' is not absolute | delta", ev.name, mode));
  }
  std::vector<DaeDevice*> out;
  for (const auto& [uid, d] : m_controllers_) {
    if (uid == static_cast<Uid>(*ev.generator) && d->reference(*ev.ref)) {
      out.push_back(d);
    }
  }
  if (out.empty()) {
    return std::unexpected(
        std::format("event '{}': generator {} has no controller with the "
                    "reference '{}'",
                    ev.name,
                    *ev.generator,
                    *ev.ref));
  }
  return out;
}

std::expected<void, std::string> Simulation::apply_event(const Event& ev)
{
  const auto type = sim_lower(ev.type);
  const auto bus = [&] -> std::expected<int, std::string>
  {
    if (!ev.bus) {
      return std::unexpected(std::format("event '{}': needs 'bus'", ev.name));
    }
    const int b = sim_index_of(m_bus_uids_, static_cast<Uid>(*ev.bus));
    if (b < 0) {
      return std::unexpected(
          std::format("event '{}': unknown bus {}", ev.name, *ev.bus));
    }
    return b;
  };
  const auto line = [&] -> std::expected<int, std::string>
  {
    if (!ev.line) {
      return std::unexpected(std::format("event '{}': needs 'line'", ev.name));
    }
    const int k = sim_index_of(m_line_uids_, static_cast<Uid>(*ev.line));
    if (k < 0) {
      return std::unexpected(
          std::format("event '{}': unknown line {}", ev.name, *ev.line));
    }
    return k;
  };
  const auto admittance = [&]
  {
    if (ev.g || ev.b) {
      return std::complex<double> {ev.g.value_or(0.0), ev.b.value_or(0.0)};
    }
    if (ev.r || ev.x) {
      return 1.0
          / std::complex<double> {ev.r.value_or(0.0), ev.x.value_or(0.0)};
    }
    return std::complex<double> {1e6, 0.0};  // bolted
  };
  if (type == "bus_fault" || type == "load_step") {
    auto b = bus();
    if (!b) {
      return std::unexpected(b.error());
    }
    // separate shunts: clearing a fault must not undo a load step
    if (type == "bus_fault") {
      m_network_->add_fault(*b, admittance());
    } else {
      m_network_->add_load_step(*b, admittance());
    }
    return {};
  }
  if (type == "clear_fault") {
    auto b = bus();
    if (!b) {
      return std::unexpected(b.error());
    }
    m_network_->clear_fault(*b);
    return {};
  }
  if (type == "reference_change") {
    auto devs = reference_devices(ev);
    if (!devs) {
      return std::unexpected(devs.error());
    }
    const bool delta = ev.mode.value_or("absolute") == "delta";
    for (auto* d : *devs) {
      const auto ref = ev.ref.value_or("");
      const double v = ev.value.value_or(0.0)
          + (delta ? d->reference(ref).value_or(0.0) : 0.0);
      if (auto r = d->set_reference(ref, v); !r) {
        return std::unexpected(
            std::format("event '{}': {}", ev.name, r.error()));
      }
    }
    return {};
  }
  if (type == "line_trip" || type == "line_close") {
    auto k = line();
    if (!k) {
      return std::unexpected(k.error());
    }
    m_topology_->post(SwitchAction {
        .kind = type == "line_close" ? SwitchAction::Kind::close_branch
                                     : SwitchAction::Kind::open_branch,
        .target = *k,
        .source = ev.name,
    });
    return {};
  }
  if (type == "generator_trip" || type == "generation_reduce") {
    if (!ev.generator) {
      return std::unexpected(
          std::format("event '{}': needs 'generator'", ev.name));
    }
    const int g = sim_index_of(m_gen_uids_, static_cast<Uid>(*ev.generator));
    if (g < 0) {
      return std::unexpected(std::format(
          "event '{}': unknown generator {}", ev.name, *ev.generator));
    }
    m_topology_->post(SwitchAction {
        .kind = type == "generator_trip"
            ? SwitchAction::Kind::trip_generator
            : SwitchAction::Kind::reduce_generation,
        .target = g,
        .fraction = ev.fraction.value_or(1.0),
        .source = ev.name,
    });
    return {};
  }
  if (type == "load_shed" || type == "load_reconnect") {
    if (!ev.demand) {
      return std::unexpected(
          std::format("event '{}': needs 'demand'", ev.name));
    }
    const int d = sim_index_of(m_demand_uids_, static_cast<Uid>(*ev.demand));
    if (d < 0) {
      return std::unexpected(
          std::format("event '{}': unknown demand {}", ev.name, *ev.demand));
    }
    m_topology_->post(SwitchAction {
        .kind = type == "load_shed" ? SwitchAction::Kind::shed_load
                                    : SwitchAction::Kind::reconnect_load,
        .target = d,
        .fraction = ev.fraction.value_or(1.0),
        .source = ev.name,
    });
    return {};
  }
  return std::unexpected(
      std::format("event '{}': unknown type '{}'", ev.name, ev.type));
}

void validate(const DaeOptions& dae, const SimulationOptions& sim)
{
  const auto bad = [](const char* field)
  { throw std::invalid_argument(std::string {field} + " must be > 0"); };
  if (!(dae.rtol > 0.0)) {
    bad("DaeOptions.rtol");
  }
  if (!(dae.atol > 0.0)) {
    bad("DaeOptions.atol");
  }
  if (!(dae.h_min > 0.0)) {
    bad("DaeOptions.h_min");
  }
  if (!(dae.h_max > 0.0)) {
    bad("DaeOptions.h_max");
  }
  if (dae.h_min > dae.h_max) {
    throw std::invalid_argument("DaeOptions.h_min must be <= h_max");
  }
  if (!(dae.h_init > 0.0)) {
    bad("DaeOptions.h_init");
  }
  if (!(dae.h_fixed > 0.0)) {
    bad("DaeOptions.h_fixed");
  }
  if (!(dae.newton_tol > 0.0)) {
    bad("DaeOptions.newton_tol");
  }
  if (!(dae.trap_newton_tol > 0.0)) {
    bad("DaeOptions.trap_newton_tol");
  }
  if (!(dae.cheb_newton_tol > 0.0)) {
    bad("DaeOptions.cheb_newton_tol");
  }
  if (!(dae.cheb_window > 0.0)) {
    bad("DaeOptions.cheb_window");
  }
  if (!(dae.cheb_window_max > 0.0)) {
    bad("DaeOptions.cheb_window_max");
  }
  if (!(dae.cheb_be_step > 0.0)) {
    bad("DaeOptions.cheb_be_step");
  }
  if (!(dae.cheb_h_freeze >= 1.0)) {
    throw std::invalid_argument("DaeOptions.cheb_h_freeze must be >= 1");
  }
  if (!(dae.reinit.tol > 0.0)) {
    bad("ReinitOptions.tol");
  }
  if (!(dae.reinit.step_tol > 0.0)) {
    bad("ReinitOptions.step_tol");
  }
  if (!(sim.output_dt > 0.0)) {
    bad("SimulationOptions.output_dt");
  }
  if (!(sim.t_end > 0.0)) {
    bad("SimulationOptions.t_end");
  }
}

std::expected<RunReport, std::string> Simulation::run(
    const SimulationOptions& opts, Trajectory& out)
{
  try {
    validate(opts.dae, opts);
  } catch (const std::invalid_argument& e) {
    return std::unexpected(std::string {"invalid options: "} + e.what());
  }
  if (!m_ready_) {
    return std::unexpected(
        std::string {"Simulation::run: reset() before running again"});
  }
  m_ready_ = false;
  // TGOV5's fuel delay is a Padé 2/2: its phase is good up to about
  // ω·TD = 3, i.e. for slow fuel dynamics, not for a delay that is a
  // sizeable part of the window
  for (const auto& [name, td] : m_pade_delays_) {
    if (td > opts.t_end / 5.0) {
      spdlog::warn(
          "TGOV5 '{}': fuel delay TD = {} s is more than 1/5 of the "
          "simulated {} s; it is a Padé 2/2 approximation (accurate up to "
          "ω·TD ≈ 3)",
          name,
          td,
          opts.t_end);
    }
  }
  // the case's events and the extra ones (a contingency), by time
  std::vector<Event> events(m_events_);
  events.insert(events.end(), m_extra_events_.begin(), m_extra_events_.end());
  std::ranges::stable_sort(events, {}, &Event::time);
  const auto t_start = std::chrono::steady_clock::now();
  RunReport rep;
  rep.root_hits.assign(static_cast<std::size_t>(m_problem_.num_roots()), 0);
  rep.root_duplicates.assign(rep.root_hits.size(), 0);
  // time of each root's last hit (duplicate detection)
  std::vector<double> last_hit(rep.root_hits.size(),
                               -std::numeric_limits<double>::infinity());
  // a device that crosses at every step (a runaway limiter) would spin
  // the event loop for the whole simulated time: a global budget of root
  // handlings ends the run with an error instead (the per-instant cascade
  // cap in restart() only covers one instant)
  const auto root_budget = static_cast<std::size_t>(
      std::max(10000.0, 1000.0 * opts.t_end));
  std::size_t roots_total = 0;
  // empty return: ok; otherwise the error that ends the run
  const auto count_hit = [&](RootIdx k, double t) -> std::string
  {
    if (++roots_total > root_budget) {
      return std::format(
          "root budget exceeded at t = {}: {} crossings of {} budget "
          "(max(10000, 1000 * t_end)): a device that crosses at every step; "
          "check its model",
          t,
          roots_total,
          root_budget);
    }
    const auto i = k.pos();
    ++rep.root_hits[i];
    if (t - last_hit[i] < k_root_duplicate_window) {
      ++rep.root_duplicates[i];
      const auto [dev, local] = m_problem_.root_owner(k);
      spdlog::debug(
          "duplicate crossing: {} root {} at t = {:.12f} s ({:.3e} s "
          "after the previous)",
          dev != nullptr ? dev->name() : std::string_view {"?"},
          local,
          t,
          t - last_hit[i]);
    }
    last_hit[i] = t;
    return {};
  };
  auto solver = make_dae_solver(opts.solver);
  if (!solver) {
    return std::unexpected(std::format("unknown solver '{}'", opts.solver));
  }
  // devices that bound the step (delay(x, T)): every solver's step limit
  DaeOptions dae = opts.dae;
  dae.symbolic_cache = &m_symbolic_cache_;
  if (const double hd = m_problem_.max_step(); std::isfinite(hd)) {
    dae.h_max = std::min(dae.h_max, hd);
    dae.h_fixed = std::min(dae.h_fixed, hd);
    dae.cheb_window_max = std::min(dae.cheb_window_max, hd);
    dae.cheb_be_step = std::min(dae.cheb_be_step, hd);
  }
  if (auto r = solver->setup(m_problem_, dae); !r) {
    return std::unexpected(r.error());
  }
  DaeLinearSolver reinit_lu;
  if (auto r = reinit_lu.setup(
          m_problem_.pattern(), opts.dae.linear_solver, &m_symbolic_cache_);
      !r)
  {
    return std::unexpected(r.error());
  }
  AlgebraicProjector projector;
  if (opts.record_trajectory && opts.consistent_output) {
    if (auto r = projector.setup(
            m_problem_, opts.dae.linear_solver, 1e-10, &m_symbolic_cache_);
        !r)
    {
      return std::unexpected(r.error());
    }
  }
  std::string output_error;
  const auto n = static_cast<std::size_t>(m_problem_.size());
  std::vector<double> z(m_z0_);
  std::vector<double> zdot(n);

  out = {};
  for (const auto& v : m_problem_.vars()) {
    out.names.push_back(v.name);
  }
  const double dt = opts.output_dt;
  long next_out = 0;
  const auto out_time = [&](long k) { return static_cast<double>(k) * dt; };
  const double eps = 1e-9 * std::max(1.0, opts.t_end);
  std::vector<double> zs(n);
  // accepted-step hook (DaeDevice::on_step_accepted): z' only when observed
  const bool hooks = m_problem_.observes_steps();
  std::vector<double> zh(hooks ? n : 0);
  std::vector<double> zhdot(hooks ? n : 0);
  std::vector<double> nodes;
  // the limit invariant: the devices with limits, checked per step
  std::vector<std::size_t> limited;
  const auto devices = m_problem_.devices();
  for (std::size_t d = 0; d < devices.size(); ++d) {
    if (devices[d]->has_limits()) {
      limited.push_back(d);
    }
  }
  std::vector<long> limit_count(limited.size(), 0);
  std::vector<double> limit_max(limited.size(), 0.0);
  const double limit_tol = opts.dae.rtol;
  const auto check_limits = [&](std::span<const double> zt)
  {
    for (std::size_t j = 0; j < limited.size(); ++j) {
      const double o = devices[limited[j]]->limit_overshoot(zt);
      if (o > limit_tol) {
        ++limit_count[j];
        limit_max[j] = std::max(limit_max[j], o);
      }
    }
  };
  const auto hook_at = [&](double th, std::span<const double> zt)
  {
    m_problem_.derivatives(th, zt, zhdot);
    m_problem_.step_accepted(th, zt, zhdot);
  };
  const StepObserver observer =
      [&](double /*t_old*/, double t_new, const DaeSolverBackend& s)
  {
    if (hooks) {
      s.step_nodes(t_new, nodes);
      for (const double tn : nodes) {
        if (tn == t_new) {
          hook_at(tn, s.state());
        } else {
          s.interpolate(tn, zh);
          hook_at(tn, zh);
        }
      }
    }
    if (opts.on_step) {
      opts.on_step(t_new, s.state());
    }
    check_limits(s.state());
    while (opts.record_trajectory && out_time(next_out) <= t_new + eps
           && out_time(next_out) <= opts.t_end + eps)
    {
      const double tq = std::min(out_time(next_out), t_new);
      s.interpolate(tq, zs);
      if (opts.consistent_output && output_error.empty()) {
        if (auto r = projector.project(tq, zs); !r) {
          output_error = r.error();
        }
      }
      if (opts.check_output_residual) {
        rep.output_residual = std::max(rep.output_residual,
                                       algebraic_residual(m_problem_, tq, zs));
      }
      out.t.push_back(out_time(next_out));
      out.z.push_back(zs);
      ++next_out;
    }
    if (opts.on_progress) {
      opts.on_progress(t_new);
    }
  };

  // posted switching actions (scheduled events, protections): applied
  // before the consistent restart; a change of rows refreshes the output
  // projector's factorization
  const auto apply_switching =
      [&](double t, std::vector<double>& zz) -> std::expected<void, std::string>
  {
    if (!m_topology_->has_pending()) {
      return {};
    }
    auto r = m_topology_->apply(t, zz);
    if (!r) {
      return std::unexpected(r.error());
    }
    if (*r) {
      projector.invalidate();
    }
    return {};
  };
  const auto restart = [&](double t) -> std::expected<void, std::string>
  {
    // the events / root handlings / switching just applied to z: a device
    // that wrote NaN/Inf must fail here, with the cause, not inside the
    // re-initialisation Newton (a confusing "step below h_min")
    if (!std::ranges::all_of(
            z, [](double v) { return std::isfinite(v); }))
    {
      return std::unexpected(std::format(
          "t = {}: non-finite state after applying the events: a device "
          "wrote NaN or Inf",
          t));
    }
    // a protection may operate inside the re-initialisation (a measure
    // that jumped across its threshold, zero delay): apply and repeat
    constexpr int k_max_cascade = 100;
    for (int round = 0;; ++round) {
      auto r = reinit_algebraic(
          m_problem_, t, z, zdot, reinit_lu, &rep.reinit, opts.dae.reinit);
      if (!r) {
        return std::unexpected(r.error());
      }
      ++rep.reinits;
      if (!m_topology_->has_pending()) {
        break;
      }
      if (round >= k_max_cascade) {
        return std::unexpected(
            std::format("t = {}: more than {} switching rounds at one instant",
                        t,
                        k_max_cascade));
      }
      if (auto a = apply_switching(t, z); !a) {
        return std::unexpected(a.error());
      }
    }
    solver->reinit(t, z, zdot);
    return {};
  };
  if (auto r = restart(0.0); !r) {
    return std::unexpected(r.error());
  }
  if (hooks) {
    hook_at(0.0, z);
  }
  if (opts.on_step) {
    opts.on_step(0.0, z);
  }
  if (opts.record_trajectory) {
    out.t.push_back(0.0);
    out.z.push_back(z);
  }
  next_out = 1;
  solver->set_stop_flag(opts.stop);
  const auto stopped = [&] { return opts.stop != nullptr && *opts.stop; };

  std::size_t ev = 0;
  double t = 0.0;
  while (t < opts.t_end - eps && !stopped()) {
    const double t_stop =
        (ev < events.size() && events[ev].time < opts.t_end - eps)
        ? std::max(events[ev].time, t)
        : opts.t_end;
    while (t < t_stop - eps) {
      auto r = solver->advance(t_stop, observer);
      if (!r) {
        return std::unexpected(r.error());
      }
      if (!output_error.empty()) {
        return std::unexpected(output_error);
      }
      t = r->t;
      if (!r->root && stopped()) {
        rep.stopped_early = true;
        break;
      }
      if (r->root) {
        const auto zm = solver->state_mut();
        (void)m_problem_.on_root(r->root_index.value(), t, zm);
        if (auto e = count_hit(r->root_index.value(), t); !e.empty()) {
          return std::unexpected(e);
        }
        if (opts.simultaneous_roots) {
          for (const RootIdx k : r->also_roots) {
            (void)m_problem_.on_root(k, t, zm);
            if (auto e = count_hit(k, t); !e.empty()) {
              return std::unexpected(e);
            }
          }
        }
        z.assign(zm.begin(), zm.end());
        ++rep.mode_events;
        if (auto rr = apply_switching(t, z); !rr) {
          return std::unexpected(rr.error());
        }
        if (auto rr = restart(t); !rr) {
          return std::unexpected(rr.error());
        }
        if (hooks) {  // the post-switch point at the same t* (all roots)
          hook_at(t, z);
        }
      }
    }
    if (rep.stopped_early) {
      break;
    }
    t = t_stop;
    if (ev < events.size() && t_stop < opts.t_end - eps) {
      // every event at this instant, then one consistent restart
      const auto st = solver->state();
      z.assign(st.begin(), st.end());
      while (ev < events.size() && events[ev].time <= t_stop + eps) {
        if (auto r = apply_event(events[ev]); !r) {
          return std::unexpected(r.error());
        }
        ++rep.scheduled_events;
        ++ev;
      }
      if (auto r = apply_switching(t, z); !r) {
        return std::unexpected(r.error());
      }
      if (auto r = restart(t); !r) {
        return std::unexpected(r.error());
      }
      if (hooks) {
        hook_at(t, z);
      }
    }
  }
  rep.stats = solver->stats();
  for (std::size_t j = 0; j < limited.size(); ++j) {
    if (limit_count[j] > 0) {
      const auto& dev = *devices[limited[j]];
      rep.limit_violations.push_back({
          .device = std::string {dev.name()},
          .model = std::string {dev.model()},
          .count = limit_count[j],
          .max_overshoot = limit_max[j],
      });
    }
  }
  rep.stopped_early = rep.stopped_early || (stopped() && t < opts.t_end - eps);
  solver->set_stop_flag(nullptr);
  rep.output = projector.stats();
  rep.wall_seconds =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - t_start)
          .count();
  rep.linear_backend =
      std::string {sparse_lu::backend_name(reinit_lu.backend())};
  return rep;
}

}  // namespace gtopt::stab
