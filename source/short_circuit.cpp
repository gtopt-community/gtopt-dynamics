// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      short_circuit.cpp
 * @brief     IEC 60909-0:2016 short-circuit currents and SCR / WSCR / CSCR
 * @date      2026-12-08
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * Formulas: IEC 60909-0:2016 (equation numbers in the comments) and the
 * worked examples of IEC TR 60909-4:2021; where the standard leaves a
 * choice, the one of pandapower 3.5 (BSD-3, `pandapower/shortcircuit`),
 * so both tools can be compared on the same network
 * (docs/short-circuit.md, tools/sc_validate/).
 */

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <complex>
#include <format>
#include <limits>
#include <numbers>
#include <numeric>
#include <optional>
#include <set>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include <gtopt/ac_power_flow.hpp>
#include <gtopt/sparse_lu.hpp>
#include <gtopt_stability/network_util.hpp>
#include <gtopt_stability/out_of_service.hpp>
#include <gtopt_stability/short_circuit.hpp>

namespace gtopt::stab
{

namespace
{

using Cx = std::complex<double>;
constexpr double k_inf = std::numeric_limits<double>::infinity();
constexpr double k_sqrt3 = std::numbers::sqrt3;

/// One complex entry of a sequence admittance matrix (node indices).
struct Stamp
{
  int i {0};
  int j {0};
  Cx y {};
  bool shunt {false};  ///< a path to earth (not a branch's own diagonal)
};

/// A sequence admittance matrix, factored as the real 2n system
/// [G −B; B G] with gtopt's sparse LU.
class ComplexLu
{
public:
  [[nodiscard]] std::expected<void, std::string> factor(
      int n, const std::vector<Stamp>& stamps)
  {
    m_n_ = n;
    // The gtopt-lu pivots on the diagonal (static order).  Each node's
    // equation is turned by the phase of its self-admittance (a unit
    // complex row scaling, the solution is unchanged): the diagonal of
    // the real form is then |Y_ii| in both halves, and a network with
    // similar R/X everywhere is a nearly real, diagonally dominant
    // Laplacian, whatever its R/X (a lossless one has G = 0).
    m_turn_.assign(static_cast<std::size_t>(n), Cx {1.0, 0.0});
    {
      std::vector<Cx> diag(static_cast<std::size_t>(n));
      for (const auto& s : stamps) {
        if (s.i == s.j) {
          diag[static_cast<std::size_t>(s.i)] += s.y;
        }
      }
      for (std::size_t i = 0; i < diag.size(); ++i) {
        if (const double a = std::abs(diag[i]); a > 0.0) {
          m_turn_[i] = std::conj(diag[i]) / a;
        }
      }
    }
    // The gtopt-lu keeps the caller's order: number the nodes by
    // minimum degree and keep each node's real and imaginary unknowns
    // (and equations) adjacent, 2·p and 2·p + 1.
    m_pos_ = min_degree_positions(n, stamps);
    const auto re = [this](int i)
    { return 2 * m_pos_[static_cast<std::size_t>(i)]; };
    sparse_lu::RawPatternBuilder pb(2 * n);
    for (const auto& s : stamps) {
      pb.add(re(s.i), re(s.j));
      pb.add(re(s.i) + 1, re(s.j) + 1);
      pb.add(re(s.i), re(s.j) + 1);
      pb.add(re(s.i) + 1, re(s.j));
    }
    IndexVector<Index> slot;
    auto pattern = pb.finish(slot);
    if (pattern.col_ptr.empty()) {
      return std::unexpected(std::string {"invalid admittance pattern"});
    }
    std::vector<double> values(static_cast<std::size_t>(pattern.nnz()), 0.0);
    for (std::size_t k = 0; k < stamps.size(); ++k) {
      const auto& s = stamps[k];
      const Cx y = m_turn_[static_cast<std::size_t>(s.i)] * s.y;
      const auto base = static_cast<Index>(4 * k);
      values[static_cast<std::size_t>(slot[base])] += y.real();
      values[static_cast<std::size_t>(slot[base + 1])] += y.real();
      values[static_cast<std::size_t>(slot[base + 2])] -= y.imag();
      values[static_cast<std::size_t>(slot[base + 3])] += y.imag();
    }
    auto sym =
        sparse_lu::analyze(sparse_lu::Backend::builtin, std::move(pattern));
    if (!sym) {
      return std::unexpected(
          std::format("admittance LU analyze: {}", sym.error().message));
    }
    m_num_.emplace(*sym);
    if (auto f = m_num_->factor(values); !f) {
      return std::unexpected(
          std::format("admittance LU factor: {}", f.error().message));
    }
    return {};
  }

  /// Column @p j of Z = Y⁻¹.
  [[nodiscard]] std::vector<Cx> column(int j) const
  {
    const auto n = static_cast<std::size_t>(m_n_);
    std::vector<double> rhs(2 * n, 0.0);
    // a unit current into node j, turned like node j's equation
    const Cx t = m_turn_[static_cast<std::size_t>(j)];
    const auto pj =
        2 * static_cast<std::size_t>(m_pos_[static_cast<std::size_t>(j)]);
    rhs[pj] = t.real();
    rhs[pj + 1] = t.imag();
    std::vector<Cx> out(n);
    if (!m_num_ || !m_num_->solve(rhs)) {
      return out;
    }
    for (std::size_t i = 0; i < n; ++i) {
      const auto pi = 2 * static_cast<std::size_t>(m_pos_[i]);
      out[i] = Cx {rhs[pi], rhs[pi + 1]};
    }
    return out;
  }

private:
  /// Minimum-degree elimination positions of the nodes (Tinney scheme
  /// 2 on the admittance graph): position[node].
  [[nodiscard]] static std::vector<int> min_degree_positions(
      int n, const std::vector<Stamp>& stamps)
  {
    const auto un = static_cast<std::size_t>(n);
    std::vector<std::set<int>> g(un);
    for (const auto& s : stamps) {
      if (s.i != s.j) {
        g[static_cast<std::size_t>(s.i)].insert(s.j);
        g[static_cast<std::size_t>(s.j)].insert(s.i);
      }
    }
    std::set<std::pair<std::size_t, int>> by_deg;
    for (std::size_t i = 0; i < un; ++i) {
      by_deg.emplace(g[i].size(), static_cast<int>(i));
    }
    std::vector<int> pos(un, 0);
    int next = 0;
    while (!by_deg.empty()) {
      const int v = by_deg.begin()->second;
      by_deg.erase(by_deg.begin());
      const auto uv = static_cast<std::size_t>(v);
      pos[uv] = next++;
      const std::vector<int> nb(g[uv].begin(), g[uv].end());
      for (const int a : nb) {
        const auto ua = static_cast<std::size_t>(a);
        by_deg.erase({g[ua].size(), a});
        g[ua].erase(v);
        for (const int b : nb) {
          if (b != a) {
            g[ua].insert(b);
          }
        }
        by_deg.emplace(g[ua].size(), a);
      }
      g[uv].clear();
    }
    return pos;
  }

  int m_n_ {0};
  std::vector<int> m_pos_ {};
  std::vector<Cx> m_turn_ {};
  mutable std::optional<sparse_lu::Numeric> m_num_ {};
};

/// Vector group of a two-winding transformer: winding kind per side.
enum class Winding : std::uint8_t
{
  yn,  ///< earthed star
  y,  ///< isolated star
  d,  ///< delta
  zn,  ///< earthed zig-zag
  z,  ///< isolated zig-zag
};

[[nodiscard]] std::optional<std::pair<Winding, Winding>> parse_vector_group(
    std::string_view g)
{
  // upper-case side a, lower-case side b, clock numbers ignored
  const auto take = [&](bool upper) -> std::optional<Winding>
  {
    while (!g.empty() && std::isdigit(static_cast<unsigned char>(g.front()))) {
      g.remove_prefix(1);
    }
    if (g.empty()) {
      return std::nullopt;
    }
    const char c = g.front();
    const bool is_upper = std::isupper(static_cast<unsigned char>(c)) != 0;
    if (is_upper != upper) {
      return std::nullopt;
    }
    const char lc =
        static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    g.remove_prefix(1);
    const bool n = !g.empty() && (g.front() == 'n' || g.front() == 'N');
    if (n) {
      g.remove_prefix(1);
    }
    switch (lc) {
      case 'y':
        return n ? Winding::yn : Winding::y;
      case 'z':
        return n ? Winding::zn : Winding::z;
      case 'd':
        return n ? std::nullopt : std::optional<Winding> {Winding::d};
      default:
        return std::nullopt;
    }
  };
  const auto a = take(true);
  const auto b = take(false);
  while (!g.empty() && std::isdigit(static_cast<unsigned char>(g.front())) != 0)
  {
    g.remove_prefix(1);
  }
  if (!a || !b || !g.empty()) {
    return std::nullopt;
  }
  return std::pair {*a, *b};
}

[[nodiscard]] bool earthed(Winding w) noexcept
{
  return w == Winding::yn || w == Winding::zn;
}

/// μ of I_b (IEC 60909-0:2016 eq. 70), interpolated in t_min.
[[nodiscard]] double mu_factor(double ratio, double tmin) noexcept
{
  if (ratio <= 2.0) {
    return 1.0;
  }
  const auto mu_at = [ratio](int k)
  {
    switch (k) {
      case 0:
        return 0.84 + (0.26 * std::exp(-0.26 * ratio));
      case 1:
        return 0.71 + (0.51 * std::exp(-0.30 * ratio));
      case 2:
        return 0.62 + (0.72 * std::exp(-0.32 * ratio));
      default:
        return 0.56 + (0.94 * std::exp(-0.38 * ratio));
    }
  };
  constexpr std::array<double, 4> t {0.02, 0.05, 0.10, 0.25};
  double mu = 0.0;
  if (tmin <= t[0]) {
    mu = mu_at(0);
  } else if (tmin >= t[3]) {
    mu = mu_at(3);
  } else {
    for (int k = 0; k < 3; ++k) {
      const auto ku = static_cast<std::size_t>(k);
      if (tmin <= t[ku + 1]) {
        const double w = (tmin - t[ku]) / (t[ku + 1] - t[ku]);
        mu = ((1.0 - w) * mu_at(k)) + (w * mu_at(k + 1));
        break;
      }
    }
  }
  return std::min(mu, 1.0);
}

/// q of an asynchronous motor (IEC 60909-0:2016 eq. 73), m = P_rM/p [MW].
[[nodiscard]] double q_factor(double m_mw, double tmin) noexcept
{
  const double lm = std::log(std::max(m_mw, 1e-9));
  const auto q_at = [lm](int k)
  {
    switch (k) {
      case 0:
        return 1.03 + (0.12 * lm);
      case 1:
        return 0.79 + (0.12 * lm);
      case 2:
        return 0.57 + (0.12 * lm);
      default:
        return 0.26 + (0.10 * lm);
    }
  };
  constexpr std::array<double, 4> t {0.02, 0.05, 0.10, 0.25};
  double q = 0.0;
  if (tmin <= t[0]) {
    q = q_at(0);
  } else if (tmin >= t[3]) {
    q = q_at(3);
  } else {
    for (int k = 0; k < 3; ++k) {
      const auto ku = static_cast<std::size_t>(k);
      if (tmin <= t[ku + 1]) {
        const double w = (tmin - t[ku]) / (t[ku + 1] - t[ku]);
        q = ((1.0 - w) * q_at(k)) + (w * q_at(k + 1));
        break;
      }
    }
  }
  return std::clamp(q, 0.0, 1.0);
}

[[nodiscard]] double kappa_of(double rx) noexcept
{
  return 1.02 + (0.98 * std::exp(-3.0 * rx));  // eq. (55)
}

/// m of I_th (IEC 60909-0:2016 eq. 102), f the network frequency:
/// (e^{2x} − 1)/x with x = 2·f·Tk·ln(κ − 1).  κ → 2 (R/X → 0) is x → 0,
/// where the d.c. component does not decay and m → 2.
[[nodiscard]] double m_factor(double kappa, double f, double tk) noexcept
{
  if (kappa <= 1.0 || tk <= 0.0) {
    return 0.0;
  }
  const double x = 2.0 * f * tk * std::log(kappa - 1.0);
  return x == 0.0 ? 2.0 : std::expm1(2.0 * x) / x;
}

struct UnionFind
{
  std::vector<int> p;
  explicit UnionFind(std::size_t n)
      : p(n)
  {
    std::ranges::iota(p, 0);
  }
  int find(int x)
  {
    while (p[static_cast<std::size_t>(x)] != x) {
      auto& px = p[static_cast<std::size_t>(x)];
      px = p[static_cast<std::size_t>(px)];
      x = px;
    }
    return x;
  }
  void unite(int a, int b) { p[static_cast<std::size_t>(find(a))] = find(b); }
};

enum class MachineKind : std::uint8_t
{
  synchronous,
  network_feeder,
  asynchronous,
  full_converter,
  doubly_fed,
};

/// A resolved branch (series element between two nodes).
struct Branch
{
  int line {-1};  ///< StabLine index
  int a {0};  ///< node of bus_a
  int b {0};
  double tap {1.0};  ///< off-nominal ratio at a
  Cx z1 {};  ///< positive / negative sequence series impedance [p.u.]
  bool transformer {false};
  double kt {1.0};  ///< K_T (1 for PSU / no data)
  double ks {1.0};  ///< K_S of a power-station unit transformer
  int psu {-1};  ///< machine index of its power-station unit
  // zero sequence
  Cx z0 {};  ///< series (line) or winding (transformer)
  double b0 {0.0};  ///< line zero-sequence charging (total)
  Winding wa {Winding::yn};
  Winding wb {Winding::yn};
  Cx zn_a {};  ///< neutral earthing at a / b [p.u.]
  Cx zn_b {};
  int t3w {-1};  ///< three-winding transformer it is a star branch of
};

struct Machine
{
  MachineKind kind {MachineKind::synchronous};
  Uid uid {unknown_uid};
  Name name {};
  int node {0};
  int bus {0};  ///< bus index
  double sr_mva {0.0};
  double ur_kv {0.0};
  double un_kv {0.0};  ///< bus nominal
  double xdpp {0.0};
  double ra {0.0};
  double rgf {0.0};  ///< fictitious R of the peak (method C) [p.u. rating]
  double x2 {0.0};
  double x0 {0.0};
  double sin_phi {0.0};
  double pg {0.0};
  double kg {1.0};  ///< K_G (or K_S / K_SO inside a PSU's shunt)
  double kg_internal {1.0};  ///< K_G of a fault inside the PSU
  int psu_branch {-1};
  bool oltc {false};
  Cx zn {};  ///< neutral earthing [p.u. rating]
  bool earthed_star {false};
  // feeder
  double s_sc {0.0};
  double rx {0.1};
  std::optional<double> x0x {};
  double r0x0 {0.1};
  // motor
  double lrc {5.0};
  double p_rated {0.0};
  int pole_pairs {2};
  // converter
  double k {1.1};
  double kappa {1.7};
  double k_dv {2.0};
  int poi_bus {-1};
};

}  // namespace

struct ShortCircuitModel::Impl
{
  ScOptions opts {};
  const NetworkCase* nc {nullptr};
  const ShortCircuitData* data {nullptr};
  double sbase {100.0};
  double f_hz {50.0};
  int nb {0};
  int nn {0};
  std::vector<int> node_of_bus {};
  std::vector<double> un_kv {};  ///< per bus (0: unknown)
  std::vector<double> cmax {};  ///< per bus
  std::vector<double> cmin {};
  std::vector<Branch> branches {};
  std::vector<Machine> machines {};
  std::vector<std::string> warnings {};
  struct T3w
  {
    std::array<int, 3> br {-1, -1, -1};
    std::array<double, 3> kt {1.0, 1.0, 1.0};  ///< ab, ac, bc
  };
  std::vector<T3w> t3w {};
  std::unordered_map<Uid, int> bus_index {};

  // factored sequence systems of the plain model (no PSU-internal swap)
  ComplexLu y1 {}, y2 {}, y0 {}, y1c {};
  std::vector<char> live1 {}, live0 {};
  /// per node: its component of the positive-sequence branch graph is a
  /// tree, so every fault there is single-fed or multiple single-fed
  /// (IEC 60909-0 §9.1.1, §9.1.2.1: I_b = Σ μ·I''_k,i)
  std::vector<char> radial {};
  // per PSU machine: the systems of a fault at its generator bus
  struct PsuSystems
  {
    ComplexLu y1, y2, y0, y1c;
    std::vector<char> live1, live0;
  };
  mutable std::unordered_map<int, std::unique_ptr<PsuSystems>> psu_sys {};
  // limited injection: Z1 columns of the converter nodes
  mutable std::vector<std::vector<Cx>> z1_conv {};
  mutable bool z1_conv_ready {false};

  [[nodiscard]] double c_of(int bus) const
  {
    if (opts.nominal) {
      return opts.scr_c;
    }
    const auto b = static_cast<std::size_t>(bus);
    return opts.sc_case == ScCase::max ? cmax[b] : cmin[b];
  }
  [[nodiscard]] bool max_case() const
  {
    return !opts.nominal && opts.sc_case == ScCase::max;
  }
  [[nodiscard]] double fc_ratio() const
  {
    const double fc = std::abs(f_hz - 60.0) < 1e-9 ? 24.0 : 0.4 * f_hz;
    return fc / f_hz;
  }

  std::expected<void, std::string> resolve(const DynamicSystem* dyn);
  std::expected<void, std::string> resolve_machines(const DynamicSystem* dyn);
  void apply_t3w(std::vector<Cx>& z, bool zero) const;
  /// stamps of sequence @p seq (1, 2, 0); @p peak: method C system;
  /// @p psu_internal: machine whose PSU holds the fault (or -1)
  [[nodiscard]] std::vector<Stamp> stamps(int seq,
                                          bool peak,
                                          int psu_internal) const;
  [[nodiscard]] std::vector<char> live_nodes(
      const std::vector<Stamp>& st) const;
  std::expected<void, std::string> factor_set(ComplexLu& y1s,
                                              ComplexLu& y2s,
                                              ComplexLu& y0s,
                                              ComplexLu& y1cs,
                                              std::vector<char>& l1,
                                              std::vector<char>& l0,
                                              int psu_internal) const;
  [[nodiscard]] Cx machine_y(const Machine& m,
                             int seq,
                             bool peak,
                             bool internal) const;
  [[nodiscard]] std::expected<ScBusResult, std::string> fault_at(
      int bus, FaultType fault) const;
};

std::string_view fault_type_name(FaultType f) noexcept
{
  switch (f) {
    case FaultType::three_phase:
      return "3ph";
    case FaultType::line_to_line:
      return "2ph";
    case FaultType::line_to_ground:
      return "1ph";
    case FaultType::line_to_line_to_ground:
      return "2phg";
  }
  return "3ph";
}

std::optional<FaultType> parse_fault_type(std::string_view s) noexcept
{
  if (s == "3ph" || s == "three_phase" || s == "LLL") {
    return FaultType::three_phase;
  }
  if (s == "2ph" || s == "line_to_line" || s == "LL") {
    return FaultType::line_to_line;
  }
  if (s == "1ph" || s == "line_to_ground" || s == "LG" || s == "SLG") {
    return FaultType::line_to_ground;
  }
  if (s == "2phg" || s == "line_to_line_to_ground" || s == "LLG") {
    return FaultType::line_to_line_to_ground;
  }
  return std::nullopt;
}

std::optional<IbrMode> parse_ibr_mode(std::string_view s) noexcept
{
  if (s == "off") {
    return IbrMode::off;
  }
  if (s == "iec60909_2016" || s == "iec") {
    return IbrMode::iec60909_2016;
  }
  if (s == "limited_injection" || s == "limited") {
    return IbrMode::limited_injection;
  }
  return std::nullopt;
}

std::string_view ibr_mode_name(IbrMode m) noexcept
{
  switch (m) {
    case IbrMode::off:
      return "off";
    case IbrMode::iec60909_2016:
      return "iec60909_2016";
    case IbrMode::limited_injection:
      return "limited_injection";
  }
  return "off";
}

std::optional<EscrMode> parse_escr_mode(std::string_view s) noexcept
{
  if (s == "cigre") {
    return EscrMode::cigre;
  }
  if (s == "at_ibr_2026") {
    return EscrMode::at_ibr_2026;
  }
  return std::nullopt;
}

std::string_view escr_mode_name(EscrMode m) noexcept
{
  switch (m) {
    case EscrMode::cigre:
      return "cigre";
    case EscrMode::at_ibr_2026:
      return "at_ibr_2026";
  }
  return "cigre";
}

std::expected<void, std::string> ShortCircuitModel::Impl::resolve(
    const DynamicSystem* dyn)
{
  sbase = nc->options.sbase();
  f_hz = opts.f_hz.value_or(nc->options.fbase());
  nb = static_cast<int>(nc->bus_array.size());
  bus_index = uid_index(nc->bus_array);
  un_kv.assign(static_cast<std::size_t>(nb), 0.0);
  cmax.assign(static_cast<std::size_t>(nb), 1.1);
  cmin.assign(static_cast<std::size_t>(nb), 1.0);
  int no_kv = 0;
  for (int i = 0; i < nb; ++i) {
    const auto iu = static_cast<std::size_t>(i);
    const double kv = nc->bus_array[iu].voltage.value_or(0.0);
    un_kv[iu] = kv;
    if (kv <= 0.0) {
      ++no_kv;
    } else if (kv <= 1.0) {
      cmax[iu] = opts.lv_tol_pct <= 6.0 + 1e-9 ? 1.05 : 1.10;
      cmin[iu] = 0.95;
    }
    if (opts.c_max) {
      cmax[iu] = *opts.c_max;
    }
    if (opts.c_min) {
      cmin[iu] = *opts.c_min;
    }
  }
  if (no_kv > 0) {
    warnings.push_back(std::format(
        "{} buses without a nominal voltage: no kA result there", no_kv));
  }

  // ---- buses merged by zero-impedance lines ---------------------------
  const auto zmode = zero_impedance_mode(nc->options);
  if (!zmode) {
    return std::unexpected(zmode.error());
  }
  const bool open_ties =
      zmode->has_value() && **zmode == acpf::ZeroImpedanceMode::open;
  UnionFind uf(static_cast<std::size_t>(nb));
  int ties = 0;
  for (const auto& l : nc->line_array) {
    if (!l.active.value_or(true) || !zero_impedance(l) || open_ties) {
      continue;
    }
    const auto ia = bus_index.find(l.bus_a);
    const auto ib = bus_index.find(l.bus_b);
    if (ia == bus_index.end() || ib == bus_index.end()) {
      continue;
    }
    uf.unite(ia->second, ib->second);
    ++ties;
  }
  if (ties > 0) {
    warnings.push_back(
        std::format("{} zero-impedance lines: their buses are one node", ties));
  }
  node_of_bus.assign(static_cast<std::size_t>(nb), -1);
  std::vector<int> node_of_root(static_cast<std::size_t>(nb), -1);
  nn = 0;
  for (int i = 0; i < nb; ++i) {
    const auto r = static_cast<std::size_t>(uf.find(i));
    if (node_of_root[r] < 0) {
      node_of_root[r] = nn++;
    }
    node_of_bus[static_cast<std::size_t>(i)] = node_of_root[r];
  }

  // ---- side-car indices ----------------------------------------------
  const auto line_index = uid_index(nc->line_array);
  std::unordered_map<Uid, const ScLine*> sc_line;
  for (const auto& s : data->sc_line_array) {
    sc_line.try_emplace(s.line, &s);
  }
  std::unordered_map<Uid, const ScTransformer*> sc_tr;
  for (const auto& s : data->sc_transformer_array) {
    sc_tr.try_emplace(s.line, &s);
  }
  for (const auto& s : data->sc_line_array) {
    if (!line_index.contains(s.line)) {
      return std::unexpected(std::format(
          "sc_line '{}': line {} is not in the network", s.name, s.line));
    }
  }
  for (const auto& s : data->sc_transformer_array) {
    if (!line_index.contains(s.line)) {
      return std::unexpected(
          std::format("sc_transformer '{}': line {} is not in the network",
                      s.name,
                      s.line));
    }
  }

  // ---- branches -------------------------------------------------------
  int no_z0 = 0;
  int guessed_tr = 0;
  int no_vg = 0;
  int no_sn = 0;
  std::vector<int> branch_of_line(nc->line_array.size(), -1);
  for (std::size_t li = 0; li < nc->line_array.size(); ++li) {
    const auto& l = nc->line_array[li];
    if (!l.active.value_or(true) || zero_impedance(l)) {
      continue;
    }
    const auto ia = bus_index.find(l.bus_a);
    const auto ib = bus_index.find(l.bus_b);
    if (ia == bus_index.end() || ib == bus_index.end()) {
      return std::unexpected(std::format("line '{}': unknown end bus", l.name));
    }
    Branch br {};
    br.line = static_cast<int>(li);
    br.a = node_of_bus[static_cast<std::size_t>(ia->second)];
    br.b = node_of_bus[static_cast<std::size_t>(ib->second)];
    if (br.a == br.b) {
      continue;
    }
    br.tap = l.tap.value_or(1.0);
    if (br.tap <= 0.0) {
      br.tap = 1.0;
    }
    br.z1 = Cx {l.r, l.x};
    const double kva = un_kv[static_cast<std::size_t>(ia->second)];
    const double kvb = un_kv[static_cast<std::size_t>(ib->second)];
    const auto tr = sc_tr.find(l.uid);
    if (tr != sc_tr.end()) {
      const auto& t = *tr->second;
      br.transformer = true;
      br.z0 = Cx {t.r0.value_or(l.r), t.x0.value_or(l.x)};
      br.zn_a = Cx {t.rn_a.value_or(0.0), t.xn_a.value_or(0.0)};
      br.zn_b = Cx {t.rn_b.value_or(0.0), t.xn_b.value_or(0.0)};
      if (t.vector_group) {
        const auto vg = parse_vector_group(*t.vector_group);
        if (!vg) {
          return std::unexpected(
              std::format("sc_transformer '{}': vector group '{}' unknown",
                          t.name,
                          *t.vector_group));
        }
        br.wa = vg->first;
        br.wb = vg->second;
      } else {
        ++no_vg;
        br.wa = kva >= kvb ? Winding::yn : Winding::d;
        br.wb = kva >= kvb ? Winding::d : Winding::yn;
      }
      if (t.sn_mva && *t.sn_mva > 0.0) {
        const double xt = t.xt.value_or(l.x * *t.sn_mva / sbase);
        const double c_lv = cmax[static_cast<std::size_t>(
            kva <= kvb ? ia->second : ib->second)];
        br.kt = 0.95 * c_lv / (1.0 + (0.6 * xt));  // eq. (12a)
      } else {
        ++no_sn;
      }
    } else {
      const bool looks_tr = std::abs(br.tap - 1.0) > 1e-9
          || (kva > 0.0 && kvb > 0.0
              && std::abs(kva - kvb) > 0.01 * std::max(kva, kvb));
      if (looks_tr) {
        ++guessed_tr;
        br.transformer = true;
        br.z0 = br.z1;
        br.wa = kva >= kvb ? Winding::yn : Winding::d;
        br.wb = kva >= kvb ? Winding::d : Winding::yn;
      } else {
        const auto sl = sc_line.find(l.uid);
        if (sl != sc_line.end()) {
          const auto& s = *sl->second;
          br.z0 = Cx {s.r0.value_or(3.0 * l.r), s.x0.value_or(3.0 * l.x)};
          br.b0 = s.b0.value_or(0.6 * l.b.value_or(0.0));
          if (!s.r0 || !s.x0) {
            ++no_z0;
          }
        } else {
          ++no_z0;
          br.z0 = 3.0 * br.z1;
          br.b0 = 0.6 * l.b.value_or(0.0);
        }
        // minimum case: conductor resistance at θ_e (eq. 34)
        if (!opts.nominal && opts.sc_case == ScCase::min) {
          const double f = 1.0 + (0.004 * (opts.line_end_temp_c - 20.0));
          br.z1 = Cx {br.z1.real() * f, br.z1.imag()};
          br.z0 = Cx {br.z0.real() * f, br.z0.imag()};
        }
      }
    }
    branch_of_line[li] = static_cast<int>(branches.size());
    branches.push_back(br);
  }
  if (no_z0 > 0) {
    warnings.push_back(
        std::format("{} lines without zero-sequence data: Z0 = 3·Z1", no_z0));
  }
  if (guessed_tr > 0) {
    warnings.push_back(std::format(
        "{} transformers (tap or voltage step) without sc_transformer data: "
        "no K_T, YNd with YN on the higher voltage, Z0 = Z1",
        guessed_tr));
  }
  if (no_vg > 0) {
    warnings.push_back(std::format(
        "{} transformers without vector group: YNd, YN on the higher voltage",
        no_vg));
  }
  if (no_sn > 0) {
    warnings.push_back(
        std::format("{} transformers without sn_mva: no K_T", no_sn));
  }

  // ---- three-winding transformers ------------------------------------
  for (const auto& t : data->sc_transformer3w_array) {
    T3w rec {};
    const std::array<Uid, 3> lines {t.line_a, t.line_b, t.line_c};
    for (std::size_t k = 0; k < 3; ++k) {
      const auto it = line_index.find(lines[k]);
      if (it == line_index.end()) {
        return std::unexpected(
            std::format("sc_transformer3w '{}': line {} is not in the network",
                        t.name,
                        lines[k]));
      }
      rec.br[k] = branch_of_line[static_cast<std::size_t>(it->second)];
      if (rec.br[k] < 0) {
        return std::unexpected(std::format(
            "sc_transformer3w '{}': line {} is out of service or a tie",
            t.name,
            lines[k]));
      }
      auto& br = branches[static_cast<std::size_t>(rec.br[k])];
      br.t3w = static_cast<int>(t3w.size());
      br.kt = 1.0;  // the pair factors below replace the winding's
    }
    const double c3 = opts.c_max.value_or(1.1);
    rec.kt = {0.95 * c3 / (1.0 + (0.6 * t.x_ab)),
              0.95 * c3 / (1.0 + (0.6 * t.x_ac)),
              0.95 * c3 / (1.0 + (0.6 * t.x_bc))};
    t3w.push_back(rec);
  }
  if (!max_case()) {
    for (auto& br : branches) {
      br.kt = 1.0;
    }
    for (auto& t : t3w) {
      t.kt = {1.0, 1.0, 1.0};
    }
  }
  return resolve_machines(dyn);
}

std::expected<void, std::string> ShortCircuitModel::Impl::resolve_machines(
    const DynamicSystem* dyn)
{
  const auto gen_index = uid_index(nc->generator_array);
  const auto line_index = uid_index(nc->line_array);
  std::vector<char> covered(nc->generator_array.size(), 0);
  const auto parse_kind = [](std::string_view k) -> std::optional<MachineKind>
  {
    if (k == "synchronous") {
      return MachineKind::synchronous;
    }
    if (k == "network_feeder") {
      return MachineKind::network_feeder;
    }
    if (k == "asynchronous") {
      return MachineKind::asynchronous;
    }
    if (k == "full_converter") {
      return MachineKind::full_converter;
    }
    if (k == "doubly_fed") {
      return MachineKind::doubly_fed;
    }
    return std::nullopt;
  };
  const auto bus_of = [&](Uid uid) -> std::optional<int>
  {
    const auto it = bus_index.find(uid);
    if (it == bus_index.end()) {
      return std::nullopt;
    }
    return it->second;
  };
  int default_r = 0;
  int no_feeder_z0 = 0;
  for (const auto& s : data->sc_machine_array) {
    Machine m {};
    m.uid = s.uid;
    m.name = s.name;
    const auto kind = parse_kind(s.kind.value_or("synchronous"));
    if (!kind) {
      return std::unexpected(std::format(
          "sc_machine '{}': kind '{}' unknown", s.name, s.kind.value_or("")));
    }
    m.kind = *kind;
    std::optional<int> bus;
    if (s.generator) {
      const auto g = gen_index.find(*s.generator);
      if (g == gen_index.end()) {
        return std::unexpected(
            std::format("sc_machine '{}': generator {} is not in the network",
                        s.name,
                        *s.generator));
      }
      covered[static_cast<std::size_t>(g->second)] = 1;
      const auto& gen =
          nc->generator_array[static_cast<std::size_t>(g->second)];
      if (out_of_service(gen)) {
        continue;  // out of service (out_of_service.hpp): no fault current
      }
      bus = bus_of(gen.bus);
    } else if (s.bus) {
      bus = bus_of(*s.bus);
    }
    if (!bus) {
      return std::unexpected(std::format(
          "sc_machine '{}': needs a known generator or bus", s.name));
    }
    if (!s.active.value_or(true)) {
      continue;
    }
    m.bus = *bus;
    m.node = node_of_bus[static_cast<std::size_t>(m.bus)];
    m.un_kv = un_kv[static_cast<std::size_t>(m.bus)];
    m.ur_kv = s.un_kv.value_or(m.un_kv);
    if (m.ur_kv <= 0.0) {
      m.ur_kv = m.un_kv > 0.0 ? m.un_kv : 1.0;
    }
    if (m.un_kv <= 0.0) {
      m.un_kv = m.ur_kv;
    }
    m.sr_mva = s.sn_mva.value_or(0.0);
    m.p_rated = s.p_rated_mw.value_or(m.sr_mva);
    m.poi_bus = m.bus;
    if (s.poi) {
      const auto p = bus_of(*s.poi);
      if (!p) {
        return std::unexpected(std::format(
            "sc_machine '{}': poi {} is not a bus", s.name, *s.poi));
      }
      m.poi_bus = *p;
    }
    switch (m.kind) {
      case MachineKind::synchronous: {
        if (!s.sn_mva || !s.xdpp || *s.sn_mva <= 0.0 || *s.xdpp <= 0.0) {
          return std::unexpected(std::format(
              "sc_machine '{}': a synchronous machine needs sn_mva and "
              "xdpp > 0",
              s.name));
        }
        m.xdpp = *s.xdpp;
        // fictitious R_Gf (§6.6.1): 0.05 / 0.07 / 0.15 · X''d
        const double frac = [&]
        {
          if (m.ur_kv <= 1.0) {
            return 0.15;
          }
          return m.sr_mva >= 100.0 ? 0.05 : 0.07;
        }();
        m.rgf = frac * m.xdpp;
        if (!s.ra) {
          ++default_r;
        }
        m.ra = s.ra.value_or(m.rgf);
        m.x2 = s.x2.value_or(m.xdpp);
        m.x0 = s.x0.value_or(0.5 * m.xdpp);
        const double cphi = s.cos_phi.value_or(0.85);
        m.sin_phi = std::sqrt(std::max(0.0, 1.0 - (cphi * cphi)));
        m.pg = s.pg.value_or(0.0);
        m.earthed_star = s.rn.has_value() || s.xn.has_value();
        m.zn = Cx {s.rn.value_or(0.0), s.xn.value_or(0.0)};
        if (s.unit_transformer) {
          const auto li = line_index.find(*s.unit_transformer);
          if (li == line_index.end()) {
            return std::unexpected(std::format(
                "sc_machine '{}': unit_transformer {} is not a line",
                s.name,
                *s.unit_transformer));
          }
          const auto it =
              std::ranges::find(branches, li->second, &Branch::line);
          if (it == branches.end()) {
            return std::unexpected(std::format(
                "sc_machine '{}': unit_transformer {} is out of service",
                s.name,
                *s.unit_transformer));
          }
          m.psu_branch = static_cast<int>(it - branches.begin());
        }
        break;
      }
      case MachineKind::network_feeder: {
        const double s_max = s.s_sc_max_mva.value_or(0.0);
        const double s_min = s.s_sc_min_mva.value_or(s_max);
        m.s_sc = (opts.nominal || opts.sc_case == ScCase::max) ? s_max : s_min;
        if (m.s_sc <= 0.0) {
          return std::unexpected(std::format(
              "sc_machine '{}': a network feeder needs s_sc_max_mva > 0",
              s.name));
        }
        m.rx = s.rx.value_or(0.1);
        m.x0x = s.x0x;
        m.r0x0 = s.r0x0.value_or(0.1);
        if (!m.x0x) {
          ++no_feeder_z0;
        }
        break;
      }
      case MachineKind::asynchronous: {
        if (m.sr_mva <= 0.0) {
          return std::unexpected(std::format(
              "sc_machine '{}': an asynchronous machine needs sn_mva > 0",
              s.name));
        }
        m.lrc = s.lrc.value_or(5.0);
        m.rx = s.rx.value_or(0.1);
        m.pole_pairs = s.pole_pairs.value_or(2);
        m.p_rated = s.p_rated_mw.value_or(m.sr_mva * 0.85);
        break;
      }
      case MachineKind::full_converter:
      case MachineKind::doubly_fed: {
        if (m.sr_mva <= 0.0) {
          return std::unexpected(std::format(
              "sc_machine '{}': a converter needs sn_mva > 0", s.name));
        }
        m.k = s.k.value_or(m.kind == MachineKind::doubly_fed ? 8.0 : 1.1);
        m.kappa = s.kappa.value_or(1.7);
        m.rx = s.rx.value_or(0.1);
        m.k_dv = s.k_dv.value_or(2.0);
        break;
      }
    }
    machines.push_back(m);
  }
  if (default_r > 0) {
    warnings.push_back(std::format(
        "{} synchronous machines without ra: R = R_Gf (IEC 60909-0 §6.6.1)",
        default_r));
  }
  if (no_feeder_z0 > 0) {
    warnings.push_back(std::format(
        "{} network feeders without x0x: no zero-sequence path there",
        no_feeder_z0));
  }

  // ---- generators without side-car data: the dynamic models, else the
  // MissingMachine rule
  std::unordered_map<Uid, std::pair<double, double>> dyn_sync;  // xdpp, mbase
  std::unordered_map<Uid, double> dyn_ra;
  std::unordered_map<Uid, double> dyn_conv;  // mbase
  if (dyn != nullptr) {
    const auto mb = [this](const OptReal& v) { return v.value_or(sbase); };
    for (const auto& g : dyn->genrou_array) {
      dyn_sync.try_emplace(g.generator, g.xdpp, mb(g.mbase));
      dyn_ra.try_emplace(g.generator, g.ra.value_or(0.0));
    }
    for (const auto& g : dyn->gensal_array) {
      dyn_sync.try_emplace(g.generator, g.xdpp, mb(g.mbase));
      dyn_ra.try_emplace(g.generator, g.ra.value_or(0.0));
    }
    for (const auto& g : dyn->sixth_array) {
      dyn_sync.try_emplace(g.generator, g.xdpp, mb(g.mbase));
    }
    for (const auto& g : dyn->gencls_array) {
      dyn_sync.try_emplace(g.generator, g.xdp, mb(g.mbase));
      dyn_ra.try_emplace(g.generator, g.ra.value_or(0.0));
    }
    for (const auto& g : dyn->regca_array) {
      dyn_conv.try_emplace(g.generator, mb(g.mbase));
    }
    for (const auto& g : dyn->regcb_array) {
      dyn_conv.try_emplace(g.generator, mb(g.mbase));
    }
    for (const auto& g : dyn->regcc_array) {
      dyn_conv.try_emplace(g.generator, mb(g.mbase));
    }
  }
  int from_dyn = 0;
  int defaulted = 0;
  int skipped = 0;
  for (std::size_t gi = 0; gi < nc->generator_array.size(); ++gi) {
    if (covered[gi] != 0) {
      continue;
    }
    const auto& g = nc->generator_array[gi];
    if (out_of_service(g)) {
      continue;  // out of service (out_of_service.hpp): no fault current
    }
    const auto bus = bus_of(g.bus);
    if (!bus) {
      return std::unexpected(
          std::format("generator '{}': unknown bus {}", g.name, g.bus));
    }
    Machine m {};
    m.uid = g.uid;
    m.name = g.name;
    m.bus = *bus;
    m.node = node_of_bus[static_cast<std::size_t>(m.bus)];
    m.un_kv = un_kv[static_cast<std::size_t>(m.bus)];
    m.ur_kv = m.un_kv > 0.0 ? m.un_kv : 1.0;
    m.un_kv = m.ur_kv;
    m.poi_bus = m.bus;
    m.sin_phi = std::sqrt(1.0 - (0.85 * 0.85));
    if (const auto d = dyn_sync.find(g.uid); d != dyn_sync.end()) {
      m.kind = MachineKind::synchronous;
      m.xdpp = d->second.first;
      m.sr_mva = d->second.second;
      m.rgf = (m.sr_mva >= 100.0 ? 0.05 : 0.07) * m.xdpp;
      const auto r = dyn_ra.find(g.uid);
      m.ra = r != dyn_ra.end() && r->second > 0.0 ? r->second : m.rgf;
      m.x2 = m.xdpp;
      m.x0 = 0.5 * m.xdpp;
      ++from_dyn;
    } else if (const auto c = dyn_conv.find(g.uid); c != dyn_conv.end()) {
      m.kind = MachineKind::full_converter;
      m.sr_mva = c->second;
      m.p_rated = m.sr_mva;
      ++from_dyn;
    } else {
      switch (opts.missing) {
        case MissingMachine::error:
          return std::unexpected(
              std::format("generator '{}' has no short-circuit data", g.name));
        case MissingMachine::skip:
          ++skipped;
          continue;
        case MissingMachine::default_data: {
          const double q = std::max(std::abs(g.qmax.value_or(0.0)),
                                    std::abs(g.qmin.value_or(0.0)));
          const double s = std::hypot(g.pgen, std::isfinite(q) ? q : 0.0);
          m.kind = MachineKind::synchronous;
          m.sr_mva = std::max(s, std::abs(g.pgen) / 0.85);
          m.sr_mva = std::max(m.sr_mva, 1.0);
          m.xdpp = 0.2;
          m.rgf = (m.sr_mva >= 100.0 ? 0.05 : 0.07) * m.xdpp;
          m.ra = m.rgf;
          m.x2 = m.xdpp;
          m.x0 = 0.5 * m.xdpp;
          ++defaulted;
          break;
        }
      }
    }
    machines.push_back(m);
  }
  if (from_dyn > 0) {
    warnings.push_back(std::format(
        "{} generators take X''d / rating from their dynamic model", from_dyn));
  }
  if (defaulted > 0) {
    warnings.push_back(std::format(
        "{} generators without short-circuit data: synchronous, X''d = 0.2 "
        "on |S|/0.85",
        defaulted));
  }
  if (skipped > 0) {
    warnings.push_back(std::format(
        "{} generators without short-circuit data are not sources", skipped));
  }

  // ---- correction factors -------------------------------------------
  for (std::size_t mi = 0; mi < machines.size(); ++mi) {
    auto& m = machines[mi];
    if (m.kind != MachineKind::synchronous) {
      continue;
    }
    const double cm = cmax[static_cast<std::size_t>(m.bus)];
    if (opts.nominal) {
      m.kg = 1.0;
      m.kg_internal = 1.0;
      continue;
    }
    if (m.psu_branch < 0) {
      // eq. (18), with U_rG·(1 + p_G) when the terminal voltage is
      // permanently off rated (as pandapower)
      m.kg = (m.un_kv / (m.ur_kv * (1.0 + m.pg))) * cm
          / (1.0 + (m.xdpp * m.sin_phi));
      m.kg_internal = m.kg;
      continue;
    }
    auto& br = branches[static_cast<std::size_t>(m.psu_branch)];
    const auto& line = nc->line_array[static_cast<std::size_t>(br.line)];
    const auto tr = std::ranges::find(
        data->sc_transformer_array, line.uid, &ScTransformer::line);
    const bool gen_at_a = br.a == m.node;
    // off-nominal ratio HV/LV of the unit transformer
    const double t_hv = gen_at_a ? 1.0 / br.tap : br.tap;
    double xt = 0.0;
    if (tr != data->sc_transformer_array.end() && tr->sn_mva) {
      xt = tr->xt.value_or(line.x * tr->sn_mva.value_or(0.0) / sbase);
      m.oltc = tr->oltc.value_or(false);
    }
    const double pt =
        tr != data->sc_transformer_array.end() ? tr->pt.value_or(0.0) : 0.0;
    const double ulv = m.un_kv;
    double ks = 1.0;
    if (m.oltc) {
      // eq. (21): K_S
      ks = (ulv * ulv) / (m.ur_kv * m.ur_kv) / (t_hv * t_hv) * cm
          / (1.0 + (std::abs(m.xdpp - xt) * m.sin_phi));
      m.kg_internal = cm / (1.0 + (m.xdpp * m.sin_phi));
    } else {
      // eq. (23): K_SO
      ks = ulv / (m.ur_kv * (1.0 + m.pg)) / t_hv * (1.0 - pt) * cm
          / (1.0 + (m.xdpp * m.sin_phi));
      m.kg_internal = cm / (1.0 + (m.xdpp * m.sin_phi)) / (1.0 + m.pg);
    }
    m.kg = ks;
    br.ks = ks;
    br.kt = 1.0;
    br.psu = static_cast<int>(mi);
  }
  return {};
}

/// Pair factors of the three-winding transformers on the star
/// impedances @p z (per branch): Z_a' = ½(K_ab Z_ab + K_ac Z_ac − K_bc Z_bc).
void ShortCircuitModel::Impl::apply_t3w(std::vector<Cx>& z, bool /*zero*/) const
{
  for (const auto& t : t3w) {
    const auto ia = static_cast<std::size_t>(t.br[0]);
    const auto ib = static_cast<std::size_t>(t.br[1]);
    const auto ic = static_cast<std::size_t>(t.br[2]);
    const Cx zab = t.kt[0] * (z[ia] + z[ib]);
    const Cx zac = t.kt[1] * (z[ia] + z[ic]);
    const Cx zbc = t.kt[2] * (z[ib] + z[ic]);
    z[ia] = 0.5 * (zab + zac - zbc);
    z[ib] = 0.5 * (zab + zbc - zac);
    z[ic] = 0.5 * (zac + zbc - zab);
  }
}

Cx ShortCircuitModel::Impl::machine_y(const Machine& m,
                                      int seq,
                                      bool peak,
                                      bool internal) const
{
  const double zb_ratio = (m.ur_kv * m.ur_kv / m.sr_mva)
      / (m.un_kv * m.un_kv / sbase);  // rating -> system p.u.
  const double xs = peak ? fc_ratio() : 1.0;
  switch (m.kind) {
    case MachineKind::synchronous: {
      const double kg = internal ? m.kg_internal : m.kg;
      Cx z {};
      if (seq == 1) {
        z = Cx {peak ? m.rgf : m.ra, m.xdpp * xs};
      } else if (seq == 2) {
        z = Cx {m.ra, m.x2};
      } else {
        if (!m.earthed_star) {
          return {};
        }
        z = Cx {m.ra, m.x0} + (3.0 * m.zn);
      }
      return 1.0 / (kg * z * zb_ratio);
    }
    case MachineKind::network_feeder: {
      if (seq == 0 && !m.x0x) {
        return {};
      }
      const double cq = c_of(m.bus);
      const double zq = cq * sbase / m.s_sc;  // eq. (6a) in p.u.
      const double xq = zq / std::sqrt(1.0 + (m.rx * m.rx));
      if (seq == 0) {
        const double x0 = m.x0x.value_or(0.0) * xq;
        return 1.0 / Cx {m.r0x0 * x0, x0};
      }
      return 1.0 / Cx {m.rx * xq, xq * xs};
    }
    case MachineKind::asynchronous: {
      if (seq == 0 || (!opts.nominal && opts.sc_case == ScCase::min)) {
        return {};
      }
      const double zm = 1.0 / m.lrc;  // eq. (26) on the rating
      const double xm = zm / std::sqrt(1.0 + (m.rx * m.rx));
      return 1.0 / (Cx {m.rx * xm, xm * xs} * zb_ratio);
    }
    case MachineKind::doubly_fed: {
      if (seq == 0 || (!opts.nominal && opts.sc_case == ScCase::min)) {
        return {};
      }
      const double zw = m.kappa / m.k;  // eq. (30) on the rating
      const double xw = zw / std::sqrt(1.0 + (m.rx * m.rx));
      return 1.0 / (Cx {m.rx * xw, xw * xs} * zb_ratio);
    }
    case MachineKind::full_converter:
      return {};
  }
  return {};
}

std::vector<Stamp> ShortCircuitModel::Impl::stamps(int seq,
                                                   bool peak,
                                                   int psu_internal) const
{
  std::vector<Stamp> st;
  st.reserve((branches.size() * 4) + machines.size()
             + static_cast<std::size_t>(nn));
  const double xs = peak ? fc_ratio() : 1.0;
  std::vector<Cx> z(branches.size());
  for (std::size_t k = 0; k < branches.size(); ++k) {
    const auto& br = branches[k];
    Cx zk = seq == 0 ? br.z0 : br.z1;
    if (br.psu >= 0) {
      if (br.psu != psu_internal) {
        zk *= br.ks;
      }
    } else if (br.t3w < 0) {
      zk *= br.kt;
    }
    z[k] = zk;
  }
  apply_t3w(z, seq == 0);
  const auto add_series = [&](int a, int b, Cx y, double t)
  {
    st.push_back({.i = a, .j = a, .y = y / (t * t)});
    st.push_back({.i = b, .j = b, .y = y});
    st.push_back({.i = a, .j = b, .y = -y / t});
    st.push_back({.i = b, .j = a, .y = -y / t});
  };
  const auto add_shunt = [&](int a, Cx y)
  { st.push_back({.i = a, .j = a, .y = y, .shunt = true}); };
  for (std::size_t k = 0; k < branches.size(); ++k) {
    const auto& br = branches[k];
    const Cx zk {z[k].real(), z[k].imag() * xs};
    if (seq != 0 || !br.transformer) {
      if (std::abs(zk) < acpf::k_min_branch_z) {
        continue;
      }
      add_series(br.a, br.b, 1.0 / zk, br.transformer ? br.tap : 1.0);
      if (seq == 0 && opts.zero_sequence_capacitance && br.b0 != 0.0) {
        add_shunt(br.a, Cx {0.0, br.b0 / 2.0});
        add_shunt(br.b, Cx {0.0, br.b0 / 2.0});
      }
      continue;
    }
    // zero sequence of a transformer: the vector group
    const double t = br.tap;
    const bool ea = earthed(br.wa);
    const bool eb = earthed(br.wb);
    const bool da = br.wa == Winding::d;
    const bool db = br.wb == Winding::d;
    if (ea && eb && br.wa == Winding::yn && br.wb == Winding::yn) {
      const Cx zt = zk + (3.0 * br.zn_b) + (3.0 * br.zn_a / (t * t));
      add_series(br.a, br.b, 1.0 / zt, t);
    } else if (br.wa == Winding::zn || (ea && db)) {
      // earthed winding at a closed by the delta (or a zig-zag): shunt
      add_shunt(br.a, 1.0 / ((t * t * zk) + (3.0 * br.zn_a)));
    } else if (br.wb == Winding::zn || (eb && da)) {
      add_shunt(br.b, 1.0 / (zk + (3.0 * br.zn_b)));
    }
    // other groups: no zero-sequence path through the transformer
  }
  for (std::size_t mi = 0; mi < machines.size(); ++mi) {
    const auto& m = machines[mi];
    const Cx y = machine_y(m, seq, peak, std::cmp_equal(mi, psu_internal));
    if (y != Cx {}) {
      add_shunt(m.node, y);
    }
  }
  if (seq == 2) {
    // the RMS engine's loads (ScOptions::y2_shunt_by_bus)
    const auto n = std::min(opts.y2_shunt_by_bus.size(), node_of_bus.size());
    for (std::size_t bi = 0; bi < n; ++bi) {
      if (const Cx y = opts.y2_shunt_by_bus[bi]; y != Cx {}) {
        add_shunt(node_of_bus[bi], y);
      }
    }
  }
  return st;
}

std::vector<char> ShortCircuitModel::Impl::live_nodes(
    const std::vector<Stamp>& st) const
{
  // a node is live when its component (through the branches) holds a
  // shunt to earth: a source, a machine or an earthed winding
  UnionFind uf(static_cast<std::size_t>(nn));
  for (const auto& s : st) {
    if (s.i != s.j) {
      uf.unite(s.i, s.j);
    }
  }
  std::vector<char> grounded(static_cast<std::size_t>(nn), 0);
  for (const auto& s : st) {
    if (s.shunt && s.y != Cx {}) {
      grounded[static_cast<std::size_t>(uf.find(s.i))] = 1;
    }
  }
  std::vector<char> live(static_cast<std::size_t>(nn), 0);
  for (int i = 0; i < nn; ++i) {
    live[static_cast<std::size_t>(i)] =
        grounded[static_cast<std::size_t>(uf.find(i))];
  }
  return live;
}

std::expected<void, std::string> ShortCircuitModel::Impl::factor_set(
    ComplexLu& y1s,
    ComplexLu& y2s,
    ComplexLu& y0s,
    ComplexLu& y1cs,
    std::vector<char>& l1,
    std::vector<char>& l0,
    int psu_internal) const
{
  // dead nodes (no path to a source / to earth) get an identity row
  const auto finish = [this](
                          std::vector<Stamp> st,
                          const std::vector<char>& live) -> std::vector<Stamp>
  {
    std::erase_if(st,
                  [&](const Stamp& s)
                  {
                    return live[static_cast<std::size_t>(s.i)] == 0
                        || live[static_cast<std::size_t>(s.j)] == 0;
                  });
    for (int i = 0; i < nn; ++i) {
      if (live[static_cast<std::size_t>(i)] == 0) {
        st.push_back({.i = i, .j = i, .y = Cx {1.0, 0.0}});
      }
      st.push_back({.i = i, .j = i, .y = Cx {}});  // every diagonal
    }
    return st;
  };
  auto s1 = stamps(1, /*peak=*/false, psu_internal);
  l1 = live_nodes(s1);
  if (auto r = y1s.factor(nn, finish(std::move(s1), l1)); !r) {
    return std::unexpected(std::format("positive sequence: {}", r.error()));
  }
  auto s2 = stamps(2, /*peak=*/false, psu_internal);
  const auto l2 = live_nodes(s2);
  if (auto r = y2s.factor(nn, finish(std::move(s2), l2)); !r) {
    return std::unexpected(std::format("negative sequence: {}", r.error()));
  }
  auto s0 = stamps(0, /*peak=*/false, psu_internal);
  l0 = live_nodes(s0);
  if (auto r = y0s.factor(nn, finish(std::move(s0), l0)); !r) {
    return std::unexpected(std::format("zero sequence: {}", r.error()));
  }
  if (opts.kappa == KappaMethod::c && !opts.nominal) {
    auto sc = stamps(1, /*peak=*/true, psu_internal);
    const auto lc = live_nodes(sc);
    if (auto r = y1cs.factor(nn, finish(std::move(sc), lc)); !r) {
      return std::unexpected(
          std::format("positive (f_c) sequence: {}", r.error()));
    }
  }
  return {};
}

std::expected<ScBusResult, std::string> ShortCircuitModel::Impl::fault_at(
    int bus, FaultType fault) const
{
  const auto bu = static_cast<std::size_t>(bus);
  const auto& sb = nc->bus_array[bu];
  ScBusResult r {};
  r.bus = sb.uid;
  r.name = sb.name;
  r.fault = fault;
  r.un_kv = un_kv[bu];
  r.c = c_of(bus);
  if (r.un_kv <= 0.0) {
    return std::unexpected(
        std::format("bus '{}' has no nominal voltage", sb.name));
  }
  const int node = node_of_bus[bu];
  const auto nu = static_cast<std::size_t>(node);

  // a fault at the generator terminals of a power-station unit sees
  // the unit with K_G (§6.7.1, as pandapower): its own systems
  int psu = -1;
  for (std::size_t mi = 0; mi < machines.size(); ++mi) {
    if (machines[mi].psu_branch >= 0 && machines[mi].node == node
        && !opts.nominal)
    {
      psu = static_cast<int>(mi);
      break;
    }
  }
  const ComplexLu* Y1 = &y1;
  const ComplexLu* Y2 = &y2;
  const ComplexLu* Y0 = &y0;
  const ComplexLu* Y1c = &y1c;
  const std::vector<char>* L1 = &live1;
  const std::vector<char>* L0 = &live0;
  double v_scale = 1.0;
  if (psu >= 0) {
    auto& slot = psu_sys[psu];
    if (!slot) {
      slot = std::make_unique<PsuSystems>();
      if (auto f = factor_set(slot->y1,
                              slot->y2,
                              slot->y0,
                              slot->y1c,
                              slot->live1,
                              slot->live0,
                              psu);
          !f)
      {
        return std::unexpected(f.error());
      }
    }
    Y1 = &slot->y1;
    Y2 = &slot->y2;
    Y0 = &slot->y0;
    Y1c = &slot->y1c;
    L1 = &slot->live1;
    L0 = &slot->live0;
    const auto& m = machines[static_cast<std::size_t>(psu)];
    v_scale = m.ur_kv / m.un_kv;  // the source c·U_rG inside the unit
  }

  const double ibase = sbase / (k_sqrt3 * r.un_kv);  // [kA]
  const double zbase = r.un_kv * r.un_kv / sbase;  // [Ω]
  const Cx zf = opts.z_fault_ohm / zbase;
  if ((*L1)[nu] == 0) {
    r.z1_ohm = Cx {k_inf, 0.0};
    r.z2_ohm = r.z1_ohm;
    r.z0_ohm = r.z1_ohm;
    return r;  // a dead island: no current
  }
  const auto col1 = Y1->column(node);
  const Cx z1 = col1[nu];
  const Cx z2 = Y2->column(node)[nu];
  const bool earth = (*L0)[nu] != 0;
  const Cx z0 = earth ? Y0->column(node)[nu] : Cx {k_inf, 0.0};
  r.z1_ohm = z1 * zbase;
  r.z2_ohm = z2 * zbase;
  r.z0_ohm = earth ? z0 * zbase : Cx {k_inf, 0.0};
  r.rx = z1.real() / z1.imag();

  // phase and earth currents [p.u.] of fault type `fault` for the
  // driving voltage e
  constexpr Cx a {-0.5, k_sqrt3 / 2.0};
  const auto currents = [&](Cx e) -> std::pair<Cx, double>
  {
    // returns (positive-sequence current, |phase|), earth in r.ike
    switch (fault) {
      case FaultType::three_phase: {
        const Cx i1 = e / (z1 + zf);
        return {i1, std::abs(i1)};
      }
      case FaultType::line_to_line: {
        const Cx i1 = e / (z1 + z2 + zf);
        return {i1, k_sqrt3 * std::abs(i1)};
      }
      case FaultType::line_to_ground: {
        if (!earth) {
          return {Cx {}, 0.0};
        }
        const Cx i1 = e / (z1 + z2 + z0 + (3.0 * zf));
        return {i1, 3.0 * std::abs(i1)};
      }
      case FaultType::line_to_line_to_ground: {
        if (!earth) {
          const Cx i1 = e / (z1 + z2);
          return {i1, k_sqrt3 * std::abs(i1)};
        }
        const Cx z0f = z0 + (3.0 * zf);
        const Cx i1 = e / (z1 + (z2 * z0f / (z2 + z0f)));
        const Cx i2 = -i1 * z0f / (z2 + z0f);
        const Cx i0 = -i1 * z2 / (z2 + z0f);
        const Cx ib = (a * a * i1) + (a * i2) + i0;
        const Cx ic = (a * i1) + (a * a * i2) + i0;
        return {i1, std::max(std::abs(ib), std::abs(ic))};
      }
    }
    return {Cx {}, 0.0};
  };
  const auto earth_current = [&](Cx e) -> double
  {
    if (!earth) {
      return 0.0;
    }
    if (fault == FaultType::line_to_ground) {
      return 3.0 * std::abs(e / (z1 + z2 + z0 + (3.0 * zf)));
    }
    if (fault == FaultType::line_to_line_to_ground) {
      const Cx z0f = z0 + (3.0 * zf);
      const Cx i1 = e / (z1 + (z2 * z0f / (z2 + z0f)));
      return 3.0 * std::abs(i1 * z2 / (z2 + z0f));
    }
    return 0.0;
  };

  const Cx e0 {r.c, 0.0};
  const auto [i1_volt, iph_volt] = currents(e0);
  double iph_total = iph_volt;
  Cx e_total = e0;

  // ---- converter current sources (maximum case only) -----------------
  std::vector<std::size_t> conv;
  for (std::size_t mi = 0; mi < machines.size(); ++mi) {
    if (machines[mi].kind == MachineKind::full_converter) {
      conv.push_back(mi);
    }
  }
  if (max_case() && opts.ibr != IbrMode::off && !conv.empty()) {
    if (opts.ibr == IbrMode::iec60909_2016) {
      // eq. (29): I''kPF = (1/|Z_ii|)·Σ |Z_ij|·I_skPF,j, magnitudes
      double dv = 0.0;
      for (const auto mi : conv) {
        const auto& m = machines[mi];
        const double in_pu =
            m.sr_mva / sbase * (m.un_kv / m.ur_kv);  // I_rG [p.u.]
        dv += std::abs(col1[static_cast<std::size_t>(m.node)]) * m.k * in_pu;
      }
      e_total = Cx {r.c + dv, 0.0};
      iph_total = currents(e_total).second;
    } else {
      // limited injection: I_q = min(k_dv·ΔU, k)·I_r, 90° behind V
      if (!z1_conv_ready) {
        z1_conv.clear();
        for (const auto mi : conv) {
          z1_conv.push_back(y1.column(machines[mi].node));
        }
        z1_conv_ready = psu < 0;
      }
      std::vector<std::vector<Cx>> zc_local;
      const auto& zc = psu < 0 ? z1_conv : zc_local;
      if (psu >= 0) {
        for (const auto mi : conv) {
          zc_local.push_back(Y1->column(machines[mi].node));
        }
      }
      std::vector<Cx> inj(conv.size(), Cx {});
      int it = 0;
      for (; it < opts.ibr_max_iter; ++it) {
        Cx dv {};
        for (std::size_t j = 0; j < conv.size(); ++j) {
          dv += col1[static_cast<std::size_t>(machines[conv[j]].node)] * inj[j];
        }
        const Cx e = e0 + dv;
        const Cx i1f = currents(e).first;
        double change = 0.0;
        for (std::size_t j = 0; j < conv.size(); ++j) {
          const auto& m = machines[conv[j]];
          const auto mn = static_cast<std::size_t>(m.node);
          Cx v = Cx {r.c, 0.0} - (col1[mn] * i1f);
          for (std::size_t k = 0; k < conv.size(); ++k) {
            v += zc[k][mn] * inj[k];
          }
          const double in_pu = m.sr_mva / sbase * (m.un_kv / m.ur_kv);
          const double du = std::max(0.0, r.c - std::abs(v));
          const double iq = std::min(m.k_dv * du, m.k) * in_pu;
          const Cx dir = std::abs(v) > 1e-9 ? v / std::abs(v) : Cx {1.0, 0.0};
          const Cx target = Cx {0.0, -1.0} * iq * dir;
          const Cx next = (0.5 * inj[j]) + (0.5 * target);
          change = std::max(change, std::abs(next - inj[j]));
          inj[j] = next;
        }
        if (change < opts.ibr_tol) {
          ++it;
          break;
        }
      }
      r.ibr_iterations = it;
      Cx dv {};
      for (std::size_t j = 0; j < conv.size(); ++j) {
        dv += col1[static_cast<std::size_t>(machines[conv[j]].node)] * inj[j];
      }
      e_total = e0 + dv;
      iph_total = currents(e_total).second;
    }
  }
  const double i_pf = std::max(0.0, iph_total - iph_volt);

  r.ikss_ka = iph_total * ibase * v_scale;
  r.ikss_pf_ka = i_pf * ibase * v_scale;
  r.ike_ka = earth_current(e_total) * ibase * v_scale;
  r.skss_mva = k_sqrt3 * r.un_kv * r.ikss_ka;

  // ---- peak: κ of the three-phase fault (§8.1, §9.2) ------------------
  double kappa = 0.0;
  if (opts.kappa == KappaMethod::c && !opts.nominal) {
    const Cx zc = Y1c->column(node)[nu];
    kappa = kappa_of(zc.real() / zc.imag() * fc_ratio());
  } else {
    const double kmax = r.un_kv <= 1.0 ? 1.8 : 2.0;
    kappa = std::min(1.15 * kappa_of(r.rx), kmax);
  }
  r.kappa = kappa;
  r.ip_ka = std::numbers::sqrt2 * ((kappa * iph_volt) + i_pf) * ibase * v_scale;

  // ---- breaking current I_b ------------------------------------------
  // meshed network: §9.1.2.3 eq. (75), each machine's reduction weighted
  // by its terminal voltage drop ΔU''_G / (c·U_n/√3); a radial network
  // (single-fed or multiple single-fed, §9.1.1 / §9.1.2.1): the partial
  // currents keep their own path, I_b = Σ μ_i·I''_k,i (eq. 70)
  const bool radial_fault = radial[nu] != 0;
  double ib = iph_volt;
  if (fault == FaultType::three_phase && !opts.nominal) {
    double minus = 0.0;
    for (std::size_t mi = 0; mi < machines.size(); ++mi) {
      const auto& m = machines[mi];
      if (m.kind != MachineKind::synchronous
          && m.kind != MachineKind::asynchronous)
      {
        continue;
      }
      const auto mn = static_cast<std::size_t>(m.node);
      if ((*L1)[mn] == 0) {
        continue;
      }
      const Cx y = machine_y(m, 1, /*peak=*/false, std::cmp_equal(mi, psu));
      if (y == Cx {}) {
        continue;
      }
      const Cx v = -col1[mn] * i1_volt;  // superposed node voltage
      const Cx ik = y * v;  // partial current of the machine [p.u.]
      const double ir = m.sr_mva / sbase * (m.un_kv / m.ur_kv);  // I_rG [p.u.]
      const double ratio = std::abs(ik) / ir;
      const double du =
          radial_fault ? r.c : std::abs(ik * (1.0 / y).imag());  // |j X·I|
      if (m.kind == MachineKind::synchronous) {
        minus += du / r.c * (1.0 - mu_factor(ratio, opts.tmin)) * std::abs(ik);
      } else {
        const double q =
            q_factor(m.p_rated / std::max(m.pole_pairs, 1), opts.tmin);
        minus +=
            du / r.c * (1.0 - (mu_factor(ratio, opts.tmin) * q)) * std::abs(ik);
      }
    }
    ib = std::max(0.0, iph_volt - minus);
  }
  r.ib_ka = (ib + i_pf) * ibase * v_scale;

  // ---- thermal equivalent I_th (§12, n = 1) ---------------------------
  const double m_fac = m_factor(kappa, f_hz, opts.tk);
  r.ith_ka = r.ikss_ka * std::sqrt(m_fac + 1.0);
  return r;
}

ShortCircuitModel::ShortCircuitModel(std::unique_ptr<Impl> impl)
    : m_impl_(std::move(impl))
{
}

ShortCircuitModel::~ShortCircuitModel() = default;

std::expected<std::unique_ptr<ShortCircuitModel>, std::string>
ShortCircuitModel::build(const NetworkCase& nc,
                         const ShortCircuitData& data,
                         const DynamicSystem* dyn,
                         const ScOptions& opts)
{
  auto impl = std::make_unique<Impl>();
  impl->opts = opts;
  impl->nc = &nc;
  impl->data = &data;
  if (auto r = impl->resolve(dyn); !r) {
    return std::unexpected(r.error());
  }
  if (auto r = impl->factor_set(impl->y1,
                                impl->y2,
                                impl->y0,
                                impl->y1c,
                                impl->live1,
                                impl->live0,
                                -1);
      !r)
  {
    return std::unexpected(r.error());
  }
  {
    // a component is a tree when its distinct branch node pairs number
    // one less than its nodes
    const auto nn = static_cast<std::size_t>(impl->nn);
    UnionFind uf(nn);
    std::set<std::pair<int, int>> pairs;
    for (const auto& st : impl->stamps(1, /*peak=*/false, -1)) {
      if (st.i != st.j) {
        pairs.emplace(std::min(st.i, st.j), std::max(st.i, st.j));
        uf.unite(st.i, st.j);
      }
    }
    std::vector<int> nodes(nn, 0);
    std::vector<int> edges(nn, 0);
    for (std::size_t i = 0; i < nn; ++i) {
      ++nodes[static_cast<std::size_t>(uf.find(static_cast<int>(i)))];
    }
    for (const auto& [a, b] : pairs) {
      ++edges[static_cast<std::size_t>(uf.find(a))];
    }
    impl->radial.assign(nn, 0);
    for (std::size_t i = 0; i < nn; ++i) {
      const auto r = static_cast<std::size_t>(uf.find(static_cast<int>(i)));
      impl->radial[i] = static_cast<char>(edges[r] + 1 == nodes[r]);
    }
  }
  return std::unique_ptr<ShortCircuitModel>(
      new ShortCircuitModel(std::move(impl)));
}

std::expected<ScBusResult, std::string> ShortCircuitModel::fault(
    Uid bus_uid, FaultType fault) const
{
  const auto it = m_impl_->bus_index.find(bus_uid);
  if (it == m_impl_->bus_index.end()) {
    return std::unexpected(
        std::format("bus {} is not in the network", bus_uid));
  }
  return m_impl_->fault_at(it->second, fault);
}

std::expected<std::vector<ScBusResult>, std::string>
ShortCircuitModel::fault_all(FaultType fault) const
{
  std::vector<ScBusResult> out;
  out.reserve(static_cast<std::size_t>(m_impl_->nb));
  for (int i = 0; i < m_impl_->nb; ++i) {
    if (m_impl_->un_kv[static_cast<std::size_t>(i)] <= 0.0) {
      continue;
    }
    auto r = m_impl_->fault_at(i, fault);
    if (!r) {
      return std::unexpected(r.error());
    }
    out.push_back(std::move(*r));
  }
  return out;
}

std::expected<ScrReport, std::string> ShortCircuitModel::scr() const
{
  const auto& im = *m_impl_;
  ScrReport rep;
  rep.escr_mode = im.opts.escr_mode;
  const double c = im.opts.nominal ? im.opts.scr_c : 1.0;
  // S''k at a bus of the plain network [MVA]
  const auto s_sc = [&](int bus) -> double
  {
    const int node = im.node_of_bus[static_cast<std::size_t>(bus)];
    if (im.live1[static_cast<std::size_t>(node)] == 0) {
      return 0.0;
    }
    const Cx z = im.y1.column(node)[static_cast<std::size_t>(node)];
    return c * im.sbase / std::abs(z);
  };
  std::unordered_map<int, std::size_t> poi_of_bus;
  std::unordered_map<Uid, std::size_t> machine_by_uid;
  for (std::size_t mi = 0; mi < im.machines.size(); ++mi) {
    const auto& m = im.machines[mi];
    machine_by_uid.try_emplace(m.uid, mi);
    if (m.kind != MachineKind::full_converter
        && m.kind != MachineKind::doubly_fed)
    {
      continue;
    }
    auto [it, fresh] = poi_of_bus.try_emplace(m.poi_bus, rep.pois.size());
    if (fresh) {
      const auto& b = im.nc->bus_array[static_cast<std::size_t>(m.poi_bus)];
      ScrPoi p {};
      p.bus = b.uid;
      p.name = b.name;
      p.un_kv = im.un_kv[static_cast<std::size_t>(m.poi_bus)];
      p.s_sc_mva = s_sc(m.poi_bus);
      // Q_sh: the net b_shunt of every bus on the POI's node (a zero-
      // impedance tie makes them one bus) at 1 p.u. [MVAr]
      const int poi_node = im.node_of_bus[static_cast<std::size_t>(m.poi_bus)];
      for (std::size_t bi = 0; bi < im.nc->bus_array.size(); ++bi) {
        if (im.node_of_bus[bi] == poi_node) {
          p.q_shunt_mvar += im.nc->bus_array[bi].b_shunt.value_or(0.0);
        }
      }
      rep.pois.push_back(std::move(p));
    }
    auto& p = rep.pois[it->second];
    p.p_mw += m.p_rated;
    p.machines.push_back(m.uid);
  }
  for (auto& p : rep.pois) {
    p.scr = p.p_mw > 0.0 ? p.s_sc_mva / p.p_mw : 0.0;
  }
  // MIIF_ij = |ΔU_i / ΔU_j| for a small reactive current step ΔI_j at
  // j: ΔU = Z·ΔI, so ΔU_i / ΔU_j = Z_ij / Z_jj (the impedance-matrix form
  // of the CIGRE TB 364 switched-shunt test, linear network)
  {
    std::vector<int> node(rep.pois.size(), -1);
    for (const auto& [bus, k] : poi_of_bus) {
      node[k] = im.node_of_bus[static_cast<std::size_t>(bus)];
    }
    for (std::size_t j = 0; j < rep.pois.size(); ++j) {
      const int nj = node[j];
      if (nj < 0 || im.live1[static_cast<std::size_t>(nj)] == 0) {
        continue;
      }
      const auto col = im.y1.column(nj);
      const double zjj = std::abs(col[static_cast<std::size_t>(nj)]);
      if (!(zjj > 0.0)) {
        continue;
      }
      for (std::size_t i = 0; i < rep.pois.size(); ++i) {
        if (i == j || node[i] < 0) {
          continue;
        }
        const double zij = std::abs(col[static_cast<std::size_t>(node[i])]);
        rep.pois[i].k_mw += (zij / zjj) * rep.pois[j].p_mw;
      }
    }
  }
  for (auto& p : rep.pois) {
    // CIGRE (default): (S''k − Q_sh) / P_r;
    // the AT IBR 2026 text S''k / (P_r + K) only when asked for
    if (im.opts.escr_mode == EscrMode::at_ibr_2026) {
      const double load = p.p_mw + p.k_mw;
      p.escr = load > 0.0 ? p.s_sc_mva / load : 0.0;
    } else {
      p.escr = p.p_mw > 0.0 ? (p.s_sc_mva - p.q_shunt_mvar) / p.p_mw : 0.0;
    }
    // CIGRE multi-infeed ESCR (TB 364): (S''k − Q_sh) / (P_r + K)
    {
      const double load = p.p_mw + p.k_mw;
      p.miescr = load > 0.0 ? (p.s_sc_mva - p.q_shunt_mvar) / load : 0.0;
    }
    const bool weak_scr = im.opts.scr_min > 0.0 && p.scr < im.opts.scr_min;
    const bool weak_escr = im.opts.escr_min > 0.0 && p.escr < im.opts.escr_min;
    p.compliant = !weak_scr && !weak_escr;
    if (!weak_escr && im.opts.escr_min > 0.0 && p.miescr < im.opts.escr_min) {
      rep.warnings.push_back(std::format(
          "POI {} '{}': multi-infeed MIESCR {:.3f} below {} while the ESCR "
          "{:.3f} ({}) passes: the neighbouring converters (K {:.2f} MW, "
          "CIGRE TB 364 MIIF) weaken the point and the plain ESCR "
          "overstates its strength",
          p.bus,
          p.name,
          p.miescr,
          im.opts.escr_min,
          p.escr,
          escr_mode_name(im.opts.escr_mode),
          p.k_mw));
    }
    if (!p.compliant) {
      rep.warnings.push_back(std::format(
          "POI {} '{}': SCR {:.3f} (min {}), ESCR {:.3f} ({}; min {}; Q_sh "
          "{:.2f} MVAr, K {:.2f} MW) below the AT IBR 2026 Art. 4-8 "
          "limits: a weak grid where the positive-sequence RMS model of a "
          "GFL converter is not reliable; an EMT study is recommended",
          p.bus,
          p.name,
          p.scr,
          im.opts.scr_min,
          p.escr,
          escr_mode_name(im.opts.escr_mode),
          im.opts.escr_min,
          p.q_shunt_mvar,
          p.k_mw));
    }
  }
  for (const auto& g : im.data->scr_group_array) {
    ScrGroupResult gr {};
    gr.uid = g.uid;
    gr.name = g.name;
    std::vector<std::size_t> members;
    if (g.machines.empty()) {
      for (std::size_t mi = 0; mi < im.machines.size(); ++mi) {
        const auto k = im.machines[mi].kind;
        if (k == MachineKind::full_converter || k == MachineKind::doubly_fed) {
          members.push_back(mi);
        }
      }
    } else {
      for (const Uid u : g.machines) {
        const auto it = machine_by_uid.find(u);
        if (it == machine_by_uid.end()) {
          return std::unexpected(std::format(
              "scr_group '{}': machine {} is not a converter source",
              g.name,
              u));
        }
        members.push_back(it->second);
      }
    }
    // WSCR (ERCOT): Σ S_i·P_i / (Σ P_i)²
    double num = 0.0;
    std::vector<int> pois;
    for (const auto mi : members) {
      const auto& m = im.machines[mi];
      gr.p_mw += m.p_rated;
      num += s_sc(m.poi_bus) * m.p_rated;
      if (std::ranges::find(pois, m.poi_bus) == pois.end()) {
        pois.push_back(m.poi_bus);
      }
    }
    gr.wscr = gr.p_mw > 0.0 ? num / (gr.p_mw * gr.p_mw) : 0.0;
    // CSCR: the POIs tied together, Z = 1 / (1ᵀ Z_G⁻¹ 1)
    const auto k = pois.size();
    std::vector<Cx> zg(k * k);
    bool dead = false;
    for (std::size_t j = 0; j < k; ++j) {
      const int nj = im.node_of_bus[static_cast<std::size_t>(pois[j])];
      if (im.live1[static_cast<std::size_t>(nj)] == 0) {
        dead = true;
        break;
      }
      const auto col = im.y1.column(nj);
      for (std::size_t i = 0; i < k; ++i) {
        zg[(i * k) + j] = col[static_cast<std::size_t>(
            im.node_of_bus[static_cast<std::size_t>(pois[i])])];
      }
    }
    if (!dead && k > 0) {
      // solve Z_G x = 1 by Gaussian elimination (k is small)
      std::vector<Cx> rhs(k, Cx {1.0, 0.0});
      for (std::size_t p = 0; p < k; ++p) {
        std::size_t piv = p;
        for (std::size_t i = p + 1; i < k; ++i) {
          if (std::abs(zg[(i * k) + p]) > std::abs(zg[(piv * k) + p])) {
            piv = i;
          }
        }
        if (piv != p) {
          for (std::size_t j = 0; j < k; ++j) {
            std::swap(zg[(p * k) + j], zg[(piv * k) + j]);
          }
          std::swap(rhs[p], rhs[piv]);
        }
        const Cx d = zg[(p * k) + p];
        for (std::size_t i = p + 1; i < k; ++i) {
          const Cx f = zg[(i * k) + p] / d;
          for (std::size_t j = p; j < k; ++j) {
            zg[(i * k) + j] -= f * zg[(p * k) + j];
          }
          rhs[i] -= f * rhs[p];
        }
      }
      for (std::size_t p = k; p-- > 0;) {
        Cx s = rhs[p];
        for (std::size_t j = p + 1; j < k; ++j) {
          s -= zg[(p * k) + j] * rhs[j];
        }
        rhs[p] = s / zg[(p * k) + p];
      }
      Cx ysum {};
      for (const auto& x : rhs) {
        ysum += x;
      }
      gr.cs_sc_mva = c * im.sbase * std::abs(ysum);
      gr.cscr = gr.p_mw > 0.0 ? gr.cs_sc_mva / gr.p_mw : 0.0;
    }
    for (const int b : pois) {
      gr.pois.push_back(im.nc->bus_array[static_cast<std::size_t>(b)].uid);
    }
    rep.groups.push_back(std::move(gr));
  }
  return rep;
}

std::complex<double> fault_shunt_impedance(FaultType f,
                                           const SequenceImpedance& z,
                                           std::complex<double> zf)
{
  switch (f) {
    case FaultType::three_phase:
      return zf;
    case FaultType::line_to_line:
      return z.z2 + zf;
    case FaultType::line_to_ground:
      if (!z.earth) {
        return Cx {k_inf, 0.0};
      }
      return z.z2 + z.z0 + (3.0 * zf);
    case FaultType::line_to_line_to_ground: {
      if (!z.earth) {
        return z.z2 + zf;
      }
      const Cx z0f = z.z0 + (3.0 * zf);
      return z.z2 * z0f / (z.z2 + z0f);
    }
  }
  return zf;
}

std::expected<std::unique_ptr<ShortCircuitModel>, std::string>
build_sequence_networks(const NetworkCase& nc,
                        const ShortCircuitData& data,
                        const DynamicSystem* dyn)
{
  return ShortCircuitModel::build(
      nc,
      data,
      dyn,
      ScOptions {.ibr = IbrMode::off, .nominal = true, .scr_c = 1.0});
}

std::expected<std::unique_ptr<ShortCircuitModel>, std::string>
build_sequence_networks(const NetworkCase& nc,
                        const ShortCircuitData& data,
                        const DynamicSystem* dyn,
                        std::vector<std::complex<double>> y2_shunt_by_bus)
{
  return ShortCircuitModel::build(
      nc,
      data,
      dyn,
      ScOptions {
          .ibr = IbrMode::off,
          .nominal = true,
          .scr_c = 1.0,
          .y2_shunt_by_bus = std::move(y2_shunt_by_bus),
      });
}

namespace
{

/// The energised branch of line @p line_uid (not a transformer).
std::expected<const Branch*, std::string> sc_line_branch(
    const ShortCircuitModel::Impl& im, Uid line_uid)
{
  const auto br = std::ranges::find_if(
      im.branches,
      [&](const Branch& b)
      {
        return im.nc->line_array[static_cast<std::size_t>(b.line)].uid
            == line_uid;
      });
  if (br == im.branches.end()) {
    return std::unexpected(std::format(
        "line {} is not an energised branch of the network", line_uid));
  }
  if (br->transformer) {
    return std::unexpected(
        std::format("line {} is a transformer: fault at its buses", line_uid));
  }
  return &*br;
}

}  // namespace

std::expected<SequenceImpedance, std::string>
ShortCircuitModel::sequence_impedance(Uid bus_uid) const
{
  const auto& im = *m_impl_;
  const auto it = im.bus_index.find(bus_uid);
  if (it == im.bus_index.end()) {
    return std::unexpected(
        std::format("bus {} is not in the network", bus_uid));
  }
  const int node = im.node_of_bus[static_cast<std::size_t>(it->second)];
  const auto nu = static_cast<std::size_t>(node);
  SequenceImpedance z;
  z.live = im.live1[nu] != 0;
  if (!z.live) {
    return z;
  }
  z.z1 = im.y1.column(node)[nu];
  z.z2 = im.y2.column(node)[nu];
  z.earth = im.live0[nu] != 0;
  if (z.earth) {
    z.z0 = im.y0.column(node)[nu];
  }
  return z;
}

std::expected<SequenceImpedance, std::string>
ShortCircuitModel::sequence_impedance_on_line(Uid line_uid, double alpha) const
{
  const auto& im = *m_impl_;
  if (std::isnan(alpha) || alpha < 0.0 || alpha > 1.0) {
    return std::unexpected(std::format("line point {} outside [0, 1]", alpha));
  }
  const auto found = sc_line_branch(im, line_uid);
  if (!found) {
    return std::unexpected(found.error());
  }
  const Branch* br = *found;
  const auto point = [&](const ComplexLu& y, Cx zl) -> Cx
  {
    const auto ca = y.column(br->a);
    const auto cb = y.column(br->b);
    const auto a = static_cast<std::size_t>(br->a);
    const auto b = static_cast<std::size_t>(br->b);
    const double u = 1.0 - alpha;
    return (u * u * ca[a]) + (alpha * alpha * cb[b]) + (2.0 * alpha * u * ca[b])
        + (alpha * u * zl);
  };
  SequenceImpedance z;
  const auto a = static_cast<std::size_t>(br->a);
  z.live = im.live1[a] != 0;
  if (!z.live) {
    return z;
  }
  z.z1 = point(im.y1, br->z1);
  z.z2 = point(im.y2, br->z1);
  z.earth = im.live0[a] != 0;
  if (z.earth) {
    z.z0 = point(im.y0, br->z0);
  }
  return z;
}

std::expected<std::complex<double>, std::string>
ShortCircuitModel::open_pole_impedance(Uid line_uid, int open_poles) const
{
  const auto& im = *m_impl_;
  if (open_poles != 1 && open_poles != 2) {
    return std::unexpected(
        std::format("{} open poles: 1 or 2 (3: a line trip)", open_poles));
  }
  const auto found = sc_line_branch(im, line_uid);
  if (!found) {
    return std::unexpected(found.error());
  }
  const Branch& br = **found;
  const Cx inf {k_inf, 0.0};
  const auto a = static_cast<std::size_t>(br.a);
  const auto b = static_cast<std::size_t>(br.b);
  if (im.live1[a] == 0) {
    return inf;  // no source: nothing flows anyway
  }
  // the impedance across the opening: the line's own z plus the rest of
  // the network between its ends (the line in parallel with the rest
  // gives Z_th, so z_rest = z·Z_th/(z − Z_th))
  const auto across = [&](const ComplexLu& y, Cx zl) -> Cx
  {
    const auto ca = y.column(br.a);
    const auto cb = y.column(br.b);
    const Cx zth = ca[a] + cb[b] - (2.0 * ca[b]);
    const Cx d = zl - zth;
    if (!(std::abs(d) > 1e-12 * std::abs(zl))) {
      return inf;  // the line is the only path between its ends
    }
    return zl * zl / d;
  };
  const Cx z2 = across(im.y2, br.z1);
  const Cx z0 =
      (im.live0[a] != 0 && im.live0[b] != 0) ? across(im.y0, br.z0) : inf;
  const bool f2 = std::isfinite(std::abs(z2));
  const bool f0 = std::isfinite(std::abs(z0));
  if (open_poles == 2) {
    return f2 && f0 ? z2 + z0 : inf;
  }
  if (!f2) {
    return f0 ? z0 : inf;
  }
  if (!f0) {
    return z2;
  }
  return z2 * z0 / (z2 + z0);
}

SequenceMatrix ShortCircuitModel::sequence_matrix(int seq) const
{
  const auto& im = *m_impl_;
  SequenceMatrix m;
  m.nodes = im.nn;
  m.node_of_bus = im.node_of_bus;
  for (const auto& s : im.stamps(seq, /*peak=*/false, -1)) {
    m.entries.push_back({.i = s.i, .j = s.j, .y = s.y});
  }
  return m;
}

const std::vector<std::string>& ShortCircuitModel::warnings() const noexcept
{
  return m_impl_->warnings;
}

}  // namespace gtopt::stab
