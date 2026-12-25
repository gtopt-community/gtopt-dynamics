// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      block_diagram_dae.cpp
 * @brief     Generic DAE device evaluating a declared block graph
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * Every expression below keeps the operation order of the hand-written
 * controllers it replaces (control_dae.cpp): the block-graph engine and
 * the legacy devices give identical trajectories bit for bit.  Change an
 * expression here and test_block_graph.cpp says so.
 */

#include <algorithm>
#include <array>
#include <atomic>
#include <cctype>
#include <charconv>
#include <cmath>
#include <expected>
#include <format>
#include <limits>
#include <numbers>
#include <ranges>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <gtopt_stability/models/block_diagram_dae.hpp>
#include <gtopt_stability/models/network_dae.hpp>
#include <spdlog/spdlog.h>

namespace gtopt::stab
{

namespace
{

double bd_z(std::span<const double> z, VarIdx i)
{
  return at(z, i);
}

double& bd_zr(std::span<double> z, VarIdx i)
{
  return at(z, i);
}

/// |V| of a bus and its partials (as control_dae.cpp's vmag).
struct BdVmag
{
  double m {}, dr {}, di {};
};

BdVmag bd_vmag(std::span<const double> z, const BusVars& bv)
{
  const double vr = bd_z(z, bv.vr);
  const double vi = bd_z(z, bv.vi);
  const double m = std::hypot(vr, vi);
  if (m <= 0.0) {
    return {.m = 0.0, .dr = 0.0, .di = 0.0};
  }
  return {.m = m, .dr = vr / m, .di = vi / m};
}

/// The limits of `cb` for a message: "[VMIN, VMAX] = [0, 1]" when a
/// limit is a field (named as the standards and PSS/E do, upper case),
/// else "[lo, hi]".
std::string bd_limits_text(const CompiledBlock& cb)
{
  const auto named = [](std::string_view t)
  { return !t.empty() && !t.starts_with('='); };
  if (!named(cb.vmin_text) && !named(cb.vmax_text)) {
    return std::format("[{}, {}]", cb.vmin, cb.vmax);
  }
  const auto name = [&](std::string_view t, double v)
  {
    if (!named(t)) {
      return std::format("{}", v);
    }
    std::string u {t};
    std::ranges::transform(u,
                           u.begin(),
                           [](unsigned char c)
                           { return static_cast<char>(std::toupper(c)); });
    return u;
  };
  return std::format("[{}, {}] = [{}, {}]",
                     name(cb.vmin_text, cb.vmin),
                     name(cb.vmax_text, cb.vmax),
                     cb.vmin,
                     cb.vmax);
}

/// NaN (a parameter not given) reads as `dflt`.
/// A non-windup state's initial value within its limits: a value
/// beyond a limit by round-off only (the load flow's last digits, e.g. a
/// valve at 0 computed as -1e-16) sits on the limit; further out it is
/// an error (the point is not a steady state of the device).
std::expected<double, std::string> bd_init_in_limits(const CompiledBlock& cb,
                                                     double v)
{
  constexpr double rel = 1e-9;
  const double tol =
      rel * std::max({1.0, std::abs(cb.vmin), std::abs(cb.vmax)});
  if (v > cb.vmax + tol || v < cb.vmin - tol) {
    return std::unexpected(std::format(
        "initial {} {} outside {}", cb.state, v, bd_limits_text(cb)));
  }
  return cb.vmin <= cb.vmax ? std::clamp(v, cb.vmin, cb.vmax) : v;
}

double bd_or(double v, double dflt) noexcept
{
  return std::isnan(v) ? dflt : v;
}

constexpr std::size_t k_par_k = 0;
constexpr std::size_t k_par_t = 1;
constexpr std::size_t k_par_ratio = 2;

/// Index of e1 in a kernel's parameters: the saturation kernel has no
/// ke, te in front.
std::size_t sat_offset(Kernel k) noexcept
{
  return k == Kernel::saturation ? 0 : 2;
}

// Output expressions of the feedthrough kernels with a state, shared by
// block_out and the evaluation program (one definition: the same bits).
double bd_lead_lag(double a, double x, double in) noexcept
{
  return ((1.0 - a) * x) + (a * in);
}

double bd_lead_lag_inc(double a, double x, double in) noexcept
{
  return x + (a * (in - x));
}

double bd_washout(double k, double t, double x, double in) noexcept
{
  return ((k * in) - x) / t;
}

double bd_washout_ff(double k_over_t, double x, double in) noexcept
{
  return k_over_t * (in - x);
}

/// Σ ± in_k in input order (minus(k): input k subtracted).
template<class Minus, class Value>
double bd_signed_sum(int n, Minus minus, Value value)
{
  double acc = 0.0;
  for (int k = 0; k < n; ++k) {
    const double v = value(k);
    acc = minus(k) ? acc - v : acc + v;
  }
  return acc;
}

bool bd_dynamic(Kernel k) noexcept
{
  switch (k) {
    case Kernel::lag:
    case Kernel::lead_lag:
    case Kernel::lead_lag_inc:
    case Kernel::washout:
    case Kernel::washout_ff:
    case Kernel::exciter_field:
    case Kernel::exciter_field_vl:
    case Kernel::integrator:
      return true;
    default:
      return false;
  }
}

}  // namespace

// ---- compile -------------------------------------------------------------

double graph_detail::parse_number(std::string_view s)
{
  double v = 0.0;
  const auto* b = s.data();
  const auto* e = s.data() + s.size();
  if (!s.empty() && *b == '+') {
    ++b;
  }
  const auto r = std::from_chars(b, e, v);
  if (r.ec != std::errc {} || r.ptr != e) {
    throw std::invalid_argument(std::format("not a number: '{}'", s));
  }
  return v;
}

std::string_view graph_detail::select_choice(const SignalDecl& in,
                                             std::string_view model,
                                             double value)
{
  const double k = std::round(value);
  if (k == value && k >= 1.0 && k <= static_cast<double>(in.choices.size())) {
    const auto c = in.choices[static_cast<std::size_t>(k) - 1];
    if (!c.empty()) {
      return c;
    }
  }
  std::string valid;
  for (std::size_t i = 0; i < in.choices.size(); ++i) {
    if (!in.choices[i].empty()) {
      valid += std::format(
          "{}{} ({})", valid.empty() ? "" : ", ", i + 1, in.choices[i]);
    }
  }
  throw std::invalid_argument(
      std::format("{} {} = {} is not supported (valid: {})",
                  model,
                  in.select,
                  value,
                  valid));
}

void graph_detail::finish_compile(std::span<const EdgeDecl> edges,
                                  CompiledGraph& cg)
{
  const auto block_of = [&cg](std::string_view id)
  {
    for (std::size_t b = 0; b < cg.blocks.size(); ++b) {
      if (cg.blocks[b].id == id) {
        return static_cast<int>(b);
      }
    }
    return -1;
  };
  for (auto& b : cg.blocks) {
    const auto a = kernel_info(b.kernel).arity;
    b.nin = a > 0 ? a : static_cast<int>(b.signs.size());
  }
  cg.output_block.assign(cg.outputs.size(), -1);
  for (const auto& e : edges) {
    GraphSource src {};
    if (const int s = signal_index(cg.inputs, e.from); s >= 0) {
      src = {.kind = GraphSource::Kind::input, .index = s};
    } else {
      src = {.kind = GraphSource::Kind::block,
             .index = block_of(split_port(e.from).block)};
    }
    if (const int o = signal_index(cg.outputs, e.to); o >= 0) {
      cg.output_block[static_cast<std::size_t>(o)] = src.index;
      continue;
    }
    const auto p = split_port(e.to);
    const int b = block_of(p.block);
    const int k = port_index(p.port);
    cg.blocks[static_cast<std::size_t>(b)].in[static_cast<std::size_t>(k)] =
        src;
  }
  // dependency order: a block after every feedthrough source it reads
  // (a source whose output is an unknown is a leaf)
  const auto leaf = [&cg](int b)
  {
    const auto& cb = cg.blocks[static_cast<std::size_t>(b)];
    return !kernel_info(cb.kernel).feedthrough
        || (cb.kernel == Kernel::sum && !cb.state.empty());
  };
  const std::size_t n = cg.blocks.size();
  std::vector<std::uint8_t> placed(n, 0);
  cg.topo.clear();
  while (cg.topo.size() < n) {
    bool progress = false;
    for (std::size_t b = 0; b < n; ++b) {
      if (placed[b] != 0) {
        continue;
      }
      const auto& cb = cg.blocks[b];
      bool ready = true;
      for (int k = 0; k < cb.nin; ++k) {
        const auto& s = cb.in[static_cast<std::size_t>(k)];
        if (s.kind == GraphSource::Kind::block && !leaf(s.index)
            && placed[static_cast<std::size_t>(s.index)] == 0)
        {
          ready = false;
        }
      }
      if (ready) {
        placed[b] = 1;
        cg.topo.push_back(static_cast<int>(b));
        progress = true;
      }
    }
    if (!progress) {
      throw std::logic_error(
          std::format("{}: algebraic loop in the block graph", cg.model));
    }
  }
}

// ---- device ----------------------------------------------------------------

void BlockDiagramDae::Lin::add(VarIdx c, double v)
{
  for (std::size_t i = 0; i < n; ++i) {
    if (col[i] == c) {
      val[i] += v;
      return;
    }
  }
  if (n == k_max_cols) {
    throw std::logic_error("block graph: too many columns in one row");
  }
  col[n] = c;
  val[n] = v;
  ++n;
}

double BlockDiagramDae::Lin::at(VarIdx c) const noexcept
{
  for (std::size_t i = 0; i < n; ++i) {
    if (col[i] == c) {
      return val[i];
    }
  }
  return 0.0;
}

BlockDiagramDae::BlockDiagramDae(const DaeContext& ctx,
                                 std::string name,
                                 CompiledGraph graph,
                                 SignalSource& source,
                                 BusFrequencyBank* freq)
    : m_ctx_(ctx)
    , m_name_(std::move(name))
    , m_g_(std::move(graph))
    , m_src_(source)
    , m_bus_(source.signal_bus())
{
  const std::size_t n = m_g_.blocks.size();
  m_out_unknown_.resize(n);
  for (std::size_t b = 0; b < n; ++b) {
    const auto& cb = m_g_.blocks[b];
    m_out_unknown_[b] = static_cast<std::uint8_t>(
        !kernel_info(cb.kernel).feedthrough
        || (cb.kernel == Kernel::sum && !cb.state.empty()));
  }
  m_var_.assign(n, MaybeVar {});
  m_nonwindup_.resize(n);
  m_clamp_.resize(n);
  m_sat_.assign(n, {0.0, 0.0});
  m_done_.assign(n, 0);
  m_var2_.assign(n, MaybeVar {});
  m_mode_.assign(n, {0, 0});
  for (std::size_t b = 0; b < n; ++b) {
    const auto& cb = m_g_.blocks[b];
    // pi: output clamp + integrator hold; any block with an output limit
    if (cb.kernel == Kernel::pi
        || (cb.kernel != Kernel::rate_limiter
            && cb.kernel != Kernel::rate_integrator
            && cb.limit == LimitKind::output))
    {
      m_clamp_[b].vmin = cb.vmin;
      m_clamp_[b].vmax = cb.vmax;
    } else if (cb.kernel == Kernel::rate_limiter) {  // on in − x
      m_clamp_[b].vmin = cb.par[0] * bd_or(cb.par[1], -1e30);
      m_clamp_[b].vmax = cb.par[0] * bd_or(cb.par[2], 1e30);
    } else if (cb.kernel == Kernel::rate_integrator) {  // rate, position
      m_clamp_[b].vmin = bd_or(cb.par[2], -1e30);
      m_clamp_[b].vmax = bd_or(cb.par[3], 1e30);
      m_nonwindup_[b].vmin = cb.vmin;
      m_nonwindup_[b].vmax = cb.vmax;
    } else if (cb.limit == LimitKind::nonwindup) {
      m_nonwindup_[b].vmin = cb.vmin;
      m_nonwindup_[b].vmax = cb.vmax;
    }
    if (cb.kernel == Kernel::exciter_field_vl && !(cb.par[k_par_t] > 0.0)) {
      throw std::invalid_argument(
          std::format("{} '{}': block '{}': exciter_field_vl needs te > 0",
                      m_g_.model,
                      m_name_,
                      cb.id));
    }
    if (cb.kernel == Kernel::exciter_field
        || cb.kernel == Kernel::exciter_field_vl
        || cb.kernel == Kernel::saturation)
    {
      // quadratic SE through (E1, SE1), (E2, SE2) (as Ieeet1Dae)
      const std::size_t o = sat_offset(cb.kernel);
      const auto [qa, qb] = quadratic_saturation(bd_or(cb.par[o], 0.0),
                                                 bd_or(cb.par[o + 1], 0.0),
                                                 bd_or(cb.par[o + 2], 0.0),
                                                 bd_or(cb.par[o + 3], 0.0));
      m_sat_[b] = {qa, qb};
    }
  }
  for (std::size_t b = 0; b < n; ++b) {
    const int bi = static_cast<int>(b);
    if (generic(m_g_.blocks[b].kernel)) {
      gen_check(bi);
    }
    if (const int c = block_roots(bi); c > 0) {
      m_root_blocks_.emplace_back(bi, m_num_roots_);
      m_num_roots_ += c;
    }
  }
  m_in_.resize(m_g_.inputs.size());
  for (std::size_t i = 0; i < m_g_.inputs.size(); ++i) {
    const auto ep = m_g_.input_endpoint[i];
    auto& in = m_in_[i];
    const auto [scope, sig] = split_endpoint(ep);
    const bool own = scope == m_src_.signal_scope();
    // init, and an init_fallback slot until a producer drives it
    if (ep == "init"
        || (ep.starts_with("slot.") && m_g_.inputs[i].init_fallback))
    {
      in.kind = InputKind::init;
    } else if ((own && (sig == "vt_re" || sig == "vt_im"))
               || ep.starts_with("slot.") || ep == "const")
    {
      // bound later: the bus voltage in declare, a slot in connect_input;
      // a const with a value (.param) is that value
      in.kind = InputKind::zero;
      if ((ep == "const" || ep.starts_with("slot."))
          && !std::isnan(m_g_.input_param[i]))
      {
        in.value = m_g_.input_param[i];
      }
    } else if (ep == "system.sbase") {
      // a constant: the system MVA base (p.u. of bus.* / branch.*)
      in.kind = InputKind::zero;
      in.value = m_ctx_.s_base;
    } else if (own && sig == "mbase") {
      // a constant: the MVA base of the source
      in.kind = InputKind::zero;
      in.value = m_src_.signal_mbase();
      if (!(in.value > 0.0)) {
        throw std::invalid_argument(
            std::format("{} '{}': input '{}' reads {}, but the {} {} '{}' "
                        "has no MVA base",
                        m_g_.model,
                        m_name_,
                        m_g_.inputs[i].id,
                        ep,
                        m_src_.signal_model(),
                        m_src_.signal_scope(),
                        m_src_.signal_name()));
      }
    } else if (own && sig == "vt") {
      in.kind = InputKind::vt;
      in.bus = m_bus_;
    } else if (ep == "bus.v") {
      in.kind = InputKind::vt;
      in.bus = bus_of_input(i);
    } else if (ep == "bus.vr" || ep == "bus.vi") {
      in.kind = InputKind::zero;  // bound in declare (the bus unknowns)
    } else if (ep.starts_with("branch.")) {
      const int k = i < m_g_.input_branch.size() ? m_g_.input_branch[i] : -1;
      if (m_g_.network == nullptr || k < 0) {
        throw std::invalid_argument(
            std::format("{} '{}': input '{}' reads {}, but no branch is "
                        "resolved for it",
                        m_g_.model,
                        m_name_,
                        m_g_.inputs[i].id,
                        ep));
      }
      in.kind = InputKind::branch;
      in.branch = k;
      in.from = m_g_.input_branch_from[i] != 0;
      constexpr std::array<std::string_view, 4> k_what {"p", "q", "ir", "ii"};
      in.value =
          static_cast<double>(std::ranges::find(k_what, sig) - k_what.begin());
    } else if (own) {
      const int id = m_src_.find_signal(sig);
      if (id < 0) {
        throw std::invalid_argument(std::format(
            "{} '{}': unknown input source '{}'", m_g_.model, m_name_, ep));
      }
      if (!m_src_.has_signal(id)) {
        throw std::invalid_argument(
            std::format("{} '{}': input '{}' reads {}, which the {} {} "
                        "'{}' does not have",
                        m_g_.model,
                        m_name_,
                        m_g_.inputs[i].id,
                        ep,
                        m_src_.signal_model(),
                        m_src_.signal_scope(),
                        m_src_.signal_name()));
      }
      in.src = &m_src_;
      in.sig = id;
      // an unknown of the source: bound in declare (declared by then)
      in.kind =
          m_src_.signal_is_unknown(id) ? InputKind::zero : InputKind::source;
    } else if (ep == "bus.f" || ep == "bus.df") {
      const double tf = m_g_.input_param[i];
      if (!(tf > 0.0)) {
        throw std::invalid_argument(std::format(
            "{} '{}': the bus frequency filter of input '{}' needs T > 0 "
            "(got {})",
            m_g_.model,
            m_name_,
            m_g_.inputs[i].id,
            tf));
      }
      if (freq == nullptr) {
        throw std::invalid_argument(
            std::format("{} '{}': input '{}' reads {}, but no bus-frequency "
                        "devices are available here",
                        m_g_.model,
                        m_name_,
                        m_g_.inputs[i].id,
                        ep));
      }
      in.kind = InputKind::bus_f;
      in.value = ep == "bus.f" ? 1.0 : 0.0;
      in.meter = &freq->get(bus_of_input(i), tf);
    } else {
      throw std::invalid_argument(std::format(
          "{} '{}': unknown input source '{}'", m_g_.model, m_name_, ep));
    }
  }
  m_sink_.assign(m_g_.outputs.size(), -1);
  for (std::size_t o = 0; o < m_g_.outputs.size(); ++o) {
    const auto ep = m_g_.outputs[o].endpoint;
    if (ep.starts_with("slot.")) {
      continue;
    }
    const auto [scope, sig] = split_endpoint(ep);
    const int id = scope == m_src_.signal_scope() ? m_src_.find_sink(sig) : -1;
    if (id < 0) {
      throw std::invalid_argument(std::format(
          "{} '{}': unknown output sink '{}'", m_g_.model, m_name_, ep));
    }
    m_sink_[o] = id;
  }
}

bool BlockDiagramDae::output_is_unknown(int b) const noexcept
{
  return m_out_unknown_[static_cast<std::size_t>(b)] != 0;
}

bool BlockDiagramDae::limited(int b) const noexcept
{
  const auto& cb = m_g_.blocks[static_cast<std::size_t>(b)];
  return cb.limit == LimitKind::nonwindup
      && cb.kernel != Kernel::exciter_field_vl  // tracks its bound instead
      && !m_nonwindup_[static_cast<std::size_t>(b)].free();
}

double BlockDiagramDae::lead_ratio(int b) const noexcept
{
  const auto& p = m_g_.blocks[static_cast<std::size_t>(b)].par;
  if (!std::isnan(p[k_par_ratio])) {
    return p[k_par_ratio];
  }
  // T2 = 0 (an algebraic state, x = in): the lead-lag is absent (T1 = T2
  // = 0, PSS/E's "no lead-lag", e.g. ESST1A TC1 = TB1 = 0), a unit gain;
  // T1/T2 would be 0/0 = NaN.  T2 = 0 < T1 is improper and rejected by
  // the validators.
  return p[1] == 0.0 ? 1.0 : p[0] / p[1];
}

std::pair<double, double> BlockDiagramDae::saturation(int b,
                                                      double e) const noexcept
{
  const auto& cb = m_g_.blocks[static_cast<std::size_t>(b)];
  const auto& p = cb.par;
  const std::size_t o = sat_offset(cb.kernel) + 4;  // sat_a, sat_b
  if (!std::isnan(p[o]) && !std::isnan(p[o + 1])) {  // A·exp(B·Efd)
    const double se = p[o] * std::exp(p[o + 1] * e);
    return {se, p[o + 1] * se};
  }
  const auto [sa, sb] = m_sat_[static_cast<std::size_t>(b)];
  return quadratic_saturation_at(e, sa, sb);
}

void BlockDiagramDae::declare(DaeProblem& problem)
{
  for (std::size_t b = 0; b < m_g_.blocks.size(); ++b) {
    const auto& cb = m_g_.blocks[b];
    if (cb.state.empty()) {
      continue;
    }
    std::string var = std::format("{}.{}", m_name_, cb.state);
    if (generic(cb.kernel)) {
      const int bi = static_cast<int>(b);
      const double m0 = gen_mass(bi, 0);
      m_var_[b] =
          problem.add_var(std::move(var),
                          m0 > 0.0 ? VarKind::differential : VarKind::algebraic,
                          m0);
      if (cb.kernel == Kernel::lead_lag2) {
        const double m1 = gen_mass(bi, 1);
        m_var2_[b] = problem.add_var(
            std::format("{}.{}_d", m_name_, cb.state),
            m1 > 0.0 ? VarKind::differential : VarKind::algebraic,
            m1);
      }
      continue;
    }
    if (cb.kernel == Kernel::exciter_field_vl) {
      // VE: an algebraic output (= the bound exactly while clamped);
      // its dynamics live in the differential companion s (mass TE)
      m_var_[b] = problem.add_var(std::move(var), VarKind::algebraic);
      m_var2_[b] = problem.add_var(std::format("{}.{}_s", m_name_, cb.state),
                                   VarKind::differential,
                                   cb.par[k_par_t]);
      continue;
    }
    if (bd_dynamic(cb.kernel)) {
      const double mass = cb.kernel == Kernel::integrator
          ? bd_or(cb.par[k_par_t], 1.0)
          : cb.par[k_par_t];
      m_var_[b] = problem.add_var(
          std::move(var),
          mass > 0.0 ? VarKind::differential : VarKind::algebraic,
          mass);
    } else {
      m_var_[b] = problem.add_var(std::move(var), VarKind::algebraic);
    }
  }
  // characteristic scales of the states (VarScaling::nominal)
  const auto sc = graph_scales(m_g_);
  for (std::size_t b = 0; b < m_g_.blocks.size(); ++b) {
    if (m_var_[b]) {
      problem.set_var_scale(m_var_[b].value(), sc.x1[b]);
    }
    if (m_var2_[b]) {
      problem.set_var_scale(m_var2_[b].value(), sc.x2[b]);
    }
  }
  m_overshoot_blocks_.clear();
  m_bound_ops_.clear();
  for (std::size_t b = 0; b < m_g_.blocks.size(); ++b) {
    const auto& cb = m_g_.blocks[b];
    const bool rect = cb.kernel == Kernel::rectifier_fex
        || cb.kernel == Kernel::rectifier_efd;
    const bool bounded = cb.kernel == Kernel::exciter_field_vl
        || cb.kernel == Kernel::pi || cb.kernel == Kernel::pi_vl
        || cb.kernel == Kernel::limiter || cb.limit == LimitKind::nonwindup;
    if (!rect && !(m_var_[b] && bounded)) {
      continue;
    }
    // an unknown within constant limits: checked from a compact list
    const bool own_limits = cb.kernel != Kernel::exciter_field_vl
        && cb.kernel != Kernel::pi && cb.kernel != Kernel::pi_vl && !rect;
    if (own_limits && cb.kernel == Kernel::limiter) {
      m_bound_ops_.push_back({.var = m_var_[b].value(),
                              .lo = m_clamp_[b].vmin,
                              .hi = m_clamp_[b].vmax,
                              .clamp = static_cast<int>(b)});
    } else if (own_limits) {  // non-windup
      m_bound_ops_.push_back(
          {.var = m_var_[b].value(), .lo = cb.vmin, .hi = cb.vmax});
    } else {
      m_overshoot_blocks_.push_back(static_cast<int>(b));
    }
  }
  const auto& bv = m_ctx_.bus_vars(m_bus_);
  for (std::size_t i = 0; i < m_g_.inputs.size(); ++i) {
    const auto [scope, sig] = split_endpoint(m_g_.input_endpoint[i]);
    if (m_g_.input_endpoint[i] == "bus.vr"
        || m_g_.input_endpoint[i] == "bus.vi")
    {
      const auto& mb = m_ctx_.bus_vars(bus_of_input(i));
      m_in_[i] = {.kind = InputKind::var,
                  .var = m_g_.input_endpoint[i] == "bus.vr" ? mb.vr : mb.vi};
      continue;
    }
    if (scope != m_src_.signal_scope()) {
      continue;
    }
    if (sig == "vt_re") {
      m_in_[i] = {.kind = InputKind::var, .var = bv.vr};
    } else if (sig == "vt_im") {
      m_in_[i] = {.kind = InputKind::var, .var = bv.vi};
    } else if (m_in_[i].src != nullptr
               && m_in_[i].src->signal_is_unknown(m_in_[i].sig))
    {
      m_in_[i] = {.kind = InputKind::var,
                  .var = m_in_[i].src->signal_var(m_in_[i].sig).value()};
    }
  }
  build_program();
  for (std::size_t o = 0; o < m_g_.outputs.size(); ++o) {
    if (m_sink_[o] < 0) {
      continue;
    }
    const MaybeVar var = output_var(m_g_.outputs[o].id);
    if (!var) {
      continue;  // graph_ok: device-bound outputs come from state blocks
    }
    if (!m_src_.connect_sink(m_sink_[o], var.value())) {
      throw std::invalid_argument(
          std::format("{} '{}': {} of the {} '{}' already has a driver",
                      m_g_.model,
                      m_name_,
                      m_g_.outputs[o].endpoint,
                      m_src_.signal_scope(),
                      m_src_.signal_name()));
    }
  }
}

MaybeVar BlockDiagramDae::output_var(std::string_view id) const
{
  const int o = graph_detail::signal_index(m_g_.outputs, id);
  if (o < 0) {
    return {};
  }
  const int b = m_g_.output_block[static_cast<std::size_t>(o)];
  return b >= 0 && output_is_unknown(b) ? var_of(static_cast<std::size_t>(b))
                                        : MaybeVar {};
}

bool BlockDiagramDae::connect_input(std::string_view id,
                                    VarIdx var,
                                    const BlockDiagramDae* producer)
{
  const int i = graph_detail::signal_index(m_g_.inputs, id);
  if (i < 0
      || !m_g_.inputs[static_cast<std::size_t>(i)].endpoint.starts_with(
          "slot."))
  {
    return false;
  }
  const bool fallback = m_g_.inputs[static_cast<std::size_t>(i)].init_fallback;
  m_in_[static_cast<std::size_t>(i)] = {
      .kind = InputKind::var,
      .var = var,
      .solve_at_init = fallback,
      .producer = producer,
  };
  forget_kept_rows();
  return true;
}

bool BlockDiagramDae::input_driven(std::string_view id) const
{
  const int i = graph_detail::signal_index(m_g_.inputs, id);
  if (i < 0) {
    return false;
  }
  const auto& in = m_in_[static_cast<std::size_t>(i)];
  return in.kind == InputKind::var || in.solve_at_init;
}

void BlockDiagramDae::set_input_gain(std::string_view id, double gain)
{
  const int i = graph_detail::signal_index(m_g_.inputs, id);
  if (i >= 0) {
    m_in_[static_cast<std::size_t>(i)].gain = gain;
    forget_kept_rows();
  }
}

bool BlockDiagramDae::add_consumer(std::string_view out_id,
                                   BlockDiagramDae& cons,
                                   std::string_view in_id)
{
  const int o = graph_detail::signal_index(m_g_.outputs, out_id);
  if (o < 0) {
    return false;
  }
  // the consumer's gain is set at this device's initialisation
  m_consumers_.push_back(
      {.out = static_cast<std::size_t>(o), .dev = &cons, .in = in_id});
  return true;
}

std::expected<void, std::string> BlockDiagramDae::consumer_targets()
{
  // in place, scratch kept: no allocation per point after the first
  // initialisation (Simulation::rebind)
  auto& target = m_out_target_;
  target.assign(m_g_.outputs.size(), std::numeric_limits<double>::quiet_NaN());
  auto& cs = m_consumer_scratch_;
  auto& v = m_consumer_values_;
  for (std::size_t o = 0; o < m_g_.outputs.size(); ++o) {
    cs.clear();
    for (const auto& c : m_consumers_) {
      if (c.out == o) {
        cs.push_back(&c);
      }
    }
    if (cs.empty()) {
      continue;
    }
    // the values the consumers solved at their initialisation
    v.clear();
    double sum = 0.0;
    double vmax = 0.0;
    for (const auto* c : cs) {
      v.push_back(c->dev->init_value(c->in));
      sum += v.back();
      vmax = std::max(vmax, std::abs(v.back()));
    }
    const auto names = [&]
    {
      std::string s;
      for (std::size_t k = 0; k < cs.size(); ++k) {
        s += std::format("{}{} '{}' {} = {:.9g}",
                         k == 0 ? "" : ", ",
                         cs[k]->dev->model(),
                         cs[k]->dev->name(),
                         cs[k]->in,
                         v[k]);
      }
      return s;
    };
    const double tol = 1e-8 * std::max(1.0, vmax);
    if (!m_share_init_) {
      for (const double vk : v) {
        if (std::abs(vk - v.front()) > tol) {
          return std::unexpected(std::format(
              "{} '{}': its consumers need different initial {} (share "
              "\"equal\"): {}",
              m_g_.model,
              m_name_,
              m_g_.outputs[o].id,
              names()));
        }
      }
      target[o] = v.front();
      for (const auto* c : cs) {
        c->dev->set_input_gain(c->in, 1.0);
      }
      continue;
    }
    const double mean = sum / static_cast<double>(v.size());
    if (vmax <= tol * 1e-4) {  // all zero: an equal split of 0
      target[o] = 0.0;
      for (const auto* c : cs) {
        c->dev->set_input_gain(c->in, 1.0);
      }
      continue;
    }
    if (std::abs(mean) <= tol) {
      return std::unexpected(
          std::format("{} '{}': its consumers' initial {} sum to 0 (share "
                      "\"init\" needs a non-zero total): {}",
                      m_g_.model,
                      m_name_,
                      m_g_.outputs[o].id,
                      names()));
    }
    target[o] = mean;
    for (std::size_t k = 0; k < cs.size(); ++k) {
      cs[k]->dev->set_input_gain(cs[k]->in, v[k] / mean);
    }
  }
  return {};
}

double BlockDiagramDae::init_value(std::string_view id) const
{
  const int i = graph_detail::signal_index(m_g_.inputs, id);
  return i < 0 ? std::numeric_limits<double>::quiet_NaN()
               : m_in_[static_cast<std::size_t>(i)].value;
}

double BlockDiagramDae::block_input(std::span<const double> z,
                                    std::string_view block,
                                    int port) const
{
  for (std::size_t b = 0; b < m_g_.blocks.size(); ++b) {
    const auto& cb = m_g_.blocks[b];
    if (cb.id == block) {
      return port >= 0 && port < cb.nin
          ? in_value(z, static_cast<int>(b), port)
          : std::numeric_limits<double>::quiet_NaN();
    }
  }
  return std::numeric_limits<double>::quiet_NaN();
}

std::optional<double> BlockDiagramDae::reference(std::string_view ref) const
{
  const int i = graph_detail::signal_index(m_g_.inputs, ref);
  if (i < 0 || m_in_[static_cast<std::size_t>(i)].kind != InputKind::init) {
    return std::nullopt;
  }
  return m_in_[static_cast<std::size_t>(i)].value;
}

std::expected<void, std::string> BlockDiagramDae::set_reference(
    std::string_view ref, double value)
{
  const int i = graph_detail::signal_index(m_g_.inputs, ref);
  if (i < 0 || m_in_[static_cast<std::size_t>(i)].kind != InputKind::init) {
    return DaeDevice::set_reference(ref, value);
  }
  m_in_[static_cast<std::size_t>(i)].value = value;
  sync_inputs();
  return {};
}

std::expected<void, std::string> resolve_buses(
    CompiledGraph& cg, const std::function<int(Uid)>& bus_index)
{
  cg.input_bus.assign(cg.inputs.size(), -1);
  for (std::size_t i = 0; i < cg.inputs.size(); ++i) {
    const double u = i < cg.input_bus_uid.size()
        ? cg.input_bus_uid[i]
        : std::numeric_limits<double>::quiet_NaN();
    if (std::isnan(u) || u == 0.0) {
      continue;  // the bus of the bound device
    }
    if (!bus_index) {
      return std::unexpected(
          std::format("input '{}' measures bus uid {}, but no buses are "
                      "available here",
                      cg.inputs[i].id,
                      u));
    }
    const int b =
        (u > 0.0 && u == std::floor(u)) ? bus_index(static_cast<Uid>(u)) : -1;
    if (b < 0) {
      return std::unexpected(std::format(
          "input '{}' measures bus uid {}, which is not a bus of the case",
          cg.inputs[i].id,
          u));
    }
    cg.input_bus[i] = b;
  }
  return {};
}

std::expected<void, std::string> resolve_branches(
    CompiledGraph& cg,
    const std::function<int(Uid)>& branch_index,
    const NetworkDae* network)
{
  cg.network = network;
  cg.input_branch.assign(cg.inputs.size(), -1);
  cg.input_branch_from.assign(cg.inputs.size(), 1);
  for (std::size_t i = 0; i < cg.inputs.size(); ++i) {
    const double u = i < cg.input_branch_uid.size()
        ? cg.input_branch_uid[i]
        : std::numeric_limits<double>::quiet_NaN();
    if (std::isnan(u)) {
      continue;
    }
    if (!branch_index || network == nullptr) {
      return std::unexpected(
          std::format("input '{}' measures line uid {}, but no branches are "
                      "available here",
                      cg.inputs[i].id,
                      u));
    }
    const int k = (u > 0.0 && u == std::floor(u))
        ? branch_index(static_cast<Uid>(u))
        : -1;
    if (k < 0) {
      return std::unexpected(std::format(
          "input '{}' measures line uid {}, which is not a line of the case",
          cg.inputs[i].id,
          u));
    }
    const int end = i < cg.input_bus.size() ? cg.input_bus[i] : -1;
    const auto& br = network->branch(k);
    if (end >= 0 && end != br.from && end != br.to) {
      return std::unexpected(
          std::format("input '{}' measures line uid {} at bus uid {}, which "
                      "is not one of its ends",
                      cg.inputs[i].id,
                      u,
                      cg.input_bus_uid[i]));
    }
    cg.input_branch[i] = k;
    cg.input_branch_from[i] = end < 0 || end == br.from ? 1 : 0;
  }
  return {};
}

// ---- evaluation ------------------------------------------------------------

double BlockDiagramDae::input_value(std::span<const double> z, int i) const
{
  const auto& in = m_in_[static_cast<std::size_t>(i)];
  switch (in.kind) {
    case InputKind::vt:
      return bd_vmag(z, m_ctx_.bus_vars(in.bus)).m;
    case InputKind::var:
      // a slot signal (another device's output) is 0 at the steady state
      // being initialised: that device is initialised later -- unless it
      // is initialised already (an excitation limiter, built first)
      if (m_initializing_
          && m_g_.inputs[static_cast<std::size_t>(i)].endpoint.starts_with(
              "slot.")
          && (in.producer == nullptr || !in.producer->initialized()))
      {
        return 0.0;
      }
      return bd_z(z, in.var) * in.gain;
    case InputKind::init:
      return in.value;
    case InputKind::source: {
      const auto v = in.src->signal_value(in.sig, z, m_initializing_);
      return v ? v->value : 0.0;
    }
    case InputKind::bus_f:
      return in.value + in.meter->deviation(z).value;
    case InputKind::branch:
      return branch_meas(z, in).value;
    case InputKind::zero:
      return in.value;  // 0, or the value of a const / mbase input
  }
  return 0.0;
}

void BlockDiagramDae::input_grad(std::span<const double> z,
                                 const InputBinding& in,
                                 double scale,
                                 Lin& row) const
{
  if (in.kind == InputKind::source) {
    const auto v = in.src->signal_value(in.sig, z, m_initializing_);
    if (v) {
      for (std::size_t i = 0; i < v->n; ++i) {
        row.add(v->col[i], scale * v->d[i]);
      }
    }
    return;
  }
  if (in.kind == InputKind::branch) {
    const auto m = branch_meas(z, in);
    for (std::size_t i = 0; i < m.col.size(); ++i) {
      row.add(m.col[i], scale * m.d[i]);
    }
    return;
  }
  // bus_f: the shared measurement
  const auto m = in.meter->deviation(z);
  for (std::size_t i = 0; i < m.n; ++i) {
    row.add(m.col[i], scale * m.d[i]);
  }
}

BlockDiagramDae::BranchMeas BlockDiagramDae::branch_meas(
    std::span<const double> z, const InputBinding& in) const
{
  // S = V·conj(I) into the branch at the end, I = y_own·V + y_other·V_o:
  // P = Vr·Ir + Vi·Ii, Q = Vi·Ir − Vr·Ii; dI/dVr = y, dI/dVi = j·y
  const auto e = m_g_.network->branch_end(in.branch, in.from, z);
  const auto& bo = m_ctx_.bus_vars(e.own);
  const auto& bt = m_ctx_.bus_vars(e.other);
  const Complex j {0.0, 1.0};
  const std::array<Complex, 4> di {
      e.y_own, j * e.y_own, e.y_other, j * e.y_other};
  const std::array<Complex, 4> dv {
      Complex {1.0, 0.0}, j, Complex {}, Complex {}};
  BranchMeas m {.col = {bo.vr, bo.vi, bt.vr, bt.vi}};
  const int what = static_cast<int>(in.value);
  const auto quantity = [&](Complex v, Complex i)
  {
    switch (what) {
      case 0:
        return (v.real() * i.real()) + (v.imag() * i.imag());
      case 1:
        return (v.imag() * i.real()) - (v.real() * i.imag());
      case 2:
        return i.real();
      default:
        return i.imag();
    }
  };
  m.value = quantity(e.v, e.i);
  for (std::size_t k = 0; k < 4; ++k) {
    // bilinear in (V, I): d = q(dV, I) + q(V, dI); Ir / Ii: linear in I
    m.d[k] = what >= 2 ? quantity(Complex {}, di[k])
                       : quantity(dv[k], e.i) + quantity(e.v, di[k]);
  }
  return m;
}

double BlockDiagramDae::source_value(std::span<const double> z,
                                     const GraphSource& s) const
{
  if (m_vals_ != nullptr) {  // inside residual / roots: the values
    const std::int32_t a = m_operand_[slot_of(s)];
    return a >= 0 ? z[static_cast<std::size_t>(a)]
                  : m_vals_[static_cast<std::size_t>(-1 - a)];
  }
  return s.kind == GraphSource::Kind::input ? input_value(z, s.index)
                                            : block_out(z, s.index);
}

double BlockDiagramDae::block_expr(std::span<const double> z, int b) const
{
  const auto& cb = m_g_.blocks[static_cast<std::size_t>(b)];
  const auto in = [&](int k)
  { return source_value(z, cb.in[static_cast<std::size_t>(k)]); };
  switch (cb.kernel) {
    case Kernel::sum:
      return bd_signed_sum(
          cb.nin,
          [&](int k) { return cb.signs[static_cast<std::size_t>(k)] != '+'; },
          in);
    case Kernel::limiter:
      return in(0);
    default:
      return block_out(z, b);
  }
}

double BlockDiagramDae::block_out(std::span<const double> z, int b) const
{
  if (output_is_unknown(b)) {
    return bd_z(z, var_of(static_cast<std::size_t>(b)));
  }
  const auto& cb = m_g_.blocks[static_cast<std::size_t>(b)];
  const auto in = [&] { return source_value(z, cb.in[0]); };
  const auto& p = cb.par;
  switch (cb.kernel) {
    case Kernel::sum:
      return block_expr(z, b);
    case Kernel::gain:
      return p[k_par_k] * in();
    case Kernel::gain_inv:
      return in() / p[0];
    case Kernel::lead_lag:
      return bd_lead_lag(
          lead_ratio(b), bd_z(z, var_of(static_cast<std::size_t>(b))), in());
    case Kernel::lead_lag_inc:
      return bd_lead_lag_inc(
          lead_ratio(b), bd_z(z, var_of(static_cast<std::size_t>(b))), in());
    case Kernel::washout:
      return bd_washout(p[k_par_k],
                        p[k_par_t],
                        bd_z(z, var_of(static_cast<std::size_t>(b))),
                        in());
    case Kernel::washout_ff:
      return bd_washout_ff(p[k_par_k] / p[k_par_t],
                           bd_z(z, var_of(static_cast<std::size_t>(b))),
                           in());
    default:
      if (generic(cb.kernel)) {
        return gen_out(z, b, nullptr);
      }
      break;
  }
  throw std::logic_error("block_out: kernel without feedthrough");
}

double BlockDiagramDae::lag_drive(std::span<const double> z, int b) const
{
  const auto& cb = m_g_.blocks[static_cast<std::size_t>(b)];
  const double k = bd_or(cb.par[k_par_k], 1.0);
  if (cb.kernel == Kernel::integrator) {
    return k * source_value(z, cb.in[0]);
  }
  return (k * source_value(z, cb.in[0]))
      - bd_z(z, var_of(static_cast<std::size_t>(b)));
}

std::expected<double, std::string> BlockDiagramDae::init_from_value(
    std::span<double> z, int b)
{
  const int from = m_g_.blocks[static_cast<std::size_t>(b)].x0_from;
  if (from < 0) {
    return 0.0;
  }
  if (auto r = init_forward(z, from); !r) {  // no-op when already solved
    return std::unexpected(std::move(r.error()));
  }
  return block_out(z, from);
}

double BlockDiagramDae::vl_upper(std::span<const double> z, int b) const
{
  const auto& cb = m_g_.blocks[static_cast<std::size_t>(b)];
  return std::max(std::min(source_value(z, cb.in[1]), cb.vmax), cb.vmin);
}

double BlockDiagramDae::vl_drive(std::span<const double> z, int b) const
{
  const auto& cb = m_g_.blocks[static_cast<std::size_t>(b)];
  const double x = bd_z(z, var_of(static_cast<std::size_t>(b)));
  const auto [se, dse] = saturation(b, x);
  return source_value(z, cb.in[0]) - ((cb.par[0] + se) * x);
}

double BlockDiagramDae::vl_bound(std::span<const double> z,
                                 int b,
                                 int mode) const
{
  return mode > 0 ? vl_upper(z, b)
                  : m_g_.blocks[static_cast<std::size_t>(b)].vmin;
}

double BlockDiagramDae::vl_release(std::span<const double> z,
                                   int b,
                                   int mode) const
{
  // clamped: release when the free motion f / TE leaves the bound,
  // i.e. falls below (upper) or rises above (lower) the bound's slope,
  // measured by the 1 ms follower s: slope ≈ κ (bound − s)
  const auto bi = static_cast<std::size_t>(b);
  const auto& cb = m_g_.blocks[bi];
  const double te = cb.par[k_par_t];
  const double s_ = bd_z(z, m_var2_[bi].value());
  const double g =
      vl_drive(z, b) - (te * k_vl_track * (vl_bound(z, b, mode) - s_));
  return mode > 0 ? g : -g;
}

void BlockDiagramDae::vl_jacobian(std::span<const double> z,
                                  int b,
                                  JacobianSink& jac) const
{
  // one pattern in every mode: every entry always emitted (0 when it does
  // not act), so the Jacobian structure never changes
  const auto bi = static_cast<std::size_t>(b);
  const auto& cb = m_g_.blocks[bi];
  const auto& p = cb.par;
  const VarIdx x = var_of(bi);
  const VarIdx sv = m_var2_[bi].value();
  const int mode = m_nonwindup_[bi].mode;
  const double kap = k_vl_track * p[k_par_t];
  const double u = source_value(z, cb.in[1]);
  const bool up_live = mode > 0 && u > cb.vmin && u < cb.vmax;
  // the VE row: VE − s (free) or VE − bound (clamped)
  {
    Lin row {};
    std::array<double, k_graph_max_blocks> adj_out {};
    std::array<bool, k_graph_max_blocks> touched {};
    row.add(x, 1.0);
    row.add(sv, mode == 0 ? -1.0 : 0.0);
    reverse_source(z, cb.in[1], up_live ? -1.0 : 0.0, row, adj_out, touched);
    propagate(z, adj_out, touched, row);
    for (std::size_t i = 0; i < row.n; ++i) {
      jac.add_unsymmetric(eq_of(x), row.col[i], row.val[i]);
    }
  }
  // the s row: (KE + SE(s)) s − in (free) or κ TE (s − bound) (clamped)
  {
    Lin row {};
    std::array<double, k_graph_max_blocks> adj_out {};
    std::array<bool, k_graph_max_blocks> touched {};
    double ds = kap;
    if (mode == 0) {
      const double e = bd_z(z, sv);
      const auto [se, dse] = saturation(b, e);
      ds = p[0] + se + (dse * e);
    }
    row.add(sv, ds);
    reverse_source(z, cb.in[0], mode == 0 ? -1.0 : 0.0, row, adj_out, touched);
    reverse_source(z, cb.in[1], up_live ? -kap : 0.0, row, adj_out, touched);
    propagate(z, adj_out, touched, row);
    for (std::size_t i = 0; i < row.n; ++i) {
      jac.add_unsymmetric(eq_of(sv), row.col[i], row.val[i]);
    }
  }
}

/// While alive, source_value reads the values filled by fill_values (the
/// evaluation of one z); always reset, also when a kernel throws.
class BlockDiagramDae::ValueScope
{
public:
  ValueScope(const BlockDiagramDae& d,
             std::span<const double> z,
             std::span<double> v,
             std::span<const Op> steps)
      : m_d_(d)
  {
    try {
      m_d_.fill_values(z, v, steps);
    } catch (...) {
      m_d_.m_vals_ = nullptr;
      throw;
    }
  }
  ValueScope(const ValueScope&) = delete;
  ValueScope(ValueScope&&) = delete;
  ValueScope& operator=(const ValueScope&) = delete;
  ValueScope& operator=(ValueScope&&) = delete;
  ~ValueScope() { m_d_.m_vals_ = nullptr; }

private:
  const BlockDiagramDae& m_d_;
};

void BlockDiagramDae::build_program()
{
  forget_kept_rows();
  m_prog_.clear();
  m_prog_in_.clear();
  const std::size_t ni = m_g_.inputs.size();
  const std::size_t nslots = ni + m_g_.blocks.size();
  if (nslots > std::numeric_limits<std::uint16_t>::max()) {
    throw std::invalid_argument(
        std::format("{} '{}': too many signals", m_g_.model, m_name_));
  }
  const auto in_slot = [](std::size_t slot)
  { return -1 - static_cast<std::int32_t>(slot); };
  // operands: unknown block outputs and measured unknown inputs read z
  // (a slot input reads 0 while initialising: through input_value)
  m_operand_.resize(nslots);
  for (std::size_t i = 0; i < ni; ++i) {
    const auto& in = m_in_[i];
    m_operand_[i] = in.kind == InputKind::var
            && !m_g_.inputs[i].endpoint.starts_with("slot.")
        ? static_cast<std::int32_t>(in.var.pos())
        : in_slot(i);
  }
  for (std::size_t bi = 0; bi < m_g_.blocks.size(); ++bi) {
    const MaybeVar mx = m_var_[bi];
    m_operand_[ni + bi] = mx && output_is_unknown(static_cast<int>(bi))
        ? static_cast<std::int32_t>(mx.value().pos())
        : in_slot(ni + bi);
  }
  const auto operand = [&](const GraphSource& s)
  { return m_operand_[slot_of(s)]; };
  // a sum's operands and sign mask
  const auto sum_inputs = [&](const CompiledBlock& cb, Op& op)
  {
    op.nin = static_cast<std::uint8_t>(cb.nin);
    op.in = static_cast<std::int32_t>(m_prog_in_.size());
    for (int k = 0; k < cb.nin; ++k) {
      const auto kk = static_cast<std::size_t>(k);
      m_prog_in_.push_back(operand(cb.in[kk]));
      if (cb.signs[kk] != '+') {
        op.minus = static_cast<std::uint8_t>(op.minus | (1U << kk));
      }
    }
  };
  // value steps: the inputs not read from z
  for (std::size_t i = 0; i < ni; ++i) {
    if (m_operand_[i] >= 0) {
      continue;
    }
    const auto& in = m_in_[i];
    Op op {.out = static_cast<std::uint16_t>(i)};
    // a slot input may still be bound later (connect_input): input_value
    const bool slot_input = m_g_.inputs[i].endpoint.starts_with("slot.");
    if (slot_input) {
      op.code = OpCode::in_input;
    } else if (in.kind == InputKind::init || in.kind == InputKind::zero) {
      op.code = OpCode::in_const;  // c0: sync_inputs
    } else if (in.kind == InputKind::vt) {
      const auto& bv = m_ctx_.bus_vars(in.bus);
      op.code = OpCode::in_vt;
      op.var = bv.vr;
      op.in = static_cast<std::int32_t>(bv.vi.pos());
    }
    m_prog_.push_back(op);
  }
  // value steps: the feedthrough blocks in dependency order (the lead-lags
  // and washouts read their unknown; without one, the error of block_out)
  for (const int b : m_g_.topo) {
    const auto bi = static_cast<std::size_t>(b);
    if (m_operand_[ni + bi] >= 0) {
      continue;  // an unknown
    }
    const auto& cb = m_g_.blocks[bi];
    const auto& p = cb.par;
    const MaybeVar mx = m_var_[bi];
    Op op {
        .code = OpCode::block_out,
        .out = static_cast<std::uint16_t>(ni + bi),
        .in = operand(cb.in[0]),
    };
    if (output_is_unknown(b)) {  // without its unknown: block_out's error
      m_prog_.push_back(op);
      continue;
    }
    switch (cb.kernel) {
      case Kernel::gain:
        op.code = OpCode::gain;
        op.c0 = p[k_par_k];
        break;
      case Kernel::gain_inv:
        op.code = OpCode::gain_inv;
        op.c0 = p[0];
        break;
      case Kernel::lead_lag:
      case Kernel::lead_lag_inc:
        if (mx) {
          op.code = cb.kernel == Kernel::lead_lag ? OpCode::lead_lag
                                                  : OpCode::lead_lag_inc;
          op.c0 = lead_ratio(b);
          op.var = mx.value();
        }
        break;
      case Kernel::washout:
        if (mx) {
          op.code = OpCode::washout;
          op.c0 = p[k_par_k];
          op.c1 = p[k_par_t];
          op.var = mx.value();
        }
        break;
      case Kernel::washout_ff:
        if (mx) {
          op.code = OpCode::washout_ff;
          op.c0 = p[k_par_k] / p[k_par_t];
          op.var = mx.value();
        }
        break;
      case Kernel::sum:
        op.code = OpCode::sum;
        sum_inputs(cb, op);
        break;
      default:
        break;  // block_out
    }
    m_prog_.push_back(op);
  }
  m_prog_values_ = m_prog_.size();
  // row steps, block order (the order of the unknowns)
  for (std::size_t bi = 0; bi < m_g_.blocks.size(); ++bi) {
    const MaybeVar mx = m_var_[bi];
    if (!mx) {
      continue;
    }
    const auto& cb = m_g_.blocks[bi];
    const auto& p = cb.par;
    Op op {
        .code = OpCode::row_block,
        .out = static_cast<std::uint16_t>(bi),
        .in = operand(cb.in[0]),
        .var = mx.value(),
    };
    switch (cb.kernel) {
      case Kernel::lag:
      case Kernel::integrator:
        op.code =
            cb.kernel == Kernel::lag ? OpCode::row_lag : OpCode::row_integrator;
        op.c0 = bd_or(p[k_par_k], 1.0);
        op.may_limit = cb.limit == LimitKind::nonwindup;
        break;
      case Kernel::lead_lag:
      case Kernel::lead_lag_inc:
      case Kernel::washout_ff:
        op.code = OpCode::row_x_in;
        break;
      case Kernel::washout:
        op.code = OpCode::row_washout;
        op.c0 = p[k_par_k];
        break;
      case Kernel::limiter:
        op.code = OpCode::row_limiter;
        break;
      case Kernel::sum:
        op.code = OpCode::row_sum;
        sum_inputs(cb, op);
        break;
      case Kernel::rate_integrator:
        if (!m_var2_[bi]) {
          op.code = OpCode::row_rate_integrator;
          op.c0 = bd_or(p[0], 1.0);
        }
        break;
      default:
        break;  // row_block
    }
    m_prog_.push_back(op);
  }
  build_root_program();
  m_vals_heap_.assign(nslots > k_stack_values ? nslots : 0, 0.0);
  sync_inputs();
}

void BlockDiagramDae::build_root_program()
{
  const std::size_t ni = m_g_.inputs.size();
  m_root_ops_.clear();
  m_root_prog_.clear();
  // the slots roots() reads: the inputs of its blocks, then backward
  // through the value steps that compute them
  std::vector<std::uint8_t> need(m_operand_.size(), 0);
  const auto mark = [&](const GraphSource& s)
  {
    if (s.index >= 0) {
      need[slot_of(s)] = 1;
    }
  };
  for (const auto& [b, first] : m_root_blocks_) {
    const auto bi = static_cast<std::size_t>(b);
    const auto& cb = m_g_.blocks[bi];
    RootOp op {
        .block = static_cast<std::uint16_t>(b),
        .first = static_cast<std::uint16_t>(first),
    };
    if (cb.kernel == Kernel::rate_integrator && m_var_[bi]
        && cb.in[0].index >= 0)
    {
      op.rate_integrator = true;
      op.in = m_operand_[slot_of(cb.in[0])];
      op.var = m_var_[bi].value();
      op.k = bd_or(cb.par[0], 1.0);
    }
    m_root_ops_.push_back(op);
    for (int k = 0; k < cb.nin; ++k) {
      mark(cb.in[static_cast<std::size_t>(k)]);
    }
  }
  for (std::size_t s = m_prog_values_; s-- > 0;) {
    const Op& op = m_prog_[s];
    if (need[op.out] == 0 || op.out < ni) {
      continue;
    }
    const auto& cb = m_g_.blocks[op.out - ni];
    for (int k = 0; k < cb.nin; ++k) {
      mark(cb.in[static_cast<std::size_t>(k)]);
    }
  }
  for (std::size_t s = 0; s < m_prog_values_; ++s) {
    if (need[m_prog_[s].out] != 0) {
      m_root_prog_.push_back(m_prog_[s]);
    }
  }
}

void BlockDiagramDae::sync_inputs() noexcept
{
  for (auto* prog : {&m_prog_, &m_root_prog_}) {
    for (auto& op : *prog) {
      if (op.code == OpCode::in_const) {
        op.c0 = m_in_[op.out].value;
      }
    }
  }
}

namespace
{

/// An operand of the evaluation program (BlockDiagramDae::Op).
double bd_operand(std::span<const double> z,
                  std::span<const double> v,
                  std::int32_t a) noexcept
{
  return a >= 0 ? z[static_cast<std::size_t>(a)]
                : v[static_cast<std::size_t>(-1 - a)];
}

}  // namespace

double BlockDiagramDae::prog_sum(std::span<const double> z,
                                 std::span<const double> v,
                                 const Op& op) const
{
  const auto base = static_cast<std::size_t>(op.in);
  const unsigned minus = op.minus;
  return bd_signed_sum(
      op.nin,
      [&](int k) { return ((minus >> static_cast<unsigned>(k)) & 1U) != 0U; },
      [&](int k)
      {
        return bd_operand(z, v, m_prog_in_[base + static_cast<std::size_t>(k)]);
      });
}

void BlockDiagramDae::fill_values(std::span<const double> z,
                                  std::span<double> v,
                                  std::span<const Op> steps) const
{
  const auto rd = [&](std::int32_t a) { return bd_operand(z, v, a); };
  if (m_initializing_) {
    // the init inputs move while initialising, slot inputs read 0
    for (std::size_t i = 0; i < m_g_.inputs.size(); ++i) {
      v[i] = input_value(z, static_cast<int>(i));
    }
  }
  // from here source_value reads v: a step reads only earlier slots
  m_vals_ = v.data();
  for (const Op& op : steps) {
    double& out = v[op.out];
    switch (op.code) {
      case OpCode::in_const:
      case OpCode::in_vt:
      case OpCode::in_input:
        if (m_initializing_) {
          break;  // filled above
        }
        if (op.code == OpCode::in_const) {
          out = op.c0;
        } else if (op.code == OpCode::in_vt) {
          out = bd_vmag(z,
                        BusVars {
                            .vr = op.var,
                            .vi = VarIdx {op.in},
                        })
                    .m;
        } else {
          out = input_value(z, op.out);
        }
        break;
      case OpCode::gain:
        out = op.c0 * rd(op.in);
        break;
      case OpCode::gain_inv:
        out = rd(op.in) / op.c0;
        break;
      case OpCode::lead_lag:
        out = bd_lead_lag(op.c0, bd_z(z, op.var), rd(op.in));
        break;
      case OpCode::lead_lag_inc:
        out = bd_lead_lag_inc(op.c0, bd_z(z, op.var), rd(op.in));
        break;
      case OpCode::washout:
        out = bd_washout(op.c0, op.c1, bd_z(z, op.var), rd(op.in));
        break;
      case OpCode::washout_ff:
        out = bd_washout_ff(op.c0, bd_z(z, op.var), rd(op.in));
        break;
      case OpCode::sum:
        out = prog_sum(z, v, op);
        break;
      default:  // block_out
        out = block_out(
            z, static_cast<int>(op.out) - static_cast<int>(m_g_.inputs.size()));
        break;
    }
  }
}

std::span<double> BlockDiagramDae::value_array(
    std::array<double, k_stack_values>& stack) const
{
  const std::size_t nslots = m_operand_.size();
  return nslots <= stack.size() ? std::span<double>(stack).first(nslots)
                                : std::span<double>(m_vals_heap_);
}

void BlockDiagramDae::residual(double /*t*/,
                               std::span<const double> z,
                               std::span<double> phi) const
{
  // every slot is written by fill_values before it is read
  // NOLINTNEXTLINE(cppcoreguidelines-pro-type-member-init): never read unset
  std::array<double, k_stack_values> stack;
  const std::span<double> v = value_array(stack);
  const ValueScope scope(
      *this, z, v, std::span<const Op>(m_prog_).first(m_prog_values_));
  const auto rd = [&](std::int32_t a) { return bd_operand(z, v, a); };
  for (std::size_t s = m_prog_values_; s < m_prog_.size(); ++s) {
    const Op& op = m_prog_[s];
    if (op.code == OpCode::row_block) {
      residual_block(z, op.out, phi);
      continue;
    }
    double& r = row(phi, eq_of(op.var));
    const double xv = bd_z(z, op.var);
    switch (op.code) {
      case OpCode::row_lag:
        if (!op.may_limit || m_nonwindup_[op.out].free()) {
          r += xv - (op.c0 * rd(op.in));
        }
        break;
      case OpCode::row_integrator:
        if (!op.may_limit || m_nonwindup_[op.out].free()) {
          r += -(op.c0 * rd(op.in));
        }
        break;
      case OpCode::row_x_in:
        r += xv - rd(op.in);
        break;
      case OpCode::row_washout:
        r += xv - (op.c0 * rd(op.in));
        break;
      case OpCode::row_limiter:
        r += xv - m_clamp_[op.out].out(rd(op.in));
        break;
      case OpCode::row_rate_integrator:
        r += m_nonwindup_[op.out].free()
            ? rate_integrator_row(m_clamp_[op.out], op.c0, rd(op.in), nullptr)
            : 0.0;
        break;
      default:  // row_sum
        r += xv - prog_sum(z, v, op);
        break;
    }
  }
}

void BlockDiagramDae::residual_block(std::span<const double> z,
                                     int b,
                                     std::span<double> phi) const
{
  const auto bi = static_cast<std::size_t>(b);
  const auto& cb = m_g_.blocks[bi];
  const auto& p = cb.par;
  const VarIdx x = var_of(bi);
  double& r = row(phi, eq_of(x));
  const double xv = bd_z(z, x);
  switch (cb.kernel) {
    case Kernel::exciter_field: {
      const auto [se, dse] = saturation(b, xv);
      r += ((p[0] + se) * xv) - source_value(z, cb.in[0]);
      break;
    }
    case Kernel::exciter_field_vl: {
      // free: VE = s, TE s' = in − (KE + SE(s)) s; clamped: VE = bound
      // (exact) and s follows the bound in 1 ms, only to measure the
      // bound's slope for the release test
      const int mode = m_nonwindup_[bi].mode;
      const VarIdx sv = m_var2_[bi].value();
      const double s_ = bd_z(z, sv);
      double& rs = row(phi, eq_of(sv));
      if (mode == 0) {
        const auto [se, dse] = saturation(b, s_);
        r += xv - s_;
        rs += ((p[0] + se) * s_) - source_value(z, cb.in[0]);
      } else {
        const double bound = vl_bound(z, b, mode);
        r += xv - bound;
        rs += k_vl_track * p[k_par_t] * (s_ - bound);
      }
      break;
    }
    default:
      if (generic(cb.kernel)) {
        r += gen_row(z, b, 0, nullptr);
        if (const MaybeVar x2 = m_var2_[bi]; x2) {
          row(phi, eq_of(x2.value())) += gen_row(z, b, 1, nullptr);
        }
      }
      break;
  }
}

// ---- Jacobian --------------------------------------------------------------

void BlockDiagramDae::reverse_source(
    std::span<const double> z,
    const GraphSource& s,
    double adj,
    Lin& row,
    std::array<double, k_graph_max_blocks>& adj_out,
    std::array<bool, k_graph_max_blocks>& touched) const
{
  if (s.kind == GraphSource::Kind::block) {
    const auto c = static_cast<std::size_t>(s.index);
    if (output_is_unknown(s.index)) {
      row.add(var_of(c), adj);
    } else {
      adj_out[c] = touched[c] ? adj_out[c] + adj : adj;
      touched[c] = true;
    }
    return;
  }
  const auto& in = m_in_[static_cast<std::size_t>(s.index)];
  if (in.kind == InputKind::vt) {
    const auto& bv = m_ctx_.bus_vars(in.bus);
    const auto v = bd_vmag(z, bv);
    row.add(bv.vr, adj * v.dr);
    row.add(bv.vi, adj * v.di);
  } else if (in.kind == InputKind::var) {
    row.add(in.var, adj * in.gain);
  } else if (in.kind == InputKind::source || in.kind == InputKind::bus_f
             || in.kind == InputKind::branch)
  {
    input_grad(z, in, adj, row);
  }
}

void BlockDiagramDae::reverse_row(std::span<const double> z,
                                  int b,
                                  Lin& row) const
{
  const auto bi = static_cast<std::size_t>(b);
  const auto& cb = m_g_.blocks[bi];
  const auto& p = cb.par;
  const VarIdx x = var_of(bi);
  double dx = 1.0;
  double din = -1.0;
  switch (cb.kernel) {
    case Kernel::lag:
      din = -bd_or(p[k_par_k], 1.0);
      break;
    case Kernel::integrator:
      dx = 0.0;  // kept in the pattern (the diagonal of a mass row)
      din = -bd_or(p[k_par_k], 1.0);
      break;
    case Kernel::washout:
      din = -p[k_par_k];
      break;
    case Kernel::exciter_field: {
      const double e = bd_z(z, x);
      const auto [se, dse] = saturation(b, e);
      dx = p[0] + se + (dse * e);
      break;
    }
    default:
      break;
  }
  row.add(x, dx);
  std::array<double, k_graph_max_blocks> adj_out {};
  std::array<bool, k_graph_max_blocks> touched {};
  reverse_source(z, cb.in[0], din, row, adj_out, touched);
  propagate(z, adj_out, touched, row);
}

void BlockDiagramDae::propagate(std::span<const double> z,
                                std::array<double, k_graph_max_blocks>& adj_out,
                                std::array<bool, k_graph_max_blocks>& touched,
                                Lin& row) const
{
  for (const int ci : std::views::reverse(m_g_.topo)) {
    const auto c = static_cast<std::size_t>(ci);
    if (!touched[c]) {
      continue;
    }
    const double a = adj_out[c];
    const auto& cc = m_g_.blocks[c];
    const auto& q = cc.par;
    switch (cc.kernel) {
      case Kernel::sum:
        for (int k = 0; k < cc.nin; ++k) {
          const auto kk = static_cast<std::size_t>(k);
          reverse_source(z,
                         cc.in[kk],
                         cc.signs[kk] == '+' ? a : -a,
                         row,
                         adj_out,
                         touched);
        }
        break;
      case Kernel::gain:
        reverse_source(z, cc.in[0], a * q[k_par_k], row, adj_out, touched);
        break;
      case Kernel::gain_inv:
        reverse_source(z, cc.in[0], a / q[0], row, adj_out, touched);
        break;
      case Kernel::lead_lag:
      case Kernel::lead_lag_inc: {
        const double r = lead_ratio(ci);
        row.add(var_of(c), a * (1.0 - r));
        reverse_source(z, cc.in[0], a * r, row, adj_out, touched);
        break;
      }
      case Kernel::washout:
        reverse_source(
            z, cc.in[0], (a * q[k_par_k]) / q[k_par_t], row, adj_out, touched);
        row.add(var_of(c), -(a / q[k_par_t]));
        break;
      case Kernel::washout_ff: {
        const double g = (a * q[k_par_k]) / q[k_par_t];
        reverse_source(z, cc.in[0], g, row, adj_out, touched);
        row.add(var_of(c), -g);
        break;
      }
      default:
        if (generic(cc.kernel)) {
          Partials d {};
          (void)gen_out(z, ci, &d);
          for (int k = 0; k < cc.nin; ++k) {
            const auto kk = static_cast<std::size_t>(k);
            reverse_source(z, cc.in[kk], a * d.in[kk], row, adj_out, touched);
          }
          if (const MaybeVar x1 = m_var_[c]; x1) {
            row.add(x1.value(), a * d.x1);
          }
          if (const MaybeVar x2 = m_var2_[c]; x2) {
            row.add(x2.value(), a * d.x2);
          }
        }
        break;
    }
  }
}

void BlockDiagramDae::tangent_of_source(std::span<const double> z,
                                        const GraphSource& s,
                                        Lin& t) const
{
  if (s.kind == GraphSource::Kind::block) {
    if (output_is_unknown(s.index)) {
      t.add(var_of(static_cast<std::size_t>(s.index)), 1.0);
    } else {
      tangent_of_block(z, s.index, t);
    }
    return;
  }
  const auto& in = m_in_[static_cast<std::size_t>(s.index)];
  if (in.kind == InputKind::vt) {
    const auto& bv = m_ctx_.bus_vars(in.bus);
    const auto v = bd_vmag(z, bv);
    t.add(bv.vr, v.dr);
    t.add(bv.vi, v.di);
  } else if (in.kind == InputKind::var) {
    t.add(in.var, in.gain);
  } else if (in.kind == InputKind::source || in.kind == InputKind::bus_f
             || in.kind == InputKind::branch)
  {
    input_grad(z, in, 1.0, t);
  }
}

void BlockDiagramDae::tangent_of_block(std::span<const double> z,
                                       int b,
                                       Lin& t) const
{
  const auto bi = static_cast<std::size_t>(b);
  const auto& cb = m_g_.blocks[bi];
  const auto& p = cb.par;
  if (generic(cb.kernel)) {
    Partials d {};
    (void)gen_out(z, b, &d);
    for (int k = 0; k < cb.nin; ++k) {
      const auto kk = static_cast<std::size_t>(k);
      Lin tk {};
      tangent_of_source(z, cb.in[kk], tk);
      for (std::size_t i = 0; i < tk.n; ++i) {
        t.add(tk.col[i], d.in[kk] * tk.val[i]);
      }
    }
    if (const MaybeVar x1 = m_var_[bi]; x1) {
      t.add(x1.value(), d.x1);
    }
    if (const MaybeVar x2 = m_var2_[bi]; x2) {
      t.add(x2.value(), d.x2);
    }
    return;
  }
  if (cb.kernel == Kernel::sum) {
    std::array<Lin, 8> tin {};
    Lin cols {};
    for (int k = 0; k < cb.nin; ++k) {
      const auto kk = static_cast<std::size_t>(k);
      tangent_of_source(z, cb.in[kk], tin[kk]);
      for (std::size_t i = 0; i < tin[kk].n; ++i) {
        cols.add(tin[kk].col[i], 0.0);
      }
    }
    for (std::size_t i = 0; i < cols.n; ++i) {
      const VarIdx c = cols.col[i];
      double acc = 0.0;
      for (int k = 0; k < cb.nin; ++k) {
        const auto kk = static_cast<std::size_t>(k);
        const double v = tin[kk].at(c);
        acc = cb.signs[kk] == '+' ? acc + v : acc - v;
      }
      t.add(c, acc);
    }
    return;
  }
  Lin tin {};
  tangent_of_source(z, cb.in[0], tin);
  const MaybeVar x = m_var_[bi];
  Lin cols {};
  if (x) {
    cols.add(x.value(), 0.0);
  }
  for (std::size_t i = 0; i < tin.n; ++i) {
    cols.add(tin.col[i], 0.0);
  }
  for (std::size_t i = 0; i < cols.n; ++i) {
    const VarIdx c = cols.col[i];
    const double ti = tin.at(c);
    const double tx = x == c ? 1.0 : 0.0;
    double v = 0.0;
    switch (cb.kernel) {
      case Kernel::gain:
        v = p[k_par_k] * ti;
        break;
      case Kernel::gain_inv:
        v = ti / p[0];
        break;
      case Kernel::lead_lag: {
        const double a = lead_ratio(b);
        v = ((1.0 - a) * tx) + (a * ti);
        break;
      }
      case Kernel::lead_lag_inc: {
        const double a = lead_ratio(b);
        v = tx + (a * (ti - tx));
        break;
      }
      case Kernel::washout:
        v = ((p[k_par_k] / p[k_par_t]) * ti) + ((-1.0 / p[k_par_t]) * tx);
        break;
      case Kernel::washout_ff:
        v = (p[k_par_k] / p[k_par_t]) * (ti - tx);
        break;
      default:
        throw std::logic_error("tangent_of_block: no feedthrough");
    }
    t.add(c, v);
  }
}

void BlockDiagramDae::jacobian_row(std::span<const double> z,
                                   int b,
                                   int r,
                                   Lin& row) const
{
  const auto bi = static_cast<std::size_t>(b);
  const auto& cb = m_g_.blocks[bi];
  if (generic(cb.kernel)) {
    gen_jacobian_row(z, b, r, row);
    return;
  }
  if (bd_dynamic(cb.kernel)) {
    reverse_row(z, b, row);
    if (limited(b)) {  // x' = 0: the row is empty (same pattern)
      std::fill_n(row.val.begin(), row.n, 0.0);
    }
    return;
  }
  Lin tan {};
  if (cb.kernel == Kernel::sum) {
    tangent_of_block(z, b, tan);
  } else {
    tangent_of_source(z, cb.in[0], tan);
  }
  const bool on = cb.kernel != Kernel::limiter
      || m_clamp_[bi].passes(source_value(z, cb.in[0]));
  row.add(var_of(bi), 1.0);
  for (std::size_t i = 0; i < tan.n; ++i) {
    row.add(tan.col[i], on ? -tan.val[i] : 0.0);
  }
}

namespace
{

/// A clip: linear, with a slope that also depends on where its input is
/// (`clip_slopes`).
bool bd_clip(Kernel k) noexcept
{
  switch (k) {
    case Kernel::limiter:
    case Kernel::var_clamp:
    case Kernel::pi:
    case Kernel::pi_vl:
    case Kernel::rate_limiter:
    case Kernel::rate_integrator:
      return true;
    default:
      return false;
  }
}

/// The partials of a feedthrough block depend on its parameters, its mode
/// and, for a clip, its slope only (gen_out, propagate, tangent_of_block).
bool bd_linear_output(Kernel k) noexcept
{
  switch (k) {
    case Kernel::sum:
    case Kernel::gain:
    case Kernel::gain_inv:
    case Kernel::lead_lag:
    case Kernel::lead_lag_inc:
    case Kernel::washout:
    case Kernel::washout_ff:
    case Kernel::max_gate:
    case Kernel::min_gate:
    case Kernel::select_switch:
    case Kernel::deadband:
    case Kernel::table:
    case Kernel::lead_lag2:
    case Kernel::var_clamp:
    case Kernel::pi:
    case Kernel::pi_vl:
      return true;
    default:  // products, quotients, powers, saturation
      return false;
  }
}

/// The same for the rows of a block with an unknown (reverse_row,
/// gen_row).
bool bd_linear_row(Kernel k) noexcept
{
  switch (k) {
    case Kernel::sum:
    case Kernel::lag:
    case Kernel::integrator:
    case Kernel::lead_lag:
    case Kernel::lead_lag_inc:
    case Kernel::washout:
    case Kernel::washout_ff:
    case Kernel::pi:
    case Kernel::freeze_integrator:
    case Kernel::timer:
    case Kernel::lag_freeze:
    case Kernel::lead_lag2:
    case Kernel::limiter:
    case Kernel::pi_vl:
    case Kernel::rate_limiter:
    case Kernel::rate_integrator:
      return true;
    default:
      return false;
  }
}

}  // namespace

BlockDiagramDae::ClipSlopes BlockDiagramDae::clip_slopes(
    std::span<const double> z, int b) const
{
  const auto bi = static_cast<std::size_t>(b);
  const auto& cb = m_g_.blocks[bi];
  ClipSlopes s {};
  if (cb.kernel == Kernel::limiter) {
    s[0] = m_clamp_[bi].passes(source_value(z, cb.in[0])) ? 1.0 : 0.0;
    return s;
  }
  const auto store = [&](std::size_t at, const Partials& d)
  {
    s[at] = d.in[0];
    s[at + 1] = d.in[1];
    s[at + 2] = d.in[2];
    s[at + 3] = d.x1;
  };
  if (bd_linear_output(cb.kernel)) {
    Partials d {};
    (void)gen_out(z, b, &d);
    store(0, d);
  }
  if (m_var_[bi] && bd_linear_row(cb.kernel)) {
    Partials d {};
    (void)gen_row(z, b, 0, &d);
    store(4, d);
  }
  return s;
}

void BlockDiagramDae::linear_rows(std::vector<std::uint8_t>& linear,
                                  std::vector<int>& clips) const
{
  const std::size_t nb = m_g_.blocks.size();
  std::array<std::uint8_t, k_graph_max_blocks> out {};  // a linear output
  const auto source_linear = [&](const GraphSource& s)
  {
    const auto i = static_cast<std::size_t>(s.index);
    if (s.kind == GraphSource::Kind::block) {
      return out[i] != 0;
    }
    const auto kind = m_in_[i].kind;
    return kind == InputKind::var || kind == InputKind::init
        || kind == InputKind::zero;
  };
  const auto inputs_linear = [&](const CompiledBlock& cb)
  {
    return std::ranges::all_of(
        std::span {cb.in}.first(static_cast<std::size_t>(cb.nin)),
        source_linear);
  };
  for (std::size_t b = 0; b < nb; ++b) {
    out[b] = output_is_unknown(static_cast<int>(b)) ? 1 : 0;
  }
  for (const int b : m_g_.topo) {
    const auto bi = static_cast<std::size_t>(b);
    const auto& cb = m_g_.blocks[bi];
    if (out[bi] == 0 && bd_linear_output(cb.kernel) && inputs_linear(cb)) {
      out[bi] = 1;
    }
  }
  linear.assign(nb, 0);
  clips.clear();
  for (std::size_t b = 0; b < nb; ++b) {
    const auto& cb = m_g_.blocks[b];
    const bool in = inputs_linear(cb);
    linear[b] = m_var_[b] && bd_linear_row(cb.kernel) && in ? 1 : 0;
    if (bd_clip(cb.kernel) && in) {
      clips.push_back(static_cast<int>(b));
    }
  }
}

void BlockDiagramDae::refresh_kept_rows(std::span<const double> z) const
{
  auto& kept = m_kept_;
  const std::size_t nb = m_g_.blocks.size();
  bool same = kept.valid;
  kept.valid = false;  // stays so if an evaluation throws
  if (!same) {
    linear_rows(kept.linear, kept.clips);
    kept.modes.assign(nb, {});
    kept.slopes.assign(kept.clips.size(), {});
  }
  for (std::size_t b = 0; b < nb; ++b) {
    const std::array now {m_mode_[b][0], m_mode_[b][1], m_nonwindup_[b].mode};
    same = same && kept.modes[b] == now;
    kept.modes[b] = now;
  }
  for (std::size_t k = 0; k < kept.clips.size(); ++k) {
    const auto now = clip_slopes(z, kept.clips[k]);
    same = same && kept.slopes[k] == now;
    kept.slopes[k] = now;
  }
  if (same) {
    kept.valid = true;
    return;
  }
  kept.first.assign(1, 0);
  kept.col.clear();
  kept.val.clear();
  for (std::size_t b = 0; b < nb; ++b) {
    if (kept.linear[b] == 0) {
      continue;
    }
    for (int r = 0; r < (m_var2_[b] ? 2 : 1); ++r) {
      Lin row {};
      jacobian_row(z, static_cast<int>(b), r, row);
      const auto cols = std::span {row.col}.first(row.n);
      const auto vals = std::span {row.val}.first(row.n);
      kept.col.insert(kept.col.end(), cols.begin(), cols.end());
      kept.val.insert(kept.val.end(), vals.begin(), vals.end());
      kept.first.push_back(static_cast<std::uint32_t>(kept.col.size()));
    }
  }
  kept.valid = true;
}

void BlockDiagramDae::jacobian(double /*t*/,
                               std::span<const double> z,
                               JacobianSink& jac) const
{
  // every signal once, as residual(): the chains below read them
  // NOLINTNEXTLINE(cppcoreguidelines-pro-type-member-init): as residual()
  std::array<double, k_stack_values> stack;
  const ValueScope scope(
      *this, z, value_array(stack), std::span {m_prog_}.first(m_prog_values_));
  refresh_kept_rows(z);
  std::size_t next = 0;  // kept row
  for (std::size_t bi = 0; bi < m_g_.blocks.size(); ++bi) {
    const int b = static_cast<int>(bi);
    if (!m_var_[bi]) {
      continue;
    }
    if (m_g_.blocks[bi].kernel == Kernel::exciter_field_vl) {
      vl_jacobian(z, b, jac);
      continue;
    }
    for (int r = 0; r < (m_var2_[bi] ? 2 : 1); ++r) {
      const EqIdx eq = row_of(b, r);
      if (m_kept_.linear[bi] != 0) {
        const std::size_t last = m_kept_.first[next + 1];
        for (std::size_t i = m_kept_.first[next]; i < last; ++i) {
          jac.add_unsymmetric(eq, m_kept_.col[i], m_kept_.val[i]);
        }
        ++next;
        continue;
      }
      Lin row {};
      jacobian_row(z, b, r, row);
      for (std::size_t i = 0; i < row.n; ++i) {
        jac.add_unsymmetric(eq, row.col[i], row.val[i]);
      }
    }
  }
}

// ---- roots / modes
// -----------------------------------------------------------

int BlockDiagramDae::block_roots(int b) const noexcept
{
  const auto& cb = m_g_.blocks[static_cast<std::size_t>(b)];
  switch (cb.kernel) {
    case Kernel::lag:
    case Kernel::integrator:
      return cb.limit == LimitKind::nonwindup ? 2 : 0;
    case Kernel::exciter_field_vl:
    case Kernel::limiter:
      return 2;
    case Kernel::max_gate:
    case Kernel::min_gate:
    case Kernel::select_switch:
    case Kernel::freeze_integrator:
    case Kernel::timer:
      return 1;
    case Kernel::sqrt:
      return cb.par[0] > 0.0 ? 2 : 0;
    case Kernel::deadband:  // lo == hi: out = in − lo, no band to leave
      return (std::isnan(cb.par[0]) ? 0.0 : cb.par[0])
              < (std::isnan(cb.par[1]) ? 0.0 : cb.par[1])
          ? 2
          : 0;
    case Kernel::var_clamp:
    case Kernel::table:
    case Kernel::rate_limiter:
      return 2;
    case Kernel::pi:
      return 3;
    case Kernel::rate_integrator:
    case Kernel::pi_vl:
      return 4;
    case Kernel::lag_freeze:
      return cb.limit == LimitKind::nonwindup ? 3 : 1;
    default:
      return 0;
  }
}

void BlockDiagramDae::roots(double /*t*/,
                            std::span<const double> z,
                            std::span<double> g) const
{
  if (m_root_ops_.empty()) {
    return;
  }
  // NOLINTNEXTLINE(cppcoreguidelines-pro-type-member-init): never read unset
  std::array<double, k_stack_values> stack;
  const std::span<double> v = value_array(stack);
  const ValueScope scope(*this, z, v, m_root_prog_);
  for (const auto& rop : m_root_ops_) {
    const int b = rop.block;
    const auto bi = static_cast<std::size_t>(b);
    if (rop.rate_integrator) {
      rate_integrator_roots(m_clamp_[bi],
                            m_nonwindup_[bi],
                            rop.k,
                            bd_operand(z, v, rop.in),
                            bd_z(z, rop.var),
                            g.subspan(rop.first, 4),
                            roundoff_factor(),
                            release_floor());
      continue;
    }
    const auto& cb = m_g_.blocks[bi];
    const auto gi =
        g.subspan(rop.first, static_cast<std::size_t>(block_roots(b)));
    if (generic(cb.kernel)) {
      gen_roots(z, b, gi);
    } else if (cb.kernel == Kernel::exciter_field_vl) {
      const int mode = m_nonwindup_[bi].mode;
      const double x = bd_z(z, var_of(bi));
      if (mode == 0) {  // free: the bound crossings
        gi[0] = vl_upper(z, b) - x;
        gi[1] = x - cb.vmin;
      } else {  // clamped: the free motion turning back inside
        gi[0] = mode > 0 ? vl_release(z, b, mode) : 1.0;
        gi[1] = mode < 0 ? vl_release(z, b, mode) : 1.0;
      }
    } else if (cb.limit == LimitKind::nonwindup) {
      m_nonwindup_[bi].roots(bd_z(z, var_of(bi)),
                             lag_drive(z, b),
                             gi,
                             roundoff_factor(),
                             release_floor());
    } else {
      m_clamp_[bi].roots(source_value(z, cb.in[0]), gi);
    }
  }
}

bool BlockDiagramDae::on_root(int k, double t, std::span<double> z)
{
  for (const auto& [b, first] : m_root_blocks_) {
    if (k < first || k >= first + block_roots(b)) {
      continue;
    }
    const auto bi = static_cast<std::size_t>(b);
    const auto& cb = m_g_.blocks[bi];
    const int local = k - first;
    // which block flips, for chatter hunts (--log-level trace)
    // (the limit modes: a non-windup state's and an output clamp's, which
    // the block modes do not hold)
    spdlog::trace(
        "{} '{}': root {} = block '{}' root {} at t = {:.9f} s, "
        "modes before {} {}, limit modes {} {}",
        m_g_.model,
        m_name_,
        k,
        cb.id,
        local,
        t,
        m_mode_[bi][0],
        m_mode_[bi][1],
        m_nonwindup_[bi].mode,
        m_clamp_[bi].mode);
    if (generic(cb.kernel)) {
      return gen_on_root(b, local, z);
    }
    if (cb.kernel == Kernel::exciter_field_vl) {
      auto& nw = m_nonwindup_[bi];
      const VarIdx sv = m_var2_[bi].value();
      if (nw.mode == 0) {
        nw.mode = local == 0 ? 1 : -1;
        const double bound = vl_bound(z, b, nw.mode);
        bd_zr(z, var_of(bi)) = bound;
        bd_zr(z, sv) = bound;
        return true;
      }
      if ((nw.mode > 0 && local == 0) || (nw.mode < 0 && local == 1)) {
        nw.mode = 0;
        bd_zr(z, sv) = bd_z(z, var_of(bi));  // VE continuous
        return true;
      }
      return false;
    }
    if (cb.limit == LimitKind::nonwindup) {
      const double f = lag_drive(z, b);  // the drive of update_modes
      return m_nonwindup_[bi].on_root(local,
                                      bd_zr(z, var_of(bi)),
                                      f,
                                      mode_hold_tol(),
                                      roundoff_factor(),
                                      release_floor());
    }
    return m_clamp_[bi].on_root(local);
  }
  return false;
}

int BlockDiagramDae::root_hold_sign(int k) const
{
  for (const auto& [b, first] : m_root_blocks_) {
    if (k < first || k >= first + block_roots(b)) {
      continue;
    }
    const auto& cb = m_g_.blocks[static_cast<std::size_t>(b)];
    if (generic(cb.kernel)) {
      return gen_hold_sign(b, k - first);
    }
    // output clamps (OutputClamp::roots): positive while the mode holds,
    // in every mode (free beyond a bound, the output still clips)
    if (cb.kernel == Kernel::limiter) {
      return 1;
    }
    // a limited state (non-windup, the exciter field limit): at its bound
    // the release condition is positive while the mode holds; free, the
    // roots guard the state itself, which nothing clips, so they keep the
    // rule before (a mask there would let it overshoot by the band)
    if (cb.kernel == Kernel::exciter_field_vl
        || cb.limit == LimitKind::nonwindup)
    {
      return m_nonwindup_[static_cast<std::size_t>(b)].mode != 0 ? 1 : 0;
    }
    return 0;
  }
  return 0;
}

std::optional<int> BlockDiagramDae::block_mode(std::string_view id) const
{
  for (std::size_t bi = 0; bi < m_g_.blocks.size(); ++bi) {
    if (m_g_.blocks[bi].id == id) {
      return m_mode_[bi][0];
    }
  }
  return std::nullopt;
}

RootPolicy BlockDiagramDae::root_policy(int k) const
{
  for (const auto& [b, first] : m_root_blocks_) {
    if (k < first || k >= first + block_roots(b)) {
      continue;
    }
    const auto& cb = m_g_.blocks[static_cast<std::size_t>(b)];
    return kernel_root_policy(cb.kernel, cb.limit, k - first);
  }
  return {};
}

bool BlockDiagramDae::update_modes(double /*t*/, std::span<const double> z)
{
  bool changed = false;
  for (const auto& [b, first] : m_root_blocks_) {
    const auto bi = static_cast<std::size_t>(b);
    const auto& cb = m_g_.blocks[bi];
    if (generic(cb.kernel)) {
      changed = gen_update(z, b) || changed;
    } else if (cb.kernel == Kernel::exciter_field_vl) {
      if (source_value(z, cb.in[1]) < cb.vmin && m_mode_[bi][1] == 0) {
        m_mode_[bi][1] = 1;  // once per device
        spdlog::warn(
            "{} '{}': block '{}': upper limit {} below the lower limit {}; "
            "the lower limit wins",
            m_g_.model,
            m_name_,
            cb.id,
            source_value(z, cb.in[1]),
            cb.vmin);
      }
      auto& nw = m_nonwindup_[bi];
      const int old = nw.mode;
      const double x = bd_z(z, var_of(bi));
      const double f = vl_drive(z, b);
      const double up = vl_upper(z, b);
      if (nw.mode == 0) {
        // a bound that stepped below VE (an event) clamps at once
        if ((x >= up && f > 0.0) || x > up + 1e-9) {
          nw.mode = 1;
        } else if (x <= cb.vmin && f < 0.0) {
          nw.mode = -1;
        }
      } else if (vl_release(z, b, nw.mode) < -mode_hold_tol()) {
        // the release stands decided within the mode-hold band
        nw.mode = 0;
      }
      changed = nw.mode != old || changed;
    } else if (cb.limit == LimitKind::nonwindup) {
      changed = m_nonwindup_[bi].update(bd_z(z, var_of(bi)),
                                        lag_drive(z, b),
                                        mode_hold_tol(),
                                        roundoff_factor())
          || changed;
    } else {
      // the root scale of block graphs is 1: the band is absolute
      changed = m_clamp_[bi].update(source_value(z, cb.in[0]), mode_hold_tol())
          || changed;
    }
  }
  return changed;
}

bool BlockDiagramDae::has_limits() const noexcept
{
  return std::ranges::any_of(m_g_.blocks,
                             [](const auto& cb)
                             {
                               return cb.kernel == Kernel::limiter
                                   || cb.limit == LimitKind::nonwindup
                                   || cb.kernel == Kernel::rectifier_fex
                                   || cb.kernel == Kernel::rectifier_efd;
                             });
}

double BlockDiagramDae::limit_overshoot(std::span<const double> z) const
{
  // the maximum of the same values as a walk over every block (NaN
  // ignored by std::max in any order)
  double worst = 0.0;
  for (const auto& bo : m_bound_ops_) {
    // a limiter free and held beyond a limit: within its band
    const double h =
        bo.clamp >= 0 ? m_clamp_[static_cast<std::size_t>(bo.clamp)].held : 0.0;
    worst = std::max(worst,
                     limit_overshoot_of(bd_z(z, bo.var), bo.lo - h, bo.hi + h));
  }
  for (const int b : m_overshoot_blocks_) {
    const auto bi = static_cast<std::size_t>(b);
    const auto& cb = m_g_.blocks[bi];
    // feedthrough kernels with a bounded output: the rectifier factor
    // FEX in [0, 1] (rectifier_fex: the output; rectifier_efd: EFD / VE)
    if (cb.kernel == Kernel::rectifier_fex) {
      worst =
          std::max(worst, limit_overshoot_of(gen_out(z, b, nullptr), 0.0, 1.0));
      continue;
    }
    if (cb.kernel == Kernel::rectifier_efd) {
      const double ve = source_value(z, cb.in[0]);
      if (ve > 0.0) {
        worst = std::max(
            worst, limit_overshoot_of(gen_out(z, b, nullptr) / ve, 0.0, 1.0));
      }
      continue;
    }
    const MaybeVar x = m_var_[bi];
    if (!x) {
      continue;
    }
    if (cb.kernel == Kernel::exciter_field_vl) {
      // VE in [VEMIN, clip(in2, VEMIN, VEMAX)]: the upper bound is a signal
      worst = std::max(
          worst,
          limit_overshoot_of(bd_z(z, x.value()), cb.vmin, vl_bound(z, b, 1)));
    } else if (cb.kernel == Kernel::pi) {
      // the PI's limits are on its output kp·in + x (clipped), not on the
      // integrator x, which may sit beyond them while the output is free;
      // free and held beyond a limit: within its band
      const double h = m_clamp_[bi].held;
      worst = std::max(
          worst,
          limit_overshoot_of(gen_out(z, b, nullptr), cb.vmin - h, cb.vmax + h));
    } else if (cb.kernel == Kernel::pi_vl) {
      // as pi, against its limit inputs
      const double h = m_clamp_[bi].held;
      worst = std::max(worst,
                       limit_overshoot_of(gen_out(z, b, nullptr),
                                          source_value(z, cb.in[1]) - h,
                                          source_value(z, cb.in[2]) + h));
    } else if (cb.kernel == Kernel::limiter) {
      const auto& c = m_clamp_[bi];
      worst =
          std::max(worst,
                   limit_overshoot_of(
                       bd_z(z, x.value()), c.vmin - c.held, c.vmax + c.held));
    } else if (cb.limit == LimitKind::nonwindup) {
      worst = std::max(
          worst, limit_overshoot_of(bd_z(z, x.value()), cb.vmin, cb.vmax));
    }
  }
  return worst;
}

// ---- initialisation
// ----------------------------------------------------------

bool BlockDiagramDae::steady_zero(const GraphSource& s) const
{
  // a washout (k s / (1 + s T)), possibly behind gains: its steady-state
  // output is 0 whatever its input
  if (s.kind != GraphSource::Kind::block) {
    return false;
  }
  const auto& cb = m_g_.blocks[static_cast<std::size_t>(s.index)];
  switch (cb.kernel) {
    case Kernel::washout:
    case Kernel::washout_ff:
      return true;
    case Kernel::gain:
    case Kernel::gain_inv:
      return steady_zero(cb.in[0]);
    default:
      return false;
  }
}

bool BlockDiagramDae::reaches_init(const GraphSource& s) const
{
  if (s.kind == GraphSource::Kind::input) {
    return m_in_[static_cast<std::size_t>(s.index)].kind == InputKind::init;
  }
  // blocks already solved (the path walked so far, a feedback loop back
  // to it) are not the way to the init input
  const auto c = static_cast<std::size_t>(s.index);
  if (m_done_[c] != 0) {
    return false;
  }
  m_done_[c] = 2;  // visiting (cycle guard), restored below
  const auto& cb = m_g_.blocks[c];
  bool found = false;
  for (int k = 0; k < cb.nin && !found; ++k) {
    found = reaches_init(cb.in[static_cast<std::size_t>(k)]);
  }
  m_done_[c] = 0;
  return found;
}

std::expected<void, std::string> BlockDiagramDae::init_backward_source(
    std::span<double> z, const GraphSource& s, double out)
{
  if (s.kind == GraphSource::Kind::block) {
    return init_backward(z, s.index, out);
  }
  auto& in = m_in_[static_cast<std::size_t>(s.index)];
  if (in.kind != InputKind::init) {
    return std::unexpected(std::format(
        "the initialisation path of {} '{}' ends on the measured input '{}'",
        m_g_.model,
        m_name_,
        m_g_.inputs[static_cast<std::size_t>(s.index)].id));
  }
  in.value = out;
  return {};
}

std::expected<void, std::string> BlockDiagramDae::init_backward(
    std::span<double> z, int b, double out)
{
  const auto bi = static_cast<std::size_t>(b);
  const auto& cb = m_g_.blocks[bi];
  const auto& p = cb.par;
  const MaybeVar x = m_var_[bi];
  m_done_[bi] = 1;
  if (generic(cb.kernel)) {
    return gen_init_backward(z, b, out);
  }
  switch (cb.kernel) {
    case Kernel::lag: {
      if (cb.limit == LimitKind::nonwindup) {
        auto in = bd_init_in_limits(cb, out);
        if (!in) {
          return std::unexpected(in.error());
        }
        out = *in;
      }
      bd_zr(z, x.value()) = out;
      return init_backward_source(z, cb.in[0], out / bd_or(p[k_par_k], 1.0));
    }
    case Kernel::integrator: {
      // steady state: x' = 0 needs a zero input; x carries the output
      if (cb.limit == LimitKind::nonwindup) {
        auto in = bd_init_in_limits(cb, out);
        if (!in) {
          return std::unexpected(in.error());
        }
        out = *in;
      }
      bd_zr(z, x.value()) = out;
      return init_backward_source(z, cb.in[0], 0.0);
    }
    case Kernel::lead_lag:
    case Kernel::lead_lag_inc:
    case Kernel::limiter:
      bd_zr(z, x.value()) = out;
      return init_backward_source(z, cb.in[0], out);
    case Kernel::exciter_field:
    case Kernel::exciter_field_vl: {
      bd_zr(z, x.value()) = out;
      if (const MaybeVar sv = m_var2_[bi]; sv) {
        bd_zr(z, sv.value()) = out;
      }
      const auto [se, dse] = saturation(b, out);
      return init_backward_source(z, cb.in[0], (p[0] + se) * out);
    }
    case Kernel::gain:
      return init_backward_source(z, cb.in[0], out / p[k_par_k]);
    case Kernel::gain_inv:
      return init_backward_source(z, cb.in[0], out * p[0]);
    case Kernel::sum: {
      if (x) {
        bd_zr(z, x.value()) = out;
      }
      int path = -1;
      double target = out;
      // a derivative branch (washout, through gains) that reaches the
      // init input too: 0 at steady state, initialised forward once the
      // path is solved (a PID's Kd s / (1 + s Td) beside its Kp path)
      std::array<int, k_max_sum_paths> zero_branch {};
      int n_zero = 0;
      // inputs on the way to an init input (more than one: the linear
      // multi-path rule, init_linear_meet)
      std::array<int, k_max_sum_paths> paths {};
      int n_paths = 0;
      for (int k = 0; k < cb.nin; ++k) {
        const auto& s = cb.in[static_cast<std::size_t>(k)];
        if (reaches_init(s) && steady_zero(s)) {
          zero_branch[static_cast<std::size_t>(n_zero++)] = s.index;
          continue;
        }
        if (reaches_init(s)) {
          paths[static_cast<std::size_t>(n_paths++)] = k;
          path = k;
          continue;
        }
        if (s.kind == GraphSource::Kind::block) {
          if (auto r = init_forward(z, s.index); !r) {
            return r;
          }
        }
        const double v = source_value(z, s);
        target = cb.signs[static_cast<std::size_t>(k)] == '+' ? target - v
                                                              : target + v;
      }
      if (path < 0) {
        return std::unexpected(
            std::format("{} '{}': block '{}' does not lead to an init input",
                        m_g_.model,
                        m_name_,
                        cb.id));
      }
      if (n_paths > 1) {
        if (auto r = init_linear_meet(
                z,
                b,
                std::span {paths}.first(static_cast<std::size_t>(n_paths)),
                target);
            !r)
        {
          return r;
        }
      } else {
        const auto pk = static_cast<std::size_t>(path);
        if (cb.signs[pk] == '-') {
          target = -target;
        }
        if (auto r = init_backward_source(z, cb.in[pk], target); !r) {
          return r;
        }
      }
      for (int k = 0; k < n_zero; ++k) {
        if (auto r = init_forward(z, zero_branch[static_cast<std::size_t>(k)]);
            !r)
        {
          return r;
        }
      }
      return {};
    }
    case Kernel::washout:
    case Kernel::washout_ff:
    default:
      break;
  }
  return std::unexpected(
      std::format("{} '{}': block '{}' cannot be solved backward (its "
                  "steady-state output is 0)",
                  m_g_.model,
                  m_name_,
                  cb.id));
}

int BlockDiagramDae::linear_chain(GraphSource s, double& gain) const
{
  // single-input blocks whose steady-state output is gain · input
  gain = 1.0;
  while (s.kind == GraphSource::Kind::block) {
    const auto& cb = m_g_.blocks[static_cast<std::size_t>(s.index)];
    const auto& p = cb.par;
    switch (cb.kernel) {
      case Kernel::gain:
        gain *= p[k_par_k];
        break;
      case Kernel::gain_inv:
        gain /= p[0];
        break;
      case Kernel::lag:
        gain *= bd_or(p[k_par_k], 1.0);
        break;
      case Kernel::lead_lag:
      case Kernel::lead_lag_inc:
      case Kernel::limiter:
        break;
      default:
        return s.index;  // the chain's root: a block
    }
    s = cb.in[0];
  }
  return -1 - s.index;  // the chain's root: an input
}

std::expected<void, std::string> BlockDiagramDae::init_linear_meet(
    std::span<double> z, int b, std::span<const int> paths, double target)
{
  // Several inputs of sum b lead to the init inputs.  Allowed when each
  // is a linear steady-state chain (gain, gain_inv, lag, lead-lag,
  // limiter) from one common root block R: then out = G · R with
  // G = Σ_k sign_k · gain_k, summed in input order (the order of the
  // sum's ports), and R is solved backward at target / G.  The chains
  // are then initialised forward; a limiter on them must be inactive.
  const auto& cb = m_g_.blocks[static_cast<std::size_t>(b)];
  const auto meet_error = [&](std::string_view why)
  {
    return std::unexpected(
        std::format("{} '{}': two initialisation paths meet at block '{}' "
                    "({})",
                    m_g_.model,
                    m_name_,
                    cb.id,
                    why));
  };
  int root = 0;
  double total = 0.0;
  for (std::size_t i = 0; i < paths.size(); ++i) {
    const auto k = static_cast<std::size_t>(paths[i]);
    double g = 0.0;
    const int r = linear_chain(cb.in[k], g);
    if (i == 0) {
      root = r;
    } else if (r != root) {
      return meet_error("not linear chains from one block");
    }
    total = cb.signs[k] == '+' ? total + g : total - g;
  }
  if (total == 0.0 || !std::isfinite(total)) {
    return meet_error("the steady-state gain of the paths is 0");
  }
  const double v = target / total;
  if (root >= 0) {
    if (auto r = init_backward(z, root, v); !r) {
      return r;
    }
  } else if (auto r = init_backward_source(
                 z,
                 GraphSource {.kind = GraphSource::Kind::input,
                              .index = -1 - root},
                 v);
             !r)
  {
    return r;
  }
  for (const int k : paths) {
    const auto& s = cb.in[static_cast<std::size_t>(k)];
    if (s.kind != GraphSource::Kind::block) {
      continue;
    }
    if (auto r = init_forward(z, s.index); !r) {
      return r;
    }
    // a limiter on the chain: inactive at the steady state
    GraphSource c = s;
    while (c.kind == GraphSource::Kind::block && c.index != root) {
      const auto ci = static_cast<std::size_t>(c.index);
      const auto& blk = m_g_.blocks[ci];
      if (blk.kernel == Kernel::limiter && m_clamp_[ci].mode != 0) {
        return meet_error(std::format("limiter '{}' active", blk.id));
      }
      c = blk.in[0];
    }
  }
  return {};
}

std::expected<void, std::string> BlockDiagramDae::init_forward(
    std::span<double> z, int b)
{
  const auto bi = static_cast<std::size_t>(b);
  if (m_done_[bi] != 0) {
    return {};
  }
  m_done_[bi] = 1;
  const auto& cb = m_g_.blocks[bi];
  for (int k = 0; k < cb.nin; ++k) {
    const auto& s = cb.in[static_cast<std::size_t>(k)];
    if (s.kind == GraphSource::Kind::block) {
      if (auto r = init_forward(z, s.index); !r) {
        return r;
      }
    }
  }
  if (generic(cb.kernel)) {
    return gen_init_forward(z, b);
  }
  const auto& p = cb.par;
  const MaybeVar mx = m_var_[bi];
  if (!mx) {
    return {};
  }
  const VarIdx x = mx.value();
  switch (cb.kernel) {
    case Kernel::lag: {
      double v = bd_or(p[k_par_k], 1.0) * source_value(z, cb.in[0]);
      if (cb.limit == LimitKind::nonwindup) {
        auto in = bd_init_in_limits(cb, v);
        if (!in) {
          return std::unexpected(in.error());
        }
        v = *in;
      }
      bd_zr(z, x) = v;
      return {};
    }
    case Kernel::lead_lag:
    case Kernel::lead_lag_inc:
    case Kernel::washout_ff:
      bd_zr(z, x) = source_value(z, cb.in[0]);
      return {};
    case Kernel::washout:
      bd_zr(z, x) = p[k_par_k] * source_value(z, cb.in[0]);
      return {};
    case Kernel::limiter: {
      const double u = source_value(z, cb.in[0]);
      (void)m_clamp_[bi].update(u);
      bd_zr(z, x) = std::clamp(u, cb.vmin, cb.vmax);
      return {};
    }
    case Kernel::sum:
      bd_zr(z, x) = block_expr(z, b);
      return {};
    case Kernel::integrator:
      if (!std::isnan(cb.x0)) {  // declared: off the init path on purpose
        const auto v = init_from_value(z, b);
        if (!v) {
          return std::unexpected(v.error());
        }
        bd_zr(z, x) = cb.x0 + *v;
        return {};
      }
      return std::unexpected(std::format(
          "{} '{}': integrator '{}' is not on the path of an output bound "
          "to the machine: its steady state is undetermined",
          m_g_.model,
          m_name_,
          cb.id));
    default:
      break;
  }
  return std::unexpected(std::format(
      "{} '{}': block '{}' needs its output bound to the machine to be "
      "initialised",
      m_g_.model,
      m_name_,
      cb.id));
}

namespace
{

/// Steady states solved by the Newton fallback (process-wide counter).
std::atomic<long>& bd_newton_inits() noexcept
{
  static std::atomic<long> count {0};
  return count;
}

/// Solve a·x = rhs (n × n, row-major) by Gaussian elimination with
/// partial pivoting; false when singular.
bool bd_dense_solve(std::vector<double>& a, std::vector<double>& rhs)
{
  const std::size_t n = rhs.size();
  for (std::size_t c = 0; c < n; ++c) {
    std::size_t piv = c;
    for (std::size_t r = c + 1; r < n; ++r) {
      if (std::abs(a[(r * n) + c]) > std::abs(a[(piv * n) + c])) {
        piv = r;
      }
    }
    if (a[(piv * n) + c] == 0.0) {
      return false;
    }
    if (piv != c) {
      for (std::size_t k = 0; k < n; ++k) {
        std::swap(a[(piv * n) + k], a[(c * n) + k]);
      }
      std::swap(rhs[piv], rhs[c]);
    }
    for (std::size_t r = c + 1; r < n; ++r) {
      const double f = a[(r * n) + c] / a[(c * n) + c];
      if (f == 0.0) {
        continue;
      }
      for (std::size_t k = c; k < n; ++k) {
        a[(r * n) + k] -= f * a[(c * n) + k];
      }
      rhs[r] -= f * rhs[c];
    }
  }
  for (std::size_t c = n; c-- > 0;) {
    double acc = rhs[c];
    for (std::size_t k = c + 1; k < n; ++k) {
      acc -= a[(c * n) + k] * rhs[k];
    }
    rhs[c] = acc / a[(c * n) + c];
  }
  return true;
}

}  // namespace

long BlockDiagramDae::newton_init_count() noexcept
{
  return bd_newton_inits().load();
}

std::expected<void, std::string> BlockDiagramDae::init_newton(
    std::span<double> z, std::string_view why)
{
  // Steady-state Newton (the fallback where the backward initialisation
  // fails).  Unknowns: the graph's unknowns and its init inputs.
  // Equations: the graph's residual rows (z' = 0, modes free) and the
  // machine bindings (output unknown = Efd0 / Pm0).  Start: the values
  // the backward/forward pass solved, else 1 p.u.; an init input starts
  // at the machine value of the output it is paired with (in order).
  // Jacobian by forward differences (the system is a few tens of
  // unknowns).  At the solution every limit must be inactive.
  // restored on every exit (fail) and at the solution
  const std::vector<OutputClamp> saved_clamps = m_clamp_;
  const auto fail = [&](std::string what) -> std::expected<void, std::string>
  {
    m_clamp_ = saved_clamps;
    return std::unexpected(std::format(
        "{} '{}': steady-state initialisation failed: {} (backward pass: "
        "{})",
        m_g_.model,
        m_name_,
        what,
        why));
  };
  std::vector<VarIdx> vars;
  std::vector<std::size_t> owner;
  for (std::size_t bi = 0; bi < m_g_.blocks.size(); ++bi) {
    for (const MaybeVar mv : {m_var_[bi], m_var2_[bi]}) {
      if (mv) {
        vars.push_back(mv.value());
        owner.push_back(bi);
      }
    }
  }
  std::vector<std::size_t> ins;
  for (std::size_t i = 0; i < m_in_.size(); ++i) {
    if (m_in_[i].kind == InputKind::init) {
      ins.push_back(i);
    }
  }
  std::vector<std::pair<VarIdx, double>> bound;
  for (std::size_t o = 0; o < m_g_.outputs.size(); ++o) {
    const bool consumed =
        o < m_out_target_.size() && !std::isnan(m_out_target_[o]);
    if (m_sink_[o] < 0 && !consumed) {
      continue;
    }
    const MaybeVar mv = output_var(m_g_.outputs[o].id);
    if (!mv) {
      return fail(
          std::format("output '{}' is not an unknown", m_g_.outputs[o].id));
    }
    bound.emplace_back(
        mv.value(),
        m_sink_[o] >= 0 ? m_src_.sink_initial(m_sink_[o]) : m_out_target_[o]);
  }
  if (ins.size() != bound.size()) {
    return fail(std::format(
        "{} init inputs for {} device bindings", ins.size(), bound.size()));
  }
  const std::size_t nv = vars.size();
  const std::size_t n = nv + ins.size();
  std::vector<double> u(n);
  for (std::size_t j = 0; j < nv; ++j) {
    const double v = at(z, vars[j]);
    u[j] = m_done_[owner[j]] == 1 && std::isfinite(v) ? v : 1.0;
  }
  for (std::size_t i = 0; i < ins.size(); ++i) {
    u[nv + i] = bound[i].second;
  }
  // the steady state has zero rates and free outputs: the Newton sees
  // the unclipped expressions (OutputClamp clips a free output beyond
  // its limit, which would flatten the rows at a start far from it);
  // the limits are restored and checked at the solution
  for (auto& c : m_clamp_) {
    c.vmin = -std::numeric_limits<double>::infinity();
    c.vmax = std::numeric_limits<double>::infinity();
  }
  std::vector<double> phi(z.size(), 0.0);
  const auto eval = [&](const std::vector<double>& x, std::vector<double>& f)
  {
    for (std::size_t j = 0; j < nv; ++j) {
      at(z, vars[j]) = x[j];
      row(std::span {phi}, eq_of(vars[j])) = 0.0;
    }
    for (std::size_t i = 0; i < ins.size(); ++i) {
      m_in_[ins[i]].value = x[nv + i];
    }
    residual(0.0, z, phi);
    for (std::size_t j = 0; j < nv; ++j) {
      f[j] = row(std::span {phi}, eq_of(vars[j]));
    }
    for (std::size_t i = 0; i < bound.size(); ++i) {
      f[nv + i] = at(z, bound[i].first) - bound[i].second;
    }
  };
  constexpr int k_max_iter = 50;
  constexpr double k_tol = 1e-12;
  std::vector<double> f(n);
  std::vector<double> f1(n);
  std::vector<double> jac(n * n);
  std::vector<double> x1(n);
  double res = 0.0;
  int iter = 0;
  for (;; ++iter) {
    eval(u, f);
    res = 0.0;
    for (const double v : f) {
      res = std::max(res, std::abs(v));
    }
    if (!std::isfinite(res)) {
      return fail("a non-finite residual");
    }
    if (res <= k_tol) {
      break;
    }
    if (iter == k_max_iter) {
      return fail(std::format(
          "no convergence in {} iterations (residual {:.3e})", iter, res));
    }
    for (std::size_t c = 0; c < n; ++c) {
      x1 = u;
      const double h = 1e-7 * std::max(1.0, std::abs(u[c]));
      x1[c] += h;
      eval(x1, f1);
      for (std::size_t r = 0; r < n; ++r) {
        jac[(r * n) + c] = (f1[r] - f[r]) / h;
      }
    }
    for (auto& v : f) {
      v = -v;
    }
    if (!bd_dense_solve(jac, f)) {
      return fail("a singular steady-state Jacobian");
    }
    for (std::size_t j = 0; j < n; ++j) {
      u[j] += f[j];
    }
  }
  eval(u, f);  // leave z and the init inputs at the solution
  m_clamp_ = saved_clamps;
  std::ranges::fill(m_done_, std::uint8_t {1});
  // every limit inactive at the steady state
  constexpr double k_lim_tol = 1e-9;
  for (std::size_t bi = 0; bi < m_g_.blocks.size(); ++bi) {
    const auto& cb = m_g_.blocks[bi];
    double v = 0.0;
    if (cb.kernel == Kernel::pi_vl) {
      // limits as signals
      const double lo = source_value(z, cb.in[1]);
      const double hi = source_value(z, cb.in[2]);
      v = (bd_or(cb.par[0], 0.0) * source_value(z, cb.in[0]))
          + bd_z(z, var_of(bi));
      if (v < lo - k_lim_tol || v > hi + k_lim_tol) {
        return fail(std::format(
            "block '{}' at {} outside its limits [{}, {}] at the steady "
            "state",
            cb.id,
            v,
            lo,
            hi));
      }
      continue;
    }
    if (cb.kernel == Kernel::pi) {
      v = (cb.par[0] * source_value(z, cb.in[0])) + bd_z(z, var_of(bi));
    } else if ((cb.limit == LimitKind::nonwindup
                || cb.kernel == Kernel::rate_integrator)
               && m_var_[bi])
    {
      v = bd_z(z, var_of(bi));
    } else if (cb.limit == LimitKind::output) {
      v = source_value(z, cb.in[0]);
    } else {
      continue;
    }
    if (v < cb.vmin - k_lim_tol || v > cb.vmax + k_lim_tol) {
      return fail(
          std::format("block '{}' at {} outside its limits {} "
                      "at the steady state",
                      cb.id,
                      v,
                      bd_limits_text(cb)));
    }
  }
  // the Newton ran with every mode at its initial value: it must hold
  // (a select_switch by its comparison at t = 0, the threshold included)
  bool switch_moved = false;
  for (std::size_t b = 0; b < m_g_.blocks.size(); ++b) {
    switch_moved = switch_mode_t0(z, static_cast<int>(b)) || switch_moved;
  }
  if (update_modes(0.0, z) || switch_moved) {
    return fail(
        "a block's mode (gate, table segment, deadband, limit) "
        "differs from the one assumed at the steady state");
  }
  ++bd_newton_inits();
  spdlog::info(
      "{} '{}': steady state by Newton ({} unknowns, {} iterations, "
      "residual {:.2e})",
      m_g_.model,
      m_name_,
      n,
      iter,
      res);
  return {};
}

std::expected<void, std::string> BlockDiagramDae::run_init_finish(
    std::span<double> z)
{
  class View final : public GraphInitView
  {
  public:
    View(BlockDiagramDae& d, std::span<const double> z) noexcept
        : m_d_(d)
        , m_z_(z)
    {
    }
    [[nodiscard]] double block_output(std::string_view id) const override
    {
      const auto& bs = m_d_.m_g_.blocks;
      for (std::size_t b = 0; b < bs.size(); ++b) {
        if (bs[b].id == id) {
          return m_d_.source_value(
              m_z_,
              GraphSource {.kind = GraphSource::Kind::block,
                           .index = static_cast<int>(b)});
        }
      }
      return std::numeric_limits<double>::quiet_NaN();
    }
    [[nodiscard]] double init_input(std::string_view id) const override
    {
      const int i = index(id);
      return i < 0 ? std::numeric_limits<double>::quiet_NaN()
                   : m_d_.m_in_[static_cast<std::size_t>(i)].value;
    }
    bool set_init_input(std::string_view id, double value) override
    {
      const int i = index(id);
      if (i < 0) {
        return false;
      }
      m_d_.m_in_[static_cast<std::size_t>(i)].value = value;
      return true;
    }

  private:
    /// a declared init input (endpoint "init"), never a driven slot
    [[nodiscard]] int index(std::string_view id) const
    {
      const int i = graph_detail::signal_index(m_d_.m_g_.inputs, id);
      if (i < 0) {
        return -1;
      }
      const auto k = static_cast<std::size_t>(i);
      return m_d_.m_g_.input_endpoint[k] == "init"
              && m_d_.m_in_[k].kind == InputKind::init
          ? i
          : -1;
    }
    BlockDiagramDae& m_d_;
    std::span<const double> m_z_;
  };
  View view(*this, z);
  if (auto r = m_g_.init_finish(view); !r) {
    return std::unexpected(
        std::format("{} '{}': {}", m_g_.model, m_name_, r.error()));
  }
  sync_inputs();
  // the hook may only move init inputs within the steady state
  constexpr double k_init_finish_tol = 1e-10;
  std::vector<double> phi(z.size(), 0.0);
  residual(0.0, z, phi);
  double res = 0.0;
  for (std::size_t bi = 0; bi < m_g_.blocks.size(); ++bi) {
    for (const MaybeVar mv : {m_var_[bi], m_var2_[bi]}) {
      if (mv) {
        res = std::max(res, std::abs(row(std::span {phi}, eq_of(mv.value()))));
      }
    }
  }
  if (!(res <= k_init_finish_tol)) {
    return std::unexpected(std::format(
        "{} '{}': its init_finish step leaves the steady state (residual "
        "{:.3e} > {:.0e})",
        m_g_.model,
        m_name_,
        res,
        k_init_finish_tol));
  }
  return {};
}

std::expected<void, std::string> BlockDiagramDae::initialize(
    std::span<double> z)
{
  forget_kept_rows();
  m_initializing_ = true;
  // driven init_fallback slots: solved here as init inputs, then read
  // the producer (initialised later, to these values)
  for (auto& in : m_in_) {
    if (in.solve_at_init) {
      in.kind = InputKind::init;
    }
  }
  const auto done = [this, z](std::expected<void, std::string> r)
  {
    m_initializing_ = false;
    sync_inputs();  // the init inputs solved
    for (auto& in : m_in_) {
      if (in.solve_at_init) {
        in.kind = InputKind::var;
      }
    }
    if (r && m_g_.init_finish) {
      r = run_init_finish(z);
    }
    // the modes of the steady state (a non-windup integrator held at its
    // bound, e.g. an OEL2C reference at IINST) are set by
    // Simulation::initial_point once every device is initialised: here,
    // inputs of devices initialised later (a bus frequency, a slot)
    // still read 0
    m_initialized_ = r.has_value();
    forget_kept_rows();  // rows taken while it was being initialised
    return r;
  };
  if (auto targets = consumer_targets(); !targets) {
    return done(std::unexpected(std::move(targets.error())));
  }
  std::ranges::fill(m_done_, std::uint8_t {0});
  for (auto& nw : m_nonwindup_) {
    nw.mode = 0;
  }
  for (auto& c : m_clamp_) {
    c.mode = 0;
  }
  for (auto& m : m_mode_) {
    m = {0, 0};
  }
  for (auto& in : m_in_) {
    if (in.kind == InputKind::init) {
      in.value = 0.0;
    }
  }
  m_init_deferred_.clear();
  // outputs bound to the device: backward to the init inputs
  for (std::size_t o = 0; o < m_g_.outputs.size(); ++o) {
    if (m_sink_[o] < 0) {
      continue;
    }
    const double v = m_src_.sink_initial(m_sink_[o]);
    const int ob = m_g_.output_block[o];
    const bool driven =
        reaches_init({.kind = GraphSource::Kind::block, .index = ob});
    // saved into a kept buffer: a reset / rebound point initialises
    // again without allocating
    m_done_save_.assign(m_done_.begin(), m_done_.end());
    if (const auto r = init_backward(z, ob, v); !r && !driven) {
      // an output that no init input drives (a status flag such as the
      // REEC_D current block): forward from the measurements, and it
      // must agree with the device's steady state
      std::ranges::copy(m_done_save_, m_done_.begin());
      if (auto f = init_forward(z, ob); !f) {
        return done(std::move(f));
      }
      const double got = at(z, var_of(static_cast<std::size_t>(ob)));
      if (std::abs(got - v) > 1e-9 * std::max(1.0, std::abs(v))) {
        return done(std::unexpected(std::format(
            "{} '{}': output {} starts at {} but the {} '{}' rests at {}",
            m_g_.model,
            m_name_,
            m_g_.outputs[o].id,
            got,
            m_src_.signal_scope(),
            m_src_.signal_name(),
            v)));
      }
    } else if (!r) {
      // the steady state does not solve backward (a loop through a
      // product, several paths that are not linear chains): solve the
      // whole graph's steady state by Newton instead
      return done(init_newton(z, r.error()));
    }
  }
  // outputs driving init_fallback slots: backward to the consumers' values
  for (std::size_t o = 0; o < m_g_.outputs.size(); ++o) {
    if (o >= m_out_target_.size() || std::isnan(m_out_target_[o])) {
      continue;
    }
    if (const auto r = init_backward(z, m_g_.output_block[o], m_out_target_[o]);
        !r)
    {
      // the steady state does not solve backward (a loop through a
      // product, several paths that are not linear chains): solve the
      // whole graph's steady state by Newton instead
      return done(init_newton(z, r.error()));
    }
  }
  // the limit ports deferred by the backward pass first (every init
  // input is solved now), then the rest forward from the measured inputs
  for (const int b : m_init_deferred_) {
    const auto& cb = m_g_.blocks[static_cast<std::size_t>(b)];
    for (int k = 1; k < cb.nin; ++k) {
      const auto& s = cb.in[static_cast<std::size_t>(k)];
      if (s.kind != GraphSource::Kind::block) {
        continue;
      }
      if (const auto r = init_forward(z, s.index); !r) {
        return done(r);
      }
    }
  }
  for (std::size_t b = 0; b < m_g_.blocks.size(); ++b) {
    if (const auto r = init_forward(z, static_cast<int>(b)); !r) {
      return done(r);
    }
  }
  // the deferred blocks' initial outputs within their limits
  return done(gen_init_deferred(z));
}

}  // namespace gtopt::stab
