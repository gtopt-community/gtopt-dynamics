// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      block_diagram_dae.hpp
 * @brief     Generic DAE device evaluating a declared block graph
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * `compile_graph(decl, p)` binds a `GraphDecl<P>` to one record p (the
 * parameter values, limits, wiring); `BlockDiagramDae` is the device.
 *
 * Unknowns: one per block with a state, declared in block order as
 * "<device>.<state>" (differential when its time constant is > 0).
 * Residuals per kernel (block_graph.hpp).  Jacobian rows:
 *  - rows of dynamic states: reverse mode from the row through the
 *    feedthrough blocks to the unknowns (products formed from the row
 *    side: (k·a)·dVt/dVr);
 *  - rows of algebraic states (sum with a state, limiter): forward mode,
 *    the tangent of the block input carried from the unknowns.
 * Both reproduce the arithmetic of the hand-written controllers bit for
 * bit (test_block_graph.cpp runs both and compares with ==).
 *
 * Limits: a non-windup lag (IEEE 421.5 Annex E) and an output limiter are
 * hybrid modes with two zero-crossing functions each, in block order.
 *
 * Sources beyond the measured |V| and Δω (block_graph.hpp): machine
 * quantities with their gradients (MachineDae::signal), the terminal
 * voltage components, and the bus frequency of the machine bus: bus.f
 * = 1 + Δf, bus.df = Δf [p.u.], read from the shared BusFrequencyDae of
 * (bus, T_f) (bus_frequency_dae.hpp: one device per measurement, the
 * math of bus_frequency.hpp).
 *
 * Initialisation (steady state): outputs bound to the device (efd, pm of
 * a machine; ipcmd, iqcmd of a converter) are fixed at its initial value
 * and solved BACKWARD to the `init` input (Vref, Pref); everything else is
 * evaluated FORWARD from the measured inputs.  Optional slot inputs (the PSS
 * output) are 0 at the steady state.
 */

#pragma once

#include <array>
#include <cmath>
#include <cstdint>
#include <expected>
#include <format>
#include <functional>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include <gtopt_stability/models/block_graph.hpp>
#include <gtopt_stability/models/bus_frequency_dae.hpp>
#include <gtopt_stability/models/control_dae.hpp>
#include <gtopt_stability/models/signal_source.hpp>

namespace gtopt::stab
{

class NetworkDae;

/// Where a block input comes from.
struct GraphSource
{
  enum class Kind : std::uint8_t
  {
    block,  ///< output of block `index`
    input,  ///< model input signal `index`
  };
  Kind kind {Kind::input};
  int index {-1};
};

/// One block bound to its numbers.
struct CompiledBlock
{
  std::string_view id {};
  Kernel kernel {Kernel::gain};
  std::array<double, 8> par {};  ///< kernel parameters (NaN: not given)
  std::array<GraphSource, 8> in {};
  int nin {0};
  std::string_view signs {};
  std::string_view state {};
  LimitKind limit {LimitKind::none};
  double vmin {-1e30};
  double vmax {1e30};
  /// BlockDecl::lim_min / lim_max texts (a field name, or "=expr"): the
  /// limits named in messages
  std::string_view vmin_text {};
  std::string_view vmax_text {};
  /// BlockDecl::init_state / init_from (NaN: not given)
  double x0 {std::numeric_limits<double>::quiet_NaN()};
  int x0_from {-1};  ///< BlockDecl::init_from (block index; −1: none)
};

/// A declaration bound to one record (non-template: the device's input).
struct CompiledGraph
{
  std::string_view model {};
  std::span<const SignalDecl> inputs {};
  std::span<const SignalDecl> outputs {};
  /// Source of each input for this record ("select" resolved).
  std::vector<std::string_view> input_endpoint {};
  /// bus.f / bus.df: the filter time constant of each input; const: its
  /// value; an optional slot: its value while empty (NaN: none).
  std::vector<double> input_param {};
  /// bus.*: the uid of the measured bus of each input (SignalDecl::bus;
  /// NaN or 0: the bus of the bound device)
  std::vector<double> input_bus_uid {};
  /// bus.*: the measured bus index of each input (−1: the bus of the
  /// bound device), from input_bus_uid by resolve_buses
  std::vector<int> input_bus {};
  /// branch.*: the uid of the measured line of each input (NaN: none)
  std::vector<double> input_branch_uid {};
  /// branch.*: the branch index and end (1: from) of each input, by
  /// resolve_branches; the network the branches belong to
  std::vector<int> input_branch {};
  std::vector<char> input_branch_from {};
  const NetworkDae* network {nullptr};
  std::vector<CompiledBlock> blocks {};
  std::vector<int> output_block {};  ///< block feeding each output
  std::vector<int> topo {};  ///< blocks in dependency order
  /// GraphDecl::init_finish bound to the record (empty: none)
  std::function<std::expected<void, std::string>(GraphInitView&)>
      init_finish {};
};

namespace graph_detail
{

[[nodiscard]] double parse_number(std::string_view s);

template<class P>
[[nodiscard]] double param_value(const GraphDecl<P>& g,
                                 const ParamDecl<P>& d,
                                 const P& p)
{
  if (d.value != nullptr) {
    return d.value(p);
  }
  for (const auto& f : g.fields) {
    if (f.name == d.text) {
      return f.get(p);
    }
  }
  return parse_number(d.text);
}

/// A field value or a number (signal params; no =expressions).
template<class P>
[[nodiscard]] double text_value(const GraphDecl<P>& g,
                                std::string_view text,
                                const P& p)
{
  for (const auto& f : g.fields) {
    if (f.name == text) {
      return f.get(p);
    }
  }
  return parse_number(text);
}

/// The source chosen by `in.select` (std::invalid_argument when the
/// record's value is not one of the choices).
[[nodiscard]] std::string_view select_choice(const SignalDecl& in,
                                             std::string_view model,
                                             double value);

/// Wiring and dependency order (non-template part of compile_graph).
void finish_compile(std::span<const EdgeDecl> edges, CompiledGraph& cg);

}  // namespace graph_detail

/// Resolve the bus uids of the bus.* inputs (CompiledGraph::input_bus_uid)
/// to bus indices with `bus_index` (−1: unknown uid; empty: no buses
/// available).  Errors name the input and the uid.
[[nodiscard]] std::expected<void, std::string> resolve_buses(
    CompiledGraph& cg, const std::function<int(Uid)>& bus_index);

/// Resolve the line uids of the branch.* inputs to branch indices with
/// `branch_index` (−1: unknown uid) and the measured end from the
/// resolved input_bus (run resolve_buses first; −1: the from end), in
/// `network`.  Errors name the input, the line and the bus.
[[nodiscard]] std::expected<void, std::string> resolve_branches(
    CompiledGraph& cg,
    const std::function<int(Uid)>& branch_index,
    const NetworkDae* network);

/// Characteristic scales of a compiled graph (`VarScaling::nominal`,
/// block_scales.cpp), per block: its output and its state(s).  Jackson's
/// node scaling in dependency order: s_out = min(limit, s_in·||H||_∞),
/// closed forms per kernel (order <= 2), the exact estimates (the power
/// of two at or below one is taken once, by DaeProblem::set_var_scale):
///  - inputs: Δω, Δf, f (machine.dw, bus.df, bus.f) 1e-2 p.u.; P, Q, V,
///    I, Efd, slots and the rest 1 p.u. (`input_signal_scale`);
///  - sum Σ s_k; gain |k|·s; lag |k|·s capped by its non-windup limit;
///  - lead_lag: state s, output max(1, |a|)·s;
///  - washout: state |k|·s (washout_ff: s), output min(lim, |k|/T·s);
///  - lead_lag2: x1 s·||1/den||_∞ (1 real poles, 1/(2ζ√(1−ζ²))
///    resonant), x2 s/a1, output s·||num/den||_∞ (RTF sections: x1 s,
///    x2 s/(2·T9));
///  - integrator / pi / rate_integrator: max |lim|, unlimited 1 p.u.;
///    pi_vl: its limit signals' scale;
///  - limiter (vss / vst) min(s, max(|vmin|, |vmax|));
///  - exciter fields, rectifiers, saturation: 1 p.u.; timer 1 s.
/// A feedback input not yet scaled when its loop is broken reads 1.
struct BlockScales
{
  std::vector<double> out {};
  std::vector<double> x1 {};  ///< the block's (first) state
  std::vector<double> x2 {};  ///< lead_lag2's x2, exciter_field_vl's s
};

/// The scale of a graph input by its endpoint (`graph_scales`).
[[nodiscard]] double input_signal_scale(std::string_view endpoint) noexcept;

[[nodiscard]] BlockScales graph_scales(const CompiledGraph& cg);

/// Every difference between two compiled graphs, one line each (empty:
/// bit-identical): the parity gate between a compiled `GraphDecl` and
/// its models.json form.  Compared: the input / output signals (a
/// signal `param` text by value when both are numbers: the runtime form
/// renders a literal its own way), the resolved inputs (endpoint,
/// param, bus / branch uids and indices), every block (id, kernel,
/// parameters, wiring, signs, state, limit kind and values, x0,
/// x0_from), output_block, topo and whether an init_finish is bound.
/// Numbers compare by their bits (NaN equals NaN, -0 differs from +0).
/// The limit texts (vmin_text / vmax_text) only name limits in
/// messages and are not compared.
[[nodiscard]] std::vector<std::string> compiled_graph_diff(
    const CompiledGraph& a, const CompiledGraph& b);

/// Bind a declaration to one record of its parameter struct
/// (std::invalid_argument: a select value that is not a choice).
///
/// The compilation below resolves blocks, parameters and ports by name
/// and used to assume `graph_ok(g)` had run (audit C++ 2026-12-11, P1):
/// with a declaration built at runtime (models.json) that is no longer a
/// static_assert's job, and the misses indexed past the arrays (block
/// `-1`, port `-1`, parameter `-1`: UB).  The public entry re-runs
/// `visit_graph_problems` and throws with every problem instead.  The
/// check is build-time work (once per record at case build); the shipped
/// declarations still carry their `static_assert(graph_ok(...))`.
template<class P>
[[nodiscard]] CompiledGraph compile_graph(const GraphDecl<P>& g, const P& p)
{
  std::vector<std::string> problems;
  visit_graph_problems(
      g,
      [&problems](std::string_view what, std::string_view where)
      { problems.push_back(std::format("{}: {}", where, what)); });
  if (!problems.empty()) {
    std::string msg = std::format("model '{}': invalid block graph", g.model);
    for (const auto& problem : problems) {
      msg += std::format("\n  {}", problem);
    }
    throw std::invalid_argument(msg);
  }
  CompiledGraph cg {
      .model = g.model,
      .inputs = g.inputs,
      .outputs = g.outputs,
  };
  const double nan = std::numeric_limits<double>::quiet_NaN();
  for (const auto& in : g.inputs) {
    std::string_view ep = in.endpoint;
    if (ep == "select") {
      ep = graph_detail::select_choice(
          in, g.model, graph_detail::text_value(g, in.select, p));
    }
    cg.input_endpoint.push_back(ep);
    // bus.f / bus.df: the filter T; const: its value (empty: 0)
    // an optional slot: its value while empty
    const bool has_param = ep == "bus.f" || ep == "bus.df"
        || ((ep == "const" || (in.optional && ep.starts_with("slot.")))
            && !in.param.empty());
    cg.input_param.push_back(
        has_param ? graph_detail::text_value(g, in.param, p) : nan);
    cg.input_bus_uid.push_back(
        in.bus.empty() ? nan : graph_detail::text_value(g, in.bus, p));
    cg.input_bus.push_back(-1);
    cg.input_branch_uid.push_back(
        in.branch.empty() ? nan : graph_detail::text_value(g, in.branch, p));
    cg.input_branch.push_back(-1);
    cg.input_branch_from.push_back(1);
  }
  cg.blocks.reserve(g.blocks.size());
  for (const auto& bd : g.blocks) {
    CompiledBlock b {
        .id = bd.id,
        .kernel = bd.kernel,
        .signs = bd.signs,
        .state = bd.state,
        .limit = bd.limit,
    };
    b.par.fill(std::numeric_limits<double>::quiet_NaN());
    for (const auto& pd : bd.params) {
      if (pd.use == ParamUse::gui) {
        continue;
      }
      const int k = kernel_param_index(bd.kernel, pd.name);
      b.par[static_cast<std::size_t>(k)] = graph_detail::param_value(g, pd, p);
    }
    if (bd.limit != LimitKind::none) {
      b.vmin = graph_detail::param_value(g, bd.lim_min, p);
      b.vmax = graph_detail::param_value(g, bd.lim_max, p);
      b.vmin_text = bd.lim_min.text;
      b.vmax_text = bd.lim_max.text;
    }
    if (!bd.init_state.text.empty()) {
      b.x0 = graph_detail::param_value(g, bd.init_state, p);
    }
    if (!bd.init_from.empty()) {
      for (std::size_t k = 0; k < g.blocks.size(); ++k) {
        if (g.blocks[k].id == bd.init_from) {
          b.x0_from = static_cast<int>(k);
        }
      }
      if (std::isnan(b.x0)) {
        b.x0 = 0.0;
      }
    }
    cg.blocks.push_back(b);
  }
  graph_detail::finish_compile(g.edges, cg);
  if (g.init_finish != nullptr) {
    cg.init_finish = [f = g.init_finish, p](GraphInitView& v)
    { return f(p, v); };
  }
  return cg;
}

/// The generic controller device.
class BlockDiagramDae final : public DaeDevice
{
public:
  /// `source`: the device the graph is bound to (a MachineDae, a
  /// RegcaDae: its "machine." / "converter." endpoints); `freq`: the
  /// shared bus-frequency devices (needed by bus.f / bus.df inputs;
  /// nullptr: such an input is an error).  std::invalid_argument on an
  /// endpoint the source does not have; `declare` throws it when a sink
  /// of the source already has a driver.
  BlockDiagramDae(const DaeContext& ctx,
                  std::string name,
                  CompiledGraph graph,
                  SignalSource& source,
                  BusFrequencyBank* freq = nullptr);

  [[nodiscard]] std::string_view model() const noexcept override
  {
    return m_g_.model;
  }
  [[nodiscard]] const std::string& name() const noexcept override
  {
    return m_name_;
  }
  void declare(DaeProblem& problem) override;
  void residual(double t,
                std::span<const double> z,
                std::span<double> phi) const override;
  void jacobian(double t,
                std::span<const double> z,
                JacobianSink& jac) const override;
  [[nodiscard]] std::expected<void, std::string> initialize(
      std::span<double> z) override;
  [[nodiscard]] int num_roots() const noexcept override { return m_num_roots_; }
  void roots(double t,
             std::span<const double> z,
             std::span<double> g) const override;
  bool on_root(int k, double t, std::span<double> z) override;
  /// The side where the block's current mode holds
  /// (`DaeDevice::root_hold_sign`, `kernel_root_policy`): output clamps,
  /// limited states at their bound, gates, select switches, freezes,
  /// timers, table segments, the PI hold roots; 0 for sqrt (its own
  /// hysteresis), a pi sliding on its limit and the bound crossings of
  /// a free limited state.
  [[nodiscard]] int root_hold_sign(int k) const override;
  /// `kernel_root_policy` of the block owning root k.
  [[nodiscard]] RootPolicy root_policy(int k) const override;
  /// The hold policy of local root k of a block with this kernel and
  /// limit kind (undeclared for a kernel without roots): the table the
  /// guard test checks for every kernel.
  [[nodiscard]] static RootPolicy kernel_root_policy(Kernel kernel,
                                                     LimitKind limit,
                                                     int k) noexcept;
  bool update_modes(double t, std::span<const double> z) override;
  [[nodiscard]] bool has_limits() const noexcept override;
  [[nodiscard]] double limit_overshoot(
      std::span<const double> z) const override;

  /// The first mode of block `id` (tests, chatter hunts; nullopt: no
  /// such block).
  [[nodiscard]] std::optional<int> block_mode(std::string_view id) const;
  /// Unknown carried by the output signal `id` (none: no such output, or
  /// an output that is not an unknown).
  [[nodiscard]] MaybeVar output_var(std::string_view id) const;
  /// Devices initialised by the steady-state Newton (process-wide count).
  [[nodiscard]] static long newton_init_count() noexcept;
  /// Bind a slot input (e.g. "vs") to an unknown of another device.
  /// False when the model has no such slot input.  With its `producer`,
  /// the input reads the producer's output while this device is
  /// initialised if the producer is initialised already (an excitation
  /// limiter, built before the exciters); otherwise it reads 0 there (a
  /// PSS, at 0 in steady state, initialised after the exciter).
  bool connect_input(std::string_view id,
                     VarIdx var,
                     const BlockDiagramDae* producer = nullptr);
  /// True once initialize() has succeeded.
  [[nodiscard]] bool initialized() const noexcept { return m_initialized_; }
  /// True when the slot input `id` is already driven (connect_input).
  [[nodiscard]] bool input_driven(std::string_view id) const;
  /// Share of an init_fallback slot input (input = gain · producer
  /// output); set by the producer at its initialisation.
  void set_input_gain(std::string_view id, double gain);
  /// Producer side of an init_fallback slot: output `out_id` drives
  /// input `in_id` of `cons` (connect_input already done); at its
  /// initialisation this device targets the values `cons` solved there.
  /// False when there is no such output.
  bool add_consumer(std::string_view out_id,
                    BlockDiagramDae& cons,
                    std::string_view in_id);
  /// How the consumers of one output share it: false (default) every
  /// consumer reads the output (the PSS/E per-unit copy, their solved
  /// values must agree), true each reads output · v_k / mean(v).
  void set_share_init(bool share_init) noexcept { m_share_init_ = share_init; }
  [[nodiscard]] const CompiledGraph& graph() const noexcept { return m_g_; }
  /// Value solved for an `init` input at initialisation (Vref, Pref).
  [[nodiscard]] double init_value(std::string_view id) const;
  /// Input `port` (0-based) of block `block` at the point `z` (NaN: no
  /// such block or port): a read-only probe of internal signals, e.g.
  /// what an exciter's take-over gate sees.
  [[nodiscard]] double block_input(std::span<const double> z,
                                   std::string_view block,
                                   int port = 0) const;
  /// The `init` input named `ref` ("vref", "pref"): a reference a
  /// reference_change event may move.
  [[nodiscard]] std::optional<double> reference(
      std::string_view ref) const override;
  [[nodiscard]] std::expected<void, std::string> set_reference(
      std::string_view ref, double value) override;
  /// `pi` blocks slide on their output limit (BuildOptions::pi_sliding)
  /// instead of chattering between held and free; a device built outside
  /// `Simulation::build` starts with it off.
  void set_pi_sliding(bool on) noexcept
  {
    m_pi_sliding_ = on;
    forget_kept_rows();
  }
  /// Differentiate every row again at the next `jacobian` (the kept rows
  /// are an optimisation: the values are the same with or without).
  void forget_kept_rows() const noexcept { m_kept_.valid = false; }

private:
  static constexpr std::size_t k_max_cols = 32;
  /// A sparse row / tangent over the unknowns.
  struct Lin
  {
    std::size_t n {0};
    std::array<VarIdx, k_max_cols> col {};
    std::array<double, k_max_cols> val {};
    void add(VarIdx c, double v);
    [[nodiscard]] double at(VarIdx c) const noexcept;
  };

  enum class InputKind : std::uint8_t
  {
    vt,  ///< |V| of the source's bus
    var,  ///< an unknown (dw, Ip, Vr, Vi, a slot signal)
    init,  ///< solved at initialisation
    zero,  ///< empty optional slot / constant 0
    source,  ///< a source quantity with its gradient (Pe, Pm, Ifd, It)
    bus_f,  ///< bus frequency (shared BusFrequencyDae)
    branch,  ///< P / Q / Ir / Ii at one end of a branch (value: which)
  };
  struct InputBinding
  {
    InputKind kind {InputKind::zero};
    VarIdx var {};  ///< kind var
    /// init; bus_f: the offset (1: f, 0: df); zero: a const / mbase value
    double value {0.0};
    /// kind source (and a source unknown until declare): the source and
    /// its signal handle (SignalSource::find_signal)
    const SignalSource* src {nullptr};
    int sig {-1};
    const BusFrequencyDae* meter {nullptr};  ///< kind bus_f
    int bus {-1};  ///< kind vt: the measured bus index
    int branch {-1};  ///< kind branch: the branch, `value` the quantity
    bool from {true};  ///< kind branch: the from end
    /// kind var of an init_fallback slot: the producer's share (input =
    /// gain · output)
    double gain {1.0};
    /// an init_fallback slot driven by a producer: solved as an init
    /// input at initialisation, the producer's output after
    bool solve_at_init {false};
    /// kind var of a slot: the producer (connect_input), read at
    /// initialisation when it is initialised already
    const BlockDiagramDae* producer {nullptr};
  };
  /// A branch.* input at z: its value and its derivatives with respect
  /// to the four end-voltage unknowns.
  struct BranchMeas
  {
    double value {0.0};
    std::array<VarIdx, 4> col {};
    std::array<double, 4> d {};
  };
  [[nodiscard]] BranchMeas branch_meas(std::span<const double> z,
                                       const InputBinding& in) const;

  [[nodiscard]] double input_value(std::span<const double> z, int i) const;
  /// The measured bus of input i (bus.* endpoints): its resolved index,
  /// else the bus of the bound device.
  [[nodiscard]] int bus_of_input(std::size_t i) const noexcept
  {
    const int b = i < m_g_.input_bus.size() ? m_g_.input_bus[i] : -1;
    return b >= 0 ? b : m_bus_;
  }
  /// d(input i)/dz · scale into `row` (kinds source and bus_f).
  void input_grad(std::span<const double> z,
                  const InputBinding& in,
                  double scale,
                  Lin& row) const;
  [[nodiscard]] double source_value(std::span<const double> z,
                                    const GraphSource& s) const;
  /// Output of block b (unknown-output blocks read their unknown).
  [[nodiscard]] double block_out(std::span<const double> z, int b) const;
  /// Kernel expression of block b (sum / limiter input before the state).
  [[nodiscard]] double block_expr(std::span<const double> z, int b) const;
  [[nodiscard]] bool output_is_unknown(int b) const noexcept;
  [[nodiscard]] bool limited(int b) const noexcept;
  /// Drive of a non-windup block: k·in − x (lag), k·in (integrator).
  [[nodiscard]] double lag_drive(std::span<const double> z, int b) const;
  /// exciter_field_vl: the upper limit clip(in2, vmin, vmax) and the
  /// free drive in − (KE + SE(x))·x
  [[nodiscard]] double vl_upper(std::span<const double> z, int b) const;
  /// init_state / init_from: the initial output of block init_from (0: none)
  [[nodiscard]] std::expected<double, std::string> init_from_value(
      std::span<double> z, int b);
  [[nodiscard]] double vl_drive(std::span<const double> z, int b) const;
  /// exciter_field_vl at a limit: TE x' = −κ (x − bound), κ = TE / 1 ms
  static constexpr double k_vl_track = 1e3;
  /// The active bound of a clamped exciter_field_vl (mode ±1).
  [[nodiscard]] double vl_bound(std::span<const double> z,
                                int b,
                                int mode) const;
  /// Release function of a clamped exciter_field_vl (< 0: leave).
  [[nodiscard]] double vl_release(std::span<const double> z,
                                  int b,
                                  int mode) const;
  void vl_jacobian(std::span<const double> z, int b, JacobianSink& jac) const;
  [[nodiscard]] std::pair<double, double> saturation(int b,
                                                     double e) const noexcept;
  [[nodiscard]] double lead_ratio(int b) const noexcept;

  void reverse_row(std::span<const double> z, int b, Lin& row) const;
  void reverse_source(std::span<const double> z,
                      const GraphSource& s,
                      double adj,
                      Lin& row,
                      std::array<double, k_graph_max_blocks>& adj_out,
                      std::array<bool, k_graph_max_blocks>& touched) const;
  void tangent_of_source(std::span<const double> z,
                         const GraphSource& s,
                         Lin& t) const;
  void tangent_of_block(std::span<const double> z, int b, Lin& t) const;

  // ---- F5 vocabulary (block_kernels.cpp) ----------------------------------
  /// d(out or row)/d(inputs, own unknowns).
  struct Partials
  {
    std::array<double, 8> in {};
    double x1 {0.0};
    double x2 {0.0};
  };
  [[nodiscard]] static bool generic(Kernel k) noexcept;
  /// rate_integrator: its row (free state) and its zero crossings (rate
  /// clip, non-windup), shared by gen_row / gen_roots and the program.
  [[nodiscard]] static double rate_integrator_row(const OutputClamp& c,
                                                  double k,
                                                  double u,
                                                  Partials* d) noexcept;
  static void rate_integrator_roots(const OutputClamp& c,
                                    const NonWindup& nw,
                                    double k,
                                    double u,
                                    double x,
                                    std::span<double> g,
                                    double rc = k_default_roundoff_factor,
                                    bool floor = true);
  /// Zero-crossing functions of block b (legacy and generic kernels).
  [[nodiscard]] int block_roots(int b) const noexcept;
  /// Output of a generic feedthrough block (and its partials).
  [[nodiscard]] double gen_out(std::span<const double> z,
                               int b,
                               Partials* d) const;
  /// Residual row r (0: the state, 1: the second state) of a generic
  /// dynamic block (and its partials); mass in gen_mass.
  [[nodiscard]] double gen_row(std::span<const double> z,
                               int b,
                               int r,
                               Partials* d) const;
  [[nodiscard]] double gen_mass(int b, int r) const noexcept;
  /// Jacobian row r of block b (not exciter_field_vl).
  void gen_jacobian_row(std::span<const double> z,
                        int b,
                        int r,
                        Lin& row) const;
  void jacobian_row(std::span<const double> z, int b, int r, Lin& row) const;
  /// Row r of block b: the state's, or the second state's (lead_lag2).
  [[nodiscard]] EqIdx row_of(int b, int r) const noexcept
  {
    const auto bi = static_cast<std::size_t>(b);
    return eq_of(r == 0 ? var_of(bi) : m_var2_[bi].value());
  }

  // ---- Jacobian rows that do not depend on the state ------------------
  //
  // Most rows are linear while the modes hold (lags, lead-lags, washouts,
  // sums and gains between states).  They are differentiated once and
  // emitted from `m_kept_` until a mode of the device changes, or a clip
  // on the way has another slope: inside a mode, a Newton iterate may
  // still pass a limit.  Which rows qualify is a property of the graph
  // (`linear_rows`), never observed from values.
  /// The partials of a clip: of its output (in1..in3, the state) and of
  /// its row (the same); a limiter: 1 when it passes, else 0.
  using ClipSlopes = std::array<double, 8>;
  struct KeptRows
  {
    bool valid {false};
    std::vector<std::uint8_t> linear {};  ///< by block: its rows are kept
    /// the modes the values were taken with: m_mode_ and m_nonwindup_
    std::vector<std::array<int, 3>> modes {};
    std::vector<int> clips {};  ///< the clips the kept rows go through
    std::vector<ClipSlopes> slopes {};  ///< ... and their slopes, by clip
    std::vector<std::uint32_t> first {};  ///< by kept row, then the end
    std::vector<VarIdx> col {};
    std::vector<double> val {};
  };
  mutable KeptRows m_kept_ {};
  /// The blocks whose rows depend on parameters, modes and the slopes of
  /// the `clips` only.
  void linear_rows(std::vector<std::uint8_t>& linear,
                   std::vector<int>& clips) const;
  [[nodiscard]] ClipSlopes clip_slopes(std::span<const double> z, int b) const;
  /// `m_kept_` holds the rows of the present modes and slopes (inside a
  /// ValueScope of `z`).
  void refresh_kept_rows(std::span<const double> z) const;
  void gen_roots(std::span<const double> z, int b, std::span<double> g) const;
  bool gen_on_root(int b, int k, std::span<double> z);
  /// `root_hold_sign` of local root k of a generic block b.
  [[nodiscard]] int gen_hold_sign(int b, int k) const noexcept;
  bool gen_update(std::span<const double> z, int b);
  /// A select_switch's mode from its comparison at t = 0 (in3 > thr:
  /// in1, else in2, a control exactly at the threshold included);
  /// gen_update keeps the mode at the threshold (continuity), so the
  /// initial mode is set here.  True when the mode changed.
  bool switch_mode_t0(std::span<const double> z, int b);
  [[nodiscard]] std::expected<void, std::string> gen_init_forward(
      std::span<double> z, int b);
  [[nodiscard]] std::expected<void, std::string> gen_init_backward(
      std::span<double> z, int b, double out);
  /// The blocks whose limit ports were deferred by the backward pass
  /// (R2): forward their limit sources, then check their initial
  /// outputs against the limits (end of initialize()).
  [[nodiscard]] std::expected<void, std::string> gen_init_deferred(
      std::span<double> z);
  /// Check the numbers of generic block b (constructor).
  void gen_check(int b) const;
  /// Reverse-mode tail: push adjoints of feedthrough blocks to unknowns.
  void propagate(std::span<const double> z,
                 std::array<double, k_graph_max_blocks>& adj_out,
                 std::array<bool, k_graph_max_blocks>& touched,
                 Lin& row) const;
  [[nodiscard]] double in_value(std::span<const double> z, int b, int k) const;

  // initialisation
  [[nodiscard]] std::expected<void, std::string> init_forward(
      std::span<double> z, int b);
  [[nodiscard]] std::expected<void, std::string> init_backward(
      std::span<double> z, int b, double out);
  [[nodiscard]] std::expected<void, std::string> init_backward_source(
      std::span<double> z, const GraphSource& s, double out);
  /// GraphDecl::init_finish, then the device's residual at the result
  /// (an error above k_init_finish_tol: the hook broke the steady state)
  [[nodiscard]] std::expected<void, std::string> run_init_finish(
      std::span<double> z);
  /// Steady state by Newton where the backward pass fails (see the
  /// .cpp); `why` is the backward pass's error.
  [[nodiscard]] std::expected<void, std::string> init_newton(
      std::span<double> z, std::string_view why);
  /// Walk the linear steady-state chain (gain, gain_inv, lag, lead-lag,
  /// limiter) back from s: its root block (>= 0) or input (-1 - index),
  /// with the chain's steady-state gain.
  [[nodiscard]] int linear_chain(GraphSource s, double& gain) const;
  /// Sum b with several inputs on the way to an init input: all linear
  /// chains from one root (see the .cpp).
  [[nodiscard]] std::expected<void, std::string> init_linear_meet(
      std::span<double> z, int b, std::span<const int> paths, double target);
  /// Most sum inputs on the way to an init input (the sum's ports).
  static constexpr std::size_t k_max_sum_paths =
      std::tuple_size_v<decltype(CompiledBlock::in)>;
  /// A source whose steady-state output is 0 (a washout, behind gains).
  [[nodiscard]] bool steady_zero(const GraphSource& s) const;
  [[nodiscard]] bool reaches_init(const GraphSource& s) const;

  // ---- flat evaluation program (built in declare) -------------------------
  //
  // residual() and roots() evaluate every signal once into a value array
  // (the inputs, then the feedthrough blocks in dependency order) and the
  // rows from it, instead of walking the graph back from each row.  The
  // steps keep only what the evaluation reads (resolved operands, the
  // kernel constants), packed in one array, so that a device touches few
  // cache lines per call (a large system's devices do not stay in cache
  // between two calls).  The expressions are those of block_out and the
  // row kernels (shared helpers in the .cpp): the results are the same
  // bit for bit.  Kernels without a step of their own run their usual
  // code and read their inputs through source_value from the values.
  //
  // An operand a >= 0 is the unknown z[a] (an unknown block output, a
  // measured unknown input), a < 0 the value slot -1 - a (slots: the
  // inputs, then the blocks).
  enum class OpCode : std::uint8_t
  {
    // value steps: v[out] = ...
    in_const,  ///< an init / constant input: c0 (sync_inputs)
    in_vt,  ///< |V| of the bus (Vr: var, Vi: in)
    in_input,  ///< any other input: input_value
    gain,  ///< c0·in
    gain_inv,  ///< in / c0
    lead_lag,  ///< ratio c0
    lead_lag_inc,  ///< ratio c0
    washout,  ///< k c0, t c1
    washout_ff,  ///< c0 = k / t
    sum,  ///< signed sum of the inputs (m_prog_in_)
    block_out,  ///< any other feedthrough kernel (block_out)
    // residual rows of block `out`: phi[eq(var)] += ...
    row_lag,  ///< x − c0·in (0 at a non-windup limit)
    row_integrator,  ///< −c0·in (0 at a non-windup limit)
    row_x_in,  ///< x − in (lead-lags, washout_ff)
    row_washout,  ///< x − c0·in
    row_limiter,  ///< x − clamp(in)
    row_sum,  ///< x − signed sum
    row_rate_integrator,  ///< rate_integrator_row, k c0
    row_block,  ///< any other dynamic kernel (residual_block)
  };
  struct Op
  {
    OpCode code {OpCode::in_input};
    std::uint8_t nin {0};  ///< sum: number of inputs
    std::uint8_t minus {0};  ///< sum: bit k set: input k is subtracted
    bool may_limit {false};  ///< row_lag / row_integrator: non-windup
    /// value steps: the slot written; rows: the block
    std::uint16_t out {0};
    /// operand of the input (sum: offset of its operands in m_prog_in_)
    std::int32_t in {0};
    VarIdx var {};  ///< the block's unknown (rows, x of a lead-lag)
    double c0 {0.0};
    double c1 {0.0};
  };
  /// Value slot of a source: inputs first, then blocks.
  [[nodiscard]] std::size_t slot_of(const GraphSource& s) const noexcept
  {
    return s.kind == GraphSource::Kind::input
        ? static_cast<std::size_t>(s.index)
        : m_g_.inputs.size() + static_cast<std::size_t>(s.index);
  }
  /// Value array on the stack up to this many slots (else m_vals_heap_).
  static constexpr std::size_t k_stack_values = 128;
  void build_program();
  void build_root_program();
  /// Copy the values of the init / constant inputs into their steps.
  void sync_inputs() noexcept;
  /// Fill v (one value per slot) and make it the source of source_value
  /// until the ValueScope ends.
  class ValueScope;
  void fill_values(std::span<const double> z,
                   std::span<double> v,
                   std::span<const Op> steps) const;
  /// A sum step: Σ ± its operands, in input order.
  [[nodiscard]] double prog_sum(std::span<const double> z,
                                std::span<const double> v,
                                const Op& op) const;
  /// The value array: `stack` when it is large enough.
  [[nodiscard]] std::span<double> value_array(
      std::array<double, k_stack_values>& stack) const;
  /// Residual rows of a block without a row step of its own.
  void residual_block(std::span<const double> z,
                      int b,
                      std::span<double> phi) const;
  /// Values of the evaluation in progress (nullptr: evaluate on demand).
  mutable const double* m_vals_ {nullptr};
  /// A block with zero crossings (roots(), in m_root_blocks_ order).
  struct RootOp
  {
    std::uint16_t block {0};
    std::uint16_t first {0};  ///< its first root
    bool rate_integrator {false};  ///< rate_integrator_roots, else gen.
    std::int32_t in {0};  ///< rate_integrator: operand of the input
    VarIdx var {};  ///< rate_integrator: the state
    double k {1.0};  ///< rate_integrator: the gain
  };
  /// A bounded unknown limit_overshoot checks against constant limits.
  struct BoundOp
  {
    VarIdx var {};
    double lo {0.0};
    double hi {0.0};
    /// A limiter's block (its OutputClamp::held widens the limits): −1
    /// for a non-windup state.
    int clamp {-1};
  };
  std::vector<Op> m_prog_ {};  ///< the value steps, then the row steps
  /// The value steps roots() needs (its sources only).
  std::vector<Op> m_root_prog_ {};
  std::vector<RootOp> m_root_ops_ {};
  std::vector<BoundOp> m_bound_ops_ {};
  std::size_t m_prog_values_ {0};  ///< number of value steps
  std::vector<std::int32_t> m_prog_in_ {};  ///< operands of the sums
  std::vector<std::int32_t> m_operand_ {};  ///< operand of each slot
  /// Value array when the stack one is too small.
  mutable std::vector<double> m_vals_heap_ {};

  const DaeContext& m_ctx_;
  std::string m_name_;
  CompiledGraph m_g_;
  SignalSource& m_src_;
  /// Bus of the source (its |V| input; SignalSource::signal_bus once).
  int m_bus_ {-1};
  /// output_is_unknown of each block (fixed by the declaration: kept
  /// here so the evaluation never re-derives it from kernel_info).
  std::vector<std::uint8_t> m_out_unknown_ {};
  /// Blocks limit_overshoot inspects, block order (set in declare).
  std::vector<int> m_overshoot_blocks_ {};

  /// Sink handle of each output on m_src_ (-1: a slot output).
  std::vector<int> m_sink_ {};
  std::vector<MaybeVar> m_var_ {};  ///< unknown of each block
  /// Unknown of block bi (it has one: a state block).
  [[nodiscard]] VarIdx var_of(std::size_t bi) const noexcept
  {
    return m_var_[bi].value();
  }
  std::vector<InputBinding> m_in_ {};
  std::vector<MaybeVar> m_var2_ {};  ///< second unknown (lead_lag2)
  /// generic kernel modes: [0] the main mode, [1] a second one (PI hold)
  std::vector<std::array<int, 2>> m_mode_ {};
  /// blocks with zero crossings and their first root, block order
  std::vector<std::pair<int, int>> m_root_blocks_ {};
  int m_num_roots_ {0};
  std::vector<NonWindup> m_nonwindup_ {};  ///< by block
  std::vector<OutputClamp> m_clamp_ {};  ///< by block
  std::vector<std::array<double, 2>> m_sat_ {};  ///< quadratic (A, B)
  /// initialisation scratch: 1 solved, 2 being searched (reaches_init)
  mutable std::vector<std::uint8_t> m_done_ {};
  /// m_done_ before an output's backward pass (initialize; kept so a
  /// re-initialisation does not allocate)
  std::vector<std::uint8_t> m_done_save_ {};
  /// var_clamp / pi_vl blocks solved backward with a limit port that
  /// leads to an init input (checked once every block is initialised)
  std::vector<int> m_init_deferred_ {};
  bool m_initializing_ {false};  ///< slot inputs read 0
  bool m_initialized_ {false};  ///< initialize() succeeded once
  bool m_pi_sliding_ {false};  ///< set_pi_sliding
  struct Consumer
  {
    std::size_t out {0};
    BlockDiagramDae* dev {nullptr};
    std::string_view in {};
  };
  std::vector<Consumer> m_consumers_ {};
  std::vector<double> m_out_target_ {};
  bool m_share_init_ {false};
  /// consumer_targets scratch (kept: no allocation per initialisation)
  std::vector<const Consumer*> m_consumer_scratch_ {};
  std::vector<double> m_consumer_values_ {};
  /// m_out_target_: the initial value of each output its consumers need
  /// (NaN: none), in place.
  [[nodiscard]] std::expected<void, std::string> consumer_targets();
};

}  // namespace gtopt::stab
