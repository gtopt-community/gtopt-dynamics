// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      block_graph.hpp
 * @brief     Declared block graph of a controller model (one source for
 *            the DAE assembly and the GUI block diagram)
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * A controller (exciter, governor, stabiliser, ...) is DECLARED as a
 * `GraphDecl<P>` over its parameter struct P: input signals (read from the
 * machine, the network, another device of the same machine or solved at
 * initialisation), output signals, blocks of a closed kernel vocabulary
 * and the wires between their ports.  The same constexpr declaration is
 *
 *  - compiled (`compile_graph`) into the numeric `CompiledGraph` that the
 *    generic `BlockDiagramDae` device assembles (residual, analytic
 *    Jacobian, zero crossings, steady-state initialisation), and
 *  - described (`describe_graph`) as the `blocks` member of the
 *    `--dump-schema` registry (gui/docs/block-graph-schema.md).
 *
 * The graph is checked at compile time (`static_assert(graph_ok(decl))`):
 * unique ids, every port wired exactly once, every edge endpoint and
 * signal resolving, every parameter / limit text a field of P (from the
 * model's `FieldDecl` table), a number, or an `=expression` over fields
 * with its value function, and no algebraic loop (a cycle must pass
 * through a block whose output is an unknown).
 *
 * Adding a block type: one `Kernel` enumerator, its row in `kernel_info`
 * (GUI type, parameters, arity, feedthrough, state), and its cases in
 * block_diagram_dae.cpp (value, residual, reverse and forward partials,
 * steady state, inverse steady state, roots).  Nothing else changes.
 */

#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <gtopt/basic_types.hpp>

namespace gtopt::stab
{

/// Engine kernel of a block.  The GUI type (`kernel_info().gui_type`) is
/// derived from it, so the two can never disagree.
/// Most blocks of one graph (REEC_A needs 52).  Sizes only stack arrays
/// of the graph checks and of one Jacobian row; compiled graphs hold
/// vectors of their actual size.
inline constexpr std::size_t k_graph_max_blocks = 96;

enum class Kernel : std::uint8_t
{
  sum,  ///< Σ ± in_k (one sign per input); optional algebraic state
  gain,  ///< k·in
  gain_inv,  ///< in / k (drawn as a gain "=1/k")
  lag,  ///< T x' = k·in − x, out = x; limits: non-windup
  lead_lag,  ///< T2 x' = in − x, out = (1 − a)·x + a·in, a = T1/T2
  lead_lag_inc,  ///< T2 x' = in − x, out = x + a·(in − x)
  washout,  ///< T x' = k·in − x, out = (k·in − x)/T
  washout_ff,  ///< T x' = in − x, out = (k/T)·(in − x)
  exciter_field,  ///< TE x' = in − (KE + SE(x))·x, out = x (IEEE DC)
  limiter,  ///< algebraic out = clip(in); limits: output
  integrator,  ///< T x' = k·in, out = x; limits: non-windup (421.5 §E.5)
  // ---- F5 vocabulary (block_kernels.cpp) ----
  max_gate,  ///< out = max(in1, in2) (HV gate); root at in1 = in2
  min_gate,  ///< out = min(in1, in2) (LV gate)
  product,  ///< out = in1·in2
  divide,  ///< out = in1 / in2
  sqrt,  ///< out = √max(in, 0); eps > 0: 0 until in > eps (hysteresis)
  var_clamp,  ///< out = clip(in1, in2 (min), in3 (max)): limits as inputs
  deadband,  ///< out = in − clip(in, lo, hi) (0 inside [lo, hi])
  table,  ///< piecewise linear y(in) through up to 4 points, flat outside
  select_switch,  ///< out = in3 > thr ? in1 : in2; root at in3 = thr
  rate_limiter,  ///< T x' = clip(in − x, T·rmin, T·rmax), out = x
  rate_integrator,  ///< T x' = clip(k·in, rmin, rmax), out = x; non-windup
  pi,  ///< x' = ki·in, out = clip(kp·in + x) (421.5 §E.7 non-windup PI)
  lead_lag2,  ///< (1 + b1 s + b2 s²)/(1 + a1 s + a2 s²), two states
  freeze_integrator,  ///< T x' = k·in unless in2 > thr (frozen), out = x
  rectifier_fex,  ///< out = FEX(in), IEEE 421.5 rectifier loading of IN
  saturation,  ///< out = SE(in): exciter saturation (quadratic | A e^(B x))
  rectifier_efd,  ///< out = in·FEX(in2 / in): EFD of an AC exciter, VE·FEX(IN)
  /// exciter_field with non-windup limits: lower lim_min (VEMIN), upper
  /// clip(in2, lim_min, lim_max), a signal (AC7B / AC8B VFEMAX limit
  /// (VFEMAX − KD·IFD)/(KE + SE(VE))); at a limit x tracks it with a
  /// 1 ms time constant
  exciter_field_vl,
  /// the non-windup PI of `pi` with its limits as signals (in2 lower,
  /// in3 upper) and a freeze input (in4 > thr: x' = 0), the WECC REEC
  /// PI blocks (PSS/E REEC_A/B/C): out = clip(kp·in + x, in2, in3).
  /// Held at a limit, x tracks it with time constant t_track (default
  /// 3e-5 s; 0: hold only): x' = min(ki·in, max(0, (hi − v)/t_track)) at
  /// the upper limit (mirror at the lower), v = kp·in + x, so that the
  /// output slides along a limit whose distance kp·in shrinks (the PSS/E
  /// discrete hold as t_track → 0; OpenIPSL's T_aw taper, ANDES
  /// PITrackAW).  exit_hyst h (default 0): the hold ends when v is inside
  /// the limit by (1 + h)·ki·|in|·t_track instead of ki·|in|·t_track, a
  /// gap of h·ki·|in|·t_track to the re-entry at the limit (x' = ki·in
  /// there, as free; the output stays on the limit until the exit, so it
  /// may differ from v by up to (1 + h)·ki·|in|·t_track)
  pi_vl,
  /// lag T x' = k·in − x frozen while in2 > thr (x' = 0); optional
  /// non-windup static limits (REEC Tiq and Pord lags in a voltage dip)
  lag_freeze,
  /// out = in^n (n an integer: any sign of in; else in < 0 reads 0): the
  /// exponents of the IEEE 421.5-2016 limiters (OEL2C c1, c2; UEL2C k1,
  /// k2; SCL1C k)
  power,
  /// on-delay timer (Modelica.Blocks.Logical.Timer): x' = 1 while in >
  /// thr, else x decays to 0 with time constant t_reset (default 1 ms,
  /// the reset of the timer); out = x, the time elapsed since in rose
  /// above thr (SCL1C fixed-time pickup).  One root at in = thr.
  timer,
};

enum class LimitKind : std::uint8_t
{
  none,
  windup,
  nonwindup,
  output,
};

[[nodiscard]] constexpr std::string_view to_string(LimitKind k) noexcept
{
  switch (k) {
    case LimitKind::windup:
      return "windup";
    case LimitKind::nonwindup:
      return "nonwindup";
    case LimitKind::output:
      return "output";
    case LimitKind::none:
      break;
  }
  return "";
}

/// VE from EFD and c = KC·IFD (OpenIPSL invFEX, PSS/E PAGV2 §15.2.4):
/// closed form per FEX segment, accepted only when it lands in the
/// segment it assumed (1e-9 slack at the kinks); nullopt when none does
/// (EFD <= 0 with c > 0, IN >= 1 where EFD = 0, or the 1.6e-4 gap of
/// the standard's rounded coefficients at IN = 0.433).
[[nodiscard]] inline std::optional<double> rectifier_efd_inverse(
    double efd, double c) noexcept
{
  constexpr double tol = 1e-9;
  if (c <= 0.0) {
    return efd;  // IN <= 0: FEX = 1
  }
  if (!(efd > 0.0)) {
    return std::nullopt;
  }
  if (const double ve = efd + (0.577 * c); c / ve < 0.433 + tol) {
    return ve;  // 1 − 0.577 IN
  }
  if (const double ve = std::sqrt(((efd * efd) + (c * c)) / 0.75);
      c / ve >= 0.433 - tol && c / ve < 0.75 + tol)
  {
    return ve;  // sqrt(0.75 − IN²)
  }
  if (const double ve = (efd / 1.732) + c; c / ve >= 0.75 - tol && c / ve < 1.0)
  {
    return ve;  // 1.732 (1 − IN)
  }
  return std::nullopt;
}

/// IEEE 421.5 quadratic exciter saturation SE(x) = B (x − A)² / x
/// through (E1, SE1), (E2, SE2): the (A, B) pair; (0, 0) (no
/// saturation) when a point is missing or the points give no curve.
[[nodiscard]] inline std::pair<double, double> quadratic_saturation(
    double e1, double se1, double e2, double se2) noexcept
{
  if (!(e1 > 0.0 && e2 > 0.0 && se1 > 0.0 && se2 > 0.0)) {
    return {0.0, 0.0};
  }
  const double r = std::sqrt((se2 * e2) / (se1 * e1));
  if (std::abs(r - 1.0) <= 1e-12) {
    return {0.0, 0.0};
  }
  const double a = ((r * e1) - e2) / (r - 1.0);
  return {a, (se1 * e1) / ((e1 - a) * (e1 - a))};
}

/// SE(x) and dSE/dx of the quadratic form (A, B): 0 for x <= A.
[[nodiscard]] inline std::pair<double, double> quadratic_saturation_at(
    double x, double a, double b) noexcept
{
  if (b <= 0.0 || x <= a) {
    return {0.0, 0.0};
  }
  return {b * (x - a) * (x - a) / x, b * (x - a) * (x + a) / (x * x)};
}

/// IEEE 421.5-2016 rectifier loading factor FEX(IN) (Annex D, Fig.
/// D.1) and its derivative: 1 for IN <= 0 (a transient negative IN is
/// clamped, never an error), 1 - 0.577 IN up to 0.433, sqrt(0.75 - IN²)
/// below 0.75, 1.732 (1 - IN) up to 1, and 0 (dFEX = 0) from 1 on.
/// Continuous at the breakpoints up to the standard's rounded
/// coefficients (jumps of 1.6e-4 at 0.433, 1.3e-5 at 0.75; no zero
/// crossing); the derivative jumps at 0.433 and 0.75 (the value at a
/// breakpoint is the right-hand segment's).
[[nodiscard]] inline std::pair<double, double> rectifier_fex(double in) noexcept
{
  if (in <= 0.0) {
    return {1.0, 0.0};
  }
  if (in < 0.433) {
    return {1.0 - (0.577 * in), -0.577};
  }
  if (in < 0.75) {
    const double r = std::sqrt(0.75 - (in * in));
    return {r, -in / r};
  }
  if (in < 1.0) {
    return {1.732 * (1.0 - in), -1.732};
  }
  return {0.0, 0.0};
}

/// EFD = VE·FEX(IN), IN = c / VE (c = KC·IFD): the output of an AC
/// exciter's rectifier, and its partials in VE and c.  VE <= 0: EFD = VE
/// (FEX of IN <= 0 is 1; no division).
struct RectifierEfd
{
  double efd {0.0};
  double d_ve {0.0};
  double d_c {0.0};
};
[[nodiscard]] inline RectifierEfd rectifier_efd(double ve, double c) noexcept
{
  if (ve <= 0.0) {
    return {.efd = ve, .d_ve = 1.0, .d_c = 0.0};
  }
  const double in = c / ve;
  const auto [f, df] = rectifier_fex(in);
  return {.efd = ve * f, .d_ve = f - (df * in), .d_c = df};
}

/// Static properties of a kernel.
struct KernelInfo
{
  std::string_view gui_type {};  ///< closed GUI vocabulary
  std::array<std::string_view, 8> params {};  ///< engine parameter names
  int arity {1};  ///< inputs (0: one per sum sign)
  bool feedthrough {false};  ///< out depends on in directly
  bool state {false};  ///< may carry an unknown
  bool state_optional {false};  ///< ... which is optional (sum)
  LimitKind limit {LimitKind::none};  ///< the limit kind it accepts
};

[[nodiscard]] constexpr KernelInfo kernel_info(Kernel k) noexcept
{
  switch (k) {
    case Kernel::sum:
      return {.gui_type = "sum",
              .params = {},
              .arity = 0,
              .feedthrough = true,
              .state = true,
              .state_optional = true,
              .limit = LimitKind::none};
    case Kernel::gain:
      return {.gui_type = "gain",
              .params = {"k"},
              .arity = 1,
              .feedthrough = true,
              .state = false,
              .state_optional = false,
              .limit = LimitKind::none};
    case Kernel::gain_inv:
      return {.gui_type = "gain",
              .params = {"den"},
              .arity = 1,
              .feedthrough = true,
              .state = false,
              .state_optional = false,
              .limit = LimitKind::none};
    case Kernel::lag:
      return {.gui_type = "lag",
              .params = {"k", "t"},
              .arity = 1,
              .feedthrough = false,
              .state = true,
              .state_optional = false,
              .limit = LimitKind::nonwindup};
    case Kernel::lead_lag:
    case Kernel::lead_lag_inc:
      return {.gui_type = "lead_lag",
              .params = {"t1", "t2", "ratio"},
              .arity = 1,
              .feedthrough = true,
              .state = true,
              .state_optional = false,
              .limit = LimitKind::none};
    case Kernel::washout:
    case Kernel::washout_ff:
      return {.gui_type = "washout",
              .params = {"k", "t"},
              .arity = 1,
              .feedthrough = true,
              .state = true,
              .state_optional = false,
              .limit = LimitKind::none};
    case Kernel::exciter_field:
      return {
          .gui_type = "custom",
          .params = {"ke", "te", "e1", "se1", "e2", "se2", "sat_a", "sat_b"},
          .arity = 1,
          .feedthrough = false,
          .state = true,
          .state_optional = false,
          .limit = LimitKind::none};
    case Kernel::exciter_field_vl:
      return {
          .gui_type = "custom",
          .params = {"ke", "te", "e1", "se1", "e2", "se2", "sat_a", "sat_b"},
          .arity = 2,
          .feedthrough = false,
          .state = true,
          .state_optional = false,
          .limit = LimitKind::nonwindup};
    case Kernel::integrator:
      return {.gui_type = "integrator",
              .params = {"k", "t"},
              .arity = 1,
              .feedthrough = false,
              .state = true,
              .state_optional = false,
              .limit = LimitKind::nonwindup};
    case Kernel::limiter:
      return {.gui_type = "limiter",
              .params = {},
              .arity = 1,
              .feedthrough = false,
              .state = true,
              .state_optional = false,
              .limit = LimitKind::output};
    case Kernel::max_gate:
      return {.gui_type = "max", .params = {}, .arity = 2, .feedthrough = true};
    case Kernel::min_gate:
      return {.gui_type = "min", .params = {}, .arity = 2, .feedthrough = true};
    case Kernel::product:
      return {
          .gui_type = "mult", .params = {}, .arity = 2, .feedthrough = true};
    case Kernel::divide:
      return {.gui_type = "div", .params = {}, .arity = 2, .feedthrough = true};
    case Kernel::sqrt:
      return {.gui_type = "custom",
              .params = {"eps"},
              .arity = 1,
              .feedthrough = true};
    case Kernel::var_clamp:
      return {
          .gui_type = "limiter", .params = {}, .arity = 3, .feedthrough = true};
    case Kernel::deadband:
      return {.gui_type = "deadband",
              .params = {"lo", "hi"},
              .arity = 1,
              .feedthrough = true};
    case Kernel::table:
      return {.gui_type = "lookup",
              .params = {"x1", "y1", "x2", "y2", "x3", "y3", "x4", "y4"},
              .arity = 1,
              .feedthrough = true};
    case Kernel::select_switch:
      return {.gui_type = "switch",
              .params = {"thr"},
              .arity = 3,
              .feedthrough = true};
    case Kernel::rate_limiter:
      return {.gui_type = "rate_limiter",
              .params = {"t", "rmin", "rmax"},
              .arity = 1,
              .feedthrough = false,
              .state = true};
    case Kernel::rate_integrator:
      return {.gui_type = "integrator",
              .params = {"k", "t", "rmin", "rmax"},
              .arity = 1,
              .feedthrough = false,
              .state = true,
              .limit = LimitKind::nonwindup};
    case Kernel::pi:
      return {.gui_type = "pi",
              .params = {"kp", "ki"},
              .arity = 1,
              .feedthrough = true,
              .state = true,
              .limit = LimitKind::nonwindup};
    case Kernel::lead_lag2:
      return {.gui_type = "custom",
              .params = {"b1", "b2", "a1", "a2"},
              .arity = 1,
              .feedthrough = true,
              .state = true};
    case Kernel::rectifier_fex:
      return {
          .gui_type = "custom", .params = {}, .arity = 1, .feedthrough = true};
    case Kernel::rectifier_efd:
      return {
          .gui_type = "custom", .params = {}, .arity = 2, .feedthrough = true};
    case Kernel::saturation:
      return {.gui_type = "custom",
              .params = {"e1", "se1", "e2", "se2", "sat_a", "sat_b"},
              .arity = 1,
              .feedthrough = true};
    case Kernel::freeze_integrator:
      return {.gui_type = "integrator",
              .params = {"k", "t", "thr"},
              .arity = 2,
              .feedthrough = false,
              .state = true};
    case Kernel::pi_vl:
      return {.gui_type = "pi",
              .params = {"kp", "ki", "thr", "t_track", "exit_hyst"},
              .arity = 4,
              .feedthrough = true,
              .state = true};
    case Kernel::lag_freeze:
      return {.gui_type = "lag",
              .params = {"k", "t", "thr"},
              .arity = 2,
              .feedthrough = false,
              .state = true,
              .limit = LimitKind::nonwindup};
    case Kernel::power:
      return {.gui_type = "custom",
              .params = {"n"},
              .arity = 1,
              .feedthrough = true};
    case Kernel::timer:
      return {.gui_type = "custom",
              .params = {"thr", "t_reset"},
              .arity = 1,
              .feedthrough = false,
              .state = true};
  }
  return {};
}

/// Position of an engine parameter of kernel k (-1: unknown name).
[[nodiscard]] constexpr int kernel_param_index(Kernel k,
                                               std::string_view name) noexcept
{
  const auto info = kernel_info(k);
  for (std::size_t i = 0; i < info.params.size(); ++i) {
    if (!info.params[i].empty() && info.params[i] == name) {
      return static_cast<int>(i);
    }
  }
  return -1;
}

/// Who reads a parameter: the engine (kernel parameter), the GUI (drawn /
/// edited), or both.
enum class ParamUse : std::uint8_t
{
  both,
  engine,
  gui,
};

/// One parameter (or limit) of a block.  `text` is what the GUI shows: a
/// field name of P, a number, or "=expression" over field names.  The
/// engine value is `value(p)` when given, else the field's getter (or
/// the number).  An "=expression" the engine reads needs `value`.
template<class P>
struct ParamDecl
{
  std::string_view name {};
  std::string_view text {};
  double (*value)(const P&) = nullptr;
  ParamUse use {ParamUse::both};
};

/// A numeric field of P that block parameters may name.
template<class P>
struct FieldDecl
{
  std::string_view name;
  double (*get)(const P&);
  /// a value computed from the record (e.g. a take-over gate input from
  /// `position`), not a field of its contract: params may name it, the
  /// schema does not list it
  bool derived {false};
};

template<class P>
struct BlockDecl
{
  std::string_view id {};
  Kernel kernel {Kernel::gain};
  std::span<const ParamDecl<P>> params {};
  LimitKind limit {LimitKind::none};
  ParamDecl<P> lim_min {};
  ParamDecl<P> lim_max {};
  std::string_view state {};  ///< unknown "<device>.<state>"
  std::string_view signs {};  ///< sum: one '+' / '-' per input
  std::string_view label {};  ///< custom blocks: what the GUI writes
  /// integrator / pi / rate_integrator / freeze_integrator off the init
  /// path (e.g. behind a min gate that does not select it at t = 0):
  /// the state's initial value; empty = such a block is an init error.
  /// Read only by the forward initialisation.
  ParamDecl<P> init_state {};
  /// with init_state: the state starts at the initial output of block
  /// `init_from` plus init_state (0 when empty), e.g. a limiter
  /// integrator that starts at the governor output it competes with
  std::string_view init_from {};
};

/// An input (source) or output (sink) signal of the model.
///   sources: machine.vt (|V|), machine.dw, machine.pe, machine.pm,
///            machine.pacc (Pm − electrical power of the swing equation),
///            machine.ifd (Xad·Ifd, non-reciprocal base: 1 p.u. gives
///            rated open-circuit voltage on the air-gap line, as efd),
///            machine.vt_re / vt_im (terminal voltage, network frame),
///            machine.it_re / it_im (terminal current, machine base),
///            machine.qe (reactive output), machine.id / iq (stator
///            current, machine dq frame),
///            bus.f (bus frequency 1 + Δf [p.u.]), bus.df (Δf [p.u.]),
///            both `param` = the washout T_f, from the shared
///            BusFrequencyDae of the machine bus,
///            system.sbase (the system MVA base, a constant),
///            slot.<role>.<sig>, init, const,
///            select (the source chosen by the integer field `select`:
///            choices[k − 1] for k; "" = a value the model rejects);
///            converter (REGC_A, graphs with target "converter"):
///            converter.vt (|V|), converter.vt_re / vt_im, converter.vf
///            (filtered |V|), converter.ip / iq (current states),
///            converter.ip_out / iq_out (after LVACM / HVRCM),
///            converter.pe / qe (injected P, Q), machine base [p.u.]
///   sinks:   machine.efd, machine.pm, converter.ipcmd, converter.iqcmd,
///            slot.<role>.<sig>
/// "machine." / "converter." endpoints read the device the graph is bound
/// to (GraphDecl::target; signal_source.hpp).
struct SignalDecl
{
  std::string_view id {};
  std::string_view label {};
  std::string_view unit {};
  std::string_view endpoint {};
  bool optional {false};  ///< slot input: 0 when the slot is empty
  /// bus.f: the filter time constant (a field of P or a number);
  /// const: its value (optional, empty: 0); an optional slot input: its
  /// value while the slot is empty (optional, empty: 0), e.g. a
  /// take-over gate input that must never be selected without a limiter
  std::string_view param {};
  std::string_view select {};  ///< endpoint "select": integer field of P
  std::span<const std::string_view> choices {};  ///< select: k → choices[k−1]
  /// bus.*: a field of P holding the uid of the measured bus (empty, or
  /// a value 0: the bus of the bound device); branch.*: the bus of the
  /// measured end (empty or 0: the from end, bus_a)
  std::string_view bus {};
  /// branch.*: a field of P holding the uid of the measured line
  std::string_view branch {};
  /// slot.* input that is an `init` input (solved at initialisation)
  /// while no producer drives it; driven, it reads the producer's output
  /// (times its share) and the producer initialises to the value solved
  /// here (REEC Pref / Qext under a plant controller)
  bool init_fallback {false};
};

/// A source endpoint the engine evaluates (not "select").
[[nodiscard]] constexpr bool is_source_endpoint(std::string_view e) noexcept
{
  constexpr std::array<std::string_view, 39> k_known {
      "converter.vt",
      "converter.mbase",
      "converter.vt_re",
      "converter.vt_im",
      "converter.it_re",
      "converter.it_im",
      "converter.vf",
      "converter.ip",
      "converter.iq",
      "converter.ip_out",
      "converter.iq_out",
      "converter.pe",
      "converter.qe",
      "machine.vt",
      "machine.mbase",
      "machine.dw",
      "machine.pe",
      "machine.pm",
      "machine.pacc",
      "machine.ifd",
      "machine.vt_re",
      "machine.vt_im",
      "machine.it_re",
      "machine.it_im",
      "machine.qe",
      "machine.id",
      "machine.iq",
      "bus.f",
      "bus.df",
      "bus.v",
      "bus.vr",
      "bus.vi",
      "branch.p",
      "branch.q",
      "branch.ir",
      "branch.ii",
      "system.sbase",
      "init",
      "const",
  };
  for (const auto k : k_known) {
    if (k == e) {
      return true;
    }
  }
  return e.size() > 5 && e.substr(0, 5) == "slot.";
}

[[nodiscard]] constexpr bool is_sink_endpoint(std::string_view e) noexcept
{
  return e == "machine.efd" || e == "machine.pm" || e == "converter.ipcmd"
      || e == "converter.iqcmd" || e == "converter.block"
      || (e.size() > 5 && e.substr(0, 5) == "slot.");
}

/// The bound-device scope of an endpoint ("machine" | "converter"), or
/// empty (bus.*, slot.*, init, const, select).
[[nodiscard]] constexpr std::string_view device_scope(
    std::string_view e) noexcept
{
  for (const std::string_view s : {"machine", "converter"}) {
    if (e.size() > s.size() && e.substr(0, s.size()) == s && e[s.size()] == '.')
    {
      return s;
    }
  }
  return {};
}

/// A wire: from "<block>.out" or an input id, to "<block>.in" /
/// "<block>.in<k>" (k >= 2) or an output id.
struct EdgeDecl
{
  std::string_view from {};
  std::string_view to {};
  std::string_view state {};  ///< the unknown carried by the wire, if any
};

/// Where a producer's slot outputs go (GraphDecl::fanout): the record
/// uids of the consumers (empty: the devices of the consumer role on the
/// producer's generator) and how they share an output.
struct GraphFanOut
{
  std::vector<Uid> targets {};
  bool share_init {false};  ///< BlockDiagramDae::set_share_init
};

/// The initial point of one graph, after its steady-state
/// initialisation (GraphDecl::init_finish): block outputs and init
/// inputs by id; only a declared init input (endpoint "init") may be
/// set, never a state or a block output.
class GraphInitView
{
public:
  GraphInitView() = default;
  GraphInitView(const GraphInitView&) = delete;
  GraphInitView& operator=(const GraphInitView&) = delete;
  GraphInitView(GraphInitView&&) = delete;
  GraphInitView& operator=(GraphInitView&&) = delete;
  virtual ~GraphInitView() = default;
  /// initial output of block `id` (NaN: no such block)
  [[nodiscard]] virtual double block_output(std::string_view id) const = 0;
  /// value of the init input `id` (NaN: no such init input)
  [[nodiscard]] virtual double init_input(std::string_view id) const = 0;
  /// set the init input `id`; false: `id` is not a declared init input
  virtual bool set_init_input(std::string_view id, double value) = 0;
};

template<class P>
struct GraphDecl
{
  std::string_view model {};  ///< "sexs"
  std::string_view reference {};
  /// The device a record binds to through its `generator`: "machine"
  /// (exciters, governors, PSSs) or "converter" (REEC); its endpoints
  /// are the only device-scoped ones the graph may use.
  std::string_view target {"machine"};
  std::span<const FieldDecl<P>> fields {};
  std::span<const SignalDecl> inputs {};
  std::span<const SignalDecl> outputs {};
  std::span<const BlockDecl<P>> blocks {};
  std::span<const EdgeDecl> edges {};
  /// Producers of init_fallback slots (plant controllers): the
  /// consumers named by the record; nullptr: same generator.
  GraphFanOut (*fanout)(const P&) = nullptr;
  /// Optional last step of the initialisation, after the backward /
  /// forward (or Newton) steady state: checks the record against it and
  /// may move a declared init input (REPC_A: a nonzero Vref within the
  /// deadband of the solved one).  Prefer the backward initialisation;
  /// use this only for a rule the steady state cannot express.  The
  /// device's residual is checked afterwards: a hook that leaves the
  /// graph off its steady state is an init error.
  std::expected<void, std::string> (*init_finish)(const P&,
                                                  GraphInitView&) = nullptr;
};

// ---- compile-time checks -------------------------------------------------

namespace graph_detail
{

constexpr bool is_ident_char(char c) noexcept
{
  return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z')
      || (c >= '0' && c <= '9') || c == '_';
}

constexpr bool is_digit(char c) noexcept
{
  return c >= '0' && c <= '9';
}

/// A plain decimal number ("1", "-0.5", "1e-3"): an optional sign, a
/// mantissa with at least one digit and at most one '.', and an
/// optional exponent ('e' / 'E', an optional sign, at least one
/// digit).  A field name like "e1" is not a number: the mantissa has
/// no digit (an 'e' only starts the exponent after the mantissa).
constexpr bool is_number(std::string_view s) noexcept
{
  if (s.empty()) {
    return false;
  }
  std::size_t i = (s[0] == '-' || s[0] == '+') ? 1 : 0;
  bool digit = false;
  bool dot = false;
  for (; i < s.size(); ++i) {
    const char c = s[i];
    if (is_digit(c)) {
      digit = true;
      continue;
    }
    if (c == '.' && !dot) {
      dot = true;
      continue;
    }
    if ((c == 'e' || c == 'E') && digit) {
      // the exponent: an optional sign, then at least one digit
      ++i;
      if (i < s.size() && (s[i] == '-' || s[i] == '+')) {
        ++i;
      }
      bool exp_digit = false;
      for (; i < s.size(); ++i) {
        if (!is_digit(s[i])) {
          return false;
        }
        exp_digit = true;
      }
      return exp_digit;
    }
    return false;
  }
  return digit;
}

template<class P>
constexpr bool is_field(const GraphDecl<P>& g, std::string_view n) noexcept
{
  // the length first: a cheap miss keeps the compile-time check of the
  // large graphs (REEC_D, 83 fields) inside clang's constexpr step limit
  for (const auto& f : g.fields) {
    if (f.name.size() == n.size() && f.name == n) {
      return true;
    }
  }
  return false;
}

/// The functions and constants an "=expression" may use besides the
/// fields (param_expr.hpp: the text is what --dump-models exports and
/// the models.json loader evaluates; the compiled engine takes the
/// parameter's `value`, the parity test checks that both agree).
constexpr bool is_expr_builtin(std::string_view n) noexcept
{
  constexpr std::array<std::string_view, 8> k_builtins {
      "if",
      "cos",
      "sin",
      "sqrt",
      "min",
      "max",
      "inf",
      "pi",
  };
  for (const auto b : k_builtins) {
    if (b == n) {
      return true;
    }
  }
  return false;
}

/// Every identifier of an "=expression" names a field or a builtin
/// (`is_expr_builtin`); operators + - * / > <, parentheses, commas.
template<class P>
constexpr bool expr_ok(const GraphDecl<P>& g, std::string_view e) noexcept
{
  std::size_t i = 0;
  while (i < e.size()) {
    const char c = e[i];
    if (is_digit(c) || c == '.') {  // a number (with exponent)
      while (i < e.size()
             && (is_digit(e[i]) || e[i] == '.' || e[i] == 'e' || e[i] == 'E'))
      {
        ++i;
      }
      continue;
    }
    if (is_ident_char(c)) {
      const std::size_t b = i;
      while (i < e.size() && is_ident_char(e[i])) {
        ++i;
      }
      const auto id = e.substr(b, i - b);
      if (!is_field(g, id) && !is_expr_builtin(id)) {
        return false;
      }
      continue;
    }
    if (c != '+' && c != '-' && c != '*' && c != '/' && c != '(' && c != ')'
        && c != ' ' && c != ',' && c != '<' && c != '>')
    {
      return false;
    }
    ++i;
  }
  return true;
}

template<class P>
constexpr bool param_text_ok(const GraphDecl<P>& g,
                             const ParamDecl<P>& p) noexcept
{
  if (p.text.empty()) {
    return false;
  }
  if (p.text.front() == '=') {
    return expr_ok(g, p.text.substr(1))
        && (p.use == ParamUse::gui || p.value != nullptr);
  }
  return is_field(g, p.text) || is_number(p.text);
}

/// Input port index of "<block>.in" (0), "<block>.in<k>" (k − 1), else -1.
constexpr int port_index(std::string_view port) noexcept
{
  if (port == "in") {
    return 0;
  }
  if (port.size() < 3 || port.substr(0, 2) != "in") {
    return -1;
  }
  int k = 0;
  for (const char c : port.substr(2)) {
    if (!is_digit(c)) {
      return -1;
    }
    k = (k * 10) + (c - '0');
  }
  return k >= 2 ? k - 1 : -1;
}

template<class P>
constexpr int block_index(const GraphDecl<P>& g, std::string_view id) noexcept
{
  for (std::size_t b = 0; b < g.blocks.size(); ++b) {
    if (g.blocks[b].id == id) {
      return static_cast<int>(b);
    }
  }
  return -1;
}

constexpr int signal_index(std::span<const SignalDecl> s,
                           std::string_view id) noexcept
{
  for (std::size_t i = 0; i < s.size(); ++i) {
    if (s[i].id == id) {
      return static_cast<int>(i);
    }
  }
  return -1;
}

template<class P>
constexpr int arity(const BlockDecl<P>& b) noexcept
{
  const auto a = kernel_info(b.kernel).arity;
  return a > 0 ? a : static_cast<int>(b.signs.size());
}

/// The block's output is an unknown (state with no feedthrough, or an
/// algebraic state).
template<class P>
constexpr bool output_is_unknown(const BlockDecl<P>& b) noexcept
{
  const auto info = kernel_info(b.kernel);
  return !info.feedthrough || (b.kernel == Kernel::sum && !b.state.empty());
}

/// "<block>.<port>" split at the last '.'.
struct Port
{
  std::string_view block;
  std::string_view port;
};

constexpr Port split_port(std::string_view s) noexcept
{
  const auto dot = s.rfind('.');
  if (dot == std::string_view::npos) {
    return {.block = {}, .port = s};
  }
  return {.block = s.substr(0, dot), .port = s.substr(dot + 1)};
}

}  // namespace graph_detail

/// Visit every problem of a declaration: `report(what, where)`.
template<class P, class F>
constexpr void visit_graph_problems(const GraphDecl<P>& g, F&& report)
{
  using namespace graph_detail;
  constexpr std::size_t k_max_blocks = k_graph_max_blocks;
  constexpr std::size_t k_max_ports = 8;
  if (g.blocks.size() > k_max_blocks) {
    report("too many blocks (96 max)", g.model);
    return;
  }
  // ids
  for (std::size_t b = 0; b < g.blocks.size(); ++b) {
    const auto& bd = g.blocks[b];
    if (bd.id.empty() || bd.id.find('.') != std::string_view::npos) {
      report("block id empty or with '.'", bd.id);
    }
    for (std::size_t c = 0; c < b; ++c) {
      if (g.blocks[c].id == bd.id) {
        report("duplicate block id", bd.id);
      }
    }
    if (signal_index(g.inputs, bd.id) >= 0
        || signal_index(g.outputs, bd.id) >= 0)
    {
      report("block id equals a signal id", bd.id);
    }
    const auto info = kernel_info(bd.kernel);
    if (static_cast<std::size_t>(arity(bd)) > k_max_ports || arity(bd) < 1) {
      report("bad arity (sum needs signs)", bd.id);
    }
    for (const char s : bd.signs) {
      if (s != '+' && s != '-') {
        report("sum signs must be '+' or '-'", bd.id);
      }
    }
    if (bd.kernel != Kernel::sum && !bd.signs.empty()) {
      report("signs on a block that is not a sum", bd.id);
    }
    if (info.state && !info.state_optional && bd.state.empty()) {
      report("block needs a state name", bd.id);
    }
    if (!info.state && !bd.state.empty()) {
      report("block cannot carry a state", bd.id);
    }
    for (std::size_t c = 0; c < b; ++c) {
      if (!bd.state.empty() && g.blocks[c].state == bd.state) {
        report("duplicate state name", bd.state);
      }
    }
    if (bd.limit != LimitKind::none && bd.limit != info.limit) {
      report("limit kind not supported by this kernel", bd.id);
    }
    if (info.limit == LimitKind::output && bd.limit != LimitKind::output) {
      report("limiter needs output limits", bd.id);
    }
    if (bd.limit != LimitKind::none
        && (!param_text_ok(g, bd.lim_min) || !param_text_ok(g, bd.lim_max)))
    {
      report("limit min/max must be a field, a number or =expr with value",
             bd.id);
    }
    if (!bd.init_from.empty()
        && std::ranges::none_of(
            g.blocks, [&](const auto& o) { return o.id == bd.init_from; }))
    {
      report("init_from names no block", bd.id);
    }
    if (!bd.init_state.text.empty() || !bd.init_from.empty()) {
      if (!bd.init_state.text.empty() && !param_text_ok(g, bd.init_state)) {
        report("init_state must be a field, a number or =expr with value",
               bd.id);
      }
      if (bd.kernel != Kernel::integrator && bd.kernel != Kernel::pi
          && bd.kernel != Kernel::pi_vl && bd.kernel != Kernel::rate_integrator
          && bd.kernel != Kernel::freeze_integrator)
      {
        report(
            "init_state only on integrator / pi / pi_vl / rate_integrator / "
            "freeze_integrator",
            bd.id);
      }
    }
    for (const auto& p : bd.params) {
      if (p.use != ParamUse::gui && kernel_param_index(bd.kernel, p.name) < 0) {
        report("unknown kernel parameter", p.name);
      }
      if (!param_text_ok(g, p)) {
        report("parameter text must be a field, a number or =expr with value",
               p.name);
      }
    }
  }
  for (std::size_t i = 0; i < g.inputs.size(); ++i) {
    const auto& in = g.inputs[i];
    if (signal_index(g.inputs, in.id) != static_cast<int>(i)
        || signal_index(g.outputs, in.id) >= 0)
    {
      report("duplicate signal id", in.id);
    }
    const auto param_ok = [&g](std::string_view t)
    { return is_field(g, t) || is_number(t); };
    bool uses_f = in.endpoint == "bus.f" || in.endpoint == "bus.df";
    if (in.endpoint == "select") {
      if (!is_field(g, in.select)) {
        report("select needs an integer field of the model", in.id);
      }
      bool any = false;
      for (const auto c : in.choices) {
        if (c == "select" || (!c.empty() && !is_source_endpoint(c))) {
          report("select choice is not a source endpoint", in.id);
        } else if (const auto sc = device_scope(c);
                   !sc.empty() && sc != g.target)
        {
          report("select choice of another device than the graph target",
                 in.id);
        }
        any = any || !c.empty();
        uses_f = uses_f || c == "bus.f" || c == "bus.df";
      }
      if (!any) {
        report("select without choices", in.id);
      }
    } else if (!is_source_endpoint(in.endpoint)) {
      report("unknown source endpoint", in.id);
    } else if (const auto sc = device_scope(in.endpoint);
               !sc.empty() && sc != g.target)
    {
      report("source endpoint of another device than the graph target", in.id);
    } else if (!in.select.empty() || !in.choices.empty()) {
      report("select / choices on an input that is not a select", in.id);
    }
    bool branch_ep = in.endpoint.starts_with("branch.");
    for (const auto c : in.choices) {
      branch_ep = branch_ep || c.starts_with("branch.");
    }
    if (branch_ep != !in.branch.empty()) {
      report("branch.* needs a branch field (and only branch.* has one)",
             in.id);
    } else if (branch_ep && !is_field(g, in.branch)) {
      report("branch needs a field of the model (the line uid)", in.id);
    }
    if (!in.bus.empty()) {
      bool bus_ep = in.endpoint.starts_with("bus.") || branch_ep;
      for (const auto c : in.choices) {
        bus_ep = bus_ep || c.starts_with("bus.");
      }
      if (!is_field(g, in.bus)) {
        report("bus needs a field of the model (the bus uid)", in.id);
      } else if (!bus_ep) {
        report("bus on an input that does not read a bus.* endpoint", in.id);
      }
    }
    if (in.init_fallback && !in.endpoint.starts_with("slot.")) {
      report("init_fallback on an input that is not a slot", in.id);
    }
    const bool is_const = in.endpoint == "const"
        || (in.optional && in.endpoint.starts_with("slot."));
    if ((!is_const && uses_f != !in.param.empty())
        || (!in.param.empty() && !param_ok(in.param)))
    {
      report(
          "bus.f / bus.df need param = the filter time constant (field "
          "or number); const and an optional slot take an optional "
          "param = its value (the slot's while it is empty)",
          in.id);
    }
  }
  for (std::size_t i = 0; i < g.outputs.size(); ++i) {
    if (signal_index(g.outputs, g.outputs[i].id) != static_cast<int>(i)) {
      report("duplicate signal id", g.outputs[i].id);
    }
    if (!is_sink_endpoint(g.outputs[i].endpoint)) {
      report("unknown sink endpoint", g.outputs[i].id);
    } else if (const auto sc = device_scope(g.outputs[i].endpoint);
               !sc.empty() && sc != g.target)
    {
      report("sink endpoint of another device than the graph target",
             g.outputs[i].id);
    }
  }
  // edges: every endpoint resolves; every port / output wired once
  std::array<std::array<int, k_max_ports>, k_max_blocks> wired {};
  std::array<int, k_max_blocks> out_wired {};
  std::array<bool, k_max_blocks * k_max_blocks> feeds {};  // b -> c
  std::array<int, 16> input_used {};
  std::array<int, 16> output_wired {};
  for (const auto& e : g.edges) {
    int from_block = -1;
    if (const int s = signal_index(g.inputs, e.from); s >= 0) {
      if (static_cast<std::size_t>(s) < input_used.size()) {
        ++input_used[static_cast<std::size_t>(s)];
      }
    } else {
      const auto p = split_port(e.from);
      from_block = block_index(g, p.block);
      if (from_block < 0 || p.port != "out") {
        report("edge source is neither an input nor <block>.out", e.from);
        continue;
      }
      ++out_wired[static_cast<std::size_t>(from_block)];
    }
    if (const int o = signal_index(g.outputs, e.to); o >= 0) {
      if (from_block < 0) {
        report("an input wired straight to an output", e.to);
      } else if (!device_scope(g.outputs[static_cast<std::size_t>(o)].endpoint)
                      .empty()
                 && !output_is_unknown(
                     g.blocks[static_cast<std::size_t>(from_block)]))
      {
        report(
            "a device-bound output must come from a block whose output "
            "is an unknown (a state, or a sum with a state)",
            e.to);
      }
      if (static_cast<std::size_t>(o) < output_wired.size()) {
        ++output_wired[static_cast<std::size_t>(o)];
      }
      continue;
    }
    const auto p = split_port(e.to);
    const int to_block = block_index(g, p.block);
    const int k = port_index(p.port);
    if (to_block < 0 || k < 0
        || k >= arity(g.blocks[static_cast<std::size_t>(to_block)]))
    {
      report("edge target is neither an output nor <block>.in<k>", e.to);
      continue;
    }
    ++wired[static_cast<std::size_t>(to_block)][static_cast<std::size_t>(k)];
    if (from_block >= 0) {
      feeds[(static_cast<std::size_t>(from_block) * k_max_blocks)
            + static_cast<std::size_t>(to_block)] = true;
    }
  }
  for (std::size_t b = 0; b < g.blocks.size(); ++b) {
    for (int k = 0; k < arity(g.blocks[b]); ++k) {
      if (wired[b][static_cast<std::size_t>(k)] != 1) {
        report("input port not wired exactly once", g.blocks[b].id);
      }
    }
    // a block read only as the initial value of a state (init_from) is
    // used too
    if (out_wired[b] == 0
        && std::ranges::none_of(g.blocks,
                                [&](const auto& o)
                                { return o.init_from == g.blocks[b].id; }))
    {
      report("block output not used", g.blocks[b].id);
    }
  }
  for (std::size_t i = 0; i < g.inputs.size() && i < input_used.size(); ++i) {
    if (input_used[i] == 0) {
      report("input signal not used", g.inputs[i].id);
    }
  }
  for (std::size_t i = 0; i < g.outputs.size() && i < output_wired.size(); ++i)
  {
    if (output_wired[i] != 1) {
      report("output signal not wired exactly once", g.outputs[i].id);
    }
  }
  // algebraic loops: a cycle through feedthrough blocks only (a block
  // whose output is an unknown breaks it)
  const std::size_t n = g.blocks.size();
  std::array<int, k_max_blocks> color {};  // 0 new, 1 on stack, 2 done
  std::array<std::size_t, k_max_blocks> stack {};
  std::array<std::size_t, k_max_blocks> next {};
  for (std::size_t s = 0; s < n; ++s) {
    if (color[s] != 0 || output_is_unknown(g.blocks[s])) {
      continue;
    }
    std::size_t top = 0;
    stack[0] = s;
    next[0] = 0;
    color[s] = 1;
    while (true) {
      const std::size_t b = stack[top];
      std::size_t& c = next[top];
      bool pushed = false;
      for (; c < n; ++c) {
        if (!feeds[(b * k_max_blocks) + c] || output_is_unknown(g.blocks[c])) {
          continue;
        }
        if (color[c] == 1) {
          report("algebraic loop (no state on the cycle)", g.blocks[c].id);
          continue;
        }
        if (color[c] == 0) {
          color[c] = 1;
          ++top;
          stack[top] = c;
          next[top] = 0;
          ++c;
          pushed = true;
          break;
        }
      }
      if (pushed) {
        continue;
      }
      color[b] = 2;
      if (top == 0) {
        break;
      }
      --top;
    }
  }
}

/// No problem at all (for `static_assert`).
template<class P>
[[nodiscard]] constexpr bool graph_ok(const GraphDecl<P>& g)
{
  int n = 0;
  visit_graph_problems(g, [&n](std::string_view, std::string_view) { ++n; });
  return n == 0;
}

}  // namespace gtopt::stab
