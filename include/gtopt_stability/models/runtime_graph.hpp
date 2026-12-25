// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      runtime_graph.hpp
 * @brief     Runtime (non-template) form of a declared block graph: the
 *            models.json loader's target type
 * @date      2026-12-11
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * `GraphDecl<P>` is a compile-time table: its `ParamDecl<P>` carries
 * `double(*)(const P&)`, so a model loaded at runtime cannot be one.
 * `RuntimeGraph` is the same declaration with names in place of the
 * compiled getters: a block parameter is either a CON name resolved
 * per record through `ParamResolver` (param_resolver.hpp) or a literal
 * number.  `compile_runtime_graph` (model_loader.hpp) binds it to one
 * record into the same `CompiledGraph` the compiled tables produce.
 *
 * Checked by `visit_runtime_graph_problems` (runtime_graph_check.hpp),
 * the runtime mirror of `visit_graph_problems` (block_graph.hpp); the
 * two must stay in sync (the compile-time one keeps serving the shipped
 * tables' static_asserts).
 */

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <gtopt_stability/models/block_graph.hpp>

namespace gtopt::stab
{

/// Signal count the runtime validator checks exactly (its wired/usage
/// bookkeeping is fixed-size, as in `visit_graph_problems`).
inline constexpr std::size_t k_model_max_signals = 32;

/// One parameter (or limit) of a runtime block: the name of a CON of the
/// record (resolved per record through ParamResolver) or a literal.
struct RuntimeParam
{
  enum class Kind : std::uint8_t
  {
    con,  ///< a CON of the record, by name
    literal,  ///< a number
    expr,  ///< "=<expr>" over the record's CONs (param_expr.hpp)
  };
  Kind kind {Kind::literal};
  /// kind == con: the CON name; kind == expr: the expression without its
  /// leading '='
  std::string con {};
  double value {0.0};  ///< kind == literal
};

/// Runtime mirror of `SignalDecl` (same fields, names instead of field
/// references; see block_graph.hpp for the endpoint vocabulary).
struct RuntimeSignal
{
  std::string id {};
  std::string label {};
  std::string unit {};
  std::string endpoint {};  ///< machine.* / converter.* / bus.* / slot.* /
                            ///< init / const / select / branch.*
  bool optional {false};  ///< slot input: 0 when the slot is empty
  RuntimeParam param {};  ///< bus.f / bus.df: the filter T; const: its value
  bool has_param {false};
  std::string select {};  ///< endpoint "select": integer CON of the record
  std::vector<std::string> choices {};  ///< select: k → choices[k−1]
  std::string bus {};  ///< bus.*: CON holding the measured bus uid
  std::string branch {};  ///< branch.*: CON holding the measured line uid
  bool init_fallback {false};
};

/// Runtime mirror of `BlockDecl`.
struct RuntimeBlock
{
  std::string id {};
  Kernel kernel {Kernel::gain};
  /// kernel parameter name → binding (a CON name or a literal).
  std::vector<std::pair<std::string, RuntimeParam>> params {};
  LimitKind limit {LimitKind::none};
  std::optional<RuntimeParam> lim_min {};
  std::optional<RuntimeParam> lim_max {};
  /// the raw texts of lim_min / lim_max (a CON name, "=<expr>", or the
  /// shortest round-trip of a literal): what the table path writes into
  /// CompiledBlock::vmin_text / vmax_text, so an init error names the
  /// limit the same way from a loaded model
  std::string lim_min_text {};
  std::string lim_max_text {};
  std::string state {};  ///< unknown "<device>.<state>"
  std::string signs {};  ///< sum: one '+' / '-' per input
  std::string label {};  ///< custom blocks: what the GUI writes
  std::optional<RuntimeParam> init_state {};
  std::string init_from {};  ///< block whose initial output seeds the state
};

/// Runtime mirror of `EdgeDecl`.
struct RuntimeEdge
{
  std::string from {};  ///< an input id or "<block>.out"
  std::string to {};  ///< an output id or "<block>.in<k>"
  std::string state {};  ///< the unknown carried by the wire, if any
};

/// One waypoint of an edge polyline (the graphic layer).
struct LayoutPoint
{
  double x {};
  double y {};
};

/// Per-block graphic layer, the resolved form of a models.json
/// "layout".blocks entry: every member optional — absent ones are
/// auto-placed / defaulted by the exporter, or inherited from the base
/// model's entry of the same block id.
struct BlockLayout
{
  std::string id {};  ///< a block of the (resolved) model
  std::optional<double> x {};
  std::optional<double> y {};
  std::optional<double> w {};
  std::optional<double> h {};
  std::optional<std::string> icon {};  ///< canonical registry key (free here)
  std::optional<std::string> label {};  ///< default: the block id
  std::optional<std::string> color {};  ///< #rrggbb or a named palette color
  std::optional<int> rot {};  ///< 0 | 90 | 180 | 270
};

/// Per-edge graphic layer, the resolved form of a models.json
/// "layout".edges entry (matched to an edge by its (from, to) pair).
struct EdgeLayout
{
  std::string from {};
  std::string to {};
  std::vector<LayoutPoint> points {};  ///< polyline waypoints (cap: 1024)
  std::optional<std::string> label {};
};

/// The graphic layer of one model.  Purely declarative: the engine never
/// reads it — the compiled graph is bit-identical with and without it.
/// A derived model's layout is its base's, with the declared entries
/// merged over it per block id / per edge (field by field).
struct ModelLayout
{
  std::optional<double> canvas_w {};
  std::optional<double> canvas_h {};
  std::optional<double> canvas_grid {};  ///< snap pitch of the auto placement
  std::vector<BlockLayout> blocks {};
  std::vector<EdgeLayout> edges {};
};

/// A model declaration built at runtime from models.json (design:
/// docs/design/modelos-como-datos.md).  Strings are owned here; the
/// compiled graph's string_views point into them, so a RuntimeGraph must
/// outlive every CompiledGraph built from it.
///
/// Instance composition is resolved AT LOAD: the stored declaration is
/// always the FLAT graph (an instance's blocks become "<instance>$<id>"
/// blocks of this model, its port stubs are absorbed into this model's
/// edges).  What the flat form loses is kept aside for the graphic layer
/// only: `instances` (the collapsed box ids a layout block entry may
/// name) and `layout_edge_keys` (the declared (from, to) spellings a
/// layout edge entry may name, e.g. "avr1.vt" after the wire became
/// "avr1$sum.in").  The engine never reads either.
struct RuntimeGraph
{
  std::string model {};  ///< "sexs"
  std::string reference {};  ///< what the model was validated against
  std::string target {"machine"};  ///< machine | converter
  std::vector<RuntimeSignal> inputs {};
  std::vector<RuntimeSignal> outputs {};
  std::vector<RuntimeBlock> blocks {};
  std::vector<RuntimeEdge> edges {};
  /// This model's own instance ids, in declaration order (graphic layer
  /// only: a layout block entry may name one; empty when the model
  /// declares no instance — the flat `blocks` carry the content).
  std::vector<std::string> instances {};
  /// The (from, to) spellings a layout edge entry may name: the declared
  /// edges before instance flattening.  Equals `edges` member-wise for a
  /// model without instances.
  std::vector<std::pair<std::string, std::string>> layout_edge_keys {};
  /// The graphic layer (models.json "layout"), base-merged and validated
  /// at load; empty when the model (and its base chain) declares none.
  ModelLayout layout {};
  /// Optional native hooks, by name (design §3: a closed registry of C++
  /// functions; a model asking for an unknown one is a load error).
  /// None are supported yet: any value here is rejected at load.
  std::string fanout {};  ///< GraphDecl::fanout hook name (empty: none)
  std::string init_finish {};  ///< GraphDecl::init_finish hook name
};

/// The models.json spelling of each `Kernel` (one row per enumerator).
/// The single source for `kernel_from_name` / `kernel_json_name`; the
/// static_assert on the row count fires on drift.
inline constexpr std::pair<std::string_view, Kernel> k_kernel_spellings[] {
    {"sum", Kernel::sum},
    {"gain", Kernel::gain},
    {"gain_inv", Kernel::gain_inv},
    {"lag", Kernel::lag},
    {"lead_lag", Kernel::lead_lag},
    {"lead_lag_inc", Kernel::lead_lag_inc},
    {"washout", Kernel::washout},
    {"washout_ff", Kernel::washout_ff},
    {"exciter_field", Kernel::exciter_field},
    {"limiter", Kernel::limiter},
    {"integrator", Kernel::integrator},
    {"max_gate", Kernel::max_gate},
    {"min_gate", Kernel::min_gate},
    {"product", Kernel::product},
    {"divide", Kernel::divide},
    {"sqrt", Kernel::sqrt},
    {"var_clamp", Kernel::var_clamp},
    {"deadband", Kernel::deadband},
    {"table", Kernel::table},
    {"select_switch", Kernel::select_switch},
    {"rate_limiter", Kernel::rate_limiter},
    {"rate_integrator", Kernel::rate_integrator},
    {"pi", Kernel::pi},
    {"lead_lag2", Kernel::lead_lag2},
    {"freeze_integrator", Kernel::freeze_integrator},
    {"rectifier_fex", Kernel::rectifier_fex},
    {"saturation", Kernel::saturation},
    {"rectifier_efd", Kernel::rectifier_efd},
    {"exciter_field_vl", Kernel::exciter_field_vl},
    {"pi_vl", Kernel::pi_vl},
    {"lag_freeze", Kernel::lag_freeze},
    {"power", Kernel::power},
    {"timer", Kernel::timer},
};

/// The models.json kernel vocabulary: the spelling of `Kernel` a model
/// file names.  Keep in sync with `enum class Kernel` (one row per
/// enumerator; the static_assert on the row count fires on drift).
[[nodiscard]] constexpr std::optional<Kernel> kernel_from_name(
    std::string_view name) noexcept
{
  static_assert(std::size(k_kernel_spellings) == 33);
  for (const auto& [n, k] : k_kernel_spellings) {
    if (n == name) {
      return k;
    }
  }
  return std::nullopt;
}

/// The inverse of `kernel_from_name`: the models.json spelling of a
/// `Kernel` (for error messages; every enumerator has one).
[[nodiscard]] constexpr std::string_view kernel_json_name(Kernel k) noexcept
{
  for (const auto& [n, kk] : k_kernel_spellings) {
    if (kk == k) {
      return n;
    }
  }
  return {};
}

}  // namespace gtopt::stab
