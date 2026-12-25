// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      controller_graphs.cpp
 * @brief     Block-graph declarations of SEXS, IEEET1, TGOV1, STAB1 and
 *            the model registry
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * Each declaration is the single source of its model: the DAE device
 * (BlockDiagramDae), the GUI block diagram (schema registry) and the
 * checks below.  Block order fixes the order of the unknowns.
 */

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <format>
#include <limits>
#include <map>
#include <memory>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <gtopt_stability/json/json_models.hpp>
#include <gtopt_stability/models/block_diagram_dae.hpp>
#include <gtopt_stability/models/governor_dae.hpp>
#include <gtopt_stability/models/inverter_dae.hpp>
#include <gtopt_stability/models/model_loader.hpp>
#include <gtopt_stability/models/model_library.hpp>
#include <gtopt_stability/models/model_registry.hpp>
#include <gtopt_stability/models/param_resolver.hpp>
#include <gtopt_stability/models/runtime_graph_check.hpp>

namespace gtopt::stab
{

namespace
{

constexpr double cg_nan = std::numeric_limits<double>::quiet_NaN();

double cg_opt(const OptReal& v) noexcept
{
  return v.value_or(cg_nan);
}

// ---- generic plumbing
// ----------------------------------------------------------

/// GUI view of a declaration (gui/docs/block-graph-schema.md).
template<class P>
SchemaBlockGraph describe_graph(const GraphDecl<P>& g)
{
  SchemaBlockGraph s {.version = 1, .reference = Name {g.reference}};
  const auto signal = [](const SignalDecl& d, bool input)
  {
    SchemaSignal x {.id = Name {d.id}};
    if (!d.label.empty()) {
      x.label = Name {d.label};
    }
    if (!d.unit.empty()) {
      x.unit = Name {d.unit};
    }
    (input ? x.source : x.sink) = Name {d.endpoint};
    if (d.optional) {
      x.optional = true;
    }
    if (d.init_fallback) {
      x.init_fallback = true;
    }
    if (!d.param.empty()) {
      x.param = Name {d.param};
    }
    if (!d.bus.empty()) {
      x.bus = Name {d.bus};
    }
    if (!d.branch.empty()) {
      x.branch = Name {d.branch};
    }
    if (!d.select.empty()) {
      x.select = Name {d.select};
      std::map<Name, Name> ch;
      for (std::size_t k = 0; k < d.choices.size(); ++k) {
        if (!d.choices[k].empty()) {
          ch.emplace(std::to_string(k + 1), Name {d.choices[k]});
        }
      }
      x.choices = std::move(ch);
    }
    return x;
  };
  for (const auto& d : g.inputs) {
    s.inputs.push_back(signal(d, true));
  }
  for (const auto& d : g.outputs) {
    s.outputs.push_back(signal(d, false));
  }
  for (const auto& b : g.blocks) {
    SchemaBlock x {
        .id = Name {b.id},
        .type = Name {kernel_info(b.kernel).gui_type},
    };
    if (!b.label.empty()) {
      x.label = Name {b.label};
    }
    if (b.kernel == Kernel::sum) {
      x.signs = Name {b.signs};
      Array<Name> ins(b.signs.size());
      for (const auto& e : g.edges) {
        const auto p = graph_detail::split_port(e.to);
        if (p.block == b.id) {
          const int k = graph_detail::port_index(p.port);
          ins[static_cast<std::size_t>(k)] = Name {e.from};
        }
      }
      x.inputs = std::move(ins);
    }
    for (const auto& p : b.params) {
      if (p.use != ParamUse::engine) {
        x.params.emplace(Name {p.name}, Name {p.text});
      }
    }
    if (b.limit != LimitKind::none) {
      x.limits = SchemaBlockLimits {
          .min = Name {b.lim_min.text},
          .max = Name {b.lim_max.text},
          .kind = Name {to_string(b.limit)},
      };
    }
    if (!b.state.empty()) {
      x.state = Name {b.state};
    }
    s.blocks.push_back(std::move(x));
  }
  for (const auto& e : g.edges) {
    SchemaEdge x {.from = Name {e.from}, .to = Name {e.to}};
    if (!e.state.empty()) {
      x.state = Name {e.state};
    }
    s.edges.push_back(std::move(x));
  }
  return s;
}

template<class P>
std::vector<std::string> problems_of(const GraphDecl<P>& g)
{
  std::vector<std::string> out;
  visit_graph_problems(
      g,
      [&out, &g](std::string_view what, std::string_view where)
      { out.push_back(std::format("{}: {}: '{}'", g.model, what, where)); });
  return out;
}

template<class P>
std::vector<std::string_view> fields_of(const GraphDecl<P>& g,
                                        bool with_derived = false)
{
  std::vector<std::string_view> out;
  out.reserve(g.fields.size());
  for (const auto& f : g.fields) {
    if (with_derived || !f.derived) {
      out.push_back(f.name);
    }
  }
  return out;
}

/// A parameter / limit / init text of a compiled table as a models.json
/// value: a number (also "=<number>") is a literal, a field name a CON,
/// any other "=<expr>" stays an expression (param_expr.hpp).
ModelParamValue cg_json_value(std::string_view text)
{
  const auto body = text.starts_with('=') ? text.substr(1) : text;
  if (graph_detail::is_number(body)) {
    return graph_detail::parse_number(body);
  }
  return std::string {text};
}

JsonModelSignal cg_json_signal(const SignalDecl& d)
{
  JsonModelSignal s {.id = std::string {d.id},
                     .endpoint = std::string {d.endpoint}};
  if (!d.label.empty()) {
    s.label = std::string {d.label};
  }
  if (!d.unit.empty()) {
    s.unit = std::string {d.unit};
  }
  if (d.optional) {
    s.optional = true;
  }
  if (!d.param.empty()) {
    s.param = cg_json_value(d.param);
  }
  if (!d.select.empty()) {
    s.select = std::string {d.select};
  }
  for (const auto c : d.choices) {
    s.choices.emplace_back(c);
  }
  if (!d.bus.empty()) {
    s.bus = std::string {d.bus};
  }
  if (!d.branch.empty()) {
    s.branch = std::string {d.branch};
  }
  if (d.init_fallback) {
    s.init_fallback = true;
  }
  return s;
}

/// The models.json form of a compiled declaration (gtopt-stab-models/1,
/// docs/models-json.md): the same signals, blocks and edges, every
/// parameter the engine reads as a CON, a number or an "=<expr>"; the
/// GUI-only parameters (ParamUse::gui) are not part of the model.
template<class P>
void export_graph(const GraphDecl<P>& g, JsonModelDef& out)
{
  out = JsonModelDef {.model = std::string {g.model},
                      .reference = std::string {g.reference}};
  if (g.target != "machine") {
    out.target = std::string {g.target};
  }
  for (const auto& d : g.inputs) {
    out.inputs.push_back(cg_json_signal(d));
  }
  for (const auto& d : g.outputs) {
    out.outputs.push_back(cg_json_signal(d));
  }
  for (const auto& bd : g.blocks) {
    JsonModelBlock b {.id = std::string {bd.id},
                      .kernel = std::string {kernel_json_name(bd.kernel)}};
    for (const auto& pd : bd.params) {
      if (pd.use != ParamUse::gui) {
        b.params.emplace_back(std::string {pd.name}, cg_json_value(pd.text));
      }
    }
    if (bd.limit != LimitKind::none) {
      b.limit = std::string {to_string(bd.limit)};
      b.lim_min = cg_json_value(bd.lim_min.text);
      b.lim_max = cg_json_value(bd.lim_max.text);
    }
    if (!bd.state.empty()) {
      b.state = std::string {bd.state};
    }
    if (!bd.signs.empty()) {
      b.signs = std::string {bd.signs};
    }
    if (!bd.label.empty()) {
      b.label = std::string {bd.label};
    }
    if (!bd.init_state.text.empty()) {
      b.init_state = cg_json_value(bd.init_state.text);
    }
    if (!bd.init_from.empty()) {
      b.init_from = std::string {bd.init_from};
    }
    out.blocks.push_back(std::move(b));
  }
  for (const auto& e : g.edges) {
    JsonModelEdge x {.from = std::string {e.from}, .to = std::string {e.to}};
    if (!e.state.empty()) {
      x.state = std::string {e.state};
    }
    out.edges.push_back(std::move(x));
  }
  if (g.fanout != nullptr) {
    out.fanout = std::string {g.model};
  }
  if (g.init_finish != nullptr) {
    out.init_finish = std::string {g.model};
  }
}

/// ModelKind::json_parity: every record compiled from the table and
/// from the loaded models.json form, compared bit by bit.
template<class P>
GraphParity graph_json_parity(const GraphDecl<P>& g,
                              const std::vector<P>& records,
                              ModelLoader& loader)
{
  GraphParity r;
  for (const auto& p : records) {
    ++r.records;
    const auto who = std::format("{} '{}'", g.model, p.name);
    std::optional<CompiledGraph> table;
    std::string table_error;
    try {
      table = compile_graph(g, p);
    } catch (const std::invalid_argument& e) {
      table_error = e.what();
    }
    const auto json =
        loader.compile(g.model, FieldTableResolver<P> {g.fields, p});
    if (!table || !json) {
      // both must fail, or neither
      if (static_cast<bool>(table) != json.has_value()) {
        r.diffs.push_back(
            std::format("{}: compiles {} (table: {}; json: {})",
                        who,
                        table ? "from the table only" : "from the json only",
                        table ? "ok" : table_error,
                        json ? "ok" : json.error()));
      }
      continue;
    }
    for (auto& d : compiled_graph_diff(*table, *json)) {
      r.diffs.push_back(std::format("{}: {}", who, d));
    }
  }
  return r;
}

/// One BlockDiagramDae per record of `records`.
std::string cg_upper(std::string_view s)
{
  std::string u {s};
  for (auto& c : u) {
    c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
  }
  return u;
}

}  // namespace

std::expected<SignalSource*, std::string> bound_source(
    std::string_view target,
    Uid generator,
    std::string_view what,
    const ControllerBuild& cb)
{
  if (target == "converter") {
    if (!cb.converter_for) {
      return std::unexpected(
          std::format("{}: no converters are available here", what));
    }
    auto c = cb.converter_for(generator, what);
    if (!c) {
      return std::unexpected(c.error());
    }
    return *c;
  }
  auto m = cb.machine_for(generator, what);
  if (!m) {
    return std::unexpected(m.error());
  }
  return static_cast<SignalSource*>(*m);
}

namespace
{

template<class P>
std::expected<void, std::string> build_graph_devices(
    const GraphDecl<P>& g,
    ModelRole role,
    const std::vector<P>& records,
    ControllerBuild& cb)
{
  for (const auto& p : records) {
    auto src = bound_source(g.target, p.generator, p.name, cb);
    if (!src) {
      return std::unexpected(src.error());
    }
    BlockDiagramDae* raw = nullptr;
    try {
      auto cg = compile_graph(g, p);
      if (auto r = resolve_buses(cg, cb.bus_index); !r) {
        return std::unexpected(
            std::format("{} '{}': {}", cg_upper(g.model), p.name, r.error()));
      }
      if (auto r = resolve_branches(cg, cb.branch_index, cb.network); !r) {
        return std::unexpected(
            std::format("{} '{}': {}", cg_upper(g.model), p.name, r.error()));
      }
      auto dev = std::make_unique<BlockDiagramDae>(
          *cb.ctx, p.name, std::move(cg), **src, cb.bus_frequency);
      raw = dev.get();
      cb.problem->add_device(std::move(dev));  // declares the unknowns
    } catch (const std::invalid_argument& e) {
      return std::unexpected(
          std::format("{} '{}': {}", cg_upper(g.model), p.name, e.what()));
    }
    BuiltController bc {.generator = p.generator, .role = role, .device = raw};
    if constexpr (requires { p.uid; }) {
      bc.uid = p.uid;
    }
    if (g.fanout != nullptr) {
      auto f = g.fanout(p);
      bc.targets = std::move(f.targets);
      bc.share_init = f.share_init;
    }
    cb.built.push_back(std::move(bc));
    cb.controllers.emplace_back(p.generator, raw);
  }
  return {};
}

/// One hand-written device per record (models outside the block-graph
/// vocabulary, e.g. HYGOV's turbine q²/g² and its rate-limited PI).
template<class Dev, class P>
std::expected<void, std::string> build_native_devices(
    const std::vector<P>& records, ControllerBuild& cb)
{
  for (const auto& p : records) {
    auto m = cb.machine_for(p.generator, p.name);
    if (!m) {
      return std::unexpected(m.error());
    }
    auto dev = std::make_unique<Dev>(*cb.ctx, p, **m);
    cb.controllers.emplace_back(p.generator, dev.get());
    cb.problem->add_device(std::move(dev));
  }
  return {};
}

/// Registry row of a graph-declared controller.
// ---- REPC_A (WECC plant controller, PSS/E REPCA1) -------------------------
//
// OpenIPSL REPCA1 (Electrical.Renewables.PSSE.PlantController, 46b137b1)
// wiring, PSS/E choices where they differ (docs/model-blocks.md, "REPC_A"):
//   k = SBASE / MBASE: the measurements (system base) on the unit's base;
//   Vcomp = |V − (Rc + jXc)·I| (vcflag 1) or V + Kc·Q (vcflag 0), V the
//   regulated bus `busr`, P, Q, I into the line `line` at `line_end`;
//   error = Vref − lag Tfltr of Vcomp (refflag 1) or Qref − lag Tfltr of
//   Q (refflag 0), one reference `ref` solved at initialisation;
//   Qext = lead-lag (Tft, Tfv) of PI (Kp, Ki, [Qmin, Qmax], frozen while
//   V < Vfrz) of clip(db(error, dbd1, dbd2), emin, emax);
//   droop = Ddn·min(db(1 − f), 0) + Dup·max(db(1 − f), 0), f of `busr`;
//   Pref = lag Tg of PI (Kpg, Kig, [Pmin, Pmax]) of clip(Plant_pref − lag
//   Tp of P + droop, femin, femax) (fflag 1), or Plant_pref (fflag 0:
//   OpenIPSL's p0, the P PI's input gated to 0, as REEC_A gates its PIs).
// The PIs are pi_vl (PSS/E non-windup; OpenIPSL's T_aw taper, ANDES
// PITrackAW).  A nonzero Vref is checked against the solved one at the
// end of the initialisation (repca_finish).
constexpr std::array<FieldDecl<Repca>, 37> repca_fields {{
    {.name = "vcflag",
     .get = [](const Repca& p)
     { return static_cast<double>(p.vcflag.value_or(1)); }},
    {.name = "refflag",
     .get = [](const Repca& p)
     { return static_cast<double>(p.refflag.value_or(1)); }},
    {.name = "fflag",
     .get = [](const Repca& p)
     { return static_cast<double>(p.fflag.value_or(1)); }},
    {.name = "tfltr", .get = [](const Repca& p) { return p.tfltr; }},
    {.name = "kp", .get = [](const Repca& p) { return p.kp; }},
    {.name = "ki", .get = [](const Repca& p) { return p.ki; }},
    {.name = "tft", .get = [](const Repca& p) { return p.tft; }},
    {.name = "tfv", .get = [](const Repca& p) { return p.tfv; }},
    {.name = "vfrz", .get = [](const Repca& p) { return p.vfrz; }},
    {.name = "rc", .get = [](const Repca& p) { return p.rc; }},
    {.name = "xc", .get = [](const Repca& p) { return p.xc; }},
    {.name = "kc", .get = [](const Repca& p) { return p.kc; }},
    {.name = "emax", .get = [](const Repca& p) { return p.emax; }},
    {.name = "emin", .get = [](const Repca& p) { return p.emin; }},
    {.name = "dbd1", .get = [](const Repca& p) { return p.dbd1; }},
    {.name = "dbd2", .get = [](const Repca& p) { return p.dbd2; }},
    {.name = "qmax", .get = [](const Repca& p) { return p.qmax; }},
    {.name = "qmin", .get = [](const Repca& p) { return p.qmin; }},
    {.name = "kpg", .get = [](const Repca& p) { return p.kpg; }},
    {.name = "kig", .get = [](const Repca& p) { return p.kig; }},
    {.name = "tp", .get = [](const Repca& p) { return p.tp; }},
    {.name = "fdbd1", .get = [](const Repca& p) { return p.fdbd1; }},
    {.name = "fdbd2", .get = [](const Repca& p) { return p.fdbd2; }},
    {.name = "femax", .get = [](const Repca& p) { return p.femax; }},
    {.name = "femin", .get = [](const Repca& p) { return p.femin; }},
    {.name = "pmax", .get = [](const Repca& p) { return p.pmax; }},
    {.name = "pmin", .get = [](const Repca& p) { return p.pmin; }},
    {.name = "tg", .get = [](const Repca& p) { return p.tg; }},
    {.name = "ddn", .get = [](const Repca& p) { return p.ddn; }},
    {.name = "dup", .get = [](const Repca& p) { return p.dup; }},
    {.name = "vref", .get = [](const Repca& p) { return p.vref; }},
    {.name = "tf_meter",
     .get = [](const Repca& p) { return p.tf_meter.value_or(0.02); }},
    {.name = "t_track",
     .get = [](const Repca& p) { return p.t_track.value_or(3e-5); }},
    {.name = "exit_hyst",
     .get = [](const Repca& p) { return p.exit_hyst.value_or(0.0); }},
    {.name = "busr",
     .get = [](const Repca& p)
     { return static_cast<double>(p.busr.value_or(0)); }},
    {.name = "line",
     .get = [](const Repca& p) { return static_cast<double>(p.line); }},
    {.name = "line_end",
     .get = [](const Repca& p)
     { return static_cast<double>(p.line_end.value_or(0)); }},
}};
constexpr std::array<SignalDecl, 22> repca_in {{
    {.id = "ref", .label = "Vref / Qref", .unit = "p.u.", .endpoint = "init"},
    {.id = "plant_pref",
     .label = "Plant_pref",
     .unit = "p.u.",
     .endpoint = "init"},
    {.id = "vr",
     .label = "Vreg_r",
     .unit = "p.u.",
     .endpoint = "bus.vr",
     .bus = "busr"},
    {.id = "vi",
     .label = "Vreg_i",
     .unit = "p.u.",
     .endpoint = "bus.vi",
     .bus = "busr"},
    {.id = "vreg",
     .label = "|Vreg|",
     .unit = "p.u.",
     .endpoint = "bus.v",
     .bus = "busr"},
    {.id = "freq",
     .label = "Freq",
     .unit = "p.u.",
     .endpoint = "bus.f",
     .param = "tf_meter",
     .bus = "busr"},
    {.id = "ir",
     .label = "Ibranch_r",
     .unit = "p.u.",
     .endpoint = "branch.ir",
     .bus = "line_end",
     .branch = "line"},
    {.id = "ii",
     .label = "Ibranch_i",
     .unit = "p.u.",
     .endpoint = "branch.ii",
     .bus = "line_end",
     .branch = "line"},
    {.id = "pbr",
     .label = "Pbranch",
     .unit = "p.u.",
     .endpoint = "branch.p",
     .bus = "line_end",
     .branch = "line"},
    {.id = "qbr",
     .label = "Qbranch",
     .unit = "p.u.",
     .endpoint = "branch.q",
     .bus = "line_end",
     .branch = "line"},
    {.id = "sbase",
     .label = "SBASE",
     .unit = "MVA",
     .endpoint = "system.sbase"},
    {.id = "mbase",
     .label = "MBASE",
     .unit = "MVA",
     .endpoint = "converter.mbase"},
    {.id = "zero", .label = "0", .endpoint = "const"},
    {.id = "one",
     .label = "Freq_ref",
     .unit = "p.u.",
     .endpoint = "const",
     .param = "1"},
    {.id = "c_vfrz", .label = "Vfrz", .endpoint = "const", .param = "vfrz"},
    {.id = "c_qmin", .label = "Qmin", .endpoint = "const", .param = "qmin"},
    {.id = "c_qmax", .label = "Qmax", .endpoint = "const", .param = "qmax"},
    {.id = "c_pmin", .label = "Pmin", .endpoint = "const", .param = "pmin"},
    {.id = "c_pmax", .label = "Pmax", .endpoint = "const", .param = "pmax"},
    {.id = "f_vc", .label = "VCFLAG", .endpoint = "const", .param = "vcflag"},
    {.id = "f_ref",
     .label = "REFFLAG",
     .endpoint = "const",
     .param = "refflag"},
    {.id = "f_f", .label = "FFLAG", .endpoint = "const", .param = "fflag"},
}};
constexpr std::array<SignalDecl, 2> repca_out {{
    {.id = "pref",
     .label = "Pref",
     .unit = "p.u.",
     .endpoint = "slot.converter_control.pref"},
    {.id = "qext",
     .label = "Qext",
     .unit = "p.u.",
     .endpoint = "slot.converter_control.qext"},
}};
constexpr std::array<ParamDecl<Repca>, 1> repca_rc {
    {{.name = "k", .text = "rc"}}};
constexpr std::array<ParamDecl<Repca>, 1> repca_xc {
    {{.name = "k", .text = "xc"}}};
constexpr std::array<ParamDecl<Repca>, 1> repca_kc {
    {{.name = "k", .text = "kc"}}};
constexpr std::array<ParamDecl<Repca>, 1> repca_ddn {
    {{.name = "k", .text = "ddn"}}};
constexpr std::array<ParamDecl<Repca>, 1> repca_dup {
    {{.name = "k", .text = "dup"}}};
constexpr std::array<ParamDecl<Repca>, 1> repca_gate_f {
    {{.name = "k", .text = "fflag"}}};
constexpr std::array<ParamDecl<Repca>, 1> repca_sqrt {
    {{.name = "eps", .text = "=0", .value = [](const Repca&) { return 0.0; }}}};
constexpr std::array<ParamDecl<Repca>, 1> repca_half {
    {{.name = "thr",
      .text = "=0.5",
      .value = [](const Repca&) { return 0.5; }}}};
constexpr std::array<ParamDecl<Repca>, 2> repca_tfltr {{
    {.name = "k", .text = "=1", .value = [](const Repca&) { return 1.0; }},
    {.name = "t", .text = "tfltr"},
}};
constexpr std::array<ParamDecl<Repca>, 2> repca_tp {{
    {.name = "k", .text = "=1", .value = [](const Repca&) { return 1.0; }},
    {.name = "t", .text = "tp"},
}};
constexpr std::array<ParamDecl<Repca>, 2> repca_tg {{
    {.name = "k", .text = "=1", .value = [](const Repca&) { return 1.0; }},
    {.name = "t", .text = "tg"},
}};
constexpr std::array<ParamDecl<Repca>, 2> repca_db {{
    {.name = "lo", .text = "dbd1"},
    {.name = "hi", .text = "dbd2"},
}};
constexpr std::array<ParamDecl<Repca>, 2> repca_fdb {{
    {.name = "lo", .text = "fdbd1"},
    {.name = "hi", .text = "fdbd2"},
}};
constexpr std::array<ParamDecl<Repca>, 5> repca_piq {{
    {.name = "kp", .text = "kp"},
    {.name = "ki", .text = "ki"},
    {.name = "thr", .text = "=0", .value = [](const Repca&) { return 0.0; }},
    {.name = "t_track", .text = "t_track"},
    {.name = "exit_hyst", .text = "exit_hyst"},
}};
constexpr std::array<ParamDecl<Repca>, 5> repca_pip {{
    {.name = "kp", .text = "kpg"},
    {.name = "ki", .text = "kig"},
    {.name = "thr", .text = "=0", .value = [](const Repca&) { return 0.0; }},
    {.name = "t_track", .text = "t_track"},
    {.name = "exit_hyst", .text = "exit_hyst"},
}};
constexpr std::array<ParamDecl<Repca>, 2> repca_ll {{
    {.name = "t1", .text = "tft"},
    {.name = "t2", .text = "tfv"},
}};
constexpr ParamDecl<Repca> repca_zero {
    .text = "=0", .value = [](const Repca&) { return 0.0; }};
constexpr std::array<BlockDecl<Repca>, 44> repca_blocks {{
    {.id = "kb", .kernel = Kernel::divide},
    {.id = "pm", .kernel = Kernel::product},
    {.id = "qm", .kernel = Kernel::product},
    {.id = "irm", .kernel = Kernel::product},
    {.id = "iim", .kernel = Kernel::product},
    {.id = "rcr", .kernel = Kernel::gain, .params = repca_rc},
    {.id = "xci", .kernel = Kernel::gain, .params = repca_xc},
    {.id = "xcr", .kernel = Kernel::gain, .params = repca_xc},
    {.id = "rci", .kernel = Kernel::gain, .params = repca_rc},
    {.id = "vcr", .kernel = Kernel::sum, .signs = "+-+"},
    {.id = "vci", .kernel = Kernel::sum, .signs = "+--"},
    {.id = "vcr2", .kernel = Kernel::product},
    {.id = "vci2", .kernel = Kernel::product},
    {.id = "vc2", .kernel = Kernel::sum, .signs = "++"},
    {.id = "vcomp", .kernel = Kernel::sqrt, .params = repca_sqrt},
    {.id = "kcq", .kernel = Kernel::gain, .params = repca_kc},
    {.id = "vdroop", .kernel = Kernel::sum, .signs = "++"},
    {.id = "vsel", .kernel = Kernel::select_switch, .params = repca_half},
    {.id = "vf", .kernel = Kernel::lag, .params = repca_tfltr, .state = "vf"},
    {.id = "qf", .kernel = Kernel::lag, .params = repca_tfltr, .state = "qf"},
    {.id = "verr", .kernel = Kernel::sum, .signs = "+-"},
    {.id = "qerr", .kernel = Kernel::sum, .signs = "+-"},
    {.id = "rsel", .kernel = Kernel::select_switch, .params = repca_half},
    {.id = "db", .kernel = Kernel::deadband, .params = repca_db},
    {.id = "elim",
     .kernel = Kernel::limiter,
     .limit = LimitKind::output,
     .lim_min = {.text = "emin"},
     .lim_max = {.text = "emax"},
     .state = "e_lim"},
    {.id = "frz", .kernel = Kernel::sum, .signs = "+-"},
    {.id = "piq", .kernel = Kernel::pi_vl, .params = repca_piq, .state = "s2"},
    {.id = "ll", .kernel = Kernel::lead_lag, .params = repca_ll, .state = "s3"},
    {.id = "qo", .kernel = Kernel::sum, .state = "qext", .signs = "+"},
    {.id = "pf", .kernel = Kernel::lag, .params = repca_tp, .state = "pf"},
    {.id = "ferr", .kernel = Kernel::sum, .signs = "+-"},
    {.id = "fdb", .kernel = Kernel::deadband, .params = repca_fdb},
    {.id = "gdn", .kernel = Kernel::gain, .params = repca_ddn},
    {.id = "gup", .kernel = Kernel::gain, .params = repca_dup},
    {.id = "dn", .kernel = Kernel::min_gate},
    {.id = "up", .kernel = Kernel::max_gate},
    {.id = "ppl", .kernel = Kernel::sum, .signs = "+"},
    {.id = "perr", .kernel = Kernel::sum, .signs = "+-++"},
    {.id = "felim",
     .kernel = Kernel::limiter,
     .limit = LimitKind::output,
     .lim_min = {.text = "femin"},
     .lim_max = {.text = "femax"},
     .state = "fe_lim"},
    {.id = "fgate", .kernel = Kernel::gain, .params = repca_gate_f},
    {.id = "pip",
     .kernel = Kernel::pi_vl,
     .params = repca_pip,
     .state = "s5",
     .init_state = repca_zero,
     .init_from = "ppl"},
    {.id = "pg", .kernel = Kernel::lag, .params = repca_tg, .state = "pg"},
    {.id = "psel", .kernel = Kernel::select_switch, .params = repca_half},
    {.id = "po", .kernel = Kernel::sum, .state = "pref", .signs = "+"},
}};
constexpr std::array<EdgeDecl, 80> repca_edges {{
    {.from = "sbase", .to = "kb.in"},
    {.from = "mbase", .to = "kb.in2"},
    {.from = "pbr", .to = "pm.in"},
    {.from = "kb.out", .to = "pm.in2"},
    {.from = "qbr", .to = "qm.in"},
    {.from = "kb.out", .to = "qm.in2"},
    {.from = "ir", .to = "irm.in"},
    {.from = "kb.out", .to = "irm.in2"},
    {.from = "ii", .to = "iim.in"},
    {.from = "kb.out", .to = "iim.in2"},
    {.from = "irm.out", .to = "rcr.in"},
    {.from = "iim.out", .to = "xci.in"},
    {.from = "irm.out", .to = "xcr.in"},
    {.from = "iim.out", .to = "rci.in"},
    {.from = "vr", .to = "vcr.in"},
    {.from = "rcr.out", .to = "vcr.in2"},
    {.from = "xci.out", .to = "vcr.in3"},
    {.from = "vi", .to = "vci.in"},
    {.from = "xcr.out", .to = "vci.in2"},
    {.from = "rci.out", .to = "vci.in3"},
    {.from = "vcr.out", .to = "vcr2.in"},
    {.from = "vcr.out", .to = "vcr2.in2"},
    {.from = "vci.out", .to = "vci2.in"},
    {.from = "vci.out", .to = "vci2.in2"},
    {.from = "vcr2.out", .to = "vc2.in"},
    {.from = "vci2.out", .to = "vc2.in2"},
    {.from = "vc2.out", .to = "vcomp.in"},
    {.from = "qm.out", .to = "kcq.in"},
    {.from = "vreg", .to = "vdroop.in"},
    {.from = "kcq.out", .to = "vdroop.in2"},
    {.from = "vcomp.out", .to = "vsel.in"},
    {.from = "vdroop.out", .to = "vsel.in2"},
    {.from = "f_vc", .to = "vsel.in3"},
    {.from = "vsel.out", .to = "vf.in"},
    {.from = "qm.out", .to = "qf.in"},
    {.from = "ref", .to = "verr.in"},
    {.from = "vf.out", .to = "verr.in2"},
    {.from = "ref", .to = "qerr.in"},
    {.from = "qf.out", .to = "qerr.in2"},
    {.from = "verr.out", .to = "rsel.in"},
    {.from = "qerr.out", .to = "rsel.in2"},
    {.from = "f_ref", .to = "rsel.in3"},
    {.from = "rsel.out", .to = "db.in"},
    {.from = "db.out", .to = "elim.in"},
    {.from = "c_vfrz", .to = "frz.in"},
    {.from = "vreg", .to = "frz.in2"},
    {.from = "elim.out", .to = "piq.in"},
    {.from = "c_qmin", .to = "piq.in2"},
    {.from = "c_qmax", .to = "piq.in3"},
    {.from = "frz.out", .to = "piq.in4"},
    {.from = "piq.out", .to = "ll.in"},
    {.from = "ll.out", .to = "qo.in"},
    {.from = "qo.out", .to = "qext"},
    {.from = "pm.out", .to = "pf.in"},
    {.from = "one", .to = "ferr.in"},
    {.from = "freq", .to = "ferr.in2"},
    {.from = "ferr.out", .to = "fdb.in"},
    {.from = "fdb.out", .to = "gdn.in"},
    {.from = "fdb.out", .to = "gup.in"},
    {.from = "gdn.out", .to = "dn.in"},
    {.from = "zero", .to = "dn.in2"},
    {.from = "gup.out", .to = "up.in"},
    {.from = "zero", .to = "up.in2"},
    {.from = "plant_pref", .to = "ppl.in"},
    {.from = "ppl.out", .to = "perr.in"},
    {.from = "pf.out", .to = "perr.in2"},
    {.from = "dn.out", .to = "perr.in3"},
    {.from = "up.out", .to = "perr.in4"},
    {.from = "perr.out", .to = "felim.in"},
    {.from = "felim.out", .to = "fgate.in"},
    {.from = "fgate.out", .to = "pip.in"},
    {.from = "c_pmin", .to = "pip.in2"},
    {.from = "c_pmax", .to = "pip.in3"},
    {.from = "zero", .to = "pip.in4"},
    {.from = "pip.out", .to = "pg.in"},
    {.from = "pg.out", .to = "psel.in"},
    {.from = "ppl.out", .to = "psel.in2"},
    {.from = "f_f", .to = "psel.in3"},
    {.from = "psel.out", .to = "po.in"},
    {.from = "po.out", .to = "pref"},
}};
// a nonzero Vref (refflag 1): within the deadband of the solved Vcomp0
// it replaces the solved reference (the PI input stays 0); else an error
std::expected<void, std::string> repca_finish(const Repca& p, GraphInitView& v)
{
  if (p.refflag.value_or(1) != 1 || p.vref == 0.0) {
    return {};
  }
  const double vc0 = v.block_output("vf");
  const double dev = p.vref - vc0;
  constexpr double k_tol = 1e-12;
  if (dev < p.dbd1 - k_tol || dev > p.dbd2 + k_tol) {
    return std::unexpected(std::format(
        "vref = {:.6f} p.u. differs from the initial compensated voltage "
        "Vcomp0 = {:.6f} p.u. by {:+.6f} p.u., outside the deadband "
        "[dbd1, dbd2] = [{}, {}] p.u.: no steady state (vref = 0 solves "
        "Vref at initialisation; a step is a reference_change on 'ref')",
        p.vref,
        vc0,
        dev,
        p.dbd1,
        p.dbd2));
  }
  (void)v.set_init_input("ref", p.vref);
  return {};
}
constexpr GraphDecl<Repca> repca_graph {
    .model = "repca",
    .reference =
        "WECC REMTF (2014) REPC_A; PSS/E REPCA1; OpenIPSL REPCA1 "
        "(46b137b1) wiring",
    .target = "converter",
    .fields = repca_fields,
    .inputs = repca_in,
    .outputs = repca_out,
    .blocks = repca_blocks,
    .edges = repca_edges,
    .fanout =
        [](const Repca& p)
    {
      return GraphFanOut {.targets = p.reec,
                          .share_init = p.share.value_or("equal") == "init"};
    },
    .init_finish = repca_finish,
};
static_assert(graph_ok(repca_graph));

// The graph tables moved to the bundled library (model_library.hpp);
// what remains here per migrated model is its FieldDecl table (the
// CON registry the records resolve through) and, where the GUI needs
// it, a parameter helper.  REPC_A keeps its full table: its native
// hooks (fanout / init_finish) are not data yet.

constexpr double k_esac8b_off = 1e3;

constexpr double k_esst1a_open = 1.0e4;

constexpr double k_lim_open = 1.0e4;

constexpr double k_pss2a_off = 1e3;

double ggov1_delt(const Ggov1& p)
{
  return p.delt.value_or(0.005);
}

bool ggov1_nonwindup(const Ggov1& p)
{
  return p.load_limiter.value_or("pss_e") == "nonwindup";
}

constexpr double reeca_rate_scale(const Reeca& p)
{
  return p.rate_convention.value_or("wecc") == "andes"
      ? 1.0 / p.tpfilt.value_or(0.02)
      : 1.0;
}

constexpr double reecc_rate_scale(const Reecc& p)
{
  return p.rate_convention.value_or("wecc") == "andes"
      ? 1.0 / p.tpfilt.value_or(0.02)
      : 1.0;
}

constexpr double reecd_rate_scale(const Reecd& p)
{
  return p.rate_convention.value_or("wecc") == "andes"
      ? 1.0 / p.tpfilt.value_or(0.02)
      : 1.0;
}

/// x (Vqk / Vpk) or y (Iqk / Ipk).  Missing points continue the last one
/// flat (x one p.u. apart); an empty table is flat at 99 p.u.
template<std::size_t K, bool Y, bool Q>
double reecd_vdl_at(const Reecd& p)
{
  const auto& xs = Q ? p.vq : p.vp;
  const auto& ys = Q ? p.iq : p.ip;
  const std::size_t n = std::min(xs.size(), ys.size());
  if (n == 0) {
    return Y ? 99.0 : static_cast<double>(K);
  }
  if (K < n) {
    return Y ? ys[K] : xs[K];
  }
  return Y ? ys[n - 1] : xs[n - 1] + static_cast<double>(K - n + 1);
}

constexpr double reecb_rate_scale(const Reecb& p)
{
  return p.rate_convention.value_or("wecc") == "andes"
      ? 1.0 / p.tpfilt.value_or(0.02)
      : 1.0;
}

template<int Pos>
double esst1a_uel_off(const Esst1a& p)
{
  return p.uel.value_or(1) == Pos ? 0.0 : -k_esst1a_open;
}

template<class P>
double lim_gate_off(const P& p)
{
  return p.position.value_or(1) == 2 ? 0.0 : k_lim_open;
}

template<class P>
double lim_gate_off_neg(const P& p)
{
  return -lim_gate_off(p);
}

double oel2c_sw1(const Oel2c& p)
{
  return static_cast<double>(p.sw1.value_or(0));
}

template<int I, bool Y>
double uel2c_pt(const Uel2c& p)
{
  const std::array<const OptReal*, 7> xs {
      &p.p1, &p.p2, &p.p3, &p.p4, &p.p5, &p.p6, &p.p7};
  const std::array<const OptReal*, 7> ys {
      &p.q1, &p.q2, &p.q3, &p.q4, &p.q5, &p.q6, &p.q7};
  int n = 0;
  while (n < 7 && xs[static_cast<std::size_t>(n)]->has_value()) {
    ++n;
  }
  if (I < n) {
    return Y ? ys[I]->value_or(0.0) : xs[I]->value_or(0.0);
  }
  if (n == 0) {
    return Y ? 0.0 : static_cast<double>(I);
  }
  const auto last = static_cast<std::size_t>(n - 1);
  return Y ? ys[last]->value_or(0.0)
           : xs[last]->value_or(0.0) + static_cast<double>(I - n + 1);
}

constexpr std::array<FieldDecl<Sexs>, 6> sexs_fields {{
    {.name = "ta_tb", .get = [](const Sexs& p) { return p.ta_tb; }},
    {.name = "tb", .get = [](const Sexs& p) { return p.tb; }},
    {.name = "k", .get = [](const Sexs& p) { return p.k; }},
    {.name = "te", .get = [](const Sexs& p) { return p.te; }},
    {.name = "emin", .get = [](const Sexs& p) { return p.emin; }},
    {.name = "emax", .get = [](const Sexs& p) { return p.emax; }},
}};

constexpr std::array<FieldDecl<Ieeet1>, 15> ieeet1_fields {{
    {.name = "tr", .get = [](const Ieeet1& p) { return p.tr; }},
    {.name = "ka", .get = [](const Ieeet1& p) { return p.ka; }},
    {.name = "ta", .get = [](const Ieeet1& p) { return p.ta; }},
    {.name = "vrmax", .get = [](const Ieeet1& p) { return p.vrmax; }},
    {.name = "vrmin", .get = [](const Ieeet1& p) { return p.vrmin; }},
    {.name = "ke", .get = [](const Ieeet1& p) { return p.ke; }},
    {.name = "te", .get = [](const Ieeet1& p) { return p.te; }},
    {.name = "kf", .get = [](const Ieeet1& p) { return p.kf; }},
    {.name = "tf", .get = [](const Ieeet1& p) { return p.tf; }},
    {.name = "e1", .get = [](const Ieeet1& p) { return cg_opt(p.e1); }},
    {.name = "se1", .get = [](const Ieeet1& p) { return cg_opt(p.se1); }},
    {.name = "e2", .get = [](const Ieeet1& p) { return cg_opt(p.e2); }},
    {.name = "se2", .get = [](const Ieeet1& p) { return cg_opt(p.se2); }},
    {.name = "sat_a", .get = [](const Ieeet1& p) { return cg_opt(p.sat_a); }},
    {.name = "sat_b", .get = [](const Ieeet1& p) { return cg_opt(p.sat_b); }},
}};

constexpr std::array<FieldDecl<Tgov1>, 7> tgov1_fields {{
    {.name = "r", .get = [](const Tgov1& p) { return p.r; }},
    {.name = "t1", .get = [](const Tgov1& p) { return p.t1; }},
    {.name = "vmax", .get = [](const Tgov1& p) { return p.vmax; }},
    {.name = "vmin", .get = [](const Tgov1& p) { return p.vmin; }},
    {.name = "t2", .get = [](const Tgov1& p) { return p.t2; }},
    {.name = "t3", .get = [](const Tgov1& p) { return p.t3; }},
    // dt absent = 0, the block stays (same sparsity either way)
    {.name = "dt", .get = [](const Tgov1& p) { return p.dt.value_or(0.0); }},
}};

constexpr std::array<FieldDecl<Stab1>, 7> stab1_fields {{
    {.name = "k_t", .get = [](const Stab1& p) { return p.k_t; }},
    {.name = "t", .get = [](const Stab1& p) { return p.t; }},
    {.name = "t1_t3", .get = [](const Stab1& p) { return p.t1_t3; }},
    {.name = "t3", .get = [](const Stab1& p) { return p.t3; }},
    {.name = "t2_t4", .get = [](const Stab1& p) { return p.t2_t4; }},
    {.name = "t4", .get = [](const Stab1& p) { return p.t4; }},
    {.name = "hlim", .get = [](const Stab1& p) { return p.hlim; }},
}};

constexpr std::array<FieldDecl<Ieeest>, 19> ieeest_fields {{
    {.name = "ics",
     .get = [](const Ieeest& p)
     { return static_cast<double>(p.ics.value_or(1)); }},
    {.name = "a1", .get = [](const Ieeest& p) { return p.a1; }},
    {.name = "a2", .get = [](const Ieeest& p) { return p.a2; }},
    {.name = "a3", .get = [](const Ieeest& p) { return p.a3; }},
    {.name = "a4", .get = [](const Ieeest& p) { return p.a4; }},
    {.name = "a5", .get = [](const Ieeest& p) { return p.a5; }},
    {.name = "a6", .get = [](const Ieeest& p) { return p.a6; }},
    {.name = "t1", .get = [](const Ieeest& p) { return p.t1; }},
    {.name = "t2", .get = [](const Ieeest& p) { return p.t2; }},
    {.name = "t3", .get = [](const Ieeest& p) { return p.t3; }},
    {.name = "t4", .get = [](const Ieeest& p) { return p.t4; }},
    {.name = "t5", .get = [](const Ieeest& p) { return p.t5; }},
    {.name = "t6", .get = [](const Ieeest& p) { return p.t6; }},
    {.name = "ks", .get = [](const Ieeest& p) { return p.ks; }},
    {.name = "lsmax", .get = [](const Ieeest& p) { return p.lsmax; }},
    {.name = "lsmin", .get = [](const Ieeest& p) { return p.lsmin; }},
    {.name = "vcu", .get = [](const Ieeest& p) { return p.vcu.value_or(0.0); }},
    {.name = "vcl", .get = [](const Ieeest& p) { return p.vcl.value_or(0.0); }},
    {.name = "ib",
     .get = [](const Ieeest& p)
     { return static_cast<double>(p.ib.value_or(0)); }},
}};

constexpr std::array<FieldDecl<Esst4b>, 17> esst4b_fields {{
    {.name = "tr", .get = [](const Esst4b& p) { return p.tr; }},
    {.name = "kpr", .get = [](const Esst4b& p) { return p.kpr; }},
    {.name = "kir", .get = [](const Esst4b& p) { return p.kir; }},
    {.name = "vrmax", .get = [](const Esst4b& p) { return p.vrmax; }},
    {.name = "vrmin", .get = [](const Esst4b& p) { return p.vrmin; }},
    {.name = "ta", .get = [](const Esst4b& p) { return p.ta; }},
    {.name = "kpm", .get = [](const Esst4b& p) { return p.kpm; }},
    {.name = "kim", .get = [](const Esst4b& p) { return p.kim; }},
    {.name = "vmmax", .get = [](const Esst4b& p) { return p.vmmax; }},
    {.name = "vmmin", .get = [](const Esst4b& p) { return p.vmmin; }},
    {.name = "kg", .get = [](const Esst4b& p) { return p.kg.value_or(0.0); }},
    {.name = "kp", .get = [](const Esst4b& p) { return p.kp; }},
    {.name = "ki", .get = [](const Esst4b& p) { return p.ki.value_or(0.0); }},
    {.name = "vbmax",
     .get = [](const Esst4b& p) { return p.vbmax.value_or(99.0); }},
    {.name = "kc", .get = [](const Esst4b& p) { return p.kc; }},
    {.name = "xl", .get = [](const Esst4b& p) { return p.xl.value_or(0.0); }},
    {.name = "thetap",
     .get = [](const Esst4b& p) { return p.thetap.value_or(0.0); }},
}};

constexpr std::array<FieldDecl<Esac7b>, 27> esac7b_fields {{
    {.name = "tr", .get = [](const Esac7b& p) { return p.tr; }},
    {.name = "kpr", .get = [](const Esac7b& p) { return p.kpr; }},
    {.name = "kir", .get = [](const Esac7b& p) { return p.kir; }},
    {.name = "kdr", .get = [](const Esac7b& p) { return p.kdr; }},
    {.name = "tdr", .get = [](const Esac7b& p) { return p.tdr; }},
    {.name = "vrmax", .get = [](const Esac7b& p) { return p.vrmax; }},
    {.name = "vrmin", .get = [](const Esac7b& p) { return p.vrmin; }},
    {.name = "kpa", .get = [](const Esac7b& p) { return p.kpa; }},
    {.name = "kia", .get = [](const Esac7b& p) { return p.kia; }},
    {.name = "vamax", .get = [](const Esac7b& p) { return p.vamax; }},
    {.name = "vamin", .get = [](const Esac7b& p) { return p.vamin; }},
    {.name = "kp", .get = [](const Esac7b& p) { return p.kp; }},
    {.name = "kl", .get = [](const Esac7b& p) { return p.kl; }},
    {.name = "te", .get = [](const Esac7b& p) { return p.te; }},
    {.name = "kc", .get = [](const Esac7b& p) { return p.kc; }},
    {.name = "kd", .get = [](const Esac7b& p) { return p.kd; }},
    {.name = "ke", .get = [](const Esac7b& p) { return p.ke; }},
    {.name = "kf1", .get = [](const Esac7b& p) { return p.kf1; }},
    {.name = "kf2", .get = [](const Esac7b& p) { return p.kf2; }},
    {.name = "kf3", .get = [](const Esac7b& p) { return p.kf3; }},
    {.name = "tf3", .get = [](const Esac7b& p) { return p.tf3; }},
    {.name = "vemin", .get = [](const Esac7b& p) { return p.vemin; }},
    {.name = "vfemax", .get = [](const Esac7b& p) { return p.vfemax; }},
    {.name = "e1", .get = [](const Esac7b& p) { return p.e1.value_or(0.0); }},
    {.name = "se1", .get = [](const Esac7b& p) { return p.se1.value_or(0.0); }},
    {.name = "e2", .get = [](const Esac7b& p) { return p.e2.value_or(0.0); }},
    {.name = "se2", .get = [](const Esac7b& p) { return p.se2.value_or(0.0); }},
}};

constexpr std::array<FieldDecl<Pss2a>, 29> pss2a_fields {{
    {.name = "ics1",
     .get = [](const Pss2a& p)
     { return static_cast<double>(p.ics1.value_or(1)); }},
    {.name = "ics2",
     .get = [](const Pss2a& p)
     { return static_cast<double>(p.ics2.value_or(3)); }},
    {.name = "ib1",
     .get = [](const Pss2a& p)
     { return static_cast<double>(p.ib1.value_or(0)); }},
    {.name = "ib2",
     .get = [](const Pss2a& p)
     { return static_cast<double>(p.ib2.value_or(0)); }},
    {.name = "m",
     .get = [](const Pss2a& p)
     { return static_cast<double>(p.m.value_or(5)); }},
    {.name = "n",
     .get = [](const Pss2a& p)
     { return static_cast<double>(p.n.value_or(1)); }},
    {.name = "tw1", .get = [](const Pss2a& p) { return p.tw1; }},
    {.name = "tw2", .get = [](const Pss2a& p) { return p.tw2; }},
    {.name = "t6", .get = [](const Pss2a& p) { return p.t6; }},
    {.name = "tw3", .get = [](const Pss2a& p) { return p.tw3; }},
    {.name = "tw4", .get = [](const Pss2a& p) { return p.tw4; }},
    {.name = "t7", .get = [](const Pss2a& p) { return p.t7; }},
    {.name = "ks2", .get = [](const Pss2a& p) { return p.ks2; }},
    {.name = "ks3", .get = [](const Pss2a& p) { return p.ks3; }},
    {.name = "t8", .get = [](const Pss2a& p) { return p.t8; }},
    {.name = "t9", .get = [](const Pss2a& p) { return p.t9; }},
    {.name = "ks1", .get = [](const Pss2a& p) { return p.ks1; }},
    {.name = "t1", .get = [](const Pss2a& p) { return p.t1; }},
    {.name = "t2", .get = [](const Pss2a& p) { return p.t2; }},
    {.name = "t3", .get = [](const Pss2a& p) { return p.t3; }},
    {.name = "t4", .get = [](const Pss2a& p) { return p.t4; }},
    {.name = "vstmax", .get = [](const Pss2a& p) { return p.vstmax; }},
    {.name = "vstmin", .get = [](const Pss2a& p) { return p.vstmin; }},
    {.name = "t10", .get = [](const Pss2a& p) { return p.t10.value_or(0.0); }},
    {.name = "t11", .get = [](const Pss2a& p) { return p.t11.value_or(0.0); }},
    {.name = "vsi1max",
     .get = [](const Pss2a& p) { return p.vsi1max.value_or(k_pss2a_off); }},
    {.name = "vsi1min",
     .get = [](const Pss2a& p) { return p.vsi1min.value_or(-k_pss2a_off); }},
    {.name = "vsi2max",
     .get = [](const Pss2a& p) { return p.vsi2max.value_or(k_pss2a_off); }},
    {.name = "vsi2min",
     .get = [](const Pss2a& p) { return p.vsi2min.value_or(-k_pss2a_off); }},
}};

constexpr std::array<FieldDecl<Ggov1>, 34> ggov1_fields {{
    {.name = "rselect",
     .get = [](const Ggov1& p)
     { return static_cast<double>(p.rselect.value_or(1)); }},
    {.name = "flag",
     .get = [](const Ggov1& p)
     { return static_cast<double>(p.flag.value_or(1)); }},
    {.name = "r", .get = [](const Ggov1& p) { return p.r; }},
    {.name = "tpelec", .get = [](const Ggov1& p) { return p.tpelec; }},
    {.name = "maxerr", .get = [](const Ggov1& p) { return p.maxerr; }},
    {.name = "minerr", .get = [](const Ggov1& p) { return p.minerr; }},
    {.name = "kpgov", .get = [](const Ggov1& p) { return p.kpgov; }},
    {.name = "kigov", .get = [](const Ggov1& p) { return p.kigov; }},
    {.name = "kdgov",
     .get = [](const Ggov1& p) { return p.kdgov.value_or(0.0); }},
    {.name = "tdgov",
     .get = [](const Ggov1& p) { return p.tdgov.value_or(1.0); }},
    {.name = "kimw",
     .get = [](const Ggov1& p) { return p.kimw.value_or(0.0); }},
    {.name = "trate",
     .get = [](const Ggov1& p) { return p.trate.value_or(0.0); }},
    {.name = "vmax", .get = [](const Ggov1& p) { return p.vmax; }},
    {.name = "vmin", .get = [](const Ggov1& p) { return p.vmin; }},
    {.name = "tact", .get = [](const Ggov1& p) { return p.tact; }},
    {.name = "kturb", .get = [](const Ggov1& p) { return p.kturb; }},
    {.name = "wfnl", .get = [](const Ggov1& p) { return p.wfnl; }},
    {.name = "tb", .get = [](const Ggov1& p) { return p.tb; }},
    {.name = "tc", .get = [](const Ggov1& p) { return p.tc.value_or(0.0); }},
    {.name = "tfload", .get = [](const Ggov1& p) { return p.tfload; }},
    {.name = "kpload", .get = [](const Ggov1& p) { return p.kpload; }},
    {.name = "kiload", .get = [](const Ggov1& p) { return p.kiload; }},
    {.name = "ldref", .get = [](const Ggov1& p) { return p.ldref; }},
    {.name = "dm", .get = [](const Ggov1& p) { return p.dm.value_or(0.0); }},
    {.name = "ropen", .get = [](const Ggov1& p) { return p.ropen; }},
    {.name = "rclose", .get = [](const Ggov1& p) { return p.rclose; }},
    {.name = "aset", .get = [](const Ggov1& p) { return p.aset; }},
    {.name = "ka", .get = [](const Ggov1& p) { return p.ka; }},
    {.name = "ta", .get = [](const Ggov1& p) { return p.ta; }},
    {.name = "db", .get = [](const Ggov1& p) { return p.db.value_or(0.0); }},
    {.name = "tsa", .get = [](const Ggov1& p) { return p.tsa; }},
    {.name = "tsb", .get = [](const Ggov1& p) { return p.tsb; }},
    {.name = "delt", .get = ggov1_delt},
    {.name = "load_limiter",  // 1: nonwindup, 0: pss_e
     .get = [](const Ggov1& p) { return ggov1_nonwindup(p) ? 1.0 : 0.0; }},
}};

constexpr std::array<FieldDecl<Pidgov>, 21> pidgov_fields {{
    {.name = "rperm", .get = [](const Pidgov& p) { return p.rperm; }},
    {.name = "treg", .get = [](const Pidgov& p) { return p.treg; }},
    {.name = "kp", .get = [](const Pidgov& p) { return p.kp; }},
    {.name = "ki", .get = [](const Pidgov& p) { return p.ki; }},
    {.name = "kd", .get = [](const Pidgov& p) { return p.kd; }},
    {.name = "ta", .get = [](const Pidgov& p) { return p.ta; }},
    {.name = "tb", .get = [](const Pidgov& p) { return p.tb; }},
    {.name = "dturb", .get = [](const Pidgov& p) { return p.dturb; }},
    {.name = "g0", .get = [](const Pidgov& p) { return p.g0; }},
    {.name = "g1", .get = [](const Pidgov& p) { return p.g1; }},
    {.name = "p1", .get = [](const Pidgov& p) { return p.p1; }},
    {.name = "g2", .get = [](const Pidgov& p) { return p.g2; }},
    {.name = "p2", .get = [](const Pidgov& p) { return p.p2; }},
    {.name = "p3", .get = [](const Pidgov& p) { return p.p3; }},
    {.name = "gmax", .get = [](const Pidgov& p) { return p.gmax; }},
    {.name = "gmin", .get = [](const Pidgov& p) { return p.gmin; }},
    {.name = "atw", .get = [](const Pidgov& p) { return p.atw; }},
    {.name = "tw", .get = [](const Pidgov& p) { return p.tw; }},
    {.name = "velmax", .get = [](const Pidgov& p) { return p.velmax; }},
    {.name = "velmin", .get = [](const Pidgov& p) { return p.velmin; }},
    {.name = "feedback_flag",
     .get = [](const Pidgov& p)
     { return static_cast<double>(p.feedback_flag.value_or(1)); }},
}};

constexpr std::array<FieldDecl<Ieeeg3>, 14> ieeeg3_fields {{
    {.name = "tg", .get = [](const Ieeeg3& p) { return p.tg; }},
    {.name = "tp", .get = [](const Ieeeg3& p) { return p.tp; }},
    {.name = "uo", .get = [](const Ieeeg3& p) { return p.uo; }},
    {.name = "uc", .get = [](const Ieeeg3& p) { return p.uc; }},
    {.name = "pmax", .get = [](const Ieeeg3& p) { return p.pmax; }},
    {.name = "pmin", .get = [](const Ieeeg3& p) { return p.pmin; }},
    {.name = "sigma", .get = [](const Ieeeg3& p) { return p.sigma; }},
    {.name = "delta", .get = [](const Ieeeg3& p) { return p.delta; }},
    {.name = "tr", .get = [](const Ieeeg3& p) { return p.tr; }},
    {.name = "tw", .get = [](const Ieeeg3& p) { return p.tw; }},
    {.name = "a11", .get = [](const Ieeeg3& p) { return p.a11; }},
    {.name = "a13", .get = [](const Ieeeg3& p) { return p.a13; }},
    {.name = "a21", .get = [](const Ieeeg3& p) { return p.a21; }},
    {.name = "a23", .get = [](const Ieeeg3& p) { return p.a23; }},
}};

constexpr std::array<FieldDecl<Ieeeg1>, 16> ieeeg1_fields {{
    {.name = "k", .get = [](const Ieeeg1& p) { return p.k; }},
    {.name = "t1", .get = [](const Ieeeg1& p) { return p.t1; }},
    {.name = "t2", .get = [](const Ieeeg1& p) { return p.t2; }},
    {.name = "t3", .get = [](const Ieeeg1& p) { return p.t3; }},
    {.name = "uo", .get = [](const Ieeeg1& p) { return p.uo; }},
    {.name = "uc", .get = [](const Ieeeg1& p) { return p.uc; }},
    {.name = "pmax", .get = [](const Ieeeg1& p) { return p.pmax; }},
    {.name = "pmin", .get = [](const Ieeeg1& p) { return p.pmin; }},
    {.name = "t4", .get = [](const Ieeeg1& p) { return p.t4; }},
    {.name = "k1", .get = [](const Ieeeg1& p) { return p.k1; }},
    {.name = "t5", .get = [](const Ieeeg1& p) { return p.t5.value_or(0.0); }},
    {.name = "k3", .get = [](const Ieeeg1& p) { return p.k3.value_or(0.0); }},
    {.name = "t6", .get = [](const Ieeeg1& p) { return p.t6.value_or(0.0); }},
    {.name = "k5", .get = [](const Ieeeg1& p) { return p.k5.value_or(0.0); }},
    {.name = "t7", .get = [](const Ieeeg1& p) { return p.t7.value_or(0.0); }},
    {.name = "k7", .get = [](const Ieeeg1& p) { return p.k7.value_or(0.0); }},
}};

constexpr std::array<FieldDecl<Tgov5>, 44> tgov5_fields {{
    {.name = "k", .get = [](const Tgov5& p) { return p.k; }},
    {.name = "t1", .get = [](const Tgov5& p) { return p.t1; }},
    {.name = "t2", .get = [](const Tgov5& p) { return p.t2; }},
    {.name = "t3", .get = [](const Tgov5& p) { return p.t3; }},
    {.name = "uo", .get = [](const Tgov5& p) { return p.uo; }},
    {.name = "uc", .get = [](const Tgov5& p) { return p.uc; }},
    {.name = "vmax", .get = [](const Tgov5& p) { return p.vmax; }},
    {.name = "vmin", .get = [](const Tgov5& p) { return p.vmin; }},
    {.name = "t4", .get = [](const Tgov5& p) { return p.t4; }},
    {.name = "k1", .get = [](const Tgov5& p) { return p.k1; }},
    {.name = "t5", .get = [](const Tgov5& p) { return p.t5.value_or(0.0); }},
    {.name = "k3", .get = [](const Tgov5& p) { return p.k3.value_or(0.0); }},
    {.name = "t6", .get = [](const Tgov5& p) { return p.t6.value_or(0.0); }},
    {.name = "k5", .get = [](const Tgov5& p) { return p.k5.value_or(0.0); }},
    {.name = "t7", .get = [](const Tgov5& p) { return p.t7.value_or(0.0); }},
    {.name = "k7", .get = [](const Tgov5& p) { return p.k7.value_or(0.0); }},
    {.name = "k9", .get = [](const Tgov5& p) { return p.k9; }},
    {.name = "k10", .get = [](const Tgov5& p) { return p.k10; }},
    {.name = "k11", .get = [](const Tgov5& p) { return p.k11; }},
    {.name = "k12", .get = [](const Tgov5& p) { return p.k12; }},
    {.name = "k13", .get = [](const Tgov5& p) { return p.k13; }},
    {.name = "k14", .get = [](const Tgov5& p) { return p.k14; }},
    {.name = "rmax", .get = [](const Tgov5& p) { return p.rmax; }},
    {.name = "rmin", .get = [](const Tgov5& p) { return p.rmin; }},
    {.name = "lmax", .get = [](const Tgov5& p) { return p.lmax; }},
    {.name = "lmin", .get = [](const Tgov5& p) { return p.lmin; }},
    {.name = "c1", .get = [](const Tgov5& p) { return p.c1; }},
    {.name = "c2", .get = [](const Tgov5& p) { return p.c2; }},
    {.name = "c3", .get = [](const Tgov5& p) { return p.c3; }},
    {.name = "b", .get = [](const Tgov5& p) { return p.b; }},
    {.name = "cb", .get = [](const Tgov5& p) { return p.cb; }},
    {.name = "ki", .get = [](const Tgov5& p) { return p.ki; }},
    {.name = "ti", .get = [](const Tgov5& p) { return p.ti; }},
    {.name = "tr", .get = [](const Tgov5& p) { return p.tr; }},
    {.name = "tr1", .get = [](const Tgov5& p) { return p.tr1; }},
    {.name = "cmax", .get = [](const Tgov5& p) { return p.cmax; }},
    {.name = "cmin", .get = [](const Tgov5& p) { return p.cmin; }},
    {.name = "td", .get = [](const Tgov5& p) { return p.td; }},
    {.name = "tf", .get = [](const Tgov5& p) { return p.tf; }},
    {.name = "tw", .get = [](const Tgov5& p) { return p.tw; }},
    {.name = "tmw", .get = [](const Tgov5& p) { return p.tmw; }},
    {.name = "kl", .get = [](const Tgov5& p) { return p.kl; }},
    {.name = "kmw", .get = [](const Tgov5& p) { return p.kmw; }},
    {.name = "dpe", .get = [](const Tgov5& p) { return p.dpe; }},
}};

constexpr std::array<FieldDecl<Reeca>, 49> reeca_fields {{
    {.name = "vdip", .get = [](const Reeca& p) { return p.vdip; }},
    {.name = "vup", .get = [](const Reeca& p) { return p.vup; }},
    {.name = "trv", .get = [](const Reeca& p) { return p.trv; }},
    {.name = "dbd1", .get = [](const Reeca& p) { return p.dbd1; }},
    {.name = "dbd2", .get = [](const Reeca& p) { return p.dbd2; }},
    {.name = "kqv", .get = [](const Reeca& p) { return p.kqv; }},
    {.name = "iqh1", .get = [](const Reeca& p) { return p.iqh1; }},
    {.name = "iql1", .get = [](const Reeca& p) { return p.iql1; }},
    {.name = "vref0", .get = [](const Reeca& p) { return p.vref0; }},
    {.name = "tp", .get = [](const Reeca& p) { return p.tp; }},
    {.name = "qmax", .get = [](const Reeca& p) { return p.qmax; }},
    {.name = "qmin", .get = [](const Reeca& p) { return p.qmin; }},
    {.name = "vmax", .get = [](const Reeca& p) { return p.vmax; }},
    {.name = "vmin", .get = [](const Reeca& p) { return p.vmin; }},
    {.name = "kqp", .get = [](const Reeca& p) { return p.kqp; }},
    {.name = "kqi", .get = [](const Reeca& p) { return p.kqi; }},
    {.name = "kvp", .get = [](const Reeca& p) { return p.kvp; }},
    {.name = "kvi", .get = [](const Reeca& p) { return p.kvi; }},
    {.name = "vref1", .get = [](const Reeca& p) { return p.vref1; }},
    {.name = "tiq", .get = [](const Reeca& p) { return p.tiq; }},
    {.name = "dpmax",
     .get = [](const Reeca& p) { return p.dpmax * reeca_rate_scale(p); }},
    {.name = "dpmin",
     .get = [](const Reeca& p) { return p.dpmin * reeca_rate_scale(p); }},
    {.name = "pmax", .get = [](const Reeca& p) { return p.pmax; }},
    {.name = "pmin", .get = [](const Reeca& p) { return p.pmin; }},
    {.name = "imax", .get = [](const Reeca& p) { return p.imax; }},
    {.name = "tpord", .get = [](const Reeca& p) { return p.tpord; }},
    {.name = "vq1", .get = [](const Reeca& p) { return p.vq1; }},
    {.name = "iq1", .get = [](const Reeca& p) { return p.iq1; }},
    {.name = "vq2", .get = [](const Reeca& p) { return p.vq2; }},
    {.name = "iq2", .get = [](const Reeca& p) { return p.iq2; }},
    {.name = "vq3", .get = [](const Reeca& p) { return p.vq3; }},
    {.name = "iq3", .get = [](const Reeca& p) { return p.iq3; }},
    {.name = "vq4", .get = [](const Reeca& p) { return p.vq4; }},
    {.name = "iq4", .get = [](const Reeca& p) { return p.iq4; }},
    {.name = "vp1", .get = [](const Reeca& p) { return p.vp1; }},
    {.name = "ip1", .get = [](const Reeca& p) { return p.ip1; }},
    {.name = "vp2", .get = [](const Reeca& p) { return p.vp2; }},
    {.name = "ip2", .get = [](const Reeca& p) { return p.ip2; }},
    {.name = "vp3", .get = [](const Reeca& p) { return p.vp3; }},
    {.name = "ip3", .get = [](const Reeca& p) { return p.ip3; }},
    {.name = "vp4", .get = [](const Reeca& p) { return p.vp4; }},
    {.name = "ip4", .get = [](const Reeca& p) { return p.ip4; }},
    {.name = "pfflag",
     .get = [](const Reeca& p)
     { return static_cast<double>(p.pfflag.value_or(0)); }},
    {.name = "vflag",
     .get = [](const Reeca& p)
     { return static_cast<double>(p.vflag.value_or(0)); }},
    {.name = "qflag",
     .get = [](const Reeca& p)
     { return static_cast<double>(p.qflag.value_or(0)); }},
    {.name = "pqflag",
     .get = [](const Reeca& p)
     { return static_cast<double>(p.pqflag.value_or(0)); }},
    {.name = "tpfilt",
     .get = [](const Reeca& p) { return p.tpfilt.value_or(0.02); }},
    {.name = "t_track",
     .get = [](const Reeca& p) { return p.t_track.value_or(3e-5); }},
    {.name = "exit_hyst",
     .get = [](const Reeca& p) { return p.exit_hyst.value_or(0.0); }},
}};

constexpr std::array<FieldDecl<Reecc>, 53> reecc_fields {{
    {.name = "vdip", .get = [](const Reecc& p) { return p.vdip; }},
    {.name = "vup", .get = [](const Reecc& p) { return p.vup; }},
    {.name = "trv", .get = [](const Reecc& p) { return p.trv; }},
    {.name = "dbd1", .get = [](const Reecc& p) { return p.dbd1; }},
    {.name = "dbd2", .get = [](const Reecc& p) { return p.dbd2; }},
    {.name = "kqv", .get = [](const Reecc& p) { return p.kqv; }},
    {.name = "iqh1", .get = [](const Reecc& p) { return p.iqh1; }},
    {.name = "iql1", .get = [](const Reecc& p) { return p.iql1; }},
    {.name = "vref0", .get = [](const Reecc& p) { return p.vref0; }},
    {.name = "tp", .get = [](const Reecc& p) { return p.tp; }},
    {.name = "qmax", .get = [](const Reecc& p) { return p.qmax; }},
    {.name = "qmin", .get = [](const Reecc& p) { return p.qmin; }},
    {.name = "vmax", .get = [](const Reecc& p) { return p.vmax; }},
    {.name = "vmin", .get = [](const Reecc& p) { return p.vmin; }},
    {.name = "kqp", .get = [](const Reecc& p) { return p.kqp; }},
    {.name = "kqi", .get = [](const Reecc& p) { return p.kqi; }},
    {.name = "kvp", .get = [](const Reecc& p) { return p.kvp; }},
    {.name = "kvi", .get = [](const Reecc& p) { return p.kvi; }},
    {.name = "vref1", .get = [](const Reecc& p) { return p.vref1; }},
    {.name = "tiq", .get = [](const Reecc& p) { return p.tiq; }},
    {.name = "dpmax",
     .get = [](const Reecc& p) { return p.dpmax * reecc_rate_scale(p); }},
    {.name = "dpmin",
     .get = [](const Reecc& p) { return p.dpmin * reecc_rate_scale(p); }},
    {.name = "pmax", .get = [](const Reecc& p) { return p.pmax; }},
    {.name = "pmin", .get = [](const Reecc& p) { return p.pmin; }},
    {.name = "imax", .get = [](const Reecc& p) { return p.imax; }},
    {.name = "tpord", .get = [](const Reecc& p) { return p.tpord; }},
    {.name = "vq1", .get = [](const Reecc& p) { return p.vq1; }},
    {.name = "iq1", .get = [](const Reecc& p) { return p.iq1; }},
    {.name = "vq2", .get = [](const Reecc& p) { return p.vq2; }},
    {.name = "iq2", .get = [](const Reecc& p) { return p.iq2; }},
    {.name = "vq3", .get = [](const Reecc& p) { return p.vq3; }},
    {.name = "iq3", .get = [](const Reecc& p) { return p.iq3; }},
    {.name = "vq4", .get = [](const Reecc& p) { return p.vq4; }},
    {.name = "iq4", .get = [](const Reecc& p) { return p.iq4; }},
    {.name = "vp1", .get = [](const Reecc& p) { return p.vp1; }},
    {.name = "ip1", .get = [](const Reecc& p) { return p.ip1; }},
    {.name = "vp2", .get = [](const Reecc& p) { return p.vp2; }},
    {.name = "ip2", .get = [](const Reecc& p) { return p.ip2; }},
    {.name = "vp3", .get = [](const Reecc& p) { return p.vp3; }},
    {.name = "ip3", .get = [](const Reecc& p) { return p.ip3; }},
    {.name = "vp4", .get = [](const Reecc& p) { return p.vp4; }},
    {.name = "ip4", .get = [](const Reecc& p) { return p.ip4; }},
    {.name = "pfflag",
     .get = [](const Reecc& p)
     { return static_cast<double>(p.pfflag.value_or(0)); }},
    {.name = "vflag",
     .get = [](const Reecc& p)
     { return static_cast<double>(p.vflag.value_or(0)); }},
    {.name = "qflag",
     .get = [](const Reecc& p)
     { return static_cast<double>(p.qflag.value_or(0)); }},
    {.name = "pqflag",
     .get = [](const Reecc& p)
     { return static_cast<double>(p.pqflag.value_or(0)); }},
    {.name = "tpfilt",
     .get = [](const Reecc& p) { return p.tpfilt.value_or(0.02); }},
    {.name = "t_track",
     .get = [](const Reecc& p) { return p.t_track.value_or(3e-5); }},
    {.name = "exit_hyst",
     .get = [](const Reecc& p) { return p.exit_hyst.value_or(0.0); }},
    {.name = "t", .get = [](const Reecc& p) { return p.t; }},
    {.name = "socini", .get = [](const Reecc& p) { return p.socini; }},
    {.name = "socmax", .get = [](const Reecc& p) { return p.socmax; }},
    {.name = "socmin", .get = [](const Reecc& p) { return p.socmin; }},
}};

constexpr std::array<FieldDecl<Reecd>, 83> reecd_fields {{
    {.name = "vdip", .get = [](const Reecd& p) { return p.vdip; }},
    {.name = "vup", .get = [](const Reecd& p) { return p.vup; }},
    {.name = "trv", .get = [](const Reecd& p) { return p.trv; }},
    {.name = "dbd1", .get = [](const Reecd& p) { return p.dbd1; }},
    {.name = "dbd2", .get = [](const Reecd& p) { return p.dbd2; }},
    {.name = "kqv", .get = [](const Reecd& p) { return p.kqv; }},
    {.name = "iqh1", .get = [](const Reecd& p) { return p.iqh1; }},
    {.name = "iql1", .get = [](const Reecd& p) { return p.iql1; }},
    {.name = "vref0", .get = [](const Reecd& p) { return p.vref0; }},
    {.name = "tp", .get = [](const Reecd& p) { return p.tp; }},
    {.name = "qmax", .get = [](const Reecd& p) { return p.qmax; }},
    {.name = "qmin", .get = [](const Reecd& p) { return p.qmin; }},
    {.name = "vmax", .get = [](const Reecd& p) { return p.vmax; }},
    {.name = "vmin", .get = [](const Reecd& p) { return p.vmin; }},
    {.name = "kqp", .get = [](const Reecd& p) { return p.kqp; }},
    {.name = "kqi", .get = [](const Reecd& p) { return p.kqi; }},
    {.name = "kvp", .get = [](const Reecd& p) { return p.kvp; }},
    {.name = "kvi", .get = [](const Reecd& p) { return p.kvi; }},
    {.name = "vref1", .get = [](const Reecd& p) { return p.vref1; }},
    {.name = "tiq", .get = [](const Reecd& p) { return p.tiq; }},
    {.name = "dpmax",
     .get = [](const Reecd& p) { return p.dpmax * reecd_rate_scale(p); }},
    {.name = "dpmin",
     .get = [](const Reecd& p) { return p.dpmin * reecd_rate_scale(p); }},
    {.name = "pmax", .get = [](const Reecd& p) { return p.pmax; }},
    {.name = "pmin", .get = [](const Reecd& p) { return p.pmin; }},
    {.name = "imax", .get = [](const Reecd& p) { return p.imax; }},
    {.name = "tpord", .get = [](const Reecd& p) { return p.tpord; }},
    {.name = "pfflag",
     .get = [](const Reecd& p)
     { return static_cast<double>(p.pfflag.value_or(0)); }},
    {.name = "vflag",
     .get = [](const Reecd& p)
     { return static_cast<double>(p.vflag.value_or(0)); }},
    {.name = "qflag",
     .get = [](const Reecd& p)
     { return static_cast<double>(p.qflag.value_or(0)); }},
    {.name = "pqflag",
     .get = [](const Reecd& p)
     { return static_cast<double>(p.pqflag.value_or(0)); }},
    {.name = "tpfilt",
     .get = [](const Reecd& p) { return p.tpfilt.value_or(0.02); }},
    {.name = "t_track",
     .get = [](const Reecd& p) { return p.t_track.value_or(3e-5); }},
    {.name = "exit_hyst",
     .get = [](const Reecd& p) { return p.exit_hyst.value_or(0.0); }},
    {.name = "vcmpflag",
     .get = [](const Reecd& p)
     { return static_cast<double>(p.vcmpflag.value_or(1)); }},
    {.name = "rc", .get = [](const Reecd& p) { return p.rc; }},
    {.name = "xc", .get = [](const Reecd& p) { return p.xc; }},
    {.name = "kc", .get = [](const Reecd& p) { return p.kc; }},
    {.name = "tr1", .get = [](const Reecd& p) { return p.tr1; }},
    {.name = "ke", .get = [](const Reecd& p) { return p.ke; }},
    {.name = "vblkl", .get = [](const Reecd& p) { return p.vblkl; }},
    {.name = "vblkh", .get = [](const Reecd& p) { return p.vblkh; }},
    {.name = "tblkdelay", .get = [](const Reecd& p) { return p.tblkdelay; }},
    // the 10-point VDL curves (vq/iq, vp/ip arrays) that the "=vdl"
    // table parameters are cut from: a derived name (points of VDL1),
    // not a scalar field of the contract
    {.name = "vdl",
     .get = [](const Reecd& p)
     { return static_cast<double>(std::min(p.vq.size(), p.iq.size())); },
     .derived = true},
    // the VDL points (reecd_vdl_at), named as PSS/E's Vq1..Ip10
    {.name = "vq1", .get = reecd_vdl_at<0, false, true>, .derived = true},
    {.name = "vq2", .get = reecd_vdl_at<1, false, true>, .derived = true},
    {.name = "vq3", .get = reecd_vdl_at<2, false, true>, .derived = true},
    {.name = "vq4", .get = reecd_vdl_at<3, false, true>, .derived = true},
    {.name = "vq5", .get = reecd_vdl_at<4, false, true>, .derived = true},
    {.name = "vq6", .get = reecd_vdl_at<5, false, true>, .derived = true},
    {.name = "vq7", .get = reecd_vdl_at<6, false, true>, .derived = true},
    {.name = "vq8", .get = reecd_vdl_at<7, false, true>, .derived = true},
    {.name = "vq9", .get = reecd_vdl_at<8, false, true>, .derived = true},
    {.name = "vq10", .get = reecd_vdl_at<9, false, true>, .derived = true},
    {.name = "iq1", .get = reecd_vdl_at<0, true, true>, .derived = true},
    {.name = "iq2", .get = reecd_vdl_at<1, true, true>, .derived = true},
    {.name = "iq3", .get = reecd_vdl_at<2, true, true>, .derived = true},
    {.name = "iq4", .get = reecd_vdl_at<3, true, true>, .derived = true},
    {.name = "iq5", .get = reecd_vdl_at<4, true, true>, .derived = true},
    {.name = "iq6", .get = reecd_vdl_at<5, true, true>, .derived = true},
    {.name = "iq7", .get = reecd_vdl_at<6, true, true>, .derived = true},
    {.name = "iq8", .get = reecd_vdl_at<7, true, true>, .derived = true},
    {.name = "iq9", .get = reecd_vdl_at<8, true, true>, .derived = true},
    {.name = "iq10", .get = reecd_vdl_at<9, true, true>, .derived = true},
    {.name = "vp1", .get = reecd_vdl_at<0, false, false>, .derived = true},
    {.name = "vp2", .get = reecd_vdl_at<1, false, false>, .derived = true},
    {.name = "vp3", .get = reecd_vdl_at<2, false, false>, .derived = true},
    {.name = "vp4", .get = reecd_vdl_at<3, false, false>, .derived = true},
    {.name = "vp5", .get = reecd_vdl_at<4, false, false>, .derived = true},
    {.name = "vp6", .get = reecd_vdl_at<5, false, false>, .derived = true},
    {.name = "vp7", .get = reecd_vdl_at<6, false, false>, .derived = true},
    {.name = "vp8", .get = reecd_vdl_at<7, false, false>, .derived = true},
    {.name = "vp9", .get = reecd_vdl_at<8, false, false>, .derived = true},
    {.name = "vp10", .get = reecd_vdl_at<9, false, false>, .derived = true},
    {.name = "ip1", .get = reecd_vdl_at<0, true, false>, .derived = true},
    {.name = "ip2", .get = reecd_vdl_at<1, true, false>, .derived = true},
    {.name = "ip3", .get = reecd_vdl_at<2, true, false>, .derived = true},
    {.name = "ip4", .get = reecd_vdl_at<3, true, false>, .derived = true},
    {.name = "ip5", .get = reecd_vdl_at<4, true, false>, .derived = true},
    {.name = "ip6", .get = reecd_vdl_at<5, true, false>, .derived = true},
    {.name = "ip7", .get = reecd_vdl_at<6, true, false>, .derived = true},
    {.name = "ip8", .get = reecd_vdl_at<7, true, false>, .derived = true},
    {.name = "ip9", .get = reecd_vdl_at<8, true, false>, .derived = true},
    {.name = "ip10", .get = reecd_vdl_at<9, true, false>, .derived = true},
}};

constexpr std::array<FieldDecl<Reecb>, 32> reecb_fields {{
    {.name = "vdip", .get = [](const Reecb& p) { return p.vdip; }},
    {.name = "vup", .get = [](const Reecb& p) { return p.vup; }},
    {.name = "trv", .get = [](const Reecb& p) { return p.trv; }},
    {.name = "dbd1", .get = [](const Reecb& p) { return p.dbd1; }},
    {.name = "dbd2", .get = [](const Reecb& p) { return p.dbd2; }},
    {.name = "kqv", .get = [](const Reecb& p) { return p.kqv; }},
    {.name = "iqh1", .get = [](const Reecb& p) { return p.iqh1; }},
    {.name = "iql1", .get = [](const Reecb& p) { return p.iql1; }},
    {.name = "vref0", .get = [](const Reecb& p) { return p.vref0; }},
    {.name = "tp", .get = [](const Reecb& p) { return p.tp; }},
    {.name = "qmax", .get = [](const Reecb& p) { return p.qmax; }},
    {.name = "qmin", .get = [](const Reecb& p) { return p.qmin; }},
    {.name = "vmax", .get = [](const Reecb& p) { return p.vmax; }},
    {.name = "vmin", .get = [](const Reecb& p) { return p.vmin; }},
    {.name = "kqp", .get = [](const Reecb& p) { return p.kqp; }},
    {.name = "kqi", .get = [](const Reecb& p) { return p.kqi; }},
    {.name = "kvp", .get = [](const Reecb& p) { return p.kvp; }},
    {.name = "kvi", .get = [](const Reecb& p) { return p.kvi; }},
    {.name = "tiq", .get = [](const Reecb& p) { return p.tiq; }},
    {.name = "dpmax",
     .get = [](const Reecb& p) { return p.dpmax * reecb_rate_scale(p); }},
    {.name = "dpmin",
     .get = [](const Reecb& p) { return p.dpmin * reecb_rate_scale(p); }},
    {.name = "pmax", .get = [](const Reecb& p) { return p.pmax; }},
    {.name = "pmin", .get = [](const Reecb& p) { return p.pmin; }},
    {.name = "imax", .get = [](const Reecb& p) { return p.imax; }},
    {.name = "tpord", .get = [](const Reecb& p) { return p.tpord; }},
    {.name = "pfflag",
     .get = [](const Reecb& p)
     { return static_cast<double>(p.pfflag.value_or(0)); }},
    {.name = "vflag",
     .get = [](const Reecb& p)
     { return static_cast<double>(p.vflag.value_or(0)); }},
    {.name = "qflag",
     .get = [](const Reecb& p)
     { return static_cast<double>(p.qflag.value_or(0)); }},
    {.name = "pqflag",
     .get = [](const Reecb& p)
     { return static_cast<double>(p.pqflag.value_or(0)); }},
    {.name = "tpfilt",
     .get = [](const Reecb& p) { return p.tpfilt.value_or(0.02); }},
    {.name = "t_track",
     .get = [](const Reecb& p) { return p.t_track.value_or(3e-5); }},
    {.name = "exit_hyst",
     .get = [](const Reecb& p) { return p.exit_hyst.value_or(0.0); }},
}};

constexpr std::array<FieldDecl<Esst1a>, 22> esst1a_fields {{
    {.name = "vos",
     .get = [](const Esst1a& p)
     { return static_cast<double>(p.vos.value_or(1)); }},
    {.name = "tr", .get = [](const Esst1a& p) { return p.tr; }},
    {.name = "vimax",
     .get = [](const Esst1a& p) { return p.vimax.value_or(99.0); }},
    {.name = "vimin",
     .get = [](const Esst1a& p) { return p.vimin.value_or(-99.0); }},
    {.name = "tc", .get = [](const Esst1a& p) { return p.tc; }},
    {.name = "tb", .get = [](const Esst1a& p) { return p.tb; }},
    {.name = "tc1", .get = [](const Esst1a& p) { return p.tc1.value_or(0.0); }},
    {.name = "tb1", .get = [](const Esst1a& p) { return p.tb1.value_or(0.0); }},
    {.name = "ka", .get = [](const Esst1a& p) { return p.ka; }},
    {.name = "ta", .get = [](const Esst1a& p) { return p.ta; }},
    {.name = "vamax",
     .get = [](const Esst1a& p) { return p.vamax.value_or(99.0); }},
    {.name = "vamin",
     .get = [](const Esst1a& p) { return p.vamin.value_or(-99.0); }},
    {.name = "vrmax", .get = [](const Esst1a& p) { return p.vrmax; }},
    {.name = "vrmin", .get = [](const Esst1a& p) { return p.vrmin; }},
    {.name = "kc", .get = [](const Esst1a& p) { return p.kc; }},
    {.name = "kf", .get = [](const Esst1a& p) { return p.kf; }},
    {.name = "tf", .get = [](const Esst1a& p) { return p.tf; }},
    {.name = "klr", .get = [](const Esst1a& p) { return p.klr.value_or(0.0); }},
    {.name = "ilr", .get = [](const Esst1a& p) { return p.ilr.value_or(0.0); }},
    {.name = "uel",
     .get = [](const Esst1a& p)
     { return static_cast<double>(p.uel.value_or(1)); }},
    {.name = "uel2_off", .get = esst1a_uel_off<2>, .derived = true},
    {.name = "uel3_off", .get = esst1a_uel_off<3>, .derived = true},
}};

constexpr std::array<FieldDecl<Esac8b>, 21> esac8b_fields {{
    {.name = "tr", .get = [](const Esac8b& p) { return p.tr; }},
    {.name = "kpr", .get = [](const Esac8b& p) { return p.kpr; }},
    {.name = "kir", .get = [](const Esac8b& p) { return p.kir; }},
    {.name = "kdr", .get = [](const Esac8b& p) { return p.kdr; }},
    {.name = "tdr", .get = [](const Esac8b& p) { return p.tdr; }},
    {.name = "vpidmax",
     .get = [](const Esac8b& p) { return p.vpidmax.value_or(k_esac8b_off); }},
    {.name = "vpidmin",
     .get = [](const Esac8b& p) { return p.vpidmin.value_or(-k_esac8b_off); }},
    {.name = "ka", .get = [](const Esac8b& p) { return p.ka; }},
    {.name = "ta", .get = [](const Esac8b& p) { return p.ta; }},
    {.name = "vrmax", .get = [](const Esac8b& p) { return p.vrmax; }},
    {.name = "vrmin", .get = [](const Esac8b& p) { return p.vrmin; }},
    {.name = "te", .get = [](const Esac8b& p) { return p.te; }},
    {.name = "kc", .get = [](const Esac8b& p) { return p.kc.value_or(0.0); }},
    {.name = "kd", .get = [](const Esac8b& p) { return p.kd.value_or(0.0); }},
    {.name = "ke", .get = [](const Esac8b& p) { return p.ke; }},
    {.name = "e1", .get = [](const Esac8b& p) { return p.e1.value_or(0.0); }},
    {.name = "se1", .get = [](const Esac8b& p) { return p.se1.value_or(0.0); }},
    {.name = "e2", .get = [](const Esac8b& p) { return p.e2.value_or(0.0); }},
    {.name = "se2", .get = [](const Esac8b& p) { return p.se2.value_or(0.0); }},
    {.name = "vfemax",
     .get = [](const Esac8b& p) { return p.vfemax.value_or(k_esac8b_off); }},
    {.name = "vemin",
     .get = [](const Esac8b& p) { return p.vemin.value_or(-k_esac8b_off); }},
}};

constexpr std::array<FieldDecl<Esdc1a>, 15> esdc1a_fields {{
    {.name = "tr", .get = [](const Esdc1a& p) { return p.tr; }},
    {.name = "ka", .get = [](const Esdc1a& p) { return p.ka; }},
    {.name = "ta", .get = [](const Esdc1a& p) { return p.ta; }},
    {.name = "tb", .get = [](const Esdc1a& p) { return p.tb; }},
    {.name = "tc", .get = [](const Esdc1a& p) { return p.tc; }},
    {.name = "vrmax", .get = [](const Esdc1a& p) { return p.vrmax; }},
    {.name = "vrmin", .get = [](const Esdc1a& p) { return p.vrmin; }},
    {.name = "ke", .get = [](const Esdc1a& p) { return p.ke; }},
    {.name = "te", .get = [](const Esdc1a& p) { return p.te; }},
    {.name = "kf", .get = [](const Esdc1a& p) { return p.kf; }},
    {.name = "tf1", .get = [](const Esdc1a& p) { return p.tf1; }},
    {.name = "e1", .get = [](const Esdc1a& p) { return p.e1.value_or(0.0); }},
    {.name = "se1", .get = [](const Esdc1a& p) { return p.se1.value_or(0.0); }},
    {.name = "e2", .get = [](const Esdc1a& p) { return p.e2.value_or(0.0); }},
    {.name = "se2", .get = [](const Esdc1a& p) { return p.se2.value_or(0.0); }},
}};

constexpr std::array<FieldDecl<Ieeex1>, 15> ieeex1_fields {{
    {.name = "tr", .get = [](const Ieeex1& p) { return p.tr; }},
    {.name = "ka", .get = [](const Ieeex1& p) { return p.ka; }},
    {.name = "ta", .get = [](const Ieeex1& p) { return p.ta; }},
    {.name = "tb", .get = [](const Ieeex1& p) { return p.tb; }},
    {.name = "tc", .get = [](const Ieeex1& p) { return p.tc; }},
    {.name = "vrmax", .get = [](const Ieeex1& p) { return p.vrmax; }},
    {.name = "vrmin", .get = [](const Ieeex1& p) { return p.vrmin; }},
    {.name = "ke", .get = [](const Ieeex1& p) { return p.ke; }},
    {.name = "te", .get = [](const Ieeex1& p) { return p.te; }},
    {.name = "kf", .get = [](const Ieeex1& p) { return p.kf; }},
    {.name = "tf", .get = [](const Ieeex1& p) { return p.tf; }},
    {.name = "e1", .get = [](const Ieeex1& p) { return p.e1.value_or(0.0); }},
    {.name = "se1", .get = [](const Ieeex1& p) { return p.se1.value_or(0.0); }},
    {.name = "e2", .get = [](const Ieeex1& p) { return p.e2.value_or(0.0); }},
    {.name = "se2", .get = [](const Ieeex1& p) { return p.se2.value_or(0.0); }},
}};

constexpr std::array<FieldDecl<Esdc4b>, 18> esdc4b_fields {{
    {.name = "tr", .get = [](const Esdc4b& p) { return p.tr; }},
    {.name = "kpr", .get = [](const Esdc4b& p) { return p.kpr; }},
    {.name = "kir", .get = [](const Esdc4b& p) { return p.kir; }},
    {.name = "kdr", .get = [](const Esdc4b& p) { return p.kdr; }},
    {.name = "tdr", .get = [](const Esdc4b& p) { return p.tdr; }},
    {.name = "vrmax", .get = [](const Esdc4b& p) { return p.vrmax; }},
    {.name = "vrmin", .get = [](const Esdc4b& p) { return p.vrmin; }},
    {.name = "ka", .get = [](const Esdc4b& p) { return p.ka; }},
    {.name = "ta", .get = [](const Esdc4b& p) { return p.ta; }},
    {.name = "ke", .get = [](const Esdc4b& p) { return p.ke; }},
    {.name = "te", .get = [](const Esdc4b& p) { return p.te; }},
    {.name = "kf", .get = [](const Esdc4b& p) { return p.kf; }},
    {.name = "tf", .get = [](const Esdc4b& p) { return p.tf; }},
    {.name = "e1", .get = [](const Esdc4b& p) { return p.e1.value_or(0.0); }},
    {.name = "se1", .get = [](const Esdc4b& p) { return p.se1.value_or(0.0); }},
    {.name = "e2", .get = [](const Esdc4b& p) { return p.e2.value_or(0.0); }},
    {.name = "se2", .get = [](const Esdc4b& p) { return p.se2.value_or(0.0); }},
    {.name = "vemin",
     .get = [](const Esdc4b& p) { return p.vemin.value_or(0.0); }},
}};

constexpr std::array<FieldDecl<Esac1a>, 19> esac1a_fields {{
    {.name = "tr", .get = [](const Esac1a& p) { return p.tr; }},
    {.name = "tb", .get = [](const Esac1a& p) { return p.tb; }},
    {.name = "tc", .get = [](const Esac1a& p) { return p.tc; }},
    {.name = "ka", .get = [](const Esac1a& p) { return p.ka; }},
    {.name = "ta", .get = [](const Esac1a& p) { return p.ta; }},
    {.name = "vamax", .get = [](const Esac1a& p) { return p.vamax; }},
    {.name = "vamin", .get = [](const Esac1a& p) { return p.vamin; }},
    {.name = "te", .get = [](const Esac1a& p) { return p.te; }},
    {.name = "kf", .get = [](const Esac1a& p) { return p.kf; }},
    {.name = "tf", .get = [](const Esac1a& p) { return p.tf; }},
    {.name = "kc", .get = [](const Esac1a& p) { return p.kc; }},
    {.name = "kd", .get = [](const Esac1a& p) { return p.kd; }},
    {.name = "ke", .get = [](const Esac1a& p) { return p.ke; }},
    {.name = "e1", .get = [](const Esac1a& p) { return p.e1.value_or(0.0); }},
    {.name = "se1", .get = [](const Esac1a& p) { return p.se1.value_or(0.0); }},
    {.name = "e2", .get = [](const Esac1a& p) { return p.e2.value_or(0.0); }},
    {.name = "se2", .get = [](const Esac1a& p) { return p.se2.value_or(0.0); }},
    {.name = "vrmax", .get = [](const Esac1a& p) { return p.vrmax; }},
    {.name = "vrmin", .get = [](const Esac1a& p) { return p.vrmin; }},
}};

constexpr std::array<FieldDecl<Exac1>, 17> exac1_fields {{
    {.name = "tr", .get = [](const Exac1& p) { return p.tr; }},
    {.name = "tb", .get = [](const Exac1& p) { return p.tb; }},
    {.name = "tc", .get = [](const Exac1& p) { return p.tc; }},
    {.name = "ka", .get = [](const Exac1& p) { return p.ka; }},
    {.name = "ta", .get = [](const Exac1& p) { return p.ta; }},
    {.name = "vrmax", .get = [](const Exac1& p) { return p.vrmax; }},
    {.name = "vrmin", .get = [](const Exac1& p) { return p.vrmin; }},
    {.name = "te", .get = [](const Exac1& p) { return p.te; }},
    {.name = "kf", .get = [](const Exac1& p) { return p.kf; }},
    {.name = "tf", .get = [](const Exac1& p) { return p.tf; }},
    {.name = "kc", .get = [](const Exac1& p) { return p.kc; }},
    {.name = "kd", .get = [](const Exac1& p) { return p.kd; }},
    {.name = "ke", .get = [](const Exac1& p) { return p.ke; }},
    {.name = "e1", .get = [](const Exac1& p) { return p.e1.value_or(0.0); }},
    {.name = "se1", .get = [](const Exac1& p) { return p.se1.value_or(0.0); }},
    {.name = "e2", .get = [](const Exac1& p) { return p.e2.value_or(0.0); }},
    {.name = "se2", .get = [](const Exac1& p) { return p.se2.value_or(0.0); }},
}};

constexpr std::array<FieldDecl<Exac2>, 23> exac2_fields {{
    {.name = "tr", .get = [](const Exac2& p) { return p.tr; }},
    {.name = "tb", .get = [](const Exac2& p) { return p.tb; }},
    {.name = "tc", .get = [](const Exac2& p) { return p.tc; }},
    {.name = "ka", .get = [](const Exac2& p) { return p.ka; }},
    {.name = "ta", .get = [](const Exac2& p) { return p.ta; }},
    {.name = "vamax", .get = [](const Exac2& p) { return p.vamax; }},
    {.name = "vamin", .get = [](const Exac2& p) { return p.vamin; }},
    {.name = "kb", .get = [](const Exac2& p) { return p.kb; }},
    {.name = "vrmax", .get = [](const Exac2& p) { return p.vrmax; }},
    {.name = "vrmin", .get = [](const Exac2& p) { return p.vrmin; }},
    {.name = "te", .get = [](const Exac2& p) { return p.te; }},
    {.name = "kl", .get = [](const Exac2& p) { return p.kl; }},
    {.name = "kh", .get = [](const Exac2& p) { return p.kh; }},
    {.name = "kf", .get = [](const Exac2& p) { return p.kf; }},
    {.name = "tf", .get = [](const Exac2& p) { return p.tf; }},
    {.name = "kc", .get = [](const Exac2& p) { return p.kc; }},
    {.name = "kd", .get = [](const Exac2& p) { return p.kd; }},
    {.name = "ke", .get = [](const Exac2& p) { return p.ke; }},
    {.name = "vlr", .get = [](const Exac2& p) { return p.vlr; }},
    {.name = "e1", .get = [](const Exac2& p) { return p.e1.value_or(0.0); }},
    {.name = "se1", .get = [](const Exac2& p) { return p.se1.value_or(0.0); }},
    {.name = "e2", .get = [](const Exac2& p) { return p.e2.value_or(0.0); }},
    {.name = "se2", .get = [](const Exac2& p) { return p.se2.value_or(0.0); }},
}};

constexpr std::array<FieldDecl<Scrx>, 8> scrx_fields {{
    {.name = "ta_tb", .get = [](const Scrx& p) { return p.ta_tb; }},
    {.name = "tb", .get = [](const Scrx& p) { return p.tb; }},
    {.name = "k", .get = [](const Scrx& p) { return p.k; }},
    {.name = "te", .get = [](const Scrx& p) { return p.te; }},
    {.name = "emin", .get = [](const Scrx& p) { return p.emin; }},
    {.name = "emax", .get = [](const Scrx& p) { return p.emax; }},
    {.name = "cswitch",
     .get = [](const Scrx& p)
     { return static_cast<double>(p.cswitch.value_or(0)); }},
    {.name = "rc_rfd",
     .get = [](const Scrx& p) { return p.rc_rfd.value_or(0.0); }},
}};

constexpr std::array<FieldDecl<Gast>, 9> gast_fields {{
    {.name = "r", .get = [](const Gast& p) { return p.r; }},
    {.name = "t1", .get = [](const Gast& p) { return p.t1; }},
    {.name = "t2", .get = [](const Gast& p) { return p.t2; }},
    {.name = "t3", .get = [](const Gast& p) { return p.t3; }},
    {.name = "at", .get = [](const Gast& p) { return p.at; }},
    {.name = "kt", .get = [](const Gast& p) { return p.kt; }},
    {.name = "vmax", .get = [](const Gast& p) { return p.vmax; }},
    {.name = "vmin", .get = [](const Gast& p) { return p.vmin; }},
    {.name = "dturb", .get = [](const Gast& p) { return p.dturb; }},
}};

constexpr std::array<FieldDecl<Pss1a>, 15> pss1a_fields {{
    {.name = "ics",
     .get = [](const Pss1a& p)
     { return static_cast<double>(p.ics.value_or(1)); }},
    {.name = "a1", .get = [](const Pss1a& p) { return p.a1; }},
    {.name = "a2", .get = [](const Pss1a& p) { return p.a2; }},
    {.name = "t1", .get = [](const Pss1a& p) { return p.t1; }},
    {.name = "t2", .get = [](const Pss1a& p) { return p.t2; }},
    {.name = "t3", .get = [](const Pss1a& p) { return p.t3; }},
    {.name = "t4", .get = [](const Pss1a& p) { return p.t4; }},
    {.name = "t5", .get = [](const Pss1a& p) { return p.t5; }},
    {.name = "t6", .get = [](const Pss1a& p) { return p.t6; }},
    {.name = "ks", .get = [](const Pss1a& p) { return p.ks; }},
    {.name = "vstmax", .get = [](const Pss1a& p) { return p.vstmax; }},
    {.name = "vstmin", .get = [](const Pss1a& p) { return p.vstmin; }},
    {.name = "vcu", .get = [](const Pss1a& p) { return p.vcu.value_or(0.0); }},
    {.name = "vcl", .get = [](const Pss1a& p) { return p.vcl.value_or(0.0); }},
    {.name = "ib",
     .get = [](const Pss1a& p)
     { return static_cast<double>(p.ib.value_or(0)); }},
}};

constexpr std::array<FieldDecl<Oel2c>, 40> oel2c_fields {{
    {.name = "position",
     .get = [](const Oel2c& p)
     { return static_cast<double>(p.position.value_or(1)); }},
    {.name = "kscale", .get = [](const Oel2c& p) { return p.kscale; }},
    {.name = "troel", .get = [](const Oel2c& p) { return p.troel; }},
    {.name = "kact", .get = [](const Oel2c& p) { return p.kact; }},
    {.name = "itfpu", .get = [](const Oel2c& p) { return p.itfpu; }},
    {.name = "iinst", .get = [](const Oel2c& p) { return p.iinst; }},
    {.name = "ilim", .get = [](const Oel2c& p) { return p.ilim; }},
    {.name = "ireset",
     .get = [](const Oel2c& p) { return p.ireset.value_or(0.0); }},
    {.name = "c1", .get = [](const Oel2c& p) { return p.c1; }},
    {.name = "k1", .get = [](const Oel2c& p) { return p.k1; }},
    {.name = "c2", .get = [](const Oel2c& p) { return p.c2; }},
    {.name = "k2", .get = [](const Oel2c& p) { return p.k2; }},
    {.name = "vinvmax", .get = [](const Oel2c& p) { return p.vinvmax; }},
    {.name = "vinvmin", .get = [](const Oel2c& p) { return p.vinvmin; }},
    {.name = "fixedru", .get = [](const Oel2c& p) { return p.fixedru; }},
    {.name = "fixedrd", .get = [](const Oel2c& p) { return p.fixedrd; }},
    {.name = "tfcl", .get = [](const Oel2c& p) { return p.tfcl; }},
    {.name = "tmax", .get = [](const Oel2c& p) { return p.tmax; }},
    {.name = "tmin", .get = [](const Oel2c& p) { return p.tmin; }},
    {.name = "kfb", .get = [](const Oel2c& p) { return p.kfb; }},
    {.name = "krd", .get = [](const Oel2c& p) { return p.krd; }},
    {.name = "kru", .get = [](const Oel2c& p) { return p.kru; }},
    {.name = "kzru", .get = [](const Oel2c& p) { return p.kzru; }},
    {.name = "sw1", .get = oel2c_sw1},
    {.name = "taoel", .get = [](const Oel2c& p) { return p.taoel; }},
    {.name = "kpoel", .get = [](const Oel2c& p) { return p.kpoel; }},
    {.name = "kioel", .get = [](const Oel2c& p) { return p.kioel; }},
    {.name = "kdoel", .get = [](const Oel2c& p) { return p.kdoel; }},
    {.name = "tdoel", .get = [](const Oel2c& p) { return p.tdoel; }},
    {.name = "voelmax1", .get = [](const Oel2c& p) { return p.voelmax1; }},
    {.name = "voelmin1", .get = [](const Oel2c& p) { return p.voelmin1; }},
    {.name = "voelmax2", .get = [](const Oel2c& p) { return p.voelmax2; }},
    {.name = "voelmin2", .get = [](const Oel2c& p) { return p.voelmin2; }},
    {.name = "voelmax3", .get = [](const Oel2c& p) { return p.voelmax3; }},
    {.name = "voelmin3", .get = [](const Oel2c& p) { return p.voelmin3; }},
    {.name = "tc1oel", .get = [](const Oel2c& p) { return p.tc1oel; }},
    {.name = "tb1oel", .get = [](const Oel2c& p) { return p.tb1oel; }},
    {.name = "tc2oel", .get = [](const Oel2c& p) { return p.tc2oel; }},
    {.name = "tb2oel", .get = [](const Oel2c& p) { return p.tb2oel; }},
    {.name = "g_off", .get = lim_gate_off<Oel2c>, .derived = true},
}};

constexpr std::array<FieldDecl<Uel1>, 15> uel1_fields {{
    {.name = "position",
     .get = [](const Uel1& p)
     { return static_cast<double>(p.position.value_or(1)); }},
    {.name = "kuc", .get = [](const Uel1& p) { return p.kuc; }},
    {.name = "kur", .get = [](const Uel1& p) { return p.kur; }},
    {.name = "vucmax", .get = [](const Uel1& p) { return p.vucmax; }},
    {.name = "vurmax", .get = [](const Uel1& p) { return p.vurmax; }},
    {.name = "kuf", .get = [](const Uel1& p) { return p.kuf.value_or(0.0); }},
    {.name = "kul", .get = [](const Uel1& p) { return p.kul; }},
    {.name = "kui", .get = [](const Uel1& p) { return p.kui; }},
    {.name = "vuimax", .get = [](const Uel1& p) { return p.vuimax; }},
    {.name = "vuimin", .get = [](const Uel1& p) { return p.vuimin; }},
    {.name = "tu1", .get = [](const Uel1& p) { return p.tu1; }},
    {.name = "tu2", .get = [](const Uel1& p) { return p.tu2; }},
    {.name = "tu3", .get = [](const Uel1& p) { return p.tu3; }},
    {.name = "tu4", .get = [](const Uel1& p) { return p.tu4; }},
    {.name = "g_off", .get = lim_gate_off_neg<Uel1>, .derived = true},
}};

constexpr std::array<FieldDecl<Uel2c>, 41> uel2c_fields {{
    {.name = "position",
     .get = [](const Uel2c& p)
     { return static_cast<double>(p.position.value_or(1)); }},
    {.name = "tuv", .get = [](const Uel2c& p) { return p.tuv; }},
    {.name = "vbias", .get = [](const Uel2c& p) { return p.vbias; }},
    {.name = "k1", .get = [](const Uel2c& p) { return p.k1; }},
    {.name = "k2", .get = [](const Uel2c& p) { return p.k2; }},
    {.name = "tup", .get = [](const Uel2c& p) { return p.tup; }},
    {.name = "tuq", .get = [](const Uel2c& p) { return p.tuq; }},
    {.name = "tqref", .get = [](const Uel2c& p) { return p.tqref; }},
    {.name = "kuf", .get = [](const Uel2c& p) { return p.kuf.value_or(0.0); }},
    {.name = "kfb", .get = [](const Uel2c& p) { return p.kfb.value_or(0.0); }},
    {.name = "sw1",
     .get = [](const Uel2c& p)
     { return static_cast<double>(p.sw1.value_or(0)); }},
    {.name = "kfix", .get = [](const Uel2c& p) { return p.kfix; }},
    {.name = "tadj", .get = [](const Uel2c& p) { return p.tadj; }},
    {.name = "xq", .get = [](const Uel2c& p) { return p.xq; }},
    {.name = "kul", .get = [](const Uel2c& p) { return p.kul; }},
    {.name = "kui", .get = [](const Uel2c& p) { return p.kui; }},
    {.name = "vuimax", .get = [](const Uel2c& p) { return p.vuimax; }},
    {.name = "vuimin", .get = [](const Uel2c& p) { return p.vuimin; }},
    {.name = "tu1", .get = [](const Uel2c& p) { return p.tu1; }},
    {.name = "tu2", .get = [](const Uel2c& p) { return p.tu2; }},
    {.name = "tu3", .get = [](const Uel2c& p) { return p.tu3; }},
    {.name = "tu4", .get = [](const Uel2c& p) { return p.tu4; }},
    {.name = "vuelmax1", .get = [](const Uel2c& p) { return p.vuelmax1; }},
    {.name = "vuelmin1", .get = [](const Uel2c& p) { return p.vuelmin1; }},
    {.name = "vuelmax2", .get = [](const Uel2c& p) { return p.vuelmax2; }},
    {.name = "vuelmin2", .get = [](const Uel2c& p) { return p.vuelmin2; }},
    {.name = "p1", .get = uel2c_pt<0, false>},
    {.name = "q1", .get = uel2c_pt<0, true>},
    {.name = "p2", .get = uel2c_pt<1, false>},
    {.name = "q2", .get = uel2c_pt<1, true>},
    {.name = "p3", .get = uel2c_pt<2, false>},
    {.name = "q3", .get = uel2c_pt<2, true>},
    {.name = "p4", .get = uel2c_pt<3, false>},
    {.name = "q4", .get = uel2c_pt<3, true>},
    {.name = "p5", .get = uel2c_pt<4, false>},
    {.name = "q5", .get = uel2c_pt<4, true>},
    {.name = "p6", .get = uel2c_pt<5, false>},
    {.name = "q6", .get = uel2c_pt<5, true>},
    {.name = "p7", .get = uel2c_pt<6, false>},
    {.name = "q7", .get = uel2c_pt<6, true>},
    {.name = "g_off", .get = lim_gate_off_neg<Uel2c>, .derived = true},
}};

constexpr std::array<FieldDecl<Scl1c>, 17> scl1c_fields {{
    {.name = "position",
     .get = [](const Scl1c& p)
     { return static_cast<double>(p.position.value_or(1)); }},
    {.name = "isclim", .get = [](const Scl1c& p) { return p.isclim; }},
    {.name = "k", .get = [](const Scl1c& p) { return p.k; }},
    {.name = "iqmin", .get = [](const Scl1c& p) { return p.iqmin; }},
    {.name = "vscldb", .get = [](const Scl1c& p) { return p.vscldb; }},
    {.name = "sw1",
     .get = [](const Scl1c& p)
     { return static_cast<double>(p.sw1.value_or(0)); }},
    {.name = "sw2",
     .get = [](const Scl1c& p)
     { return static_cast<double>(p.sw2.value_or(0)); }},
    {.name = "tdscl", .get = [](const Scl1c& p) { return p.tdscl; }},
    {.name = "tinv", .get = [](const Scl1c& p) { return p.tinv; }},
    {.name = "tit", .get = [](const Scl1c& p) { return p.tit; }},
    {.name = "tqscl", .get = [](const Scl1c& p) { return p.tqscl; }},
    {.name = "kpoex", .get = [](const Scl1c& p) { return p.kpoex; }},
    {.name = "kioex", .get = [](const Scl1c& p) { return p.kioex; }},
    {.name = "kpuex", .get = [](const Scl1c& p) { return p.kpuex; }},
    {.name = "kiuex", .get = [](const Scl1c& p) { return p.kiuex; }},
    {.name = "vsclmax", .get = [](const Scl1c& p) { return p.vsclmax; }},
    {.name = "vsclmin", .get = [](const Scl1c& p) { return p.vsclmin; }},
}};

// ---- the models as data ---------------------------------------------------
//
// The 32 controller models (all but REPC_A) live in the bundled model
// library (library/models/<Package>/<model>.json,
// docs/models-json.md); the engine loads the tree by default
// (model_library.hpp) and the rows below build their devices from it.
// What stays here per model: the FieldDecl table (the CON registry the
// records resolve through), the GUI-only parameter annotations the
// models.json does not carry (ParamUse::gui), and the registry row.
// REPC_A keeps its compiled table: its native hooks (fanout /
// init_finish) are not data yet.

/// A GUI parameter annotation of a block: what the schema of a library
/// model adds (a ParamUse::gui parameter the models.json does not
/// carry) or hides (a ParamUse::engine parameter the GUI never showed,
/// e.g. the lead-lag ratio the time constants already document).
struct GuiParamAnnot
{
  std::string_view block {};
  std::string_view name {};
  std::string_view text {};  ///< empty when hide
  bool hide {false};
};

constexpr std::array<GuiParamAnnot, 2> sexs_gui_params {{{"leadlag", "t1", "=ta_tb*tb", false},
                                                          {"leadlag", "ratio", "", true}}};
constexpr std::array<GuiParamAnnot, 2> tgov1_gui_params {{{"droop", "k", "=1/r", false},
                                                           {"droop", "den", "", true}}};
constexpr std::array<GuiParamAnnot, 2> scrx_gui_params {{{"ll", "t1", "=ta_tb*tb", false},
                                                          {"ll", "ratio", "", true}}};
constexpr std::array<GuiParamAnnot, 2> gast_gui_params {{{"droop", "k", "=1/r", false},
                                                          {"droop", "den", "", true}}};

/// The schema text of a runtime parameter (a CON name, "=<expr>", or
/// the shortest round-trip of a literal).
std::string schema_param_text(const RuntimeParam& p)
{
  switch (p.kind) {
    case RuntimeParam::Kind::con:
      return p.con;
    case RuntimeParam::Kind::expr:
      return std::format("={}", p.con);
    case RuntimeParam::Kind::literal:
      return std::format("{}", p.value);
  }
  return {};
}

/// GUI view of a bundled model: describe_runtime_graph over the loaded
/// RuntimeGraph (the runtime mirror of describe_graph), plus the
/// GuiParamAnnot merge.  nullopt: the model is not in the library (or
/// the library failed to load).
std::optional<SchemaBlockGraph> describe_runtime_graph(
    std::string_view model,
    std::span<const GuiParamAnnot> gui)
{
  auto lib = bundled_library();
  if (!lib) {
    return std::nullopt;
  }
  const auto* g = (*lib)->find(model);
  if (g == nullptr) {
    return std::nullopt;
  }
  SchemaBlockGraph s {.version = 1, .reference = Name {g->reference}};
  const auto signal = [](const RuntimeSignal& d, bool input)
  {
    SchemaSignal x {.id = Name {d.id}};
    if (!d.label.empty()) {
      x.label = Name {d.label};
    }
    if (!d.unit.empty()) {
      x.unit = Name {d.unit};
    }
    (input ? x.source : x.sink) = Name {d.endpoint};
    if (d.optional) {
      x.optional = true;
    }
    if (d.init_fallback) {
      x.init_fallback = true;
    }
    if (d.has_param) {
      x.param = Name {schema_param_text(d.param)};
    }
    if (!d.bus.empty()) {
      x.bus = Name {d.bus};
    }
    if (!d.branch.empty()) {
      x.branch = Name {d.branch};
    }
    if (!d.select.empty()) {
      x.select = Name {d.select};
      std::map<Name, Name> ch;
      for (std::size_t k = 0; k < d.choices.size(); ++k) {
        if (!d.choices[k].empty()) {
          ch.emplace(std::to_string(k + 1), Name {d.choices[k]});
        }
      }
      x.choices = std::move(ch);
    }
    return x;
  };
  for (const auto& d : g->inputs) {
    s.inputs.push_back(signal(d, true));
  }
  for (const auto& d : g->outputs) {
    s.outputs.push_back(signal(d, false));
  }
  for (const auto& b : g->blocks) {
    SchemaBlock x {
        .id = Name {b.id},
        .type = Name {kernel_info(b.kernel).gui_type},
    };
    if (!b.label.empty()) {
      x.label = Name {b.label};
    }
    if (b.kernel == Kernel::sum) {
      x.signs = Name {b.signs};
      Array<Name> ins(b.signs.size());
      for (const auto& e : g->edges) {
        const auto p = graph_detail::split_port(e.to);
        if (p.block == b.id) {
          const int k = graph_detail::port_index(p.port);
          ins[static_cast<std::size_t>(k)] = Name {e.from};
        }
      }
      x.inputs = std::move(ins);
    }
    for (const auto& [name, param] : b.params) {
      x.params.emplace(Name {name}, Name {schema_param_text(param)});
    }
    for (const auto& a : gui) {
      if (a.block == b.id) {
        if (a.hide) {
          x.params.erase(Name {a.name});
        } else {
          x.params.emplace(Name {a.name}, Name {a.text});
        }
      }
    }
    if (b.limit != LimitKind::none) {
      x.limits = SchemaBlockLimits {
          .min = Name {schema_param_text(*b.lim_min)},
          .max = Name {schema_param_text(*b.lim_max)},
          .kind = Name {to_string(b.limit)},
      };
    }
    if (!b.state.empty()) {
      x.state = Name {b.state};
    }
    s.blocks.push_back(std::move(x));
  }
  for (const auto& e : g->edges) {
    SchemaEdge x {.from = Name {e.from}, .to = Name {e.to}};
    if (!e.state.empty()) {
      x.state = Name {e.state};
    }
    s.edges.push_back(std::move(x));
  }
  return s;
}

/// ModelKind::graph_problems of a bundled model (the runtime mirror of
/// the compile-time check; empty when the library is not loadable — the
/// build reports that itself).
std::vector<std::string> runtime_problems_of(std::string_view model)
{
  std::vector<std::string> out;
  auto lib = bundled_library();
  if (!lib) {
    out.push_back(lib.error());
    return out;
  }
  const auto* g = (*lib)->find(model);
  if (g == nullptr) {
    out.push_back(std::format("model '{}' is not in the bundled library",
                              model));
    return out;
  }
  visit_runtime_graph_problems(
      *g,
      [&out, g](std::string_view what, std::string_view where)
      { out.push_back(std::format("{}: {}: '{}'", g->model, what, where)); });
  return out;
}

/// ModelKind::field_names straight from the FieldDecl table (the CON
/// registry of the record; the tables stay when the graph moves out).
template<class P, std::size_t N>
std::vector<std::string_view> field_names_of(
    const std::array<FieldDecl<P>, N>& fields,
    bool with_derived = false)
{
  std::vector<std::string_view> out;
  out.reserve(fields.size());
  for (const auto& f : fields) {
    if (with_derived || !f.derived) {
      out.push_back(f.name);
    }
  }
  return out;
}

/// ModelKind::model_json of a bundled model: the raw file definition
/// (layout and meta included).  A missing model leaves `out` empty; the
/// build / the schema would have failed before this is read.
void copy_library_def(std::string_view model, JsonModelDef& out)
{
  if (const auto* def = library_model_def(model)) {
    out = *def;
  }
}

/// One BlockDiagramDae per record, compiled from the bundled library.
template<class P, std::size_t N>
std::expected<void, std::string> build_json_devices(
    std::string_view model,
    ModelRole role,
    const std::array<FieldDecl<P>, N>& fields,
    const std::vector<P>& records,
    ControllerBuild& cb)
{
  auto lib = bundled_library();
  if (!lib) {
    return std::unexpected(lib.error());
  }
  const auto* g = (*lib)->find(model);
  if (g == nullptr) {
    return std::unexpected(std::format(
        "model '{}' is not in the bundled library", model));
  }
  for (const auto& p : records) {
    auto src = bound_source(g->target, p.generator, p.name, cb);
    if (!src) {
      return std::unexpected(src.error());
    }
    auto cg = (*lib)->compile(
        model, FieldTableResolver<P> {std::span {fields}, p});
    if (!cg) {
      return std::unexpected(std::format(
          "{} '{}': {}", cg_upper(model), p.name, cg.error()));
    }
    if (auto r = resolve_buses(*cg, cb.bus_index); !r) {
      return std::unexpected(
          std::format("{} '{}': {}", cg_upper(model), p.name, r.error()));
    }
    if (auto r = resolve_branches(*cg, cb.branch_index, cb.network); !r) {
      return std::unexpected(
          std::format("{} '{}': {}", cg_upper(model), p.name, r.error()));
    }
    auto dev = std::make_unique<BlockDiagramDae>(
        *cb.ctx, p.name, std::move(*cg), **src, cb.bus_frequency);
    auto* raw = dev.get();
    cb.problem->add_device(std::move(dev));  // declares the unknowns
    BuiltController bc {.generator = p.generator, .role = role, .device = raw};
    if constexpr (requires { p.uid; }) {
      bc.uid = p.uid;
    }
    cb.built.push_back(std::move(bc));
    cb.controllers.emplace_back(p.generator, raw);
  }
  return {};
}

/// ModelKind::json_parity in the library era: every record compiled
/// from the bundled library and from the committed golden
/// (`loader`), compared bit by bit.
template<class P, std::size_t N>
GraphParity json_golden_parity(std::string_view model,
                               const std::array<FieldDecl<P>, N>& fields,
                               const std::vector<P>& records,
                               ModelLoader& golden)
{
  GraphParity r;
  auto lib = bundled_library();
  if (!lib) {
    r.diffs.push_back(lib.error());
    return r;
  }
  for (const auto& p : records) {
    ++r.records;
    const auto who = std::format("{} '{}'", model, p.name);
    const auto a =
        (*lib)->compile(model, FieldTableResolver<P> {std::span {fields}, p});
    const auto b =
        golden.compile(model, FieldTableResolver<P> {std::span {fields}, p});
    if (a.has_value() != b.has_value()) {
      r.diffs.push_back(std::format(
          "{}: compiles {} (library: {}; golden: {})",
          who,
          a.has_value() ? "from the library only" : "from the golden only",
          a.has_value() ? "ok" : a.error(),
          b.has_value() ? "ok" : b.error()));
      continue;
    }
    if (!a) {
      continue;  // both fail, the same way
    }
    for (auto& d : compiled_graph_diff(*a, *b)) {
      r.diffs.push_back(std::format("{}: {}", who, d));
    }
  }
  return r;
}

#define GTOPT_STAB_JSON_MODEL(NAME, ROLE, DESC, VALIDATION, FIELDS, GUI) \
  ModelKind \
  { \
    .name = #NAME, .array = #NAME "_array", .role = (ROLE), \
    .description = (DESC), .validation = (VALIDATION), \
    .schema = []() -> std::optional<SchemaBlockGraph> \
    { return describe_runtime_graph(#NAME, GUI); }, \
    .graph_problems = []() { return runtime_problems_of(#NAME); }, \
    .field_names = []() { return field_names_of(FIELDS); }, \
    .field_names_all = []() { return field_names_of(FIELDS, true); }, \
    .build = [](const DynamicSystem& dyn, ControllerBuild& cb) \
    { return build_json_devices( \
          #NAME, (ROLE), (FIELDS), dyn.NAME##_array, cb); }, \
    .model_json = [](JsonModelDef& out) { copy_library_def(#NAME, out); }, \
    .json_parity = [](const DynamicSystem& dyn, ModelLoader& golden) \
    { return json_golden_parity(#NAME, (FIELDS), dyn.NAME##_array, golden); }, \
  }

#define GTOPT_STAB_GRAPH_MODEL(NAME, ROLE, DESC, VALIDATION, GRAPH) \
  ModelKind \
  { \
    .name = #NAME, .array = #NAME "_array", .role = (ROLE), \
    .description = (DESC), .validation = (VALIDATION), \
    .schema = []() -> std::optional<SchemaBlockGraph> \
    { return describe_graph(GRAPH); }, \
    .graph_problems = []() { return problems_of(GRAPH); }, \
    .field_names = []() { return fields_of(GRAPH); }, \
    .field_names_all = []() { return fields_of(GRAPH, true); }, \
    .build = [](const DynamicSystem& dyn, ControllerBuild& cb) \
    { return build_graph_devices(GRAPH, (ROLE), dyn.NAME##_array, cb); }, \
    .model_json = [](JsonModelDef& out) { export_graph(GRAPH, out); }, \
    .json_parity = [](const DynamicSystem& dyn, ModelLoader& loader) \
    { return graph_json_parity(GRAPH, dyn.NAME##_array, loader); }, \
  }

// NOLINTBEGIN(cppcoreguidelines-macro-usage)
constexpr std::array<ModelKind, 54> k_registry {{
    {.name = "gencls",
     .array = "gencls_array",
     .role = ModelRole::machine,
     .description = "classical machine: constant |E'| behind X'd",
     .validation = "pss_e-verified"},
    {.name = "genrou",
     .array = "genrou_array",
     .role = ModelRole::machine,
     .description = "PSS/E GENROU round rotor, quadratic saturation",
     .validation = "pss_e-verified"},
    {.name = "gensal",
     .array = "gensal_array",
     .role = ModelRole::machine,
     .description = "PSS/E GENSAL salient pole, quadratic saturation",
     .validation = "openipsl-verified"},
    {.name = "genroe",
     .array = "genroe_array",
     .role = ModelRole::machine,
     .description = "PSS/E GENROE round rotor, exponential saturation",
     .validation = "openipsl-verified"},
    {.name = "gensae",
     .array = "gensae_array",
     .role = ModelRole::machine,
     .description = "PSS/E GENSAE salient pole, exponential saturation",
     .validation = "openipsl-verified"},
    {.name = "sixth",
     .array = "sixth_array",
     .role = ModelRole::machine,
     .description = "sixth-order subtransient machine (Anderson-Fouad)"},
    {.name = "regca",
     .array = "regca_array",
     .role = ModelRole::converter,
     .description = "WECC REGC_A renewable generator/converter interface "
                    "(controlled current source)",
     .validation = "andes"},
    {.name = "regcb",
     .array = "regcb_array",
     .role = ModelRole::converter,
     .description = "WECC REGC_B generator/converter: voltage source "
                    "behind re + j*xe, Tg current lags, P / Q priority "
                    "current limit (EPRI 3002027129)"},
    {.name = "regcc",
     .array = "regcc_array",
     .role = ModelRole::converter,
     .description = "WECC REGC_C generator/converter: REGC_B with the "
                    "inner current PI loops and a second-order PLL "
                    "(EPRI 3002027129)"},
    {.name = "regfma1",
     .array = "regfma1_array",
     .role = ModelRole::converter,
     .description = "WECC REGFM_A1 droop grid-forming inverter (voltage "
                    "source behind re + j*xl, P-f / Q-V droop, P / Q "
                    "overload limiters, clamp or virtual-resistor current "
                    "limit)",
     .validation = "pss_e-verified"},
    {.name = "regfmb1",
     .array = "regfmb1_array",
     .role = ModelRole::converter,
     .description = "WECC REGFM_B1 virtual synchronous machine grid-forming "
                    "inverter (swing, PLL damping, active / transient "
                    "current limits)"},
    {.name = "dvoc",
     .array = "dvoc_array",
     .role = ModelRole::converter,
     .description = "dispatchable virtual oscillator control grid-forming "
                    "inverter (Colombino 2019, Lu 2022)"},
    {.name = "csvgn1",
     .array = "csvgn1_array",
     .role = ModelRole::facts,
     .description = "PSS/E CSVGN1 static var compensator (capacitor bank "
                    "and thyristor-controlled reactor)",
     .validation = "pss_e-verified"},
    {.name = "vsc_hvdc",
     .array = "vsc_hvdc_array",
     .role = ModelRole::hvdc,
     .description = "two-terminal VSC-HVDC link, RMS averaged model (RTE / "
                    "Dynawo HvdcVsc structure, CIGRE TB 604)",
     .validation = "dynawo"},
    {.name = "lcc_hvdc",
     .array = "lcc_hvdc_array",
     .role = ModelRole::hvdc,
     .description = "two-terminal LCC-HVDC link, quasi-steady-state RMS "
                    "model (PSS/E CDC4T / CDC6T structure)",
     .validation = ""},
    // controllers: this order is the device (and unknown) order
    // excitation limiters first: initialised before the exciters, which
    // read their steady-state outputs
    GTOPT_STAB_JSON_MODEL(oel2c,
                         ModelRole::oel,
                         "IEEE 421.5-2016 OEL2C over-excitation limiter",
                         "",
                         oel2c_fields,
                         {}),
    GTOPT_STAB_JSON_MODEL(uel1,
                         ModelRole::uel,
                         "IEEE 421.5-2016 UEL1 circular under-excitation "
                           "limiter",
                         "",
                         uel1_fields,
                         {}),
    GTOPT_STAB_JSON_MODEL(uel2c,
                         ModelRole::uel,
                         "IEEE 421.5-2016 UEL2C P-Q under-excitation "
                           "limiter",
                         "",
                         uel2c_fields,
                         {}),
    GTOPT_STAB_JSON_MODEL(scl1c,
                         ModelRole::scl,
                         "IEEE 421.5-2016 SCL1C stator current limiter",
                         "",
                         scl1c_fields,
                         {}),
    GTOPT_STAB_JSON_MODEL(sexs,
                         ModelRole::exciter,
                         "PSS/E SEXS simplified excitation system",
                         "pss_e-verified",
                         sexs_fields,
                         sexs_gui_params),
    GTOPT_STAB_JSON_MODEL(ieeet1,
                         ModelRole::exciter,
                         "IEEE type 1 exciter (PSS/E IEEET1)",
                         "openipsl-verified",
                         ieeet1_fields,
                         {}),
    GTOPT_STAB_JSON_MODEL(tgov1,
                         ModelRole::governor,
                         "PSS/E TGOV1 steam turbine-governor",
                         "openipsl-verified",
                         tgov1_fields,
                         tgov1_gui_params),
    GTOPT_STAB_JSON_MODEL(stab1,
                         ModelRole::pss,
                         "PSS/E STAB1 power system stabiliser (speed input)",
                         "",
                         stab1_fields,
                         {}),
    GTOPT_STAB_JSON_MODEL(esst1a,
                         ModelRole::exciter,
                         "IEEE 421.5 ST1A static exciter (PSS/E ESST1A)",
                         "openipsl-verified",
                         esst1a_fields,
                         {}),
    GTOPT_STAB_JSON_MODEL(esst4b,
                         ModelRole::exciter,
                         "IEEE 421.5 ST4B static exciter (PSS/E ESST4B)",
                         "openipsl-verified",
                         esst4b_fields,
                         {}),
    GTOPT_STAB_JSON_MODEL(esac7b,
                         ModelRole::exciter,
                         "IEEE 421.5 AC7B rotating exciter (PSS/E ESAC7B)",
                         "openipsl-unverified",
                         esac7b_fields,
                         {}),
    GTOPT_STAB_JSON_MODEL(esac8b,
                         ModelRole::exciter,
                         "IEEE 421.5 AC8B rotating exciter (PSS/E ESAC8B)",
                         "openipsl-unverified",
                         esac8b_fields,
                         {}),
    GTOPT_STAB_JSON_MODEL(esdc1a,
                         ModelRole::exciter,
                         "IEEE 421.5 DC1A DC commutator exciter (PSS/E ESDC1A)",
                         "openipsl-verified",
                         esdc1a_fields,
                         {}),
    GTOPT_STAB_JSON_MODEL(ieeex1,
                         ModelRole::exciter,
                         "IEEE 1979 type 1 exciter with lead-lag (PSS/E IEEEX1)",
                         "openipsl-unverified",
                         ieeex1_fields,
                         {}),
    GTOPT_STAB_JSON_MODEL(esdc4b,
                         ModelRole::exciter,
                         "IEEE 421.5 DC4B PID DC exciter (PSS/E ESDC4B)",
                         "openipsl-unverified",
                         esdc4b_fields,
                         {}),
    GTOPT_STAB_JSON_MODEL(esac1a,
                         ModelRole::exciter,
                         "IEEE 421.5 AC1A alternator-rectifier exciter (PSS/E ESAC1A)",
                         "openipsl-verified",
                         esac1a_fields,
                         {}),
    GTOPT_STAB_JSON_MODEL(exac1,
                         ModelRole::exciter,
                         "IEEE 1981 AC1 alternator-rectifier exciter (PSS/E EXAC1)",
                         "openipsl-verified",
                         exac1_fields,
                         {}),
    GTOPT_STAB_JSON_MODEL(exac2,
                         ModelRole::exciter,
                         "IEEE 1981 AC2 alternator-rectifier exciter (PSS/E EXAC2)",
                         "openipsl-verified",
                         exac2_fields,
                         {}),
    GTOPT_STAB_JSON_MODEL(scrx,
                         ModelRole::exciter,
                         "PSS/E SCRX bus- or solid-fed SCR exciter",
                         "openipsl-verified",
                         scrx_fields,
                         scrx_gui_params),
    // HYGOV is a hand-written device
    {.name = "hygov",
     .array = "hygov_array",
     .role = ModelRole::governor,
     .description = "PSS/E HYGOV hydro turbine governor",
     .validation = "pss_e-verified",
     .build = [](const DynamicSystem& dyn, ControllerBuild& cb)
     { return build_native_devices<HygovDae>(dyn.hygov_array, cb); }},
    // IEEEG1: the hand-written Ieeeg1Dae, or its block graph with
    // options.ieeeg1_engine = "graph" (the schema always shows the graph;
    // the graph is a bundled library model now)
    {.name = "ieeeg1",
     .array = "ieeeg1_array",
     .role = ModelRole::governor,
     .description = "IEEE type 1 steam turbine governor (PSS/E IEEEG1)",
     .validation = "andes",
     .schema = [] -> std::optional<SchemaBlockGraph>
     { return describe_runtime_graph("ieeeg1", {}); },
     .graph_problems = [] { return runtime_problems_of("ieeeg1"); },
     .field_names = [] { return field_names_of(ieeeg1_fields); },
     .field_names_all = [] { return field_names_of(ieeeg1_fields, true); },
     .build =
         [](const DynamicSystem& dyn, ControllerBuild& cb)
     {
           if (dyn.options.ieeeg1_engine.value_or("native") == "graph") {
             return build_json_devices("ieeeg1",
                                       ModelRole::governor,
                                       ieeeg1_fields,
                                       dyn.ieeeg1_array,
                                       cb);
           }
           return build_native_devices<Ieeeg1Dae>(dyn.ieeeg1_array, cb);
         },
     .model_json = [](JsonModelDef& out) { copy_library_def("ieeeg1", out); },
     .json_parity = [](const DynamicSystem& dyn, ModelLoader& golden)
     { return json_golden_parity("ieeeg1", ieeeg1_fields, dyn.ieeeg1_array, golden); },
    },
    GTOPT_STAB_JSON_MODEL(tgov5,
                         ModelRole::governor,
                         "PSS/E TGOV5 steam turbine-governor with boiler and coordinated "
        "control",
                         "reduction-only",
                         tgov5_fields,
                         {}),
    GTOPT_STAB_JSON_MODEL(ggov1,
                         ModelRole::governor,
                         "PSS/E GGOV1 general governor-turbine (GE)",
                         "openipsl-verified",
                         ggov1_fields,
                         {}),
    GTOPT_STAB_JSON_MODEL(pidgov,
                         ModelRole::governor,
                         "PSS/E PIDGOV hydro turbine-governor (PID)",
                         "psd-only",
                         pidgov_fields,
                         {}),
    GTOPT_STAB_JSON_MODEL(ieeeg3,
                         ModelRole::governor,
                         "PSS/E IEEEG3 hydro governor-turbine (IEEE 1973 "
                           "mechanical-hydraulic governor)",
                         "analytic",
                         ieeeg3_fields,
                         {}),
    GTOPT_STAB_JSON_MODEL(gast,
                         ModelRole::governor,
                         "PSS/E GAST gas turbine-governor",
                         "openipsl-verified",
                         gast_fields,
                         gast_gui_params),
    GTOPT_STAB_JSON_MODEL(ieeest,
                         ModelRole::pss,
                         "PSS/E IEEEST power system stabilizer",
                         "pss_e-verified",
                         ieeest_fields,
                         {}),
    GTOPT_STAB_JSON_MODEL(pss1a,
                         ModelRole::pss,
                         "IEEE 421.5 PSS1A single-input stabilizer",
                         "openipsl-unverified",
                         pss1a_fields,
                         {}),
    GTOPT_STAB_JSON_MODEL(pss2a,
                         ModelRole::pss,
                         "IEEE 421.5 PSS2A dual-input stabilizer (PSS2B options)",
                         "pss_e-verified",
                         pss2a_fields,
                         {}),
    GTOPT_STAB_JSON_MODEL(reeca,
                         ModelRole::converter_control,
                         "WECC REEC_A electrical control of a REGC_A "
                           "converter (PSS/E REECA1)",
                         "openipsl-unverified",
                         reeca_fields,
                         {}),
    GTOPT_STAB_JSON_MODEL(reecb,
                         ModelRole::converter_control,
                         "WECC REEC_B electrical control of a REGC_A "
                           "converter (PSS/E REECB1)",
                         "openipsl-unverified",
                         reecb_fields,
                         {}),
    GTOPT_STAB_JSON_MODEL(reecc,
                         ModelRole::converter_control,
                         "WECC REEC_C electrical control of a battery "
                           "(PSS/E REECCU1): REEC_A with Ipmin = -Ipmax and "
                           "the state-of-charge limits",
                         "",
                         reecc_fields,
                         {}),
    GTOPT_STAB_JSON_MODEL(reecd,
                         ModelRole::converter_control,
                         "WECC REEC_D electrical control (PSS/E REECDU1): "
                           "compensated voltage, 10-point VDL, Ke, current "
                           "blocking of a REGC_B / REGC_C",
                         "",
                         reecd_fields,
                         {}),
    // after the REECs: its consumers initialise first
    GTOPT_STAB_GRAPH_MODEL(repca,
                           ModelRole::plant_control,
                           "WECC REPC_A plant controller of REEC_A / REEC_B "
                           "units (PSS/E REPCA1)",
                           "openipsl-unverified",
                           repca_graph),
    {.name = "zip_load",
     .array = "zip_load_array",
     .role = ModelRole::load,
     .description = "ZIP load shares of the demand's P and Q"},
    {.name = "exp_load",
     .array = "exp_load_array",
     .role = ModelRole::load,
     .description = "exponential, frequency-dependent load of a demand",
     .validation = "andes"},
    {.name = "exp_recovery_load",
     .array = "exp_recovery_load_array",
     .role = ModelRole::load,
     .description = "exponential-recovery (restorative) load of a demand "
                    "(Karlsson-Hill; PSAT / OpenIPSL ExponentialRecovery)",
     .validation = "openipsl-unverified"},
    {.name = "cim5",
     .array = "cim5_array",
     .role = ModelRole::load,
     .description = "PSS/E CIM5 induction motor taking a demand's P",
     .validation = "andes"},
    {.name = "cmpldw",
     .array = "cmpldw_array",
     .role = ModelRole::load,
     .description = "WECC composite load CMPLDW: substation transformer, "
                    "feeder, motors A/B/C, single-phase A/C motor D, "
                    "electronic and static load"},
}};
// NOLINTEND(cppcoreguidelines-macro-usage)
#undef GTOPT_STAB_GRAPH_MODEL

}  // namespace

std::span<const ModelKind> model_registry() noexcept
{
  return k_registry;
}

const ModelKind* find_model_kind(std::string_view name) noexcept
{
  for (const auto& k : k_registry) {
    if (k.name == name) {
      return &k;
    }
  }
  return nullptr;
}

std::vector<const ModelKind*> contract_only_models()
{
  std::vector<const ModelKind*> out;
  for (const auto& k : k_registry) {
    if (k.contract_records != nullptr) {
      out.push_back(&k);
    }
  }
  return out;
}

std::vector<std::string> contract_only_errors(const DynamicSystem& dyn)
{
  std::vector<std::string> out;
  for (const auto* k : contract_only_models()) {
    if (const auto n = k->contract_records(dyn); n > 0) {
      out.push_back(std::format(
          "model {} is not implemented (schema contract only, no DAE): "
          "{} record(s) in {}",
          cg_upper(k->name),
          n,
          k->array));
    }
  }
  return out;
}

std::expected<void, std::string> build_controllers(const DynamicSystem& dyn,
                                                   ControllerBuild& cb)
{
  for (const auto& k : k_registry) {
    if (k.build != nullptr) {
      if (auto r = k.build(dyn, cb); !r) {
        return r;
      }
    }
  }
  return {};
}

std::expected<void, std::string> link_controllers(ControllerBuild& cb)
{
  // slot signals: an output with sink "slot.<role>.<sig>" of a device
  // feeds the input with source "slot.<producer role>.<sig>" of every
  // device of that role on the same generator, or of the records the
  // producer names (GraphDecl::fanout: a plant controller's units).  An
  // init_fallback input (REEC Pref / Qext) takes one producer, which then
  // initialises to the value it solves.
  std::vector<std::pair<std::pair<const BlockDiagramDae*, std::string_view>,
                        const BlockDiagramDae*>>
      driver;
  for (const auto& prod : cb.built) {
    prod.device->set_share_init(prod.share_init);
    for (const Uid t : prod.targets) {
      const bool found = std::ranges::any_of(
          cb.built, [&](const BuiltController& c) { return c.uid == t; });
      if (!found) {
        return std::unexpected(
            std::format("{} '{}': no controller with uid {} to drive",
                        cg_upper(prod.device->graph().model),
                        prod.device->name(),
                        t));
      }
    }
  }
  for (const auto& prod : cb.built) {
    const auto& g = prod.device->graph();
    for (const auto& out : g.outputs) {
      if (!out.endpoint.starts_with("slot.")) {
        continue;
      }
      const auto rest = out.endpoint.substr(5);
      const auto dot = rest.find('.');
      const auto role = rest.substr(0, dot);
      const auto sig = rest.substr(dot + 1);
      const std::string want =
          std::format("slot.{}.{}", to_string(prod.role), sig);
      const MaybeVar mvar = prod.device->output_var(out.id);
      if (!mvar) {
        return std::unexpected(std::format("{} '{}': output '{}' has no state",
                                           cg_upper(g.model),
                                           prod.device->name(),
                                           out.id));
      }
      const VarIdx var = mvar.value();
      bool linked = false;
      for (const auto& cons : cb.built) {
        const bool chosen = prod.targets.empty()
            ? cons.generator == prod.generator
            : std::ranges::find(prod.targets, cons.uid) != prod.targets.end();
        if (!chosen || to_string(cons.role) != role) {
          continue;
        }
        for (const auto& in : cons.device->graph().inputs) {
          if (in.endpoint != want) {
            continue;
          }
          if (in.init_fallback) {
            const auto key = std::pair {
                static_cast<const BlockDiagramDae*>(cons.device), in.id};
            const auto it = std::ranges::find(
                driver, key, [](const auto& d) { return d.first; });
            if (it != driver.end()) {
              return std::unexpected(std::format(
                  "{} '{}': input '{}' is driven by both {} '{}' and {} '{}'",
                  cg_upper(cons.device->graph().model),
                  cons.device->name(),
                  in.id,
                  cg_upper(it->second->graph().model),
                  it->second->name(),
                  cg_upper(g.model),
                  prod.device->name()));
            }
            driver.emplace_back(key, prod.device);
            prod.device->add_consumer(out.id, *cons.device, in.id);
          }
          linked =
              cons.device->connect_input(in.id, var, prod.device) || linked;
        }
      }
      if (!linked) {
        return std::unexpected(std::format("{} '{}': its generator has no {}",
                                           cg_upper(g.model),
                                           prod.device->name(),
                                           role));
      }
    }
  }
  return {};
}

}  // namespace gtopt::stab
