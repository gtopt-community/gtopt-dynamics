// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      model_loader.cpp
 * @brief     ModelLoader: models.json → schema check → graph validation →
 *            compile → cache (model_loader.hpp)
 * @date      2026-12-11
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 */

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <format>
#include <limits>
#include <memory>
#include <optional>
#include <ranges>
#include <set>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <daw/json/daw_json_link.h>
#include <gtopt/compressed_text_file.hpp>
#include <gtopt/json/json_parse_policy.hpp>
#include <gtopt_stability/json/json_models.hpp>
#include <gtopt_stability/json/json_text.hpp>
#include <gtopt_stability/models/model_loader.hpp>
#include <gtopt_stability/models/param_expr.hpp>
#include <gtopt_stability/models/runtime_graph_check.hpp>

namespace gtopt::stab
{

// ---- RuntimeGraphProgram ---------------------------------------------------

namespace
{

/// SignalDecl::param of a runtime signal (a CON name view, or the one
/// rendering of a literal, into stable storage).
std::string_view ml_param_text(const RuntimeSignal& in,
                               std::deque<std::string>& literal_store)
{
  if (!in.has_param) {
    return {};
  }
  if (in.param.kind == RuntimeParam::Kind::con) {
    return in.param.con;
  }
  return literal_store.emplace_back(std::format("{}", in.param.value));
}

SignalDecl ml_signal_view(
    const RuntimeSignal& in,
    std::deque<std::vector<std::string_view>>& choice_store,
    std::deque<std::string>& literal_store)
{
  auto& choices = choice_store.emplace_back();
  choices.reserve(in.choices.size());
  for (const auto& c : in.choices) {
    choices.emplace_back(c);
  }
  return {.id = in.id,
          .label = in.label,
          .unit = in.unit,
          .endpoint = in.endpoint,
          .optional = in.optional,
          .param = ml_param_text(in, literal_store),
          .select = in.select,
          .choices = choices,
          .bus = in.bus,
          .branch = in.branch,
          .init_fallback = in.init_fallback};
}

}  // namespace

RuntimeGraphProgram::RuntimeGraphProgram(const RuntimeGraph& decl)
    : m_decl_(decl)
{
  m_inputs_.reserve(decl.inputs.size());
  for (const auto& in : decl.inputs) {
    m_inputs_.push_back(ml_signal_view(in, m_choice_views_, m_param_texts_));
  }
  m_outputs_.reserve(decl.outputs.size());
  for (const auto& out : decl.outputs) {
    m_outputs_.push_back(ml_signal_view(out, m_choice_views_, m_param_texts_));
  }
  m_edges_.reserve(decl.edges.size());
  for (const auto& e : decl.edges) {
    m_edges_.push_back({.from = e.from, .to = e.to, .state = e.state});
  }
}

// ---- compile_runtime_graph --------------------------------------------------

namespace
{

/// FNV-1a over the bytes of one value (the compile cache fingerprint:
/// two records resolving to the same numbers share the cached graph).
void ml_mix(std::uint64_t& hash, const void* data, std::size_t size)
{
  const auto* bytes = static_cast<const unsigned char*>(data);
  for (std::size_t i = 0; i < size; ++i) {
    hash ^= bytes[i];
    hash *= 1099511628211ULL;
  }
}

template<class T>
void ml_mix(std::uint64_t& hash, const T& v)
{
  ml_mix(hash, &v, sizeof v);
}

void ml_mix(std::uint64_t& hash, const std::vector<double>& v)
{
  ml_mix(hash, v.data(), v.size() * sizeof(double));
}

/// A string: its bytes plus a NUL separator, so ["ab", "c"] and
/// ["a", "bc"] mix differently.
void ml_mix(std::uint64_t& hash, std::string_view v)
{
  ml_mix(hash, v.data(), v.size());
  constexpr char sep = '\0';
  ml_mix(hash, &sep, 1);
}

}  // namespace

namespace
{
/// The value of an optional binding, or null (no unchecked access).
[[nodiscard]] const RuntimeParam* ml_opt_ptr(
    const std::optional<RuntimeParam>& o) noexcept
{
  return o.has_value() ? std::addressof(*o) : nullptr;
}
}  // namespace

std::expected<CompiledGraph, std::string> compile_runtime_graph(
    const RuntimeGraph& decl,
    const RuntimeGraphProgram& program,
    const ParamResolver& resolver)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const auto resolve =
      [&decl, &resolver](
          const RuntimeParam& p,
          std::string_view what) -> std::expected<double, std::string>
  {
    if (p.kind == RuntimeParam::Kind::literal) {
      return p.value;
    }
    if (p.kind == RuntimeParam::Kind::expr) {
      auto v = eval_param_expr(p.con, resolver);
      if (!v) {
        return std::unexpected(
            std::format("model '{}': {}: {}", decl.model, what, v.error()));
      }
      return *v;
    }
    if (const auto v = resolver.find(p.con)) {
      return *v;
    }
    return std::unexpected(std::format(
        "model '{}': {}: unknown CON '{}'", decl.model, what, p.con));
  };
  const auto resolve_con =
      [&decl, &resolver](
          std::string_view con,
          std::string_view what) -> std::expected<double, std::string>
  {
    if (const auto v = resolver.find(con)) {
      return *v;
    }
    return std::unexpected(
        std::format("model '{}': {}: unknown CON '{}'", decl.model, what, con));
  };
  CompiledGraph cg {.model = decl.model,
                    .inputs = program.inputs(),
                    .outputs = program.outputs()};
  const auto& in_decls = program.inputs();
  for (std::size_t i = 0; i < decl.inputs.size(); ++i) {
    const auto& in = decl.inputs[i];
    std::string_view ep = in.endpoint;
    if (ep == "select") {
      const auto value =
          resolve_con(in.select, std::format("input '{}' select", in.id));
      if (!value) {
        return std::unexpected(value.error());
      }
      try {
        ep = graph_detail::select_choice(
            in_decls[i], decl.model, *value);  // throws: not a choice
      } catch (const std::invalid_argument& e) {
        return std::unexpected(std::format(
            "model '{}': input '{}': {}", decl.model, in.id, e.what()));
      }
    }
    cg.input_endpoint.push_back(ep);
    // bus.f / bus.df: the filter T; const: its value (empty: 0); an
    // optional slot: its value while empty (compile_graph's rule)
    const bool has_param = ep == "bus.f" || ep == "bus.df"
        || ((ep == "const" || (in.optional && ep.starts_with("slot.")))
            && in.has_param);
    if (has_param) {
      const auto v = resolve(in.param, std::format("input '{}' param", in.id));
      if (!v) {
        return std::unexpected(v.error());
      }
      cg.input_param.push_back(*v);
    } else {
      cg.input_param.push_back(nan);
    }
    if (!in.bus.empty()) {
      const auto v = resolve_con(in.bus, std::format("input '{}' bus", in.id));
      if (!v) {
        return std::unexpected(v.error());
      }
      cg.input_bus_uid.push_back(*v);
    } else {
      cg.input_bus_uid.push_back(nan);
    }
    cg.input_bus.push_back(-1);
    if (!in.branch.empty()) {
      const auto v =
          resolve_con(in.branch, std::format("input '{}' branch", in.id));
      if (!v) {
        return std::unexpected(v.error());
      }
      cg.input_branch_uid.push_back(*v);
    } else {
      cg.input_branch_uid.push_back(nan);
    }
    cg.input_branch.push_back(-1);
    cg.input_branch_from.push_back(1);
  }
  cg.blocks.reserve(decl.blocks.size());
  for (const auto& bd : decl.blocks) {
    CompiledBlock b {.id = bd.id,
                     .kernel = bd.kernel,
                     .signs = bd.signs,
                     .state = bd.state,
                     .limit = bd.limit};
    b.par.fill(nan);
    for (const auto& [name, binding] : bd.params) {
      const int k = kernel_param_index(bd.kernel, name);
      const auto v = resolve(
          binding, std::format("block '{}' parameter '{}'", bd.id, name));
      if (!v) {
        return std::unexpected(v.error());
      }
      b.par[static_cast<std::size_t>(k)] = *v;
    }
    if (bd.limit != LimitKind::none) {
      const RuntimeParam* const lim_min = ml_opt_ptr(bd.lim_min);
      const RuntimeParam* const lim_max = ml_opt_ptr(bd.lim_max);
      if (lim_min == nullptr || lim_max == nullptr) {
        return std::unexpected(
            std::format("model '{}': block '{}': a limit needs lim_min and "
                        "lim_max",
                        decl.model,
                        bd.id));
      }
      const auto lo =
          resolve(*lim_min, std::format("block '{}' lim_min", bd.id));
      if (!lo) {
        return std::unexpected(lo.error());
      }
      const auto hi =
          resolve(*lim_max, std::format("block '{}' lim_max", bd.id));
      if (!hi) {
        return std::unexpected(hi.error());
      }
      b.vmin = *lo;
      b.vmax = *hi;
      b.vmin_text = bd.lim_min_text;
      b.vmax_text = bd.lim_max_text;
    }
    if (const RuntimeParam* const init_state = ml_opt_ptr(bd.init_state);
        init_state != nullptr)
    {
      const auto v =
          resolve(*init_state, std::format("block '{}' init_state", bd.id));
      if (!v) {
        return std::unexpected(v.error());
      }
      b.x0 = *v;
    }
    if (!bd.init_from.empty()) {
      for (std::size_t k = 0; k < decl.blocks.size(); ++k) {
        if (decl.blocks[k].id == bd.init_from) {
          b.x0_from = static_cast<int>(k);
        }
      }
      if (std::isnan(b.x0)) {
        b.x0 = 0.0;
      }
    }
    cg.blocks.push_back(b);
  }
  graph_detail::finish_compile(program.edges(), cg);
  // native hooks (fanout / init_finish): none supported yet, rejected at load
  return cg;
}

// ---- ModelLoader
// -------------------------------------------------------------

namespace
{

std::optional<LimitKind> ml_limit_kind(std::string_view s)
{
  if (s == "windup") {
    return LimitKind::windup;
  }
  if (s == "nonwindup") {
    return LimitKind::nonwindup;
  }
  if (s == "output") {
    return LimitKind::output;
  }
  return std::nullopt;
}

/// A parameter value of the file: a number, a CON name, or "=<expr>"
/// (param_expr.hpp; the syntax is checked by ml_check_param).
RuntimeParam ml_to_runtime_param(const ModelParamValue& v)
{
  if (const auto* const s = std::get_if<std::string>(&v)) {
    if (s->starts_with('=')) {
      return {.kind = RuntimeParam::Kind::expr, .con = s->substr(1)};
    }
    return {.kind = RuntimeParam::Kind::con, .con = *s};
  }
  return {.kind = RuntimeParam::Kind::literal, .value = std::get<double>(v)};
}

/// The raw text of a value (what a compiled table wrote verbatim):
/// a CON name, "=<expr>", or the shortest round-trip of a literal.
std::string ml_raw_text(const ModelParamValue& v)
{
  if (const auto* const s = std::get_if<std::string>(&v)) {
    return *s;
  }
  return std::format("{}", std::get<double>(v));
}

/// A CON binding must name something (existence is per record) and an
/// expression must parse: the reason, or nothing.
std::optional<std::string> ml_check_param(const RuntimeParam& p)
{
  if (p.kind == RuntimeParam::Kind::con && p.con.empty()) {
    return std::string {"empty CON name binding"};
  }
  if (p.kind == RuntimeParam::Kind::expr) {
    if (auto r = check_param_expr(p.con); !r) {
      return r.error();
    }
  }
  return std::nullopt;
}

/// Bounds of the optional per-model documentation metadata
/// (JsonModelMeta): the engine ignores it, the loader only caps the
/// sizes so a file cannot carry unbounded text (the README and the
/// catalog of tools/model_library are generated from these fields).
std::expected<void, std::string> ml_check_meta(const JsonModelMeta& meta)
{
  constexpr std::size_t k_max_text = 4096;
  constexpr std::size_t k_max_authors = 16;
  constexpr std::size_t k_max_author = 256;
  constexpr std::size_t k_max_references = 32;
  constexpr std::size_t k_max_title = 512;
  constexpr std::size_t k_max_section = 256;
  constexpr std::size_t k_max_url = 2048;
  constexpr std::size_t k_max_updated = 32;
  constexpr std::size_t k_max_validation = 256;
  const auto bad = [](std::string_view what)
  {
    return std::unexpected(std::format("meta: {}", what));
  };
  if (meta.description && meta.description->size() > k_max_text) {
    return bad(std::format("description too long ({}; {} max)",
                           meta.description->size(),
                           k_max_text));
  }
  if (meta.authors.size() > k_max_authors) {
    return bad(std::format(
        "too many authors ({}; {} max)", meta.authors.size(), k_max_authors));
  }
  for (const auto& a : meta.authors) {
    if (a.empty() || a.size() > k_max_author) {
      return bad(std::format(
          "an author must be 1..{} bytes", k_max_author));
    }
  }
  if (meta.references.size() > k_max_references) {
    return bad(std::format("too many references ({}; {} max)",
                           meta.references.size(),
                           k_max_references));
  }
  for (const auto& r : meta.references) {
    if (r.title.empty() || r.title.size() > k_max_title) {
      return bad(std::format(
          "a reference title must be 1..{} bytes", k_max_title));
    }
    if (r.section && r.section->size() > k_max_section) {
      return bad("a reference section is too long");
    }
    if (r.url && r.url->size() > k_max_url) {
      return bad("a reference url is too long");
    }
  }
  if (meta.updated && meta.updated->size() > k_max_updated) {
    return bad("\"updated\" must be an ISO date (YYYY-MM-DD)");
  }
  if (meta.validation && meta.validation->size() > k_max_validation) {
    return bad("the validation text is too long");
  }
  return {};
}

/// Schema check + conversion of one parsed model.  Structural graph
/// rules are NOT checked here: that is visit_runtime_graph_problems,
/// the next pipeline step (load_text).  `reference_fallback` is the
/// reference a derived model inherits when it declares none (its own
/// blocks/edges/signals are converted with the same schema checks as a
/// plain model's; the merge into the base graph is ml_merge_extension).
std::expected<RuntimeGraph, std::string> ml_to_runtime_graph(
    const JsonModelDef& def,
    std::string_view source,
    std::optional<std::string_view> reference_fallback = std::nullopt)
{
  const auto fail = [&def, source](std::string_view why)
  {
    return std::unexpected(
        std::format("{}: model '{}': {}", source, def.model, why));
  };
  if (def.model.empty()) {
    return std::unexpected(
        std::format("{}: a model with an empty name", source));
  }
  if ((!def.reference || def.reference->empty())
      && (!reference_fallback || reference_fallback->empty()))
  {
    return fail(
        "reference is required (what the model was validated "
        "against, docs/design/modelos-como-datos.md §3); a derived model "
        "may omit it and inherit the base's");
  }
  RuntimeGraph g;
  g.model = def.model;
  g.reference = def.reference && !def.reference->empty() ? *def.reference
                                                         : *reference_fallback;
  if (def.target) {
    if (*def.target != "machine" && *def.target != "converter") {
      return fail(std::format("unknown target '{}' (machine | converter)",
                              *def.target));
    }
    g.target = *def.target;
  }
  if (def.fanout && !def.fanout->empty()) {
    return fail(std::format(
        "unknown hook '{}' (no native hooks are supported yet)", *def.fanout));
  }
  if (def.init_finish && !def.init_finish->empty()) {
    return fail(
        std::format("unknown hook '{}' (no native hooks are supported yet)",
                    *def.init_finish));
  }
  if (def.meta) {
    if (auto r = ml_check_meta(*def.meta); !r) {
      return fail(r.error());
    }
  }
  if (def.blocks.size() > k_graph_max_blocks) {
    return fail(std::format(
        "too many blocks ({}; {} max)", def.blocks.size(), k_graph_max_blocks));
  }
  if (def.inputs.size() > k_model_max_signals) {
    return fail(std::format("too many inputs ({}; {} max)",
                            def.inputs.size(),
                            k_model_max_signals));
  }
  if (def.outputs.size() > k_model_max_signals) {
    return fail(std::format("too many outputs ({}; {} max)",
                            def.outputs.size(),
                            k_model_max_signals));
  }
  for (const auto& in : def.inputs) {
    RuntimeSignal s;
    s.id = in.id;
    if (in.label) {
      s.label = *in.label;
    }
    if (in.unit) {
      s.unit = *in.unit;
    }
    s.endpoint = in.endpoint;
    s.optional = in.optional.value_or(false);
    if (in.param) {
      s.has_param = true;
      s.param = ml_to_runtime_param(*in.param);
    }
    if (in.select) {
      s.select = *in.select;
    }
    s.choices = in.choices;
    if (in.bus) {
      s.bus = *in.bus;
    }
    if (in.branch) {
      s.branch = *in.branch;
    }
    s.init_fallback = in.init_fallback.value_or(false);
    g.inputs.push_back(std::move(s));
  }
  for (const auto& out : def.outputs) {
    RuntimeSignal s;
    s.id = out.id;
    if (out.label) {
      s.label = *out.label;
    }
    if (out.unit) {
      s.unit = *out.unit;
    }
    s.endpoint = out.endpoint;
    s.optional = out.optional.value_or(false);
    if (out.param) {
      s.has_param = true;
      s.param = ml_to_runtime_param(*out.param);
    }
    if (out.select) {
      s.select = *out.select;
    }
    s.choices = out.choices;
    if (out.bus) {
      s.bus = *out.bus;
    }
    if (out.branch) {
      s.branch = *out.branch;
    }
    s.init_fallback = out.init_fallback.value_or(false);
    g.outputs.push_back(std::move(s));
  }
  for (const auto& b : def.blocks) {
    RuntimeBlock blk;
    blk.id = b.id;
    const auto kernel = kernel_from_name(b.kernel);
    if (!kernel) {
      return fail(
          std::format("unknown kernel '{}' in block '{}'", b.kernel, b.id));
    }
    blk.kernel = *kernel;
    std::set<std::string_view> param_names;
    for (const auto& [name, value] : b.params) {
      if (kernel_param_index(*kernel, name) < 0) {
        return fail(std::format(
            "unknown kernel parameter '{}' of kernel '{}' in block '{}'",
            name,
            b.kernel,
            b.id));
      }
      if (!param_names.insert(name).second) {
        return fail(
            std::format("duplicate parameter '{}' in block '{}'", name, b.id));
      }
      blk.params.emplace_back(name, ml_to_runtime_param(value));
    }
    if (b.limit) {
      const auto kind = ml_limit_kind(*b.limit);
      if (!kind) {
        return fail(std::format(
            "unknown limit kind '{}' in block '{}' (windup | nonwindup | "
            "output)",
            *b.limit,
            b.id));
      }
      blk.limit = *kind;
    }
    if (b.lim_min) {
      blk.lim_min = ml_to_runtime_param(*b.lim_min);
      blk.lim_min_text = ml_raw_text(*b.lim_min);
    }
    if (b.lim_max) {
      blk.lim_max = ml_to_runtime_param(*b.lim_max);
      blk.lim_max_text = ml_raw_text(*b.lim_max);
    }
    if (b.state) {
      blk.state = *b.state;
    }
    if (b.signs) {
      blk.signs = *b.signs;
    }
    if (b.label) {
      blk.label = *b.label;
    }
    if (b.init_state) {
      blk.init_state = ml_to_runtime_param(*b.init_state);
    }
    if (b.init_from) {
      blk.init_from = *b.init_from;
    }
    // a CON binding must name something (existence is per record); an
    // expression must parse
    const auto check_con =
        [&fail, &b](const RuntimeParam& p,
                    std::string_view what) -> std::expected<void, std::string>
    {
      if (const auto why = ml_check_param(p)) {
        return fail(std::format("{} {} in block '{}'", *why, what, b.id));
      }
      return {};
    };
    for (const auto& [name, binding] : blk.params) {
      if (const auto ok = check_con(binding, name); !ok) {
        return std::unexpected(ok.error());
      }
    }
    for (const auto* p : {&blk.lim_min, &blk.lim_max, &blk.init_state}) {
      if (*p) {
        if (const auto ok = check_con(**p, "of a limit / init_state"); !ok) {
          return std::unexpected(ok.error());
        }
      }
    }
    g.blocks.push_back(std::move(blk));
  }
  for (const auto& e : def.edges) {
    RuntimeEdge edge {.from = e.from, .to = e.to};
    if (e.state) {
      edge.state = *e.state;
    }
    g.edges.push_back(std::move(edge));
  }
  return g;
}

// ---- the graphic layer (models.json "layout") --------------------------------

/// The named colors of the palette (docs/models-json.md); `#rrggbb` is
/// accepted too.  Mirrored by the draw_models exporter.
constexpr std::array<std::string_view, 11> k_named_colors {
    "red", "orange", "yellow", "green", "cyan", "blue",
    "purple", "magenta", "gray", "black", "white"};

[[nodiscard]] constexpr bool ml_is_hex_color(std::string_view c) noexcept
{
  if (c.size() != 7 || c.front() != '#') {
    return false;
  }
  return std::ranges::all_of(c.substr(1),
                             [](char ch)
                             {
                               return (ch >= '0' && ch <= '9')
                                   || (ch >= 'a' && ch <= 'f')
                                   || (ch >= 'A' && ch <= 'F');
                             });
}

[[nodiscard]] constexpr bool ml_is_color(std::string_view c) noexcept
{
  if (ml_is_hex_color(c)) {
    return true;
  }
  return std::ranges::any_of(k_named_colors,
                             [&c](std::string_view n) { return n == c; });
}

[[nodiscard]] bool ml_coord_ok(double v) noexcept
{
  return std::isfinite(v) && std::abs(v) <= k_layout_coord_max;
}

/// Levenshtein distance (small names, build-time work).
[[nodiscard]] int ml_edit_distance(std::string_view a, std::string_view b)
{
  std::vector<int> prev(b.size() + 1);
  std::vector<int> cur(b.size() + 1);
  for (std::size_t j = 0; j <= b.size(); ++j) {
    prev[j] = static_cast<int>(j);
  }
  for (std::size_t i = 1; i <= a.size(); ++i) {
    cur[0] = static_cast<int>(i);
    for (std::size_t j = 1; j <= b.size(); ++j) {
      const int cost = a[i - 1] == b[j - 1] ? 0 : 1;
      cur[j] = std::min({prev[j] + 1, cur[j - 1] + 1, prev[j - 1] + cost});
    }
    prev.swap(cur);
  }
  return prev[b.size()];
}

/// " (did you mean 'x' or 'y'?)" for the nearest candidates of `name`
/// (edit distance <= 2, or the same first 3 chars); "" when none.
[[nodiscard]] std::string ml_typo_candidates(
    std::string_view name, const std::vector<std::string_view>& choices)
{
  std::vector<std::string_view> near;
  for (const auto c : choices) {
    if (ml_edit_distance(name, c) <= 2
        || (name.size() >= 3 && c.size() >= 3
            && name.substr(0, 3) == c.substr(0, 3)))
    {
      near.push_back(c);
    }
  }
  if (near.empty()) {
    return {};
  }
  std::string out {" (did you mean "};
  for (std::size_t i = 0; i < near.size(); ++i) {
    if (i > 0) {
      out += i + 1 == near.size() ? " or " : ", ";
    }
    out += std::format("'{}'", near[i]);
  }
  out += "?)";
  return out;
}

/// JsonModelLayout -> ModelLayout, verbatim (the Json form is already
/// optional-per-field; validation is a separate pass).
[[nodiscard]] ModelLayout ml_to_layout(const JsonModelLayout& jl)
{
  ModelLayout lay;
  if (jl.canvas) {
    lay.canvas_w = jl.canvas->w;
    lay.canvas_h = jl.canvas->h;
    lay.canvas_grid = jl.canvas->grid;
  }
  lay.blocks.reserve(jl.blocks.size());
  for (const auto& jb : jl.blocks) {
    BlockLayout b {.id = jb.id};
    b.x = jb.x;
    b.y = jb.y;
    b.w = jb.w;
    b.h = jb.h;
    b.icon = jb.icon;
    b.label = jb.label;
    b.color = jb.color;
    b.rot = jb.rot;
    lay.blocks.push_back(std::move(b));
  }
  lay.edges.reserve(jl.edges.size());
  for (const auto& je : jl.edges) {
    EdgeLayout e {.from = je.from, .to = je.to};
    if (je.points) {
      e.points.reserve(je.points->size());
      for (const auto& p : *je.points) {
        e.points.push_back({.x = p.x, .y = p.y});
      }
    }
    e.label = je.label;
    lay.edges.push_back(std::move(e));
  }
  return lay;
}

/// Every graphic-layer rule of docs/models-json.md, against the
/// RESOLVED graph: finite coords / waypoints within +-k_layout_coord_max,
/// #rrggbb or a named color, rot in {0,90,180,270}, label lengths, the
/// waypoint cap, and every referenced block / edge must exist.
[[nodiscard]] std::expected<void, std::string> ml_validate_layout(
    const ModelLayout& lay,
    const RuntimeGraph& g,
    std::string_view source,
    std::string_view model)
{
  const auto fail = [source, model](std::string_view why)
  {
    return std::unexpected(
        std::format("{}: model '{}': layout: {}", source, model, why));
  };
  const auto check_coord =
      [&fail](std::string_view what, double v) -> std::expected<void, std::string>
  {
    if (!ml_coord_ok(v)) {
      return fail(std::format(
          "{} must be finite with |v| <= {:.0f}", what, k_layout_coord_max));
    }
    return {};
  };
  const auto check_label =
      [&fail](std::string_view what, std::string_view s)
      -> std::expected<void, std::string>
  {
    if (s.size() > k_layout_max_label) {
      return fail(std::format("{} is longer than {} bytes",
                              what,
                              k_layout_max_label));
    }
    return {};
  };
  if (lay.canvas_w) {
    if (const auto ok = check_coord("canvas.w", *lay.canvas_w); !ok) {
      return std::unexpected(ok.error());
    }
    if (*lay.canvas_w <= 0) {
      return fail("canvas.w must be positive");
    }
  }
  if (lay.canvas_h) {
    if (const auto ok = check_coord("canvas.h", *lay.canvas_h); !ok) {
      return std::unexpected(ok.error());
    }
    if (*lay.canvas_h <= 0) {
      return fail("canvas.h must be positive");
    }
  }
  if (lay.canvas_grid) {
    if (const auto ok = check_coord("canvas.grid", *lay.canvas_grid); !ok) {
      return std::unexpected(ok.error());
    }
    if (*lay.canvas_grid <= 0) {
      return fail("canvas.grid must be positive");
    }
  }
  std::set<std::string_view> seen_blocks;
  std::vector<std::string_view> block_ids;
  block_ids.reserve(g.blocks.size() + g.instances.size());
  for (const auto& b : g.blocks) {
    block_ids.push_back(b.id);
  }
  for (const auto& inst : g.instances) {
    block_ids.push_back(inst);
  }
  for (const auto& b : lay.blocks) {
    if (b.id.empty()) {
      return fail("a block entry with an empty id");
    }
    if (!seen_blocks.insert(b.id).second) {
      return fail(std::format("duplicate block entry '{}'", b.id));
    }
    const bool exists = std::ranges::find(block_ids, b.id) != block_ids.end();
    if (!exists) {
      return fail(std::format("block entry '{}' matches no block of the "
                              "model{}",
                              b.id,
                              ml_typo_candidates(b.id, block_ids)));
    }
    for (const auto* what : {&b.x, &b.y, &b.w, &b.h}) {
      if (*what) {
        if (const auto ok = check_coord("a coordinate of block", **what);
            !ok) {
          return std::unexpected(ok.error());
        }
      }
    }
    if (b.rot && *b.rot != 0 && *b.rot != 90 && *b.rot != 180
        && *b.rot != 270)
    {
      return fail(std::format(
          "rot of block '{}' is {} (0, 90, 180 or 270)", b.id, *b.rot));
    }
    if (b.color && !ml_is_color(*b.color)) {
      return fail(std::format(
          "color '{}' of block '{}' is not #rrggbb or a named color",
          *b.color,
          b.id));
    }
    if (b.label) {
      if (const auto ok = check_label("a block label", *b.label); !ok) {
        return std::unexpected(ok.error());
      }
    }
    if (b.icon) {
      if (b.icon->empty() || b.icon->size() > k_layout_max_icon) {
        return fail(std::format("icon of block '{}' must be 1..{} bytes",
                                b.id,
                                k_layout_max_icon));
      }
    }
  }
  std::set<std::pair<std::string_view, std::string_view>> seen_edges;
  for (const auto& e : lay.edges) {
    const auto key = std::pair<std::string_view, std::string_view> {e.from, e.to};
    if (!seen_edges.insert(key).second) {
      return fail(
          std::format("duplicate edge entry '{} -> {}'", e.from, e.to));
    }
    const bool exists =
        std::ranges::find_if(g.layout_edge_keys,
                             [&e](const auto& ke)
                             { return ke.first == e.from && ke.second == e.to; })
        != g.layout_edge_keys.end();
    if (!exists) {
      return fail(std::format("edge entry '{} -> {}' matches no edge of the model",
                              e.from,
                              e.to));
    }
    if (e.points.size() > k_layout_max_points) {
      return fail(std::format("edge '{} -> {}' has {} waypoints ({} max)",
                              e.from,
                              e.to,
                              e.points.size(),
                              k_layout_max_points));
    }
    for (const auto& p : e.points) {
      if (const auto ok = check_coord("a waypoint", p.x); !ok) {
        return std::unexpected(ok.error());
      }
      if (const auto ok = check_coord("a waypoint", p.y); !ok) {
        return std::unexpected(ok.error());
      }
    }
    if (e.label) {
      if (const auto ok = check_label("an edge label", *e.label); !ok) {
        return std::unexpected(ok.error());
      }
    }
  }
  return {};
}

/// Merge `over` onto `base`, field by field: a block entry replaces the
/// members it declares (matched by id, appended when new), same for an
/// edge entry (matched by its (from, to) pair), and the canvas fields
/// individually.  This is the layout-inheritance rule of a derived model.
void ml_merge_layout(ModelLayout& base, const ModelLayout& over)
{
  if (over.canvas_w) {
    base.canvas_w = over.canvas_w;
  }
  if (over.canvas_h) {
    base.canvas_h = over.canvas_h;
  }
  if (over.canvas_grid) {
    base.canvas_grid = over.canvas_grid;
  }
  const auto merge_entry = [](auto& dst, const auto& src)
  {
    if (src.x) {
      dst.x = src.x;
    }
    if (src.y) {
      dst.y = src.y;
    }
    if (src.w) {
      dst.w = src.w;
    }
    if (src.h) {
      dst.h = src.h;
    }
    if (src.icon) {
      dst.icon = src.icon;
    }
    if (src.label) {
      dst.label = src.label;
    }
    if (src.color) {
      dst.color = src.color;
    }
    if (src.rot) {
      dst.rot = src.rot;
    }
  };
  for (const auto& ob : over.blocks) {
    const auto it = std::ranges::find(base.blocks, ob.id, &BlockLayout::id);
    if (it == base.blocks.end()) {
      base.blocks.push_back(ob);
    } else {
      merge_entry(*it, ob);
    }
  }
  for (const auto& oe : over.edges) {
    const auto it = std::ranges::find_if(
        base.edges,
        [&oe](const EdgeLayout& be)
        { return be.from == oe.from && be.to == oe.to; });
    if (it == base.edges.end()) {
      base.edges.push_back(oe);
    } else {
      if (!oe.points.empty()) {
        it->points = oe.points;
      }
      if (oe.label) {
        it->label = oe.label;
      }
    }
  }
}

/// Merge a derived model's own declaration (`own`: its blocks/edges/
/// inputs/outputs, converted by ml_to_runtime_graph) into the resolved
/// base graph `g`: members are ADDED on top of the inherited topology —
/// a derived model may extend its base with new blocks, wires and
/// signals, never redeclare them.  Every collision with the base is a
/// clear load error naming both models (rules of docs/models-json.md);
/// collisions inside the added members themselves are left to the
/// graph validation of the merged declaration.
[[nodiscard]] std::expected<void, std::string> ml_merge_extension(
    RuntimeGraph& g,
    const RuntimeGraph& own,
    std::string_view base_name,
    std::string_view source,
    std::string_view model)
{
  const auto fail = [source, model](std::string_view why)
  {
    return std::unexpected(
        std::format("{}: model '{}': {}", source, model, why));
  };
  const auto signal_ids = [&g](bool input)
  {
    std::vector<std::string_view> ids;
    const auto& signals = input ? g.inputs : g.outputs;
    ids.reserve(signals.size());
    for (const auto& s : signals) {
      ids.push_back(s.id);
    }
    return ids;
  };
  const auto block_ids = [&g]
  {
    std::vector<std::string_view> ids;
    ids.reserve(g.blocks.size());
    for (const auto& b : g.blocks) {
      ids.push_back(b.id);
    }
    return ids;
  };
  const auto input_ids = signal_ids(true);
  const auto output_ids = signal_ids(false);
  const auto blocks = block_ids();
  const auto collides =
      [](std::string_view id, const std::vector<std::string_view>& ids)
  { return std::ranges::find(ids, id) != ids.end(); };
  for (const auto& b : own.blocks) {
    if (collides(b.id, blocks)) {
      return fail(std::format(
          "block '{}' is already declared by the base model '{}' (a "
          "derived model may only add blocks, never redeclare them)",
          b.id,
          base_name));
    }
    if (collides(b.id, input_ids) || collides(b.id, output_ids)) {
      return fail(std::format(
          "block '{}' of the derived model collides with a signal of the "
          "base model '{}'",
          b.id,
          base_name));
    }
    g.blocks.push_back(b);
  }
  for (const auto& e : own.edges) {
    const auto exists = std::ranges::find_if(
        g.layout_edge_keys,
        [&e](const auto& ke)
        { return ke.first == e.from && ke.second == e.to; });
    if (exists != g.layout_edge_keys.end()) {
      return fail(std::format(
          "edge '{} -> {}' is already declared by the base model '{}' (a "
          "derived model may only add edges, never redeclare them)",
          e.from,
          e.to,
          base_name));
    }
    g.edges.push_back(e);
    g.layout_edge_keys.emplace_back(e.from, e.to);
  }
  // instances are NOT merged here: they are flattened into the graph
  // by ml_flatten_instances right after (with their own collision and
  // port checks), which records their ids in g.instances
  for (const auto& s : own.inputs) {
    if (collides(s.id, input_ids) || collides(s.id, output_ids)) {
      return fail(std::format(
          "input '{}' is already declared by the base model '{}'",
          s.id,
          base_name));
    }
    g.inputs.push_back(s);
  }
  for (const auto& s : own.outputs) {
    if (collides(s.id, input_ids) || collides(s.id, output_ids)) {
      return fail(std::format(
          "output '{}' is already declared by the base model '{}'",
          s.id,
          base_name));
    }
    g.outputs.push_back(s);
  }
  if (g.blocks.size() > k_graph_max_blocks) {
    return fail(std::format(
        "too many blocks ({}; {} max)", g.blocks.size(), k_graph_max_blocks));
  }
  if (g.inputs.size() > k_model_max_signals) {
    return fail(std::format(
        "too many inputs ({}; {} max)", g.inputs.size(), k_model_max_signals));
  }
  if (g.outputs.size() > k_model_max_signals) {
    return fail(std::format("too many outputs ({}; {} max)",
                            g.outputs.size(),
                            k_model_max_signals));
  }
  return {};
}

/// Apply a derived model's `param_overrides` (or a model instance's
/// `params`) onto a resolved graph: the block must exist (typo
/// candidates on miss) and every parameter must be one of the block
/// kernel's (same check as a declared parameter; a CON binding must
/// name something, existence is per record at compile, as everywhere).
/// `ctx` names the override's owner in errors ("derived model 'x'",
/// "instance 'avr1' (model 'sexs')").
[[nodiscard]] std::expected<void, std::string> ml_apply_overrides(
    RuntimeGraph& g,
    const ModelParamOverrides& overrides,
    std::string_view source,
    std::string_view ctx)
{
  const auto fail = [source, ctx](std::string_view why)
  {
    return std::unexpected(std::format("{}: {}: {}", source, ctx, why));
  };
  for (const auto& [block_id, params] : overrides) {
    if (block_id.empty()) {
      return fail("an override with an empty block id");
    }
    const auto it =
        std::ranges::find(g.blocks, block_id, &RuntimeBlock::id);
    if (it == g.blocks.end()) {
      std::vector<std::string_view> ids;
      ids.reserve(g.blocks.size());
      for (const auto& b : g.blocks) {
        ids.push_back(b.id);
      }
      return fail(std::format("override names unknown block '{}'{}{}",
                              block_id,
                              ml_typo_candidates(block_id, ids),
                              "; only blocks of the resolved model can be "
                              "overridden"));
    }
    RuntimeBlock& blk = *it;
    for (const auto& [name, value] : params) {
      const int k = kernel_param_index(blk.kernel, name);
      if (k < 0) {
        const auto info = kernel_info(blk.kernel);
        std::vector<std::string_view> names;
        for (const auto& p : info.params) {
          if (!p.empty()) {
            names.push_back(p);
          }
        }
        return fail(std::format(
            "unknown kernel parameter '{}' of kernel '{}' in block '{}'{}{}",
            name,
            kernel_json_name(blk.kernel),
            block_id,
            ml_typo_candidates(name, names),
            "; parameters of an existing block can be rebound to another "
            "CON or number"));
      }
      RuntimeParam rp = ml_to_runtime_param(value);
      if (const auto why = ml_check_param(rp)) {
        return fail(std::format(
            "{} parameter '{}' in block '{}'", *why, name, block_id));
      }
      const auto same_name =
          [&name](const std::pair<std::string, RuntimeParam>& pr)
      { return pr.first == name; };
      const auto pit = std::ranges::find_if(blk.params, same_name);
      if (pit == blk.params.end()) {
        blk.params.emplace_back(name, std::move(rp));
      } else {
        pit->second = std::move(rp);
      }
    }
  }
  return {};
}

}  // namespace

ModelLoader::CachedModel::CachedModel(RuntimeGraph g, std::string f)
    : decl(std::move(g))
    , program(decl)
    , format(std::move(f))
{
}

std::expected<void, std::string> ModelLoader::ml_flatten_instances(
    std::string_view source,
    const std::vector<JsonModelDef>& model_array,
    std::string_view format,
    const JsonModelDef& def,
    std::vector<MLFrame>& stack,
    std::map<std::string_view, CachedModel*>& memo,
    RuntimeGraph& g)
{
  const auto fail = [source, &def](std::string_view why)
  {
    return std::unexpected(
        std::format("{}: model '{}': {}", source, def.model, why));
  };
  const auto taken = [&g](std::string_view id)
  {
    return std::ranges::find(g.instances, id) != g.instances.end()
        || std::ranges::find(g.blocks, id, &RuntimeBlock::id)
               != g.blocks.end()
        || std::ranges::find(g.inputs, id, &RuntimeSignal::id)
               != g.inputs.end()
        || std::ranges::find(g.outputs, id, &RuntimeSignal::id)
               != g.outputs.end();
  };
  for (const JsonModelInstance& inst : def.instances) {
    if (inst.id.empty() || inst.id.contains('.')) {
      return fail(std::format("instance id '{}' empty or with '.'", inst.id));
    }
    if (inst.model.empty()) {
      return fail(std::format("instance '{}' has an empty model name",
                              inst.id));
    }
    if (taken(inst.id)) {
      return fail(std::format(
          "instance '{}' collides with a block, signal or instance of "
          "this model (including the inherited ones)",
          inst.id));
    }
    // the submodel: a def of this same file (anywhere, like a base —
    // resolved on demand, which also catches instantiation cycles and
    // the nesting cap), else an already-loaded model of a previous
    // file; a model defined in a file loaded later is unknown here —
    // loads are sequential
    const JsonModelDef* sub_def {nullptr};
    for (const auto& d : model_array) {
      if (d.model == inst.model) {
        sub_def = &d;
        break;
      }
    }
    const RuntimeGraph* sub {nullptr};
    if (sub_def != nullptr) {
      auto resolved = ml_resolve_def(source,
                                     model_array,
                                     format,
                                     *sub_def,
                                     /*via_instance=*/true,
                                     stack,
                                     memo);
      if (!resolved) {
        return std::unexpected(resolved.error());
      }
      sub = &(*resolved)->decl;
    } else {
      const auto it = m_by_name_.find(inst.model);
      if (it == m_by_name_.end()) {
        return fail(std::format(
            "unknown model '{}' for instance '{}' (not in this file nor "
            "loaded before)",
            inst.model,
            inst.id));
      }
      sub = &it->second->decl;
    }
    RuntimeGraph sg = *sub;  // the flat submodel, its own copy
    if (!inst.params.empty()) {
      const auto ctx = std::format(
          "instance '{}' (model '{}') of model '{}'",
          inst.id,
          inst.model,
          def.model);
      if (const auto ok = ml_apply_overrides(sg, inst.params, source, ctx);
          !ok)
      {
        return std::unexpected(ok.error());
      }
    }
    // the submodel's signals are this instance's ports: split its edges
    // into internal wires and port stubs (a valid standalone submodel
    // uses every input and wires every output exactly once, so every
    // stub classifies cleanly)
    const auto is_input = [&sg](std::string_view id)
    {
      return std::ranges::find(sg.inputs, id, &RuntimeSignal::id)
             != sg.inputs.end();
    };
    const auto is_output = [&sg](std::string_view id)
    {
      return std::ranges::find(sg.outputs, id, &RuntimeSignal::id)
             != sg.outputs.end();
    };
    std::vector<std::string_view> port_names;
    port_names.reserve(sg.inputs.size() + sg.outputs.size());
    std::map<std::string, std::vector<std::pair<std::string, std::string>>,
             std::less<>>
        in_ports;  ///< input signal id -> the internal targets it feeds
    std::map<std::string, std::string, std::less<>>
        out_ports;  ///< output signal id -> its internal "block.out"
    std::vector<RuntimeEdge> sub_edges;
    for (const auto& e : sg.edges) {
      if (is_input(e.from)) {
        port_names.push_back(e.from);
        const auto p = graph_detail::split_port(e.to);
        in_ports[e.from].emplace_back(p.block, p.port);
        continue;
      }
      if (is_output(e.to)) {
        port_names.push_back(e.to);
        out_ports.emplace(e.to, e.from);
        continue;
      }
      sub_edges.push_back(e);
    }
    // rewire this model's edges: "<inst>.<port>" on the from side names
    // an output port, on the to side an input port (driven exactly once;
    // the fan-out to its internal targets happens here)
    const std::string pfx = std::string {inst.id} + ".";
    std::map<std::string, int, std::less<>> in_wired;
    std::map<std::string, int, std::less<>> out_wired;
    std::vector<RuntimeEdge> edges;
    edges.reserve(g.edges.size() + sub_edges.size());
    const auto port_error = [fail, &inst, &port_names](
                                std::string_view port,
                                std::string_view side,
                                bool wrong_direction)
        -> std::unexpected<std::string>
    {
      if (wrong_direction) {
        return fail(std::format(
            "'{}' is an {} port of instance '{}' (model '{}'); an "
            "instance {} must name one of its {} ports{}",
            port,
            side == "input" ? "output" : "input",
            inst.id,
            inst.model,
            side == "input" ? "target" : "source",
            side,
            ml_typo_candidates(port, port_names)));
      }
      return fail(std::format(
          "instance '{}' (model '{}') has no {} port '{}'{}{}",
          inst.id,
          inst.model,
          side,
          port,
          ml_typo_candidates(port, port_names),
          side == "input"
              ? " (its input ports are the wire targets, its output "
                "ports the sources)"
              : ""));
    };
    for (auto& e : g.edges) {
      RuntimeEdge out = e;
      if (out.from.starts_with(pfx)) {
        const std::string port {std::string_view {out.from}.substr(pfx.size())};
        const auto it = out_ports.find(port);
        if (it == out_ports.end()) {
          return port_error(port, "output", in_ports.contains(port));
        }
        out.from = inst.id + "$" + it->second;
        ++out_wired[port];
      }
      if (out.to.starts_with(pfx)) {
        const std::string port {std::string_view {out.to}.substr(pfx.size())};
        const auto it = in_ports.find(port);
        if (it == in_ports.end()) {
          return port_error(port, "input", out_ports.contains(port));
        }
        ++in_wired[port];
        for (const auto& [blk, prt] : it->second) {
          edges.push_back({.from = out.from,
                           .to = std::format("{}${}.{}", inst.id, blk, prt),
                           .state = out.state});
        }
        continue;
      }
      edges.push_back(std::move(out));
    }
    g.edges = std::move(edges);
    for (const auto& [sig, targets] : in_ports) {
      (void)targets;
      const int n = in_wired[sig];
      if (n != 1) {
        return fail(std::format(
            "input port '{}' of instance '{}' (model '{}') is wired {} "
            "times (exactly once)",
            sig,
            inst.id,
            inst.model,
            n));
      }
    }
    for (const auto& [sig, src] : out_ports) {
      (void)src;
      if (out_wired[sig] < 1) {
        return fail(std::format(
            "output port '{}' of instance '{}' (model '{}') is not wired "
            "(every instance output must be used)",
            sig,
            inst.id,
            inst.model));
      }
    }
    // namespace the submodel's content in: "<inst>$<block>" ids,
    // states and init_from likewise (two instances of one model must
    // not collide on DAE variable names)
    const std::string ns = std::string {inst.id} + "$";
    for (auto& b : sg.blocks) {
      if (g.blocks.size() >= k_graph_max_blocks) {
        return fail(std::format(
            "too many blocks ({}; {} max)", g.blocks.size(), k_graph_max_blocks));
      }
      b.id = ns + b.id;
      if (!b.state.empty()) {
        b.state = ns + b.state;
      }
      if (!b.init_from.empty()) {
        b.init_from = ns + b.init_from;
      }
      g.blocks.push_back(std::move(b));
    }
    for (auto& e : sub_edges) {
      const auto f = graph_detail::split_port(e.from);
      e.from = ns + std::string {f.block} + "." + std::string {f.port};
      const auto t = graph_detail::split_port(e.to);
      e.to = ns + std::string {t.block} + "." + std::string {t.port};
      if (!e.state.empty()) {
        e.state = ns + e.state;
      }
      g.edges.push_back(std::move(e));
    }
    g.instances.push_back(inst.id);
  }
  return {};
}

std::expected<ModelLoader::CachedModel*, std::string>
ModelLoader::ml_resolve_def(std::string_view source,
                            const std::vector<JsonModelDef>& model_array,
                            std::string_view format,
                            const JsonModelDef& def,
                            bool via_instance,
                            std::vector<MLFrame>& stack,
                            std::map<std::string_view, CachedModel*>& memo)
{
  if (memo.contains(def.model)) {
    return memo[def.model];
  }
  const auto fail = [source, &def](std::string_view why)
  {
    return std::unexpected(
        std::format("{}: model '{}': {}", source, def.model, why));
  };
  if (const auto it = std::ranges::find(stack, def.model, &MLFrame::model);
      it != stack.end())
  {
    // a composition cycle (derivation or instantiation): report the
    // chain from its first occurrence, closing it; the relation that
    // closed the cycle names it
    std::string chain;
    for (const auto& f : std::ranges::subrange(it, stack.end())) {
      chain += std::format("{} -> ", f.model);
    }
    chain += def.model;
    return fail(std::format("{}: {}",
                            via_instance ? "instantiation cycle"
                                         : "derivation cycle",
                            chain));
  }
  if (via_instance
      && std::ranges::count(stack, true, &MLFrame::instance) + 1
             > k_max_model_instantiation_depth)
  {
    return fail(std::format("instance nesting too deep ({} max)",
                            k_max_model_instantiation_depth));
  }
  stack.push_back({.model = def.model, .instance = via_instance});
  const auto pop = [&stack] { stack.pop_back(); };
  RuntimeGraph g;
  int deriv_depth {0};
  if (def.base) {
    // the interface device and the native hooks stay inherited: the
    // target scopes every inherited endpoint, and no hooks exist yet
    if (def.target) {
      pop();
      return fail("must not declare a target; it is inherited from the base");
    }
    if ((def.fanout && !def.fanout->empty())
        || (def.init_finish && !def.init_finish->empty()))
    {
      pop();
      return fail("must not declare native hooks; none are supported yet");
    }
    if (def.base->empty()) {
      pop();
      return fail("empty base name");
    }
    // the base: a def of this same file (anywhere — resolved on demand,
    // memoized), else an already-loaded model of a previous file; a
    // base defined in a file loaded later is an unknown base here —
    // loads are sequential
    const JsonModelDef* base_def {nullptr};
    for (const auto& d : model_array) {
      if (d.model == *def.base) {
        base_def = &d;
        break;
      }
    }
    const RuntimeGraph* base_graph {nullptr};
    int base_depth {0};
    if (base_def != nullptr) {
      auto resolved = ml_resolve_def(source,
                                     model_array,
                                     format,
                                     *base_def,
                                     /*via_instance=*/false,
                                     stack,
                                     memo);
      if (!resolved) {
        pop();
        return std::unexpected(resolved.error());
      }
      base_graph = &(*resolved)->decl;
      base_depth = (*resolved)->deriv_depth;
    } else {
      const auto it = m_by_name_.find(*def.base);
      if (it == m_by_name_.end()) {
        pop();
        return fail(std::format("unknown base model '{}' "
                                "(not in this file nor loaded before)",
                                *def.base));
      }
      base_graph = &it->second->decl;
      base_depth = it->second->deriv_depth;
    }
    if (base_depth + 1 > k_max_model_derivation_depth) {
      pop();
      return fail(std::format(
          "derivation chain too deep (base '{}' is at depth {}; {} max)",
          *def.base,
          base_depth,
          k_max_model_derivation_depth));
    }
    g = *base_graph;  // the resolved base, copied
    g.model = def.model;
    if (def.reference && !def.reference->empty()) {
      g.reference = *def.reference;
    }
    // extension: a derived model may ADD blocks/edges/signals (and
    // instances) on top of the inherited topology (docs/models-json.md);
    // its own members go through the same schema checks as a plain
    // model's, then merge over the base copy (collisions with the base
    // are load errors)
    if (!def.blocks.empty() || !def.edges.empty() || !def.inputs.empty()
        || !def.outputs.empty())
    {
      auto own = ml_to_runtime_graph(def, source, base_graph->reference);
      if (!own) {
        pop();
        return std::unexpected(own.error());
      }
      if (const auto ok =
              ml_merge_extension(g, *own, *def.base, source, def.model);
          !ok)
      {
        pop();
        return std::unexpected(ok.error());
      }
    }
    // overrides rebind parameters of the merged topology (inherited or
    // added blocks alike)
    if (const auto ok = ml_apply_overrides(g,
                                           def.param_overrides,
                                           source,
                                           std::format("derived model '{}'",
                                                       def.model));
        !ok)
    {
      pop();
      return std::unexpected(ok.error());
    }
    deriv_depth = base_depth + 1;
  } else {
    auto converted = ml_to_runtime_graph(def, source);
    if (!converted) {
      pop();
      return std::unexpected(converted.error());
    }
    g = std::move(*converted);
    // a layout edge entry names the declared spelling (an instance
    // wire stays "avr1.vt" after flattening rewired it to "avr1$sum.in")
    for (const auto& e : g.edges) {
      g.layout_edge_keys.emplace_back(e.from, e.to);
    }
  }
  // instance composition: flatten this model's own instances into the
  // plain equivalent graph (submodels resolve the same way, with cycle
  // and depth caps)
  if (!def.instances.empty()) {
    if (const auto ok = ml_flatten_instances(
            source, model_array, format, def, stack, memo, g);
        !ok)
    {
      pop();
      return std::unexpected(ok.error());
    }
  }
  // the graphic layer: the declared entries are validated against the
  // RESOLVED graph (blocks, instances and declared edge spellings),
  // then merged over the inherited layout when there is a base
  if (def.layout) {
    ModelLayout over = ml_to_layout(*def.layout);
    if (const auto ok = ml_validate_layout(over, g, source, def.model);
        !ok)
    {
      pop();
      return std::unexpected(ok.error());
    }
    if (def.base) {
      ml_merge_layout(g.layout, over);
    } else {
      g.layout = std::move(over);
    }
  }
  std::vector<std::string> problems;
  visit_runtime_graph_problems(
      g,
      [&problems](std::string_view what, std::string_view where)
      { problems.push_back(std::format("{}: {}", where, what)); });
  if (!problems.empty()) {
    pop();
    std::string msg = std::format(
        "{}: model '{}': invalid block graph:", source, def.model);
    for (const auto& problem : problems) {
      msg += std::format("\n  {}", problem);
    }
    return std::unexpected(std::move(msg));
  }
  auto& node = m_models_.emplace_back(std::move(g), std::string(format));
  node.deriv_depth = deriv_depth;
  m_by_name_.emplace(node.decl.model, &node);
  pop();
  memo[def.model] = &node;
  return &node;
}

std::expected<JsonModelFile, std::string> parse_model_file(
    std::string_view source, std::string_view text)
{
  if (const auto ok = require_utf8(text); !ok) {
    return std::unexpected(std::format("{}: {}", source, ok.error()));
  }
  std::string doc_text(text);
  JsonModelFile file;
  try {
    file = daw::json::from_json<JsonModelFile>(gtopt::json_document(doc_text),
                                               gtopt::StrictParsePolicy);
  } catch (const daw::json::json_exception& e) {
    return std::unexpected(std::format(
        "{}: JSON: {} near '{}'",
        source,
        e.reason(),
        std::string_view {e.parse_location() != nullptr ? e.parse_location()
                                                        : ""}
            .substr(0, 40)));
  }
  return file;
}

std::expected<void, std::string> ModelLoader::load_text(std::string_view source,
                                                        std::string_view text)
{
  const auto file = parse_model_file(source, text);
  if (!file) {
    return std::unexpected(file.error());
  }
  return load_models(source, *file);
}

std::expected<void, std::string> ModelLoader::load_models(
    std::string_view source, const JsonModelFile& file)
{
  if (file.format != k_models_format) {
    return std::unexpected(
        std::format("{}: unsupported format '{}' "
                    "(expected {})",
                    source,
                    file.format,
                    k_models_format));
  }
  std::set<std::string_view> in_file;
  for (const auto& def : file.model_array) {
    if (def.model.empty()) {
      return std::unexpected(
          std::format("{}: a model with an empty name", source));
    }
    if (!in_file.insert(def.model).second) {
      return std::unexpected(
          std::format("{}: duplicate model '{}'", source, def.model));
    }
    if (m_by_name_.contains(def.model)) {
      return std::unexpected(
          std::format("{}: model '{}' is already loaded (no shadowing)",
                      source,
                      def.model));
    }
    if (!def.base && !def.param_overrides.empty()) {
      return std::unexpected(std::format(
          "{}: model '{}': 'param_overrides' requires 'base'",
          source,
          def.model));
    }
  }
  // both passes resolve through ml_resolve_def (plain and derived
  // alike): a def pulled in on demand — an instance or base anywhere in
  // this file — lands in the memo and m_by_name_, so the loops skip
  // what is already resolved
  std::map<std::string_view, CachedModel*> memo;
  std::vector<MLFrame> stack;
  // pass 1: the plain models of this file, in order (a base may sit
  // anywhere: before or after its derived models, here or in a file
  // loaded earlier)
  for (const auto& def : file.model_array) {
    if (def.base || m_by_name_.contains(def.model)) {
      continue;
    }
    auto resolved = ml_resolve_def(source,
                                   file.model_array,
                                   file.format,
                                   def,
                                   /*via_instance=*/false,
                                   stack,
                                   memo);
    if (!resolved) {
      return std::unexpected(resolved.error());
    }
  }
  // pass 2: the derived models, resolved in postorder (a chain is
  // resolved from its plain root; the memo shares intermediate results)
  for (const auto& def : file.model_array) {
    if (!def.base || m_by_name_.contains(def.model)) {
      continue;
    }
    auto resolved = ml_resolve_def(source,
                                   file.model_array,
                                   file.format,
                                   def,
                                   /*via_instance=*/false,
                                   stack,
                                   memo);
    if (!resolved) {
      return std::unexpected(resolved.error());
    }
  }
  return {};
}

std::expected<void, std::string> ModelLoader::load_file(
    const std::filesystem::path& path)
{
  auto text = gtopt::read_text_file(gtopt::resolve_json_file(path));
  if (!text) {
    return std::unexpected(text.error());
  }
  auto r = load_text(path.string(), *text);
  if (!r) {
    return std::unexpected(std::format("{}: {}", path.string(), r.error()));
  }
  return {};
}

std::expected<void, std::string> ModelLoader::load_directory(
    const std::filesystem::path& dir)
{
  std::error_code ec;
  if (!std::filesystem::is_directory(dir, ec)) {
    return std::unexpected(std::format(
        "{}: not a directory", dir.string()));
  }
  // the recursive scan loads every models.json of the tree (nested
  // packages included) in path order, so the merge is deterministic
  std::vector<std::filesystem::path> files;
  for (const auto& entry :
       std::filesystem::recursive_directory_iterator(dir, ec))
  {
    if (entry.is_regular_file() && entry.path().extension() == ".json") {
      files.push_back(entry.path());
    }
  }
  if (ec) {
    return std::unexpected(std::format(
        "{}: scan failed: {}", dir.string(), ec.message()));
  }
  std::ranges::sort(files);
  for (const auto& f : files) {
    if (auto r = load_file(f); !r) {
      return r;
    }
  }
  return {};
}

bool ModelLoader::contains(std::string_view model) const noexcept
{
  return m_by_name_.contains(model);
}

const RuntimeGraph* ModelLoader::find(std::string_view model) const noexcept
{
  const auto it = m_by_name_.find(model);
  return it == m_by_name_.end() ? nullptr : &it->second->decl;
}

std::vector<std::string_view> ModelLoader::models() const
{
  std::vector<std::string_view> out;
  out.reserve(m_by_name_.size());
  for (const auto& [name, _] : m_by_name_) {
    out.push_back(name);
  }
  return out;
}

std::expected<CompiledGraph, std::string> ModelLoader::compile(
    std::string_view model, const ParamResolver& resolver)
{
  const auto it = m_by_name_.find(model);
  if (it == m_by_name_.end()) {
    return std::unexpected(std::format("model '{}' is not loaded", model));
  }
  auto& node = *it->second;
  auto cg = compile_runtime_graph(node.decl, node.program, resolver);
  if (!cg) {
    return cg;
  }
  // The cache fingerprint covers the whole RESOLVED declaration: signals
  // (ids, endpoints, choices), blocks (id, kernel, signs, state, limits
  // and their numbers) and the edges.  Two records of one model that
  // resolve to the same numbers mix equally — and so do a derived model
  // and its explicit twin: the model name is NOT mixed, their compiled
  // graphs share one cache entry (the returned copy's `model` is fixed
  // up below to always name the requested model).  Edge order is not
  // significant (the compiled wiring is the same in any order — and a
  // composed model's flattening orders its wires differently from a
  // hand-flattened twin), so the edges mix through a sorted walk.
  std::uint64_t fp = 14695981039346656037ULL;
  for (const auto& s : node.program.inputs()) {
    ml_mix(fp, s.id);
    ml_mix(fp, s.label);
    ml_mix(fp, s.unit);
    ml_mix(fp, s.endpoint);
    ml_mix(fp, s.optional);
    ml_mix(fp, s.param);
    ml_mix(fp, s.select);
    for (const auto& c : s.choices) {
      ml_mix(fp, c);
    }
    ml_mix(fp, s.bus);
    ml_mix(fp, s.branch);
    ml_mix(fp, s.init_fallback);
  }
  for (const auto& s : node.program.outputs()) {
    ml_mix(fp, s.id);
    ml_mix(fp, s.label);
    ml_mix(fp, s.unit);
    ml_mix(fp, s.endpoint);
    ml_mix(fp, s.param);
    for (const auto& c : s.choices) {
      ml_mix(fp, c);
    }
    ml_mix(fp, s.bus);
    ml_mix(fp, s.branch);
  }
  for (const auto& b : cg->blocks) {
    ml_mix(fp, b.id);
    const auto kind = static_cast<std::uint8_t>(b.kernel);
    ml_mix(fp, kind);
    ml_mix(fp, b.signs);
    ml_mix(fp, b.state);
    const auto limit = static_cast<std::uint8_t>(b.limit);
    ml_mix(fp, limit);
    ml_mix(fp, b.par);
    ml_mix(fp, b.vmin);
    ml_mix(fp, b.vmax);
    ml_mix(fp, b.x0);
    ml_mix(fp, b.x0_from);
  }
  {
    std::vector<std::array<std::string_view, 3>> wires;
    wires.reserve(node.program.edges().size());
    for (const auto& e : node.program.edges()) {
      wires.push_back({e.from, e.to, e.state});
    }
    std::ranges::sort(wires);
    for (const auto& e : wires) {
      ml_mix(fp, e[0]);
      ml_mix(fp, e[1]);
      ml_mix(fp, e[2]);
    }
  }
  for (const auto& ep : cg->input_endpoint) {
    ml_mix(fp, ep);
  }
  ml_mix(fp, cg->input_param);
  ml_mix(fp, cg->input_bus_uid);
  ml_mix(fp, cg->input_branch_uid);
  // the cache key: (format, fingerprint); the NUL separator cannot
  // appear in a format string
  std::string key {node.format};
  key.push_back('\0');
  key += std::format("{:016x}", fp);
  const auto [pos, _] = m_compiled_.try_emplace(
      key, CachedCompiled {.fingerprint = fp, .graph = std::move(*cg)});
  auto out = pos->second.graph;  // a copy: resolve_buses stays per-copy
  out.model = node.decl.model;  // a shared entry may belong to a twin
  return out;
}

}  // namespace gtopt::stab
