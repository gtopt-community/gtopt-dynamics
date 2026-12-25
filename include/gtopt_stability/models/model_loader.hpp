// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      model_loader.hpp
 * @brief     ModelLoader: models.json → schema check → graph validation →
 *            compile → cache (design: docs/design/modelos-como-datos.md §3)
 * @date      2026-12-11
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * The pipeline of the design, one class:
 *
 *  1. schema check: `format` supported, closed vocabularies (kernels,
 *     limit kinds, endpoints come later, at graph validation), the
 *     loader's hard limits (k_graph_max_blocks, k_model_max_signals per
 *     side) and the no-shadowing rule (a model name this loader already
 *     holds, from any file, is a load error);
 *  2. graph validation: `visit_runtime_graph_problems`
 *     (runtime_graph_check.hpp), the runtime twin of the compile-time
 *     `static_assert(graph_ok(...))`;
 *  3. compile: `compile_runtime_graph`, the runtime equivalent of
 *     `compile_graph` — same `CompiledGraph` the compiled tables
 *     produce, bound to one record through a ParamResolver;
 *  4. cache: the parsed + validated declaration by model name (one per
 *     format file), the compiled graph by (format, resolved-content
 *     fingerprint).
 *
 * A model may derive from another (`base`, docs/models-json.md): it
 * inherits the resolved base and may then extend it — additional
 * blocks/edges/inputs/outputs merge over the inherited topology (an id
 * collision with the base is a load error) — and rebind parameters per
 * block through `param_overrides` (chains allowed, cycles and depth
 * over k_max_model_derivation_depth are load errors).  It keeps the
 * base's target and may carry an optional graphic `layout`, which
 * merges field-wise over the base's.
 *
 * A model may also carry `instances` of other models (composition):
 * the loader flattens them into the plain equivalent graph — block
 * ids, states and init_from namespaced "<instance>$<name>", the
 * submodel's signals becoming ports referenced as "<instance>.<signal>"
 * — with the same visibility as bases (anywhere in the file or loaded
 * before), instantiation cycles named and the nesting capped at
 * k_max_model_instantiation_depth.  The compiled graph of a composed
 * model is bit-identical to its hand-flattened twin; the compile cache
 * fingerprint covers the flat resolved content, so they share one entry.
 *
 * Plain and derived models load in two passes per file: the plain ones
 * first (a base may sit anywhere in the same file or in an
 * already-loaded one), then the derived ones in postorder; an instance
 * or base may pull a same-file def in on demand (the memo shares it).
 *
 * Errors are strings naming the model and the reason.  A models.json is
 * untrusted input, like dyn.json: everything above runs before any of
 * it reaches the engine.  The loader is build-time machinery: it
 * allocates freely and touches nothing hot.
 */

#pragma once

#include <cstdint>
#include <deque>
#include <expected>
#include <filesystem>
#include <map>
#include <string>
#include <string_view>
#include <vector>

#include <gtopt_stability/json/json_models.hpp>
#include <gtopt_stability/models/block_diagram_dae.hpp>
#include <gtopt_stability/models/param_resolver.hpp>
#include <gtopt_stability/models/runtime_graph.hpp>

namespace gtopt::stab
{

/// The only models.json format this build understands.
inline constexpr std::string_view k_models_format {"gtopt-stab-models/1"};

/// A model may derive from another (`base`) which may itself be derived;
/// the chain depth is capped (an error names the model when exceeded).
inline constexpr int k_max_model_derivation_depth = 32;

/// Instance composition may nest (a submodel may itself carry
/// instances); the nesting depth is capped like the derivation chain.
inline constexpr int k_max_model_instantiation_depth = 32;

/// The namespacing separator of instance flattening: an instance
/// "avr1" of a model whose block "exc" carries state "efd" contributes
/// the flat block id "avr1$exc" with state "avr1$efd" ('.' is free:
/// block ids and edge endpoints already use it for ports).
inline constexpr std::string_view k_instance_ns = "$";

/// Graphic-layer limits (docs/models-json.md): coordinates and waypoints
/// are finite with |v| <= k_layout_coord_max; the string caps and the
/// per-edge waypoint cap.
inline constexpr double k_layout_coord_max = 1e6;
inline constexpr std::size_t k_layout_max_label = 256;
inline constexpr std::size_t k_layout_max_icon = 64;
inline constexpr std::size_t k_layout_max_points = 1024;

/// The stable views a CompiledGraph needs over a RuntimeGraph:
/// SignalDecl / EdgeDecl mirrors whose string_views point at the
/// RuntimeGraph's strings.  Owns those views; must outlive every
/// CompiledGraph built from it (the loader keeps both in one cache
/// node).
class RuntimeGraphProgram
{
public:
  explicit RuntimeGraphProgram(const RuntimeGraph& decl);

  [[nodiscard]] std::span<const SignalDecl> inputs() const noexcept
  {
    return m_inputs_;
  }
  [[nodiscard]] std::span<const SignalDecl> outputs() const noexcept
  {
    return m_outputs_;
  }
  [[nodiscard]] std::span<const EdgeDecl> edges() const noexcept
  {
    return m_edges_;
  }
  /// The declaration these views point into (the owner must outlive it).
  [[nodiscard]] const RuntimeGraph& decl() const noexcept { return m_decl_; }

private:
  const RuntimeGraph& m_decl_;
  std::vector<SignalDecl> m_inputs_;
  std::vector<SignalDecl> m_outputs_;
  std::vector<EdgeDecl> m_edges_;
  std::deque<std::vector<std::string_view>> m_choice_views_;
  std::deque<std::string> m_param_texts_;
};

/// Bind a runtime declaration to one record: the runtime equivalent of
/// `compile_graph` (same output, same wiring machinery).  Precondition:
/// `decl` passed `runtime_graph_ok` (the loader guarantees it).  Every
/// CON name resolves through `resolver`; an unknown one is an error
/// naming the model, where it appeared and the name.  The result's
/// spans and views point into `program` and `decl`: both must outlive
/// the result.
[[nodiscard]] std::expected<CompiledGraph, std::string> compile_runtime_graph(
    const RuntimeGraph& decl,
    const RuntimeGraphProgram& program,
    const ParamResolver& resolver);

struct JsonModelFile;

/// Parse models.json text (UTF-8, strict JSON); `source` names the file in
/// errors.  Nothing is validated beyond the JSON contract.
[[nodiscard]] std::expected<JsonModelFile, std::string> parse_model_file(
    std::string_view source, std::string_view text);

class ModelLoader
{
public:
  ModelLoader() = default;
  ModelLoader(const ModelLoader&) = delete;
  ModelLoader& operator=(const ModelLoader&) = delete;
  ModelLoader(ModelLoader&&) = delete;
  ModelLoader& operator=(ModelLoader&&) = delete;
  ~ModelLoader() = default;

  /// Parse + validate models.json text; every model that passes becomes
  /// loadable by name.  `source` names the file in errors.
  [[nodiscard]] std::expected<void, std::string> load_text(
      std::string_view source, std::string_view text);

  /// `load_text` of an already parsed file (`parse_model_file`).
  [[nodiscard]] std::expected<void, std::string> load_models(
      std::string_view source, const JsonModelFile& file);

  /// `load_text` on a file through gtopt's file layer (the path
  /// sandbox, `.json.gz` / `.json.zst` decompressed in memory).
  [[nodiscard]] std::expected<void, std::string> load_file(
      const std::filesystem::path& path);

  /// Every models.json of a directory tree, recursively (nested library
  /// packages included), in path order: the models merge with the same
  /// uniqueness rules as sequential `load_file` calls (no shadowing).
  [[nodiscard]] std::expected<void, std::string> load_directory(
      const std::filesystem::path& dir);

  [[nodiscard]] bool contains(std::string_view model) const noexcept;
  /// The validated declaration of a loaded model (nullptr: not loaded).
  [[nodiscard]] const RuntimeGraph* find(std::string_view model) const noexcept;
  [[nodiscard]] std::vector<std::string_view> models() const;

  /// The compiled graph of a loaded model bound to `resolver`'s record,
  /// cached by (format, resolved-content fingerprint): the fingerprint
  /// covers the whole resolved declaration (signals and blocks in order,
  /// the edges order-insensitively — the compiled wiring is order-free),
  /// so a derived model and its explicit twin share one cached graph, a
  /// composed model and its hand-flattened twin too, and two records of
  /// one model that resolve to the same numbers share it.  The result's
  /// spans/views point into this loader's storage: it dies with the
  /// loader, and resolve_buses / resolve_branches on a copy stay
  /// per-copy.  The returned copy's `model` always names the requested
  /// model.
  [[nodiscard]] std::expected<CompiledGraph, std::string> compile(
      std::string_view model, const ParamResolver& resolver);

  /// How many compiled graphs the cache holds (introspection: a derived
  /// model and its explicit twin count one).
  [[nodiscard]] std::size_t compiled_cache_size() const noexcept
  {
    return m_compiled_.size();
  }

private:
  struct CachedModel
  {
    CachedModel(RuntimeGraph g, std::string f);
    CachedModel(const CachedModel&) = delete;
    CachedModel& operator=(const CachedModel&) = delete;

    RuntimeGraph decl;
    RuntimeGraphProgram program;
    std::string format;
    /// Derivation depth (0: a model that declares its own blocks;
    /// a derived model: its base's depth + 1, capped at load).
    int deriv_depth {0};
  };
  struct CachedCompiled
  {
    std::uint64_t fingerprint {0};
    CompiledGraph graph {};
  };
  /// deque: stable nodes (the compiled graphs' views point into them).
  std::deque<CachedModel> m_models_;
  std::map<std::string, CachedModel*, std::less<>> m_by_name_;
  /// key: format + resolved-content fingerprint (see compile()).
  std::map<std::string, CachedCompiled, std::less<>> m_compiled_;

  /// One frame of the composition stack: a model being resolved and
  /// the relation that led to it (false: the file loop or a `base`;
  /// true: an instance of its parent).  The relation names the cycle.
  struct MLFrame
  {
    std::string_view model;
    bool instance;
  };

  /// Resolve one model def (plain or derived, postorder, memoized by
  /// name in `memo`): the base chain first when there is one (a def of
  /// `model_array` — anywhere in the file, like a base — or an
  /// already-loaded model of a previous file; a name in neither is an
  /// unknown model), then the extension merge and `param_overrides`,
  /// then the instance flattening (each submodel resolved the same
  /// way), then the layout merge + validation and the graph
  /// validation.  `stack` is the in-progress composition chain: a name
  /// re-entered on it is a cycle ("derivation cycle" / "instantiation
  /// cycle", naming the chain), and the instance frames on it are
  /// counted against k_max_model_instantiation_depth.  The result is
  /// stored like a plain model.  Errors name the source file and the
  /// model.
  [[nodiscard]] std::expected<ModelLoader::CachedModel*, std::string>
  ml_resolve_def(std::string_view source,
                 const std::vector<JsonModelDef>& model_array,
                 std::string_view format,
                 const JsonModelDef& def,
                 bool via_instance,
                 std::vector<MLFrame>& stack,
                 std::map<std::string_view, CachedModel*>& memo);

  /// Flatten a model's own `instances` (composition) into its resolved
  /// graph `g` (already base-merged and overridden): each submodel's
  /// blocks become "<instance id>$<block id>" blocks (states and
  /// init_from namespaced the same way), its internal edges are kept,
  /// its port stubs (edges from an input signal / to an output signal)
  /// are absorbed and replaced by this model's edges that reference the
  /// ports as "<instance id>.<signal id>" — an input port wired exactly
  /// once (fan-out happens inside the instance), an output port used at
  /// least once.  The instance ids land in g.instances for the graphic
  /// layer.  Submodels resolve through ml_resolve_def (same visibility
  /// as bases, cycles and depth capped).  Instance `params` apply as
  /// overrides on the submodel copy before the flattening.
  [[nodiscard]] std::expected<void, std::string> ml_flatten_instances(
      std::string_view source,
      const std::vector<JsonModelDef>& model_array,
      std::string_view format,
      const JsonModelDef& def,
      std::vector<MLFrame>& stack,
      std::map<std::string_view, CachedModel*>& memo,
      RuntimeGraph& g);
};

}  // namespace gtopt::stab
