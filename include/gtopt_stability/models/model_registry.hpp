// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      model_registry.hpp
 * @brief     Registry of the dynamic models (ModelKind): build, schema
 *            block graph, field table
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * One `ModelKind` per `*_array` of the dyn.json side-car.  A model
 * declared as a block graph (controller_graphs.cpp) brings everything
 * from that one declaration: `Simulation::build` creates its devices
 * through `build`, the schema registry reads `schema` (the GUI block
 * diagram), the tests read `graph_problems` and `field_names`.
 *
 * Adding a controller model: its parameter struct + daw contract
 * (dynamic.hpp, json_dynamic.hpp), one `GraphDecl` with its `FieldDecl`
 * table, one registry row.  simulation.cpp does not change.
 *
 * Machines are listed (role, array) but still built by simulation.cpp;
 * models with a contract and no graph yet (ESST1A, ...) are listed with
 * their role only (validate_case rejects their records).
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include <expected>
#include <functional>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <gtopt_stability/dynamic.hpp>
#include <gtopt_stability/schema.hpp>

namespace gtopt::stab
{

class BusFrequencyBank;
class NetworkDae;

class BlockDiagramDae;
class DaeDevice;
class DaeProblem;
class MachineDae;
class RegcaDae;
class SignalSource;
struct DaeContext;
struct JsonModelDef;
class ModelLoader;

enum class ModelRole : std::uint8_t
{
  machine,
  exciter,
  governor,
  pss,
  load,
  converter,
  facts,  ///< shunt FACTS devices (SVC, STATCOM)
  hvdc,  ///< HVDC links (both converters and the DC circuit)
  /// electrical controller of a converter (REEC_A/B): a graph with
  /// target "converter", bound to the REGC_A of its generator
  converter_control,
  /// plant controller (REPC_A): drives the converter_control devices it
  /// names (GraphDecl::fanout) through init_fallback slots
  plant_control,
  /// excitation limiters (IEEE 421.5-2016 §9-§11): over-excitation
  /// (OEL2C), under-excitation (UEL1, UEL2C) and stator current (SCL1C)
  /// limiters of a generator; they drive slot inputs of its exciter
  /// (`slot.oel.*`, `slot.uel.*`, `slot.scl.*`)
  oel,
  uel,
  scl,
};

[[nodiscard]] constexpr std::string_view to_string(ModelRole r) noexcept
{
  switch (r) {
    case ModelRole::machine:
      return "machine";
    case ModelRole::exciter:
      return "exciter";
    case ModelRole::governor:
      return "governor";
    case ModelRole::pss:
      return "pss";
    case ModelRole::load:
      return "load";
    case ModelRole::converter:
      return "converter";
    case ModelRole::facts:
      return "facts";
    case ModelRole::hvdc:
      return "hvdc";
    case ModelRole::converter_control:
      return "converter_control";
    case ModelRole::plant_control:
      return "plant_control";
    case ModelRole::oel:
      return "oel";
    case ModelRole::uel:
      return "uel";
    case ModelRole::scl:
      return "scl";
  }
  return "";
}

/// A controller device built from the registry.
struct BuiltController
{
  Uid generator {unknown_uid};
  ModelRole role {ModelRole::exciter};
  BlockDiagramDae* device {nullptr};
  Uid uid {unknown_uid};  ///< the record's uid
  /// A producer's consumers (GraphDecl::fanout; empty: same generator)
  /// and their share of its outputs.
  std::vector<Uid> targets {};
  bool share_init {false};
};

/// What a controller build needs from Simulation::build.
struct ControllerBuild
{
  const DaeContext* ctx {nullptr};
  DaeProblem* problem {nullptr};
  /// Shared bus-frequency devices (bus.f / bus.df inputs).
  BusFrequencyBank* bus_frequency {nullptr};
  /// The machine of a generator uid (error text names `what`).
  std::function<std::expected<MachineDae*, std::string>(Uid, std::string_view)>
      machine_for;
  /// The converter (REGC_A / REGC_B / REGC_C) of a generator uid
  /// (graphs with target "converter"); unset: such a graph is an error.
  std::function<std::expected<SignalSource*, std::string>(Uid,
                                                          std::string_view)>
      converter_for;
  /// Bus index of a bus uid (−1: unknown); the bus.* inputs with a
  /// `bus` field.  Unset: such an input is an error.
  std::function<int(Uid)> bus_index;
  /// Branch index of a line uid (−1: unknown) and the network of the
  /// branches: the branch.* inputs.  Unset: such an input is an error.
  std::function<int(Uid)> branch_index;
  const NetworkDae* network {nullptr};
  std::vector<BuiltController> built {};
  /// Every controller device with its generator (graph and native), for
  /// the reference_change events.
  std::vector<std::pair<Uid, DaeDevice*>> controllers {};
};

/// The outcome of ModelKind::json_parity over the records of one array.
struct GraphParity
{
  std::size_t records {0};  ///< records compiled both ways
  /// one line per difference or compile error, "<record>: <what>"
  std::vector<std::string> diffs {};
};

struct ModelKind
{
  std::string_view name {};  ///< "sexs"
  std::string_view array {};  ///< "sexs_array"
  ModelRole role {ModelRole::machine};
  std::string_view description {};  ///< one line for the schema / GUI
  /// What the model was validated against (docs/dyn-json.md, "Validation
  /// labels"): pss_e-verified | openipsl-verified | openipsl-unverified |
  /// psd-only | andes | dynawo | reduction-only | analytic; empty: not
  /// yet validated
  std::string_view validation {};
  /// The block diagram for the schema registry (nullptr: none).
  std::optional<SchemaBlockGraph> (*schema)() = nullptr;
  /// Problems of the declaration (empty: none; checked at compile time
  /// too).
  std::vector<std::string> (*graph_problems)() = nullptr;
  /// Fields block parameters may name.
  std::vector<std::string_view> (*field_names)() = nullptr;
  /// Every field of the graph table, the derived ones included (fields
  /// computed from others that bindings may still name: REEC_D names
  /// its VDL table points vq1.. vq10, derived from the record arrays).
  std::vector<std::string_view> (*field_names_all)() = nullptr;
  /// Add one device per record of the array (nullptr: built elsewhere).
  std::expected<void, std::string> (*build)(const DynamicSystem&,
                                            ControllerBuild&) = nullptr;
  /// Contract only (schema, importers) without a DAE: the number of
  /// records of the array in a side-car (nullptr: the model is simulated).
  std::size_t (*contract_records)(const DynamicSystem&) = nullptr;
  /// The block graph as a models.json definition (`--dump-models`, the
  /// bundled library; nullptr: not a block graph).  A graph with native
  /// hooks sets `fanout` / `init_finish` to the model name: the loader
  /// rejects such a definition until those hooks exist as data.
  void (*model_json)(JsonModelDef& out) = nullptr;
  /// The parity of the models.json form with the compiled table: every
  /// record of the model's array in `dyn` compiled both ways (the
  /// model, by name, from `loader`; its CONs through the record's
  /// FieldDecl table) and compared bit by bit (`compiled_graph_diff`).
  GraphParity (*json_parity)(const DynamicSystem& dyn,
                             ModelLoader& loader) = nullptr;
};

[[nodiscard]] std::span<const ModelKind> model_registry() noexcept;
[[nodiscard]] const ModelKind* find_model_kind(std::string_view name) noexcept;

/// Every block-graph model of the registry as one models.json document
/// (gtopt-stab-models/1, pretty-printed, `gtopt_dyn --dump-models`):
/// the source of the bundled library files.  `names`: only these models
/// (empty: all); an unknown or non-graph name is the error.  Models with
/// native hooks are included with their hook names (see
/// ModelKind::model_json).
[[nodiscard]] std::expected<std::string, std::string> dump_models_json(
    std::span<const std::string_view> names = {});

/// The models of the schema with no DAE yet (contract only).
[[nodiscard]] std::vector<const ModelKind*> contract_only_models();

/// One error line per contract-only model a side-car uses ("model ESST1A
/// is not implemented ..."); empty when every record can be simulated.
[[nodiscard]] std::vector<std::string> contract_only_errors(
    const DynamicSystem& dyn);

class SignalSource;

/// The device a graph record binds to: the converter of `generator` for
/// target "converter" (cb.converter_for), else its machine
/// (cb.machine_for); `what` names the record in errors.
[[nodiscard]] std::expected<SignalSource*, std::string> bound_source(
    std::string_view target,
    Uid generator,
    std::string_view what,
    const ControllerBuild& cb);

/// Build every registered controller (registry order).
[[nodiscard]] std::expected<void, std::string> build_controllers(
    const DynamicSystem& dyn, ControllerBuild& cb);

/// Wire the slot signals of the devices in `cb.built`: a producer's
/// output into the devices of the consumer role on its generator (the
/// PSS output into the exciter) or into the records it names
/// (GraphDecl::fanout: a plant controller's units); an init_fallback
/// input takes one producer.  After build_controllers and any extra
/// devices.
[[nodiscard]] std::expected<void, std::string> link_controllers(
    ControllerBuild& cb);

}  // namespace gtopt::stab
