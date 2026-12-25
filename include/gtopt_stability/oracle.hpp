// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      oracle.hpp
 * @brief     Stability oracle prototype: system state + contingency → verdict
 * @date      2026-12-13
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * The minimal wiring of and the request API of the oracle
 * prototype (whitepaper §3, role 2): a models.json model library, the
 * state of an electrical system (the gtopt contract fields) and a
 * contingency go in; a verdict — stable or not, with one signed margin
 * per criterion — comes out.
 *
 * The pipeline reuses the standalone engine end to end:
 *
 *   models.json ──ModelLoader──┐
 *                              ├─ Simulation::build (extra_controllers:
 *   system + dynamics ────────┘   one BlockDiagramDae per model_instance,
 *                                 bound to its generator's machine by uid)
 *                              ── StabilityEnv::solve (the contingency,
 *                                 MarginTracker on every accepted step)
 *                              → OracleVerdict
 *
 * `make_model_instance_wiring` is the reusable piece on its own
 * (a `BuildOptions::extra_controllers` closure); `oracle_evaluate` is one
 * shot: build, solve, verdict.  What is NOT here:
 * the C ABI plugin table, bulk setters of an operating point, gradients.
 */

#pragma once

#include <expected>
#include <filesystem>
#include <functional>
#include <map>
#include <optional>
#include <span>
#include <string>
#include <string_view>

#include <gtopt_stability/models/model_loader.hpp>
#include <gtopt_stability/simulation.hpp>
#include <gtopt_stability/stability_env.hpp>

namespace gtopt::stab
{

/// One controller instance: a models.json model definition bound to one
/// generator (the `model_instance_array` of the `dynamics` foreign
/// section).  `params` are the record's CON values by
/// name (a TGOV1 instance carries r / t1 / t2 / t3 / dt / vmin / vmax);
/// a block parameter bound to a literal in the model needs no entry.
struct ModelInstance
{
  Uid uid {unknown_uid};
  Name name {};
  Uid generator {unknown_uid};  ///< the static generator it animates
  Name model {};  ///< a model definition of the request's models.json
  OptName role {};  ///< governor (default) | exciter | pss
  std::map<Name, Real> params {};  ///< the record's CON values
};

/// A request of the oracle prototype.  `system` holds the state of the
/// electrical system in the gtopt contract fields (buses, branches,
/// generators, demands; `options.f_base` / `s_base`, default 50 Hz / 100
/// MVA when unset); `dynamics` the machine and load-model records
/// that animate it (the dyn.json shape, machines keyed to the generators
/// by uid).  `contingency` is the event list of the evaluation (the same
/// `Event` shape as the side-car: bus / line / generator / demand carry
/// element uids).
struct OracleRequest
{
  std::vector<std::filesystem::path> models_files {};  ///< models.json set
  NetworkCase system {};
  DynamicSystem dynamics {};
  std::vector<ModelInstance> model_instances {};  ///< models.json instances
  Contingency contingency {};  ///< the events, element uids
  double horizon_t {10.0};  ///< [s]
  OracleOptions options {};
  bool record_trajectories {false};  ///< opt-in (debug: a second run)
  double output_dt {0.01};  ///< trajectory sampling [s]
};

/// One signed margin of the verdict (whitepaper §4.4): `margin.value` is
/// positive when the criterion is met, negative when violated, in
/// `margin.unit`; `margin.where` names the uids that set it and `t` when.
/// `margin.verdict` is not_evaluated when the run did not measure it.
struct OracleMetric
{
  std::string_view name {};  ///< angle_spread | nadir | rocof | voltage
  Margin margin {};
  double criterion {0.0};  ///< the threshold the margin measures against
};

/// The verdict: `stable` with one metric per criterion, plus what the
/// evaluation cost and — opt-in — the sampled trajectory of the run.
struct OracleVerdict
{
  /// Every criterion measured and met (OracleResult::stable).
  bool stable {false};
  std::vector<OracleMetric> metrics {};
  double shed_mw {0.0};
  double tripped_mw {0.0};
  OracleStats stats {};
  std::optional<Trajectory> trajectories {};
};

/// The type of `BuildOptions::extra_controllers`.
using ExtraControllersFn =
    std::function<std::expected<void, std::string>(ControllerBuild&)>;

/// The wiring: a `BuildOptions::extra_controllers` closure that
/// instantiates `instances` through `loader` — one `ModelLoader::compile`
/// per instance and one `BlockDiagramDae` per instance, bound to the
/// machine of the instance's generator uid (the same wiring a registry
/// record array gets, `build_graph_devices`).  Empty `instances`: an
/// empty closure (no extra controllers).  The returned closure captures
/// `loader` by reference: the loader must outlive every build that uses
/// it (its compiled graphs' views point into it).
[[nodiscard]] std::expected<ExtraControllersFn, std::string>
make_model_instance_wiring(ModelLoader& loader,
                           std::span<const ModelInstance> instances);

/// One oracle evaluation: validate, load the models.json set, build the
/// environment (topology + machines + the model instances) and solve the
/// contingency over `horizon_t`.  Deterministic: the same request gives
/// the bit-identical verdict.  With `request.record_trajectories` the
/// verdict carries the sampled trajectory of a second run of the same
/// environment, from the same initial point, over the whole horizon (the
/// margin run records none and may stop early).
[[nodiscard]] std::expected<OracleVerdict, EnvError> oracle_evaluate(
    const OracleRequest& request);

/// Parse an oracle request document (`json/json_oracle.hpp`); relative
/// `models_file` paths resolve against `base_dir` (a request file's
/// directory).  Every demand `zip` becomes a `zip_load_array` record —
/// absent `zip`: constant power (pp = qp = 1, the default of the contract);
/// given: the shares (a triple entirely unset defaults to constant power too);
/// each triple must sum to 1.
[[nodiscard]] std::expected<OracleRequest, std::string> parse_oracle_request(
    std::string text, const std::filesystem::path& base_dir = {});

/// The verdict as JSON (`gtopt-stab-oracle-result/1`).
[[nodiscard]] std::string oracle_verdict_to_json(const OracleVerdict& verdict);

}  // namespace gtopt::stab
