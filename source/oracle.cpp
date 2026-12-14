// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      oracle.cpp
 * @brief     Stability oracle prototype: wiring + one-shot evaluation
 * @date      2026-12-13
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 */

#include <gtopt_stability/oracle.hpp>

#include <cmath>
#include <format>
#include <utility>

#include <daw/json/daw_json_link.h>

#include <gtopt/json/json_parse_policy.hpp>
#include <gtopt_stability/json/json_oracle.hpp>
#include <gtopt_stability/json/json_text.hpp>
#include <gtopt_stability/models/model_registry.hpp>

namespace gtopt::stab
{

namespace
{

/// One instance record's CON values (a name → value map is the whole
/// record of a prototype instance).
class MapParamResolver final : public ParamResolver
{
public:
  explicit MapParamResolver(const std::map<Name, Real>& params)
      : m_params_(&params)
  {
  }

  [[nodiscard]] std::optional<double> find(std::string_view name) const override
  {
    const auto it = m_params_->find(Name {name});
    if (it == m_params_->end()) {
      return std::nullopt;
    }
    return it->second;
  }

private:
  const std::map<Name, Real>* m_params_;
};

[[nodiscard]] std::expected<ModelRole, std::string> oracle_role(
    const ModelInstance& inst)
{
  const std::string_view role = inst.role.value_or("governor");
  if (role == "governor") {
    return ModelRole::governor;
  }
  if (role == "exciter") {
    return ModelRole::exciter;
  }
  if (role == "pss") {
    return ModelRole::pss;
  }
  return std::unexpected(std::format(
      "instance '{}': role '{}' is not governor | exciter | pss",
      inst.name,
      role));
}

[[nodiscard]] EnvError oracle_input(std::string message)
{
  return {.code = EnvStatus::input, .message = std::move(message)};
}

/// What the margin of `name` measures against (OracleOptions::criteria).
[[nodiscard]] double oracle_criterion(std::string_view name,
                                      const OracleOptions& opts,
                                      double f_base)
{
  if (name == "nadir") {
    return opts.criteria.nadir_hz.value_or(f_base - 1.2);
  }
  if (name == "rocof") {
    return opts.criteria.rocof_hz_s;
  }
  if (name == "voltage") {
    return opts.criteria.voltage_pu;
  }
  return opts.criteria.angle_spread_rad;  // angle_spread
}

}  // namespace

std::expected<ExtraControllersFn, std::string> make_model_instance_wiring(
    ModelLoader& loader, std::span<const ModelInstance> instances)
{
  struct Wired
  {
    const ModelInstance* inst {};
    ModelRole role {ModelRole::governor};
  };
  std::vector<Wired> wired;
  wired.reserve(instances.size());
  for (const auto& inst : instances) {
    if (!loader.contains(inst.model)) {
      return std::unexpected(
          std::format("instance '{}': model '{}' is not in the models.json",
                      inst.name,
                      inst.model));
    }
    auto role = oracle_role(inst);
    if (!role) {
      return std::unexpected(std::move(role.error()));
    }
    wired.push_back({.inst = &inst, .role = *role});
  }
  if (wired.empty()) {
    return ExtraControllersFn {};
  }
  return [&loader, wired = std::move(wired)](
             ControllerBuild& cb) -> std::expected<void, std::string>
  {
    for (const auto& w : wired) {
      const auto& inst = *w.inst;
      auto src = bound_source("machine", inst.generator, inst.name, cb);
      if (!src) {
        return std::unexpected(src.error());
      }
      MapParamResolver resolver {inst.params};
      auto compiled = loader.compile(inst.model, resolver);
      if (!compiled) {
        return std::unexpected(std::format(
            "instance '{}': {}", inst.name, compiled.error()));
      }
      BlockDiagramDae* raw = nullptr;
      try {
        if (auto r = resolve_buses(*compiled, cb.bus_index); !r) {
          return std::unexpected(
              std::format("instance '{}': {}", inst.name, r.error()));
        }
        if (auto r = resolve_branches(*compiled, cb.branch_index, cb.network);
            !r)
        {
          return std::unexpected(
              std::format("instance '{}': {}", inst.name, r.error()));
        }
        auto dev = std::make_unique<BlockDiagramDae>(*cb.ctx,
                                                     inst.name,
                                                     std::move(*compiled),
                                                     **src,
                                                     cb.bus_frequency);
        raw = dev.get();
        cb.problem->add_device(std::move(dev));  // declares the unknowns
      } catch (const std::invalid_argument& e) {
        return std::unexpected(
            std::format("instance '{}': {}", inst.name, e.what()));
      }
      cb.built.push_back({
          .generator = inst.generator,
          .role = w.role,
          .device = raw,
          .uid = inst.uid,
      });
      cb.controllers.emplace_back(inst.generator, raw);
    }
    return {};
  };
}

std::expected<OracleVerdict, EnvError> oracle_evaluate(
    const OracleRequest& request)
{
  const double f_base = request.system.options.fbase();
  if (request.system.options.f_base && !(f_base > 0.0)) {
    return std::unexpected(oracle_input(std::format(
        "f_base = {} must be > 0 (#1062)", f_base)));
  }
  if (!(request.horizon_t > 0.0)) {
    return std::unexpected(
        oracle_input(std::format("horizon_t = {} must be > 0",
                                 request.horizon_t)));
  }
  ModelLoader loader;  // outlives the env and the trajectory build
  for (const auto& file : request.models_files) {
    if (auto r = loader.load_file(file); !r) {
      return std::unexpected(
          oracle_input(std::format("models.json: {}", r.error())));
    }
  }
  auto wiring = make_model_instance_wiring(loader, request.model_instances);
  if (!wiring) {
    return std::unexpected(oracle_input(wiring.error()));
  }
  EnvOptions env_opts {};
  env_opts.build.extra_controllers = *wiring;
  auto env = StabilityEnv::build(request.system, request.dynamics, env_opts);
  if (!env) {
    return std::unexpected(std::move(env.error()));
  }
  OracleOptions opts = request.options;
  opts.t_end = request.horizon_t;
  auto result = (*env)->solve({request.contingency}, opts);
  if (!result) {
    return std::unexpected(std::move(result.error()));
  }
  OracleVerdict verdict {
      .stable = result->stable,
      .shed_mw = result->shed_mw,
      .tripped_mw = result->tripped_mw,
      .stats = result->stats,
  };
  const auto metric = [&](std::string_view name, const Margin& m)
  {
    verdict.metrics.push_back(OracleMetric {
        .name = name,
        .margin = m,
        .criterion = oracle_criterion(name, opts, f_base),
    });
  };
  metric("angle_spread", result->angle);
  metric("nadir", result->nadir);
  metric("rocof", result->rocof);
  metric("voltage", result->voltage);
  if (request.record_trajectories) {
    // the margin run records none (oracle mode): a second, identical
    // build and run samples the trajectory (bit-identical: a fresh build
    // is deterministic)
    BuildOptions build_opts {};
    build_opts.extra_controllers = *wiring;
    auto sim = Simulation::build(request.system, request.dynamics, build_opts);
    if (!sim) {
      return std::unexpected(
          EnvError {.code = EnvStatus::input, .message = sim.error()});
    }
    (*sim)->set_extra_events(request.contingency);
    SimulationOptions so {};
    so.solver = opts.solver;
    so.dae = opts.dae;
    so.t_end = request.horizon_t;
    so.output_dt = request.output_dt;
    so.record_trajectory = true;
    Trajectory traj;
    auto rep = (*sim)->run(so, traj);
    if (!rep) {
      return std::unexpected(
          EnvError {.code = EnvStatus::solve, .message = rep.error()});
    }
    verdict.trajectories = std::move(traj);
  }
  return verdict;
}

std::expected<OracleRequest, std::string> parse_oracle_request(
    std::string text, const std::filesystem::path& base_dir)
{
  if (auto ok = require_utf8(text); !ok) {
    return std::unexpected(std::move(ok.error()));
  }
  OracleRequestFile file;
  try {
    file = daw::json::from_json<OracleRequestFile>(
        gtopt::json_document(text), gtopt::StrictParsePolicy);
  } catch (const daw::json::json_exception& e) {
    return std::unexpected(std::format(
        "JSON: {} near '{}'",
        e.reason(),
        std::string_view {e.parse_location() != nullptr ? e.parse_location()
                                                        : ""}
            .substr(0, 40)));
  }
  if (file.format != "gtopt-stab-oracle/1") {
    return std::unexpected(std::format(
        "format '{}': expected gtopt-stab-oracle/1", file.format));
  }
  OracleRequest request {};
  if (file.models_file && !file.models_file->empty()) {
    std::filesystem::path path {*file.models_file};
    if (path.is_relative() && !base_dir.empty()) {
      path = base_dir / path;
    }
    request.models_files.push_back(std::move(path));
  }
  request.system.options = std::move(file.system.options);
  request.system.bus_array = std::move(file.system.bus_array);
  request.system.line_array = std::move(file.system.line_array);
  request.system.generator_array = std::move(file.system.generator_array);
  request.dynamics = std::move(file.dynamics);
  // the demand zip of the gtopt contract (#1062): given shares verbatim
  // (each triple sums to 1), absent: constant power (pp = qp = 1) — both
  // become explicit zip_load records, so the engine's no-record default
  // (all impedance) never leaks in
  for (auto& d : file.system.demand_array) {
    ZipLoad zip {
        .uid = d.uid,
        .name = d.name,
        .demand = d.uid,
    };
    if (d.zip) {
      zip.pz = d.zip->pz.value_or(0.0);
      zip.pi = d.zip->pi.value_or(0.0);
      zip.pp = d.zip->pp.value_or(0.0);
      zip.qz = d.zip->qz.value_or(0.0);
      zip.qi = d.zip->qi.value_or(0.0);
      zip.qp = d.zip->qp.value_or(0.0);
      // a triple entirely unset defaults to constant power (like an
      // absent zip): the given shares are deltas over that default
      if (!d.zip->pz && !d.zip->pi && !d.zip->pp) {
        zip.pp = 1.0;
      }
      if (!d.zip->qz && !d.zip->qi && !d.zip->qp) {
        zip.qp = 1.0;
      }
      const auto check =
          [&](double z, double i, double p, const char* what)
          -> std::expected<void, std::string>
      {
        const double sum = z + i + p;
        if (std::abs(sum - 1.0) > 1e-6) {
          return std::unexpected(std::format(
              "demand '{}': zip {} shares sum to {}, expected 1",
              d.name,
              what,
              sum));
        }
        return std::expected<void, std::string> {};
      };
      if (auto r = check(*zip.pz, *zip.pi, *zip.pp, "P");
          !r)
      {
        return std::unexpected(r.error());
      }
      if (auto r = check(*zip.qz, *zip.qi, *zip.qp, "Q"); !r) {
        return std::unexpected(r.error());
      }
    } else {
      // constant power (#1062): every share explicit — an unset share
      // reads as the engine's all-impedance default (pz = qz = 1)
      zip.pz = 0.0;
      zip.pi = 0.0;
      zip.pp = 1.0;
      zip.qz = 0.0;
      zip.qi = 0.0;
      zip.qp = 1.0;
    }
    request.dynamics.zip_load_array.push_back(std::move(zip));
    StabDemand demand {
        .uid = d.uid,
        .name = std::move(d.name),
        .bus = d.bus,
        .p = d.p,
        .q = d.q,
    };
    request.system.demand_array.push_back(std::move(demand));
  }
  request.model_instances = std::move(file.model_instance_array);
  request.contingency = std::move(file.contingency);
  if (file.horizon_t) {
    request.horizon_t = *file.horizon_t;
  }
  const OracleFileOptions& o = file.options;
  if (o.solver) {
    request.options.solver = *o.solver;
  }
  if (o.rtol) {
    request.options.dae.rtol = *o.rtol;
  }
  if (o.atol) {
    request.options.dae.atol = *o.atol;
  }
  if (o.record_trajectories) {
    request.record_trajectories = *o.record_trajectories;
  }
  if (o.output_dt) {
    request.output_dt = *o.output_dt;
  }
  auto& crit = request.options.criteria;
  if (o.angle_spread_rad) {
    crit.angle_spread_rad = *o.angle_spread_rad;
  }
  if (o.nadir_hz) {
    crit.nadir_hz = *o.nadir_hz;
  }
  if (o.rocof_hz_s) {
    crit.rocof_hz_s = *o.rocof_hz_s;
  }
  if (o.rocof_window_s) {
    crit.rocof_window_s = *o.rocof_window_s;
  }
  if (o.voltage_pu) {
    crit.voltage_pu = *o.voltage_pu;
  }
  if (o.voltage_recovery_s) {
    crit.voltage_recovery_s = *o.voltage_recovery_s;
  }
  if (o.early_stop) {
    request.options.stop.on = *o.early_stop;
  }
  return request;
}

std::string oracle_verdict_to_json(const OracleVerdict& verdict)
{
  OracleVerdictOut out {};
  out.stable = verdict.stable;
  out.shed_mw = verdict.shed_mw;
  out.tripped_mw = verdict.tripped_mw;
  out.stats = {
      .steps = verdict.stats.steps,
      .newton_iters = verdict.stats.newton_iters,
      .factorizations = verdict.stats.factorizations,
      .mode_events = verdict.stats.mode_events,
      .t_final = verdict.stats.t_final,
      .stopped_early = verdict.stats.stopped_early,
  };
  for (const auto& m : verdict.metrics) {
    MetricOut mo {
        .name = std::string {m.name},
        .unit = std::string {m.margin.unit},
        .criterion = m.criterion,
        .t = m.margin.t,
    };
    if (std::isfinite(m.margin.value)) {
      mo.margin = m.margin.value;
    }
    for (const Uid uid : m.margin.where) {
      if (uid != unknown_uid) {
        mo.where.push_back(uid);
      }
    }
    out.metrics.push_back(std::move(mo));
  }
  out.trajectories = verdict.trajectories;
  namespace opts = daw::json::options;
  auto text = daw::json::to_json(
      out, opts::output_flags<opts::SerializationFormat::Pretty,
                              opts::IndentationType::Space2>);
  text += '\n';
  return text;
}

}  // namespace gtopt::stab
