// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      run_output.cpp
 * @brief     Run summary and AC operating point as JSON
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 */

#include <algorithm>
#include <complex>
#include <format>
#include <functional>
#include <numbers>
#include <string>
#include <string_view>
#include <utility>

#include <daw/json/daw_json_link.h>
#include <gtopt/atomic_file.hpp>
#include <gtopt_stability/json/json_run_output.hpp>
#include <gtopt_stability/run_output.hpp>

namespace gtopt::stab
{

RunOutput make_run_output(const NetworkCase& nc,
                          const Simulation& sim,
                          const SimulationOptions& opts,
                          const RunReport& rep)
{
  const double sb = nc.options.sbase();
  const auto& lf = sim.load_flow();
  const auto& s = rep.stats;
  RunOutput out {
      .solver = opts.solver,
      .linear_backend = rep.linear_backend,
      .t_end = opts.t_end,
      .wall_seconds = rep.wall_seconds,
      .init_residual = sim.init_residual(),
      .unknowns = static_cast<Int>(sim.problem().size()),
      .load_flow_iterations = lf.iterations,
      .load_flow_mismatch = lf.mismatch,
      .load_flow_tolerance = lf.tolerance,
      .load_flow_start = Name {lf_start_name(lf.start)},
      .load_flow_dv_operating_point = lf.dv_operating_point,
      .steps = static_cast<Int>(s.steps),
      .rejected_error = static_cast<Int>(s.rejected_error),
      .rejected_newton = static_cast<Int>(s.rejected_newton),
      .newton_iters = static_cast<Int>(s.newton_iters),
      .jac_evals = static_cast<Int>(s.jac_evals),
      .factorizations = static_cast<Int>(s.factorizations),
      .roots = static_cast<Int>(s.roots),
      .scheduled_events = rep.scheduled_events,
      .mode_events = rep.mode_events,
      .reinits = rep.reinits,
      .reinit_fallbacks = static_cast<Int>(rep.reinit_fallbacks),
      .continued_roots = static_cast<Int>(rep.continued_roots),
  };
  for (std::size_t i = 0; i < nc.bus_array.size() && i < lf.v.size(); ++i) {
    const auto& b = nc.bus_array[i];
    out.buses.push_back({
        .uid = b.uid,
        .name = b.name,
        .type = b.type.value_or(""),
        .vm = std::abs(lf.v[i]),
        .va_deg = std::arg(lf.v[i]) * 180.0 / std::numbers::pi,
    });
  }
  for (std::size_t g = 0; g < nc.generator_array.size() && g < lf.s_gen.size();
       ++g)
  {
    const auto& gen = nc.generator_array[g];
    out.generators.push_back({
        .uid = gen.uid,
        .name = gen.name,
        .bus = gen.bus,
        .p_mw = lf.s_gen[g].real() * sb,
        .q_mvar = lf.s_gen[g].imag() * sb,
    });
  }
  out.root_events = root_event_counts(sim.problem(), rep);
  for (const auto& lv : rep.limit_violations) {
    out.limit_violations.push_back({
        .device = lv.device,
        .model = lv.model,
        .count = static_cast<Int>(lv.count),
        .max_overshoot = lv.max_overshoot,
    });
  }
  if (const auto& c = s.condition; c.count > 0 || c.failures > 0) {
    out.newton_condition = NewtonConditionOut {
        .estimates = static_cast<Int>(c.count),
        .failures = static_cast<Int>(c.failures),
        .solves = static_cast<Int>(c.solves),
        .kappa_min = c.min,
        .kappa_median = c.median(),
        .kappa_max = c.max,
        .t_kappa_max = c.t_max,
        .event_kappa_max = Name {c.event_max},
        .matrix = Name {c.matrix},
    };
  }
  if (const auto& l = s.lu; l.shown) {
    out.newton_linear = NewtonLinearOut {
        .factors = static_cast<Int>(l.factors),
        .lu_growth_max = l.growth_max,
        .lu_growth_last = l.growth_last,
        .lu_perturbations = static_cast<Int>(l.perturbations),
        .lu_perturbed_factors = static_cast<Int>(l.perturbed_factors),
        .lu_block_pivots = static_cast<Int>(l.block_pivots),
        .lu_refined_solves = static_cast<Int>(l.refined_solves),
        .lu_refine_steps = static_cast<Int>(l.refine_steps),
        .lu_refine_steps_max = static_cast<Int>(l.refine_steps_max),
        .lu_berr_initial_max = l.berr_initial_max,
        .lu_berr_max = l.berr_max,
        .krylov_solves = static_cast<Int>(s.krylov_solves),
        .krylov_iters = static_cast<Int>(s.krylov_iters),
        .krylov_max_iters = static_cast<Int>(s.krylov_max_iters),
        .krylov_unconverged = static_cast<Int>(s.krylov_unconverged),
        .krylov_max_residual = s.krylov_max_residual,
    };
  }
  if (!rep.sigma_min.empty() || rep.sigma_min_failures > 0) {
    SigmaMinOut sm {
        .samples = static_cast<Int>(rep.sigma_min.size()),
        .failures = static_cast<Int>(rep.sigma_min_failures),
    };
    const auto& vars = sim.problem().vars();
    for (const auto& x : rep.sigma_min) {
      if (sm.t.empty() || x.sigma_min < sm.sigma_min_min) {
        sm.sigma_min_min = x.sigma_min;
        sm.t_min = x.t;
        sm.var_min = x.var < vars.size() ? vars[x.var].name : Name {};
      }
      sm.t.push_back(x.t);
      sm.sigma_min.push_back(x.sigma_min);
      sm.sigma_max.push_back(x.sigma_max);
    }
    if (!rep.sigma_min.empty()) {
      sm.sigma_min_first = rep.sigma_min.front().sigma_min;
      sm.sigma_min_last = rep.sigma_min.back().sigma_min;
    }
    out.sigma_min = std::move(sm);
  }
  out.root_duplicates = static_cast<Int>(
      std::ranges::fold_left(rep.root_duplicates, 0L, std::plus {}));
  const auto& ev = sim.topology().events();
  const auto count_action = [&ev](std::string_view action)
  {
    return static_cast<Int>(std::ranges::count_if(
        ev, [action](const SwitchingEvent& e) { return e.action == action; }));
  };
  out.relay_pickups = count_action("pickup");
  out.relay_resets = count_action("reset");
  return out;
}

Array<RootEventOut> root_event_counts(const DaeProblem& problem,
                                      const RunReport& rep)
{
  Array<RootEventOut> ev;
  for (std::size_t k = 0; k < rep.root_hits.size(); ++k) {
    if (rep.root_hits[k] == 0) {
      continue;
    }
    const auto [dev, local] = problem.root_owner(narrow_idx<RootTag>(k));
    ev.push_back({
        .device = dev != nullptr ? std::string {dev->name()} : std::string {},
        .model = dev != nullptr ? std::string {dev->model()} : std::string {},
        .root = local,
        .count = static_cast<Int>(rep.root_hits[k]),
        .duplicates = k < rep.root_duplicates.size()
            ? static_cast<Int>(rep.root_duplicates[k])
            : Int {0},
    });
  }
  std::ranges::stable_sort(ev, std::ranges::greater {}, &RootEventOut::count);
  return ev;
}

std::string run_output_json(const RunOutput& out)
{
  namespace opts = daw::json::options;
  auto text =
      daw::json::to_json(out,
                         opts::output_flags<opts::SerializationFormat::Pretty,
                                            opts::IndentationType::Space2>);
  text += '\n';
  return text;
}

std::expected<void, std::string> write_run_output(
    const std::filesystem::path& path, const RunOutput& out)
{
  // a temporary renamed over `path` when complete: an interrupted or
  // failed write never leaves a partial report
  if (auto r = gtopt::write_file_atomic(path, run_output_json(out)); !r) {
    return std::unexpected(
        std::format("cannot write '{}': {}", path.string(), r.error()));
  }
  return {};
}

}  // namespace gtopt::stab
