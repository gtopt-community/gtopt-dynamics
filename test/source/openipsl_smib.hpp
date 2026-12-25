// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      openipsl_smib.hpp
 * @brief     Comparison harness of the OpenIPSL PSS/E SMIB tests
 *            (cases/openipsl_psse): one network, one dyn.json and one
 *            OpenModelica reference per OpenIPSL test
 *
 * Every OpenIPSL test of a PSS/E machine or control
 * (OpenIPSL.Tests.Machines.PSSE.*, OpenIPSL.Tests.Controls.PSSE.*)
 * extends Tests.BaseClasses.SMIB: the unit under test at GEN1 (40 MW),
 * GENCLS H = 0 behind X'd 0.2 at GEN2, a bolted fault at bus FAULT
 * 2.00-2.15 s, 10 s.  The references are OpenModelica 1.27.1 runs of
 * those tests with the load at constant impedance
 * (cases/openipsl_psse/reference/<NAME>_Z.mo), columns selected by
 * reference/extract_reference.py into <name>.csv.zst.
 */

#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <format>
#include <functional>
#include <map>
#include <print>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt/csv_table_writer.hpp>
#include <gtopt_stability/models/block_diagram_dae.hpp>
#include <gtopt_stability/simulation.hpp>
#include <gtopt_stability/trajectory_output.hpp>

#include "error_of.hpp"
#include "jacobian_fd.hpp"
#include "test_helpers.hpp"

namespace gtopt::stab::test
{

/// Reference series by column name (header row of the CSV).
inline std::map<std::string, std::vector<std::pair<double, double>>> read_named(
    const std::filesystem::path& path)
{
  auto csv = read_csv_strings_file(path);
  if (!csv) {
    throw std::runtime_error(csv.error());
  }
  std::map<std::string, std::vector<std::pair<double, double>>> out;
  const auto& h = csv->header;
  for (std::size_t c = 1; c < h.size(); ++c) {
    auto& s = out[h[c]];
    s.reserve(csv->rows.size());
    for (const auto& r : csv->rows) {
      if (r.size() > c) {
        s.emplace_back(std::stod(r[0]), std::stod(r[c]));
      }
    }
  }
  return out;
}

/// One signal of the comparison: a reference column and the gtopt
/// unknown (or derived signal, `<machine>.pe` / `.qe`) it is read from.
struct OipslSignal
{
  std::string_view ref {};  ///< column of the reference CSV
  /// gtopt column ("" = |V GEN1|; "@efd" / "@pm" / "@vs" = that output
  /// of the controller driving GEN1's machine)
  std::string_view var {};
  std::string_view label {};
};

struct OipslResult
{
  std::map<std::string, double, std::less<>> max_err {};
  [[nodiscard]] double operator[](std::string_view k) const
  {
    const auto it = max_err.find(k);
    return it == max_err.end() ? 1e30 : it->second;
  }
};

/// Name of the unknown carrying a controller output (`efd`, `pm`, `vs`)
/// of the controllers of `generator` (1: the unit under test of the
/// OpenIPSL SMIB); "" if none.
inline std::string controller_output(const Simulation& sim,
                                     std::string_view out,
                                     Uid generator = Uid {1})
{
  const auto& vars = sim.problem().vars();
  for (const auto& [gen, d] : sim.controllers()) {
    if (gen != generator) {
      continue;
    }
    if (const auto* g = dynamic_cast<const BlockDiagramDae*>(d)) {
      if (const auto v = g->output_var(out); v.has_value()) {
        return vars[v.value().pos()].name;
      }
      continue;
    }
    if (auto n = std::format("{}.{}", d->name(), out); sim.var_index(n) >= 0) {
      return n;
    }
  }
  return {};
}

/// Run cases/openipsl_psse/<dyn> to 10 s (rtol 1e-7, atol 1e-9, h_max
/// 5 ms, output every 1 ms) and compare with reference/<ref>.csv.zst outside
/// the switching instants (2.00 and 2.15 s, ±1 ms).  δ is compared after
/// removing the initial offset (OpenIPSL's angle reference is the GEN1 bus
/// angle of its power flow, gtopt's the slack).  Prints one markdown row per
/// signal: "| OpenIPSL <title> | <signal> | <max error> |".
inline OipslResult run_openipsl_smib(
    std::string_view title,
    std::string_view dyn,
    std::string_view ref,
    const std::vector<OipslSignal>& extra,
    const std::function<void(DynamicSystem&)>& tweak = {})
{
  auto c = load_case("openipsl_psse/openipsl_psse.json",
                     std::format("openipsl_psse/{}.dyn.json", dyn));
  if (tweak) {
    tweak(c.dyn);
  }
  auto built = Simulation::build(c.net, c.dyn);
  REQUIRE_MESSAGE(built.has_value(), error_of(built));
  auto& sim = **built;
  SimulationOptions opts;
  opts.t_end = 10.0;
  // 1 ms: the reference has samples at its own internal events (e.g.
  // 2.0021 s); a coarser grid interpolates across the fault step
  opts.output_dt = 0.001;
  opts.dae.rtol = 1e-7;
  opts.dae.atol = 1e-9;
  opts.dae.h_max = 5e-3;
  Trajectory traj;
  auto rep = sim.run(opts, traj);
  REQUIRE_MESSAGE(rep.has_value(), error_of(rep));
  const auto refs = read_named(
      case_path(std::format("openipsl_psse/reference/{}.csv.zst", ref)));
  REQUIRE(refs.contains("v_gen1"));
  REQUIRE(refs.at("v_gen1").size() > 2000);

  std::vector<OipslSignal> sig {
      {.ref = "v_gen1", .var = "", .label = "|V GEN1|"},
      {.ref = "delta", .var = "G1.delta", .label = "δ"},
      {.ref = "dw", .var = "G1.dw", .label = "Δω"},
      {.ref = "p", .var = "G1.pe", .label = "P"},
      {.ref = "q", .var = "G1.qe", .label = "Q"},
  };
  // "@efd" etc.: resolved to the controller's output unknown
  std::vector<std::string> resolved;
  resolved.reserve(extra.size());
  for (const auto& s : extra) {
    resolved.emplace_back(s.var.starts_with('@')
                              ? controller_output(sim, s.var.substr(1))
                              : std::string {s.var});
    REQUIRE_MESSAGE(!resolved.back().empty(), std::string {s.var});
  }
  for (std::size_t i = 0; i < extra.size(); ++i) {
    sig.push_back(
        {.ref = extra[i].ref, .var = resolved[i], .label = extra[i].label});
  }
  std::vector<std::string> derived;
  for (const auto& s : sig) {
    if (!s.var.empty() && traj.column(s.var) < 0) {
      derived.emplace_back(s.var);
    }
  }
  Trajectory dtraj;
  if (!derived.empty()) {
    auto d = select_signals(sim, traj, derived);
    REQUIRE_MESSAGE(d.has_value(), error_of(d));
    dtraj = std::move(*d);
  }
  const int cr = traj.column("GEN1.vr");
  const int ci = traj.column("GEN1.vi");
  REQUIRE((cr >= 0 && ci >= 0));
  const auto value = [&](std::string_view var, double t)
  {
    if (var.empty()) {
      return std::hypot(traj.at(cr, t), traj.at(ci, t));
    }
    if (const int col = traj.column(var); col >= 0) {
      return traj.at(col, t);
    }
    return dtraj.at(dtraj.column(var), t);
  };
  const auto err = [](const auto& r, const auto& f)
  {
    return std::max({compare(r, f, 0.0, 1.999).max,
                     compare(r, f, 2.001, 2.149).max,
                     compare(r, f, 2.151, 10.0).max});
  };
  OipslResult out;
  for (const auto& s : sig) {
    const auto it = refs.find(std::string {s.ref});
    if (it == refs.end()) {
      continue;
    }
    if (!s.var.empty() && traj.column(s.var) < 0 && dtraj.column(s.var) < 0) {
      FAIL_CHECK(std::format("no column {}", s.var));
      continue;
    }
    double off = 0.0;
    if (s.ref == "delta") {
      off = value(s.var, 0.0) - it->second.front().second;
    }
    const double e =
        err(it->second, [&](double t) { return value(s.var, t) - off; });
    out.max_err.emplace(std::string {s.ref}, e);
    std::println("| OpenIPSL {} | {} | {:.2e} |", title, s.label, e);
  }
  return out;
}

/// cases/openipsl_psse/<dyn>.dyn.json on the shared SMIB network.
inline LoadedCase oipsl_case(std::string_view dyn)
{
  return load_case("openipsl_psse/openipsl_psse.json",
                   std::format("openipsl_psse/{}.dyn.json", dyn));
}

/// max |z(t) − z(0)| of a run without events (flat start); also checks
/// the initial residual.
inline double oipsl_flat_drift(std::string_view dyn, double t_end)
{
  auto c = oipsl_case(dyn);
  c.dyn.event_array.clear();
  auto sim = Simulation::build(c.net, c.dyn);
  REQUIRE_MESSAGE(sim.has_value(), error_of(sim));
  CHECK((*sim)->init_residual() < 1e-8);
  SimulationOptions opts;
  opts.t_end = t_end;
  opts.output_dt = 0.5;
  Trajectory traj;
  auto rep = (*sim)->run(opts, traj);
  REQUIRE_MESSAGE(rep.has_value(), error_of(rep));
  double drift = 0.0;
  for (const auto& zs : traj.z) {
    for (std::size_t i = 0; i < zs.size(); ++i) {
      drift = std::max(drift, std::abs(zs[i] - traj.z.front()[i]));
    }
  }
  return drift;
}

/// FD Jacobian mismatches at a perturbed initial state (all modes free).
inline int oipsl_fd_mismatches(std::string_view dyn)
{
  auto c = oipsl_case(dyn);
  c.dyn.event_array.clear();
  auto sim = Simulation::build(c.net, c.dyn);
  REQUIRE_MESSAGE(sim.has_value(), error_of(sim));
  std::vector<double> z((*sim)->initial_state().begin(),
                        (*sim)->initial_state().end());
  for (std::size_t i = 0; i < z.size(); ++i) {
    z[i] += 0.003 * std::sin((1.7 * static_cast<double>(i)) + 0.3)
        * std::max(0.1, std::abs(z[i]));
  }
  auto& pb = (*sim)->problem();
  (void)pb.update_modes(0.0, z);
  std::vector<std::string> msgs;
  const int bad = fd_jacobian_mismatches(pb, z, 0.0, &msgs);
  for (const auto& m : msgs) {
    MESSAGE(m);
  }
  return bad;
}

/// FD Jacobian check with each root of `device` forced on (one build per
/// root); returns the number of roots checked.
inline int oipsl_each_mode(std::string_view dyn, std::string_view device)
{
  auto c = oipsl_case(dyn);
  c.dyn.event_array.clear();
  return check_each_mode(
      [&] -> std::expected<std::unique_ptr<Simulation>, std::string>
      { return Simulation::build(c.net, c.dyn); },
      device);
}

/// Range of one unknown over the SMIB fault run (10 s) after `tweak`, and
/// its value at t = 0 and at the end.
struct OipslRange
{
  double lo {0.0};
  double hi {0.0};
  double first {0.0};
  double last {0.0};
};

inline OipslRange oipsl_range(std::string_view dyn,
                              std::string_view var,
                              const std::function<void(DynamicSystem&)>& tweak,
                              double t_end = 10.0)
{
  auto c = oipsl_case(dyn);
  tweak(c.dyn);
  auto built = Simulation::build(c.net, c.dyn);
  REQUIRE_MESSAGE(built.has_value(), error_of(built));
  auto& sim = **built;
  const std::string name = var.starts_with('@')
      ? controller_output(sim, var.substr(1))
      : std::string {var};
  SimulationOptions opts;
  opts.t_end = t_end;
  opts.output_dt = 0.005;
  opts.dae.h_max = 5e-3;
  Trajectory traj;
  auto rep = sim.run(opts, traj);
  REQUIRE_MESSAGE(rep.has_value(), error_of(rep));
  const int col = traj.column(name);
  REQUIRE_MESSAGE(col >= 0, name);
  OipslRange r {
      .lo = 1e30,
      .hi = -1e30,
  };
  for (const auto& zs : traj.z) {
    const double v = zs[static_cast<std::size_t>(col)];
    r.lo = std::min(r.lo, v);
    r.hi = std::max(r.hi, v);
  }
  r.first = traj.z.front()[static_cast<std::size_t>(col)];
  r.last = traj.z.back()[static_cast<std::size_t>(col)];
  return r;
}

}  // namespace gtopt::stab::test
