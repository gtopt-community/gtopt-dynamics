// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      jacobian_fd.hpp
 * @brief     Centred finite-difference check of the assembled Jacobian, and
 *            a synthetic case carrying every model (shared by the tests)
 */
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <expected>
#include <format>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt_stability/models/block_diagram_dae.hpp>
#include <gtopt_stability/models/model_registry.hpp>
#include <gtopt_stability/simulation.hpp>

#include "error_of.hpp"

namespace gtopt::stab::test
{

/// A synthetic 5-bus case carrying every model at once.
inline const char* const k_all_net = R"({
  "options": {"s_base": 100, "f_base": 50},
  "bus_array": [
    {"uid": 1, "name": "B1", "type": "slack"},
    {"uid": 2, "name": "B2", "type": "pv", "b_shunt": 20},
    {"uid": 3, "name": "B3", "type": "pv"},
    {"uid": 4, "name": "B4", "type": "pq", "g_shunt": 5, "b_shunt": 30},
    {"uid": 5, "name": "B5", "type": "pv"},
    {"uid": 6, "name": "B6", "type": "pv"}],
  "line_array": [
    {"uid": 1, "name": "L12", "bus_a": 1, "bus_b": 2, "r": 0.01, "x": 0.1, "b": 0.02},
    {"uid": 2, "name": "L24", "bus_a": 2, "bus_b": 4, "r": 0.02, "x": 0.15, "b": 0.03},
    {"uid": 3, "name": "T34", "bus_a": 3, "bus_b": 4, "r": 0.0, "x": 0.08, "tap": 1.02, "shift": 3.0},
    {"uid": 4, "name": "L14", "bus_a": 1, "bus_b": 4, "r": 0.015, "x": 0.12},
    {"uid": 5, "name": "L45", "bus_a": 4, "bus_b": 5, "r": 0.01, "x": 0.1},
    {"uid": 6, "name": "L46", "bus_a": 4, "bus_b": 6, "r": 0.01, "x": 0.12}],
  "generator_array": [
    {"uid": 1, "name": "G1", "bus": 1, "pgen": 0, "v_set": 1.03},
    {"uid": 2, "name": "G2", "bus": 2, "pgen": 80, "v_set": 1.02},
    {"uid": 3, "name": "G3", "bus": 3, "pgen": 60, "v_set": 1.01},
    {"uid": 5, "name": "G5", "bus": 5, "pgen": 40, "v_set": 1.0},
    {"uid": 6, "name": "G6", "bus": 6, "pgen": 50, "v_set": 1.01}],
  "demand_array": [
    {"uid": 1, "name": "D4", "bus": 4, "p": 150, "q": 40},
    {"uid": 2, "name": "D2", "bus": 2, "p": 30, "q": 10}]
})";

inline const char* const k_all_dyn = R"({
  "gencls_array": [
    {"uid": 1, "name": "c1", "generator": 1, "h": 0.0, "xdp": 0.0001},
    {"uid": 5, "name": "c5", "generator": 5, "mbase": 80, "h": 4.0, "d": 1.0, "ra": 0.01, "xdp": 0.25, "swing": "power"}],
  "genrou_array": [
    {"uid": 2, "name": "r2", "generator": 2, "mbase": 150, "td0p": 8.0, "td0pp": 0.03,
     "tq0p": 0.4, "tq0pp": 0.05, "h": 5.0, "d": 0.5, "xd": 1.8, "xq": 1.7, "xdp": 0.3,
     "xqp": 0.55, "xdpp": 0.25, "xl": 0.2, "s10": 0.1, "s12": 0.5, "ra": 0.003}],
  "gensal_array": [
    {"uid": 6, "name": "sal6", "generator": 6, "mbase": 90, "td0p": 5.0, "td0pp": 0.05,
     "tq0pp": 0.1, "h": 3.5, "d": 0.1, "xd": 1.2, "xq": 0.7, "xdp": 0.3, "xdpp": 0.2,
     "xl": 0.12, "s10": 0.1, "s12": 0.4, "ra": 0.002}],
  "sixth_array": [
    {"uid": 3, "name": "s3", "generator": 3, "mbase": 120, "h": 6.0, "d": 0.2, "xd": 1.8,
     "xq": 1.7, "xdp": 0.3, "xqp": 0.55, "xdpp": 0.25, "td0p": 8.0, "tq0p": 0.4,
     "td0pp": 0.03, "tq0pp": 0.05, "swing": "torque"}],
  "ieeet1_array": [
    {"uid": 1, "name": "e2", "generator": 2, "tr": 0.02, "ka": 50, "ta": 0.05,
     "vrmax": 5, "vrmin": -5, "ke": 1.0, "te": 0.5, "kf": 0.05, "tf": 1.0,
     "e1": 2.5, "se1": 0.1, "e2": 3.5, "se2": 0.4},
    {"uid": 3, "name": "e6", "generator": 6, "tr": 0.0, "ka": 400, "ta": 0.05,
     "vrmax": 7, "vrmin": -7, "ke": -0.17, "te": 0.95, "kf": 0.04, "tf": 1.0,
     "sat_a": 0.0039, "sat_b": 1.555}],
  "sexs_array": [
    {"uid": 2, "name": "e3", "generator": 3, "ta_tb": 0.2, "tb": 10, "k": 100, "te": 0.1,
     "emin": -3, "emax": 4}],
  "tgov1_array": [
    {"uid": 1, "name": "g2", "generator": 2, "r": 0.05, "t1": 0.5, "vmax": 1.2,
     "vmin": 0.0, "t2": 1.0, "t3": 2.0, "dt": 0.02},
    {"uid": 2, "name": "g3", "generator": 3, "r": 0.05, "t1": 0.5, "vmax": 1.0,
     "vmin": 0.0, "t2": 1.0, "t3": 2.0, "dt": 0.0}],
  "stab1_array": [
    {"uid": 1, "name": "p3", "generator": 3, "k_t": 5, "t": 10, "t1_t3": 10, "t3": 0.05,
     "t2_t4": 10, "t4": 0.05, "hlim": 0.03},
    {"uid": 2, "name": "p2", "generator": 2, "k_t": 4, "t": 5, "t1_t3": 7.5, "t3": 0.04,
     "t2_t4": 5, "t4": 0.04, "hlim": 0.05}],
  "zip_load_array": [
    {"uid": 1, "name": "z4", "demand": 1, "pz": 0.3, "pi": 0.3, "pp": 0.4,
     "qz": 0.5, "qi": 0.2, "qp": 0.3}]
})";

/// Dense centred-difference check of jacobian_phi at z.
inline void check_fd(const DaeProblem& pb, std::vector<double> z, double t)
{
  const auto n = static_cast<std::size_t>(pb.size());
  const auto& pat = pb.pattern();
  std::vector<double> jv(static_cast<std::size_t>(pat.nnz()));
  pb.jacobian_phi(t, z, jv);
  const auto lu_of = pb.lu_of_var();
  std::vector<int> var_of(n);
  for (std::size_t i = 0; i < n; ++i) {
    var_of[static_cast<std::size_t>(lu_of[i])] = static_cast<int>(i);
  }
  std::vector<double> dense(n * n, 0.0);
  std::vector<std::uint8_t> in_pattern(n * n, 0);
  for (std::size_t c = 0; c < n; ++c) {
    for (auto q = pat.col_ptr[static_cast<gtopt::Index>(c)];
         q < pat.col_ptr[static_cast<gtopt::Index>(c) + 1];
         ++q)
    {
      const auto r = static_cast<std::size_t>(pat.row_idx[q]);
      const auto vr = static_cast<std::size_t>(var_of[r]);
      const auto vc = static_cast<std::size_t>(var_of[c]);
      dense[(vr * n) + vc] += jv[static_cast<std::size_t>(q)];
      in_pattern[(vr * n) + vc] = 1;
    }
  }
  std::vector<double> fp(n);
  std::vector<double> fm(n);
  std::vector<double> f0(n);
  pb.phi(t, z, f0);
  int bad = 0;
  for (std::size_t j = 0; j < n; ++j) {
    const double h = 1e-6 * std::max(1.0, std::abs(z[j]));
    const double zj = z[j];
    z[j] = zj + h;
    pb.phi(t, z, fp);
    z[j] = zj - h;
    pb.phi(t, z, fm);
    z[j] = zj;
    for (std::size_t i = 0; i < n; ++i) {
      const double fd = (fp[i] - fm[i]) / (2.0 * h);
      const double an = dense[(i * n) + j];
      const double tol = 1e-5 * std::max(1.0, std::abs(fd));
      // a point exactly on a kink (a free limited output at its bound,
      // a forced mode's root): the analytic row is one of the one-sided
      // derivatives, the centred difference their mean
      const double fwd = (fp[i] - f0[i]) / h;
      const double bwd = (f0[i] - fm[i]) / h;
      const auto near = [&](double d)
      { return std::abs(d - an) <= 1e-4 * std::max(1.0, std::abs(d)); };
      const bool kink = std::abs(fwd - bwd) > tol && (near(fwd) || near(bwd));
      const bool wrong = (std::abs(fd - an) > tol && !kink)
          || (in_pattern[(i * n) + j] == 0 && std::abs(fd) > 1e-7);
      if (wrong && ++bad <= 20) {
        {
          MESSAGE(std::format(
              "d phi[{}] / d {}: analytic {} fd {}{}",
              pb.var(static_cast<int>(i)).name,
              pb.var(static_cast<int>(j)).name,
              an,
              fd,
              in_pattern[(i * n) + j] != 0 ? "" : " (not in pattern)"));
        }
      }
    }
  }
  CHECK(bad == 0);
}

inline void check_case(Simulation& sim)
{
  auto& pb = sim.problem();
  std::vector<double> z(sim.initial_state().begin(), sim.initial_state().end());
  // at the steady state
  check_fd(pb, z, 0.0);
  // at a perturbed point (limiters keep their modes: small moves)
  // deterministic pseudo-random moves in [-1, 1]
  for (std::size_t i = 0; i < z.size(); ++i) {
    const double u = std::sin((1.7 * static_cast<double>(i)) + 0.3);
    z[i] += 0.01 * u * std::max(0.1, std::abs(z[i]));
  }
  check_fd(pb, z, 0.5);
}

/// Build options adding one BlockDiagramDae of `g` per record (records
/// need `name` and `generator`).
template<class P>
BuildOptions with_graph_devices(
    std::vector<std::pair<const GraphDecl<P>*, P>> devs)
{
  BuildOptions o;
  o.extra_controllers = [devs = std::move(devs)](ControllerBuild& cb)
      -> std::expected<void, std::string>
  {
    for (const auto& [g, p] : devs) {
      auto src = bound_source(g->target, p.generator, p.name, cb);
      if (!src) {
        return std::unexpected(src.error());
      }
      try {
        cb.problem->add_device(std::make_unique<BlockDiagramDae>(
            *cb.ctx, p.name, compile_graph(*g, p), **src, cb.bus_frequency));
      } catch (const std::invalid_argument& e) {
        return std::unexpected(std::string {e.what()});
      }
    }
    return {};
  };
  return o;
}

/// The synthetic every-model case with extra devices.
inline std::expected<std::unique_ptr<Simulation>, std::string> build_k_all(
    const BuildOptions& opts)
{
  auto net = parse_network_case(k_all_net);
  auto dyn = parse_dynamic_system(k_all_dyn);
  if (!net || !dyn) {
    return std::unexpected(std::string {"k_all does not parse"});
  }
  return Simulation::build(*net, *dyn, opts);
}

/// FD check at the initial state after switching each root of `device`
/// (one fresh build per root); returns the number of roots checked.
inline int check_each_mode(
    const std::function<
        std::expected<std::unique_ptr<Simulation>, std::string>()>& build,
    std::string_view device)
{
  int checked = 0;
  auto s0 = build();
  REQUIRE_MESSAGE(s0.has_value(), gtopt::stab::test::error_of(s0));
  const int n = (*s0)->problem().num_roots();
  for (int k = 0; k < n; ++k) {
    auto s = build();
    REQUIRE(s.has_value());
    auto& pb = (*s)->problem();
    const auto [dev, local] = pb.root_owner(RootIdx {k});
    REQUIRE(dev != nullptr);
    if (dev->name() != device) {
      continue;
    }
    CAPTURE(device);
    CAPTURE(local);
    std::vector<double> z((*s)->initial_state().begin(),
                          (*s)->initial_state().end());
    if (pb.on_root(RootIdx {k}, 0.0, z)) {
      check_fd(pb, z, 0.0);
      ++checked;
    }
  }
  return checked;
}

}  // namespace gtopt::stab::test
