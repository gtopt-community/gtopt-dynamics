// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      test_pidgov.cpp
 * @brief     PIDGOV hydro governor: PSD initialisation in both feedback
 *            modes, Jacobian in every mode, flat start, and the 3-bus
 *            line trip against PowerSimulationsDynamics.jl
 */

#include <algorithm>
#include <cmath>
#include <expected>
#include <format>
#include <functional>
#include <memory>
#include <numbers>
#include <print>
#include <string>
#include <string_view>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt_stability/models/model_registry.hpp>

#include "error_of.hpp"
#include "jacobian_fd.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::case_path;
using gtopt::stab::test::check_each_mode;
using gtopt::stab::test::compare;
using gtopt::stab::test::fd_jacobian_mismatches;
using gtopt::stab::test::load_case;
using gtopt::stab::test::LoadedCase;
using gtopt::stab::test::read_xy;

namespace
{

constexpr std::string_view k_dir = "psd_pidgov/";

LoadedCase pidgov_case()
{
  return load_case(std::string {k_dir} + "psd_pidgov.json",
                   std::string {k_dir} + "psd_pidgov.dyn.json");
}

std::unique_ptr<Simulation> build(const LoadedCase& c)
{
  auto sim = Simulation::build(c.net, c.dyn);
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  return std::move(*sim);
}

double value(const Simulation& s, std::string_view name)
{
  const int i = s.var_index(name);
  REQUIRE_MESSAGE(i >= 0, name);
  return s.initial_state()[static_cast<std::size_t>(i)];
}

int check_fd_at(Simulation& sim, const std::vector<double>& z)
{
  auto& pb = sim.problem();
  (void)pb.update_modes(0.0, z);
  std::vector<std::string> msgs;
  const int bad = fd_jacobian_mismatches(pb, z, 0.0, &msgs);
  for (const auto& m : msgs) {
    MESSAGE(m);
  }
  return bad;
}

double flat_drift(Simulation& sim)
{
  SimulationOptions opts;
  opts.t_end = 5.0;
  opts.output_dt = 0.5;
  Trajectory traj;
  auto rep = sim.run(opts, traj);
  REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
  double drift = 0.0;
  for (const auto& zs : traj.z) {
    for (std::size_t i = 0; i < zs.size(); ++i) {
      drift = std::max(drift, std::abs(zs[i] - traj.z.front()[i]));
    }
  }
  return drift;
}

}  // namespace

TEST_CASE("PIDGOV: steady state matches PSD's initialisation")  // NOLINT
{
  // PowerSimulationsDynamics test 58 (results_initial_conditions.jl,
  // test58_x0_init_GateFlag): PIDGOV states x_g1 = 0, x_g2 = x_g3 =
  // x_g5 = gate = 0.95, x_g4 = 0; Pm = 0.7 at gate 0.95 on the
  // segment (0.9, 0.5)-(1, 0.9)
  for (const int flag : {1, 0}) {
    CAPTURE(flag);
    auto c = pidgov_case();
    c.dyn.pidgov_array.front().feedback_flag = flag;
    auto sim = build(c);
    CHECK(sim->init_residual() < 1e-8);
    CHECK(value(*sim, "PIDGOV 102.gate")
          == doctest::Approx(0.95).epsilon(1e-6));
    CHECK(value(*sim, "PIDGOV 102.xg1") == doctest::Approx(0.0));
    CHECK(value(*sim, "PIDGOV 102.xg2") == doctest::Approx(0.95).epsilon(1e-6));
    CHECK(value(*sim, "PIDGOV 102.xg3") == doctest::Approx(0.95).epsilon(1e-6));
    CHECK(value(*sim, "PIDGOV 102.xg4") == doctest::Approx(0.0));
    CHECK(value(*sim, "PIDGOV 102.xg5") == doctest::Approx(0.95).epsilon(1e-6));
    CHECK(value(*sim, "PIDGOV 102.pm") == doctest::Approx(0.7).epsilon(1e-6));
  }
  CHECK(find_model_kind("pidgov")->build != nullptr);
  CHECK(find_model_kind("pidgov")->validation == "psd-only");
}

TEST_CASE("PIDGOV: Jacobian in every mode, flat start")  // NOLINT
{
  for (const int flag : {1, 0}) {
    CAPTURE(flag);
    auto c = pidgov_case();
    c.dyn.pidgov_array.front().feedback_flag = flag;
    c.dyn.event_array.clear();
    {
      auto sim = build(c);
      std::vector<double> z(sim->initial_state().begin(),
                            sim->initial_state().end());
      CHECK(check_fd_at(*sim, z) == 0);
      for (std::size_t i = 0; i < z.size(); ++i) {
        const double u = std::sin((1.3 * static_cast<double>(i)) + 0.7);
        z[i] += 0.005 * u * std::max(0.1, std::abs(z[i]));
      }
      CHECK(check_fd_at(*sim, z) == 0);
    }
    // gate rate limits and gate position limits, forced on via roots
    const int n = check_each_mode(
        [&] -> std::expected<std::unique_ptr<Simulation>, std::string>
        { return Simulation::build(c.net, c.dyn); },
        "PIDGOV 102");
    CHECK(n >= 4);
    auto sim = build(c);
    CHECK(flat_drift(*sim) < 1e-8);
  }
}

TEST_CASE("PIDGOV: 3-bus line trip vs PowerSimulationsDynamics")  // NOLINT
{
  // PSD test 58 setup (ThreeBusMulti, constant-impedance load, line
  // 101-102 trips at 1 s, 20 s), simulated with PSD (IDA, dtmax 5 ms):
  // reference/run_psd.jl.  PSD ships no PSS/E results for PIDGOV (its
  // comparison is commented out), hence the label psd-only.  PSD's Pm
  // is the torque τm = Pm/ω; gtopt's Pm is the power.
  struct Run
  {
    int flag;
    const char* csv;
  };
  for (const auto& [flag, csv] :
       {Run {.flag = 1, .csv = "reference/psd_pidgov_gate.csv"},
        Run {.flag = 0, .csv = "reference/psd_pidgov_power.csv"}})
  {
    CAPTURE(flag);
    auto c = pidgov_case();
    c.dyn.pidgov_array.front().feedback_flag = flag;
    auto sim = build(c);
    SimulationOptions opts;
    opts.t_end = 20.0;
    opts.output_dt = 0.005;
    opts.dae.rtol = 1e-7;
    opts.dae.atol = 1e-9;
    opts.dae.h_max = 5e-3;
    Trajectory traj;
    auto rep = sim->run(opts, traj);
    REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
    const auto ref = case_path(std::string {k_dir} + csv);
    const auto vt = read_xy(ref, 0, 1);
    const auto delta = read_xy(ref, 0, 2);
    const auto w = read_xy(ref, 0, 3);
    const auto tm = read_xy(ref, 0, 5);
    const auto gate = read_xy(ref, 0, 6);
    REQUIRE(vt.size() > 3000);
    const int cr = traj.column("b102.vr");
    const int ci = traj.column("b102.vi");
    const int cd = traj.column("G102.delta");
    const int cw = traj.column("G102.dw");
    const int cp = traj.column("PIDGOV 102.pm");
    const int cg = traj.column("PIDGOV 102.gate");
    REQUIRE((cr >= 0 && ci >= 0 && cd >= 0 && cw >= 0 && cp >= 0 && cg >= 0));
    const double off = traj.at(cd, 0.0) - delta.front().second;
    const auto err = [](const auto& r, const auto& f)
    {
      return std::max(compare(r, f, 0.0, 0.9999).max,
                      compare(r, f, 1.0001, 20.0).max);
    };
    const double ev = err(
        vt,
        [&](double t) { return std::hypot(traj.at(cr, t), traj.at(ci, t)); });
    const double ed =
        err(delta, [&](double t) { return traj.at(cd, t) - off; });
    const double ew = err(w, [&](double t) { return 1.0 + traj.at(cw, t); });
    const double ep = err(
        tm, [&](double t) { return traj.at(cp, t) / (1.0 + traj.at(cw, t)); });
    const double eg = err(gate, [&](double t) { return traj.at(cg, t); });
    std::println("| PSD PIDGOV flag {} | offset δ | {:.4f} rad |", flag, off);
    std::println("| PSD PIDGOV flag {} | |V102| | {:.2e} p.u. |", flag, ev);
    std::println("| PSD PIDGOV flag {} | δ | {:.2e} rad |", flag, ed);
    std::println("| PSD PIDGOV flag {} | ω | {:.2e} p.u. |", flag, ew);
    std::println("| PSD PIDGOV flag {} | τm | {:.2e} p.u. |", flag, ep);
    std::println("| PSD PIDGOV flag {} | gate | {:.2e} p.u. |", flag, eg);
    // measured, flag 1 (gate): |V102| 1.2e-4 p.u., δ 9.6e-5 rad, ω
    // 1.8e-6, τm 1.7e-6, gate 9.6e-8 p.u. (the |V| gap sits in the
    // first 0.2 s after the trip, with τm and the gate equal to 1e-7);
    // flag 0 (power): |V102| 9.2e-7, δ 2.5e-7, ω 4.9e-9, τm 8.3e-9
    CHECK(ev < 5e-4);
    CHECK(ed < 5e-4);
    CHECK(ew < 1e-5);
    CHECK(ep < 1e-5);
    CHECK(eg < 1e-6);
  }
}
