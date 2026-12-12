// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      test_esst4b.cpp
 * @brief     ESST4B (IEEE 421.5 ST4B) static exciter: steady state,
 *            Jacobian in every mode, flat start, and the OpenIPSL SMIB
 *            fault against the OpenIPSL PSSE.ES.ESST4B (PSS/E verified)
 *            trajectory
 */

#include <algorithm>
#include <cmath>
#include <expected>
#include <format>
#include <functional>
#include <memory>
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
using gtopt::stab::test::rotation_check;

namespace
{

constexpr std::string_view k_dir = "openipsl_esst4b/";

LoadedCase st4b_case()
{
  return load_case(std::string {k_dir} + "openipsl_esst4b.json",
                   std::string {k_dir} + "openipsl_esst4b.dyn.json");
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

}  // namespace

TEST_CASE("ESST4B: steady state matches OpenIPSL's initialisation")  // NOLINT
{
  auto c = st4b_case();
  auto sim = build(c);
  CHECK(sim->init_residual() < 1e-8);
  // OpenIPSL (PSS/E power flow of the SMIB): EFD0 1.32747454, IN
  // 0.0197085238, VB 6.65893987, VM 0.199352235, VR = KG·EFD0
  CHECK(value(*sim, "eSST4B.efd") == doctest::Approx(1.32747454).epsilon(2e-6));
  CHECK(value(*sim, "eSST4B.vb") == doctest::Approx(6.65893987).epsilon(2e-6));
  CHECK(value(*sim, "eSST4B.vmi")
        == doctest::Approx(0.199352235).epsilon(2e-6));
  CHECK(value(*sim, "eSST4B.va") == doctest::Approx(0.132747454).epsilon(2e-6));
  CHECK(value(*sim, "eSST4B.vrp")
        == doctest::Approx(0.132747454).epsilon(2e-6));
  CHECK(value(*sim, "eSST4B.vc") == doctest::Approx(1.0).epsilon(1e-6));
  CHECK(find_model_kind("esst4b")->build != nullptr);
  CHECK(find_model_kind("esst4b")->contract_records == nullptr);
}

TEST_CASE("ESST4B: Jacobian vs finite differences in every mode")  // NOLINT
{
  auto c = st4b_case();
  c.dyn.event_array.clear();
  {
    auto sim = build(c);
    std::vector<double> z(sim->initial_state().begin(),
                          sim->initial_state().end());
    CHECK(check_fd_at(*sim, z) == 0);
    // a perturbed point away from the limits and the FEX kinks
    for (std::size_t i = 0; i < z.size(); ++i) {
      const double u = std::sin((1.3 * static_cast<double>(i)) + 0.7);
      z[i] += 0.005 * u * std::max(0.1, std::abs(z[i]));
    }
    CHECK(check_fd_at(*sim, z) == 0);
  }
  // the two PI limits (VRMAX/VRMIN, VMMAX/VMMIN) and the VBMAX clamp,
  // each forced on through its root
  const int n = check_each_mode(
      [&] -> std::expected<std::unique_ptr<Simulation>, std::string>
      { return Simulation::build(c.net, c.dyn); },
      "eSST4B");
  CHECK(n >= 4);
}

TEST_CASE("ESST4B: common rotation is neutral, flat start")  // NOLINT
{
  auto c = st4b_case();
  c.dyn.event_array.clear();
  auto sim = build(c);
  const auto rc =
      rotation_check(sim->problem(), sim->initial_state(), 0.0, 0.7);
  CHECK(rc.r_norm > 0.5);
  CHECK(rc.phi_change < 1e-10);
  CHECK(rc.jr < 1e-7);
  SimulationOptions opts;
  opts.t_end = 5.0;
  opts.output_dt = 0.5;
  Trajectory traj;
  auto rep = sim->run(opts, traj);
  REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
  double drift = 0.0;
  for (const auto& zs : traj.z) {
    for (std::size_t i = 0; i < zs.size(); ++i) {
      drift = std::max(drift, std::abs(zs[i] - traj.z.front()[i]));
    }
  }
  CHECK(drift < 1e-8);
}

TEST_CASE("ESST4B: OpenIPSL SMIB fault vs PSSE.ES.ESST4B")  // NOLINT
{
  // OpenIPSL.Tests.Controls.PSSE.ES.ESST4B, load at constant impedance
  // (reference/ESST4B_Z.mo), simulated with OpenModelica 1.27.1:
  // GENROU + ESST4B at GEN1, GENCLS H = 0 behind X'd 0.2 at GEN2, a
  // bolted fault at FAULT 2.00-2.15 s; 10 s
  auto c = st4b_case();
  auto sim = build(c);
  SimulationOptions opts;
  opts.t_end = 10.0;
  opts.output_dt = 0.005;
  opts.dae.rtol = 1e-7;
  opts.dae.atol = 1e-9;
  opts.dae.h_max = 5e-3;
  Trajectory traj;
  auto rep = sim->run(opts, traj);
  REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
  const auto ref =
      case_path(std::string {k_dir} + "reference/openipsl_esst4b_fault.csv");
  const auto vt = read_xy(ref, 0, 1);
  const auto delta = read_xy(ref, 0, 2);
  const auto dw = read_xy(ref, 0, 3);
  const auto efd = read_xy(ref, 0, 4);
  REQUIRE(vt.size() > 2000);
  const int cr = traj.column("GEN1.vr");
  const int ci = traj.column("GEN1.vi");
  const int cd = traj.column("G1.delta");
  const int cw = traj.column("G1.dw");
  const int ce = traj.column("eSST4B.efd");
  REQUIRE((cr >= 0 && ci >= 0 && cd >= 0 && cw >= 0 && ce >= 0));
  const double off = traj.at(cd, 0.0) - delta.front().second;
  // off the switching instants (OpenModelica writes them twice)
  const auto err = [](const auto& r, const auto& f)
  {
    return std::max({compare(r, f, 0.0, 1.999).max,
                     compare(r, f, 2.001, 2.149).max,
                     compare(r, f, 2.151, 10.0).max});
  };
  const double ev = err(
      vt, [&](double t) { return std::hypot(traj.at(cr, t), traj.at(ci, t)); });
  const double ed = err(delta, [&](double t) { return traj.at(cd, t) - off; });
  const double ew = err(dw, [&](double t) { return traj.at(cw, t); });
  const double ee = err(efd, [&](double t) { return traj.at(ce, t); });
  std::println("| OpenIPSL ESST4B | offset δ | {:.4f} rad |", off);
  std::println("| OpenIPSL ESST4B | |V GEN1| | {:.2e} p.u. |", ev);
  std::println("| OpenIPSL ESST4B | δ | {:.2e} rad |", ed);
  std::println("| OpenIPSL ESST4B | Δω | {:.2e} p.u. |", ew);
  std::println("| OpenIPSL ESST4B | Efd | {:.2e} p.u. |", ee);
  // measured: |V| 2.5e-6 p.u., δ 1.6e-6 rad, Δω 3.3e-8, Efd 1.1e-5 p.u.
  CHECK(ev < 2e-5);
  CHECK(ed < 2e-5);
  CHECK(ew < 1e-6);
  CHECK(ee < 1e-4);
}
