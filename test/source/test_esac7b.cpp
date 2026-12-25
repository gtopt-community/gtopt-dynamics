// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      test_esac7b.cpp
 * @brief     ESAC7B (IEEE 421.5 AC7B) rotating exciter: steady state,
 *            Jacobian in every mode, flat start, the exciter's variable
 *            limit, and the OpenIPSL SMIB fault against OpenIPSL's
 *            PSSE.ES.AC7B (not marked verified there)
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

constexpr std::string_view k_dir = "openipsl_esac7b/";

LoadedCase ac7b_case()
{
  return load_case(std::string {k_dir} + "openipsl_esac7b.json",
                   std::string {k_dir} + "openipsl_esac7b.dyn.json");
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

/// One flat ESAC7B run: no events, 1 s at rtol 1e-9, h_max 5 ms.
struct FlatRun
{
  bool ok {false};
  std::string error {};
  double drift {0.0};  ///< largest move of any unknown from t = 0
  SolverStats stats {};
};

FlatRun flat_run(const DaeOptions& base)
{
  auto c = ac7b_case();
  c.dyn.event_array.clear();
  auto sim = build(c);
  SimulationOptions opts;
  opts.t_end = 1.0;
  opts.output_dt = 0.01;
  opts.dae = base;
  opts.dae.rtol = 1e-9;
  opts.dae.h_max = 5e-3;
  Trajectory traj;
  auto rep = sim->run(opts, traj);
  FlatRun r;
  if (!rep) {
    r.error = gtopt::stab::test::error_of(rep);
    return r;
  }
  r.ok = !traj.t.empty() && std::abs(traj.t.back() - 1.0) < 1e-9;
  r.stats = rep->stats;
  for (const auto& zs : traj.z) {
    for (std::size_t i = 0; i < zs.size(); ++i) {
      r.drift = std::max(r.drift, std::abs(zs[i] - traj.z.front()[i]));
    }
  }
  return r;
}

}  // namespace

TEST_CASE("ESAC7B: steady state matches OpenIPSL's initialisation")  // NOLINT
{
  auto c = ac7b_case();
  auto sim = build(c);
  CHECK(sim->init_residual() < 1e-8);
  // OpenIPSL AC7B_Z (OpenModelica 1.27.1): EFD0 = VE0 = VFE0 =
  // 1.31697592 (KC = 0, SE(VE0) = 0 below the quadratic knee), VA0 =
  // 1.31697829 (= VFE0 / VT).  OpenIPSL's AC7B test starts GENROU from
  // P_0, Q_0 rounded to the watt / var (Q_0 = 5415812 var), so its
  // network sits at |V GEN1| = 0.999998 instead of the 1.0 of the power
  // flow: 1.3e-5 p.u. in EFD0, hence 2e-5 here (ESST4B, with the exact
  // P_0, Q_0: 2e-6)
  CHECK(value(*sim, "aC7B.efd") == doctest::Approx(1.31697592).epsilon(2e-5));
  CHECK(value(*sim, "aC7B.ve") == doctest::Approx(1.31697592).epsilon(2e-5));
  CHECK(value(*sim, "aC7B.va") == doctest::Approx(1.31697829).epsilon(2e-5));
  CHECK(value(*sim, "aC7B.vrd") == doctest::Approx(0.0));
  CHECK(find_model_kind("esac7b")->build != nullptr);
  CHECK(find_model_kind("esac7b")->validation == "openipsl-unverified");
}

TEST_CASE("ESAC7B: KC, KD, KF and saturation in the steady state")  // NOLINT
{
  // every optional path on: the rectifier (KC), demagnetisation (KD),
  // the EFD / VFE feedbacks and saturation above the knee
  auto c = ac7b_case();
  auto& p = c.dyn.esac7b_array.front();
  p.kc = 0.2;
  p.kd = 0.3;
  p.kf1 = 0.05;
  p.kf2 = 0.1;
  p.kf3 = 0.2;
  p.e1 = 0.5;
  p.se1 = 0.02;
  p.e2 = 1.5;
  p.se2 = 0.3;
  auto sim = build(c);
  CHECK(sim->init_residual() < 1e-8);
  const double ve = value(*sim, "aC7B.ve");
  const double efd = value(*sim, "aC7B.efd");
  // EFD = VE·FEX(KC·IFD/VE) < VE with KC > 0
  CHECK(efd < ve);
  CHECK(efd > 0.5 * ve);
  std::vector<double> z(sim->initial_state().begin(),
                        sim->initial_state().end());
  CHECK(check_fd_at(*sim, z) == 0);
  c.dyn.event_array.clear();
  auto flat = build(c);
  SimulationOptions opts;
  opts.t_end = 3.0;
  opts.output_dt = 0.5;
  Trajectory traj;
  auto rep = flat->run(opts, traj);
  REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
  double drift = 0.0;
  for (const auto& zs : traj.z) {
    for (std::size_t i = 0; i < zs.size(); ++i) {
      drift = std::max(drift, std::abs(zs[i] - traj.z.front()[i]));
    }
  }
  CHECK(drift < 1e-8);
}

TEST_CASE("ESAC7B: Jacobian vs finite differences in every mode")  // NOLINT
{
  auto c = ac7b_case();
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
  // VR and VA limits, the VR clamp, the VE limits (VEMIN, the variable
  // VFEMAX bound), each forced on through its root
  const int n = check_each_mode(
      [&] -> std::expected<std::unique_ptr<Simulation>, std::string>
      { return Simulation::build(c.net, c.dyn); },
      "aC7B");
  CHECK(n >= 4);
}

TEST_CASE("ESAC7B: common rotation is neutral, flat start")  // NOLINT
{
  auto c = ac7b_case();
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

TEST_CASE("ESAC7B: rtol 1e-9 steady state, no roundoff floor")  // NOLINT
{
  // the bug, documented: VR = PID(VREF - VC) is 0 in the steady state,
  // weighted by 1/atol, and its row cancels O(1) terms (KPR + KDR/TDR =
  // 141 at VC = 1): every Newton correction of VR is roundoff (~1e-14)
  // that never shrinks, the rate test (> 0.9) rejects each Newton down
  // to h_min (any rtol with atol <= 2e-11; 1e-12 is 100x inside)
  DaeOptions o;
  o.atol = 1e-12;
  REQUIRE(o.roundoff_factor == 0.0);
  const auto r = flat_run(o);
  CHECK_FALSE(r.ok);
  CHECK(r.error.find("h_min") != std::string::npos);
}

TEST_CASE("ESAC7B: roundoff floor sweep at rtol 1e-9"  // NOLINT
          * doctest::test_suite("diag"))
{
  // which (c, mechanism, atol) keep the steady state flat: recorded, not
  // asserted (c not chosen yet)
  for (const double atol : {1e-11, 1e-12}) {
    DaeOptions o;
    o.atol = atol;
    o.roundoff_stats = true;
    const auto r = flat_run(o);
    const auto& sk = r.stats.roundoff_all;
    std::println(
        "| ESAC7B flat | off | atol {:.0e} | {} | |dz|/(eps s): median "
        "{:.1e} p99 {:.1e} max {:.2e} (n {}) |",
        atol,
        r.ok ? "pass" : "FAIL",
        sk.quantile(0.5),
        sk.quantile(0.99),
        sk.max,
        sk.count);
    for (const double c : {1e3, 1e4, 1e5}) {
      for (const bool noise : {true, false}) {
        o.roundoff_factor = c;
        o.newton_noise_floor = noise;
        o.algebraic_weight_floor = !noise;
        const auto f = flat_run(o);
        std::println(
            "| ESAC7B flat | {} c {:.0e} | atol {:.0e} | {} | drift {:.2e}, "
            "Newton {}, steps {} (rejected {}/{}) |",
            noise ? "noise floor" : "weight floor",
            c,
            atol,
            f.ok ? "pass" : "FAIL",
            f.drift,
            f.stats.newton_iters,
            f.stats.steps,
            f.stats.rejected_error,
            f.stats.rejected_newton);
        if (!f.ok) {
          MESSAGE(f.error);
        }
      }
    }
  }
}

TEST_CASE("ESAC7B: OpenIPSL SMIB fault vs PSSE.ES.AC7B")  // NOLINT
{
  // OpenIPSL.Tests.Controls.PSSE.ES.AC7B, load at constant impedance
  // (reference/AC7B_Z.mo), simulated with OpenModelica 1.27.1: GENROU +
  // AC7B at GEN1, GENCLS H = 0 behind X'd 0.2 at GEN2, a bolted fault
  // at FAULT 2.00-2.15 s; 10 s.  OpenIPSL does not mark AC7B verified
  // against PSS/E: this pins agreement with OpenIPSL, not with PSS/E.
  auto c = ac7b_case();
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
      case_path(std::string {k_dir} + "reference/openipsl_esac7b_fault.csv");
  const auto vt = read_xy(ref, 0, 1);
  const auto delta = read_xy(ref, 0, 2);
  const auto dw = read_xy(ref, 0, 3);
  const auto efd = read_xy(ref, 0, 4);
  REQUIRE(vt.size() > 2000);
  const int cr = traj.column("GEN1.vr");
  const int ci = traj.column("GEN1.vi");
  const int cd = traj.column("G1.delta");
  const int cw = traj.column("G1.dw");
  const int ce = traj.column("aC7B.efd");
  REQUIRE((cr >= 0 && ci >= 0 && cd >= 0 && cw >= 0 && ce >= 0));
  const double off = traj.at(cd, 0.0) - delta.front().second;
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
  std::println("| OpenIPSL ESAC7B | offset δ | {:.4f} rad |", off);
  std::println("| OpenIPSL ESAC7B | |V GEN1| | {:.2e} p.u. |", ev);
  std::println("| OpenIPSL ESAC7B | δ | {:.2e} rad |", ed);
  std::println("| OpenIPSL ESAC7B | Δω | {:.2e} p.u. |", ew);
  std::println("| OpenIPSL ESAC7B | Efd | {:.2e} p.u. |", ee);
  // measured: |V| 1.95e-4 p.u., δ 4.1e-4 rad, Δω 1.2e-6, EFD 1.7e-3
  // p.u.  The proportional and integral channels of the PID match
  // OpenIPSL's to 1e-5; the gap comes from the derivative channel
  // (KDR/TDR = 132) at the fault switching and does not shrink with
  // tighter tolerances (rtol 1e-9, h_max 1 ms: same 1.6e-3 at t = 3 s)
  CHECK(ev < 5e-4);
  CHECK(ed < 1e-3);
  CHECK(ew < 5e-6);
  CHECK(ee < 3e-3);
}
