// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * WECC composite load CMPLDW (`cmpldw_dae.hpp`) on the two-bus play-in
 * case (cases/cmpldw_twobus, parameters of Huang et al. 2017):
 * initialisation (system-bus P, Q equal the power flow; the far-end P
 * net of the losses; Bfdr), the dual-number Jacobian vs finite
 * differences in the limited modes, a flat run, motor D's curves
 * (spec: Q'o, run I/II, V'stall), stall and restart thresholds and
 * timing, the three-phase motor UV trip, the electronic load's partial
 * recovery, the contactor, the thermal relay, load shedding and the
 * input validation.
 */
#include <algorithm>
#include <cmath>
#include <format>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt_stability/models/cmpldw_dae.hpp>
#include <gtopt_stability/validate_case.hpp>

#include "error_of.hpp"
#include "root_hover.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::fd_jacobian_mismatches;
using gtopt::stab::test::LoadedCase;

namespace
{

LoadedCase twobus(const std::string& dyn = "dip50")
{
  return gtopt::stab::test::load_case("cmpldw_twobus/cmpldw_twobus.json",
                                      "cmpldw_twobus/" + dyn + ".dyn.json");
}

std::unique_ptr<Simulation> build(const LoadedCase& c)
{
  auto sim = Simulation::build(c.net, c.dyn);
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  return std::move(*sim);
}

CmpldwDae& composite(Simulation& sim)
{
  for (const auto& d : sim.problem().devices()) {
    if (auto* r = dynamic_cast<CmpldwDae*>(d.get())) {
      return *r;
    }
  }
  FAIL("no CMPLDW device");
  throw std::logic_error("unreachable");
}

double value(Simulation& sim, std::span<const double> z, const char* var)
{
  const int i = sim.var_index(var);
  REQUIRE(i >= 0);
  return z[static_cast<std::size_t>(i)];
}

Trajectory run(Simulation& sim, double t_end, double dt = 0.002)
{
  SimulationOptions opts;
  opts.t_end = t_end;
  opts.output_dt = dt;
  opts.dae.h_max = dt;
  Trajectory traj;
  auto rep = sim.run(opts, traj);
  REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
  return traj;
}

double col_at(const Trajectory& tr, const char* name, double t)
{
  const int c = tr.column(name);
  REQUIRE(c >= 0);
  return tr.at(c, t);
}

int fd_bad(Simulation& sim, std::vector<double> z)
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

/// The two-bus case with one far-end component only (the rest zero).
LoadedCase only(const char* what, const std::string& dyn = "dip50")
{
  auto c = twobus(dyn);
  auto& p = c.dyn.cmpldw_array.front();
  p.fma = 0.0;
  p.fmd = 0.0;
  p.fel = 0.0;
  const std::string w {what};
  if (w == "a") {
    p.fma = 1.0;
  } else if (w == "d") {
    p.fmd = 1.0;
  } else if (w == "el") {
    p.fel = 1.0;
  }
  return c;
}

}  // namespace

TEST_CASE("CMPLDW: initialisation matches the power flow")  // NOLINT
{
  auto c = twobus();
  auto sim = build(c);
  CHECK(sim->init_residual() < 1e-9);
  const auto& pb = sim->problem();
  std::vector<double> zdot(static_cast<std::size_t>(pb.size()));
  pb.derivatives(0.0, sim->initial_state(), zdot);
  CHECK(std::ranges::max(zdot, {}, [](double x) { return std::abs(x); })
        == doctest::Approx(0.0).epsilon(1e-9));
  const auto z0 = sim->initial_state();
  // the system bus takes the power flow's 100 MW, 20 Mvar
  CHECK(value(*sim, z0, "LD.p") == doctest::Approx(1.0).epsilon(1e-9));
  CHECK(value(*sim, z0, "LD.q") == doctest::Approx(0.2).epsilon(1e-9));
  auto& cm = composite(*sim);
  // the far end carries less (feeder and transformer losses)
  CHECK(cm.pload() < 1.0);
  CHECK(cm.pload() > 0.95);
  CHECK(value(*sim, z0, "LD.vld") < value(*sim, z0, "LD.vls"));
  // motor A at its loading factor: P = 0.8 on P/LFm
  CHECK(cm.slip0(0) > 0.0);
  CHECK(cm.slip0(0) < 0.05);
  // motor D carries Pload·fmd at the far-end voltage
  CHECK(value(*sim, z0, "LD.pd")
        == doctest::Approx(0.3 * cm.pload()).epsilon(1e-9));
  CHECK(cm.vstallbrk() > 0.4);
  CHECK(cm.vstallbrk() < 0.86);

  SUBCASE("a flat run stays put")
  {
    auto flat = twobus();
    flat.dyn.event_array.clear();
    auto s_flat = build(flat);
    const auto tr = run(*s_flat, 2.0, 0.1);
    double drift = 0.0;
    for (const auto& zs : tr.z) {
      for (std::size_t i = 0; i < zs.size(); ++i) {
        drift = std::max(drift, std::abs(zs[i] - tr.z.front()[i]));
      }
    }
    CHECK(drift < 1e-8);
  }
  SUBCASE("LTC tap at initialisation")
  {
    auto c2 = twobus();
    auto& p = c2.dyn.cmpldw_array.front();
    p.ltc = 1;
    p.vmin = 1.02;
    p.vmax = 1.04;
    auto s2 = build(c2);
    CHECK(s2->init_residual() < 1e-9);
    const double vls = value(*s2, s2->initial_state(), "LD.vls");
    CHECK(composite(*s2).tap() < 1.0);
    CHECK(vls > 1.02 - 0.01);
  }
}

TEST_CASE("CMPLDW: Jacobian vs finite differences")  // NOLINT
{
  for (const auto* comp : {"all", "a", "d", "el", "static"}) {
    CAPTURE(comp);
    auto c = std::string {comp} == "all" ? twobus() : only(comp);
    if (std::string {comp} == "el") {
      c.dyn.cmpldw_array.front().frcel = 0.4;
    }
    auto sim = build(c);
    const std::vector<double> z0(sim->initial_state().begin(),
                                 sim->initial_state().end());
    CHECK(fd_bad(*sim, z0) == 0);
    // a depressed far end: run II / stall law, the electronic and
    // contactor ramps, the static PQBRAK region
    for (const double scale : {0.82, 0.6, 0.42}) {
      auto z = z0;
      for (const char* v : {"LD.vfr", "LD.vfi", "LD.vlr", "LD.vli"}) {
        z[static_cast<std::size_t>(sim->var_index(v))] *= scale;
      }
      z[static_cast<std::size_t>(sim->var_index("LD.md.vm"))] *= scale;
      CHECK(fd_bad(*sim, z) == 0);
    }
  }
}

TEST_CASE("CMPLDW: motor D curves of the specification")  // NOLINT
{
  auto c = twobus();
  auto sim = build(c);
  auto& cm = composite(*sim);
  const auto& p = cm.params();
  // Q'o = Po·tan(acos CompPF) − 6·(1 − 0.86)²: Q(1.0) = Po·tan(acos pf)
  const auto [p1, q1] = cm.motor_d_law(1.0, /*stalled=*/false);
  CHECK(q1 == doctest::Approx(p1 * std::tan(std::acos(p.comppf))));
  // run II at 0.75
  const auto [p75, q75] = cm.motor_d_law(0.75, /*stalled=*/false);
  CHECK(p75 == doctest::Approx(p1 + (12.0 * std::pow(0.11, 3.2))));
  CHECK(q75 - q1 + (6.0 * 0.14 * 0.14)
        == doctest::Approx(11.0 * std::pow(0.11, 2.5)));
  // V'stall: the run II curve meets the stall curve G·V²
  const double vb = cm.vstallbrk();
  const auto y = 1.0 / std::complex<double> {p.rstall, p.xstall};
  CHECK(
      y.real() * vb * vb
      == doctest::Approx(p1 + (12.0 * std::pow(0.86 - vb, 3.2))).epsilon(1e-9));
  const auto [ps, qs] = cm.motor_d_law(0.5, /*stalled=*/true);
  CHECK(ps == doctest::Approx(y.real() * 0.25));
  CHECK(qs == doctest::Approx(-y.imag() * 0.25));
}

TEST_CASE("CMPLDW: motor D stall and restart thresholds")  // NOLINT
{
  SUBCASE("a dip shorter than Tstall does not stall")
  {
    auto c = twobus();
    auto& ev = c.dyn.event_array;
    ev[1].time = ev[0].time + 0.02;  // 20 ms < Tstall = 33 ms
    auto sim = build(c);
    (void)run(*sim, 2.0);
    CHECK_FALSE(composite(*sim).stalled_a());
  }
  SUBCASE("a dip above Vstall does not stall")
  {
    auto c = twobus("dip80");
    auto sim = build(c);
    const auto tr = run(*sim, 3.0);
    CHECK_FALSE(composite(*sim).stalled_a());
    CHECK(col_at(tr, "LD.p", 3.0) == doctest::Approx(1.0).epsilon(2e-3));
  }
  SUBCASE("0.5 p.u. for 0.1 s stalls motor D (FIDVR)")
  {
    auto c = twobus("dip50");
    auto sim = build(c);
    const auto tr = run(*sim, 3.0);
    auto& cm = composite(*sim);
    CHECK(cm.stalled_a());
    // stalled: P = G·V² on the motor's base, Q grows: the voltage
    // stays depressed after the source recovers
    const double vld = col_at(tr, "LD.vld", 3.0);
    CHECK(vld < col_at(tr, "LD.vld", 0.9) - 0.03);
    CHECK(col_at(tr, "LD.qd", 3.0) > 3.0 * col_at(tr, "LD.qd", 0.9));
  }
  SUBCASE("part B restarts above Vrst after Trst")
  {
    // a small A/C share (the voltage recovers), all restartable
    auto c = twobus("dip50");
    auto& p = c.dyn.cmpldw_array.front();
    p.fmd = 0.05;
    p.frst = 1.0;
    p.vrst = 0.85;  // the stalled share holds the far end near 0.9
    p.trst = 0.3;
    auto sim = build(c);
    const auto tr = run(*sim, 3.0);
    auto& cm = composite(*sim);
    MESSAGE(
        std::format("restart: vm(0.9 s) {:.4f}, vm(1.5 s) {:.4f}, "
                    "vm(3 s) {:.4f} p.u., trst timer(3 s) {:.4f} s",
                    col_at(tr, "LD.md.vm", 0.9),
                    col_at(tr, "LD.md.vm", 1.5),
                    col_at(tr, "LD.md.vm", 3.0),
                    col_at(tr, "LD.md.trst", 3.0)));
    CHECK_FALSE(cm.stalled_b());
    // after the restart the running law is back: P = Po·(1 + Δf)
    CHECK(col_at(tr, "LD.pd", 3.0)
          == doctest::Approx(col_at(tr, "LD.pd", 0.9)).epsilon(2e-3));
    // while stalled (before Trst elapsed) the stall law held
    CHECK(col_at(tr, "LD.qd", 1.2) > 2.0 * col_at(tr, "LD.qd", 0.9));
  }
}

TEST_CASE("CMPLDW: three-phase motor UV trip, electronic load")  // NOLINT
{
  SUBCASE("motor A stage 1 trips half the motor")
  {
    auto c = only("a");
    auto& p = c.dyn.cmpldw_array.front();
    p.vtr1a = 0.7;
    p.ttr1a = 0.05;
    p.ftr1a = 0.5;
    auto sim = build(c);
    const auto tr = run(*sim, 3.0);
    CHECK(composite(*sim).uv_tripped(0, 0));
    CHECK_FALSE(composite(*sim).uv_tripped(0, 1));
    CHECK(col_at(tr, "LD.p", 3.0) == doctest::Approx(0.5).epsilon(0.03));
  }
  SUBCASE("electronic load recovers frcel of the share below Vd2")
  {
    auto c = only("el");
    auto& p = c.dyn.cmpldw_array.front();
    p.frcel = 0.5;
    auto sim = build(c);
    const auto tr = run(*sim, 2.0);
    // the far end fell below Vd2 = 0.7: Fv1 = frcel·(Vd1 − Vd2)/(Vd1 −
    // Vd2) = 0.5 after the recovery
    CHECK(col_at(tr, "LD.vld", 1.05) < 0.7);
    CHECK(col_at(tr, "LD.p", 2.0) == doctest::Approx(0.5).epsilon(0.02));
  }
}

TEST_CASE("CMPLDW: contactor, thermal relay, load shedding")  // NOLINT
{
  SUBCASE("the contactor opens below Vc1off and closes above Vc1on")
  {
    auto c = only("d");
    auto& p = c.dyn.cmpldw_array.front();
    p.vstall = 0.1;  // no stall: the contactor alone
    c.dyn.event_array[0].value = 0.4;
    auto sim = build(c);
    const auto tr = run(*sim, 2.0);
    // during the dip the connected share fell (Vm ~ 0.4 < 0.45)
    CHECK(col_at(tr, "LD.pd", 1.09) < 0.6 * col_at(tr, "LD.pd", 0.9));
    // back above Vc1on = 0.5: all reconnected, the run law again
    CHECK(col_at(tr, "LD.p", 2.0) == doctest::Approx(1.0).epsilon(2e-3));
  }
  SUBCASE("the thermal relay trips a stalled motor")
  {
    auto c = twobus("dip50");
    auto off = twobus("dip50");
    off.dyn.cmpldw_array.front().th2t = 0.0;  // no thermal relay
    auto sim = build(c);
    auto sim_off = build(off);
    const auto tr = run(*sim, 12.0, 0.01);
    const auto tr_off = run(*sim_off, 12.0, 0.01);
    const double thmax = col_at(tr, "LD.md.thmaxa", 12.0);
    CHECK(thmax > 1.3);
    // the stalled share is an admittance: P/V² falls by the tripped
    // fraction (thmax − th1t)/(th2t − th1t) of the stalled motors
    const double ftrip = (thmax - 1.3) / (4.3 - 1.3);
    const auto g_of = [](const Trajectory& x)
    {
      const double v = col_at(x, "LD.vld", 12.0);
      return col_at(x, "LD.pd", 12.0) / (v * v);
    };
    MESSAGE(
        std::format("thermal: thmax {:.3f}, tripped {:.3f}, P/V² {:.4f} "
                    "vs {:.4f} without the relay",
                    thmax,
                    ftrip,
                    g_of(tr),
                    g_of(tr_off)));
    CHECK(ftrip > 0.0);
    CHECK(g_of(tr) < g_of(tr_off) * (1.0 - (0.5 * ftrip)));
    // and the voltage recovers further
    CHECK(col_at(tr, "LD.vld", 12.0) > col_at(tr_off, "LD.vld", 12.0));
  }
  SUBCASE("load shedding scales every component")
  {
    auto c = twobus("dip80");
    c.dyn.event_array = {Event {
        .uid = gtopt::Uid {1},
        .name = "shed",
        .time = 0.5,
        .type = "load_shed",
        .demand = 1,
        .fraction = 0.5,
    }};
    auto sim = build(c);
    const auto tr = run(*sim, 3.0);
    CHECK(col_at(tr, "LD.p", 3.0) == doctest::Approx(0.5).epsilon(0.03));
  }
}

TEST_CASE("CMPLDW: validation")  // NOLINT
{
  auto c = twobus();
  CHECK(validate_case(c.net, c.dyn).ok());
  auto& p = c.dyn.cmpldw_array.front();
  p.mtpa = 1;
  p.fb = 1.5;
  const auto r = validate_case(c.net, c.dyn);
  CHECK(count_rule(r, "range.cmpldw") == 1);
  CHECK(count_rule(r, "range.fraction") == 1);
  auto net = c.net;
  auto bad = c.dyn;
  bad.cmpldw_array.front().mtpa = 3;
  bad.cmpldw_array.front().fb = 0.0;
  bad.cmpldw_array.front().lfma = 0.0;
  auto sim = Simulation::build(net, bad);
  REQUIRE_FALSE(sim.has_value());
  CHECK(sim.error().find("loading factor") != std::string::npos);
}

TEST_CASE("CMPLDW: Vm hovering at Vstall switches once")  // NOLINT
{
  // the AdDevice switch functions are held (+1 on, −1 off) and keep the
  // mode within the mode-hold band; the motor D stall condition
  // Vstall − Vm as the example
  auto sim = build(twobus());
  auto& cm = composite(*sim);
  auto& pb = sim->problem();
  const int k = CmpldwDae::k_sw_stall;
  CHECK(cm.root_policy(k).kind == RootHold::hold);
  std::vector<double> z(sim->initial_state().begin(),
                        sim->initial_state().end());
  const auto iv = static_cast<std::size_t>(sim->var_index("LD.md.vm"));
  const int kg = gtopt::stab::test::global_root(pb, &cm, k);
  // the threshold from the root itself: g = Vstall − Vm
  std::vector<double> g(static_cast<std::size_t>(pb.num_roots()));
  pb.roots(0.0, z, g);
  const double vstall = g[static_cast<std::size_t>(kg)] + z[iv];
  const gtopt::stab::test::Hover h {
      .pb = &pb,
      .z = &z,
      .root = kg,
      .place = [&](double x) { z[iv] = vstall + x; },
      .in_mode = [&] { return cm.mode(static_cast<std::size_t>(k)); },
      .enter = -1e-6,
  };
  gtopt::stab::test::check_hover_holds(h);
  CHECK(gtopt::stab::test::hover_toggles_without_hold(h) >= 19);
}
