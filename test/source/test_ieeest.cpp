// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * PSS/E IEEEST stabiliser (GraphDecl `ieeest_graph`): steady state,
 * validation, Jacobian vs finite differences with the output limiter
 * free and clamped, the VCU cut-off, rotation equivariance and flat
 * start, and the literature tier: PSS/E results of
 * PowerSimulationsDynamics' test 30 (3-bus, GENROU + SEXS + IEEEST with
 * and without the notch filter, line trip; cases/psse_ieeest).
 */
#include <algorithm>
#include <cmath>
#include <format>
#include <memory>
#include <print>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt_stability/models/machine_dae.hpp>
#include <gtopt_stability/validate_case.hpp>

#include "error_of.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::case_path;
using gtopt::stab::test::compare;
using gtopt::stab::test::fd_jacobian_mismatches;
using gtopt::stab::test::load_case;
using gtopt::stab::test::LoadedCase;
using gtopt::stab::test::read_xy;
using gtopt::stab::test::rotation_check;

namespace
{

constexpr std::string_view k_dir = "psse_ieeest/";

LoadedCase ieeest_case(std::string_view variant)
{
  return load_case(std::string {k_dir} + "psse_ieeest.json",
                   std::format("{}psse_ieeest_{}.dyn.json", k_dir, variant));
}

std::unique_ptr<Simulation> build(const LoadedCase& c)
{
  auto sim = Simulation::build(c.net, c.dyn);
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  return std::move(*sim);
}

double get(const Simulation& sim,
           std::span<const double> z,
           const std::string& name)
{
  const int i = sim.var_index(name);
  REQUIRE_MESSAGE(i >= 0, name);
  return z[static_cast<std::size_t>(i)];
}

void set_var(const Simulation& sim,
             std::vector<double>& z,
             const std::string& name,
             double v)
{
  const int i = sim.var_index(name);
  REQUIRE_MESSAGE(i >= 0, name);
  z[static_cast<std::size_t>(i)] = v;
}

void check_fd(Simulation& sim, const std::vector<double>& z)
{
  auto& pb = sim.problem();
  (void)pb.update_modes(0.0, z);
  std::vector<std::string> msgs;
  const int bad = fd_jacobian_mismatches(pb, z, 0.0, &msgs);
  for (const auto& m : msgs) {
    MESSAGE(m);
  }
  CHECK(bad == 0);
}

}  // namespace

TEST_CASE("IEEEST: steady state, validation")  // NOLINT
{
  for (const auto* variant : {"nofilt", "filt"}) {
    CAPTURE(variant);
    auto c = ieeest_case(variant);
    c.dyn.event_array.clear();
    auto sim = build(c);
    CHECK(sim->init_residual() < 1e-9);
    const auto& pb = sim->problem();
    std::vector<double> zdot(static_cast<std::size_t>(pb.size()));
    pb.derivatives(0.0, sim->initial_state(), zdot);
    CHECK(std::ranges::max(zdot, {}, [](double x) { return std::abs(x); })
          == doctest::Approx(0.0).epsilon(1e-10));
    CHECK(get(*sim, sim->initial_state(), "IEEEST 102.vss")
          == doctest::Approx(0.0).epsilon(1e-14));
    CHECK(validate_case(c.net, c.dyn).ok());
  }
  SUBCASE("parameter errors")
  {
    auto c = ieeest_case("filt");
    auto& p = c.dyn.ieeest_array[0];
    p.ics = 6;  // dV/dt: not supported
    p.ib = 103;  // remote bus
    p.t6 = 0.0;
    p.a2 = 0.0;  // A6 s² over a first-order denominator
    p.t1 = 1.0;  // a lead with only T2 as lag: fine (1 lead, 1 lag)
    p.t3 = 0.5;  // ... a second lead: improper
    p.lsmin = 0.2;  // > lsmax
    const auto r = validate_case(c.net, c.dyn);
    CHECK(count_rule(r, "enum.ics") == 1);
    CHECK(count_rule(r, "model.unsupported") == 1);
    CHECK(count_rule(r, "range.positive") == 1);
    CHECK(count_rule(r, "range.proper") == 2);
    CHECK(count_rule(r, "range.bounds") == 1);
  }
}

TEST_CASE(
    "IEEEST: Jacobian vs finite differences, limiter and cut-off")  // NOLINT
{
  for (const auto* variant : {"nofilt", "filt"}) {
    CAPTURE(variant);
    auto c = ieeest_case(variant);
    c.dyn.event_array.clear();
    auto sim = build(c);
    const std::vector<double> z0(sim->initial_state().begin(),
                                 sim->initial_state().end());
    SUBCASE("free")
    {
      auto z = z0;
      set_var(*sim, z, "G102.dw", 1e-5);
      set_var(*sim, z, "IEEEST 102.w", 1e-4);
      check_fd(*sim, z);
    }
    SUBCASE("output clamped at LSMAX and LSMIN")
    {
      auto z = z0;
      set_var(*sim, z, "IEEEST 102.w", -1.0);  // washout out (k u − w)/T6
      check_fd(*sim, z);
      set_var(*sim, z, "IEEEST 102.w", 1.0);
      check_fd(*sim, z);
    }
  }
  SUBCASE("VCU cut-off: VCT above VCU zeroes the output")
  {
    auto c = ieeest_case("nofilt");
    c.dyn.event_array.clear();
    c.dyn.ieeest_array[0].vcu = 0.5;  // VCT = 1.02 > 0.5
    auto sim = build(c);
    std::vector<double> z(sim->initial_state().begin(),
                          sim->initial_state().end());
    set_var(*sim, z, "IEEEST 102.w", -0.05);
    (void)sim->problem().update_modes(0.0, z);
    check_fd(*sim, z);
    // the exciter's VS input sees 0: SEXS's lead-lag input unchanged
    auto c2 = ieeest_case("nofilt");
    c2.dyn.event_array = {
        Event {.uid = 1,
               .name = "trip",
               .time = 0.1,
               .type = "line_trip",
               .line = 1},
    };
    c2.dyn.ieeest_array[0].vcu = 0.5;
    auto cut = build(c2);
    c2.dyn.ieeest_array[0].vcu.reset();
    c2.dyn.ieeest_array[0].ks = 0.0;  // no stabiliser at all
    auto none = build(c2);
    SimulationOptions opts;
    opts.t_end = 2.0;
    opts.output_dt = 0.1;
    Trajectory ta;
    Trajectory tb;
    const auto ra = cut->run(opts, ta);
    REQUIRE_MESSAGE(ra.has_value(), gtopt::stab::test::error_of(ra));
    const auto rb = none->run(opts, tb);
    REQUIRE_MESSAGE(rb.has_value(), gtopt::stab::test::error_of(rb));
    const int ca = ta.column("SEXS 102.efd");
    const int cb = tb.column("SEXS 102.efd");
    REQUIRE((ca >= 0 && cb >= 0));
    double d = 0.0;
    for (int k = 0; k <= 20; ++k) {
      const double t = 0.1 * k;
      d = std::max(d, std::abs(ta.at(ca, t) - tb.at(cb, t)));
    }
    // the same trajectory up to the integrator's tolerance (the cut-off
    // adds roots, so the step sequence differs) ...
    CHECK(d < 1e-4);
    // ... and the stabiliser output is exactly 0 throughout
    const int cv = ta.column("IEEEST 102.vss");
    REQUIRE(cv >= 0);
    for (const auto& zs : ta.z) {
      CHECK(zs[static_cast<std::size_t>(cut->var_index("IEEEST 102.vss"))]
            == doctest::Approx(0.0).epsilon(1e-14));
    }
  }
}

TEST_CASE("IEEEST: the accelerating power is zero after a runback")  // NOLINT
{
  // 30 % of G102's mechanical power tripped at 1 s: the machine settles
  // at Pe = 0.7 Pm0, so the ICS = 4 input (Pm - Pe) goes back to zero.
  auto c = ieeest_case("filt");
  c.dyn.ieeest_array[0].ics = 4;
  c.dyn.event_array = {
      Event {.uid = 1,
             .name = "runback",
             .time = 1.0,
             .type = "generation_reduce",
             .generator = 2,
             .fraction = 0.3},
  };
  auto sim = build(c);
  SimulationOptions opts;
  opts.t_end = 40.0;
  opts.output_dt = 0.1;
  Trajectory traj;
  const auto rep = sim->run(opts, traj);
  REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
  const auto& z = traj.z.back();
  CHECK(std::abs(get(*sim, z, "IEEEST 102.f1")) < 1e-6);
  const MachineDae* g102 = nullptr;
  for (const auto& d : sim->problem().devices()) {
    const auto* m = dynamic_cast<const MachineDae*>(d.get());
    if (m != nullptr
        && std::cmp_equal(m->var_delta().pos(), sim->var_index("G102.delta")))
    {
      g102 = m;
    }
  }
  REQUIRE(g102 != nullptr);
  const auto pm = g102->signal(MachineSignal::pm, z, /*initializing=*/false);
  CHECK((pm && pm->value == doctest::Approx(g102->pm(z))));
}

TEST_CASE("IEEEST: common rotation is neutral, flat start")  // NOLINT
{
  auto c = ieeest_case("filt");
  c.dyn.event_array.clear();
  auto sim = build(c);
  const auto rc =
      rotation_check(sim->problem(), sim->initial_state(), 0.0, 0.7);
  CHECK(rc.r_norm > 0.5);
  CHECK(rc.phi_change < 1e-10);
  CHECK(rc.jr < 1e-7);
  SimulationOptions opts;
  opts.t_end = 10.0;
  opts.output_dt = 1.0;
  Trajectory traj;
  const auto rep = sim->run(opts, traj);
  REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
  double drift = 0.0;
  for (const auto& zs : traj.z) {
    for (std::size_t i = 0; i < zs.size(); ++i) {
      drift = std::max(drift, std::abs(zs[i] - traj.z.front()[i]));
    }
  }
  CHECK(drift < 1e-8);
}

TEST_CASE("IEEEST: 3-bus line trip vs PSS/E (PSD test 30)")  // NOLINT
{
  // PowerSimulationsDynamics test 30 with the PSS/E results it ships
  // (t, Efd, |V102|): GENROU + SEXS + IEEEST at bus 102 against a PSS/E
  // GENCLS H = 0 at bus 101; line 101-102 trips at 1 s; 20 s.  Without
  // the filter (KS 100, T4 0.02) and with it (A1 1.013, A2 0.013, A5
  // 1.013, A6 0.113, T2 0.02, KS 3)
  for (const auto& [variant, csv] :
       {std::pair {"nofilt", "IEEEST_SEXS_RESULTS_NOFILT.csv"},
        std::pair {"filt", "IEEEST_SEXS_RESULTS_FILT.csv"}})
  {
    CAPTURE(variant);
    auto c = ieeest_case(variant);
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
    const auto ref_file = case_path(std::format("{}reference/{}", k_dir, csv));
    const auto efd = read_xy(ref_file, 0, 1);
    const auto vt = read_xy(ref_file, 0, 2);
    REQUIRE(efd.size() > 3000);
    const int ce = traj.column("SEXS 102.efd");
    const int cr = traj.column("b102.vr");
    const int ci = traj.column("b102.vi");
    REQUIRE((ce >= 0 && cr >= 0 && ci >= 0));
    // PSS/E writes the trip instant twice: compare off it
    const auto err = [](const auto& ref, const auto& f)
    {
      return std::max(compare(ref, f, 0.0, 0.9999).max,
                      compare(ref, f, 1.0001, 20.0).max);
    };
    const double ee = err(efd, [&](double t) { return traj.at(ce, t); });
    const double ev = err(
        vt,
        [&](double t) { return std::hypot(traj.at(cr, t), traj.at(ci, t)); });
    std::println("| PSS/E IEEEST {} | Efd | {:.2e} p.u. |", variant, ee);
    std::println("| PSS/E IEEEST {} | |V102| | {:.2e} p.u. |", variant, ev);
    // PSD's own acceptance against these results: 1e-2 p.u. on both
    // gtopt-dynamics: Efd 3.2e-4, |V102| 1.8e-4 in both variants
    CHECK(ee < 1e-3);
    CHECK(ev < 5e-4);
  }
}
