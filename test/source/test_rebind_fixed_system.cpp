// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      test_rebind_fixed_system.cpp
 * @brief     The system of a case is fixed: any operating point is a
 *            rebind (zero is a value, status decides), the admittance
 *            matrix follows the switching, and the contingencies of a
 *            point share its pre-event segment
 */
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <format>
#include <memory>
#include <numbers>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt_stability/models/block_diagram_dae.hpp>
#include <gtopt_stability/models/network_dae.hpp>
#include <gtopt_stability/short_circuit.hpp>
#include <gtopt_stability/simulation.hpp>

#include "error_of.hpp"
#include "run_capture.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::case_path;
using gtopt::stab::test::env_run;
using gtopt::stab::test::error_of;
using gtopt::stab::test::load_case;
using gtopt::stab::test::LoadedCase;
using gtopt::stab::test::same_run;

namespace
{

std::unique_ptr<Simulation> fixsys_build(const NetworkCase& nc,
                                         const DynamicSystem& dyn,
                                         const BuildOptions& bo = {})
{
  auto sim = Simulation::build(nc, dyn, bo);
  REQUIRE_MESSAGE(sim.has_value(), error_of(sim));
  return std::move(*sim);
}

/// `sim` rebound to @p nc runs as a fresh build of @p nc; false when both
/// refuse the point with the same message.
bool fixsys_rebinds(Simulation& sim,
                    const NetworkCase& nc,
                    const DynamicSystem& dyn,
                    double t_end)
{
  const auto rb = sim.rebind(nc);
  auto fresh = Simulation::build(nc, dyn);
  if (!rb.has_value() || !fresh.has_value()) {
    CHECK(error_of(rb) == error_of(fresh));
    return false;
  }
  CHECK_MESSAGE(rb.value_or(false), sim.rebind_refusal());
  const auto a = sim.initial_state();
  const auto b = (*fresh)->initial_state();
  CHECK(std::ranges::equal(a, b));
  CHECK(same_run(env_run(**fresh, t_end), env_run(sim, t_end)));
  return true;
}

StabDemand& fixsys_demand(NetworkCase& nc, int uid)
{
  const auto it =
      std::ranges::find(nc.demand_array, gtopt::Uid {uid}, &StabDemand::uid);
  REQUIRE(it != nc.demand_array.end());
  return *it;
}

Event fixsys_event(const char* name, double t, const char* type)
{
  return Event {
      .uid = gtopt::unknown_uid, .name = name, .time = t, .type = type};
}

/// ieee9 with G3 without a dynamic model: a fixed injection.
LoadedCase fixsys_ieee9()
{
  auto c =
      load_case("ieee9_classical/ieee9.json", "ieee9_classical/ieee9.dyn.json");
  std::erase_if(c.dyn.gencls_array,
                [](const auto& g) { return g.generator == gtopt::Uid {3}; });
  c.dyn.options.unmodeled_generator = "constant_power";
  return c;
}

/// The nine-bus classical case with demand 5 as a CIM5 motor.
LoadedCase fixsys_motor()
{
  auto c =
      load_case("ieee9_classical/ieee9.json", "ieee9_classical/ieee9.dyn.json");
  c.dyn.cim5_array.push_back(Cim5 {
      .uid = 1,
      .name = "m5",
      .demand = 5,
      .ra = 0.01,
      .xa = 0.1,
      .xm = 3.0,
      .r1 = 0.03,
      .x1 = 0.12,
      .r2 = 0.08,
      .x2 = 0.05,
      .h = 0.5,
  });
  return c;
}

/// The nine-bus classical case with demand 5 as an exponential load
/// that depends on the frequency.
LoadedCase fixsys_exp_load()
{
  auto c =
      load_case("ieee9_classical/ieee9.json", "ieee9_classical/ieee9.dyn.json");
  c.dyn.exp_load_array.push_back(ExpLoad {
      .uid = 1,
      .name = "x5",
      .demand = 5,
      .np = 1.3,
      .nq = 2.0,
      .kpf = 1.5,
      .kqf = 0.5,
  });
  return c;
}

NetBranch fixsys_branch(int from, int to, double r, double x, double shift)
{
  return NetBranch {
      .from = from,
      .to = to,
      .pi = gtopt::acpf::branch_blocks(gtopt::acpf::Branch {
          .from = from,
          .to = to,
          .r = r,
          .x = x,
          .tap = shift != 0.0 ? 1.03 : 1.0,
          .b = 0.1,
          .shift = shift,
      }),
  };
}

/// The current balances of @p net, branch by branch.
std::vector<double> fixsys_branch_sum(const NetworkDae& net,
                                      std::span<const double> z,
                                      std::size_t nb)
{
  std::vector<double> phi(z.size(), 0.0);
  const auto v = [&](int b)
  {
    const auto i = static_cast<std::size_t>(b);
    return Complex {z[2 * i], z[(2 * i) + 1]};
  };
  const auto draw = [&](int b, Complex i)
  {
    // the row of Vi holds Re(I), the row of Vr holds Im(I)
    const auto k = static_cast<std::size_t>(b);
    phi[(2 * k) + 1] += i.real();
    phi[2 * k] += i.imag();
  };
  for (std::size_t k = 0; k < net.num_branches(); ++k) {
    const auto& br = net.branch(static_cast<int>(k));
    if (!br.active) {
      continue;
    }
    const auto [ff, ft, tf, tt] = br.modified
        ? br.y_mod
        : std::array {br.pi.yff, br.pi.yft, br.pi.ytf, br.pi.ytt};
    draw(br.from, (ff * v(br.from)) + (ft * v(br.to)));
    draw(br.to, (tf * v(br.from)) + (tt * v(br.to)));
  }
  for (std::size_t b = 0; b < nb; ++b) {
    const int i = static_cast<int>(b);
    draw(i, net.shunt(i) * v(i));
  }
  return phi;
}

struct SegmentRun
{
  RunReport rep {};
  std::vector<double> t {};
  std::vector<double> z {};
};

SegmentRun fixsys_segment_run(Simulation& sim,
                              const std::vector<Event>& events,
                              bool share,
                              SimulationOptions opts = {})
{
  REQUIRE(sim.reset().has_value());
  sim.set_extra_events(events);
  SegmentRun r;
  opts.record_trajectory = false;
  opts.share_pre_event = share;
  opts.on_step = [&](double t, std::span<const double> z)
  {
    r.t.push_back(t);
    r.z.insert(r.z.end(), z.begin(), z.end());
  };
  Trajectory out;
  auto rep = sim.run(opts, out);
  REQUIRE_MESSAGE(rep.has_value(), error_of(rep));
  r.rep = std::move(*rep);
  return r;
}

bool fixsys_same(const SegmentRun& a, const SegmentRun& b)
{
  const auto& x = a.rep.stats;
  const auto& y = b.rep.stats;
  return a.t == b.t && a.z == b.z && x.steps == y.steps
      && x.newton_iters == y.newton_iters && x.jac_evals == y.jac_evals
      && x.factorizations == y.factorizations && x.solves == y.solves
      && x.rejected_error == y.rejected_error
      && a.rep.mode_events == b.rep.mode_events
      && a.rep.scheduled_events == b.rep.scheduled_events
      && a.rep.root_hits == b.rep.root_hits;
}

LoadedCase fixsys_kundur()
{
  auto c = load_case("kundur_k2a/k2a.json", "kundur_edac/k2a_edac.dyn.json");
  c.dyn.event_array.clear();
  return c;
}

/// Contingencies that all start at t = 1 s.
std::vector<std::vector<Event>> fixsys_contingencies()
{
  auto fault = fixsys_event("fault_B8", 1.0, "bus_fault");
  fault.bus = 8;
  auto clear = fixsys_event("clear_B8", 1.1, "clear_fault");
  clear.bus = 8;
  auto open = fixsys_event("open_L8-9-1", 1.1, "line_trip");
  open.line = 5;
  auto trip = fixsys_event("trip_G1", 1.0, "generator_trip");
  trip.generator = 1;
  auto line = fixsys_event("open_L7-8-1", 1.0, "line_trip");
  line.line = 3;
  return {{fault, clear, open}, {trip}, {line}};
}

}  // namespace

TEST_CASE("NetworkDae: Y follows the switching, branch by branch")  // NOLINT
{
  constexpr std::size_t nb = 4;
  DaeContext ctx;
  for (int i = 0; std::cmp_less(i, nb); ++i) {
    ctx.bus.push_back({.vr = VarIdx {2 * i}, .vi = VarIdx {(2 * i) + 1}});
    ctx.v0.emplace_back(1.0, 0.0);
  }
  // two parallel circuits, a phase shifter, a radial bus
  NetworkDae net(ctx,
                 {
                     fixsys_branch(0, 1, 0.01, 0.1, 0.0),
                     fixsys_branch(1, 0, 0.02, 0.2, 0.0),
                     fixsys_branch(1, 2, 0.0, 0.08, 0.3),
                     fixsys_branch(2, 0, 0.01, 0.15, 0.0),
                     fixsys_branch(2, 3, 0.03, 0.3, 0.0),
                 },
                 {Complex {0.0, 0.2}, {}, Complex {0.05, -0.1}, {}});
  const std::vector<double> z {1.02, 0.01, 0.99, -0.12, 0.97, 0.2, 1.01, -0.05};
  const auto residual = [&]
  {
    std::vector<double> phi(z.size(), 0.0);
    net.residual(0.0, z, phi);
    return phi;
  };
  const auto check = [&]
  {
    const auto got = residual();
    const auto want = fixsys_branch_sum(net, z, nb);
    for (std::size_t i = 0; i < got.size(); ++i) {
      CAPTURE(i);
      CHECK(std::abs(got[i] - want[i]) < 1e-12);
    }
  };
  check();
  const auto first = residual();
  const auto state = net.event_state();
  net.set_branch_active(1, /*on=*/false);
  check();
  net.set_branch_active(2, /*on=*/false);
  check();
  net.add_fault(2, Complex {10.0, -50.0});
  net.add_load_step(3, Complex {0.3, 0.1});
  check();
  net.set_branch_active(1, /*on=*/true);
  net.clear_fault(2);
  check();
  // an open pole or a fault along the line, then its π again
  const Complex half {0.6, -4.0};
  net.set_branch_blocks(0, {half, -half, -half, half + Complex {0.5, -2.0}});
  check();
  net.restore_branch(0);
  net.add_switched_shunt(1, Complex {0.0, 0.25});
  check();
  // back to the state as built: the same bits, whatever came in between
  net.restore_event_state(state);
  CHECK(residual() == first);
}

TEST_CASE("A phase shifter open at build closes with its own Y")  // NOLINT
{
  // the shifter was recorded as a reciprocal branch while open, and its
  // one-way entries went to the mirrored slots once it closed
  auto c = fixsys_ieee9();
  c.net.line_array[3].shift = 4.0;
  auto open = c.net;
  open.line_array[3].active = false;
  auto sim = fixsys_build(open, c.dyn);
  REQUIRE(sim->rebind(c.net).value_or(false));
  auto fresh = fixsys_build(c.net, c.dyn);
  const auto values = [](Simulation& s)
  {
    auto& pb = s.problem();
    std::vector<double> v(static_cast<std::size_t>(pb.pattern().nnz()));
    pb.assemble(AssemblyMode::step, 0.0, s.initial_state(), 10.0, v);
    return v;
  };
  CHECK(values(*sim) == values(*fresh));
  CHECK(same_run(env_run(*fresh, 2.0), env_run(*sim, 2.0)));
}

TEST_CASE("The kept constant part of the Jacobian = a full pass")  // NOLINT
{
  // one problem assembles often, over masks, modes and switchings; the
  // other assembles once at the same state
  const auto c = fixsys_kundur();
  auto used = fixsys_build(c.net, c.dyn);
  const std::vector<double> z(used->initial_state().begin(),
                              used->initial_state().end());
  const auto values = [&](Simulation& s, AssemblyMode mode)
  {
    auto& pb = s.problem();
    std::vector<double> v(static_cast<std::size_t>(pb.pattern().nnz()));
    pb.assemble(mode, 0.0, z, 25.0, v);
    return v;
  };
  for (const int line : {-1, 4, 0, -1, 2}) {
    CAPTURE(line);
    auto nc = c.net;
    if (line >= 0) {
      nc.line_array[static_cast<std::size_t>(line)].active = false;
    }
    if (!used->rebind(nc).value_or(false)) {
      continue;  // a load flow without a solution: nothing to compare
    }
    auto once = fixsys_build(nc, c.dyn);
    for (const auto mode : {AssemblyMode::step, AssemblyMode::algebraic_reinit})
    {
      const auto a = values(*used, mode);
      CHECK(a == values(*once, mode));
      CHECK(a == values(*used, mode));  // from the kept part
    }
  }
}

TEST_CASE("Rebind: night and day are one system")  // NOLINT
{
  const auto c = fixsys_ieee9();
  const auto day = c.net;
  auto night = c.net;  // G3 (solar) at 0, D5 and its Q at 0
  night.generator_array[2].pgen = 0.0;
  fixsys_demand(night, 5).p = 0.0;
  fixsys_demand(night, 5).q = 0.0;
  auto evening = night;  // G3 out of service instead of at 0
  evening.generator_array[2].active = false;
  auto outage = day;
  outage.line_array[4].active = false;
  auto other_slack = day;  // G3 holds the angle: an ideal source there
  other_slack.bus_array[0].type = "pv";
  other_slack.bus_array[2].type = "slack";
  const std::array<const NetworkCase*, 7> points {
      &day, &night, &evening, &other_slack, &outage, &night, &day};
  SUBCASE("built by day")
  {
    auto sim = fixsys_build(day, c.dyn);
    for (const auto* p : points) {
      CHECK(fixsys_rebinds(*sim, *p, c.dyn, 2.0));
    }
  }
  SUBCASE("built by night")
  {
    auto sim = fixsys_build(night, c.dyn);
    for (const auto* p : points) {
      CHECK(fixsys_rebinds(*sim, *p, c.dyn, 2.0));
    }
  }
  SUBCASE("built with the ideal source at G3")
  {
    auto sim = fixsys_build(other_slack, c.dyn);
    for (const auto* p : points) {
      CHECK(fixsys_rebinds(*sim, *p, c.dyn, 2.0));
    }
  }
}

TEST_CASE("Rebind: every load model from and to zero")  // NOLINT
{
  struct LoadPoint
  {
    const char* what;
    LoadedCase c;
    int demand;
  };
  for (const auto& lc :
       {
           LoadPoint {
               .what = "CIM5",
               .c = fixsys_motor(),
               .demand = 5,
           },
           LoadPoint {
               .what = "exponential, frequency dependent",
               .c = fixsys_exp_load(),
               .demand = 5,
           },
           LoadPoint {
               .what = "composite load",
               .c = load_case("cmpldw_twobus/cmpldw_twobus.json",
                              "cmpldw_twobus/dip80.dyn.json"),
               .demand = 1,
           },
       })
  {
    CAPTURE(lc.what);
    auto c = lc.c;
    for (auto& m : c.dyn.cim5_array) {
      m.mbase = {};  // sized from P at every point
    }
    auto zero = c.net;
    fixsys_demand(zero, lc.demand).p = 0.0;
    fixsys_demand(zero, lc.demand).q = 0.0;
    auto less = c.net;
    fixsys_demand(less, lc.demand).p *= 0.8;
    fixsys_demand(less, lc.demand).q *= 0.8;
    auto sim = fixsys_build(c.net, c.dyn);
    for (const auto* p : {&zero, &less, &c.net}) {
      CHECK(fixsys_rebinds(*sim, *p, c.dyn, 1.5));
    }
    auto from_zero = fixsys_build(zero, c.dyn);
    for (const auto* p : {&c.net, &zero, &less}) {
      CHECK(fixsys_rebinds(*from_zero, *p, c.dyn, 1.5));
    }
  }
}

TEST_CASE("Rebind: an unmodelled unit of a slack bus by its status")  // NOLINT
{
  // two units without a model at the slack bus: the one in service is
  // the ideal source, the other one's t = 0 trip is not an error
  auto c = fixsys_ieee9();
  std::erase_if(c.dyn.gencls_array,
                [](const auto& g) { return g.generator == gtopt::Uid {1}; });
  auto twin = c.net.generator_array[0];
  twin.uid = gtopt::Uid {11};
  twin.name = "G1b";
  c.net.generator_array.push_back(twin);
  auto one = c.net;
  one.generator_array.back().active = false;
  auto sim = fixsys_build(c.net, c.dyn);
  CHECK(fixsys_rebinds(*sim, one, c.dyn, 1.5));
  CHECK(fixsys_rebinds(*sim, c.net, c.dyn, 1.5));
  auto idle = c.net;  // in service at 0 MW: still the source
  idle.generator_array[0].pgen = 0.0;
  idle.generator_array.back().pgen = 0.0;
  CHECK(fixsys_rebinds(*sim, idle, c.dyn, 1.5));
}

TEST_CASE("Rebind: HVDC terminals take new powers")  // NOLINT
{
  const auto c = load_case("dynawo_hvdc_vsc/dynawo_hvdc_vsc.json",
                           "dynawo_hvdc_vsc/dynawo_hvdc_vsc.dyn.json");
  auto sim = fixsys_build(c.net, c.dyn);
  int bound = 0;
  for (const double dq : {0.0, 10.0, -20.0, 0.0}) {
    CAPTURE(dq);
    auto nc = c.net;
    // the reactive powers: the DC balance of the case stays
    nc.generator_array[1].qgen = c.net.generator_array[1].qgen.value_or(0) + dq;
    nc.generator_array[2].qgen = c.net.generator_array[2].qgen.value_or(0) - dq;
    bound += fixsys_rebinds(*sim, nc, c.dyn, 0.5) ? 1 : 0;
  }
  CHECK(bound == 4);
}

TEST_CASE("Rebind: a point without a steady state is a named error")  // NOLINT
{
  SUBCASE("a motor that generates")
  {
    const auto c = fixsys_motor();
    auto sim = fixsys_build(c.net, c.dyn);
    const auto first = env_run(*sim, 1.5);
    auto nc = c.net;
    fixsys_demand(nc, 5).p = -5.0;
    const auto rb = sim->rebind(nc);
    CHECK_FALSE(rb.has_value());
    CHECK(error_of(rb).contains("has no steady state"));
    CHECK(error_of(rb) == error_of(Simulation::build(nc, c.dyn)));
    // nothing changed: the point before still runs
    REQUIRE((*sim).reset().has_value());
    CHECK(same_run(first, env_run(*sim, 1.5)));
  }
  SUBCASE("unmodeled_generator = error: only at the slack, or out")
  {
    auto c = fixsys_ieee9();
    c.dyn.options.unmodeled_generator = "error";
    CHECK(error_of(Simulation::build(c.net, c.dyn))
              .contains("has no machine model"));
    auto out = c.net;
    out.generator_array[2].active = false;
    auto sim = fixsys_build(out, c.dyn);
    const auto rb = sim->rebind(c.net);
    CHECK_FALSE(rb.has_value());
    CHECK(error_of(rb).contains("has no machine model"));
  }
}

TEST_CASE("Rebind: refusals over a day of operating points")  // NOLINT
{
  // 24 hourly points: load curve, G3 solar (0 at night), D6 off some
  // hours, G2 out one morning, a line out one afternoon
  const auto c = fixsys_ieee9();
  auto sim = fixsys_build(c.net, c.dyn);
  int refused = 0;
  int solved = 0;
  for (int h = 0; h < 24; ++h) {
    CAPTURE(h);
    auto nc = c.net;
    const double load =
        0.7 + (0.25 * std::sin((h - 8) * std::numbers::pi / 12.0));
    for (auto& d : nc.demand_array) {
      d.p *= load;
      d.q *= load;
    }
    const double sun =
        std::max(0.0, std::sin((h - 6) * std::numbers::pi / 12.0));
    nc.generator_array[2].pgen = h > 6 && h < 18 ? 85.0 * sun : 0.0;
    if (h < 4) {
      fixsys_demand(nc, 6).p = 0.0;
      fixsys_demand(nc, 6).q = 0.0;
    }
    nc.generator_array[1].active = h < 8 || h > 10;
    nc.line_array[4].active = h < 14 || h > 16;
    const auto rb = sim->rebind(nc);
    if (!rb.has_value()) {
      CHECK(error_of(rb) == error_of(Simulation::build(nc, c.dyn)));
      continue;
    }
    ++solved;
    refused += *rb ? 0 : 1;
  }
  CHECK(refused == 0);
  CHECK(solved >= 20);
}

TEST_CASE("Pre-event segment: shared = integrated")  // NOLINT
{
  const auto c = fixsys_kundur();
  const auto list = fixsys_contingencies();
  auto alone = fixsys_build(c.net, c.dyn);
  SimulationOptions opts;
  opts.t_end = 5.0;
  std::vector<SegmentRun> want;
  want.reserve(list.size());
  for (const auto& e : list) {
    want.push_back(fixsys_segment_run(*alone, e, /*share=*/false, opts));
    CHECK(want.back().rep.shared_steps == 0);
    CHECK(want.back().rep.shared_refusal.empty());
  }
  SUBCASE("in every order")
  {
    std::array<std::size_t, 3> order {0, 1, 2};
    for (bool more = true; more;
         more = std::ranges::next_permutation(order).found)
    {
      auto sim = fixsys_build(c.net, c.dyn);
      bool first = true;
      for (const auto k : order) {
        CAPTURE(k);
        const auto r = fixsys_segment_run(*sim, list[k], /*share=*/true, opts);
        CHECK(fixsys_same(r, want[k]));
        CHECK_MESSAGE(r.rep.shared_refusal.empty(), r.rep.shared_refusal);
        CHECK((r.rep.shared_steps > 0) == !first);
        first = false;
      }
    }
  }
  SUBCASE("a new point starts its own segment")
  {
    auto sim = fixsys_build(c.net, c.dyn);
    (void)fixsys_segment_run(*sim, list[0], /*share=*/true, opts);
    auto nc = c.net;
    for (auto& d : nc.demand_array) {
      d.p *= 0.99;
    }
    REQUIRE(sim->rebind(nc).value_or(false));
    const auto r = fixsys_segment_run(*sim, list[1], /*share=*/true, opts);
    CHECK(r.rep.shared_steps == 0);
    auto fresh = fixsys_build(nc, c.dyn);
    CHECK(fixsys_same(
        r, fixsys_segment_run(*fresh, list[1], /*share=*/false, opts)));
  }
  SUBCASE("other options or another first event: integrated again")
  {
    auto sim = fixsys_build(c.net, c.dyn);
    (void)fixsys_segment_run(*sim, list[0], /*share=*/true, opts);
    auto fine = opts;
    fine.dae.rtol = opts.dae.rtol * 0.1;
    CHECK(
        fixsys_segment_run(*sim, list[0], /*share=*/true, fine).rep.shared_steps
        == 0);
    auto later = list[1];
    later.front().time = 1.5;
    CHECK(fixsys_segment_run(*sim, later, /*share=*/true, fine).rep.shared_steps
          == 0);
  }
  SUBCASE("stopped in the segment")
  {
    auto sim = fixsys_build(c.net, c.dyn);
    (void)fixsys_segment_run(*sim, list[0], /*share=*/true, opts);
    bool stop = false;
    long calls = 0;
    auto stopping = opts;
    stopping.stop = &stop;
    stopping.on_progress = [&](double) { stop = ++calls == 3; };
    const auto r = fixsys_segment_run(*sim, list[1], /*share=*/true, stopping);
    CHECK(r.rep.stopped_early);
    CHECK(r.rep.stats.steps == 3);
    // and the next contingency still takes the whole segment
    const auto next = fixsys_segment_run(*sim, list[2], /*share=*/true, opts);
    CHECK(fixsys_same(next, want[2]));
    CHECK(next.rep.shared_steps > 3);
  }
}

TEST_CASE("Pre-event segment: islands, units out, unbalanced faults")  // NOLINT
{
  auto c = fixsys_ieee9();
  c.dyn.event_array.clear();
  auto net = c.net;
  net.generator_array[2].active = false;  // the t = 0 trip of every run
  // B8 isolated: both its lines open
  auto l78 = fixsys_event("open_L7-8", 0.5, "line_trip");
  l78.line = 8;
  auto l89 = fixsys_event("open_L8-9", 0.6, "line_trip");
  l89.line = 9;
  // a bolted fault left on: the machines lose step
  auto lost = fixsys_event("fault_B7", 0.5, "bus_fault");
  lost.bus = 7;
  lost.g = 10000.0;
  auto slg = fixsys_event("slg_B5", 0.5, "bus_fault");
  slg.bus = 5;
  slg.fault_type = "1ph";
  auto clear = fixsys_event("clear_B5", 0.6, "clear_fault");
  clear.bus = 5;
  auto sc = load_short_circuit_data(
      case_path("anderson_ieee9_unbalanced/ieee9.sc.json").string());
  REQUIRE_MESSAGE(sc.has_value(), error_of(sc));
  BuildOptions bo;
  bo.unbalanced.sequence_data =
      std::make_shared<const ShortCircuitData>(std::move(*sc));
  const std::vector<std::vector<Event>> list {
      {l78, l89}, {lost}, {slg, clear}, {l78, l89}};
  SimulationOptions opts;
  opts.t_end = 2.0;
  auto sim = fixsys_build(net, c.dyn, bo);
  for (std::size_t k = 0; k < list.size(); ++k) {
    CAPTURE(k);
    auto fresh = fixsys_build(net, c.dyn, bo);
    const auto want =
        fixsys_segment_run(*fresh, list[k], /*share=*/false, opts);
    const auto r = fixsys_segment_run(*sim, list[k], /*share=*/true, opts);
    CHECK(fixsys_same(r, want));
    CHECK((r.rep.shared_steps > 0) == (k > 0));
  }
}

TEST_CASE("Pre-event segment: a failed run leaves it usable")  // NOLINT
{
  const auto c = fixsys_kundur();
  const auto list = fixsys_contingencies();
  auto sim = fixsys_build(c.net, c.dyn);
  SimulationOptions opts;
  opts.t_end = 2.0;
  (void)fixsys_segment_run(*sim, list[0], /*share=*/true, opts);
  // an event on an element that does not exist ends the run at t = 1
  auto bad = fixsys_event("no_such_line", 1.0, "line_trip");
  bad.line = 9999;
  REQUIRE((*sim).reset().has_value());
  sim->set_extra_events({bad});
  Trajectory out;
  auto failing = opts;
  failing.record_trajectory = false;
  failing.share_pre_event = true;
  CHECK_FALSE(sim->run(failing, out).has_value());
  const auto r = fixsys_segment_run(*sim, list[2], /*share=*/true, opts);
  auto fresh = fixsys_build(c.net, c.dyn);
  CHECK(r.rep.shared_steps > 0);
  CHECK(fixsys_same(
      r, fixsys_segment_run(*fresh, list[2], /*share=*/false, opts)));
}

TEST_CASE("Pre-event segment: with kept factors and logic roots")  // NOLINT
{
  // the re-initialisation keeps its LU factors for the whole run and a
  // relay root may leave the step standing: neither crosses the first
  // event of a shared run
  const auto c = fixsys_kundur();
  const auto list = fixsys_contingencies();
  for (const bool keep : {false, true}) {
    for (const bool go_on : {false, true}) {
      CAPTURE(keep);
      CAPTURE(go_on);
      SimulationOptions opts;
      opts.t_end = 5.0;
      opts.dae.reinit.keep_factors = keep;
      opts.dae.continue_logic_roots = go_on;
      auto sim = fixsys_build(c.net, c.dyn);
      auto alone = fixsys_build(c.net, c.dyn);
      for (std::size_t k = 0; k < list.size(); ++k) {
        CAPTURE(k);
        const auto want =
            fixsys_segment_run(*alone, list[k], /*share=*/false, opts);
        const auto r = fixsys_segment_run(*sim, list[k], /*share=*/true, opts);
        CHECK(fixsys_same(r, want));
        CHECK((r.rep.shared_steps > 0) == (k > 0));
        CHECK(r.rep.reinits == want.rep.reinits);
        CHECK(r.rep.reinit.factorizations == want.rep.reinit.factorizations);
        CHECK(r.rep.reinit_fallbacks == want.rep.reinit_fallbacks);
        CHECK(r.rep.continued_roots == want.rep.continued_roots);
      }
    }
  }
  // the options belong to the segment: another value integrates again
  auto sim = fixsys_build(c.net, c.dyn);
  SimulationOptions opts;
  opts.t_end = 1.5;
  (void)fixsys_segment_run(*sim, list[0], /*share=*/true, opts);
  opts.dae.reinit.keep_factors = !opts.dae.reinit.keep_factors;
  CHECK(fixsys_segment_run(*sim, list[1], /*share=*/true, opts).rep.shared_steps
        == 0);
}

TEST_CASE("Pre-event segment: the work limit counts its steps")  // NOLINT
{
  // the same end, at the same instant and count, whether the steps
  // before the event were integrated or taken from an earlier run
  const auto c = fixsys_kundur();
  const auto list = fixsys_contingencies();
  SimulationOptions opts;
  opts.t_end = 5.0;
  const auto hit = [&](Simulation& sim, const WorkLimit& work, bool share)
  {
    REQUIRE(sim.reset().has_value());
    sim.set_extra_events(list[0]);
    auto o = opts;
    o.record_trajectory = false;
    o.share_pre_event = share;
    o.work = work;
    Trajectory out;
    CHECK_FALSE(sim.run(o, out).has_value());
    REQUIRE(sim.last_work_limit().has_value());
    return sim.last_work_limit().value_or(WorkLimitHit {});
  };
  // one window for the whole run: the bound falls in the segment (its
  // third step), then after the event
  const long cap = 2L * static_cast<long>(std::ceil(10.0 / opts.dae.h_max));
  auto sim = fixsys_build(c.net, c.dyn);
  const auto first = fixsys_segment_run(*sim, list[0], /*share=*/true, opts);
  REQUIRE(first.rep.stats.steps > cap + 2);
  for (const double window : {0.01, 10.0}) {
    CAPTURE(window);
    const WorkLimit work {.window = window, .max_steps = 1};
    auto alone = fixsys_build(c.net, c.dyn);
    const auto want = hit(*alone, work, /*share=*/false);
    const auto got = hit(*sim, work, /*share=*/true);
    CHECK(want.kind == WorkKind::steps);
    CHECK(got.kind == want.kind);
    CHECK(got.t == want.t);
    CHECK(got.count == want.count);
    CHECK(got.message() == want.message());
    CHECK((want.t < 1.0) == (window < 1.0));
  }
  // a run ended by its limit leaves the segment usable
  const auto next = fixsys_segment_run(*sim, list[1], /*share=*/true, opts);
  CHECK(next.rep.shared_steps > 0);
  auto fresh = fixsys_build(c.net, c.dyn);
  CHECK(fixsys_same(
      next, fixsys_segment_run(*fresh, list[1], /*share=*/false, opts)));
}

TEST_CASE("Pre-event segment: refusals are named")  // NOLINT
{
  const auto c = fixsys_kundur();
  const auto list = fixsys_contingencies();
  auto sim = fixsys_build(c.net, c.dyn);
  SimulationOptions opts;
  opts.t_end = 1.5;
  const auto why = [&](const std::vector<Event>& e, const SimulationOptions& o)
  {
    for (int pass = 0; pass < 2; ++pass) {
      const auto r = fixsys_segment_run(*sim, e, /*share=*/true, o);
      CHECK(r.rep.shared_steps == 0);
      if (pass == 1) {
        return r.rep.shared_refusal;
      }
    }
    return std::string {};
  };
  SUBCASE("an event at t = 0")
  {
    auto now = list[2];
    now.front().time = 0.0;
    CHECK(why(now, opts).contains("at t = 0"));
  }
  SUBCASE("another integrator")
  {
    opts.solver = "trap";
    CHECK(why(list[2], opts).contains("does not share segments"));
  }
  SUBCASE("a trajectory")
  {
    REQUIRE((*sim).reset().has_value());
    sim->set_extra_events(list[2]);
    opts.share_pre_event = true;
    Trajectory out;
    const auto rep = sim->run(opts, out);
    REQUIRE_MESSAGE(rep.has_value(), error_of(rep));
    CHECK(rep->shared_refusal.contains("records its trajectory"));
  }
}

TEST_CASE("Kept Jacobian rows = every row differentiated")  // NOLINT
{
  // at every accepted step of runs that cross limiters, relays, faults
  // and switchings, then at another point: the rows kept since the last
  // mode change against a full differentiation, bit for bit
  struct RowsCase
  {
    const char* net;
    const char* dyn;
    double t_end;
  };
  for (const auto& rc :
       {
           RowsCase {
               .net = "pf2gtopt_ieee39/IEEE_39.net.json",
               .dyn = "ieee39_ufls/ieee39_ufls.dyn.json",
               .t_end = 6.0,
           },
           RowsCase {
               .net = "openipsl_reeca1/openipsl_reeca1.json",
               .dyn = "openipsl_reeca1/CurrentLimitQ.dyn.json",
               .t_end = 3.0,
           },
           RowsCase {
               .net = "stepss_nordic/nordic_a.net.json",
               .dyn = "stepss_nordic/nordic_a.dyn.json",
               .t_end = 5.0,
           },
       })
  {
    CAPTURE(rc.dyn);
    const auto c = load_case(rc.net, rc.dyn);
    auto sim = fixsys_build(c.net, c.dyn);
    auto& pb = sim->problem();
    std::vector<double> kept(static_cast<std::size_t>(pb.pattern().nnz()));
    std::vector<double> full(kept.size());
    long different = 0;
    long steps = 0;
    SimulationOptions opts;
    opts.record_trajectory = false;
    opts.t_end = rc.t_end;
    opts.on_step = [&](double t, std::span<const double> z)
    {
      pb.assemble(AssemblyMode::step, t, z, 50.0, kept);
      for (const auto& d : pb.devices()) {
        if (const auto* g = dynamic_cast<const BlockDiagramDae*>(d.get())) {
          g->forget_kept_rows();
        }
      }
      pb.assemble(AssemblyMode::step, t, z, 50.0, full);
      different += kept == full ? 0 : 1;
      ++steps;
    };
    Trajectory out;
    int modes = 0;
    for (const double k : {1.0, 0.999}) {
      auto nc = c.net;
      for (auto& d : nc.demand_array) {
        d.p *= k;
      }
      REQUIRE(sim->rebind(nc).value_or(false));
      const auto rep = sim->run(opts, out);
      REQUIRE_MESSAGE(rep.has_value(), error_of(rep));
      modes += rep->mode_events;
    }
    CHECK(different == 0);
    CHECK(steps > 0);
    MESSAGE(std::format("{} steps, {} mode events", steps, modes));
  }
}
