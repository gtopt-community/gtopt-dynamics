// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      test_stability_env.cpp
 * @brief     Simulation::reset / rebind and StabilityEnv (steps 8, 8b):
 *            re-runs and rebound points are bit-identical to fresh
 *            builds, snapshot / restore, error codes, early stop, the
 *            allocations of a rebound point, and the reuse win and
 *            rebind vs rebuild (perf suite)
 */
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <complex>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <format>
#include <fstream>
#include <limits>
#include <memory>
#include <numbers>
#include <print>
#include <span>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt_stability/simulation.hpp>
#include <gtopt_stability/stability_env.hpp>

#include "alloc_counter.hpp"
#include "error_of.hpp"
#include "run_capture.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::env_run;
using gtopt::stab::test::load_case;
using gtopt::stab::test::same_run;

namespace
{

struct BundledCase
{
  const char* net;
  const char* dyn;
  double t_end;
};

/// Every bundled case with a dynamic file (their own events).
constexpr std::array k_env_cases {
    BundledCase {
        .net = "ieee9_classical/ieee9.json",
        .dyn = "ieee9_classical/ieee9.dyn.json",
        .t_end = 3.0,
    },
    BundledCase {
        .net = "kundur_k2a/k2a.json",
        .dyn = "kundur_k2a/k2a.dyn.json",
        .t_end = 5.0,
    },
    BundledCase {
        .net = "kundur_k2a/k2a.json",
        .dyn = "kundur_edac/k2a_edac.dyn.json",
        .t_end = 8.0,
    },
    BundledCase {
        .net = "pf2gtopt_ieee39/IEEE_39.net.json",
        .dyn = "pf2gtopt_ieee39/IEEE_39.dyn.json",
        .t_end = 3.0,
    },
    BundledCase {
        .net = "pf2gtopt_ieee39/IEEE_39.net.json",
        .dyn = "ieee39_ufls/ieee39_ufls.dyn.json",
        .t_end = 8.0,
    },
    BundledCase {
        .net = "pf2gtopt_wscc9/nine_bus_avr_pss.net.json",
        .dyn = "pf2gtopt_wscc9/nine_bus_avr_pss.dyn.json",
        .t_end = 3.0,
    },
    BundledCase {
        .net = "psd_omib/omib.json",
        .dyn = "psd_omib/omib.dyn.json",
        .t_end = 3.0,
    },
    BundledCase {
        .net = "psd_three_bus/three_bus.json",
        .dyn = "psd_three_bus/genrou.dyn.json",
        .t_end = 3.0,
    },
    BundledCase {
        .net = "psd_three_bus/three_bus.json",
        .dyn = "psd_three_bus/sexs.dyn.json",
        .t_end = 3.0,
    },
    BundledCase {
        .net = "psse_csvgn1/psse_csvgn1.json",
        .dyn = "psse_csvgn1/psse_csvgn1.dyn.json",
        .t_end = 3.0,
    },
};

bool same_margin(const Margin& a, const Margin& b)
{
  return a.value == b.value && a.t == b.t && a.where == b.where
      && a.contingency == b.contingency && a.unit == b.unit;
}

bool same_result(const OracleResult& a, const OracleResult& b)
{
  return a.stable == b.stable && same_margin(a.angle, b.angle)
      && same_margin(a.nadir, b.nadir) && same_margin(a.rocof, b.rocof)
      && same_margin(a.voltage, b.voltage) && a.shed_mw == b.shed_mw
      && a.tripped_mw == b.tripped_mw && a.stats.steps == b.stats.steps
      && a.stats.newton_iters == b.stats.newton_iters;
}

/// Kundur two-area with the EDAC relays and no events of its own.
gtopt::stab::test::LoadedCase kundur_quiet()
{
  auto c = load_case("kundur_k2a/k2a.json", "kundur_edac/k2a_edac.dyn.json");
  c.dyn.event_array.clear();
  return c;
}

Event env_event(const char* name, double t, const char* type)
{
  return Event {
      .uid = gtopt::unknown_uid, .name = name, .time = t, .type = type};
}

/// A bolted fault at bus 8 cleared by L8-9-1, a G1 trip, a line trip.
std::vector<Contingency> kundur_contingencies()
{
  auto fault = env_event("fault_B8", 1.0, "bus_fault");
  fault.bus = 8;
  auto clear = env_event("clear_B8", 1.1, "clear_fault");
  clear.bus = 8;
  auto open = env_event("open_L8-9-1", 1.1, "line_trip");
  open.line = 5;
  auto trip = env_event("trip_G1", 1.0, "generator_trip");
  trip.generator = 1;
  auto line = env_event("open_L7-8-1", 1.0, "line_trip");
  line.line = 3;
  return {{fault, clear, open}, {trip}, {line}};
}

OracleOptions oracle_options(bool early_stop = true)
{
  OracleOptions o;
  o.t_end = 8.0;
  o.stop.on = early_stop;
  return o;
}

std::unique_ptr<StabilityEnv> make_env(const gtopt::stab::test::LoadedCase& c)
{
  auto env = StabilityEnv::build(c.net, c.dyn);
  REQUIRE_MESSAGE(env.has_value(), gtopt::stab::test::error_of(env));
  return std::move(*env);
}

InitReport env_init(StabilityEnv& env)
{
  auto r = env.initialize();
  REQUIRE_MESSAGE(r.has_value(), gtopt::stab::test::error_of(r));
  return *r;
}

struct AllocCount
{
  std::int64_t calls {0};
  std::int64_t bytes {0};
};

/// The heap allocations of f() on this thread.
template<class F>
AllocCount count_allocations(F&& f)
{
  gtopt::stab::test::alloc_counter_start();
  std::forward<F>(f)();
  const auto c = gtopt::stab::test::alloc_counter_stop();
  return {.calls = c.calls, .bytes = c.bytes};
}

/// Another operating point: every demand and every unit's P scaled by
/// k (a CIM5 sized from P keeps its P; zero stays zero).
gtopt::stab::NetworkCase scaled_point(const gtopt::stab::test::LoadedCase& c,
                                      double k)
{
  auto nc = c.net;
  for (auto& d : nc.demand_array) {
    const bool motor = std::ranges::any_of(
        c.dyn.cim5_array, [&](const auto& m) { return m.demand == d.uid; });
    if (!motor) {
      d.p *= k;
      d.q *= k;
    }
  }
  for (auto& g : nc.generator_array) {
    g.pgen *= k;
  }
  return nc;
}

/// Resident set size [MB] (/proc/self/statm; 0 where there is no /proc,
/// e.g. Windows: the value is only printed, never checked).
double rss_mb()
{
  std::ifstream f {"/proc/self/statm"};
  long size = 0;
  long resident = 0;
  f >> size >> resident;
  return static_cast<double>(resident) * 4096.0 / 1e6;
}

OracleResult env_solve(StabilityEnv& env,
                       std::span<const Contingency> list,
                       const OracleOptions& o = oracle_options())
{
  auto r = env.solve(list, o);
  REQUIRE_MESSAGE(r.has_value(), gtopt::stab::test::error_of(r));
  return *r;
}

}  // namespace

TEST_CASE(
    "Simulation::reset: a re-run is bit-identical (every case)")  // NOLINT
{
  for (const auto& bc : k_env_cases) {
    CAPTURE(bc.dyn);
    const auto c = load_case(bc.net, bc.dyn);
    auto sim = Simulation::build(c.net, c.dyn);
    REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
    const auto first = env_run(**sim, bc.t_end);
    Trajectory again;
    CHECK_FALSE((*sim)->run(SimulationOptions {}, again).has_value());
    REQUIRE((**sim).reset().has_value());
    const auto second = env_run(**sim, bc.t_end);
    CHECK(same_run(first, second));
    // and a third, after a run with an extra event (undone by reset)
    REQUIRE((**sim).reset().has_value());
    auto extra = env_event("extra_trip", 0.5, "line_trip");
    extra.line = static_cast<gtopt::Int>(c.net.line_array.front().uid);
    (*sim)->set_extra_events({extra});
    (void)env_run(**sim, std::min(bc.t_end, 1.0));
    REQUIRE((**sim).reset().has_value());
    CHECK(same_run(first, env_run(**sim, bc.t_end)));
  }
}

TEST_CASE("Limits hold on every case and solver")  // NOLINT
{
  // the limit invariant (RunReport::limit_violations): no limited
  // quantity beyond its limit at any accepted step, bdf / trap / cheb
  for (const auto& bc : k_env_cases) {
    for (const std::string_view solver : {"bdf", "trap", "cheb"}) {
      CAPTURE(bc.dyn);
      CAPTURE(solver);
      const auto c = load_case(bc.net, bc.dyn);
      auto sim = Simulation::build(c.net, c.dyn);
      REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
      SimulationOptions o;
      o.solver = solver;
      o.t_end = bc.t_end;
      o.output_dt = 0.01;
      Trajectory tr;
      const auto rep = (*sim)->run(o, tr);
      REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
      for (const auto& lv : rep->limit_violations) {
        CAPTURE(lv.device);
        CAPTURE(lv.max_overshoot);
        CHECK(lv.count == 0);
      }
      CHECK(rep->limit_violations.empty());
    }
  }
}

TEST_CASE(
    "Kundur: BDF insensitive to a 5e-15 load-flow start change")  // NOLINT
{
  // acpf's flat start vs a set-point start: the load flows differ by
  // ~5e-15; a limiter crossing stepped over between two BDF steps used
  // to leave G1's STAB1 output 1.2 % beyond its limit in one of the
  // runs and move delta by 1e-2 rad.  Now within the BDF error.
  const auto c = load_case("kundur_k2a/k2a.json", "kundur_k2a/k2a.dyn.json");
  BuildOptions b;
  for (const auto& bus : c.net.bus_array) {
    double v = 1.0;
    for (const auto& g : c.net.generator_array) {
      if (g.bus == bus.uid && g.v_set) {
        v = *g.v_set;
        break;
      }
    }
    b.load_flow.v_start.emplace_back(v, 0.0);
  }
  auto sa = Simulation::build(c.net, c.dyn);
  auto sb = Simulation::build(c.net, c.dyn, b);
  REQUIRE((sa.has_value() && sb.has_value()));
  SimulationOptions o;
  o.solver = "bdf";
  o.t_end = 10.0;
  o.output_dt = 0.005;
  o.dae.rtol = 1e-6;
  o.dae.atol = 1e-8;
  o.dae.h_fixed = 0.005;
  o.dae.h_max = 0.05;
  Trajectory ta;
  Trajectory tb;
  const auto ra = (*sa)->run(o, ta);
  const auto rb = (*sb)->run(o, tb);
  REQUIRE((ra.has_value() && rb.has_value()));
  CHECK(ra->limit_violations.empty());
  CHECK(rb->limit_violations.empty());
  double worst = 0.0;
  for (int g = 1; g <= 4; ++g) {
    const auto x = ta.series(std::format("G{}.delta", g));
    const auto y = tb.series(std::format("G{}.delta", g));
    REQUIRE(x.size() == y.size());
    for (std::size_t k = 0; k < x.size(); ++k) {
      worst = std::max(worst, std::abs(x[k] - y[k]));
    }
  }
  MESSAGE(std::format("max |d delta| {:.3e} rad", worst));
  CHECK(worst < 1e-4);  // the BDF error here is ~6e-6 rad
}

TEST_CASE("StabilityEnv: a generation_reduce needs its fraction")  // NOLINT
{
  auto env = make_env(kundur_quiet());
  auto reduce = env_event("reduce_G1", 1.0, "generation_reduce");
  reduce.generator = 1;
  for (const gtopt::OptReal bad :
       {gtopt::OptReal {}, gtopt::OptReal {0.0}, gtopt::OptReal {1.5}})
  {
    reduce.fraction = bad;
    const std::vector<Contingency> list {{reduce}};
    const auto r = env->solve(list, oracle_options());
    REQUIRE_FALSE(r.has_value());
    CHECK(r.error().code == EnvStatus::input);
    CHECK(r.error().message.contains("reduce_G1"));
    CHECK(r.error().message.contains("fraction"));
  }
  reduce.fraction = 0.1;
  const std::vector<Contingency> list {{reduce}};
  const auto r = env->solve(list, oracle_options());
  CHECK_MESSAGE(r.has_value(), gtopt::stab::test::error_of(r));
}

TEST_CASE("StabilityEnv: margins, determinism, snapshot / restore")  // NOLINT
{
  const auto c = kundur_quiet();
  auto env = make_env(c);
  const auto list = kundur_contingencies();
  const auto a = env_solve(*env, list);
  CHECK(a.angle.unit == "rad");
  CHECK(a.nadir.unit == "Hz");
  CHECK(a.rocof.unit == "Hz/s");
  CHECK(a.voltage.unit == "p.u.");
  CHECK(std::isfinite(a.angle.value));
  CHECK(std::isfinite(a.nadir.value));
  CHECK(a.angle.contingency >= 0);
  // the G1 trip sets the nadir (the largest power loss)
  CHECK(a.nadir.contingency == 1);
  CHECK(a.tripped_mw > 0.0);
  SUBCASE("the same query twice: bit-identical")
  {
    CHECK(same_result(a, env_solve(*env, list)));
  }
  SUBCASE("after another point and a restore: bit-identical")
  {
    const auto snap = env->snapshot();
    const auto d = env->lookup_demand(gtopt::Uid {1});
    REQUIRE(d.has_value());
    const std::array idx {d.value_or(0)};
    const double sb = c.net.options.sbase();  // set_demands: p.u. of sbase
    const std::array p {900.0 / sb};
    const std::array q {100.0 / sb};
    REQUIRE(env->set_demands(idx, p, q).has_value());
    CHECK_FALSE(env->solve(list, oracle_options()).has_value());
    const auto ir = env_init(*env);
    CHECK((ir.rebuilt || ir.rebound));
    const auto b = env_solve(*env, list);
    CHECK_FALSE(same_result(a, b));
    REQUIRE(env->restore(snap).has_value());
    CHECK(same_result(a, env_solve(*env, list)));
    env->release(snap);
    CHECK(env->restore(snap).error().code == EnvStatus::index);
  }
  SUBCASE("each contingency alone gives the same margin")
  {
    for (std::size_t k = 0; k < list.size(); ++k) {
      const auto one = env_solve(*env, std::span {list}.subspan(k, 1));
      CHECK(one.angle.value >= a.angle.value);
      CHECK(one.nadir.value >= a.nadir.value);
      if (std::cmp_equal(a.nadir.contingency, k)) {
        CHECK(one.nadir.value == a.nadir.value);
        CHECK(one.nadir.t == a.nadir.t);
      }
    }
  }
  SUBCASE("early stop: the same verdict and margins")
  {
    const auto full =
        env_solve(*env, list, oracle_options(/*early_stop=*/false));
    CHECK(full.stats.stopped_early == 0);
    CHECK(full.stable == a.stable);
    CHECK(full.angle.value == doctest::Approx(a.angle.value).epsilon(1e-9));
    CHECK(full.nadir.value == doctest::Approx(a.nadir.value).epsilon(1e-9));
    CHECK(full.rocof.value == doctest::Approx(a.rocof.value).epsilon(1e-9));
    CHECK(full.voltage.value == doctest::Approx(a.voltage.value).epsilon(1e-6));
    MESSAGE(std::format("early stop: {} of {} runs, steps {} vs {}",
                        a.stats.stopped_early,
                        list.size(),
                        a.stats.steps,
                        full.stats.steps));
  }
}

namespace
{

/// The vectors behind an OperatingPoint, read from a case.
struct PointData
{
  std::vector<double> gen_p {};
  std::vector<double> gen_q {};
  std::vector<std::uint8_t> gen_on {};
  std::vector<double> demand_p {};
  std::vector<double> demand_q {};
  std::vector<std::uint8_t> demand_on {};
  std::vector<std::uint8_t> branch_on {};

  [[nodiscard]] OperatingPoint view() const
  {
    return {
        .gen_p = gen_p,
        .gen_q = gen_q,
        .gen_in_service = gen_on,
        .demand_p = demand_p,
        .demand_q = demand_q,
        .demand_in_service = demand_on,
        .branch_in_service = branch_on,
    };
  }
};

/// Kundur at 0.7 of its load, G1 and G2 at 450 MW, G4 at 750 MW: a point
/// that also solves with G2 at 0 MW, in or out of service.
PointData kundur_light(const gtopt::stab::test::LoadedCase& c,
                       double load = 0.7)
{
  const double sb = c.net.options.sbase();
  PointData d;
  d.gen_p = {450.0 / sb, 450.0 / sb, 0.0, 750.0 / sb};
  d.gen_q.assign(c.net.generator_array.size(), 0.0);
  d.gen_on.assign(c.net.generator_array.size(), 1);
  for (const auto& l : c.net.demand_array) {
    d.demand_p.push_back(load * l.p / sb);
    d.demand_q.push_back(load * l.q / sb);
    d.demand_on.push_back(1);
  }
  d.branch_on.assign(c.net.line_array.size(), 1);
  REQUIRE(d.gen_p.size() == c.net.generator_array.size());
  return d;
}

OracleResult solve_at(StabilityEnv& env,
                      const PointData& d,
                      std::span<const Contingency> list,
                      const OracleOptions& o = oracle_options())
{
  REQUIRE(env.set_operating_point(d.view()).has_value());
  (void)env_init(env);
  return env_solve(env, list, o);
}

}  // namespace

TEST_CASE("StabilityEnv: a whole point leaves nothing of the last")  // NOLINT
{
  const auto c = kundur_quiet();
  const std::vector<Contingency> list {
      kundur_contingencies()[1]};  // the G1 trip
  const auto base = kundur_light(c);
  auto zero = base;  // G2's variable dropped: an explicit 0 MW ...
  zero.gen_p[1] = 0.0;
  auto out = zero;  // ... and, another thing, out of service
  out.gen_on[1] = 0;
  auto other = kundur_light(c, 0.65);
  other.branch_on[2] = 0;

  SUBCASE("every order of the points = a fresh env per point")
  {
    const std::array<const PointData*, 4> points {&base, &zero, &out, &other};
    std::vector<OracleResult> fresh;
    fresh.reserve(points.size());
    for (const auto* p : points) {
      fresh.push_back(solve_at(*make_env(c), *p, list));
    }
    auto env = make_env(c);
    for (const std::size_t k : {0U, 2U, 0U, 1U, 3U, 1U, 2U, 3U, 0U}) {
      CAPTURE(k);
      CHECK(same_result(solve_at(*env, *points.at(k), list), fresh.at(k)));
    }
    // 0 MW in service keeps G2's inertia and voltage control: not the
    // answer of the unit out of service
    CHECK_FALSE(same_margin(fresh[1].angle, fresh[2].angle));
    CHECK(fresh[1].stable != fresh[2].stable);
  }
  SUBCASE("a missing or non-finite value is an error, nothing changes")
  {
    auto env = make_env(c);
    const auto before = solve_at(*env, base, list);
    const auto refused = [&](const PointData& d)
    {
      const auto r = env->set_operating_point(d.view());
      REQUIRE_FALSE(r.has_value());
      CHECK(r.error().code == EnvStatus::input);
    };
    auto bad = base;
    bad.gen_p.pop_back();
    refused(bad);
    bad = base;
    bad.gen_on.clear();  // never "unchanged"
    refused(bad);
    bad = base;
    bad.branch_on.clear();
    refused(bad);
    bad = base;
    bad.demand_p[0] = std::numeric_limits<double>::quiet_NaN();
    refused(bad);
    CHECK(env->initialized());
    CHECK(same_result(before, env_solve(*env, list)));
  }
  SUBCASE("the partial setters keep what is not listed")
  {
    auto env = make_env(c);
    const auto was_out = solve_at(*env, out, list);
    // G2 listed again, its service state not: still out of service
    const std::array idx {1};
    const std::array p {base.gen_p[1]};
    const std::array q {0.0};
    REQUIRE(env->set_generators(idx, p, q).has_value());
    (void)env_init(*env);
    CHECK(same_margin(env_solve(*env, list).angle, was_out.angle));
    const std::array<std::uint8_t, 1> on {1};
    REQUIRE(env->set_generators(idx, p, q, on).has_value());
    (void)env_init(*env);
    CHECK(same_margin(env_solve(*env, list).angle,
                      solve_at(*env, base, list).angle));
  }
}

TEST_CASE("StabilityEnv: per-contingency results and their order")  // NOLINT
{
  const auto c = kundur_quiet();
  auto env = make_env(c);
  const auto list = kundur_contingencies();
  const auto a = env_solve(*env, list);
  REQUIRE(a.contingencies.size() == list.size());
  CHECK(a.complete);
  for (std::size_t k = 0; k < list.size(); ++k) {
    CAPTURE(k);
    const auto& one = a.contingencies[k];
    const auto alone = env_solve(*env, std::span {list}.subspan(k, 1));
    CHECK(one.run);
    CHECK(std::cmp_equal(one.contingency, k));
    CHECK(one.verdict == alone.verdict);
    CHECK(one.cause == alone.cause);
    CHECK(one.angle.value == alone.angle.value);
    CHECK(one.nadir.value == alone.nadir.value);
    CHECK(one.rocof.value == alone.rocof.value);
    CHECK(one.voltage.value == alone.voltage.value);
    CHECK((one.severity < 0.0) == (one.verdict == Verdict::fail));
  }
  auto o = oracle_options();
  o.order = critical_first(a.contingencies);
  CHECK(std::ranges::is_permutation(o.order, std::array {0, 1, 2}));
  CHECK(same_result(a, env_solve(*env, list, o)));
  o.order = {2, 0, 1};
  CHECK(same_result(a, env_solve(*env, list, o)));
  for (const auto& bad :
       {std::vector {0, 1}, std::vector {0, 1, 1}, std::vector {1, 2, 3}})
  {
    o.order = bad;
    const auto r = env->solve(list, o);
    REQUIRE_FALSE(r.has_value());
    CHECK(r.error().code == EnvStatus::input);
  }
}

TEST_CASE("critical_first: by severity, the unknown ones last")  // NOLINT
{
  std::vector<ContingencyResult> r(5);
  const std::array severity {0.5, -0.1, 0.0, 0.5, -0.3};
  for (std::size_t k = 0; k < r.size(); ++k) {
    r[k].contingency = static_cast<int>(k);
    r[k].run = k != 2;
    r[k].severity = severity.at(k);
  }
  CHECK(critical_first(r) == std::vector {4, 1, 0, 3, 2});
  CHECK(critical_first({}).empty());
}

TEST_CASE("StabilityEnv: verdict_only gives the full verdict")  // NOLINT
{
  const auto c = kundur_quiet();
  auto env = make_env(c);
  const auto list = kundur_contingencies();
  int insecure = 0;
  int cut = 0;
  // 0.72 with G2 at 0 puts the slack unit G3 at 0.915 of its rating; at
  // 0.75 it would need 1.017, above the VMAX = 1 of its governor
  for (const double load : {0.70, 0.65, 0.72}) {
    for (const double g2 : {450.0, 0.0}) {
      auto d = kundur_light(c, load);
      d.gen_p[1] = g2 / c.net.options.sbase();
      // tighter thresholds, so that both verdicts appear
      for (const double angle : {std::numbers::pi, 0.7}) {
        CAPTURE(load);
        CAPTURE(g2);
        CAPTURE(angle);
        auto o = oracle_options(/*early_stop=*/false);
        o.criteria.angle_spread_rad = angle;
        const auto full = solve_at(*env, d, list, o);
        CHECK(full.complete);
        for (const auto& order : {std::vector<int> {},
                                  std::vector {2, 1, 0},
                                  critical_first(full.contingencies)})
        {
          for (const bool early : {false, true}) {
            auto v = o;
            v.verdict_only = true;
            v.stop.on = early;
            v.order = order;
            const auto fast = env_solve(*env, list, v);
            CHECK(fast.stable == full.stable);
            CHECK(fast.verdict == full.verdict);
            CHECK(fast.stats.steps <= full.stats.steps);
            // the margins of a cut answer are upper bounds
            CHECK(fast.angle.value >= full.angle.value);
            CHECK(fast.nadir.value >= full.nadir.value);
            cut += fast.complete ? 0 : 1;
          }
        }
        insecure += full.stable ? 0 : 1;
      }
    }
  }
  CHECK(insecure > 0);
  CHECK(cut > 0);
  auto bad = oracle_options();
  bad.verdict_only = true;
  bad.cct.on = true;
  const auto r = env->solve(list, bad);
  REQUIRE_FALSE(r.has_value());
  CHECK(r.error().code == EnvStatus::input);
}

TEST_CASE("StabilityEnv: a work limit is no verdict")  // NOLINT
{
  // a bound no run can meet: every contingency is not evaluated, the
  // solve still answers, and the env serves the next query as before
  const auto c = kundur_quiet();
  auto env = make_env(c);
  env_init(*env);
  const auto list = kundur_contingencies();
  const auto before = env_solve(*env, list);
  auto o = oracle_options(/*early_stop=*/false);
  o.work.window = 100.0;  // one window for the whole run
  o.work.max_steps = 1;
  o.dae.h_max = 1000.0;  // no steps granted for a capped step
  const auto r = env_solve(*env, list, o);
  CHECK_FALSE(r.stable);
  CHECK(r.verdict != Verdict::pass);
  CHECK_FALSE(r.complete);
  CHECK(r.stats.work_limits == static_cast<int>(list.size()));
  REQUIRE(r.not_evaluated.has_value());
  CHECK((r.not_evaluated
         && r.not_evaluated->reason.contains("not evaluated: work limit")));
  REQUIRE(r.contingencies.size() == list.size());
  for (const auto& one : r.contingencies) {
    CHECK(one.run);
    CHECK(one.verdict != Verdict::pass);
  }
  CHECK(same_result(before, env_solve(*env, list)));
}

TEST_CASE("StabilityEnv: the shared pre-event segment")  // NOLINT
{
  // contingencies of one point start alike: a list equals the same
  // contingencies one by one on fresh envs
  const auto c = kundur_quiet();
  auto env = make_env(c);
  env_init(*env);
  const auto list = kundur_contingencies();
  const auto all = env_solve(*env, list);
  REQUIRE(all.contingencies.size() == list.size());
  for (std::size_t k = 0; k < list.size(); ++k) {
    auto fresh = make_env(c);
    env_init(*fresh);
    const auto one = env_solve(*fresh, std::span {&list[k], 1});
    const auto& got = all.contingencies[k];
    CHECK(got.angle.value == one.angle.value);
    CHECK(got.nadir.value == one.nadir.value);
    CHECK(got.rocof.value == one.rocof.value);
    CHECK(got.voltage.value == one.voltage.value);
    CHECK(got.verdict == one.verdict);
  }
}

TEST_CASE("StabilityEnv: a growing swing past its first peak")  // NOLINT
{
  // One machine on an infinite bus with negative damping; the strong line
  // trips at 1 s.  The reference is its swing equation (`swing: power`)
  //   delta' = ws w,  2 H w' = Pm - (E V / X) sin(delta) - D w
  // by RK4.  The spread falls after the first peak (~1 s after the
  // trip), then grows: with D = -40 synchronism is lost at 11.9 s, with
  // D = -25 the last swing sets the angle margin.  A stop on "falling"
  // would call the first secure and overstate the margin of the second.
  // The swings stay inside the 0.2 Hz band of the settled stop for the
  // first seconds, so only their growth keeps the run going.
  constexpr double p = 0.3;
  constexpr double h = 30.0;
  constexpr double x_strong = 0.1;
  constexpr double x_weak = 0.3;
  constexpr double v1 = 1.05;
  constexpr double v2 = 1.04;
  constexpr double t_trip = 1.0;
  constexpr double t_end = 14.0;
  auto base = load_case("psd_omib/omib.json", "psd_omib/omib.dyn.json");
  base.dyn.event_array.clear();
  base.net.line_array.at(0).x = x_strong;
  base.net.line_array.at(1).x = x_weak;
  base.net.generator_array.at(0).pgen = -100.0 * p;
  base.net.generator_array.at(1).pgen = 100.0 * p;
  REQUIRE(base.net.generator_array.at(0).v_set.value_or(0.0) == v1);
  REQUIRE(base.net.generator_array.at(1).v_set.value_or(0.0) == v2);
  base.dyn.gencls_array.at(0).infinite_inertia = true;
  auto& machine = base.dyn.gencls_array.at(1);
  REQUIRE(machine.swing.value_or("") == "power");
  machine.h = h;
  const double xd = machine.xdp;

  struct Swing
  {
    double first_peak {0.0};
    double t_first_peak {0.0};
    double half_second_later {0.0};
    double peak {0.0};
    double t_peak {0.0};
    double t_lost {0.0};  ///< 0: kept
  };
  const auto reference = [&](double d) -> Swing
  {
    const double x_pre = 1.0 / ((1.0 / x_strong) + (1.0 / x_weak));
    const double theta = std::asin(p * x_pre / (v1 * v2));
    const std::complex<double> v = std::polar(v2, theta);
    const auto i = (v - v1) / std::complex<double> {0.0, x_pre};
    const auto e = v + (std::complex<double> {0.0, xd} * i);
    const double pmax = std::abs(e) * v1 / (x_weak + xd);
    const double ws = 2.0 * std::numbers::pi * 60.0;
    const auto f = [&](std::array<double, 2> y) -> std::array<double, 2>
    {
      return {ws * y[1],
              (p - (pmax * std::sin(y[0])) - (d * y[1])) / (2.0 * h)};
    };
    const auto add = [](std::array<double, 2> y,
                        double s,
                        std::array<double, 2> k) -> std::array<double, 2>
    { return {y[0] + (s * k[0]), y[1] + (s * k[1])}; };
    constexpr double dt = 1e-3;
    std::array<double, 2> y {std::arg(e), 0.0};
    Swing out;
    for (int n = 1; n <= std::lround((t_end - t_trip) / dt); ++n) {
      const auto k1 = f(y);
      const auto k2 = f(add(y, 0.5 * dt, k1));
      const auto k3 = f(add(y, 0.5 * dt, k2));
      const auto k4 = f(add(y, dt, k3));
      const auto was = y;
      y = add(add(add(add(y, dt / 6.0, k1), dt / 3.0, k2), dt / 3.0, k3),
              dt / 6.0,
              k4);
      const double t = t_trip + (n * dt);
      if (out.t_first_peak == 0.0 && y[0] < was[0]) {
        out.first_peak = was[0];
        out.t_first_peak = t - dt;
      }
      if (out.t_first_peak > 0.0 && t <= out.t_first_peak + 0.5) {
        out.half_second_later = std::abs(y[0]);
      }
      if (std::abs(y[0]) > out.peak) {
        out.peak = std::abs(y[0]);
        out.t_peak = t;
      }
      if (out.peak > std::numbers::pi) {
        out.t_lost = t;
        break;
      }
    }
    return out;
  };
  const auto solve = [&](double d, const OracleOptions& o)
  {
    auto c = base;
    c.dyn.gencls_array.at(1).d = d;
    auto env = make_env(c);
    auto trip = env_event("trip", t_trip, "line_trip");
    trip.line = 1;
    return env_solve(*env, std::vector<Contingency> {{trip}}, o);
  };
  auto o = oracle_options();
  o.t_end = t_end;
  o.dae.rtol = 1e-7;
  o.dae.atol = 1e-9;
  auto approx = o;
  approx.stop.settled = true;

  const auto lost = reference(-40.0);
  REQUIRE(lost.t_lost > 11.0);
  REQUIRE(lost.t_first_peak < t_trip + 1.0);
  REQUIRE(lost.half_second_later < 0.8 * lost.first_peak);
  const auto late = solve(-40.0, o);
  CHECK_FALSE(late.stable);
  CHECK(late.cause == InsecureCause::loss_of_synchronism);
  CHECK(late.stats.stopped_settled == 0);
  CHECK(late.stats.t_final == doctest::Approx(lost.t_lost).epsilon(0.005));
  // the approximate stop does not cut it short either, not even when only
  // the verdict counts
  CHECK_FALSE(solve(-40.0, approx).stable);
  approx.verdict_only = true;
  const auto verdict = solve(-40.0, approx);
  CHECK_FALSE(verdict.stable);
  CHECK(verdict.stats.stopped_settled == 0);
  approx.verdict_only = false;

  const auto kept = reference(-25.0);
  REQUIRE(kept.t_lost == 0.0);
  REQUIRE(kept.t_peak > 13.0);
  REQUIRE(kept.peak > 1.5 * kept.first_peak);
  auto full = o;
  full.stop.on = false;
  const auto a = solve(-25.0, o);
  const auto b = solve(-25.0, full);
  CHECK(a.stats.stopped_early == 0);
  CHECK(same_result(a, b));
  CHECK(a.angle.value
        == doctest::Approx(std::numbers::pi - kept.peak).epsilon(1e-3));
  CHECK(a.angle.t == doctest::Approx(kept.t_peak).epsilon(0.005));
  CHECK(solve(-25.0, approx).angle.value == a.angle.value);
}

TEST_CASE("StabilityEnv: a trajectory on the built simulation")  // NOLINT
{
  const auto c = kundur_quiet();
  auto env = make_env(c);
  const auto list = kundur_contingencies();
  const auto before = env_solve(*env, list);
  SimulationOptions so;
  so.t_end = 2.0;
  so.output_dt = 0.05;
  const auto a = env->trajectory(list[1], so);
  REQUIRE_MESSAGE(a.has_value(), gtopt::stab::test::error_of(a));
  CHECK(a->t.front() == 0.0);
  CHECK(a->t.back() == doctest::Approx(2.0));
  const auto b = env->trajectory(list[1], so);
  REQUIRE_MESSAGE(b.has_value(), gtopt::stab::test::error_of(b));
  CHECK(a->t == b->t);
  CHECK(a->z == b->z);
  // the env is as before: initialised, the same margins
  CHECK(env->initialized());
  CHECK(same_result(before, env_solve(*env, list)));
}

TEST_CASE("StabilityEnv: N points on one env = N fresh envs")  // NOLINT
{
  const auto c = kundur_quiet();
  auto env = make_env(c);
  const auto list = kundur_contingencies();
  const auto d1 = env->lookup_demand(gtopt::Uid {1}).value_or(-1);
  const auto d2 = env->lookup_demand(gtopt::Uid {2}).value_or(-1);
  REQUIRE(d1 >= 0);
  REQUIRE(d2 >= 0);
  const std::array idx {d1, d2};
  const double sb = c.net.options.sbase();  // set_demands: p.u. of sbase
  for (const double k : {1.0, 0.97, 1.02, 0.95}) {
    CAPTURE(k);
    const std::array p {967.0 * k / sb, 1767.0 * k / sb};
    const std::array q {100.0 / sb, 100.0 / sb};
    REQUIRE(env->set_demands(idx, p, q).has_value());
    (void)env_init(*env);
    const auto reused = env_solve(*env, list);
    auto fresh_case = c;
    fresh_case.net.demand_array[static_cast<std::size_t>(d1)].p =
        p[0] * c.net.options.sbase();
    fresh_case.net.demand_array[static_cast<std::size_t>(d1)].q =
        q[0] * c.net.options.sbase();
    fresh_case.net.demand_array[static_cast<std::size_t>(d2)].p =
        p[1] * c.net.options.sbase();
    fresh_case.net.demand_array[static_cast<std::size_t>(d2)].q =
        q[0] * c.net.options.sbase();
    // a fresh env given the same reference start
    auto fresh = StabilityEnv::build(
        fresh_case.net,
        fresh_case.dyn,
        EnvOptions {
            .load_flow_reference = env->load_flow_reference(),
        });
    REQUIRE(fresh.has_value());
    CHECK(same_result(reused, env_solve(**fresh, list)));
  }
}

TEST_CASE("StabilityEnv: reference start, order-independent")  // NOLINT
{
  // every point starts from the base point's voltages: shuffled, the
  // points give the same results bit for bit, = a fresh build (no
  // rebind) given that reference
  const auto c = kundur_quiet();
  const auto list = kundur_contingencies();
  const std::array ks {0.97, 1.02, 0.95, 1.01, 0.99};
  const double sb = c.net.options.sbase();  // set_demands: p.u. of sbase
  const auto run = [&](StabilityEnv& env, double k)
  {
    const auto d1 = env.lookup_demand(gtopt::Uid {1}).value_or(-1);
    const auto d2 = env.lookup_demand(gtopt::Uid {2}).value_or(-1);
    REQUIRE((d1 >= 0 && d2 >= 0));
    const std::array idx {d1, d2};
    const std::array p {967.0 * k / sb, 1767.0 * k / sb};
    const std::array q {100.0 / sb, 100.0 / sb};
    REQUIRE(env.set_demands(idx, p, q).has_value());
    (void)env_init(env);
    return env_solve(env, list);
  };
  auto a = make_env(c);
  const auto ref = a->load_flow_reference();
  REQUIRE(ref.v.size() == c.net.bus_array.size());
  CHECK(ref.tolerance > 0.0);
  std::vector<OracleResult> in_order;
  in_order.reserve(ks.size());
  for (const double k : ks) {
    in_order.push_back(run(*a, k));
  }
  auto b = make_env(c);
  for (const std::size_t i : {3U, 0U, 4U, 2U, 1U}) {
    CAPTURE(ks[i]);
    CHECK(same_result(run(*b, ks[i]), in_order[i]));
  }
  for (std::size_t i = 0; i < ks.size(); ++i) {
    CAPTURE(ks[i]);
    auto fresh = StabilityEnv::build(c.net,
                                     c.dyn,
                                     EnvOptions {
                                         .rebind = false,
                                         .load_flow_reference = ref,
                                     });
    REQUIRE(fresh.has_value());
    CHECK(same_result(run(**fresh, ks[i]), in_order[i]));
  }
  // `cold`: every point from the build's own start (= a fresh env at
  // the point); `previous` stays reachable
  for (const auto mode : {LoadFlowStart::cold, LoadFlowStart::previous}) {
    auto e =
        StabilityEnv::build(c.net, c.dyn, EnvOptions {.load_flow_start = mode});
    REQUIRE(e.has_value());
    CHECK((**e).load_flow_reference().v.empty());
    const auto r = run(**e, 0.97);
    CHECK(r.stats.steps > 0);
  }
}

TEST_CASE("StabilityEnv pool: parallel leases give the same answer")  // NOLINT
{
  const auto c = kundur_quiet();
  const auto list = kundur_contingencies();
  auto ref_env = make_env(c);
  const auto ref = env_solve(*ref_env, list);
  auto pool = make_env_pool(c.net, c.dyn, {}, {.keep_warm = 2});
  std::array<OracleResult, 2> got {};
  {
    std::vector<std::jthread> workers;
    workers.reserve(got.size());
    // NOLINTNEXTLINE(modernize-loop-convert): k is captured by value
    for (std::size_t k = 0; k < got.size(); ++k) {
      workers.emplace_back(
          [&, k]
          {
            auto lease = pool.acquire();
            auto r = lease->solve(list, oracle_options());
            if (r) {
              got[k] = *r;
            }
          });
    }
  }
  for (const auto& g : got) {
    CHECK(same_result(ref, g));
  }
  auto s = pool.stats();
  CHECK(s.created >= 1);
  CHECK(s.in_use == 0);
  // a lease left at another point: initialize() brings any point back
  {
    auto lease = pool.acquire();
    CHECK(pool.stats().reused == 1 + s.reused);
    const std::array idx {lease->lookup_demand(gtopt::Uid {1}).value_or(0)};
    const double sb = c.net.options.sbase();
    const std::array p {900.0 / sb};
    const std::array q {100.0 / sb};
    REQUIRE(lease->set_demands(idx, p, q).has_value());
    (void)env_init(*lease);
  }
  {
    auto lease = pool.acquire();
    const auto d = lease->lookup_demand(gtopt::Uid {1}).value_or(0);
    const std::array idx {d};
    const std::array p {c.net.demand_array[static_cast<std::size_t>(d)].p
                        / c.net.options.sbase()};
    const std::array q {c.net.demand_array[static_cast<std::size_t>(d)].q
                        / c.net.options.sbase()};
    REQUIRE(lease->set_demands(idx, p, q).has_value());
    (void)env_init(*lease);
    const auto again = lease->solve(list, oracle_options());
    REQUIRE(again.has_value());
    // p / sbase * sbase may round: the margins agree to round-off
    CHECK(again->nadir.value == doctest::Approx(ref.nadir.value));
  }
  auto bad = c;
  bad.dyn.event_array.push_back(env_event("bad", 1.0, "generator_trip"));
  bad.net.bus_array.clear();
  auto bad_pool = make_env_pool(bad.net, bad.dyn);
  CHECK_THROWS_AS((void)bad_pool.acquire(), EnvBuildError);
}

TEST_CASE("StabilityEnv: error codes")  // NOLINT
{
  const auto c = kundur_quiet();
  auto env = make_env(c);
  CHECK_FALSE(env->lookup_bus(gtopt::Uid {999}).has_value());
  CHECK(env->lookup_bus(gtopt::Uid {8}).has_value());
  CHECK(env->lookup_branch(gtopt::Uid {5}).value_or(-1) == 4);
  const std::array bad {99};
  const std::array one {1.0};
  CHECK(env->set_generators(bad, one, one).error().code == EnvStatus::index);
  const std::array good {0};
  const std::array two {1.0, 2.0};
  CHECK(env->set_generators(good, two, one).error().code == EnvStatus::input);
  const std::array<std::uint8_t, 1> off {0};
  CHECK(env->set_branch_status(bad, off).error().code == EnvStatus::index);
  CHECK(env->restore(SnapshotHandle {.slot = 3}).error().code
        == EnvStatus::index);
  // a setter invalidates the point until initialize()
  REQUIRE(env->set_branch_status(good, off).has_value());
  CHECK_FALSE(env->initialized());
  CHECK(env->solve({}, oracle_options()).error().code == EnvStatus::state);
  CHECK(env_status_name(EnvStatus::load_flow) == "load_flow");
}

TEST_CASE("StabilityEnv: the reuse win"
          * doctest::test_suite("perf"))  // NOLINT
{
  // K contingencies on one point: one env (build once, reset per run)
  // vs K fresh envs (load flow + DAE build + init per run).  Prints the
  // times [s] and the heap bytes a build holds [MB] (glibc mallinfo2;
  // 0 elsewhere); meaningful on an optimized build only.
  for (const auto& [net, dyn] :
       {std::pair {"kundur_k2a/k2a.json", "kundur_edac/k2a_edac.dyn.json"},
        std::pair {"pf2gtopt_ieee39/IEEE_39.net.json",
                   "ieee39_ufls/ieee39_ufls.dyn.json"}})
  {
    auto c = load_case(net, dyn);
    c.dyn.event_array.clear();
    std::vector<Contingency> list;
    auto gens = c.net.generator_array;
    std::ranges::sort(
        gens, std::greater {}, [](const auto& g) { return g.pgen; });
    for (std::size_t k = 0; k < std::min<std::size_t>(4, gens.size()); ++k) {
      auto e = env_event("trip", 1.0, "generator_trip");
      e.generator = static_cast<gtopt::Int>(gens[k].uid);
      list.push_back({e});
    }
    auto o = oracle_options();
    o.t_end = 5.0;
    using clock = std::chrono::steady_clock;
    const auto heap = [] { return test::heap_in_use_bytes(); };
    const auto h0 = heap();
    const auto t0 = clock::now();
    auto env = make_env(c);
    const auto t1 = clock::now();
    const auto held = heap() - h0;
    const auto reused = env_solve(*env, list, o);
    const auto t2 = clock::now();
    OracleResult fresh_min;
    double t_fresh_build = 0.0;
    const auto t3 = clock::now();
    for (const auto& one : list) {
      const auto b0 = clock::now();
      auto f = make_env(c);
      t_fresh_build += std::chrono::duration<double>(clock::now() - b0).count();
      const auto r = env_solve(*f, std::span {&one, 1}, o);
      fresh_min.nadir.value = std::min(fresh_min.nadir.value, r.nadir.value);
      fresh_min.angle.value = std::min(fresh_min.angle.value, r.angle.value);
    }
    const auto t4 = clock::now();
    CHECK(reused.nadir.value == fresh_min.nadir.value);
    CHECK(reused.angle.value == fresh_min.angle.value);
    const auto sec = [](auto d)
    { return std::chrono::duration<double>(d).count(); };
    std::println(stderr,
                 "ENV_PERF {}: {} contingencies; one env: build {:.4f} s + "
                 "solve {:.4f} s = {:.4f} s; fresh: {:.4f} s ({:.4f} s in "
                 "builds); build holds {:.2f} MB; early stops {}",
                 dyn,
                 list.size(),
                 sec(t1 - t0),
                 sec(t2 - t1),
                 sec(t2 - t0),
                 sec(t4 - t3),
                 t_fresh_build,
                 static_cast<double>(held) / 1e6,
                 reused.stats.stopped_early);
  }
}

TEST_CASE(
    "Simulation::rebind: a new point = a fresh build (every case)")  // NOLINT
{
  for (const auto& bc : k_env_cases) {
    CAPTURE(bc.dyn);
    const auto c = load_case(bc.net, bc.dyn);
    auto sim = Simulation::build(c.net, c.dyn);
    REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
    const auto first = env_run(**sim, bc.t_end);
    for (const double k : {0.98, 0.99, 1.01}) {
      CAPTURE(k);
      const auto nc = scaled_point(c, k);
      const auto rb = (*sim)->rebind(nc);
      auto fresh = Simulation::build(nc, c.dyn);
      if (!rb.has_value()) {
        // a point the models reject (a governor past its valve limit, a
        // unit at zero output a round-off below 0): the build says the same
        CHECK_FALSE(fresh.has_value());
        CHECK(gtopt::stab::test::error_of(rb)
              == gtopt::stab::test::error_of(fresh));
        continue;
      }
      // check_test_patterns: ok (sim is REQUIREd above)
      REQUIRE_MESSAGE(rb.value_or(false), (*sim)->rebind_refusal());
      REQUIRE_MESSAGE(fresh.has_value(), gtopt::stab::test::error_of(fresh));
      CHECK((*sim)->load_flow().v == (*fresh)->load_flow().v);
      CHECK(same_run(env_run(**fresh, bc.t_end), env_run(**sim, bc.t_end)));
    }
    // back to the built point: the first run again, and the symbolic LU
    // analyses were reused (no new pattern)
    const auto back = (*sim)->rebind(c.net);
    REQUIRE((back.has_value() && back.value_or(false)));
    CHECK(same_run(first, env_run(**sim, bc.t_end)));
    CHECK((*sim)->symbolic_cache().hits() > 0);
  }
}

TEST_CASE("Simulation::rebind: branch status, refusals")  // NOLINT
{
  const auto c = kundur_quiet();
  auto sim = Simulation::build(c.net, c.dyn);
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  const auto first = env_run(**sim, 3.0);
  SUBCASE("a branch opened: = a fresh build, and back")
  {
    auto nc = c.net;
    nc.line_array[4].active = false;  // L8-9-1
    const auto rb = (*sim)->rebind(nc);
    REQUIRE((rb.has_value() && rb.value_or(false)));
    auto fresh = Simulation::build(nc, c.dyn);
    REQUIRE_MESSAGE(fresh.has_value(), gtopt::stab::test::error_of(fresh));
    const auto opened = env_run(**sim, 3.0);
    CHECK(same_run(env_run(**fresh, 3.0), opened));
    CHECK_FALSE(same_run(first, opened));
    REQUIRE(((*sim)->rebind(c.net).value_or(false)));
    CHECK(same_run(first, env_run(**sim, 3.0)));
  }
  const auto refused =
      [&](const gtopt::stab::NetworkCase& nc, std::string_view why)
  {
    const auto rb = (*sim)->rebind(nc);
    REQUIRE(rb.has_value());
    CHECK_FALSE(rb.value_or(true));
    // check_test_patterns: ok (sim is REQUIREd above)
    CHECK_MESSAGE((*sim)->rebind_refusal().contains(why),
                  (*sim)->rebind_refusal());
    // nothing changed: the built point still runs as before
    REQUIRE((**sim).reset().has_value());
    CHECK(same_run(first, env_run(**sim, 3.0)));
  };
  SUBCASE("other line parameters")
  {
    auto nc = c.net;
    nc.line_array[0].x *= 2.0;
    refused(nc, "other parameters");
  }
  SUBCASE("another element")
  {
    auto nc = c.net;
    nc.demand_array.push_back(nc.demand_array.front());
    nc.demand_array.back().uid = gtopt::Uid {999};
    refused(nc, "element counts");
  }
}

TEST_CASE("StabilityEnv: rebind = rebuild (bit-identical)")  // NOLINT
{
  const auto c = kundur_quiet();
  const auto list = kundur_contingencies();
  auto a = make_env(c);  // rebinds
  auto b_env = StabilityEnv::build(c.net, c.dyn, EnvOptions {.rebind = false});
  REQUIRE(b_env.has_value());
  auto& b = **b_env;
  const auto d1 = a->lookup_demand(gtopt::Uid {1}).value_or(-1);
  REQUIRE(d1 >= 0);
  const std::array idx {d1};
  const double sb = c.net.options.sbase();  // set_demands: p.u. of sbase
  for (const double k : {0.97, 1.02}) {
    CAPTURE(k);
    const std::array p {967.0 * k / sb};
    const std::array q {100.0 / sb};
    REQUIRE(a->set_demands(idx, p, q).has_value());
    REQUIRE(b.set_demands(idx, p, q).has_value());
    const auto ia = env_init(*a);
    const auto ib = env_init(b);
    CHECK(ia.rebound);
    CHECK_FALSE(ia.rebuilt);
    CHECK(ib.rebuilt);
    CHECK_FALSE(ib.rebound);
    CHECK(same_result(env_solve(*a, list), env_solve(b, list)));
  }
  // a demand out of service: zero is a value, still a rebind.  Area
  // 1 then runs G1, G2 at 200 MW (the base export; with 1400 MW the tie
  // transfer has no load-flow solution)
  const std::array<std::uint8_t, 1> off {0};
  const std::array p {967.0 / sb};
  const std::array q {100.0 / sb};
  const std::array gidx {a->lookup_generator(gtopt::Uid {1}).value_or(-1),
                         a->lookup_generator(gtopt::Uid {2}).value_or(-1)};
  const std::array gp {200.0 / sb, 200.0 / sb};
  const std::array gq {0.0, 0.0};
  for (auto* e : {a.get(), &b}) {
    REQUIRE(e->set_generators(gidx, gp, gq).has_value());
    REQUIRE(e->set_demands(idx, p, q, off).has_value());
  }
  const auto ia = env_init(*a);
  CHECK(ia.rebound);
  CHECK_FALSE(ia.rebuilt);
  CHECK(ia.rebind_refusal.empty());
  (void)env_init(b);
  CHECK(same_result(env_solve(*a, list), env_solve(b, list)));
}

TEST_CASE("Simulation::rebind: warm-started load flow")  // NOLINT
{
  // the previous point's voltages as the start: the same point to the
  // load-flow tolerance, in fewer Newton iterations
  const auto c = load_case("pf2gtopt_ieee39/IEEE_39.net.json",
                           "pf2gtopt_ieee39/IEEE_39.dyn.json");
  auto cold = Simulation::build(c.net, c.dyn);
  auto warm = Simulation::build(c.net, c.dyn);
  REQUIRE((cold.has_value() && warm.has_value()));
  for (const double k : {0.99, 0.98}) {
    CAPTURE(k);
    const auto nc = scaled_point(c, k);
    REQUIRE(((**cold).rebind(nc).value_or(false)));
    const auto prev = (**warm).load_flow().v;
    REQUIRE(((**warm).rebind(nc, prev).value_or(false)));
    const auto& a = (**cold).load_flow();
    const auto& b = (**warm).load_flow();
    REQUIRE(a.v.size() == b.v.size());
    double dv = 0.0;
    for (std::size_t i = 0; i < a.v.size(); ++i) {
      dv = std::max(dv, std::abs(a.v[i] - b.v[i]));
    }
    CHECK(dv < 1e-9);
    CHECK(b.total_iterations < a.total_iterations);
    CHECK(b.mismatch <= 1e-10);
  }
}

TEST_CASE("Simulation::rebind: the allocations of a point")  // NOLINT
{
  // per point after a warm-up: the rebind (load flow included) vs the
  // load flow alone vs a fresh build; the DAE side (rebind - load flow)
  // is the part this library owns
  const auto c = kundur_quiet();
  auto sim = Simulation::build(c.net, c.dyn);
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  const std::array ks {0.99, 1.01, 0.98, 1.02};
  std::vector<gtopt::stab::NetworkCase> points;
  points.reserve(ks.size());
  for (const double k : ks) {
    points.push_back(scaled_point(c, k));
  }
  for (const auto& nc : points) {  // warm-up
    REQUIRE(((*sim)->rebind(nc).value_or(false)));
  }
  for (const auto& nc : points) {
    bool ok = false;
    const auto rebind =
        count_allocations([&] { ok = (*sim)->rebind(nc).value_or(false); });
    REQUIRE(ok);
    bool lf_ok = false;
    bool build_ok = false;
    bool reset_ok = false;
    const auto lf = count_allocations(
        [&] { lf_ok = solve_load_flow(nc, LoadFlowOptions {}).has_value(); });
    const auto build = count_allocations(
        [&] { build_ok = Simulation::build(nc, c.dyn).has_value(); });
    const auto reset =
        count_allocations([&] { reset_ok = (**sim).reset().has_value(); });
    REQUIRE((lf_ok && build_ok && reset_ok));
    MESSAGE(
        std::format("REBIND_ALLOC rebind {} calls / {} B; fresh load "
                    "flow {} calls / {} B; reset {} calls; fresh build "
                    "{} calls / {} B",
                    rebind.calls,
                    rebind.bytes,
                    lf.calls,
                    lf.bytes,
                    reset.calls,
                    build.calls,
                    build.bytes));
    // the whole rebind, load flow included (LoadFlowWorkspace on
    // acpf::Workspace and split_bus_q's span overload): no allocation
    CHECK(rebind.calls == 0);
    CHECK(reset.calls == 0);
    CHECK(rebind.calls < build.calls);
  }
}

TEST_CASE("StabilityEnv: rebind vs rebuild per point"
          * doctest::test_suite("perf"))  // NOLINT
{
  // N points on one env, rebind (default) vs rebuild (`rebind = false`):
  // initialize() per point [ms], its allocations, the heap it holds and
  // the RSS.  Meaningful on an optimized build only.  The SEN case runs
  // when GTOPT_STAB_SEN_DIR names a dir with CEN_dgs_v2.net.json and
  // fault.dyn.json.
  std::vector<std::pair<std::string, std::string>> cases {
      {"pf2gtopt_ieee39/IEEE_39.net.json", "pf2gtopt_ieee39/IEEE_39.dyn.json"},
  };
  // NOLINTNEXTLINE(concurrency-mt-unsafe)
  if (const char* sen = std::getenv("GTOPT_STAB_SEN_DIR"); sen != nullptr) {
    cases.emplace_back(std::string {sen} + "/CEN_dgs_v2.net.json",
                       std::string {sen} + "/fault.dyn.json");
  }
  const std::array ks {0.99, 1.01, 0.98, 1.02, 0.995, 1.005, 0.985, 1.015};
  using clock = std::chrono::steady_clock;
  for (const auto& [net, dyn] : cases) {
    auto c = load_case(net, dyn);
    c.dyn.event_array.clear();
    const double sb = c.net.options.sbase();
    std::vector<int> idx;
    idx.reserve(c.net.demand_array.size());
    for (std::size_t d = 0; d < c.net.demand_array.size(); ++d) {
      idx.push_back(static_cast<int>(d));
    }
    std::array<OracleResult, 3> last {};
    // rebind and rebuild from the reference start (the default), and
    // the step-8 rebuild from a cold start (the baseline)
    constexpr std::array<std::string_view, 3> names {
        "rebind",
        "rebuild",
        "rebuild-cold",
    };
    for (const int variant : {0, 1, 2}) {
      const bool rebind = variant == 0;
      auto env_x = StabilityEnv::build(
          c.net,
          c.dyn,
          EnvOptions {
              .rebind = rebind,
              .load_flow_start =
                  variant == 2 ? LoadFlowStart::cold : LoadFlowStart::reference,
          });
      REQUIRE_MESSAGE(env_x.has_value(), gtopt::stab::test::error_of(env_x));
      auto& env = **env_x;
      double t_init = 0.0;
      AllocCount allocs {};
      const auto rss0 = rss_mb();
      const auto h0 = test::heap_in_use_bytes();
      int rebound = 0;
      for (const double k : ks) {
        std::vector<double> p;
        std::vector<double> q;
        for (const auto& d : c.net.demand_array) {
          p.push_back(d.p * k / sb);
          q.push_back(d.q * k / sb);
        }
        REQUIRE(env.set_demands(idx, p, q).has_value());
        InitReport ir;
        const auto t0 = clock::now();
        const auto a = count_allocations([&] { ir = env_init(env); });
        t_init += std::chrono::duration<double>(clock::now() - t0).count();
        allocs.calls += a.calls;
        allocs.bytes += a.bytes;
        rebound += ir.rebound ? 1 : 0;
      }
      const auto held = (static_cast<double>(test::heap_in_use_bytes())
                         - static_cast<double>(h0))
          / 1e6;
      const auto n = static_cast<double>(ks.size());
      auto trip = env_event("trip", 1.0, "generator_trip");
      trip.generator = static_cast<gtopt::Int>(c.net.generator_array[0].uid);
      const std::vector<Contingency> one {{trip}};
      auto o = oracle_options();
      o.t_end = 2.0;
      last[static_cast<std::size_t>(variant)] = env_solve(env, one, o);
      std::println(stderr,
                   "ENV_REBIND {} {}: {} points ({} rebound); initialize "
                   "{:.3f} ms/point, {:.0f} allocations/point ({:.3f} "
                   "MB/point); heap held after {:+.3f} MB, RSS {:.1f} MB "
                   "({:+.1f})",
                   dyn,
                   names[static_cast<std::size_t>(variant)],
                   ks.size(),
                   rebound,
                   1e3 * t_init / n,
                   static_cast<double>(allocs.calls) / n,
                   static_cast<double>(allocs.bytes) / n / 1e6,
                   held,
                   rss_mb(),
                   rss_mb() - rss0);
    }
    CHECK(same_result(last[0], last[1]));  // same start: bit-identical
    CHECK(last[0].stable == last[2].stable);
  }
}

TEST_CASE("Simulation::rebind: where a point's time goes"
          * doctest::test_suite("perf"))  // NOLINT
{
  // per point, after a warm-up, the load flow started cold, from the
  // base point's voltages (the env's reference) and from the previous
  // point's: the load flow alone (its acpf solves and Newton
  // iterations), reset alone (the initial point) and the whole rebind
  // [ms]; GTOPT_STAB_SEN_DIR adds the SEN.  Optimized builds only.
  std::vector<std::pair<std::string, std::string>> cases {
      {"pf2gtopt_ieee39/IEEE_39.net.json", "pf2gtopt_ieee39/IEEE_39.dyn.json"},
  };
  // NOLINTNEXTLINE(concurrency-mt-unsafe)
  if (const char* sen = std::getenv("GTOPT_STAB_SEN_DIR"); sen != nullptr) {
    cases.emplace_back(std::string {sen} + "/CEN_dgs_v2.net.json",
                       std::string {sen} + "/fault.dyn.json");
  }
  const std::array ks {0.99, 1.01, 0.98, 1.02};
  using clock = std::chrono::steady_clock;
  const auto ms = [](auto d)
  { return 1e3 * std::chrono::duration<double>(d).count(); };
  for (const auto& [net, dyn] : cases) {
    auto c = load_case(net, dyn);
    c.dyn.event_array.clear();
    std::vector<gtopt::stab::NetworkCase> points;
    points.reserve(ks.size());
    for (const double k : ks) {
      points.push_back(scaled_point(c, k));
    }
    std::vector<std::vector<std::complex<double>>> v_cold;
    for (const std::string_view mode : {"cold", "reference", "previous"}) {
      auto sim = Simulation::build(c.net, c.dyn);
      REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
      // the base point's voltages and the tolerance they met (the env's
      // reference)
      const auto reference = (**sim).load_flow().v;
      const double ref_tol = (**sim).load_flow().tolerance;
      const bool warm = mode != "cold";
      const auto lf_options = [&]
      {
        LoadFlowOptions lo;
        if (mode == "reference") {
          lo.v_start = reference;
          lo.tolerance = std::max(lo.tolerance, ref_tol);
        } else if (mode == "previous") {
          lo.v_start = (**sim).load_flow().v;
        }
        return lo;
      };
      for (const auto& nc : points) {  // warm-up
        REQUIRE(((**sim).rebind(nc, lf_options()).value_or(false)));
      }
      double t_lf = 0.0;
      double t_reset = 0.0;
      double t_rebind = 0.0;
      int solves = 0;
      int iters = 0;
      double dv = 0.0;
      double mismatch = 0.0;
      for (std::size_t p = 0; p < points.size(); ++p) {
        const auto& nc = points[p];
        const auto lo = lf_options();
        const auto t0 = clock::now();
        const auto lf = solve_load_flow(nc, lo);
        const auto t1 = clock::now();
        REQUIRE(lf.has_value());
        REQUIRE(((**sim).rebind(nc, lo).value_or(false)));
        const auto t2 = clock::now();
        REQUIRE((**sim).reset().has_value());
        const auto t3 = clock::now();
        t_lf += ms(t1 - t0);
        t_rebind += ms(t2 - t1);
        t_reset += ms(t3 - t2);
        const auto& got = (**sim).load_flow();
        solves += got.solves;
        iters += got.total_iterations;
        mismatch = std::max(mismatch, got.mismatch);
        if (!warm) {
          v_cold.push_back(got.v);
        } else {
          for (std::size_t i = 0; i < got.v.size(); ++i) {
            dv = std::max(dv, std::abs(got.v[i] - v_cold[p][i]));
          }
        }
      }
      if (warm) {
        // the same point to the load-flow tolerance
        CHECK(dv < 1e-8);
      }
      const auto n = static_cast<double>(ks.size());
      std::println(stderr,
                   "ENV_PHASES {} {}: per point rebind {:.3f} ms = load "
                   "flow {:.3f} ms ({:.1f} acpf solves, {:.1f} Newton "
                   "iterations) + reset (initial point) {:.3f} ms + rest "
                   "{:.3f} ms; max mismatch {:.1e} p.u., |dV| vs cold "
                   "{:.1e} p.u.",
                   dyn,
                   mode,
                   t_rebind / n,
                   t_lf / n,
                   static_cast<double>(solves) / n,
                   static_cast<double>(iters) / n,
                   t_reset / n,
                   (t_rebind - t_lf - t_reset) / n,
                   mismatch,
                   dv);
    }
  }
}
