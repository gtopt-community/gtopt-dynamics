// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      test_oracle_literature.cpp
 * @brief     The oracle (margins, no trajectory) against the trajectory
 *            mode of the same engine and against independent references
 *            on literature systems
 *
 *  - IEEE 9-bus classical (Anderson & Fouad, ex. 2.6): fault at bus 7
 *    cleared by opening line 5-7.  Angle margin vs the trajectory and vs
 *    an independent Kron-reduced RK4 (kron_reference.hpp); the critical
 *    clearing time vs the RK4's, and the verdict flips across it.
 *  - IEEE 39-bus classical (Athay et al. 1979 data): bolted fault at bus
 *    16 cleared at 0.1 s; the same comparisons, CCT included.
 *  - IEEE 39 with TGOV1 and UFLS (Li et al., IEEE TPWRS 35(2) 2020,
 *    Sec. V-A, H x 0.3324): G09 trip, nadir margin vs the trajectory's
 *    COI frequency and vs the published nadir 59.16 Hz.
 *
 * Every comparison prints an ORACLE_LIT row (the table of the report).
 */
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <format>
#include <functional>
#include <limits>
#include <numbers>
#include <print>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt_stability/case_files.hpp>
#include <gtopt_stability/simulation.hpp>
#include <gtopt_stability/stability_env.hpp>

#include "error_of.hpp"
#include "kron_reference.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::load_case;

namespace
{

Event lit_event(const char* type, double t)
{
  Event e;
  e.type = type;
  e.name = type;
  e.time = t;
  return e;
}

/// A bus fault (admittance g) cleared at t_c, with the lines opened then.
Contingency fault_contingency(
    Uid bus, double g, double t_f, double t_c, const std::vector<Uid>& open)
{
  auto f = lit_event("bus_fault", t_f);
  f.bus = static_cast<gtopt::Int>(bus);
  f.g = g;
  auto c = lit_event("clear_fault", t_c);
  c.bus = static_cast<gtopt::Int>(bus);
  Contingency out {f, c};
  for (const Uid l : open) {
    auto o = lit_event("line_trip", t_c);
    o.line = static_cast<gtopt::Int>(l);
    out.push_back(o);
  }
  return out;
}

OracleOptions lit_options(double t_end)
{
  OracleOptions o;
  o.t_end = t_end;
  o.dae.rtol = 1e-6;
  o.dae.atol = 1e-8;
  return o;
}

/// Trajectory mode of the same engine: max over the 1 ms grid of
/// (max δ − min δ) of the machines (rad), and the COI frequency nadir.
struct TrajectoryMargins
{
  double max_spread {0.0};
  double f_nadir {std::numeric_limits<double>::infinity()};
  double t_nadir {0.0};
};

TrajectoryMargins trajectory_margins(const NetworkCase& nc,
                                     DynamicSystem dyn,
                                     const Contingency& c,
                                     double t_end,
                                     const std::vector<Uid>& tripped = {},
                                     double t_trip = 0.0)
{
  dyn.event_array = c;
  // a case's events need distinct uids (the oracle's list does not)
  Uid next_uid {9001};
  for (auto& e : dyn.event_array) {
    e.uid = next_uid++;
  }
  auto sim = Simulation::build(nc, dyn);
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  SimulationOptions so;
  so.t_end = t_end;
  so.output_dt = 1e-3;
  so.dae.rtol = 1e-6;
  so.dae.atol = 1e-8;
  Trajectory tr;
  auto rep = (*sim)->run(so, tr);
  REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
  struct Col
  {
    int delta;
    int dw;
    double w;
    Uid gen;
  };
  std::vector<Col> cols;
  const double sb = nc.options.sbase();
  for (const auto& m : dyn.gencls_array) {
    for (const auto& g : nc.generator_array) {
      if (g.uid == m.generator) {
        cols.push_back({.delta = tr.column(g.name + ".delta"),
                        .dw = tr.column(g.name + ".dw"),
                        .w = m.h * m.mbase.value_or(sb),
                        .gen = g.uid});
      }
    }
  }
  REQUIRE(cols.size() == dyn.gencls_array.size());
  TrajectoryMargins out;
  const double fb = nc.options.fbase();
  for (std::size_t k = 0; k < tr.t.size(); ++k) {
    double lo = std::numeric_limits<double>::infinity();
    double hi = -lo;
    double hw = 0.0;
    double h = 0.0;
    for (const auto& col : cols) {
      const bool out_of_service = tr.t[k] >= t_trip
          && std::ranges::contains(tripped, col.gen) && t_trip > 0.0;
      if (out_of_service) {
        continue;
      }
      const auto& z = tr.z[k];
      lo = std::min(lo, z[static_cast<std::size_t>(col.delta)]);
      hi = std::max(hi, z[static_cast<std::size_t>(col.delta)]);
      hw += col.w * z[static_cast<std::size_t>(col.dw)];
      h += col.w;
    }
    out.max_spread = std::max(out.max_spread, hi - lo);
    const double f = fb * (1.0 + (hw / h));
    if (f < out.f_nadir) {
      out.f_nadir = f;
      out.t_nadir = tr.t[k];
    }
  }
  return out;
}

void print_row(std::string_view study,
               std::string_view contingency,
               std::string_view what,
               double oracle,
               double trajectory,
               double reference,
               std::string_view ref_name)
{
  std::println(
      "ORACLE_LIT | {} | {} | {} | oracle {:.4f} | trajectory {:.4f} "
      "| {} {:.4f} |",
      study,
      contingency,
      what,
      oracle,
      trajectory,
      ref_name,
      reference);
}

}  // namespace

TEST_CASE("Oracle vs trajectory vs RK4: IEEE 9-bus, fault at bus 7")  // NOLINT
{
  auto c =
      load_case("ieee9_classical/ieee9.json", "ieee9_classical/ieee9.dyn.json");
  c.dyn.event_array.clear();
  auto env = StabilityEnv::build(c.net, c.dyn);
  REQUIRE_MESSAGE(env.has_value(), gtopt::stab::test::error_of(env));
  const auto& lf = (*env)->simulation()->load_flow();
  const double t_end = 3.0;
  const Uid bus7 {7};
  const Uid l57 {6};
  const gtopt::stab::test::KronEvent kev {
      .fault_bus = bus7,
      .y_fault = {1e4, 0.0},
      .t_on = 1.0,
      .t_off = 1.083,
      .open_at_off = {l57},
  };

  SUBCASE("cleared at 83 ms (the textbook case): stable, same margin")
  {
    const auto cont = fault_contingency(bus7, 1e4, 1.0, 1.083, {l57});
    const auto r = (*env)->solve(std::span {&cont, 1}, lit_options(t_end));
    REQUIRE_MESSAGE(r.has_value(), gtopt::stab::test::error_of(r));
    const auto tm = trajectory_margins(c.net, c.dyn, cont, t_end);
    const auto ref = gtopt::stab::test::kron_rk4(c.net, c.dyn, lf, kev, t_end);
    const double m_traj = std::numbers::pi - tm.max_spread;
    const double m_ref = std::numbers::pi - ref.max_spread;
    print_row("IEEE 9",
              "bus 7 fault, L5-7 at 83 ms",
              "angle margin [rad]",
              r->angle.value,
              m_traj,
              m_ref,
              "RK4");
    CHECK(r->stable);
    CHECK(r->angle.value > 0.0);
    CHECK(std::abs(r->angle.value - m_traj) < 2e-3);
    CHECK(std::abs(r->angle.value - m_ref) < 1e-2);
    // early stop changes nothing
    auto full = lit_options(t_end);
    full.stop.on = false;
    const auto rf = (*env)->solve(std::span {&cont, 1}, full);
    REQUIRE(rf.has_value());
    CHECK(rf->angle.value == doctest::Approx(r->angle.value).epsilon(1e-9));
  }
  SUBCASE("critical clearing time: oracle vs RK4, the verdict flips")
  {
    auto o = lit_options(t_end);
    o.cct.on = true;
    o.cct.t_max = 0.5;
    o.cct.tol = 1e-3;
    const auto cont = fault_contingency(bus7, 1e4, 1.0, 1.083, {l57});
    const auto r = (*env)->solve(std::span {&cont, 1}, o);
    REQUIRE_MESSAGE(r.has_value(), gtopt::stab::test::error_of(r));
    REQUIRE(r->cct.has_value());
    const double cct = r->cct.value_or(Margin {}).t;
    const double cct_ref =
        gtopt::stab::test::kron_cct(c.net, c.dyn, lf, kev, t_end, 0.5, 1e-3);
    // trajectory mode on both sides of the oracle's CCT
    const auto below = trajectory_margins(
        c.net,
        c.dyn,
        fault_contingency(bus7, 1e4, 1.0, 1.0 + cct - 3e-3, {l57}),
        t_end);
    const auto above = trajectory_margins(
        c.net,
        c.dyn,
        fault_contingency(bus7, 1e4, 1.0, 1.0 + cct + 3e-3, {l57}),
        t_end);
    print_row("IEEE 9",
              "bus 7 fault, L5-7",
              "CCT [s]",
              cct,
              std::numeric_limits<double>::quiet_NaN(),
              cct_ref,
              "RK4");
    print_row("IEEE 9",
              "bus 7 fault, L5-7",
              "CCT margin at 83 ms [s]",
              r->cct.value_or(Margin {}).value,
              std::numeric_limits<double>::quiet_NaN(),
              cct_ref - 0.083,
              "RK4");
    CHECK(std::abs(cct - cct_ref) < 5e-3);
    CHECK(r->cct.value_or(Margin {}).value == doctest::Approx(cct - 0.083));
    CHECK(below.max_spread < std::numbers::pi);  // stable just below
    CHECK(above.max_spread > std::numbers::pi);  // unstable just above
    // the oracle's verdicts at the same two clearing times
    for (const auto& [d, stable] :
         {std::pair {cct - 3e-3, true}, std::pair {cct + 3e-3, false}})
    {
      const auto k = fault_contingency(bus7, 1e4, 1.0, 1.0 + d, {l57});
      const auto v = (*env)->solve(std::span {&k, 1}, lit_options(t_end));
      REQUIRE(v.has_value());
      CAPTURE(d);
      CHECK((v->angle.value >= 0.0) == stable);
    }
  }
}

TEST_CASE(
    "Oracle vs trajectory vs RK4: IEEE 39-bus, fault at bus 16")  // NOLINT
{
  auto c = load_case("pf2gtopt_ieee39/IEEE_39.net.json",
                     "pf2gtopt_ieee39/IEEE_39.dyn.json");
  c.dyn.event_array.clear();
  Uid b16 = gtopt::unknown_uid;
  for (const auto& b : c.net.bus_array) {
    if (b.name == "Bus 16") {
      b16 = b.uid;
    }
  }
  REQUIRE(b16 != gtopt::unknown_uid);
  auto env = StabilityEnv::build(c.net, c.dyn);
  REQUIRE_MESSAGE(env.has_value(), gtopt::stab::test::error_of(env));
  const auto& lf = (*env)->simulation()->load_flow();
  const double t_end = 3.0;
  // the simulator's bolted fault (admittance 1e6 p.u.)
  const auto cont = fault_contingency(b16, 1e6, 1.0, 1.1, {});
  auto o = lit_options(t_end);
  o.cct.on = true;
  o.cct.t_max = 0.6;
  o.cct.tol = 1e-3;
  const auto r = (*env)->solve(std::span {&cont, 1}, o);
  REQUIRE_MESSAGE(r.has_value(), gtopt::stab::test::error_of(r));
  const auto tm = trajectory_margins(c.net, c.dyn, cont, t_end);
  const gtopt::stab::test::KronEvent kev {
      .fault_bus = b16, .t_on = 1.0, .t_off = 1.1};
  const auto ref = gtopt::stab::test::kron_rk4(c.net, c.dyn, lf, kev, t_end);
  const double m_traj = std::numbers::pi - tm.max_spread;
  const double m_ref = std::numbers::pi - ref.max_spread;
  print_row("IEEE 39",
            "bus 16 fault, 100 ms",
            "angle margin [rad]",
            r->angle.value,
            m_traj,
            m_ref,
            "RK4");
  CHECK(r->angle.value > 0.0);
  CHECK(std::abs(r->angle.value - m_traj) < 2e-3);
  CHECK(std::abs(r->angle.value - m_ref) < 1e-2);
  REQUIRE(r->cct.has_value());
  const double cct = r->cct.value_or(Margin {}).t;
  const double cct_ref =
      gtopt::stab::test::kron_cct(c.net, c.dyn, lf, kev, t_end, 0.6, 1e-3);
  print_row("IEEE 39",
            "bus 16 fault",
            "CCT [s]",
            cct,
            std::numeric_limits<double>::quiet_NaN(),
            cct_ref,
            "RK4");
  CHECK(std::abs(cct - cct_ref) < 5e-3);
  if (cct < o.cct.t_max) {
    for (const auto& [d, stable] :
         {std::pair {cct - 3e-3, true}, std::pair {cct + 3e-3, false}})
    {
      const auto k = fault_contingency(b16, 1e6, 1.0, 1.0 + d, {});
      const auto v = (*env)->solve(std::span {&k, 1}, lit_options(t_end));
      REQUIRE(v.has_value());
      CAPTURE(d);
      CHECK((v->angle.value >= 0.0) == stable);
      const auto tv = trajectory_margins(c.net, c.dyn, k, t_end);
      CHECK((tv.max_spread <= std::numbers::pi) == stable);
    }
  }
}

TEST_CASE(
    "Oracle nadir vs trajectory vs Li et al. 2020: IEEE 39 UFLS")  // NOLINT
{
  // H x 0.3324, TGOV1, the stepped UFLS of Li et al. Table I; G09
  // (830 MW) trips at 1 s.  Li et al. Fig. 12: nadir 59.16 Hz at 2.06 s.
  auto c = load_case("pf2gtopt_ieee39/IEEE_39.net.json",
                     "ieee39_ufls/ieee39_ufls_hli.dyn.json");
  REQUIRE(c.dyn.event_array.size() == 1);
  const auto trip = c.dyn.event_array;
  c.dyn.event_array.clear();
  auto env = StabilityEnv::build(c.net, c.dyn);
  REQUIRE_MESSAGE(env.has_value(), gtopt::stab::test::error_of(env));
  auto o = lit_options(8.0);
  const auto r = (*env)->solve(std::span {&trip, 1}, o);
  REQUIRE_MESSAGE(r.has_value(), gtopt::stab::test::error_of(r));
  const double f_nadir = r->nadir.value + 58.8;  // 60 Hz system
  const auto tm =
      trajectory_margins(c.net, c.dyn, trip, 8.0, {Uid {9}}, trip.front().time);
  constexpr double k_li2020_nadir_hz = 59.16;
  print_row("IEEE 39 UFLS",
            "G09 trip (830 MW)",
            "nadir margin [Hz]",
            r->nadir.value,
            tm.f_nadir - 58.8,
            k_li2020_nadir_hz - 58.8,
            "Li 2020");
  std::println(
      "ORACLE_LIT | IEEE 39 UFLS | G09 trip | nadir time [s] | "
      "oracle {:.3f} | trajectory {:.3f} | Li 2020 2.06 |",
      r->nadir.t,
      tm.t_nadir);
  CHECK(r->stable);
  CHECK(r->shed_mw > 0.0);  // the UFLS stages operate
  CHECK(std::abs(f_nadir - tm.f_nadir) < 5e-3);
  CHECK(std::abs(f_nadir - k_li2020_nadir_hz) < 0.05);
  CHECK(r->tripped_mw == doctest::Approx(830.0).epsilon(0.02));
}

TEST_CASE("Oracle vs trajectory mode: SEN time per contingency"
          * doctest::test_suite("perf"))  // NOLINT
{
  // The CEN SEN of docs/benchmarks/tds-timing.md (3 932 buses; machines
  // only, `flat.dyn.json`) from $GTOPT_STAB_SEN_DIR (not in the repo):
  // per contingency, the oracle (margins, early stop) vs a fresh
  // trajectory-mode run (projected output every 10 ms, gtopt_dyn's
  // default).  Meaningful on an optimized build only.
  // NOLINTNEXTLINE(concurrency-mt-unsafe)
  const char* dir = std::getenv("GTOPT_STAB_SEN_DIR");
  if (dir == nullptr) {
    MESSAGE("GTOPT_STAB_SEN_DIR not set: skipped");
    return;
  }
  const std::filesystem::path d {dir};
  const std::array<std::filesystem::path, 1> net {d / "CEN_dgs_v2.net.json"};
  const std::array<std::filesystem::path, 1> dyn {d / "flat.dyn.json"};
  using clock = std::chrono::steady_clock;
  const auto sec = [](auto a, auto b)
  { return std::chrono::duration<double>(b - a).count(); };
  const auto t0 = clock::now();
  auto env = StabilityEnv::build(net, dyn);
  REQUIRE_MESSAGE(env.has_value(), gtopt::stab::test::error_of(env));
  const auto t1 = clock::now();
  const auto nc = load_network_files(net);
  const auto ds = load_dynamic_files(dyn);
  REQUIRE((nc.has_value() && ds.has_value()));
  // the contingencies: the benchmark's fault (bus 2240, 0.1 s), a line
  // at that bus, the three largest units
  std::vector<Contingency> list;
  {
    auto f = lit_event("bus_fault", 1.0);
    f.bus = 2240;
    f.r = 0.0;
    f.x = 1e-4;
    auto c = lit_event("clear_fault", 1.1);
    c.bus = 2240;
    list.push_back({f, c});
  }
  for (const auto& l : nc->line_array) {
    if (l.bus_a == Uid {2240} || l.bus_b == Uid {2240}) {
      auto e = lit_event("line_trip", 1.0);
      e.line = static_cast<gtopt::Int>(l.uid);
      list.push_back({e});
      break;
    }
  }
  auto gens = nc->generator_array;
  std::ranges::sort(
      gens, std::greater {}, [](const auto& g) { return g.pgen; });
  for (std::size_t k = 0; k < 3 && k < gens.size(); ++k) {
    auto e = lit_event("generator_trip", 1.0);
    e.generator = static_cast<gtopt::Int>(gens[k].uid);
    list.push_back({e});
  }
  OracleOptions o;
  o.t_end = 10.0;
  for (std::size_t k = 0; k < list.size(); ++k) {
    const auto a = clock::now();
    const auto r = (*env)->solve(std::span {list}.subspan(k, 1), o);
    const auto b = clock::now();
    REQUIRE_MESSAGE(r.has_value(), gtopt::stab::test::error_of(r));
    auto dk = *ds;
    dk.event_array = list[k];
    const auto c0 = clock::now();
    auto sim = Simulation::build(*nc, dk);
    REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
    const auto c1 = clock::now();
    SimulationOptions so;
    so.t_end = 10.0;
    Trajectory tr;
    const auto rep = (*sim)->run(so, tr);
    const auto c2 = clock::now();
    REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
    std::println(
        "ORACLE_SEN | {} {} | oracle {:.3f} s (t_final {:.2f} s, {} "
        "steps, early stop {}, stable {}, angle {:.3f} rad, nadir "
        "{:.3f} Hz) | trajectory build {:.3f} s + run {:.3f} s ({} "
        "steps) |",
        k,
        list[k].front().type,
        sec(a, b),
        r->stats.t_final,
        r->stats.steps,
        r->stats.stopped_early,
        r->stable,
        r->angle.value,
        r->nadir.value,
        sec(c0, c1),
        sec(c1, c2),
        rep->stats.steps);
  }
  std::println("ORACLE_SEN | env build {:.3f} s | workspace {} B |",
               sec(t0, t1),
               (*env)->workspace_bytes());
}
