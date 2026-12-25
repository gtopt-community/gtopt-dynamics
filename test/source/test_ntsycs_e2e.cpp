// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * NTSyCS compliance metrics (ntsycs_metrics.hpp), small end-to-end tier:
 *
 *  - Kundur two-area (TOPS data, PSS on): the Art. 5-39 ζ of the tie
 *    line's P after a small fault against the inter-area eigenvalue of
 *    the small-signal analysis (linear regime: the time-domain estimate
 *    sees the same mode); the full bolted fault, every criterion, and
 *    the CSV / Parquet table;
 *  - IEEE 9-bus classical (Anderson & Fouad data): critical clearing
 *    time (first-swing loss of synchronism, max |δ − δ_COI| > 180°) and
 *    the Art. 5-43 limit clearing time (120°) of the fault at B7 cleared
 *    by opening L5-7, against the independent Kron-reduced RK4 of
 *    ieee9_kron.hpp; Anderson & Fouad's 5-cycle clearing passes.
 */
#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <format>
#include <numbers>
#include <span>
#include <string>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt_stability/ntsycs_metrics.hpp>
#include <gtopt_stability/small_signal.hpp>

#include "error_of.hpp"
#include "ieee9_kron.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::error_of;
using gtopt::stab::test::load_case;

namespace
{

const NtsycsRow* find_row(const NtsycsReport& r,
                          std::string_view criterion,
                          std::string_view element = {})
{
  for (const auto& x : r.rows) {
    if (x.criterion == criterion && (element.empty() || x.element == element)) {
      return &x;
    }
  }
  return nullptr;
}

/// The run's report on a case (every unknown recorded).
NtsycsReport run_ntsycs(const NetworkCase& net,
                        const DynamicSystem& dyn,
                        const NtsycsOptions& o,
                        double t_end,
                        double dt = 0.01)
{
  auto sim = Simulation::build(net, dyn);
  REQUIRE_MESSAGE(sim.has_value(), error_of(sim));
  SimulationOptions so;
  so.t_end = t_end;
  so.output_dt = dt;
  so.dae.rtol = 1e-8;
  so.dae.atol = 1e-10;
  Trajectory tr;
  auto rep = (*sim)->run(so, tr);
  REQUIRE_MESSAGE(rep.has_value(), error_of(rep));
  auto r = evaluate_ntsycs(**sim, net, dyn, tr, o);
  REQUIRE_MESSAGE(r.has_value(), error_of(r));
  return *r;
}

}  // namespace

TEST_CASE("NTSyCS Kundur: A1/A2 zeta vs the inter-area eigenvalue")  // NOLINT
{
  auto c = load_case("kundur_k2a/k2a.json", "kundur_k2a/k2a.dyn.json");
  // the inter-area mode of the small-signal analysis at t = 0
  double zeta_ss = 0.0;
  double f_ss = 0.0;
  {
    auto sim = Simulation::build(c.net, c.dyn);
    REQUIRE_MESSAGE(sim.has_value(), error_of(sim));
    auto ss = small_signal((*sim)->problem(),
                           0.0,
                           (*sim)->initial_state(),
                           {.method = EigenMethod::dense});
    REQUIRE_MESSAGE(ss.has_value(), error_of(ss));
    SmallSignalOptions sel;
    sel.electromechanical_only = true;
    const auto em = select_modes(*ss, sel);
    REQUIRE(em.size() == 3);
    const auto slowest = std::ranges::min(
        em,
        [&](std::size_t a, std::size_t b)
        { return ss->modes[a].freq_hz < ss->modes[b].freq_hz; });
    zeta_ss = ss->modes[slowest].damping;
    f_ss = ss->modes[slowest].freq_hz;
  }
  // L8-9-1 (uid 5): the tie line carrying the inter-area power
  NtsycsOptions o;
  o.enabled = true;
  o.damping_line = 5;
  SUBCASE("small fault: the linear regime")
  {
    // a 0.1 p.u. shunt at B1 for 100 ms: the swing stays linear
    auto dyn = c.dyn;
    dyn.event_array[0].g = 0.1;
    const auto r = run_ntsycs(c.net, dyn, o, 25.0);
    const auto* d = find_row(r, "damping");
    REQUIRE(d != nullptr);
    MESSAGE("Kundur inter-area: small-signal zeta "
            << 100.0 * zeta_ss << " % at " << f_ss << " Hz; A1/A2 " << d->value
            << " % (" << d->detail << ")");
    // first pair: the local modes (zeta ~0.31, 1 Hz) are not fully gone
    // in the first inter-area period and bias A1 by ~1 point
    CHECK(std::abs(d->value - (100.0 * zeta_ss)) < 1.5);
    CHECK(d->verdict == Verdict::pass);
    // the later pairs see the inter-area mode alone
    auto sim = Simulation::build(c.net, dyn);
    REQUIRE(sim.has_value());
    SimulationOptions so;
    so.t_end = 25.0;
    so.dae.rtol = 1e-8;
    so.dae.atol = 1e-10;
    Trajectory tr;
    REQUIRE((*sim)->run(so, tr).has_value());
    std::vector<double> p(tr.t.size());
    for (std::size_t s = 0; s < tr.t.size(); ++s) {
      const auto e = (*sim)->network().branch_end(4, /*from=*/true, tr.z[s]);
      p[s] = (e.v * std::conj(e.i)).real() * c.net.options.sbase();
    }
    const auto est = damping_from_peaks(tr.t, p, 1.1, 0.02, 0.1);
    REQUIRE(est.oscillating);
    CHECK(std::abs(est.zeta_min - zeta_ss) < 0.005);
    CHECK(1.0 / est.period_s == doctest::Approx(f_ss).epsilon(0.02));
  }
  SUBCASE("the bolted fault of the case: every criterion")
  {
    const auto r = run_ntsycs(c.net, c.dyn, o, 25.0);
    CHECK(r.t_contingency == doctest::Approx(1.0));
    CHECK(r.t_clear == doctest::Approx(1.1));
    const auto* d = find_row(r, "damping");
    REQUIRE(d != nullptr);
    // large signal (exciter limits hit): still well above 5 %
    MESSAGE("Kundur bolted fault, tie line zeta " << d->value << " %");
    CHECK(d->value > 10.0);
    for (const char* crit : {"voltage_min",
                             "voltage_low_time",
                             "voltage_settling",
                             "rotor_angle",
                             "frequency_band",
                             "frequency_min"})
    {
      CAPTURE(crit);
      CHECK(find_row(r, crit) != nullptr);
    }
    // 11 buses x 3 voltage rows, 3 machines vs the representative one
    CHECK(std::ranges::count(
              r.rows, std::string {"voltage_min"}, &NtsycsRow::criterion)
          == 11);
    CHECK(std::ranges::count(
              r.rows, std::string {"rotor_angle"}, &NtsycsRow::criterion)
          == 3);
    CHECK(r.verdict() == Verdict::pass);
    const auto dir =
        std::filesystem::temp_directory_path()
        / std::format(
            "ntsycs_k2a_{}",
            std::chrono::steady_clock::now().time_since_epoch().count());
    REQUIRE(write_ntsycs(r, dir, TrajectoryFormat::csv).has_value());
    REQUIRE(write_ntsycs(r, dir, TrajectoryFormat::parquet).has_value()
            == parquet_available);
    CHECK(std::filesystem::exists(dir / "ntsycs_compliance.csv"));
    CHECK(std::filesystem::exists(dir / "ntsycs_summary.csv"));
    CHECK(std::filesystem::exists(dir / "ntsycs_compliance.parquet")
          == parquet_available);
    const auto csv = gtopt::read_csv_strings_file(dir / "ntsycs_summary.csv");
    REQUIRE(csv.has_value());
    CHECK(csv->rows.size() == r.summary.size());
    std::filesystem::remove_all(dir);
  }
  SUBCASE("automatic line: the most loaded next to the fault")
  {
    o.damping_line.reset();
    const auto r = run_ntsycs(c.net, c.dyn, o, 10.0);
    const auto* d = find_row(r, "damping");
    REQUIRE(d != nullptr);
    // B1 (G1's terminal) has one line: T1
    CHECK(d->element == "T1");
  }
}

TEST_CASE("NTSyCS: what the run does not measure is not a pass")  // NOLINT
{
  CHECK(NtsycsReport {}.verdict() == Verdict::not_evaluated);
  const auto c =
      load_case("ieee9_classical/ieee9.json", "ieee9_classical/ieee9.dyn.json");
  NtsycsOptions o;
  o.enabled = true;
  const auto verdict_of = [](const NtsycsReport& r, std::string_view crit)
  {
    const auto* row = find_row(r, crit);
    REQUIRE_MESSAGE(row != nullptr, crit);
    return row->verdict;
  };
  SUBCASE("a run without disturbance has no damping to report")
  {
    auto dyn = c.dyn;
    dyn.event_array.clear();
    const auto r = run_ntsycs(c.net, dyn, o, 2.0);
    const auto* d = find_row(r, "damping");
    REQUIRE(d != nullptr);
    CHECK(std::isnan(d->value));
    CHECK(d->verdict == Verdict::not_evaluated);
    CHECK(verdict_of(r, "voltage_min") == Verdict::pass);
    CHECK(verdict_of(r, "frequency_min") == Verdict::pass);
    CHECK(r.verdict() == Verdict::not_evaluated);
    // the summary shows it, and does not call it a pass
    const auto it = std::ranges::find(
        r.summary, std::string {"damping"}, &NtsycsRow::criterion);
    REQUIRE(it != r.summary.end());
    CHECK(it->verdict == Verdict::not_evaluated);
  }
  SUBCASE("a contingency after the last sample measures nothing")
  {
    auto dyn = c.dyn;
    dyn.event_array.clear();
    o.t_contingency = 5.0;
    o.t_clear = 5.1;
    const auto r = run_ntsycs(c.net, dyn, o, 2.0);
    for (const auto& row : r.rows) {
      CAPTURE(row.criterion);
      CAPTURE(row.element);
      CHECK(row.verdict == Verdict::not_evaluated);
    }
    for (const char* crit : {"voltage_min",
                             "voltage_low_time",
                             "voltage_settling",
                             "damping",
                             "rotor_angle",
                             "frequency_band",
                             "frequency_min"})
    {
      CAPTURE(crit);
      CHECK(find_row(r, crit) != nullptr);
    }
    CHECK(r.verdict() == Verdict::not_evaluated);
  }
  SUBCASE("one violated limit decides, whatever else is not measured")
  {
    o.angle_max_deg = 1.0;
    const auto r = run_ntsycs(c.net, c.dyn, o, 3.0);
    CHECK(verdict_of(r, "rotor_angle") == Verdict::fail);
    CHECK(r.verdict() == Verdict::fail);
  }
}

namespace
{

/// max over machines and t >= 1 s of |δ_i − δ_COI| [deg] of the engine,
/// fault at B7 from 1 s, cleared after @p tc s by opening L5-7.
double engine_max_coi_deg(const test::LoadedCase& c, double tc)
{
  auto dyn = c.dyn;
  for (auto& e : dyn.event_array) {
    if (e.type != "bus_fault") {
      e.time = 1.0 + tc;
    }
  }
  NtsycsOptions o;
  o.enabled = true;
  o.angle_reference = AngleReference::coi;
  const auto r = run_ntsycs(c.net, dyn, o, 3.0, 0.002);
  double worst = 0.0;
  for (const auto& x : r.rows) {
    if (x.criterion == "rotor_angle") {
      worst = std::max(worst, x.value);
    }
  }
  return worst;
}

double kron_max_coi_deg(const test::Ieee9Kron& k, double tc)
{
  double worst = 0.0;
  const double w = k.h[0] + k.h[1] + k.h[2];  // mbase 100 MVA each
  k.simulate(1.0,
             1.0 + tc,
             3.0,
             1e-4,
             10,
             [&](double t, std::span<const double> d)
             {
               if (t < 1.0) {
                 return;
               }
               const double coi =
                   ((k.h[0] * d[0]) + (k.h[1] * d[1]) + (k.h[2] * d[2])) / w;
               for (const double x : d) {
                 worst = std::max(worst,
                                  std::abs(x - coi) * 180.0 / std::numbers::pi);
               }
             });
  return worst;
}

/// The largest clearing time [ms] with max |δ − δ_COI| <= @p limit_deg
/// (bisection on whole milliseconds in [lo, hi]).
template<typename F>
int limit_ms(const F& max_deg, double limit_deg, int lo, int hi)
{
  while (hi - lo > 1) {
    const int mid = (lo + hi) / 2;
    if (max_deg(mid * 1e-3) <= limit_deg) {
      lo = mid;
    } else {
      hi = mid;
    }
  }
  return lo;
}

}  // namespace

TEST_CASE("NTSyCS IEEE 9: critical clearing time vs Kron RK4")  // NOLINT
{
  const auto c =
      load_case("ieee9_classical/ieee9.json", "ieee9_classical/ieee9.dyn.json");
  auto lf = solve_load_flow(c.net);
  REQUIRE_MESSAGE(lf.has_value(), error_of(lf));
  const auto kron = test::Ieee9Kron::build(c, *lf);
  // Anderson & Fouad's 5-cycle clearing (0.083 s) is stable and meets
  // the Art. 5-43 margin
  const double eng83 = engine_max_coi_deg(c, 0.083);
  const double ref83 = kron_max_coi_deg(kron, 0.083);
  MESSAGE("IEEE 9, 83 ms: max |delta - delta_COI| engine "
          << eng83 << " deg, Kron RK4 " << ref83 << " deg");
  CHECK(eng83 == doctest::Approx(ref83).epsilon(2e-3));
  CHECK(eng83 < 120.0);
  // first-swing loss of synchronism: 180° from the COI
  const auto eng = [&](double tc) { return engine_max_coi_deg(c, tc); };
  const auto ref = [&](double tc) { return kron_max_coi_deg(kron, tc); };
  const int cct_eng = limit_ms(eng, 180.0, 83, 600);
  const int cct_ref = limit_ms(ref, 180.0, 83, 600);
  const int lim_eng = limit_ms(eng, 120.0, 83, 600);
  const int lim_ref = limit_ms(ref, 120.0, 83, 600);
  MESSAGE("IEEE 9 fault B7 / L5-7: CCT engine "
          << cct_eng << " ms, Kron " << cct_ref << " ms; 120 deg limit engine "
          << lim_eng << " ms, Kron " << lim_ref << " ms");
  CHECK(std::abs(cct_eng - cct_ref) <= 1);
  CHECK(std::abs(lim_eng - lim_ref) <= 1);
  // the last stable first swing peaks below 120° from the COI here:
  // the Art. 5-43 limit is the CCT itself
  const double at_cct = engine_max_coi_deg(c, cct_eng * 1e-3);
  MESSAGE("IEEE 9: max |delta - delta_COI| at the CCT " << at_cct << " deg");
  CHECK(lim_eng <= cct_eng);
  CHECK(engine_max_coi_deg(c, (cct_eng + 1) * 1e-3) > 180.0);
}
