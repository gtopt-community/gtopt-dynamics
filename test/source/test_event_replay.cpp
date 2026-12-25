// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * System-level event replay: the GB NEMO interconnector trip of 1 July
 * 2019 (1 000 MW instantaneous loss) on a single-bus equivalent built
 * from the ESO technical report of 9 August 2019 (Table 4: 28 GW demand,
 * 201 GVA·s inertia, 1 087 MW primary response held), against the NESO
 * 1-s system frequency record (cases/gb_nemo_2019, NESO Open Data
 * Licence).  The model is not fitted: the errors of nadir, RoCoF and
 * plateau are reported (docs/validacion-eventos.md) and bounded.
 */
#include <algorithm>
#include <cmath>
#include <print>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt_stability/frequency_metrics.hpp>

#include "error_of.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::case_path;
using gtopt::stab::test::load_case;
using gtopt::stab::test::read_xy;

TEST_CASE("Event replay: GB NEMO trip 2019-07-01 vs NESO 1-s frequency")
// NOLINT
{
  auto c = load_case("gb_nemo_2019/gb.json", "gb_nemo_2019/gb.dyn.json");
  auto sim = Simulation::build(c.net, c.dyn);
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  SimulationOptions opts;
  opts.t_end = 35.0;
  opts.output_dt = 0.05;
  Trajectory traj;
  auto rep = (*sim)->run(opts, traj);
  REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
  const auto dw = traj.series("GB_SYNC.dw");
  REQUIRE_FALSE(dw.empty());
  std::vector<double> f_sim;
  f_sim.reserve(dw.size());
  for (const double w : dw) {
    f_sim.push_back(50.0 * (1.0 + w));
  }

  // the record: t [s from 08:27:00 BST], f [Hz]; the trip at 34.3 s
  // (the first 1-s drop, 49.993 -> 49.904 Hz, is 0.72 s of the initial
  // RoCoF), simulation t = 5 s
  constexpr double t_trip = 34.3;
  constexpr double t_event = 5.0;
  const auto rec =
      read_xy(case_path("gb_nemo_2019/reference/neso_f_2019-07-01.csv"), 0, 1);
  REQUIRE(rec.size() > 100);
  std::vector<double> tm;
  std::vector<double> fm;
  for (const auto& [t, f] : rec) {
    const double ts = t - t_trip + t_event;
    if (ts >= 0.0 && ts <= opts.t_end) {
      tm.push_back(ts);
      fm.push_back(f);
    }
  }
  // 1-s data: RoCoF over a 1 s window on both
  const FrequencyMetricsOptions fo {
      .t_event = t_event,
      .rocof_window = 1.0,
      .qss_window = 4.0,
  };
  // primary-response window: trip to +15 s (secondary response and the
  // second dip after 08:28:26 are not modelled)
  const auto clip =
      [&](const std::vector<double>& t, const std::vector<double>& y)
  {
    std::vector<double> tt;
    std::vector<double> yy;
    for (std::size_t k = 0; k < t.size(); ++k) {
      if (t[k] <= t_event + 15.0) {
        tt.push_back(t[k]);
        yy.push_back(y[k]);
      }
    }
    return std::pair {tt, yy};
  };
  const auto [tm15, fm15] = clip(tm, fm);
  const auto [ts15, fs15] = clip(traj.t, f_sim);
  const auto m = frequency_metrics("measured", tm15, fm15, fo);
  const auto s = frequency_metrics("simulated", ts15, fs15, fo);
  const double dn_m = m.nadir_hz - m.f0_hz;
  const double dn_s = s.nadir_hz - s.f0_hz;
  const double dq_m = m.f_qss_hz - m.f0_hz;
  const double dq_s = s.f_qss_hz - s.f0_hz;
  // trajectory error of the deviations on the record's samples
  double e_max = 0.0;
  double e_sq = 0.0;
  int n = 0;
  for (std::size_t k = 0; k < tm15.size(); ++k) {
    if (tm15[k] < t_event) {
      continue;
    }
    const double fs = traj.at(traj.column("GB_SYNC.dw"), tm15[k]);
    const double e = (50.0 * fs) - (fm15[k] - m.f0_hz);
    e_max = std::max(e_max, std::abs(e));
    e_sq += e * e;
    ++n;
  }
  const double e_rms = std::sqrt(e_sq / std::max(n, 1));
  std::println(
      "GB NEMO 2019-07-01: nadir dev meas {:.3f} / sim {:.3f} Hz (err {:+.0f} "
      "mHz), t_nadir meas {:.1f} / sim {:.1f} s after trip, RoCoF(1 s) meas "
      "{:.3f} / sim {:.3f} Hz/s, plateau dev (+11..15 s) meas {:.3f} / sim "
      "{:.3f} Hz, trajectory |err| max {:.0f} mHz, rms {:.0f} mHz",
      dn_m,
      dn_s,
      1e3 * (dn_s - dn_m),
      m.t_nadir - t_event,
      s.t_nadir - t_event,
      m.rocof_hz_s,
      s.rocof_hz_s,
      dq_m,
      dq_s,
      1e3 * e_max,
      1e3 * e_rms);
  // the physics the report's data fixes: RoCoF = ΔP f / (2 E_kin)
  // = 1000·50/(2·201000) = 0.124 Hz/s at the trip
  CHECK(std::abs(s.rocof_hz_s) == doctest::Approx(0.11).epsilon(0.15));
  CHECK(std::abs(s.rocof_hz_s - m.rocof_hz_s) < 0.03);
  // nadir and plateau of the unfitted equivalent: within 120 mHz
  CHECK(std::abs(dn_s - dn_m) < 0.12);
  CHECK(std::abs(dq_s - dq_m) < 0.12);
  CHECK(std::abs((s.t_nadir - m.t_nadir)) < 6.0);
}
