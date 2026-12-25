// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      frequency_metrics.cpp
 * @brief     Frequency-response metrics and the protection outputs
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 */

#include <algorithm>
#include <cmath>
#include <flat_map>
#include <format>

#include <gtopt/csv_table_writer.hpp>
#include <gtopt_stability/frequency_metrics.hpp>
#include <gtopt_stability/models/protection_dae.hpp>

namespace gtopt::stab
{

namespace
{

/// Linear interpolation of (t, f) at tq (clamped to the ends).
double fm_at(std::span<const double> t, std::span<const double> f, double tq)
{
  if (tq <= t.front()) {
    return f.front();
  }
  if (tq >= t.back()) {
    return f.back();
  }
  const auto it = std::ranges::upper_bound(t, tq);
  const auto k = static_cast<std::size_t>(it - t.begin());
  const double s = (tq - t[k - 1]) / (t[k] - t[k - 1]);
  return ((1.0 - s) * f[k - 1]) + (s * f[k]);
}

}  // namespace

FrequencyMetrics frequency_metrics(std::string signal,
                                   std::span<const double> t,
                                   std::span<const double> f_hz,
                                   const FrequencyMetricsOptions& opts)
{
  FrequencyMetrics m {.signal = std::move(signal)};
  m.time_below_s.assign(opts.thresholds_hz.size(), 0.0);
  if (t.empty() || t.size() != f_hz.size()) {
    return m;
  }
  const double t0 = opts.t_event;
  m.f0_hz = fm_at(t, f_hz, t0);
  m.nadir_hz = m.f0_hz;
  m.zenith_hz = m.f0_hz;
  m.t_nadir = t0;
  m.t_zenith = t0;
  const double w = opts.rocof_window;
  for (std::size_t k = 0; k < t.size(); ++k) {
    if (t[k] < t0) {
      continue;
    }
    if (f_hz[k] < m.nadir_hz) {
      m.nadir_hz = f_hz[k];
      m.t_nadir = t[k];
    }
    if (f_hz[k] > m.zenith_hz) {
      m.zenith_hz = f_hz[k];
      m.t_zenith = t[k];
    }
    if (k > 0 && t[k - 1] >= t0) {
      // time below each threshold on [t_{k-1}, t_k], crossings linear
      const double fa = f_hz[k - 1];
      const double fb = f_hz[k];
      const double dt = t[k] - t[k - 1];
      for (std::size_t j = 0; j < opts.thresholds_hz.size(); ++j) {
        const double th = opts.thresholds_hz[j];
        if (fa < th && fb < th) {
          m.time_below_s[j] += dt;
        } else if (fa < th || fb < th) {
          const double s = (th - fa) / (fb - fa);  // crossing share
          m.time_below_s[j] += fa < th ? s * dt : (1.0 - s) * dt;
        }
      }
    }
  }
  // RoCoF: the extreme sliding-window slope in the direction of the
  // larger excursion (falling for an under-frequency event), so the
  // recovery of a short measured spike at a switching instant is not
  // reported as the event's RoCoF
  const bool falling = (m.f0_hz - m.nadir_hz) >= (m.zenith_hz - m.f0_hz);
  for (std::size_t k = 0; w > 0.0 && k < t.size(); ++k) {
    if (t[k] - w < t0 - 1e-12) {
      continue;
    }
    const double r = (f_hz[k] - fm_at(t, f_hz, t[k] - w)) / w;
    if (falling ? r < m.rocof_hz_s : r > m.rocof_hz_s) {
      m.rocof_hz_s = r;
      m.t_rocof = t[k];
    }
  }
  // quasi-steady state: mean over the last window (trapezoids)
  const double ta = std::max(t0, t.back() - opts.qss_window);
  double area = 0.0;
  double span = 0.0;
  for (std::size_t k = 1; k < t.size(); ++k) {
    const double a = std::max(t[k - 1], ta);
    const double b = t[k];
    if (b <= a) {
      continue;
    }
    area += 0.5 * (fm_at(t, f_hz, a) + fm_at(t, f_hz, b)) * (b - a);
    span += b - a;
  }
  m.f_qss_hz = span > 0.0 ? area / span : f_hz.back();
  return m;
}

std::vector<StageShed> shed_by_stage(std::span<const SwitchingEvent> log)
{
  std::flat_map<int, StageShed> by;
  for (const auto& e : log) {
    if (e.action != "shed_load") {
      continue;
    }
    auto [it, fresh] = by.try_emplace(e.stage, StageShed {.stage = e.stage});
    auto& s = it->second;
    if (fresh || e.t < s.t_first) {
      s.t_first = e.t;
    }
    s.t_last = std::max(s.t_last, e.t);
    s.shed_mw += e.amount_mw;
    ++s.operations;
  }
  std::vector<StageShed> out;
  for (const auto& [k, v] : by) {
    out.push_back(v);
  }
  return out;
}

std::vector<FrequencySignal> frequency_signals(const Trajectory& traj,
                                               double f_base)
{
  std::vector<FrequencySignal> out;
  for (const auto& n : traj.names) {
    if (n.ends_with(".f")
        && traj.column(n.substr(0, n.size() - 2) + ".rocof") >= 0)
    {
      out.push_back({.column = n, .a = f_base, .b = 0.0});
    } else if (n.ends_with(".dw")) {
      out.push_back({.column = n, .a = f_base, .b = f_base});
    }
  }
  return out;
}

std::expected<void, std::string> write_protection_outputs(
    const std::filesystem::path& dir,
    const Simulation& sim,
    const Trajectory& traj,
    double f_base,
    const FrequencyMetricsOptions& opts_in,
    const ImpedanceProbe* probe)
{
  std::error_code ec;
  std::filesystem::create_directories(dir, ec);
  if (ec) {
    return std::unexpected(std::format("{}: {}", dir.string(), ec.message()));
  }
  const auto& log = sim.topology().events();
  {
    CsvRows rows({
        {"t_s", CsvRows::Kind::real},
        {"device", CsvRows::Kind::text},
        {"stage", CsvRows::Kind::integer},
        {"action", CsvRows::Kind::text},
        {"target", CsvRows::Kind::text},
        {"amount_mw", CsvRows::Kind::real},
        {"detail", CsvRows::Kind::text},
    });
    for (const auto& e : log) {
      rows.real(e.t)
          .text(e.device)
          .integer(e.stage)
          .text(e.action)
          .text(e.target)
          .real(e.amount_mw)
          .text(e.detail);
    }
    if (auto r = rows.write(dir / "events.csv"); !r) {
      return std::unexpected(r.error());
    }
  }
  {
    CsvRows rows({
        {"stage", CsvRows::Kind::integer},
        {"shed_mw", CsvRows::Kind::real},
        {"t_first_s", CsvRows::Kind::real},
        {"t_last_s", CsvRows::Kind::real},
        {"operations", CsvRows::Kind::integer},
    });
    for (const auto& s : shed_by_stage(log)) {
      rows.integer(s.stage)
          .real(s.shed_mw)
          .real(s.t_first)
          .real(s.t_last)
          .integer(s.operations);
    }
    if (auto r = rows.write(dir / "shed_by_stage.csv"); !r) {
      return std::unexpected(r.error());
    }
  }
  FrequencyMetricsOptions opts = opts_in;
  if (opts.thresholds_hz.empty()) {
    for (const double d : {0.5, 1.0, 1.5, 2.0}) {
      opts.thresholds_hz.push_back(f_base - d);
    }
  }
  {
    std::vector<CsvRows::Column> cols {
        {"signal", CsvRows::Kind::text},
        {"f0_hz", CsvRows::Kind::real},
        {"nadir_hz", CsvRows::Kind::real},
        {"t_nadir_s", CsvRows::Kind::real},
        {"zenith_hz", CsvRows::Kind::real},
        {"t_zenith_s", CsvRows::Kind::real},
        {"rocof_hz_s", CsvRows::Kind::real},
        {"t_rocof_s", CsvRows::Kind::real},
        {"f_qss_hz", CsvRows::Kind::real},
    };
    for (const double th : opts.thresholds_hz) {
      cols.emplace_back(std::format("time_below_{}hz_s", th),
                        CsvRows::Kind::real);
    }
    CsvRows rows(std::move(cols));
    for (const auto& sig : frequency_signals(traj, f_base)) {
      auto raw = traj.series(sig.column);
      for (auto& v : raw) {
        v = (sig.a * v) + sig.b;
      }
      const auto m = frequency_metrics(sig.column, traj.t, raw, opts);
      rows.text(m.signal)
          .real(m.f0_hz)
          .real(m.nadir_hz)
          .real(m.t_nadir)
          .real(m.zenith_hz)
          .real(m.t_zenith)
          .real(m.rocof_hz_s)
          .real(m.t_rocof)
          .real(m.f_qss_hz);
      for (const double s : m.time_below_s) {
        rows.real(s);
      }
    }
    if (auto r = rows.write(dir / "frequency_metrics.csv"); !r) {
      return std::unexpected(r.error());
    }
  }
  if (probe != nullptr && !probe->samples().empty()) {
    return write_impedance_csv(dir / "impedance.csv", *probe);
  }
  return {};
}

std::expected<void, std::string> write_impedance_csv(
    const std::filesystem::path& file, const ImpedanceProbe& probe)
{
  CsvRows rows({
      {"t_s", CsvRows::Kind::real},
      {"point", CsvRows::Kind::text},
      {"devices", CsvRows::Kind::text},
      {"r_pu", CsvRows::Kind::real},
      {"x_pu", CsvRows::Kind::real},
      {"r_ohm", CsvRows::Kind::real},
      {"x_ohm", CsvRows::Kind::real},
  });
  std::vector<std::string> devices;
  for (const auto& p : probe.points()) {
    std::string d;
    for (const auto& n : p.devices) {
      d += d.empty() ? n : " " + n;
    }
    devices.push_back(std::move(d));
  }
  const auto pts = probe.points();
  for (const auto& s : probe.samples()) {
    const auto& p = pts[static_cast<std::size_t>(s.point)];
    const double zb = p.zapp.z_base_ohm;
    rows.real(s.t)
        .text(p.zapp.label)
        .text(devices[static_cast<std::size_t>(s.point)])
        .real(s.z.real())
        .real(s.z.imag())
        .real(s.z.real() * zb)
        .real(s.z.imag() * zb);
  }
  return rows.write(file);
}

}  // namespace gtopt::stab
