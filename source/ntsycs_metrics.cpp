// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      ntsycs_metrics.cpp
 * @brief     NTSyCS compliance metrics of an RMS run (post-process)
 * @date      2026-12-08
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 */

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstddef>
#include <deque>
#include <format>
#include <limits>
#include <numbers>
#include <ranges>
#include <unordered_map>
#include <utility>

#include <gtopt/csv_table_writer.hpp>
#include <gtopt_stability/frequency_metrics.hpp>
#include <gtopt_stability/models/machine_dae.hpp>
#include <gtopt_stability/models/network_dae.hpp>
#include <gtopt_stability/ntsycs_metrics.hpp>
#include <spdlog/spdlog.h>

namespace gtopt::stab
{

namespace
{

constexpr double k_inf = std::numeric_limits<double>::infinity();
constexpr double k_nan = std::numeric_limits<double>::quiet_NaN();
constexpr double k_min90 = 90.0 * 60.0;
constexpr double k_min30 = 30.0 * 60.0;

/// Art. 3-10 (NTSyCS ene-2026 pp. 39-40), at 50 Hz: (lo, hi], minimum
/// operating time of hydro, thermal, converter-based and storage units.
/// "Permanente" = inf; "Desconex. opcional / forzada" = 0.  Below 47 Hz
/// and above 53 Hz the table gives no operating time.
constexpr std::array<FrequencyBand, 11> k_bands {{
    {.lo_hz = 0.0,
     .hi_hz = 47.0,
     .hydro_s = 0.0,
     .thermal_s = 0.0,
     .ibr_s = 0.0,
     .storage_s = 0.0},
    {.lo_hz = 47.0,
     .hi_hz = 47.5,
     .hydro_s = 5.0,
     .thermal_s = 0.0,
     .ibr_s = 0.0,
     .storage_s = 0.0},
    {.lo_hz = 47.5,
     .hi_hz = 48.0,
     .hydro_s = k_min30,
     .thermal_s = k_min30,
     .ibr_s = k_min30,
     .storage_s = k_min30},
    {.lo_hz = 48.0,
     .hi_hz = 49.0,
     .hydro_s = k_min90,
     .thermal_s = k_min90,
     .ibr_s = k_min90,
     .storage_s = k_min90},
    {.lo_hz = 49.0,
     .hi_hz = 50.0,
     .hydro_s = k_inf,
     .thermal_s = k_inf,
     .ibr_s = k_inf,
     .storage_s = k_inf},
    {.lo_hz = 50.0,
     .hi_hz = 51.0,
     .hydro_s = k_inf,
     .thermal_s = k_inf,
     .ibr_s = k_inf,
     .storage_s = k_inf},
    {.lo_hz = 51.0,
     .hi_hz = 51.5,
     .hydro_s = k_min90,
     .thermal_s = k_min90,
     .ibr_s = k_min90,
     .storage_s = k_min90},
    {.lo_hz = 51.5,
     .hi_hz = 52.0,
     .hydro_s = 90.0,
     .thermal_s = 5.0,
     .ibr_s = 0.0,
     .storage_s = 0.0},
    {.lo_hz = 52.0,
     .hi_hz = 52.5,
     .hydro_s = 15.0,
     .thermal_s = 0.0,
     .ibr_s = 0.0,
     .storage_s = 0.0},
    {.lo_hz = 52.5,
     .hi_hz = 53.0,
     .hydro_s = 5.0,
     .thermal_s = 0.0,
     .ibr_s = 0.0,
     .storage_s = 0.0},
    {.lo_hz = 53.0,
     .hi_hz = 1000.0,
     .hydro_s = 0.0,
     .thermal_s = 0.0,
     .ibr_s = 0.0,
     .storage_s = 0.0},
}};

/// Linear interpolation of (t, x) at tq (clamped to the ends).
double nm_at(std::span<const double> t, std::span<const double> x, double tq)
{
  if (tq <= t.front()) {
    return x.front();
  }
  if (tq >= t.back()) {
    return x.back();
  }
  const auto it = std::ranges::upper_bound(t, tq);
  const auto k = static_cast<std::size_t>(it - t.begin());
  const double s = (tq - t[k - 1]) / (t[k] - t[k - 1]);
  return ((1.0 - s) * x[k - 1]) + (s * x[k]);
}

struct NmExtremum
{
  double t {0.0};
  double x {0.0};
  bool max {true};
};

/// Consecutive extrema of one kind: keep the most extreme.
void nm_collapse(std::vector<NmExtremum>& ex)
{
  std::vector<NmExtremum> out;
  out.reserve(ex.size());
  for (const auto& e : ex) {
    if (!out.empty() && out.back().max == e.max) {
      if (e.max ? e.x > out.back().x : e.x < out.back().x) {
        out.back() = e;
      }
      continue;
    }
    out.push_back(e);
  }
  ex = std::move(out);
}

std::string nm_fmt_band(double lo, double hi)
{
  return std::format("({:.2f}, {:.2f}] Hz", lo, hi);
}

/// A row whose value is not a number was not measured.
[[nodiscard]] Verdict nm_verdict(double value, double margin)
{
  if (!std::isfinite(value) || std::isnan(margin)) {
    return Verdict::not_evaluated;
  }
  return margin < 0.0 ? Verdict::fail : Verdict::pass;
}

/// The run does not measure this row (why: `detail`).
void nm_not_evaluated(NtsycsRow& row, std::string_view why)
{
  row.verdict = Verdict::not_evaluated;
  row.margin = k_nan;
  row.detail += std::format("{}{}", row.detail.empty() ? "" : "; ", why);
}

NtsycsRow nm_row(std::string criterion,
                 std::string article,
                 std::string element,
                 double value,
                 double limit,
                 bool upper,
                 std::string unit,
                 double t,
                 std::string detail = {})
{
  const double margin = upper ? limit - value : value - limit;
  return NtsycsRow {
      .criterion = std::move(criterion),
      .article = std::move(article),
      .element = std::move(element),
      .value = value,
      .limit = limit,
      .margin = margin,
      .unit = std::move(unit),
      .verdict = nm_verdict(value, margin),
      .t = t,
      .detail = std::move(detail),
  };
}

}  // namespace

std::optional<AngleReference> parse_angle_reference(std::string_view s) noexcept
{
  if (s == "machine") {
    return AngleReference::machine;
  }
  if (s == "coi") {
    return AngleReference::coi;
  }
  return std::nullopt;
}

std::optional<FrequencyTechnology> parse_frequency_technology(
    std::string_view s) noexcept
{
  if (s == "all") {
    return FrequencyTechnology::all;
  }
  if (s == "hydro") {
    return FrequencyTechnology::hydro;
  }
  if (s == "thermal") {
    return FrequencyTechnology::thermal;
  }
  if (s == "ibr") {
    return FrequencyTechnology::ibr;
  }
  if (s == "storage") {
    return FrequencyTechnology::storage;
  }
  return std::nullopt;
}

std::optional<FrequencySignals> parse_frequency_signals(
    std::string_view s) noexcept
{
  if (s == "coi") {
    return FrequencySignals::coi;
  }
  if (s == "all") {
    return FrequencySignals::all;
  }
  return std::nullopt;
}

std::expected<NtsycsOptions, std::string> ntsycs_options(
    const DynamicOptions& o)
{
  NtsycsOptions n;
  n.enabled = o.ntsycs.value_or(false);
  n.v_min_pu = o.ntsycs_v_min_pu.value_or(n.v_min_pu);
  n.v_min_delay_s = o.ntsycs_v_min_delay_s.value_or(n.v_min_delay_s);
  n.v_low_pu = o.ntsycs_v_low_pu.value_or(n.v_low_pu);
  n.v_low_max_s = o.ntsycs_v_low_max_s.value_or(n.v_low_max_s);
  n.v_band = o.ntsycs_v_band.value_or(n.v_band);
  n.v_settle_s = o.ntsycs_v_settle_s.value_or(n.v_settle_s);
  n.bus_kv_min = o.ntsycs_bus_kv_min.value_or(n.bus_kv_min);
  n.zeta_min = o.ntsycs_zeta_min.value_or(n.zeta_min);
  if (o.ntsycs_damping_line) {
    n.damping_line = static_cast<Uid>(*o.ntsycs_damping_line);
  }
  n.damping_hops =
      static_cast<int>(o.ntsycs_damping_hops.value_or(n.damping_hops));
  n.angle_max_deg = o.ntsycs_angle_max_deg.value_or(n.angle_max_deg);
  if (o.ntsycs_angle_reference) {
    const auto r = parse_angle_reference(*o.ntsycs_angle_reference);
    if (!r) {
      return std::unexpected(
          std::format("options.ntsycs_angle_reference '{}': expected "
                      "machine or coi",
                      *o.ntsycs_angle_reference));
    }
    n.angle_reference = *r;
  }
  if (o.ntsycs_f_technology) {
    const auto r = parse_frequency_technology(*o.ntsycs_f_technology);
    if (!r) {
      return std::unexpected(
          std::format("options.ntsycs_f_technology '{}': expected all, "
                      "hydro, thermal, ibr or storage",
                      *o.ntsycs_f_technology));
    }
    n.technology = *r;
  }
  if (o.ntsycs_f_signals) {
    const auto r = parse_frequency_signals(*o.ntsycs_f_signals);
    if (!r) {
      return std::unexpected(
          std::format("options.ntsycs_f_signals '{}': expected coi or all",
                      *o.ntsycs_f_signals));
    }
    n.frequency_signals = *r;
  }
  n.f_min_hz = o.ntsycs_f_min_hz.value_or(n.f_min_hz);
  n.f_min_max_s = o.ntsycs_f_min_max_s.value_or(n.f_min_max_s);
  n.t_contingency = o.ntsycs_t_contingency;
  n.t_clear = o.ntsycs_t_clear;
  return n;
}

double ntsycs_zeta(double ratio) noexcept
{
  if (!(ratio > 0.0)) {
    return 1.0;  // decays to nothing within a period
  }
  const double l = std::log(ratio);
  const double two_pi = 2.0 * std::numbers::pi;
  return -l / (two_pi * std::sqrt(1.0 + ((l * l) / (two_pi * two_pi))));
}

DampingEstimate damping_from_peaks(std::span<const double> t,
                                   std::span<const double> x,
                                   double t_start,
                                   double noise_share,
                                   double min_swing)
{
  DampingEstimate d;
  const std::size_t n = std::min(t.size(), x.size());
  if (n < 3) {
    return d;
  }
  std::vector<NmExtremum> ex;
  for (std::size_t k = 1; k + 1 < n; ++k) {
    if (t[k - 1] < t_start) {
      continue;  // an extremum needs both neighbours from t_start on
    }
    const bool mx = x[k] >= x[k - 1] && x[k] > x[k + 1];
    const bool mn = x[k] <= x[k - 1] && x[k] < x[k + 1];
    if (!mx && !mn) {
      continue;
    }
    // parabola through the three samples: the extremum between them
    const double h1 = t[k] - t[k - 1];
    const double h2 = t[k + 1] - t[k];
    NmExtremum e {.t = t[k], .x = x[k], .max = mx};
    if (h1 > 0.0 && h2 > 0.0) {
      const double d0 = (x[k - 1] - x[k]) / h1;
      const double d2 = (x[k + 1] - x[k]) / h2;
      const double c = (d2 + d0) / (h1 + h2);
      const double b = d2 - (c * h2);
      if (c != 0.0) {
        const double s = std::clamp(-b / (2.0 * c), -h1, h2);
        e.t = t[k] + s;
        e.x = x[k] + (b * s) + (c * s * s);
      }
    }
    ex.push_back(e);
  }
  nm_collapse(ex);
  // swings below noise_share of the largest one are not oscillations
  for (;;) {
    if (ex.size() < 2) {
      break;
    }
    double big = 0.0;
    double small = k_inf;
    std::size_t js = 0;
    for (std::size_t j = 0; j + 1 < ex.size(); ++j) {
      const double s = std::abs(ex[j + 1].x - ex[j].x);
      big = std::max(big, s);
      if (s < small) {
        small = s;
        js = j;
      }
    }
    if (!(small < noise_share * big)) {
      break;
    }
    // drop the small swing's two ends (one at a border)
    if (js == 0) {
      ex.erase(ex.begin());
    } else if (js + 2 == ex.size()) {
      ex.pop_back();
    } else {
      ex.erase(ex.begin() + static_cast<std::ptrdiff_t>(js),
               ex.begin() + static_cast<std::ptrdiff_t>(js + 2));
    }
    nm_collapse(ex);
  }
  // one period: swing j (ext j -> j+1) and swing j+2 (ext j+2 -> j+3)
  bool first = true;
  for (std::size_t j = 0; j + 3 < ex.size(); ++j) {
    const double s1 = std::abs(ex[j + 1].x - ex[j].x);
    const double s2 = std::abs(ex[j + 3].x - ex[j + 2].x);
    if (s1 < min_swing || s2 < min_swing) {
      break;
    }
    const double p1 = ex[j + 2].t - ex[j].t;
    const double p2 = ex[j + 3].t - ex[j + 1].t;
    // a regular cycle: the two half-period-shifted periods agree
    // a regular cycle: the two half-period-shifted periods agree and the
    // three swings decay geometrically (s_mid² = s1·s2 for a damped
    // sinusoid), which rejects a clipped or kinked first half-cycle
    const double sm = std::abs(ex[j + 2].x - ex[j + 1].x);
    const bool regular = p1 > 0.0 && p2 > 0.0
        && std::abs((p1 / p2) - 1.0) <= 0.25
        && std::abs(((sm * sm) / (s1 * s2)) - 1.0) <= 0.3;
    if (!regular) {
      if (first) {
        ++d.skipped;
      }
      continue;
    }
    const double z = ntsycs_zeta(s2 / s1);
    if (first) {
      first = false;
      d.oscillating = true;
      d.zeta = z;
      d.zeta_min = z;
      d.a1 = 0.5 * s1;
      d.a2 = 0.5 * s2;
      d.t_a1 = ex[j].t;
      d.period_s = 0.5 * (p1 + p2);
    }
    d.zeta_min = std::min(d.zeta_min, z);
    ++d.pairs;
  }
  return d;
}

VoltageRecovery voltage_recovery(std::span<const double> t,
                                 std::span<const double> v,
                                 double t_contingency,
                                 double t_clear,
                                 const NtsycsOptions& o)
{
  VoltageRecovery r;
  const std::size_t n = std::min(t.size(), v.size());
  if (n == 0) {
    return r;
  }
  r.low_open = t[n - 1] <= t_clear || v[n - 1] < o.v_low_pu;
  // (1) floor from the clearing delay on
  const double ta = t_clear + o.v_min_delay_s;
  if (ta <= t[n - 1]) {
    r.v_min_after = nm_at(t, v, ta);
    r.t_v_min = ta;
    for (std::size_t k = 0; k < n; ++k) {
      if (t[k] > ta && v[k] < r.v_min_after) {
        r.v_min_after = v[k];
        r.t_v_min = t[k];
      }
    }
  }
  // (2) the longest contiguous stay below v_low after the clearing
  {
    const double th = o.v_low_pu;
    double run = 0.0;
    double run_start = 0.0;
    for (std::size_t k = 1; k < n; ++k) {
      double a = t[k - 1];
      const double b = t[k];
      if (b <= t_clear) {
        continue;
      }
      double va = v[k - 1];
      const double vb = v[k];
      if (a < t_clear) {
        va = nm_at(t, v, t_clear);
        a = t_clear;
      }
      const double dt = b - a;
      if (va < th && vb < th) {
        if (run == 0.0) {
          run_start = a;
        }
        run += dt;
      } else if (va < th) {  // leaves the region
        if (run == 0.0) {
          run_start = a;
        }
        run += dt * (th - va) / (vb - va);
        if (run > r.low_max_s) {
          r.low_max_s = run;
          r.t_low_start = run_start;
        }
        run = 0.0;
      } else if (vb < th) {  // enters it
        const double s = (th - va) / (vb - va);
        run = dt * (1.0 - s);
        run_start = a + (s * dt);
      }
    }
    if (run > r.low_max_s) {
      r.low_max_s = run;
      r.t_low_start = run_start;
    }
  }
  // (3) the final value and the settling into ±band of it
  {
    const double tw = t[n - 1] - o.v_final_window_s;
    double sum = 0.0;
    int cnt = 0;
    for (std::size_t k = 0; k < n; ++k) {
      if (t[k] >= tw) {
        sum += v[k];
        ++cnt;
      }
    }
    r.v_final = cnt > 0 ? sum / cnt : v[n - 1];
    const double band = o.v_band * std::abs(r.v_final);
    double t_out = t_contingency;
    for (std::size_t k = 1; k < n; ++k) {
      if (t[k] <= t_contingency) {
        continue;
      }
      const double ea = std::abs(v[k - 1] - r.v_final) - band;
      const double eb = std::abs(v[k] - r.v_final) - band;
      if (eb > 0.0) {
        t_out = t[k];
      } else if (ea > 0.0) {  // re-enters between the two samples
        t_out = t[k - 1] + ((t[k] - t[k - 1]) * ea / (ea - eb));
      }
    }
    r.settle_s = std::max(0.0, t_out - t_contingency);
    r.settled = t_out < tw;
  }
  return r;
}

double time_in_range(std::span<const double> t,
                     std::span<const double> x,
                     double t0,
                     double lo,
                     double hi)
{
  const std::size_t n = std::min(t.size(), x.size());
  double total = 0.0;
  for (std::size_t k = 1; k < n; ++k) {
    double a = t[k - 1];
    const double b = t[k];
    if (b <= t0) {
      continue;
    }
    double xa = x[k - 1];
    const double xb = x[k];
    if (a < t0) {
      xa = nm_at(t, x, t0);
      a = t0;
    }
    const double dt = b - a;
    if (xa == xb) {
      if (xa >= lo && xa <= hi) {
        total += dt;
      }
      continue;
    }
    double s0 = (lo - xa) / (xb - xa);
    double s1 = (hi - xa) / (xb - xa);
    if (s0 > s1) {
      std::swap(s0, s1);
    }
    const double len = std::min(s1, 1.0) - std::max(s0, 0.0);
    if (len > 0.0) {
      total += len * dt;
    }
  }
  return total;
}

double FrequencyBand::allowed_s(FrequencyTechnology tech) const noexcept
{
  switch (tech) {
    case FrequencyTechnology::hydro:
      return hydro_s;
    case FrequencyTechnology::thermal:
      return thermal_s;
    case FrequencyTechnology::ibr:
      return ibr_s;
    case FrequencyTechnology::storage:
      return storage_s;
    case FrequencyTechnology::all:
      break;
  }
  return std::min({hydro_s, thermal_s, ibr_s, storage_s});
}

std::span<const FrequencyBand> ntsycs_frequency_bands() noexcept
{
  return k_bands;
}

CoiAngles coi_angles(std::span<const double> t,
                     std::span<const CoiMachine> machines,
                     double min_hs_share)
{
  CoiAngles c;
  const std::size_t n = t.size();
  c.delta_coi.assign(n, k_nan);
  c.dw_coi.assign(n, k_nan);
  for (std::size_t s = 0; s < n; ++s) {
    double w = 0.0;
    double sd = 0.0;
    double sw = 0.0;
    bool have_dw = true;
    for (const auto& m : machines) {
      if (m.hs <= 0.0 || t[s] > m.t_out || s >= m.delta.size()) {
        continue;
      }
      w += m.hs;
      sd += m.hs * m.delta[s];
      if (s < m.dw.size()) {
        sw += m.hs * m.dw[s];
      } else {
        have_dw = false;
      }
    }
    if (w > 0.0) {
      c.delta_coi[s] = sd / w;
      c.dw_coi[s] = have_dw ? sw / w : k_nan;
    }
  }
  double hs_max = 0.0;
  for (const auto& m : machines) {
    hs_max = std::max(hs_max, m.hs);
  }
  double best = k_inf;
  for (std::size_t i = 0; i < machines.size() && n > 0; ++i) {
    const auto& m = machines[i];
    if (m.hs <= 0.0 || m.hs < min_hs_share * hs_max || m.delta.empty()) {
      continue;
    }
    const double d = std::abs(m.delta[0] - c.delta_coi[0]);
    if (d < best) {
      best = d;
      c.representative = static_cast<int>(i);
    }
  }
  return c;
}

Verdict NtsycsReport::verdict() const noexcept
{
  if (rows.empty()) {
    return Verdict::not_evaluated;
  }
  auto v = Verdict::pass;
  for (const auto& r : rows) {
    v = combined(v, r.verdict);
  }
  return v;
}

namespace
{

/// Contingency and clearing instants from the case's events.
std::pair<double, double> nm_instants(const DynamicSystem& dyn,
                                      const NtsycsOptions& o)
{
  double t_c = k_inf;
  double t_fault = k_inf;
  for (const auto& e : dyn.event_array) {
    if (e.type == "reference_change") {
      continue;
    }
    t_c = std::min(t_c, e.time);
    if (e.type == "bus_fault" || e.type == "line_fault") {
      t_fault = std::min(t_fault, e.time);
    }
  }
  if (!std::isfinite(t_c)) {
    t_c = 0.0;
  }
  double t_clr = -k_inf;
  for (const auto& e : dyn.event_array) {
    if (e.type == "clear_fault") {
      t_clr = std::max(t_clr, e.time);
    }
  }
  if (!std::isfinite(t_clr) && std::isfinite(t_fault)) {
    for (const auto& e : dyn.event_array) {
      if ((e.type == "line_trip" || e.type == "pole_open") && e.time >= t_fault)
      {
        t_clr = std::max(t_clr, e.time);
      }
    }
  }
  if (!std::isfinite(t_clr)) {
    t_clr = t_c;
  }
  return {o.t_contingency.value_or(t_c), o.t_clear.value_or(t_clr)};
}

/// `a` is worse than `b`: by the verdict (fail, not_evaluated, pass), then
/// by the margin.
[[nodiscard]] bool nm_worse(const NtsycsRow& a, const NtsycsRow& b)
{
  return a.verdict == b.verdict ? a.margin < b.margin : b.verdict < a.verdict;
}

/// Every criterion and its articles.
constexpr auto k_criteria =
    std::to_array<std::pair<std::string_view, std::string_view>>({
        {"voltage_min", "5-34"},
        {"voltage_low_time", "5-34"},
        {"voltage_settling", "5-34"},
        {"damping", "5-38/5-39"},
        {"rotor_angle", "5-43"},
        {"frequency_band", "3-10/5-37"},
        {"frequency_min", "5-35"},
    });

/// A not_evaluated row for every criterion that has none.
void nm_add_missing(NtsycsReport& rep)
{
  for (const auto& [criterion, article] : k_criteria) {
    if (!std::ranges::contains(rep.rows, criterion, &NtsycsRow::criterion)) {
      rep.rows.push_back(NtsycsRow {
          .criterion = std::string {criterion},
          .article = std::string {article},
          .element = "-",
          .value = k_nan,
          .limit = k_nan,
          .margin = k_nan,
          .verdict = Verdict::not_evaluated,
          .t = rep.t_end,
          .detail = "nothing to measure in this run",
      });
    }
  }
}

/// The worst row of each criterion, in first-seen order.
std::vector<NtsycsRow> nm_summary(const std::vector<NtsycsRow>& rows)
{
  std::vector<NtsycsRow> out;
  for (const auto& r : rows) {
    const auto it = std::ranges::find(out, r.criterion, &NtsycsRow::criterion);
    if (it == out.end()) {
      out.push_back(r);
    } else if (nm_worse(r, *it)) {
      *it = r;
    }
  }
  return out;
}

}  // namespace

std::expected<NtsycsReport, std::string> evaluate_ntsycs(
    const Simulation& sim,
    const NetworkCase& net,
    const DynamicSystem& dyn,
    const Trajectory& traj,
    const NtsycsOptions& o)
{
  const auto& prob = sim.problem();
  const auto& vars = prob.vars();
  if (traj.t.size() < 2 || traj.names.size() != vars.size()) {
    return std::unexpected(
        "ntsycs: needs the run's full trajectory (every unknown, at least "
        "two samples)");
  }
  NtsycsReport rep;
  std::tie(rep.t_contingency, rep.t_clear) = nm_instants(dyn, o);
  rep.t_end = traj.t.back();
  const auto& t = traj.t;
  const std::size_t ns = t.size();
  const auto series = [&](std::size_t pos)
  {
    std::vector<double> out(ns);
    for (std::size_t s = 0; s < ns; ++s) {
      out[s] = traj.z[s][pos];
    }
    return out;
  };
  const double f_base = net.options.fbase();
  const double s_base = net.options.sbase();
  const double f_scale = f_base / 50.0;

  // ---- (a) Art. 5-34: voltage recovery per bus ----------------------
  int skipped_dead = 0;
  int low_before = 0;
  for (std::size_t b = 0; b < sim.bus_uids().size(); ++b) {
    const auto& bus = net.bus_array[b];
    if (o.bus_kv_min > 0.0 && bus.voltage && *bus.voltage < o.bus_kv_min) {
      continue;
    }
    const auto [vr, vi] = sim.bus_vars(static_cast<int>(b));
    std::vector<double> v(ns);
    for (std::size_t s = 0; s < ns; ++s) {
      v[s] = std::hypot(traj.z[s][vr.pos()], traj.z[s][vi.pos()]);
    }
    const auto r = voltage_recovery(t, v, rep.t_contingency, rep.t_clear, o);
    if (!sim.topology().bus_energised(static_cast<int>(b)) || r.v_final < 0.05)
    {
      ++skipped_dead;
      continue;
    }
    const std::string& name = bus.name;
    if (std::isfinite(r.v_min_after)) {
      rep.rows.push_back(
          nm_row("voltage_min",
                 "5-34",
                 name,
                 r.v_min_after,
                 o.v_min_pu,
                 /*upper=*/false,
                 "p.u.",
                 r.t_v_min,
                 std::format("from t_clear + {:.3f} s", o.v_min_delay_s)));
    }
    // a bus already below v_low before the contingency: the operating
    // point's, not the recovery's (stated, the verdict stays)
    const double v_pre = nm_at(t, v, rep.t_contingency);
    std::string low_detail = std::format("|V| < {:.2f} p.u.", o.v_low_pu);
    if (v_pre < o.v_low_pu) {
      low_detail += std::format(
          "; {:.4f} p.u. before the contingency (operating point)", v_pre);
      ++low_before;
    }
    auto low = nm_row("voltage_low_time",
                      "5-34",
                      name,
                      r.low_max_s,
                      o.v_low_max_s,
                      /*upper=*/true,
                      "s",
                      r.t_low_start,
                      std::move(low_detail));
    if (low.verdict == Verdict::pass && r.low_open) {
      nm_not_evaluated(low, "the run ends before the limit can be judged");
    }
    rep.rows.push_back(std::move(low));
    auto settle = nm_row(
        "voltage_settling",
        "5-34",
        name,
        r.settle_s,
        o.v_settle_s,
        /*upper=*/true,
        "s",
        rep.t_contingency + r.settle_s,
        std::format(
            "±{:.0f} % of V_final {:.4f} p.u.", 100.0 * o.v_band, r.v_final));
    const bool window_run = rep.t_end - rep.t_contingency >= o.v_settle_s;
    if (!r.settled && window_run) {
      settle.verdict = Verdict::fail;
      settle.margin = std::min(settle.margin, 0.0);
      settle.detail += "; not settled at the end of the run";
    } else if (!r.settled || rep.t_end <= rep.t_contingency) {
      nm_not_evaluated(settle, "not settled when the run ends");
    }
    if (!window_run) {
      settle.detail +=
          std::format("; run ends {:.2f} s after the contingency (< {:.0f} s)",
                      rep.t_end - rep.t_contingency,
                      o.v_settle_s);
    }
    rep.rows.push_back(std::move(settle));
  }
  if (low_before > 0) {
    rep.notes.push_back(std::format(
        "voltage: {} bus(es) below {:.2f} p.u. before the contingency (the "
        "operating point, not the recovery)",
        low_before,
        o.v_low_pu));
  }
  if (skipped_dead > 0) {
    rep.notes.push_back(
        std::format("voltage: {} de-energised bus(es) skipped", skipped_dead));
  }
  if (rep.t_end - rep.t_contingency < o.v_settle_s) {
    rep.notes.push_back(std::format(
        "voltage settling: the run ends {:.2f} s after the contingency, "
        "the {:.0f} s window of Art. 5-34 is not covered (final value = "
        "the mean of the last {:.2f} s)",
        rep.t_end - rep.t_contingency,
        o.v_settle_s,
        o.v_final_window_s));
  }

  // ---- (b) Art. 5-38 / 5-39: damping on the line's P ----------------
  {
    const auto& nw = sim.network();
    const auto nl = static_cast<int>(nw.num_branches());
    const auto line_p = [&](int k)
    {
      std::vector<double> p(ns);
      for (std::size_t s = 0; s < ns; ++s) {
        const auto e = nw.branch_end(k, /*from=*/true, traj.z[s]);
        p[s] = (e.v * std::conj(e.i)).real() * s_base;
      }
      return p;
    };
    int chosen = -1;
    std::string how;
    if (o.damping_line) {
      for (int k = 0; k < nl; ++k) {
        if (net.line_array[static_cast<std::size_t>(k)].uid == *o.damping_line)
        {
          chosen = k;
        }
      }
      if (chosen < 0) {
        return std::unexpected(std::format(
            "ntsycs: damping line uid {} not in the case", *o.damping_line));
      }
      how = "named line";
    } else {
      // contingency buses: fault / step buses, tripped line ends,
      // tripped generators' buses
      const auto nb = static_cast<int>(sim.bus_uids().size());
      std::vector<int> dist(static_cast<std::size_t>(nb), -1);
      std::deque<int> q;
      const auto seed = [&](int b)
      {
        if (b >= 0 && b < nb && dist[static_cast<std::size_t>(b)] < 0) {
          dist[static_cast<std::size_t>(b)] = 0;
          q.push_back(b);
        }
      };
      const auto bus_index = [&](Uid u)
      {
        const auto it = std::ranges::find(sim.bus_uids(), u);
        return it == sim.bus_uids().end()
            ? -1
            : static_cast<int>(it - sim.bus_uids().begin());
      };
      for (const auto& e : dyn.event_array) {
        if (e.type == "reference_change") {
          continue;
        }
        if (e.bus) {
          seed(bus_index(static_cast<Uid>(*e.bus)));
        }
        if (e.line) {
          for (int k = 0; k < nl; ++k) {
            if (net.line_array[static_cast<std::size_t>(k)].uid
                == static_cast<Uid>(*e.line))
            {
              seed(nw.branch(k).from);
              seed(nw.branch(k).to);
            }
          }
        }
        if (e.generator) {
          const auto gu = sim.generator_uids();
          const auto it = std::ranges::find(gu, static_cast<Uid>(*e.generator));
          if (it != gu.end()) {
            seed(sim.topology().generator_bus(
                static_cast<int>(it - gu.begin())));
          }
        }
      }
      // breadth-first distance over the lines in service at the end
      while (!q.empty()) {
        const int b = q.front();
        q.pop_front();
        for (int k = 0; k < nl; ++k) {
          const auto& br = nw.branch(k);
          if (!br.active) {
            continue;
          }
          int other = -1;
          if (br.from == b) {
            other = br.to;
          } else if (br.to == b) {
            other = br.from;
          }
          if (other >= 0 && dist[static_cast<std::size_t>(other)] < 0) {
            dist[static_cast<std::size_t>(other)] =
                dist[static_cast<std::size_t>(b)] + 1;
            q.push_back(other);
          }
        }
      }
      // mean |P| after the clearing ranks the candidates
      const auto mean_abs_p = [&](const std::vector<double>& p)
      {
        double sum = 0.0;
        int cnt = 0;
        for (std::size_t s = 0; s < ns; ++s) {
          if (t[s] >= rep.t_clear) {
            sum += std::abs(p[s]);
            ++cnt;
          }
        }
        return cnt > 0 ? sum / cnt : 0.0;
      };
      const bool seeded =
          std::ranges::any_of(dist, [](int d) { return d == 0; });
      for (int hops = std::max(1, o.damping_hops); chosen < 0 && hops <= nb;
           ++hops)
      {
        double best = -1.0;
        for (int k = 0; k < nl; ++k) {
          const auto& br = nw.branch(k);
          if (!br.active) {
            continue;
          }
          const int da = dist[static_cast<std::size_t>(br.from)];
          const int db = dist[static_cast<std::size_t>(br.to)];
          const int d = std::min(da < 0 ? nb : da, db < 0 ? nb : db);
          if (seeded && d > hops - 1) {
            continue;
          }
          const double m = mean_abs_p(line_p(k));
          if (m > best) {
            best = m;
            chosen = k;
          }
        }
        how = seeded ? std::format(
                           "most loaded within {} bus(es) of the "
                           "contingency",
                           hops)
                     : std::string {"most loaded line (no contingency bus)"};
      }
    }
    if (chosen >= 0) {
      const auto p = line_p(chosen);
      const auto d = damping_from_peaks(
          t, p, rep.t_clear, o.damping_noise, o.damping_min_swing_mw);
      const auto& ln = net.line_array[static_cast<std::size_t>(chosen)].name;
      if (d.oscillating) {
        rep.rows.push_back(
            nm_row("damping",
                   "5-38/5-39",
                   ln,
                   100.0 * d.zeta,
                   100.0 * o.zeta_min,
                   /*upper=*/false,
                   "%",
                   d.t_a1,
                   std::format("{}; A1 {:.3f} MW, A2 {:.3f} MW, f {:.3f} Hz, "
                               "pairs {} (min zeta {:.2f} %), skipped {}",
                               how,
                               d.a1,
                               d.a2,
                               d.period_s > 0.0 ? 1.0 / d.period_s : 0.0,
                               d.pairs,
                               100.0 * d.zeta_min,
                               d.skipped)));
      } else {
        auto row = nm_row("damping",
                          "5-38/5-39",
                          ln,
                          k_nan,
                          100.0 * o.zeta_min,
                          /*upper=*/false,
                          "%",
                          rep.t_clear,
                          how + "; no full oscillation cycle measured");
        if (d.skipped > 0) {
          row.detail +=
              std::format(", {} irregular cycle(s) skipped", d.skipped);
        }
        rep.rows.push_back(std::move(row));
        rep.notes.push_back(
            std::format("damping: not evaluated, line '{}' shows no measurable "
                        "oscillation (no regular A1/A2 pair above {:.3g} MW)",
                        ln,
                        o.damping_min_swing_mw));
      }
    } else {
      rep.notes.emplace_back("damping: no line in service to measure");
    }
  }

  // ---- (c) Art. 5-43 and (d) Art. 3-10: machines -------------------
  std::vector<CoiMachine> machines;
  {
    const auto& topo = sim.topology();
    std::unordered_map<std::string, double> trip;
    for (const auto& e : topo.events()) {
      if (e.action == "trip_generator") {
        auto [it, fresh] = trip.try_emplace(e.target, e.t);
        if (!fresh) {
          it->second = std::min(it->second, e.t);
        }
      }
    }
    for (int g = 0; g < topo.num_generators(); ++g) {
      const auto* m = topo.generator_machine(g);
      if (m == nullptr) {
        continue;
      }
      CoiMachine c {
          .name = m->name(),
          .hs = m->h() * m->mbase(),
          .delta = series(m->var_delta().pos()),
          .dw = series(m->var_dw().pos()),
      };
      if (const auto it = trip.find(topo.generator_name(g)); it != trip.end()) {
        c.t_out = it->second;
      }
      machines.push_back(std::move(c));
    }
  }
  const auto coi = coi_angles(t, machines, o.angle_ref_min_hs_share);
  if (!machines.empty() && coi.representative >= 0) {
    const auto& ref = machines[static_cast<std::size_t>(coi.representative)];
    const bool use_coi = o.angle_reference == AngleReference::coi;
    const std::string ref_name = use_coi ? std::string {"COI"} : ref.name;
    for (std::size_t i = 0; i < machines.size(); ++i) {
      const auto& m = machines[i];
      if (!use_coi && std::cmp_equal(i, coi.representative)) {
        continue;
      }
      bool sampled = false;
      double worst = 0.0;
      double t_worst = rep.t_contingency;
      double worst_coi = 0.0;
      for (std::size_t s = 0; s < ns; ++s) {
        if (t[s] < rep.t_contingency || t[s] > m.t_out || t[s] > ref.t_out) {
          continue;
        }
        sampled = true;
        const double dc =
            std::abs(m.delta[s] - coi.delta_coi[s]) * 180.0 / std::numbers::pi;
        const double d = use_coi
            ? dc
            : std::abs(m.delta[s] - ref.delta[s]) * 180.0 / std::numbers::pi;
        worst_coi = std::max(worst_coi, dc);
        if (d > worst) {
          worst = d;
          t_worst = t[s];
        }
      }
      auto row =
          nm_row("rotor_angle",
                 "5-43",
                 m.name,
                 worst,
                 o.angle_max_deg,
                 /*upper=*/true,
                 "deg",
                 t_worst,
                 std::format("vs {}; max |delta - delta_COI| {:.2f} deg{}",
                             ref_name,
                             worst_coi,
                             std::isfinite(m.t_out)
                                 ? std::format("; tripped at {:.3f} s", m.t_out)
                                 : std::string {}));
      if (!sampled) {
        nm_not_evaluated(row, "no sample after the contingency");
      }
      rep.rows.push_back(std::move(row));
    }
    if (!use_coi && ref.t_out < rep.t_end) {
      rep.notes.push_back(std::format(
          "rotor angle: the representative machine {} tripped at {:.3f} s; "
          "angles measured until then",
          ref.name,
          ref.t_out));
    }
  } else {
    rep.notes.emplace_back("rotor angle: no synchronous machine with inertia");
  }

  // frequency signals: the COI speed, then (all) meters and machines
  std::vector<std::pair<std::string, std::vector<double>>> fsig;
  if (!machines.empty()
      && std::ranges::none_of(coi.dw_coi,
                              [](double x) { return std::isnan(x); }))
  {
    std::vector<double> f(ns);
    for (std::size_t s = 0; s < ns; ++s) {
      f[s] = f_base * (1.0 + coi.dw_coi[s]);
    }
    fsig.emplace_back("COI", std::move(f));
  }
  if (o.frequency_signals == FrequencySignals::all || fsig.empty()) {
    for (const auto& sig : frequency_signals(traj, f_base)) {
      auto raw = traj.series(sig.column);
      for (auto& x : raw) {
        x = (sig.a * x) + sig.b;
      }
      fsig.emplace_back(sig.column, std::move(raw));
    }
  }
  for (const auto& [name, f] : fsig) {
    // a signal needs numbers, and some of them after the contingency
    bool measured = false;
    for (std::size_t s = 0; s < ns; ++s) {
      if (t[s] < rep.t_contingency) {
        continue;
      }
      measured = std::isfinite(f[s]);
      if (!measured) {
        break;
      }
    }
    if (!measured) {
      for (const auto& [criterion, article] :
           {std::pair {"frequency_band", "3-10/5-37"},
            std::pair {"frequency_min", "5-35"}})
      {
        rep.rows.push_back(nm_row(criterion,
                                  article,
                                  name,
                                  k_nan,
                                  k_nan,
                                  /*upper=*/false,
                                  "Hz",
                                  rep.t_contingency,
                                  "no valid sample after the contingency"));
      }
      continue;
    }
    bool any = false;
    for (const auto& band : ntsycs_frequency_bands()) {
      const double lo = band.lo_hz * f_scale;
      const double hi = band.hi_hz * f_scale;
      const double allowed = band.allowed_s(o.technology);
      if (std::isinf(allowed)) {
        continue;  // permanent operation
      }
      const double tin = time_in_range(t, f, rep.t_contingency, lo, hi);
      if (!(tin > 0.0)) {
        continue;
      }
      any = true;
      rep.rows.push_back(nm_row("frequency_band",
                                "3-10/5-37",
                                name,
                                tin,
                                allowed,
                                /*upper=*/true,
                                "s",
                                rep.t_contingency,
                                nm_fmt_band(lo, hi)));
    }
    if (!any) {
      rep.rows.push_back(
          nm_row("frequency_band",
                 "3-10/5-37",
                 name,
                 0.0,
                 k_inf,
                 /*upper=*/true,
                 "s",
                 rep.t_contingency,
                 std::format("inside the permanent range ({:.2f}, {:.2f}] Hz",
                             49.0 * f_scale,
                             51.0 * f_scale)));
    }
    // Art. 5-35: the minimum frequency
    double nadir = k_inf;
    double t_nadir = rep.t_contingency;
    for (std::size_t s = 0; s < ns; ++s) {
      if (t[s] >= rep.t_contingency && f[s] < nadir) {
        nadir = f[s];
        t_nadir = t[s];
      }
    }
    const double fmin = o.f_min_hz * f_scale;
    const double below = time_in_range(t, f, rep.t_contingency, -k_inf, fmin);
    auto row =
        nm_row("frequency_min",
               "5-35",
               name,
               nadir,
               fmin,
               /*upper=*/false,
               "Hz",
               t_nadir,
               std::format("{:.3f} s below {:.2f} Hz (accepted {:.3f} s)",
                           below,
                           fmin,
                           o.f_min_max_s));
    row.verdict = below <= o.f_min_max_s ? Verdict::pass : Verdict::fail;
    if (row.verdict == Verdict::pass) {
      row.margin = std::max(row.margin, 0.0);
    }
    rep.rows.push_back(std::move(row));
  }
  nm_add_missing(rep);
  rep.summary = nm_summary(rep.rows);
  return rep;
}

namespace
{

CsvRows nm_table(std::span<const NtsycsRow> rows)
{
  using K = CsvRows::Kind;
  CsvRows out({
      {"criterion", K::text},
      {"article", K::text},
      {"element", K::text},
      {"value", K::real},
      {"limit", K::real},
      {"margin", K::real},
      {"unit", K::text},
      {"verdict", K::text},
      {"t_s", K::real},
      {"detail", K::text},
  });
  for (const auto& r : rows) {
    out.text(r.criterion)
        .text(r.article)
        .text(r.element)
        .real(r.value)
        .real(r.limit)
        .real(r.margin)
        .text(r.unit)
        .text(std::string {verdict_name(r.verdict)})
        .real(r.t)
        .text(r.detail);
  }
  return out;
}

}  // namespace

std::expected<void, std::string> write_ntsycs(const NtsycsReport& r,
                                              const std::filesystem::path& dir,
                                              TrajectoryFormat format)
{
  std::error_code ec;
  std::filesystem::create_directories(dir, ec);
  if (ec) {
    return std::unexpected(std::format("{}: {}", dir.string(), ec.message()));
  }
  const std::string ext =
      format == TrajectoryFormat::parquet ? ".parquet" : ".csv";
  if (auto w = write_table(
          nm_table(r.rows), dir / ("ntsycs_compliance" + ext), format);
      !w)
  {
    return w;
  }
  return write_table(
      nm_table(r.summary), dir / ("ntsycs_summary" + ext), format);
}

void log_ntsycs(const NtsycsReport& r)
{
  spdlog::info(
      "NTSyCS compliance: contingency at {:.4f} s, clearing at {:.4f} s, "
      "run to {:.3f} s, {} rows",
      r.t_contingency,
      r.t_clear,
      r.t_end,
      r.rows.size());
  spdlog::info("{:<18} {:<10} {:<24} {:>12} {:>10} {:>10} {:<5} {}",
               "criterion",
               "article",
               "worst element",
               "value",
               "limit",
               "margin",
               "unit",
               "verdict");
  for (const auto& s : r.summary) {
    const auto failed = std::ranges::count_if(
        r.rows,
        [&](const NtsycsRow& x)
        { return x.criterion == s.criterion && x.verdict == Verdict::fail; });
    spdlog::info(
        "{:<18} {:<10} {:<24} {:>12.4f} {:>10.4g} {:>10.4f} {:<5} {}{}",
        s.criterion,
        s.article,
        s.element,
        s.value,
        s.limit,
        s.margin,
        s.unit,
        s.verdict == Verdict::fail ? std::string_view {"FAIL"}
                                   : verdict_name(s.verdict),
        failed > 0 ? std::format(" ({} element(s) fail)", failed)
                   : std::string {});
  }
  for (const auto& n : r.notes) {
    spdlog::warn("NTSyCS: {}", n);
  }
  spdlog::info("NTSyCS verdict: {}", verdict_name(r.verdict()));
}

}  // namespace gtopt::stab
