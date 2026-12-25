// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      playback.cpp
 * @brief     Playback ("play-in") of a recorded boundary voltage
 * @date      2026-12-08
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 */

#include <algorithm>
#include <cmath>
#include <format>
#include <limits>
#include <map>
#include <memory>
#include <numbers>
#include <utility>

#include <gtopt/array_index_traits.hpp>
#include <gtopt/csv_table_writer.hpp>
#include <gtopt/table_access.hpp>
#include <gtopt_stability/playback.hpp>

namespace gtopt::stab
{

std::optional<PlaybackMagnitude> parse_playback_magnitude(
    const OptName& s) noexcept
{
  if (!s || *s == "relative") {
    return PlaybackMagnitude::relative;
  }
  if (*s == "offset") {
    return PlaybackMagnitude::offset;
  }
  return std::nullopt;
}

namespace
{

/// The angle factor to radians of @p unit; nullopt: unknown unit.
std::optional<double> pb_angle_scale(const OptName& unit) noexcept
{
  if (!unit || *unit == "deg") {
    return std::numbers::pi / 180.0;
  }
  if (*unit == "rad") {
    return 1.0;
  }
  return std::nullopt;
}

bool pb_all_finite(std::span<const double> v) noexcept
{
  return std::ranges::all_of(v, [](double x) { return std::isfinite(x); });
}

}  // namespace

std::optional<std::string> playback_problem(const Playback& rec)
{
  if (rec.file && rec.time.empty()) {
    return std::format("series file '{}' was not read", *rec.file);
  }
  if (rec.time.empty()) {
    return std::string {"no samples (time is empty)"};
  }
  if (!pb_all_finite(rec.time)) {
    return std::string {"time has a non-finite value"};
  }
  for (std::size_t k = 1; k < rec.time.size(); ++k) {
    if (!(rec.time[k] > rec.time[k - 1])) {
      return std::format(
          "time is not strictly increasing at sample {} ({} after {})",
          k,
          rec.time[k],
          rec.time[k - 1]);
    }
  }
  if (rec.vm.empty() && rec.va.empty() && rec.f.empty()) {
    return std::string {"no vm, va or f series"};
  }
  const auto same_size = [&](std::string_view what,
                             const Array<Real>& v) -> std::optional<std::string>
  {
    if (!v.empty() && v.size() != rec.time.size()) {
      return std::format(
          "{} has {} samples, time has {}", what, v.size(), rec.time.size());
    }
    if (!pb_all_finite(v)) {
      return std::format("{} has a non-finite value", what);
    }
    return std::nullopt;
  };
  for (const auto& [what, v] : {std::pair {"vm", &rec.vm},
                                std::pair {"va", &rec.va},
                                std::pair {"f", &rec.f}})
  {
    if (auto p = same_size(what, *v)) {
      return p;
    }
  }
  if (std::ranges::any_of(rec.vm, [](double x) { return x <= 0.0; })) {
    return std::string {"vm must be > 0"};
  }
  if (!pb_angle_scale(rec.angle_unit)) {
    return std::format("angle_unit '{}' is not deg | rad",
                       rec.angle_unit.value_or(""));
  }
  if (!parse_playback_magnitude(rec.magnitude)) {
    return std::format("magnitude '{}' is not relative | offset",
                       rec.magnitude.value_or(""));
  }
  if (rec.v_base && !(*rec.v_base > 0.0)) {
    return std::string {"v_base must be > 0"};
  }
  if (rec.f_nominal && !(*rec.f_nominal > 0.0)) {
    return std::string {"f_nominal must be > 0"};
  }
  if (rec.max_step && !(*rec.max_step >= 0.0)) {
    return std::string {"max_step must be >= 0"};
  }
  if (rec.t_offset && !std::isfinite(*rec.t_offset)) {
    return std::string {"t_offset must be finite"};
  }
  return std::nullopt;
}

std::expected<PlaybackWaveform, std::string> PlaybackWaveform::make(
    const Playback& rec, double f_system)
{
  if (auto p = playback_problem(rec)) {
    return std::unexpected(std::format("playback '{}': {}", rec.name, *p));
  }
  PlaybackWaveform w;
  const double t_off = rec.t_offset.value_or(0.0);
  const std::size_t n = rec.time.size();
  w.m_t_.reserve(n);
  for (const double tau : rec.time) {
    w.m_t_.push_back(tau - t_off);
  }
  const double vb = rec.v_base.value_or(1.0);
  if (rec.vm.empty()) {
    w.m_vm_.assign(n, 1.0);
  } else {
    w.m_vm_.reserve(n);
    for (const double v : rec.vm) {
      w.m_vm_.push_back(v / vb);
    }
  }
  const double fn = rec.f_nominal.value_or(f_system);
  w.m_omega_n_ = 2.0 * std::numbers::pi * fn;
  if (!rec.va.empty()) {
    const double a = pb_angle_scale(rec.angle_unit).value_or(1.0);
    w.m_th_.reserve(n);
    for (const double x : rec.va) {
      w.m_th_.push_back(x * a);
    }
  } else if (!rec.f.empty()) {
    w.m_w_.reserve(n);
    for (const double f : rec.f) {
      w.m_w_.push_back(2.0 * std::numbers::pi * (f - fn));
    }
    w.m_th_.assign(n, 0.0);
    for (std::size_t k = 1; k < n; ++k) {
      w.m_th_[k] = w.m_th_[k - 1]
          + (0.5 * (w.m_w_[k - 1] + w.m_w_[k]) * (w.m_t_[k] - w.m_t_[k - 1]));
    }
  } else {
    w.m_th_.assign(n, 0.0);
  }
  w.m_mode_ =
      parse_playback_magnitude(rec.magnitude).value_or(PlaybackMagnitude {});
  w.m_vm0_ = w.raw_magnitude(0.0);
  w.m_th0_ = w.raw_angle(0.0);
  const double hs = rec.max_step.value_or(0.0);
  w.m_max_step_ = hs > 0.0 ? hs : std::numeric_limits<double>::infinity();
  return w;
}

std::size_t PlaybackWaveform::interval(double t) const noexcept
{
  // first sample > t, minus one: t_k <= t < t_k+1 (clamped to [0, n-2])
  const auto it = std::ranges::upper_bound(m_t_, t);
  const auto k = static_cast<std::size_t>(std::distance(m_t_.begin(), it));
  if (k == 0) {
    return 0;
  }
  return std::min(k - 1, m_t_.size() >= 2 ? m_t_.size() - 2 : 0);
}

double PlaybackWaveform::raw_magnitude(double t) const noexcept
{
  if (m_t_.size() == 1 || t <= m_t_.front()) {
    return m_vm_.front();
  }
  if (t >= m_t_.back()) {
    return m_vm_.back();
  }
  const auto k = interval(t);
  const double s = (t - m_t_[k]) / (m_t_[k + 1] - m_t_[k]);
  return m_vm_[k] + (s * (m_vm_[k + 1] - m_vm_[k]));
}

double PlaybackWaveform::raw_angle(double t) const noexcept
{
  const bool freq = !m_w_.empty();
  if (m_t_.size() == 1 || t <= m_t_.front()) {
    return m_th_.front() + (freq ? m_w_.front() * (t - m_t_.front()) : 0.0);
  }
  if (t >= m_t_.back()) {
    return m_th_.back() + (freq ? m_w_.back() * (t - m_t_.back()) : 0.0);
  }
  const auto k = interval(t);
  const double dt = m_t_[k + 1] - m_t_[k];
  const double s = t - m_t_[k];
  if (freq) {
    // exact integral of the linear frequency over [t_k, t]
    return m_th_[k] + (m_w_[k] * s)
        + ((m_w_[k + 1] - m_w_[k]) * s * s / (2.0 * dt));
  }
  return m_th_[k] + ((s / dt) * (m_th_[k + 1] - m_th_[k]));
}

double PlaybackWaveform::magnitude(double t) const noexcept
{
  const double v = raw_magnitude(t);
  return m_mode_ == PlaybackMagnitude::relative ? v / m_vm0_ : v - m_vm0_;
}

double PlaybackWaveform::angle(double t) const noexcept
{
  return raw_angle(t) - m_th0_;
}

std::complex<double> PlaybackWaveform::voltage(
    double t, std::complex<double> e0) const noexcept
{
  const double mag = m_mode_ == PlaybackMagnitude::relative
      ? std::abs(e0) * magnitude(t)
      : std::abs(e0) + magnitude(t);
  return std::polar(mag, std::arg(e0) + angle(t));
}

double PlaybackWaveform::frequency_deviation(double t) const noexcept
{
  if (m_omega_n_ <= 0.0 || m_t_.size() < 2) {
    return 0.0;
  }
  if (!m_w_.empty()) {
    if (t <= m_t_.front()) {
      return m_w_.front() / m_omega_n_;
    }
    if (t >= m_t_.back()) {
      return m_w_.back() / m_omega_n_;
    }
    const auto k = interval(t);
    const double s = (t - m_t_[k]) / (m_t_[k + 1] - m_t_[k]);
    return (m_w_[k] + (s * (m_w_[k + 1] - m_w_[k]))) / m_omega_n_;
  }
  if (t < m_t_.front() || t >= m_t_.back()) {
    return 0.0;
  }
  const auto k = interval(t);
  return (m_th_[k + 1] - m_th_[k]) / (m_t_[k + 1] - m_t_[k]) / m_omega_n_;
}

// ---- series files --------------------------------------------------------

namespace
{

/// The tables read so far, by file: several playbacks take their columns
/// from one recording.
using PbTables = std::map<std::filesystem::path,
                          std::expected<gtopt::ArrowTable, std::string>>;

const PbTables::mapped_type& pb_table(PbTables& tables,
                                      const std::filesystem::path& path)
{
  const auto it = tables.find(path);
  if (it != tables.end()) {
    return it->second;
  }
  // gtopt's Parquet reader takes the stem (it tries .parquet, .gz, .zst)
  return tables
      .emplace(path,
               path.extension() == ".parquet"
                   ? gtopt::parquet_read_table(
                         std::filesystem::path {path}.replace_extension())
                   : gtopt::read_csv_table_file(path))
      .first->second;
}

std::expected<void, std::string> pb_load(Playback& rec,
                                         const std::filesystem::path& dir,
                                         PbTables& tables)
{
  if (!rec.file) {
    return {};
  }
  std::filesystem::path path {*rec.file};
  if (path.is_relative()) {
    path = dir / path;
  }
  const auto fail = [&](std::string_view why)
  {
    return std::unexpected(
        std::format("playback '{}': {}: {}", rec.name, path.string(), why));
  };
  if (!rec.time.empty() || !rec.vm.empty() || !rec.va.empty() || !rec.f.empty())
  {
    return fail("both a file and inline samples");
  }
  const auto& table = pb_table(tables, path);
  if (!table) {
    return fail(table.error());
  }
  if (*table == nullptr) {
    return fail("empty table");
  }
  const gtopt::TableView view {*table};
  const auto read = [&](const OptName& col,
                        std::string_view def,
                        bool required,
                        Array<Real>& into) -> std::expected<void, std::string>
  {
    const std::string name = col.value_or(std::string {def});
    auto c = view.numbers(name);
    if (!c) {
      return std::unexpected(c.error());
    }
    if (!c->has_value()) {
      if (required || col.has_value()) {
        return std::unexpected(std::format("no column '{}'", name));
      }
      return {};
    }
    into = std::move(**c);
    return {};
  };
  for (auto r : {read(rec.time_column, "t", true, rec.time),
                 read(rec.vm_column, "vm", false, rec.vm),
                 read(rec.va_column, "va", false, rec.va),
                 read(rec.f_column, "f", false, rec.f)})
  {
    if (!r) {
      return fail(r.error());
    }
  }
  rec.file.reset();
  return {};
}

}  // namespace

std::expected<void, std::string> load_playback_file(
    Playback& rec, const std::filesystem::path& dir)
{
  PbTables tables;
  return pb_load(rec, dir, tables);
}

std::expected<void, std::string> load_playback_files(
    DynamicSystem& dyn, const std::filesystem::path& sidecar)
{
  const auto dir = std::filesystem::absolute(sidecar).parent_path();
  PbTables tables;
  for (auto& rec : dyn.playback_array) {
    if (auto r = pb_load(rec, dir, tables); !r) {
      return r;
    }
  }
  return {};
}

}  // namespace gtopt::stab
