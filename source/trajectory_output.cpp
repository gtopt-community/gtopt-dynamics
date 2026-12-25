// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      trajectory_output.cpp
 * @brief     Trajectory output: signal selection and file format
 * @date      2026-12-07
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 */

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <format>
#include <limits>
#include <memory>
#include <numbers>
#include <ranges>
#include <unordered_map>
#include <utility>

#include <gtopt/table_access.hpp>
#include <gtopt/table_file_writer.hpp>
#include <gtopt_stability/models/block_diagram_dae.hpp>
#include <gtopt_stability/models/machine_dae.hpp>
#include <gtopt_stability/trajectory_output.hpp>

namespace gtopt::stab
{

std::optional<TrajectoryFormat> parse_trajectory_format(
    std::string_view s) noexcept
{
  if (s == "csv") {
    return TrajectoryFormat::csv;
  }
  if (s == "parquet") {
    return TrajectoryFormat::parquet;
  }
  return std::nullopt;
}

std::optional<std::string> trajectory_format_problem(TrajectoryFormat format)
{
  if (format == TrajectoryFormat::parquet && !parquet_available) {
    return "Parquet output requires Arrow; this build has "
           "GTOPT_USE_ARROW=OFF.  Use CSV";
  }
  return std::nullopt;
}

std::expected<TrajectoryFormat, std::string> resolve_trajectory_format(
    const std::filesystem::path& file, std::optional<TrajectoryFormat> named)
{
  const bool to_stdout = file == "-";
  auto format = default_trajectory_format;
  if (named) {
    format = *named;
  } else if (to_stdout || file.extension() == ".csv") {
    format = TrajectoryFormat::csv;
  } else if (file.extension() == ".parquet") {
    format = TrajectoryFormat::parquet;
  }
  if (to_stdout && format != TrajectoryFormat::csv) {
    return std::unexpected(
        std::string {"--out - writes CSV only (--out-format csv)"});
  }
  if (const auto problem = trajectory_format_problem(format)) {
    return std::unexpected(std::format("'{}': {}", file.string(), *problem));
  }
  return format;
}

std::expected<SignalSelection, std::string> parse_signal_selection(
    std::string_view s)
{
  if (s == "all") {
    return SignalSelection {};
  }
  if (s == "standard") {
    return SignalSelection {.kind = SignalSelection::Kind::standard};
  }
  SignalSelection sel {.kind = SignalSelection::Kind::list};
  for (const auto part : std::views::split(s, ',')) {
    const std::string_view name(part.begin(), part.end());
    if (name.empty()) {
      return std::unexpected(
          std::format("--out-signals '{}': an empty signal name", s));
    }
    sel.names.emplace_back(name);
  }
  return sel;
}

/// The derived signals of @p sim by name (see the header).
SignalRecorder::Derived SignalRecorder::derived_signals(const Simulation& sim)
{
  Derived out;
  const auto& vars = sim.problem().vars();
  for (std::size_t b = 0; b < sim.bus_uids().size(); ++b) {
    const auto [vr, vi] = sim.bus_vars(static_cast<int>(b));
    std::string_view name = vars[vr.pos()].name;
    name.remove_suffix(std::string_view {".vr"}.size());
    for (const auto& [sig, kind] :
         {std::pair {"vm", Kind::vm}, std::pair {"va", Kind::va}})
    {
      out.emplace(std::format("{}.{}", name, sig),
                  Signal {.kind = kind, .a = vr.pos(), .b = vi.pos()});
    }
  }
  for (const auto& d : sim.problem().devices()) {
    const auto* m = dynamic_cast<const MachineDae*>(d.get());
    if (m == nullptr) {
      continue;
    }
    for (const std::string_view sig : {"pe", "qe"}) {
      out.emplace(std::format("{}.{}", m->name(), sig),
                  Signal {
                      .kind = Kind::machine,
                      .a = static_cast<std::size_t>(m->find_signal(sig)),
                      .machine = m,
                  });
    }
  }
  // playback sources: the injection of the ideal source (generator
  // convention, system p.u.), from the devices' current balance at its bus
  const auto pbs = sim.playbacks();
  for (std::size_t k = 0; k < pbs.size(); ++k) {
    for (const auto& [sig, kind] : {std::pair {"p", Kind::playback_p},
                                    std::pair {"q", Kind::playback_q},
                                    std::pair {"i", Kind::playback_i}})
    {
      out.emplace(std::format("{}.{}", pbs[k].name, sig),
                  Signal {.kind = kind, .a = k});
    }
  }
  return out;
}

std::expected<SignalRecorder, std::string> SignalRecorder::make(
    const Simulation& sim,
    std::span<const std::string> unknowns,
    std::span<const std::string> names)
{
  SignalRecorder out(sim);
  if (names.empty()) {
    out.m_names_.assign(unknowns.begin(), unknowns.end());
    return out;
  }
  std::unordered_map<std::string_view, std::size_t> col;
  col.reserve(unknowns.size());
  for (std::size_t i = 0; i < unknowns.size(); ++i) {
    col.emplace(unknowns[i], i);
  }
  Derived derived;
  out.m_names_.assign(names.begin(), names.end());
  out.m_signals_.reserve(names.size());
  for (const auto& name : names) {
    if (const auto it = col.find(name); it != col.end()) {
      out.m_signals_.push_back({.kind = Kind::copy, .a = it->second});
      continue;
    }
    if (derived.empty()) {
      derived = derived_signals(sim);
    }
    const auto it = derived.find(name);
    if (it == derived.end()) {
      return std::unexpected(std::format("no signal '{}'", name));
    }
    out.m_signals_.push_back(it->second);
    out.m_playback_ |= it->second.kind >= Kind::playback_p;
  }
  out.m_row_.resize(names.size());
  if (out.m_playback_) {
    out.m_phi_.resize(static_cast<std::size_t>(sim.problem().size()));
  }
  return out;
}

std::expected<SignalRecorder, std::string> SignalRecorder::make(
    const Simulation& sim, std::span<const std::string> names)
{
  std::vector<std::string> unknowns;
  unknowns.reserve(sim.problem().vars().size());
  for (const auto& v : sim.problem().vars()) {
    unknowns.push_back(v.name);
  }
  return make(sim, unknowns, names);
}

double SignalRecorder::value(const Signal& s, std::span<const double> z)
{
  switch (s.kind) {
    case Kind::copy:
      return z[s.a];
    case Kind::vm:
      return std::hypot(z[s.a], z[s.b]);
    case Kind::va:
      return std::atan2(z[s.b], z[s.a]) * 180.0 / std::numbers::pi;
    case Kind::machine: {
      const auto v = s.machine->signal_value(
          static_cast<int>(s.a), z, /*initializing=*/false);
      return v ? v->value : std::numeric_limits<double>::quiet_NaN();
    }
    case Kind::playback_p:
    case Kind::playback_q:
    case Kind::playback_i:
      break;
  }
  const auto i = m_sim_->playback_current_of(s.a, m_phi_);
  if (s.kind == Kind::playback_i) {
    return std::abs(i);
  }
  const auto [vr, vi] = m_sim_->bus_vars(m_sim_->playbacks()[s.a].bus);
  const auto power = std::complex<double> {at(z, vr), at(z, vi)} * std::conj(i);
  return s.kind == Kind::playback_p ? power.real() : power.imag();
}

std::span<const double> SignalRecorder::row(double t, std::span<const double> z)
{
  if (m_signals_.empty()) {
    return z;
  }
  if (m_playback_) {
    m_sim_->problem().phi_devices(t, z, m_phi_);
  }
  for (std::size_t j = 0; j < m_signals_.size(); ++j) {
    m_row_[j] = value(m_signals_[j], z);
  }
  return m_row_;
}

std::vector<std::string> standard_signals(const Simulation& sim)
{
  std::vector<std::string> out;
  const auto& vars = sim.problem().vars();
  for (std::size_t b = 0; b < sim.bus_uids().size(); ++b) {
    std::string_view name =
        vars[sim.bus_vars(static_cast<int>(b)).first.pos()].name;
    name.remove_suffix(std::string_view {".vr"}.size());
    out.push_back(std::format("{}.vm", name));
    out.push_back(std::format("{}.va", name));
  }
  for (const auto& d : sim.problem().devices()) {
    if (const auto* m = dynamic_cast<const MachineDae*>(d.get())) {
      for (const std::string_view sig : {"delta", "dw", "pe", "qe"}) {
        out.push_back(std::format("{}.{}", m->name(), sig));
      }
    }
  }
  for (const auto& pbk : sim.playbacks()) {
    for (const std::string_view sig : {"p", "q", "i"}) {
      out.push_back(std::format("{}.{}", pbk.name, sig));
    }
  }
  // controller outputs: a graph's output unknowns; a native controller's
  // efd / pm / vs unknown
  const auto has_var = [&](const std::string& n)
  { return sim.var_index(n) >= 0; };
  for (const auto& [gen, d] : sim.controllers()) {
    if (const auto* g = dynamic_cast<const BlockDiagramDae*>(d)) {
      for (const auto& o : g->graph().outputs) {
        if (const auto v = g->output_var(o.id); v.has_value()) {
          out.push_back(vars[v.value().pos()].name);
        }
      }
      continue;
    }
    for (const std::string_view sig : {"efd", "pm", "vs"}) {
      if (auto n = std::format("{}.{}", d->name(), sig); has_var(n)) {
        out.push_back(std::move(n));
      }
    }
  }
  return out;
}

std::expected<Trajectory, std::string> select_signals(
    const Simulation& sim,
    const Trajectory& traj,
    std::span<const std::string> names)
{
  auto recorder = SignalRecorder::make(sim, traj.names, names);
  if (!recorder) {
    return std::unexpected(std::move(recorder.error()));
  }
  Trajectory out;
  out.names = recorder->names();
  out.t = traj.t;
  for (std::size_t k = 0; k < traj.z.size(); ++k) {
    out.z.push_back(recorder->row(traj.t[k], traj.z[k]));
  }
  return out;
}

namespace
{

/// The columns of a trajectory table: the time, then @p names.
std::vector<std::string> table_columns(std::span<const std::string> names)
{
  std::vector<std::string> out;
  out.reserve(names.size() + 1);
  out.emplace_back("t");
  out.append_range(names);
  return out;
}

/// The positions of @p columns in @p traj (all when empty).
std::expected<std::vector<std::size_t>, std::string> column_positions(
    const Trajectory& traj, const std::vector<std::string>& columns)
{
  std::vector<std::size_t> out;
  out.reserve(columns.size());
  for (const auto& c : columns) {
    const int k = traj.column(c);
    if (k < 0) {
      return std::unexpected(std::format("no column '{}'", c));
    }
    out.push_back(static_cast<std::size_t>(k));
  }
  return out;
}

/// `sink(t, row)` for every sample, the row cut to @p positions (empty:
/// whole).
template<typename Sink>
void for_each_row(const Trajectory& traj,
                  const std::vector<std::size_t>& positions,
                  Sink&& sink)
{
  std::vector<double> cut(positions.size());
  for (std::size_t s = 0; s < traj.t.size(); ++s) {
    const auto z = traj.z[s];
    if (positions.empty()) {
      sink(traj.t[s], z);
      continue;
    }
    for (std::size_t j = 0; j < positions.size(); ++j) {
      cut[j] = z[positions[j]];
    }
    sink(traj.t[s], std::span<const double> {cut});
  }
}

std::expected<void, std::string> write_columns(
    const Trajectory& traj,
    const std::vector<std::string>& columns,
    const std::filesystem::path& path,
    TrajectoryFormat format)
{
  const auto positions = column_positions(traj, columns);
  if (!positions) {
    return std::unexpected(positions.error());
  }
  auto w = TrajectoryWriter::open(
      path, columns.empty() ? traj.names : columns, format, traj.t.size());
  if (!w) {
    return std::unexpected(std::move(w.error()));
  }
  for_each_row(traj,
               *positions,
               [&](double t, std::span<const double> row)
               { w->append(t, row); });
  return w->commit();
}

}  // namespace

struct TrajectoryWriter::Impl
{
  gtopt::TableStreamWriter file;
  gtopt::RealTableBuilder block;
  std::size_t signals {0};  ///< columns after the time
  std::string error {};

  void flush()
  {
    auto batch = block.take();
    if (!batch) {
      error = std::move(batch.error());
    } else if (auto w = file.write(**batch); !w) {
      error = std::move(w.error());
    }
  }
};

TrajectoryWriter::TrajectoryWriter(std::unique_ptr<Impl> impl) noexcept
    : m_impl_(std::move(impl))
{
}
TrajectoryWriter::TrajectoryWriter(TrajectoryWriter&&) noexcept = default;
TrajectoryWriter& TrajectoryWriter::operator=(TrajectoryWriter&&) noexcept =
    default;
TrajectoryWriter::~TrajectoryWriter() = default;

std::expected<TrajectoryWriter, std::string> TrajectoryWriter::open(
    const std::filesystem::path& path,
    std::span<const std::string> names,
    TrajectoryFormat format,
    std::size_t expected_samples)
{
  const bool parquet = format == TrajectoryFormat::parquet;
  constexpr std::size_t csv_rows = 256;
  const auto rows =
      std::min(parquet ? trajectory_row_group_rows(names.size()) : csv_rows,
               std::max<std::size_t>(expected_samples, 1));
  gtopt::RealTableBuilder block {table_columns(names), rows};
  auto file = gtopt::TableStreamWriter::open(
      path,
      block.schema(),
      {
          .format = parquet ? gtopt::TableFileFormat::parquet
                            : gtopt::TableFileFormat::csv,
          .compression = parquet ? "zstd" : "none",
          .compression_level = parquet ? 1 : 0,
      },
      {
          .dictionary = false,
          .byte_stream_split = true,
          .statistics = false,
      });
  if (!file) {
    return std::unexpected(std::move(file.error()));
  }
  return TrajectoryWriter {
      std::make_unique<Impl>(std::move(*file), std::move(block), names.size())};
}

void TrajectoryWriter::append(double t, std::span<const double> row)
{
  auto& w = *m_impl_;
  if (!w.error.empty()) {
    return;
  }
  if (row.size() != w.signals) {
    w.error = std::format("the sample at t = {} has {} values for {} signals",
                          t,
                          row.size(),
                          w.signals);
    return;
  }
  if (auto st = w.block.push({&t, 1}, row); !st) {
    w.error = std::move(st.error());
  } else if (w.block.full()) {
    w.flush();
  }
}

std::expected<void, std::string> TrajectoryWriter::commit()
{
  auto& w = *m_impl_;
  if (w.error.empty() && w.block.rows() > 0) {
    w.flush();
  }
  if (!w.error.empty()) {
    return std::unexpected(w.error);
  }
  if (auto done = w.file.commit(); !done) {
    return std::unexpected(std::move(done.error()));
  }
  return {};
}

std::expected<void, std::string> Trajectory::write_csv(
    const std::filesystem::path& path,
    const std::vector<std::string>& columns) const
{
  return write_columns(*this, columns, path, TrajectoryFormat::csv);
}

std::expected<std::string, std::string> Trajectory::csv_text(
    const std::vector<std::string>& columns) const
{
  const auto positions = column_positions(*this, columns);
  if (!positions) {
    return std::unexpected(positions.error());
  }
  gtopt::RealTableBuilder block {
      table_columns(columns.empty() ? names : columns), t.size()};
  std::expected<void, std::string> st;
  for_each_row(*this,
               *positions,
               [&](double ts, std::span<const double> row)
               {
                 if (st) {
                   st = block.push({&ts, 1}, row);
                 }
               });
  if (!st) {
    return std::unexpected(std::move(st.error()));
  }
  const auto table = block.take();
  if (!table) {
    return std::unexpected(table.error());
  }
  return gtopt::table_to_csv(**table);
}

std::expected<void, std::string> write_trajectory(
    const Trajectory& traj,
    const std::filesystem::path& path,
    TrajectoryFormat format)
{
  return write_columns(traj, {}, path, format);
}

std::expected<void, std::string> write_table(const CsvRows& rows,
                                             const std::filesystem::path& path,
                                             TrajectoryFormat format)
{
  if (format == TrajectoryFormat::csv) {
    return rows.write(path);
  }
  auto table = rows.table();
  if (!table) {
    return std::unexpected(table.error());
  }
  // the writer appends `.parquet`
  if (auto w = gtopt::write_table_file(
          **table, std::filesystem::path {path}.replace_extension());
      !w)
  {
    return std::unexpected(std::move(w.error()));
  }
  return {};
}

}  // namespace gtopt::stab
