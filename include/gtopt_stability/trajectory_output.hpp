// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      trajectory_output.hpp
 * @brief     Trajectory output: signal selection and file format
 * @date      2026-12-07
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * `gtopt_dyn --out FILE [--out-format csv|parquet] [--out-signals
 * all|standard|<list>]`.  Without `--out-format` the extension of FILE
 * tells the format, and Parquet is the default (CSV in a build without
 * Arrow; `resolve_trajectory_format`).  The selection turns the run's samples
 * (every unknown at the output times) into the requested signals: unknowns are
 * copied, the derived signals are computed from each sample:
 *
 *  - `<bus>.vm`   bus voltage magnitude [p.u.]
 *  - `<bus>.va`   bus voltage angle [deg]
 *  - `<machine>.pe`, `<machine>.qe`  electrical active / reactive power
 *    of a synchronous machine [p.u., machine base]
 *  - `<playback>.p`, `<playback>.q`, `<playback>.i`  active / reactive
 *    power and current magnitude a playback source injects (generator
 *    convention, system p.u.; playback.hpp)
 *
 * `standard` is every bus's vm / va, every machine's delta [rad], dw
 * [p.u.], pe and qe, every playback's p, q and i, and every
 * controller's output unknowns (exciter efd,
 * governor pm, stabiliser vs) in device order.
 *
 * `SignalRecorder` makes the requested row of one sample and
 * `TrajectoryWriter` writes rows as they come, both usable while the run
 * goes on (`SimulationOptions::on_sample`): only a block of rows is ever
 * in memory.  The file is staged and takes its name when it is complete.
 *
 * Parquet layout: one float64 column per signal, no dictionary, byte
 * stream split, zstd level 1, no statistics, and row groups of
 * `trajectory_row_group_rows` samples.
 */

#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <filesystem>
#include <limits>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

#include <gtopt/csv_table_writer.hpp>
#include <gtopt_stability/simulation.hpp>

namespace gtopt::stab
{

/// Format of the trajectory and of the other tables.
enum class TrajectoryFormat : std::uint8_t
{
  csv,  ///< shortest round-trip numbers
  parquet,  ///< see the file comment; needs a build with Arrow
};

/// gtopt was built with Arrow (GTOPT_USE_ARROW), so Parquet files can be
/// written and read.
inline constexpr bool parquet_available = GTOPT_USE_ARROW != 0;

/// The format of a trajectory file whose name does not tell.
inline constexpr TrajectoryFormat default_trajectory_format =
    parquet_available ? TrajectoryFormat::parquet : TrajectoryFormat::csv;

[[nodiscard]] std::optional<TrajectoryFormat> parse_trajectory_format(
    std::string_view s) noexcept;

[[nodiscard]] constexpr std::string_view trajectory_format_name(
    TrajectoryFormat format) noexcept
{
  return format == TrajectoryFormat::parquet ? "parquet" : "csv";
}

/// Why this build cannot write @p format (Parquet without Arrow).
[[nodiscard]] std::optional<std::string> trajectory_format_problem(
    TrajectoryFormat format);

/// The format of the trajectory @p file: @p named (`--out-format`) if
/// given, else by the extension (`.csv`, `.parquet`), else CSV for `-`
/// (stdout) and `default_trajectory_format` for any other name.  An error
/// for Parquet on stdout or in a build without Arrow, never another format.
[[nodiscard]] std::expected<TrajectoryFormat, std::string>
resolve_trajectory_format(const std::filesystem::path& file,
                          std::optional<TrajectoryFormat> named);

/// `--out-signals`: all | standard | a comma-separated list of names
/// (unknowns or derived signals).
struct SignalSelection
{
  enum class Kind : std::uint8_t
  {
    all,
    standard,
    list,
  };
  Kind kind {Kind::all};
  std::vector<std::string> names {};  ///< Kind::list
};

[[nodiscard]] std::expected<SignalSelection, std::string>
parse_signal_selection(std::string_view s);

/// The `standard` signal names of @p sim (see the file comment).
[[nodiscard]] std::vector<std::string> standard_signals(const Simulation& sim);

class MachineDae;

/// The requested signals of one sample of @p sim: unknowns copied, derived
/// signals computed (see the file comment).
class SignalRecorder
{
public:
  /// @p names empty: every unknown.  @p unknowns: the names of the
  /// sample's values.  An unknown name is an error; an unknown wins over a
  /// derived signal of the same name.  @p sim outlives the recorder.
  [[nodiscard]] static std::expected<SignalRecorder, std::string> make(
      const Simulation& sim,
      std::span<const std::string> unknowns,
      std::span<const std::string> names);
  /// The same for the unknowns of @p sim itself.
  [[nodiscard]] static std::expected<SignalRecorder, std::string> make(
      const Simulation& sim, std::span<const std::string> names);

  [[nodiscard]] const std::vector<std::string>& names() const noexcept
  {
    return m_names_;
  }

  /// The signals at (@p t, @p z), in the order of `names()`; valid until
  /// the next call.
  [[nodiscard]] std::span<const double> row(double t,
                                            std::span<const double> z);

private:
  enum class Kind : std::uint8_t
  {
    copy,  ///< unknown `a`
    vm,  ///< bus with the voltage unknowns `a`, `b`
    va,
    machine,  ///< signal `a` of `machine`
    playback_p,  ///< playback `a`
    playback_q,
    playback_i,
  };
  struct Signal
  {
    Kind kind {Kind::copy};
    std::size_t a {0};
    std::size_t b {0};
    const MachineDae* machine {nullptr};
  };
  using Derived = std::unordered_map<std::string, Signal>;

  explicit SignalRecorder(const Simulation& sim) noexcept
      : m_sim_(&sim)
  {
  }
  [[nodiscard]] static Derived derived_signals(const Simulation& sim);
  [[nodiscard]] double value(const Signal& s, std::span<const double> z);

  const Simulation* m_sim_;
  std::vector<std::string> m_names_ {};
  std::vector<Signal> m_signals_ {};  ///< empty: the sample as it is
  std::vector<double> m_row_ {};
  std::vector<double> m_phi_ {};  ///< device residuals, for the playbacks
  bool m_playback_ {false};
};

/// Samples per Parquet row group for @p columns signals: about 8 million
/// values, at least 1024 samples (a smaller group repeats the column
/// metadata of a wide table too often) and at most 65536.
[[nodiscard]] constexpr std::size_t trajectory_row_group_rows(
    std::size_t columns) noexcept
{
  constexpr std::size_t values = std::size_t {8} << 20U;
  constexpr std::size_t min_rows = 1024;
  constexpr std::size_t max_rows = 65536;
  return std::clamp(values / (columns + 1), min_rows, max_rows);
}

/// Writes a trajectory (t + one column per signal) row by row.
class TrajectoryWriter
{
public:
  /// @p expected_samples: about how many samples come; a short run then
  /// takes no more memory than its samples need (more are no error).
  [[nodiscard]] static std::expected<TrajectoryWriter, std::string> open(
      const std::filesystem::path& path,
      std::span<const std::string> names,
      TrajectoryFormat format,
      std::size_t expected_samples = std::numeric_limits<std::size_t>::max());

  TrajectoryWriter(TrajectoryWriter&&) noexcept;
  TrajectoryWriter& operator=(TrajectoryWriter&&) noexcept;
  TrajectoryWriter(const TrajectoryWriter&) = delete;
  TrajectoryWriter& operator=(const TrajectoryWriter&) = delete;
  /// Without `commit` no file is left; an earlier one of that name stays.
  ~TrajectoryWriter();

  /// Append a sample.  A write error is kept for `commit`: the caller is
  /// inside a run, which has no part in it.
  void append(double t, std::span<const double> row);

  /// Write what is left and give the file its name, or the first error.
  [[nodiscard]] std::expected<void, std::string> commit();

private:
  struct Impl;
  explicit TrajectoryWriter(std::unique_ptr<Impl> impl) noexcept;
  std::unique_ptr<Impl> m_impl_;
};

/// @p traj restricted to @p names (unknowns copied, derived signals
/// computed); an unknown name is an error.  An unknown column wins over a
/// derived signal of the same name.
[[nodiscard]] std::expected<Trajectory, std::string> select_signals(
    const Simulation& sim,
    const Trajectory& traj,
    std::span<const std::string> names);

/// Write @p traj (t + every column) in @p format.
[[nodiscard]] std::expected<void, std::string> write_trajectory(
    const Trajectory& traj,
    const std::filesystem::path& path,
    TrajectoryFormat format);

/// Write a table of gtopt's CsvRows to @p path as CSV or, with the
/// extension `.parquet`, as Parquet (zstd): the one table writer of the
/// small-signal and NTSyCS outputs, whose default is CSV in every build.
[[nodiscard]] std::expected<void, std::string> write_table(
    const CsvRows& rows,
    const std::filesystem::path& path,
    TrajectoryFormat format);

}  // namespace gtopt::stab
