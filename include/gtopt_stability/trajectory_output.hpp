// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      trajectory_output.hpp
 * @brief     Trajectory output: signal selection and file format
 * @date      2026-12-07
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * `gtopt_stab --out FILE --out-format csv|parquet --out-signals
 * all|standard|<list>`.  The selection turns the run's trajectory (every
 * unknown at the output times) into the requested signals: unknowns are
 * copied, the derived signals are computed from each sample:
 *
 *  - `<bus>.vm`   bus voltage magnitude [p.u.]
 *  - `<bus>.va`   bus voltage angle [deg]
 *  - `<machine>.pe`, `<machine>.qe`  electrical active / reactive power
 *    of a synchronous machine [p.u., machine base]
 *
 * `standard` is every bus's vm / va, every machine's delta [rad], dw
 * [p.u.], pe and qe, and every controller's output unknowns (exciter efd,
 * governor pm, stabiliser vs) in device order.
 */

#pragma once

#include <cstdint>
#include <expected>
#include <filesystem>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include <gtopt_stability/simulation.hpp>

namespace gtopt::stab
{

/// File format of the trajectory (`--out-format`).
enum class TrajectoryFormat : std::uint8_t
{
  csv,  ///< gtopt's CsvRows (Arrow CSV writer), the default
  parquet,  ///< gtopt's atomic Parquet writer, zstd
};

[[nodiscard]] std::optional<TrajectoryFormat> parse_trajectory_format(
    std::string_view s) noexcept;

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

}  // namespace gtopt::stab
