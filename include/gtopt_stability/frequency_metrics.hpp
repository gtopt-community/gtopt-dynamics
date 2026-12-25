// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      frequency_metrics.hpp
 * @brief     Frequency-response metrics and the protection outputs
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * Metrics of a frequency trace f(t) [Hz] after a disturbance at t_event
 * (the quantities NTSyCS-style verdicts read):
 *
 *  - nadir (minimum) and zenith (maximum) with their times;
 *  - RoCoF over a sliding window W (default 0.5 s): the extreme of
 *    (f(t) − f(t − W))/W for t − W >= t_event, with the time t at the
 *    window's end (ENTSO-E / Chile use 500 ms windows);
 *  - quasi-steady-state frequency: the mean of f over the last
 *    `qss_window` seconds of the trace;
 *  - time below each threshold [s] (linear interpolation of the
 *    crossings between samples).
 *
 * Outputs (gtopt's CSV writer, Arrow): the switching / protection event
 * log, the shed MW per stage, and one metrics row per frequency signal
 * (the measured bus frequencies, "<meter>.f", and the machine speeds).
 */

#pragma once

#include <expected>
#include <filesystem>
#include <span>
#include <string>
#include <vector>

#include <gtopt_stability/simulation.hpp>

namespace gtopt::stab
{

struct FrequencyMetricsOptions
{
  double t_event {0.0};  ///< [s] start of the analysis
  double rocof_window {0.5};  ///< [s]
  double qss_window {1.0};  ///< [s]
  /// [Hz] for `time_below_s`; empty in `write_protection_outputs` =
  /// f_base − {0.5, 1.0, 1.5, 2.0} Hz (49.5 … 48 Hz at 50 Hz, 59.5 …
  /// 58 Hz at 60 Hz)
  std::vector<double> thresholds_hz {};
};

struct FrequencyMetrics
{
  std::string signal {};
  double f0_hz {0.0};  ///< at t_event
  double nadir_hz {0.0};
  double t_nadir {0.0};
  double zenith_hz {0.0};
  double t_zenith {0.0};
  /// extreme sliding-window slope [Hz/s], in the direction of the
  /// larger excursion (most negative when the nadir dominates)
  double rocof_hz_s {0.0};
  double t_rocof {0.0};  ///< end of that window
  double f_qss_hz {0.0};
  std::vector<double> time_below_s {};  ///< per threshold
};

/// Metrics of one trace (t ascending, same size as f_hz).
[[nodiscard]] FrequencyMetrics frequency_metrics(
    std::string signal,
    std::span<const double> t,
    std::span<const double> f_hz,
    const FrequencyMetricsOptions& opts);

/// Shed load per stage (from the event log).
struct StageShed
{
  int stage {-1};
  double shed_mw {0.0};
  double t_first {0.0};
  double t_last {0.0};
  int operations {0};
};
[[nodiscard]] std::vector<StageShed> shed_by_stage(
    std::span<const SwitchingEvent> log);

/// The frequency signals of a trajectory as (column, scale to Hz, offset):
/// every meter "<m>.f" (f_b·z) and machine speed "<g>.dw" (f_b·(1 + z)).
struct FrequencySignal
{
  std::string column {};
  double a {50.0};
  double b {0.0};
};
[[nodiscard]] std::vector<FrequencySignal> frequency_signals(
    const Trajectory& traj, double f_base);

class ImpedanceProbe;

/// Write `events.csv`, `shed_by_stage.csv` and `frequency_metrics.csv`
/// into `dir` (created when missing), and `impedance.csv` (apparent
/// impedance of every distance / power-swing element) when `probe` has
/// samples.
[[nodiscard]] std::expected<void, std::string> write_protection_outputs(
    const std::filesystem::path& dir,
    const Simulation& sim,
    const Trajectory& traj,
    double f_base,
    const FrequencyMetricsOptions& opts_in,
    const ImpedanceProbe* probe = nullptr);

/// Write the samples of `probe` as CSV: t_s, point (line@bus), devices,
/// r_pu, x_pu, r_ohm, x_ohm (ohm columns 0 when the bus kV is unknown).
[[nodiscard]] std::expected<void, std::string> write_impedance_csv(
    const std::filesystem::path& file, const ImpedanceProbe& probe);

}  // namespace gtopt::stab
