// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      ntsycs_metrics.hpp
 * @brief     NTSyCS compliance metrics of an RMS run (post-process)
 * @date      2026-12-08
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * The criteria with which the CEN sets the transmission limits for
 * transient, steady-state, voltage and frequency stability (CNE, Norma
 * Técnica de Seguridad y Calidad de Servicio, enero 2026, Res. Ex. 45,
 * Títulos 5-6 and 5-7, Art. 3-10), evaluated on the trajectory of one
 * run.  Every criterion gives a verdict and a signed margin (>= 0: met):
 *
 *  (a) Art. 5-34, voltage recovery, every bus:
 *      |V| >= 0.70 p.u. from 50 ms after the fault clearing on;
 *      |V| < 0.80 p.u. for no longer than 1 s (the longest contiguous
 *      interval after the clearing);
 *      inside ±10 % of its final value within 20 s of the contingency.
 *  (b) Art. 5-38 / 5-39, damping ζ >= 5 % of the active power of the
 *      most loaded line nearest the contingency (or a named line), by
 *      the norm's formula on two successive peaks A1, A2 of equal sign:
 *        R = A2 / A1,  ζ = −ln R / (2π √(1 + (ln R)² / 4π²)).
 *      A1, A2 are measured peak to trough (half the swing between a
 *      maximum and the next minimum, one period apart), which removes
 *      the unknown post-fault equilibrium and is exact for a damped
 *      sinusoid on a constant offset.
 *  (c) Art. 5-43, rotor-angle excursion <= 120° measured from the
 *      inertial axis: by default against the representative machine
 *      (the one whose initial angle is closest to the centre of inertia
 *      and whose H·S is relevant), or against the COI angle itself.
 *  (d) Art. 3-10 / 5-37, time spent in every frequency band of the
 *      Art. 3-10 table against the minimum operating time of the units
 *      (a technology column, or the smallest of all), and Art. 5-35, the
 *      48.30 Hz minimum.  The bands are given at 50 Hz and scale with
 *      f_base.
 *
 * Off unless enabled (`options.ntsycs` in the side-car or the CLI
 * `--ntsycs`); the table goes through gtopt's CSV / Parquet writers and
 * a summary to the log.
 */

#pragma once

#include <cstdint>
#include <expected>
#include <filesystem>
#include <limits>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include <gtopt_stability/dynamic.hpp>
#include <gtopt_stability/network.hpp>
#include <gtopt_stability/simulation.hpp>
#include <gtopt_stability/trajectory_output.hpp>
#include <gtopt_stability/verdict.hpp>

namespace gtopt::stab
{

/// Reference of the rotor-angle excursion (Art. 5-43).
enum class AngleReference : std::uint8_t
{
  machine,  ///< the representative machine of the COI (the norm's rule)
  coi,  ///< the centre-of-inertia angle itself
};

/// The column of the Art. 3-10 table (minimum operating times).
enum class FrequencyTechnology : std::uint8_t
{
  all,  ///< the smallest time of the four columns (every unit stays)
  hydro,
  thermal,
  ibr,  ///< unidad generadora basada en convertidores
  storage,
};

/// Which frequency signals criterion (d) reads.
enum class FrequencySignals : std::uint8_t
{
  coi,  ///< the inertia-weighted machine speed (system frequency)
  all,  ///< the COI and every meter / machine speed
};

[[nodiscard]] std::optional<AngleReference> parse_angle_reference(
    std::string_view s) noexcept;
[[nodiscard]] std::optional<FrequencyTechnology> parse_frequency_technology(
    std::string_view s) noexcept;
[[nodiscard]] std::optional<FrequencySignals> parse_frequency_signals(
    std::string_view s) noexcept;

/// The thresholds; the defaults are the NTSyCS values.
struct NtsycsOptions
{
  bool enabled {false};
  // ---- (a) Art. 5-34 -----------------------------------------------
  double v_min_pu {0.70};  ///< floor after the clearing delay
  double v_min_delay_s {0.050};  ///< "luego de 50 [ms] de despejada"
  double v_low_pu {0.80};
  double v_low_max_s {1.0};  ///< longest stay below v_low_pu
  double v_band {0.10};  ///< ±10 % of the final value
  double v_settle_s {20.0};  ///< from the contingency
  double v_final_window_s {1.0};  ///< final value: mean over the last W
  /// Only buses of nominal voltage >= this [kV] ("barras del ST"); a bus
  /// without `voltage` is included.  0: every bus.
  double bus_kv_min {0.0};
  // ---- (b) Art. 5-38 / 5-39 ----------------------------------------
  double zeta_min {0.05};  ///< fraction (5 %)
  std::optional<Uid> damping_line {};  ///< named line; else automatic
  /// Automatic line: lines within this many buses of the contingency
  /// (1: incident to a contingency bus), widened until one is found.
  int damping_hops {1};
  /// Swings below this share of the largest swing are noise.
  double damping_noise {0.02};
  /// Below this peak-to-peak swing [MW] there is no oscillation.
  double damping_min_swing_mw {0.1};
  // ---- (c) Art. 5-43 -----------------------------------------------
  double angle_max_deg {120.0};
  AngleReference angle_reference {AngleReference::machine};
  /// "energía cinética H·S relevante": H·S >= share · max H·S.
  double angle_ref_min_hs_share {0.1};
  // ---- (d) Art. 3-10 / 5-37 / 5-35 ---------------------------------
  FrequencyTechnology technology {FrequencyTechnology::all};
  FrequencySignals frequency_signals {FrequencySignals::coi};
  double f_min_hz {48.30};  ///< at 50 Hz, scaled with f_base
  /// Accepted time below f_min (0: ST >= 200 kV; < 0.2 s below 200 kV).
  double f_min_max_s {0.0};
  // ---- instants (unset: from the case's events) --------------------
  std::optional<double> t_contingency {};
  std::optional<double> t_clear {};
};

/// The side-car's `options.ntsycs*` fields over the defaults; an
/// unknown enum value is an error.
[[nodiscard]] std::expected<NtsycsOptions, std::string> ntsycs_options(
    const DynamicOptions& o);

/// ζ [fraction] of the NTSyCS formula (Art. 5-39) for R = A2 / A1.
[[nodiscard]] double ntsycs_zeta(double ratio) noexcept;

/// The damping estimate of one signal (Art. 5-39).
struct DampingEstimate
{
  bool oscillating {false};  ///< at least one full period measured
  double zeta {std::numeric_limits<double>::quiet_NaN()};  ///< first pair
  double zeta_min {std::numeric_limits<double>::quiet_NaN()};  ///< all pairs
  double a1 {0.0};  ///< half swing of the first measured cycle
  double a2 {0.0};  ///< ... one period later
  double t_a1 {0.0};  ///< time of A1's first extremum [s]
  double period_s {0.0};
  int pairs {0};  ///< A1/A2 pairs measured
  int skipped {0};  ///< irregular leading cycles skipped
};

/// ζ of x(t) from t_start on (the A1/A2 rule with the peak-to-trough
/// amplitudes; extrema refined by a parabola through three samples).
[[nodiscard]] DampingEstimate damping_from_peaks(std::span<const double> t,
                                                 std::span<const double> x,
                                                 double t_start,
                                                 double noise_share,
                                                 double min_swing);

/// Voltage-recovery quantities of one |V| trace (Art. 5-34).
struct VoltageRecovery
{
  double v_min_after {std::numeric_limits<double>::infinity()};
  double t_v_min {0.0};
  double low_max_s {0.0};  ///< longest stay below v_low after t_clear
  double t_low_start {0.0};
  /// that stay lasts until the end of the run (its length is a lower
  /// bound); also when the run has nothing after t_clear
  bool low_open {false};
  double v_final {0.0};
  /// time from the contingency to the last exit of the band [s]
  double settle_s {0.0};
  bool settled {true};  ///< in the band at the end of the run
};

[[nodiscard]] VoltageRecovery voltage_recovery(std::span<const double> t,
                                               std::span<const double> v,
                                               double t_contingency,
                                               double t_clear,
                                               const NtsycsOptions& o);

/// Time [s] with x inside [lo, hi] for t >= t0 (piecewise linear x).
[[nodiscard]] double time_in_range(std::span<const double> t,
                                   std::span<const double> x,
                                   double t0,
                                   double lo,
                                   double hi);

/// A band of the Art. 3-10 table at 50 Hz: (lo, hi] and the minimum
/// operating time per column [s] (inf: permanent; 0: optional / forced
/// disconnection).
struct FrequencyBand
{
  double lo_hz {0.0};
  double hi_hz {0.0};
  double hydro_s {0.0};
  double thermal_s {0.0};
  double ibr_s {0.0};
  double storage_s {0.0};
  [[nodiscard]] double allowed_s(FrequencyTechnology tech) const noexcept;
};

/// The Art. 3-10 table, with the ranges below 47 Hz and above 53 Hz
/// (no operating time) closing it.
[[nodiscard]] std::span<const FrequencyBand> ntsycs_frequency_bands() noexcept;

/// Centre-of-inertia quantities of the machines (Art. 5-43).
struct CoiMachine
{
  std::string name {};
  double hs {0.0};  ///< H·S [MW·s]
  std::vector<double> delta {};  ///< [rad], per sample
  std::vector<double> dw {};  ///< [p.u.], per sample (may be empty)
  /// in service until this time [s] (tripped), else +inf
  double t_out {std::numeric_limits<double>::infinity()};
};

struct CoiAngles
{
  std::vector<double> delta_coi {};  ///< per sample [rad]
  std::vector<double> dw_coi {};  ///< per sample [p.u.]
  int representative {-1};  ///< machine index (-1: none)
};

/// The COI angle / speed (H·S-weighted over the machines in service at
/// each sample) and the representative machine (closest to the COI at
/// the first sample among those with H·S >= share · max).
[[nodiscard]] CoiAngles coi_angles(std::span<const double> t,
                                   std::span<const CoiMachine> machines,
                                   double min_hs_share);

/// One row of the compliance table.
struct NtsycsRow
{
  std::string criterion {};  ///< voltage_min, voltage_low, ...
  std::string article {};  ///< NTSyCS article
  std::string element {};  ///< bus, line, machine or signal
  double value {0.0};
  double limit {0.0};
  /// value − limit or limit − value: >= 0 met
  double margin {0.0};
  std::string unit {};
  /// not_evaluated: the run does not measure it (`value` may be NaN)
  Verdict verdict {Verdict::not_evaluated};
  double t {0.0};  ///< when the value is reached [s]
  std::string detail {};
};

struct NtsycsReport
{
  double t_contingency {0.0};
  double t_clear {0.0};
  double t_end {0.0};
  std::vector<NtsycsRow> rows {};
  /// worst row per criterion: a failed one, else one not evaluated, else
  /// the least margin
  std::vector<NtsycsRow> summary {};
  std::vector<std::string> notes {};
  /// Of all the rows together; not_evaluated without rows.
  [[nodiscard]] Verdict verdict() const noexcept;
};

/// Every criterion on @p traj (every unknown, as `Simulation::run`
/// records it) of @p sim built from @p net and @p dyn.  A criterion with
/// nothing to measure (no machine, no line, no sample in its window) has a
/// not_evaluated row: every criterion is always in the report.
[[nodiscard]] std::expected<NtsycsReport, std::string> evaluate_ntsycs(
    const Simulation& sim,
    const NetworkCase& net,
    const DynamicSystem& dyn,
    const Trajectory& traj,
    const NtsycsOptions& o);

/// `ntsycs_compliance` and `ntsycs_summary` (.csv / .parquet) in @p dir.
[[nodiscard]] std::expected<void, std::string> write_ntsycs(
    const NtsycsReport& r,
    const std::filesystem::path& dir,
    TrajectoryFormat format);

/// The summary through spdlog (one line per criterion, then the verdict).
void log_ntsycs(const NtsycsReport& r);

}  // namespace gtopt::stab
