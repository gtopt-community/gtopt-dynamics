// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      playback.hpp
 * @brief     Playback ("play-in") of a recorded boundary voltage
 * @date      2026-12-08
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * Model validation against recorded disturbances (NERC MOD-026 /
 * MOD-027, the WECC model validation guideline) drives the point of
 * interconnection of a plant with the voltage a PMU or a disturbance
 * recorder measured there and compares the simulated P, Q and current
 * of the plant with the recorded ones (PSS/E PLAYINGEN, PowerFactory
 * measurement files).  Here the boundary is an ideal voltage source of
 * the network (the infinite bus of `NetworkDae`) whose voltage follows
 * a `PlaybackWaveform`:
 *
 *   E(t) = |E| ∠ (θ_lf + Δθ(t)),
 *   |E| = |V_lf| · vm(τ)/vm(τ0)  ("relative", default) or
 *         |V_lf| + vm(τ) − vm(τ0)  ("offset", p.u. deviations),
 *   Δθ(t) = va(τ) − va(τ0), or 2π ∫_{τ0}^{τ} (f − f_nominal) ds,
 *
 * τ = t + t_offset the recording time, τ0 = t_offset.  Magnitude and
 * angle are interpolated linearly between samples (the frequency too, so
 * its angle is the exact integral of the linear frequency, quadratic
 * between samples).  Before the first / after the last sample the end
 * magnitude, angle and frequency hold.  Both forms give E(0) = V_lf, so
 * the initial point is the load flow's; the simulation warns when an
 * offset series in p.u. starts away from |V_lf| (the boundary
 * generator's voltage set-point should be the recorded one).
 *
 * Series files (`Playback::file`) are read with gtopt's readers
 * (CSV: `read_csv_table_file`; Parquet, in a build with Arrow:
 * `parquet_read_table`); COMTRADE
 * and PMU archives are converted to such a file by the Python tool
 * (python/gtopt_stability_playback).
 */

#pragma once

#include <complex>
#include <cstdint>
#include <expected>
#include <filesystem>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include <gtopt_stability/dynamic.hpp>

namespace gtopt::stab
{

enum class PlaybackMagnitude : std::uint8_t
{
  relative,  ///< |V_lf| · vm(τ)/vm(τ0)
  offset,  ///< |V_lf| + vm(τ) − vm(τ0)
};

/// "relative" | "offset" (unset: relative); nullopt otherwise.
[[nodiscard]] std::optional<PlaybackMagnitude> parse_playback_magnitude(
    const OptName& s) noexcept;

/// Why @p rec cannot be played (nullopt: it can): the checks of
/// `PlaybackWaveform::make`, also run by `validate_case` (family
/// `playback`).
[[nodiscard]] std::optional<std::string> playback_problem(const Playback& rec);

/// A recorded boundary voltage on the simulation clock.
class PlaybackWaveform
{
public:
  [[nodiscard]] static std::expected<PlaybackWaveform, std::string> make(
      const Playback& rec, double f_system);

  /// Magnitude at simulation time @p t: the factor vm(τ)/vm(τ0)
  /// (relative) or the deviation vm(τ) − vm(τ0) [p.u.] (offset).
  [[nodiscard]] double magnitude(double t) const noexcept;
  /// Δθ(t) [rad] (0 at t = 0).
  [[nodiscard]] double angle(double t) const noexcept;
  /// The source voltage at @p t for the load-flow voltage @p e0.
  [[nodiscard]] std::complex<double> voltage(
      double t, std::complex<double> e0) const noexcept;
  /// Frequency deviation of the source at @p t [p.u. of f_nominal]
  /// (dΔθ/dt / ω_n; piecewise constant for an angle series).
  [[nodiscard]] double frequency_deviation(double t) const noexcept;

  [[nodiscard]] PlaybackMagnitude mode() const noexcept { return m_mode_; }
  /// Largest integrator step while playing (+inf: none).
  [[nodiscard]] double max_step() const noexcept { return m_max_step_; }
  /// Sample times on the simulation clock.
  [[nodiscard]] std::span<const double> times() const noexcept { return m_t_; }
  /// The recorded magnitude at t = 0, vm(τ0) [p.u. after v_base].
  [[nodiscard]] double magnitude_at_start() const noexcept { return m_vm0_; }

private:
  /// Index k of the interval [t_k, t_k+1) holding @p t (clamped).
  [[nodiscard]] std::size_t interval(double t) const noexcept;
  [[nodiscard]] double raw_magnitude(double t) const noexcept;
  [[nodiscard]] double raw_angle(double t) const noexcept;

  std::vector<double> m_t_ {};  ///< simulation time of the samples
  std::vector<double> m_vm_ {};  ///< p.u. (after v_base)
  /// angle series [rad] (va mode) or the integral at the samples (f mode)
  std::vector<double> m_th_ {};
  /// frequency mode: ω_n·(f − f_n)/f_n at the samples [rad/s]; empty: va
  std::vector<double> m_w_ {};
  double m_vm0_ {1.0};  ///< vm(τ0)
  double m_th0_ {0.0};  ///< θ(τ0)
  double m_omega_n_ {0.0};  ///< 2π f_nominal
  PlaybackMagnitude m_mode_ {PlaybackMagnitude::relative};
  double m_max_step_ {0.0};
};

/// Read @p rec's `file` (relative to @p dir; `.parquet` through
/// `parquet_read_table`, else CSV through `read_csv_table_file`, incl.
/// `.csv.gz` / `.csv.zst`) into its inline arrays; the file is cleared.
/// Numeric columns only; a missing optional column (vm, va, f) leaves
/// that array empty, a missing time column is an error.
[[nodiscard]] std::expected<void, std::string> load_playback_file(
    Playback& rec, const std::filesystem::path& dir);

/// `load_playback_file` for every playback of @p dyn with a file,
/// relative to the side-car @p sidecar's directory.
[[nodiscard]] std::expected<void, std::string> load_playback_files(
    DynamicSystem& dyn, const std::filesystem::path& sidecar);

}  // namespace gtopt::stab
