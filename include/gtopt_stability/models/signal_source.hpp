// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      signal_source.hpp
 * @brief     What a controller block graph reads and drives: SignalSource
 * @date      2026-12-07
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * A block-graph endpoint is "<scope>.<signal>".  The scope names a
 * `SignalSource`: today the device the controller is bound to (a
 * synchronous machine, scope "machine"; a converter, scope "converter").
 * The scope is everything before the LAST '.', so measurements of other
 * network elements take the same form later without touching this
 * interface: "bus.<uid>.v", "branch.<uid>.p" are a source with scope
 * "bus.<uid>" / "branch.<uid>" and the signal "v" / "p", supplied by a
 * resolver of the controller build (REPC_A: the point of interconnection
 * P/Q and a remote bus V/f).
 *
 * A source signal is either
 *  - an unknown of the source (Δω, Ip): `signal_var`, bound when the
 *    controller declares its own unknowns (the source declared before);
 *  - a value with its sparse gradient over the unknowns
 *    (`signal_value`, e.g. Pe);
 * the terminal-bus voltage (`vt`, `vt_re`, `vt_im`) is read by the
 * controller itself from `signal_bus()`.
 *
 * A sink is an input port of the source the controller drives with one
 * of its unknowns (Efd, Pm, Ipcmd); its steady-state value (`sink_initial`)
 * is what the controller is initialised backward from.  One driver per
 * sink: a second `connect_sink` on the same port fails.  Fan-out (a plant
 * controller feeding several converters) goes through slot signals: one
 * producer output read by every consumer input (build_controllers).
 */

#pragma once

#include <array>
#include <cstddef>
#include <limits>
#include <optional>
#include <span>
#include <string_view>

#include <gtopt_stability/models/context.hpp>

namespace gtopt::stab
{

/// A value and its sparse gradient over the unknowns.
struct SignalValue
{
  static constexpr std::size_t k_max = 12;
  double value {0.0};
  std::array<VarIdx, k_max> col {};
  std::array<double, k_max> d {};
  std::size_t n {0};
  void add(VarIdx c, double v);
};

/// A device whose quantities controller graphs read and drive.
class SignalSource
{
public:
  SignalSource() = default;
  SignalSource(const SignalSource&) = delete;
  SignalSource& operator=(const SignalSource&) = delete;
  SignalSource(SignalSource&&) = delete;
  SignalSource& operator=(SignalSource&&) = delete;

  /// Endpoint scope: "machine" | "converter" (later "bus.<uid>", ...).
  [[nodiscard]] virtual std::string_view signal_scope() const noexcept = 0;
  /// Model and name of the source (error messages).
  [[nodiscard]] virtual std::string_view signal_model() const noexcept = 0;
  [[nodiscard]] virtual std::string_view signal_name() const noexcept = 0;
  /// The bus whose voltage `vt`, `vt_re`, `vt_im` read.
  [[nodiscard]] virtual int signal_bus() const noexcept = 0;

  /// MVA base of the source (the `<scope>.mbase` constant); NaN: none.
  [[nodiscard]] virtual double signal_mbase() const noexcept
  {
    return std::numeric_limits<double>::quiet_NaN();
  }

  /// Handle of the source signal `sig` (`pe`), -1 when the scope has no
  /// such signal name.
  [[nodiscard]] virtual int find_signal(
      std::string_view sig) const noexcept = 0;
  /// The signal exists on this source (GENCLS has no field current).
  [[nodiscard]] virtual bool has_signal(int /*id*/) const noexcept
  {
    return true;
  }
  /// The signal is an unknown of the source (bound through `signal_var`).
  [[nodiscard]] virtual bool signal_is_unknown(int /*id*/) const noexcept
  {
    return false;
  }
  /// That unknown (valid after the source declared its unknowns).
  [[nodiscard]] virtual MaybeVar signal_var(int /*id*/) const noexcept
  {
    return {};
  }
  /// The value and its gradient at z; nullopt: not available.
  /// `initializing`: the steady state being initialised (inputs driven
  /// by controllers not initialised yet read their initial values).
  [[nodiscard]] virtual std::optional<SignalValue> signal_value(
      int id, std::span<const double> z, bool initializing) const = 0;

  /// Handle of the sink port `sig` (`efd`), -1 when none.
  [[nodiscard]] virtual int find_sink(std::string_view sig) const noexcept = 0;
  /// Drive the sink with unknown `var`; false when it already has a
  /// driver.
  [[nodiscard]] virtual bool connect_sink(int id, VarIdx var) = 0;
  /// Steady-state value of the sink (after the source's initialisation).
  [[nodiscard]] virtual double sink_initial(int id) const = 0;

protected:
  ~SignalSource() = default;
};

/// "<scope>.<signal>" split at the last '.' (no '.': empty scope).
struct EndpointParts
{
  std::string_view scope {};
  std::string_view signal {};
};

[[nodiscard]] constexpr EndpointParts split_endpoint(
    std::string_view e) noexcept
{
  const auto dot = e.rfind('.');
  if (dot == std::string_view::npos) {
    return {.scope = {}, .signal = e};
  }
  return {.scope = e.substr(0, dot), .signal = e.substr(dot + 1)};
}

}  // namespace gtopt::stab
