// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      network_util.hpp
 * @brief     Branch stamps, zero-impedance policy and islands of a case
 * @date      2026-12-07
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * The load flow and the network DAE take a line's stamp from the same
 * place: gtopt's `acpf::Branch` and `acpf::branch_blocks` under the
 * case's `acpf::ZeroImpedanceMode` (the one policy enum of gtopt's power
 * flow, AC-OPF and loader).  The islands (connected components of the
 * energised lines) give each its own load-flow slack.
 */

#pragma once

#include <cstddef>
#include <expected>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

#include <gtopt/ac_power_flow.hpp>
#include <gtopt_stability/network.hpp>

namespace gtopt::stab
{

/// `options.zero_impedance`: "floor" | "open"; unset: nullopt (a
/// zero-impedance line is then an error).  "merge" is refused (only a
/// `--gtopt-case` merges buses, at load).
[[nodiscard]] std::expected<std::optional<acpf::ZeroImpedanceMode>, std::string>
zero_impedance_mode(const CaseOptions& o);

/// The acpf branch of `l` between bus positions `a` and `b` (impedance
/// as given, shift in radians).
[[nodiscard]] acpf::Branch acpf_branch(const StabLine& l, int a, int b);

/// True when `l` has zero series impedance (|z| < acpf::k_min_branch_z).
[[nodiscard]] bool zero_impedance(const StabLine& l) noexcept;

/// In the network at t = 0: active, and not a zero-impedance line under
/// `open`.
[[nodiscard]] bool line_energised(
    const StabLine& l, std::optional<acpf::ZeroImpedanceMode> zero) noexcept;

/// uid -> position in an element array, built in one pass (the first
/// of a repeated uid, as a linear find; the validator reports repeats).
template<class Array>
[[nodiscard]] std::unordered_map<Uid, int> uid_index(const Array& a)
{
  std::unordered_map<Uid, int> out;
  out.reserve(a.size());
  for (std::size_t i = 0; i < a.size(); ++i) {
    out.try_emplace(a[i].uid, static_cast<int>(i));
  }
  return out;
}

/// Connected components of the buses through the energised lines.
struct Islands
{
  std::vector<int> of_bus {};  ///< island per bus (bus_array order)
  int count {0};  ///< numbered by their first bus
};

/// Lines whose ends are unknown buses are ignored (the validator
/// reports them).
[[nodiscard]] Islands bus_islands(const NetworkCase& nc,
                                  std::optional<acpf::ZeroImpedanceMode> zero);

}  // namespace gtopt::stab
