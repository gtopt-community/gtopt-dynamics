// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      network_util.cpp
 * @brief     Branch stamps, zero-impedance policy and islands of a case
 * @date      2026-12-07
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 */

#include <algorithm>
#include <cctype>
#include <format>
#include <numbers>
#include <numeric>
#include <ranges>

#include <gtopt/ac_network.hpp>
#include <gtopt_stability/network_util.hpp>

namespace gtopt::stab
{

std::expected<std::optional<acpf::ZeroImpedanceMode>, std::string>
zero_impedance_mode(const CaseOptions& o)
{
  if (!o.zero_impedance) {
    return std::optional<acpf::ZeroImpedanceMode> {};
  }
  std::string m = *o.zero_impedance;
  std::ranges::transform(m,
                         m.begin(),
                         [](unsigned char c)
                         { return static_cast<char>(std::tolower(c)); });
  if (m == "floor") {
    return acpf::ZeroImpedanceMode::floor;
  }
  if (m == "open") {
    return acpf::ZeroImpedanceMode::open;
  }
  return std::unexpected(std::format(
      "options.zero_impedance '{}': expected floor or open (merge only "
      "with --gtopt-case)",
      *o.zero_impedance));
}

acpf::Branch acpf_branch(const StabLine& l, int a, int b)
{
  return acpf::Branch {
      .from = a,
      .to = b,
      .r = l.r,
      .x = l.x,
      .tap = l.tap.value_or(1.0),
      .b = l.b.value_or(0.0),
      .shift = l.shift.value_or(0.0) * std::numbers::pi / 180.0,
  };
}

bool zero_impedance(const StabLine& l) noexcept
{
  return acpf::is_zero_impedance(acpf::Branch {.r = l.r, .x = l.x});
}

bool line_energised(const StabLine& l,
                    std::optional<acpf::ZeroImpedanceMode> zero) noexcept
{
  if (!l.active.value_or(true)) {
    return false;
  }
  return !(zero == acpf::ZeroImpedanceMode::open && zero_impedance(l));
}

Islands bus_islands(const NetworkCase& nc,
                    std::optional<acpf::ZeroImpedanceMode> zero)
{
  const auto nb = nc.bus_array.size();
  std::vector<std::size_t> parent(nb);
  std::ranges::iota(parent, std::size_t {0});
  const auto find = [&](std::size_t i)
  {
    while (parent[i] != i) {
      parent[i] = parent[parent[i]];
      i = parent[i];
    }
    return i;
  };
  const auto index = uid_index(nc.bus_array);
  const auto pos = [&](Uid uid) -> std::optional<std::size_t>
  {
    const auto it = index.find(uid);
    if (it == index.end()) {
      return std::nullopt;
    }
    return static_cast<std::size_t>(it->second);
  };
  for (const auto& l : nc.line_array) {
    if (!line_energised(l, zero)) {
      continue;
    }
    const auto a = pos(l.bus_a);
    const auto b = pos(l.bus_b);
    if (!a || !b) {
      continue;
    }
    const auto ra = find(*a);
    const auto rb = find(*b);
    if (ra != rb) {
      parent[std::max(ra, rb)] = std::min(ra, rb);  // root: first bus
    }
  }
  Islands out;
  out.of_bus.assign(nb, -1);
  std::vector<int> id(nb, -1);
  for (std::size_t i = 0; i < nb; ++i) {
    const auto r = find(i);
    if (id[r] < 0) {
      id[r] = out.count++;
    }
    out.of_bus[i] = id[r];
  }
  return out;
}

}  // namespace gtopt::stab
