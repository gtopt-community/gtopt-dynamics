// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      fuzz_case_json.cpp
 * @brief     libFuzzer target: network + dynamic JSON parse and the tier-1
 *            validation (validate_case)
 *
 * Input: "<network JSON>\x00<dynamic JSON>" (no NUL: the whole input is
 * tried as both).  Parse errors are the expected outcome; validation must
 * never crash, throw, or read out of bounds on whatever parses.
 */

#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>

#include <gtopt_stability/simulation.hpp>
#include <gtopt_stability/validate_case.hpp>

extern "C" int LLVMFuzzerTestOneInput(const std::uint8_t* data,
                                      std::size_t size)
{
  // NOLINTNEXTLINE(cppcoreguidelines-pro-type-reinterpret-cast)
  const std::string_view text {reinterpret_cast<const char*>(data), size};
  const auto cut = text.find('\0');
  const auto net_text =
      cut == std::string_view::npos ? text : text.substr(0, cut);
  const auto dyn_text =
      cut == std::string_view::npos ? text : text.substr(cut + 1);
  auto net = gtopt::stab::parse_network_case(std::string {net_text});
  auto dyn = gtopt::stab::parse_dynamic_system(std::string {dyn_text});
  if (net && dyn) {
    const auto r = gtopt::stab::validate_case(*net, *dyn, {.t_end = 10.0});
    (void)gtopt::stab::error_text(r);
  }
  return 0;
}
