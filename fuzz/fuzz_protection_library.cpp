// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      fuzz_protection_library.cpp
 * @brief     libFuzzer target: a protection library merged into a fixed
 *            side-car, overrides applied, then tier-1 validation
 *
 * Input: "<library JSON>\0<side-car dyn.json>" (no NUL: the library on
 * the Kundur EDAC side-car).  Errors are the expected outcome.
 */

#include <cstddef>
#include <cstdint>
#include <string>

#include <gtopt_stability/protection_library.hpp>
#include <gtopt_stability/simulation.hpp>
#include <gtopt_stability/validate_case.hpp>

#include "fuzz_util.hpp"

namespace fz = gtopt::stab::fuzz;

extern "C" int LLVMFuzzerTestOneInput(const std::uint8_t* data,
                                      std::size_t size)
{
  const auto parts = fz::split_parts(fz::as_text(data, size), 2);
  auto lib = gtopt::stab::parse_protection_library(std::string {parts[0]});
  if (!lib) {
    return 0;
  }
  static const std::string k_dir = std::string {GTOPT_STAB_CASES_DIR};
  static const auto net =
      gtopt::stab::load_network_case(k_dir + "/kundur_k2a/k2a.json");
  auto dyn = parts.size() > 1
      ? gtopt::stab::parse_dynamic_system(std::string {parts[1]})
      : gtopt::stab::load_dynamic_system(k_dir
                                         + "/kundur_edac/k2a_edac.dyn.json");
  if (!dyn || !net) {
    return 0;
  }
  if (!gtopt::stab::merge_protection_library(*dyn, *lib, "fuzz")) {
    return 0;
  }
  if (!gtopt::stab::apply_protection_overrides(*dyn, "fuzz")) {
    return 0;
  }
  (void)gtopt::stab::error_text(
      gtopt::stab::validate_case(*net, *dyn, {.t_end = 0.02}));
  return 0;
}
