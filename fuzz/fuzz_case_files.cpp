// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      fuzz_case_files.cpp
 * @brief     libFuzzer target: multi-file case sets (merge_by_uid of the
 *            network and dyn.json file sets, protection libraries)
 *
 * Input: byte 0 picks the kind (even: network, odd: dynamic), the rest is
 * up to four files separated by NUL, written as part0.json ... in a
 * private directory; the dynamic kind also writes the last part as
 * `lib.json`, so a side-car's `protection_files: ["lib.json"]` loads it.
 * Merge errors are the expected outcome; nothing may crash, throw or
 * read out of bounds.
 */

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <format>
#include <string>
#include <vector>

#include <gtopt_stability/case_files.hpp>
#include <gtopt_stability/protection_library.hpp>
#include <gtopt_stability/simulation.hpp>
#include <gtopt_stability/validate_case.hpp>

#include "fuzz_util.hpp"

namespace fz = gtopt::stab::fuzz;

extern "C" int LLVMFuzzerTestOneInput(const std::uint8_t* data,
                                      std::size_t size)
{
  if (size < 1) {
    return 0;
  }
  const bool dynamic = (data[0] & 1U) != 0;
  const auto parts = fz::split_parts(fz::as_text(data + 1, size - 1), 4);
  const auto dir = fz::fresh_dir("case_files");
  std::vector<std::filesystem::path> files;
  for (std::size_t i = 0; i < parts.size(); ++i) {
    files.push_back(dir / std::format("part{}.json", i));
    fz::write_file(files.back(), parts[i]);
  }
  using gtopt::stab::CaseFileKind;
  const auto kind = dynamic ? CaseFileKind::dynamic : CaseFileKind::network;
  [[maybe_unused]] const auto merged =
      gtopt::stab::merge_case_file_set(files, kind);
  if (!dynamic) {
    [[maybe_unused]] const auto net = gtopt::stab::load_network_files(files);
    return 0;
  }
  fz::write_file(dir / "lib.json", parts.back());
  [[maybe_unused]] const auto lib =
      gtopt::stab::parse_protection_library(std::string {parts.back()});
  auto dyn = gtopt::stab::load_dynamic_files(files);
  if (dyn) {
    static const auto net = gtopt::stab::load_network_case(
        std::string {GTOPT_STAB_CASES_DIR} + "/psd_three_bus/three_bus.json");
    if (net) {
      (void)gtopt::stab::error_text(
          gtopt::stab::validate_case(*net, *dyn, {.t_end = 0.02}));
    }
  }
  return 0;
}
