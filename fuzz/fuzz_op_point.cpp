// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      fuzz_op_point.cpp
 * @brief     libFuzzer target: the gtopt operating-point tables
 *            (`ac_check_op_<class>_s*_p*`, CSV through Arrow) that
 *            `--gtopt-case` reads, and the `--block s,t,b` key parser
 *
 * Input: "<key text>\0<meta>\0<bus>\0<generator>\0<demand>\0<line>\0
 * <dclink>" (CSV texts; missing parts: no such table).  Errors are the
 * expected outcome; nothing may crash, throw or read out of bounds.
 */

#include <array>
#include <cstddef>
#include <cstdint>
#include <format>
#include <string_view>

#include <gtopt_stability/gtopt_case.hpp>

#include "fuzz_util.hpp"

namespace fz = gtopt::stab::fuzz;

extern "C" int LLVMFuzzerTestOneInput(const std::uint8_t* data,
                                      std::size_t size)
{
  constexpr std::array<std::string_view, 6> k_classes {
      "meta",
      "bus",
      "generator",
      "demand",
      "line",
      "dclink",
  };
  const auto parts = fz::split_parts(fz::as_text(data, size), 7);
  const auto key =
      gtopt::stab::parse_op_key(parts[0]).value_or(gtopt::stab::OpKey {});
  const auto dir = fz::fresh_dir("op_point");
  for (std::size_t i = 1; i < parts.size(); ++i) {
    fz::write_file(
        dir / std::format("ac_check_op_{}_s1_p1.csv", k_classes[i - 1]),
        parts[i]);
  }
  [[maybe_unused]] const auto op = gtopt::stab::read_operating_point(dir, key);
  return 0;
}
