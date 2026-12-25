// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      verdict.hpp
 * @brief     Pass / fail / not evaluated, shared by every criterion
 * @date      2026-12-23
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * One type for the oracle's margins and the NTSyCS rows: a criterion that
 * was never measured (the run ended before its window, no sample, a
 * non-finite value) is `not_evaluated`, and is never counted as met.
 */

#pragma once

#include <cmath>
#include <cstdint>
#include <string_view>

namespace gtopt::stab
{

/// In the order of `combined`: a violation is known whatever else is not
/// measured; a set passes only when every member does.
enum class Verdict : std::uint8_t
{
  pass = 0,
  not_evaluated = 1,
  fail = 2,
};

/// "pass", "not_evaluated", "fail".
[[nodiscard]] constexpr std::string_view verdict_name(Verdict v) noexcept
{
  switch (v) {
    case Verdict::pass:
      return "pass";
    case Verdict::not_evaluated:
      return "not_evaluated";
    case Verdict::fail:
      return "fail";
  }
  return "not_evaluated";
}

/// The verdict of two criteria (or of one criterion in two runs) together.
[[nodiscard]] constexpr Verdict combined(Verdict a, Verdict b) noexcept
{
  return a < b ? b : a;
}

/// Of a signed margin (>= 0: met); one that is not finite was not measured.
[[nodiscard]] inline Verdict margin_verdict(double margin) noexcept
{
  if (!std::isfinite(margin)) {
    return Verdict::not_evaluated;
  }
  return margin >= 0.0 ? Verdict::pass : Verdict::fail;
}

}  // namespace gtopt::stab
