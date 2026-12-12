// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      error_of.hpp
 * @brief     The error of a std::expected, safe inside a doctest message
 *
 * doctest builds the message of REQUIRE_MESSAGE / CHECK_MESSAGE lazily and
 * also stringifies it on a SUCCESSFUL assert when run with `-s`
 * (--success).  `REQUIRE_MESSAGE(x.has_value(), x.error())` then calls
 * `error()` on an expected that holds a value: undefined behaviour (a
 * SIGSEGV, and doctest's handler then deadlocks on its reporter mutex:
 * the 3 h hang of the IEEE 39 test on the bench host).  Write
 * `REQUIRE_MESSAGE(x.has_value(), error_of(x))` instead.
 */
#pragma once

#include <expected>
#include <string>

namespace gtopt::stab::test
{

/// x.error() as a string (its `message` member for a structured error,
/// such as EnvError), or "" when x holds a value.
template<class T, class E>
[[nodiscard]] std::string error_of(const std::expected<T, E>& x)
{
  if (x.has_value()) {
    return {};
  }
  if constexpr (requires { std::string {x.error().message}; }) {
    return std::string {x.error().message};
  } else {
    return std::string {x.error()};
  }
}

}  // namespace gtopt::stab::test
