// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      json_text.hpp
 * @brief     Checks of a JSON document's text before daw parses it.
 */
#pragma once

#include <expected>
#include <format>
#include <string>
#include <string_view>

#include <gtopt/constraint_parser.hpp>

namespace gtopt::stab
{

/// The text must be valid UTF-8 (gtopt::find_invalid_utf8).  A string
/// member with invalid UTF-8 parses, but daw's serializer then reads past
/// the string while decoding it (ASan stack-buffer-overflow in
/// daw/utf8/core.h, found by fuzz_protection_library when a library
/// duplicate is compared): such input is refused at the door.
[[nodiscard]] inline std::expected<void, std::string> require_utf8(
    std::string_view text)
{
  if (const auto bad = gtopt::find_invalid_utf8(text)) {
    return std::unexpected(
        std::format("JSON: not valid UTF-8 at byte {}", *bad));
  }
  return {};
}

}  // namespace gtopt::stab
