// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      fuzz_util.hpp
 * @brief     Helpers of the libFuzzer targets: split an input into parts,
 *            write parts as files in a private scratch directory
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <string>
#include <string_view>
#include <system_error>
#include <vector>

#include <gtopt/platform/process.hpp>

namespace gtopt::stab::fuzz
{

/// The input as text.
inline std::string_view as_text(const std::uint8_t* data, std::size_t size)
{
  // NOLINTNEXTLINE(cppcoreguidelines-pro-type-reinterpret-cast)
  return {reinterpret_cast<const char*>(data), size};
}

/// Parts separated by NUL bytes (at most `max_parts`; the last part keeps
/// the rest, NULs included).
inline std::vector<std::string_view> split_parts(std::string_view text,
                                                 std::size_t max_parts)
{
  std::vector<std::string_view> out;
  while (out.size() + 1 < max_parts) {
    const auto cut = text.find('\0');
    if (cut == std::string_view::npos) {
      break;
    }
    out.push_back(text.substr(0, cut));
    text.remove_prefix(cut + 1);
  }
  out.push_back(text);
  return out;
}

/// A private scratch directory of this process (made once, emptied by
/// `fresh_dir`), under $TMPDIR; removed at normal process exit, so the
/// corpus replay tests leave nothing behind (a crash keeps it).
inline const std::filesystem::path& scratch_root()
{
  struct Root
  {
    std::filesystem::path path;
    Root()
    {
      // $TMPDIR on POSIX, GetTempPathW on Windows (never a fixed /tmp)
      path = std::filesystem::temp_directory_path()
          / ("gtopt-stab-fuzz-"
             + std::to_string(gtopt::platform::current_pid()));
      std::filesystem::create_directories(path);
    }
    Root(const Root&) = delete;
    Root(Root&&) = delete;
    Root& operator=(const Root&) = delete;
    Root& operator=(Root&&) = delete;
    ~Root()
    {
      std::error_code ec;
      std::filesystem::remove_all(path, ec);
    }
  };
  static const Root root;
  return root.path;
}

/// An empty directory `name` under the scratch root.
inline std::filesystem::path fresh_dir(std::string_view name)
{
  auto d = scratch_root() / name;
  std::error_code ec;
  std::filesystem::remove_all(d, ec);
  std::filesystem::create_directories(d);
  return d;
}

inline void write_file(const std::filesystem::path& p, std::string_view text)
{
  std::ofstream out(p, std::ios::binary | std::ios::trunc);
  out.write(text.data(), static_cast<std::streamsize>(text.size()));
}

}  // namespace gtopt::stab::fuzz
