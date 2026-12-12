// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * Corpus replay driver for the regular (non-libFuzzer) build: runs
 * LLVMFuzzerTestOneInput once per file of each directory (or file)
 * argument, in name order.  A crash, a sanitizer report or an escaping
 * exception fails the process, so the committed corpus (seeds and past
 * crash inputs) is an ordinary ctest.  No mutation: the long fuzzing
 * runs stay opt-in (GTOPT_STABILITY_BUILD_FUZZERS).
 */
#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <print>
#include <span>
#include <vector>

// NOLINTNEXTLINE(readability-identifier-naming): libFuzzer's entry point
extern "C" int LLVMFuzzerTestOneInput(const std::uint8_t* data,
                                      std::size_t size);

namespace
{

std::vector<std::filesystem::path> replay_inputs(std::span<char* const> args)
{
  std::vector<std::filesystem::path> files;
  for (const char* a : args) {
    const std::filesystem::path p {a};
    if (std::filesystem::is_directory(p)) {
      for (const auto& e : std::filesystem::directory_iterator(p)) {
        if (e.is_regular_file()) {
          files.push_back(e.path());
        }
      }
    } else {
      files.push_back(p);
    }
  }
  std::ranges::sort(files);
  return files;
}

int replay(std::span<char* const> args)
{
  const auto files = replay_inputs(args);
  if (files.empty()) {
    std::println(stderr, "replay: no corpus input given");
    return 2;
  }
  for (const auto& f : files) {
    std::ifstream in(f, std::ios::binary);
    if (!in) {
      std::println(stderr, "replay: cannot read {}", f.string());
      return 2;
    }
    const std::vector<std::uint8_t> bytes {
        std::istreambuf_iterator<char> {in},
        std::istreambuf_iterator<char> {},
    };
    (void)LLVMFuzzerTestOneInput(bytes.data(), bytes.size());
  }
  std::println("replay: {} input(s) OK", files.size());
  return 0;
}
}  // namespace

int main(int argc, char** argv)
{
  // an exception out of a harness is a finding, as under libFuzzer
  try {
    return replay(std::span<char* const> {
        argv,
        static_cast<std::size_t>(argc),
    }
                      .subspan(1));
  } catch (const std::exception& e) {
    (void)std::fputs("replay: uncaught exception: ", stderr);
    (void)std::fputs(e.what(), stderr);
    (void)std::fputs("\n", stderr);
  } catch (...) {
    (void)std::fputs("replay: uncaught non-standard exception\n", stderr);
  }
  return 1;
}
