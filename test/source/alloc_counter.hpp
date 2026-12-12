// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      alloc_counter.hpp
 * @brief     Heap allocation counting of the current thread (tests)
 *
 * alloc_counter.cpp replaces the global operator new of the test binary;
 * it counts calls and bytes of the calling thread between start and stop.
 * Kept in its own TU: inlined into a caller, g++ flags the malloc / free
 * pair as -Wmismatched-new-delete.
 */
#pragma once

#include <cstdint>

namespace gtopt::stab::test
{

struct AllocCounts
{
  std::int64_t calls {0};
  std::int64_t bytes {0};
};

void alloc_counter_start() noexcept;
[[nodiscard]] AllocCounts alloc_counter_stop() noexcept;

}  // namespace gtopt::stab::test
