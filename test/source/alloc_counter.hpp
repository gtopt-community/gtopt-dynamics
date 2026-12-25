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
  /// bytes allocated and not freed between start and stop (usable
  /// sizes; frees of blocks from before start count against it)
  std::int64_t live_bytes {0};
};

void alloc_counter_start() noexcept;
[[nodiscard]] AllocCounts alloc_counter_stop() noexcept;

/// Heap bytes in use by the process (glibc `mallinfo2().uordblks`); 0
/// where the C library has no such query (MinGW / Windows, musl).  For
/// printed diagnostics only, never for a check.
[[nodiscard]] std::int64_t heap_in_use_bytes() noexcept;

/// Bytes the replaced global operator new has handed out and operator
/// delete has not taken back, every thread of the process (usable
/// sizes, from the start of the process).  Exact, unlike
/// heap_in_use_bytes: glibc's per-thread cache (tcache) keeps freed
/// chunks that mallinfo2 still counts as in use.  The checks compare two
/// readings.
[[nodiscard]] std::int64_t process_live_bytes() noexcept;

}  // namespace gtopt::stab::test
