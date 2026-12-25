// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      alloc_counter.cpp
 * @brief     The counting global operator new of the test binary
 *
 * The array and nothrow forms call this one (their default definitions);
 * the aligned forms are not replaced (they keep their own, matching,
 * delete).
 */
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <new>

#include "alloc_counter.hpp"

// glibc: malloc_usable_size, mallinfo2; MinGW / Windows: _msize
#include <malloc.h>

// NOLINTBEGIN(cppcoreguidelines-avoid-non-const-global-variables)
namespace
{
thread_local bool t_counting = false;
thread_local std::int64_t t_calls = 0;
thread_local std::int64_t t_bytes = 0;
thread_local std::int64_t t_live = 0;
/// process_live_bytes: every thread
std::atomic<std::int64_t> g_live {0};

/// The usable size of the block @p p (glibc malloc_usable_size, the
/// Windows C runtime's _msize).
std::size_t counter_usable_size(void* p) noexcept
{
#ifdef _WIN32
  return ::_msize(p);
#else
  return ::malloc_usable_size(p);
#endif
}

void count_free(void* p) noexcept
{
  if (p == nullptr) {
    return;
  }
  const auto n = static_cast<std::int64_t>(counter_usable_size(p));
  g_live.fetch_sub(n, std::memory_order_relaxed);
  if (t_counting) {
    t_live -= n;
  }
}
}  // namespace
// NOLINTEND(cppcoreguidelines-avoid-non-const-global-variables)

namespace gtopt::stab::test
{

void alloc_counter_start() noexcept
{
  t_calls = 0;
  t_bytes = 0;
  t_live = 0;
  t_counting = true;
}

AllocCounts alloc_counter_stop() noexcept
{
  t_counting = false;
  return {.calls = t_calls, .bytes = t_bytes, .live_bytes = t_live};
}

std::int64_t process_live_bytes() noexcept
{
  return g_live.load(std::memory_order_relaxed);
}

std::int64_t heap_in_use_bytes() noexcept
{
#ifdef __GLIBC__
  return static_cast<std::int64_t>(mallinfo2().uordblks);
#else
  return 0;
#endif
}

}  // namespace gtopt::stab::test

void* operator new(std::size_t n)
{
  if (t_counting) {
    ++t_calls;
    t_bytes += static_cast<std::int64_t>(n);
  }
  // the replaced allocator itself: malloc / free are its storage
  // NOLINTNEXTLINE(cppcoreguidelines-no-malloc,cppcoreguidelines-owning-memory)
  if (void* p = std::malloc(n == 0 ? 1 : n)) {
    const auto u = static_cast<std::int64_t>(counter_usable_size(p));
    g_live.fetch_add(u, std::memory_order_relaxed);
    if (t_counting) {
      t_live += u;
    }
    return p;
  }
  throw std::bad_alloc {};
}

void operator delete(void* p) noexcept
{
  count_free(p);
  // NOLINTNEXTLINE(cppcoreguidelines-no-malloc,cppcoreguidelines-owning-memory)
  std::free(p);
}

void operator delete(void* p, std::size_t /*n*/) noexcept
{
  count_free(p);
  // NOLINTNEXTLINE(cppcoreguidelines-no-malloc,cppcoreguidelines-owning-memory)
  std::free(p);
}
