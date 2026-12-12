// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      alloc_counter.cpp
 * @brief     The counting global operator new of the test binary
 *
 * The array and nothrow forms call this one (their default definitions);
 * the aligned forms are not replaced (they keep their own, matching,
 * delete).
 */
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <new>

#include "alloc_counter.hpp"

// NOLINTBEGIN(cppcoreguidelines-avoid-non-const-global-variables)
namespace
{
thread_local bool t_counting = false;
thread_local std::int64_t t_calls = 0;
thread_local std::int64_t t_bytes = 0;
}  // namespace
// NOLINTEND(cppcoreguidelines-avoid-non-const-global-variables)

namespace gtopt::stab::test
{

void alloc_counter_start() noexcept
{
  t_calls = 0;
  t_bytes = 0;
  t_counting = true;
}

AllocCounts alloc_counter_stop() noexcept
{
  t_counting = false;
  return {.calls = t_calls, .bytes = t_bytes};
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
    return p;
  }
  throw std::bad_alloc {};
}

void operator delete(void* p) noexcept
{
  // NOLINTNEXTLINE(cppcoreguidelines-no-malloc,cppcoreguidelines-owning-memory)
  std::free(p);
}

void operator delete(void* p, std::size_t /*n*/) noexcept
{
  // NOLINTNEXTLINE(cppcoreguidelines-no-malloc,cppcoreguidelines-owning-memory)
  std::free(p);
}
