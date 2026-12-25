// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      oracle_plugin.hpp
 * @brief     The C operations table of the stability oracle
 *            (`libgtopt_oracle_stability.so`, gtopt's oracle_plugin.h)
 * @date      2026-12-08
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * docs/stability-env.md §6.  The table wraps one `StabilityEnv` per
 * `void* env`: the C types in, `EnvStatus` codes out (the same values as
 * `gtopt_oracle_status`), no exception across the boundary, and the
 * call-order state machine:
 *
 *   create ──► ready ──set_*──► dirty ──initialize──► ready ──solve──► ready
 *                 ▲                │ initialize fails ──► failed
 *                 └──── restore ◄──┘ (needs a snapshot of a ready point)
 *
 * `solve` and `snapshot` need `ready` (else GTOPT_ORACLE_E_STATE); a
 * setter or `restore` works from any state.  The table is in this
 * library (tests use it in process); the plugin exports it as
 * `gtopt_oracle_stability_v1` (plugin/oracle_entry.cpp).
 */

#pragma once

#include <cstddef>
#include <exception>
#include <span>
#include <string_view>
#include <utility>

#include <gtopt/oracle_plugin.h>
#include <gtopt_stability/stability_env.hpp>

namespace gtopt::stab
{

/// The versioned table (static storage, no global state).
[[nodiscard]] const gtopt_oracle_ops* oracle_ops_table() noexcept;

/// The C status of an env error code (same value).
[[nodiscard]] constexpr gtopt_oracle_status to_oracle_status(
    EnvStatus s) noexcept
{
  return static_cast<gtopt_oracle_status>(s);
}

namespace detail
{

/// Copies @p msg into the caller's buffer (NUL-terminated, truncated);
/// nothing when @p err is null or @p len is 0.
void oracle_write_error(char* err,
                        std::size_t len,
                        std::string_view msg) noexcept;

/// The status of an exception escaping an entry point: E_MEMORY for
/// std::bad_alloc / std::length_error, E_INTERNAL for anything else;
/// its message into @p err.
[[nodiscard]] gtopt_oracle_status oracle_status_of(const std::exception_ptr& e,
                                                   char* err,
                                                   std::size_t len) noexcept;

/// Runs @p f (returning a status) with every exception mapped by
/// oracle_status_of: the body of every entry point.
template<class F>
[[nodiscard]] gtopt_oracle_status oracle_guard(char* err,
                                               std::size_t len,
                                               F&& f) noexcept
{
  try {
    return std::forward<F>(f)();
  } catch (...) {
    return oracle_status_of(std::current_exception(), err, len);
  }
}

}  // namespace detail

}  // namespace gtopt::stab
