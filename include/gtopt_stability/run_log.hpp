// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      run_log.hpp
 * @brief     Run statistics and build warnings through spdlog
 * @date      2026-12-07
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * The CLI's stdout result lines stay (the benchmark parsers read them);
 * these are the log lines, through gtopt's spdlog setup and its
 * `gtopt::log` formatters:
 *
 *  - info:  one summary per run (solver, simulated span, wall, steps,
 *           Newton, LU, roots, events, re-initialisations);
 *  - debug: the step / order histogram, h range, re-initialisation and
 *           output projection counters, LU fill and system size;
 *  - warn:  build warnings, an output residual above 1e-8.
 */

#pragma once

#include <cstddef>
#include <expected>
#include <span>
#include <string>
#include <string_view>

#include <gtopt_stability/simulation.hpp>

namespace gtopt::stab
{

struct RunLogContext
{
  std::string_view solver {};  ///< "bdf" | "trap" | "cheb"
  double t_end {0.0};  ///< simulated span [s]
  std::size_t unknowns {0};
  std::size_t jacobian_nnz {0};
};

/// Log the statistics of a finished run (see the file comment).
void log_run_stats(const RunLogContext& ctx, const RunReport& rep);

/// Make the default logger a stderr sink with gtopt's terse pattern at
/// `level` (trace | debug | info | warn | error | critical | off): the
/// CLI's stdout keeps the machine-read result lines and the --check
/// JSON.  An error for an unknown level name (the logger is unchanged).
[[nodiscard]] std::expected<void, std::string> setup_stderr_logger(
    std::string_view level);

/// `Simulation::warnings()` at warn level, one line each.
void log_build_warnings(std::span<const std::string> warnings);

}  // namespace gtopt::stab
