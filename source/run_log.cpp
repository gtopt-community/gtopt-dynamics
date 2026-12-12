// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      run_log.cpp
 * @brief     Run statistics and build warnings through spdlog
 * @date      2026-12-07
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 */

#include <cstddef>
#include <memory>
#include <string>
#include <utility>

#include <gtopt/log_format.hpp>
#include <gtopt/log_redact.hpp>
#include <gtopt_stability/run_log.hpp>
#include <spdlog/sinks/stdout_color_sinks.h>
#include <spdlog/spdlog.h>

namespace gtopt::stab
{

namespace
{

/// "k1:n1 k2:n2 ..." of the nonzero histogram slots.
std::string order_histogram(const SolverStats& s)
{
  std::string out;
  for (std::size_t k = 0; k < s.order_count.size(); ++k) {
    if (s.order_count[k] != 0) {
      if (!out.empty()) {
        out += ' ';
      }
      out += std::format("{}:{}", k, s.order_count[k]);
    }
  }
  return out.empty() ? std::string {"-"} : out;
}

/// Above this the consistent output leaves a visible algebraic residual.
constexpr double k_output_residual_warn = 1e-8;

}  // namespace

void log_run_stats(const RunLogContext& ctx, const RunReport& rep)
{
  const auto& s = rep.stats;
  spdlog::info(
      "stability {}: {:.3f} s simulated in {}, steps {} (rejected {}/{}), "
      "Newton {}, LU {} ({}), roots {}, events {}, reinit {}",
      ctx.solver,
      ctx.t_end,
      gtopt::log::dur(rep.wall_seconds),
      s.steps,
      s.rejected_error,
      s.rejected_newton,
      s.newton_iters,
      s.factorizations,
      rep.linear_backend,
      rep.mode_events,
      rep.scheduled_events,
      rep.reinits);
  spdlog::debug(
      "stability {}: order/degree histogram {}, h [{:.3e}, {:.3e}] s, "
      "jac {}, solves {}, damping steps {}",
      ctx.solver,
      order_histogram(s),
      s.h_min_used,
      s.h_max_used,
      s.jac_evals,
      s.solves,
      s.be_steps);
  spdlog::debug(
      "stability {}: reinit Newton {}, LU {}; output projection Newton {}, "
      "LU {}",
      ctx.solver,
      rep.reinit.newton_iters,
      rep.reinit.factorizations,
      rep.output.newton_iters,
      rep.output.factorizations);
  spdlog::debug(
      "stability {}: unknowns {}, jacobian nnz {}, LU nnz(L+U) {}, "
      "Newton system {}",
      ctx.solver,
      ctx.unknowns,
      ctx.jacobian_nnz,
      s.lu_nnz,
      s.system_size);
  if (rep.output_residual > k_output_residual_warn) {
    spdlog::warn(
        "stability {}: output algebraic residual {:.2e} p.u. (above {:.0e})",
        ctx.solver,
        rep.output_residual,
        k_output_residual_warn);
  }
}

std::expected<void, std::string> setup_stderr_logger(std::string_view level)
{
  const auto lv = spdlog::level::from_str(std::string {level});
  if (lv == spdlog::level::off && level != "off") {
    return std::unexpected(std::format("unknown log level '{}'", level));
  }
  auto sink = std::make_shared<spdlog::sinks::stderr_color_sink_mt>();
  sink->set_formatter(gtopt::make_log_formatter("[%H:%M:%S.%e] [%^%l%$] %v"));
  auto logger = std::make_shared<spdlog::logger>("gtopt_stab", std::move(sink));
  logger->set_level(lv);
  spdlog::set_default_logger(std::move(logger));
  return {};
}

void log_build_warnings(std::span<const std::string> warnings)
{
  for (const auto& w : warnings) {
    spdlog::warn("stability build: {}", w);
  }
}

}  // namespace gtopt::stab
