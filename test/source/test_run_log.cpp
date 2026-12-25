// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * run_log: the run statistics and build warnings reach spdlog at the
 * documented levels (captured with a ring-buffer sink).
 */
#include <algorithm>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt_stability/run_log.hpp>
#include <spdlog/sinks/ringbuffer_sink.h>
#include <spdlog/spdlog.h>

using namespace gtopt::stab;

namespace
{

/// Swaps in a capturing default logger for the scope.
class Capture
{
public:
  explicit Capture(spdlog::level::level_enum level)
      : m_sink_(std::make_shared<spdlog::sinks::ringbuffer_sink_mt>(64))
      , m_old_(spdlog::default_logger())
  {
    m_sink_->set_pattern("%l|%v");
    auto lg = std::make_shared<spdlog::logger>("capture", m_sink_);
    lg->set_level(level);
    spdlog::set_default_logger(std::move(lg));
  }
  Capture(const Capture&) = delete;
  Capture& operator=(const Capture&) = delete;
  Capture(Capture&&) = delete;
  Capture& operator=(Capture&&) = delete;
  ~Capture() { spdlog::set_default_logger(m_old_); }

  [[nodiscard]] std::vector<std::string> lines() const
  {
    return m_sink_->last_formatted();
  }

private:
  std::shared_ptr<spdlog::sinks::ringbuffer_sink_mt> m_sink_;
  std::shared_ptr<spdlog::logger> m_old_;
};

RunReport sample_report()
{
  RunReport rep;
  rep.stats.steps = 98;
  rep.stats.rejected_error = 2;
  rep.stats.newton_iters = 186;
  rep.stats.factorizations = 39;
  rep.stats.order_count[1] = 10;
  rep.stats.order_count[3] = 88;
  rep.stats.lu_nnz = 62188;
  rep.stats.system_size = 8481;
  rep.reinit.newton_iters = 7;
  rep.output.newton_iters = 3;
  rep.wall_seconds = 0.14;
  rep.mode_events = 1;
  rep.scheduled_events = 2;
  rep.reinits = 3;
  rep.reinit_fallbacks = 1;
  rep.linear_backend = "builtin";
  return rep;
}

bool any_contains(const std::vector<std::string>& lines,
                  const std::string& level,
                  const std::string& text)
{
  return std::ranges::any_of(
      lines,
      [&](const std::string& l)
      { return l.starts_with(level + "|") && l.contains(text); });
}

}  // namespace

TEST_CASE("log_run_stats: info summary, debug detail")  // NOLINT
{
  const RunLogContext ctx {
      .solver = "bdf", .t_end = 1.5, .unknowns = 8481, .jacobian_nnz = 54067};
  SUBCASE("info level: one summary line")
  {
    const Capture cap(spdlog::level::info);
    log_run_stats(ctx, sample_report());
    const auto lines = cap.lines();
    REQUIRE(lines.size() == 1);
    CHECK(any_contains(lines, "info", "stability bdf: 1.500 s simulated"));
    CHECK(any_contains(lines, "info", "steps 98 (rejected 2/0)"));
    CHECK(any_contains(lines, "info", "LU 39 (builtin)"));
    CHECK(any_contains(lines, "info", "roots 1, events 2, reinit 3"));
  }
  SUBCASE("debug level: histogram, projection and sizes")
  {
    const Capture cap(spdlog::level::debug);
    log_run_stats(ctx, sample_report());
    const auto lines = cap.lines();
    CHECK(lines.size() == 4);
    CHECK(any_contains(lines, "debug", "histogram 1:10 3:88"));
    CHECK(any_contains(lines, "debug", "reinit Newton 7"));
    CHECK(any_contains(lines, "debug", "rounds without the kept factors 1"));
    CHECK(any_contains(lines, "debug", "output projection Newton 3"));
    CHECK(
        any_contains(lines, "debug", "jacobian nnz 54067, LU nnz(L+U) 62188"));
  }
  SUBCASE("a large output residual warns")
  {
    const Capture cap(spdlog::level::warn);
    auto rep = sample_report();
    rep.output_residual = 3e-6;
    log_run_stats(ctx, rep);
    const auto lines = cap.lines();
    REQUIRE(lines.size() == 1);
    CHECK(any_contains(lines, "warning", "output algebraic residual 3.00e-06"));
  }
}

TEST_CASE("log_build_warnings: one warn line each")  // NOLINT
{
  const Capture cap(spdlog::level::info);
  const std::vector<std::string> w {"first", "second"};
  log_build_warnings(w);
  const auto lines = cap.lines();
  REQUIRE(lines.size() == 2);
  // each formatted line ends with the platform newline
  CHECK(lines[0].starts_with("warning|stability build: first"));
  CHECK(lines[1].starts_with("warning|stability build: second"));
}

TEST_CASE("setup_stderr_logger: level names")  // NOLINT
{
  const auto old = spdlog::default_logger();
  const auto bad = setup_stderr_logger("loud");
  REQUIRE_FALSE(bad.has_value());
  CHECK(bad.error().contains("unknown log level 'loud'"));
  CHECK(spdlog::default_logger() == old);  // unchanged on error
  for (const auto& [name, lv] : {std::pair {"debug", spdlog::level::debug},
                                 std::pair {"warn", spdlog::level::warn},
                                 std::pair {"off", spdlog::level::off}})
  {
    CAPTURE(name);
    REQUIRE(setup_stderr_logger(name).has_value());
    CHECK(spdlog::default_logger()->level() == lv);
    CHECK(spdlog::default_logger()->name() == "gtopt_dyn");
  }
  spdlog::set_default_logger(old);
}
