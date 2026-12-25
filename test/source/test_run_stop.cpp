// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      test_run_stop.cpp
 * @brief     The pieces of gtopt_dyn's graceful stop: the stop flag
 *            polled from on_progress, the partial trajectory, the
 *            report's t_stopped and its atomic write; the CSV as text
 * @date      2026-12-08
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 */

#include <algorithm>
#include <filesystem>
#include <format>
#include <fstream>
#include <iterator>
#include <optional>
#include <string>
#include <string_view>
#include <tuple>
#include <vector>

#include <daw/json/daw_json_link.h>
#include <doctest/doctest.h>
#include <gtopt/platform/process.hpp>
#include <gtopt/signal_manager.hpp>
#include <gtopt_stability/json/json_run_output.hpp>
#include <gtopt_stability/run_output.hpp>
#include <gtopt_stability/simulation.hpp>

#include "test_helpers.hpp"

using namespace gtopt::stab;

namespace
{

std::filesystem::path run_stop_dir(std::string_view tag)
{
  static int counter = 0;
  const auto d =
      std::filesystem::temp_directory_path()
      / std::format(
          "stab-stop-{}-{}-{}", tag, gtopt::platform::current_pid(), ++counter);
  std::filesystem::remove_all(d);
  std::filesystem::create_directories(d);
  return d;
}

std::string run_stop_read(const std::filesystem::path& p)
{
  std::ifstream f(p, std::ios::binary);
  return {std::istreambuf_iterator<char>(f), std::istreambuf_iterator<char>()};
}

}  // namespace

TEST_CASE("Graceful stop: ProcessControl polled from on_progress")  // NOLINT
{
  auto& control = gtopt::ProcessControl::instance();
  control.reset_for_testing();
  auto c = test::load_case("kundur_k2a/k2a.json", "kundur_k2a/k2a.dyn.json");
  auto sim = Simulation::build(c.net, c.dyn);
  REQUIRE(sim.has_value());

  // as gtopt_dyn: the flag is written and read on the integrating thread
  SimulationOptions opts;
  opts.t_end = 1000.0;  // ends only by the stop
  opts.output_dt = 0.01;
  bool stop_now = false;
  double t_last = 0.0;
  opts.stop = &stop_now;
  opts.on_progress = [&](double t)
  {
    t_last = t;
    if (t >= 0.5 && !control.stop_requested()) {
      // what the signal dispatcher does on the first SIGTERM
      std::ignore = control.request_stop(gtopt::StopLevel::graceful, "SIGTERM");
    }
    if (control.stop_requested()) {
      stop_now = true;
    }
  };
  Trajectory traj;
  auto rep = (*sim)->run(opts, traj);
  REQUIRE(rep.has_value());
  CHECK(rep->stopped_early);
  CHECK(control.stop_source() == "SIGTERM");
  CHECK_FALSE(control.fast_stop_requested());
  // stopped after the step that saw the request: well before t_end
  CHECK(t_last >= 0.5);
  CHECK(t_last < 2.0);
  // the trajectory is consistent up to the stop: sorted, ends at or
  // before the last accepted step
  REQUIRE(traj.t.size() >= 2);
  CHECK(std::ranges::is_sorted(traj.t));
  CHECK(traj.t.back() <= t_last + 1e-12);
  CHECK(traj.z.size() == traj.t.size());

  SUBCASE("the report carries t_stopped and round-trips")
  {
    auto out = make_run_output(c.net, **sim, opts, *rep);
    CHECK_FALSE(out.t_stopped.has_value());
    out.t_stopped = t_last;
    const auto json = run_output_json(out);
    CHECK(json.contains("\"t_stopped\""));
    const auto back = daw::json::from_json<RunOutput>(json);
    CHECK(back.t_stopped.value_or(-1.0) == doctest::Approx(t_last));
  }
  control.reset_for_testing();
}

TEST_CASE("Run report: t_stopped absent for a complete run")  // NOLINT
{
  RunOutput out;
  out.solver = "bdf";
  const auto back = daw::json::from_json<RunOutput>(run_output_json(out));
  CHECK_FALSE(back.t_stopped.has_value());
}

TEST_CASE("Run report: atomic write")  // NOLINT
{
  const auto dir = run_stop_dir("report");
  RunOutput out;
  out.solver = "trap";
  out.t_end = 2.5;

  SUBCASE("written whole, no temporary left")
  {
    const auto p = dir / "report ñ.json";
    REQUIRE(write_run_output(p, out).has_value());
    CHECK(run_stop_read(p) == run_output_json(out));
    std::vector<std::string> names;
    for (const auto& e : std::filesystem::directory_iterator(dir)) {
      names.push_back(e.path().filename().string());
    }
    CHECK(names == std::vector<std::string> {"report ñ.json"});
  }
  SUBCASE("an existing report is replaced, never truncated in place")
  {
    const auto p = dir / "r.json";
    {
      std::ofstream(p) << "old";
    }
    REQUIRE(write_run_output(p, out).has_value());
    CHECK(run_stop_read(p) == run_output_json(out));
  }
  SUBCASE("a failed write leaves nothing and names the file")
  {
    const auto blocker = dir / "file";
    {
      std::ofstream(blocker) << "x";
    }
    const auto p = blocker / "r.json";  // parent is a regular file
    const auto r = write_run_output(p, out);
    REQUIRE_FALSE(r.has_value());
    CHECK(r.error().contains("r.json"));
    CHECK_FALSE(std::filesystem::exists(p));
  }
  std::filesystem::remove_all(dir);
}

TEST_CASE("Trajectory: CSV text equals the CSV file")  // NOLINT
{
  Trajectory tr;
  tr.names = {"a", "b"};
  tr.t = {0.0, 0.5};
  tr.z = {{1.0, 2.0}, {3.0, 4.25}};
  const auto dir = run_stop_dir("csv");
  const auto p = dir / "t.csv";
  REQUIRE(tr.write_csv(p).has_value());
  const auto text = tr.csv_text();
  REQUIRE(text.has_value());
  CHECK(text.value_or("") == run_stop_read(p));
  CHECK(text.value_or("").starts_with("t,a,b"));

  const auto only_b = tr.csv_text({"b"});
  REQUIRE(only_b.has_value());
  CHECK(only_b.value_or("").starts_with("t,b"));
  CHECK_FALSE(tr.csv_text({"nope"}).has_value());
  std::filesystem::remove_all(dir);
}
