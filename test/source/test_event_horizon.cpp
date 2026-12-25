// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * An event at or after the end of the run is an error, never a run that
 * silently leaves it out: `check_event_horizon`, `validate_case` /
 * `check_case`, `StabilityEnv::solve` (the case's events, the
 * contingencies, the CCT trials) and `oracle_evaluate`.
 */
#include <expected>
#include <filesystem>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt/compressed_text_file.hpp>
#include <gtopt_stability/event_horizon.hpp>
#include <gtopt_stability/oracle.hpp>
#include <gtopt_stability/simulation.hpp>
#include <gtopt_stability/stability_env.hpp>
#include <gtopt_stability/validate_case.hpp>

#include "error_of.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::error_of;
using gtopt::stab::test::load_case;

namespace
{

/// A bolted fault at `bus`, cleared `duration` later.
Contingency horizon_fault(int bus, double t, double duration)
{
  return {
      Event {
          .uid = 1,
          .name = "fault",
          .time = t,
          .type = "bus_fault",
          .bus = bus,
      },
      Event {
          .uid = 2,
          .name = "clearing",
          .time = t + duration,
          .type = "clear_fault",
          .bus = bus,
      },
  };
}

OracleRequest horizon_request(const std::string& name)
{
  const auto dir = std::filesystem::path {GTOPT_DYN_CASES_DIR}.parent_path()
      / "examples/oracle";
  auto text = gtopt::read_text_file(dir / name);
  REQUIRE_MESSAGE(text.has_value(), error_of(text));
  auto request = parse_oracle_request(std::move(*text), dir);
  REQUIRE_MESSAGE(request.has_value(), error_of(request));
  return std::move(*request);
}

}  // namespace

TEST_CASE("event horizon: the events a run would leave out")  // NOLINT
{
  const auto events = horizon_fault(7, 1.0, 0.083);
  CHECK(check_event_horizon(events, 3.0).has_value());
  CHECK(check_event_horizon({}, 0.5).has_value());

  const auto none = check_event_horizon(events, 0.5);
  REQUIRE_FALSE(none.has_value());
  CHECK(none.error().contains("'fault' (bus_fault) at 1 s"));
  CHECK(none.error().contains("'clearing' (clear_fault) at 1.083 s"));

  // the fault inside the run, its clearing not
  const auto half = check_event_horizon(events, 1.05);
  REQUIRE_FALSE(half.has_value());
  CHECK_FALSE(half.error().contains("'fault'"));
  CHECK(half.error().contains("'clearing'"));

  // at the end itself the run does not apply it either
  CHECK_FALSE(event_within_run(1.0, 1.0));
  CHECK(event_within_run(1.0, 1.0 + 1e-6));
}

TEST_CASE("event horizon: --check with the horizon of the run")  // NOLINT
{
  const auto c =
      load_case("ieee9_classical/ieee9.json", "ieee9_classical/ieee9.dyn.json");
  const std::expected<NetworkCase, std::string> net {c.net};
  const std::expected<DynamicSystem, std::string> dyn {c.dyn};
  const auto late = [&](std::optional<double> t_end)
  {
    const auto r =
        check_case(net, dyn, {.load_flow = false, .t_end = t_end}, {});
    return !r.ok();
  };
  CHECK_FALSE(late(std::nullopt));
  CHECK_FALSE(late(3.0));
  CHECK(late(0.5));
  CHECK(late(1.083));  // the clearing at the very end
}

TEST_CASE("event horizon: StabilityEnv refuses the run")  // NOLINT
{
  auto c =
      load_case("ieee9_classical/ieee9.json", "ieee9_classical/ieee9.dyn.json");
  OracleOptions o;
  SUBCASE("an event of the case")
  {
    auto env = StabilityEnv::build(c.net, c.dyn);
    REQUIRE_MESSAGE(env.has_value(), error_of(env));
    o.t_end = 0.5;
    const auto r = (*env)->solve({}, o);
    REQUIRE_FALSE(r.has_value());
    CHECK(r.error().code == EnvStatus::input);
    CHECK(r.error().message.contains("the case"));
    CHECK(r.error().message.contains("t_end = 0.5 s"));
  }
  SUBCASE("an event of a contingency, and the CCT search")
  {
    c.dyn.event_array.clear();
    auto env = StabilityEnv::build(c.net, c.dyn);
    REQUIRE_MESSAGE(env.has_value(), error_of(env));
    const std::vector<Contingency> list {
        horizon_fault(7, 0.1, 0.05),
        horizon_fault(7, 1.0, 0.05),
    };
    o.t_end = 1.02;
    auto r = (*env)->solve(list, o);
    REQUIRE_FALSE(r.has_value());
    CHECK(r.error().code == EnvStatus::input);
    CHECK(r.error().message.contains("contingency 1"));
    CHECK(r.error().message.contains("'clearing'"));
    // the events fit, the longest clearing of the search does not
    o.t_end = 3.0;
    o.cct.on = true;
    o.cct.t_max = 2.0;
    r = (*env)->solve(list, o);
    REQUIRE_FALSE(r.has_value());
    CHECK(r.error().code == EnvStatus::input);
    CHECK(r.error().message.contains("CCT"));
  }
}

TEST_CASE("event horizon: the oracle refuses the request")  // NOLINT
{
  // the slow-cleared fault of the example is unstable over 10 s; with a
  // horizon before the fault it used to come out "stable"
  auto request = horizon_request("fault_slow_clear.json");
  request.horizon_t = 0.05;
  const auto r = oracle_evaluate(request);
  REQUIRE_FALSE(r.has_value());
  CHECK(r.error().code == EnvStatus::input);
  CHECK(r.error().message.contains("t_end = 0.05 s"));
}
