// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * The shared pass / fail / not-evaluated verdict, and the oracle's use of
 * it: a criterion no run measured is not met.
 */
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include <daw/json/daw_json_link.h>
#include <doctest/doctest.h>
#include <gtopt_stability/json/json_oracle_detail.hpp>
#include <gtopt_stability/stability_env.hpp>
#include <gtopt_stability/verdict.hpp>

#include "error_of.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::error_of;
using gtopt::stab::test::load_case;

namespace
{

/// A bus shunt fault through z = r p.u. (no fault_type), cleared or not.
Contingency verdict_fault(int bus, double r, double t, double t_clear)
{
  Contingency c {
      Event {
          .uid = 1,
          .name = "fault",
          .time = t,
          .type = "bus_fault",
          .bus = bus,
          .r = r,
          .x = 0.0,
      },
  };
  if (t_clear > t) {
    c.push_back(Event {
        .uid = 2,
        .name = "clearing",
        .time = t_clear,
        .type = "clear_fault",
        .bus = bus,
    });
  }
  return c;
}

}  // namespace

TEST_CASE("verdict: margins and combinations")  // NOLINT
{
  constexpr double inf = std::numeric_limits<double>::infinity();
  CHECK(margin_verdict(0.1) == Verdict::pass);
  CHECK(margin_verdict(0.0) == Verdict::pass);
  CHECK(margin_verdict(-0.1) == Verdict::fail);
  CHECK(margin_verdict(inf) == Verdict::not_evaluated);
  CHECK(margin_verdict(std::numeric_limits<double>::quiet_NaN())
        == Verdict::not_evaluated);
  CHECK(combined(Verdict::pass, Verdict::pass) == Verdict::pass);
  CHECK(combined(Verdict::pass, Verdict::not_evaluated)
        == Verdict::not_evaluated);
  CHECK(combined(Verdict::fail, Verdict::not_evaluated) == Verdict::fail);
  CHECK(verdict_name(Verdict::not_evaluated) == "not_evaluated");
  CHECK_FALSE(OracleResult {}.stable);
}

TEST_CASE("verdict: a voltage never sampled is not a met one")  // NOLINT
{
  auto c =
      load_case("ieee9_classical/ieee9.json", "ieee9_classical/ieee9.dyn.json");
  c.dyn.event_array.clear();
  auto env = StabilityEnv::build(c.net, c.dyn);
  REQUIRE_MESSAGE(env.has_value(), error_of(env));
  OracleOptions o;
  o.stop.on = false;
  // a fault through 0.1 p.u. at bus 8 that nobody clears: its voltage
  // stays low, seen only from the recovery time (1 s) after the event
  const std::vector<Contingency> low {verdict_fault(8, 0.1, 0.1, 0.0)};

  o.t_end = 0.5;  // ends inside the recovery window
  const auto short_run = (*env)->solve(low, o);
  REQUIRE_MESSAGE(short_run.has_value(), error_of(short_run));
  CHECK(short_run->voltage.verdict == Verdict::not_evaluated);
  CHECK(short_run->voltage.contingency == -1);
  CHECK_FALSE(short_run->stable);
  CHECK(short_run->cause != InsecureCause::none);
  CHECK_FALSE(insecure_detail(*short_run).empty());

  SUBCASE("nothing violated: the cause is the missing criterion")
  {
    // a light fault, cleared: every margin measured is met
    const std::vector<Contingency> light {verdict_fault(8, 20.0, 0.1, 0.15)};
    o.criteria.rocof_hz_s = 1e3;
    const auto r = (*env)->solve(light, o);
    REQUIRE_MESSAGE(r.has_value(), error_of(r));
    CHECK(r->angle.verdict == Verdict::pass);
    CHECK(r->nadir.verdict == Verdict::pass);
    CHECK(r->rocof.verdict == Verdict::pass);
    CHECK(r->verdict == Verdict::not_evaluated);
    CHECK_FALSE(r->stable);
    CHECK(r->cause == InsecureCause::not_evaluated);
    const auto d =
        daw::json::from_json<OracleDetailNotEvaluated>(insecure_detail(*r));
    CHECK(d.cause == "not_evaluated");
    CHECK(d.contingency == 0);
    CHECK(d.criterion == "voltage");

    // the same disturbance, observed: stable
    o.t_end = 3.0;
    const auto full = (*env)->solve(light, o);
    REQUIRE_MESSAGE(full.has_value(), error_of(full));
    CHECK(full->voltage.verdict == Verdict::pass);
    CHECK(full->stable);
    CHECK(full->cause == InsecureCause::none);
    CHECK_FALSE(full->not_evaluated.has_value());
  }
  SUBCASE("one contingency measured does not cover another")
  {
    // contingency 0 recovers in time, contingency 1 is not observed
    const std::vector<Contingency> list {
        verdict_fault(8, 20.0, 0.1, 0.15),
        verdict_fault(8, 20.0, 1.0, 1.05),
    };
    o.criteria.rocof_hz_s = 1e3;
    o.t_end = 1.5;
    const auto r = (*env)->solve(list, o);
    REQUIRE_MESSAGE(r.has_value(), error_of(r));
    CHECK(r->voltage.contingency == 0);
    CHECK(r->voltage.value > 0.0);
    CHECK(r->voltage.verdict == Verdict::not_evaluated);
    CHECK_FALSE(r->stable);
    REQUIRE(r->not_evaluated.has_value());
    CHECK(r->not_evaluated.value_or(NotEvaluated {}).contingency == 1);
  }
  SUBCASE("the recovery time on the end of the run counts")
  {
    const std::vector<Contingency> light {verdict_fault(8, 20.0, 0.1, 0.15)};
    o.criteria.rocof_hz_s = 1e3;
    o.t_end = 0.15 + o.criteria.voltage_recovery_s;
    const auto r = (*env)->solve(light, o);
    REQUIRE_MESSAGE(r.has_value(), error_of(r));
    CHECK(r->voltage.verdict == Verdict::pass);
    CHECK(r->stable);
  }
}
