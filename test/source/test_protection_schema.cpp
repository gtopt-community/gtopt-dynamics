// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * Protection inputs and outputs, unit tier: the library file merged by
 * uid, the validator rules (dangling uids, ranges, EDAC share per
 * demand), and the frequency metrics on analytic traces (nadir, RoCoF
 * over a window, quasi-steady state, time below thresholds).
 */
#include <cmath>
#include <cstddef>
#include <string>
#include <string_view>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt_stability/frequency_metrics.hpp>
#include <gtopt_stability/models/protection_dae.hpp>
#include <gtopt_stability/protection_library.hpp>
#include <gtopt_stability/simulation.hpp>

#include "error_of.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::load_case;

namespace
{

/// The relay device `name` of a built simulation (nullptr if none).
const RelayDae* rb_relay_named(const Simulation& sim, std::string_view name)
{
  for (const auto& d : sim.problem().devices()) {
    if (d->name() == name) {
      return dynamic_cast<const RelayDae*>(d.get());
    }
  }
  return nullptr;
}

/// Dropout of condition `j` of stage `s` of relay `name` (−1: absent).
double rb_dropout_of(const Simulation& sim,
                     std::string_view name,
                     std::size_t s,
                     std::size_t j)
{
  const auto* r = rb_relay_named(sim, name);
  if (r == nullptr || s >= r->stages().size()
      || j >= r->stages()[s].conditions.size())
  {
    return -1.0;
  }
  return r->stages()[s].conditions[j].dropout;
}

/// Kundur two-area with the EDAC and one record of every threshold
/// relay type (uids 101...).
gtopt::stab::test::LoadedCase rb_relay_band_case()
{
  auto c = load_case("kundur_k2a/k2a.json", "kundur_edac/k2a_edac.dyn.json");
  c.dyn.frequency_relay_array.push_back(FrequencyRelay {
      .uid = 101,
      .name = "uf",
      .bus = 7,
      .f_hz = 49.0,
      .rocof_hz_s = -1.0,
      .delay = 0.5,
      .shed_demand = {1},
      .shed_fraction = 0.01,
  });
  c.dyn.voltage_relay_array.push_back(VoltageRelay {
      .uid = 101,
      .name = "uv",
      .bus = 7,
      .v_pu = 0.8,
      .delay = 1.0,
      .shed_demand = {1},
      .shed_fraction = 0.01,
  });
  c.dyn.voltage_relay_array.push_back(VoltageRelay {
      .uid = 102,
      .name = "ov",
      .bus = 7,
      .v_pu = 1.1,
      .mode = "over",
      .delay = 1.0,
      .shed_demand = {1},
      .shed_fraction = 0.01,
  });
  c.dyn.generator_protection_array.push_back(GeneratorProtection {
      .uid = 101,
      .name = "gp",
      .generator = 3,
      .over_speed_hz = 51.5,
      .under_speed_hz = 47.5,
      .pole_slip_deg = 120.0,
      .delay = 0.5,
  });
  c.dyn.edag_array.push_back(Edag {
      .uid = 101,
      .name = "edag",
      .trigger = "frequency",
      .bus = 9,
      .f_hz = 50.8,
      .rocof_hz_s = 0.8,
      .delay = 0.2,
      .generators = {4},
  });
  return c;
}

}  // namespace

TEST_CASE("protection library: invalid UTF-8 is refused at parse")  // NOLINT
{
  // fuzz_protection_library / fuzz_case_files: a library duplicate was
  // compared by serializing both definitions, and daw's serializer reads
  // past a string that is not UTF-8 (ASan) and then throws (an uncaught
  // throw terminated the process); such text never parses now
  const std::string bad =
      "{\"edac_array\": [{\"uid\": 1, \"name\": \"a\xff\","
      " \"stage\": 1, \"demand\": 1, \"f_hz\": 49.0,"
      " \"shed_fraction\": 0.1}]}";
  const auto lib = parse_protection_library(bad);
  REQUIRE_FALSE(lib.has_value());
  CHECK(lib.error().contains("not valid UTF-8 at byte"));
  // the same text as a dyn.json: refused the same way
  const auto dyn = parse_dynamic_system(bad);
  REQUIRE_FALSE(dyn.has_value());
  CHECK(dyn.error().contains("not valid UTF-8"));
  // valid UTF-8 beyond ASCII still parses
  auto ok = parse_protection_library(
      "{\"edac_array\": [{\"uid\": 1, \"name\": \"EDAC \u00f1 \xc3\xb1\","
      " \"stage\": 1, \"demand\": 1, \"f_hz\": 49.0,"
      " \"shed_fraction\": 0.1}]}");
  REQUIRE_MESSAGE(ok.has_value(), gtopt::stab::test::error_of(ok));
  DynamicSystem dup;
  dup.edac_array.push_back(ok->edac_array[0]);
  CHECK(merge_protection_library(dup, *ok, "lib.json").has_value());
}

TEST_CASE(
    "protection library: one definition per uid, explicit overrides")  // NOLINT
{
  DynamicSystem dyn;
  dyn.edac_array.push_back(Edac {.uid = 1,
                                 .name = "a",
                                 .stage = 1,
                                 .demand = 1,
                                 .f_hz = 49.0,
                                 .shed_fraction = 0.1});
  auto lib = parse_protection_library(R"({
    "edac_array": [
      {"uid": 1, "name": "a2", "stage": 1, "demand": 1, "f_hz": 48.9,
       "shed_fraction": 0.15},
      {"uid": 2, "name": "b", "stage": 2, "demand": 1, "f_hz": 48.7,
       "shed_fraction": 0.1}
    ]})");
  REQUIRE_MESSAGE(lib.has_value(), gtopt::stab::test::error_of(lib));
  // uid 1 again with other content: an error, file order never decides
  const auto bad = merge_protection_library(dyn, *lib, "lib.json");
  REQUIRE_FALSE(bad.has_value());
  CHECK(bad.error().contains("edac_array uid 1"));

  // an identical duplicate is accepted, new uids are appended with their
  // source in the provenance
  DynamicSystem dyn2;
  dyn2.edac_array.push_back(lib->edac_array[0]);
  REQUIRE(merge_protection_library(dyn2, *lib, "lib.json").has_value());
  REQUIRE(dyn2.edac_array.size() == 2);
  CHECK(dyn2.edac_array[1].uid == 2);
  REQUIRE(dyn2.provenance_array.size() == 1);  // uid 2 only (uid 1 was there)
  CHECK(dyn2.provenance_array[0].notes[0] == "source: lib.json");

  // a value changes only through an explicit override of the instance
  dyn2.protection_override_array.push_back(ProtectionOverride {
      .uid = 1,
      .array = "edac_array",
      .record = 2,
      .field = "f_hz",
      .value = 48.5,
      .reason = "study case",
  });
  REQUIRE(apply_protection_overrides(dyn2, "case.dyn.json").has_value());
  CHECK(dyn2.edac_array[1].f_hz.value_or(0.0) == doctest::Approx(48.5));
  CHECK(dyn2.provenance_array.back().notes[0].contains(
      "override f_hz: 48.7 -> 48.5 (case.dyn.json"));
  dyn2.protection_override_array.front().field = "stage";  // not numeric
  CHECK_FALSE(apply_protection_overrides(dyn2, "x").has_value());
  dyn2.protection_override_array.front().field = "f_hz";
  dyn2.protection_override_array.front().record = 77;  // dangling
  CHECK_FALSE(apply_protection_overrides(dyn2, "x").has_value());

  // strict members: a typo is an error, not a silently ignored setting
  CHECK_FALSE(parse_protection_library(
                  R"({"edac_array": [{"uid": 1, "name": "x", "stage": 1,
                      "shed_fraction": 0.1, "f_hzz": 49}]})")
                  .has_value());
}

TEST_CASE("protection: f_dropout_hz parsed, overridable, validated")  // NOLINT
{
  auto lib = parse_protection_library(R"({
    "edac_array": [
      {"uid": 1, "name": "a", "stage": 1, "demand": 1, "f_hz": 48.9,
       "f_dropout_hz": 0.05, "shed_fraction": 0.1}
    ],
    "frequency_relay_array": [
      {"uid": 1, "name": "uf", "bus": 7, "f_hz": 48.5, "f_dropout_hz": 0.0,
       "shed_demand": [1]}
    ]})");
  REQUIRE_MESSAGE(lib.has_value(), gtopt::stab::test::error_of(lib));
  CHECK(lib->edac_array[0].f_dropout_hz.value_or(-1.0)
        == doctest::Approx(0.05));
  CHECK(lib->frequency_relay_array[0].f_dropout_hz.value_or(-1.0)
        == doctest::Approx(0.0));

  DynamicSystem dyn;
  REQUIRE(merge_protection_library(dyn, *lib, "lib.json").has_value());
  dyn.protection_override_array.push_back(ProtectionOverride {
      .uid = 1,
      .array = "edac_array",
      .record = 1,
      .field = "f_dropout_hz",
      .value = 0.03,
  });
  REQUIRE(apply_protection_overrides(dyn, "case.dyn.json").has_value());
  CHECK(dyn.edac_array[0].f_dropout_hz.value_or(-1.0) == doctest::Approx(0.03));

  // a negative differential, per record or as the default, is an error
  auto c = load_case("kundur_k2a/k2a.json", "kundur_edac/k2a_edac.dyn.json");
  REQUIRE(validate_case(c.net, c.dyn).ok());
  auto bad = c.dyn;
  bad.edac_array[0].f_dropout_hz = -0.01;
  CHECK(count_rule(validate_case(c.net, bad), "range.protection") == 1);
  auto bad_opt = c.dyn;
  bad_opt.options.relay_f_dropout_hz = -0.01;
  CHECK_FALSE(validate_case(c.net, bad_opt).ok());
}

TEST_CASE("protection validator: dangling uids and ranges")  // NOLINT
{
  auto c = load_case("kundur_k2a/k2a.json", "kundur_edac/k2a_edac.dyn.json");
  CHECK(validate_case(c.net, c.dyn).ok());

  auto bad = c.dyn;
  bad.edac_array[0].demand = 99;  // dangling
  bad.edac_array[1].shed_fraction = 1.5;
  bad.edag_array.push_back(Edag {
      .uid = 1,
      .name = "edag",
      .trigger = "line_flow",
      .line = 42,
      .generators = {7},
  });
  bad.frequency_relay_array.push_back(FrequencyRelay {
      .uid = 1,
      .name = "uf",
      .bus = 7,
      .rocof_hz_s = 0.0,
      .delay = -1.0,
  });
  bad.generator_protection_array.push_back(GeneratorProtection {
      .uid = 1,
      .name = "slip",
      .generator = 1,
      .pole_slip_deg = 190.0,
  });
  const auto r = validate_case(c.net, bad);
  CHECK_FALSE(r.ok());
  CHECK(count_rule(r, "ref.demand") == 1);
  CHECK(count_rule(r, "ref.line") == 1);
  CHECK(count_rule(r, "ref.generator") == 1);
  CHECK(count_rule(r, "protection.condition") >= 1);  // edag line_flow w/o p_mw
  CHECK(count_rule(r, "range.protection")
        >= 4);  // 1.5, rocof 0, delay, 190 deg
  CHECK(count_rule(r, "protection.no_action") == 1);  // warning

  // the stages of one demand may not shed more than all of it
  auto over = c.dyn;
  for (auto& e : over.edac_array) {
    e.shed_fraction = 0.3;
  }
  const auto r2 = validate_case(c.net, over);
  CHECK(count_rule(r2, "edac.total_share") == 2);  // 4 stages × 0.3 > 1
}

TEST_CASE("frequency metrics on an analytic trace")  // NOLINT
{
  // f = 50 − 2 t on [1, 1.5] (−2 Hz/s), back up at +1 Hz/s to 49.5, flat
  std::vector<double> t;
  std::vector<double> f;
  for (int k = 0; k <= 1000; ++k) {
    const double tk = 0.01 * k;
    double fk = 50.0;
    if (tk > 1.0 && tk <= 1.5) {
      fk = 50.0 - (2.0 * (tk - 1.0));
    } else if (tk > 1.5 && tk <= 2.0) {
      fk = 49.0 + (1.0 * (tk - 1.5));
    } else if (tk > 2.0) {
      fk = 49.5;
    }
    t.push_back(tk);
    f.push_back(fk);
  }
  FrequencyMetricsOptions o {
      .t_event = 1.0,
      .rocof_window = 0.5,
      .qss_window = 2.0,
      .thresholds_hz = {49.6, 49.2},
  };
  const auto m = frequency_metrics("f", t, f, o);
  CHECK(m.f0_hz == doctest::Approx(50.0));
  CHECK(m.nadir_hz == doctest::Approx(49.0));
  CHECK(m.t_nadir == doctest::Approx(1.5));
  CHECK(m.rocof_hz_s == doctest::Approx(-2.0));
  CHECK(m.t_rocof == doctest::Approx(1.5));
  CHECK(m.f_qss_hz == doctest::Approx(49.5));
  // below 49.6 Hz from 1.2 s on (never back above): 10 − 1.2 = 8.8 s
  CHECK(m.time_below_s[0] == doctest::Approx(8.8).epsilon(1e-9));
  // below 49.2 Hz on (1.4, 1.7): 0.3 s
  CHECK(m.time_below_s[1] == doctest::Approx(0.3).epsilon(1e-9));
}

TEST_CASE("shed per stage from the event log")  // NOLINT
{
  const std::vector<SwitchingEvent> log {
      {.t = 1.2,
       .device = "a",
       .stage = 1,
       .action = "shed_load",
       .amount_mw = 10.0},
      {.t = 1.3,
       .device = "b",
       .stage = 1,
       .action = "shed_load",
       .amount_mw = 5.0},
      {.t = 2.0,
       .device = "a",
       .stage = 2,
       .action = "shed_load",
       .amount_mw = 7.0},
      {.t = 2.0, .device = "a", .stage = 2, .action = "pickup"},
  };
  const auto s = shed_by_stage(log);
  REQUIRE(s.size() == 2);
  CHECK(s[0].stage == 1);
  CHECK(s[0].shed_mw == doctest::Approx(15.0));
  CHECK(s[0].t_first == doctest::Approx(1.2));
  CHECK(s[0].t_last == doctest::Approx(1.3));
  CHECK(s[1].operations == 1);
}

TEST_CASE("relay reset band: defaults, precedence, band off")  // NOLINT
{
  SUBCASE("built-in defaults and the options")
  {
    const auto b = relay_reset_bands(DynamicOptions {});
    CHECK(b.f_dropout_hz == doctest::Approx(k_relay_f_dropout_hz));
    CHECK(b.rocof_dropout_hz_s == doctest::Approx(0.10));
    CHECK(b.uv_reset_ratio == doctest::Approx(1.05));
    CHECK(b.ov_reset_ratio == doctest::Approx(0.95));
    const auto off = relay_reset_bands(DynamicOptions {
        .relay_reset_band = false,
    });
    CHECK(std::fpclassify(off.f_dropout_hz) == FP_ZERO);
    CHECK(std::fpclassify(off.rocof_dropout_hz_s) == FP_ZERO);
    CHECK(off.uv_reset_ratio == doctest::Approx(1.0));
    CHECK(off.ov_reset_ratio == doctest::Approx(1.0));
    // an explicit option wins over the switch
    const auto mixed = relay_reset_bands(DynamicOptions {
        .relay_reset_band = false,
        .relay_f_dropout_hz = 0.035,
    });
    CHECK(mixed.f_dropout_hz == doctest::Approx(0.035));
    CHECK(std::fpclassify(voltage_dropout(1.0, 0.8)) == FP_ZERO);
    CHECK(voltage_dropout(1.05, 0.8) == doctest::Approx(0.04));
    CHECK(voltage_dropout(0.95, 1.1) == doctest::Approx(0.055));
  }

  SUBCASE("every relay type gets its band")
  {
    const auto c = rb_relay_band_case();
    REQUIRE(validate_case(c.net, c.dyn).ok());
    auto sim = Simulation::build(c.net, c.dyn);
    REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
    const auto& s = **sim;
    CHECK(rb_dropout_of(s, "uf", 0, 0)
          == doctest::Approx(k_relay_f_dropout_hz));
    CHECK(rb_dropout_of(s, "uf", 0, 1) == doctest::Approx(0.10));  // rocof
    CHECK(rb_dropout_of(s, "uv", 0, 0)
          == doctest::Approx(0.04));  // 0.8·(1.05 − 1)
    CHECK(rb_dropout_of(s, "ov", 0, 0)
          == doctest::Approx(0.055));  // 1.1·(1 − 0.95)
    CHECK(rb_dropout_of(s, "gp", 0, 0)
          == doctest::Approx(k_relay_f_dropout_hz));
    CHECK(rb_dropout_of(s, "gp", 1, 0)
          == doctest::Approx(k_relay_f_dropout_hz));
    CHECK(std::fpclassify(rb_dropout_of(s, "gp", 2, 0)) == FP_ZERO);  // slip
    CHECK(rb_dropout_of(s, "edac/EDAC_L1_s1", 0, 0)
          == doctest::Approx(k_relay_f_dropout_hz));
    CHECK(rb_dropout_of(s, "edag", 0, 0)
          == doctest::Approx(k_relay_f_dropout_hz));
    CHECK(rb_dropout_of(s, "edag", 0, 1) == doctest::Approx(0.10));
  }

  SUBCASE("record fields win over the options, options over defaults")
  {
    auto c = rb_relay_band_case();
    c.dyn.options.relay_f_dropout_hz = 0.03;
    c.dyn.options.relay_uv_reset_ratio = 1.1;
    c.dyn.frequency_relay_array[0].f_dropout_hz = 0.015;
    c.dyn.frequency_relay_array[0].rocof_dropout_hz_s = 0.2;
    c.dyn.voltage_relay_array[1].reset_ratio = 0.9;
    c.dyn.edag_array[0].rocof_dropout_hz_s = 0.3;
    REQUIRE(validate_case(c.net, c.dyn).ok());
    auto sim = Simulation::build(c.net, c.dyn);
    REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
    const auto& s = **sim;
    CHECK(rb_dropout_of(s, "uf", 0, 0) == doctest::Approx(0.015));
    CHECK(rb_dropout_of(s, "uf", 0, 1) == doctest::Approx(0.2));
    CHECK(rb_dropout_of(s, "uv", 0, 0) == doctest::Approx(0.08));  // 0.8·0.1
    CHECK(rb_dropout_of(s, "ov", 0, 0) == doctest::Approx(0.11));  // 1.1·0.1
    CHECK(rb_dropout_of(s, "gp", 0, 0) == doctest::Approx(0.03));
    CHECK(rb_dropout_of(s, "edac/EDAC_L1_s1", 0, 0) == doctest::Approx(0.03));
    CHECK(rb_dropout_of(s, "edag", 0, 1) == doctest::Approx(0.3));
  }

  SUBCASE("band off: every condition resets at its threshold")
  {
    auto c = rb_relay_band_case();
    c.dyn.options.relay_reset_band = false;
    auto sim = Simulation::build(c.net, c.dyn);
    REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
    int conditions = 0;
    for (const auto& d : (*sim)->problem().devices()) {
      const auto* r = dynamic_cast<const RelayDae*>(d.get());
      if (r == nullptr) {
        continue;
      }
      for (const auto& st : r->stages()) {
        for (const auto& cond : st.conditions) {
          CAPTURE(r->name());
          CHECK(std::fpclassify(cond.dropout) == FP_ZERO);
          ++conditions;
        }
      }
    }
    CHECK(conditions >= 14);  // 8 EDAC (+1 RoCoF), uf 2, uv, ov, gp 3, edag 2
  }

  SUBCASE("reset ratios and RoCoF dropouts are validated")
  {
    auto c = rb_relay_band_case();
    c.dyn.voltage_relay_array[0].reset_ratio = 0.9;  // under: must be >= 1
    c.dyn.voltage_relay_array[1].reset_ratio = 1.1;  // over: must be <= 1
    c.dyn.edac_array[0].rocof_dropout_hz_s = -0.1;
    CHECK(count_rule(validate_case(c.net, c.dyn), "range.protection") == 3);
    auto opt = rb_relay_band_case();
    opt.dyn.options.relay_uv_reset_ratio = 0.9;
    opt.dyn.options.relay_ov_reset_ratio = 1.2;
    opt.dyn.options.relay_rocof_dropout_hz_s = -1.0;
    const auto r = validate_case(opt.net, opt.dyn);
    CHECK(count_rule(r, "range.reset_ratio") == 2);
    CHECK(count_rule(r, "range.non_negative") == 1);
  }
}
