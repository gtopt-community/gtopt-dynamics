// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * Tier-1 validation (validate_case): every shipped case passes; each rule
 * fires on a deliberately corrupted copy, with the element, field and
 * rule in the diagnostic; all issues are collected at once; the
 * simulation build refuses an invalid case.
 */
#include <cmath>
#include <cstddef>
#include <expected>
#include <functional>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt/validation/report.hpp>
#include <gtopt_stability/simulation.hpp>
#include <gtopt_stability/validate_case.hpp>

#include "error_of.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;
using gtopt::ValidationResult;
using gtopt::stab::test::load_case;

namespace
{

std::vector<std::pair<std::string, std::string>> shipped_cases()
{
  return {
      {"psd_omib/omib.json", "psd_omib/omib.dyn.json"},
      {"psd_three_bus/three_bus.json", "psd_three_bus/genrou.dyn.json"},
      {"psd_three_bus/three_bus.json", "psd_three_bus/genrou_nosat.dyn.json"},
      {"psd_three_bus/three_bus.json", "psd_three_bus/sexs.dyn.json"},
      {"kundur_k2a/k2a.json", "kundur_k2a/k2a.dyn.json"},
      {"kundur_k2a/k2a.json", "kundur_k2a/k2a_hydro_ieeeg3.dyn.json"},
      {"kundur_k2a/k2a.json", "kundur_k2a/k2a_hydro_hygov.dyn.json"},
      {"ieee9_classical/ieee9.json", "ieee9_classical/ieee9.dyn.json"},
      {"openipsl_esst4b/openipsl_esst4b.json",
       "openipsl_esst4b/openipsl_esst4b.dyn.json"},
      {"openipsl_ggov1/openipsl_ggov1.json",
       "openipsl_ggov1/openipsl_ggov1.dyn.json"},
      {"openipsl_esac7b/openipsl_esac7b.json",
       "openipsl_esac7b/openipsl_esac7b.dyn.json"},
      {"psd_pidgov/psd_pidgov.json", "psd_pidgov/psd_pidgov.dyn.json"},
      {"psse_pss2a/psse_pss2a.json", "psse_pss2a/psse_pss2a.dyn.json"},
      {"psse_pss2a/psse_pss2a.json", "psse_pss2a/psse_pss2b.dyn.json"},
  };
}

/// Kundur (sixth order + SEXS + TGOV1 + STAB1, events): the base the
/// corruptions start from.
gtopt::stab::test::LoadedCase kundur()
{
  return load_case("kundur_k2a/k2a.json", "kundur_k2a/k2a.dyn.json");
}

/// The rules fired by `mutate` on a fresh Kundur copy.
ValidationResult corrupt(
    const std::function<void(NetworkCase&, DynamicSystem&)>& mutate,
    const ValidateOptions& opts = {})
{
  auto c = kundur();
  mutate(c.net, c.dyn);
  return validate_case(c.net, c.dyn, opts);
}

bool has(const ValidationResult& r,
         std::string_view rule,
         std::string_view element,
         std::string_view field)
{
  return std::ranges::any_of(r.diagnostics(),
                             [&](const gtopt::Diagnostic& d)
                             {
                               return d.meta.rule == rule
                                   && d.meta.element_class == element
                                   && d.meta.field == field;
                             });
}

constexpr double k_nan = std::numeric_limits<double>::quiet_NaN();
constexpr double k_inf = std::numeric_limits<double>::infinity();

}  // namespace

TEST_CASE("validate_case: every shipped case is clean")  // NOLINT
{
  for (const auto& [n, d] : shipped_cases()) {
    CAPTURE(d);
    const auto c = load_case(n, d);
    const auto r = validate_case(c.net, c.dyn, {.t_end = 20.0});
    CHECK_MESSAGE(r.ok(), error_text(r));
    // no unit spinning at 0 MW by accident (tools/scan_online_zero_mw.py
    // checks every case under cases/)
    CHECK(count_rule(r, "status.online_zero_mw") == 0);
    for (const auto& w : r.warnings) {
      MESSAGE(w);
    }
  }
}

TEST_CASE("validate_case: each rule fires on a corrupted case")  // NOLINT
{
  SUBCASE("non-finite values")
  {
    const auto r = corrupt(
        [](NetworkCase& nc, DynamicSystem& dyn)
        {
          nc.line_array[0].x = k_inf;
          dyn.sixth_array[0].h = k_nan;
          nc.demand_array[0].p = k_nan;
        });
    CHECK(has(r, "range.finite", "line_array", "x"));
    CHECK(has(r, "range.finite", "sixth_array", "h"));
    CHECK(has(r, "range.finite", "demand_array", "p"));
    CHECK(count_rule(r, "range.finite") == 3);
  }
  SUBCASE("machine orderings and time constants")
  {
    const auto r = corrupt(
        [](NetworkCase& /*nc*/, DynamicSystem& dyn)
        {
          auto& m = dyn.sixth_array[0];
          m.xdp = 2.0;  // > xd
          m.td0pp = 9.0;  // > td0p
          m.h = 0.0;
          dyn.sixth_array[1].xqp = 0.1;  // < xdpp
        });
    CHECK(has(r, "range.order", "sixth_array", "xd"));
    CHECK(has(r, "range.order", "sixth_array", "td0p"));
    CHECK(has(r, "range.positive", "sixth_array", "h"));
    CHECK(has(r, "range.order", "sixth_array", "xqp"));
  }
  SUBCASE("limiter bounds and gains")
  {
    const auto r = corrupt(
        [](NetworkCase& /*nc*/, DynamicSystem& dyn)
        {
          dyn.sexs_array[0].emin = 5.0;
          dyn.sexs_array[0].emax = 1.0;
          dyn.tgov1_array[0].r = 0.0;
          dyn.stab1_array[0].t4 = -1.0;
        });
    CHECK(has(r, "range.bounds", "sexs_array", "emin"));
    CHECK(has(r, "range.positive", "tgov1_array", "r"));
    CHECK(has(r, "range.positive", "stab1_array", "t4"));
  }
  SUBCASE("references")
  {
    const auto r = corrupt(
        [](NetworkCase& nc, DynamicSystem& dyn)
        {
          nc.line_array[0].bus_a = 999;
          nc.demand_array[0].bus = 998;
          dyn.tgov1_array[0].generator = 997;
          dyn.sexs_array[1].generator = dyn.sexs_array[0].generator;
        });
    CHECK(has(r, "ref.bus", "line_array", "bus_a"));
    CHECK(has(r, "ref.bus", "demand_array", "bus"));
    CHECK(has(r, "ref.generator", "tgov1_array", "generator"));
    CHECK(has(r, "unique.exciter", "generator_array", "uid"));
  }
  SUBCASE("duplicates and names")
  {
    const auto r = corrupt(
        [](NetworkCase& nc, DynamicSystem& dyn)
        {
          nc.bus_array[1].uid = nc.bus_array[0].uid;
          nc.bus_array[2].name = nc.bus_array[3].name;
          dyn.tgov1_array[1].name = dyn.sexs_array[0].name;
        });
    CHECK(has(r, "unique.uid", "bus_array", "uid"));
    CHECK(has(r, "unique.name", "bus_array", "name"));
    CHECK(has(r, "unique.name", "tgov1_array", "name"));
  }
  SUBCASE("a PSS without exciter, a second machine model")
  {
    const auto r = corrupt(
        [](NetworkCase& /*nc*/, DynamicSystem& dyn)
        {
          const Uid g = dyn.stab1_array[0].generator;
          std::erase_if(dyn.sexs_array,
                        [g](const Sexs& e) { return e.generator == g; });
          dyn.gencls_array.push_back(Gencls {
              .uid = 77,
              .name = "extra",
              .generator = dyn.sixth_array[1].generator,
              .h = 3.0,
              .xdp = 0.3,
          });
        });
    CHECK(has(r, "ref.exciter", "generator_array", "uid"));
    CHECK(has(r, "unique.machine_model", "generator_array", "uid"));
  }
  SUBCASE("events")
  {
    const auto r = corrupt(
        [](NetworkCase& /*nc*/, DynamicSystem& dyn)
        {
          dyn.event_array.push_back(Event {.uid = 90,
                                           .name = "late",
                                           .time = 50.0,
                                           .type = "line_trip",
                                           .line = 1});
          dyn.event_array.push_back(
              Event {.uid = 91, .name = "bad", .time = 1.0, .type = "explode"});
          dyn.event_array.push_back(Event {.uid = 92,
                                           .name = "noline",
                                           .time = 1.0,
                                           .type = "line_trip",
                                           .line = 4242});
          dyn.event_array.push_back(Event {.uid = 93,
                                           .name = "neg",
                                           .time = -1.0,
                                           .type = "load_step",
                                           .bus = 1,
                                           .g = 0.1});
          dyn.event_array.push_back(Event {.uid = 94,
                                           .name = "orphan",
                                           .time = 2.0,
                                           .type = "clear_fault",
                                           .bus = 2});
        },
        {.t_end = 10.0});
    CHECK(has(r, "event.horizon", "event_array", "time"));
    // at the horizon itself the run does not apply it either
    CHECK(has(corrupt(
                  [](NetworkCase& /*nc*/, DynamicSystem& dyn)
                  {
                    dyn.event_array.push_back(Event {.uid = 90,
                                                     .name = "at_end",
                                                     .time = 10.0,
                                                     .type = "line_trip",
                                                     .line = 1});
                  },
                  {.t_end = 10.0}),
              "event.horizon",
              "event_array",
              "time"));
    CHECK(has(r, "enum.event_type", "event_array", "type"));
    CHECK(has(r, "ref.line", "event_array", "line"));
    CHECK(has(r, "event.time", "event_array", "time"));
    CHECK(has(r, "event.clear_without_fault", "event_array", "bus"));
  }
  SUBCASE("a generation_reduce without its share")
  {
    // it used to cut the whole unit
    const auto reduce = [](gtopt::OptReal fraction)
    {
      return corrupt(
          [fraction](NetworkCase& /*nc*/, DynamicSystem& dyn)
          {
            dyn.event_array.push_back(Event {
                .uid = 90,
                .name = "reduce",
                .time = 1.0,
                .type = "generation_reduce",
                .generator = 1,
                .fraction = fraction,
            });
          });
    };
    CHECK(has(reduce({}), "event.missing_value", "event_array", "fraction"));
    CHECK(has(reduce(0.0), "range.fraction", "event_array", "fraction"));
    CHECK(reduce(0.3).ok());
  }
  SUBCASE("a fault cleared at its own instant")
  {
    const auto r = corrupt(
        [](NetworkCase& /*nc*/, DynamicSystem& dyn)
        {
          dyn.event_array.clear();
          dyn.event_array.push_back(Event {.uid = 1,
                                           .name = "f",
                                           .time = 1.0,
                                           .type = "bus_fault",
                                           .bus = 1});
          dyn.event_array.push_back(Event {.uid = 2,
                                           .name = "c",
                                           .time = 1.0,
                                           .type = "clear_fault",
                                           .bus = 1});
        });
    CHECK(has(r, "event.clear_order", "event_array", "time"));
  }
  SUBCASE("network topology basics")
  {
    const auto r = corrupt(
        [](NetworkCase& nc, DynamicSystem& /*dyn*/)
        {
          nc.line_array[0].r = 0.0;
          nc.line_array[0].x = 0.0;
          nc.line_array[1].bus_b = nc.line_array[1].bus_a;
          nc.line_array[2].tap = -1.0;
          for (auto& b : nc.bus_array) {
            b.type = std::string {"pq"};
          }
        });
    CHECK(has(r, "range.impedance", "line_array", "x"));
    CHECK(has(r, "ref.loop", "line_array", "bus_b"));
    CHECK(has(r, "range.positive", "line_array", "tap"));
    CHECK(has(r, "count.slack", "bus_array", "type"));
  }
  SUBCASE("schema v2: unsupported options, options, IEEET1 saturation")
  {
    const auto r = corrupt(
        [](NetworkCase& /*nc*/, DynamicSystem& dyn)
        {
          // PSS/E's KE = 0 (computed at initialisation) is not supported
          dyn.esdc1a_array.push_back(Esdc1a {
              .uid = 5,
              .name = "p2",
              .generator = 999,
              .ke = 0.0,
          });
          dyn.options.unmodeled_generator = std::string {"nope"};
          dyn.options.frequency_reference = std::string {"bus"};
          dyn.stab1_array[0].k_t = k_nan;
          dyn.ieeet1_array.push_back(
              Ieeet1 {.uid = 9, .name = "x", .generator = 999, .sat_a = 0.1});
        });
    CHECK(has(r, "model.unsupported", "esdc1a_array", "ke"));
    CHECK(has(r, "enum.unmodeled_generator", "options", "unmodeled_generator"));
    CHECK(has(r, "enum.frequency_reference", "options", "frequency_reference"));
    CHECK(has(r, "range.finite", "stab1_array", "k_t"));
    CHECK(has(r, "range.saturation", "ieeet1_array", "sat_a"));
  }
  SUBCASE("an unmodeled generator is legal with a fixed-injection option")
  {
    const auto mutate = [](NetworkCase& /*nc*/, DynamicSystem& dyn)
    { dyn.sixth_array.erase(dyn.sixth_array.begin() + 1); };
    CHECK(has(corrupt(mutate), "ref.machine_model", "generator_array", "uid"));
    const auto r = corrupt(
        [&](NetworkCase& nc, DynamicSystem& dyn)
        {
          mutate(nc, dyn);
          dyn.options.unmodeled_generator = std::string {"constant_current"};
        });
    CHECK(count_rule(r, "ref.machine_model") == 0);
  }
  SUBCASE("ZIP shares")
  {
    const auto r = corrupt(
        [](NetworkCase& nc, DynamicSystem& dyn)
        {
          dyn.zip_load_array.push_back(
              ZipLoad {.uid = 1,
                       .name = "z",
                       .demand = nc.demand_array[0].uid,
                       .pz = 0.5,
                       .pi = 0.2,
                       .pp = 0.2});
          dyn.zip_load_array.push_back(ZipLoad {
              .uid = 2, .name = "z2", .demand = nc.demand_array[0].uid});
        });
    CHECK(has(r, "range.zip_sum", "zip_load_array", "pz"));
    CHECK(has(r, "unique.zip_load", "zip_load_array", "demand"));
  }
}

TEST_CASE("validate_case: all issues at once, deterministic order")  // NOLINT
{
  const auto mutate = [](NetworkCase& nc, DynamicSystem& dyn)
  {
    nc.line_array[0].x = k_nan;
    dyn.sixth_array[0].h = -1.0;
    dyn.sexs_array[0].tb = 0.0;
    dyn.event_array[0].type = "nope";
  };
  const auto a = corrupt(mutate);
  const auto b = corrupt(mutate);
  CHECK(a.errors.size() >= 4);
  CHECK(a.errors == b.errors);
  // family order: network, machines, controllers, loads, names, events
  const auto e = a.errors;
  REQUIRE(e.size() >= 4);
  CHECK(e.front().starts_with("line_array"));
  CHECK(e.back().starts_with("event_array"));
}

TEST_CASE(
    "Simulation::build refuses an invalid case with every error")  // NOLINT
{
  auto c = kundur();
  c.dyn.sixth_array[0].xdpp = 5.0;
  c.dyn.tgov1_array[0].t1 = 0.0;
  auto sim = Simulation::build(c.net, c.dyn);
  REQUIRE_FALSE(sim.has_value());
  CHECK(sim.error().find("xdpp") != std::string::npos);
  CHECK(sim.error().find("tgov1_array") != std::string::npos);
}

namespace
{

/// Max |z(t) − z(0)| of a 1 s run without events (a steady state stays).
double steady_drift(const gtopt::stab::test::LoadedCase& c)
{
  auto sim = Simulation::build(c.net, c.dyn);
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  SimulationOptions opts;
  opts.t_end = 1.0;
  opts.output_dt = 0.1;
  Trajectory traj;
  const auto rep = (*sim)->run(opts, traj);
  REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
  double drift = 0.0;
  for (const auto& z : traj.z) {
    for (std::size_t i = 0; i < z.size(); ++i) {
      drift = std::max(drift, std::abs(z[i] - traj.z.front()[i]));
    }
  }
  return drift;
}

}  // namespace

TEST_CASE(  // NOLINT
    "validate_case: equal orderings are legal where the model stays regular")
{
  SUBCASE("GENROU: xd = xdp = xdpp, xq = xqp = xdpp, T' = T'' (WECC 179)")
  {
    auto c = load_case("psd_three_bus/three_bus.json",
                       "psd_three_bus/genrou.dyn.json");
    c.dyn.event_array.clear();
    REQUIRE_FALSE(c.dyn.genrou_array.empty());
    auto& m = c.dyn.genrou_array.front();
    SUBCASE("xq = xqp (the WECC 179 units)")
    {
      m.xq = m.xqp;
    }
    SUBCASE("xqp = xdpp (no q-axis subtransient)")
    {
      m.xqp = m.xdpp;
    }
    SUBCASE("xdp = xdpp (no d-axis subtransient)")
    {
      m.xdp = m.xdpp;
    }
    SUBCASE("xd = xdp")
    {
      m.xd = m.xdp;
    }
    SUBCASE("tq0p = tq0pp and td0p = td0pp")
    {
      m.tq0p = m.tq0pp;
      m.td0p = m.td0pp;
    }
    const auto r = validate_case(c.net, c.dyn);
    CHECK_MESSAGE(r.ok(), error_text(r));
    CHECK(steady_drift(c) < 1e-8);
  }
  SUBCASE("GENSAL: xq = xdpp, xd = xdp, td0p = td0pp")
  {
    auto c = load_case("pf2gtopt_wscc9/nine_bus_avr_pss.net.json",
                       "pf2gtopt_wscc9/nine_bus_avr_pss.dyn.json");
    c.dyn.event_array.clear();
    REQUIRE_FALSE(c.dyn.gensal_array.empty());
    auto& m = c.dyn.gensal_array.front();
    m.xq = m.xdpp;
    m.xd = m.xdp;
    m.td0p = m.td0pp;
    const auto r = validate_case(c.net, c.dyn);
    CHECK_MESSAGE(r.ok(), error_text(r));
    CHECK(steady_drift(c) < 1e-8);
  }
  SUBCASE("sixth order: every pair equal")
  {
    const auto r = corrupt(
        [](NetworkCase& /*nc*/, DynamicSystem& dyn)
        {
          auto& m = dyn.sixth_array[0];
          m.xd = m.xdp;
          m.xdp = m.xdpp;
          m.xd = m.xdpp;
          m.xq = m.xqp;
          m.xqp = m.xdpp;
          m.xq = m.xdpp;
          m.td0p = m.td0pp;
          m.tq0p = m.tq0pp;
        });
    CHECK(count_rule(r, "range.order") == 0);
  }
  SUBCASE("limiters: min = max is a fixed output")
  {
    const auto r = corrupt(
        [](NetworkCase& /*nc*/, DynamicSystem& dyn)
        {
          dyn.sexs_array[0].emin = 2.0;
          dyn.sexs_array[0].emax = 2.0;
          dyn.tgov1_array[0].vmin = 1.0;
          dyn.tgov1_array[0].vmax = 1.0;
          dyn.stab1_array[0].hlim = 0.0;
        });
    CHECK(count_rule(r, "range.bounds") == 0);
    CHECK_FALSE(has(r, "range.positive", "stab1_array", "hlim"));
  }
}

TEST_CASE(  // NOLINT
    "validate_case: equal orderings that make the model singular stay errors")
{
  SUBCASE("GENROU xdpp = xl ((X''d − Xl)/(X'd − Xl) flux split)")
  {
    auto c = load_case("psd_three_bus/three_bus.json",
                       "psd_three_bus/genrou.dyn.json");
    auto& m = c.dyn.genrou_array.front();
    m.xl = m.xdpp;
    const auto r = validate_case(c.net, c.dyn);
    CHECK(has(r, "range.order", "genrou_array", "xdpp"));
  }
  SUBCASE("GENSAL xdpp = xl")
  {
    auto c = load_case("pf2gtopt_wscc9/nine_bus_avr_pss.net.json",
                       "pf2gtopt_wscc9/nine_bus_avr_pss.dyn.json");
    auto& m = c.dyn.gensal_array.front();
    m.xl = m.xdpp;
    const auto r = validate_case(c.net, c.dyn);
    CHECK(has(r, "range.order", "gensal_array", "xdpp"));
  }
  SUBCASE("IEEET1 saturation points E2 = E1 (curve undefined)")
  {
    auto c = load_case("pf2gtopt_wscc9/nine_bus_avr_pss.net.json",
                       "pf2gtopt_wscc9/nine_bus_avr_pss.dyn.json");
    REQUIRE_FALSE(c.dyn.ieeet1_array.empty());
    auto& x = c.dyn.ieeet1_array.front();
    x.sat_a = std::nullopt;
    x.sat_b = std::nullopt;
    x.e1 = 3.0;
    x.se1 = 0.1;
    x.e2 = 3.0;
    x.se2 = 0.4;
    const auto r = validate_case(c.net, c.dyn);
    CHECK(has(r, "range.order", "ieeet1_array", "e2"));
  }
  SUBCASE("IEEET1 KE = 0: the PSS/E convention is flagged (warning)")
  {
    auto c = load_case("pf2gtopt_wscc9/nine_bus_avr_pss.net.json",
                       "pf2gtopt_wscc9/nine_bus_avr_pss.dyn.json");
    REQUIRE_FALSE(c.dyn.ieeet1_array.empty());
    CHECK_FALSE(
        has(validate_case(c.net, c.dyn), "model.convention", "ieeet1_array", "ke"));
    c.dyn.ieeet1_array.front().ke = 0.0;
    const auto r = validate_case(c.net, c.dyn);
    CHECK(has(r, "model.convention", "ieeet1_array", "ke"));
  }
  SUBCASE("a reversed ordering is still rejected")
  {
    auto c = load_case("psd_three_bus/three_bus.json",
                       "psd_three_bus/genrou.dyn.json");
    auto& m = c.dyn.genrou_array.front();
    m.xq = m.xqp - 0.01;
    m.tq0pp = m.tq0p + 0.01;
    const auto r = validate_case(c.net, c.dyn);
    CHECK(has(r, "range.order", "genrou_array", "xq"));
    CHECK(has(r, "range.order", "genrou_array", "tq0p"));
  }
  SUBCASE("limiter min > max")
  {
    const auto r = corrupt(
        [](NetworkCase& /*nc*/, DynamicSystem& dyn)
        {
          dyn.tgov1_array[0].vmin = 1.0;
          dyn.tgov1_array[0].vmax = 0.999;
          dyn.stab1_array[0].hlim = -0.1;
        });
    CHECK(has(r, "range.bounds", "tgov1_array", "vmin"));
    CHECK(has(r, "range.non_negative", "stab1_array", "hlim"));
  }
}

TEST_CASE("validate_case runs on gtopt's check registry")  // NOLINT
{
  const auto& reg = case_check_registry();
  REQUIRE(reg.size() == 10);
  const std::vector<std::string> names {"network",
                                        "machines",
                                        "converters",
                                        "controllers",
                                        "loads",
                                        "playback",
                                        "names",
                                        "events",
                                        "protections",
                                        "discrete_controls"};
  for (std::size_t i = 0; i < names.size(); ++i) {
    CHECK(reg.families()[i].name == names[i]);
    CHECK(reg.families()[i].cost == gtopt::CheckCost::cheap);
  }
  // the runner stamps the family on each finding
  auto c = kundur();
  c.dyn.sexs_array[0].tb = -1.0;
  c.net.line_array[0].x = k_nan;
  const auto r = validate_case(c.net, c.dyn);
  bool sexs = false;
  bool line = false;
  for (const auto& d : r.diagnostics()) {
    if (d.meta.element_class == "sexs_array" && d.meta.field == "tb") {
      sexs = true;
      CHECK(d.meta.family == "controllers");
      CHECK(d.severity == gtopt::Severity::error);
      CHECK(d.meta.uid == std::to_string(c.dyn.sexs_array[0].uid));
    }
    if (d.meta.element_class == "line_array" && d.meta.field == "x") {
      line = true;
      CHECK(d.meta.family == "network");
    }
  }
  CHECK(sexs);
  CHECK(line);
}

TEST_CASE("gtopt_dyn --check: the report and the exit code")  // NOLINT
{
  SUBCASE("a valid case: ok, exit 0")
  {
    const auto c = kundur();
    const auto r = check_case(c.net, c.dyn);
    CHECK(r.ok());  // exit code 0
    const auto text = gtopt::validation_result_to_json(r);
    CHECK(text.find("\"ok\":true") != std::string::npos);
    CHECK(text.find("\"num_errors\":0") != std::string::npos);
  }
  SUBCASE("errors keep family, element, uid, field and rule: exit 1")
  {
    auto c = kundur();
    c.dyn.sexs_array[0].tb = -1.0;
    const auto r = check_case(c.net, c.dyn);
    CHECK_FALSE(r.ok());  // exit code 1
    const auto rep = gtopt::make_validation_report(r);
    CHECK_FALSE(rep.ok);
    CHECK(rep.num_errors >= 1);
    REQUIRE_FALSE(rep.diagnostics.empty());
    const auto& d = rep.diagnostics.back();  // errors after warnings
    CHECK(d.severity == "error");
    CHECK(d.family == "controllers");
    CHECK(d.element_class == "sexs_array");
    CHECK(d.uid == std::to_string(c.dyn.sexs_array[0].uid));
    CHECK(d.field == "tb");
    CHECK_FALSE(d.rule.empty());
    const auto text = gtopt::validation_result_to_json(r);
    CHECK(text.find("sexs_array") != std::string::npos);
  }
  SUBCASE("a load error: one load.parse error, exit 1")
  {
    const std::expected<DynamicSystem, std::string> bad =
        std::unexpected(std::string {"bad JSON"});
    const auto c = kundur();
    const auto r = check_case(c.net, bad);
    CHECK_FALSE(r.ok());
    const auto rep = gtopt::make_validation_report(r);
    REQUIRE(rep.diagnostics.size() == 1);
    CHECK(rep.diagnostics[0].rule == "load.parse");
    CHECK(rep.diagnostics[0].family == "load");
    CHECK(rep.diagnostics[0].message == "bad JSON");
  }
}

TEST_CASE("validate_case: suspect stator resistance (warning)")  // NOLINT
{
  auto c = kundur();
  CHECK(count_rule(validate_case(c.net, c.dyn), "suspect.ra") == 0);
  // a classical machine: ra against 0.05 and against X'd
  const auto with_ra = [&](double ra, double xdp)
  {
    DynamicSystem d;
    d.gencls_array.push_back(Gencls {
        .uid = Uid {1},
        .name = "c",
        .generator = c.net.generator_array.front().uid,
        .ra = ra,
        .xdp = xdp,
    });
    return validate_case(c.net, d);
  };
  const auto big = with_ra(0.08, 0.3);
  CHECK(count_rule(big, "suspect.ra") == 1);
  CHECK(error_text(big).find("suspect.ra") == std::string::npos);  // warning
  CHECK(count_rule(with_ra(0.04, 0.03), "suspect.ra") == 1);  // >= X'd
  CHECK(count_rule(with_ra(0.003, 0.3), "suspect.ra") == 0);
  CHECK(count_rule(with_ra(0.0, 0.3), "suspect.ra") == 0);
}

TEST_CASE(
    "validate_case: a synchronous unit online at 0 MW (warning)")  // NOLINT
{
  // G2 (bus B2, PV) at 0 MW: it spins, inertia, AVR and governor in.
  // Legitimate (condenser, spinning reserve), so a warning; an explicit
  // status silences it
  const auto zero_mw = [](const gtopt::OptBool& active, gtopt::Uid uid)
  {
    auto c = kundur();
    for (auto& g : c.net.generator_array) {
      if (g.uid == uid) {
        g.pgen = 0.0;
        g.active = active;
      }
    }
    return validate_case(c.net, c.dyn);
  };
  const auto c = kundur();
  CHECK(count_rule(validate_case(c.net, c.dyn), "status.online_zero_mw") == 0);

  const auto r = zero_mw({}, 2);
  CHECK(count_rule(r, "status.online_zero_mw") == 1);
  CHECK(r.ok());  // a warning, never an error
  CHECK(error_text(r).find("status.online_zero_mw") == std::string::npos);
  CHECK(has(r, "status.online_zero_mw", "generator_array", "active"));

  // an explicit status: no warning either way
  CHECK(count_rule(zero_mw(true, 2), "status.online_zero_mw") == 0);
  CHECK(count_rule(zero_mw(false, 2), "status.online_zero_mw") == 0);
  // the slack's pgen is a load-flow guess (G3 on B3)
  CHECK(count_rule(zero_mw({}, 3), "status.online_zero_mw") == 0);

  // no machine model (a fixed injection): not a spinning machine
  {
    auto u = kundur();
    u.net.generator_array[1].pgen = 0.0;
    std::erase_if(u.dyn.sixth_array,
                  [](const auto& m) { return m.generator == 2; });
    std::erase_if(u.dyn.sexs_array,
                  [](const auto& m) { return m.generator == 2; });
    std::erase_if(u.dyn.tgov1_array,
                  [](const auto& m) { return m.generator == 2; });
    std::erase_if(u.dyn.stab1_array,
                  [](const auto& m) { return m.generator == 2; });
    u.dyn.options.unmodeled_generator = "constant_power";
    CHECK(count_rule(validate_case(u.net, u.dyn), "status.online_zero_mw")
          == 0);
  }
  // an SVC at 0 MW (its normal state): no rotating machine, no warning
  {
    auto u = kundur();
    u.net.generator_array.push_back(StabGenerator {
        .uid = 5,
        .name = "SVC",
        .bus = 2,
        .pgen = 0.0,
        .qgen = 0.0,
    });
    u.dyn.csvgn1_array.push_back(Csvgn1 {
        .uid = 1,
        .name = "SVC",
        .generator = 5,
        .vmax = 1.0,
        .vmin = 0.0,
    });
    const auto rs = validate_case(u.net, u.dyn);
    CHECK(count_rule(rs, "status.online_zero_mw") == 0);
  }
}
