// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      test_excitation_limiters.cpp
 * @brief     IEEE 421.5-2016 excitation limiters OEL2C, UEL1, UEL2C, SCL1C
 *            and their summing-point / take-over gate inputs of every
 *            exciter
 *
 * Unit tier: registry, validation, flat start, Jacobian vs finite
 * differences in every mode, an inactive limiter leaves the trajectory
 * of every exciter unchanged.  Behaviour tier (SMIB of the OpenIPSL
 * PSS/E tests, GENROU + SEXS at GEN1): the OEL2C inverse-time timer
 * against the IEEE C50.13 curve t = 33.75/(I² − 1), the field current
 * brought to ILIM at both positions, the UEL1 / UEL2C boundaries and the
 * SCL1C current limit reached at steady state.  System tier (suite
 * `validation`): the STEPSS Nordic test system, operating point A
 * (Van Cutsem et al., IEEE PES TR-87 / V6), without LTCs: the fixed-time
 * OEL of g12 and the short-term voltages against Dynawo's DynaWaltz
 * Nordic reference.
 */

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <format>
#include <functional>
#include <print>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt_stability/models/model_registry.hpp>
#include <gtopt_stability/validate_case.hpp>

#include "jacobian_fd.hpp"
#include "openipsl_smib.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::oipsl_case;

namespace
{

/// An OEL2C that never acts at a field current near `i0`: thermal limit
/// well above, summing point (voelmax = 0) or take-over (voelmax = 0.1).
/// The PI gains (0.1, 0.1) hold the limit without a limit cycle in the
/// SMIB through every exciter; the faster (0.5, 2) of the first draft
/// cycled against the high-gain AVR loops (SEXS K = 100).
Oel2c lim_oel(double i0, int position)
{
  const double vmax = position == 2 ? 0.1 : 0.0;
  return {
      .uid = 1,
      .name = "OEL",
      .generator = 1,
      .position = position,
      .itfpu = 1.5 * i0,
      .iinst = 2.0 * i0,
      .ilim = 1.5 * i0,
      .vinvmin = 0.0,
      .tfcl = 33.75,
      .kpoel = 0.1,
      .kioel = 0.1,
      .voelmax1 = vmax,
      .voelmin1 = -1.0,
      .voelmax2 = vmax,
      .voelmin2 = -1.0,
      .voelmax3 = vmax,
      .voelmin3 = -1.0,
  };
}

/// PI gains (0.1, 0.1) and, at the take-over gate, a ±0.1 output range:
/// the integrator starts at VUIMIN and must climb above the AVR error
/// before the HV gate passes it.
Uel1 lim_uel1(int position)
{
  return {
      .uid = 1,
      .name = "UEL",
      .generator = 1,
      .position = position,
      .kuc = 1.0,
      .kur = 1.6,
      .kul = 0.1,
      .kui = 0.1,
      .vuimax = position == 2 ? 0.1 : 1.0,
      .vuimin = position == 2 ? -0.1 : 0.0,
  };
}

Uel2c lim_uel2c(int position)
{
  return {
      .uid = 1,
      .name = "UEL2",
      .generator = 1,
      .position = position,
      .tuv = 0.05,
      .vbias = 0.9,
      .k1 = 2.0,
      .k2 = 2.0,
      .tup = 0.05,
      .tuq = 0.05,
      .tqref = 0.05,
      .p1 = 0.0,
      .q1 = -0.6,
      .p2 = 0.5,
      .q2 = -0.5,
      .p3 = 1.0,
      .q3 = -0.3,
      .sw1 = 1,
      .kfix = 1.0,
      .xq = 1.75,
      .kul = 0.1,
      .kui = 0.1,
      .vuimax = position == 2 ? 0.1 : 1.0,
      .vuimin = position == 2 ? -0.1 : 0.0,
      .vuelmax1 = position == 2 ? 0.1 : 1.0,
      .vuelmin1 = position == 2 ? -0.1 : 0.0,
      .vuelmax2 = position == 2 ? 0.1 : 1.0,
      .vuelmin2 = position == 2 ? -0.1 : 0.0,
  };
}

Scl1c lim_scl(double isclim)
{
  return {
      .uid = 1,
      .name = "SCL",
      .generator = 1,
      .isclim = isclim,
      .k = 1.0,
      .vscldb = 0.01,
      .tdscl = 1.0,
      .tit = 0.05,
      .tqscl = 0.05,
      .kpoex = 0.5,
      .kioex = 2.0,
      .kpuex = 0.5,
      .kiuex = 2.0,
      .vsclmax = 1.0,
      .vsclmin = 0.0,
  };
}

SimulationOptions lim_opts(double t_end)
{
  SimulationOptions o;
  o.t_end = t_end;
  o.output_dt = 0.01;
  o.dae.rtol = 1e-7;
  o.dae.atol = 1e-9;
  // short fault runs: a fine step through the fault; the long limiter
  // runs (40-200 s) are driven by the error test and the roots
  o.dae.h_max = t_end > 10.0 ? 0.02 : 5e-3;
  return o;
}

/// An OpenIPSL SMIB case with its fault: "dir/name" is cases/dir/name.json
/// + name.dyn.json (a case of its own), otherwise `dyn` on the shared SMIB
/// of cases/openipsl_psse.
gtopt::stab::test::LoadedCase lim_load(std::string_view dyn)
{
  if (dyn.contains('/')) {
    return gtopt::stab::test::load_case(std::format("{}.json", dyn),
                                        std::format("{}.dyn.json", dyn));
  }
  return oipsl_case(dyn);
}

/// The SMIB of the OpenIPSL PSS/E tests with `dyn`'s controllers, no
/// fault, plus `tweak`.
gtopt::stab::test::LoadedCase lim_case(
    std::string_view dyn, const std::function<void(DynamicSystem&)>& tweak)
{
  auto c = lim_load(dyn);
  c.dyn.event_array.clear();
  tweak(c.dyn);
  return c;
}

std::unique_ptr<Simulation> lim_build(const gtopt::stab::test::LoadedCase& c)
{
  auto s = Simulation::build(c.net, c.dyn);
  REQUIRE_MESSAGE(s.has_value(), gtopt::stab::test::error_of(s));
  return std::move(*s);
}

/// GEN1's machine-base field current at the initial steady state of
/// `dyn` (read through an inactive OEL2C).
double lim_ifd0(std::string_view dyn)
{
  const auto c = lim_case(
      dyn, [](DynamicSystem& d) { d.oel2c_array = {lim_oel(1.0, 1)}; });
  auto s = lim_build(c);
  const int k = s->var_index("OEL.i");
  REQUIRE(k >= 0);
  return s->initial_state()[static_cast<std::size_t>(k)];
}

Event vref_step(double t, double dv)
{
  return {
      .uid = 9,
      .name = "vref_step",
      .time = t,
      .type = "reference_change",
      .generator = 1,
      .ref = std::string {"vref"},
      .value = dv,
      .mode = std::string {"delta"},
  };
}

double col_at(const Trajectory& tr, std::string_view n, double t)
{
  const int c = tr.column(n);
  REQUIRE_MESSAGE(c >= 0, std::string {n});
  return tr.at(c, t);
}

/// First output time at which `pred` holds for column `n` (−1: never).
double first_time(const Trajectory& tr,
                  std::string_view n,
                  const std::function<bool(double)>& pred)
{
  const int c = tr.column(n);
  REQUIRE_MESSAGE(c >= 0, std::string {n});
  for (std::size_t i = 0; i < tr.t.size(); ++i) {
    if (pred(tr.z[i][static_cast<std::size_t>(c)])) {
      return tr.t[i];
    }
  }
  return -1.0;
}

/// The exciters with an OpenIPSL SMIB case, and their case file.
constexpr std::array<std::pair<std::string_view, std::string_view>, 13>
    k_lim_exciters {{
        {"sexs", "sexs"},
        {"ieeet1", "ieeet1"},
        {"ieeex1", "ieeex1"},
        {"esdc1a", "esdc1a"},
        {"esdc4b", "dc4b"},
        {"esac1a", "esac1a"},
        {"esac8b", "ac8b"},
        {"exac1", "exac1"},
        {"exac2", "exac2"},
        {"scrx", "scrx"},
        {"esst1a", "esst1a"},
        {"esst4b", "openipsl_esst4b/openipsl_esst4b"},
        {"esac7b", "openipsl_esac7b/openipsl_esac7b"},
    }};

}  // namespace

TEST_CASE("excitation limiters: registry and graphs")  // NOLINT
{
  for (const auto& [name, role] : {std::pair {"oel2c", ModelRole::oel},
                                   std::pair {"uel1", ModelRole::uel},
                                   std::pair {"uel2c", ModelRole::uel},
                                   std::pair {"scl1c", ModelRole::scl}})
  {
    CAPTURE(name);
    const auto* k = find_model_kind(name);
    REQUIRE(k != nullptr);
    CHECK(k->role == role);
    REQUIRE(k->graph_problems != nullptr);
    CHECK(k->graph_problems().empty());
    REQUIRE(k->schema != nullptr);
    CHECK(k->schema().has_value());
  }
  // the limiters come before every exciter: initialised first
  const auto& reg = model_registry();
  const auto pos = [&reg](std::string_view n)
  {
    return std::ranges::find_if(reg,
                                [n](const ModelKind& k) { return k.name == n; })
        - reg.begin();
  };
  for (const auto& [ex, file] : k_lim_exciters) {
    CAPTURE(ex);
    CHECK(pos("scl1c") < pos(ex));
  }
}

TEST_CASE("excitation limiters: validation")  // NOLINT
{
  const auto rules = [](const auto& tweak)
  {
    auto c = lim_case("sexs", tweak);
    return validate_case(c.net, c.dyn);
  };
  const auto has = [](const gtopt::ValidationResult& r, std::string_view rule)
  { return count_rule(r, rule) > 0; };

  SUBCASE("a valid set of limiters has no findings of theirs")
  {
    const auto r = rules(
        [](DynamicSystem& d)
        {
          d.oel2c_array = {lim_oel(1.0, 1)};
          d.uel2c_array = {lim_uel2c(2)};
          d.scl1c_array = {lim_scl(1.2)};
        });
    for (const auto& m : r.errors) {
      MESSAGE(m);
    }
    CHECK(r.ok());
  }
  SUBCASE("parts not modelled are errors, never silent")
  {
    const auto r = rules(
        [](DynamicSystem& d)
        {
          auto o = lim_oel(1.0, 1);
          o.ireset = 0.1;
          d.oel2c_array = {o};
          auto u = lim_uel1(1);
          u.kuf = 0.5;
          d.uel1_array = {u};
        });
    CHECK(count_rule(r, "model.unsupported") == 2);
  }
  SUBCASE("positions")
  {
    CHECK(has(rules(
                  [](DynamicSystem& d)
                  {
                    auto o = lim_oel(1.0, 1);
                    o.position = 3;
                    d.oel2c_array = {o};
                  }),
              "enum.position"));
    CHECK(has(rules(
                  [](DynamicSystem& d)
                  {
                    auto s = lim_scl(1.2);
                    s.position = 2;
                    d.scl1c_array = {s};
                  }),
              "enum.position"));
    // ESST1A: its own UEL code selects the summing point or a gate
    auto c = lim_case("esst1a",
                      [](DynamicSystem& d) { d.uel1_array = {lim_uel1(2)}; });
    CHECK(has(validate_case(c.net, c.dyn), "ref.position"));
    c.dyn.esst1a_array.front().uel = 3;
    CHECK(!has(validate_case(c.net, c.dyn), "ref.position"));
  }
  SUBCASE("one limiter per role, and an exciter to drive")
  {
    CHECK(has(rules(
                  [](DynamicSystem& d)
                  {
                    d.uel1_array = {lim_uel1(1)};
                    d.uel2c_array = {lim_uel2c(1)};
                  }),
              "unique.limiter"));
    CHECK(has(rules(
                  [](DynamicSystem& d)
                  {
                    d.sexs_array.clear();
                    d.oel2c_array = {lim_oel(1.0, 1)};
                  }),
              "ref.exciter"));
  }
  SUBCASE("UEL2C table and lead-lags")
  {
    CHECK(has(rules(
                  [](DynamicSystem& d)
                  {
                    auto u = lim_uel2c(1);
                    u.p3 = 0.4;  // not increasing
                    d.uel2c_array = {u};
                  }),
              "range.order"));
    CHECK(has(rules(
                  [](DynamicSystem& d)
                  {
                    auto u = lim_uel2c(1);
                    u.p2.reset();  // p3 after an unset p2
                    d.uel2c_array = {u};
                  }),
              "table.points"));
    CHECK(has(rules(
                  [](DynamicSystem& d)
                  {
                    auto u = lim_uel2c(1);
                    u.tu1 = 1.0;  // lead without lag
                    d.uel2c_array = {u};
                  }),
              "range.positive"));
  }
}

TEST_CASE("excitation limiters: flat start and Jacobian")  // NOLINT
{
  const double i0 = lim_ifd0("sexs");
  CHECK(i0 > 0.5);
  const std::vector<std::pair<std::string, std::function<void(DynamicSystem&)>>>
      sets {
          {"OEL", [&](DynamicSystem& d) { d.oel2c_array = {lim_oel(i0, 1)}; }},
          {"OEL",
           [&](DynamicSystem& d)
           {
             auto o = lim_oel(i0, 2);
             o.sw1 = 1;
             o.kfb = 0.1;
             o.kdoel = 0.2;
             o.tdoel = 0.05;
             o.tc1oel = 0.2;
             o.tb1oel = 0.5;
             o.troel = 0.02;
             o.taoel = 0.1;
             d.oel2c_array = {o};
           }},
          {"UEL", [](DynamicSystem& d) { d.uel1_array = {lim_uel1(1)}; }},
          {"UEL",
           [](DynamicSystem& d)
           {
             auto u = lim_uel1(2);
             u.tu1 = 0.1;
             u.tu2 = 0.3;
             d.uel1_array = {u};
           }},
          {"UEL2", [](DynamicSystem& d) { d.uel2c_array = {lim_uel2c(1)}; }},
          {"UEL2",
           [](DynamicSystem& d)
           {
             auto u = lim_uel2c(2);
             u.sw1 = 0;
             u.tadj = 0.1;
             u.k1 = 1.0;
             d.uel2c_array = {u};
           }},
          {"SCL",
           [&](DynamicSystem& d) { d.scl1c_array = {lim_scl(2.0 * i0)}; }},
          {"SCL",
           [&](DynamicSystem& d)
           {
             auto s = lim_scl(2.0);
             s.sw1 = 1;
             s.sw2 = 1;
             s.k = 2.0;
             s.tinv = 0.5;
             d.scl1c_array = {s};
           }},
      };
  for (const auto& [dev, tweak] : sets) {
    CAPTURE(dev);
    auto c = lim_case("sexs", tweak);
    auto s = lim_build(c);
    CHECK(s->init_residual() < 1e-10);
    // no drift without events
    Trajectory tr;
    auto rep = s->run(lim_opts(5.0), tr);
    REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
    double drift = 0.0;
    for (const auto& zs : tr.z) {
      for (std::size_t i = 0; i < zs.size(); ++i) {
        drift = std::max(drift, std::abs(zs[i] - tr.z.front()[i]));
      }
    }
    CHECK(drift < 1e-8);
    // Jacobian at a perturbed state, and with each root of the limiter
    auto s2 = lim_build(c);
    std::vector<double> z(s2->initial_state().begin(),
                          s2->initial_state().end());
    for (std::size_t i = 0; i < z.size(); ++i) {
      z[i] += 0.003 * std::sin((1.7 * static_cast<double>(i)) + 0.3)
          * std::max(0.1, std::abs(z[i]));
    }
    // the SCL PIs start at the kink of their [0, 999] output clamp: move
    // them off it (a finite difference across a kink is no test)
    for (const auto* n : {"SCL.pio", "SCL.piu"}) {
      if (const int k = s2->var_index(n); k >= 0) {
        z[static_cast<std::size_t>(k)] = 0.2;
      }
    }
    auto& pb = s2->problem();
    (void)pb.update_modes(0.0, z);
    std::vector<std::string> msgs;
    CHECK(gtopt::stab::test::fd_jacobian_mismatches(pb, z, 0.0, &msgs) == 0);
    for (const auto& m : msgs) {
      MESSAGE(m);
    }
    const int roots = gtopt::stab::test::check_each_mode(
        [&] { return Simulation::build(c.net, c.dyn); }, dev);
    CHECK(roots > 0);
  }
}

namespace
{

/// The exciter of generator 1 of `s` (a block graph with the take-over
/// gates).
const BlockDiagramDae& lim_exciter(const Simulation& s)
{
  for (const auto& [gen, d] : s.controllers()) {
    const auto* g = dynamic_cast<const BlockDiagramDae*>(d);
    if (gen == Uid {1} && g != nullptr
        && !std::isnan(g->block_input(s.initial_state(), "oel_lv")))
    {
      return *g;
    }
  }
  FAIL("no exciter with take-over gates");
  throw std::logic_error("unreachable");
}

}  // namespace

TEST_CASE("excitation limiters: every exciter, inactive = unchanged")  // NOLINT
{
  // the SMIB fault (2.00-2.15 s) with and without inactive limiters on
  // both positions: the same trajectory (the gates stay open, the summed
  // outputs at 0).  At the take-over gates an inactive limiter sits at
  // its output limit, which must clear what the gate sees through the
  // fault: each exciter's own gate input (VR/KA on ESDC4B, 9.8 at the
  // steady state; the AVR error on SEXS), its range over the run without
  // limiters widened by max(1, |bound|) on each side.
  //
  // Identity is checked against integration error, not below it: the
  // limiters add unknowns (and a few roots: restarts) that change BDF's
  // step sequence, so the two runs differ by their global errors.  That
  // difference converges with rtol (esac1a efd: 4.1e-5, 3.5e-6, 3.3e-6,
  // 1.7e-7, 6.8e-8, 2.0e-8 at rtol 1e-4, 1e-6, 1e-7, 1e-8, 1e-9, 1e-10;
  // esst1a 3.6e-4 ... 1.4e-9), and one run's own global error against a
  // 1e-10 reference is 10-20·rtol (efd 9.6e-7 at 1e-7, 2.0e-7 at 1e-8),
  // so the old |diff| < 1e-6 at rtol 1e-7 asked for less than the
  // integrator's accuracy (esac1a 3.1e-6, esst1a 1.6e-6).  At rtol 1e-8
  // every exciter is within 1.1e-7 (sexs; the others <= 5.4e-8): the bound
  // is 20·rtol, two runs' errors.  rtol 1e-9 is out of reach for ESAC7B
  // (Newton stalls at h_min, t = 0.03 s).  Before the fault the runs must
  // agree to rounding: an inactive limiter that moved the initial point
  // (an offset at a summing junction) shows there, at any rtol.
  constexpr double k_rtol = 1e-8;
  for (const auto& [ex, file] : k_lim_exciters) {
    CAPTURE(ex);
    double lo = 0.0;
    double hi = 0.0;
    // crossings handled on the limiters' roots (OEL, UEL, SCL)
    long lim_hits = 0;
    const auto run =
        [&](const std::function<void(DynamicSystem&)>& tweak, bool probe)
    {
      auto c = lim_load(file);
      tweak(c.dyn);
      auto s = lim_build(c);
      CHECK(s->init_residual() < 1e-8);
      auto o = lim_opts(5.0);
      o.dae.rtol = k_rtol;
      o.dae.atol = k_rtol / 100.0;
      if (probe) {
        const auto* g = &lim_exciter(*s);
        lo = hi = g->block_input(s->initial_state(), "oel_lv");
        o.on_step = [g, &lo, &hi](double, std::span<const double> z)
        {
          const double u = g->block_input(z, "oel_lv");
          lo = std::min(lo, u);
          hi = std::max(hi, u);
        };
      }
      Trajectory tr;
      auto rep = s->run(o, tr);
      REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
      lim_hits = 0;
      for (std::size_t k = 0; k < rep->root_hits.size(); ++k) {
        const auto [dev, local] =
            s->problem().root_owner(RootIdx {static_cast<int>(k)});
        const std::string_view m = dev != nullptr ? dev->model() : "";
        if (m == "oel2c" || m == "uel1" || m == "scl1c") {
          lim_hits += rep->root_hits[k];
        }
      }
      return std::pair {std::move(s), std::move(tr)};
    };
    const auto [s0, t0] = run([](DynamicSystem&) {}, true);
    const double vmax = hi + std::max(1.0, std::abs(hi));
    const double vmin = lo - std::max(1.0, std::abs(lo));
    MESSAGE(std::format(
        "{}: gate input in [{:.4f}, {:.4f}], inactive limits [{:.4f}, {:.4f}]",
        ex,
        lo,
        hi,
        vmin,
        vmax));
    for (const int pos : {1, 2}) {
      CAPTURE(pos);
      const auto [s1, t1] = run(
          [&](DynamicSystem& d)
          {
            auto o = lim_oel(10.0, pos);
            if (pos == 2) {
              o.voelmax1 = o.voelmax2 = o.voelmax3 = vmax;
            }
            d.oel2c_array = {o};
            auto u = lim_uel1(pos);
            u.kur = 20.0;  // a radius no operating point reaches
            if (pos == 2) {
              u.vuimin = vmin;
            }
            d.uel1_array = {u};
            d.scl1c_array = {lim_scl(10.0)};
            if (ex == "esst1a") {
              d.esst1a_array.front().uel = pos == 2 ? 3 : 1;
            }
          },
          false);
      const std::string efd = gtopt::stab::test::controller_output(*s0, "efd");
      const std::string efd1 = gtopt::stab::test::controller_output(*s1, "efd");
      REQUIRE(!efd.empty());
      const auto diff_at = [&](double t)
      {
        return std::max(
            std::abs(col_at(t0, efd, t) - col_at(t1, efd1, t)),
            std::abs(col_at(t0, "G1.dw", t) - col_at(t1, "G1.dw", t)));
      };
      const double pre = diff_at(1.0);  // the fault starts at 2.00 s
      double err = pre;
      for (const double t : {2.05, 2.2, 3.0, 5.0}) {
        err = std::max(err, diff_at(t));
      }
      MESSAGE(
          std::format("{} pos {}: max |diff| {:.3e} (before the fault {:.3e})",
                      ex,
                      pos,
                      err,
                      pre));
      CHECK(pre < 1e-12);
      CHECK(err < 20.0 * k_rtol);
      // no limiter root chatters while inactive: the OEL2C output clamps
      // whose input sits on their bound (identically 0 root functions)
      // fired ~55k times per run before DaeOptions::root_hold
      MESSAGE(
          std::format("{} pos {}: limiter root hits {}", ex, pos, lim_hits));
      CHECK(lim_hits < 50);
    }
  }
}

TEST_CASE("excitation limiters: each exciter acts on VOEL and VUEL")  // NOLINT
{
  // an OEL2C whose thermal limit is just above the initial field current
  // and a vref step up: the limiter takes the field current back to ILIM
  // through every exciter, at both positions
  //
  // At the take-over gate (position 2) the OEL output lives in the units
  // of the exciter's gate input: the AVR error on most exciters (|u| <
  // 0.05 at rest, the ±0.1 range of lim_oel clears it), but VR/(KA·VT)
  // on ESDC4B (KA = 0.15: u = 9.80 at rest).  There an output at 0.1
  // holds the LV gate at the steady state, which has no solution
  // ("block 'oel_lv' cannot be solved backward for output 9.80"); a range
  // just above u (9.9) clamps the vref step by itself (IFD 1 % under
  // ILIM, the OEL never acts); the PI at the AVR-error gains (0.1, 0.1)
  // does not reach ILIM in 80 s (3 % over).  So when u >= 0.05 the
  // range and the gains scale with u: VOELMAX = 1.1·u, KP = KI = 0.1·u
  // (ESDC4B: 10.78, 0.98: peak 1.053·ILIM, ILIM at 80 s to 1e-5).
  for (const auto& [ex, file] : k_lim_exciters) {
    CAPTURE(ex);
    const double i0 = lim_ifd0(file);
    double u0 = 0.0;  // the exciter's LV gate input at rest
    {
      auto probe = lim_build(lim_case(
          file, [](DynamicSystem& d) { d.oel2c_array = {lim_oel(1.0, 1)}; }));
      u0 = lim_exciter(*probe).block_input(probe->initial_state(), "oel_lv");
    }
    MESSAGE(std::format("{}: LV gate input at rest {:.4f}", ex, u0));
    for (const int pos : {1, 2}) {
      CAPTURE(pos);
      auto c = lim_case(file,
                        [&](DynamicSystem& d)
                        {
                          auto o = lim_oel(i0, pos);
                          if (pos == 2 && u0 >= 0.05) {
                            o.voelmax1 = o.voelmax2 = o.voelmax3 = 1.1 * u0;
                            o.kpoel = o.kioel = 0.1 * u0;
                          }
                          o.itfpu = 1.02 * i0;
                          o.ilim = 1.02 * i0;
                          o.iinst = 1.6 * i0;
                          o.tfcl = 1.0;
                          o.k2 = 5.0;
                          o.krd = -0.5;
                          d.oel2c_array = {o};
                          d.event_array = {vref_step(0.5, 0.05)};
                        });
      auto s = lim_build(c);
      Trajectory tr;
      auto rep = s->run(lim_opts(80.0), tr);
      REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
      const double ilim = 1.02 * i0;
      // the field current went above the limit, then back to it
      double peak = 0.0;
      const int ci = tr.column("OEL.i");
      for (const auto& zs : tr.z) {
        peak = std::max(peak, zs[static_cast<std::size_t>(ci)]);
      }
      CHECK(peak > 1.01 * ilim);
      CHECK(col_at(tr, "OEL.i", 80.0) == doctest::Approx(ilim).epsilon(2e-3));
    }
  }
}

TEST_CASE("OEL2C: actuation time follows the inverse-time curve")  // NOLINT
{
  // K2 = 1, C2 = 2, TFCL = 33.75 s, FIXED = 0, KFB = 0: the timer reaches
  // TFCL when ∫ (IS² − 1) dt = 33.75 s, the IEEE C50.13 short-time field
  // overload curve t = 33.75/(IS² − 1) at a constant IS.  The vref step
  // takes IFD to a plateau within ~1 s; the measured actuation time is
  // compared with the integral of the simulated IS (exact for the model)
  // and with the curve at the plateau value (the IEEE characteristic).
  const double i0 = lim_ifd0("sexs");
  std::println(
      "| ΔVref | IS plateau | t C50.13 [s] | t integral [s] | "
      "t gtopt [s] | err vs integral | err vs C50.13 |");
  for (const double dv : {0.04, 0.06, 0.09, 0.13}) {
    CAPTURE(dv);
    auto c = lim_case("sexs",
                      [&](DynamicSystem& d)
                      {
                        auto o = lim_oel(i0, 1);
                        o.itfpu = 1.01 * i0;
                        o.ilim = 1.01 * i0;
                        o.iinst = 3.0 * i0;
                        o.vinvmin = 0.0;
                        o.vinvmax = 99.0;
                        o.tfcl = 33.75;
                        o.k2 = 1.0;
                        o.c2 = 2.0;
                        o.krd = -1.0;
                        d.oel2c_array = {o};
                        d.event_array = {vref_step(1.0, dv)};
                      });
    auto s = lim_build(c);
    Trajectory tr;
    auto rep = s->run(lim_opts(200.0), tr);
    REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
    const double itf = 1.01 * i0;
    // actuation: the reference leaves IINST
    const double t_act = first_time(
        tr, "OEL.iref", [&](double v) { return v < (3.0 * i0) - 1e-6; });
    REQUIRE(t_act > 1.0);
    // the integral of the simulated IS up to the time it reaches 33.75
    const int ci = tr.column("OEL.i");
    double acc = 0.0;
    double t_int = -1.0;
    for (std::size_t k = 1; k < tr.t.size() && t_int < 0.0; ++k) {
      const double is0 = tr.z[k - 1][static_cast<std::size_t>(ci)] / itf;
      const double is1 = tr.z[k][static_cast<std::size_t>(ci)] / itf;
      const double h0 = std::max(0.0, (is0 * is0) - 1.0);
      const double h1 = std::max(0.0, (is1 * is1) - 1.0);
      const double dt = tr.t[k] - tr.t[k - 1];
      if (acc + (0.5 * (h0 + h1) * dt) >= 33.75) {
        t_int = tr.t[k - 1] + ((33.75 - acc) / std::max(h0, 1e-12));
      }
      acc += 0.5 * (h0 + h1) * dt;
    }
    REQUIRE(t_int > 0.0);
    const double is_plat = col_at(tr, "OEL.i", 0.5 * (1.0 + t_act)) / itf;
    const double t_c50 = 33.75 / ((is_plat * is_plat) - 1.0);
    const double d_act = t_act - 1.0;  // from the step
    std::println(
        "| {:.2f} | {:.4f} | {:.2f} | {:.2f} | {:.2f} | {:.2e} | "
        "{:.2e} |",
        dv,
        is_plat,
        t_c50,
        t_int - 1.0,
        d_act,
        std::abs(t_act - t_int) / d_act,
        std::abs(d_act - t_c50) / t_c50);
    // the timer integrates the curve: within an output step (10 ms)
    CHECK(std::abs(t_act - t_int) < 0.03);
    // the characteristic at the plateau: the rise of IFD (~1 s) is the
    // whole difference
    CHECK(std::abs(d_act - t_c50) < (0.05 * t_c50) + 1.0);
    // then the field current is held at ILIM
    CHECK(col_at(tr, "OEL.i", 200.0) == doctest::Approx(itf).epsilon(2e-3));
  }
}

TEST_CASE("UEL1, UEL2C, SCL1C: the limit is held at steady state")  // NOLINT
{
  SUBCASE("UEL1: |KUC·Vt − j·It| = KUR·|Vt| after a vref step down")
  {
    // the boundary set at the initial operating point plus a margin; the
    // vref step pushes the machine into it, the PI holds it on it
    auto c0 = lim_case("sexs", [](DynamicSystem&) {});
    for (const int pos : {1, 2}) {
      CAPTURE(pos);
      auto c = lim_case("sexs",
                        [&](DynamicSystem& d)
                        {
                          auto u = lim_uel1(pos);
                          // inactive at the start (VUC 1.03 < VUR
                          // 1.15), crossed after the step (VUC 1.11 >
                          // VUR 1.06 without the limiter)
                          u.kur = 1.15;
                          d.uel1_array = {u};
                          d.event_array = {vref_step(0.5, -0.08)};
                        });
      auto s = lim_build(c);
      Trajectory tr;
      auto rep = s->run(lim_opts(80.0), tr);
      REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
      // the error VUC − VUR is driven to 0 by the integral action
      const double vuc = col_at(tr, "UEL.vuc", 80.0);
      const double vur = col_at(tr, "UEL.vur", 80.0);
      CHECK(std::abs(vuc - vur) < 1e-3);
      CHECK(col_at(tr, "UEL.vuel", 0.0) == doctest::Approx(0.0));
    }
  }
  SUBCASE("UEL2C: Q held at the F(P) table")
  {
    for (const int pos : {1, 2}) {
      CAPTURE(pos);
      auto c = lim_case("sexs",
                        [&](DynamicSystem& d)
                        {
                          auto u = lim_uel2c(pos);
                          // a flat Qmin = −0.05 p.u.: VB^K2 · F = Qref
                          u.k1 = 0.0;
                          u.k2 = 0.0;
                          u.q1 = -0.05;
                          u.q2 = -0.05;
                          u.q3 = -0.05;
                          d.uel2c_array = {u};
                          // Q falls to −0.09 p.u. without the limiter
                          d.event_array = {vref_step(0.5, -0.08)};
                        });
      auto s = lim_build(c);
      Trajectory tr;
      auto rep = s->run(lim_opts(80.0), tr);
      REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
      CHECK(col_at(tr, "UEL2.qf", 80.0)
            == doctest::Approx(-0.05).epsilon(1e-3));
    }
  }
  SUBCASE("SCL1C: |It| held at ISCLIM after the fixed delay")
  {
    auto cs = lim_case(
        "sexs", [](DynamicSystem& d) { d.scl1c_array = {lim_scl(10.0)}; });
    auto s0 = lim_build(cs);
    const int k = s0->var_index("SCL.itf");
    REQUIRE(k >= 0);
    const double it0 = s0->initial_state()[static_cast<std::size_t>(k)];
    auto c = lim_case("sexs",
                      [&](DynamicSystem& d)
                      {
                        // the step settles |It| 1.5 % above it0
                        d.scl1c_array = {lim_scl(1.005 * it0)};
                        d.event_array = {vref_step(0.5, 0.05)};
                      });
    auto s = lim_build(c);
    Trajectory tr;
    auto rep = s->run(lim_opts(40.0), tr);
    REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
    // over-excited: the OEX branch acts after TDSCL = 1 s
    CHECK(col_at(tr, "SCL.itf", 40.0)
          == doctest::Approx(1.005 * it0).epsilon(1e-3));
    CHECK(col_at(tr, "SCL.vscl", 40.0) < 0.0);
    CHECK(first_time(tr, "SCL.vscl", [](double v) { return v < -1e-6; }) > 1.4);
  }
}

TEST_CASE(
    "Nordic A: the g12 OEL acts 20 s after its field current"
    " exceeds the limit"
    * doctest::test_suite("validation"))  // NOLINT
{
  // cases/stepss_nordic (converted from the STEPSS RAMSES data, V6):
  // fault at 4032 at 1.0 s, cleared by opening 4032-4044 at 1.1 s; no
  // LTCs, so the short-term equilibrium only.  g12 has the V6
  // fixed-time OEL (timer ±1 s/s, acts at 20 s); the expected actuation
  // is the replay of that timer on the simulated field current.
  auto c = gtopt::stab::test::load_case("stepss_nordic/nordic_a.net.json",
                                        "stepss_nordic/nordic_a.dyn.json");
  auto s = lim_build(c);
  SimulationOptions o;
  o.t_end = 25.0;
  o.output_dt = 0.1;
  Trajectory tr;
  auto rep = s->run(o, tr);
  REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
  constexpr double k_g12_lim = 1.8991;  // V6 Table 13 IFD limit
  const int ci = tr.column("OEL_g12.i");
  const int cr = tr.column("OEL_g12.iref");
  REQUIRE(ci >= 0);
  REQUIRE(cr >= 0);
  const double iref0 = tr.z.front()[static_cast<std::size_t>(cr)];
  double x = 0.0;
  double t_exp = -1.0;
  double t_act = -1.0;
  for (std::size_t k = 1; k < tr.t.size(); ++k) {
    const double i = tr.z[k - 1][static_cast<std::size_t>(ci)];
    x = std::max(0.0,
                 x + ((i > k_g12_lim ? 1.0 : -1.0) * (tr.t[k] - tr.t[k - 1])));
    if (t_exp < 0.0 && x >= 20.0) {
      t_exp = tr.t[k];
    }
    if (t_act < 0.0 && tr.z[k][static_cast<std::size_t>(cr)] < iref0 - 1e-3) {
      t_act = tr.t[k];
    }
  }
  std::println(
      "Nordic A: g12 OEL expected {:.2f} s, gtopt {:.2f} s", t_exp, t_act);
  REQUIRE(t_exp > 0.0);
  CHECK(std::abs(t_act - t_exp) < 0.25);
  // the field current is then held at the limit (from below: V6 keeps
  // it in [ilim − 0.1, ilim])
  const double i_end = col_at(tr, "OEL_g12.i", 25.0);
  CHECK(i_end <= k_g12_lim + 1e-3);
  CHECK(i_end > k_g12_lim - 0.1);
  // short-term voltages 19 s after the fault vs Dynawo's DynaWaltz Nordic
  // reference curves (same event, LTCs idle until 32 s there)
  constexpr std::array<std::pair<std::string_view, double>, 6> dynawo {{
      {"1041", 0.9889},
      {"4044", 1.0081},
      {"1044", 0.9776},
      {"4042", 1.0083},
      {"4041", 1.0167},
      {"4043", 1.0089},
  }};
  for (const auto& [bus, v] : dynawo) {
    CAPTURE(bus);
    const double vg = std::hypot(col_at(tr, std::format("{}.vr", bus), 20.0),
                                 col_at(tr, std::format("{}.vi", bus), 20.0));
    std::println(
        "| {} | Dynawo {:.4f} | gtopt {:.4f} | {:+.1e} |", bus, v, vg, vg - v);
    CHECK(std::abs(vg - v) < 6e-3);
  }
}
