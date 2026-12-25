// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * End to end: PowerFactory DGS → `pf2gtopt` → gtopt-dynamics.
 *
 * The cases under `cases/pf2gtopt_*` are written by gtopt's `pf2gtopt`
 * (network case `*.net.json` + side-car `*.dyn.json`, schema v2) from
 * public DGS exports (README of each case).  Checks: a flat run keeps
 * the equilibrium (10 s, drift < 1e-6) and, for the classical IEEE 39,
 * a bolted bus fault matches an independent Kron-reduced RK4 reference
 * built here from the same network case; the NTSyCS Art. 5-43 rotor
 * angle against the COI of that reference.
 */
#include <algorithm>
#include <cmath>
#include <complex>
#include <numbers>
#include <numeric>
#include <string>
#include <string_view>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt_stability/ntsycs_metrics.hpp>

#include "error_of.hpp"
#include "kron_reference.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::load_case;

namespace
{

/// Max |z(t) − z(0)| over every unknown and output sample.
double max_drift(const Trajectory& tr)
{
  double worst = 0.0;
  for (const auto& row : tr.z) {
    for (std::size_t j = 0; j < row.size(); ++j) {
      worst = std::max(worst, std::abs(row[j] - tr.z.front()[j]));
    }
  }
  return worst;
}

SimulationOptions flat_opts(double t_end)
{
  SimulationOptions o;
  o.solver = "bdf";
  o.t_end = t_end;
  o.output_dt = 0.05;
  return o;
}

}  // namespace

TEST_CASE("pf2gtopt WSCC 9 (GENROU, GENSAL, IEEET1S): flat 10 s")  // NOLINT
{
  auto c = load_case("pf2gtopt_wscc9/nine_bus_avr_pss.net.json",
                     "pf2gtopt_wscc9/nine_bus_avr_pss.dyn.json");
  CHECK(c.dyn.version.value_or(0) == 2);
  CHECK(c.dyn.gensal_array.size() == 1);
  CHECK(c.dyn.genrou_array.size() == 2);
  CHECK(c.dyn.ieeet1_array.size() == 1);
  auto sim = Simulation::build(c.net, c.dyn);
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  CHECK((*sim)->init_residual() < 1e-10);
  Trajectory tr;
  auto rep = (*sim)->run(flat_opts(10.0), tr);
  REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
  const double drift = max_drift(tr);
  MESSAGE("WSCC 9 flat drift " << drift);
  CHECK(drift < 1e-6);
}

TEST_CASE("pf2gtopt IEEE 39 classical: flat 10 s and bus fault")  // NOLINT
{
  auto c = load_case("pf2gtopt_ieee39/IEEE_39.net.json",
                     "pf2gtopt_ieee39/IEEE_39.dyn.json");
  REQUIRE(c.dyn.gencls_array.size() == 10);
  // one load model per demand (the DGS TypLod)
  CHECK(c.dyn.exp_load_array.size() == c.net.demand_array.size());
  // one provenance entry per machine and per load model, each naming a
  // record of its array; the machine data come from the literature
  // overlay, flagged as fallback
  CHECK(c.dyn.provenance_array.size()
        == c.dyn.gencls_array.size() + c.dyn.exp_load_array.size());
  const auto entries = [&](std::string_view array, Uid uid)
  {
    return std::ranges::count_if(c.dyn.provenance_array,
                                 [&](const Provenance& p)
                                 { return p.array == array && p.uid == uid; });
  };
  for (const auto& g : c.dyn.gencls_array) {
    CAPTURE(g.name);
    CHECK(entries("gencls_array", g.uid) == 1);
  }
  for (const auto& x : c.dyn.exp_load_array) {
    CAPTURE(x.name);
    CHECK(entries("exp_load_array", x.uid) == 1);
  }
  for (const auto& p : c.dyn.provenance_array) {
    if (p.array == "gencls_array") {
      CAPTURE(p.uid);
      CHECK(p.fallback_params.size() >= 2);
    }
  }
  {
    auto sim = Simulation::build(c.net, c.dyn);
    REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
    CHECK((*sim)->init_residual() < 1e-10);
    Trajectory tr;
    auto rep = (*sim)->run(flat_opts(10.0), tr);
    REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
    const double drift = max_drift(tr);
    MESSAGE("IEEE 39 flat drift " << drift);
    CHECK(drift < 1e-6);
  }
  // bolted fault on Bus 16 at 1.0 s, cleared at 1.1 s
  Uid b16 = gtopt::unknown_uid;
  for (const auto& b : c.net.bus_array) {
    if (b.name == "Bus 16") {
      b16 = b.uid;
    }
  }
  REQUIRE(b16 != gtopt::unknown_uid);
  auto dyn = c.dyn;
  dyn.event_array = {
      Event {.uid = 1,
             .name = "fault",
             .time = 1.0,
             .type = "bus_fault",
             .bus = static_cast<int>(b16)},
      Event {.uid = 2,
             .name = "clear",
             .time = 1.1,
             .type = "clear_fault",
             .bus = static_cast<int>(b16)},
  };
  auto sim = Simulation::build(c.net, dyn);
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  const auto ref =
      gtopt::stab::test::kron_rk4(c.net,
                                  dyn,
                                  (*sim)->load_flow(),
                                  {.fault_bus = b16, .t_on = 1.0, .t_off = 1.1},
                                  3.0);
  auto o = flat_opts(3.0);
  o.output_dt = 0.01;
  o.dae.rtol = 1e-6;
  o.dae.atol = 1e-8;
  Trajectory tr;
  auto rep = (*sim)->run(o, tr);
  REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
  std::vector<int> col;
  for (const auto& g : dyn.gencls_array) {
    for (const auto& gen : c.net.generator_array) {
      if (gen.uid == g.generator) {
        col.push_back(tr.column(gen.name + ".delta"));
      }
    }
  }
  REQUIRE(col.size() == 10);
  double worst = 0.0;
  double swing = 0.0;
  for (std::size_t k = 0; k < ref.t.size(); ++k) {
    const double t = ref.t[k];
    for (std::size_t g = 1; g < col.size(); ++g) {
      const double d = tr.at(col[g], t) - tr.at(col[0], t);
      worst = std::max(worst, std::abs(d - ref.d_rel[k][g]));
      swing = std::max(swing, std::abs(ref.d_rel[k][g] - ref.d_rel[0][g]));
    }
  }
  MESSAGE("IEEE 39 fault: max |Δδ − Δδ_ref| " << worst << " rad (swing "
                                              << swing << " rad)");
  CHECK(swing > 0.1);  // the fault does move the machines
  CHECK(worst < 2e-3);
}

TEST_CASE(
    "NTSyCS IEEE 39: rotor angle vs the COI of the Kron reference")  // NOLINT
{
  auto c = load_case("pf2gtopt_ieee39/IEEE_39.net.json",
                     "pf2gtopt_ieee39/IEEE_39.dyn.json");
  Uid b16 = gtopt::unknown_uid;
  for (const auto& b : c.net.bus_array) {
    if (b.name == "Bus 16") {
      b16 = b.uid;
    }
  }
  REQUIRE(b16 != gtopt::unknown_uid);
  const auto with_fault = [&](double t_off)
  {
    auto dyn = c.dyn;
    dyn.event_array = {
        Event {.uid = 1,
               .name = "fault",
               .time = 1.0,
               .type = "bus_fault",
               .bus = static_cast<int>(b16)},
        Event {.uid = 2,
               .name = "clear",
               .time = t_off,
               .type = "clear_fault",
               .bus = static_cast<int>(b16)},
    };
    return dyn;
  };
  // H·S per machine (gencls order) for the reference COI
  std::vector<double> hs;
  for (const auto& g : c.dyn.gencls_array) {
    hs.push_back(g.h * g.mbase.value_or(c.net.options.sbase()));
  }
  const double w = std::accumulate(hs.begin(), hs.end(), 0.0);
  for (const double t_off : {1.1, 1.25}) {
    CAPTURE(t_off);
    const auto dyn = with_fault(t_off);
    auto sim = Simulation::build(c.net, dyn);
    REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
    const auto ref =
        gtopt::stab::test::kron_rk4(c.net,
                                    dyn,
                                    (*sim)->load_flow(),
                                    {.fault_bus = b16, .t_on = 1.0, .t_off = t_off},
                                    3.0);
    // reference: max_t |δ_i − δ_COI| per machine (the relative angles
    // δ_g − δ_0 give the same differences)
    std::vector<double> ref_max(hs.size(), 0.0);
    for (std::size_t k = 0; k < ref.t.size(); ++k) {
      if (ref.t[k] < 1.0) {
        continue;
      }
      double coi = 0.0;
      for (std::size_t g = 0; g < hs.size(); ++g) {
        coi += hs[g] * ref.d_rel[k][g];
      }
      coi /= w;
      for (std::size_t g = 0; g < hs.size(); ++g) {
        ref_max[g] = std::max(
            ref_max[g],
            std::abs(ref.d_rel[k][g] - coi) * 180.0 / std::numbers::pi);
      }
    }
    auto o = flat_opts(3.0);
    o.output_dt = 0.01;
    o.dae.rtol = 1e-6;
    o.dae.atol = 1e-8;
    Trajectory tr;
    auto rep = (*sim)->run(o, tr);
    REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
    NtsycsOptions nopt;
    nopt.enabled = true;
    nopt.angle_reference = AngleReference::coi;
    const auto r = evaluate_ntsycs(**sim, c.net, dyn, tr, nopt);
    REQUIRE_MESSAGE(r.has_value(), gtopt::stab::test::error_of(r));
    double worst_err = 0.0;
    double worst = 0.0;
    for (std::size_t g = 0; g < hs.size(); ++g) {
      // the machine carries its generator's name
      std::string name;
      for (const auto& gen : c.net.generator_array) {
        if (gen.uid == c.dyn.gencls_array[g].generator) {
          name = gen.name;
        }
      }
      const auto it = std::ranges::find_if(
          r->rows,
          [&](const NtsycsRow& x)
          { return x.criterion == "rotor_angle" && x.element == name; });
      REQUIRE(it != r->rows.end());
      worst_err = std::max(worst_err, std::abs(it->value - ref_max[g]));
      worst = std::max(worst, it->value);
    }
    MESSAGE("IEEE 39 fault "
            << (t_off - 1.0) * 1e3 << " ms: max |delta - delta_COI| " << worst
            << " deg, max error vs Kron RK4 " << worst_err << " deg");
    // the trajectory test's 2e-3 rad (0.11 deg) plus the 10 ms sampling
    CHECK(worst_err < 0.5);
    // the representative-machine verdict (the norm's rule) on the same run
    NtsycsOptions m = nopt;
    m.angle_reference = AngleReference::machine;
    const auto rm = evaluate_ntsycs(**sim, c.net, dyn, tr, m);
    REQUIRE(rm.has_value());
    CHECK(std::ranges::count(
              rm->rows, std::string {"rotor_angle"}, &NtsycsRow::criterion)
          == static_cast<long>(hs.size()) - 1);
  }
}
