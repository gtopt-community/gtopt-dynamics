// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * Guard of the root hold policy (RootPolicy, docs/solvers-dae.md): every
 * root of every device declares hold or no_hold with a reason, and a
 * not-held root never reports a hold sign.
 *
 * A factory per registered model kind (`model_registry`) gives a minimal
 * valid case that instantiates it: a bundled case pair, the every-model
 * fixture of the Jacobian tests, or an in-test record (REGFM_B1, dVOC,
 * UEL1, UEL2C, SCL1C, TGOV5: no bundled case has them).  A kind without
 * a factory fails the test, so a new model cannot skip the guard.  Each
 * case is built under strict_root_policy and every root checked.  A
 * second test sweeps every bundled case the same way.
 */
#include <algorithm>
#include <filesystem>
#include <format>
#include <functional>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt_stability/case_files.hpp>
#include <gtopt_stability/dae_problem.hpp>
#include <gtopt_stability/models/model_registry.hpp>
#include <gtopt_stability/simulation.hpp>

#include "error_of.hpp"
#include "jacobian_fd.hpp"
#include "openipsl_smib.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::LoadedCase;
namespace fs = std::filesystem;

namespace
{

/// Every root of every device of `pb` declared, not held => sign 0.
void check_problem(const DaeProblem& pb, const std::string& what)
{
  CAPTURE(what);
  for (const auto& d : pb.devices()) {
    for (int k = 0; k < d->num_roots(); ++k) {
      const auto p = d->root_policy(k);
      INFO(std::format("{} '{}' root {}", d->model(), d->name(), k));
      CHECK(p.declared());
      if (p.kind == RootHold::no_hold) {
        CHECK(d->root_hold_sign(k) == 0);
      }
    }
  }
  CHECK(pb.undeclared_root_policies().empty());
}

/// Build under strict_root_policy and check every root.
void check_built(const NetworkCase& net,
                 const DynamicSystem& dyn,
                 const std::string& what)
{
  CAPTURE(what);
  BuildOptions o;
  o.strict_root_policy = true;
  auto sim = Simulation::build(net, dyn, o);
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  check_problem((*sim)->problem(), what);
}

// ---- in-test records of the kinds no bundled case has -----------------

/// test_gfm.cpp's three-bus net: infinite bus B1, the GFM at PV2.
const char* const k_gfm_net = R"({
  "options": {"s_base": 100, "f_base": 60},
  "bus_array": [
    {"uid": 1, "name": "B1", "type": "slack"},
    {"uid": 2, "name": "B2", "type": "pv"},
    {"uid": 3, "name": "B3", "type": "pq"}],
  "line_array": [
    {"uid": 1, "name": "L12", "bus_a": 1, "bus_b": 2, "r": 0.0, "x": 0.1},
    {"uid": 2, "name": "L23", "bus_a": 2, "bus_b": 3, "r": 0.01, "x": 0.05}],
  "generator_array": [
    {"uid": 1, "name": "G1", "bus": 1, "pgen": 0, "v_set": 1.0},
    {"uid": 2, "name": "PV2", "bus": 2, "pgen": 80, "v_set": 1.01}],
  "demand_array": [
    {"uid": 1, "name": "D3", "bus": 3, "p": 50, "q": 10}]
})";

/// REGFM_B1 with the defaults of NREL/TP-5D00-90260 Table 1 (test_gfm).
const char* const k_regfmb1 = R"({"uid": 1, "name": "vsm", "generator": 2,
     "mbase": 200, "re": 0.0, "xl": 0.1, "mq": 0.05, "kpv": 0.0,
     "kiv": 5.0, "mp": 0.02, "dwmax": 0.05, "dwmin": -0.05,
     "kppll": 0.265, "kipll": 2.65, "dwpllmax": 0.2, "dwpllmin": -0.2,
     "tp": 0.0, "h": 0.5, "d1": 0.0, "d2": 100.0, "wd": 50.0,
     "imaxss": 1.0, "kf": 0.9, "ki": 2.0, "imaxf": 1.5, "tpf": 0.02,
     "tqf": 0.02, "tvf": 0.02, "tif": 0.02, "ke": 1.0, "vpllfrz": 0.05})";

const char* const k_dvoc = R"({"uid": 1, "name": "voc", "generator": 2,
     "mbase": 200, "re": 0.0, "xl": 0.15, "eta": 10.0, "alpha": 1.0,
     "imax": 1.2})";

LoadedCase gfm_case(std::string_view array, std::string_view rec)
{
  auto net = parse_network_case(k_gfm_net);
  auto dyn = parse_dynamic_system(std::format(
      R"({{"gencls_array": [{{"uid": 1, "name": "inf", "generator": 1,
     "h": 0.0, "xdp": 0.0001}}], "{}": [{}]}})",
      array,
      rec));
  REQUIRE_MESSAGE(net.has_value(), gtopt::stab::test::error_of(net));
  REQUIRE_MESSAGE(dyn.has_value(), gtopt::stab::test::error_of(dyn));
  return {.net = std::move(*net), .dyn = std::move(*dyn)};
}

/// The OpenIPSL SEXS SMIB (test_excitation_limiters.cpp) plus `tweak`.
LoadedCase smib_with(const std::function<void(DynamicSystem&)>& tweak)
{
  auto c = gtopt::stab::test::oipsl_case("sexs");
  c.dyn.event_array.clear();
  tweak(c.dyn);
  return c;
}

/// test_excitation_limiters.cpp's records (summing point).
Uel1 uel1_rec()
{
  return {
      .uid = 1,
      .name = "UEL",
      .generator = 1,
      .position = 1,
      .kuc = 1.0,
      .kur = 1.6,
      .kul = 0.1,
      .kui = 0.1,
      .vuimax = 1.0,
      .vuimin = 0.0,
  };
}

Uel2c uel2c_rec()
{
  return {
      .uid = 1,
      .name = "UEL2",
      .generator = 1,
      .position = 1,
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
      .vuimax = 1.0,
      .vuimin = 0.0,
      .vuelmax1 = 1.0,
      .vuelmin1 = 0.0,
      .vuelmax2 = 1.0,
      .vuelmin2 = 0.0,
  };
}

Scl1c scl1c_rec()
{
  return {
      .uid = 1,
      .name = "SCL",
      .generator = 1,
      .isclim = 10.0,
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

/// test_tgov5.cpp: TER Andina U1 on the PSS/E HYGOV case's G102.
LoadedCase tgov5_case()
{
  auto c = gtopt::stab::test::load_case("psse_hygov/psse_hygov.json",
                                        "psse_hygov/psse_hygov.dyn.json");
  c.dyn.event_array.clear();
  c.dyn.hygov_array.clear();
  c.dyn.tgov5_array.push_back(Tgov5 {
      .uid = 1,
      .name = "TGOV5 102",
      .generator = 2,
      .k = 1.0 / 0.14,
      .t1 = 0.0,
      .t2 = 0.0,
      .t3 = 0.1,
      .uo = 1.0,
      .uc = -5.0,
      .vmax = 1.0,
      .vmin = -0.039,
      .t4 = 0.2,
      .k1 = 0.5,
      .t5 = 0.6,
      .k3 = 0.3,
      .t6 = 0.8,
      .k5 = 0.2,
      .t7 = 1.0,
      .k7 = 0.0,
      .k9 = 0.075,
      .k10 = 0.05,
      .k11 = 0.7431,
      .k12 = 0.0,
      .k13 = 0.0,
      .k14 = 0.0155,
      .rmax = 0.02,
      .rmin = -0.02,
      .lmax = 1.0,
      .lmin = 0.0,
      .c1 = 0.7,
      .c2 = 1.0,
      .c3 = 1.0,
      .b = 0.0,
      .cb = 192.3076,
      .ki = 0.0227,
      .ti = 1800.0,
      .tr = 110.0,
      .tr1 = 5.0,
      .cmax = 1.2,
      .cmin = 0.0,
      .td = 5.0,
      .tf = 140.0,
      .tw = 27.0,
      .tmw = 10.0,
      .kl = 0.0,
      .kmw = 1.0,
      .dpe = 0.03,
  });
  for (auto& gen : c.net.generator_array) {
    if (gen.name == "G102") {
      gen.pgen = 80.0;
    }
  }
  return c;
}

/// The nine-bus classical case with demand 5 as a CIM5 motor.
LoadedCase cim5_case()
{
  auto c = gtopt::stab::test::load_case("ieee9_classical/ieee9.json",
                                        "ieee9_classical/ieee9.dyn.json");
  c.dyn.event_array.clear();
  c.dyn.cim5_array.push_back(Cim5 {
      .uid = 1,
      .name = "m5",
      .demand = 5,
      .ra = 0.01,
      .xa = 0.1,
      .xm = 3.0,
      .r1 = 0.03,
      .x1 = 0.12,
      .r2 = 0.08,
      .x2 = 0.05,
      .h = 0.5,
  });
  return c;
}

/// The every-model fixture of the Jacobian tests (jacobian_fd.hpp).
LoadedCase k_all_case()
{
  auto net = parse_network_case(gtopt::stab::test::k_all_net);
  auto dyn = parse_dynamic_system(gtopt::stab::test::k_all_dyn);
  REQUIRE((net && dyn));
  return {.net = std::move(*net), .dyn = std::move(*dyn)};
}

using Factory = std::function<LoadedCase()>;

Factory pair_of(std::string net, std::string dyn)
{
  return [net = std::move(net), dyn = std::move(dyn)]
  { return gtopt::stab::test::load_case(net, dyn); };
}

Factory smib_factory(void (*add)(DynamicSystem&))
{
  return [add] { return smib_with(add); };
}

/// One factory per registered kind: a minimal valid case with a record
/// of it.  Keep in step with `model_registry()`: the test fails on a
/// simulated kind without one.
std::vector<std::pair<std::string_view, Factory>> kind_factories()
{
  const auto wave1 = [](const char* dyn)
  { return pair_of("psse_psd_wave1/psse_psd_wave1.json", dyn); };
  const auto oipsl = [](const char* dyn)
  { return pair_of("openipsl_psse/openipsl_psse.json", dyn); };
  const auto k2a = pair_of("kundur_k2a/k2a.json", "kundur_k2a/k2a.dyn.json");
  const auto wscc9 = pair_of("pf2gtopt_wscc9/nine_bus_avr_pss.net.json",
                             "pf2gtopt_wscc9/nine_bus_avr_pss.dyn.json");
  const auto weccpv_b =
      pair_of("dynawo_weccpv_vsource/dynawo_weccpv_vsource.json",
              "dynawo_weccpv_vsource/vs2_regcb.dyn.json");
  const auto ibr_fig2 =
      pair_of("at_ibr_fig2/at_ibr_fig2.json", "at_ibr_fig2/inside.dyn.json");
  return {
      {"gencls",
       pair_of("ieee9_classical/ieee9.json", "ieee9_classical/ieee9.dyn.json")},
      {"genrou",
       pair_of("psd_three_bus/three_bus.json",
               "psd_three_bus/genrou.dyn.json")},
      {"gensal", wscc9},
      {"genroe", wave1("psse_psd_wave1/genroe_high_sat.dyn.json")},
      {"gensae", wave1("psse_psd_wave1/gensae.dyn.json")},
      {"sixth", k2a},
      {"regca",
       pair_of("openipsl_reeca1/openipsl_reeca1.json",
               "openipsl_reeca1/CurrentLimitQ.dyn.json")},
      {"regcb", ibr_fig2},
      {"regcc",
       pair_of("dynawo_weccpv_vsource/dynawo_weccpv_vsource.json",
               "dynawo_weccpv_vsource/vs4_regcc.dyn.json")},
      {"regfma1",
       pair_of("pnnl_regfma1/pnnl_regfma1.json",
               "pnnl_regfma1/VoltStepDown.dyn.json")},
      {"regfmb1", [] { return gfm_case("regfmb1_array", k_regfmb1); }},
      {"dvoc", [] { return gfm_case("dvoc_array", k_dvoc); }},
      {"csvgn1",
       pair_of("psse_csvgn1/psse_csvgn1.json",
               "psse_csvgn1/psse_csvgn1.dyn.json")},
      {"vsc_hvdc",
       pair_of("dynawo_hvdc_vsc/dynawo_hvdc_vsc.json",
               "dynawo_hvdc_vsc/dynawo_hvdc_vsc.dyn.json")},
      {"lcc_hvdc",
       pair_of("sen_kimal_hvdc/sen_kimal_hvdc.json",
               "sen_kimal_hvdc/sen_kimal_hvdc_lcc.dyn.json")},
      {"oel2c",
       pair_of("stepss_nordic/nordic_a.net.json",
               "stepss_nordic/nordic_a.dyn.json")},
      {"uel1",
       smib_factory([](DynamicSystem& d) { d.uel1_array = {uel1_rec()}; })},
      {"uel2c",
       smib_factory([](DynamicSystem& d) { d.uel2c_array = {uel2c_rec()}; })},
      {"scl1c",
       smib_factory([](DynamicSystem& d) { d.scl1c_array = {scl1c_rec()}; })},
      {"sexs", k2a},
      {"ieeet1", wscc9},
      {"tgov1", k2a},
      {"stab1", k2a},
      {"esst1a", wave1("psse_psd_wave1/andes_esst1a.dyn.json")},
      {"esst4b",
       pair_of("openipsl_esst4b/openipsl_esst4b.json",
               "openipsl_esst4b/openipsl_esst4b.dyn.json")},
      {"esac7b",
       pair_of("openipsl_esac7b/openipsl_esac7b.json",
               "openipsl_esac7b/openipsl_esac7b.dyn.json")},
      {"esac8b", wave1("psse_psd_wave1/andes_esac8b.dyn.json")},
      {"esdc1a", wave1("psse_psd_wave1/andes_esdc1a.dyn.json")},
      {"ieeex1", wave1("psse_psd_wave1/andes_ieeex1.dyn.json")},
      {"esdc4b", oipsl("openipsl_psse/dc4b.dyn.json")},
      {"esac1a", wave1("psse_psd_wave1/esac1a.dyn.json")},
      {"exac1", wave1("psse_psd_wave1/andes_exac1.dyn.json")},
      {"exac2", wave1("psse_psd_wave1/andes_exac2.dyn.json")},
      {"scrx", oipsl("openipsl_psse/scrx.dyn.json")},
      {"hygov",
       pair_of("psse_hygov/psse_hygov.json", "psse_hygov/psse_hygov.dyn.json")},
      {"ieeeg1", oipsl("openipsl_psse/ieeeg1.dyn.json")},
      {"tgov5", tgov5_case},
      {"ggov1",
       pair_of("openipsl_ggov1/openipsl_ggov1.json",
               "openipsl_ggov1/openipsl_ggov1.dyn.json")},
      {"pidgov",
       pair_of("psd_pidgov/psd_pidgov.json", "psd_pidgov/psd_pidgov.dyn.json")},
      // IEEEG3: the servo lag [UC, UO] and the gate integrator [PMIN,
      // PMAX], both non-windup (NonWindup::policy, held)
      {"ieeeg3",
       pair_of("kundur_k2a/k2a.json", "kundur_k2a/k2a_hydro_ieeeg3.dyn.json")},
      {"gast", wave1("psse_psd_wave1/andes_gast.dyn.json")},
      {"ieeest",
       pair_of("psse_ieeest/psse_ieeest.json",
               "psse_ieeest/psse_ieeest_nofilt.dyn.json")},
      {"pss1a", oipsl("openipsl_psse/pss1a.dyn.json")},
      {"pss2a",
       pair_of("psse_pss2a/psse_pss2a.json", "psse_pss2a/psse_pss2a.dyn.json")},
      {"reeca",
       pair_of("openipsl_reeca1/openipsl_reeca1.json",
               "openipsl_reeca1/CurrentLimitQ.dyn.json")},
      {"reecb", weccpv_b},
      {"reecc",
       pair_of("openipsl_reecc1/openipsl_reecc1.json",
               "openipsl_reecc1/BESSPlantSOCmin.dyn.json")},
      {"reecd", ibr_fig2},
      {"repca", weccpv_b},
      {"zip_load", k_all_case},
      {"exp_load",
       pair_of("pf2gtopt_ieee39/IEEE_39.net.json",
               "ieee39_ufls/ieee39_ufls.dyn.json")},
      {"exp_recovery_load",
       pair_of("openipsl_ultc/openipsl_ultc.json",
               "openipsl_ultc/ultc.dyn.json")},
      {"cim5", cim5_case},
      {"cmpldw",
       pair_of("cmpldw_twobus/cmpldw_twobus.json",
               "cmpldw_twobus/fault.dyn.json")},
  };
}

/// The network of a side-car: X.dyn.json -> X.json / X.net.json, else
/// the only network file of its directory.
std::optional<fs::path> network_of(const fs::path& dyn)
{
  const auto dir = dyn.parent_path();
  auto stem = dyn.filename().string();
  stem.resize(stem.size() - std::string_view {".dyn.json"}.size());
  for (const auto* ext : {".json", ".net.json"}) {
    if (auto p = dir / (stem + ext); fs::exists(p)) {
      return p;
    }
  }
  std::vector<fs::path> nets;
  for (const auto& e : fs::directory_iterator(dir)) {
    const auto n = e.path().filename().string();
    if (n.ends_with(".json") && !n.ends_with(".dyn.json")
        && load_network_case(e.path()).has_value())
    {
      nets.push_back(e.path());
    }
  }
  if (nets.size() == 1) {
    return nets.front();
  }
  return std::nullopt;
}

}  // namespace

TEST_CASE("Root hold policy: every registered kind")  // NOLINT
{
  const auto factories = kind_factories();
  std::set<std::string_view, std::less<>> names;
  for (const auto& [kind, make] : factories) {
    CHECK_MESSAGE(names.insert(kind).second,
                  std::format("factory '{}' listed twice", kind));
    CHECK_MESSAGE(find_model_kind(kind) != nullptr,
                  std::format("factory '{}' is not a registered kind", kind));
  }
  // every simulated registered kind has a factory: a new kind without
  // one fails here
  for (const auto& k : model_registry()) {
    if (k.contract_records != nullptr) {
      continue;  // contract only: no DAE, no roots
    }
    CHECK_MESSAGE(names.contains(k.name),
                  std::format("registered kind '{}' has no factory in "
                              "test_root_policy.cpp (kind_factories)",
                              k.name));
  }
  for (const auto& [kind, make] : factories) {
    const auto c = make();
    check_built(c.net, c.dyn, std::string {kind});
  }
}

TEST_CASE("Root hold policy: every bundled case")  // NOLINT
{
  // the every-model fixture and every cases/ side-car with its network:
  // a build that fails on an undeclared policy is a failure; other
  // build failures (a side-car needing options or overlays) skip
  int built = 0;
  {
    const auto c = k_all_case();
    check_built(c.net, c.dyn, "k_all");
    ++built;
  }
  std::vector<fs::path> dyns;
  for (const auto& e :
       fs::recursive_directory_iterator(fs::path {GTOPT_DYN_CASES_DIR}))
  {
    if (e.is_regular_file() && e.path().string().ends_with(".dyn.json")
        && e.file_size() < (8U << 20U))
    {
      dyns.push_back(e.path());
    }
  }
  std::ranges::sort(dyns);
  for (const auto& dp : dyns) {
    const auto np = network_of(dp);
    if (!np) {
      continue;
    }
    auto net = load_network_case(*np);
    auto dyn = load_dynamic_system(dp);
    if (!net || !dyn) {
      continue;
    }
    BuildOptions o;
    o.strict_root_policy = true;
    auto sim = Simulation::build(*net, *dyn, o);
    CAPTURE(dp.string());
    if (!sim) {
      CHECK_FALSE(sim.error().starts_with("undeclared root hold policy"));
      continue;
    }
    check_problem((*sim)->problem(), dp.string());
    ++built;
  }
  CHECK(built > 20);
}

TEST_CASE("Root hold policy: a policy without a reason")  // NOLINT
{
  CHECK_FALSE(RootPolicy {}.declared());
  CHECK_FALSE((RootPolicy {.kind = RootHold::hold}).declared());
  CHECK(RootPolicy::held("x").declared());
  CHECK(RootPolicy::not_held("x").declared());
  CHECK(RootPolicy::not_held("x").kind == RootHold::no_hold);
  CHECK(to_string(RootHold::undeclared) == "undeclared");
}
