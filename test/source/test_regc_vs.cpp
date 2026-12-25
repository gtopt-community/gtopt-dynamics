// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * WECC second-generation converters and controls (EPRI 3002027129,
 * 2023): REGC_B / REGC_C (voltage source behind re + j·xe; REGC_C with
 * the inner current loops and the PLL), REEC_C (battery state of
 * charge), REEC_D (compensated voltage, 10-point VDL, Ke, current
 * blocking):
 *  - steady state at the load flow, zero residual, a flat run, the
 *    exact Jacobian (finite differences) at rest and perturbed;
 *  - a fault: the current stays inside the rating imax;
 *  - REEC_A drives a REGC_B (the SignalSource converter binding);
 *  - REEC_D with its new blocks neutral reproduces REEC_A;
 *  - REEC_D blocking: the converter current is 0 while Vt_filt <=
 *    vblkl and for tblkdelay after, then recovers;
 *  - REEC_C: the discharge stops at SOCmin, the charge at SOCmax.
 */
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <expected>
#include <format>
#include <functional>
#include <memory>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt_stability/models/model_registry.hpp>
#include <gtopt_stability/models/regc_vs_dae.hpp>
#include <gtopt_stability/simulation.hpp>

#include "error_of.hpp"
#include "jacobian_fd.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::check_case;
using gtopt::stab::test::error_of;

namespace
{

/// Infinite bus B1, the converter at B2 (80 MW, or `pgen`), a load at B3.
std::string net_json(double pgen)
{
  return std::format(R"({{
  "options": {{"s_base": 100, "f_base": 50}},
  "bus_array": [
    {{"uid": 1, "name": "B1", "type": "slack"}},
    {{"uid": 2, "name": "B2", "type": "pv"}},
    {{"uid": 3, "name": "B3", "type": "pq"}}],
  "line_array": [
    {{"uid": 1, "name": "L12", "bus_a": 1, "bus_b": 2, "r": 0.0, "x": 0.1}},
    {{"uid": 2, "name": "L23", "bus_a": 2, "bus_b": 3, "r": 0.01,
      "x": 0.05}}],
  "generator_array": [
    {{"uid": 1, "name": "G1", "bus": 1, "pgen": 0, "v_set": 1.0}},
    {{"uid": 2, "name": "PV2", "bus": 2, "pgen": {}, "v_set": 1.01}}],
  "demand_array": [
    {{"uid": 1, "name": "D3", "bus": 3, "p": 50, "q": 10}}]
}})",
                     pgen);
}

constexpr std::string_view k_inf = R"("gencls_array": [{"uid": 1,
  "name": "inf", "generator": 1, "h": 0.0, "xdp": 0.0001}])";

constexpr std::string_view k_regcb = R"("regcb_array": [{"uid": 1,
  "name": "cv", "generator": 2, "mbase": 100, "rrpwr": 10, "tg": 0.02,
  "tfltr": 0.02, "iqrmax": 999, "iqrmin": -999, "xe": 0.15, "re": 0.005,
  "te": 0.0083, "imax": 1.2)";

constexpr std::string_view k_regcc = R"("regcc_array": [{"uid": 1,
  "name": "cv", "generator": 2, "mbase": 100, "rrpwr": 10, "tfltr": 0.02,
  "iqrmax": 999, "iqrmin": -999, "xe": 0.15, "re": 0.005, "te": 0.0083,
  "imax": 1.2, "kip": 3, "kii": 20, "kppll": 30, "kipll": 300,
  "wmax": 31.4, "wmin": -31.4, "vdip": 0.2}])";

/// The REEC_A / REEC_B / REEC_C / REEC_D common fields (voltage control,
/// qflag 1), `extra` appended.
std::string reec_common(std::string_view extra)
{
  return std::format(
      R"("uid": 10, "name": "ctl", "generator": 2, "pfflag": 0,
  "vflag": 0, "qflag": 1, "pqflag": 0, "vdip": -99, "vup": 99,
  "trv": 0.02, "dbd1": 0, "dbd2": 0, "kqv": 0, "iqh1": 1.05,
  "iql1": -1.05, "vref0": 0, "tp": 0.05, "qmax": 0.6, "qmin": -0.6,
  "vmax": 1.2, "vmin": 0.8, "kqp": 0, "kqi": 0.1, "kvp": 1, "kvi": 20,
  "vref1": 0, "tiq": 0.02, "dpmax": 99, "dpmin": -99, "pmax": 1.2,
  "tpord": 0.04{})",
      extra);
}

std::string reeca_json()
{
  return std::format(
      R"("reeca_array": [{{{}, "pmin": 0, "imax": 1.2, "vq1": 0,
  "iq1": 99, "vq2": 0.5, "iq2": 99, "vq3": 1, "iq3": 99, "vq4": 2,
  "iq4": 99, "vp1": 0, "ip1": 99, "vp2": 0.5, "ip2": 99, "vp3": 1,
  "ip3": 99, "vp4": 2, "ip4": 99}}])",
      reec_common(""));
}

std::string reecd_json(std::string_view extra)
{
  return std::format(
      R"("reecd_array": [{{{}, "pmin": 0, "imax": 1.2, "rc": 0,
  "xc": 0, "kc": 0, "tr1": 0.02, "ke": 0, "vblkl": -1, "vblkh": 99,
  "tblkdelay": 0{}}}])",
      reec_common(""),
      extra);
}

std::string reecc_json(double t, double socini)
{
  return std::format(
      R"("reecc_array": [{{{}, "pmin": -1.2, "imax": 1.2, "vq1": 0,
  "iq1": 99, "vq2": 0.5, "iq2": 99, "vq3": 1, "iq3": 99, "vq4": 2,
  "iq4": 99, "vp1": 0, "ip1": 99, "vp2": 0.5, "ip2": 99, "vp3": 1,
  "ip3": 99, "vp4": 2, "ip4": 99, "t": {}, "socini": {},
  "socmax": 0.8, "socmin": 0.2}}])",
      reec_common(""),
      t,
      socini);
}

/// A three-phase fault at B3 (x [p.u.]) from 0.1 to 0.25 s.
constexpr std::string_view k_fault = R"("event_array": [
  {"uid": 1, "name": "f", "time": 0.1, "type": "bus_fault", "bus": 3,
   "x": 0.02},
  {"uid": 2, "name": "c", "time": 0.25, "type": "clear_fault", "bus": 3}])";

std::expected<std::unique_ptr<Simulation>, std::string> build(
    double pgen, const std::vector<std::string>& parts)
{
  std::string dyn(1, '{');
  for (std::size_t k = 0; k < parts.size(); ++k) {
    if (k > 0) {
      dyn += ',';
    }
    dyn += parts[k];
  }
  dyn += '}';
  auto net = parse_network_case(net_json(pgen));
  auto d = parse_dynamic_system(dyn);
  REQUIRE_MESSAGE(net.has_value(), error_of(net));
  REQUIRE_MESSAGE(d.has_value(), error_of(d));
  return Simulation::build(*net, *d);
}

std::expected<Trajectory, std::string> run(
    Simulation& sim,
    double t_end,
    const std::function<void(SimulationOptions&)>& tweak = {})
{
  SimulationOptions o;
  o.t_end = t_end;
  o.output_dt = 0.005;
  if (tweak) {
    tweak(o);
  }
  Trajectory tr;
  if (auto r = sim.run(o, tr); !r) {
    return std::unexpected(r.error());
  }
  return tr;
}

double value(const Simulation& s, std::string_view name)
{
  const int i = s.var_index(name);
  REQUIRE_MESSAGE(i >= 0, name);
  return s.initial_state()[static_cast<std::size_t>(i)];
}

/// max over the samples in [t0, t1] of f(k).
template<class F>
double max_in(const Trajectory& tr, double t0, double t1, F f)
{
  double m = -1e300;
  for (std::size_t k = 0; k < tr.t.size(); ++k) {
    if (tr.t[k] >= t0 && tr.t[k] <= t1) {
      m = std::max(m, f(k));
    }
  }
  return m;
}

void check_flat(Simulation& sim, std::string_view var)
{
  const double v0 = value(sim, var);
  auto tr = run(sim, 0.5);
  REQUIRE_MESSAGE(tr.has_value(), error_of(tr));
  for (const double v : tr->series(var)) {
    CHECK(v == doctest::Approx(v0).epsilon(1e-8));
  }
}

}  // namespace

TEST_CASE("REGC_B / REGC_C steady state and Jacobian")  // NOLINT
{
  for (const auto& conv :
       std::vector<std::string> {
           std::string {k_regcb} + "}]",
           std::string {k_regcb} + R"(, "frame": "pll", "kppll": 30,
             "kipll": 300})"
               + "]",
           std::string {k_regcb} + R"(, "rateflg": 0, "dqflag": 1}])",
           std::string {k_regcc},
       })
  {
    CAPTURE(conv);
    auto s = build(80.0, {std::string {k_inf}, conv});
    REQUIRE_MESSAGE(s.has_value(), error_of(s));
    auto& sim = **s;
    CHECK(sim.init_residual() < 1e-10);
    // the injection is the load-flow one: 80 MW on 100 MVA
    CHECK(value(sim, "PV2.p") == doctest::Approx(0.8).epsilon(1e-9));
    // at rest the measured current is the commanded Ip − j·Iq
    const double vm = std::hypot(value(sim, "PV2.ir"), value(sim, "PV2.ii"));
    CHECK(std::hypot(value(sim, "PV2.ip"), value(sim, "PV2.iq"))
          == doctest::Approx(vm).epsilon(1e-9));
    check_case(sim);
    check_flat(sim, "PV2.ed");
  }
}

TEST_CASE("REGC_B / REGC_C keep the current inside imax in a fault")  // NOLINT
{
  for (const auto& conv :
       std::vector<std::string> {
           std::string {k_regcb} + "}]",
           std::string {k_regcc},
       })
  {
    CAPTURE(conv);
    auto s = build(
        80.0,
        {std::string {k_inf}, conv, reecd_json(""), std::string {k_fault}});
    REQUIRE_MESSAGE(s.has_value(), error_of(s));
    // 2 s: REGC_C's inner current PI restarts from xip ~ 0 after the
    // dip (Q priority: Ipcmd = 0 at Iqcmd = imax) and closes with the
    // time constant (1 + kip)/kii = 0.2 s, so P is still 1 % low at 1 s
    // (0.7923; 0.7986 at 1.5 s, 0.7996 at 2 s); REGC_B's lag tg = 0.02 s
    // is back by 1 s
    auto tr = run(**s, 2.0);
    REQUIRE_MESSAGE(tr.has_value(), error_of(tr));
    const auto ip = tr->series("PV2.ip");
    const auto iq = tr->series("PV2.iq");
    const double imax_seen = max_in(
        *tr, 0.0, 1.0, [&](std::size_t k) { return std::hypot(ip[k], iq[k]); });
    // the rating [p.u. on mbase], up to the limiter tracking
    CHECK(imax_seen <= 1.2 + 1e-4);
    // the reactive current rises during the dip
    CHECK(max_in(*tr, 0.1, 0.25, [&](std::size_t k) { return iq[k]; })
          > iq.front() + 0.1);
    // back to the initial active power [p.u.] after the fault
    CHECK(tr->series("PV2.p").back() == doctest::Approx(0.8).epsilon(2e-3));
  }
}

TEST_CASE(
    "REGC_B: the Ip clip decided at its root survives the restart")  // NOLINT
{
  // REGC_B + REEC_D, fault at B3: Ip_ref crosses Ipmax = sqrt(imax² −
  // Iq²) at 0.118 s.  on_root switches the clip on; the restart's
  // re-initialisation moves Iq by rounding, so g = Ip_ref − Ipmax reads
  // <= 0 there and update_modes (mode = sign of g) switched it off again,
  // while the re-arm mask (far side of the crossing) kept the root from
  // firing a second time: Ip stayed unclipped until the next restart,
  // |I| = 1.333 > imax = 1.2 (test above).  The AdDevice holds
  // keep the decision: mode_hold in
  // update_modes, root_hold on the mask; either one alone suffices.
  const std::string conv = std::string {k_regcb} + "}]";
  for (const auto& [rh, mh] :
       std::vector<std::pair<bool, bool>> {
           {true, true}, {true, false}, {false, true}})
  {
    CAPTURE(rh);
    CAPTURE(mh);
    auto s = build(
        80.0,
        {std::string {k_inf}, conv, reecd_json(""), std::string {k_fault}});
    REQUIRE_MESSAGE(s.has_value(), error_of(s));
    auto tr = run(**s,
                  0.5,
                  [&](SimulationOptions& o)
                  {
                    o.dae.root_hold = rh;
                    o.dae.mode_hold = mh;
                  });
    REQUIRE_MESSAGE(tr.has_value(), error_of(tr));
    const auto ip = tr->series("PV2.ip");
    const auto iq = tr->series("PV2.iq");
    CHECK(max_in(*tr,
                 0.0,
                 0.5,
                 [&](std::size_t k) { return std::hypot(ip[k], iq[k]); })
          <= 1.2 + 1e-6);
  }
}

TEST_CASE("REEC_A drives a REGC_B converter")  // NOLINT
{
  auto s = build(
      80.0, {std::string {k_inf}, std::string {k_regcb} + "}]", reeca_json()});
  REQUIRE_MESSAGE(s.has_value(), error_of(s));
  CHECK((**s).init_residual() < 1e-10);
  check_case(**s);
}

TEST_CASE("REEC_D with its new blocks neutral reproduces REEC_A")  // NOLINT
{
  // rc = xc = 0, tr1 = trv: Vcmp_f = Vt_filt; kqv = 0 and no dip: the
  // dip logic and Iqinj are idle; ke = 0: Ipmin = 0; no blocking
  const std::string conv = std::string {k_regcb} + "}]";
  auto a = build(
      80.0, {std::string {k_inf}, conv, reeca_json(), std::string {k_fault}});
  auto d = build(
      80.0, {std::string {k_inf}, conv, reecd_json(""), std::string {k_fault}});
  REQUIRE_MESSAGE(a.has_value(), error_of(a));
  REQUIRE_MESSAGE(d.has_value(), error_of(d));
  CHECK((**d).init_residual() < 1e-10);
  check_case(**d);
  // tight tolerances: at the defaults (rtol 1e-6) the two runs differ
  // by their global errors (Ip 9.4e-4 at 0.165 s, converging with rtol:
  // 3.6e-7 at rtol 1e-8); an earlier 0.15 was REGC_B's Ip clip
  // dropped at a restart (test below), not a REEC_D difference
  const auto tight = [](SimulationOptions& o)
  {
    o.dae.rtol = 1e-8;
    o.dae.atol = 1e-10;
  };
  auto ta = run(**a, 1.0, tight);
  auto td = run(**d, 1.0, tight);
  REQUIRE_MESSAGE(ta.has_value(), error_of(ta));
  REQUIRE_MESSAGE(td.has_value(), error_of(td));
  for (const auto* sig : {"PV2.ip", "PV2.iq", "PV2.p", "PV2.q"}) {
    CAPTURE(sig);
    const auto xa = ta->series(sig);
    const auto xd = td->series(sig);
    REQUIRE(xa.size() == xd.size());
    double dev = 0.0;
    for (std::size_t k = 0; k < xa.size(); ++k) {
      dev = std::max(dev, std::abs(xa[k] - xd[k]));
    }
    // the extra REEC_D states change the step sequence only [p.u.]
    CHECK(dev < 1e-5);
  }
}

TEST_CASE("REEC_D current blocking (momentary cessation)")  // NOLINT
{
  for (const auto& conv :
       std::vector<std::string> {
           std::string {k_regcb} + "}]",
           std::string {k_regcc},
       })
  {
    CAPTURE(conv);
    auto s = build(80.0,
                   {std::string {k_inf},
                    conv,
                    reecd_json(R"(, "vblkl": 0.5, "tblkdelay": 0.1)"),
                    std::string {k_fault}});
    REQUIRE_MESSAGE(s.has_value(), error_of(s));
    auto& sim = **s;
    CHECK(sim.init_residual() < 1e-10);
    CHECK(value(sim, "ctl.block") == 0.0);
    auto tr = run(sim, 1.0);
    REQUIRE_MESSAGE(tr.has_value(), error_of(tr));
    const auto ir = tr->series("PV2.ir");
    const auto ii = tr->series("PV2.ii");
    const auto blk = tr->series("ctl.block");
    const auto cur = [&](std::size_t k) { return std::hypot(ir[k], ii[k]); };
    // the fault holds B2 well below 0.5 p.u.: blocked, zero current
    CHECK(max_in(*tr, 0.15, 0.25, [&](std::size_t k) { return blk[k]; })
          == doctest::Approx(1.0));
    CHECK(max_in(*tr, 0.15, 0.25, cur) < 1e-9);
    // still blocked tblkdelay = 0.1 s after the clearing (Vt_filt
    // recovers within ~0.05 s), released after
    CHECK(max_in(*tr, 0.30, 0.33, [&](std::size_t k) { return blk[k]; })
          == doctest::Approx(1.0));
    CHECK(max_in(*tr, 0.45, 1.0, [&](std::size_t k) { return blk[k]; })
          == doctest::Approx(0.0));
    CHECK(tr->series("PV2.p").back() == doctest::Approx(0.8).epsilon(5e-3));
  }
}

TEST_CASE("REEC_C state of charge limits")  // NOLINT
{
  SUBCASE("discharging stops at SOCmin")
  {
    // 50 MW out of 100 MVA, T = 2 s: dSOC/dt = −0.25 /s from 0.3, SOCmin
    // 0.2 is reached at t = 0.4 s
    auto s = build(50.0,
                   {std::string {k_inf},
                    std::string {k_regcb} + "}]",
                    reecc_json(2.0, 0.3)});
    REQUIRE_MESSAGE(s.has_value(), error_of(s));
    auto& sim = **s;
    CHECK(value(sim, "ctl.soc") == doctest::Approx(0.3));
    auto tr = run(sim, 1.5);
    REQUIRE_MESSAGE(tr.has_value(), error_of(tr));
    const auto soc = tr->series("ctl.soc");
    const auto p = tr->series("PV2.p");
    CHECK(soc.back() == doctest::Approx(0.2).epsilon(0.02));
    CHECK(std::abs(p.back()) < 0.01);  // [p.u.]
    CHECK(max_in(*tr, 0.0, 0.3, [&](std::size_t k) { return p[k]; })
          == doctest::Approx(0.5).epsilon(1e-3));
  }
  SUBCASE("charging stops at SOCmax")
  {
    // −50 MW (charging), T = 2 s: dSOC/dt = +0.25 /s from 0.7
    auto s = build(-50.0,
                   {std::string {k_inf},
                    std::string {k_regcb} + "}]",
                    reecc_json(2.0, 0.7)});
    REQUIRE_MESSAGE(s.has_value(), error_of(s));
    auto tr = run(**s, 1.5);
    REQUIRE_MESSAGE(tr.has_value(), error_of(tr));
    CHECK(tr->series("ctl.soc").back() == doctest::Approx(0.8).epsilon(0.02));
    CHECK(std::abs(tr->series("PV2.p").back()) < 0.01);  // [p.u.]
  }
  SUBCASE("REEC_C graph declaration is clean")
  {
    const auto* k = find_model_kind("reecc");
    REQUIRE(k != nullptr);
    REQUIRE(k->graph_problems != nullptr);
    CHECK(k->graph_problems().empty());
    const auto* d = find_model_kind("reecd");
    REQUIRE(d != nullptr);
    REQUIRE(d->graph_problems != nullptr);
    CHECK(d->graph_problems().empty());
  }
}

TEST_CASE("REGC_B frame parsing")  // NOLINT
{
  CHECK_FALSE(parse_regc_frame(OptName {}).value_or(true));
  CHECK(parse_regc_frame(OptName {"pll"}).value_or(false));
  CHECK_FALSE(parse_regc_frame(OptName {"bogus"}).has_value());
  const auto p = regc_vs_params(Regcc {});
  CHECK(p.inner_loops);
  CHECK(p.pll);
  CHECK(p.tg == doctest::Approx(1e-3));
}
