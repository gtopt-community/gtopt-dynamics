// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * Grid-forming inverters (`gfm_dae.hpp`): WECC REGFM_A1 (droop), REGFM_B1
 * (VSM) and dVOC on a converter behind a line from an ideal source:
 * initialisation, the dual-number Jacobian vs finite differences in the
 * limited modes, a flat run, the analytic droop steady state after a
 * source frequency step, the P overload limiter, a phase jump, a fault
 * with each current limiter, reference ramps, the dVOC / droop
 * equivalence (κ = π/2: mp = η/(ωb·v*²)) and the input validation.
 * Reference tier: cases/pnnl_regfma1 (PSS/E 36.4) and
 * cases/openipsl_regfma1 (OpenModelica).
 */
#include <algorithm>
#include <cmath>
#include <format>
#include <memory>
#include <numbers>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt_stability/models/gfm_dae.hpp>
#include <gtopt_stability/validate_case.hpp>

#include "error_of.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::fd_jacobian_mismatches;

namespace
{

// 60 Hz; the converter at B2 makes 80 MW on mbase 200 (P = 0.4 p.u.)
const char* const k_net = R"({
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

constexpr double k_p0 = 0.4;  // p.u. of mbase 200

std::string regfma1(const std::string& extra = "")
{
  return R"({"uid": 1, "name": "gfm", "generator": 2, "mbase": 200,
     "re": 0.0, "xl": 0.15, "mp": 0.01, "mq": 0.05, "tpf": 0.01,
     "tqf": 0.01, "tvf": 0.01, "emax": 1.3, "emin": 0.0, "kpv": 0.0,
     "kiv": 5.86, "pmax": 0.9, "pmin": 0.0, "kppmax": 0.01,
     "kipmax": 0.1, "qmax": 0.44, "qmin": -0.44, "kpqmax": 3,
     "kiqmax": 20, "imax": 1.2)"
      + extra + "}";
}
/// REGFM_B1 with the defaults of NREL/TP-5D00-90260 Table 1.
std::string regfmb1(const std::string& extra = "")
{
  return R"({"uid": 1, "name": "vsm", "generator": 2, "mbase": 200,
     "re": 0.0, "xl": 0.1, "mq": 0.05, "kpv": 0.0, "kiv": 5.0, "mp": 0.02,
     "dwmax": 0.05, "dwmin": -0.05, "kppll": 0.265, "kipll": 2.65,
     "dwpllmax": 0.2, "dwpllmin": -0.2, "tp": 0.0, "h": 0.5, "d1": 0.0,
     "d2": 100.0, "wd": 50.0, "imaxss": 1.0, "kf": 0.9, "ki": 2.0,
     "imaxf": 1.5, "tpf": 0.02, "tqf": 0.02, "tvf": 0.02, "tif": 0.02,
     "ke": 1.0, "vpllfrz": 0.05)"
      + extra + "}";
}
std::string dvoc(const std::string& extra = "")
{
  return R"({"uid": 1, "name": "voc", "generator": 2, "mbase": 200,
     "re": 0.0, "xl": 0.15, "eta": 10.0, "alpha": 1.0, "imax": 1.2)"
      + extra + "}";
}

/// `rec` with the first `from` replaced by `to` (a parameter override).
std::string with(std::string rec, std::string_view from, std::string_view to)
{
  const auto at = rec.find(from);
  REQUIRE(at != std::string::npos);
  rec.replace(at, from.size(), to);
  return rec;
}

/// Infinite bus at B1 and one GFM record in `array`.
std::string dyn(const std::string& array,
                const std::string& rec,
                const std::string& events = "")
{
  return R"({"gencls_array": [{"uid": 1, "name": "inf", "generator": 1,
     "h": 0.0, "xdp": 0.0001}], ")"
      + array + "\": [" + rec + "], \"event_array\": [" + events + "]}";
}

std::unique_ptr<Simulation> build(const std::string& dyn_text)
{
  auto net = parse_network_case(k_net);
  auto d = parse_dynamic_system(dyn_text);
  REQUIRE_MESSAGE(net.has_value(), gtopt::stab::test::error_of(net));
  REQUIRE_MESSAGE(d.has_value(), gtopt::stab::test::error_of(d));
  auto sim = Simulation::build(*net, *d);
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  return std::move(*sim);
}

std::string build_error(const std::string& dyn_text)
{
  auto net = parse_network_case(k_net);
  auto d = parse_dynamic_system(dyn_text);
  REQUIRE((net && d));
  auto sim = Simulation::build(*net, *d);
  REQUIRE_FALSE(sim.has_value());
  return sim.error();
}

template<class D>
D& device(Simulation& sim)
{
  for (const auto& d : sim.problem().devices()) {
    if (auto* r = dynamic_cast<D*>(d.get())) {
      return *r;
    }
  }
  FAIL("no GFM device");
  throw std::logic_error("unreachable");
}

int fd_bad(Simulation& sim, std::vector<double> z)
{
  auto& pb = sim.problem();
  (void)pb.update_modes(0.0, z);
  std::vector<std::string> msgs;
  const int bad = fd_jacobian_mismatches(pb, z, 0.0, &msgs);
  for (const auto& m : msgs) {
    MESSAGE(m);
  }
  return bad;
}

void set_vmag(Simulation& sim, std::vector<double>& z, double m)
{
  const auto ir = static_cast<std::size_t>(sim.var_index("B2.vr"));
  const auto ii = static_cast<std::size_t>(sim.var_index("B2.vi"));
  const double m0 = std::hypot(z[ir], z[ii]);
  z[ir] *= m / m0;
  z[ii] *= m / m0;
}

double value(Simulation& sim, std::span<const double> z, const char* var)
{
  const int i = sim.var_index(var);
  REQUIRE(i >= 0);
  return z[static_cast<std::size_t>(i)];
}

Trajectory run(Simulation& sim, double t_end, double dt = 0.005)
{
  SimulationOptions opts;
  opts.t_end = t_end;
  opts.output_dt = dt;
  opts.dae.h_max = dt;
  Trajectory traj;
  auto rep = sim.run(opts, traj);
  REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
  return traj;
}

double col_at(const Trajectory& tr, const char* name, double t)
{
  const int c = tr.column(name);
  REQUIRE(c >= 0);
  return tr.at(c, t);
}

double col_max(const Trajectory& tr, const char* name, double t0, double t1)
{
  const int c = tr.column(name);
  REQUIRE(c >= 0);
  double m = -1e300;
  for (std::size_t k = 0; k < tr.t.size(); ++k) {
    if (tr.t[k] >= t0 && tr.t[k] <= t1) {
      m = std::max(m, tr.z[k][static_cast<std::size_t>(c)]);
    }
  }
  return m;
}

double col_min(const Trajectory& tr, const char* name, double t0, double t1)
{
  const int c = tr.column(name);
  REQUIRE(c >= 0);
  double m = 1e300;
  for (std::size_t k = 0; k < tr.t.size(); ++k) {
    if (tr.t[k] >= t0 && tr.t[k] <= t1) {
      m = std::min(m, tr.z[k][static_cast<std::size_t>(c)]);
    }
  }
  return m;
}

double max_drift(const Trajectory& tr)
{
  double drift = 0.0;
  for (const auto& zs : tr.z) {
    for (std::size_t i = 0; i < zs.size(); ++i) {
      drift = std::max(drift, std::abs(zs[i] - tr.z.front()[i]));
    }
  }
  return drift;
}

constexpr const char* k_freq_down =
    R"({"uid": 1, "name": "f", "time": 0.2, "type": "source_frequency",
        "bus": 1, "value": 59.8})";

}  // namespace

TEST_CASE("GFM: steady state, flat run, Jacobian in every mode")  // NOLINT
{
  struct Variant
  {
    const char* array;
    std::string rec;
  };
  const std::vector<Variant> variants {
      {.array = "regfma1_array", .rec = regfma1()},
      {.array = "regfma1_array",
       .rec = regfma1(R"(, "current_limiter": "virtual_resistor")")},
      {.array = "regfma1_array",
       .rec = regfma1(R"(, "current_limiter": "none", "vflag": 0)")},
      {.array = "regfma1_array",
       .rec =
           with(regfma1(R"(, "qvflag": 0)"), R"("kpv": 0.0)", R"("kpv": 0.5)")},
      {.array = "regfmb1_array", .rec = regfmb1()},
      {.array = "regfmb1_array",
       .rec = with(with(regfmb1(R"(, "omegaflag": 1, "vdrpflag": 1,
                                     "pqflag": 0)"),
                        R"("tp": 0.0)",
                        R"("tp": 0.05)"),
                   R"("d1": 0.0)",
                   R"("d1": 5.0)")},
      {.array = "dvoc_array", .rec = dvoc()},
      {.array = "dvoc_array",
       .rec = dvoc(R"(, "current_limiter": "virtual_resistor")")},
  };
  for (const auto& v : variants) {
    CAPTURE(v.rec);
    auto sim = build(dyn(v.array, v.rec));
    CHECK(sim->init_residual() < 1e-10);
    const auto& pb = sim->problem();
    std::vector<double> zdot(static_cast<std::size_t>(pb.size()));
    pb.derivatives(0.0, sim->initial_state(), zdot);
    CHECK(std::ranges::max(zdot, {}, [](double x) { return std::abs(x); })
          == doctest::Approx(0.0).epsilon(1e-10));
    const std::vector<double> z0(sim->initial_state().begin(),
                                 sim->initial_state().end());
    CHECK(value(*sim, z0, "PV2.p") == doctest::Approx(k_p0).epsilon(1e-9));
    CHECK(fd_bad(*sim, z0) == 0);
    // a deep sag: the current limit (and the B1 limits) engage
    auto z = z0;
    set_vmag(*sim, z, 0.3);
    CHECK(fd_bad(*sim, z) == 0);
    set_vmag(*sim, z, 1.25);
    CHECK(fd_bad(*sim, z) == 0);
    const auto tr = run(*sim, 2.0, 0.1);
    CHECK(max_drift(tr) < 1e-8);
  }
}

TEST_CASE("REGFM_A1: frequency step, droop and P limiter")  // NOLINT
{
  // grid at 59.8 Hz: ω_dev = −0.2/60 p.u. and, at rest against the
  // ideal source, mp·(Pref − Pf) = ω_dev: P = P0 + 0.2/60/mp
  SUBCASE("droop steady state")
  {
    auto sim = build(dyn("regfma1_array", regfma1(), k_freq_down));
    const auto tr = run(*sim, 6.0, 0.01);
    const double dw = -0.2 / 60.0;
    CHECK(col_at(tr, "PV2.w", 6.0) == doctest::Approx(dw).epsilon(1e-5));
    CHECK(col_at(tr, "PV2.p", 6.0)
          == doctest::Approx(k_p0 - (dw / 0.01)).epsilon(1e-5));
    CHECK(col_at(tr, "PV2.xpmax", 6.0) == doctest::Approx(0.0));
  }
  SUBCASE("P overload limiter holds Pmax")
  {
    // 0.4 Hz: the droop asks P0 + 0.667 > Pmax = 0.9
    auto sim = build(dyn("regfma1_array",
                         regfma1(),
                         R"({"uid": 1, "name": "f", "time": 0.2,
                             "type": "source_frequency", "bus": 1,
                             "value": 59.6})"));
    const auto tr = run(*sim, 40.0, 0.05);
    CHECK(col_at(tr, "PV2.p", 40.0) == doctest::Approx(0.9).epsilon(1e-3));
    CHECK(col_at(tr, "PV2.xpmax", 40.0) < 0.0);
    CHECK(col_at(tr, "PV2.w", 40.0)
          == doctest::Approx(-0.4 / 60.0).epsilon(1e-4));
  }
}

TEST_CASE("REGFM_A1: phase jump and reference ramps")  // NOLINT
{
  SUBCASE("10 deg phase jump of the grid")
  {
    auto sim = build(dyn("regfma1_array",
                         regfma1(),
                         R"({"uid": 1, "name": "ph", "time": 0.2,
                             "type": "source_phase", "bus": 1,
                             "value": 10.0})"));
    const auto z0 = sim->initial_state();
    const double d0 = value(*sim, z0, "PV2.delta");
    const auto tr = run(*sim, 5.0, 0.002);
    // the grid leads: the GFM's power drops at once (voltage source),
    // then δ follows the grid by the droop and P returns to P0
    CHECK(col_min(tr, "PV2.p", 0.2, 0.3) < k_p0 - 0.2);
    CHECK(col_at(tr, "PV2.p", 5.0) == doctest::Approx(k_p0).epsilon(1e-4));
    CHECK(col_at(tr, "PV2.delta", 5.0)
          == doctest::Approx(d0 + (10.0 * std::numbers::pi / 180.0))
                 .epsilon(1e-4));
  }
  SUBCASE("Pref ramp")
  {
    auto sim = build(dyn("regfma1_array",
                         regfma1(),
                         R"({"uid": 1, "name": "r", "time": 0.5,
                             "type": "reference_change", "generator": 2,
                             "ref": "pref", "mode": "delta", "value": 0.2,
                             "duration": 1.0})"));
    const auto tr = run(*sim, 8.0, 0.01);
    CHECK(col_at(tr, "PV2.p", 0.49) == doctest::Approx(k_p0));
    // half way up the ramp, P lags its reference by less than 0.02
    const double mid = col_at(tr, "PV2.p", 1.0);
    CHECK(mid > k_p0 + 0.06);
    CHECK(mid < k_p0 + 0.1);
    CHECK(col_at(tr, "PV2.p", 8.0)
          == doctest::Approx(k_p0 + 0.2).epsilon(1e-4));
    auto& g = device<RegfmA1Dae>(*sim);
    CHECK(g.reference("pref").value_or(0.0) == doctest::Approx(k_p0 + 0.2));
  }
  SUBCASE("a ramp on a controller that cannot ramp is an error")
  {
    auto net = parse_network_case(k_net);
    REQUIRE(net.has_value());
    auto d = parse_dynamic_system(
        R"({"gencls_array": [{"uid": 1, "name": "inf", "generator": 1,
            "h": 0.0, "xdp": 0.0001},
            {"uid": 2, "name": "g2", "generator": 2, "h": 3.0,
             "xdp": 0.3}],
            "tgov1_array": [{"uid": 1, "name": "t2", "generator": 2,
             "r": 0.05, "t1": 0.5, "vmax": 1.0, "vmin": 0.0, "t2": 1.0,
             "t3": 2.0, "dt": 0.0}],
            "event_array": [{"uid": 1, "name": "r", "time": 0.1,
             "type": "reference_change", "generator": 2, "ref": "pref",
             "value": 0.5, "duration": 1.0}]})");
    REQUIRE(d.has_value());
    auto sim = Simulation::build(*net, *d);
    REQUIRE(sim.has_value());
    SimulationOptions opts;
    opts.t_end = 0.5;
    Trajectory tr;
    auto rep = (*sim)->run(opts, tr);
    REQUIRE_FALSE(rep.has_value());
    CHECK(rep.error().find("cannot ramp") != std::string::npos);
  }
}

TEST_CASE("GFM: fault ride-through with each current limiter")  // NOLINT
{
  const std::string fault =
      R"({"uid": 1, "name": "f", "time": 0.2, "type": "bus_fault", "bus": 2,
          "g": 0.0, "b": -20.0},
         {"uid": 2, "name": "c", "time": 0.35, "type": "clear_fault",
          "bus": 2})";
  SUBCASE("REGFM_A1 clamp and virtual resistor hold |I| = Imax")
  {
    for (const auto* lim : {"clamp", "virtual_resistor"}) {
      CAPTURE(lim);
      auto sim =
          build(dyn("regfma1_array",
                    regfma1(std::format(R"(, "current_limiter": "{}")", lim)),
                    fault));
      const auto tr = run(*sim, 3.0, 0.002);
      CHECK(col_max(tr, "PV2.i", 0.21, 0.34)
            == doctest::Approx(1.2).epsilon(1e-6));
      CHECK(col_at(tr, "PV2.i", 0.3) == doctest::Approx(1.2).epsilon(1e-6));
      CHECK(col_at(tr, "PV2.p", 3.0) == doctest::Approx(k_p0).epsilon(2e-3));
    }
  }
  SUBCASE("REGFM_A1 without a limiter exceeds Imax")
  {
    auto sim = build(
        dyn("regfma1_array", regfma1(R"(, "current_limiter": "none")"), fault));
    const auto tr = run(*sim, 1.0, 0.002);
    CHECK(col_max(tr, "PV2.i", 0.21, 0.34) > 2.0);
  }
  SUBCASE("REGFM_B1 transient clamp at ImaxF")
  {
    auto sim = build(dyn("regfmb1_array", regfmb1(), fault));
    const auto tr = run(*sim, 3.0, 0.002);
    CHECK(col_max(tr, "PV2.i", 0.21, 0.34)
          == doctest::Approx(1.5).epsilon(1e-6));
    CHECK(col_at(tr, "PV2.p", 3.0) == doctest::Approx(k_p0).epsilon(2e-3));
  }
  SUBCASE("dVOC clamp")
  {
    auto sim = build(dyn("dvoc_array", dvoc(), fault));
    const auto tr = run(*sim, 3.0, 0.002);
    CHECK(col_max(tr, "PV2.i", 0.21, 0.34)
          == doctest::Approx(1.2).epsilon(1e-6));
    CHECK(col_at(tr, "PV2.p", 3.0) == doctest::Approx(k_p0).epsilon(2e-3));
  }
}

TEST_CASE("REGFM_B1: VSM droop and inertia")  // NOLINT
{
  // fixed grid at 59.8 Hz: at rest Δωm = ΔωPLL = −0.2/60 and
  // P = Pref − Δω/mp (mp = 0.02)
  auto sim = build(dyn("regfmb1_array", regfmb1(), k_freq_down));
  const auto tr = run(*sim, 10.0, 0.01);
  const double dw = -0.2 / 60.0;
  CHECK(col_at(tr, "PV2.w", 10.0) == doctest::Approx(dw).epsilon(1e-4));
  CHECK(col_at(tr, "PV2.p", 10.0)
        == doctest::Approx(k_p0 - (dw / 0.02)).epsilon(1e-4));
  // the PLL tracks the grid
  const double dpll0 = col_at(tr, "PV2.dpll", 1.0);
  const double dpll1 = col_at(tr, "PV2.dpll", 2.0);
  CHECK((dpll1 - dpll0) / (2.0 * std::numbers::pi)
        == doctest::Approx(-0.2).epsilon(1e-3));
  auto& g = device<RegfmB1Dae>(*sim);
  CHECK(g.delta_max() == doctest::Approx(std::asin(0.1)));
}

TEST_CASE("dVOC: steady state law and the droop equivalence")  // NOLINT
{
  // κ = π/2: ωb·Δω = η·(P*/v*² − P/E²) at rest, i.e. a P-f droop with
  // mp = η/(ωb·v*²) (to O(E − v*))
  auto sim = build(dyn("dvoc_array", dvoc(), k_freq_down));
  auto& g = device<DvocDae>(*sim);
  const double pstar = g.reference("pref").value_or(0.0);
  const double vstar = g.reference("vref").value_or(0.0);
  const auto tr = run(*sim, 10.0, 0.01);
  const double wb = 2.0 * std::numbers::pi * 60.0;
  const double dw = -0.2 / 60.0;
  const double p = col_at(tr, "PV2.p", 10.0);
  const double e = col_at(tr, "PV2.emag", 10.0);
  CHECK(col_at(tr, "PV2.w", 10.0) == doctest::Approx(dw).epsilon(1e-5));
  CHECK(wb * dw
        == doctest::Approx(10.0 * ((pstar / (vstar * vstar)) - (p / (e * e))))
               .epsilon(1e-5));
  // the REGFM_A1 droop with mp = η/(ωb·v*²) gives nearly the same ΔP
  const double mp = 10.0 / (wb * vstar * vstar);
  auto a1 = build(
      dyn("regfma1_array",
          with(regfma1(), R"("mp": 0.01)", std::format(R"("mp": {})", mp)),
          k_freq_down));
  const auto tr1 = run(*a1, 10.0, 0.01);
  const double dp_voc = p - pstar;
  const double dp_a1 = col_at(tr1, "PV2.p", 10.0) - k_p0;
  CHECK(dp_voc == doctest::Approx(dp_a1).epsilon(0.05));
}

TEST_CASE("GFM: initialisation errors and validation")  // NOLINT
{
  SUBCASE("initial current above Imax")
  {
    const auto err = build_error(dyn(
        "regfma1_array", with(regfma1(), R"("imax": 1.2)", R"("imax": 0.1)")));
    CHECK(err.find("above imax") != std::string::npos);
  }
  SUBCASE("initial P outside the limiter range")
  {
    const auto err = build_error(dyn(
        "regfma1_array", with(regfma1(), R"("pmax": 0.9)", R"("pmax": 0.2)")));
    CHECK(err.find("outside the limiter") != std::string::npos);
  }
  SUBCASE("validate_case")
  {
    auto net = parse_network_case(k_net);
    REQUIRE(net.has_value());
    auto ok = parse_dynamic_system(dyn("regfma1_array", regfma1()));
    REQUIRE(ok.has_value());
    CHECK(validate_case(*net, *ok).ok());
    auto bad = parse_dynamic_system(
        dyn("regfma1_array",
            regfma1(R"(, "vflag": 2, "current_limiter": "foldback")")));
    REQUIRE(bad.has_value());
    const auto r = validate_case(*net, *bad);
    CHECK(count_rule(r, "enum.vflag") == 1);
    CHECK(count_rule(r, "enum.current_limiter") == 1);
    auto b1 = parse_dynamic_system(
        dyn("regfmb1_array",
            with(regfmb1(R"(, "esflag": 3)"), R"("h": 0.5)", R"("h": 0.0)")));
    REQUIRE(b1.has_value());
    const auto r1 = validate_case(*net, *b1);
    CHECK(count_rule(r1, "enum.esflag") == 1);
    CHECK(count_rule(r1, "range.positive") >= 1);
    auto ev = parse_dynamic_system(dyn("dvoc_array",
                                       dvoc(),
                                       R"({"uid": 1, "name": "f", "time": 0.1,
                                           "type": "source_frequency",
                                           "bus": 1})"));
    REQUIRE(ev.has_value());
    CHECK(count_rule(validate_case(*net, *ev), "event.missing_value") == 1);
  }
  SUBCASE("source events need an infinite bus")
  {
    auto sim = build(dyn("regfma1_array",
                         regfma1(),
                         R"({"uid": 1, "name": "v", "time": 0.1,
                             "type": "source_voltage", "bus": 3,
                             "value": 0.9})"));
    SimulationOptions opts;
    opts.t_end = 0.3;
    Trajectory tr;
    auto rep = sim->run(opts, tr);
    REQUIRE_FALSE(rep.has_value());
    CHECK(rep.error().find("not an infinite bus") != std::string::npos);
  }
}

namespace
{

struct PnnlErr
{
  double p {0.0};
  double q {0.0};
  double v {0.0};
  double i {0.0};
  double spd {0.0};
};

/// Max |gtopt − reference| [p.u. on 0.1 MVA] of one PNNL case over
/// 0-10 s, skipping 5 ms before and 15 ms after each event (PSS/E's
/// 4.2 ms step and its double sample at the event).  `ref` is the
/// reference prefix: "pnnl" (PSS/E 36.4) or "openipsl" (OpenModelica).
PnnlErr versus_ref(const std::string& name,
                   const std::string& ref_kind,
                   double skip_from = 10.0,
                   double skip_to = 10.0)
{
  const std::string dir = "pnnl_regfma1/";
  auto c = gtopt::stab::test::load_case(dir + "pnnl_regfma1.json",
                                        dir + name + ".dyn.json");
  auto sim = Simulation::build(c.net, c.dyn);
  REQUIRE_MESSAGE(sim.has_value(), gtopt::stab::test::error_of(sim));
  CHECK((*sim)->init_residual() < 1e-9);
  SimulationOptions opts;
  opts.t_end = 10.0;
  opts.output_dt = 0.001;
  opts.dae.h_max = 0.002;
  Trajectory tr;
  auto rep = (*sim)->run(opts, tr);
  REQUIRE_MESSAGE(rep.has_value(), gtopt::stab::test::error_of(rep));
  const auto ref = gtopt::stab::test::case_path(dir + "reference/" + ref_kind
                                                + "_" + name + ".csv");
  std::vector<double> events;
  for (const auto& ev : c.dyn.event_array) {
    events.push_back(ev.time);
  }
  const auto vm = tr.vmag("B401");
  const auto err = [&](std::size_t col, const auto& f)
  {
    double m = 0.0;
    for (const auto& [t, y] : gtopt::stab::test::read_xy(ref, 0, col)) {
      if (t < 0.0 || t > 10.0 || (t > skip_from && t < skip_to)
          || std::ranges::any_of(events,
                                 [&](double te)
                                 { return t > te - 5e-3 && t < te + 15e-3; }))
      {
        continue;
      }
      m = std::max(m, std::abs(f(t) - y));
    }
    return m;
  };
  const auto at = [&](const char* var)
  { return [&tr, var](double t) { return col_at(tr, var, t); }; };
  const auto v_at = [&](double t)
  {
    const auto k = static_cast<std::size_t>(std::lround(t / 0.001));
    return vm[std::min(k, vm.size() - 1)];
  };
  return {
      .p = err(1, at("GFC.p")),
      .q = err(2, at("GFC.q")),
      .v = err(3, v_at),
      .i = err(4, at("GFC.i")),
      .spd = err(5, at("GFC.w")),
  };
}

}  // namespace

TEST_CASE("REGFM_A1: PNNL validation cases vs PSS/E 36.4")  // NOLINT
{
  struct Case
  {
    const char* name {""};
    double tol_pq {0.0};  ///< P, Q, I [p.u. on 0.1 MVA]
    double tol_v {0.0};
    double tol_spd {0.0};
  };
  for (const auto& c :
       {
           Case {
               .name = "VoltStepDown",
               .tol_pq = 0.01,
               .tol_v = 0.002,
               .tol_spd = 1e-4,
           },
           Case {
               .name = "VoltStepUp",
               .tol_pq = 0.01,
               .tol_v = 0.002,
               .tol_spd = 1e-4,
           },
           Case {
               .name = "FreqStepDown",
               .tol_pq = 0.01,
               .tol_v = 0.002,
               .tol_spd = 1e-4,
           },
           Case {
               .name = "FreqStepUp",
               .tol_pq = 0.01,
               .tol_v = 0.002,
               .tol_spd = 1e-4,
           },
           Case {
               .name = "Fault01s",
               .tol_pq = 0.04,
               .tol_v = 0.002,
               .tol_spd = 1e-3,
           },
           Case {
               .name = "Fault05s",
               .tol_pq = 0.04,
               .tol_v = 0.002,
               .tol_spd = 1e-3,
           },
           Case {
               .name = "Fault05sHI",
               .tol_pq = 0.04,
               .tol_v = 0.002,
               .tol_spd = 1e-3,
           },
       })
  {
    CAPTURE(c.name);
    const auto e = versus_ref(c.name, "pnnl");
    MESSAGE(
        std::format("{}: max |err| P {:.2e} Q {:.2e} V {:.2e} I {:.2e} "
                    "SPD {:.2e}",
                    c.name,
                    e.p,
                    e.q,
                    e.v,
                    e.i,
                    e.spd));
    CHECK(e.p < c.tol_pq);
    CHECK(e.q < c.tol_pq);
    CHECK(e.i < c.tol_pq);
    CHECK(e.v < c.tol_v);
    CHECK(e.spd < c.tol_spd);
  }
}

TEST_CASE("REGFM_A1: PNNL cases vs OpenIPSL, clamp, VR, no limiter")  // NOLINT
{
  // OpenIPSL in OpenModelica 1.27.1 (dassl, tolerance 1e-9, 1 ms
  // output; reference/run_openmodelica.sh).  With the virtual resistor
  // the 0.5 s faults end in pole slips at |I| = Imax after the clearing
  // (in both tools): their window is not compared pointwise (a slip a
  // few ms apart is a large sample error); Fault05sVR keeps slipping, so
  // it is compared up to its first slip, Fault05sHIVR resynchronises and
  // is compared again from 4.3 s.
  struct Case
  {
    const char* name {""};
    double tol_pq {0.0};  ///< P, Q, I [p.u. on 0.1 MVA]
    double tol_v {0.0};
    double tol_spd {0.0};
    double skip_from {10.0};
    double skip_to {10.0};
  };
  for (const auto& c :
       {
           Case {
               .name = "VoltStepDown",
               .tol_pq = 0.005,
               .tol_v = 1e-4,
               .tol_spd = 5e-5,
           },
           Case {
               .name = "VoltStepUp",
               .tol_pq = 0.005,
               .tol_v = 1e-4,
               .tol_spd = 5e-5,
           },
           Case {
               .name = "FreqStepDown",
               .tol_pq = 0.005,
               .tol_v = 1e-4,
               .tol_spd = 5e-5,
           },
           Case {
               .name = "FreqStepUp",
               .tol_pq = 0.005,
               .tol_v = 1e-4,
               .tol_spd = 5e-5,
           },
           Case {
               .name = "Fault01s",
               .tol_pq = 0.02,
               .tol_v = 1e-3,
               .tol_spd = 5e-5,
           },
           Case {
               .name = "Fault05s",
               .tol_pq = 0.02,
               .tol_v = 1e-3,
               .tol_spd = 5e-5,
           },
           Case {
               .name = "Fault05sHI",
               .tol_pq = 0.02,
               .tol_v = 1e-3,
               .tol_spd = 5e-5,
           },
           Case {
               .name = "Fault01sVR",
               .tol_pq = 0.02,
               .tol_v = 1e-3,
               .tol_spd = 5e-5,
           },
           Case {
               .name = "Fault05sVR",
               .tol_pq = 0.04,
               .tol_v = 1e-3,
               .tol_spd = 1e-4,
               // the limit cycle from 3.65 s to the end (P ±2 p.u.
               // sample to sample in the reference) is skipped,
               // t = 10 s included: the window is open at both ends
               .skip_from = 3.65,
               .skip_to = 10.5,
           },
           Case {
               .name = "Fault05sHIVR",
               .tol_pq = 0.02,
               .tol_v = 1e-3,
               .tol_spd = 5e-5,
               .skip_from = 3.65,
               .skip_to = 4.3,
           },
           Case {
               .name = "Fault05sHINoLimit",
               .tol_pq = 0.02,
               .tol_v = 2e-3,
               .tol_spd = 5e-5,
           },
       })
  {
    CAPTURE(c.name);
    const auto e = versus_ref(c.name, "openipsl", c.skip_from, c.skip_to);
    MESSAGE(
        std::format("{} vs OpenIPSL: max |err| P {:.2e} Q {:.2e} "
                    "V {:.2e} I {:.2e} SPD {:.2e}",
                    c.name,
                    e.p,
                    e.q,
                    e.v,
                    e.i,
                    e.spd));
    CHECK(e.p < c.tol_pq);
    CHECK(e.q < c.tol_pq);
    CHECK(e.i < c.tol_pq);
    CHECK(e.v < c.tol_v);
    CHECK(e.spd < c.tol_spd);
  }
}
