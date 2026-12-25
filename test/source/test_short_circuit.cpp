// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * IEC 60909-0:2016 short circuits on hand-computed networks: every fault
 * type, the voltage factor c (max / min), K_G, K_T, K_SO, the zero-
 * sequence paths of the transformer vector groups and of neutral
 * earthing, κ (methods B and C), I_b (μ), I_th (m), the two converter
 * modes and SCR / WSCR / CSCR.  The expected values are written out
 * from the standard's formulas here, independent of the engine.
 */
#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <format>
#include <numbers>
#include <string>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt_stability/short_circuit.hpp>

#include "error_of.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::error_of;

namespace
{

using Cx = std::complex<double>;
constexpr double sq3 = std::numbers::sqrt3;

StabBus bus(int uid, double kv)
{
  return StabBus {.uid = uid, .name = std::format("b{}", uid), .voltage = kv};
}

StabLine line(int uid, int a, int b, double r, double x, double tap = 1.0)
{
  return StabLine {.uid = uid,
                   .name = std::format("l{}", uid),
                   .bus_a = a,
                   .bus_b = b,
                   .r = r,
                   .x = x,
                   .tap = tap};
}

ScMachine feeder(int uid, int b, double s, double rx, double x0x)
{
  return ScMachine {.uid = uid,
                    .name = std::format("Q{}", uid),
                    .bus = b,
                    .kind = "network_feeder",
                    .s_sc_max_mva = s,
                    .rx = rx,
                    .x0x = x0x,
                    .r0x0 = 0.15};
}

/// Feeder 1000 MVA at 110 kV bus 1, line 1-2.
struct RadialCase
{
  NetworkCase nc;
  ShortCircuitData sc;
  RadialCase()
  {
    nc.bus_array = {bus(1, 110.0), bus(2, 110.0)};
    nc.line_array = {line(10, 1, 2, 0.01, 0.05)};
    sc.sc_machine_array = {feeder(1, 1, 1000.0, 0.1, 3.0)};
  }
};

std::unique_ptr<ShortCircuitModel> build(const NetworkCase& nc,
                                         const ShortCircuitData& sc,
                                         const ScOptions& o = {})
{
  auto m = ShortCircuitModel::build(nc, sc, nullptr, o);
  REQUIRE_MESSAGE(m.has_value(), error_of(m));
  return std::move(*m);
}

ScBusResult at(const ShortCircuitModel& m, int b, FaultType f)
{
  auto r = m.fault(b, f);
  REQUIRE_MESSAGE(r.has_value(), error_of(r));
  return *r;
}

double ibase(double kv)
{
  return 100.0 / (sq3 * kv);
}

Cx feeder_z(double c, double s, double rx)
{
  const double z = c * 100.0 / s;
  const double x = z / std::sqrt(1.0 + (rx * rx));
  return {rx * x, x};
}

}  // namespace

TEST_CASE("short circuit: radial feeder, every fault type")  // NOLINT
{
  const RadialCase rc;
  const auto m = build(rc.nc, rc.sc);
  const Cx zq = feeder_z(1.1, 1000.0, 0.1);
  const Cx z0q = 3.0 * zq.imag() * Cx {0.15, 1.0};
  const Cx zl {0.01, 0.05};
  const Cx zl0 = 3.0 * zl;  // default Z0 = 3·Z1 of a line
  const double ib = ibase(110.0);

  SUBCASE("3ph at the feeder bus: I''k = S''kQ/(√3·U_n)")
  {
    const auto r = at(*m, 1, FaultType::three_phase);
    CHECK(r.c == doctest::Approx(1.1));
    CHECK(r.ikss_ka == doctest::Approx(1000.0 / (sq3 * 110.0)).epsilon(1e-9));
    CHECK(r.skss_mva == doctest::Approx(1000.0).epsilon(1e-9));
    CHECK(r.ib_ka == doctest::Approx(r.ikss_ka));  // far from generators
  }
  SUBCASE("3ph behind the line")
  {
    const auto r = at(*m, 2, FaultType::three_phase);
    CHECK(r.ikss_ka == doctest::Approx(1.1 / std::abs(zq + zl) * ib));
    CHECK(r.z1_ohm.real()
          == doctest::Approx((zq + zl).real() * 121.0).epsilon(1e-9));
  }
  SUBCASE("LL: √3·c / |Z1 + Z2|")
  {
    const auto r = at(*m, 2, FaultType::line_to_line);
    CHECK(r.ikss_ka
          == doctest::Approx(sq3 * 1.1 / std::abs(2.0 * (zq + zl)) * ib));
    CHECK(r.ike_ka == doctest::Approx(0.0));
  }
  SUBCASE("LG: 3c / |Z1 + Z2 + Z0|")
  {
    const auto r1 = at(*m, 1, FaultType::line_to_ground);
    CHECK(r1.ikss_ka == doctest::Approx(3.3 / std::abs((2.0 * zq) + z0q) * ib));
    CHECK(r1.ike_ka == doctest::Approx(r1.ikss_ka));
    const auto r2 = at(*m, 2, FaultType::line_to_ground);
    const Cx z1 = zq + zl;
    const Cx z0 = z0q + zl0;
    CHECK(r2.ikss_ka == doctest::Approx(3.3 / std::abs((2.0 * z1) + z0) * ib));
    CHECK(r2.z0_ohm.imag() == doctest::Approx(z0.imag() * 121.0));
  }
  SUBCASE("LLG: earth current 3c·|Z2| / |Z1Z2 + Z1Z0 + Z2Z0|")
  {
    const auto r = at(*m, 2, FaultType::line_to_line_to_ground);
    const Cx z1 = zq + zl;
    const Cx z0 = z0q + zl0;
    const double ie =
        3.3 * std::abs(z1) / std::abs((z1 * z1) + (2.0 * z1 * z0)) * ib;
    CHECK(r.ike_ka == doctest::Approx(ie));
    // the phase currents of the faulted phases (IEC eq. 44 with Z2 = Z1)
    const Cx a {-0.5, sq3 / 2.0};
    const Cx i1 = 1.1 / (z1 + (z1 * z0 / (z1 + z0)));
    const Cx i2 = -i1 * z0 / (z1 + z0);
    const Cx i0 = -i1 * z1 / (z1 + z0);
    const double ibm = std::abs((a * a * i1) + (a * i2) + i0);
    const double icm = std::abs((a * i1) + (a * a * i2) + i0);
    CHECK(r.ikss_ka == doctest::Approx(std::max(ibm, icm) * ib));
  }
  SUBCASE(
      "κ: method C on a radial R/X equals κ(R/X); method B is 1.15·κ, at most "
      "2")
  {
    const auto r = at(*m, 1, FaultType::three_phase);
    const double k = 1.02 + (0.98 * std::exp(-0.3));
    CHECK(r.kappa == doctest::Approx(k).epsilon(1e-9));
    CHECK(r.ip_ka == doctest::Approx(std::numbers::sqrt2 * k * r.ikss_ka));
    const auto mb = build(rc.nc, rc.sc, ScOptions {.kappa = KappaMethod::b});
    CHECK(at(*mb, 1, FaultType::three_phase).kappa
          == doctest::Approx(std::min(1.15 * k, 2.0)).epsilon(1e-9));
  }
  SUBCASE("I_th = I''k·√(m + 1), m of eq. (102)")
  {
    const auto r = at(*m, 1, FaultType::three_phase);
    const double l = std::log(r.kappa - 1.0);
    const double mm = (std::exp(4.0 * 50.0 * 1.0 * l) - 1.0) / (100.0 * l);
    CHECK(r.ith_ka == doctest::Approx(r.ikss_ka * std::sqrt(mm + 1.0)));
  }
  SUBCASE("I_th of a network with little or no resistance")
  {
    // κ = 1.02 + 0.98·e^{-3 R/X}; m -> 2 as R/X -> 0 (IEC 60909-0 Fig. 18)
    const auto ratio = [](double rx)
    {
      RadialCase low;
      low.sc.sc_machine_array = {feeder(1, 1, 1000.0, rx, 3.0)};
      const auto lm = build(low.nc, low.sc);
      const auto r = at(*lm, 1, FaultType::three_phase);
      return std::pair {r.kappa, r.ith_ka / r.ikss_ka};
    };
    const auto [k0, q0] = ratio(0.0);
    CHECK(k0 == doctest::Approx(2.0).epsilon(1e-12));
    CHECK(q0 == doctest::Approx(sq3).epsilon(1e-6));
    // κ = 1.9999: m = (1 − e^{-0.020001})/0.0100005 = 1.980
    const auto [k1, q1] = ratio(-std::log(0.9799 / 0.98) / 3.0);
    CHECK(k1 == doctest::Approx(1.9999).epsilon(1e-9));
    CHECK((q1 * q1) - 1.0 == doctest::Approx(1.980).epsilon(1e-3));
    // κ = 1.995: Ith/I''k = 1.50, no step at the former cut at 1.99
    const auto [k2, q2] = ratio(-std::log(0.975 / 0.98) / 3.0);
    CHECK(k2 == doctest::Approx(1.995).epsilon(1e-9));
    CHECK(q2 == doctest::Approx(1.50).epsilon(5e-3));
    CHECK(ratio(0.00341).second
          == doctest::Approx(ratio(0.00342).second).epsilon(1e-2));
  }
  SUBCASE("a fault impedance is added at the fault")
  {
    const auto mz = build(
        rc.nc, rc.sc, ScOptions {.z_fault_ohm = Cx {0.0, 12.1}});  // 0.1 p.u.
    const auto r = at(*mz, 2, FaultType::three_phase);
    CHECK(r.ikss_ka
          == doctest::Approx(1.1 / std::abs(zq + zl + Cx {0.0, 0.1}) * ib));
  }
}

TEST_CASE("short circuit: minimum case")  // NOLINT
{
  RadialCase rc;
  rc.sc.sc_machine_array[0].s_sc_min_mva = 500.0;
  const auto m = build(rc.nc, rc.sc, ScOptions {.sc_case = ScCase::min});
  const Cx zq = feeder_z(1.0, 500.0, 0.1);
  // conductor resistance at 80 °C: 1 + 0.004·60 (eq. 34)
  const Cx zl {0.01 * 1.24, 0.05};
  const auto r = at(*m, 2, FaultType::three_phase);
  CHECK(r.c == doctest::Approx(1.0));
  CHECK(r.ikss_ka == doctest::Approx(1.0 / std::abs(zq + zl) * ibase(110.0)));
}

TEST_CASE("short circuit: LV voltage factors")  // NOLINT
{
  NetworkCase nc;
  nc.bus_array = {bus(1, 0.4)};
  ShortCircuitData sc;
  sc.sc_machine_array = {feeder(1, 1, 10.0, 0.3, 1.0)};
  for (const double tol : {6.0, 10.0}) {
    const auto m = build(nc, sc, ScOptions {.lv_tol_pct = tol});
    CHECK(at(*m, 1, FaultType::three_phase).c
          == doctest::Approx(tol < 7.0 ? 1.05 : 1.10));
  }
  const auto mmin = build(nc, sc, ScOptions {.sc_case = ScCase::min});
  CHECK(at(*mmin, 1, FaultType::three_phase).c == doctest::Approx(0.95));
}

TEST_CASE("short circuit: generator K_G and I_b with μ")  // NOLINT
{
  NetworkCase nc;
  nc.bus_array = {bus(1, 10.0)};
  ShortCircuitData sc;
  sc.sc_machine_array = {ScMachine {.uid = 1,
                                    .name = "G",
                                    .bus = 1,
                                    .kind = "synchronous",
                                    .sn_mva = 100.0,
                                    .un_kv = 10.5,
                                    .xdpp = 0.2,
                                    .ra = 0.01,
                                    .cos_phi = 0.8}};
  const auto m = build(nc, sc);
  // eq. (18): K_G = U_n/U_rG · c_max / (1 + x''d·sin φ_rG)
  const double kg = (10.0 / 10.5) * 1.1 / (1.0 + (0.2 * 0.6));
  const Cx zg = Cx {0.01, 0.2} * (10.5 * 10.5 / 100.0);  // [Ω]
  const double ik = 1.1 * 10.0 / (sq3 * kg * std::abs(zg));
  const auto r = at(*m, 1, FaultType::three_phase);
  CHECK(r.ikss_ka == doctest::Approx(ik).epsilon(1e-9));
  // I_b of a single-fed (radial) fault: §9.1.1 eq. (70), I_b = μ·I''k
  // (t_min = 0.1 s); the meshed form of §9.1.2.3 eq. (74)/(75) weights
  // (1 − μ) by ΔU''_G / (c·U_n/√3) and would give 22.775 kA here
  const double irg = 100.0 / (sq3 * 10.5);
  const double x = ik / irg;
  const double mu = 0.62 + (0.72 * std::exp(-0.32 * x));
  const double ib = mu * ik;
  CHECK(r.ib_ka == doctest::Approx(ib).epsilon(1e-9));
  CHECK(r.ib_ka < r.ikss_ka);
  // method C: R_Gf = 0.05·X''d for S_rG >= 100 MVA (§6.6.1)
  const double rx_c = (0.05 * 0.2) / (0.2 * 0.4) * 0.4;
  CHECK(r.kappa == doctest::Approx(1.02 + (0.98 * std::exp(-3.0 * rx_c))));
}

TEST_CASE("short circuit: transformer K_T and the vector groups")  // NOLINT
{
  // feeder 110 kV — transformer 50 MVA 110/20 kV, x_T = 0.12 — 20 kV
  const auto make = [](const char* vg, double xn_b)
  {
    NetworkCase nc;
    nc.bus_array = {bus(1, 110.0), bus(2, 20.0)};
    nc.line_array = {line(10, 1, 2, 0.008, 0.24)};
    ShortCircuitData sc;
    sc.sc_machine_array = {feeder(1, 1, 5000.0, 0.1, 1.0)};
    sc.sc_transformer_array = {ScTransformer {.uid = 1,
                                              .name = "T",
                                              .line = 10,
                                              .sn_mva = 50.0,
                                              .xt = 0.12,
                                              .vector_group = vg,
                                              .xn_b = xn_b}};
    return std::pair {nc, sc};
  };
  const Cx zq = feeder_z(1.1, 5000.0, 0.1);
  const Cx z0q = zq.imag() * Cx {0.15, 1.0};
  const Cx zt {0.008, 0.24};
  const double kt = 0.95 * 1.1 / (1.0 + (0.6 * 0.12));  // eq. (12a)
  const double ib20 = ibase(20.0);
  const double ib110 = ibase(110.0);

  SUBCASE("K_T in the maximum case, none in the minimum case")
  {
    const auto [nc, sc] = make("Dyn5", 0.0);
    const auto m = build(nc, sc);
    CHECK(at(*m, 2, FaultType::three_phase).ikss_ka
          == doctest::Approx(1.1 / std::abs(zq + (kt * zt)) * ib20));
    const auto mm = build(nc, sc, ScOptions {.sc_case = ScCase::min});
    CHECK(at(*mm, 2, FaultType::three_phase).ikss_ka
          == doctest::Approx(1.0 / std::abs(feeder_z(1.0, 5000.0, 0.1) + zt)
                             * ib20));
  }
  SUBCASE("Dyn: earth fault on the yn side through Z_T0 only")
  {
    const auto [nc, sc] = make("Dyn5", 0.0);
    const auto m = build(nc, sc);
    const Cx z1 = zq + (kt * zt);
    const Cx z0 = kt * zt;
    CHECK(at(*m, 2, FaultType::line_to_ground).ikss_ka
          == doctest::Approx(3.3 / std::abs((2.0 * z1) + z0) * ib20));
    // the HV side sees only the feeder's zero sequence
    CHECK(at(*m, 1, FaultType::line_to_ground).ikss_ka
          == doctest::Approx(3.3 / std::abs((2.0 * zq) + z0q) * ib110));
  }
  SUBCASE("Dyn with a neutral reactor: + 3·Z_N")
  {
    const auto [nc, sc] = make("Dyn", 0.1);
    const auto m = build(nc, sc);
    const Cx z1 = zq + (kt * zt);
    const Cx z0 = (kt * zt) + Cx {0.0, 0.3};
    CHECK(at(*m, 2, FaultType::line_to_ground).ikss_ka
          == doctest::Approx(3.3 / std::abs((2.0 * z1) + z0) * ib20));
  }
  SUBCASE("YNd: no earth path on the d side; the HV side gets Z_T0 to earth")
  {
    const auto [nc, sc] = make("YNd11", 0.0);
    const auto m = build(nc, sc);
    const auto r2 = at(*m, 2, FaultType::line_to_ground);
    CHECK(r2.ikss_ka == doctest::Approx(0.0));
    CHECK(std::isinf(r2.z0_ohm.real()));
    // LLG without an earth path is a line-to-line fault
    CHECK(at(*m, 2, FaultType::line_to_line_to_ground).ikss_ka
          == doctest::Approx(at(*m, 2, FaultType::line_to_line).ikss_ka));
    const Cx z0 = 1.0 / ((1.0 / z0q) + (1.0 / (kt * zt)));
    CHECK(at(*m, 1, FaultType::line_to_ground).ikss_ka
          == doctest::Approx(3.3 / std::abs((2.0 * zq) + z0) * ib110));
  }
  SUBCASE("YNyn: series zero-sequence path")
  {
    const auto [nc, sc] = make("YNyn0", 0.0);
    const auto m = build(nc, sc);
    const Cx z1 = zq + (kt * zt);
    const Cx z0 = z0q + (kt * zt);
    CHECK(at(*m, 2, FaultType::line_to_ground).ikss_ka
          == doctest::Approx(3.3 / std::abs((2.0 * z1) + z0) * ib20));
  }
  SUBCASE("Yd: no zero-sequence path at all")
  {
    const auto [nc, sc] = make("Yd1", 0.0);
    const auto m = build(nc, sc);
    CHECK(at(*m, 2, FaultType::line_to_ground).ikss_ka == doctest::Approx(0.0));
    CHECK(at(*m, 1, FaultType::line_to_ground).ikss_ka
          == doctest::Approx(3.3 / std::abs((2.0 * zq) + z0q) * ib110));
  }
  SUBCASE("an unknown vector group is an error")
  {
    auto [nc, sc] = make("Qx", 0.0);
    CHECK_FALSE(ShortCircuitModel::build(nc, sc, nullptr, {}).has_value());
  }
}

TEST_CASE("short circuit: power-station unit without OLTC, IEC TR 60909-4")
{  // NOLINT
  // IEC TR 60909-4 §4 (pandapower test_iec60909_4 "small gen only"):
  // G2 100 MVA 10.5 kV, x''d = 0.16, p_G = 7.5 %, cos φ = 0.9; T2
  // 120/10.5 kV 100 MVA, u_k = 12 %, u_Rr = 0.5 %, no OLTC (K_SO).
  // Reference I''k: 1.9755 kA at 110 kV, 39.5042 kA at the 10 kV
  // terminals (PowerFactory, in pandapower's test).
  NetworkCase nc;
  nc.bus_array = {bus(3, 110.0), bus(20, 10.0)};
  const double zb = 10.5 * 10.5 / 100.0;  // T2 on its LV rating, Sb = 100
  const double xt = std::sqrt((0.12 * 0.12) - (0.005 * 0.005));
  const double tap = (120.0 / 10.5) / (110.0 / 10.0);
  nc.line_array = {line(1, 3, 20, 0.005 * zb, xt * zb, tap)};
  ShortCircuitData sc;
  sc.sc_transformer_array = {ScTransformer {.uid = 1,
                                            .name = "T2",
                                            .line = 1,
                                            .sn_mva = 100.0,
                                            .xt = xt,
                                            .vector_group = "Yd",
                                            .oltc = false}};
  sc.sc_machine_array = {ScMachine {.uid = 2,
                                    .name = "G2",
                                    .bus = 20,
                                    .kind = "synchronous",
                                    .sn_mva = 100.0,
                                    .un_kv = 10.5,
                                    .xdpp = 0.16,
                                    .ra = 0.005 * 100.0 / (10.5 * 10.5),
                                    .cos_phi = 0.9,
                                    .pg = 0.075,
                                    .unit_transformer = 1}};
  const auto m = build(nc, sc);
  CHECK(at(*m, 3, FaultType::three_phase).ikss_ka
        == doctest::Approx(1.9755).epsilon(2e-4));
  CHECK(at(*m, 20, FaultType::three_phase).ikss_ka
        == doctest::Approx(39.5042).epsilon(2e-4));
  CHECK(at(*m, 3, FaultType::three_phase).ip_ka
        == doctest::Approx(5.2316).epsilon(2e-3));
}

TEST_CASE("short circuit: converter current sources")  // NOLINT
{
  RadialCase rc;
  rc.sc.sc_machine_array.push_back(ScMachine {.uid = 5,
                                              .name = "PV",
                                              .bus = 2,
                                              .kind = "full_converter",
                                              .sn_mva = 50.0,
                                              .k = 1.2});
  const double ipf = 1.2 * 50.0 / (sq3 * 110.0);  // k·I_rG [kA]

  SUBCASE("IEC 60909-0:2016: I''kPF = k·I_r at the plant and upstream")
  {
    const auto m = build(rc.nc, rc.sc);
    const auto r2 = at(*m, 2, FaultType::three_phase);
    CHECK(r2.ikss_pf_ka == doctest::Approx(ipf).epsilon(1e-9));
    // radial: Z_12 = Z_11, so the whole k·I_r reaches bus 1 too
    CHECK(at(*m, 1, FaultType::three_phase).ikss_pf_ka
          == doctest::Approx(ipf).epsilon(1e-9));
    // peak: √2·(κ·I''k,volt + I''kPF)
    const double iv = r2.ikss_ka - r2.ikss_pf_ka;
    CHECK(r2.ip_ka
          == doctest::Approx(std::numbers::sqrt2 * ((r2.kappa * iv) + ipf)));
    // LG: 3·|Z1_ii|·k·I_r / |Z1 + Z2 + Z0|
    const auto g = at(*m, 2, FaultType::line_to_ground);
    const Cx z1 = r2.z1_ohm;
    const Cx z0 = g.z0_ohm;
    CHECK(
        g.ikss_pf_ka
        == doctest::Approx(3.0 * std::abs(z1) * ipf / std::abs((2.0 * z1) + z0))
               .epsilon(1e-9));
  }
  SUBCASE("off, and the minimum case: no contribution")
  {
    const auto off = build(rc.nc, rc.sc, ScOptions {.ibr = IbrMode::off});
    CHECK(at(*off, 2, FaultType::three_phase).ikss_pf_ka
          == doctest::Approx(0.0));
    const auto mn = build(rc.nc, rc.sc, ScOptions {.sc_case = ScCase::min});
    CHECK(at(*mn, 2, FaultType::three_phase).ikss_pf_ka
          == doctest::Approx(0.0));
  }
  SUBCASE("limited injection: saturated at k·I_r on a bolted fault")
  {
    const auto m =
        build(rc.nc, rc.sc, ScOptions {.ibr = IbrMode::limited_injection});
    const auto r = at(*m, 2, FaultType::three_phase);
    CHECK(r.ibr_iterations > 0);
    CHECK(r.ibr_iterations < 200);
    // 90° behind V: almost in phase with the inductive fault current
    CHECK(r.ikss_pf_ka == doctest::Approx(ipf).epsilon(0.02));
    CHECK(r.ikss_pf_ka <= ipf * (1.0 + 1e-9));
    // far away (a 10 Ω fault): ΔU small, I_q = k_dv·ΔU·I_r below k
    const auto mf = build(rc.nc,
                          rc.sc,
                          ScOptions {.ibr = IbrMode::limited_injection,
                                     .z_fault_ohm = Cx {0.0, 400.0}});
    const auto rf = at(*mf, 2, FaultType::three_phase);
    CHECK(rf.ikss_pf_ka > 0.0);
    CHECK(rf.ikss_pf_ka < ipf);
  }
}

TEST_CASE("short circuit: SCR, WSCR and CSCR")  // NOLINT
{
  NetworkCase nc;
  nc.bus_array = {bus(1, 220.0), bus(2, 220.0), bus(3, 220.0)};
  nc.line_array = {line(10, 1, 2, 0.0, 0.1), line(11, 1, 3, 0.0, 0.1)};
  ShortCircuitData sc;
  sc.sc_machine_array = {
      feeder(1, 1, 1000.0, 0.0, 1.0),
      ScMachine {.uid = 5,
                 .name = "PV2",
                 .bus = 2,
                 .kind = "full_converter",
                 .sn_mva = 100.0,
                 .p_rated_mw = 100.0},
      ScMachine {.uid = 6,
                 .name = "W3",
                 .bus = 3,
                 .kind = "full_converter",
                 .sn_mva = 50.0,
                 .p_rated_mw = 50.0},
  };
  sc.scr_group_array = {ScrGroup {.uid = 1, .name = "north", .machines = {}}};
  const auto m = build(
      nc, sc, ScOptions {.nominal = true, .escr_mode = EscrMode::at_ibr_2026});
  auto rep = m->scr();
  REQUIRE_MESSAGE(rep.has_value(), error_of(rep));
  REQUIRE(rep->pois.size() == 2);
  // plain network: Z_Q = 0.1 p.u., S''k(POI) = 100/0.2 = 500 MVA
  CHECK(rep->pois[0].s_sc_mva == doctest::Approx(500.0));
  CHECK(rep->pois[0].scr == doctest::Approx(5.0));
  CHECK(rep->pois[1].scr == doctest::Approx(10.0));
  REQUIRE(rep->groups.size() == 1);
  const auto& g = rep->groups[0];
  CHECK(g.p_mw == doctest::Approx(150.0));
  // WSCR = Σ S_i·P_i / (Σ P_i)²
  CHECK(g.wscr
        == doctest::Approx(((500.0 * 100.0) + (500.0 * 50.0)) / 22500.0));
  // CSCR: POIs tied: Z = 0.1 + 0.1/2 = 0.15 p.u. → 666.67 MVA
  CHECK(g.cs_sc_mva == doctest::Approx(100.0 / 0.15));
  CHECK(g.cscr == doctest::Approx(100.0 / 0.15 / 150.0));
  // ESCR (AT IBR 2026 Art. 4-8): Z_22 = Z_33 = 0.2, Z_23 = 0.1 p.u.,
  // IF = 0.5: K_2 = 0.5·50 = 25 MW, K_3 = 0.5·100 = 50 MW
  CHECK(rep->pois[0].k_mw == doctest::Approx(25.0));
  CHECK(rep->pois[0].escr == doctest::Approx(500.0 / 125.0));
  CHECK(rep->pois[1].k_mw == doctest::Approx(50.0));
  CHECK(rep->pois[1].escr == doctest::Approx(500.0 / 100.0));
  CHECK(rep->pois[0].compliant);
  CHECK(rep->pois[1].compliant);
  CHECK(rep->warnings.empty());
}

TEST_CASE("short circuit: ESCR, CIGRE convention by default")  // NOLINT
{
  // CIGRE convention: ESCR = (S''k - Q_sh) / P_r, P_r the
  // nominal rating; the AT IBR 2026 text S''k / (P_r + K) only on request.
  NetworkCase nc;
  nc.bus_array = {bus(1, 220.0), bus(2, 220.0), bus(3, 220.0)};
  nc.line_array = {line(10, 1, 2, 0.0, 0.1), line(11, 1, 3, 0.0, 0.1)};
  // 30 MVAr of filters at B2, a 10 MVAr reactor at B3 (at 1 p.u.)
  nc.bus_array[1].b_shunt = 30.0;
  nc.bus_array[2].b_shunt = -10.0;
  ShortCircuitData sc;
  sc.sc_machine_array = {
      feeder(1, 1, 1000.0, 0.0, 1.0),
      ScMachine {.uid = 5,
                 .name = "PV2",
                 .bus = 2,
                 .kind = "full_converter",
                 .sn_mva = 100.0,
                 .p_rated_mw = 100.0},
      ScMachine {.uid = 6,
                 .name = "W3",
                 .bus = 3,
                 .kind = "full_converter",
                 .sn_mva = 50.0,
                 .p_rated_mw = 50.0},
  };
  SUBCASE("default: CIGRE, the neighbour's K not in it")
  {
    CHECK(ScOptions {}.escr_mode == EscrMode::cigre);
    const auto m = build(nc, sc, ScOptions {.nominal = true});
    auto rep = m->scr();
    REQUIRE_MESSAGE(rep.has_value(), error_of(rep));
    CHECK(rep->escr_mode == EscrMode::cigre);
    REQUIRE(rep->pois.size() == 2);
    CHECK(rep->pois[0].q_shunt_mvar == doctest::Approx(30.0));
    CHECK(rep->pois[1].q_shunt_mvar == doctest::Approx(-10.0));
    // K still reported (25 / 50 MW), outside the CIGRE ESCR
    CHECK(rep->pois[0].k_mw == doctest::Approx(25.0));
    CHECK(rep->pois[0].escr == doctest::Approx((500.0 - 30.0) / 100.0));
    CHECK(rep->pois[1].escr == doctest::Approx((500.0 + 10.0) / 50.0));
    // the SCR keeps S''k / P_r
    CHECK(rep->pois[0].scr == doctest::Approx(5.0));
    // multi-infeed MIESCR next to it: (S''k − Q_sh) / (P + K)
    CHECK(rep->pois[0].miescr == doctest::Approx(470.0 / 125.0));
    CHECK(rep->pois[1].miescr == doctest::Approx(510.0 / 100.0));
    CHECK(rep->warnings.empty());
  }
  SUBCASE("at_ibr_2026 only when asked for: S''k / (P_r + K)")
  {
    const auto m =
        build(nc,
              sc,
              ScOptions {.nominal = true, .escr_mode = EscrMode::at_ibr_2026});
    auto rep = m->scr();
    REQUIRE_MESSAGE(rep.has_value(), error_of(rep));
    CHECK(rep->escr_mode == EscrMode::at_ibr_2026);
    CHECK(rep->pois[0].escr == doctest::Approx(500.0 / 125.0));
    CHECK(rep->pois[1].escr == doctest::Approx(500.0 / 100.0));
  }
  SUBCASE("names")
  {
    CHECK(parse_escr_mode("cigre").value_or(EscrMode::at_ibr_2026)
          == EscrMode::cigre);
    CHECK(parse_escr_mode("at_ibr_2026").value_or(EscrMode::cigre)
          == EscrMode::at_ibr_2026);
    CHECK_FALSE(parse_escr_mode("dispatched").has_value());
    CHECK(escr_mode_name(EscrMode::cigre) == "cigre");
    CHECK(escr_mode_name(EscrMode::at_ibr_2026) == "at_ibr_2026");
  }
}

TEST_CASE("short circuit: MIESCR of two plants, CIGRE TB 364")  // NOLINT
{
  // Feeder 1000 MVA at B1 (X_Q = 0.1 p.u. on 100 MVA), lines B1-B2 and
  // B1-B3 of X = 0.1 p.u.  Plain network (c = 1):
  //   Z_22 = Z_33 = 0.1 + 0.1 = 0.2 p.u., Z_23 = Z_32 = 0.1 p.u. (the
  //   shared feeder), S''k(B2) = S''k(B3) = 100 / 0.2 = 500 MVA;
  //   MIIF_23 = |Z_23| / |Z_33| = 0.5 = MIIF_32.
  // Plant A at B2: P_r = 160 MW, 30 MVAr of filters (b_shunt);
  // plant B at B3: P_r = 400 MW, no filters.
  //   B2: SCR = 500 / 160 = 3.125 (>= 3), ESCR = (500 − 30) / 160 =
  //       2.9375 (>= 1.5: compliant), K = 0.5·400 = 200 MW,
  //       MIESCR = (500 − 30) / (160 + 200) = 470 / 360 = 1.30556 < 1.5
  //       -> warning: the plain ESCR overstates the strength;
  //   B3: SCR = 500 / 400 = 1.25 (< 3: not compliant, the EMT warning),
  //       K = 0.5·160 = 80 MW, MIESCR = 500 / 480 = 1.04167 (no second
  //       warning: its ESCR already fails).
  NetworkCase nc;
  nc.bus_array = {bus(1, 220.0), bus(2, 220.0), bus(3, 220.0)};
  nc.bus_array[1].b_shunt = 30.0;
  nc.line_array = {line(10, 1, 2, 0.0, 0.1), line(11, 1, 3, 0.0, 0.1)};
  ShortCircuitData sc;
  sc.sc_machine_array = {
      feeder(1, 1, 1000.0, 0.0, 1.0),
      ScMachine {.uid = 5,
                 .name = "A",
                 .bus = 2,
                 .kind = "full_converter",
                 .sn_mva = 160.0,
                 .p_rated_mw = 160.0},
      ScMachine {.uid = 6,
                 .name = "B",
                 .bus = 3,
                 .kind = "full_converter",
                 .sn_mva = 400.0,
                 .p_rated_mw = 400.0},
  };
  const auto m = build(nc, sc, ScOptions {.nominal = true});
  auto rep = m->scr();
  REQUIRE_MESSAGE(rep.has_value(), error_of(rep));
  REQUIRE(rep->pois.size() == 2);
  const auto& a = rep->pois[0];
  const auto& b = rep->pois[1];
  CHECK(a.scr == doctest::Approx(3.125).epsilon(1e-9));
  CHECK(a.escr == doctest::Approx(2.9375).epsilon(1e-9));
  CHECK(a.k_mw == doctest::Approx(200.0).epsilon(1e-9));
  CHECK(a.miescr == doctest::Approx(470.0 / 360.0).epsilon(1e-9));
  CHECK(a.compliant);
  CHECK(b.k_mw == doctest::Approx(80.0).epsilon(1e-9));
  CHECK(b.miescr == doctest::Approx(500.0 / 480.0).epsilon(1e-9));
  CHECK_FALSE(b.compliant);
  REQUIRE(rep->warnings.size() == 2);
  const auto miescr_warnings = std::ranges::count_if(
      rep->warnings, [](const std::string& w) { return w.contains("MIESCR"); });
  CHECK(miescr_warnings == 1);
  CHECK(rep->warnings[0].find("'b2'") != std::string::npos);
  CHECK(rep->warnings[0].find("overstates") != std::string::npos);
  SUBCASE("no MIESCR warning with the limit off")
  {
    const auto off = build(
        nc, sc, ScOptions {.nominal = true, .scr_min = 0.0, .escr_min = 0.0});
    auto r = off->scr();
    REQUIRE_MESSAGE(r.has_value(), error_of(r));
    CHECK(r->warnings.empty());
    CHECK(r->pois[0].miescr == doctest::Approx(470.0 / 360.0).epsilon(1e-9));
  }
}

TEST_CASE("short circuit: ESCR of cases/smib_scr_regcc pinned")  // NOLINT
{
  // scr_2.0.json + regcc.dyn.json + regcc.sc.json: INF (GENCLS X'd =
  // 1e-4, mbase = S_b = 100 MVA, R = 0.05·X'd = 5e-6 since ra = 0 and
  // S_r >= 100 MVA), line GRID X = 0.5 to the 220 kV POI (bus 2),
  // transformer TR X = 0.1 to the LV bus of the REGC_C plant (100 MVA,
  // dispatched 80 MW).  The side-car puts the plant's POI at bus 2 with
  // P_r = 100 MW.  Plain network: c = 1, K_G = 1, no converter part.
  auto lc = gtopt::stab::test::load_case("smib_scr_regcc/scr_2.0.json",
                                         "smib_scr_regcc/regcc.dyn.json");
  auto shipped = load_short_circuit_data(
      gtopt::stab::test::case_path("smib_scr_regcc/regcc.sc.json").string());
  REQUIRE_MESSAGE(shipped.has_value(), error_of(shipped));
  const auto escr_of = [&](const ShortCircuitData& sc, EscrMode mode)
  {
    auto m = ShortCircuitModel::build(lc.net,
                                      sc,
                                      &lc.dyn,
                                      ScOptions {.nominal = true,
                                                 .scr_min = 0.0,
                                                 .escr_min = 0.0,
                                                 .escr_mode = mode});
    REQUIRE_MESSAGE(m.has_value(), error_of(m));
    auto rep = (*m)->scr();
    REQUIRE_MESSAGE(rep.has_value(), error_of(rep));
    REQUIRE(rep->pois.size() == 1);
    return rep->pois[0];
  };
  SUBCASE("as shipped: POI = the 220 kV bus, no filters")
  {
    // Z_th(POI) = 5e-6 + j(1e-4 + 0.5) = 5e-6 + j0.5001 p.u.
    // S''k = 100 / |Z_th| = 100 / 0.500100000024995 = 199.960007988 MVA
    // Q_sh = 0; P_r = 100 MW (NOT the dispatched 80 MW); K = 0
    // ESCR = MIESCR = (199.960007988 - 0) / 100 = 1.99960007988
    const auto p = escr_of(*shipped, EscrMode::cigre);
    CHECK(p.bus == 2);
    CHECK(p.p_mw == doctest::Approx(100.0).epsilon(1e-12));
    CHECK(p.q_shunt_mvar == doctest::Approx(0.0));
    CHECK(p.s_sc_mva
          == doctest::Approx(100.0 / std::hypot(5e-6, 0.5001)).epsilon(1e-9));
    CHECK(p.escr == doctest::Approx(1.9996000798840632).epsilon(1e-9));
    CHECK(p.miescr == doctest::Approx(1.9996000798840632).epsilon(1e-9));
  }
  SUBCASE("without the side-car: the plant's LV bus")
  {
    // Z_th(LV) = 5e-6 + j(1e-4 + 0.5 + 0.1) = 5e-6 + j0.6001 p.u.
    // S''k = 100 / 0.600100000020829 = 166.638893512 MVA
    // P_r = the REGC_C mbase = 100 MW: ESCR = 1.66638893512
    const auto p = escr_of(ShortCircuitData {}, EscrMode::cigre);
    CHECK(p.bus == 3);
    CHECK(p.p_mw == doctest::Approx(100.0).epsilon(1e-12));
    CHECK(p.escr == doctest::Approx(1.6663889351196288).epsilon(1e-9));
  }
  SUBCASE("20 MVAr of filters at the POI")
  {
    // b_shunt = 20 MVAr at 1 p.u. on bus 2:
    // CIGRE:        ESCR = (199.960007988 - 20) / 100 = 1.79960007988
    // at_ibr_2026:  ESCR = 199.960007988 / (100 + K = 0) = 1.99960007988
    for (auto& b : lc.net.bus_array) {
      if (b.uid == 2) {
        b.b_shunt = 20.0;
      }
    }
    const auto p = escr_of(*shipped, EscrMode::cigre);
    CHECK(p.q_shunt_mvar == doctest::Approx(20.0).epsilon(1e-12));
    CHECK(p.escr == doctest::Approx(1.7996000798840632).epsilon(1e-9));
    CHECK(escr_of(*shipped, EscrMode::at_ibr_2026).escr
          == doctest::Approx(1.9996000798840632).epsilon(1e-9));
  }
}

TEST_CASE("short circuit: ESCR of cases/at_ibr_fig2 pinned")  // NOLINT
{
  // at_ibr_fig2.json + inside.dyn.json + at_ibr_fig2.sc.json: INF
  // (GENCLS X'd = 1e-4, R = 5e-6), LINE X = 0.25 to the 220 kV PCC
  // (bus 2, the side-car's POI), TR X = 0.1 to the REGC_B plant
  // (100 MVA, 80 MW).  Z_th(PCC) = 5e-6 + j0.2501 p.u.,
  // S''k = 100 / 0.250100000049980 = 399.840063895 MVA,
  // ESCR = (399.840063895 - 0) / 100 = 3.99840063895.
  auto lc = gtopt::stab::test::load_case("at_ibr_fig2/at_ibr_fig2.json",
                                         "at_ibr_fig2/inside.dyn.json");
  auto sc = load_short_circuit_data(
      gtopt::stab::test::case_path("at_ibr_fig2/at_ibr_fig2.sc.json").string());
  REQUIRE_MESSAGE(sc.has_value(), error_of(sc));
  auto m = ShortCircuitModel::build(
      lc.net, *sc, &lc.dyn, ScOptions {.nominal = true});
  REQUIRE_MESSAGE(m.has_value(), error_of(m));
  auto rep = (*m)->scr();
  REQUIRE_MESSAGE(rep.has_value(), error_of(rep));
  REQUIRE(rep->pois.size() == 1);
  CHECK(rep->pois[0].bus == 2);
  CHECK(rep->pois[0].escr == doctest::Approx(3.9984006389450615).epsilon(1e-9));
  CHECK(rep->pois[0].compliant);
  CHECK(rep->warnings.empty());
}

TEST_CASE("short circuit: SCR / ESCR compliance (AT IBR Art. 4-8)")  // NOLINT
{
  NetworkCase nc;
  nc.bus_array = {bus(1, 220.0), bus(2, 220.0), bus(3, 220.0)};
  nc.line_array = {line(10, 1, 2, 0.0, 0.1), line(11, 1, 3, 0.0, 0.1)};
  ShortCircuitData sc;
  const auto conv = [](Uid uid, Uid b, double p)
  {
    return ScMachine {.uid = uid,
                      .name = std::format("C{}", uid),
                      .bus = b,
                      .kind = "full_converter",
                      .sn_mva = p,
                      .p_rated_mw = p};
  };
  SUBCASE("SCR below 3: warned, EMT recommended")
  {
    // S''k = 500 MVA: 200 MW -> SCR 2.5; ESCR 500 / (200 + 25) = 2.22
    sc.sc_machine_array = {
        feeder(1, 1, 1000.0, 0.0, 1.0), conv(5, 2, 200.0), conv(6, 3, 50.0)};
    const auto m =
        build(nc,
              sc,
              ScOptions {.nominal = true, .escr_mode = EscrMode::at_ibr_2026});
    auto rep = m->scr();
    REQUIRE_MESSAGE(rep.has_value(), error_of(rep));
    CHECK(rep->pois[0].scr == doctest::Approx(2.5));
    CHECK(rep->pois[0].escr == doctest::Approx(500.0 / 225.0));
    CHECK_FALSE(rep->pois[0].compliant);
    // C6: SCR 10, ESCR 500 / (50 + 0.5·200) = 3.33
    CHECK(rep->pois[1].escr == doctest::Approx(500.0 / 150.0));
    CHECK(rep->pois[1].compliant);
    REQUIRE(rep->warnings.size() == 1);
    CHECK(rep->warnings[0].find("EMT") != std::string::npos);
    CHECK(rep->warnings[0].find("Art. 4-8") != std::string::npos);
  }
  SUBCASE("SCR >= 3 but ESCR below 1.5 from the neighbour")
  {
    // 160 MW at B2: SCR 3.125; 400 MW at B3: K_2 = 200 MW,
    // ESCR_2 = 500 / 360 = 1.39
    sc.sc_machine_array = {
        feeder(1, 1, 1000.0, 0.0, 1.0), conv(5, 2, 160.0), conv(6, 3, 400.0)};
    const auto m =
        build(nc,
              sc,
              ScOptions {.nominal = true, .escr_mode = EscrMode::at_ibr_2026});
    auto rep = m->scr();
    REQUIRE_MESSAGE(rep.has_value(), error_of(rep));
    CHECK(rep->pois[0].scr == doctest::Approx(3.125));
    CHECK(rep->pois[0].k_mw == doctest::Approx(200.0));
    CHECK(rep->pois[0].escr == doctest::Approx(500.0 / 360.0));
    CHECK_FALSE(rep->pois[0].compliant);
    // B3 itself: SCR 1.25 -> also warned
    CHECK_FALSE(rep->pois[1].compliant);
    CHECK(rep->warnings.size() == 2);
  }
  SUBCASE("limits off")
  {
    sc.sc_machine_array = {
        feeder(1, 1, 1000.0, 0.0, 1.0), conv(5, 2, 400.0), conv(6, 3, 400.0)};
    const auto m = build(
        nc, sc, ScOptions {.nominal = true, .scr_min = 0.0, .escr_min = 0.0});
    auto rep = m->scr();
    REQUIRE_MESSAGE(rep.has_value(), error_of(rep));
    CHECK(rep->pois[0].compliant);
    CHECK(rep->warnings.empty());
  }
}

TEST_CASE("short circuit: islands, ties and missing data")  // NOLINT
{
  NetworkCase nc;
  nc.bus_array = {bus(1, 110.0), bus(2, 110.0), bus(3, 110.0), bus(4, 110.0)};
  // 1-2 a zero-impedance tie, 3-4 an island without a source
  nc.line_array = {line(10, 1, 2, 0.0, 0.0), line(11, 3, 4, 0.01, 0.1)};
  nc.generator_array = {
      StabGenerator {.uid = 7, .name = "G", .bus = 2, .pgen = 85.0}};
  ShortCircuitData sc;
  SUBCASE("default data with a warning; the tie makes 1 and 2 one node")
  {
    const auto m = build(nc, sc);
    CHECK_FALSE(m->warnings().empty());
    const auto r1 = at(*m, 1, FaultType::three_phase);
    const auto r2 = at(*m, 2, FaultType::three_phase);
    CHECK(r1.ikss_ka > 0.0);
    CHECK(r1.ikss_ka == doctest::Approx(r2.ikss_ka));
    CHECK(at(*m, 3, FaultType::three_phase).ikss_ka == doctest::Approx(0.0));
  }
  SUBCASE("missing = error / skip")
  {
    CHECK_FALSE(
        ShortCircuitModel::build(
            nc, sc, nullptr, ScOptions {.missing = MissingMachine::error})
            .has_value());
    const auto m = build(nc, sc, ScOptions {.missing = MissingMachine::skip});
    CHECK(at(*m, 1, FaultType::three_phase).ikss_ka == doctest::Approx(0.0));
  }
}

TEST_CASE("short circuit: side-car JSON and the command")  // NOLINT
{
  const auto d = parse_short_circuit_data(R"({
    "sc_machine_array": [{"uid": 1, "name": "Q", "bus": 1,
      "kind": "network_feeder", "s_sc_max_mva": 1000, "rx": 0.1}],
    "sc_line_array": [{"uid": 1, "name": "l", "line": 10, "x0": 0.15}]
  })");
  REQUIRE_MESSAGE(d.has_value(), error_of(d));
  CHECK(d->sc_machine_array.size() == 1);
  CHECK(d->sc_line_array[0].x0.value_or(0.0) == doctest::Approx(0.15));
  CHECK_FALSE(parse_short_circuit_data(R"({"sc_machine_array": [{"uid": 1}]})")
                  .has_value());
  CHECK_FALSE(short_circuit_command({"--case", "x.json"}).has_value());
  const auto bad = short_circuit_command({"--short-circuit", "--fault", "4ph"});
  REQUIRE(bad.has_value());
  CHECK((bad && bad->exit_code == 2));
}

TEST_CASE("sequence networks: the reusable fault-point model")  // NOLINT
{
  // two sources (a feeder and a machine) joined by a 2-line path, so a
  // line point sees both ends
  NetworkCase nc;
  nc.bus_array = {bus(1, 220.0), bus(2, 220.0), bus(3, 220.0)};
  nc.line_array = {line(10, 1, 2, 0.01, 0.08), line(11, 2, 3, 0.02, 0.12)};
  ShortCircuitData sc;
  sc.sc_machine_array = {
      feeder(1, 1, 3000.0, 0.1, 2.0),
      ScMachine {.uid = 2,
                 .name = "G",
                 .bus = 3,
                 .kind = "synchronous",
                 .sn_mva = 200.0,
                 .xdpp = 0.18,
                 .ra = 0.004,
                 .x2 = 0.2,
                 .x0 = 0.08,
                 .xn = 0.05},
  };
  auto built = build_sequence_networks(nc, sc, nullptr);
  REQUIRE_MESSAGE(built.has_value(), error_of(built));
  const auto& m = **built;

  SUBCASE("a line point equals the network with the line split there")
  {
    for (const double alpha : {0.0, 0.3, 0.75, 1.0}) {
      auto zp = m.sequence_impedance_on_line(11, alpha);
      REQUIRE_MESSAGE(zp.has_value(), error_of(zp));
      // the same point as an explicit bus 99
      NetworkCase split = nc;
      split.bus_array.push_back(bus(99, 220.0));
      split.line_array.pop_back();
      const double u = 1.0 - alpha;
      const double ea = std::max(alpha, 1e-12);
      const double eu = std::max(u, 1e-12);
      split.line_array.push_back(line(12, 2, 99, 0.02 * ea, 0.12 * ea));
      split.line_array.push_back(line(13, 99, 3, 0.02 * eu, 0.12 * eu));
      ShortCircuitData sc2 = sc;
      sc2.sc_line_array = {ScLine {.uid = 1,
                                   .name = "a",
                                   .line = 12,
                                   .r0 = 0.06 * ea,
                                   .x0 = 0.36 * ea},
                           ScLine {.uid = 2,
                                   .name = "b",
                                   .line = 13,
                                   .r0 = 0.06 * eu,
                                   .x0 = 0.36 * eu}};
      auto ms = build_sequence_networks(split, sc2, nullptr);
      REQUIRE_MESSAGE(ms.has_value(), error_of(ms));
      auto zs = (*ms)->sequence_impedance(99);
      REQUIRE_MESSAGE(zs.has_value(), error_of(zs));
      CHECK(std::abs(zp->z1 - zs->z1) < 1e-9);
      CHECK(std::abs(zp->z2 - zs->z2) < 1e-9);
      CHECK(zp->earth);
      CHECK(std::abs(zp->z0 - zs->z0) < 1e-9);
    }
  }
  SUBCASE("the fault shunt reproduces the fault currents")
  {
    auto z = m.sequence_impedance(2);
    REQUIRE_MESSAGE(z.has_value(), error_of(z));
    CHECK(std::abs(z->z2 - z->z1) > 1e-6);  // the machine's X2 != X''d
    const auto ib = ibase(220.0);
    struct FaultCase
    {
      FaultType f;
      double factor;  // phase current per |I1|
    };
    const std::array cases {
        FaultCase {.f = FaultType::line_to_line, .factor = sq3},
        FaultCase {.f = FaultType::line_to_ground, .factor = 3.0},
    };
    for (const auto& c : cases) {
      // I1 = 1 / (Z1 + Z_shunt) on the positive-sequence network
      const Cx zsh = fault_shunt_impedance(c.f, *z);
      const double i1 = 1.0 / std::abs(z->z1 + zsh);
      CHECK(at(m, 2, c.f).ikss_ka == doctest::Approx(c.factor * i1 * ib));
    }
    CHECK(fault_shunt_impedance(FaultType::three_phase, *z) == Cx {});
    const Cx zll = fault_shunt_impedance(FaultType::line_to_line_to_ground, *z);
    CHECK(std::abs(zll - (z->z2 * z->z0 / (z->z2 + z->z0))) < 1e-12);
    SequenceImpedance no_earth = *z;
    no_earth.earth = false;
    CHECK(std::isinf(
        fault_shunt_impedance(FaultType::line_to_ground, no_earth).real()));
  }
  SUBCASE("the sequence matrices are the plain physical model")
  {
    const auto y2 = m.sequence_matrix(2);
    CHECK(y2.nodes == 3);
    CHECK(y2.node_of_bus.size() == 3);
    // the machine's negative-sequence shunt 1/(r + j·x2) on Sb = 100
    Cx shunt {};
    for (const auto& e : y2.entries) {
      if (e.i == 2 && e.j == 2) {
        shunt += e.y;
      }
    }
    const Cx yl = 1.0 / Cx {0.02, 0.12};
    const Cx yg = 1.0 / (Cx {0.004, 0.2} * 0.5);
    CHECK(std::abs(shunt - (yl + yg)) < 1e-9);
    CHECK(m.sequence_impedance_on_line(12345, 0.5).has_value() == false);
  }
}

TEST_CASE("short circuit: a unit out of service = the unit removed")  // NOLINT
{
  // G7 with side-car data, G8 with default data; both out of service
  // (active = false, out_of_service.hpp) give no fault current: the same
  // results, bit for bit, as the case without them
  NetworkCase nc;
  nc.bus_array = {bus(1, 110.0), bus(2, 110.0), bus(3, 110.0)};
  nc.line_array = {line(10, 1, 2, 0.01, 0.05), line(11, 2, 3, 0.02, 0.08)};
  nc.generator_array = {
      StabGenerator {
          .uid = 7, .name = "G7", .active = false, .bus = 2, .pgen = 120.0},
      StabGenerator {
          .uid = 8, .name = "G8", .active = false, .bus = 3, .pgen = 60.0},
  };
  ShortCircuitData sc;
  sc.sc_machine_array = {
      feeder(1, 1, 1000.0, 0.1, 3.0),
      ScMachine {
          .uid = 2,
          .name = "M7",
          .generator = 7,
          .kind = "synchronous",
          .sn_mva = 200.0,
          .xdpp = 0.15,
          .x0 = 0.08,
      },
  };
  const ScOptions o {.missing = MissingMachine::default_data};

  NetworkCase removed = nc;
  removed.generator_array.clear();
  ShortCircuitData sc_removed;
  sc_removed.sc_machine_array = {sc.sc_machine_array[0]};

  NetworkCase in = nc;
  for (auto& g : in.generator_array) {
    g.active = true;
  }

  const auto m_out = build(nc, sc, o);
  const auto m_removed = build(removed, sc_removed, o);
  const auto m_in = build(in, sc, o);
  for (const int b : {1, 2, 3}) {
    for (const auto f :
         {
             FaultType::three_phase,
             FaultType::line_to_line,
             FaultType::line_to_ground,
             FaultType::line_to_line_to_ground,
         })
    {
      CAPTURE(b);
      CAPTURE(static_cast<int>(f));
      const auto r_out = at(*m_out, b, f);
      const auto r_rem = at(*m_removed, b, f);
      CHECK(r_out.ikss_ka == r_rem.ikss_ka);
      CHECK(r_out.ike_ka == r_rem.ike_ka);
      CHECK(r_out.ip_ka == r_rem.ip_ka);
      CHECK(r_out.ib_ka == r_rem.ib_ka);
      CHECK(r_out.ith_ka == r_rem.ith_ka);
      CHECK(r_out.skss_mva == r_rem.skss_mva);
      CHECK(r_out.kappa == r_rem.kappa);
      // in service, the two units add fault current
      CHECK(at(*m_in, b, f).ikss_ka > r_out.ikss_ka);
    }
  }
}
