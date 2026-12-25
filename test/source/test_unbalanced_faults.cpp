// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * Unbalanced faults and open poles in the positive-sequence RMS engine
 * (docs/fallas-desbalanceadas.md):
 *  - tier 1: the split-branch blocks of a line fault against the
 *    explicitly split three-node network; the open-pole impedance of
 *    the sequence networks against its formula and against a
 *    phase-domain (abc) solution of a two-source system; the events'
 *    validation;
 *  - tier 2: line_fault against the network with an explicit node,
 *    pole_open / pole_close restoring the branch;
 *  - tier 3: the A&F 9-bus with a 1F-T / 2F-T / 2F at bus 7 against an
 *    independent dense Z-bus + Kron-reduced RK4 reference (the CCT of
 *    each fault type), and Kundur's two areas with single-pole tripping
 *    and reclosing against the three-pole case.
 */
#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <format>
#include <limits>
#include <memory>
#include <numbers>
#include <print>
#include <string>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt/ac_power_flow.hpp>
#include <gtopt_stability/models/network_dae.hpp>
#include <gtopt_stability/short_circuit.hpp>
#include <gtopt_stability/simulation.hpp>
#include <gtopt_stability/validate_case.hpp>

#include "error_of.hpp"
#include "ieee9_kron.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::case_path;
using gtopt::stab::test::error_of;
using gtopt::stab::test::load_case;

namespace
{

using Cx = std::complex<double>;
using CMat = std::vector<std::vector<Cx>>;

CMat zeros(std::size_t n)
{
  return {n, std::vector<Cx>(n)};
}

/// Dense complex inverse (Gauss-Jordan, partial pivoting).
CMat inverse(CMat a)
{
  const auto n = a.size();
  CMat r = zeros(n);
  for (std::size_t i = 0; i < n; ++i) {
    r[i][i] = 1.0;
  }
  for (std::size_t c = 0; c < n; ++c) {
    std::size_t p = c;
    for (std::size_t i = c + 1; i < n; ++i) {
      if (std::abs(a[i][c]) > std::abs(a[p][c])) {
        p = i;
      }
    }
    std::swap(a[c], a[p]);
    std::swap(r[c], r[p]);
    const Cx d = a[c][c];
    for (std::size_t j = 0; j < n; ++j) {
      a[c][j] /= d;
      r[c][j] /= d;
    }
    for (std::size_t i = 0; i < n; ++i) {
      if (i == c) {
        continue;
      }
      const Cx f = a[i][c];
      for (std::size_t j = 0; j < n; ++j) {
        a[i][j] -= f * a[c][j];
        r[i][j] -= f * r[c][j];
      }
    }
  }
  return r;
}

std::vector<Cx> solve(const CMat& a, const std::vector<Cx>& b)
{
  const auto ai = inverse(a);
  std::vector<Cx> x(b.size());
  for (std::size_t i = 0; i < b.size(); ++i) {
    for (std::size_t j = 0; j < b.size(); ++j) {
      x[i] += ai[i][j] * b[j];
    }
  }
  return x;
}

void stamp_series(CMat& y, std::size_t a, std::size_t b, Cx ys)
{
  y[a][a] += ys;
  y[b][b] += ys;
  y[a][b] -= ys;
  y[b][a] -= ys;
}

/// The symmetrical-component matrix A (abc = A · 012) and its inverse.
const std::array<std::array<Cx, 3>, 3>& fortescue()
{
  static const auto m = []
  {
    const Cx a = std::polar(1.0, 2.0 * std::numbers::pi / 3.0);
    return std::array<std::array<Cx, 3>, 3> {{
        {Cx {1.0}, Cx {1.0}, Cx {1.0}},
        {Cx {1.0}, a * a, a},
        {Cx {1.0}, a, a * a},
    }};
  }();
  return m;
}

/// Phase matrix A·diag(z0, z1, z2)·A⁻¹ of a balanced element.
std::array<std::array<Cx, 3>, 3> phase_matrix(Cx z0, Cx z1, Cx z2)
{
  const auto& a = fortescue();
  const std::array<Cx, 3> d {z0, z1, z2};
  std::array<std::array<Cx, 3>, 3> out {};
  for (std::size_t i = 0; i < 3; ++i) {
    for (std::size_t j = 0; j < 3; ++j) {
      Cx s {};
      for (std::size_t k = 0; k < 3; ++k) {
        // A⁻¹ = conj(A)ᵀ/3
        s += a[i][k] * d[k] * std::conj(a[j][k]) / 3.0;
      }
      out[i][j] = s;
    }
  }
  return out;
}

StabBus sbus(int uid, const char* type = nullptr)
{
  StabBus b {.uid = uid, .name = std::format("b{}", uid)};
  if (type != nullptr) {
    b.type = type;
  }
  return b;
}

StabLine sline(int uid, int a, int b, double r, double x, double bc = 0.0)
{
  return StabLine {
      .uid = uid,
      .name = std::format("l{}", uid),
      .bus_a = a,
      .bus_b = b,
      .r = r,
      .x = x,
      .b = bc,
  };
}

/// IEEE 9 (A&F) sequence data of cases/anderson_ieee9_unbalanced.
std::shared_ptr<const ShortCircuitData> ieee9_sequence_data()
{
  auto d = load_short_circuit_data(
      case_path("anderson_ieee9_unbalanced/ieee9.sc.json").string());
  REQUIRE_MESSAGE(d.has_value(), error_of(d));
  return std::make_shared<const ShortCircuitData>(std::move(*d));
}

/// Z2 and Z0 at bus @p bus_uid of the A&F 9-bus, independently: the
/// negative sequence is the positive-sequence network (lines with
/// charging, loads at their load-flow admittance) with each machine's
/// X2 = X'd; the zero sequence holds the lines with Z0 = 3·Z1 and the
/// Δ–YN step-up transformers (lines 1-3) as shunts at their HV bus.
std::pair<Cx, Cx> ieee9_z2_z0(const gtopt::stab::test::LoadedCase& c,
                              const LoadFlowPoint& lf,
                              int bus_uid)
{
  const double sb = c.net.options.sbase();
  const auto n = c.net.bus_array.size();
  CMat y2 = zeros(n);
  CMat y0 = zeros(n);
  for (const auto& l : c.net.line_array) {
    const auto a = static_cast<std::size_t>(l.bus_a) - 1;
    const auto b = static_cast<std::size_t>(l.bus_b) - 1;
    const Cx ys = 1.0 / Cx {l.r, l.x};
    stamp_series(y2, a, b, ys);
    const Cx yc {0.0, l.b.value_or(0.0) / 2.0};
    y2[a][a] += yc;
    y2[b][b] += yc;
    if (l.uid <= 3) {
      y0[b][b] += ys;  // the earthed HV star closed by the delta
    } else {
      stamp_series(y0, a, b, 1.0 / Cx {3.0 * l.r, 3.0 * l.x});
    }
  }
  for (const auto& d : c.net.demand_array) {
    const auto k = static_cast<std::size_t>(d.bus) - 1;
    y2[k][k] += std::conj(Cx {d.p, d.q} / sb) / std::norm(lf.v[k]);
  }
  for (std::size_t g = 0; g < 3; ++g) {
    y2[g][g] += 1.0 / Cx {0.0, c.dyn.gencls_array[g].xdp};
  }
  // the generator buses have no zero-sequence path: leave them out
  CMat y0h = zeros(n - 3);
  for (std::size_t i = 3; i < n; ++i) {
    for (std::size_t j = 3; j < n; ++j) {
      y0h[i - 3][j - 3] = y0[i][j];
    }
  }
  const auto k = static_cast<std::size_t>(bus_uid) - 1;
  return {inverse(y2)[k][k], inverse(y0h)[k - 3][k - 3]};
}

SimulationOptions bdf_opts(double t_end)
{
  SimulationOptions o;
  o.solver = "bdf";
  o.t_end = t_end;
  o.output_dt = 0.005;
  o.dae.rtol = 1e-6;
  o.dae.atol = 1e-8;
  o.dae.h_max = 0.05;
  return o;
}

Event ev(int uid, double t, const char* type)
{
  return Event {
      .uid = uid, .name = std::format("e{}", uid), .time = t, .type = type};
}

/// max |δ2 − δ1|, |δ3 − δ1| of a run [rad] (+inf on a failed run).
double max_swing(const Trajectory& tr)
{
  const int c1 = tr.column("G1.delta");
  const int c2 = tr.column("G2.delta");
  const int c3 = tr.column("G3.delta");
  double m = 0.0;
  for (const auto& z : tr.z) {
    const double d1 = z[static_cast<std::size_t>(c1)];
    m = std::max({m,
                  std::abs(z[static_cast<std::size_t>(c2)] - d1),
                  std::abs(z[static_cast<std::size_t>(c3)] - d1)});
  }
  return m;
}

}  // namespace

TEST_CASE("split_branch_blocks: the π itself without fault")  // NOLINT
{
  const auto pi = gtopt::acpf::branch_blocks(gtopt::acpf::Branch {
      .from = 0,
      .to = 1,
      .r = 0.01,
      .x = 0.1,
      .tap = 1.05,
      .b = 0.2,
      .shift = 0.1,
  });
  for (const double alpha : {0.0, 0.3, 1.0}) {
    const auto y = split_branch_blocks(pi, alpha, Cx {});
    CHECK(std::abs(y[0] - pi.yff) < 1e-12);
    CHECK(std::abs(y[1] - pi.yft) < 1e-12);
    CHECK(std::abs(y[2] - pi.ytf) < 1e-12);
    CHECK(std::abs(y[3] - pi.ytt) < 1e-12);
  }
}

TEST_CASE("split_branch_blocks equals the explicitly split network")  // NOLINT
{
  // series side of the tap: f' -- α·z -- p -- (1−α)·z -- t, the charging
  // b/2 at f' and t, a fault shunt y_p at p; the tap t·e^{jθ} at f.  The
  // two-port of the explicit network (p eliminated by a dense Schur
  // complement) must equal the Kron form of the engine.
  const double r = 0.02;
  const double x = 0.25;
  const double bc = 0.3;
  const double tap = 0.97;
  const double shift = -0.05;
  const auto pi = gtopt::acpf::branch_blocks(gtopt::acpf::Branch {
      .r = r,
      .x = x,
      .tap = tap,
      .b = bc,
      .shift = shift,
  });
  const Cx t = std::polar(tap, shift);
  const Cx z {r, x};
  for (const double alpha : {0.0, 0.25, 0.5, 0.9, 1.0}) {
    for (const Cx yp : {Cx {0.0, 0.0}, Cx {2.0, -8.0}, Cx {1e6, 0.0}}) {
      for (const Cx ze : {Cx {}, Cx {0.05, 0.4}}) {
        // nodes 0 = f', 1 = t, 2 = p
        const Cx za = (alpha * z) + ze;
        const Cx zb = (1.0 - alpha) * z;
        std::array<std::array<Cx, 2>, 2> red {};
        if (std::abs(za) < 1e-15 || std::abs(zb) < 1e-15) {
          // a zero segment: p IS that end (merged, exact).  A large
          // "short" admittance instead (1e12) cancels catastrophically
          // in the Schur complement (|error| ~ 1e12 · eps ~ 1e-4 p.u.)
          const bool at_from = std::abs(za) < 1e-15;
          const Cx ys = 1.0 / (at_from ? zb : za);
          red = {{{ys, -ys}, {-ys, ys}}};
          red[at_from ? 0 : 1][at_from ? 0 : 1] += yp;
        } else {
          CMat y = zeros(3);
          stamp_series(y, 0, 2, 1.0 / za);
          stamp_series(y, 2, 1, 1.0 / zb);
          y[2][2] += yp;
          // Schur complement on node 2
          for (std::size_t i = 0; i < 2; ++i) {
            for (std::size_t j = 0; j < 2; ++j) {
              red[i][j] = y[i][j] - (y[i][2] * y[2][j] / y[2][2]);
            }
          }
        }
        red[0][0] += Cx {0.0, bc / 2.0};
        red[1][1] += Cx {0.0, bc / 2.0};
        const std::array<Cx, 4> want {
            red[0][0] / std::norm(t),
            red[0][1] / std::conj(t),
            red[1][0] / t,
            red[1][1],
        };
        const auto got = split_branch_blocks(pi, alpha, yp, ze);
        for (std::size_t k = 0; k < 4; ++k) {
          CHECK_MESSAGE(std::abs(got[k] - want[k])
                            < 1e-10 * std::max(1.0, std::abs(want[k])),
                        std::format("alpha {} block {}", alpha, k));
        }
      }
    }
  }
  SUBCASE("an infinite series impedance opens the from side")
  {
    const Cx inf {std::numeric_limits<double>::infinity(), 0.0};
    const auto y = split_branch_blocks(pi, 0.0, Cx {}, inf);
    CHECK(std::abs(y[1]) == 0.0);
    CHECK(std::abs(y[2]) == 0.0);
    CHECK(std::abs(y[0] - (Cx {0.0, bc / 2.0} / (tap * tap))) < 1e-12);
    CHECK(std::abs(y[3] - Cx {0.0, bc / 2.0}) < 1e-12);
  }
}

TEST_CASE("open-pole impedance: formula and phase-domain solution")  // NOLINT
{
  // Two sources (earthed machines at buses 1 and 2) and two parallel
  // lines 1-2; one pole of line 10 open at both ends.
  const Cx zs1 {0.0, 0.2};  // X''d (not used by the open pole)
  const Cx zs2 {0.0, 0.18};  // X2
  const Cx zs0 {0.0, 0.08};  // X0, solidly earthed star
  const Cx zl1 {0.02, 0.3};
  const Cx zl0 {0.06, 0.9};
  NetworkCase nc;
  nc.options.s_base = 100.0;
  nc.bus_array = {sbus(1, "slack"), sbus(2)};
  nc.line_array = {sline(10, 1, 2, zl1.real(), zl1.imag()),
                   sline(11, 1, 2, zl1.real(), zl1.imag())};
  nc.generator_array = {
      StabGenerator {.uid = 1, .name = "g1", .bus = 1, .pgen = 0.0},
      StabGenerator {.uid = 2, .name = "g2", .bus = 2, .pgen = 0.0},
  };
  ShortCircuitData sc;
  for (const int g : {1, 2}) {
    sc.sc_machine_array.push_back(ScMachine {
        .uid = g,
        .name = std::format("m{}", g),
        .generator = g,
        .kind = "synchronous",
        .sn_mva = 100.0,
        .xdpp = zs1.imag(),
        .ra = 0.0,
        .x2 = zs2.imag(),
        .x0 = zs0.imag(),
        .rn = 0.0,
    });
  }
  sc.sc_line_array = {
      ScLine {.uid = 1,
              .name = "a",
              .line = 10,
              .r0 = zl0.real(),
              .x0 = zl0.imag()},
      ScLine {.uid = 2,
              .name = "b",
              .line = 11,
              .r0 = zl0.real(),
              .x0 = zl0.imag()},
  };
  auto m = build_sequence_networks(nc, sc, nullptr);
  REQUIRE_MESSAGE(m.has_value(), error_of(m));
  auto zo = (*m)->open_pole_impedance(10, 1);
  REQUIRE_MESSAGE(zo.has_value(), error_of(zo));
  // by hand: across the opening, the line plus (the other line ∥ the
  // two machines in series through earth)
  const auto par = [](Cx a, Cx b) { return a * b / (a + b); };
  const Cx z2p = zl1 + par(zl1, 2.0 * zs2);
  const Cx z0p = zl0 + par(zl0, 2.0 * zs0);
  CHECK(std::abs(*zo - par(z2p, z0p)) < 1e-9);
  auto zo2 = (*m)->open_pole_impedance(10, 2);
  REQUIRE_MESSAGE(zo2.has_value(), error_of(zo2));
  CHECK(std::abs(*zo2 - (z2p + z0p)) < 1e-9);
  CHECK_FALSE((*m)->open_pole_impedance(10, 3).has_value());
  CHECK_FALSE((*m)->open_pole_impedance(99, 1).has_value());

  SUBCASE("the positive-sequence equivalent matches the abc network")
  {
    // phase domain: nodes 1a,1b,1c,2a,2b,2c; the sources are balanced
    // positive-sequence EMFs behind the machines' phase matrices
    const Cx e1 = std::polar(1.05, 0.0);
    const Cx e2 = std::polar(1.0, -0.35);
    const auto zm = phase_matrix(zs0, zs1, zs2);
    const auto zl = phase_matrix(zl0, zl1, zl1);
    // inverse of a 3x3 via the dense helper
    const auto inv3 = [](const std::array<std::array<Cx, 3>, 3>& a)
    {
      CMat c = zeros(3);
      for (std::size_t i = 0; i < 3; ++i) {
        for (std::size_t j = 0; j < 3; ++j) {
          c[i][j] = a[i][j];
        }
      }
      return inverse(c);
    };
    const auto ym = inv3(zm);
    const auto yl = inv3(zl);
    // the line with phase a open: the b,c block of its Z inverted
    CMat zbc = zeros(2);
    for (std::size_t i = 0; i < 2; ++i) {
      for (std::size_t j = 0; j < 2; ++j) {
        zbc[i][j] = zl[i + 1][j + 1];
      }
    }
    const auto ybc = inverse(zbc);
    CMat y = zeros(6);
    std::vector<Cx> inj(6);
    const auto& a = fortescue();
    for (std::size_t i = 0; i < 3; ++i) {
      for (std::size_t j = 0; j < 3; ++j) {
        y[i][j] += ym[i][j];
        y[i + 3][j + 3] += ym[i][j];
        // the healthy line
        y[i][j] += yl[i][j];
        y[i + 3][j + 3] += yl[i][j];
        y[i][j + 3] -= yl[i][j];
        y[i + 3][j] -= yl[i][j];
      }
    }
    for (std::size_t i = 0; i < 2; ++i) {
      for (std::size_t j = 0; j < 2; ++j) {
        y[i + 1][j + 1] += ybc[i][j];
        y[i + 4][j + 4] += ybc[i][j];
        y[i + 1][j + 4] -= ybc[i][j];
        y[i + 4][j + 1] -= ybc[i][j];
      }
    }
    // Norton injections Y_m·E_abc (E_abc = A·(0, E, 0))
    for (std::size_t i = 0; i < 3; ++i) {
      for (std::size_t j = 0; j < 3; ++j) {
        inj[i] += ym[i][j] * a[j][1] * e1;
        inj[i + 3] += ym[i][j] * a[j][1] * e2;
      }
    }
    const auto v = solve(y, inj);
    // positive-sequence voltage of bus 1: (1/3)(Va + a·Vb + a²·Vc)
    const Cx v1_abc =
        (v[0] + (a[2][1] * v[1]) + (a[1][1] * v[2])) / 3.0;  // a[2][1]=a
    // positive sequence: the machines' Z1 behind E, the healthy line,
    // and the open line as z1 + Z_open
    CMat y1 = zeros(2);
    y1[0][0] += 1.0 / zs1;
    y1[1][1] += 1.0 / zs1;
    stamp_series(y1, 0, 1, 1.0 / zl1);
    stamp_series(y1, 0, 1, 1.0 / (zl1 + *zo));
    const auto v1 = solve(y1, {e1 / zs1, e2 / zs1});
    CHECK(std::abs(v1[0] - v1_abc) < 1e-10);
  }
}

TEST_CASE("Unbalanced events: validation and JSON")  // NOLINT
{
  auto c =
      load_case("ieee9_classical/ieee9.json", "ieee9_classical/ieee9.dyn.json");
  SUBCASE("fault_type round-trips through the dyn JSON")
  {
    auto d = parse_dynamic_system(R"({"event_array": [
      {"uid": 1, "name": "f", "time": 0.1, "type": "line_fault", "line": 6,
       "fraction": 0.25, "fault_type": "1ph", "r": 0.01}]})");
    REQUIRE_MESSAGE(d.has_value(), error_of(d));
    REQUIRE(d->event_array.size() == 1);
    CHECK(d->event_array[0].fault_type.value_or("") == "1ph");
    CHECK(d->event_array[0].fraction.value_or(0.0) == doctest::Approx(0.25));
  }
  const auto errors = [&](std::vector<Event> events)
  {
    c.dyn.event_array = std::move(events);
    const auto r = validate_case(c.net, c.dyn);
    return r.ok() ? std::string {} : error_text(r);
  };
  {
    auto e = ev(1, 0.1, "bus_fault");
    e.bus = 7;
    e.fault_type = "1ph";
    e.r = 0.0;
    CHECK(errors({e}).empty());
    e.fault_type = "phase_to_moon";
    CHECK(errors({e}).contains("enum.fault_type"));
    e.fault_type = "1ph";
    e.g = 10.0;
    CHECK(errors({e}).contains("event.admittance"));
  }
  {
    auto e = ev(1, 0.1, "line_fault");
    e.line = 6;
    e.fault_type = "2phg";
    auto clr = ev(2, 0.2, "clear_fault");
    clr.line = 6;
    CHECK(errors({e, clr}).empty());
    e.fraction = 1.5;
    CHECK(errors({e}).contains("range.fraction"));
    e.fraction = 0.5;
    e.line = 99;
    CHECK(errors({e}).contains("ref.line"));
  }
  {
    auto o = ev(1, 0.1, "pole_open");
    o.line = 6;
    auto cl = ev(2, 0.6, "pole_close");
    cl.line = 6;
    CHECK(errors({o, cl}).empty());
  }
}

TEST_CASE("Unbalanced events need the sequence networks")  // NOLINT
{
  auto c =
      load_case("ieee9_classical/ieee9.json", "ieee9_classical/ieee9.dyn.json");
  c.dyn.event_array.clear();
  auto sim = Simulation::build(c.net, c.dyn);
  REQUIRE_MESSAGE(sim.has_value(), error_of(sim));
  auto e = ev(1, 0.1, "bus_fault");
  e.bus = 7;
  e.fault_type = "1ph";
  (*sim)->set_extra_events({e});
  Trajectory tr;
  auto r = (*sim)->run(bdf_opts(0.2), tr);
  REQUIRE_FALSE(r.has_value());
  CHECK(r.error().contains("sequence networks"));
  SUBCASE("a 3ph with a fault impedance needs none")
  {
    REQUIRE(sim->get()->reset().has_value());
    e.fault_type = "3ph";
    e.x = 0.01;
    (*sim)->set_extra_events({e});
    auto r3 = (*sim)->run(bdf_opts(0.2), tr);
    CHECK_MESSAGE(r3.has_value(), error_of(r3));
  }
}

TEST_CASE("IEEE 9 unbalanced faults vs Kron-reduced RK4")  // NOLINT
{
  // A&F 9-bus classical: a fault of each type at bus 7 at t = 1 s,
  // cleared at 1.083 s by opening line 5-7.  The reference builds Z2 and
  // Z0 from dense matrices and integrates the Kron-reduced swing
  // equations (ieee9_kron.hpp) with the fault shunt 1/Z_Δ.
  auto c =
      load_case("ieee9_classical/ieee9.json", "ieee9_classical/ieee9.dyn.json");
  auto lf = solve_load_flow(c.net);
  REQUIRE_MESSAGE(lf.has_value(), error_of(lf));
  const auto [z2, z0] = ieee9_z2_z0(c, *lf, 7);
  // the published-data independent values (reference/ieee9_unbalanced_ref.py)
  CHECK(std::abs(z2 - Cx {0.013958, 0.091777}) < 2e-6);
  CHECK(std::abs(z0 - Cx {0.001048, 0.052775}) < 2e-6);
  const auto data = ieee9_sequence_data();
  {
    // the IEC networks (no loads, no charging) against pandapower 3.5
    // (reference/pp_ieee9_z2z0.py, minimum case, c = 1): bus 7
    auto m = build_sequence_networks(c.net, *data, &c.dyn);
    REQUIRE_MESSAGE(m.has_value(), error_of(m));
    auto z = (*m)->sequence_impedance(7);
    REQUIRE_MESSAGE(z.has_value(), error_of(z));
    CHECK(std::abs(z->z2 - Cx {0.003833, 0.092775}) < 2e-6);
    CHECK(std::abs(z->z0 - Cx {0.001048, 0.052775}) < 2e-6);
  }
  {
    // the engine's sequence networks (with the loads and charging the
    // RMS engine adds) see the same Thévenin impedances
    std::vector<Cx> y2(c.net.bus_array.size());
    for (const auto& d : c.net.demand_array) {
      const auto k = static_cast<std::size_t>(d.bus) - 1;
      y2[k] += std::conj(Cx {d.p, d.q} / 100.0) / std::norm(lf->v[k]);
    }
    for (const auto& l : c.net.line_array) {
      y2[static_cast<std::size_t>(l.bus_a) - 1] +=
          Cx {0.0, l.b.value_or(0.0) / 2.0};
      y2[static_cast<std::size_t>(l.bus_b) - 1] +=
          Cx {0.0, l.b.value_or(0.0) / 2.0};
    }
    auto m = build_sequence_networks(c.net, *data, &c.dyn, y2);
    REQUIRE_MESSAGE(m.has_value(), error_of(m));
    auto z = (*m)->sequence_impedance(7);
    REQUIRE_MESSAGE(z.has_value(), error_of(z));
    CHECK(std::abs(z->z2 - z2) < 1e-9);
    REQUIRE(z->earth);
    CHECK(std::abs(z->z0 - z0) < 1e-9);
  }
  struct Kind
  {
    const char* name;
    FaultType type;
  };
  for (const auto& [name, type] :
       std::array {
           Kind {.name = "1ph", .type = FaultType::line_to_ground},
           Kind {.name = "2phg", .type = FaultType::line_to_line_to_ground},
           Kind {.name = "2ph", .type = FaultType::line_to_line}})
  {
    CAPTURE(name);
    const SequenceImpedance si {
        .z2 = z2, .z0 = z0, .earth = true, .live = true};
    const Cx yf = 1.0 / fault_shunt_impedance(type, si);
    const auto kron = gtopt::stab::test::Ieee9Kron::build(c, *lf, 7, yf, 6);
    std::vector<std::pair<double, double>> ref21;
    std::vector<std::pair<double, double>> ref31;
    kron.simulate(1.0,
                  1.083,
                  3.0,
                  1e-4,
                  50,
                  [&](double t, std::span<const double> d)
                  {
                    ref21.emplace_back(t, d[1] - d[0]);
                    ref31.emplace_back(t, d[2] - d[0]);
                  });
    auto f = ev(1, 1.0, "bus_fault");
    f.bus = 7;
    f.fault_type = name;
    auto clr = ev(2, 1.083, "clear_fault");
    clr.bus = 7;
    auto trip = ev(3, 1.083, "line_trip");
    trip.line = 6;
    c.dyn.event_array = {f, clr, trip};
    BuildOptions bo;
    bo.unbalanced.sequence_data = data;
    auto sim = Simulation::build(c.net, c.dyn, bo);
    REQUIRE_MESSAGE(sim.has_value(), error_of(sim));
    Trajectory tr;
    auto rep = (*sim)->run(bdf_opts(3.0), tr);
    REQUIRE_MESSAGE(rep.has_value(), error_of(rep));
    const int c1 = tr.column("G1.delta");
    const int c2 = tr.column("G2.delta");
    const int c3 = tr.column("G3.delta");
    const auto e21 = gtopt::stab::test::compare(
        ref21,
        [&](double tq) { return tr.at(c2, tq) - tr.at(c1, tq); },
        0.0,
        3.0);
    const auto e31 = gtopt::stab::test::compare(
        ref31,
        [&](double tq) { return tr.at(c3, tq) - tr.at(c1, tq); },
        0.0,
        3.0);
    std::println(
        "| IEEE9 {} at B7 | max |Δδ21| {:.2e} rad | max |Δδ31| "
        "{:.2e} rad |",
        name,
        e21.max,
        e31.max);
    CHECK(e21.max < 5e-3);
    CHECK(e31.max < 5e-3);
  }
}

TEST_CASE("IEEE 9 critical clearing time by fault type"  // NOLINT
          * doctest::test_suite("heavy"))
{
  // CCT [s] of a fault at bus 7 cleared by opening line 5-7 (fault at
  // 1 s; unstable: |δi − δ1| > π within 3 s), gtopt vs the Kron RK4
  // reference (reference/ieee9_unbalanced_ref.py prints the same).
  auto c =
      load_case("ieee9_classical/ieee9.json", "ieee9_classical/ieee9.dyn.json");
  auto lf = solve_load_flow(c.net);
  REQUIRE_MESSAGE(lf.has_value(), error_of(lf));
  const auto [z2, z0] = ieee9_z2_z0(c, *lf, 7);
  const auto data = ieee9_sequence_data();
  BuildOptions bo;
  bo.unbalanced.sequence_data = data;
  c.dyn.event_array.clear();
  auto sim = Simulation::build(c.net, c.dyn, bo);
  REQUIRE_MESSAGE(sim.has_value(), error_of(sim));
  const auto bisect = [](auto&& stable)
  {
    double lo = 0.0;
    double hi = 1.5;
    while (hi - lo > 1e-3) {
      const double mid = 0.5 * (lo + hi);
      (stable(mid) ? lo : hi) = mid;
    }
    return lo;
  };
  struct Kind
  {
    const char* name;
    FaultType type;
  };
  double prev = 0.0;
  for (const auto& [name, type] :
       std::array {
           Kind {.name = "3ph", .type = FaultType::three_phase},
           Kind {.name = "2phg", .type = FaultType::line_to_line_to_ground},
           Kind {.name = "2ph", .type = FaultType::line_to_line},
           Kind {.name = "1ph", .type = FaultType::line_to_ground}})
  {
    CAPTURE(name);
    const SequenceImpedance si {
        .z2 = z2, .z0 = z0, .earth = true, .live = true};
    const Cx zd = fault_shunt_impedance(type, si);
    const Cx yf = std::abs(zd) < 1e-6 ? Cx {1e6, 0.0} : 1.0 / zd;
    const auto kron = gtopt::stab::test::Ieee9Kron::build(c, *lf, 7, yf, 6);
    const double cct_ref = bisect(
        [&](double d)
        {
          bool ok = true;
          kron.simulate(1.0,
                        1.0 + d,
                        3.0,
                        1e-4,
                        10,
                        [&](double, std::span<const double> dl)
                        {
                          ok = ok && std::abs(dl[1] - dl[0]) < std::numbers::pi
                              && std::abs(dl[2] - dl[0]) < std::numbers::pi;
                        });
          return ok;
        });
    const double cct = bisect(
        [&](double d)
        {
          REQUIRE(sim->get()->reset().has_value());
          auto f = ev(1, 1.0, "bus_fault");
          f.bus = 7;
          f.fault_type = name;
          auto clr = ev(2, 1.0 + d, "clear_fault");
          clr.bus = 7;
          auto trip = ev(3, 1.0 + d, "line_trip");
          trip.line = 6;
          (*sim)->set_extra_events({f, clr, trip});
          Trajectory tr;
          auto rep = (*sim)->run(bdf_opts(3.0), tr);
          return rep.has_value() && max_swing(tr) < std::numbers::pi;
        });
    std::println("| IEEE9 B7 {} | CCT gtopt {:.4f} s | RK4 {:.4f} s |",
                 name,
                 cct,
                 cct_ref);
    CHECK(cct == doctest::Approx(cct_ref).epsilon(0.01));
    CHECK(cct >= prev);  // 3ph < 2phg < 2ph < 1ph
    prev = cct;
  }
}

TEST_CASE("line_fault equals a fault at an explicit node")  // NOLINT
{
  // A two-machine system on a line 1-2 split at α: the line_fault on
  // the line equals a bus_fault at an explicit bus 3 placed at α (line
  // charging moved to the end buses, as the split keeps it there).
  auto build_case = [](bool split)
  {
    gtopt::stab::test::LoadedCase c;
    c.net.options.s_base = 100.0;
    c.net.options.f_base = 50.0;
    c.net.bus_array = {sbus(1, "slack"), sbus(2)};
    c.net.generator_array = {
        StabGenerator {
            .uid = 1, .name = "G1", .bus = 1, .pgen = 0.0, .v_set = 1.0},
        StabGenerator {
            .uid = 2, .name = "G2", .bus = 2, .pgen = 80.0, .v_set = 1.0},
    };
    c.net.demand_array = {
        StabDemand {.uid = 1, .name = "D", .bus = 1, .p = 80.0, .q = 10.0}};
    const double alpha = 0.3;
    const double r = 0.02;
    const double x = 0.3;
    const double bc = 0.2;
    if (!split) {
      c.net.line_array = {sline(1, 1, 2, r, x, bc)};
    } else {
      c.net.bus_array.push_back(sbus(3));
      c.net.bus_array[0].b_shunt = 100.0 * bc / 2.0;
      c.net.bus_array[1].b_shunt = 100.0 * bc / 2.0;
      c.net.line_array = {sline(2, 1, 3, alpha * r, alpha * x),
                          sline(3, 3, 2, (1.0 - alpha) * r, (1.0 - alpha) * x)};
    }
    for (const int g : {1, 2}) {
      c.dyn.gencls_array.push_back(Gencls {
          .uid = g,
          .name = std::format("G{}.gencls", g),
          .generator = g,
          .mbase = 100.0,
          .h = 4.0,
          .d = 0.0,
          .xdp = 0.25,
      });
    }
    return c;
  };
  for (const char* kind : {"3ph", "1ph", "2phg"}) {
    CAPTURE(kind);
    auto c_line = build_case(false);
    auto f = ev(1, 0.2, "line_fault");
    f.line = 1;
    f.fraction = 0.3;
    f.fault_type = kind;
    f.r = 0.01;
    auto clr = ev(2, 0.3, "clear_fault");
    clr.line = 1;
    c_line.dyn.event_array = {f, clr};
    auto c_node = build_case(true);
    auto fb = ev(1, 0.2, "bus_fault");
    fb.bus = 3;
    fb.fault_type = kind;
    fb.r = 0.01;
    auto cb = ev(2, 0.3, "clear_fault");
    cb.bus = 3;
    c_node.dyn.event_array = {fb, cb};
    // earthed machines (a zero-sequence path); line Z0 = 3·Z1 by
    // default on both
    auto sc = std::make_shared<ShortCircuitData>();
    for (const int g : {1, 2}) {
      sc->sc_machine_array.push_back(ScMachine {
          .uid = g,
          .name = std::format("m{}", g),
          .generator = g,
          .kind = "synchronous",
          .sn_mva = 100.0,
          .xdpp = 0.25,
          .ra = 0.0,
          .x2 = 0.25,
          .x0 = 0.1,
          .rn = 0.0,
      });
    }
    BuildOptions bo;
    bo.unbalanced.sequence_data = sc;
    auto s1 = Simulation::build(c_line.net, c_line.dyn, bo);
    REQUIRE_MESSAGE(s1.has_value(), error_of(s1));
    auto s2 = Simulation::build(c_node.net, c_node.dyn, bo);
    REQUIRE_MESSAGE(s2.has_value(), error_of(s2));
    Trajectory t1;
    Trajectory t2;
    auto o = bdf_opts(1.0);
    o.dae.rtol = 1e-8;
    o.dae.atol = 1e-10;
    REQUIRE((*s1)->run(o, t1).has_value());
    REQUIRE((*s2)->run(o, t2).has_value());
    const int a1 = t1.column("G2.delta");
    const int a2 = t2.column("G2.delta");
    double e = 0.0;
    for (std::size_t k = 0; k < t1.t.size(); ++k) {
      e = std::max(
          e,
          std::abs(t1.z[k][static_cast<std::size_t>(a1)] - t2.at(a2, t1.t[k])));
    }
    CHECK(e < 1e-5);
  }
}

TEST_CASE("pole_open / pole_close change only the branch")  // NOLINT
{
  auto c =
      load_case("ieee9_classical/ieee9.json", "ieee9_classical/ieee9.dyn.json");
  auto o = ev(1, 0.1, "pole_open");
  o.line = 6;
  auto cl = ev(2, 0.5, "pole_close");
  cl.line = 6;
  c.dyn.event_array = {o, cl};
  BuildOptions bo;
  bo.unbalanced.sequence_data = ieee9_sequence_data();
  auto sim = Simulation::build(c.net, c.dyn, bo);
  REQUIRE_MESSAGE(sim.has_value(), error_of(sim));
  const auto before = NetworkDae::blocks((*sim)->network().branch(5));
  Trajectory tr;
  auto rep = (*sim)->run(bdf_opts(1.0), tr);
  REQUIRE_MESSAGE(rep.has_value(), error_of(rep));
  const auto after = NetworkDae::blocks((*sim)->network().branch(5));
  for (std::size_t k = 0; k < 4; ++k) {
    CHECK(std::abs(after[k] - before[k]) == 0.0);
  }
  // a pole open is milder than the three-pole trip: smaller swing
  c.dyn.event_array = {o};
  auto s_pole = Simulation::build(c.net, c.dyn, bo);
  REQUIRE(s_pole.has_value());
  Trajectory t_pole;
  REQUIRE((*s_pole)->run(bdf_opts(2.0), t_pole).has_value());
  auto trip = ev(1, 0.1, "line_trip");
  trip.line = 6;
  c.dyn.event_array = {trip};
  auto s_trip = Simulation::build(c.net, c.dyn, bo);
  REQUIRE(s_trip.has_value());
  Trajectory t_trip;
  REQUIRE((*s_trip)->run(bdf_opts(2.0), t_trip).has_value());
  CHECK(max_swing(t_pole) > 0.0);
  CHECK(max_swing(t_pole) < max_swing(t_trip));
  SUBCASE("a second pole_open or a pole_close without an open pole fail")
  {
    c.dyn.event_array = {cl};
    auto s = Simulation::build(c.net, c.dyn, bo);
    REQUIRE(s.has_value());
    Trajectory t;
    CHECK_FALSE((*s)->run(bdf_opts(1.0), t).has_value());
  }
}

TEST_CASE(
    "Kundur two areas: 1F-T with single- and three-pole reclosing"  // NOLINT
    * doctest::test_suite("heavy"))
{
  // cases/kundur_unbalanced: a 1F-T on circuit 1 of line 7-8 at 5 % from
  // bus 7 at t = 1 s, cleared after 100 ms.  Single-pole: the faulted
  // pole opens (the fault is on it), recloses after 0.8 s.  Three-pole:
  // the circuit opens and recloses after the same dead time.  Reclosing
  // onto a persisting fault: the pole recloses onto it and the circuit
  // then trips three-pole 100 ms later.
  struct Swing
  {
    double excursion;  ///< max |δ13 − δ13(0)| [rad]
    double shift;  ///< δ13(end) − δ13(0) [rad]
  };
  auto run = [](const std::string& dyn)
  {
    auto c = load_case("kundur_k2a/k2a.json", "kundur_unbalanced/" + dyn);
    auto data = load_short_circuit_data(
        case_path("kundur_unbalanced/k2a.sc.json").string());
    REQUIRE_MESSAGE(data.has_value(), error_of(data));
    BuildOptions bo;
    bo.unbalanced.sequence_data =
        std::make_shared<const ShortCircuitData>(std::move(*data));
    auto sim = Simulation::build(c.net, c.dyn, bo);
    REQUIRE_MESSAGE(sim.has_value(), error_of(sim));
    Trajectory tr;
    auto o = bdf_opts(10.0);
    o.output_dt = 0.01;
    auto rep = (*sim)->run(o, tr);
    REQUIRE_MESSAGE(rep.has_value(), error_of(rep));
    // G1 − G3 rotor angle (area 1 against area 2) [rad]: its largest
    // excursion from the pre-fault angle.  Not the peak-to-peak range:
    // after the failed reclose the circuit stays open and δ13 swings
    // around a new, larger equilibrium (0.75 rad against 0.45 rad), so
    // the range [δ13(0), max] hides the larger first swing
    const int g1 = tr.column("G1.delta");
    const int g3 = tr.column("G3.delta");
    const auto d13 = [&](const auto& z)
    {
      return z[static_cast<std::size_t>(g1)] - z[static_cast<std::size_t>(g3)];
    };
    REQUIRE_FALSE(tr.z.empty());
    const double d0 = d13(tr.z.front());
    double lo = d0;
    double hi = d0;
    for (const auto& z : tr.z) {
      lo = std::min(lo, d13(z));
      hi = std::max(hi, d13(z));
    }
    std::println(
        "| Kundur {} | δ13(0) {:.3f} rad, [{:.3f}, {:.3f}] rad, end {:.3f} "
        "rad |",
        dyn,
        d0,
        lo,
        hi,
        d13(tr.z.back()));
    return Swing {
        .excursion = std::max(hi - d0, d0 - lo),
        .shift = d13(tr.z.back()) - d0,
    };
  };
  const auto spr = run("k2a_1ft_spr.dyn.json");
  const auto tpr = run("k2a_1ft_3pr.dyn.json");
  const auto spr_fail = run("k2a_1ft_spr_fail.dyn.json");
  CHECK(spr.excursion < std::numbers::pi);
  CHECK(tpr.excursion < std::numbers::pi);
  // the single-pole dead time keeps two phases: 0.245 against 0.510 rad
  CHECK(spr.excursion < tpr.excursion);
  // the reclose onto the fault at the first-swing peak and the final
  // trip: a larger excursion (0.380 rad) than the successful reclose
  CHECK(spr_fail.excursion > spr.excursion);
  // a successful reclose (either) restores the pre-fault angle; the
  // failed one leaves the circuit open, a new equilibrium
  CHECK(std::abs(spr.shift) < 1e-2);
  CHECK(std::abs(tpr.shift) < 1e-2);
  CHECK(spr_fail.shift > 0.2);
}
