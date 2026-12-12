// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * End to end: PowerFactory DGS → `pf2gtopt` → gtopt-dynamics.
 *
 * The cases under `cases/pf2gtopt_*` are written by gtopt's `pf2gtopt`
 * (network case `*.net.json` + side-car `*.dyn.json`, schema v2) from
 * public DGS exports (README of each case).  Checks: a flat run keeps
 * the equilibrium (10 s, drift < 1e-6) and, for the classical IEEE 39,
 * a bolted bus fault matches an independent Kron-reduced RK4 reference
 * built here from the same network case.
 */
#include <cmath>
#include <complex>
#include <numbers>
#include <string>
#include <vector>

#include <doctest/doctest.h>

#include "error_of.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab;
using gtopt::stab::test::load_case;

namespace
{

using Cx = std::complex<double>;
using CMat = std::vector<std::vector<Cx>>;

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

CMat kron_reduce(CMat y, std::size_t keep)
{
  for (std::size_t k = y.size(); k-- > keep;) {
    for (std::size_t i = 0; i < k; ++i) {
      for (std::size_t j = 0; j < k; ++j) {
        y[i][j] -= y[i][k] * y[k][j] / y[k][k];
      }
    }
  }
  CMat r(keep, std::vector<Cx>(keep));
  for (std::size_t i = 0; i < keep; ++i) {
    for (std::size_t j = 0; j < keep; ++j) {
      r[i][j] = y[i][j];
    }
  }
  return r;
}

/// Classical-machine RK4 reference on the Kron-reduced network
/// (constant-impedance loads, MATPOWER branches with tap and shift,
/// PSS/E swing with D = 0): δ_g − δ_0 sampled every `dt_out`.
struct KronRef
{
  std::vector<double> t {};
  std::vector<std::vector<double>> d_rel {};  ///< per sample, g = 1..ng−1
};

KronRef kron_rk4(const NetworkCase& nc,
                 const DynamicSystem& dyn,
                 const LoadFlowPoint& lf,
                 Uid fault_bus,
                 double t_on,
                 double t_off,
                 double t_end)
{
  const double sb = nc.options.sbase();
  const std::size_t nb = nc.bus_array.size();
  const std::size_t ng = dyn.gencls_array.size();
  const auto bus_ix = [&](Uid uid)
  {
    for (std::size_t i = 0; i < nb; ++i) {
      if (nc.bus_array[i].uid == uid) {
        return i;
      }
    }
    throw std::runtime_error("unknown bus");
  };
  std::vector<std::size_t> gbus(ng);
  std::vector<std::size_t> gidx(ng);
  for (std::size_t g = 0; g < ng; ++g) {
    for (std::size_t k = 0; k < nc.generator_array.size(); ++k) {
      if (nc.generator_array[k].uid == dyn.gencls_array[g].generator) {
        gidx[g] = k;
        gbus[g] = bus_ix(nc.generator_array[k].bus);
      }
    }
  }
  std::vector<double> xs(ng);
  std::vector<double> hs(ng);
  for (std::size_t g = 0; g < ng; ++g) {
    const auto& p = dyn.gencls_array[g];
    const double mb = p.mbase.value_or(sb);
    xs[g] = p.xdp * sb / mb;
    hs[g] = p.h * mb / sb;
  }
  const auto build = [&](bool fault)
  {
    CMat y(ng + nb, std::vector<Cx>(ng + nb));
    for (const auto& l : nc.line_array) {
      const auto a = ng + bus_ix(l.bus_a);
      const auto b = ng + bus_ix(l.bus_b);
      const Cx ys = 1.0 / Cx {l.r, l.x};
      const Cx yc {0.0, l.b.value_or(0.0) / 2.0};
      const Cx t = std::polar(l.tap.value_or(1.0),
                              l.shift.value_or(0.0) * std::numbers::pi / 180.0);
      y[a][a] += (ys + yc) / std::norm(t);
      y[b][b] += ys + yc;
      y[a][b] -= ys / std::conj(t);
      y[b][a] -= ys / t;
    }
    for (std::size_t i = 0; i < nb; ++i) {
      const auto& bb = nc.bus_array[i];
      y[ng + i][ng + i] +=
          Cx {bb.g_shunt.value_or(0.0), bb.b_shunt.value_or(0.0)} / sb;
    }
    for (const auto& d : nc.demand_array) {
      const auto k = bus_ix(d.bus);
      y[ng + k][ng + k] += std::conj(Cx {d.p, d.q} / sb) / std::norm(lf.v[k]);
    }
    for (std::size_t g = 0; g < ng; ++g) {
      const Cx yx = 1.0 / Cx {0.0, xs[g]};
      const auto k = ng + gbus[g];
      y[g][g] += yx;
      y[k][k] += yx;
      y[g][k] -= yx;
      y[k][g] -= yx;
    }
    if (fault) {
      const auto k = ng + bus_ix(fault_bus);
      y[k][k] += Cx {1e6, 0.0};  // the simulator's bolted fault
    }
    return kron_reduce(y, ng);
  };
  const auto y_pre = build(false);
  const auto y_on = build(true);
  std::vector<double> emag(ng);
  std::vector<double> pm(ng);
  std::vector<double> x(2 * ng);
  for (std::size_t g = 0; g < ng; ++g) {
    const auto v = lf.v[gbus[g]];
    const auto i = std::conj(lf.s_gen[gidx[g]] / v);
    const auto e = v + (Cx {0.0, xs[g]} * i);
    emag[g] = std::abs(e);
    x[g] = std::arg(e);
    pm[g] = (e * std::conj(i)).real();
  }
  const double wb = 2.0 * std::numbers::pi * nc.options.fbase();
  const auto f = [&](double t, const std::vector<double>& s)
  {
    const auto& y = (t >= t_on && t < t_off) ? y_on : y_pre;
    std::vector<double> d(2 * ng);
    for (std::size_t g = 0; g < ng; ++g) {
      Cx ig {};
      for (std::size_t k = 0; k < ng; ++k) {
        ig += y[g][k] * std::polar(emag[k], s[k]);
      }
      const double pe = (std::polar(emag[g], s[g]) * std::conj(ig)).real();
      const double w = s[g + ng];
      d[g] = wb * w;
      d[g + ng] = ((pm[g] / (1.0 + w)) - pe) / (2.0 * hs[g]);
    }
    return d;
  };
  KronRef ref;
  const double h = 1e-4;
  const auto nsteps = static_cast<long>(std::llround(t_end / h));
  for (long k = 0; k <= nsteps; ++k) {
    const double t = static_cast<double>(k) * h;
    if (k % 100 == 0) {
      ref.t.push_back(t);
      std::vector<double> rel(ng);
      for (std::size_t g = 0; g < ng; ++g) {
        rel[g] = x[g] - x[0];
      }
      ref.d_rel.push_back(rel);
    }
    if (k == nsteps) {
      break;
    }
    const double ts = t + 1e-12;  // segment of the step start
    const auto k1 = f(ts, x);
    std::vector<double> tmp(x.size());
    for (std::size_t q = 0; q < x.size(); ++q) {
      tmp[q] = x[q] + (0.5 * h * k1[q]);
    }
    const auto k2 = f(ts, tmp);
    for (std::size_t q = 0; q < x.size(); ++q) {
      tmp[q] = x[q] + (0.5 * h * k2[q]);
    }
    const auto k3 = f(ts, tmp);
    for (std::size_t q = 0; q < x.size(); ++q) {
      tmp[q] = x[q] + (h * k3[q]);
    }
    const auto k4 = f(ts, tmp);
    for (std::size_t q = 0; q < x.size(); ++q) {
      x[q] += h / 6.0 * (k1[q] + (2.0 * k2[q]) + (2.0 * k3[q]) + k4[q]);
    }
  }
  return ref;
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
  // machine data from the literature overlay, flagged as fallback
  REQUIRE(c.dyn.provenance_array.size() == 10);
  CHECK(c.dyn.provenance_array[0].fallback_params.size() >= 2);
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
      kron_rk4(c.net, dyn, (*sim)->load_flow(), b16, 1.0, 1.1, 3.0);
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
