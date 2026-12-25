// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      kron_reference.hpp
 * @brief     Independent classical-machine reference for the tests: the
 *            network Kron-reduced to the internal machine nodes, RK4
 *
 * Constant-impedance loads at the load-flow voltage, MATPOWER branches
 * (tap and shift at bus_a, line charging jb/2 per end), bus shunts,
 * GENCLS behind X'd with D = 0 and the record's swing form ("power":
 * 2H dω/dt = Pm − Pe; otherwise PSS/E: Pm/(1+ω) − Pe).  One bus fault
 * (an admittance) from t_on to t_off; the branches in `open_at_off` are
 * removed at t_off.  Shares no code with the simulator: it is the
 * reference of test_pf2gtopt_e2e.cpp (IEEE 39) and of the oracle
 * literature tests (IEEE 9 and 39, margins and critical clearing time).
 */
#pragma once

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstddef>
#include <limits>
#include <numbers>
#include <ranges>
#include <span>
#include <stdexcept>
#include <string>
#include <vector>

#include <gtopt_stability/dynamic.hpp>
#include <gtopt_stability/network.hpp>
#include <gtopt_stability/simulation.hpp>

namespace gtopt::stab::test
{

using KronCx = std::complex<double>;
using KronMat = std::vector<std::vector<KronCx>>;

inline KronMat kron_reduce(KronMat y, std::size_t keep)
{
  for (std::size_t k = y.size(); k-- > keep;) {
    for (std::size_t i = 0; i < k; ++i) {
      for (std::size_t j = 0; j < k; ++j) {
        y[i][j] -= y[i][k] * y[k][j] / y[k][k];
      }
    }
  }
  KronMat r(keep, std::vector<KronCx>(keep));
  for (std::size_t i = 0; i < keep; ++i) {
    for (std::size_t j = 0; j < keep; ++j) {
      r[i][j] = y[i][j];
    }
  }
  return r;
}

/// The disturbance of a Kron reference run.
struct KronEvent
{
  Uid fault_bus {unknown_uid};
  KronCx y_fault {1e6, 0.0};  ///< the simulator's bolted fault [p.u.]
  double t_on {1.0};
  double t_off {1.1};
  std::vector<Uid> open_at_off {};  ///< branch uids removed at t_off
};

struct KronRef
{
  std::vector<double> t {};
  std::vector<std::vector<double>> d_rel {};  ///< δ_g − δ_0, per sample
  /// max over the samples of (max δ − min δ) [rad]
  double max_spread {0.0};
  /// the first sample with a spread beyond π (NaN: none)
  double t_unstable {std::numeric_limits<double>::quiet_NaN()};
};

/// RK4 with step @p h up to @p t_end, sampled every @p every steps.
inline KronRef kron_rk4(const NetworkCase& nc,
                        const DynamicSystem& dyn,
                        const LoadFlowPoint& lf,
                        const KronEvent& ev,
                        double t_end,
                        double h = 1e-4,
                        long every = 100)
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
    throw std::runtime_error("kron_rk4: unknown bus");
  };
  std::vector<std::size_t> gbus(ng);
  std::vector<std::size_t> gidx(ng);
  std::vector<double> xs(ng);
  std::vector<double> hs(ng);
  std::vector<bool> power_form(ng);
  for (std::size_t g = 0; g < ng; ++g) {
    const auto& p = dyn.gencls_array[g];
    for (std::size_t k = 0; k < nc.generator_array.size(); ++k) {
      if (nc.generator_array[k].uid == p.generator) {
        gidx[g] = k;
        gbus[g] = bus_ix(nc.generator_array[k].bus);
      }
    }
    const double mb = p.mbase.value_or(sb);
    xs[g] = p.xdp * sb / mb;
    hs[g] = p.h * mb / sb;
    power_form[g] =
        p.swing.value_or(dyn.options.swing.value_or("pss_e")) == "power";
  }
  const auto build = [&](bool fault, bool post)
  {
    KronMat y(ng + nb, std::vector<KronCx>(ng + nb));
    for (const auto& l : nc.line_array) {
      if (!l.active.value_or(true)
          || (post && std::ranges::contains(ev.open_at_off, l.uid)))
      {
        continue;
      }
      const auto a = ng + bus_ix(l.bus_a);
      const auto b = ng + bus_ix(l.bus_b);
      const KronCx ys = 1.0 / KronCx {l.r, l.x};
      const KronCx yc {0.0, l.b.value_or(0.0) / 2.0};
      const KronCx t =
          std::polar(l.tap.value_or(1.0),
                     l.shift.value_or(0.0) * std::numbers::pi / 180.0);
      y[a][a] += (ys + yc) / std::norm(t);
      y[b][b] += ys + yc;
      y[a][b] -= ys / std::conj(t);
      y[b][a] -= ys / t;
    }
    for (std::size_t i = 0; i < nb; ++i) {
      const auto& bb = nc.bus_array[i];
      y[ng + i][ng + i] +=
          KronCx {bb.g_shunt.value_or(0.0), bb.b_shunt.value_or(0.0)} / sb;
    }
    for (const auto& d : nc.demand_array) {
      const auto k = bus_ix(d.bus);
      y[ng + k][ng + k] +=
          std::conj(KronCx {d.p, d.q} / sb) / std::norm(lf.v[k]);
    }
    for (std::size_t g = 0; g < ng; ++g) {
      const KronCx yx = 1.0 / KronCx {0.0, xs[g]};
      const auto k = ng + gbus[g];
      y[g][g] += yx;
      y[k][k] += yx;
      y[g][k] -= yx;
      y[k][g] -= yx;
    }
    if (fault) {
      const auto k = ng + bus_ix(ev.fault_bus);
      y[k][k] += ev.y_fault;
    }
    return kron_reduce(y, ng);
  };
  const auto y_pre = build(false, false);
  const auto y_on = build(true, false);
  const auto y_post = build(false, true);
  std::vector<double> emag(ng);
  std::vector<double> pm(ng);
  std::vector<double> x(2 * ng);
  for (std::size_t g = 0; g < ng; ++g) {
    const auto v = lf.v[gbus[g]];
    const auto i = std::conj(lf.s_gen[gidx[g]] / v);
    const auto e = v + (KronCx {0.0, xs[g]} * i);
    emag[g] = std::abs(e);
    x[g] = std::arg(e);
    pm[g] = (e * std::conj(i)).real();
  }
  const double wb = 2.0 * std::numbers::pi * nc.options.fbase();
  const auto f = [&](double t, const std::vector<double>& s)
  {
    const auto& y = t < ev.t_on ? y_pre : (t < ev.t_off ? y_on : y_post);
    std::vector<double> d(2 * ng);
    for (std::size_t g = 0; g < ng; ++g) {
      KronCx ig {};
      for (std::size_t k = 0; k < ng; ++k) {
        ig += y[g][k] * std::polar(emag[k], s[k]);
      }
      const double pe = (std::polar(emag[g], s[g]) * std::conj(ig)).real();
      const double w = s[g + ng];
      d[g] = wb * w;
      const double pmech = power_form[g] ? pm[g] : pm[g] / (1.0 + w);
      d[g + ng] = (pmech - pe) / (2.0 * hs[g]);
    }
    return d;
  };
  KronRef ref;
  // steps aligned with the event times (the segment of a step's start)
  const auto nsteps = static_cast<long>(std::llround(t_end / h));
  std::vector<double> tmp(x.size());
  for (long k = 0; k <= nsteps; ++k) {
    const double t = static_cast<double>(k) * h;
    const auto [lo, hi] = std::ranges::minmax(std::span {x}.first(ng));
    const double spread = hi - lo;
    ref.max_spread = std::max(ref.max_spread, spread);
    if (spread > std::numbers::pi && std::isnan(ref.t_unstable)) {
      ref.t_unstable = t;
    }
    if (k % every == 0) {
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
    const double ts = t + 1e-12;
    const auto k1 = f(ts, x);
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

/// The critical clearing time of the reference by bisection on t_off
/// (stable: the spread stays within π up to @p t_end) [s of fault].
inline double kron_cct(const NetworkCase& nc,
                       const DynamicSystem& dyn,
                       const LoadFlowPoint& lf,
                       KronEvent ev,
                       double t_end,
                       double d_max,
                       double tol,
                       double h = 1e-4)
{
  double lo = 0.0;
  double hi = d_max;
  while (hi - lo > tol) {
    const double mid = 0.5 * (lo + hi);
    ev.t_off = ev.t_on + mid;
    const auto r = kron_rk4(nc, dyn, lf, ev, t_end, h, 1000);
    (std::isnan(r.t_unstable) ? lo : hi) = mid;
  }
  return lo;
}

}  // namespace gtopt::stab::test
