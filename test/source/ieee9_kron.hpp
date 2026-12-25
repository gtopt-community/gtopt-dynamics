// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      ieee9_kron.hpp
 * @brief     Independent IEEE 9-bus classical reference (tests only)
 *
 * Anderson & Fouad's 9-bus system with classical machines, constant-
 * impedance loads at the load-flow voltage, a bolted-like fault shunt at
 * one bus and a line removed at the clearing: Kron reduction to the
 * internal machine nodes and RK4 of the swing equations (power form,
 * D = 0).  It shares no code with the engine but the load flow, and is
 * the reference of test_validation.cpp (trajectories) and
 * test_ntsycs_e2e.cpp (critical clearing time).
 */

#pragma once

#include <cmath>
#include <complex>
#include <cstddef>
#include <functional>
#include <numbers>
#include <span>
#include <vector>

#include <gtopt_stability/simulation.hpp>

#include "test_helpers.hpp"

namespace gtopt::stab::test
{

using CMat = std::vector<std::vector<std::complex<double>>>;

inline CMat kron_reduce(CMat y, int keep)
{
  const int n = static_cast<int>(y.size());
  for (int k = n - 1; k >= keep; --k) {
    const auto uk = static_cast<std::size_t>(k);
    for (int i = 0; i < k; ++i) {
      for (int j = 0; j < k; ++j) {
        const auto ui = static_cast<std::size_t>(i);
        const auto uj = static_cast<std::size_t>(j);
        y[ui][uj] -= y[ui][uk] * y[uk][uj] / y[uk][uk];
      }
    }
  }
  CMat r(static_cast<std::size_t>(keep),
         std::vector<std::complex<double>>(static_cast<std::size_t>(keep)));
  for (std::size_t i = 0; i < r.size(); ++i) {
    for (std::size_t j = 0; j < r.size(); ++j) {
      r[i][j] = y[i][j];
    }
  }
  return r;
}

/// The reduced system of the cases/ieee9_classical data.
struct Ieee9Kron
{
  static constexpr std::size_t ng = 3;
  CMat y_pre {}, y_fault {}, y_post {};
  std::vector<double> emag {}, pm {}, h {}, delta0 {};

  /// @p fault_bus: bus uid of the fault (admittance @p fault_y p.u.:
  /// a conductance for a balanced fault, 1/Z_Δ for an unbalanced one);
  /// @p line_out: uid of the line removed at the clearing (unknown_uid:
  /// none).
  static Ieee9Kron build(const LoadedCase& c,
                         const LoadFlowPoint& lf,
                         int fault_bus = 7,
                         std::complex<double> fault_y = 1e4,
                         Uid line_out = 6)
  {
    const double sb = c.net.options.sbase();
    const std::size_t nn = ng + c.net.bus_array.size();
    auto make = [&](bool fault, bool post)
    {
      CMat y(nn, std::vector<std::complex<double>>(nn));
      for (const auto& l : c.net.line_array) {
        if (post && l.uid == line_out) {
          continue;
        }
        const auto a = static_cast<std::size_t>(l.bus_a) + ng - 1;
        const auto b = static_cast<std::size_t>(l.bus_b) + ng - 1;
        const auto ys = 1.0 / std::complex<double> {l.r, l.x};
        const std::complex<double> yc {0.0, l.b.value_or(0.0) / 2.0};
        y[a][a] += ys + yc;
        y[b][b] += ys + yc;
        y[a][b] -= ys;
        y[b][a] -= ys;
      }
      for (const auto& d : c.net.demand_array) {
        const auto k = static_cast<std::size_t>(d.bus) - 1;
        const auto v = lf.v[k];
        y[k + ng][k + ng] +=
            std::conj(std::complex<double> {d.p, d.q} / sb) / std::norm(v);
      }
      for (std::size_t g = 0; g < ng; ++g) {
        const auto yx =
            1.0 / std::complex<double> {0.0, c.dyn.gencls_array[g].xdp};
        y[g][g] += yx;
        y[g + ng][g + ng] += yx;
        y[g][g + ng] -= yx;
        y[g + ng][g] -= yx;
      }
      if (fault) {
        const auto k = static_cast<std::size_t>(fault_bus) - 1 + ng;
        y[k][k] += fault_y;
      }
      return kron_reduce(y, static_cast<int>(ng));
    };
    Ieee9Kron r;
    r.y_pre = make(false, false);
    r.y_fault = make(true, false);
    r.y_post = make(false, true);
    r.emag.resize(ng);
    r.pm.resize(ng);
    r.h.resize(ng);
    r.delta0.resize(ng);
    for (std::size_t g = 0; g < ng; ++g) {
      const auto v = lf.v[g];
      const auto i = std::conj(lf.s_gen[g] / v);
      const auto e =
          v + (std::complex<double> {0.0, c.dyn.gencls_array[g].xdp} * i);
      r.emag[g] = std::abs(e);
      r.delta0[g] = std::arg(e);
      r.pm[g] = (e * std::conj(i)).real();
      r.h[g] = c.dyn.gencls_array[g].h;
    }
    return r;
  }

  /// RK4 with step @p hstep from t = 0 to @p t_end, the fault on over
  /// [t_fault, t_clear); @p sample(t, δ) is called every @p every steps.
  /// Event times should be multiples of @p hstep.
  void simulate(
      double t_fault,
      double t_clear,
      double t_end,
      double hstep,
      long every,
      const std::function<void(double, std::span<const double>)>& sample,
      double f_base = 60.0) const
  {
    std::vector<double> x(2 * ng);  // δ, Δω
    for (std::size_t g = 0; g < ng; ++g) {
      x[g] = delta0[g];
    }
    const double wb = 2.0 * std::numbers::pi * f_base;
    auto f = [&](double t, const std::vector<double>& s)
    {
      const auto& y_on = t < t_clear ? y_fault : y_post;
      const auto& y = t < t_fault ? y_pre : y_on;
      std::vector<double> d(2 * ng);
      for (std::size_t g = 0; g < ng; ++g) {
        std::complex<double> ig {};
        for (std::size_t k = 0; k < ng; ++k) {
          ig += y[g][k] * std::polar(emag[k], s[k]);
        }
        const double pe = (std::polar(emag[g], s[g]) * std::conj(ig)).real();
        d[g] = wb * s[g + ng];
        d[g + ng] = (pm[g] - pe) / (2.0 * h[g]);
      }
      return d;
    };
    const auto nsteps = static_cast<long>(std::llround(t_end / hstep));
    std::vector<double> tmp(x.size());
    for (long k = 0; k <= nsteps; ++k) {
      const double t = static_cast<double>(k) * hstep;
      if (k % every == 0) {
        sample(t, std::span<const double>(x.data(), ng));
      }
      if (k == nsteps) {
        break;
      }
      const double tm = t + (0.5 * hstep);
      // evaluate the segment of the step's start (events on step edges)
      const double ts = t + 1e-12;
      auto k1 = f(ts, x);
      for (std::size_t q = 0; q < x.size(); ++q) {
        tmp[q] = x[q] + (0.5 * hstep * k1[q]);
      }
      auto k2 = f(std::max(tm, ts), tmp);
      for (std::size_t q = 0; q < x.size(); ++q) {
        tmp[q] = x[q] + (0.5 * hstep * k2[q]);
      }
      auto k3 = f(std::max(tm, ts), tmp);
      for (std::size_t q = 0; q < x.size(); ++q) {
        tmp[q] = x[q] + (hstep * k3[q]);
      }
      auto k4 = f(ts, tmp);
      for (std::size_t q = 0; q < x.size(); ++q) {
        x[q] += hstep / 6.0 * (k1[q] + (2.0 * k2[q]) + (2.0 * k3[q]) + k4[q]);
      }
    }
  }
};

}  // namespace gtopt::stab::test
