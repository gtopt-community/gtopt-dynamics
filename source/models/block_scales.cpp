// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      block_scales.cpp
 * @brief     Characteristic scales of a compiled block graph
 *            (`VarScaling::nominal`)
 * @date      2026-12-09
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * Node scaling of a filter (Jackson, BSTJ 49(2), 1970): the scale of an
 * internal signal is the excursion of the input times the peak gain
 * ||H_{u→x}||_∞ from the input to that signal, capped by the block's
 * limit; SUNDIALS / DASSL's abstol_i at the noise level of component i
 * is the same rule (z̃ = z/s, one tol: |e_i| <= tol·s_i).  Propagated
 * once per graph in dependency order with closed forms for the kernels
 * of order <= 2 (stability_numerics/NOTES.md, probe_block_scaling.py).
 * These are deviation scales (the excursion); the scale of an unknown
 * is max(|z_init|, deviation scale) (`DaeProblem::raise_var_scales`).
 *
 * Integrators and PIs (no finite peak gain: ||ki/s||_∞ = ∞).  The
 * excursion of x' = ki·u under an input of scale s_u is bounded by what
 * it accumulates over the time the model's own dynamics take to act on
 * it, T_c: |Δx| <= |ki|·s_u·T_c, and the PI output kp·u + x by
 * (|kp| + |ki|·T_c)·s_u.  T_c is the largest time constant of the same
 * model instance, from its data (lags, lead-lags, washouts, exciter
 * fields, rate limiters, second-order denominators: a1 and √a2), 1 s
 * when it has none.  The limit is only a cap, not the scale: a limit
 * far above the operating range overstated the PI states of ESAC7B (VR
 * at 5.5 p.u. while its integral moved 0.11).
 *
 * Error junctions.  A sum with a reference input (endpoint "init": Vref,
 * Pref) is the deviation of its measured inputs from the reference: its
 * scale is the largest of its other inputs' scales, not their sum (the
 * sum of absolute scales took the ESAC7B voltage error, a deviation of a
 * few 0.1 p.u., as 4–8 p.u.).
 */

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <numbers>
#include <span>
#include <string_view>
#include <utility>
#include <vector>

#include <gtopt_stability/dae_problem.hpp>
#include <gtopt_stability/models/block_diagram_dae.hpp>

namespace gtopt::stab
{

namespace
{

/// No limit (a scale that `std::min` never picks).
constexpr double k_bs_none = std::numeric_limits<double>::infinity();

/// A limit bound as a scale: |v| when set (the vocabulary's "no limit"
/// is ±1e30), else +inf.
double bs_bound(double v) noexcept
{
  return std::isfinite(v) && std::abs(v) < 1e29 ? std::abs(v) : k_bs_none;
}

/// max(|vmin|, |vmax|) of a block's own limits (+inf: none, or both 0).
double bs_limit_scale(const CompiledBlock& cb) noexcept
{
  if (cb.limit == LimitKind::none) {
    return k_bs_none;
  }
  const double lo = bs_bound(cb.vmin);
  const double hi = bs_bound(cb.vmax);
  if (!std::isfinite(lo) || !std::isfinite(hi)) {
    return k_bs_none;
  }
  const double m = std::max(lo, hi);
  return m > 0.0 ? m : k_bs_none;
}

double bs_par(const CompiledBlock& cb, std::size_t k, double dflt) noexcept
{
  const double v = cb.par[k];
  return std::isnan(v) ? dflt : v;
}

/// ||(1 + b1 s + b2 s²)/(1 + a1 s + a2 s²)||_∞ on a log grid of ω over
/// [1e-4, 1e5] rad/s plus ω → ∞ (|b2/a2|, or the order-1 limit).
double bs_lead_lag2_peak(double b1, double b2, double a1, double a2) noexcept
{
  constexpr int k_points = 400;
  double peak = 1.0;  // ω = 0
  for (int i = 0; i <= k_points; ++i) {
    const double w =
        std::pow(10.0, -4.0 + (9.0 * static_cast<double>(i) / k_points));
    const std::complex<double> s {0.0, w};
    const auto num = 1.0 + (b1 * s) + (b2 * s * s);
    const auto den = 1.0 + (a1 * s) + (a2 * s * s);
    if (std::abs(den) > 0.0) {
      peak = std::max(peak, std::abs(num) / std::abs(den));
    }
  }
  if (a2 > 0.0) {
    peak = std::max(peak, std::abs(b2 / a2));
  } else if (a1 > 0.0 && b2 == 0.0) {
    peak = std::max(peak, std::abs(b1 / a1));
  }
  return peak;
}

/// The scales of the two states of a lead_lag2 with input scale su:
/// x1 = su·||1/den||_∞ (1 with real poles, 1/(2ζ√(1−ζ²)) resonant), x2
/// = su·||s/den||_∞ = su / a1 (order 2 and 1); su for both at order 0.
std::pair<double, double> bs_lead_lag2_states(double su,
                                              double a1,
                                              double a2) noexcept
{
  if (a2 > 0.0) {
    double p1 = 1.0;
    const double zeta = a1 / (2.0 * std::sqrt(a2));
    if (zeta > 0.0 && zeta < std::numbers::sqrt2 / 2.0) {
      p1 = 1.0 / (2.0 * zeta * std::sqrt(1.0 - (zeta * zeta)));
    } else if (!(zeta > 0.0)) {
      p1 = 1.0;  // undamped: no finite peak; the input's scale
    }
    return {su * p1, a1 > 0.0 ? su / a1 : su};
  }
  if (a1 > 0.0) {
    return {su, su / a1};
  }
  return {su, su};
}

/// The time constants of a block from its data (0: none): lag, lag_freeze,
/// washout(_ff), exciter_field(_vl), integrator-free dynamics only (an
/// integrator's T is a gain, k/T).
double bs_time_constant(const CompiledBlock& cb) noexcept
{
  const auto t = [&](std::size_t k) { return std::abs(bs_par(cb, k, 0.0)); };
  switch (cb.kernel) {
    case Kernel::lag:
    case Kernel::lag_freeze:
    case Kernel::washout:
    case Kernel::washout_ff:
    case Kernel::exciter_field:
    case Kernel::exciter_field_vl:
      return t(1);
    case Kernel::lead_lag:
    case Kernel::lead_lag_inc:
      return std::max(t(0), t(1));
    case Kernel::rate_limiter:
      return t(0);
    case Kernel::lead_lag2:
      return std::max(t(2), std::sqrt(t(3)));
    default:
      return 0.0;
  }
}

/// T_c of a model instance: its largest time constant, 1 s with none.
double bs_char_time(const CompiledGraph& cg) noexcept
{
  double tc = 0.0;
  for (const auto& cb : cg.blocks) {
    const double t = bs_time_constant(cb);
    if (std::isfinite(t)) {
      tc = std::max(tc, t);
    }
  }
  return tc > 0.0 ? tc : 1.0;
}

}  // namespace

double input_signal_scale(std::string_view endpoint) noexcept
{
  // deviations and frequencies: Δω, Δf, f = 1 + Δf (its excursion)
  if (endpoint == "machine.dw" || endpoint == "bus.df" || endpoint == "bus.f") {
    return k_scale_deviation_pu;
  }
  // P, Q, V, I, Efd, Ifd, references, slots: 1 p.u. (machine base)
  return 1.0;
}

BlockScales graph_scales(const CompiledGraph& cg)
{
  const std::size_t n = cg.blocks.size();
  BlockScales out;
  out.out.assign(n, 1.0);
  out.x1.assign(n, 1.0);
  out.x2.assign(n, 1.0);
  std::vector<std::uint8_t> done(n, 0);
  const double tc = bs_char_time(cg);
  // input k of block b is a reference (endpoint "init")
  const auto is_reference = [&](const CompiledBlock& cb, int k)
  {
    const auto& s = cb.in[static_cast<std::size_t>(k)];
    return s.kind == GraphSource::Kind::input && s.index >= 0
        && static_cast<std::size_t>(s.index) < cg.input_endpoint.size()
        && cg.input_endpoint[static_cast<std::size_t>(s.index)] == "init";
  };
  // the scale of input k of block b: its source's (1 while a feedback
  // source is not scaled yet)
  const auto in_scale = [&](const CompiledBlock& cb, int k)
  {
    if (k >= cb.nin) {
      return 1.0;
    }
    const auto& s = cb.in[static_cast<std::size_t>(k)];
    if (s.index < 0) {
      return 1.0;
    }
    const auto i = static_cast<std::size_t>(s.index);
    if (s.kind == GraphSource::Kind::input) {
      return i < cg.input_endpoint.size()
          ? input_signal_scale(cg.input_endpoint[i])
          : 1.0;
    }
    return i < n && done[i] != 0 ? out.out[i] : 1.0;
  };
  const auto ready = [&](const CompiledBlock& cb)
  {
    for (int k = 0; k < cb.nin; ++k) {
      const auto& s = cb.in[static_cast<std::size_t>(k)];
      if (s.kind == GraphSource::Kind::block && s.index >= 0
          && done[static_cast<std::size_t>(s.index)] == 0)
      {
        return false;
      }
    }
    return true;
  };
  const auto scale_block = [&](std::size_t b)
  {
    const auto& cb = cg.blocks[b];
    const double su = in_scale(cb, 0);
    const double lim = bs_limit_scale(cb);
    double o = su;
    double x1 = -1.0;  // < 0: the output's
    double x2 = 1.0;
    switch (cb.kernel) {
      case Kernel::sum: {
        bool error = false;
        for (int k = 0; k < cb.nin; ++k) {
          error = error || is_reference(cb, k);
        }
        o = 0.0;
        for (int k = 0; k < cb.nin; ++k) {
          if (error) {  // an error junction: its measured deviations
            if (!is_reference(cb, k)) {
              o = std::max(o, in_scale(cb, k));
            }
          } else {
            o += in_scale(cb, k);
          }
        }
        break;
      }
      case Kernel::gain:
        o = std::abs(bs_par(cb, 0, 1.0)) * su;
        break;
      case Kernel::gain_inv: {
        const double d = std::abs(bs_par(cb, 0, 1.0));
        o = d > 0.0 ? su / d : su;
        break;
      }
      case Kernel::lag:
      case Kernel::lag_freeze:
        o = std::min(lim, std::abs(bs_par(cb, 0, 1.0)) * su);
        break;
      case Kernel::lead_lag:
      case Kernel::lead_lag_inc: {
        const double t1 = bs_par(cb, 0, 0.0);
        const double t2 = bs_par(cb, 1, 0.0);
        double a = cb.par[2];  // the high-frequency gain T1/T2
        if (std::isnan(a)) {
          a = t2 == 0.0 ? 1.0 : t1 / t2;
        }
        x1 = su;  // the filtered input
        o = std::max(1.0, std::abs(a)) * su;
        break;
      }
      case Kernel::washout:
      case Kernel::washout_ff: {
        const double k = std::abs(bs_par(cb, 0, 1.0));
        const double t = bs_par(cb, 1, 0.0);
        x1 = cb.kernel == Kernel::washout ? k * su : su;
        o = std::min(lim, t > 0.0 ? (k / t) * su : k * su);
        break;
      }
      case Kernel::exciter_field:
      case Kernel::exciter_field_vl:
      case Kernel::rectifier_fex:
      case Kernel::rectifier_efd:
      case Kernel::saturation:
        o = 1.0;  // efd and exciter outputs: 1 p.u.
        x2 = 1.0;
        break;
      case Kernel::limiter:
        o = std::min(lim, su);
        break;
      case Kernel::integrator:
      case Kernel::rate_integrator:
      case Kernel::freeze_integrator: {
        // T x' = k·u: what k/T accumulates over T_c, the limit a cap
        const double t = std::abs(bs_par(cb, 1, 1.0));
        const double ki = std::abs(bs_par(cb, 0, 1.0)) / (t > 0.0 ? t : 1.0);
        o = std::min(lim, ki * su * tc);
        break;
      }
      case Kernel::pi: {
        // x' = ki·u, out = kp·u + x: the state over T_c, the output with
        // the proportional part; the limit a cap of both
        const double kp = std::abs(bs_par(cb, 0, 0.0));
        const double ki = std::abs(bs_par(cb, 1, 0.0));
        x1 = std::min(lim, ki * su * tc);
        o = std::min(lim, (kp + (ki * tc)) * su);
        break;
      }
      case Kernel::pi_vl: {
        // as pi, the limits as signals (in2 lower, in3 upper) the cap
        const double cap = std::max(in_scale(cb, 1), in_scale(cb, 2));
        const double kp = std::abs(bs_par(cb, 0, 0.0));
        const double ki = std::abs(bs_par(cb, 1, 0.0));
        x1 = std::min(cap, ki * su * tc);
        o = std::min(cap, (kp + (ki * tc)) * su);
        break;
      }
      case Kernel::lead_lag2: {
        const double b1 = bs_par(cb, 0, 0.0);
        const double b2 = bs_par(cb, 1, 0.0);
        const double a1 = bs_par(cb, 2, 0.0);
        const double a2 = bs_par(cb, 3, 0.0);
        const auto [s1, s2] = bs_lead_lag2_states(su, a1, a2);
        x1 = s1;
        x2 = s2;
        o = su * bs_lead_lag2_peak(b1, b2, a1, a2);
        break;
      }
      case Kernel::max_gate:
      case Kernel::min_gate:
      case Kernel::select_switch:
        o = std::max(in_scale(cb, 0), in_scale(cb, 1));
        break;
      case Kernel::product:
        o = in_scale(cb, 0) * in_scale(cb, 1);
        break;
      case Kernel::divide: {
        const double d = in_scale(cb, 1);
        o = d > 0.0 ? in_scale(cb, 0) / d : in_scale(cb, 0);
        break;
      }
      case Kernel::sqrt:
        o = std::sqrt(su);
        break;
      case Kernel::var_clamp:
        o = std::min(su, std::max(in_scale(cb, 1), in_scale(cb, 2)));
        break;
      case Kernel::deadband:
      case Kernel::rate_limiter:
        o = su;
        break;
      case Kernel::table: {
        double m = 0.0;
        for (std::size_t k = 1; k < cb.par.size(); k += 2) {
          if (!std::isnan(cb.par[k])) {
            m = std::max(m, std::abs(cb.par[k]));
          }
        }
        o = m > 0.0 ? m : 1.0;
        break;
      }
      case Kernel::power: {
        const double e = bs_par(cb, 0, 1.0);
        o = std::pow(su, e);
        break;
      }
      case Kernel::timer:
        o = 1.0;  // seconds
        break;
    }
    // the exact estimates propagate along the chain; the power of two
    // at or below each is taken once, when DaeProblem::set_var_scale
    // stores it (rounding every block's output compounded down to 2x
    // per block)
    out.out[b] = o;
    out.x1[b] = x1 < 0.0 ? o : x1;
    out.x2[b] = x2;
    done[b] = 1;
  };
  // dependency order over every wire (also through the dynamic blocks,
  // which the evaluation order treats as leaves); a feedback loop is
  // broken at its lowest unscaled block, whose fed-back inputs read 1
  for (std::size_t placed = 0; placed < n;) {
    bool progress = false;
    for (std::size_t b = 0; b < n; ++b) {
      if (done[b] == 0 && ready(cg.blocks[b])) {
        scale_block(b);
        ++placed;
        progress = true;
      }
    }
    if (!progress) {
      for (std::size_t b = 0; b < n; ++b) {
        if (done[b] == 0) {
          scale_block(b);
          ++placed;
          break;
        }
      }
    }
  }
  return out;
}

}  // namespace gtopt::stab
