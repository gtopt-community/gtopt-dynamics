// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      block_kernels.cpp
 * @brief     The F5 block vocabulary of BlockDiagramDae
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * Kernels (block_graph.hpp) evaluated through one generic path: an
 * output (feedthrough kernels) or residual rows (dynamic kernels) with
 * their partials over the block inputs and the block's own unknowns; the
 * Jacobian is the reverse-mode product of those partials with the input
 * tangents (BlockDiagramDae::propagate).  Every entry is emitted in
 * every mode, so the recorded pattern never changes.
 *
 * Hybrid modes (zero crossings, held between events):
 *   max/min gate, switch, freeze: one root, the selection flips;
 *   var_clamp, deadband: two roots, as OutputClamp with the limits as
 *     inputs (var_clamp) or parameters (deadband);
 *   table: the segment; roots at its two breakpoints;
 *   rate_limiter: OutputClamp on in − x with [T·rmin, T·rmax];
 *   rate_integrator: OutputClamp on the rate k·in, then NonWindup on the
 *     position (4 roots);
 *   pi: OutputClamp on kp·in + x and the integrator hold of 421.5 §E.7
 *     (held while the output is at a limit and ki·in drives further):
 *     3 roots.
 *   pi_vl: pi with the clamp's limits as inputs (as var_clamp), the
 *     hold, and a freeze (in4 > thr): 4 roots.  Modes: [0] the clamp,
 *     [1] hold + 4·frozen (bk_pivl_*); the held band of a free mode
 *     beyond a limit in m_clamp_[b].held (its limits are inputs).
 *   lag_freeze: the freeze (1 root, mode [0]), then NonWindup on x
 *     when limited (2 roots).
 *   timer: running / reset (1 root at in = thr).
 */

#include <algorithm>
#include <cmath>
#include <format>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>

#include <gtopt_stability/models/block_diagram_dae.hpp>
#include <spdlog/spdlog.h>

namespace gtopt::stab
{

namespace
{

/// NaN (a parameter not given) reads as `dflt`.
double bk_or(double v, double dflt) noexcept
{
  return std::isnan(v) ? dflt : v;
}

double bk_z(std::span<const double> z, VarIdx v)
{
  return at(z, v);
}

/// Number of (x, y) points of a table block (leading non-NaN pairs).
int bk_points(const CompiledBlock& cb) noexcept
{
  int n = 0;
  while (n < 4 && !std::isnan(cb.par[2 * static_cast<std::size_t>(n)])
         && !std::isnan(cb.par[(2 * static_cast<std::size_t>(n)) + 1]))
  {
    ++n;
  }
  return n;
}

double bk_x(const CompiledBlock& cb, int i) noexcept
{
  return cb.par[2 * static_cast<std::size_t>(i)];
}

double bk_y(const CompiledBlock& cb, int i) noexcept
{
  return cb.par[(2 * static_cast<std::size_t>(i)) + 1];
}

/// lead_lag2 order: 2 (a2 > 0), 1 (a2 = 0 < a1), 0.
int bk_order(const CompiledBlock& cb) noexcept
{
  if (bk_or(cb.par[3], 0.0) > 0.0) {
    return 2;
  }
  return bk_or(cb.par[2], 0.0) > 0.0 ? 1 : 0;
}

/// Clamp-like mode roots of u in [lo, hi] (as OutputClamp::roots).
void bk_clamp_roots(int mode, double u, double lo, double hi, double* g)
{
  if (mode == 0) {
    g[0] = hi - u;
    g[1] = u - lo;
  } else if (mode > 0) {
    g[0] = u - hi;
    g[1] = 1.0;
  } else {
    g[0] = 1.0;
    g[1] = lo - u;
  }
}

bool bk_clamp_on_root(int& mode, int k)
{
  if (mode == 0) {
    mode = k == 0 ? 1 : -1;
    return true;
  }
  if ((mode > 0 && k == 0) || (mode < 0 && k == 1)) {
    mode = 0;
    return true;
  }
  return false;
}

int bk_clamp_mode(double u, double lo, double hi) noexcept
{
  if (u > hi) {
    return 1;
  }
  return u < lo ? -1 : 0;
}

/// bk_clamp_mode keeping `old` while u is within `band` of the surface it
/// was decided on (as OutputClamp::update; band 0: bk_clamp_mode).
int bk_clamp_mode_held(
    int old, double u, double lo, double hi, double band) noexcept
{
  return clamp_mode_holds(old, u, lo, hi, band) ? old
                                                : bk_clamp_mode(u, lo, hi);
}

/// A two-way switch decided by the sign of c re-decides only outside
/// the band (|c| > band; NaN re-decides, as before).
bool bk_outside_band(double c, double band) noexcept
{
  return !(std::abs(c) <= band);
}

/// PI hold (421.5 §E.7): held while the output is at limit c and ki·u
/// drives further into it.
int bk_hold(int c, double drive) noexcept
{
  if ((c > 0 && drive > 0.0) || (c < 0 && drive < 0.0)) {
    return c;
  }
  return 0;
}

/// pi sliding (BuildOptions::pi_sliding): the hold code of a pi sliding
/// on limit c (±1): ±2.  Held (±1) the state is frozen; sliding it tracks
/// the limit, x' = (lim − kp·u − x) / k_pi_slide_tau, the output stays at
/// the limit (the Filippov motion on v = lim when the held side moves v
/// inside and the free side, x' = ki·u, back out).
constexpr int k_pi_slide = 2;
/// Its tracking time constant [s].
constexpr double k_pi_slide_tau = 1e-4;

bool bk_sliding(int hold) noexcept
{
  return hold == k_pi_slide || hold == -k_pi_slide;
}

/// Sliding on limit c: how far v is inside it (>= 0 while sliding).
double bk_slide_gap(const OutputClamp& c, double v) noexcept
{
  return c.mode > 0 ? c.vmax - v : v - c.vmin;
}

/// Sliding on limit c: the free drive ki·u outward minus the tracking
/// rate; >= 0 while the free side still points out of the limit.
double bk_slide_drive(const OutputClamp& c, double drive, double gap) noexcept
{
  return (static_cast<double>(c.mode) * drive) - (gap / k_pi_slide_tau);
}

/// pi_vl second mode: the hold (−1, 0, +1) and the freeze in one int.
constexpr int k_pivl_frozen = 4;

bool bk_pivl_frozen(int m) noexcept
{
  return m > 1;
}

int bk_pivl_hold(int m) noexcept
{
  return bk_pivl_frozen(m) ? m - k_pivl_frozen : m;
}

int bk_pivl_mode(int hold, bool frozen) noexcept
{
  return hold + (frozen ? k_pivl_frozen : 0);
}

/// pi_vl exit hysteresis (parameter exit_hyst, default 0): the tracking
/// exit slack is (1 + h)·ki·in·t_track
double bk_pivl_hyst(double h) noexcept
{
  return 1.0 + bk_or(h, 0.0);
}

/// pi_vl limit tracking time constant [s] (parameter t_track; 0: off)
double bk_pivl_track(double t_track) noexcept
{
  return bk_or(t_track, 3e-5);
}

// sqrt with eps > 0: mode 0 (out = 0) until in rises above eps, mode 1
// (√in) until in falls below eps/2.  Rounding noise of an argument that
// sits at 0 (Imax² − Iq² with Iq on Imax) is not amplified by the √: in
// mode 0 out does not depend on in, in mode 1 in ≥ eps/2.  The exit is
// above 0 because such an argument returns to exactly 0 (the command
// re-clamps), which a root at 0 would never see cross.
double bk_sqrt_eps(double eps) noexcept
{
  return bk_or(eps, 0.0);
}

/// timer reset time constant [s] (parameter t_reset, default 1 ms)
double bk_timer_reset(double t) noexcept
{
  return bk_or(t, 1e-3);
}

/// in^n and its derivative: n an integer reads any sign of in; a
/// fractional n reads in <= 0 as 0 (derivative 0 there).
std::pair<double, double> bk_power(double in, double n) noexcept
{
  if (n == 0.0) {
    return {1.0, 0.0};
  }
  if (n == std::round(n)) {
    if (n == 1.0) {
      return {in, 1.0};
    }
    return {std::pow(in, n), n * std::pow(in, n - 1.0)};
  }
  if (in <= 0.0) {
    return {0.0, 0.0};
  }
  const double v = std::pow(in, n);
  return {v, n * v / in};
}

}  // namespace

double BlockDiagramDae::rate_integrator_row(const OutputClamp& c,
                                            double k,
                                            double u,
                                            Partials* d) noexcept
{
  // T x' = clip(k·in, rmin, rmax), the non-windup state free
  const double rate = k * u;
  if (d != nullptr && c.passes(rate)) {
    d->in[0] = -k;
  }
  return -c.out(rate);
}

void BlockDiagramDae::rate_integrator_roots(const OutputClamp& c,
                                            const NonWindup& nw,
                                            double k,
                                            double u,
                                            double x,
                                            std::span<double> g,
                                            double rc,
                                            bool floor)
{
  const double rate = k * u;
  c.roots(rate, g.subspan(0, 2));
  // the drive of the position is the rate the row integrates
  // (rate_integrator_row): the clamp's output, its held band included
  nw.roots(x, c.out(rate), g.subspan(2, 2), rc, floor);
}

bool BlockDiagramDae::generic(Kernel k) noexcept
{
  switch (k) {
    case Kernel::max_gate:
    case Kernel::min_gate:
    case Kernel::product:
    case Kernel::divide:
    case Kernel::sqrt:
    case Kernel::var_clamp:
    case Kernel::deadband:
    case Kernel::table:
    case Kernel::select_switch:
    case Kernel::rate_limiter:
    case Kernel::rate_integrator:
    case Kernel::pi:
    case Kernel::lead_lag2:
    case Kernel::freeze_integrator:
    case Kernel::rectifier_fex:
    case Kernel::rectifier_efd:
    case Kernel::saturation:
    case Kernel::pi_vl:
    case Kernel::lag_freeze:
    case Kernel::power:
    case Kernel::timer:
      return true;
    default:
      return false;
  }
}

double BlockDiagramDae::in_value(std::span<const double> z, int b, int k) const
{
  return source_value(
      z,
      m_g_.blocks[static_cast<std::size_t>(b)].in[static_cast<std::size_t>(k)]);
}

void BlockDiagramDae::gen_check(int b) const
{
  const auto& cb = m_g_.blocks[static_cast<std::size_t>(b)];
  const auto& p = cb.par;
  const auto fail = [&](std::string_view what)
  {
    throw std::invalid_argument(std::format(
        "{} '{}': block '{}': {}", m_g_.model, m_name_, cb.id, what));
  };
  switch (cb.kernel) {
    case Kernel::sqrt:
      if (!(bk_sqrt_eps(p[0]) >= 0.0)) {
        fail("sqrt needs eps >= 0");
      }
      break;
    case Kernel::table: {
      const int n = bk_points(cb);
      if (n < 2) {
        fail("a table needs at least 2 points");
      }
      for (int i = 1; i < n; ++i) {
        if (!(bk_x(cb, i) > bk_x(cb, i - 1))) {
          fail("table x values must increase");
        }
      }
      break;
    }
    case Kernel::deadband:
      if (!(bk_or(p[0], 0.0) <= bk_or(p[1], 0.0))) {
        fail("deadband lo must be <= hi");
      }
      break;
    case Kernel::rate_limiter:
      if (!(p[0] > 0.0)) {
        fail("rate_limiter needs t > 0");
      }
      if (bk_or(p[1], -1e30) > 0.0 || bk_or(p[2], 1e30) < 0.0) {
        fail("rate_limiter needs rmin <= 0 <= rmax");
      }
      break;
    case Kernel::rate_integrator:
      if (!(bk_or(p[1], 1.0) > 0.0)) {
        fail("rate_integrator needs t > 0");
      }
      if (bk_or(p[2], -1e30) > 0.0 || bk_or(p[3], 1e30) < 0.0) {
        fail("rate_integrator needs rmin <= 0 <= rmax");
      }
      break;
    case Kernel::pi:
      if (std::isnan(p[1])) {
        fail("pi needs ki");
      }
      break;
    case Kernel::freeze_integrator:
      if (!(bk_or(p[1], 1.0) > 0.0)) {
        fail("freeze_integrator needs t > 0");
      }
      break;
    case Kernel::pi_vl:
      if (std::isnan(p[1])) {
        fail("pi_vl needs ki");
      }
      if (bk_pivl_track(p[3]) < 0.0) {
        fail("pi_vl needs t_track >= 0");
      }
      if (!(bk_pivl_hyst(p[4]) >= 1.0)) {
        fail("pi_vl needs exit_hyst >= 0");
      }
      break;
    case Kernel::lag_freeze:
      if (!(p[1] > 0.0)) {
        fail("lag_freeze needs t > 0");
      }
      break;
    case Kernel::power:
      if (std::isnan(p[0])) {
        fail("power needs n");
      }
      break;
    case Kernel::timer:
      if (!(bk_timer_reset(p[1]) > 0.0)) {
        fail("timer needs t_reset > 0");
      }
      break;
    case Kernel::lead_lag2: {
      const double b1 = bk_or(p[0], 0.0);
      const double b2 = bk_or(p[1], 0.0);
      const double a1 = bk_or(p[2], 0.0);
      const double a2 = bk_or(p[3], 0.0);
      if (a1 < 0.0 || a2 < 0.0) {
        fail("lead_lag2 needs a1, a2 >= 0");
      }
      const int order = bk_order(cb);
      if ((order < 2 && b2 != 0.0) || (order == 0 && b1 != 0.0)) {
        fail("lead_lag2 numerator of higher order than its denominator");
      }
      break;
    }
    default:
      break;
  }
}

double BlockDiagramDae::gen_mass(int b, int r) const noexcept
{
  const auto& cb = m_g_.blocks[static_cast<std::size_t>(b)];
  const auto& p = cb.par;
  switch (cb.kernel) {
    case Kernel::rate_limiter:
      return p[0];
    case Kernel::rate_integrator:
    case Kernel::freeze_integrator:
      return bk_or(p[1], 1.0);
    case Kernel::pi:
    case Kernel::pi_vl:
    case Kernel::timer:
      return 1.0;
    case Kernel::lag_freeze:
      return p[1];
    case Kernel::lead_lag2: {
      const int order = bk_order(cb);
      if (order == 2) {
        return r == 0 ? 1.0 : p[3];
      }
      return order == 1 && r == 0 ? p[2] : 0.0;
    }
    default:
      return 0.0;
  }
}

double BlockDiagramDae::gen_out(std::span<const double> z,
                                int b,
                                Partials* d) const
{
  const auto bi = static_cast<std::size_t>(b);
  const auto& cb = m_g_.blocks[bi];
  const auto& p = cb.par;
  const int mode = m_mode_[bi][0];
  Partials dummy {};
  Partials& dp = d != nullptr ? *d : dummy;
  const auto u = [&](int k) { return in_value(z, b, k); };
  switch (cb.kernel) {
    case Kernel::max_gate:
    case Kernel::min_gate:
    case Kernel::select_switch: {
      const int sel = mode == 0 ? 0 : 1;
      dp.in[static_cast<std::size_t>(sel)] = 1.0;
      return u(sel);
    }
    case Kernel::product: {
      const double a = u(0);
      const double c = u(1);
      dp.in[0] = c;
      dp.in[1] = a;
      return a * c;
    }
    case Kernel::divide: {
      const double a = u(0);
      const double c = u(1);
      dp.in[0] = 1.0 / c;
      dp.in[1] = -a / (c * c);
      return a / c;
    }
    case Kernel::sqrt: {
      const double a = u(0);
      if (a <= 0.0 || (mode == 0 && bk_sqrt_eps(p[0]) > 0.0)) {
        return 0.0;
      }
      const double r = std::sqrt(a);
      dp.in[0] = 0.5 / r;
      return r;
    }
    case Kernel::rectifier_fex: {
      const auto [f, df] = rectifier_fex(u(0));
      dp.in[0] = df;
      return f;
    }
    case Kernel::rectifier_efd: {
      const auto r = rectifier_efd(u(0), u(1));
      dp.in[0] = r.d_ve;
      dp.in[1] = r.d_c;
      return r.efd;
    }
    case Kernel::saturation: {
      const auto [se, dse] = saturation(b, u(0));
      dp.in[0] = dse;
      return se;
    }
    case Kernel::power: {
      const auto [v, dv] = bk_power(u(0), p[0]);
      dp.in[0] = dv;
      return v;
    }
    case Kernel::var_clamp: {
      // the mode's bound; free and beyond a bound: a crossing the roots
      // missed (stepped over), the output still holds it.  Free and held
      // beyond a bound by `update` (m_mode_[bi][1], as OutputClamp::held):
      // the free law out to the band, no kink inside the mode
      const double h = m_mode_[bi][1] != 0 ? mode_hold_tol() : 0.0;
      if (mode > 0) {
        dp.in[2] = 1.0;
        return u(2);
      }
      if (mode < 0) {
        dp.in[1] = 1.0;
        return u(1);
      }
      if (u(0) > u(2) + h) {
        dp.in[2] = 1.0;
        return u(2) + h;
      }
      if (u(0) < u(1) - h) {
        dp.in[1] = 1.0;
        return u(1) - h;
      }
      dp.in[0] = 1.0;
      return u(0);
    }
    case Kernel::deadband: {
      // lo == hi: no band, out = in − lo without modes (a zero-wide band
      // has no inside to cross: its roots would meet at one point and the
      // mode could stick at 0 when the input passes through it)
      if (mode == 0 && bk_or(p[0], 0.0) < bk_or(p[1], 0.0)) {
        return 0.0;
      }
      dp.in[0] = 1.0;
      if (!(bk_or(p[0], 0.0) < bk_or(p[1], 0.0))) {
        return u(0) - bk_or(p[0], 0.0);
      }
      return u(0) - (mode > 0 ? bk_or(p[1], 0.0) : bk_or(p[0], 0.0));
    }
    case Kernel::table: {
      const int n = bk_points(cb);
      const int s = std::clamp(mode, 0, n);
      if (s == 0) {
        return bk_y(cb, 0);
      }
      if (s == n) {
        return bk_y(cb, n - 1);
      }
      const double x0 = bk_x(cb, s - 1);
      const double y0 = bk_y(cb, s - 1);
      const double slope = (bk_y(cb, s) - y0) / (bk_x(cb, s) - x0);
      dp.in[0] = slope;
      return y0 + (slope * (u(0) - x0));
    }
    case Kernel::pi: {
      const auto& c = m_clamp_[bi];
      const double kp = bk_or(p[0], 0.0);
      const double v = (kp * u(0)) + bk_z(z, var_of(bi));
      if (c.passes(v)) {
        dp.in[0] = kp;
        dp.x1 = 1.0;
      }
      return c.out(v);
    }
    case Kernel::pi_vl: {
      // the clamp's mode; free and beyond a limit: a crossing the roots
      // missed (stepped over), the output still holds it (as var_clamp).
      // Free and held beyond a limit by `update` (m_clamp_[bi].held, as
      // OutputClamp::held): the free law out to the band, no kink inside
      // the mode
      const double kp = bk_or(p[0], 0.0);
      const double v = (kp * u(0)) + bk_z(z, var_of(bi));
      const double h = m_clamp_[bi].held;
      if (mode > 0) {
        dp.in[2] = 1.0;
        return u(2);
      }
      if (mode < 0) {
        dp.in[1] = 1.0;
        return u(1);
      }
      if (v > u(2) + h) {
        dp.in[2] = 1.0;
        return u(2) + h;
      }
      if (v < u(1) - h) {
        dp.in[1] = 1.0;
        return u(1) - h;
      }
      dp.in[0] = kp;
      dp.x1 = 1.0;
      return v;
    }
    case Kernel::lead_lag2: {
      const double x1 = bk_z(z, var_of(bi));
      const double x2 = bk_z(z, m_var2_[bi].value());
      const double b1 = bk_or(p[0], 0.0);
      dp.x1 = 1.0;
      switch (bk_order(cb)) {
        case 2: {
          const double a1 = bk_or(p[2], 0.0);
          const double q = bk_or(p[1], 0.0) / p[3];  // b2 / a2
          dp.in[0] = q;
          dp.x1 = 1.0 - q;
          dp.x2 = b1 - (q * a1);
          return x1 + (b1 * x2) + (q * (u(0) - x1 - (a1 * x2)));
        }
        case 1:
          dp.x2 = b1;
          return x1 + (b1 * x2);
        default:
          return x1;
      }
    }
    default:
      break;
  }
  throw std::logic_error("gen_out: not a generic feedthrough kernel");
}

double BlockDiagramDae::gen_row(std::span<const double> z,
                                int b,
                                int r,
                                Partials* d) const
{
  const auto bi = static_cast<std::size_t>(b);
  const auto& cb = m_g_.blocks[bi];
  const auto& p = cb.par;
  Partials dummy {};
  Partials& dp = d != nullptr ? *d : dummy;
  const auto u = [&](int k) { return in_value(z, b, k); };
  const double x = bk_z(z, var_of(bi));
  switch (cb.kernel) {
    case Kernel::rate_limiter: {
      // T x' = clip(u − x, T rmin, T rmax)
      const auto& c = m_clamp_[bi];
      const double rate = u(0) - x;
      if (c.passes(rate)) {
        dp.x1 = 1.0;
        dp.in[0] = -1.0;
      }
      return -c.out(rate);
    }
    case Kernel::rate_integrator:
      if (!m_nonwindup_[bi].free()) {
        return 0.0;
      }
      return rate_integrator_row(m_clamp_[bi], bk_or(p[0], 1.0), u(0), &dp);
    case Kernel::pi: {
      if (bk_sliding(m_mode_[bi][1])) {
        // x' = (lim − v) / tau, v = kp·u + x
        const auto& c = m_clamp_[bi];
        const double kp = bk_or(p[0], 0.0);
        const double lim = c.mode > 0 ? c.vmax : c.vmin;
        dp.in[0] = kp / k_pi_slide_tau;
        dp.x1 = 1.0 / k_pi_slide_tau;
        return ((kp * u(0)) + x - lim) / k_pi_slide_tau;
      }
      if (m_mode_[bi][1] != 0) {
        return 0.0;
      }
      dp.in[0] = -p[1];
      return -(p[1] * u(0));
    }
    case Kernel::freeze_integrator: {
      if (m_mode_[bi][0] != 0) {
        return 0.0;
      }
      const double k = bk_or(p[0], 1.0);
      dp.in[0] = -k;
      return -(k * u(0));
    }
    case Kernel::timer: {
      // running (mode 1): x' = 1; reset: x' = −x / t_reset
      if (m_mode_[bi][0] != 0) {
        return -1.0;
      }
      const double tr = bk_timer_reset(p[1]);
      dp.x1 = 1.0 / tr;
      return x / tr;
    }
    case Kernel::pi_vl: {
      // x' = ki·in, unless frozen or held at a limit; held, x tracks the
      // limit with t_track (bk_pivl_track) while v is inside it
      const int m1 = m_mode_[bi][1];
      if (bk_pivl_frozen(m1)) {
        return 0.0;
      }
      const int hold = bk_pivl_hold(m1);
      if (hold == 0) {
        dp.in[0] = -p[1];
        return -(p[1] * u(0));
      }
      const double tau = bk_pivl_track(p[3]);
      if (!(tau > 0.0)) {
        return 0.0;
      }
      const double kp = bk_or(p[0], 0.0);
      const double v = (kp * u(0)) + bk_z(z, var_of(bi));
      const int lim = hold > 0 ? 2 : 1;
      const double track = (u(lim) - v) / tau;
      const double free = p[1] * u(0);
      // upper: rate = min(free, max(0, track)); lower: max(free, min(0, ·))
      const bool inside = hold > 0 ? track > 0.0 : track < 0.0;
      if (!inside) {
        return 0.0;
      }
      if (hold > 0 ? free < track : free > track) {
        dp.in[0] = -p[1];
        return -free;
      }
      dp.x1 = 1.0 / tau;
      dp.in[0] = kp / tau;
      dp.in[static_cast<std::size_t>(lim)] = -1.0 / tau;
      return -track;
    }
    case Kernel::lag_freeze: {
      // T x' = k·in − x, unless frozen or at a non-windup limit
      if (m_mode_[bi][0] != 0 || !m_nonwindup_[bi].free()) {
        return 0.0;
      }
      const double k = bk_or(p[0], 1.0);
      dp.x1 = 1.0;
      dp.in[0] = -k;
      return x - (k * u(0));
    }
    case Kernel::lead_lag2: {
      const double x2 = bk_z(z, m_var2_[bi].value());
      const double a1 = bk_or(p[2], 0.0);
      switch (bk_order(cb)) {
        case 2:
          if (r == 0) {  // x1' = x2
            dp.x2 = -1.0;
            return -x2;
          }
          // a2 x2' = u − x1 − a1 x2
          dp.x1 = 1.0;
          dp.x2 = a1;
          dp.in[0] = -1.0;
          return x + (a1 * x2) - u(0);
        case 1:
          if (r == 0) {  // a1 x1' = u − x1
            dp.x1 = 1.0;
            dp.in[0] = -1.0;
            return x - u(0);
          }
          // x2 = x1' = (u − x1) / a1 (algebraic)
          dp.x2 = 1.0;
          dp.x1 = 1.0 / a1;
          dp.in[0] = -1.0 / a1;
          return x2 - ((u(0) - x) / a1);
        default:
          if (r == 0) {
            dp.x1 = 1.0;
            dp.in[0] = -1.0;
            return x - u(0);
          }
          dp.x2 = 1.0;
          return x2;
      }
    }
    default:
      break;
  }
  throw std::logic_error("gen_row: not a generic dynamic kernel");
}

void BlockDiagramDae::gen_jacobian_row(std::span<const double> z,
                                       int b,
                                       int r,
                                       Lin& row) const
{
  const auto bi = static_cast<std::size_t>(b);
  const auto& cb = m_g_.blocks[bi];
  Partials d {};
  (void)gen_row(z, b, r, &d);
  row.add(var_of(bi), d.x1);
  if (const MaybeVar x2 = m_var2_[bi]; x2) {
    row.add(x2.value(), d.x2);
  }
  std::array<double, k_graph_max_blocks> adj_out {};
  std::array<bool, k_graph_max_blocks> touched {};
  for (int k = 0; k < cb.nin; ++k) {
    const auto kk = static_cast<std::size_t>(k);
    reverse_source(z, cb.in[kk], d.in[kk], row, adj_out, touched);
  }
  propagate(z, adj_out, touched, row);
}

void BlockDiagramDae::gen_roots(std::span<const double> z,
                                int b,
                                std::span<double> g) const
{
  const auto bi = static_cast<std::size_t>(b);
  const auto& cb = m_g_.blocks[bi];
  const auto& p = cb.par;
  const int mode = m_mode_[bi][0];
  const auto u = [&](int k) { return in_value(z, b, k); };
  switch (cb.kernel) {
    case Kernel::max_gate:
    case Kernel::min_gate:
      g[0] = u(0) - u(1);
      return;
    case Kernel::select_switch:
      g[0] = u(2) - bk_or(p[0], 0.0);
      return;
    case Kernel::sqrt:  // eps > 0 only: enter at eps, leave at eps/2
      g[0] = u(0) - bk_sqrt_eps(p[0]);
      g[1] = u(0) - (0.5 * bk_sqrt_eps(p[0]));
      return;
    case Kernel::freeze_integrator:
      g[0] = u(1) - bk_or(p[2], 0.5);
      return;
    case Kernel::timer:
      g[0] = u(0) - bk_or(p[0], 0.0);
      return;
    case Kernel::lag_freeze: {
      g[0] = u(1) - bk_or(p[2], 0.5);
      if (cb.limit == LimitKind::nonwindup) {
        const double x = bk_z(z, var_of(bi));
        m_nonwindup_[bi].roots(x,
                               (bk_or(p[0], 1.0) * u(0)) - x,
                               g.subspan(1, 2),
                               roundoff_factor(),
                               release_floor());
      }
      return;
    }
    case Kernel::pi_vl: {
      const double a = u(0);
      const double v = (bk_or(p[0], 0.0) * a) + bk_z(z, var_of(bi));
      bk_clamp_roots(mode, v, u(1), u(2), g.data());
      // tracking a limit, v sits inside it by up to ki·in·t_track: it
      // leaves the limit when the tracking would outrun the free rate
      const int hold = bk_pivl_hold(m_mode_[bi][1]);
      const double tau = bk_pivl_track(p[3]);
      const double slack = p[1] * a * tau * bk_pivl_hyst(p[4]);
      if (tau > 0.0 && hold > 0 && mode > 0) {
        g[0] += slack;
      } else if (tau > 0.0 && hold < 0 && mode < 0) {
        g[1] -= slack;
      }
      g[2] = mode != 0 ? p[1] * a : 1.0;
      g[3] = u(3) - bk_or(p[2], 0.5);
      return;
    }
    case Kernel::var_clamp:
      bk_clamp_roots(mode, u(0), u(1), u(2), g.data());
      return;
    case Kernel::deadband:
      bk_clamp_roots(mode, u(0), bk_or(p[0], 0.0), bk_or(p[1], 0.0), g.data());
      return;
    case Kernel::table: {
      const int n = bk_points(cb);
      const double a = u(0);
      g[0] = mode > 0 ? a - bk_x(cb, mode - 1) : 1.0;
      g[1] = mode < n ? bk_x(cb, mode) - a : 1.0;
      return;
    }
    case Kernel::rate_limiter:
      m_clamp_[bi].roots(u(0) - bk_z(z, var_of(bi)), g);
      return;
    case Kernel::rate_integrator:
      rate_integrator_roots(m_clamp_[bi],
                            m_nonwindup_[bi],
                            bk_or(p[0], 1.0),
                            u(0),
                            bk_z(z, var_of(bi)),
                            g,
                            roundoff_factor(),
                            release_floor());
      return;
    case Kernel::pi: {
      const double a = u(0);
      const auto& c = m_clamp_[bi];
      if (bk_sliding(m_mode_[bi][1])) {
        // sliding: v back beyond the limit (held), or the free side
        // turning inside (free)
        const double gap =
            bk_slide_gap(c, (bk_or(p[0], 0.0) * a) + bk_z(z, var_of(bi)));
        g[0] = c.mode > 0 ? gap : 1.0;
        g[1] = c.mode < 0 ? gap : 1.0;
        g[2] = bk_slide_drive(c, p[1] * a, gap);
        return;
      }
      c.roots((bk_or(p[0], 0.0) * a) + bk_z(z, var_of(bi)), g.subspan(0, 2));
      g[2] = c.mode != 0 ? p[1] * a : 1.0;
      return;
    }
    default:
      return;
  }
}

int BlockDiagramDae::gen_hold_sign(int b, int k) const noexcept
{
  const auto bi = static_cast<std::size_t>(b);
  const auto& cb = m_g_.blocks[bi];
  const int mode = m_mode_[bi][0];
  const int m1 = m_mode_[bi][1];
  // the hold root of a PI at limit c (421.5 §E.7): g = ki·u, held (hold
  // = c) while it drives further into c; constant 1 while free
  const auto drive_sign = [](int c, int hold) noexcept
  {
    if (c == 0) {
      return 0;
    }
    return hold != 0 ? c : -c;
  };
  switch (cb.kernel) {
    // g = u0 − u1: mode 0 while u0 > u1 (max) / u0 < u1 (min)
    case Kernel::max_gate:
      return mode == 0 ? 1 : -1;
    case Kernel::min_gate:
      return mode == 0 ? -1 : 1;
    // g = in3 − thr: mode 0 (in1) while g > 0
    case Kernel::select_switch:
      return mode == 0 ? 1 : -1;
    // g = in − thr: mode 1 (frozen / counting) while g > 0
    case Kernel::freeze_integrator:
    case Kernel::timer:
      return mode != 0 ? 1 : -1;
    case Kernel::lag_freeze:
      if (k == 0) {
        return mode != 0 ? 1 : -1;
      }
      return m_nonwindup_[bi].hold_sign();
    // bk_clamp_roots / OutputClamp::roots / the table's segment edges:
    // positive while the mode holds
    case Kernel::var_clamp:
    case Kernel::deadband:
    case Kernel::rate_limiter:
    case Kernel::table:
      return 1;
    case Kernel::rate_integrator:
      return k < 2 ? OutputClamp::hold_sign() : m_nonwindup_[bi].hold_sign();
    case Kernel::pi:  // the output clamp and the hold, outside sliding
      if (bk_sliding(m1)) {
        return 0;
      }
      return k < 2 ? 1 : drive_sign(m_clamp_[bi].mode, m1);
    case Kernel::pi_vl:
      if (k < 2) {
        return 1;
      }
      if (k == 2) {
        return drive_sign(mode, bk_pivl_hold(m1));
      }
      return bk_pivl_frozen(m1) ? 1 : -1;
    default:  // sqrt: its own hysteresis (enter at eps, leave at eps/2)
      return 0;
  }
}

RootPolicy BlockDiagramDae::kernel_root_policy(Kernel kernel,
                                               LimitKind /*limit*/,
                                               int k) noexcept
{
  switch (kernel) {
    case Kernel::limiter:
    case Kernel::var_clamp:
    case Kernel::deadband:
    case Kernel::rate_limiter:
      return OutputClamp::policy();
    case Kernel::max_gate:
    case Kernel::min_gate:
    case Kernel::select_switch:
      return RootPolicy::held(
          "gate / select switch: the sign of its comparison in the mode");
    case Kernel::freeze_integrator:
    case Kernel::timer:
      return RootPolicy::held("in - thr: one function on both sides");
    case Kernel::table:
      return RootPolicy::held(
          "table segment edges: positive while in the segment");
    case Kernel::lag:
    case Kernel::integrator:
    case Kernel::exciter_field_vl:
      return NonWindup::policy();
    case Kernel::lag_freeze:
      if (k == 0) {
        return RootPolicy::held("freeze in2 - thr: one function on both sides");
      }
      return NonWindup::policy();
    case Kernel::rate_integrator:
      return k < 2 ? OutputClamp::policy() : NonWindup::policy();
    case Kernel::pi:
    case Kernel::pi_vl:
      if (k < 2) {
        return RootPolicy::held(
            "PI output clamp: positive while the mode holds (sign 0 while "
            "a pi slides on its limit)");
      }
      if (k == 2) {
        return RootPolicy::held(
            "PI hold ki*u (421.5 E.7): held while it drives into the limit");
      }
      return RootPolicy::held("freeze in4 - thr: one function on both sides");
    case Kernel::sqrt:
      return RootPolicy::not_held(
          "own hysteresis: enters at eps, leaves at eps/2");
    default:  // no roots
      return {};
  }
}

bool BlockDiagramDae::gen_on_root(int b, int k, std::span<double> z)
{
  const auto bi = static_cast<std::size_t>(b);
  const auto& cb = m_g_.blocks[bi];
  auto& mode = m_mode_[bi][0];
  switch (cb.kernel) {
    case Kernel::max_gate:
    case Kernel::min_gate:
    case Kernel::select_switch:
    case Kernel::freeze_integrator:
    case Kernel::timer:
      mode = mode == 0 ? 1 : 0;
      return true;
    case Kernel::sqrt:
      if (k == 0 && mode == 0) {
        mode = 1;
        return true;
      }
      if (k == 1 && mode == 1) {
        mode = 0;
        return true;
      }
      return false;
    case Kernel::var_clamp:
      m_mode_[bi][1] = 0;  // the held band of gen_update
      return bk_clamp_on_root(mode, k);
    case Kernel::deadband:
      return bk_clamp_on_root(mode, k);
    case Kernel::table:
      mode += k == 0 ? -1 : 1;
      return true;
    case Kernel::rate_limiter:
      return m_clamp_[bi].on_root(k);
    case Kernel::rate_integrator: {
      if (k < 2) {
        return m_clamp_[bi].on_root(k);
      }
      // the drive of the roots (rate_integrator_roots): the rate clamp's
      // output, the rate the row integrates
      const double r =
          m_clamp_[bi].out(bk_or(cb.par[0], 1.0) * in_value(z, b, 0));
      return m_nonwindup_[bi].on_root(k - 2,
                                      at(z, var_of(bi)),
                                      r,
                                      mode_hold_tol(),
                                      roundoff_factor(),
                                      release_floor());
    }
    case Kernel::pi: {
      auto& hold = m_mode_[bi][1];
      auto& c = m_clamp_[bi];
      if (bk_sliding(hold)) {
        if (k == 2) {  // the free side points inside: free
          c.mode = 0;
          hold = 0;
        } else {  // v beyond the limit again: clamped, held
          hold = bk_hold(c.mode, cb.par[1] * in_value(z, b, 0));
        }
        return true;
      }
      if (k < 2) {
        const int held = hold;
        const bool changed = c.on_root(k);
        if (m_pi_sliding_ && changed && c.mode == 0 && held != 0) {
          // released while held: the free side (x' = ki·u, the hold's
          // drive) points back out, so v slides on the limit
          c.mode = held;
          hold = k_pi_slide * held;
          return true;
        }
        hold = bk_hold(c.mode, cb.par[1] * in_value(z, b, 0));
        return changed;
      }
      hold = hold != 0 ? 0 : m_clamp_[bi].mode;
      return true;
    }
    case Kernel::pi_vl: {
      auto& m1 = m_mode_[bi][1];
      const bool frozen = bk_pivl_frozen(m1);
      if (k < 2) {
        m_clamp_[bi].held = 0.0;  // the held band of gen_update
        const bool changed = bk_clamp_on_root(mode, k);
        m1 = bk_pivl_mode(bk_hold(mode, cb.par[1] * in_value(z, b, 0)), frozen);
        return changed;
      }
      if (k == 2) {
        m1 = bk_pivl_mode(bk_pivl_hold(m1) != 0 ? 0 : mode, frozen);
        return true;
      }
      m1 = bk_pivl_mode(bk_pivl_hold(m1), !frozen);
      return true;
    }
    case Kernel::lag_freeze: {
      if (k == 0) {
        mode = mode == 0 ? 1 : 0;
        return true;
      }
      double& x = at(z, var_of(bi));
      const double f = (bk_or(cb.par[0], 1.0) * in_value(z, b, 0)) - x;
      return m_nonwindup_[bi].on_root(
          k - 1, x, f, mode_hold_tol(), roundoff_factor(), release_floor());
    }
    default:
      return false;
  }
}

bool BlockDiagramDae::gen_update(std::span<const double> z, int b)
{
  const auto bi = static_cast<std::size_t>(b);
  const auto& cb = m_g_.blocks[bi];
  const auto& p = cb.par;
  auto& mode = m_mode_[bi][0];
  const int old0 = mode;
  const int old1 = m_mode_[bi][1];
  const auto u = [&](int k) { return in_value(z, b, k); };
  // DaeOptions::mode_hold: a mode within the band of its surface keeps
  // the decision it has (the root scale of block graphs is 1)
  const double band = mode_hold_tol();
  switch (cb.kernel) {
    case Kernel::max_gate: {
      const double a = u(0);
      const double c = u(1);
      if (a != c && bk_outside_band(a - c, band)) {
        mode = a > c ? 0 : 1;
      }
      break;
    }
    case Kernel::min_gate: {
      const double a = u(0);
      const double c = u(1);
      if (a != c && bk_outside_band(a - c, band)) {
        mode = a < c ? 0 : 1;
      }
      break;
    }
    case Kernel::sqrt:
      if (bk_sqrt_eps(p[0]) > 0.0) {
        if (mode == 0 && u(0) > bk_sqrt_eps(p[0])) {
          mode = 1;
        } else if (mode == 1 && u(0) < 0.5 * bk_sqrt_eps(p[0])) {
          mode = 0;
        }
      }
      break;
    case Kernel::select_switch: {
      const double c = u(2) - bk_or(p[0], 0.0);
      if (c != 0.0 && bk_outside_band(c, band)) {
        mode = c > 0.0 ? 0 : 1;
      }
      break;
    }
    case Kernel::freeze_integrator: {
      const double c = u(1) - bk_or(p[2], 0.5);
      if (c != 0.0 && bk_outside_band(c, band)) {
        mode = c > 0.0 ? 1 : 0;
      }
      break;
    }
    case Kernel::timer: {
      const double c = u(0) - bk_or(p[0], 0.0);
      if (c != 0.0 && bk_outside_band(c, band)) {
        mode = c > 0.0 ? 1 : 0;
      }
      break;
    }
    case Kernel::lag_freeze: {
      const double c = u(1) - bk_or(p[2], 0.5);
      if (c != 0.0 && bk_outside_band(c, band)) {
        mode = c > 0.0 ? 1 : 0;
      }
      if (cb.limit == LimitKind::nonwindup) {
        const double x = bk_z(z, var_of(bi));
        const bool changed = m_nonwindup_[bi].update(
            x, (bk_or(p[0], 1.0) * u(0)) - x, band, roundoff_factor());
        return changed || mode != old0;
      }
      break;
    }
    case Kernel::pi_vl: {
      const double a = u(0);
      const double v = (bk_or(p[0], 0.0) * a) + bk_z(z, var_of(bi));
      mode = bk_clamp_mode_held(old0, v, u(1), u(2), band);
      // held and tracking, v sits inside the limit by up to ki·in·t_track:
      // still on it, as the exit roots of gen_roots say (an update at any
      // other event must not release the hold)
      if (const double tau = bk_pivl_track(p[3]); mode == 0 && tau > 0.0) {
        const int hold = bk_pivl_hold(old1);
        const double slack = p[1] * a * tau * bk_pivl_hyst(p[4]);
        if (hold > 0 && old0 > 0 && v - u(2) + slack >= 0.0) {
          mode = 1;
        } else if (hold < 0 && old0 < 0 && u(1) - v - slack >= 0.0) {
          mode = -1;
        }
      }
      bool frozen = bk_pivl_frozen(old1);
      if (const double c = u(3) - bk_or(p[2], 0.5);
          c != 0.0 && bk_outside_band(c, band))
      {
        frozen = c > 0.0;
      }
      // the hold decided at the limit stands while ki·u is in the band
      int hold = bk_hold(mode, p[1] * a);
      if (mode == old0 && !bk_outside_band(p[1] * a, band) && band > 0.0) {
        hold = bk_pivl_hold(old1);
      }
      m_mode_[bi][1] = bk_pivl_mode(hold, frozen);
      // free and held beyond a limit (band > 0 only): gen_out keeps the
      // free law out to the band (not a change of the mode: as
      // OutputClamp::update)
      m_clamp_[bi].held = mode == 0 && (v > u(2) || v < u(1)) ? band : 0.0;
      return mode != old0 || m_mode_[bi][1] != old1;
    }
    case Kernel::var_clamp:
      mode = bk_clamp_mode_held(mode, u(0), u(1), u(2), band);
      // free and held beyond a bound (band > 0 only): gen_out keeps the
      // free law out to the band (not a change of the mode: as
      // OutputClamp::update)
      m_mode_[bi][1] = mode == 0 && (u(0) > u(2) || u(0) < u(1)) ? 1 : 0;
      break;
    case Kernel::deadband:
      mode = bk_clamp_mode_held(
          mode, u(0), bk_or(p[0], 0.0), bk_or(p[1], 0.0), band);
      break;
    case Kernel::table: {
      const int n = bk_points(cb);
      const double a = u(0);
      // the segment decided stands while a is within the band of its
      // edges (band 0: re-derived, as before)
      const bool in_lo = mode <= 0 || a >= bk_x(cb, mode - 1) - band;
      const bool in_hi = mode >= n || a < bk_x(cb, mode) + band;
      if (band > 0.0 && in_lo && in_hi) {
        break;
      }
      int s = 0;
      while (s < n && a >= bk_x(cb, s)) {
        ++s;
      }
      mode = s;
      break;
    }
    case Kernel::rate_limiter:
      return m_clamp_[bi].update(u(0) - bk_z(z, var_of(bi)), band);
    case Kernel::rate_integrator: {
      const double rate = bk_or(p[0], 1.0) * u(0);
      bool changed = m_clamp_[bi].update(rate, band);
      // the rate the row integrates (rate_integrator_row), as the roots
      const double r = m_clamp_[bi].out(rate);
      changed = m_nonwindup_[bi].update(
                    bk_z(z, var_of(bi)), r, band, roundoff_factor())
          || changed;
      return changed;
    }
    case Kernel::pi: {
      const double a = u(0);
      auto& c = m_clamp_[bi];
      auto& hold = m_mode_[bi][1];
      const double v = (bk_or(p[0], 0.0) * a) + bk_z(z, var_of(bi));
      if (m_pi_sliding_ && old1 != 0) {
        const int old_c = c.mode;
        // held or sliding on limit c: the same three outcomes as the
        // roots (beyond: held; inside with the free side out: sliding;
        // else free)
        const double gap = bk_slide_gap(c, v);
        if (gap < 0.0) {
          hold = bk_hold(c.mode, p[1] * a);
        } else if (bk_slide_drive(c, p[1] * a, gap) >= 0.0) {
          hold = k_pi_slide * c.mode;
        } else {
          c.mode = 0;
          hold = 0;
        }
        return c.mode != old_c || hold != old1;
      }
      const bool changed = c.update(v, band);
      // the hold decided at the limit stands while ki·u is in the band
      if (changed || band <= 0.0 || bk_outside_band(p[1] * a, band)) {
        hold = bk_hold(c.mode, p[1] * a);
      }
      return changed || hold != old1;
    }
    case Kernel::rectifier_fex:
      // IN >= 1: no field voltage left (FEX = 0); said once per device
      if (m_mode_[bi][1] == 0 && u(0) >= 1.0) {
        m_mode_[bi][1] = 1;
        spdlog::warn(
            "{} '{}': rectifier loading IN = {:.3f} >= 1 at block '{}': "
            "FEX = 0, the exciter output collapses",
            m_g_.model,
            m_name_,
            u(0),
            cb.id);
      }
      return false;
    default:
      break;
  }
  return mode != old0;
}

bool BlockDiagramDae::switch_mode_t0(std::span<const double> z, int b)
{
  const auto bi = static_cast<std::size_t>(b);
  const auto& cb = m_g_.blocks[bi];
  auto& mode = m_mode_[bi][0];
  const int old = mode;
  if (cb.kernel == Kernel::sqrt) {  // eps > 0: on above eps
    const double eps = bk_sqrt_eps(cb.par[0]);
    mode = eps > 0.0 && in_value(z, b, 0) > eps ? 1 : 0;
    return mode != old;
  }
  if (cb.kernel != Kernel::select_switch) {
    return false;
  }
  mode = in_value(z, b, 2) > bk_or(cb.par[0], 0.0) ? 0 : 1;
  return mode != old;
}

std::expected<void, std::string> BlockDiagramDae::gen_init_forward(
    std::span<double> z, int b)
{
  const auto bi = static_cast<std::size_t>(b);
  const auto& cb = m_g_.blocks[bi];
  switch (cb.kernel) {
    case Kernel::select_switch:
    case Kernel::sqrt:
      (void)switch_mode_t0(z, b);
      break;
    case Kernel::rate_limiter:
      at(z, var_of(bi)) = in_value(z, b, 0);
      break;
    case Kernel::timer:
      // a steady state only while stopped (in <= thr): x = 0
      if (in_value(z, b, 0) > bk_or(cb.par[0], 0.0)) {
        return std::unexpected(std::format(
            "{} '{}': timer '{}' runs at t = 0 (input {} > {}): not a steady "
            "state",
            m_g_.model,
            m_name_,
            cb.id,
            in_value(z, b, 0),
            bk_or(cb.par[0], 0.0)));
      }
      at(z, var_of(bi)) = 0.0;
      break;
    case Kernel::lead_lag2:
      at(z, var_of(bi)) = in_value(z, b, 0);
      at(z, m_var2_[bi].value()) = 0.0;
      break;
    case Kernel::lag_freeze: {
      const double v = bk_or(cb.par[0], 1.0) * in_value(z, b, 0);
      if (cb.limit == LimitKind::nonwindup && (v > cb.vmax || v < cb.vmin)) {
        return std::unexpected(
            std::format("{} '{}': block '{}' starts at {}, outside [{}, {}]",
                        m_g_.model,
                        m_name_,
                        cb.id,
                        v,
                        cb.vmin,
                        cb.vmax));
      }
      at(z, var_of(bi)) = v;
      break;
    }
    case Kernel::rate_integrator:
    case Kernel::pi:
    case Kernel::pi_vl:
    case Kernel::freeze_integrator:
      if (!std::isnan(cb.x0)) {  // BlockDecl::init_state / init_from
        const auto v = init_from_value(z, b);
        if (!v) {
          return std::unexpected(v.error());
        }
        at(z, var_of(bi)) = cb.x0 + *v;
        break;
      }
      return std::unexpected(std::format(
          "{} '{}': {} '{}' is not on the path of an output bound to the "
          "machine: its steady state is undetermined",
          m_g_.model,
          m_name_,
          kernel_info(cb.kernel).gui_type,
          cb.id));
    default:
      break;
  }
  (void)gen_update(z, b);
  return {};
}

std::expected<void, std::string> BlockDiagramDae::gen_init_backward(
    std::span<double> z, int b, double out)
{
  const auto bi = static_cast<std::size_t>(b);
  const auto& cb = m_g_.blocks[bi];
  const auto& p = cb.par;
  const auto fail =
      [&](std::string_view why) -> std::expected<void, std::string>
  {
    return std::unexpected(std::format(
        "{} '{}': block '{}' cannot be solved backward for output {}: {}",
        m_g_.model,
        m_name_,
        cb.id,
        out,
        why));
  };
  // the one input on the way to an init input; the others forward.
  // R1: a switch whose control (in3) does not lead to an init input
  // follows the port it selects at t = 0.  R2: the limit ports of
  // var_clamp / pi_vl (and pi_vl's freeze) are never the path.  In both,
  // a port that is not the path but leads to an init input is deferred:
  // initialised forward once every init input is solved (initialize()).
  int fixed = -1;
  if (cb.kernel == Kernel::select_switch && !reaches_init(cb.in[2])) {
    if (cb.in[2].kind == GraphSource::Kind::block) {
      if (auto r = init_forward(z, cb.in[2].index); !r) {
        return r;
      }
    }
    fixed = in_value(z, b, 2) > bk_or(p[0], 0.0) ? 0 : 1;
  } else if (cb.kernel == Kernel::var_clamp || cb.kernel == Kernel::pi_vl) {
    fixed = 0;
  }
  int path = -1;
  bool deferred = false;
  if (cb.nin == 1) {
    path = 0;
  } else if (fixed >= 0 && reaches_init(cb.in[static_cast<std::size_t>(fixed)]))
  {
    path = fixed;
    for (int k = 0; k < cb.nin; ++k) {
      const auto& s = cb.in[static_cast<std::size_t>(k)];
      if (k == fixed || (cb.kernel == Kernel::select_switch && k == 2)) {
        continue;
      }
      if (reaches_init(s)) {
        deferred = true;
        continue;
      }
      if (s.kind == GraphSource::Kind::block) {
        if (auto r = init_forward(z, s.index); !r) {
          return r;
        }
      }
    }
  } else {
    for (int k = 0; k < cb.nin; ++k) {
      const auto& s = cb.in[static_cast<std::size_t>(k)];
      if (reaches_init(s)) {
        if (path >= 0) {
          return fail("two of its inputs lead to an init input");
        }
        path = k;
        continue;
      }
      if (s.kind == GraphSource::Kind::block) {
        if (auto r = init_forward(z, s.index); !r) {
          return r;
        }
      }
    }
    if (path < 0) {
      return fail("no input leads to an init input");
    }
  }
  const auto other = [&](int k) { return in_value(z, b, k); };
  const auto set_modes = [&] { (void)gen_update(z, b); };
  double target = 0.0;
  switch (cb.kernel) {
    case Kernel::max_gate:
    case Kernel::min_gate: {
      const double v = other(1 - path);
      const bool is_max = cb.kernel == Kernel::max_gate;
      if (is_max ? out < v : out > v) {
        return fail("the other gate input already passes it");
      }
      m_mode_[bi][0] = path;
      target = out;
      break;
    }
    case Kernel::product: {
      const double v = other(1 - path);
      if (v == 0.0) {
        return fail("the other factor is 0");
      }
      target = out / v;
      break;
    }
    case Kernel::divide:
      if (path == 0) {
        target = out * other(1);
      } else {
        if (out == 0.0) {
          return fail("a zero quotient");
        }
        target = other(0) / out;
      }
      break;
    case Kernel::sqrt:
      if (out < 0.0) {
        return fail("a negative square root");
      }
      target = out * out;
      if (bk_sqrt_eps(cb.par[0]) > 0.0 && out > 0.0
          && target <= bk_sqrt_eps(cb.par[0]))
      {
        return fail("a square root below sqrt(eps) (held at 0 there)");
      }
      m_mode_[bi][0] = bk_sqrt_eps(cb.par[0]) > 0.0 && out > 0.0 ? 1 : 0;
      break;
    case Kernel::power: {
      // the root of the sign of `out` (odd n: any; even n: the positive)
      const double n = p[0];
      if (n == 0.0) {
        return fail("n = 0: the output does not depend on the input");
      }
      const bool odd = n == std::round(n) && std::fmod(std::abs(n), 2.0) == 1.0;
      if (out < 0.0 && !odd) {
        return fail("a negative power of even or fractional order");
      }
      target = std::copysign(std::pow(std::abs(out), 1.0 / n), out);
      break;
    }
    case Kernel::rectifier_efd: {
      if (path != 0) {
        return fail("the path runs through IN's numerator (KC·IFD)");
      }
      const double c = other(1);
      const auto ve = rectifier_efd_inverse(out, c);
      if (!ve) {
        return fail(std::format(
            "no VE gives EFD = {} with KC·IFD = {} (EFD <= 0, IN >= 1 or the "
            "FEX gap at IN = 0.433)",
            out,
            c));
      }
      target = *ve;
      break;
    }
    case Kernel::var_clamp: {
      if (path != 0) {
        return fail("the path runs through a limit input");
      }
      if (!deferred && (out < other(1) || out > other(2))) {
        return fail("outside its limits");
      }
      target = out;
      break;
    }
    case Kernel::deadband: {
      const double lo = bk_or(p[0], 0.0);
      const double hi = bk_or(p[1], 0.0);
      if (out > 0.0) {
        target = out + hi;
      } else if (out < 0.0) {
        target = out + lo;
      } else {
        target = std::clamp(0.0, lo, hi);
      }
      break;
    }
    case Kernel::table: {
      const int n = bk_points(cb);
      int found = 0;
      for (int s = 1; s < n; ++s) {
        const double y0 = bk_y(cb, s - 1);
        const double y1 = bk_y(cb, s);
        if (y0 != y1 && std::min(y0, y1) <= out && out <= std::max(y0, y1)) {
          const double x0 = bk_x(cb, s - 1);
          const double t = x0 + ((out - y0) * (bk_x(cb, s) - x0) / (y1 - y0));
          if (found > 0 && t != target) {
            return fail("the table is not one to one there");
          }
          target = t;
          ++found;
        }
      }
      if (found == 0) {
        return fail("no sloped table segment reaches it");
      }
      break;
    }
    case Kernel::select_switch: {
      const int sel = other(2) > bk_or(p[0], 0.0) ? 0 : 1;
      if (path != sel) {
        return fail("the switch does not select the init path");
      }
      (void)switch_mode_t0(z, b);
      target = out;
      break;
    }
    case Kernel::rate_limiter:
      at(z, var_of(bi)) = out;
      target = out;
      break;
    case Kernel::lead_lag2:
      at(z, var_of(bi)) = out;
      at(z, m_var2_[bi].value()) = 0.0;
      target = out;
      break;
    case Kernel::pi:
    case Kernel::rate_integrator:
      if (cb.limit == LimitKind::nonwindup && (out > cb.vmax || out < cb.vmin))
      {
        return fail(std::format("outside [{}, {}]", cb.vmin, cb.vmax));
      }
      at(z, var_of(bi)) = out;  // in = 0: pi out = x, integrator x
      target = 0.0;
      break;
    case Kernel::freeze_integrator:
      if (path != 0) {
        return fail("the path runs through the freeze input");
      }
      at(z, var_of(bi)) = out;
      target = 0.0;
      break;
    case Kernel::pi_vl:
      if (path != 0) {
        return fail("the path runs through a limit or the freeze input");
      }
      if (!deferred && (out < other(1) || out > other(2))) {
        return fail(std::format("outside [{}, {}]", other(1), other(2)));
      }
      at(z, var_of(bi)) = out;  // in = 0: out = x
      target = 0.0;
      break;
    case Kernel::lag_freeze: {
      if (path != 0) {
        return fail("the path runs through the freeze input");
      }
      if (cb.limit == LimitKind::nonwindup && (out > cb.vmax || out < cb.vmin))
      {
        return fail(std::format("outside [{}, {}]", cb.vmin, cb.vmax));
      }
      const double k = bk_or(p[0], 1.0);
      if (k == 0.0) {
        return fail("k = 0");
      }
      at(z, var_of(bi)) = out;
      target = out / k;
      break;
    }
    default:
      return fail("not a generic kernel");
  }
  if (auto r = init_backward_source(
          z, cb.in[static_cast<std::size_t>(path)], target);
      !r)
  {
    return r;
  }
  if (deferred && cb.kernel != Kernel::select_switch) {
    // its limits are not known yet: free until gen_init_deferred
    m_init_deferred_.push_back(b);
    return {};
  }
  set_modes();
  return {};
}

std::expected<void, std::string> BlockDiagramDae::gen_init_deferred(
    std::span<double> z)
{
  for (const int b : m_init_deferred_) {
    const auto bi = static_cast<std::size_t>(b);
    const auto& cb = m_g_.blocks[bi];
    const double lo = in_value(z, b, 1);
    const double hi = in_value(z, b, 2);
    const double v = cb.kernel == Kernel::pi_vl
        ? (bk_or(cb.par[0], 0.0) * in_value(z, b, 0)) + bk_z(z, var_of(bi))
        : in_value(z, b, 0);
    if (v < lo || v > hi) {
      return std::unexpected(
          std::format("{} '{}': block '{}' starts at {}, outside its limits "
                      "[{}, {}] (limits that depend on the init inputs)",
                      m_g_.model,
                      m_name_,
                      cb.id,
                      v,
                      lo,
                      hi));
    }
    (void)gen_update(z, b);
  }
  return {};
}

}  // namespace gtopt::stab
