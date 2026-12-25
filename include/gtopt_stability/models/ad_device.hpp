// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      ad_device.hpp
 * @brief     Devices written once over a scalar type: the residual in
 *            double, the exact Jacobian by forward-mode dual numbers
 * @date      2026-12-08
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * A device derived from `AdDevice<Derived, N>` lists its LOCAL inputs (its
 * own unknowns first, then the bus voltage and any external unknown it
 * reads) and writes ONE template
 *
 *   template<class T> void eval(double t, std::span<const T> u,
 *                               Modes<T>& m, AdOut<T>& out) const;
 *
 * that fills `out.f[i]` (phi of own unknown i: m_i z_i' + phi_i = 0) and
 * the current injected at the device's bus (system base).  The base runs
 * it in `double` for the residual and in `Dual<N>` (one seed per local
 * input) for the Jacobian, so the Jacobian is exact by construction and
 * always the same dense (row, col) sequence: every own row and the two
 * current-balance rows against every local input.
 *
 * Discrete modes (limiters, non-windup integrators, relay states) are
 * switch functions: `m.sw(s)` records s as the next root function and
 * returns the current mode, true while s was > 0 at the last mode update.
 * The modes change only at roots (`on_root` flips the crossed one) or at
 * a consistent re-initialisation (`update_modes`: every mode is the sign
 * of its function), so the residual is smooth between events and the
 * Jacobian exact in each mode.  Every `eval` must call `sw` the same
 * number of times in the same order (`num_roots` is fixed by a first
 * evaluation at construction).
 *
 * N bounds the number of local inputs (a compile-time size of the dual
 * numbers); a device with more is a construction error.
 */

#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <format>
#include <span>
#include <stdexcept>
#include <string>
#include <vector>

#include <gtopt_stability/dae_problem.hpp>
#include <gtopt_stability/models/context.hpp>

namespace gtopt::stab
{

// ---- forward-mode dual numbers ------------------------------------------

template<std::size_t N>
struct Dual
{
  double v {0.0};
  std::array<double, N> d {};

  constexpr Dual() = default;
  // NOLINTNEXTLINE(google-explicit-constructor,hicpp-explicit-conversions)
  constexpr Dual(double x) noexcept
      : v(x)
  {
  }
};

template<std::size_t N>
[[nodiscard]] constexpr double value_of(const Dual<N>& a) noexcept
{
  return a.v;
}
[[nodiscard]] constexpr double value_of(double a) noexcept
{
  return a;
}

namespace detail
{
template<std::size_t N, class F>
[[nodiscard]] constexpr Dual<N> chain(const Dual<N>& a, double fv, F dfa)
{
  Dual<N> r {fv};
  for (std::size_t k = 0; k < N; ++k) {
    r.d[k] = dfa * a.d[k];
  }
  return r;
}
}  // namespace detail

template<std::size_t N>
[[nodiscard]] constexpr Dual<N> operator+(const Dual<N>& a, const Dual<N>& b)
{
  Dual<N> r {a.v + b.v};
  for (std::size_t k = 0; k < N; ++k) {
    r.d[k] = a.d[k] + b.d[k];
  }
  return r;
}
template<std::size_t N>
[[nodiscard]] constexpr Dual<N> operator-(const Dual<N>& a, const Dual<N>& b)
{
  Dual<N> r {a.v - b.v};
  for (std::size_t k = 0; k < N; ++k) {
    r.d[k] = a.d[k] - b.d[k];
  }
  return r;
}
template<std::size_t N>
[[nodiscard]] constexpr Dual<N> operator-(const Dual<N>& a)
{
  Dual<N> r {-a.v};
  for (std::size_t k = 0; k < N; ++k) {
    r.d[k] = -a.d[k];
  }
  return r;
}
template<std::size_t N>
[[nodiscard]] constexpr Dual<N> operator*(const Dual<N>& a, const Dual<N>& b)
{
  Dual<N> r {a.v * b.v};
  for (std::size_t k = 0; k < N; ++k) {
    r.d[k] = a.d[k] * b.v + a.v * b.d[k];
  }
  return r;
}
template<std::size_t N>
[[nodiscard]] constexpr Dual<N> operator/(const Dual<N>& a, const Dual<N>& b)
{
  const double inv = 1.0 / b.v;
  Dual<N> r {a.v * inv};
  for (std::size_t k = 0; k < N; ++k) {
    r.d[k] = (a.d[k] - r.v * b.d[k]) * inv;
  }
  return r;
}
template<std::size_t N>
[[nodiscard]] constexpr Dual<N> operator+(const Dual<N>& a, double b)
{
  return a + Dual<N> {b};
}
template<std::size_t N>
[[nodiscard]] constexpr Dual<N> operator+(double a, const Dual<N>& b)
{
  return Dual<N> {a} + b;
}
template<std::size_t N>
[[nodiscard]] constexpr Dual<N> operator-(const Dual<N>& a, double b)
{
  return a - Dual<N> {b};
}
template<std::size_t N>
[[nodiscard]] constexpr Dual<N> operator-(double a, const Dual<N>& b)
{
  return Dual<N> {a} - b;
}
template<std::size_t N>
[[nodiscard]] constexpr Dual<N> operator*(const Dual<N>& a, double b)
{
  return detail::chain(a, a.v * b, b);
}
template<std::size_t N>
[[nodiscard]] constexpr Dual<N> operator*(double a, const Dual<N>& b)
{
  return b * a;
}
template<std::size_t N>
[[nodiscard]] constexpr Dual<N> operator/(const Dual<N>& a, double b)
{
  return a * (1.0 / b);
}
template<std::size_t N>
[[nodiscard]] constexpr Dual<N> operator/(double a, const Dual<N>& b)
{
  return Dual<N> {a} / b;
}
template<std::size_t N>
constexpr Dual<N>& operator+=(Dual<N>& a, const Dual<N>& b)
{
  a = a + b;
  return a;
}
template<std::size_t N>
constexpr Dual<N>& operator-=(Dual<N>& a, const Dual<N>& b)
{
  a = a - b;
  return a;
}

template<std::size_t N>
[[nodiscard]] Dual<N> sqrt(const Dual<N>& a)
{
  const double s = std::sqrt(a.v);
  return detail::chain(a, s, s > 0.0 ? 0.5 / s : 0.0);
}
template<std::size_t N>
[[nodiscard]] Dual<N> sin(const Dual<N>& a)
{
  return detail::chain(a, std::sin(a.v), std::cos(a.v));
}
template<std::size_t N>
[[nodiscard]] Dual<N> cos(const Dual<N>& a)
{
  return detail::chain(a, std::cos(a.v), -std::sin(a.v));
}
template<std::size_t N>
[[nodiscard]] Dual<N> exp(const Dual<N>& a)
{
  const double e = std::exp(a.v);
  return detail::chain(a, e, e);
}
template<std::size_t N>
[[nodiscard]] Dual<N> log(const Dual<N>& a)
{
  return detail::chain(a, std::log(a.v), 1.0 / a.v);
}
/// a^p for a constant exponent p (a > 0, or p a non-negative integer).
template<std::size_t N>
[[nodiscard]] Dual<N> pow(const Dual<N>& a, double p)
{
  const double f = std::pow(a.v, p);
  const double df = p == 0.0 ? 0.0 : p * std::pow(a.v, p - 1.0);
  return detail::chain(a, f, df);
}
template<std::size_t N>
[[nodiscard]] Dual<N> asin(const Dual<N>& a)
{
  return detail::chain(a, std::asin(a.v), 1.0 / std::sqrt(1.0 - a.v * a.v));
}
template<std::size_t N>
[[nodiscard]] Dual<N> atan2(const Dual<N>& y, const Dual<N>& x)
{
  const double r2 = x.v * x.v + y.v * y.v;
  Dual<N> r {std::atan2(y.v, x.v)};
  if (r2 > 0.0) {
    for (std::size_t k = 0; k < N; ++k) {
      r.d[k] = (x.v * y.d[k] - y.v * x.d[k]) / r2;
    }
  }
  return r;
}

/// A complex number over a scalar T (std::complex is only for floating
/// types): what the devices need of it.
template<class T>
struct Cx
{
  T re {};
  T im {};
};
template<class T>
[[nodiscard]] constexpr Cx<T> operator+(const Cx<T>& a, const Cx<T>& b)
{
  return {a.re + b.re, a.im + b.im};
}
template<class T>
[[nodiscard]] constexpr Cx<T> operator-(const Cx<T>& a, const Cx<T>& b)
{
  return {a.re - b.re, a.im - b.im};
}
template<class T>
[[nodiscard]] constexpr Cx<T> operator*(const Cx<T>& a, const Cx<T>& b)
{
  return {a.re * b.re - a.im * b.im, a.re * b.im + a.im * b.re};
}
template<class T>
[[nodiscard]] constexpr Cx<T> operator*(const Cx<T>& a, const T& s)
{
  return {a.re * s, a.im * s};
}
template<class T>
[[nodiscard]] constexpr Cx<T> operator/(const Cx<T>& a, const Cx<T>& b)
{
  const T den = b.re * b.re + b.im * b.im;
  return {(a.re * b.re + a.im * b.im) / den, (a.im * b.re - a.re * b.im) / den};
}
template<class T>
[[nodiscard]] constexpr Cx<T> conj(const Cx<T>& a)
{
  return {a.re, T {} - a.im};
}
template<class T>
[[nodiscard]] constexpr T abs2(const Cx<T>& a)
{
  return a.re * a.re + a.im * a.im;
}
template<class T>
[[nodiscard]] Cx<T> polar_cx(const T& mag, const T& ang)
{
  using std::cos;
  using std::sin;
  return {mag * cos(ang), mag * sin(ang)};
}
template<class T>
[[nodiscard]] Cx<T> cx_of(Complex c)
{
  return {T {c.real()}, T {c.imag()}};
}

// ---- switch functions (modes) ------------------------------------------

/// The modes of one evaluation and the root functions it records.
template<class T>
class Modes
{
public:
  Modes(std::span<const std::uint8_t> mode, std::span<double> g)
      : m_mode_(mode)
      , m_g_(g)
  {
  }
  /// Next switch function s: records it, returns its mode.
  bool sw(const T& s)
  {
    const auto k = m_k_++;
    if (k < m_g_.size()) {
      m_g_[k] = value_of(s);
    }
    return k < m_mode_.size() && m_mode_[k] != 0;
  }
  [[nodiscard]] std::size_t count() const noexcept { return m_k_; }

  /// clip(x, lo, hi) (two switch functions: x − hi, lo − x).
  T clip(const T& x, const T& lo, const T& hi)
  {
    const bool above = sw(x - hi);
    const bool below = sw(lo - x);
    if (above) {
      return hi;
    }
    if (below) {
      return lo;
    }
    return x;
  }
  /// The rate of a non-windup integrator T x' = k·u in [lo, hi] (421.5
  /// §E.5) written as x' = clip(k·u, (lo − x)/tt, (hi − x)/tt): free
  /// inside, and at a limit it settles on it with time constant tt
  /// (exactly on it at rest; a limit that moves drags it).  Two switch
  /// functions.  Returns x'.
  T nw_rate(const T& ku, const T& x, const T& lo, const T& hi, double tt)
  {
    const T up = (hi - x) / tt;
    const T dn = (lo - x) / tt;
    const bool at_hi = sw(ku - up);
    const bool at_lo = sw(dn - ku);
    if (at_hi) {
      return up;
    }
    if (at_lo) {
      return dn;
    }
    return ku;
  }

  /// x' of a non-windup integrator with an upper limit only (one switch).
  T nw_rate_hi(const T& ku, const T& x, const T& hi, double tt)
  {
    const T up = (hi - x) / tt;
    return sw(ku - up) ? up : ku;
  }
  /// x' of a non-windup integrator with a lower limit only (one switch).
  T nw_rate_lo(const T& ku, const T& x, const T& lo, double tt)
  {
    const T dn = (lo - x) / tt;
    return sw(dn - ku) ? dn : ku;
  }
  /// min(x, hi) (one switch).
  T min_hi(const T& x, const T& hi) { return sw(x - hi) ? hi : x; }
  /// max(x, lo) (one switch).
  T max_lo(const T& x, const T& lo) { return sw(lo - x) ? lo : x; }

private:
  std::span<const std::uint8_t> m_mode_;
  std::span<double> m_g_;
  std::size_t m_k_ {0};
};

/// What one evaluation writes.
template<class T>
struct AdOut
{
  std::vector<T> f {};  ///< phi of each own unknown
  Cx<T> i {};  ///< current injected at the bus [p.u. system]
};

// ---- the device base ------------------------------------------------------

/// `Base`: DaeDevice, or an interface derived from it (LoadDevice).
template<class Derived, std::size_t N, class Base = DaeDevice>
class AdDevice : public Base
{
public:
  static constexpr std::size_t k_max_inputs = N;
  using DualT = Dual<N>;

  explicit AdDevice(const DaeContext& ctx)
      : m_ctx_(ctx)
  {
  }

  /// The current the device injects at its bus at z [p.u. system].
  [[nodiscard]] Complex injection(double t, std::span<const double> z) const
  {
    std::vector<double> u(m_in_.size());
    for (std::size_t k = 0; k < u.size(); ++k) {
      u[k] = at(z, m_in_[k]);
    }
    AdOut<double> out;
    out.f.assign(m_own_.size(), 0.0);
    Modes<double> md(m_mode_, {});
    derived().eval(t, std::span<const double>(u), md, out);
    return {out.i.re, out.i.im};
  }

  void residual(double t,
                std::span<const double> z,
                std::span<double> phi) const override
  {
    std::vector<double> u(m_in_.size());
    for (std::size_t k = 0; k < u.size(); ++k) {
      u[k] = at(z, m_in_[k]);
    }
    AdOut<double> out;
    out.f.assign(m_own_.size(), 0.0);
    Modes<double> md(m_mode_, {});
    derived().eval(t, std::span<const double>(u), md, out);
    for (std::size_t k = 0; k < m_own_.size(); ++k) {
      row(phi, eq_of(m_own_[k])) += out.f[k];
    }
    if (m_bus_ >= 0) {
      inject(phi, m_ctx_.bus_vars(m_bus_), {out.i.re, out.i.im});
    }
  }

  void jacobian(double t,
                std::span<const double> z,
                JacobianSink& jac) const override
  {
    std::vector<DualT> u(m_in_.size());
    for (std::size_t k = 0; k < u.size(); ++k) {
      u[k].v = at(z, m_in_[k]);
      u[k].d[k] = 1.0;
    }
    AdOut<DualT> out;
    out.f.assign(m_own_.size(), DualT {0.0});
    Modes<DualT> md(m_mode_, {});
    derived().eval(t, std::span<const DualT>(u), md, out);
    for (std::size_t r = 0; r < m_own_.size(); ++r) {
      for (std::size_t k = 0; k < m_in_.size(); ++k) {
        jac.add_unsymmetric(eq_of(m_own_[r]), m_in_[k], out.f[r].d[k]);
      }
    }
    if (m_bus_ >= 0) {
      const auto& bv = m_ctx_.bus_vars(m_bus_);
      for (std::size_t k = 0; k < m_in_.size(); ++k) {
        inject_jac(jac, bv, m_in_[k], Complex {out.i.re.d[k], out.i.im.d[k]});
      }
    }
  }

  [[nodiscard]] int num_roots() const noexcept override
  {
    return static_cast<int>(m_mode_.size());
  }
  void roots(double t,
             std::span<const double> z,
             std::span<double> g) const override
  {
    eval_roots(t, z, g);
  }
  bool on_root(int k, double /*t*/, std::span<double> /*z*/) override
  {
    auto& m = m_mode_[static_cast<std::size_t>(k)];
    m = m != 0 ? 0 : 1;
    derived().after_mode_change();
    return true;
  }
  bool update_modes(double t, std::span<const double> z) override
  {
    std::vector<double> g(m_mode_.size());
    eval_roots(t, z, g);
    const double band = this->mode_hold_tol();
    bool changed = false;
    for (std::size_t k = 0; k < g.size(); ++k) {
      // a held switch keeps the mode decided at its crossing while s is
      // within the mode-hold band (band 0: the sign, as before)
      if (band > 0.0 && std::abs(g[k]) <= band
          && root_hold_sign(static_cast<int>(k)) != 0)
      {
        continue;
      }
      const std::uint8_t m = g[k] > 0.0 ? 1 : 0;
      changed = changed || m != m_mode_[k];
      m_mode_[k] = m;
    }
    if (changed) {
      derived().after_mode_change();
    }
    return changed;
  }

  /// Switch functions m.sw(s): mode = s > 0, the same s on both sides,
  /// so held on the side of the mode (+1 on, −1 off); 0 for a switch
  /// the device declares not held (`ad_root_policy`).
  [[nodiscard]] int root_hold_sign(int k) const override
  {
    if (derived().ad_root_policy(k).kind != RootHold::hold) {
      return 0;
    }
    return m_mode_[static_cast<std::size_t>(k)] != 0 ? 1 : -1;
  }
  [[nodiscard]] RootPolicy root_policy(int k) const override
  {
    return derived().ad_root_policy(k);
  }
  /// The policy of switch k (a derived device hides it to declare
  /// others, e.g. GfmBase's scheduled ramp ends).
  [[nodiscard]] static RootPolicy ad_root_policy(int /*k*/) noexcept
  {
    return RootPolicy::held(
        "switch function m.sw(s): mode = s > 0, one function on both "
        "sides");
  }

  /// Mode k (tests, diagnostics).
  [[nodiscard]] bool mode(std::size_t k) const noexcept
  {
    return k < m_mode_.size() && m_mode_[k] != 0;
  }
  /// The local inputs (own unknowns first).
  [[nodiscard]] std::span<const VarIdx> inputs() const noexcept
  {
    return m_in_;
  }
  [[nodiscard]] std::span<const VarIdx> own() const noexcept { return m_own_; }
  [[nodiscard]] int bus() const noexcept { return m_bus_; }

  /// Hook after a mode change (a device with derived discrete state).
  void after_mode_change() {}

protected:
  /// Register an own unknown (mass 1 when differential).
  VarIdx own_var(DaeProblem& problem,
                 const std::string& name,
                 VarKind kind,
                 double mass = 1.0)
  {
    const auto v =
        problem.add_var(name, kind, kind == VarKind::differential ? mass : 0.0);
    m_own_.push_back(v);
    m_in_.push_back(v);
    return v;
  }
  /// After the own unknowns: the bus voltage (inputs vr, vi) and the
  /// injection bus.  Then count the switch functions.
  void finish_inputs(int bus, std::span<const VarIdx> extra = {})
  {
    m_bus_ = bus;
    if (bus >= 0) {
      const auto& bv = m_ctx_.bus_vars(bus);
      m_in_.push_back(bv.vr);
      m_in_.push_back(bv.vi);
    }
    m_in_.insert(m_in_.end(), extra.begin(), extra.end());
    if (m_in_.size() > N) {
      throw std::length_error(std::format(
          "{}: {} local inputs, at most {}", this->name(), m_in_.size(), N));
    }
    // count the switch functions with a probe evaluation at zero
    std::vector<double> u(m_in_.size(), 0.0);
    if (bus >= 0) {
      u[m_own_.size()] = 1.0;  // vr = 1: no division by |V| = 0
    }
    AdOut<double> out;
    out.f.assign(m_own_.size(), 0.0);
    Modes<double> md({}, {});
    derived().eval(0.0, std::span<const double>(u), md, out);
    m_mode_.assign(md.count(), 0);
  }
  /// An external unknown read after the declaration (a port that a
  /// controller declared later drives, e.g. `connect_sink`); returns its
  /// local index.  The switch functions must not depend on it being
  /// connected (their count was fixed by `finish_inputs`).
  std::size_t add_input(VarIdx v)
  {
    if (m_in_.size() >= N) {
      throw std::length_error(
          std::format("{}: more than {} local inputs", this->name(), N));
    }
    m_in_.push_back(v);
    return m_in_.size() - 1;
  }
  /// Force mode k (a scheduled reference ramp starts).
  void set_mode(std::size_t k, bool on)
  {
    if (k < m_mode_.size()) {
      m_mode_[k] = on ? 1 : 0;
    }
  }
  /// Index of the first bus input (vr) among the local inputs.
  [[nodiscard]] std::size_t bus_input() const noexcept { return m_own_.size(); }

  void eval_roots(double t,
                  std::span<const double> z,
                  std::span<double> g) const
  {
    std::vector<double> u(m_in_.size());
    for (std::size_t k = 0; k < u.size(); ++k) {
      u[k] = at(z, m_in_[k]);
    }
    AdOut<double> out;
    out.f.assign(m_own_.size(), 0.0);
    Modes<double> md(m_mode_, g);
    derived().eval(t, std::span<const double>(u), md, out);
  }
  /// Residual of the own rows at z (initialisation checks).
  [[nodiscard]] std::vector<double> own_residual(
      double t, std::span<const double> z) const
  {
    std::vector<double> u(m_in_.size());
    for (std::size_t k = 0; k < u.size(); ++k) {
      u[k] = at(z, m_in_[k]);
    }
    AdOut<double> out;
    out.f.assign(m_own_.size(), 0.0);
    Modes<double> md(m_mode_, {});
    derived().eval(t, std::span<const double>(u), md, out);
    return out.f;
  }

  const DaeContext& m_ctx_;

private:
  [[nodiscard]] const Derived& derived() const
  {
    return static_cast<const Derived&>(*this);
  }
  [[nodiscard]] Derived& derived() { return static_cast<Derived&>(*this); }

  std::vector<VarIdx> m_own_ {};
  std::vector<VarIdx> m_in_ {};
  int m_bus_ {-1};
  std::vector<std::uint8_t> m_mode_ {};
};

}  // namespace gtopt::stab
