// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      context.hpp
 * @brief     Shared state of the DAE devices of one simulation
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 */

#pragma once

#include <complex>
#include <numbers>
#include <span>
#include <vector>

#include <gtopt_stability/dae_problem.hpp>

namespace gtopt::stab
{

using Complex = std::complex<double>;

/// Bases, bus unknowns and the load-flow point every device reads.
struct DaeContext
{
  double s_base {100.0};  ///< [MVA]
  double f_base {50.0};  ///< [Hz]
  std::vector<BusVars> bus {};  ///< by bus index
  std::vector<Complex> v0 {};  ///< load-flow voltage by bus index [p.u.]

  [[nodiscard]] double omega_b() const noexcept
  {
    return 2.0 * std::numbers::pi * f_base;
  }
  [[nodiscard]] const BusVars& bus_vars(int b) const
  {
    return bus[static_cast<std::size_t>(b)];
  }
  [[nodiscard]] static Complex voltage(std::span<const double> z,
                                       const BusVars& bv)
  {
    return {at(z, bv.vr), at(z, bv.vi)};
  }
};

/// Inject current I (into the network, system base) at a bus: the
/// current balance rows read sum(Y V) − I = 0.
inline void inject(std::span<double> phi, const BusVars& bv, Complex i)
{
  row(phi, bv.kcl_re()) -= i.real();
  row(phi, bv.kcl_im()) -= i.imag();
}

/// Jacobian of an injection I(x) w.r.t. one unknown `col`: dI/dx.
inline void inject_jac(JacobianSink& jac,
                       const BusVars& bv,
                       VarIdx col,
                       Complex di_dx)
{
  jac.add_unsymmetric(bv.kcl_re(), col, -di_dx.real());
  jac.add_unsymmetric(bv.kcl_im(), col, -di_dx.imag());
}

}  // namespace gtopt::stab
