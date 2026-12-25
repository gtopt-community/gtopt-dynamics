// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      network.hpp
 * @brief     Minimal AC network of a stability case (reduced gtopt mirror)
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * The static data a time-domain stability run needs: buses, branches
 * (lines and transformers as a pi model with an off-nominal ratio),
 * generators (the load-flow injections) and demands.  It mirrors the
 * gtopt element shapes (`uid`, `name`, `bus_a` / `bus_b`, `bus`) and
 * keeps gtopt's basic types, but holds the AC fields gtopt does not have
 * yet (charging, tap, shift, voltage set-points; see
 * docs/state-of-the-art.md §5.2).  Electrical values are per unit on
 * `CaseOptions::s_base`; powers are in MW / MVAr.
 */

#pragma once

#include <gtopt/basic_types.hpp>

namespace gtopt::stab
{

using gtopt::Array;
using gtopt::Int;
using gtopt::Name;
using gtopt::OptBool;
using gtopt::OptInt;
using gtopt::OptName;
using gtopt::OptReal;
using gtopt::OptUid;
using gtopt::Real;
using gtopt::Uid;
using gtopt::unknown_uid;

struct CaseOptions
{
  OptName name {};
  OptReal s_base {};  ///< system base [MVA] (default 100)
  OptReal f_base {};  ///< nominal frequency [Hz] (default 50)
  /// A line with zero series impedance (|z| < acpf::k_min_branch_z):
  /// "floor" (stamped as x = 1e-9 p.u., acpf's power-flow rule) or
  /// "open" (no series element, the line is out); unset: an error.
  /// Buses joined by such lines are merged only by `--gtopt-case`
  /// (`GtoptCaseOptions::zero_impedance` = merge).
  OptName zero_impedance {};

  [[nodiscard]] double sbase() const noexcept { return s_base.value_or(100.0); }
  [[nodiscard]] double fbase() const noexcept { return f_base.value_or(50.0); }
};

struct StabBus
{
  Uid uid {unknown_uid};
  Name name {};
  /// "slack" (angle reference, |V| from its generator), "pv" or "pq";
  /// unset: pv when a generator with `v_set` sits on it, else pq.
  OptName type {};
  OptReal voltage {};  ///< nominal voltage [kV] (metadata)
  OptReal g_shunt {};  ///< shunt conductance at 1 p.u. [MW]
  OptReal b_shunt {};  ///< shunt susceptance at 1 p.u. [MVAr], capacitive > 0
  /// Operating-point voltage (both or neither): the initial point of the
  /// load flow, which only repairs it; the change is reported
  /// (`LoadFlowPoint::dv_operating_point`).
  OptReal vm {};  ///< |V| [p.u.]
  OptReal va_deg {};  ///< angle [deg]
};

/// Branch: pi line or transformer (MATPOWER convention, tap at `bus_a`).
struct StabLine
{
  Uid uid {unknown_uid};
  Name name {};
  OptBool active {};  ///< in service at t = 0 (default true)
  Uid bus_a {unknown_uid};
  Uid bus_b {unknown_uid};
  Real r {0.0};  ///< series resistance [p.u.]
  Real x {0.0};  ///< series reactance [p.u.]
  OptReal b {};  ///< total charging susceptance [p.u.]
  OptReal tap {};  ///< off-nominal ratio at bus_a (default 1)
  OptReal shift {};  ///< phase shift at bus_a [deg]
};

struct StabGenerator
{
  Uid uid {unknown_uid};
  Name name {};
  /// In service (default true).  false: out of service, i.e. off the
  /// load flow (P = Q = 0, no `v_set`) and its machine tripped at t = 0
  /// (out_of_service.hpp).  A unit online at 0 MW (condenser, spinning
  /// reserve) leaves it unset or true.
  OptBool active {};
  Uid bus {unknown_uid};
  Real pgen {0.0};  ///< scheduled active power [MW] (slack: initial guess)
  OptReal qgen {};  ///< reactive power of a PQ generator [MVAr]
  OptReal v_set {};  ///< voltage set-point [p.u.] (PV / slack)
  /// Reactive capability at the operating P [MVAr] (unset: unbounded):
  /// a bus's reactive generation is split among its voltage-holding
  /// units at one fraction of their ranges (acpf::split_bus_q).
  OptReal qmin {};
  OptReal qmax {};
};

struct StabDemand
{
  Uid uid {unknown_uid};
  Name name {};
  Uid bus {unknown_uid};
  Real p {0.0};  ///< [MW] consumed
  Real q {0.0};  ///< [MVAr] consumed
};

struct NetworkCase
{
  CaseOptions options {};
  Array<StabBus> bus_array {};
  Array<StabLine> line_array {};
  Array<StabGenerator> generator_array {};
  Array<StabDemand> demand_array {};
};

}  // namespace gtopt::stab
