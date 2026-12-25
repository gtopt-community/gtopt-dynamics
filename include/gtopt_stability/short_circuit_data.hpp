// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      short_circuit_data.hpp
 * @brief     Short-circuit side-car (`*.sc.json`) keyed by network uids
 * @date      2026-12-08
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * The data IEC 60909 needs that the load-flow network does not carry:
 * zero-sequence impedances, transformer ratings and vector groups,
 * neutral earthing, the subtransient data of the machines, the
 * short-circuit power of network feeders and the fault-current limits
 * of converter-interfaced plants.  Same pattern as the dynamic side-car
 * (`dynamic.hpp`, gtopt's `InertiaProvision`): one array per kind of
 * record, each pointing by uid at the static element it describes
 * (`line`, `generator`, `bus`).  Nothing here changes the network: the
 * fingerprint and the load flow are those of the `NetworkCase`.
 *
 * Units: impedances of branches and neutral earthings in p.u. on the
 * case's `s_base` and the bus nominal voltage (the `StabLine` base);
 * machine data in p.u. on the machine rating (`sn_mva`, `un_kv`), as on
 * a data sheet.  Every field is optional; the defaults, and the warning
 * each one raises, are listed in docs/short-circuit.md.
 */

#pragma once

#include <gtopt_stability/network.hpp>

namespace gtopt::stab
{

/// Zero-sequence data of a line (`StabLine` that is not a transformer).
struct ScLine
{
  Uid uid {unknown_uid};
  Name name {};
  Uid line {unknown_uid};  ///< the `StabLine`
  OptReal r0 {};  ///< zero-sequence resistance [p.u.] (default 3·r)
  OptReal x0 {};  ///< zero-sequence reactance [p.u.] (default 3·x)
  /// zero-sequence charging [p.u.] (default 0.6·b; used only with
  /// `ScOptions::zero_sequence_capacitance`)
  OptReal b0 {};
};

/// A two-winding transformer (a `StabLine` with its ratio at `bus_a`).
/// The star branches of a three-winding transformer are also entered
/// here (one per winding, `bus_a` = the winding's terminal, `bus_b` =
/// the star point) and grouped by an `ScTransformer3w`.
struct ScTransformer
{
  Uid uid {unknown_uid};
  Name name {};
  Uid line {unknown_uid};  ///< the `StabLine`
  /// rated power [MVA]: the transformer correction factor K_T needs it
  /// (unset: no K_T, a warning)
  OptReal sn_mva {};
  /// relative short-circuit reactance x_T on the rating [p.u.]
  /// (unset: x·sn_mva/s_base, i.e. rated = nominal voltage on bus_b)
  OptReal xt {};
  /// IEC vector group, upper case = side `bus_a`, lower case = side
  /// `bus_b`: YN, Y, D, ZN, Z / yn, y, d, zn, z, clock number ignored
  /// ("YNd5" = "YNd").  Unset: YN on the higher-voltage side, d on the
  /// other (a warning).
  OptName vector_group {};
  OptReal r0 {};  ///< zero-sequence series resistance [p.u.] (default r)
  OptReal x0 {};  ///< zero-sequence series reactance [p.u.] (default x)
  /// neutral earthing of the star at `bus_a` / `bus_b` [p.u.]
  OptReal rn_a {};
  OptReal xn_a {};
  OptReal rn_b {};
  OptReal xn_b {};
  /// on-load tap changer (K_S vs K_SO of a power-station unit)
  OptBool oltc {};
  /// p_T: off-load tap range used by K_SO [p.u.] (default 0)
  OptReal pt {};
};

/// A three-winding transformer: its K_T factors are defined on the
/// winding pairs (IEC 60909-0:2016 eq. 13), so they are applied to the
/// pair impedances Z_AB = Z_a + Z_b of the three star branches and
/// converted back to the star.
struct ScTransformer3w
{
  Uid uid {unknown_uid};
  Name name {};
  Uid line_a {unknown_uid};  ///< star branch of winding A (HV)
  Uid line_b {unknown_uid};  ///< star branch of winding B (MV)
  Uid line_c {unknown_uid};  ///< star branch of winding C (LV)
  /// relative reactances of the pairs on the pair rating [p.u.]
  Real x_ab {0.0};
  Real x_ac {0.0};
  Real x_bc {0.0};
};

/// A short-circuit source or sink: a synchronous machine, a network
/// feeder, an asynchronous motor or a converter-interfaced plant.
/// It refers to a `StabGenerator` (`generator`), or stands alone at a
/// `bus` (a motor among the demands, an equivalent feeder).
struct ScMachine
{
  Uid uid {unknown_uid};
  Name name {};
  OptUid generator {};
  OptUid bus {};
  /// synchronous | network_feeder | asynchronous | full_converter |
  /// doubly_fed (default synchronous)
  OptName kind {};
  OptBool active {};  ///< default true
  OptReal sn_mva {};  ///< rated apparent power [MVA]
  OptReal un_kv {};  ///< rated voltage [kV] (default: bus nominal)
  // synchronous machine
  OptReal xdpp {};  ///< saturated X''d [p.u. on sn_mva]
  OptReal ra {};  ///< R [p.u.] (default R_Gf of IEC 60909-0 §6.6.1)
  OptReal x2 {};  ///< negative-sequence reactance [p.u.] (default X''d)
  OptReal x0 {};  ///< zero-sequence reactance [p.u.] (earthed star only)
  OptReal cos_phi {};  ///< rated power factor (default 0.85)
  OptReal pg {};  ///< voltage regulation range p_G [p.u.] (default 0)
  /// unit transformer of a power-station unit (K_S / K_SO)
  OptUid unit_transformer {};
  /// neutral earthing [p.u. on the machine rating]: unset = isolated
  /// star (no zero-sequence path)
  OptReal rn {};
  OptReal xn {};
  // network feeder
  OptReal s_sc_max_mva {};  ///< S''kQ max [MVA]
  OptReal s_sc_min_mva {};  ///< S''kQ min [MVA] (default max)
  OptReal rx {};  ///< R/X of the feeder or motor (feeder 0.1, motor 0.1)
  OptReal x0x {};  ///< X0/X1 of a feeder (unset: no zero-sequence path)
  OptReal r0x0 {};  ///< R0/X0 of a feeder (default 0.1)
  // asynchronous motor / generator
  OptReal lrc {};  ///< I_LR / I_rM (default 5)
  OptReal p_rated_mw {};  ///< rated active power (motor: P_rM; IBR: SCR)
  OptInt pole_pairs {};  ///< p of a motor (q factor of I_b, default 2)
  // converter-interfaced (full_converter, doubly_fed)
  /// full_converter: I_skPF / I_rG, the maximum RMS fault current of
  /// the converter (default 1.1); doubly_fed: i_WDmax / (√2·I_rG), the
  /// manufacturer's peak current over the rated peak (default 8)
  OptReal k {};
  /// doubly_fed: κ_WD of the equivalent impedance (default 1.7)
  OptReal kappa {};
  /// reactive-current gain of the limited-injection mode:
  /// ΔI_q / I_r = k_dv · ΔU / U_n (default 2, VDE-AR-N 4120)
  OptReal k_dv {};
  /// point of interconnection for the SCR (default: the machine's bus)
  OptUid poi {};
};

/// A cluster of converter plants for WSCR / CSCR.
struct ScrGroup
{
  Uid uid {unknown_uid};
  Name name {};
  Array<Uid> machines {};  ///< `ScMachine` uids (empty: every converter)
};

struct ShortCircuitData
{
  Array<ScLine> sc_line_array {};
  Array<ScTransformer> sc_transformer_array {};
  Array<ScTransformer3w> sc_transformer3w_array {};
  Array<ScMachine> sc_machine_array {};
  Array<ScrGroup> scr_group_array {};
};

}  // namespace gtopt::stab
