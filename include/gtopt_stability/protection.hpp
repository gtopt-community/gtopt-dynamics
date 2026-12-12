// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      protection.hpp
 * @brief     Protection and defence-scheme records of the `*.dyn.json`
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * Flat records (one element per relay stage / table row) so that every
 * array is a plain daw_json_link member list and an EDAC table reads as
 * one row per (stage, load).  Units: frequency [Hz], RoCoF [Hz/s],
 * voltage [p.u.], angles [deg], time [s], power [MW], shares in [0, 1].
 * Element references (`bus`, `line`, `generator`, `demand`, `meter_bus`,
 * the lists) are gtopt planning uids, the same uids the network case and
 * the planning carry (docs/gtopt-integration.md §7.6); a dangling uid is
 * a validator error (`validate_protections`).
 *
 * Library file.  The scheme settings (stages in Hz, s, p.u., RoCoF
 * thresholds, shed fractions) may live in separate files listed in the
 * side-car's `protection_files`, each a `ProtectionLibrary` (the six
 * arrays below), so the same file can be read by gtopt (optimal EDAC
 * design).  Merge rule (docs/gtopt-integration.md §4.1): one definition
 * per uid; a uid defined twice (side-car or libraries) is an error unless
 * both records are identical in canonical form; file order never changes
 * a value.  A value is changed only by an explicit `ProtectionOverride`
 * record in the side-car (the instance file), applied after the merge and
 * recorded, with every record's source file, in `provenance_array`.  The device
 * models are in models/protection_dae.hpp; the semantics, defaults and
 * literature in docs/protections.md.
 *
 * Timing of every stage: the stage picks up when all its conditions hold
 * (crossings located by the integrator's root finding), trips after the
 * intentional `delay` if they kept holding (a condition that stops
 * holding before resets the stage), and the breaker acts `breaker_time`
 * after the trip.  Each stage trips once.
 */

#pragma once

#include <gtopt_stability/network.hpp>

namespace gtopt::stab
{

using gtopt::OptUid;

/// Bus frequency / RoCoF measurement (optional: a relay or EDAC row at a
/// bus without one gets the defaults).  Frequency from the bus voltage
/// angle through a washout of time constant `tf`; RoCoF as the slope
/// over the window `t_rocof` (first-order realisation).
struct FrequencyMeter
{
  Uid uid {unknown_uid};
  Name name {};
  Uid bus {unknown_uid};
  OptReal tf {};  ///< angle-derivative filter [s] (default 0.02)
  OptReal t_rocof {};  ///< RoCoF window [s] (default 0.2)
};

/// One stage of a frequency relay: under/over-frequency by level,
/// RoCoF, or both (AND).  Measured at `bus` (meter) or on `generator`'s
/// rotor speed.  Actions: shed `shed_fraction` of each `shed_demand`,
/// trip `trip_generator`, open `open_line`.
struct FrequencyRelay
{
  Uid uid {unknown_uid};
  Name name {};
  OptUid bus {};
  OptUid generator {};
  OptReal f_hz {};  ///< frequency threshold [Hz]
  /// Dropout differential [Hz]: a picked-up stage resets only when the
  /// frequency is back past `f_hz` by this much (default
  /// `options.relay_f_dropout_hz`).
  OptReal f_dropout_hz {};
  OptName mode {};  ///< "under" (default) | "over"
  /// RoCoF threshold [Hz/s]: negative operates on falling frequency
  /// (df/dt <= threshold), positive on rising (df/dt >= threshold).
  OptReal rocof_hz_s {};
  OptReal delay {};  ///< intentional delay [s] (default 0)
  OptReal breaker_time {};  ///< [s] (default 0)
  Array<Uid> shed_demand {};
  OptReal shed_fraction {};  ///< share of each demand's initial P (def. 1)
  Array<Uid> trip_generator {};
  Array<Uid> open_line {};
};

/// One stage of a voltage relay at `bus`: under/over-voltage, definite
/// time (`delay`) or inverse time t = tms·k / (M^alpha − 1) with
/// M = v/v_pu (over) or v_pu/v (under) (IEC 60255-127 style).
struct VoltageRelay
{
  Uid uid {unknown_uid};
  Name name {};
  Uid bus {unknown_uid};
  Real v_pu {0.0};  ///< pickup [p.u.]
  OptName mode {};  ///< "under" (default) | "over"
  OptName curve {};  ///< "definite" (default) | "inverse"
  OptReal tms {};  ///< inverse: time multiplier [s] (default 1)
  OptReal k {};  ///< inverse: constant (default 1)
  OptReal alpha {};  ///< inverse: exponent (default 1)
  OptReal delay {};  ///< definite: [s] (default 0)
  OptReal breaker_time {};
  Array<Uid> shed_demand {};
  OptReal shed_fraction {};
  Array<Uid> trip_generator {};
  Array<Uid> open_line {};
};

/// Generator protections, each criterion one stage tripping the generator:
/// over/under-speed [Hz], loss of synchronism (pole slip) when the load
/// angle |δ − θ_terminal| exceeds `pole_slip_deg`, and field voltage
/// limits (Efd [p.u.]).
struct GeneratorProtection
{
  Uid uid {unknown_uid};
  Name name {};
  Uid generator {unknown_uid};
  OptReal over_speed_hz {};
  OptReal under_speed_hz {};
  OptReal pole_slip_deg {};  ///< in (0, 180)
  OptReal efd_max {};
  OptReal efd_min {};
  OptReal delay {};
  OptReal breaker_time {};
};

/// One row of an EDAC table (automatic under-frequency load shedding,
/// Chile NTSyCS): stage `stage` of scheme `scheme` sheds `shed_fraction`
/// of `demand` (or of every demand at `bus`) when the frequency measured
/// at `meter_bus` (default: the load's bus) is below `f_hz` and/or the
/// RoCoF is below `rocof_hz_s`.
struct Edac
{
  Uid uid {unknown_uid};
  Name name {};
  OptName scheme {};
  Int stage {1};
  OptUid demand {};
  OptUid bus {};
  OptUid meter_bus {};
  OptReal f_hz {};
  OptReal f_dropout_hz {};  ///< dropout differential [Hz] (FrequencyRelay)
  OptReal rocof_hz_s {};
  OptReal delay {};
  OptReal breaker_time {};
  Real shed_fraction {0.0};
};

/// Automatic generation disconnection (EDAG, `mode` "trip") or reduction
/// (ERAG, `mode` "reduce": `fraction` of the mechanical power, fast
/// valving) of `generators`, triggered by
///  - "frequency": f at `bus` over (`f_mode` "over", default) / under
///    `f_hz`, and/or RoCoF beyond `rocof_hz_s`;
///  - "line_flow": |P| on `line` (at its bus_a) above `p_mw`;
///  - "line_open": `line` opens (any cause: event or protection).
struct Edag
{
  Uid uid {unknown_uid};
  Name name {};
  OptName mode {};  ///< "trip" (default) | "reduce"
  Name trigger {};
  OptUid bus {};
  OptReal f_hz {};
  OptReal f_dropout_hz {};  ///< dropout differential [Hz] (FrequencyRelay)
  OptName f_mode {};
  OptReal rocof_hz_s {};
  OptUid line {};
  OptReal p_mw {};
  OptReal delay {};
  OptReal breaker_time {};
  Array<Uid> generators {};
  OptReal fraction {};
};

/// Explicit change of one numeric setting of a protection record, only in
/// the instance file (the side-car): `array` ("edac_array", ...), the
/// record's `uid`, the `field` (f_hz, rocof_hz_s, delay, breaker_time,
/// f_dropout_hz, shed_fraction, v_pu, tf, t_rocof, tms, k, alpha,
/// over_speed_hz, under_speed_hz, pole_slip_deg, efd_max, efd_min, p_mw,
/// fraction) and its new `value`.
struct ProtectionOverride
{
  Uid uid {unknown_uid};
  Name array {};
  Uid record {unknown_uid};
  Name field {};
  Real value {0.0};
  OptName reason {};
};

/// A protection library file: the scheme settings, merged by uid.
struct ProtectionLibrary
{
  OptInt version {};
  Array<FrequencyMeter> frequency_meter_array {};
  Array<FrequencyRelay> frequency_relay_array {};
  Array<VoltageRelay> voltage_relay_array {};
  Array<GeneratorProtection> generator_protection_array {};
  Array<Edac> edac_array {};
  Array<Edag> edag_array {};
};

}  // namespace gtopt::stab
