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
 * the planning carry; a dangling uid is
 * a validator error (`validate_protections`).
 *
 * Library file.  The scheme settings (stages in Hz, s, p.u., RoCoF
 * thresholds, shed fractions) may live in separate files listed in the
 * side-car's `protection_files`, each a `ProtectionLibrary` (the twelve
 * arrays below), so the same file can be read by gtopt (optimal EDAC
 * design).  Merge rule: one definition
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
 * after the trip.  Each stage trips once.  A picked-up stage resets
 * only beyond its dropout value (pickup/reset hysteresis: the
 * `*_dropout_*` / `reset_ratio` fields and `options.relay_*`; IBR
 * ride-through curves have none).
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
  /// `options.relay_f_dropout_hz`, else 0.02 Hz; docs/protections.md
  /// §3).
  OptReal f_dropout_hz {};
  OptName mode {};  ///< "under" (default) | "over"
  /// RoCoF threshold [Hz/s]: negative operates on falling frequency
  /// (df/dt <= threshold), positive on rising (df/dt >= threshold).
  OptReal rocof_hz_s {};
  /// RoCoF dropout differential [Hz/s] (default
  /// `options.relay_rocof_dropout_hz_s`, else 0.10 Hz/s).
  OptReal rocof_dropout_hz_s {};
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
  /// Reset ratio (IEC 60255-127: reset value / start value): a
  /// picked-up stage resets at v_pu · reset_ratio, > 1 for "under",
  /// < 1 for "over" (default `options.relay_uv_reset_ratio` 1.05 /
  /// `options.relay_ov_reset_ratio` 0.95; 1: reset at the pickup).
  OptReal reset_ratio {};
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
  /// Dropout differential of the speed stages [Hz] (default
  /// `options.relay_f_dropout_hz`, as a frequency relay).
  OptReal f_dropout_hz {};
  OptReal pole_slip_deg {};  ///< in (0, 180)
  OptReal efd_max {};
  OptReal efd_min {};
  OptReal delay {};
  OptReal breaker_time {};
};

/// Ride-through protection of an inverter-based resource (AT IBR 2026,
/// CNE, Art. 3-8 and 4-1; IEEE 2800-2022 §7): trips `generator` when the
/// voltage, frequency, RoCoF or phase jump measured at `bus` (default:
/// the generator's bus) leaves the stay-connected zone.
///
/// A ride-through curve is data: points (t_k [s], x_k), each one a
/// definite-time stage "beyond x_k continuously for longer than t_k".
/// Listing the upper corner of each step of a ramp (uv: the highest
/// voltage of the step) never trips inside the zone; the approximation
/// is at most one step late.  The trip is a disconnection: momentary
/// cessation (zero current, no trip, recovery) is the converter
/// control's (REEC_D vblkl / vblkh / tblkdelay).
struct IbrProtection
{
  Uid uid {unknown_uid};
  Name name {};
  Uid generator {unknown_uid};
  OptUid bus {};  ///< measurement bus (default: the generator's)
  /// "gfl" (default) | "gfm": the phase-jump default 25 | 30 [deg]
  OptName forming {};
  Array<Real> uv_t {};  ///< under-voltage curve: durations [s]
  Array<Real> uv_v {};  ///< under-voltage curve: levels [p.u.]
  Array<Real> ov_t {};  ///< over-voltage curve [s]
  Array<Real> ov_v {};  ///< over-voltage curve [p.u.]
  Array<Real> uf_t {};  ///< under-frequency curve [s]
  Array<Real> uf_hz {};  ///< under-frequency curve [Hz]
  Array<Real> of_t {};  ///< over-frequency curve [s]
  Array<Real> of_hz {};  ///< over-frequency curve [Hz]
  OptReal rocof_hz_s {};  ///< |RoCoF| trip [Hz/s] (> 0; none if unset)
  OptReal rocof_delay {};  ///< [s] (default 0)
  /// Phase-jump trip [deg]: |θ − θ_washout| above it trips at once
  /// (default 25 gfl / 30 gfm; <= 0 disables).
  OptReal phase_jump_deg {};
  OptReal phase_jump_tf {};  ///< washout of the jump measure [s] (0.02)
  /// The phase-jump stage is supervised: armed only while |V| is above
  /// it [p.u.] (default 0.5; the angle of a collapsed voltage is noise).
  OptReal phase_jump_vmin {};
  OptReal breaker_time {};  ///< [s]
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
  OptReal rocof_dropout_hz_s {};  ///< [Hz/s] (FrequencyRelay)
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
  OptReal rocof_dropout_hz_s {};  ///< [Hz/s] (FrequencyRelay)
  OptUid line {};
  OptReal p_mw {};
  OptReal delay {};
  OptReal breaker_time {};
  Array<Uid> generators {};
  OptReal fraction {};
};

/// One zone of a distance relay (ANSI 21) at one end of `line`: the
/// apparent positive-sequence impedance Z = V/I seen there (V of the
/// relay bus, I the current into the line at that end) inside the zone's
/// characteristic picks the zone up; it trips after `delay`.
///
/// Impedances (`reach`, `offset`, `x_reach`, `r_reach`, `r_reach_left`)
/// are in `unit`: "pu" (system base, default), "ohm" (primary ohms; the
/// relay bus needs its `voltage` [kV]) or "line" (multiples of the
/// protected line's |r + jx|: reach 0.8 = 80 % of the line).
///  - "mho": circle through reach∠angle_deg and −offset∠angle_deg;
///  - "quadrilateral": reactance line X = x_reach, right / left blinders
///    parallel to angle_deg crossing the R axis at r_reach and
///    −r_reach_left, directional line dir_deg below the R axis.
/// `direction` "reverse" looks behind the relay (−Z).  `power_swing`
/// names a power-swing element (`power_swing_array`) at the same line end
/// whose blocking signal blocks this zone (PSB).  Action: open `open_line`
/// (default: the protected line); `monitor` true only logs.
struct DistanceRelay
{
  Uid uid {unknown_uid};
  Name name {};
  Uid line {unknown_uid};
  OptUid bus {};  ///< relay end: the line's bus_a (default) or bus_b
  OptInt zone {};  ///< zone number (the log's stage; default 1)
  OptName shape {};  ///< "mho" (default) | "quadrilateral"
  OptName direction {};  ///< "forward" (default) | "reverse"
  OptName unit {};  ///< "pu" (default) | "ohm" | "line"
  OptReal reach {};  ///< mho: forward reach along angle_deg
  OptReal offset {};  ///< mho: reverse offset (default 0)
  /// Characteristic / blinder angle [deg] (default: the line's
  /// impedance angle atan2(x, r)).
  OptReal angle_deg {};
  OptReal x_reach {};  ///< quadrilateral: reactive reach
  OptReal r_reach {};  ///< quadrilateral: right blinder at R = r_reach
  OptReal r_reach_left {};  ///< quadrilateral: left blinder (def. r_reach)
  OptReal dir_deg {};  ///< quadrilateral: directional line [deg] (def. 15)
  OptUid power_swing {};  ///< PSB element that blocks this zone
  OptReal delay {};  ///< zone time [s] (default 0)
  OptReal breaker_time {};  ///< [s] (default 0)
  Array<Uid> open_line {};  ///< default: the protected line
  OptBool monitor {};  ///< true: log only, open nothing (default false)
};

/// Power-swing blocking (ANSI 68, PSB) and out-of-step tripping (ANSI 78,
/// OOS) at one end of `line`, on the same apparent impedance as the
/// distance zones.  Two concentric regions (`shape`):
///  - "blinders" (default): blinders parallel to `angle_deg` crossing the
///    R axis at ±r_outer and ±r_inner and, when given, reactance limits
///    x_*_bottom < X < x_* (bottom default −x_*: |X| < x_*), i.e. the
///    two-blinder scheme or the concentric rectangles of IEEE PSRC D6
///    App. B;
///  - "mho": concentric mho circles through r_outer∠angle_deg and
///    −offset_outer∠angle_deg (inner: r_inner, offset_inner), PSRC D6
///    §4.1.1.
/// The impedance entering the
/// outer region starts a timer; still between the blinders after `t_psb`
/// it is a power swing (a fault jumps inside the inner region at once):
/// the element blocks the zones that name it, until the impedance
/// leaves the outer region or `t_unblock` expires.  `oos_trip`:
///  - "way_in": trip when a detected swing enters the inner region;
///  - "way_out": trip when a detected swing that crossed the inner region
///    leaves the outer one on the side opposite to its entry (a pole
///    slip);
///  - "none" (default): blocking only.
struct PowerSwingRelay
{
  Uid uid {unknown_uid};
  Name name {};
  Uid line {unknown_uid};
  OptUid bus {};  ///< relay end (default the line's bus_a)
  OptName unit {};  ///< "pu" (default) | "ohm" | "line"
  OptName shape {};  ///< "blinders" (default) | "mho"
  /// blinders: outer blinders at R = ±r_outer; mho: the outer reach
  Real r_outer {0.0};
  /// blinders: inner blinders at R = ±r_inner; mho: the inner reach
  /// (< r_outer)
  Real r_inner {0.0};
  OptReal x_outer {};  ///< outer top reactance limit X < x_outer
  OptReal x_inner {};  ///< inner top reactance limit X < x_inner
  /// outer bottom reactance limit X > x_outer_bottom (default −x_outer)
  OptReal x_outer_bottom {};
  /// inner bottom reactance limit X > x_inner_bottom (default −x_inner)
  OptReal x_inner_bottom {};
  OptReal offset_outer {};  ///< mho: outer reverse offset (default 0)
  OptReal offset_inner {};  ///< mho: inner reverse offset (default 0)
  OptReal angle_deg {};  ///< blinder angle (default the line's angle)
  OptReal t_psb {};  ///< swing timer between the blinders [s] (def. 0.03)
  OptReal t_unblock {};  ///< longest blocking [s] (default: unlimited)
  OptBool block {};  ///< assert the PSB signal (default true)
  OptName oos_trip {};  ///< "none" (default) | "way_in" | "way_out"
  OptReal delay {};  ///< OOS trip delay [s] (default 0)
  OptReal breaker_time {};
  Array<Uid> open_line {};  ///< OOS trip: default the line
  OptBool monitor {};
};

/// Teleprotection of the local zone `local_zone` (a distance zone at
/// this end, usually the overreaching zone 2) from the zone
/// `remote_zone` at the other end of the same line, with the channel
/// time `channel_time`:
///  - "pott" (permissive overreaching transfer trip): the remote zone
///    sends while it is picked up; trip when the local zone is picked up
///    and the signal has been received;
///  - "acceleration" (zone acceleration): the remote zone sends when it
///    trips; the received signal (latched) trips the picked-up local
///    zone without waiting for its own delay.
/// Then `delay` (coordination, default 0) and `breaker_time`; action:
/// open `open_line` (default the local zone's line).
struct Teleprotection
{
  Uid uid {unknown_uid};
  Name name {};
  Name scheme {};  ///< "pott" | "acceleration"
  Uid local_zone {unknown_uid};
  Uid remote_zone {unknown_uid};
  OptReal channel_time {};  ///< [s] (default 0.02)
  OptReal delay {};
  OptReal breaker_time {};
  Array<Uid> open_line {};
  OptBool monitor {};
};

/// A special protection scheme (SPS / multi-area protection, NTSyCS
/// "Sistemas de Protección Multiárea"; EDAG / ERAG / EDAC automatismos
/// armed by contingency): general AND / OR logic over measurements of
/// several areas, armed by the operating state, with a communication
/// delay to its actions.  The scheme itself holds the timing; its
/// conditions (`scheme_condition_array`) and actions
/// (`scheme_action_array`) are flat rows that name it:
///
///  - trigger conditions with the same `group` are AND-ed; the groups
///    are OR-ed: the scheme picks up when every condition of one group
///    holds, trips after `delay` if they keep holding, and acts once
///    (the first group that trips; `one_shot` false lets every group
///    act once);
///  - arming conditions (`role` "arm") are AND-ed: with `arm_mode`
///    "initial" (default) they are read on the pre-disturbance operating
///    point and a scheme not armed then stays out (logged "disarmed"),
///    as an operator arms an automatism for a dispatch; with
///    "continuous" they join every group (the scheme acts only while
///    armed);
///  - each action reaches its element `channel_time` + its own `delay`
///    after the trip, then `breaker_time` (EDAG, ERAG, EDAC load
///    shedding, line opening, reclose blocking).
///
/// `edag_array` records are the one-condition, one-action case of this
/// logic and are built by the same code.
struct SpecialProtection
{
  Uid uid {unknown_uid};
  Name name {};
  OptName arm_mode {};  ///< "initial" (default) | "continuous"
  OptReal delay {};  ///< pickup -> trip [s] (default 0)
  OptReal channel_time {};  ///< trip -> actions sent [s] (default 0)
  OptReal breaker_time {};  ///< [s] (default 0)
  OptBool one_shot {};  ///< act once for all groups (default true)
  OptBool monitor {};  ///< true: log only, act on nothing (default false)
};

/// One condition of a special protection scheme (`scheme` uid).
///  - "frequency": f at `bus` [Hz] (meter of the bus);
///  - "rocof": RoCoF at `bus` [Hz/s];
///  - "voltage": |V| at `bus` [p.u.];
///  - "line_flow": P on `line` [MW] at its end `bus` (default bus_a),
///    |P| unless `signed` (then positive into the line);
///  - "line_open": `line` is open (value not used);
///  - "line_closed": `line` is in service (value not used);
///  - "angle_difference": θ(bus) − θ(bus_b) [deg], wrapped to
///    (−180, 180].
/// `mode` "over" (default) holds while the measure is above `value`,
/// "under" below it (rocof: by the sign of `value` when not given);
/// `dropout` is the pickup / dropout differential in the measure's unit
/// (unset: frequency `options.relay_f_dropout_hz`, rocof
/// `options.relay_rocof_dropout_hz_s`, voltage |value·(ratio − 1)| with
/// the under / over reset ratio of the options; the other kinds 0).
struct SchemeCondition
{
  Uid uid {unknown_uid};
  Name name {};
  Uid scheme {unknown_uid};
  OptName role {};  ///< "trigger" (default) | "arm"
  OptInt group {};  ///< OR-group of a trigger (default 1)
  Name kind {};
  OptUid bus {};
  OptUid bus_b {};
  OptUid line {};
  OptName mode {};  ///< "over" (default) | "under"
  OptReal value {};
  OptReal dropout {};  ///< [unit of the measure] (default: see above)
  OptBool signed_flow {};  ///< line_flow: signed P (default |P|)
};

/// One action of a special protection scheme (`scheme` uid) on
/// `elements` (generator, demand or line uids):
///  - "trip_generator" (EDAG), "reduce_generation" (ERAG: `fraction` of
///    Pm), "shed_load" (EDAC: `fraction` of the initial load, default
///    1), "open_line", "block_reclose" (a later close of the line —
///    scheduled `line_close` or a recloser — is refused and logged).
/// It arrives `delay` after the scheme's channel time.
struct SchemeAction
{
  Uid uid {unknown_uid};
  Name name {};
  Uid scheme {unknown_uid};
  Name kind {};
  Array<Uid> elements {};
  OptReal fraction {};
  OptReal delay {};  ///< extra delay after the channel time [s] (def. 0)
};

/// Explicit change of one numeric setting of a protection record, only in
/// the instance file (the side-car): `array` ("edac_array", ...), the
/// record's `uid`, the `field` (f_hz, rocof_hz_s, delay, breaker_time,
/// f_dropout_hz, rocof_dropout_hz_s, reset_ratio, shed_fraction, v_pu,
/// tf, t_rocof, tms, k, alpha, over_speed_hz, under_speed_hz,
/// pole_slip_deg, efd_max, efd_min, p_mw, fraction, reach, offset, angle_deg,
/// x_reach, r_reach, r_reach_left, dir_deg, r_outer, r_inner, x_outer, x_inner,
/// x_outer_bottom, x_inner_bottom, offset_outer, offset_inner, t_psb,
/// t_unblock, channel_time, value, dropout) and its new `value`.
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
  Array<IbrProtection> ibr_protection_array {};
  Array<Edac> edac_array {};
  Array<Edag> edag_array {};
  Array<DistanceRelay> distance_relay_array {};
  Array<PowerSwingRelay> power_swing_array {};
  Array<Teleprotection> teleprotection_array {};
  Array<SpecialProtection> special_protection_array {};
  Array<SchemeCondition> scheme_condition_array {};
  Array<SchemeAction> scheme_action_array {};
};

}  // namespace gtopt::stab
