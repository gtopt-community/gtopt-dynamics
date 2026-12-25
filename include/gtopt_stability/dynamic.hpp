// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      dynamic.hpp
 * @brief     Dynamic side-car data (`*.dyn.json`) keyed by gtopt uids
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * One array per standard model, one element per device, each pointing
 * to the static element it animates by uid (`generator`, `demand`), the
 * `InertiaProvision` pattern of gtopt.  Parameters keep the PSS/E names
 * (lower case, in PSS/E CON order) and units (per unit on the machine
 * base `mbase`, seconds), so a `.dyr` record maps 1:1 onto an element.
 * One array per model (instead of the tagged variant sketched in
 * docs/state-of-the-art.md §5.3) keeps every contract a plain
 * daw_json_link member list.  The schema (version 2) is shared with the
 * importers of gtopt (`pf2gtopt`, `psse2gtopt`): docs/dyn-json.md.
 */

#pragma once

#include <gtopt_stability/network.hpp>
#include <gtopt_stability/protection.hpp>

namespace gtopt::stab
{

/// Swing-equation form (the tools differ; `machine_dae.hpp`).
///  - "pss_e":   2H dΔω/dt = (Pm − D·Δω)/(1+Δω) − Te
///  - "torque":  2H dΔω/dt = Pm/(1+Δω) − Te − D·Δω   (TOPS, PowerFactory)
///  - "power":   2H dΔω/dt = Pm − Te − D·Δω          (ANDES, PSAT)
///  - "torque_terminal" / "power_terminal": the same with the terminal
///    power Pe instead of the air-gap Te = Pe + Ra·I² (equal at Ra = 0)

/// Classical machine: constant |E'| behind X'd.
struct Gencls
{
  Uid uid {unknown_uid};
  Name name {};
  Uid generator {unknown_uid};
  OptReal mbase {};  ///< [MVA] (default: system base)
  OptReal cosn {};  ///< rated power factor (default 1)
  /// inertia [s]; 0 = infinite bus: the terminal voltage stays at its
  /// load-flow value (xdp not used) -- unlike PSS/E, see infinite_inertia
  Real h {0.0};
  OptReal d {};  ///< damping [p.u.]
  OptReal ra {};
  Real xdp {0.0};  ///< X'd [p.u.]
  OptName swing {};
  /// PSS/E GENCLS H = 0: an EMF of constant magnitude and angle (infinite
  /// inertia) behind ra + j xdp, so the terminal voltage moves with the
  /// current.  Importers of PSS/E data set it for H = 0; `h` is then not
  /// used.
  OptBool infinite_inertia {};
};

/// PSS/E GENROU (round rotor, quadratic saturation).
struct Genrou
{
  Uid uid {unknown_uid};
  Name name {};
  Uid generator {unknown_uid};
  OptReal mbase {};
  OptReal cosn {};
  Real td0p {0.0}, td0pp {0.0}, tq0p {0.0}, tq0pp {0.0};
  Real h {0.0};
  OptReal d {};
  Real xd {0.0}, xq {0.0}, xdp {0.0}, xqp {0.0}, xdpp {0.0}, xl {0.0};
  OptReal s10 {}, s12 {};
  OptReal ra {};
  OptName swing {};
};

/// PSS/E GENSAL (salient pole, quadratic saturation on e'q, X''q =
/// X''d).
struct Gensal
{
  Uid uid {unknown_uid};
  Name name {};
  Uid generator {unknown_uid};
  OptReal mbase {};
  OptReal cosn {};
  Real td0p {0.0}, td0pp {0.0}, tq0pp {0.0};
  Real h {0.0};
  OptReal d {};
  Real xd {0.0}, xq {0.0}, xdp {0.0}, xdpp {0.0}, xl {0.0};
  OptReal s10 {}, s12 {};
  OptReal ra {};
  OptName swing {};
};

/// Sixth-order subtransient model (Anderson–Fouad / PowerFactory
/// standard model, as in TOPS `GEN`): e'q, e'd, e''q, e''d, X''q = X''d,
/// no leakage, no saturation.
struct Sixth
{
  Uid uid {unknown_uid};
  Name name {};
  Uid generator {unknown_uid};
  OptReal mbase {};
  OptReal cosn {};
  Real h {0.0};
  OptReal d {};
  Real xd {0.0}, xq {0.0}, xdp {0.0}, xqp {0.0}, xdpp {0.0};
  Real td0p {0.0}, tq0p {0.0}, td0pp {0.0}, tq0pp {0.0};
  OptName swing {};
};

/// PSS/E SEXS simplified excitation system.  `ta_tb` is the PSS/E
/// ratio TA/TB (dimensionless), `tb` the lag [s]: the lead-lag reads
/// (1 + s·TA) / (1 + s·TB).
struct Sexs
{
  Uid uid {unknown_uid};
  Name name {};
  Uid generator {unknown_uid};
  Real ta_tb {1.0};  ///< TA/TB [-]
  Real tb {1.0};
  Real k {1.0};
  Real te {0.0};
  Real emin {-99.0}, emax {99.0};
};

/// IEEE type 1 exciter (PSS/E IEEET1).
struct Ieeet1
{
  Uid uid {unknown_uid};
  Name name {};
  Uid generator {unknown_uid};
  Real tr {0.0};
  Real ka {1.0}, ta {0.0};
  Real vrmax {99.0}, vrmin {-99.0};
  Real ke {1.0}, te {1.0};
  Real kf {0.0}, tf {1.0};
  OptReal switch_ {};  ///< PSS/E "Switch" CON, kept for the dyr round trip
  /// Quadratic saturation through (E1, SE1), (E2, SE2) (PSS/E) ...
  OptReal e1 {}, se1 {}, e2 {}, se2 {};
  /// ... or exponential SE(Efd) = A·exp(B·Efd) (Anderson & Fouad,
  /// PowerFactory `avr_IEEET1S` "A", "B"); never both.
  OptReal sat_a {}, sat_b {};
};

/// IEEE 421.5 ST1A (PSS/E ESST1A).  UEL/VOS select where the
/// under-excitation limiter and the PSS enter (1 = PSS at the voltage
/// error, the only placement supported; no UEL/OEL models yet).
struct Esst1a
{
  Uid uid {unknown_uid};
  Name name {};
  Uid generator {unknown_uid};
  OptInt uel {}, vos {};
  Real tr {0.0};
  OptReal vimax {}, vimin {};  ///< default ±99 (no limit)
  Real tc {0.0}, tb {0.0};
  OptReal tc1 {}, tb1 {};  ///< default 0 (no second lead-lag)
  Real ka {1.0}, ta {0.0};
  OptReal vamax {}, vamin {};  ///< default ±99
  Real vrmax {99.0}, vrmin {-99.0};
  Real kc {0.0};
  Real kf {0.0}, tf {1.0};
  OptReal klr {}, ilr {};  ///< field current limiter, default off
};

/// IEEE 421.5 ST4B (PSS/E ESST4B): PI voltage regulator, PI inner
/// field-voltage loop, compound source (KP, KI, XL, THETAP [deg]).
struct Esst4b
{
  Uid uid {unknown_uid};
  Name name {};
  Uid generator {unknown_uid};
  Real tr {0.0};
  Real kpr {1.0}, kir {0.0};
  Real vrmax {99.0}, vrmin {-99.0};
  Real ta {0.0};
  Real kpm {1.0}, kim {0.0};
  Real vmmax {99.0}, vmmin {-99.0};
  OptReal kg {};  ///< default 0
  Real kp {1.0};
  OptReal ki {};  ///< default 0
  OptReal vbmax {};  ///< default 99
  Real kc {0.0};
  OptReal xl {};  ///< default 0
  OptReal thetap {};  ///< [deg], default 0
};

/// IEEE 421.5-2016 AC7B rotating exciter (PSS/E ESAC7B).
struct Esac7b
{
  Uid uid {unknown_uid};
  Name name {};
  Uid generator {unknown_uid};
  Real tr {0.0};
  Real kpr {1.0}, kir {0.0}, kdr {0.0};
  Real tdr {1.0};
  Real vrmax {99.0}, vrmin {-99.0};
  Real kpa {1.0}, kia {0.0};
  Real vamax {99.0}, vamin {-99.0};
  Real kp {1.0};
  Real kl {0.0};
  Real te {1.0};
  Real kc {0.0}, kd {0.0}, ke {1.0};
  Real kf1 {0.0}, kf2 {0.0}, kf3 {0.0};
  Real tf3 {1.0};
  Real vemin {0.0};
  Real vfemax {99.0};
  OptReal e1 {}, se1 {}, e2 {}, se2 {};
};

/// IEEE 421.5-2016 AC8B rotating exciter (PSS/E ESAC8B): PID regulator,
/// no inner field loop.  The 2005 form (PSS/E) lacks the PID limits, KC,
/// KD, VFEMAX and VEMIN: unset, they are off (KC = KD = 0).
struct Esac8b
{
  Uid uid {unknown_uid};
  Name name {};
  Uid generator {unknown_uid};
  Real tr {0.0};
  Real kpr {1.0}, kir {0.0}, kdr {0.0};
  Real tdr {1.0};
  OptReal vpidmax {}, vpidmin {};  ///< default off
  Real ka {1.0}, ta {0.0};
  Real vrmax {99.0}, vrmin {-99.0};
  Real te {1.0};
  OptReal kc {}, kd {};  ///< default 0
  Real ke {1.0};
  OptReal e1 {}, se1 {}, e2 {}, se2 {};
  OptReal vfemax {}, vemin {};  ///< default off
};

/// IEEE 421.5 DC1A DC commutator exciter (PSS/E ESDC1A).
struct Esdc1a
{
  Uid uid {unknown_uid};
  Name name {};
  Uid generator {unknown_uid};
  Real tr {0.0};
  Real ka {1.0}, ta {0.0};
  Real tb {0.0}, tc {0.0};
  Real vrmax {99.0}, vrmin {-99.0};
  Real ke {1.0}, te {1.0};
  Real kf {0.0}, tf1 {1.0};
  OptReal switch_ {};  ///< PSS/E "Switch" CON, kept for the dyr round trip
  OptReal e1 {}, se1 {}, e2 {}, se2 {};
};

/// IEEE 1979 type 1 exciter with lead-lag (PSS/E IEEEX1): ESDC1A without
/// the EFD >= 0 clamp.
struct Ieeex1
{
  Uid uid {unknown_uid};
  Name name {};
  Uid generator {unknown_uid};
  Real tr {0.0};
  Real ka {1.0}, ta {0.0};
  Real tb {0.0}, tc {0.0};
  Real vrmax {99.0}, vrmin {-99.0};
  Real ke {1.0}, te {1.0};
  Real kf {0.0}, tf {1.0};
  OptReal e1 {}, se1 {}, e2 {}, se2 {};
};

/// IEEE 421.5 DC4B DC exciter with PID regulator (PSS/E ESDC4B).
struct Esdc4b
{
  Uid uid {unknown_uid};
  Name name {};
  Uid generator {unknown_uid};
  Real tr {0.0};
  Real kpr {1.0}, kir {0.0}, kdr {0.0};
  Real tdr {1.0};
  Real vrmax {99.0}, vrmin {0.0};  ///< VRMIN != 0 not supported
  Real ka {1.0}, ta {0.01};
  Real ke {1.0}, te {1.0};
  Real kf {0.0}, tf {1.0};
  OptReal e1 {}, se1 {}, e2 {}, se2 {};
  OptReal vemin {};  ///< default 0
};

/// IEEE 421.5 AC1A alternator-rectifier exciter (PSS/E ESAC1A).
struct Esac1a
{
  Uid uid {unknown_uid};
  Name name {};
  Uid generator {unknown_uid};
  Real tr {0.0};
  Real tb {0.0}, tc {0.0};
  Real ka {1.0}, ta {0.0};
  Real vamax {99.0}, vamin {-99.0};
  Real te {1.0};
  Real kf {0.0}, tf {1.0};
  Real kc {0.0}, kd {0.0}, ke {1.0};
  OptReal e1 {}, se1 {}, e2 {}, se2 {};
  Real vrmax {99.0}, vrmin {-99.0};
};

/// IEEE 1981 AC1 alternator-rectifier exciter (PSS/E EXAC1): AC1A
/// without the VA stage, KA lag limited by VRMAX / VRMIN.
struct Exac1
{
  Uid uid {unknown_uid};
  Name name {};
  Uid generator {unknown_uid};
  Real tr {0.0};
  Real tb {0.0}, tc {0.0};
  Real ka {1.0}, ta {0.0};
  Real vrmax {99.0}, vrmin {-99.0};
  Real te {1.0};
  Real kf {0.0}, tf {1.0};
  Real kc {0.0}, kd {0.0}, ke {1.0};
  OptReal e1 {}, se1 {}, e2 {}, se2 {};
};

/// IEEE 1981 AC2 high initial response alternator-rectifier exciter
/// (PSS/E EXAC2).
struct Exac2
{
  Uid uid {unknown_uid};
  Name name {};
  Uid generator {unknown_uid};
  Real tr {0.0};
  Real tb {0.0}, tc {0.0};
  Real ka {1.0}, ta {0.0};
  Real vamax {99.0}, vamin {-99.0};
  Real kb {1.0};
  Real vrmax {99.0}, vrmin {-99.0};
  Real te {1.0};
  Real kl {0.0}, kh {0.0};
  Real kf {0.0}, tf {1.0};
  Real kc {0.0}, kd {0.0}, ke {1.0};
  Real vlr {99.0};
  OptReal e1 {}, se1 {}, e2 {}, se2 {};
};

/// PSS/E SCRX bus- or solid-fed SCR exciter.  `ta_tb` is TA/TB, as in
/// SEXS.
struct Scrx
{
  Uid uid {unknown_uid};
  Name name {};
  Uid generator {unknown_uid};
  Real ta_tb {1.0};
  Real tb {1.0};
  Real k {1.0};
  Real te {0.0};
  Real emin {-99.0}, emax {99.0};
  OptInt cswitch {};  ///< 0 (default): bus fed, EFD = VR·VT; 1: solid fed
  OptReal rc_rfd {};  ///< crowbar rc/rfd; 0 (default): none, IFD < 0 is free
};

// ---- excitation limiters (IEEE 421.5-2016 §9-§11) --------------------------
//
// Each limiter drives the exciter of its generator (`generator`) at
// `position` 1 (default): the summing point, its output added to the
// voltage error; 2: the take-over HV (UEL) / LV (OEL) gate of the
// exciter.  Which exciters have which gates: docs/limitadores-excitacion.md.
// Signals in p.u. of the machine: IFD is Xad·Ifd (1 p.u. = rated
// open-circuit voltage on the air-gap line), P, Q and It on the machine
// MVA base.  Equations follow the Dynawo Modelica models (MPL-2.0).

/// IEEE 421.5-2016 OEL2C over-excitation limiter: inverse-time (or
/// fixed-time) thermal timer releasing a field current reference ramp
/// from IINST down to ILIM, PID on the field current error, two limited
/// lead-lags.  `position` 1: VOEL ≤ 0 added at the summing point; 2: the
/// LV gate of the exciter.
struct Oel2c
{
  Uid uid {unknown_uid};
  Name name {};
  Uid generator {unknown_uid};
  OptInt position {};  ///< 1 (default): summing point; 2: LV gate
  Real kscale {1.0}, troel {0.0}, kact {1.0};
  Real itfpu {1.05};  ///< reference current of the inverse-time curve
  Real iinst {1.5};  ///< instantaneous limit (reference when inactive)
  Real ilim {1.05};  ///< thermal (continuous) limit
  OptReal ireset {};  ///< reset reference: only 0 / unset (not modelled)
  Real c1 {2.0}, k1 {1.0};  ///< ramp rate K1·(IS^C1 − 1) (sw1 = 1)
  Real c2 {2.0}, k2 {1.0};  ///< heating rate K2·(IS^C2 − 1)
  Real vinvmax {99.0}, vinvmin {-99.0};  ///< inverse-time rate limits
  Real fixedru {0.0}, fixedrd {0.0};  ///< fixed rate added (IS ≤ 1 / > 1)
  Real tfcl {10.0};  ///< timer level that releases the ramp [s]
  Real tmax {99.0}, tmin {0.0};  ///< timer limits [s]
  Real kfb {0.0};  ///< timer feedback gain
  Real krd {-1.0}, kru {1.0};  ///< fixed ramp rates (sw1 = 0) [p.u./s]
  Real kzru {0.99};  ///< ramp-up threshold as a share of tfcl
  OptInt sw1 {};  ///< 1: ramp rates K1·(IS^C1 − 1); 0 (default): krd/kru
  Real taoel {0.0};  ///< reference filter [s]
  Real kpoel {1.0}, kioel {0.0}, kdoel {0.0}, tdoel {0.0};
  Real voelmax1 {0.0}, voelmin1 {-99.0};
  Real voelmax2 {99.0}, voelmin2 {-99.0};
  Real voelmax3 {0.0}, voelmin3 {-99.0};
  Real tc1oel {0.0}, tb1oel {0.0}, tc2oel {0.0}, tb2oel {0.0};
};

/// IEEE 421.5-2016 UEL1 circular under-excitation limiter: |KUC·Vt −
/// j·It| − KUR·|Vt| into a non-windup PI and two lead-lags.
struct Uel1
{
  Uid uid {unknown_uid};
  Name name {};
  Uid generator {unknown_uid};
  OptInt position {};  ///< 1 (default): summing point; 2: HV gate
  Real kuc {1.0}, kur {1.0};
  Real vucmax {99.0}, vurmax {99.0};
  OptReal kuf {};  ///< stabilizer input gain: only 0 / unset (no VF)
  Real kul {1.0}, kui {0.0};
  Real vuimax {99.0}, vuimin {0.0};
  Real tu1 {0.0}, tu2 {0.0}, tu3 {0.0}, tu4 {0.0};
};

/// IEEE 421.5-2016 UEL2C P-Q under-excitation limiter: Qref = F(P/VB^k1)
/// ·VB^k2 from a table of up to 7 points, error Qref − Q times a fixed
/// or an adjustable gain, non-windup PI and two limited lead-lags.
struct Uel2c
{
  Uid uid {unknown_uid};
  Name name {};
  Uid generator {unknown_uid};
  OptInt position {};  ///< 1 (default): summing point; 2: HV gate
  Real tuv {0.0}, vbias {0.0};
  Real k1 {0.0}, k2 {0.0};  ///< voltage exponents of P and Qref
  Real tup {0.0}, tuq {0.0}, tqref {0.0};
  /// F(P) table, 2..7 points (pk, qk), pk increasing, the first unset
  /// pk ends it; flat outside [p1, p_last].  Q < 0: under-excited
  OptReal p1 {}, q1 {}, p2 {}, q2 {}, p3 {}, q3 {}, p4 {}, q4 {};
  OptReal p5 {}, q5 {}, p6 {}, q6 {}, p7 {}, q7 {};
  OptReal kuf {};  ///< stabilizer input gain: only 0 / unset
  OptReal kfb {};  ///< ST7C voltage feedback: only 0 / unset
  OptInt sw1 {};  ///< 1: fixed gain kfix; 0 (default): adjustable gain
  Real kfix {1.0};
  Real tadj {0.0};
  Real xq {1.0};  ///< machine Xq of the adjustable gain
  Real kul {1.0}, kui {0.0};
  Real vuimax {99.0}, vuimin {0.0};
  Real tu1 {0.0}, tu2 {0.0}, tu3 {0.0}, tu4 {0.0};
  Real vuelmax1 {99.0}, vuelmin1 {0.0};
  Real vuelmax2 {99.0}, vuelmin2 {-99.0};
};

/// IEEE 421.5-2016 SCL1C stator current limiter: terminal current above
/// ISCLIM, after a fixed or an inverse time, drives an over-excited
/// (Q > VSCLDB) or under-excited (Q < −VSCLDB) PI; output VSCL = VSCLUEL
/// − VSCLOEL at the summing point (position 1 only).
struct Scl1c
{
  Uid uid {unknown_uid};
  Name name {};
  Uid generator {unknown_uid};
  OptInt position {};  ///< 1 (only): summing point
  Real isclim {1.05};  ///< terminal current pick-up
  Real k {2.0};  ///< timing exponent (integer)
  Real iqmin {0.0};  ///< reactive current dead band
  Real vscldb {0.0};  ///< reactive power dead band
  OptInt sw1 {};  ///< 1: reactive current mode; 0 (default): Q selector
  OptInt sw2 {};  ///< 1: inverse time; 0 (default): fixed time
  Real tdscl {0.0}, tinv {0.0};
  Real tit {0.0}, tqscl {0.0};
  Real kpoex {1.0}, kioex {0.0}, kpuex {1.0}, kiuex {0.0};
  Real vsclmax {99.0}, vsclmin {0.0};
};

/// PSS/E PIDGOV hydro turbine-governor (PID on the speed error, gate
/// servo, three-segment gate-power curve, water column).
struct Pidgov
{
  Uid uid {unknown_uid};
  Name name {};
  Uid generator {unknown_uid};
  OptInt feedback_flag {};  ///< ICON: 0 electrical power, 1 gate (default 1)
  Real rperm {0.05};
  Real treg {1.0};
  Real kp {1.0}, ki {0.0}, kd {0.0};
  Real ta {1.0};
  Real tb {1.0};
  Real dturb {0.0};
  Real g0 {0.0}, g1 {0.5}, p1 {0.5}, g2 {0.75}, p2 {0.75}, p3 {1.0};
  Real gmax {1.0}, gmin {0.0};
  Real atw {1.0};
  Real tw {1.0};
  Real velmax {99.0}, velmin {-99.0};
};

/// PSS/E IEEEG3 hydro governor-turbine: the IEEE Committee Report
/// (1973) "Dynamic models for steam and hydro turbines in power system
/// studies" mechanical-hydraulic governor as implemented by PSS/E.
/// Speed error and droop feedback -> pilot servo 1/(TG (1 + s TP)),
/// output (gate velocity) non-windup in [UC, UO] -> gate 1/s
/// non-windup in [PMIN, PMAX] -> water column a23 (1 + (a11 - a13 a21 /
/// a23) s TW)/(1 + a11 s TW) -> PMECH.  Droop feedback from the gate:
/// sigma + delta TR s/(1 + s TR).  CONs in PSS/E order.
struct Ieeeg3
{
  Uid uid {unknown_uid};
  Name name {};
  Uid generator {unknown_uid};
  Real tg {0.05};  ///< gate servo time constant TG (s), > 0
  Real tp {0.04};  ///< pilot valve time constant TP (s), >= 0
  Real uo {0.1};  ///< gate opening velocity limit (p.u./s), > 0
  Real uc {-0.1};  ///< gate closing velocity limit (p.u./s), < 0
  Real pmax {1.0}, pmin {0.0};  ///< gate limits (p.u. of mbase)
  Real sigma {0.05};  ///< permanent droop, > 0
  Real delta {0.3};  ///< temporary droop, >= 0
  Real tr {5.0};  ///< dashpot (reset) time constant TR (s), > 0
  Real tw {1.0};  ///< water inertia time constant TW (s), > 0
  Real a11 {0.5}, a13 {1.0}, a21 {1.5}, a23 {1.0};  ///< turbine coefficients
};

/// PSS/E TGOV1 steam turbine-governor.
struct Tgov1
{
  Uid uid {unknown_uid};
  Name name {};
  Uid generator {unknown_uid};
  Real r {0.05};
  Real t1 {0.5};
  Real vmax {1.0}, vmin {0.0};
  Real t2 {1.0}, t3 {1.0};
  OptReal dt {};
};

/// PSS/E GAST gas turbine-governor.
struct Gast
{
  Uid uid {unknown_uid};
  Name name {};
  Uid generator {unknown_uid};
  Real r {0.05};
  Real t1 {0.4}, t2 {0.1}, t3 {3.0};
  Real at {1.0}, kt {2.0};
  Real vmax {1.0}, vmin {0.0};
  Real dturb {0.0};
};

/// PSS/E HYGOV hydro turbine-governor.  `r_perm` / `r_temp` are the
/// PSS/E "R" (permanent droop) and "r" (temporary droop).
struct Hygov
{
  Uid uid {unknown_uid};
  Name name {};
  Uid generator {unknown_uid};
  Real r_perm {0.05}, r_temp {0.3};
  Real tr {5.0}, tf {0.05}, tg {0.5};
  Real velm {0.2};
  Real gmax {1.0}, gmin {0.0};
  Real tw {1.0};
  Real at {1.0};
  Real dturb {0.0};
  Real qnl {0.0};
};

/// PSS/E GGOV1 / GE general governor-turbine (IEEE 2013 task force):
/// PID speed governor with droop on Pe / FSR / valve stroke, load
/// (temperature) limiter, acceleration limiter, LV gate, valve, turbine.
/// Defaults: OpenIPSL PSSE.TG.GGOV1.
struct Ggov1
{
  Uid uid {unknown_uid};
  Name name {};
  Uid generator {unknown_uid};
  OptInt rselect {};  ///< droop feedback: 1 Pe, 0 none, -1 FSR, -2 stroke
  OptInt flag {};  ///< 1: fuel flow ∝ speed (default), 0: independent
  Real r {0.04};
  Real tpelec {1.0};
  Real maxerr {0.05}, minerr {-0.05};
  Real kpgov {10.0}, kigov {2.0};
  OptReal kdgov {}, tdgov {};  ///< default 0, 1
  Real vmax {1.0}, vmin {0.15};
  Real tact {0.5};
  Real kturb {1.5};
  Real wfnl {0.2};
  Real tb {0.1};
  OptReal tc {};  ///< default 0
  OptReal teng {};  ///< default 0 (a transport delay > 0 is not modelled)
  Real tfload {3.0};
  Real kpload {2.0}, kiload {0.67};
  Real ldref {1.0};
  OptReal dm {};  ///< default 0
  Real ropen {0.1}, rclose {-0.1};
  OptReal kimw {};  ///< default 0
  Real aset {0.1}, ka {10.0}, ta {0.1};
  OptReal trate {};  ///< default 0 (machine base)
  OptReal db {};  ///< default 0
  Real tsa {4.0}, tsb {5.0};
  OptReal rup {}, rdown {};  ///< not modelled (as OpenIPSL)
  OptReal delt {};  ///< PSS/E time step of the acceleration limiter, 0.005
  OptName load_limiter {};  ///< pss_e (default) | nonwindup
};

/// PSS/E IEEEG1 steam turbine-governor (single machine: the
/// low-pressure outputs K2, K4, K6, K8 also drive this machine).
struct Ieeeg1
{
  Uid uid {unknown_uid};
  Name name {};
  Uid generator {unknown_uid};
  OptInt ibus2 {}, im2 {};  ///< second machine (PSS/E ICONs; unsupported)
  Real k {20.0};
  Real t1 {0.0}, t2 {0.0}, t3 {0.1};
  Real uo {1.0}, uc {-1.0};
  Real pmax {1.0}, pmin {0.0};
  Real t4 {0.0};
  Real k1 {1.0};
  OptReal k2 {}, t5 {}, k3 {}, k4 {}, t6 {}, k5 {}, k6 {}, t7 {}, k7 {},
      k8 {};  ///< default 0
};

/// PSS/E TGOV5 steam turbine-governor with boiler dynamics and
/// coordinated (boiler-follow / turbine-follow) control, IEEE PES-TR1
/// (2013) Fig. 2-10: the IEEEG1 turbine with the valve flow scaled by
/// the throttle pressure PT, a load-reference integrator Po (K14,
/// RMAX/RMIN, LMAX/LMIN) closing on the electrical power, a pressure
/// controller KI(1+sTI)(1+sTR)/(s(1+sTR1)) in [CMIN, CMAX], fuel
/// dynamics e^(−sTD)/((1+sTF)(1+sTW)) (the delay as a Padé 2/2) and the
/// drum 1/(CB s).  PSS/E CONs, machine base; the second (LP) output of
/// K2..K8 is not supported.
struct Tgov5
{
  Uid uid {unknown_uid};
  Name name {};
  Uid generator {unknown_uid};
  Real k {20.0};
  Real t1 {0.0}, t2 {0.0}, t3 {0.1};
  Real uo {1.0}, uc {-1.0};
  Real vmax {1.0}, vmin {0.0};
  Real t4 {0.0};
  Real k1 {1.0};
  OptReal k2 {}, t5 {}, k3 {}, k4 {}, t6 {}, k5 {}, k6 {}, t7 {}, k7 {},
      k8 {};  ///< default 0
  Real k9 {0.0};  ///< pressure-drop coefficient on PD
  Real k10 {0.0}, k11 {0.0};  ///< fuel feed-forward of ms, Desired MW
  Real k12 {0.0}, k13 {0.0}, k14 {0.0};
  Real rmax {1.0}, rmin {-1.0};  ///< load-reference rate [p.u./s]
  Real lmax {1.0}, lmin {0.0};  ///< load-reference limits
  Real c1 {0.0}, c2 {1.0}, c3 {1.0};
  Real b {0.0};  ///< frequency bias of the Desired MW
  Real cb {100.0};  ///< drum storage time constant [s]
  Real ki {0.0}, ti {0.0}, tr {0.0}, tr1 {0.0};
  Real cmax {1.0}, cmin {0.0};
  Real td {0.0}, tf {0.0}, tw {0.0};  ///< fuel delay and lags [s]
  Real tmw {0.0}, kl {0.0}, kmw {1.0};
  Real dpe {0.0};  ///< pressure-error dead band ±ΔPE
};

/// PSS/E STAB1 power system stabiliser (speed input), with the PSS/E
/// CONs: the ratios K/T, T1/T3, T2/T4 and T, T3, T4 [s]:
///   Vs = (K/T)·sT/(1+sT) · (1+sT1)/(1+sT3) · (1+sT2)/(1+sT4) · Δω,
///   clamped to ±HLIM.
struct Stab1
{
  Uid uid {unknown_uid};
  Name name {};
  Uid generator {unknown_uid};
  Real k_t {0.0};  ///< K/T [1/s]
  Real t {1.0};
  Real t1_t3 {1.0};  ///< T1/T3 [-]
  Real t3 {1.0};
  Real t2_t4 {1.0};  ///< T2/T4 [-]
  Real t4 {1.0};
  Real hlim {0.1};
};

/// PSS input signal code (PSS/E ICS): 1 rotor speed deviation [p.u.],
/// 3 electrical power [p.u. machine base], 4 accelerating power
/// (Pm − Pe) [p.u. machine base]; 2 (bus frequency deviation) and
/// 5, 6 (bus voltage, its derivative) are not supported yet.

/// PSS/E IEEEST stabiliser (4th-order filter, two lead-lags, washout).
struct Ieeest
{
  Uid uid {unknown_uid};
  Name name {};
  Uid generator {unknown_uid};
  OptInt ics {};  ///< default 1 (speed)
  OptInt ib {};  ///< remote bus of the input (0 / unset: own bus)
  Real a1 {0.0}, a2 {0.0}, a3 {0.0}, a4 {0.0}, a5 {0.0}, a6 {0.0};
  Real t1 {0.0}, t2 {0.0}, t3 {0.0}, t4 {0.0}, t5 {1.0}, t6 {1.0};
  Real ks {0.0};
  Real lsmax {0.1}, lsmin {-0.1};
  OptReal vcu {}, vcl {};  ///< output cut-off (0 = not used)
};

/// IEEE 421.5 PSS1A (PSS/E PSS1A).
struct Pss1a
{
  Uid uid {unknown_uid};
  Name name {};
  Uid generator {unknown_uid};
  OptInt ics {};  ///< default 1 (speed)
  OptInt ib {};  ///< remote bus of the input (0 / unset: own bus)
  Real a1 {0.0}, a2 {0.0};
  Real t1 {0.0}, t2 {0.0}, t3 {0.0}, t4 {0.0}, t5 {1.0}, t6 {0.0};
  Real ks {0.0};
  Real vstmax {0.1}, vstmin {-0.1};
  OptReal vcu {}, vcl {};
};

/// IEEE 421.5 PSS2A (PSS/E PSS2A), dual input (speed, electrical
/// power): two washouts per input, the ramp-tracking filter
/// ((1 + s·T8) / (1 + s·T9)^M)^N and two lead-lags.  The PSS2B options
/// (PSS/E PSS2B, IEEE 421.5-2005): a third lead-lag T10/T11 and the
/// input limits VSI1MAX/VSI1MIN, VSI2MAX/VSI2MIN; unset, the record is
/// a PSS2A.
struct Pss2a
{
  Uid uid {unknown_uid};
  Name name {};
  Uid generator {unknown_uid};
  OptInt ics1 {}, ib1 {};  ///< input 1: default 1 (speed), own bus
  OptInt ics2 {}, ib2 {};  ///< input 2: default 3 (electrical power)
  OptInt m {}, n {};  ///< ramp-tracking filter orders, default 5, 1
  Real tw1 {0.0}, tw2 {0.0}, t6 {0.0}, tw3 {0.0}, tw4 {0.0}, t7 {0.0};
  Real ks2 {0.0}, ks3 {1.0};
  Real t8 {0.0}, t9 {0.1};
  Real ks1 {0.0};
  Real t1 {0.0}, t2 {0.0}, t3 {0.0}, t4 {0.0};
  Real vstmax {0.1}, vstmin {-0.1};
  OptReal t10 {}, t11 {};  ///< PSS2B third lead-lag, default 0 (none)
  OptReal vsi1max {}, vsi1min {};  ///< PSS2B input 1 limits, default off
  OptReal vsi2max {}, vsi2min {};  ///< PSS2B input 2 limits, default off
};

/// WECC REGC_A renewable generator/converter interface (PSS/E REGCA1):
/// a controlled current source.  Ip / Iq commands (constant at their
/// initial values unless an electrical controller drives them) through
/// lags Tg with rate limits, the low-voltage power logic (LVPL) on the
/// Ip command, the low-voltage active current management (Lvpnt0 /
/// Lvpnt1) and the high-voltage reactive current management (Khv,
/// Volim, Iolim).  WECC REMTF, "WECC Second Generation Wind Turbine
/// Models" (2014) and EPRI 3002006525, "Model User Guide for Generic
/// Renewable Energy System Models" (2015).  Currents in p.u. of
/// `mbase`; iq > 0 injects reactive power (Q = |V|·Iq).
struct Regca
{
  Uid uid {unknown_uid};
  Name name {};
  Uid generator {unknown_uid};
  OptReal mbase {};  ///< [MVA] (default: system base)
  OptInt lvplsw {};  ///< LVPL on (1, default) / off (0)
  Real tg {0.02};  ///< converter current lag [s]
  Real rrpwr {10.0};  ///< Ip recovery rate limit (up) [p.u./s]
  Real brkpt {0.9};  ///< LVPL breakpoint voltage [p.u.]
  Real zerox {0.4};  ///< LVPL zero-crossing voltage [p.u.]
  Real lvpl1 {1.22};  ///< LVPL Ip limit at `brkpt` [p.u.]
  Real volim {1.2};  ///< HV reactive current management voltage [p.u.]
  Real lvpnt1 {0.8};  ///< full active current above it [p.u.]
  Real lvpnt0 {0.4};  ///< no active current below it [p.u.]
  Real iolim {-1.3};  ///< Iq lower limit of the HV management [p.u.]
  Real tfltr {0.02};  ///< LVPL voltage filter [s]
  Real khv {0.7};  ///< HV reactive current gain [p.u.]
  Real iqrmax {99.0};  ///< Iq rate limit up, if Qgen0 > 0 [p.u./s]
  Real iqrmin {-99.0};  ///< Iq rate limit down, if Qgen0 < 0 [p.u./s]
  OptReal accel {};  ///< PSS/E network-solution factor (not used)
  /// What `rrpwr` / `iqrmax` / `iqrmin` limit: "wecc" (default, dI/dt,
  /// the WECC specification) or "andes" (Tg·dI/dt, ANDES REGCA1)
  OptName rate_convention {};
};

/// WECC REGC_B generator/converter (PSS/E REGCBU1, PowerWorld REGC_B):
/// a voltage source E behind re + j·xe (the VSC filter), so the
/// network sees a source impedance instead of a current injection (the
/// numerical weakness of REGC_A at low SCR).  EPRI 3002027129, "Model
/// User Guide for Generic Renewable Energy System Models" (2023), §4.1,
/// Figure 4-2, Table 4-2:
///   Tg X' = min(Ipcmd·D − X, Tg·rrpwr),  Ip = X / D,
///   D = max(Vf, 0.01) (rateflg 1) or 1 (rateflg 0);
///   Tg Iq' = clip(Iqcmd − Iq, Tg·Iqrmin, Tg·Iqrmax), the upper rate
///   when Qgen0 > 0, the lower one when Qgen0 < 0;
///   Tfltr Vf' = |Vt| − Vf;
///   Te Ed' = Vtd + Ip·re + Iq·xe − Ed;  Te Eq' = Vtq − Iq·re + Ip·xe − Eq
/// in the frame of the terminal voltage (or of a PLL, `frame` = "pll",
/// the Dynawo REGCb convention), Ip and Iq inside the converter rating
/// imax with P (dqflag 1) or Q (0) priority.  The REEC_D link
/// `converter.block` (> 0.5) zeroes the current at once (E follows Vt).
/// P.u. of `mbase`.
struct Regcb
{
  Uid uid {unknown_uid};
  Name name {};
  Uid generator {unknown_uid};
  OptReal mbase {};  ///< [MVA] (default: system base)
  Real rrpwr {10.0};  ///< Ip (or P, rateflg 1) recovery rate [p.u./s]
  Real tg {0.02};  ///< converter control lag [s]
  Real tfltr {0.02};  ///< voltage filter [s]
  Real iqrmax {999.0};  ///< Iq rate limits [p.u./s]
  Real iqrmin {-999.0};
  Real xe {0.15};  ///< source reactance [p.u.]
  Real re {0.0};  ///< source resistance [p.u.]
  Real te {0.0083};  ///< firing delay emulation [s]
  OptInt rateflg {};  ///< 1 (default): rrpwr limits P; 0: Ip
  OptInt dqflag {};  ///< 0 (default): Q priority; 1: P priority
  Real imax {1.2};  ///< converter current rating [p.u.]
  /// Reference frame of Ed/Eq: "terminal" (default, the WECC phasor
  /// convention: the terminal voltage angle) | "pll" (a second-order
  /// PLL with the REGC_C fields below, as Dynawo REGCb)
  OptName frame {};
  OptReal kppll {};  ///< PLL proportional gain [rad/s/p.u.] (20)
  OptReal kipll {};  ///< PLL integral gain [rad/s²/p.u.] (200)
  OptReal wmax {};  ///< PLL output limits [rad/s] (±10π)
  OptReal wmin {};
  OptReal vdip {};  ///< PLL frozen while Vf < vdip [p.u.] (0.1)
};

/// WECC REGC_C generator/converter (PSS/E REGCCU1): REGC_B with the
/// inner current loops and the PLL.  EPRI 3002027129 (2023) Figure
/// 4-3: the commands, rate limited (rrpwr, Iqrmax/Iqrmin), drive PIs
/// (kip, kii) on the error to the measured current It in the PLL frame,
/// limited to the rating imax (P / Q priority); the PLL is
/// Vq → PI (kppll, kipll, limits wmax/wmin) → 1/s → angle, frozen while
/// Vf < vdip.  Same source interface as REGC_B.  P.u. of `mbase`.
struct Regcc
{
  Uid uid {unknown_uid};
  Name name {};
  Uid generator {unknown_uid};
  OptReal mbase {};  ///< [MVA] (default: system base)
  Real rrpwr {10.0};  ///< Ip (or P, rateflg 1) recovery rate [p.u./s]
  Real tfltr {0.02};  ///< voltage filter [s]
  Real iqrmax {999.0};  ///< Iq command rate limits [p.u./s]
  Real iqrmin {-999.0};
  Real xe {0.15};  ///< source reactance [p.u.]
  Real re {0.0};  ///< source resistance [p.u.]
  Real te {0.0083};  ///< firing delay emulation [s]
  OptInt rateflg {};  ///< 1 (default): rrpwr limits P; 0: Ip
  OptInt dqflag {};  ///< 0 (default): Q priority; 1: P priority
  Real imax {1.2};  ///< converter current rating [p.u.]
  Real kip {3.0};  ///< inner current loop proportional gain [p.u./p.u.]
  Real kii {20.0};  ///< inner current loop integral gain [1/s]
  Real kppll {20.0};  ///< PLL proportional gain [rad/s/p.u.]
  Real kipll {200.0};  ///< PLL integral gain [rad/s²/p.u.]
  Real wmax {31.4159};  ///< PLL output limits [rad/s]
  Real wmin {-31.4159};
  Real vdip {0.1};  ///< PLL frozen while Vf < vdip [p.u.]
  /// Rate-limiter tracking constant of the commands [s] (the figure's
  /// pure rate limiters s3 / s4 need a state in a DAE; default 1e-3)
  OptReal t_track {};
};

/// WECC REGFM_A1 droop-controlled grid-forming inverter (PSS/E
/// REGFMA1; OpenIPSL `Electrical.GFCs.GFMs.REGFMA1`): a voltage source
/// E∠δ behind re + j·xl driven by a P-f droop (δ' = ω0·(mp·(Pref −
/// Pf) + Plim)) and a Q-V droop (Vcmd = Vref + mq·(Qref − Qf) + Qlim,
/// with a PI on |V| when vflag = 1), the P and Q overload limiters (PIs
/// on Pmax/Pmin, Qmax/Qmin) and a fault current limiter.  W. Du et al.,
/// "Model Specification of Droop-Controlled Grid-Forming Inverters
/// (REGFM_A1)", PNNL, 2021; W. Du et al., IEEE Trans. Power Delivery
/// 39(3), 1736-1748, 2024 (virtual resistor).  P.u. of `mbase`.
struct Regfma1
{
  Uid uid {unknown_uid};
  Name name {};
  Uid generator {unknown_uid};
  OptReal mbase {};  ///< [MVA] (default: system base)
  OptInt qvflag {};  ///< 1 (default): Qref = 0; 0: Qref = Q0
  OptInt vflag {};  ///< 1 (default): PI on |V|; 0: E = Vcmd (limited)
  Real re {0.001};  ///< coupling resistance [p.u.]
  Real xl {0.2};  ///< coupling reactance [p.u.]
  Real mp {0.01};  ///< P-f droop [p.u.]
  Real mq {0.05};  ///< Q-V droop [p.u.]
  Real tpf {0.01};  ///< P filter [s]
  Real tqf {0.01};  ///< Q filter [s]
  Real tvf {0.01};  ///< V filter [s]
  Real emax {1.15}, emin {0.0};  ///< internal voltage limits [p.u.]
  Real kpv {0.0}, kiv {5.86};  ///< voltage PI
  Real pmax {0.9}, pmin {0.0};  ///< P limiter range [p.u.]
  Real kppmax {0.01}, kipmax {0.1};  ///< P limiter PI
  Real qmax {0.44}, qmin {-0.44};  ///< Q limiter range [p.u.]
  Real kpqmax {3.0}, kiqmax {20.0};  ///< Q limiter PI
  Real imax {2.0};  ///< fault current limit [p.u.]
  /// "clamp" (default: PSS/E REGFMA1, |I| = Imax at the angle of the
  /// unlimited current), "virtual_resistor" (Du 2024) or "none"
  OptName current_limiter {};
  /// Settling time constant of the non-windup integrators at a limit
  /// [s] (default 1e-5)
  OptReal t_track {};
};

/// WECC REGFM_B1 virtual synchronous machine grid-forming inverter
/// (W. Du, S. Achilles, D. Ramasubramanian et al., "Virtual Synchronous
/// Machine Grid-Forming Inverter Model Specification (REGFM_B1)",
/// NREL/TP-5D00-90260, UNIFI-2024-6-1, June 2024; approved by WECC
/// 2024-05-23): a voltage source E∠(δIT + δPLL) behind re + j·xl; swing
/// 2H Δωm' = Pref + ΔP(ω) − Pinv − D1·(Δωm − ΔωPLL) − D2·washout, δIT' =
/// ω0·(Δωm − ΔωPLL) inside the active-current-limit angles, a PLL, the
/// Q-V droop with a PI on |V| inside Emin/Emax of the steady-state
/// current limit, and the transient current clamp at ImaxF.  Table 1
/// names, p.u. of `mbase`.
struct Regfmb1
{
  Uid uid {unknown_uid};
  Name name {};
  Uid generator {unknown_uid};
  OptReal mbase {};  ///< [MVA] (default: system base)
  OptInt omegaflag {};  ///< droop input: 0 (default) ωm, 1 ωPLL
  OptInt vdrpflag {};  ///< Q-V droop input: 0 (default) Q, 1 Iq
  OptInt qvflag {};  ///< 1 (default): Qref = 0; 0: Qref = Q0
  OptInt pqflag {};  ///< 1 (default) P priority, 0 Q priority
  OptInt fflag {};  ///< P-f droop on (1, default) / off (0)
  OptInt esflag {};  ///< battery (1, default): may absorb P; 0: not
  Real re {0.0};
  Real xl {0.1};
  Real mq {0.05};
  Real kpv {0.0}, kiv {5.0};
  Real mp {0.02};
  Real dwmax {0.05}, dwmin {-0.05};  ///< Δωm limits [p.u.]
  Real kppll {0.265}, kipll {2.65};
  Real dwpllmax {0.2}, dwpllmin {-0.2};
  Real tp {0.0};  ///< droop input filter [s] (0: none)
  Real h {0.5};  ///< inertia [s]
  Real d1 {0.0};  ///< damping [p.u.]
  Real d2 {100.0};  ///< transient damping [p.u.]
  Real wd {50.0};  ///< washout corner [rad/s]
  Real imaxss {1.0};  ///< steady-state current limit (<= 0: 1/xl)
  Real kf {0.9};  ///< priority factor (0: 1, warning)
  Real ki {2.0};  ///< active current limiting integral gain [1/s]
  Real imaxf {1.5};  ///< transient current limit [p.u.]
  Real tpf {0.02}, tqf {0.02}, tvf {0.02}, tif {0.02};  ///< filters [s]
  Real ke {1.0};  ///< scale of −Idmax (absorption limit)
  Real vpllfrz {0.05};  ///< PLL freeze voltage (<= 0: off) [p.u.]
  OptReal t_track {};  ///< non-windup settling [s] (default 1e-5)
};

/// Dispatchable virtual oscillator control (dVOC), averaged phasor
/// form: M. Colombino, D. Groß, J.-S. Brouillon, F. Dörfler, "Global
/// phase and magnitude synchronization of coupled oscillators with
/// application to the control of grid-forming power inverters", IEEE
/// Trans. Automatic Control 64(11), 2019; M. Lu, S. Dhople, B. Johnson,
/// "Benchmarking nonlinear oscillators for grid-forming inverter
/// control", IEEE Trans. Power Electronics 37(9), 2022; the polar form
/// of Dynawo's `DispatchableVirtualOscillatorControl` (MPL-2.0):
///   E' = η·E·[cos κ·(P*/v*² − P/E²) − sin κ·(Q/E² − Q*/v*²)]
///        + η·α·(1 − E²/v*²)·E
///   ωb·Δω = η·[cos κ·(Q/E² − Q*/v*²) + sin κ·(P*/v*² − P/E²)]
/// with the oscillator voltage E∠θ applied behind re + j·xl.
struct Dvoc
{
  Uid uid {unknown_uid};
  Name name {};
  Uid generator {unknown_uid};
  OptReal mbase {};
  Real re {0.0};
  Real xl {0.15};
  Real eta {10.0};  ///< synchronisation gain [rad/s]
  Real alpha {1.0};  ///< voltage regulation gain [p.u.]
  OptReal kappa {};  ///< network angle [rad] (default π/2, inductive)
  Real imax {1.5};  ///< current limit [p.u.]
  OptName current_limiter {};  ///< clamp (default) | virtual_resistor | none
};

/// WECC REEC_A electrical control of a REGC_A converter (PSS/E REECA1):
/// the reactive path (constant power factor / Q, local V, coordinated
/// V/Q: PFFLAG, VFLAG, QFLAG), the voltage-dip reactive current
/// injection Iqinj = clip(Kqv·db(Vref0 − Vt_filt), Iql1, Iqh1), the active
/// path Pref → rate limit dPmin/dPmax → Pord lag Tpord [Pmin, Pmax] →
/// Ipcmd = Pord / Vt_filt, and the current limit logic (PQFLAG, VDL1,
/// VDL2, Imax).  The PIs and the Tiq / Pord lags hold their states during
/// the dip (Vt < Vdip or Vt > Vup).  PSS/E CON / ICON names, p.u. of the
/// converter's `mbase`; Iq > 0 injects reactive power.  WECC REMTF,
/// "WECC Second Generation Wind Turbine Models" (2014); EPRI 3002006525
/// (2015).  Not modelled: the Thld / Thld2 hold timers (treated as 0,
/// `options.reec_thld`), PFLAG = 1 (the speed of a drive train).
struct Reeca
{
  Uid uid {unknown_uid};
  Name name {};
  Uid generator {unknown_uid};  ///< the REGC_A's generator
  OptInt pfflag {};  ///< 1: constant power factor (default 0: Q)
  OptInt vflag {};  ///< 1: Q control PI (default 0: Vref1 + Q)
  OptInt qflag {};  ///< 1: voltage PI (default 0: constant Q lag Tiq)
  OptInt pflag {};  ///< 1: Pref·speed (unsupported; default 0)
  OptInt pqflag {};  ///< 1: P priority (default 0: Q priority)
  Real vdip {-99.0};  ///< dip below it [p.u.]
  Real vup {99.0};  ///< dip above it [p.u.]
  Real trv {0.02};  ///< voltage filter [s]
  Real dbd1 {0.0}, dbd2 {0.0};  ///< voltage-error dead band [p.u.]
  Real kqv {0.0};  ///< dip reactive current gain [p.u./p.u.]
  Real iqh1 {1.05}, iql1 {-1.05};  ///< Iqinj limits [p.u.]
  Real vref0 {0.0};  ///< Iqinj reference (0: initial Vt_filt) [p.u.]
  OptReal iqfrz {};  ///< Iqinj held after the dip (not modelled)
  OptReal thld {}, thld2 {};  ///< hold timers [s] (not modelled)
  Real tp {0.05};  ///< electrical power filter [s]
  Real qmax {0.4}, qmin {-0.4};  ///< Q reference limits [p.u.]
  Real vmax {1.1}, vmin {0.9};  ///< voltage reference limits [p.u.]
  Real kqp {0.0}, kqi {0.1};  ///< Q PI [p.u./p.u., 1/s]
  Real kvp {0.0}, kvi {120.0};  ///< V PI [p.u./p.u., 1/s]
  Real vref1 {0.0};  ///< voltage reference bias (VFLAG = 0) [p.u.]
  Real tiq {0.02};  ///< constant-Q current lag [s]
  Real dpmax {99.0}, dpmin {-99.0};  ///< Pref rate limits [p.u./s]
  Real pmax {1.0}, pmin {0.0};  ///< Pord limits [p.u.]
  Real imax {1.7};  ///< converter current limit [p.u.]
  Real tpord {0.04};  ///< Pord lag [s]
  Real vq1 {0.0}, iq1 {99.0}, vq2 {0.0}, iq2 {99.0}, vq3 {0.0}, iq3 {99.0},
      vq4 {99.0}, iq4 {99.0};  ///< VDL1 (Vt_filt, Iq limit)
  Real vp1 {0.0}, ip1 {99.0}, vp2 {0.0}, ip2 {99.0}, vp3 {0.0}, ip3 {99.0},
      vp4 {99.0}, ip4 {99.0};  ///< VDL2 (Vt_filt, Ip limit)
  /// time constant of the Pref rate limiter [s] (default 0.02, as
  /// ANDES' tpfilt): dPord_in/dt = clip((Pref − x)/tpfilt, dPmin, dPmax),
  /// the PSS/E ideal rate limiter as tpfilt → 0 (docs/model-blocks.md)
  OptReal tpfilt {};
  /// limit tracking of the PQ / PV PIs [s] (pi_vl t_track, default 3e-5;
  /// 0: event-only hold)
  OptReal t_track {};
  /// exit hysteresis of the PI limit tracking (pi_vl exit_hyst, default
  /// 0): the hold ends (1 + h)·ki·|in|·t_track inside the limit
  OptReal exit_hyst {};
  /// What dPmax / dPmin limit: "wecc" (default, dPref/dt [p.u./s], the
  /// WECC specification and PSS/E) or "andes" (tpfilt·dPref/dt, ANDES
  /// REECA1's LagRate: dPref/dt up to dPmax/tpfilt)
  OptName rate_convention {};
};

/// WECC REEC_C electrical control of a battery (PSS/E REECCU1): the
/// REEC_A graph without PFLAG and the hold timers, Ipmin = −Ipmax
/// (charging), and the state of charge SOC = SOCini − ∫Pe dt / T: at
/// SOC >= SOCmax the charging current limit Ipmin is 0, at SOC <= SOCmin
/// the discharging limit Ipmax is 0.  EPRI 3002027129 (2023) §4.2,
/// Figure 4-7; models/controller_graphs.cpp, "REEC_C".  The fast
/// frequency response of a BESS is the plant controller's frequency
/// droop (REPC_A frqflag = 1, ddn / dup) acting on Pref.  CON names of
/// PSS/E.
struct Reecc
{
  Uid uid {unknown_uid};
  Name name {};
  Uid generator {unknown_uid};  ///< the converter's generator
  OptInt pfflag {};  ///< 1: constant power factor (default 0: Q)
  OptInt vflag {};  ///< 1: Q control PI (default 0: Vref1 + Q)
  OptInt qflag {};  ///< 1: voltage PI (default 0: constant Q lag Tiq)
  OptInt pqflag {};  ///< 1: P priority (default 0: Q priority)
  Real vdip {-99.0};  ///< dip below it [p.u.]
  Real vup {99.0};  ///< dip above it [p.u.]
  Real trv {0.02};  ///< voltage filter [s]
  Real dbd1 {0.0}, dbd2 {0.0};  ///< voltage-error dead band [p.u.]
  Real kqv {0.0};  ///< dip reactive current gain [p.u./p.u.]
  Real iqh1 {1.05}, iql1 {-1.05};  ///< Iqinj limits [p.u.]
  Real vref0 {0.0};  ///< Iqinj reference (0: initial Vt_filt) [p.u.]
  Real tp {0.05};  ///< electrical power filter [s]
  Real qmax {0.4}, qmin {-0.4};  ///< Q reference limits [p.u.]
  Real vmax {1.1}, vmin {0.9};  ///< voltage reference limits [p.u.]
  Real kqp {0.0}, kqi {0.1};  ///< Q PI [p.u./p.u., 1/s]
  Real kvp {0.0}, kvi {40.0};  ///< V PI [p.u./p.u., 1/s]
  Real vref1 {0.0};  ///< voltage reference bias (VFLAG = 0) [p.u.]
  Real tiq {0.02};  ///< constant-Q current lag [s]
  Real dpmax {99.0}, dpmin {-99.0};  ///< Pref rate limits [p.u./s]
  Real pmax {1.0}, pmin {-1.0};  ///< Pord limits [p.u.] (charging < 0)
  Real imax {1.1};  ///< converter current limit [p.u.]
  Real tpord {0.02};  ///< Pord lag [s]
  Real vq1 {0.0}, iq1 {99.0}, vq2 {0.0}, iq2 {99.0}, vq3 {0.0}, iq3 {99.0},
      vq4 {99.0}, iq4 {99.0};  ///< VDL1 (Vt_filt, Iq limit)
  Real vp1 {0.0}, ip1 {99.0}, vp2 {0.0}, ip2 {99.0}, vp3 {0.0}, ip3 {99.0},
      vp4 {99.0}, ip4 {99.0};  ///< VDL2 (Vt_filt, Ip limit)
  Real t {999.0};  ///< discharge time at 1 p.u. power [s]
  Real socini {0.5};  ///< initial state of charge [p.u. of capacity]
  Real socmax {0.8};  ///< no charging at or above it [p.u.]
  Real socmin {0.2};  ///< no discharging at or below it [p.u.]
  OptReal tpfilt {};  ///< Pref rate limiter time constant [s] (0.02)
  OptReal t_track {};  ///< limit tracking of the PIs [s] (3e-5)
  OptReal exit_hyst {};  ///< PI tracking exit hysteresis (0), as Reeca
  OptName rate_convention {};  ///< "wecc" (default) or "andes", as Reeca
};

/// WECC REEC_D electrical control (PSS/E REECDU1), EPRI 3002027129
/// (2023) §4.2, Figure 4-8 and Appendix B: REEC_A with
///  - the voltage used by the voltage PI compensated, |Vt − (rc +
///    j·xc)·It| (vcmpflag 1) or Vt + kc·Qgen (0), lagged by Tr1;
///  - Iqinj always added (no dip switch), the dip from Vt_filt;
///  - VDLq / VDLp tables of up to ten points (`vq`, `iq`, `vp`, `ip`);
///  - Ipmin = −ke·Ipmax (ke = 0: no charging; 1: a BESS);
///  - current blocking (momentary cessation): Vt_filt <= vblkl or >=
///    vblkh forces Iqmax = Ipmax = Iqmin = Ipmin = 0 until tblkdelay s
///    after the voltage is back, and tells the REGC_B / REGC_C to
///    zero its current at once (`converter.block`).
/// Thld / Thld2 (holds after the dip), Paux and the baseload flag are
/// not modelled (models/controller_graphs.cpp, "REEC_D").  Needs a
/// REGC_B / REGC_C (the terminal current It).  CON names of PSS/E.
struct Reecd
{
  Uid uid {unknown_uid};
  Name name {};
  Uid generator {unknown_uid};  ///< the converter's generator
  OptInt pfflag {};  ///< 1: constant power factor (default 0: Q)
  OptInt vflag {};  ///< 1: Q control PI (default 0: Vref1 + Q)
  OptInt qflag {};  ///< 1: voltage PI (default 0: constant Q lag Tiq)
  OptInt pflag {};  ///< 1: Pref·speed (unsupported; default 0)
  OptInt pqflag {};  ///< 1: P priority (default 0: Q priority)
  OptInt vcmpflag {};  ///< 1 (default): current compensation; 0: droop
  Real rc {0.0}, xc {0.0};  ///< current compensation [p.u.]
  Real kc {0.0};  ///< reactive droop compensation [p.u./p.u.]
  Real tr1 {0.02};  ///< compensated voltage lag [s]
  Real vdip {-99.0};  ///< dip below it (Vt_filt) [p.u.]
  Real vup {99.0};  ///< dip above it (Vt_filt) [p.u.]
  Real trv {0.02};  ///< voltage filter [s]
  Real dbd1 {0.0}, dbd2 {0.0};  ///< voltage-error dead band [p.u.]
  Real kqv {0.0};  ///< reactive current injection gain [p.u./p.u.]
  Real iqh1 {1.05}, iql1 {-1.05};  ///< Iqinj limits [p.u.]
  Real vref0 {0.0};  ///< Iqinj reference (0: initial Vt_filt) [p.u.]
  OptReal iqfrz {};  ///< Iqcmd held after the dip (not modelled)
  OptReal thld {}, thld2 {};  ///< hold timers [s] (not modelled)
  Real tp {0.05};  ///< electrical power filter [s]
  Real qmax {0.4}, qmin {-0.4};  ///< Q reference limits [p.u.]
  Real vmax {1.1}, vmin {0.9};  ///< voltage reference limits [p.u.]
  Real kqp {0.0}, kqi {0.1};  ///< Q PI [p.u./p.u., 1/s]
  Real kvp {0.0}, kvi {120.0};  ///< V PI [p.u./p.u., 1/s]
  Real vref1 {0.0};  ///< voltage reference bias (VFLAG = 0) [p.u.]
  Real tiq {0.02};  ///< constant-Q current lag [s]
  Real dpmax {99.0}, dpmin {-99.0};  ///< Pref rate limits [p.u./s]
  Real pmax {1.0}, pmin {0.0};  ///< Pord limits [p.u.]
  Real imax {1.2};  ///< converter current limit [p.u.]
  Real tpord {0.04};  ///< Pord lag [s]
  Real ke {0.0};  ///< Ipmin = −ke·Ipmax
  /// VDLq: Iq limit vs Vt_filt, up to 10 points (vq ascending; empty: no
  /// limit) [p.u.]
  Array<Real> vq {};
  Array<Real> iq {};
  Array<Real> vp {};  ///< VDLp: Ip limit vs Vt_filt, as VDLq [p.u.]
  Array<Real> ip {};
  Real vblkl {-1.0};  ///< blocking at Vt_filt <= vblkl [p.u.] (off)
  Real vblkh {99.0};  ///< blocking at Vt_filt >= vblkh [p.u.] (off)
  Real tblkdelay {0.0};  ///< release delay after the voltage is back [s]
  OptInt baseload {};  ///< 0 (default); 1 / 2 not modelled
  OptReal tpfilt {};  ///< Pref rate limiter time constant [s] (0.02)
  OptReal t_track {};  ///< limit tracking of the PIs [s] (3e-5)
  OptReal exit_hyst {};  ///< PI tracking exit hysteresis (0), as Reeca
  OptName rate_convention {};  ///< "wecc" (default) or "andes", as Reeca
};

/// WECC REEC_B electrical control of a REGC_A converter (PSS/E REECB1):
/// REEC_A without the VDL1/VDL2 tables, Vref1, the hold timers and PFLAG,
/// with Iqinj always added (models/controller_graphs.cpp, "REEC_B";
/// docs/model-blocks.md).  CON names of PSS/E.
struct Reecb
{
  Uid uid {unknown_uid};
  Name name {};
  Uid generator {unknown_uid};  ///< the REGC_A's generator
  OptInt pfflag {};  ///< 1: constant power factor (default 0: Q)
  OptInt vflag {};  ///< 1: Q control PI (default 0: Q is the V reference)
  OptInt qflag {};  ///< 1: voltage PI (default 0: constant Q lag Tiq)
  OptInt pqflag {};  ///< 1: P priority (default 0: Q priority)
  Real vdip {-99.0};  ///< dip below it [p.u.]
  Real vup {99.0};  ///< dip above it [p.u.]
  Real trv {0.02};  ///< voltage filter [s]
  Real dbd1 {0.0}, dbd2 {0.0};  ///< voltage-error dead band [p.u.]
  Real kqv {0.0};  ///< reactive current injection gain [p.u./p.u.]
  Real iqh1 {1.05}, iql1 {-1.05};  ///< Iqinj limits [p.u.]
  Real vref0 {0.0};  ///< Iqinj reference (0: initial Vt_filt) [p.u.]
  Real tp {0.05};  ///< electrical power filter [s]
  Real qmax {0.4}, qmin {-0.4};  ///< Q reference limits [p.u.]
  Real vmax {1.1}, vmin {0.9};  ///< voltage reference limits [p.u.]
  Real kqp {0.0}, kqi {0.1};  ///< Q PI [p.u./p.u., 1/s]
  Real kvp {0.0}, kvi {120.0};  ///< V PI [p.u./p.u., 1/s]
  Real tiq {0.02};  ///< constant-Q current lag [s]
  Real dpmax {99.0}, dpmin {-99.0};  ///< Pref rate limits [p.u./s]
  Real pmax {1.0}, pmin {0.0};  ///< Pord limits [p.u.]
  Real imax {1.7};  ///< converter current limit [p.u.]
  Real tpord {0.04};  ///< Pord lag [s]
  OptReal tpfilt {};  ///< Pref rate limiter time constant [s] (0.02)
  OptReal t_track {};  ///< limit tracking of the PIs [s] (3e-5)
  OptReal exit_hyst {};  ///< PI tracking exit hysteresis (0), as Reeca
  OptName rate_convention {};  ///< "wecc" (default) or "andes", as Reeca
};

/// WECC REPC_A plant controller (PSS/E REPCA1): plant-level V / Q
/// control (line drop or droop compensation) to the Qext, and P / f
/// control to the Pref of the REEC_A / REEC_B it names (`reec`; empty:
/// the REEC of its own generator), from the voltage of the regulated bus
/// `busr` and the P / Q / current of the line `line` at its end
/// `line_end` (models/controller_graphs.cpp, "REPC_A";
/// docs/model-blocks.md).  Outputs on the machine base of `generator`'s
/// converter.  CON names of PSS/E; defaults of OpenIPSL's REPCA1.
struct Repca
{
  Uid uid {unknown_uid};
  Name name {};
  Uid generator {unknown_uid};  ///< the unit whose MBASE the outputs use
  Array<Uid> reec {};  ///< REEC_A / REEC_B record uids it drives
  OptName share {};  ///< "equal" (default) or "init" (by initial value)
  OptUid busr {};  ///< regulated bus (unset or 0: the unit's bus)
  Uid line {unknown_uid};  ///< measured line
  OptUid line_end {};  ///< bus of the measured end (unset or 0: bus_a)
  OptInt vcflag {};  ///< 1 (default): line drop compensation, 0: droop
  OptInt refflag {};  ///< 1 (default): plant V control, 0: plant Q
  OptInt fflag {};  ///< 1 (default): P / f control, 0: Pref constant
  Real tfltr {0.02};  ///< V / Q measurement filter [s]
  Real kp {18.0}, ki {5.0};  ///< V / Q PI [p.u./p.u., 1/s]
  Real tft {0.0};  ///< lead [s]
  Real tfv {0.075};  ///< lag [s]
  Real vfrz {0.0};  ///< the V / Q PI is frozen below it [p.u.]
  Real rc {0.0025}, xc {0.0025};  ///< line drop compensation [p.u.]
  Real kc {0.02};  ///< reactive droop [p.u./p.u.]
  Real emax {0.1}, emin {-0.1};  ///< V / Q error limits [p.u.]
  Real dbd1 {0.0}, dbd2 {0.0};  ///< V / Q error deadband [p.u.]
  Real qmax {0.436}, qmin {-0.436};  ///< Qext limits [p.u.]
  Real kpg {0.1}, kig {0.05};  ///< P PI [p.u./p.u., 1/s]
  Real tp {0.25};  ///< P measurement filter [s]
  Real fdbd1 {0.0}, fdbd2 {0.0};  ///< frequency deadband [p.u.]
  Real femax {999.0}, femin {-999.0};  ///< P error limits [p.u.]
  Real pmax {999.0}, pmin {-999.0};  ///< Pref limits [p.u.]
  Real tg {0.1};  ///< Pref lag [s]
  Real ddn {20.0}, dup {0.0};  ///< droop gains, over / under frequency
  /// V setpoint [p.u.] (0: solved at initialisation, PSS/E); nonzero
  /// must lie within the deadband of the solved one
  Real vref {0.0};
  OptReal tf_meter {};  ///< bus frequency meter washout [s] (0.02)
  OptReal t_track {};  ///< limit tracking of the PIs [s] (3e-5)
  OptReal exit_hyst {};  ///< PI tracking exit hysteresis (0), as Reeca
};

/// PSS/E CSVGN1 static var compensator on a load-flow generator (P = 0)
/// that holds the bus voltage: a capacitor bank `cbase` [Mvar] and a
/// thyristor-controlled reactor of `mbase` [Mvar] (default: system base);
/// regulator K (1 + sT1)(1 + sT2)/((1 + sT3)(1 + sT4)) clamped to [vmin,
/// vmax], thyristor lag 1/(1 + sT5) limited to [rmin/mbase, 1]
/// (models/svc_dae.hpp).  CON names and order of PSS/E.
struct Csvgn1
{
  Uid uid {unknown_uid};
  Name name {};
  Uid generator {unknown_uid};
  Real k {1.0};  ///< regulator gain [p.u. reactor / p.u. V]
  Real t1 {0.0}, t2 {0.0};  ///< lead [s]
  Real t3 {0.0}, t4 {0.0};  ///< lag [s]
  Real t5 {0.01};  ///< thyristor delay [s]
  Real rmin {0.0};  ///< minimum reactor [Mvar]
  Real vmax {1.0}, vmin {0.0};  ///< regulator output limits [p.u.]
  Real cbase {0.0};  ///< capacitor bank [Mvar]
  OptReal mbase {};  ///< reactor rating [Mvar] (default: system base)
};

/// Two-terminal VSC-HVDC link, RMS averaged model (models/hvdc_dae.hpp,
/// docs/hvdc.md): two controlled current sources on the load-flow
/// generators `generator_a` / `generator_b` (their scheduled P and Q are
/// the link's set points), a DC circuit (capacitor at each end, series
/// R-L line) and the converter controls.  One end controls the active
/// power (`p_end`), the other the DC voltage; each end controls its AC
/// voltage or its reactive power (`mode_a`, `mode_b`).  Every quantity is
/// per unit on the converter rating `sbase` and on the nominal DC
/// voltage; times in seconds.  The structure follows the RTE generic VSC
/// model (Dynawo `HvdcVsc`, validated against Eurostag) and CIGRE TB 604.
struct VscHvdc
{
  Uid uid {unknown_uid};
  Name name {};
  Uid generator_a {unknown_uid};  ///< load-flow generator of end a
  Uid generator_b {unknown_uid};  ///< load-flow generator of end b
  OptName p_end {};  ///< end controlling P: "a" (default) | "b"
  OptReal sbase {};  ///< converter rating [MVA] (default: system base)
  // ---- DC circuit -------------------------------------------------------
  OptReal r_dc {};  ///< total series resistance [p.u.] (unset: load flow)
  OptReal l_dc {};  ///< total series inductance L/Z_base [s] (default 0)
  Real c_dc_a {0.0};  ///< capacitance at end a, C·Z_base [s]
  Real c_dc_b {0.0};  ///< capacitance at end b, C·Z_base [s]
  OptReal dc_imbalance_max {};  ///< limit of the capacitor currents [p.u.]
  OptReal vdc_ref {};  ///< DC voltage reference [p.u.] (default 1)
  // ---- converter currents -----------------------------------------------
  Real in {1.0};  ///< current rating [p.u.]
  OptReal ipmax {};  ///< P-end active-current limit [p.u.] (default in)
  /// current limit priority: "d" (default) | "q" | "rte"
  OptName priority {};
  OptReal t_id {};  ///< inner active-current loop [s] (default 0)
  OptReal t_iq {};  ///< inner reactive-current loop [s] (default 0)
  OptReal kp_pll {};  ///< PLL proportional gain (0: ideal alignment)
  OptReal ki_pll {};  ///< PLL integral gain [1/s]
  // ---- active power (P end) ---------------------------------------------
  Real kp_p {0.0};  ///< P controller [p.u. current / p.u. power]
  Real ki_p {0.0};  ///< P controller integral gain [1/s]
  OptReal t_mp {};  ///< P measurement lag [s] (default 0)
  OptReal dpref_max {};  ///< P reference rate limit [p.u./s] (unset: none)
  OptReal t_slew {};  ///< time constant of the rate limiters [s] (1e-3)
  OptReal pmax {};  ///< P order upper limit [p.u.] (default in)
  OptReal pmin {};  ///< P order lower limit [p.u.] (default −in)
  // ---- DC voltage (the other end) ---------------------------------------
  Real kp_dc {0.0};  ///< DC voltage controller [p.u. current / p.u. V]
  Real ki_dc {0.0};  ///< DC voltage controller integral gain [1/s]
  OptReal r_comp {};  ///< DC line-drop compensation resistance [p.u.]
  OptReal comp_max {};  ///< |compensation| limit [p.u.] (default 0.15)
  OptReal vdcref_max {};  ///< DC voltage reference upper limit [p.u.]
  OptReal vdcref_min {};  ///< DC voltage reference lower limit [p.u.]
  // ---- DC voltage band limiter at the P end (DeltaP) ---------------------
  OptReal kp_dp {};  ///< [p.u. current / p.u. V] (default 0: off)
  OptReal ki_dp {};  ///< [1/s] (default 0)
  OptReal udc_max {};  ///< band upper edge [p.u.] (default 1.05)
  OptReal udc_min {};  ///< band lower edge [p.u.] (default 0.95)
  OptReal ip_deadband {};  ///< "rte": activation margin [p.u.] (0.01)
  // ---- AC voltage / reactive power (each end) ---------------------------
  OptName mode_a {};  ///< "q" (default) | "v"
  OptName mode_b {};  ///< "q" (default) | "v"
  Real kp_ac {0.0};  ///< AC voltage controller [p.u. Q / p.u. V]
  Real ki_ac {0.0};  ///< AC voltage controller integral gain [1/s]
  OptReal lambda {};  ///< voltage droop on Q [p.u. V / p.u. Q] (0)
  OptReal t_mu {};  ///< AC voltage measurement lag [s] (0)
  OptReal t_mq {};  ///< Q measurement lag [s] (0)
  OptReal t_q {};  ///< Q order to reactive current lag [s] (0)
  OptReal duref_max {};  ///< AC voltage reference rate limit [p.u./s]
  OptReal dqref_max {};  ///< Q reference rate limit [p.u./s]
  OptReal qmax {};  ///< Q order upper limit [p.u.] (default in)
  OptReal qmin {};  ///< Q order lower limit [p.u.] (default −in)
  OptReal u_qmax {};  ///< above it (plus `du_q`) the Q order is <= 0
  OptReal u_qmin {};  ///< below it the Q order is >= 0
  OptReal du_q {};  ///< width of those ramps [p.u.] (default 1e-3)
  OptReal k_iqmod {};  ///< fault reactive current [p.u. / p.u. V] (0)
  OptReal u_iqmod_low {};  ///< below it the extra current is > 0 (0.8)
  OptReal u_iqmod_high {};  ///< above it it is < 0 (1.2)
  // ---- frequency support and oscillation damping (P end) ----------------
  OptReal k_f {};  ///< P droop on the P-end frequency [p.u./p.u.] (0)
  OptReal f_db {};  ///< its deadband [p.u.] (0)
  OptReal tf_meter {};  ///< bus frequency meter washout [s] (0.02)
  OptReal k_pod {};  ///< POD gain on f_a − f_b [p.u. P / p.u. f] (0)
  OptReal tw_pod {};  ///< POD washout [s] (default 5)
  OptReal t1_pod {};  ///< POD lead [s] (0)
  OptReal t2_pod {};  ///< POD lag [s] (0)
  OptReal pod_max {};  ///< POD output limit [p.u.] (default 0.1)
};

/// Playback ("play-in") boundary source on a load-flow generator: its bus
/// becomes an ideal voltage source driven by a recorded voltage
/// magnitude and angle (or frequency) time series, the PSS/E PLAYINGEN /
/// PowerFactory measurement-file approach to plant model validation
/// against PMU or disturbance-recorder data (docs/validacion-eventos.md,
/// playback.hpp).  The plant behind the bus is simulated; its P, Q and
/// current are the derived output signals `<name>.p`, `<name>.q`,
/// `<name>.i` (the source's injection, generator convention, system
/// p.u.).
///
/// The series is inline (`time` plus `vm` and `va` and/or `f`) or a
/// CSV / Parquet `file` (Arrow, path relative to the side-car) read at
/// load time into the inline arrays.  The angle is `va` when given, else
/// the integral of `f`, else constant.  `magnitude` "relative" (default)
/// scales the load-flow voltage by vm(t)/vm(t0); "offset" adds the
/// deviation vm(t) − vm(t0) [p.u. after `v_base`] to it.  Angles always move
/// relative to the load-flow angle: θ(t) = θ_lf + va(t) − va(t0).  t0 =
/// `t_offset`, the recording time at simulation time 0; before the first and
/// after the last sample the end values hold.
struct Playback
{
  Uid uid {unknown_uid};
  Name name {};
  Uid generator {unknown_uid};
  OptName file {};  ///< CSV / Parquet series (relative to the side-car)
  OptName time_column {};  ///< default "t"
  OptName vm_column {};  ///< default "vm"
  OptName va_column {};  ///< default "va"
  OptName f_column {};  ///< default "f"
  Array<Real> time {};  ///< recording time [s], strictly increasing
  Array<Real> vm {};  ///< voltage magnitude [p.u. after v_base]
  Array<Real> va {};  ///< voltage angle [angle_unit]
  Array<Real> f {};  ///< frequency [Hz] (when no va)
  OptName angle_unit {};  ///< "deg" (default) | "rad"
  OptReal v_base {};  ///< vm is divided by it (kV -> p.u.), default 1
  OptReal f_nominal {};  ///< [Hz] of `f` (default: the system's)
  OptName magnitude {};  ///< "relative" (default) | "offset"
  OptReal t_offset {};  ///< recording time at simulation t = 0 [s]
  /// Largest integrator step [s] while playing (unset / 0: none); the
  /// recording's sample period keeps the kinks of the linear
  /// interpolation on step boundaries.
  OptReal max_step {};
};

/// ZIP load: shares of constant impedance / current / power of the
/// demand's load-flow P and Q (each triple sums to 1; default all Z).
/// Two-terminal LCC-HVDC link (models/lcc_hvdc_dae.hpp, docs/hvdc.md):
/// quasi-steady-state converters, RL DC line, rectifier current control,
/// inverter extinction-angle control with current margin, VDCOL and a
/// simplified commutation failure (PSS/E CDC4T / CDC6T structure).
struct LccHvdc
{
  Uid uid {unknown_uid};
  Name name {};
  Uid generator_r {
      unknown_uid};  ///< load-flow generator of the rectifier (P < 0)
  Uid generator_i {
      unknown_uid};  ///< load-flow generator of the inverter (P > 0)
  OptReal
      sbase {};  ///< DC power base, the link rating (default: system base) [MW]
  OptReal r_dc {};  ///< DC loop resistance (unset: from the load-flow losses)
                    ///< [p.u.]
  Real l_dc {
      0.0};  ///< DC loop inductance L/Z_base incl. smoothing reactors (> 0) [s]
  OptReal vd0_r {};  ///< rectifier no-load DC voltage at 1 p.u. AC, operating
                     ///< tap (1.35) [p.u.]
  OptReal vd0_i {};  ///< inverter no-load DC voltage at 1 p.u. AC, operating
                     ///< tap (1.35) [p.u.]
  OptReal dx_r {};  ///< rectifier commutation drop (3/pi) Xc (0.1) [p.u.]
  OptReal dx_i {};  ///< inverter commutation drop (3/pi) Xc (0.1) [p.u.]
  OptReal alpha_min {};  ///< minimum firing angle (5) [deg]
  OptReal alpha_max {};  ///< maximum firing angle (150) [deg]
  OptReal gamma_min {};  ///< inverter extinction angle in normal operation (17)
                         ///< [deg]
  OptReal gamma_max {};  ///< largest extinction angle of inverter current
                         ///< control (80) [deg]
  Real kp_r {
      0.0};  ///< rectifier current controller gain on cos(alpha) [1/p.u.]
  Real ki_r {0.0};  ///< rectifier current controller integral gain [1/(p.u. s)]
  Real kp_i {0.0};  ///< inverter current controller gain on cos(gamma) [1/p.u.]
  Real ki_i {0.0};  ///< inverter current controller integral gain [1/(p.u. s)]
  OptReal margin {};  ///< inverter current margin below the order (0.1) [p.u.]
  OptReal t_idm {};  ///< DC current measurement lag (0) [s]
  OptReal
      t_vdm {};  ///< DC voltage measurement lag (power order and VDCOL) (0) [s]
  OptName
      mode {};  ///< rectifier order: "power" (default, I = P/Vd) | "current"
  OptReal
      vdcol_v_low {};  ///< VDCOL: DC voltage of the lowest current (0.4) [p.u.]
  OptReal
      vdcol_v_high {};  ///< VDCOL: DC voltage of the full current (0.9) [p.u.]
  OptReal vdcol_i_low {};  ///< VDCOL: lowest current order (0.3) [p.u.]
  OptReal i_max {};  ///< current order limit (1.1) [p.u.]
  OptReal u_cf {};  ///< inverter AC voltage that starts a commutation failure
                    ///< (0: off) [p.u.]
  OptReal t_cf {};  ///< minimum duration of a commutation failure (0.1) [s]
  OptReal b_filter_r {};  ///< rectifier filter bank at 1 p.u. AC (unset: from
                          ///< the load-flow Q) [p.u.]
  OptReal b_filter_i {};  ///< inverter filter bank at 1 p.u. AC (unset: from
                          ///< the load-flow Q) [p.u.]
};

struct ZipLoad
{
  Uid uid {unknown_uid};
  Name name {};
  Uid demand {unknown_uid};
  OptReal pz {}, pi {}, pp {};
  OptReal qz {}, qi {}, qp {};
  /// The constant-power shares below vlow = 0.7 p.u. (PSS/E PQBRAK):
  /// "hard" (default): constant impedance at once (I(V) has a kink at
  /// vlow); "smooth": the C¹ curve P = P0·k(V/vlow), k(x) = 1 − 2(x − 1)²
  /// on [0.5, 1), 2x² below (OpenIPSL PSSE.Load, characteristic 1).
  OptName pq_break {};
};

/// Exponential, frequency-dependent load on one demand (IEEE Task Force
/// 1995; PowerFactory general load; PSAT / ANDES FLoad):
///   P = P0 (V/V0)^np F(kpf, Δf),  Q = Q0 (V/V0)^nq F(kqf, Δf),
///   F = 1 + k·Δf ("linear", default) or (1 + Δf)^k ("power", ANDES).
/// Δf: bus frequency deviation [p.u.] (angle washout, `tf`); constant
/// impedance below `vlow` and, when set, above `vhigh` (PowerFactory's
/// udmin / udmax band), each at its value at the threshold (hard
/// switch, a root, so P and Q are continuous there).
struct ExpLoad
{
  Uid uid {unknown_uid};
  Name name {};
  Uid demand {unknown_uid};
  Real np {0.0};  ///< P voltage exponent (0 P, 1 I, 2 Z)
  Real nq {0.0};  ///< Q voltage exponent
  OptReal kpf {};  ///< P frequency sensitivity (default 0)
  OptReal kqf {};  ///< Q frequency sensitivity (default 0)
  OptName frequency_form {};  ///< "linear" (default) | "power"
  OptReal tf {};  ///< frequency washout [s] (default 0.02)
  OptReal vlow {};  ///< constant impedance below it [p.u.] (0.7)
  OptReal vhigh {};  ///< constant impedance above it [p.u.] (unset: never)
};

/// Exponential-recovery (restorative) load on one demand (Karlsson & Hill
/// 1994; PSAT / OpenIPSL `ExponentialRecovery`):
///   xp' = −xp/Tp + Ps(V) − Pt(V),  P = xp/Tp + Pt(V),
///   Ps = P0 (V/V0)^alpha_s,  Pt = P0 (V/V0)^alpha_t   (Q alike, beta),
/// so the load answers a voltage step with its transient exponent and
/// recovers to its steady-state one in Tp.  Constant impedance below
/// `vlow` (its value there), as the exponential load.
struct ExpRecoveryLoad
{
  Uid uid {unknown_uid};
  Name name {};
  Uid demand {unknown_uid};
  Real tp {1.0};  ///< active power recovery time constant [s]
  Real tq {1.0};  ///< reactive power recovery time constant [s]
  Real alpha_s {0.0};  ///< steady-state P voltage exponent
  Real alpha_t {2.0};  ///< transient P voltage exponent
  Real beta_s {0.0};  ///< steady-state Q voltage exponent
  Real beta_t {2.0};  ///< transient Q voltage exponent
  OptReal vlow {};  ///< constant impedance below it [p.u.] (0.7)
};

/// On-load tap changer (LTC / OLTC) of a branch of the network case: a
/// discrete device of the RMS simulation that moves the branch's tap
/// ratio (gtopt's `tap`, at `bus_a`; the planning data stay fixed) in
/// steps of `tap_step` within [`tap_min`, `tap_max`] to keep |V| of the
/// controlled bus in [v_set − deadband, v_set + deadband].  When |V|
/// leaves the band at t0 the first step comes at t0 + `delay_first`,
/// the next ones every `delay_next` while |V| stays out (timer "reset",
/// IEEE PES TR-19 Nordic V6 / RAMSES LTC2: re-entering or jumping across
/// the band restarts the first delay); timer "integrate" accumulates the
/// time spent outside the band and holds it inside (OpenIPSL
/// `Branches.Generic.ULTC`, Hiskens).  models/discrete_control_dae.hpp.
struct Ltc
{
  Uid uid {unknown_uid};
  Name name {};
  Uid line {unknown_uid};  ///< branch (line_array uid) whose tap it moves
  OptUid bus {};  ///< controlled bus (default: the line's bus_b)
  Real v_set {1.0};  ///< voltage setpoint [p.u.]
  Real deadband {0.01};  ///< half width of the band [p.u.]
  Real tap_min {0.9};  ///< lowest tap ratio [p.u.]
  Real tap_max {1.1};  ///< highest tap ratio [p.u.]
  Real tap_step {0.01};  ///< ratio change per step [p.u.]
  Real delay_first {30.0};  ///< delay of the first step [s]
  OptReal delay_next {};  ///< delay between steps [s] (delay_first)
  /// +1: a higher tap raises the controlled voltage, −1: lowers it
  /// (default: −1 when the controlled bus is bus_b, +1 when bus_a; a
  /// bus at neither end needs it)
  OptInt direction {};
  OptName timer {};  ///< "reset" (default) | "integrate"
  OptReal v_block {};  ///< no step while |V| < v_block [p.u.] (0)
};

/// Mechanically switched capacitor (MSC, `b_step` > 0) or reactor (MSR,
/// `b_step` < 0) bank of `steps` equal steps at a bus, switched one step
/// at a time to keep |V| of the controlled bus in [v_low, v_high]:
/// below v_low one more capacitor step in (reactor step out), above
/// v_high one out (reactor in), with the delays and timers of the LTC.
/// The steps in service at the load flow (`steps_on`) are part of the
/// bus's b_shunt in the network case; the device adds or removes steps
/// from there.  models/discrete_control_dae.hpp.
struct SwitchedShunt
{
  Uid uid {unknown_uid};
  Name name {};
  Uid bus {unknown_uid};  ///< bus it is connected to
  OptUid controlled_bus {};  ///< bus whose |V| it controls (default: bus)
  Real b_step {0.0};  ///< reactive power per step at 1 p.u. [MVAr]
  Int steps {1};  ///< steps of the bank
  OptInt steps_on {};  ///< steps in service at the load flow (0)
  Real v_low {0.95};  ///< switch in (capacitor) below it [p.u.]
  Real v_high {1.05};  ///< switch out (capacitor) above it [p.u.]
  Real delay_first {10.0};  ///< delay of the first step [s]
  OptReal delay_next {};  ///< delay between steps [s] (delay_first)
  OptName timer {};  ///< "reset" (default) | "integrate"
};

/// Induction motor taking a demand's active power (PSS/E CIM5, CON
/// names; PSAT / ANDES Motor5 / Motor3).  Double cage unless `r2` is
/// absent or 0.  The Q difference to the load flow is a constant shunt.
/// Load torque Tm = T0 ω^d (c1 + c2 ω + c3 ω²), normalised to Te at the
/// initial slip (PSS/E: d; PSAT / ANDES: c1..c3).  Not modelled (warning
/// when given): saturation (e1 se1 e2 se2), the undervoltage trip (vi ti
/// tb), tnom.
struct Cim5
{
  Uid uid {unknown_uid};
  Name name {};
  Uid demand {unknown_uid};
  OptInt it {};  ///< 1 double cage (default), 2 deep bar (as 1)
  Real ra {0.0};  ///< stator resistance [p.u. mbase]
  Real xa {0.1};  ///< stator leakage reactance
  Real xm {3.0};  ///< magnetising reactance
  Real r1 {0.01}, x1 {0.1};  ///< first cage
  OptReal r2 {}, x2 {};  ///< second cage (r2 absent / 0: single cage)
  OptReal e1 {}, se1 {}, e2 {}, se2 {};  ///< saturation (not modelled)
  OptReal mbase {};  ///< [MVA]; absent / 0: pmult·P
  OptReal pmult {};  ///< MVA per MW of the load (default 1)
  Real h {1.0};  ///< inertia [s] on mbase
  OptReal vi {}, ti {}, tb {};  ///< undervoltage trip (not modelled)
  OptReal d {};  ///< load torque exponent (default 0)
  OptReal tnom {};  ///< (not modelled)
  OptReal c1 {}, c2 {}, c3 {};  ///< torque polynomial (default 1, 0, 0)
};

/// WECC composite load model CMPLDW (GE PSLF; PSS/E CMLDxxU2): "WECC
/// Composite Load Model Specification", WECC MVS, April 2021; EPRI
/// 3002019209, "Technical Guide on Composite Load Modeling" (2017);
/// parameter set and initialisation of Q. Huang et al., "A Reference
/// Implementation of WECC Composite Load Model in Matlab and GridPACK",
/// arXiv:1708.00939 (2017).  It replaces a demand: an LTC substation
/// transformer (`xxf`, taps), the low-side shunt `bss`, an equivalent
/// feeder (`rfdr`, `xfdr`, its compensation Bfdr split by `fb`,
/// computed at initialisation to match the power-flow Q) and, at the
/// far-end load bus, three three-phase motors A/B/C (the CIM5 equations
/// in Ls / Lp / Lpp / Tpo / Tppo, two undervoltage trip stages each),
/// the single-phase A/C performance model D (run / stall curves, stall
/// after `tstall` below `vstall`, restart of `frst` above `vrst` after
/// `trst`, UV relay `fuvr`, contactor, thermal relay), the electronic
/// load and the static two-exponent load.  The far-end P is set so that
/// the system-bus P equals the power flow (feeder and transformer
/// losses included).  Parameter names: the PSLF record, motor fields
/// with the motor letter appended (lfma, rsa, ...; motor D: vtr1d ...).
/// p.u. on each component's base (motor: P/LFm; transformer and feeder:
/// `mva`).  Not modelled: LTC tap steps during the run (the
/// initialisation tap is held; `tdel`/`ttap` ≥ 30 s are beyond most
/// transient runs), the motors' UV reconnection (vrc/trc), the
/// inverse-time stall (tstall < 0).
struct Cmpldw
{
  Uid uid {unknown_uid};
  Name name {};
  Uid demand {unknown_uid};  ///< the demand (power-flow load) it represents
  OptReal mva {};  ///< MVA base of transformer and feeder: > 0 MVA; < 0 loading
                   ///< factor (base = P/|mva|); absent / 0: 0.8
  Real bss {0.0};  ///< substation shunt capacitor [p.u. on mva]
  Real rfdr {0.0};  ///< feeder resistance [p.u. on mva]
  Real xfdr {0.0};  ///< feeder reactance [p.u. on mva] (0: no feeder)
  Real fb {0.0};  ///< share of the feeder compensation at the substation end
  Real xxf {0.0};  ///< transformer reactance [p.u. on mva] (0: no transformer)
  Real tfixhs {1.0};  ///< fixed tap, high side
  Real tfixls {1.0};  ///< fixed tap, low side
  OptInt ltc {};  ///< LTC: != 0 adjusts the tap at initialisation (held during
                  ///< the run)
  Real tmin {0.9};  ///< LTC minimum tap
  Real tmax {1.1};  ///< LTC maximum tap
  Real step {0.00625};  ///< LTC step
  Real vmin {1.0};  ///< LTC low-side band minimum [p.u.]
  Real vmax {1.04};  ///< LTC low-side band maximum [p.u.]
  OptReal
      tdel {};  ///< LTC first-step delay [s] (not modelled: the tap is held)
  OptReal ttap {};  ///< LTC step delay [s] (not modelled)
  OptReal rcmp {};  ///< LTC compensating resistance [p.u.]
  OptReal xcmp {};  ///< LTC compensating reactance [p.u.]
  Real fma {0.0};  ///< motor A share of P
  Real fmb {0.0};  ///< motor B share
  Real fmc {0.0};  ///< motor C share
  Real fmd {0.0};  ///< motor D (single-phase A/C) share
  Real fel {0.0};  ///< electronic load share
  Real pfel {1.0};  ///< electronic load power factor
  Real vd1 {0.8};  ///< electronic load: decreases below [p.u.]
  Real vd2 {0.7};  ///< electronic load: zero below [p.u.]
  Real frcel {0.0};  ///< electronic load share that recovers
  Real pfs {1.0};  ///< static load power factor
  Real p1e {2.0};
  Real p1c {1.0};
  Real p2e {1.0};
  Real p2c {0.0};
  Real pfrq {0.0};  ///< static P frequency sensitivity
  Real q1e {2.0};
  Real q1c {1.0};
  Real q2e {1.0};
  Real q2c {0.0};
  Real qfrq {0.0};  ///< static Q frequency sensitivity
  OptInt mtpa {};  ///< motor A type (3: three-phase, the only one)
  OptInt mtpb {};
  OptInt mtpc {};
  OptInt mtpd {};  ///< motor D type (1: single-phase A/C, the only one)
  Real lfma {0.8};
  Real rsa {0.01};
  Real lsa {3.1};
  Real lpa {0.18};
  Real lppa {0.18};
  Real tpoa {1.6};
  Real tppoa {0.0};
  Real ha {0.5};
  Real etrqa {0.0};
  Real vtr1a {0.0};
  Real ttr1a {999.0};
  Real ftr1a {0.0};
  Real vrc1a {999.0};
  Real trc1a {999.0};
  Real vtr2a {0.0};
  Real ttr2a {999.0};
  Real ftr2a {0.0};
  Real vrc2a {999.0};
  Real trc2a {999.0};
  Real lfmb {0.8};
  Real rsb {0.01};
  Real lsb {3.1};
  Real lpb {0.18};
  Real lppb {0.18};
  Real tpob {1.6};
  Real tppob {0.0};
  Real hb {0.5};
  Real etrqb {0.0};
  Real vtr1b {0.0};
  Real ttr1b {999.0};
  Real ftr1b {0.0};
  Real vrc1b {999.0};
  Real trc1b {999.0};
  Real vtr2b {0.0};
  Real ttr2b {999.0};
  Real ftr2b {0.0};
  Real vrc2b {999.0};
  Real trc2b {999.0};
  Real lfmc {0.8};
  Real rsc {0.01};
  Real lsc {3.1};
  Real lpc {0.18};
  Real lppc {0.18};
  Real tpoc {1.6};
  Real tppoc {0.0};
  Real hc {0.5};
  Real etrqc {0.0};
  Real vtr1c {0.0};
  Real ttr1c {999.0};
  Real ftr1c {0.0};
  Real vrc1c {999.0};
  Real trc1c {999.0};
  Real vtr2c {0.0};
  Real ttr2c {999.0};
  Real ftr2c {0.0};
  Real vrc2c {999.0};
  Real trc2c {999.0};
  Real lfmd {0.8};
  Real comppf {0.97};
  Real vstall {0.6};
  Real rstall {0.124};
  Real xstall {0.114};
  Real tstall {0.033};
  Real frst {0.0};
  Real vrst {0.9};
  Real trst {999.0};
  Real fuvr {0.0};
  Real vtr1d {0.0};
  Real ttr1d {999.0};
  Real vtr2d {0.0};
  Real ttr2d {999.0};
  Real vc1off {0.45};
  Real vc2off {0.35};
  Real vc1on {0.5};
  Real vc2on {0.4};
  Real tth {10.0};
  Real th1t {1.3};
  Real th2t {4.3};
  Real tv {0.05};
  OptReal tf_meter {};  ///< frequency measurement lag [s] (default 0.02)
  OptReal t_track {};  ///< minimum-tracking lag [s] (default 1e-4)
};

/// Scheduled disturbance.
///  - "bus_fault":  shunt admittance g + jb [p.u.] (or r + jx) at `bus`;
///    with `fault_type` (3ph | 1ph | 2ph | 2phg) the fault of that type
///    with fault impedance r + jx [p.u.] (default 0), as the shunt Z_Δ of
///    the negative- and zero-sequence Thévenin impedances
///    (docs/fallas-desbalanceadas.md)
///  - "line_fault": the same at the point `fraction` (default 0.5) along
///    `line` from its bus_a, the line split internally while it lasts
///  - "clear_fault": remove the fault at `bus` (or on `line`)
///  - "pole_open": one pole of `line` opens at both ends (single-pole
///    tripping): the open-pole series impedance f(Z2, Z0); a fault on the
///    line is taken to be on that pole (isolated while it is open)
///  - "pole_close": the open pole recloses (onto the line's fault if it
///    was not cleared)
///  - "line_trip" / "line_close": branch `line`
///  - "load_step": add g + jb [p.u.] at `bus` (constant admittance)
///  - "generator_trip": disconnect `generator` (switching.hpp)
///  - "generation_reduce": cut `fraction` (required) of `generator`'s
///    mechanical power
///  - "load_shed": disconnect `fraction` (default 1) of `demand`'s initial
///    load; "load_reconnect": reconnect all of it
///  - "source_voltage": an infinite bus `bus` steps its |V| to `value`
///    [p.u.] (angle kept)
///  - "source_frequency": an infinite bus `bus` runs at `value` [Hz]
///    from now on (its angle advances at 2π·(value − f_base))
///  - "source_phase": an infinite bus `bus` jumps its angle by `value`
///    [deg]
struct Event
{
  Uid uid {unknown_uid};
  Name name {};
  Real time {0.0};
  Name type {};
  OptInt bus {};
  OptInt line {};
  OptReal g {}, b {}, r {}, x {};
  OptInt generator {};
  OptInt demand {};
  OptReal fraction {};
  /// reference_change: the controller reference ("vref": the exciter's
  /// voltage reference, "pref": the governor's power / speed reference)
  /// of `generator`, set to `value` ("absolute", default) or moved by it
  /// ("delta") [p.u.]
  OptName ref {};
  OptReal value {};
  OptName mode {};
  /// reference_change: reach `value` along a ramp of this length [s]
  /// (0 / unset: a step)
  OptReal duration {};
  /// bus_fault / line_fault: "3ph" | "1ph" (LG) | "2ph" (LL) | "2phg"
  /// (LLG), also the aliases of `parse_fault_type`; unset on a
  /// bus_fault: the shunt g + jb / r + jx itself (the classic event)
  OptName fault_type {};
};

struct DynamicOptions
{
  OptName frequency_reference {};  ///< "synchronous" (default) | "coi"
  /// A generator without a machine model (other than the slack):
  /// "error" (default), or a fixed injection at its load-flow value:
  /// "constant_power", "constant_current", "constant_impedance".
  OptName unmodeled_generator {};
  /// Default `rate_convention` of the converter records: "wecc"
  /// (default) | "andes"; a record's own value wins.
  OptName converter_rate_convention {};
  /// IEEEG1 implementation: "native" (default, the hand-written
  /// Ieeeg1Dae) | "graph" (the block graph; same equations, see
  /// docs/model-blocks.md).
  OptName ieeeg1_engine {};
  /// REEC_A records with a hold timer Thld / Thld2 != 0 (not modelled,
  /// treated as 0): "warning" (default, the documented difference with
  /// PSS/E) | "error" (refuse the case).
  OptName reec_thld {};
  /// Default swing form of the machine records: "pss_e" | "torque" |
  /// "power" | "torque_terminal" | "power_terminal" (unset: each model's own
  /// default, pss_e for GENCLS / GENROU / GENSAL, torque for SIXTH); a record's
  /// own `swing` wins. Comparisons with ANDES / PSAT / PSD use "power".
  OptName swing {};
  // ---- relay pickup / reset hysteresis (docs/protections.md §3,
  // "Histéresis").
  // A picked-up stage resets only when its measure is back beyond the
  // dropout value; precedence: the record's field, then the option
  // below, then the built-in default (the relay standard's value; 0 /
  // ratio 1 when `relay_reset_band` is false).
  /// Built-in reset bands on (default true).  false: the defaults are
  /// 0 (ratio 1), every stage resets at its threshold: the behaviour
  /// before the band, bit-identical; explicit fields / options still
  /// apply.
  OptBool relay_reset_band {};
  /// Default dropout differential of the frequency stages [Hz]
  /// (frequency relays, EDAC, EDAG, generator speed stages, scheme
  /// frequency conditions; a record's own `f_dropout_hz` wins).
  /// Unset: 0.02 Hz (IEC 60255-181 §5.8 leaves it to the maker:
  /// SIPROTEC Compact 7RW80 default, address 5415A, and the SIPROTEC 5
  /// recommendation; docs/protections.md §3).
  OptReal relay_f_dropout_hz {};
  /// Default dropout differential of the RoCoF stages [Hz/s].  Unset:
  /// 0.10 Hz/s (SIPROTEC 5 df/dt, recommended / default value).
  OptReal relay_rocof_dropout_hz_s {};
  /// Default reset ratio of the under-voltage stages (IEC 60255-127:
  /// reset value / start value, >= 1).  Unset: 1.05 (SIPROTEC 5 fixed
  /// 105 % for under-voltage).
  OptReal relay_uv_reset_ratio {};
  /// Default reset ratio of the over-voltage stages (<= 1).  Unset:
  /// 0.95 (SIPROTEC 5 fixed 95 % for over-voltage).
  OptReal relay_ov_reset_ratio {};
  /// A stage that is tripping or done keeps evaluating its condition
  /// root functions (the earlier behaviour).  Unset / false: they
  /// are constant, so a measure swinging about the threshold after the
  /// operation does not stop the integrator.  The relay logic is the
  /// same either way (on_root ignores those crossings); only the step
  /// sequence differs.
  OptBool relay_watch_operated {};
  /// A device root without a declared hold policy (RootPolicy,
  /// docs/solvers-dae.md) is a build error.  Unset / false: one warning
  /// per device type, the root re-armed as before (plugin devices); a
  /// debug build and `gtopt_dyn --check` always refuse (CLI
  /// `--strict-root-policy`).
  OptBool strict_root_policy {};
  // ---- NTSyCS compliance metrics (ntsycs_metrics.hpp; defaults: the
  // norm's values, CNE Res. Ex. 45 ene-2026) -------------------------
  /// Evaluate the NTSyCS criteria after the run (default false; CLI
  /// `--ntsycs 1` / `--ntsycs-out DIR`).
  OptBool ntsycs {};
  OptReal ntsycs_v_min_pu {};  ///< Art. 5-34: 0.70 p.u. ...
  OptReal ntsycs_v_min_delay_s {};  ///< ... from 0.050 s after clearing
  OptReal ntsycs_v_low_pu {};  ///< Art. 5-34: below 0.80 p.u. ...
  OptReal ntsycs_v_low_max_s {};  ///< ... for at most 1 s
  OptReal ntsycs_v_band {};  ///< Art. 5-34: ±0.10 of the final value ...
  OptReal ntsycs_v_settle_s {};  ///< ... within 20 s of the contingency
  OptReal ntsycs_bus_kv_min {};  ///< buses checked: voltage >= this [kV]
  OptReal ntsycs_zeta_min {};  ///< Art. 5-38: 0.05
  OptInt ntsycs_damping_line {};  ///< uid of the line (unset: automatic)
  OptInt ntsycs_damping_hops {};  ///< automatic line: search radius (1)
  OptReal ntsycs_angle_max_deg {};  ///< Art. 5-43: 120°
  OptName ntsycs_angle_reference {};  ///< "machine" (default) | "coi"
  /// Art. 3-10 column: "all" (default) | "hydro" | "thermal" | "ibr" |
  /// "storage"
  OptName ntsycs_f_technology {};
  OptName ntsycs_f_signals {};  ///< "coi" (default) | "all"
  OptReal ntsycs_f_min_hz {};  ///< Art. 5-35: 48.30 Hz (at 50 Hz)
  OptReal ntsycs_f_min_max_s {};  ///< accepted time below it (0)
  OptReal ntsycs_t_contingency {};  ///< [s] unset: the first event
  OptReal ntsycs_t_clear {};  ///< [s] unset: the last clear_fault
};

/// Where the side-car came from (`format`: "PowerFactory DGS",
/// "PSS/E dyr", ...; `version` of that format; source `file`).
struct DynSource
{
  OptName format {};
  OptName version {};
  OptName file {};
};

/// Provenance of one model record (`array` + `uid`): the source block
/// and frame, free notes, and the parameters NOT read from the primary
/// source (`fallback_params`, taken from `fallback_source`, e.g. CEN
/// Infotécnica or a literature value).
struct Provenance
{
  Name array {};
  Uid uid {unknown_uid};
  OptName block {};
  OptName frame {};
  Array<Name> notes {};
  Array<Name> fallback_params {};
  OptName fallback_source {};
};

/// A source model the importer left out (block name, its frame, why,
/// how many, which units).  Informational: the simulator ignores it.
struct UnmappedModel
{
  Name block {};
  OptName frame {};
  Name reason {};
  OptInt count {};
  Array<Name> units {};
};

/// A data repair the importer made to the network case (`net.json`):
/// which element (`element` = "line" / "bus" / "generator" / "demand",
/// its planning `uid` and name), what (`kind`, e.g. "z_floor",
/// "outside_island", "missing_impedance_tie") and the values (`detail`).
/// Informational: the simulator ignores it; repairs are never silent.
struct NetworkRepair
{
  Name element {};
  OptUid uid {};
  OptName name {};
  Name kind {};
  OptName detail {};
};

/// Current schema version written by the importers.
inline constexpr Int k_dyn_schema_version = 2;

struct DynamicSystem
{
  OptInt version {};  ///< schema version (2; unset = 1, the F0 files)
  DynSource source {};
  OptName planning {};  ///< gtopt planning file of the same uids
  OptName network {};  ///< stability network case (`NetworkCase`)
  DynamicOptions options {};
  Array<Gencls> gencls_array {};
  Array<Genrou> genrou_array {};
  Array<Gensal> gensal_array {};
  /// PSS/E GENROE / GENSAE: the GENROU / GENSAL records with exponential
  /// saturation Se(x) = S(1.0)·x^n, n = ln(S(1.2)/S(1.0))/ln 1.2
  Array<Genrou> genroe_array {};
  Array<Gensal> gensae_array {};
  Array<Sixth> sixth_array {};
  Array<Regca> regca_array {};
  Array<Regcb> regcb_array {};
  Array<Regcc> regcc_array {};
  Array<Regfma1> regfma1_array {};
  Array<Regfmb1> regfmb1_array {};
  Array<Dvoc> dvoc_array {};
  Array<Reeca> reeca_array {};
  Array<Reecb> reecb_array {};
  Array<Reecc> reecc_array {};
  Array<Reecd> reecd_array {};
  Array<Repca> repca_array {};
  Array<Csvgn1> csvgn1_array {};
  Array<VscHvdc> vsc_hvdc_array {};
  Array<LccHvdc> lcc_hvdc_array {};
  Array<Playback> playback_array {};
  // excitation limiters (before the exciters they drive: device order)
  Array<Oel2c> oel2c_array {};
  Array<Uel1> uel1_array {};
  Array<Uel2c> uel2c_array {};
  Array<Scl1c> scl1c_array {};
  Array<Sexs> sexs_array {};
  Array<Ieeet1> ieeet1_array {};
  Array<Esst1a> esst1a_array {};
  Array<Esst4b> esst4b_array {};
  Array<Esac7b> esac7b_array {};
  Array<Esac8b> esac8b_array {};
  Array<Esdc1a> esdc1a_array {};
  Array<Ieeex1> ieeex1_array {};
  Array<Esdc4b> esdc4b_array {};
  Array<Esac1a> esac1a_array {};
  Array<Exac1> exac1_array {};
  Array<Exac2> exac2_array {};
  Array<Scrx> scrx_array {};
  Array<Tgov1> tgov1_array {};
  Array<Gast> gast_array {};
  Array<Hygov> hygov_array {};
  Array<Ggov1> ggov1_array {};
  Array<Pidgov> pidgov_array {};
  Array<Ieeeg3> ieeeg3_array {};
  Array<Ieeeg1> ieeeg1_array {};
  Array<Tgov5> tgov5_array {};
  Array<Stab1> stab1_array {};
  Array<Ieeest> ieeest_array {};
  Array<Pss1a> pss1a_array {};
  Array<Pss2a> pss2a_array {};
  Array<ZipLoad> zip_load_array {};
  Array<ExpLoad> exp_load_array {};
  Array<Cim5> cim5_array {};
  Array<Cmpldw> cmpldw_array {};
  /// restorative loads and discrete voltage controls
  Array<ExpRecoveryLoad> exp_recovery_load_array {};
  Array<Ltc> ltc_array {};
  Array<SwitchedShunt> switched_shunt_array {};
  Array<Event> event_array {};
  // protections (protection.hpp, docs/protections.md); `protection_files`
  // (paths relative to the side-car) are merged by uid after these
  Array<Name> protection_files {};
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
  Array<ProtectionOverride> protection_override_array {};
  Array<Provenance> provenance_array {};
  Array<UnmappedModel> unmapped_array {};
  Array<NetworkRepair> network_repair_array {};
};

}  // namespace gtopt::stab
