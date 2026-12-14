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
///  - "torque":  2H dΔω/dt = Pm/(1+Δω) − Pe − D·Δω   (TOPS, PowerFactory)
///  - "power":   2H dΔω/dt = Pm − Pe − D·Δω          (classical texts)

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
  Real iqrmax {99.0};  ///< Iq rate limits [p.u./s]
  Real iqrmin {-99.0};
  OptReal accel {};  ///< PSS/E network-solution factor (not used)
  /// What `rrpwr` / `iqrmax` / `iqrmin` limit: "wecc" (default, dI/dt,
  /// the WECC specification) or "andes" (Tg·dI/dt, ANDES REGCA1)
  OptName rate_convention {};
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

/// ZIP load: shares of constant impedance / current / power of the
/// demand's load-flow P and Q (each triple sums to 1; default all Z).
struct ZipLoad
{
  Uid uid {unknown_uid};
  Name name {};
  Uid demand {unknown_uid};
  OptReal pz {}, pi {}, pp {};
  OptReal qz {}, qi {}, qp {};
};

/// Exponential, frequency-dependent load on one demand (IEEE Task Force
/// 1995; PowerFactory general load; PSAT / ANDES FLoad):
///   P = P0 (V/V0)^np F(kpf, Δf),  Q = Q0 (V/V0)^nq F(kqf, Δf),
///   F = 1 + k·Δf ("linear", default) or (1 + Δf)^k ("power", ANDES).
/// Δf: bus frequency deviation [p.u.] (angle washout, `tf`); constant
/// impedance below `vlow`.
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

/// Scheduled disturbance.
///  - "bus_fault":  shunt admittance g + jb [p.u.] (or r + jx) at `bus`
///  - "clear_fault": remove the fault at `bus`
///  - "line_trip" / "line_close": branch `line`
///  - "load_step": add g + jb [p.u.] at `bus` (constant admittance)
///  - "generator_trip": disconnect `generator` (switching.hpp)
///  - "generation_reduce": cut `fraction` of `generator`'s mechanical power
///  - "load_shed": disconnect `fraction` (default 1) of `demand`'s initial
///    load; "load_reconnect": reconnect all of it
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
  /// "power" (unset: each model's own default, pss_e for GENCLS /
  /// GENROU / GENSAL, torque for SIXTH); a record's own `swing` wins.
  /// Comparisons with ANDES / PSAT / PSD use "power".
  OptName swing {};
  /// Default dropout differential of the frequency stages [Hz]
  /// (frequency relays, EDAC, EDAG; a record's own `f_dropout_hz`
  /// wins): a picked-up stage resets only when the frequency is back
  /// past its threshold by this much (the relay's pickup/dropout
  /// hysteresis).  Unset: 0, a stage resets at its threshold; a case
  /// that models real relays gives their dropout value.
  OptReal relay_f_dropout_hz {};
  /// A stage that is tripping or done keeps evaluating its condition
  /// root functions (the behaviour before ad5b622).  Unset / false: they
  /// are constant, so a measure swinging about the threshold after the
  /// operation does not stop the integrator.  The relay logic is the
  /// same either way (on_root ignores those crossings); only the step
  /// sequence differs.
  OptBool relay_watch_operated {};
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
  Array<Sixth> sixth_array {};
  Array<Regca> regca_array {};
  Array<Reeca> reeca_array {};
  Array<Reecb> reecb_array {};
  Array<Repca> repca_array {};
  Array<Csvgn1> csvgn1_array {};
  Array<Sexs> sexs_array {};
  Array<Ieeet1> ieeet1_array {};
  Array<Esst1a> esst1a_array {};
  Array<Esst4b> esst4b_array {};
  Array<Esac7b> esac7b_array {};
  Array<Tgov1> tgov1_array {};
  Array<Hygov> hygov_array {};
  Array<Ggov1> ggov1_array {};
  Array<Pidgov> pidgov_array {};
  Array<Ieeeg1> ieeeg1_array {};
  Array<Tgov5> tgov5_array {};
  Array<Stab1> stab1_array {};
  Array<Ieeest> ieeest_array {};
  Array<Pss1a> pss1a_array {};
  Array<Pss2a> pss2a_array {};
  Array<ZipLoad> zip_load_array {};
  Array<ExpLoad> exp_load_array {};
  Array<Cim5> cim5_array {};
  Array<Event> event_array {};
  // protections (protection.hpp, docs/protections.md); `protection_files`
  // (paths relative to the side-car) are merged by uid after these
  Array<Name> protection_files {};
  Array<FrequencyMeter> frequency_meter_array {};
  Array<FrequencyRelay> frequency_relay_array {};
  Array<VoltageRelay> voltage_relay_array {};
  Array<GeneratorProtection> generator_protection_array {};
  Array<Edac> edac_array {};
  Array<Edag> edag_array {};
  Array<ProtectionOverride> protection_override_array {};
  Array<Provenance> provenance_array {};
  Array<UnmappedModel> unmapped_array {};
  Array<NetworkRepair> network_repair_array {};
};

}  // namespace gtopt::stab
