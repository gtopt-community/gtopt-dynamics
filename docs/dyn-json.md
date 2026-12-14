English | [Español](dyn-json.es.md)

# Side-car `*.dyn.json` — schema version 2

Single contract between gtopt-dynamics (daw_json_link contracts in
`include/gtopt_stability/json/json_dynamic.hpp`, the reference) and the gtopt
importers (`pf2gtopt` from DGS, `psse2gtopt` from `.raw`/`.dyr`; Python
mirror in `scripts/gtopt_shared/dyn_schema.py`). Parsing is strict
(`StrictParsePolicy`, exact mapping): an unknown or misspelled member is an
error, never ignored.

## Rules

- One array per model (`<model>_array`), one record per device.
- Each record points by `uid` to the static element it animates:
  `generator` (machines, exciters, governors, PSS) or `demand` (ZIP loads)
  of the gtopt network case and planning.
- Parameter names = PSS/E names in lowercase, in the **CON order** of the
  PSS/E model library manual (the `.dyr` maps 1:1, round trip).  The
  integer ICONs (`ics`, `ib`, `uel`, `m`, `n`, ...) are written as
  integers.  A CON that is a ratio in PSS/E is named `a_b` (`ta_tb` = TA/TB
  of SEXS; `k_t`, `t1_t3`, `t2_t4` of STAB1).
- Units: reactances and resistances in p.u. on the machine base `mbase`
  [MVA] (by default the system base); time constants in s; H in s
  (MW·s/MVA on `mbase`); D in p.u.; angles in degrees (`thetap`); limits in
  p.u.; governor powers in p.u. of `mbase`.  Rates (`velm`) in p.u./s.
- Optional members (`null` or omitted) take the PSS/E default value
  documented in `dynamic.hpp` (limits ±99 = no limit, gains 0).

## Top-level members

| Member | Type | Content |
|---|---|---|
| `version` | integer | 2 (absent = 1, the F0 cases) |
| `source` | object | `format` ("PowerFactory DGS", "PSS/E dyr"), `version`, `file` |
| `planning` | text | gtopt planning with the same uids |
| `network` | text | stability network case (`NetworkCase`) |
| `options` | object | `frequency_reference` ("synchronous" / "coi"), `unmodeled_generator` |
| `<model>_array` | arrays | see table |
| `event_array` | array | scheduled disturbances |
| `provenance_array` | array | origin of each record: `array`, `uid`, `block`, `frame`, `notes`, `fallback_params`, `fallback_source` |
| `unmapped_array` | array | source models not converted: `block`, `frame`, `reason`, `count`, `units` (informational) |
| `network_repair_array` | array | data repairs of the network case: `element` (line/bus/generator/demand), `uid`, `name`, `kind` (`z_floor`, `outside_island`, `missing_impedance_tie`, ...), `detail` (informational; no repair is silent) |

`options.unmodeled_generator`: a generator without a machine (except the
slack bus, which is an infinite bus) is an error (`"error"`, the default)
or a fixed injection at its power-flow value (`"constant_power"`,
`"constant_current"`, `"constant_impedance"`).  The importers write the
chosen policy and the list of affected units goes into their report.

A `constant_power` injection fixes P **and** Q: the unit, which regulated
voltage in the power flow (PV), gives no voltage support in the
simulation.  With machines without AVR the operating point can be
statically unstable: in the CEN's SEN (65 % of the generation without a
model) the state matrix has a real eigenvalue +1.28 1/s (a nearly rigid
mode coupled to |V|), which disappears with `constant_current` or
`constant_impedance`.  `validate_case` warns
(`share.unmodeled_constant_power`) when the unmodeled units exceed 20 % of
the scheduled MW with `constant_power`; as long as there are no inverter
models (REGC_A) for them, `constant_current` is advisable.  The common
angular mode stays neutral (eigenvalue 0) under any policy: this is pinned
by `test_rotation_invariance.cpp` for every device.

`fallback_params` lists the parameters that do **not** come from the
primary source (DGS / dyr) but from `fallback_source` (CEN Infotécnica
data sheet, literature): they are flagged, never silently mixed in.

## Models

| Array | PSS/E model | Parameters (CON order) |
|---|---|---|
| `gencls_array` | GENCLS | `h d` (+ `mbase ra xdp swing`) |
| `genrou_array` | GENROU | `td0p td0pp tq0p tq0pp h d xd xq xdp xqp xdpp xl s10 s12` (+ `mbase ra swing`) |
| `gensal_array` | GENSAL | `td0p td0pp tq0pp h d xd xq xdp xdpp xl s10 s12` (+ `mbase ra swing`) |
| `sixth_array` | (TOPS / PowerFactory 6th order) | `h d xd xq xdp xqp xdpp td0p tq0p td0pp tq0pp` |
| `regca_array` | REGCA1 (WECC REGC_A) | ICON `lvplsw`; `tg rrpwr brkpt zerox lvpl1 volim lvpnt1 lvpnt0 iolim tfltr khv iqrmax iqrmin accel` (+ `mbase`) |
| `reeca_array` | REECA1 (WECC REEC_A) | ICON `pfflag vflag qflag pflag pqflag`; `vdip vup trv dbd1 dbd2 kqv iqh1 iql1 vref0 iqfrz thld thld2 tp qmax qmin vmax vmin kqp kqi kvp kvi vref1 tiq dpmax dpmin pmax pmin imax tpord vq1..vq4 iq1..iq4 vp1..vp4 ip1..ip4` (+ `tpfilt t_track exit_hyst rate_convention`) |
| `reecb_array` | REECB1 (WECC REEC_B) | ICON `pfflag vflag qflag pqflag`; `vdip vup trv dbd1 dbd2 kqv iqh1 iql1 vref0 tp qmax qmin vmax vmin kqp kqi kvp kvi tiq dpmax dpmin pmax pmin imax tpord` (+ `tpfilt t_track exit_hyst rate_convention`) |
| `repca_array` | REPCA1 (WECC REPC_A) | `generator`, `reec` [uids], `share` equal / init, `busr`, `line`, `line_end`; ICON `vcflag refflag fflag`; `tfltr kp ki tft tfv vfrz rc xc kc emax emin dbd1 dbd2 qmax qmin kpg kig tp fdbd1 fdbd2 femax femin pmax pmin tg ddn dup vref` (+ `tf_meter t_track exit_hyst`) |
| `sexs_array` | SEXS | `ta_tb tb k te emin emax` |
| `ieeet1_array` | IEEET1 | `tr ka ta vrmax vrmin ke te kf tf switch e1 se1 e2 se2`; or `sat_a sat_b` (SE = A·e^(B·Efd), PowerFactory's `avr_IEEET1S`) |
| `esst1a_array` | ESST1A | ICON `uel vos`; `tr vimax vimin tc tb tc1 tb1 ka ta vamax vamin vrmax vrmin kc kf tf klr ilr` |
| `esst4b_array` | ESST4B | `tr kpr kir vrmax vrmin ta kpm kim vmmax vmmin kg kp ki vbmax kc xl thetap` |
| `esac7b_array` | ESAC7B | `tr kpr kir kdr tdr vrmax vrmin kpa kia vamax vamin kp kl te kc kd ke kf1 kf2 kf3 tf3 vemin vfemax e1 se1 e2 se2` |
| `tgov1_array` | TGOV1 | `r t1 vmax vmin t2 t3 dt` |
| `hygov_array` | HYGOV | `r_perm r_temp tr tf tg velm gmax gmin tw at dturb qnl` (PSS/E's R and r) |
| `ggov1_array` | GGOV1 | ICON `rselect flag`; `r tpelec maxerr minerr kpgov kigov kdgov tdgov vmax vmin tact kturb wfnl tb tc teng tfload kpload kiload ldref dm ropen rclose kimw aset ka ta trate db tsa tsb rup rdown delt`; option `load_limiter` (`pss_e` \| `nonwindup`) |
| `pidgov_array` | PIDGOV | ICON `feedback_flag` (0 Pe, 1 gate); `rperm treg kp ki kd ta tb dturb g0 g1 p1 g2 p2 p3 gmax gmin atw tw velmax velmin` |
| `ieeeg1_array` | IEEEG1 | ICON `ibus2 im2`; `k t1 t2 t3 uo uc pmax pmin t4 k1 k2 t5 k3 k4 t6 k5 k6 t7 k7 k8` |
| `tgov5_array` | TGOV5 | `k t1 t2 t3 uo uc vmax vmin t4 k1 k2 t5 k3 k4 t6 k5 k6 t7 k7 k8 k9 k10 k11 k12 k13 k14 rmax rmin lmax lmin c1 c2 c3 b cb ki ti tr tr1 cmax cmin td tf tw tmw kl kmw dpe` (PSS/E CONs, machine base) |
| `stab1_array` | STAB1 | `k_t t t1_t3 t3 t2_t4 t4 hlim` |
| `ieeest_array` | IEEEST | ICON `ics ib`; `a1 … a6 t1 … t6 ks lsmax lsmin vcu vcl` |
| `pss1a_array` | PSS1A | ICON `ics ib`; `a1 a2 t1 … t6 ks vstmax vstmin vcu vcl` |
| `pss2a_array` | PSS2A, PSS2B | ICON `ics1 ib1 ics2 ib2 m n`; `tw1 tw2 t6 tw3 tw4 t7 ks2 ks3 t8 t9 ks1 t1 t2 t3 t4 vstmax vstmin`; PSS2B: `t10 t11 vsi1max vsi1min vsi2max vsi2min` |
| `zip_load_array` | — | `demand pz pi pp qz qi qp` |
| `exp_load_array` | — (PowerFactory general load, PSAT/ANDES FLoad) | `demand np nq`; optional `kpf kqf frequency_form tf vlow` |
| `csvgn1_array` | CSVGN1 (static var compensator, SVC) | `generator k t1 t2 t3 t4 t5 rmin vmax vmin cbase`; optional `mbase` (Mvar of the reactor; by default the system base) |
| `cim5_array` | CIM5 (PSAT/ANDES Motor5, Motor3) | `demand ra xa xm r1 x1 h`; optional `it r2 x2 mbase pmult d c1 c2 c3` (not modeled, warning: `e1 se1 e2 se2 vi ti tb tnom`) |

**IEEEG1** (PSS/E IEEE type 1 steam turbine governor, native device):
lead-lag `k`·(1 + `t2` s)/(1 + `t1` s) of Δω, valve servo 1/`t3` with rate
limits `uc`/`uo` and position limits `pmin`/`pmax` (non-windup), four
cascaded lags `t4`…`t7` (T = 0: passes the input through) and Pm = `k1` y4
+ `k3` y5 + `k5` y6 + `k7` y7.  The second machine (`ibus2`, `im2`) is not
modeled: `k2`/`k4`/`k6`/`k8` are discarded with a warning.
Initialization: valve x0 = Pm0/(`k1` + `k3` + `k5` + `k7`), Pref = x0.
ANDES normalizes the K by their total sum (K1…K8); it matches PSS/E when
that sum is 1 (as in WECC 179).  ANDES 2.0 converts `k`, `pmax` and `pmin`
to the system base but not the rate limits `uo`/`uc`, which stay in
system p.u./s (in PSS/E, machine p.u./s).  With that convention emulated
(`uo`, `uc` × S_base/`mbase`) the WECC 179 case with its 29 IEEEG1 matches
ANDES within 3.3e-4 rad (relative angles) and 1.4e-6 p.u. (Δω); with the
PSS/E convention it differs by 0.14 rad (`cases/andes_wecc179`).

**HYGOV** (PSS/E hydro turbine governor; same structure as OpenIPSL's
HYGOV, verified against PSS/E): e = nref − Δω − R·c, filter `tf`, PI
(1 + `tr`·s)/(`r_temp`·`tr`·s) whose rate is limited by `velm` and whose
output c (desired gate) is bounded by `gmin`/`gmax` (non-windup), servo
`tg` → gate opening g, water column `tw`·q' = 1 − (q/g)², and
Pm = `at`·(q/g)²·(q − `qnl`) − `dturb`·Δω·g in p.u. of `mbase`.  It is
initialized from Pm0 with h = 1: q0 = g0 = c0 = Pm0/`at` + `qnl`,
nref = R·c0.  States `<name>.x`, `.c`, `.g`, `.q` and the output `.pm`.
Validated against the PSS/E results of test 31 of
PowerSimulationsDynamics (`cases/psse_hygov`).  ANDES 2.0 (`HYGOV`)
differs: its integrator has gain 1 instead of 1/(r·Tr); in WECC 240
(`cases/psid_wecc240`, 25 HYGOV) the effect of HYGOV on the angles differs
from ANDES by at most 0.57°.

**IEEEST** (PSS/E IEEE stabilizer, declared as a block graph): input
according to `ics` (1 speed, 2 bus frequency deviation —the shared meter,
0.02 s filter—, 3 electrical power, 4 accelerating power, 5 terminal
voltage; 6, dV/dt, is not modeled; nor is remote `ib`), filter (1 + `a5`
s + `a6` s²)/((1 + `a1` s + `a2` s²)(1 + `a3` s + `a4` s²)) as two
biquads, lead-lag (1 + `t1` s)(1 + `t3` s)/((1 + `t2` s)(1 + `t4` s)),
washout `ks`·`t5` s/(1 + `t6` s), limits `lsmin`/`lsmax` and cutoff to 0
when VCT > `vcu` or VCT < `vcl` (0: no cutoff).  The output enters the
exciter's VS.  The validator requires proper transfer functions.
Validated against PSS/E (test 30 of PowerSimulationsDynamics, with and
without filter; `cases/psse_ieeest`).  ANDES 2.0 differs when `a4` = 0: it
cancels the whole second biquad (y = u), numerator 1 + `a5` s + `a6` s²
included; with the WECC 240 data (`a3` = `a4` = 0, `a5`, `a6` ≠ 0) this
brings the angle difference to 18° (2.4° with `a5` = `a6` = 0 in both;
`cases/psid_wecc240`).

**ESST4B** (PSS/E IEEE 421.5 ST4B static exciter, block graph): filter
`tr` of |Vt|, PI `kpr` + `kir`/s bounded to [`vrmin`, `vrmax`]
(non-windup, 421.5 §E.7), lag `ta`, inner PI loop `kpm` + `kim`/s on (lag
output − `kg`·Efd) bounded to [`vmmin`, `vmmax`], and Efd = VM·VB with
VB = min(VE·FEX(IN), `vbmax`), compound source
VE = |`kp`·e^(j·`thetap`)·Vt + j(`ki` + `kp`·e^(j·`thetap`)·`xl`)·It|
(Vt from the network, It on the machine base; `thetap` in degrees) and
IN = `kc`·IFD/VE.  FEX is the rectifier loading function of IEEE
421.5-2016 (block `rectifier_fex`: 1 for IN ≤ 0, 0 from IN ≥ 1 with a
warning once per device).  The OEL low-value gate and the VUEL input are
not modeled (no OEL/UEL models yet).  It needs a machine with field
current (GENROU, GENSAL, sixth order; not GENCLS).  Validated against
OpenIPSL's ESST4B (`PSSE.ES.ESST4B`, verified against PSS/E) in its test
SMIB, simulated with OpenModelica 1.27.1 (`cases/openipsl_esst4b`).
ANDES 2.0 (`ESST4B`) differs: VE is a service without a derivative in the
Jacobian, it adds a `VGMAX` limit to the `kg` loop and omits the OEL gate.

**PSS2A / PSS2B** (IEEE 421.5 dual-input stabilizer, block graph; a PSS2B
is a `pss2a_array` record with its fields
`t10 t11 vsi1max vsi1min vsi2max vsi2min`): inputs according to `ics1` /
`ics2` (IEEEST codes; remote `ib1`/`ib2` not supported), PSS2B input
limits, two washouts sT/(1 + sT) per input (T = 0: omitted), 1/(1 + s`t6`)
on input 1 and `ks2`/(1 + s`t7`) on input 2; ramp-tracking filter
[(1 + s`t8`)/(1 + s`t9`)^`m`]^`n` (`m`·`n` ≤ 8, in four second-order
sections) on input 1 + `ks3`·input 2, minus input 2, `ks1`, lead-lags
`t1`/`t2`, `t3`/`t4` and (PSS2B) `t10`/`t11`, limits `vstmin`/`vstmax`.
Validated against the PSS/E results of tests 52 (PSS2A) and 53 (PSS2B) of
PowerSimulationsDynamics (`cases/psse_pss2a`).  PSD differs with
`t7` = 0: it replaces the whole `ks2`/(1 + s`t7`) block with 1 (its bypass
convention); here, as in OpenIPSL's PSS2B verified against PSS/E, a lag
with T = 0 is the gain `ks2`.

**GENROU / GENSAL without dampers**: X'' = X' with T'' = 999 (or any
T'' > T') is the PSS/E convention for "no damper winding"; the damper
state is decoupled exactly (its weights (X' − X'')/(X' − Xl)² and
(X'' − Xl)/(X' − Xl) are 0 and 1), and `--check` gives a
`degenerate.damper` warning instead of the `range.order` error.

**GGOV1** (GE general governor-turbine, PSS/E GGOV1; block graph): droop
`r` on filtered Pe (`rselect` 1), the FSR output (−1) or the valve stroke
(−2), or isochronous (0); speed PI (FSRN), exhaust-temperature load
limiter (FSRT), acceleration limiter (FSRA), minimum gate, valve with rate
limits `ropen`/`rclose` and position limits `vmin`/`vmax`, turbine
`kturb`·(Wf − `wfnl`), lead-lag `tc`/`tb`, `dm`·ω.  Two documented
differences from PSS/E: (1) PSS/E computes FSRA = FSR(previous step) +
`ka`·`delt`·(`aset` − dω/dt), a discrete form; here the previous-step FSR
is FSR delayed by `delt` s, so that with the limiter active
FSR' = `ka`(`aset` − dω/dt) (the continuous form of GE PSLF), within
O(`delt`) of PSS/E (the OpenIPSL form is an algebraic loop with no
solution when the limiter acts); (2) `load_limiter` = `pss_e` (the
default) lets the load-limiter integrator saturate upwards as in PSS/E
and OpenIPSL (FSRT stays at 1 while it does not act); `nonwindup` uses
the IEEE 421.5 non-windup PI.  Options modeled according to the SEN
census (51 GGOV1 units in Infotécnica, only 4 with a parameter document):
`trate` > 0 (2 of the 4: TER Cardones U1 154.95 MW, TER Los Guindos U2
165 MW; turbine power in MW, `machine.mbase`), `kimw` ≠ 0 (1 of 4: Los
Guindos U2, 0.002; MW loop with Pmwset = Pe0, requires `r` > 0) and
`kdgov` ≠ 0 (derivative `kdgov`·s/(1 + s·`tdgov`); 0 in all 4, but the
derivative initialization already exists).  Not modeled (a `--check`
error, never a silent change): `teng` > 0 and `dm` < 0 — they are 0 in
the 4 documented units, i.e. "no SEN evidence", not "not used" (47 of 51
units have no document); `rup`/`rdown` are ignored (warning; OpenIPSL
does not use them either).  The acceleration limiter (FSRA) is not
validated against any reference (the OpenIPSL test does not activate
it).  Validated against OpenIPSL `PSSE.TG.GGOV1` (verified against PSS/E)
with `teng` = 0 (`cases/openipsl_ggov1`).

**ESAC7B** (IEEE 421.5-2016 AC7B; graph): voltage PID (KPR + KIR/s +
KDR·s/(1 + s·TDR), non-windup PI plus derivative, clipped to
[VRMIN, VRMAX]) → − KF1·EFD − KF2·VFE → non-windup PI (KPA, KIA)
[VAMIN, VAMAX] → × KP·VT, with floor −KL·VFE (as OpenIPSL) → rotating
exciter TE·VE' = I − (KE + SE(VE))·VE − KD·IFD with VE in
[VEMIN, (VFEMAX − KD·IFD)/(KE + SE(VE))] (exact variable limit) → EFD
= VE·FEX(KC·IFD/VE); feedback KF3·s/(1 + s·TF3) of VFE.  Documented
difference: OpenIPSL's PID resets its integrator at the limit; here it is
the 421.5 non-windup PI.  Compared with OpenIPSL `PSSE.ES.AC7B` (not
marked verified; `cases/openipsl_esac7b`).

**PIDGOV** (PSS/E PIDGOV; graph): Rperm·(Pref − Pe or gate) times
1/(1 + s·Treg), minus Δω → PI (Kp, Ki) and Kd·s/(1 + s·Ta) → lags Ta →
gate servo (x − g)/Tb with rate [Velmin, Velmax] and non-windup position
[Gmin, Gmax] → 3-segment gate-power curve (G0, 0), (G1, P1), (G2, P2),
(1, P3) → water column (1 − s·Tz)/(1 + s·Tz/2), Tz = Atw·Tw →
Pm − Dturb·Δω.  Compared only with PowerSimulationsDynamics.jl (test 58:
PSD does not publish PSS/E results for PIDGOV; `cases/psd_pidgov`).  PSD
delivers the torque Pm/ω.

**IEEEG1** (PSS/E IEEEG1): K(1 + s·T2)/(1 + s·T1) of Δω, servo 1/T3 with
rate [UC, UO] and non-windup position [PMIN, PMAX], lags T4…T7,
Pm = K1·y4 + K3·y5 + K5·y6 + K7·y7.  Two implementations with the same
equations: the hand-written one (`options.ieeeg1_engine` = `native`, the
default) and its graph (`graph`), equal on the WECC 179 trajectories
(`test_ieeeg1.cpp`).

**TGOV5** (PSS/E TGOV5, IEEE PES-TR1 2013 Fig. 2-10; graph): the IEEEG1
turbine with steam flow ms = lag T4 of x·PT; boiler CB·PD' =
fuel − ms, PT = PD − ms²·(C1 − K9·PD); coordinated control: Desired
MW = Pref − B·Δω, Po = integrator K14 with rate [RMIN, RMAX] and limits
[LMIN, LMAX] of Desired MW − (C2 + K12·PSP·Po)·band(PE) −
KMW·Pe/(1 + s·TMW) − KL·Po; pressure PSP = K13·Pref + C3, PE = PSP − PT
(deadband ±ΔPE only towards the coordinated correction); pressure
controller KI(1 + s·TI)(1 + s·TR)/(s(1 + s·TR1)) = (1 + s·TR)/(1 + s·TR1)
followed by the non-windup PI KI·TI + KI/s in [CMIN, CMAX]; fuel
(control + K11·Desired MW + K10·ms)·e^(−s·TD)/((1 + s·TF)(1 + s·TW)).
Pref = "MW demand" (a `reference_change` with `ref` = `pref` moves it).
Differences and assumptions:

- **delay TD**: Padé 2/2 (1 − s·TD/2 + s²·TD²/12)/(1 + s·TD/2 +
  s²·TD²/12), exact in gain, good phase up to ω·TD ≈ 3; TD = 0 cancels it
  exactly (order 0, no s²·0 terms).  Warning if TD > 1/5 of the simulated
  window.  An exact delay would be an engine core feature (future).  In
  the CTA (TD = 5 s, TF = 140 s) the fuel dynamics are below
  1/(2π·TF) ≈ 1 mHz: ω·TD ≈ 0.03.
- **Δf** of the bias B is the machine's Δω.
- **steady state**: it is closed by the boiler (PT0 = PSP0, the pressure
  PI at rest); it is solved by the graph engine's steady-state Newton.
  With K13·KL ≠ 0, PT0 is a root of PT² − (C3 + K13·KMW·Pe0)·PT −
  K13·KL·ms0 = 0: with K13·KL > 0 there is exactly one positive root
  (product of roots −K13·KL·ms0 < 0); K13·KL < 0 is rejected (two
  possible positive roots); LMIN ≥ 0 ensures Po0 > 0, i.e. PT0 > 0
  (Po0 = ms0/PT0).  KI > 0 and K14 > 0 are mandatory (without them PT0 or
  Po0 are undetermined); TR > 0 requires TR1 > 0.
- **second output** (K2, K4, K6, K8, low-pressure shaft): not supported
  (warning, that power is discarded), as in IEEEG1.

### Validation labels

Each model in the registry (`schema/registry.json`, field `validation`)
states what it was validated against:

| label | meaning | models |
|---|---|---|
| `pss_e-verified` | PSS/E trajectories (results published by PowerSimulationsDynamics) | GENCLS, GENROU, SEXS, CSVGN1, HYGOV, IEEEST, PSS2A/PSS2B |
| `openipsl-verified` | OpenIPSL model marked `VerifiedModel` (verified against PSS/E), run in OpenModelica | ESST4B, GGOV1 |
| `openipsl-unverified` | OpenIPSL model without that mark | ESAC7B |
| `psd-only` | only the PowerSimulationsDynamics simulation (no PSS/E results) | PIDGOV |
| `andes` | ANDES 2.0 | REGC_A, IEEEG1, EXP_LOAD, CIM5 |
| `reduction-only` | only the exact reduction to another validated model (no comparison with published plots) | TGOV5 (reduction to IEEEG1; the comparison with the CTA plots is pending: `cases/cen_cta_tgov5`) |
| (empty) | no external reference yet | GENSAL, SIXTH, IEEET1, TGOV1, STAB1, … |

**`reference_change` event**: moves the reference of a controller of a
`generator`: `ref` = `vref` (the exciter's) or `pref` (the speed
governor's: Pref of TGOV1 / IEEEG1, nref of HYGOV; that of a REEC without
plant control), `ref` (Vref or Qref of a REPC_A, depending on `refflag`)
or `plant_pref` (Plant_pref of a REPC_A), a new `value` (`mode` =
`absolute`, the default) or a step on the current one (`mode` = `delta`)
[p.u.].  It serves graph and native devices; a generator without a
controller with that reference is a build error (`--check` reports it),
never an event that does nothing.

**REGC_A** (converter-grid interface of renewables, WECC REMTF 2014;
EPRI 3002006525, 2015): controlled current source, without machine or PLL
(the current aligns with the terminal voltage, as in the WECC phasor
model).  States `<gen>.ip`, `<gen>.iq` (delay `tg`, with ramp limits
`rrpwr` upwards on Ip and `iqrmin`/`iqrmax` on Iq) and `<gen>.vf`
(LVPL filter `tfltr`).  Outputs: Ip·G(|V|) (G = 0 below `lvpnt0`, linear
up to 1 at `lvpnt1`) and Iq − `khv`·max(|V| − `volim`, 0) bounded by
`iolim`; S = |V|·(Ip + jIq) in p.u. of `mbase` (Iq > 0 injects reactive
power).  LVPL (`lvplsw` = 1): non-windup upper limit of the Ip state (as
in PSS/E and ANDES), 0 below `zerox`, linear up to `lvpl1` at `brkpt`, no
limit above `brkpt`; at the limit Ip follows it and leaves it when the
free delay falls below it or the limit rises faster than `rrpwr`.
`rrpwr`, `iqrmax` and `iqrmin` limit dI/dt in p.u./s (WECC
specification, `rate_convention: "wecc"`, the default); with `"andes"`
they limit Tg·dI/dt as ANDES REGCA1 does (see
`cases/andes_ieee14_regca/README.md`).  `options.converter_rate_convention`
sets the case default; the record's value prevails.  Each breakpoint is a
mode with its zero crossing (10 roots, no hysteresis).  Validated against
ANDES 2.0.0 (IEEE 14, fault at the converter bus): maximum error 2e-3 p.u.
in |V|, Ip and Vf.  Without an electrical controller (REEC_A/B) the
commands stay at their initial value; `accel` (PSS/E network solution
factor) is accepted and ignored (warning).  A generator with REGC_A
admits no exciter or governor.

**REEC_A** (electrical control of a REGC_A, WECC REMTF 2014; EPRI
3002006525): `generator` of the converter; flags 0/1 (pflag = 1 not
supported); Vref0 = 0 = the initial Vf.  `tpfilt` (0.02 s) filters Pref
with the dPmin/dPmax ramp limit; `rate_convention` "wecc" (the default,
dPref/dt) or "andes" (tpfilt·dPref/dt, as ANDES).  `t_track` (3e-5 s;
1e-6 s for strict-tolerance studies): tracking of the PI limits
(docs/model-blocks.md, `pi_vl`).  Thld/Thld2/Iqfrz are accepted with a
warning (`options.reec_thld: "error"` rejects them).  Validated against
OpenIPSL (`cases/openipsl_reeca1/README.md`, `openipsl-unverified`).

**REEC_B** (`reecb_array`, PSS/E REECB1): REEC_A without VDL1/VDL2,
Vref1, Thld/Thld2/Iqfrz or pflag; Iqinj is always added (also outside the
dip).  Only one electrical control (REEC_A or REEC_B) per converter.
Validated against OpenIPSL REECB1 (`cases/openipsl_reecb1/README.md`,
`openipsl-unverified`).

**REPC_A** (`repca_array`, PSS/E REPCA1): plant control of one or several
REEC_A / REEC_B (`reec`; empty = those of the generator itself; a REEC
with two REPCs is an error, in another island a warning).  It measures V
and the frequency of `busr` (by default the generator's bus) and the
power and current of the line `line` at its end `line_end` (by default
`bus_a`); `busr` ≠ `line_end` warns (`topology.measurement`).  Flags
`vcflag` (1: line drop compensation rc + j·xc; 0: droop kc), `refflag`
(1: V control; 0: Q control), `fflag` (1: P and frequency control).
`vref` = 0 (the default) resolves Vref at initialization; a value ≠ 0
must lie within the deadband [dbd1, dbd2] of the initial compensated
voltage (otherwise, an initialization error).  `reference_change` with
`ref` = `ref` (Vref or Qref) or `plant_pref`.  Validated against OpenIPSL
(`cases/openipsl_repca1/README.md`) and ANDES
(`cases/andes_ieee14_regca/README.md`), `openipsl-unverified`;
differences in docs/model-blocks.md.

**Exponential load** (`exp_load_array`; IEEE Task Force on Load
Representation, IEEE Trans. PWRS 10(3), 1995): P = P0 (V/V0)^`np`·F(`kpf`,
Δf), Q = Q0 (V/V0)^`nq`·F(`kqf`, Δf), with F = 1 + k·Δf
(`frequency_form: "linear"`, the default, PowerFactory) or (1 + Δf)^k
(`"power"`, PSAT/ANDES).  Δf is the bus frequency deviation (washout of
the angle, `tf` = 0.02 s, the formula of `bus_frequency.hpp`; only if
`kpf` or `kqf` ≠ 0), read from the bus's shared meter (see below).  Below
`vlow` (0.7) the load is constant impedance (its value at `vlow`; the
switch is a root).  It replaces the demand's model: a demand has at most
one `zip_load` or one `exp_load`.  Validated against ANDES 2.0.0 FLoad
(`cases/andes_ieee14_fload`).

**Static var compensator** (`csvgn1_array`, PSS/E CSVGN1): capacitor bank
`cbase` [Mvar] in parallel with a thyristor-controlled reactor of `mbase`
[Mvar], on the power-flow generator (P = 0) that holds the bus voltage.
u = K(|V| − Vref); lead-lag (1 + sT1)(1 + sT2)/((1 + sT3)(1 + sT4)) with
its output bounded to [`vmin`, `vmax`] (the states keep integrating);
thyristor delay 1/(1 + sT5) bounded non-windup to [`rmin`/`mbase`, 1];
B = (`cbase` − R · `mbase`)/S_base and injection −j·B·V (Q = B·|V|²).  It
is initialized from the power-flow Q (R0, Vref = |V0| − R0/K).  Validated
against the PSS/E results of test 49 of PowerSimulationsDynamics
(`cases/psse_csvgn1`).

**Induction motor** (`cim5_array`, PSS/E CIM5; PSAT/ANDES Motor5, double
cage, or Motor3 without `r2`): it takes the active power of the demand,
in the network frame (states `<demand>.e1.re/.im`, `.e2.re/.im`,
`.slip`), V = E'' + (ra + j x'')·I, with the PSAT/ANDES cage equations and
2H·s' = Tm − Te.  Load torque Tm = T0·ω^`d`·(`c1` + `c2`ω + `c3`ω²),
normalized to Te at the initial slip (PSS/E uses `d`; PSAT/ANDES
`c1..c3`, in ANDES with `c2 = c3`, because its code uses c2·s²).  The
initial slip brings the power-flow P to the power-flow |V| (below the
critical slip; if none exists, an error); the Q difference remains as a
constant shunt (as in PSS/E).  `mbase` absent or 0: `pmult`·MW.  A long
fault stalls it (s → 1, no trip: `vi ti tb` are not modeled).  Locked
rotor: if the load torque remains > 0 at standstill (`d` = 0, `c1` > 0),
the rotor stays stopped at ω = 0 (s' = 0) while Te < Tm(0+) and is
released when Te reaches it (two zero-crossing roots; no numerical
oscillation at s = 1).  Validated against ANDES Motor5
(`cases/andes_ieee14_motor`, recovery and stalling; |V|, slip and machine
speeds within 1e-4).

PSS input signal code (`ics`, PSS/E): 1 speed deviation, 3 electrical
power, 4 accelerating power; 2, 5 and 6 not yet.

**Bus frequency** (block-diagram sources): `bus.f` = 1 + Δf and `bus.df`
= Δf [p.u.], both with `param` = the washout constant T_f.
Δf = wrap(θ − x)/(T_f ω_b), T_f x' = wrap(θ − x), θ = atan2(Vi, Vr)
(PSS/E FRQDET, ANDES BusFreq).  A single `bus_frequency` device per (bus,
T_f[, T_w]), created on first use and shared by everything that reads that
measurement (blocks, exponential loads); its state is
`bus_f.<barra>.tf<T_f>.theta` (and `….df` with the optional delay T_w).  A
PSS frequency input (ICON 2) in a block diagram reads `bus.df`.  The
protection meters (`frequency_meter_array`) are native devices (they add
ROCOF), with the same formula from `bus_frequency.hpp`.

**Measured bus** (`bus.*` sources): `bus.v` = |V|, `bus.vr` / `bus.vi` =
the bus unknowns, and `bus.f` / `bus.df` measure by default the bus of the
linked device.  With `SignalDecl::bus` = a record field (e.g. `busr` of a
plant control) they measure the bus with that uid (0: its own); a uid that
is not a bus of the case is an error that names the input.  The Jacobian
carries the derivatives with respect to that bus's unknowns
(`test_block_bus_scope.cpp`).

**System base** (source `system.sbase`): the system MVA base
(`options.s_base` of the network), constant like `machine.mbase` /
`converter.mbase`; with them a graph converts the `bus.*` / `branch.*`
measurements (system base) to the base of its device.

**Measured branch** (`branch.*` sources): `branch.p` / `branch.q` = P / Q
entering the line at one end and `branch.ir` / `branch.ii` = the current
entering through it [p.u., system base], with `SignalDecl::
branch` = a field with the line's uid and `SignalDecl::bus` = the bus at
that end (empty or 0: the `bus_a` end).  gtopt π model with tap and phase
shift (`acpf::branch_blocks`); an open line gives 0.  The Jacobian carries
the derivatives with respect to the two end buses
(`test_block_branch_scope.cpp`).  Unknown uid or a bus that is not an end
of the line: an error that names the input.

**Plant control** (`init_fallback` slots): a `slot.*` input with
`init_fallback` (Pref / Qext of a REEC) is an `init` input as long as no
producer drives it, as today.  A producer (role `plant_control`, e.g.
REPC_A) takes it if the producer's record names the consumer
(`GraphDecl::fanout`: uids; empty: those of the same generator); then the
consumer still resolves its value at initialization and the producer is
initialized to that value.  Sharing (`share`): "equal" (the default, the
PSS/E per-unit copy: all read the output; if their values differ it is an
initialization error that names them) or "init" (consumer k reads
output · v_k / mean(v), the producer starts from the mean).  Two
producers on the same input: a build error that names both
(`test_block_fanout.cpp`).  The `pref` and `qext` inputs of REEC_A and
REEC_B are `slot.plant_control.pref` / `slot.plant_control.qext` slots
with `init_fallback`: without a REPC they are resolved at initialization
and accept `reference_change` as before (bit-for-bit identical).

**Infinite bus: two meanings of H = 0.**  In gtopt-dynamics a GENCLS with
`h = 0` is an infinite bus at the terminal: the bus voltage stays at its
power-flow value and `xdp` is not used.  In PSS/E, GENCLS with H = 0 is a
constant-magnitude, constant-angle EMF (infinite inertia) behind ZSORCE
(`ra` + j`xdp`), so the terminal voltage does move with the current.  For
that meaning: `"infinite_inertia": true` (Δω ≡ 0, δ fixed, `h` not used).
The PSS/E importers set it for H = 0, and the validator warns
(`semantics.infinite_bus`) when an `h = 0` comes with a source impedance.
In `cases/psse_csvgn1` using the infinite bus at the terminal leaves an
error of 8.6e-3 p.u. against PSS/E; with the EMF behind ZSORCE, 1.9e-6.

## Comparison with other simulators

The swing equation (`swing` of each machine) differs between tools, and a
comparison of frequency trajectories must use in gtopt-dynamics the same
form as the reference tool:

| `swing` form | Equation | Tool |
|---------------|----------|-------------|
| `pss_e` (default) | 2H Δω' = (Pm − D·Δω)/(1+Δω) − Te | PSS/E (GENCLS/GENROU/GENSAL) |
| `torque` | 2H Δω' = Pm/(1+Δω) − Pe − D·Δω | PowerFactory RMS, TOPS |
| `power` | 2H Δω' = Pm − Pe − D·Δω | ANDES 2.0 (GENROU: M ω' = τm − τe, τm constant, τe = Pe), PSAT |

The three agree as long as the frequency stays close to nominal; with a
sustained frequency drop they separate on the order of Δω·Pm: in the
`andes_ieee14_fload` case (−1.8 % at 5 s) the `pss_e` form gives speeds
1.6e-3 p.u. different from ANDES and the `power` form agrees within 6e-7.
In WECC 179 (0.1 s fault, 29 GENROU without controls) the common frequency
rises ~1e-3 p.u. after the fault and the `pss_e` form drifts 45 mrad away
from ANDES and PSD (which agree with each other within 0.9 mrad); with
`power` it stays within 0.3 mrad (`cases/andes_wecc179`).  To avoid
editing each record, `options.swing` sets the default form for all
machines of the case (a record's own `swing` takes precedence).  Other
conventions to match: the REGC_A ramp limit (`rate_convention`), the bus
frequency measurement model (ANDES `BusFreq` adds a delay `Tf` before the
washout) and the representation of loads (ANDES converts PQ loads to
constant impedance, `PQ.pq2z = 1`).

## Decisions (December 2026)

- **SEXS**: `ta_tb` = TA/TB (the PSS/E CON).  The design note
  (`state-of-the-art.md` §5.3) said `tb_ta`: it was an erratum.
  `pf2gtopt` converts a PowerFactory `Ta` into `ta_tb = Ta/Tb` and records
  it in `provenance_array`.
- **STAB1**: moves to the PSS/E CONs (`k_t`, `t1_t3`, `t2_t4`); the
  Kundur case was migrated.
- **GENROU / GENSAL**: PSS/E assumes X''q = X''d; a different `xqpp` in
  the source is reported in `notes`, not written.
- Tagged form (`sync_machine_array` + `model`, `exciter_array` +
  `params`) of the first `pf2gtopt`: discarded in favour of one array per
  model (flat contracts, `.dyr` 1:1).
