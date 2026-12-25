English | [Español](model-blocks.es.md)

# F5 models as standard block graphs

Declaration of each pending model as a block graph for the
`ModelKind` + `BlockDiagramDae` interface.
Parameter names = `docs/dyn-json.md` (PSS/E CONs in lowercase).
References: IEEE Std 421.5-2016 (exciters and PSS), PSS/E Model
Library (HYGOV, IEEEG1, IEEEST), WECC "Solar PV Power Plant Dynamic
Modeling Guide" (2014) and "WECC Second Generation Wind Turbine Models"
(2014) for REGC_A, REEC_A, REPC_A.

Notation: `Lag(K,T)` = K/(1+sT); `LeadLag(Tc,Tb)` = (1+sTc)/(1+sTb);
`Washout(K,T)` = sK/(1+sT); `NWLag` = lag with non-windup limits
(421.5 §E.5); `Int` = integrator; `Clamp` = output limit (windup);
`→` edge.  T = 0 in a lag/lead-lag = algebraic block (bypass).

## Blocks missing from the approved vocabulary

| Block | Use | Why the existing ones are not enough |
|---|---|---|
| `MaxGate` / `MinGate` (HV/LV gate) | ESST1A (UEL/OEL, VOS), ESST4B (VM vs VG·Vref) | selection by max/min of two signals, root at the crossing |
| `Product` / `Divide` / `Sqrt` (algebraic function) | ESST1A/ESST4B (VT·VRMAX, VB·VM), HYGOV (q/g, h = (q/g)²), REGC (P/V) | 2-input algebraic nonlinearity |
| `VarClamp` (limits as inputs) | ESST1A Efd ∈ [VT·VRMIN, VT·VRMAX − KC·IFD]; REGC Ipmax/Iqmax limits from REEC | `OutputClamp` has constant limits |
| `RateLimiter` | REGC_A (rrpwr, Iqrmax/Iqrmin), REPC_A | dI/dt limit of a signal |
| `RateLimitedIntegrator` (rate + position, non-windup) | IEEEG1 (UO, UC, PMAX, PMIN), HYGOV (VELM, GMAX, GMIN) | integrator whose input is limited (rate) and whose output is non-windup |
| `NWPI` (PI with non-windup limits) | ESST4B (KPR+KIR/s, KPM+KIM/s), REEC/REPC | the non-windup PI form of 421.5 §E.7 is not `NonWindupLag` |
| `exciter_field_vl` (rotating exciter with a variable limit) | ESAC7B, ESAC8B (VE ≤ (VFEMAX − KD·IFD)/(KE + SE(VE)), VE ≥ VEMIN) | `exciter_field` with non-windup limits: the upper one is a signal (2nd input, clipped to [`lim_min`, `lim_max`]); at a limit VE = the exact limit (algebraic equation, mode change by root; it is released by the sign of the derivative a free VE would have); if the signal falls below VEMIN, VEMIN wins (warning once) |
| `init_state` / `init_from` (BlockDecl) | GGOV1 (integrator of the load limiter outside the initialization path) | initial state of an integrator / PI that the gate does not select at t = 0: a value, or the initial output of another block plus that value |
| `const` input with `param` | GGOV1 (Wfnl, Ldref, Aset, 1) | constant: a field or a number (without `param`: 0) |
| `saturation` (exciter SE) | ESAC7B (VFE = (KE + SE(VE))·VE + KD·IFD) | generic SE(x): quadratic through (E1, SE1), (E2, SE2) (IEEE 421.5 / PSS/E) or exponential `sat_a`·e^(`sat_b`·x); previously it existed only inside `exciter_field` |
| `rectifier_efd` (EFD = VE·FEX(IN), IN = c/VE) | ESAC7B (c = KC·IFD); ESAC8B and the AC1A-type ones will reuse it | 2 inputs (VE, c); backward initialization in closed form per segment (like OpenIPSL's `invFEX`) with a check of the segment; EFD0 ≤ 0 with c > 0, or no consistent segment (IN ≥ 1), is an initialization error that names the device |
| `machine.mbase` input | GGOV1 (Trate: scales turbine MW ↔ machine base) | machine base MVA as a constant |
| `system.sbase` input | REPC_A (the `bus.*` / `branch.*` measurements on the system base to the base of its converter, × sbase/mbase) | system base MVA (`options.s_base`) as a constant |
| `GraphDecl::init_finish` (final initialization step) | REPC_A (a Vref ≠ 0 inside the dead band of the solved one) | optional function of the record and of a view of the initial point (`GraphInitView`: block outputs and `init` inputs by id), called after the steady state (backward/forward or Newton); it can check the record against that point (initialization error that names the device) and move a declared `init` input (endpoint `"init"`; never a state, a block output, a measurement or a driven slot).  Afterwards the residual of the device is evaluated: above 1e-10 it is an initialization error that names the graph and the step (never a silent off-steady-state start).  Prefer backward initialization: use it only for a rule that the steady state cannot express (`test_block_init_finish.cpp`) |
| derivative branch in the initialization | PID of PIDGOV, Kdgov of GGOV1 | a washout (or washout_ff, after gains) is 0 in steady state: in a sum it is treated as a branch known to be zero and is solved forward after the main path |
| several linear branches in a sum (initialization) | IEEEG1 and TGOV5 (Pm = K1·y4 + K3·y5 + K5·y6 + K7·y7, all from the same chain of lags) | if all the inputs of a sum that lead to an initialization input are chains that are linear in steady state (gain, `gain_inv`, lag, lead-lag, limiter) from one block R: G = Σ ± gain of each chain, added in the order of the sum's ports; R is solved backward with target/G and the chains forward; a limiter in the chain must remain inactive (otherwise, error) |
| steady-state Newton (fallback initialization) | TGOV5 (the steady state is closed through the boiler: PT0 = PSP0) | only where backward initialization fails: unknowns = those of the graph + its `init` inputs; equations = its rows with z' = 0 and the modes at their initial value + Pm/Efd = machine value; start = what the backward/forward pass solved, otherwise 1 p.u. (the `init` input starts from the machine value of the output that corresponds to it); Jacobian by differences; every limit inactive at the solution and no mode changes (otherwise, error); one `info` message per device with iterations and residual |
| `limit_overshoot` of the new blocks | `exciter_field_vl`, `pi`, `rectifier_fex`, `rectifier_efd` | VE against [VEMIN, clip(in2)] (the variable limit); the PI against its output kp·in + x (the integrator may be outside the limits with the output free); FEX (and EFD/VE) in [0, 1] |
| `LeadLag2` (2nd order) | IEEEST (1+A5s+A6s²)/((1+A1s+A2s²)(1+A3s+A4s²)) | avoids factoring polynomials (A2, A4 may give complex roots) |
| `Deadband` | REEC_A (dbd1, dbd2), REPC_A (dbd), IEEEG1 optional | discontinuous, roots at ±db; with lo = hi (no band, e.g. dbd1 = dbd2 = 0) out = in − lo without modes or roots (the two roots would coincide at one point and the mode could stay at 0 with the input outside) |
| `Piecewise` (linear table) | ESST4B/ESST1A F_EX(I_N) (421.5 §D.3), REGC LVPL, REEC VDL1/VDL2 | tabulated / piecewise nonlinear function |
| `Switch` (selector by flag or condition) | PSS (VCU/VCL cutoff), REEC (Pflag, Qflag, PQflag), REGC (Lvplsw) | discrete switching with a root |
| `FreezeIntegrator` | REEC_A / REPC_A (freeze states during Vdip) | integrator with a frozen mode |
| `pi_vl` (non-windup PI, limits as signals, freezable) | REEC_A/B (PIQ: kqp, kqi in [vmin, vmax]; PIV: kvp, kvi in [Iqmin, Iqmax]), frozen during Vdip | the 421.5 §E.7 PI of `pi` (clipping of the output kp·in + x and holding of the integrator) with the lower limit on in2, the upper one on in3 (signals, like `var_clamp`) and freezing on in4 (in4 > `thr`, 0.5 by default: x' = 0); 4 roots; the output stays free (only the state is frozen), as in PSS/E. Held at a limit, the state tracks it with the constant `t_track` (3e-5 s by default): x' = min(ki·in, max(0, (hi − v)/t_track)) at the upper one (symmetric at the lower one), v = kp·in + x, so that the output slides along the limit when kp·in decreases (the Filippov sliding of the non-windup PI, x = hi − kp·in); it leaves the limit when tracking would exceed the free rate (root hi − v = ki·in·t_track) or when ki·in changes sign; a mode update (at any event) keeps the hold while v is within that slack, the same as the root.  `exit_hyst` h (0 by default, the previous behavior): the exit from tracking happens at (1 + h)·ki·\|in\|·t_track inside the limit and re-entry stays at the limit, a gap of h·ki·\|in\|·t_track against chattering of the two roots in a stiff sliding (x' = ki·in as when free in that strip; the output stays at the limit until it exits, deviation ≤ (1 + h)·ki·\|in\|·t_track). It is PSS/E's discrete hold with t_track → 0; OpenIPSL (`PIwithVariableLimiter`) instead reduces the outward rate to zero in a band T_aw·\|ki·in\| beyond the limit (T_aw = 1e-4 s; the output stays above the limit) and ANDES uses PITrackAW. `t_track = 0`: only the event-based hold (previous behavior; with kp > 0 and the input decreasing at the limit, the re-entry is lost and the state integrates beyond it) |
| `lag_freeze` (freezable lag) | REEC_A/B (Tiq of Qext/V, Pord with Pmin/Pmax) | T x' = k·in − x except with in2 > `thr` (x' = 0); optional static non-windup limits (`NonWindup`); the dPmin/dPmax rate of Pref goes in a `rate_limiter` in front |
| `sqrt` with `eps` (root with hysteresis at zero) | REEC_A/B: the circle √(Imax² − I²) of both priorities (`eps` = 1e-12 p.u.²) | out = √max(in, 0) with `eps` = 0 (by default, no roots, identical to before); with `eps` > 0 out = 0 (mode 0, no dependence on in) until in rises above `eps` (root; the output jumps from 0 to √eps) and √in (mode 1) until in drops below eps/2 (root; jump from √(eps/2) to 0). Model deviation ≤ √eps (1e-6 p.u.), only while in < eps. Reason: with the priority command above Imax the argument is 0 except for rounding (±1 ulp ≈ 2e-16, Newton solves Iqcmd down to the last bit) and √ amplifies it to ~1e-8 p.u. in an algebraic unknown: with atol 1e-9 Newton does not converge and the step drops to h_min (OpenIPSL REECA1 CurrentLimitQ at 2.0475 s); when leaving the circle the argument grows like t − t0 and √ gives an unbounded derivative. The exit at eps/2 (and not at 0) because the argument returns exactly to 0 when the command is clipped again, with no crossing to detect |
| `Fex` | 421.5 rectifier (F_EX = f(KC·IFD/VE)) | particular case of `Piecewise` with 3 analytic segments; can be `Piecewise` |

The machine inputs (VT, IT, IFD, ω, Pe, Pm) are ports of the machine
model; the PSS ICONs (`ics`) select the input signal.

### What is missing besides the blocks (kernel interface)

Reviewed against `block_graph.hpp` / `block_diagram_dae.cpp`: no pending F5 model can be declared
complete with the current kernels (sum, gain, gain_inv, lag, lead_lag,
washout, exciter_field, limiter).  Besides the vocabulary in the table:

| Missing | Kernel / endpoint | Models |
|---|---|---|
| Pure integrator (x' = k·in, with non-windup limits) | kernel `integrator` | HYGOV (turbine q), IEEEG1, REEC/REPC (PI) |
| Pe, Pacc = Pm − Pe | endpoint `machine.pe`, `machine.pm` as a source | IEEEST/PSS1A (`ics` 3, 4), PSS2A (`ics2` = Pe) |
| IFD (field current) | endpoint `machine.ifd` | ESST1A (klr, kc), ESST4B (kc) |
| Phasor IT (complex Vt, It) | endpoints `machine.vt_re/im`, `machine.it_re/im` | ESST4B (VE), REPC_A (measured Q) |
| Bus frequency | endpoint `bus.f` | IEEEST/PSS1A `ics` 2, PSS2A, REPC_A |
| Input selection by ICON | `Switch` or choice in the declaration | IEEEST, PSS1A, PSS2A |

### Signal sources: machine and converter (`signal_source.hpp`)

An endpoint is `<ámbito>.<señal>`; the scope names a `SignalSource`,
the device the graph is attached to according to `GraphDecl::target`
(`"machine"` by default; `"converter"` for REEC, role
`converter_control`).  A graph only uses endpoints of its target
(checked by `graph_ok` at compile time).

| Scope | Sources | Sinks |
|---|---|---|
| `machine` | `vt`, `vt_re`, `vt_im`, `dw`, `pe`, `pm`, `pacc`, `ifd`, `it_re`, `it_im`, `qe`, `id`, `iq` | `efd`, `pm` |
| `converter` (REGC_A) | `vt`, `vt_re`, `vt_im`, `vf`, `ip`, `iq`, `ip_out`, `iq_out`, `pe`, `qe` | `ipcmd`, `iqcmd` |

All in p.u. on the machine / converter base (`mbase`).  A sink accepts
a single driver (a second graph on the same `converter.iqcmd` is a
construction error).  The scope is everything before the last dot, so
remote measurements (REPC_A: P/Q of the branch at the point of
connection, V/f of a remote bus) come in later as `branch.<uid>.p` /
`bus.<uid>.v` without changing the interface: another `SignalSource`
per scope.  The distribution of a plant setpoint to several converters
uses slot signals (one output, any number of inputs); grouping by plant
instead of by generator comes with REPC_A.

With only the current kernels, IEEEST/PSS1A with `ics` = 1 and a
degenerate `LeadLag2` filter (a1..a6 = 0) would fit, but a `GraphDecl`
must cover all the valid data of the model: the vocabulary is awaited
instead of declaring particular cases.

## Exciters

### ESST1A (421.5 §7.1)
- Input: `Lag(1,tr)` of VT → Vc.
- `Sum`: Vref − Vc + VS(PSS, if `vos`=1) [+ VUEL if `uel`=1] − VF.
- `Clamp(vimin, vimax)` → `LeadLag(tc,tb)` → `LeadLag(tc1,tb1)`.
- `NWLag(ka, ta; vamin, vamax)` → VA.
- `MaxGate`(VA, VUEL) if `uel`=2 (UEL at the HV gate); `vos`=2 adds VS
  after the regulator.
- `Sum`: − klr·max(0, IFD − ilr) (`Product` + `MaxGate` with 0).
- `VarClamp`: Efd ∈ [VT·vrmin, VT·vrmax − kc·IFD] (`Product`).
- Feedback: `Washout(kf, tf)` of Efd → VF.

### ESST4B (421.5 §7.4) — implemented (`esst4b_graph`)
- `Lag(1,tr)` of VT → Vc; `Sum` Vref − Vc + VS.
- `pi(kpr, kir; vrmin, vrmax)` → `Lag(1, ta)` (without limits, like
  OpenIPSL's `VA`) → VA.
- `Sum` VA − kg·Efd → `pi(kpm, kim; vmmin, vmmax)` → VM.
- VE = |kp·e^(jθp)·VT + j(ki + kp·e^(jθp)·xl)·IT|: eight `gain`, two
  `sum`, two `product` and `sqrt` on `machine.vt_re/im`,
  `machine.it_re/im`.
- I_N = kc·IFD/VE (`divide`) → `rectifier_fex`(I_N) → VB = VE·FEX,
  `limiter(·, vbmax)`.
- Efd = VB·VM (`product`), into a `sum` with state (breaks the
  algebraic loop of kg·Efd).

### IEEET1 / SEXS (already implemented, for the same vocabulary)
- SEXS: `LeadLag(ta_tb·tb, tb)` → `NWLag(k, te; emin, emax)`.
- IEEET1: `Lag(1,tr)`, `NWLag(ka, ta; vrmin, vrmax)`, exciter `Int`
  with `Saturation` (quadratic or exponential), `Washout(kf, tf)`.

### Limitadores OEL2C / UEL1 / UEL2C / SCL1C (421.5-2016) — implementados
- Grafos `oel2c_graph`, `uel1_graph`, `uel2c_graph`, `scl1c_graph`;
  bloques nuevos `power` (x^k) y `timer` (tiempo sobre umbral, con raíz).
- Salidas `voel`/`vuel`/`vscl` (punto de suma, ganancia por `position`)
  y `voel_g`/`vuel_g` (compuerta, ±10⁴ si no es la posición 2).
- Cada excitatriz: 3 puertos `+` extra en su sumador de error y
  `max_gate` (`uel_hv`) + `min_gate` (`oel_lv`) tras el bloque del
  regulador; tabla en [`limitadores-excitacion.md`](limitadores-excitacion.md).

## Gobernadores

### HYGOV (PSS/E)
- `Sum`: e = nref − Δω − r_perm·c.
- `Lag(1, tf)` → transient droop regulator
  (1 + s·tr)/(r_temp·tr·s) = `Gain(1/r_temp)` + `RateLimitedIntegrator`
  (1/(r_temp·tr); rate `velm`, position `gmin`, `gmax`) → c.
- `Lag(1, tg)` of c → g (gate position).
- Turbine: h = (q/g)² (`Divide`, `Product`); `Int`: dq/dt = (1 − h)/tw.
- Pm = at·h·(q − qnl) − dturb·g·Δω (`Product`, `Sum`).

### IEEEG1 (PSS/E)
- Δω → `LeadLag(t2, t1)`·k → `Sum` with Pref.
- `Gain(1/t3)` → `RateLimitedIntegrator(uc, uo; pmin, pmax)` → valve
  position.
- 4 stages `Lag(1, t4)`, `Lag(1, t5)`, `Lag(1, t6)`, `Lag(1, t7)` in
  cascade; Pm_HP = Σ k1,k3,k5,k7 · stage output, Pm_LP = Σ k2,k4,k6,k8
  (`Gain` + `Sum`); `ibus2`/`im2` = second machine (cross-compound).

## Stabilizers

### IEEEST (PSS/E)
- Signal (`ics`: 1 ω, 3 Pe, 4 Pacc, ...) → `LeadLag2`(a1..a6) →
  `LeadLag(t1,t2)` → `LeadLag(t3,t4)` → `Washout(ks·t5, t6)` →
  `Clamp(lsmin, lsmax)` → `Switch` VCU/VCL: VS = 0 if VT ∉ [vcl, vcu]
  (vcu/vcl = 0 → no cutoff).

### PSS1A (421.5 §9.1)
- Signal → `Lag2`(a1, a2) = 1/(1+a1 s+a2 s²) (`LeadLag2` with
  numerator 1) → `LeadLag(t1,t2)` → `LeadLag(t3,t4)` →
  `Washout(ks·t5, t6)` → `Clamp(vstmin, vstmax)` → `Switch` VCU/VCL.

### PSS2A (421.5 §9.2)
- Input 1 (`ics1`): `Washout(1, tw1)` → `Washout(1, tw2)` →
  `Lag(1, t6)`.
- Input 2 (`ics2`): `Washout(1, tw3)` → `Washout(1, tw4)` →
  `Lag(ks2, t7)`.
- `Sum`(input 1 + ks3·input 2) → ramp-tracking filter:
  [`LeadLag(t8, t9)` followed by (m−1) × `Lag(1, t9)`] repeated n times
  (existing blocks only) → `Sum` − input 2 → `Gain(ks1)` →
  `LeadLag(t1,t2)` → `LeadLag(t3,t4)` → `Clamp(vstmin, vstmax)`.

## WECC IBR (2nd generation)

### REGC_A (converter)
- Ip_cmd → `RateLimiter(rrpwr)` (only when rising, recovery) →
  `Lag(1, tg)` → Ip; LVPL: `Piecewise`(Vt; zerox, brkpt, lvpl1) →
  `VarClamp` on Ip_cmd (if `lvplsw`).
- Iq_cmd → `RateLimiter` → `Lag(1, tg)` → Iq: `iqrmax` (up) only if
  Qgen0 > 0, `iqrmin` (down) only if Qgen0 < 0.
- Low voltage: `Piecewise`(Vt; lvpnt0, lvpnt1) multiplies Ip
  (`Product`).
- High voltage: additional reactive current
  `Gain(khv)·max(0, Vt − volim)` (`MaxGate` with 0).
- Vt `Lag(1, tfltr)` → filtered V; current injection into the network
  (current port, not a synchronous machine).

### REGC_B / REGC_C (convertidor fuente de tensión) — implementados (`RegcVsDae`, sin validar)
EPRI 3002027129, *Model User Guide for Generic Renewable Energy System
Models* (2023), §4.1, Fig. 4-2 (REGC_B) y 4-3 (REGC_C), Tabla 4-2.  Un
dispositivo `AdDevice` (Jacobiano exacto por diferenciación automática),
no un grafo: fuente E detrás de re + j·xe [p.u. en `mbase`].
- Marco: el ángulo de la tensión del terminal (REGC_B, `frame` =
  `terminal`, por omisión) o un PLL (REGC_B con `frame` = `pll`, como el
  REGCb de Dynawo; siempre en REGC_C): PI sobre Vq (`kppll` [rad/s/p.u.],
  `kipll` [rad/s²/p.u.]), ω limitada a [`wmin`, `wmax`] rad/s, congelado
  mientras Vf < `vdip`.  Dynawo da Kp/Ki del PLL en p.u. de ω: multiplicar
  por ω_nom.
- REGC_B: Ipcmd y Iqcmd → `Lag(tg)`; `rateflg` 1: rampa de potencia
  (Ipcmd·D, ÷D, D = max(Vf, 0,01)), 0: de corriente; rampa de subida
  `rrpwr`; Iq con `iqrmax` si Qgen0 > 0, `iqrmin` si Qgen0 < 0.
- REGC_C: sin Tg; las órdenes con rampas entran a dos PI internos (`kip`,
  `kii`) sobre el error con la corriente medida en el marco del PLL.
- Ed = Vtd + Ip·re + Iq·xe, Eq = Vtq − Iq·re + Ip·xe, cada uno con
  `Lag(te)` (convención de generador I = Ip − j·Iq).
- Límite `imax` con prioridad P o Q (`dqflag`); la entrada `block`
  (REEC_D) anula la corriente al instante.
- Señales: `vf`, `ip`, `iq`, `ip_out`, `iq_out`, `pe`, `qe`, `it_re`,
  `it_im` (scope `converter`).  Pruebas: `test/source/test_regc_vs.cpp`;
  caso `cases/dynawo_weccpv_vsource` (Dynawo 1.8.0).

### REEC_A (control eléctrico) — implementado (`reeca_graph`, `openipsl-unverified`)
Grafo de 53 bloques sobre la interfaz del convertidor (`converter.vt/pe/qe`
→ `converter.ipcmd/iqcmd`), según la estructura de OpenIPSL
`Electrical.Renewables.PSSE.ElectricalController.REECA1`; validado contra
los ocho tests SMIB de OpenIPSL (`cases/openipsl_reeca1/README.md`: hasta
1e-8 p.u. con tolerancia estricta sin control de tensión; el control de
tensión converge a OpenIPSL cuando `t_track` → 0).  Detalles propios:
- PIQ y PIV son `pi_vl` con `t_track` = `reeca.t_track` (3e-5 s por
  omisión; 0 = retención por eventos) y `exit_hyst` = `reeca.exit_hyst`
  (0 por omisión).  Con exit_hyst = 1 y t_track = 1e-6 s, tolerancia por
  omisión: VoltageControl 744 pasos / 49 raíces (3478 / 1808 sin
  histéresis), VoltageQControl 979 / 66 (2693 / 1096), VoltageControlP
  2810 / 1054 (3831 / 2049: la salida de seguimiento de la PIV sobre un
  Iqmax que sube tras el despeje; exit_hyst = 3 lo quita, 817 / 60, pero
  VoltageQControl empeora a 2.2e-3 p.u.; rtol 1e-7 también, 52 raíces;
  `cases/openipsl_reeca1/README.md`; `--log-level trace` registra cada
  cruce de un grafo de bloques: bloque, raíz local, t y modos previos);
  Vt 5.9e-4 / 2.4e-3 / 8.5e-4
  p.u., no better than 3e-5 s without hysteresis (2.1e-4 / 2.4e-3 /
  2.2e-4).  With exit_hyst = 1 at 3e-5 s: 2.1e-4 / 2.4e-3 / 1.9e-4 p.u.,
  780 / 733 / 935 steps; it does not change the choice of the default
  value.
- Vref0 = 0 selects the initial Vf when the graph is built (constant
  gain `vref0 == 0`, no switching at run time); 0 < Vref0 < 0.5 warns.
- dPmin/dPmax: `rate_convention` "wecc" (default: dPref/dt, WECC REMTF
  2014, EPRI 3002006525, PSS/E) or "andes" (tpfilt·dPref/dt, `LagRate`
  of ANDES REECA1); OpenIPSL limits (Psel − Pord) before 1/Tpord (not
  reproduced).  Filter `tpfilt` 0.02 s by default.
- Circle √(Imax² − I²) with `sqrt` `eps` = 1e-12 p.u.² in both
  priorities (see the `sqrt` with `eps` row).
- Thld/Thld2/Iqfrz: warning (OpenIPSL does not model them);
  `options.reec_thld: error` rejects them.  pflag = 1 (speed) is not
  supported.
- Why `t_track` = 3e-5 s by default: the PI output stays inside the
  limit by at most t_track·ki·|in|, so with strict tolerance the error
  against PSS/E's discrete hold (and against OpenIPSL, whose output
  stays above the limit) is linear in t_track.  With the default
  tolerance (the users' one), on the other hand, the integration error
  dominates: the worst case (VoltageControlP, due to the P-priority
  circle) stays at 2.4e-3 p.u. between 3e-4 and 1e-6 s, and the other
  two tests stay at 1.7e-4..5.2e-4 p.u. between 3e-5 and 1e-6 s.  With
  1e-6 s the sliding is stiff: the exit from the limit (tracking root
  versus free rate) goes in and out again and again (VoltageControl
  1808 roots and 3478 steps versus 49 and 736 with 3e-5 s), with no
  more rejected steps.  3e-5 s has the smallest worst case per test
  with the default tolerance (Vt 2.1e-4 / 2.4e-3 / 2.2e-4 p.u. versus
  1.7e-4 / 2.4e-3 / 5.2e-4 with 1e-5 s) at the same cost (736 / 768 /
  944 steps, 49 / 54 / 65 roots; 747 / 805 / 940 and 49 / 60 / 64 with
  1e-5 s).  With strict tolerance 3e-5 s stays at 1.5e-4..2.1e-4 p.u.
  (linear in t_track).
  Recommendation: 1e-6 s in studies at strict tolerance (`--rtol 1e-8
  --atol 1e-9`).  The figures are after the fix of the hold in the mode
  updates (an event of another block released the limit; before, 1e-6 s
  gave 5.5e-3 p.u. with the default tolerance).  Maximum
  error of Vt / Iq against OpenIPSL [p.u.] in the voltage-control
  tests of `cases/openipsl_reeca1`:

  | t_track [s] | tolerance | VoltageControl | VoltageControlP | VoltageQControl |
  |---|---|---|---|---|
  | 1e-3 | default | 5.5e-3 / 1.1e-2 | 5.0e-3 / 1.0e-2 | 4.9e-3 / 1.0e-2 |
  | 3e-4 | default | 1.7e-3 / 3.5e-3 | 2.4e-3 / 4.4e-3 | 1.9e-3 / 3.8e-3 |
  | 1e-4 | default | 5.4e-4 / 1.1e-3 | 2.4e-3 / 4.4e-3 | 6.6e-4 / 1.3e-3 |
  | 3e-5 | default | 2.1e-4 / 4.2e-4 | 2.4e-3 / 4.4e-3 | 2.2e-4 / 4.4e-4 |
  | 1e-5 | default | 1.7e-4 / 2.4e-4 | 2.4e-3 / 4.4e-3 | 5.2e-4 / 1.1e-3 |
  | 1e-6 | default | 1.7e-4 / 2.7e-4 | 2.4e-3 / 4.4e-3 | 2.7e-4 / 5.4e-4 |
  | 1e-3 | strict | 5.5e-3 / 1.1e-2 | 5.4e-3 / 1.1e-2 | 4.9e-3 / 1.0e-2 |
  | 1e-4 | strict | 5.6e-4 / 1.2e-3 | 5.0e-4 / 1.0e-3 | 6.7e-4 / 1.4e-3 |
  | 3e-5 | strict | 1.8e-4 / 3.6e-4 | 1.5e-4 / 3.1e-4 | 2.1e-4 / 4.3e-4 |
  | 1e-5 | strict | 6.4e-5 / 1.3e-4 | 5.3e-5 / 1.1e-4 | 9.8e-5 / 2.0e-4 |
  | 1e-6 | strict | 1.2e-5 / 2.5e-5 | 7.6e-6 / 1.5e-5 | 7.1e-5 / 1.4e-4 |

  The floor of VoltageQControl (7.1e-5 p.u. at 1e-6 s) is the
  T_aw = 1e-4 s of OpenIPSL's anti-windup, not gtopt's: with
  T_aw = 1e-6 s in the two OpenIPSL PIs it drops to 7.3e-6 p.u.
  (VoltageControl 6.2e-6, VoltageControlP 5.0e-6;
  `cases/openipsl_reeca1/README.md`).

  The other five tests (current limits, injection during the dip) do
  not change between 1e-4 and 1e-5 s (`cases/openipsl_reeca1/README.md`,
  with the default value 3e-5 s).

Design blocks (original vocabulary):
- Vt `Lag(1, trv)`; `Switch` Vdip (Vt < vdip or > vup → freezes,
  `FreezeIntegrator` in the PIs).
- Q: `Switch`(pfflag: fixed Q or pf), `Clamp(qmin, qmax)`, `Sum` − Qgen →
  `NWPI(kqp, kqi; vmin, vmax)` (vflag) → `NWPI(kvp, kvi; iqmin, iqmax)`;
  `Switch`(qflag) between loops.
- Dip injection: `Deadband(dbd1, dbd2)` of (Vref0 − V) → `Gain(kqv)` →
  `Clamp(iqll, iqhl)` → Iqinj (`Switch` during Vdip, `thld` hold).
- P: Pref `Lag(1, tpord)` with `RateLimiter(dpmin, dpmax)` and
  `Clamp(pmin, pmax)`; `Divide` by V → Ip_cmd.
- Current limit: `Piecewise` VDL1/VDL2 → Iqmax/Ipmax with
  `pqflag` priority (`Function` √(Imax² − I²)) → `VarClamp`.

### REEC_B (electrical control) — implemented (`reecb_graph`, `openipsl-unverified`)
45-block graph: the REEC_A one with the differences of REEC_B (WECC
REMTF 2014; PSS/E REECB1; the REECB1 of OpenIPSL, ANDES and
PowerSimulationsDynamics):
- no VDL1/VDL2: Q priority Iqmax = Imax, Ipmax = √(Imax² − Iqcmd²);
  P priority Ipmax = Imax, Iqmax = √(Imax² − Ipcmd²) (`sqrt` `eps` =
  1e-12 p.u.²);
- no Vref1: Vsel = vflag ? PIQ : PFsel (the Q reference used as the
  voltage reference, like PowerSimulationsDynamics'
  V_oc = Q_ext − V_t,flt);
- Iqinj = clip(Kqv·db(Vref0 − Vf), Iql1, Iqh1) is always added (without
  the dip switch nor Thld/Iqfrz); the dip still freezes PIQ, PIV, the
  Tiq lag and Pord;
- no PFLAG; `t_track`, `tpfilt` and `rate_convention` as in REEC_A.

Validation (`cases/openipsl_reecb1/README.md`): REGCA1 + REECB1
(OpenIPSL's `PV`) on the network of the OpenIPSL REECA1 tests with
their eight data sets.  With strict tolerance CurrentLimitP/Q/Circle
and VoltageDipTiqHold match OpenIPSL to within 1.4e-7 p.u. (Vt) and
1.3e-6 p.u. (Ipcmd).  Differences with OpenIPSL REECB1, documented and
not reproduced:
- OpenIPSL's PIQ and PIV are integrator + output limiter (with
  windup): in VoltageControl the PIV state reaches 6.3 p.u., Iqcmd
  stays at Imax until 0.1 s after clearing and Vt rises to 1.507 p.u.
  (REECB1 has no anti-windup; REECA1 uses `PIwithVariableLimiter` /
  `PIwithNoVariableLimiter`, whose anti-windup OpenIPSL redid in #467 /
  #476; report in
  `cases/openipsl_reecb1/reference/upstream_reecb1_windup.md`).
  gtopt uses PSS/E's non-windup PI; in the three voltage-control tests
  REEC_B matches REEC_A to within 1e-7 p.u. (`test_reecb.cpp`), and
  REEC_A matches OpenIPSL's corrected REECA1.
- With vflag = 0 OpenIPSL uses Vref0 as the voltage reference (ANDES
  uses 0, PSID and WECC the Q reference); gtopt follows WECC.
- VoltageDipInjection (Vref0 = 1.05 ≠ V0): OpenIPSL does not start in
  steady state (the Tiq lag starts at Iqcmd0 − Iqinj0 with input
  Qext/V = Iqcmd0, drift of 8.8e-3 p.u. in Iqcmd over 6 s); gtopt
  initializes Qext for the steady state.
- ANDES REECB1 integrates in PIV the reference Vsel without subtracting
  Vf; this is not followed.

### REEC_C (control eléctrico de BESS) — implementado (`reecc_graph`, sin validar)
EPRI 3002027129 (2023) Fig. 4-7.  El grafo de REEC_A sin pflag, Iqfrz
ni Thld, más el estado de carga SOC = SOCini − ∫Pe/T dt (integrador
`soc`, T [s] = tiempo de descarga): Ipmax = 0 cuando SOC ≤ SOCmin
(`select_switch`), Ipmin = 0 cuando SOC ≥ SOCmax, y Ipmin = −Ipmax
(carga) en el resto.  La respuesta rápida de frecuencia es la del
REPC_A (`fflag`, `ddn` / `dup`) que maneja este REEC.  Caso
`cases/openipsl_reecc1` (OpenIPSL BESSPlant; OpenIPSL parte el
SOC en SOCini − p00).

### REEC_D (control eléctrico) — implementado (`reecd_graph`, 85 bloques, sin validar)
EPRI 3002027129 (2023) Fig. 4-8, §4.2 ítems 1–7; necesita REGC_B o
REGC_C (lee `it_re` / `it_im` y maneja `converter.block`).
- Vcmp = |Vt − (rc + j·xc)·It| (`vcmpflag` 1) o Vt + kc·Qgen (0), con
  `Lag(tr1)`: la referencia del PI de tensión.
- Iqinj siempre sumada (sin conmutador); la caída se detecta sobre
  Vt_filt.
- VDLq / VDLp de 10 puntos (`vq`, `iq`, `vp`, `ip`, arreglos ascendentes
  de hasta 10 puntos; vacíos = 99).
- Ipmin = −ke·Ipmax.
- **Bloqueo de corriente** (cese momentáneo): con Vt_filt ≤ `vblkl` o
  ≥ `vblkh` los límites de corriente son 0 y `block` anula la corriente
  del REGC_B/C; se libera `tblkdelay` [s] después de volver la tensión.
- No modelado: retención Thld/Thld2, Paux y la bandera de carga base
  (el validador avisa o rechaza).  Con los bloques nuevos neutros
  reproduce REEC_A (prueba en `test_regc_vs.cpp`).

### REPC_A (control de planta) — implementado (`repca_graph`, `openipsl-unverified`)
Grafo de 44 bloques (WECC REMTF 2014; PSS/E REPCA1; el REPCA1 de
OpenIPSL `Electrical.Renewables.PSSE.PlantController.REPCA1`, el de ANDES
2.0.0 `andes/models/renewable/repca1.py`).  Rol `plant_control`: sus
salidas `pref` / `qext` son las ranuras `slot.converter_control.pref` /
`qext`, que manejan las entradas `pref` / `qext` de los REEC_A / REEC_B
listados en `reec` (por omisión, los del propio generador).
- Medidas (base del sistema, pasadas a la del convertidor con
  k = sbase/mbase, entrada `system.sbase`): V de `busr`, la corriente
  y la potencia S = V·I* de la línea `line` en su extremo `line_end`
  (`branch.*`), la frecuencia `bus.f` de `busr` con el medidor de
  `tf_meter` = 0.02 s (el mismo medidor de barra de IEEEST / PSS1A
  `ics` 2, compartido por barra y constante).
- Q / V: Vcomp = |V − (rc + j·xc)·I| (`vcflag` 1) o V + kc·Q
  (`vcflag` 0) → `lag` tfltr; Qbranch → `lag` tfltr; `refflag` elige
  ref − Vf o ref − Qf (`select_switch`) → `deadband` dbd1/dbd2 →
  `limiter` emin/emax → `pi_vl` (kp, ki; qmin, qmax; congelado mientras
  V(busr) < vfrz) → `lead_lag` (tft, tfv) → Qext.
- P: Plant_pref − `lag` tp of Pbranch + ddn·min(db(1 − f), 0) +
  dup·max(db(1 − f), 0) (`deadband` fdbd1/fdbd2) → `limiter` femin/femax
  → `pi_vl` (kpg, kig; pmin, pmax) → `lag` tg → Pref if `fflag` = 1;
  with `fflag` = 0, Pref = Plant_pref (the PI is left with input 0).
- Backward initialization from the REECs: the `init` inputs are
  `ref` (Vref or Qref according to `refflag`) and `plant_pref`; `share`
  "equal" (per-unit copy as in PSS/E) or "init" (distribution by the
  initial values, `test_block_fanout.cpp`).
- `vref`: 0 (default) = Vref solved at initialization (PSS/E).  A
  `vref` ≠ 0 is checked by the `init_finish` step: if |vref − Vcomp0|
  falls outside [dbd1, dbd2] it is an initialization error that names
  the REPC, vref and Vcomp0 [p.u.]; inside, Vref := vref (steady state
  because the dead band cancels the error).  Setpoint steps are
  `reference_change` with `ref` = `ref` or `plant_pref`.

Validation (`cases/openipsl_repca1/README.md`, `test_repca.cpp`; the ANDES
case is not distributed here):
- OpenIPSL `Tests.Renewable.PSSE.PVPlant` (REGCA1 + REECB1 + REPCA1) and
  variants with Q control, Q + P, V with line-drop compensation and V
  with droop: with strict tolerance to within 2.1e-7 p.u. in Vt, 9.6e-8
  p.u. in Qext, 1.0e-7 p.u. in Pref and 5.6e-6 p.u. in Ipcmd.
- ANDES IEEE 14 (REPC at bus 2, line 2-3 measured): step in Qref
  and in Plant_pref; with the line without line charging in both
  tools the Q loop matches to within 8.1e-5 p.u. (Qext).

Differences, documented and not reproduced:
- OpenIPSL computes Pbranch / Qbranch as V(busr)·I(line)* (the
  regulated voltage times a current measured at another point); gtopt
  uses S at the `line_end` end (a physical power).  They match if
  busr = line_end; otherwise validation warns (`topology.measurement`).
- OpenIPSL declares `Vref0` but does not use it: V mode starts with
  Vref = v_0 (the load-flow voltage), not with Vcomp0, so with
  line-drop compensation or droop it does not start in steady state
  (PVPlant: 1.04e-4 p.u. of difference).  gtopt solves Vref = Vcomp0
  or rejects a `vref` outside the dead band.
- OpenIPSL feeds the frequency as a parameter (constant fn in the
  test); gtopt measures it (`bus.f`, `tf_meter`).  The variants with
  fflag set Ddn = 0 in both tools.
- OpenIPSL's P PI is integrator + Pmin/Pmax limiter at the output
  (with windup); gtopt uses the non-windup PI (`pi_vl`, like the Q
  one).  It only differs with Pmin/Pmax active.
- OpenIPSL's REECB1 comes with Trv = 0 (no filter); gtopt requires
  trv > 0: the variants use Trv = 0.02 s and the original PVPlant is
  compared with trv = 1e-4 s (6.7e-5 p.u. in Iqcmd).
- ANDES: Pext / Qext are increments over the REEC's Pref0 / Qref0;
  the line current comes from r + jx (without line charging or taps:
  its Qline is gtopt's plus b/2·V², 0.0232 p.u. on line 2-3 of the
  IEEE 14); PI with `PITrackAW` (ks = 2); Vfrz holds the input of the
  PI (`VarHold`); PLflag; default values different from OpenIPSL's.
