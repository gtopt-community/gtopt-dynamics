# REEC_A electrical control vs OpenIPSL (openipsl-unverified)

The eight REECA1 SMIB unit tests of OpenIPSL
(<https://github.com/OpenIPSL/OpenIPSL>, BSD-3-Clause, checkout 46b137b):
`OpenIPSL.Tests.Renewable.PSSE.REECA1.<Test>`.  OpenIPSL does not mark
`Electrical.Renewables.PSSE.ElectricalController.REECA1` as
`VerifiedModel`, so the registry entry `reeca` carries the label
`openipsl-unverified`.

- Network (`openipsl_reeca1.json`): `OpenIPSL.Tests.BaseClasses.SMIB` at
  60 Hz, as the REECA1 tests use it.  The renewable plant (40 MW at GEN1)
  is a REGC_A + REEC_A with the data of `SMIBREECA1`; GEN2 is a GENCLS of
  infinite inertia behind X'd = 0.2 p.u.
- One `<Test>.dyn.json` per test, written by `make_cases.py` with the
  overrides of the test: the flags (OpenIPSL's `QFunctionality` 1/2/3 is
  vflag/qflag 0/0, 0/1, 1/1), `pqflag`, `kqv`, `vdip`/`vup`, `vref0`,
  `tiq`, the PI gains, and the fault reactance xf at FAULT (r = xf/10),
  2.00-2.15 s.
- The one change to the OpenIPSL tests (`reference/REECA1_Z.mo`): the load
  at constant impedance (`constantLoad(a = 0, b = 1)`), the load model of
  gtopt-dynamics without `zip_load_array`.

## Reproduce

```bash
python make_cases.py                     # the gtopt inputs
OPENIPSL=<checkout> WORK=<scratch> reference/run_openmodelica.sh
python reference/select_columns.py ...   # see the script header
gtopt_dyn --case openipsl_reeca1.json --dyn VoltageDipTiqHold.dyn.json \
  --t-end 6 --dt 0.001 --out out.csv
```

The T_aw sweep of the voltage-control tests (see "The VoltageQControl
floor" below): copy `taw_sweep.mo` into WORK as well and run
`omc run_taw_sweep.mos` in the same docker command as
`run_openmodelica.sh`.

`run_openmodelica.sh` runs OpenModelica 1.27.1 (docker image
`openmodelica/openmodelica:v1.27.1-minimal`) with MSL 4.1.0
(`install_msl.mos`).  `reference/openipsl_REECA1<Test>.csv`: t, |Vt|,
angle, the fault and load voltages, P, Q, Ip, −Iq, Ipcmd, Iqcmd, the dip
flag, Vfilt, the filtered Pe, the Tiq state, Pord, the PIV and PIQ
outputs, Iqinj, Iqmax and Ipmax, every 5 ms plus the event instants.

## Results

Max |gtopt − OpenIPSL| over 6 s, p.u., at every reference sample.  Default
tolerances (`bdf`, rtol 1e-6) and tight (`--rtol 1e-8 --atol 1e-9
--h-max 0.001`), `t_track` at its default 3e-5 s:

| Test | Vt default | Iqcmd default | Ipcmd default | Vt tight | Iqcmd tight | Ipcmd tight |
|---|---|---|---|---|---|---|
| CurrentLimitP | 2.3e-4 | 7.4e-4 | 1.9e-4 | 7.5e-8 | 3.7e-7 | 3.8e-8 |
| CurrentLimitQ | 1.5e-4 | 1.3e-4 | 1.9e-3 | 1.8e-7 | 1.7e-7 | 3.0e-6 |
| CurrentLimitCircle | 4.8e-5 | 2.8e-5 | 1.6e-4 | 2.5e-8 | 1.4e-8 | 3.2e-8 |
| VoltageDipInjection | 2.4e-5 | 1.8e-5 | 5.1e-5 | 2.4e-8 | 5.5e-9 | 1.4e-8 |
| VoltageDipTiqHold | 4.8e-5 | 3.0e-5 | 2.1e-4 | 2.5e-8 | 1.9e-8 | 3.9e-8 |
| VoltageControl | 2.1e-4 | 5.2e-4 | 2.4e-2 | 1.8e-4 | 5.1e-4 | 2.3e-2 |
| VoltageControlP | 2.4e-3 | 9.8e-3 | 2.1e-3 | 1.5e-4 | 4.9e-4 | 3.5e-5 |
| VoltageQControl | 2.2e-4 | 4.6e-4 | 2.7e-2 | 2.1e-4 | 6.0e-4 | 1.1e-2 |

Pord matches to 1e-14 in every test.  `test_reeca.cpp` repeats
CurrentLimitQ and VoltageDipTiqHold at tight tolerance away from the
reference's event instants (±2 ms): Vt 1.4e-7 / 2.4e-8, Iqcmd 1.5e-7 /
1.8e-8, Ipcmd 1.2e-6 / 2.2e-8 p.u.  Without the voltage control the
gaps at default tolerance are integration error: they fall to 1e-8..1e-6
with the tolerance.  The Ipcmd maxima of 1e-2..3e-2 sit at the fault
clearing (2.151-2.155 s), where Ipcmd jumps: a timing difference of the
jump, one or two samples.

Voltage control (QFunctionality 2/3: the PIV, and in VoltageQControl
also the PIQ, ride their limits).  gtopt's non-windup PI (`pi_vl`)
follows a held limit with the time constant `t_track` (`reeca.t_track`,
default 3e-5 s): its output sits inside the limit by up to
t_track·ki·|in|.  OpenIPSL's `PIwithVariableLimiter` tapers the outward
integration over `T_aw` = 1e-4 s beyond the limit, with the output
clamped on it.  Both reach PSS/E's discrete hold as the time constant
goes to 0, and gtopt converges to OpenIPSL as t_track shrinks (tight
tolerance, max error [p.u.]):

| t_track [s] | VoltageControl Vt | Iq | VoltageControlP Vt | Iq | VoltageQControl Vt | Iq |
|---|---|---|---|---|---|---|
| 1e-3 | 5.5e-3 | 1.1e-2 | 5.4e-3 | 1.1e-2 | 4.9e-3 | 1.0e-2 |
| 1e-4 | 5.6e-4 | 1.2e-3 | 5.0e-4 | 1.0e-3 | 6.7e-4 | 1.4e-3 |
| 3e-5 | 1.8e-4 | 3.6e-4 | 1.5e-4 | 3.1e-4 | 2.1e-4 | 4.3e-4 |
| 1e-5 | 6.4e-5 | 1.3e-4 | 5.3e-5 | 1.1e-4 | 9.8e-5 | 2.0e-4 |
| 1e-6 | 1.2e-5 | 2.5e-5 | 7.6e-6 | 1.5e-5 | 7.1e-5 | 1.4e-4 |

At default tolerance the integration error dominates instead: from 3e-5
to 1e-6 s Vt stays at 1.7e-4..5.2e-4 p.u. (2.4e-3 p.u. in VoltageControlP),
and 1e-6 s costs ~4× the steps (the tracking exit root chatters: 1808
roots in VoltageControl against 49 at 3e-5 s).  3e-5 s has the lowest
worst case per test at default tolerance (Vt 2.1e-4 / 2.4e-3 / 2.2e-4
p.u., 736-944 steps).  Hence the default 3e-5 s,
and 1e-6 s recommended for tight-tolerance studies; both sweep tables
are in docs/model-blocks.md ("REEC_A").

### The VoltageQControl floor at ~7e-5 p.u.: OpenIPSL's T_aw

Below t_track = 1e-5 s VoltageQControl stopped falling at 7.1e-5 p.u.
(Vt, tight tolerance) while the other two tests kept falling.  The floor
is the reference's own time constant, not a gtopt difference.
OpenIPSL's `PIwithVariableLimiter` (PIV) and `PIwithNoVariableLimiter`
(PIQ) let the integral state run past a limit until the sum is
T_aw·|K_I·u| beyond it, with T_aw = 1e-4 s.  gtopt converges to the
discrete hold of PSS/E (T_aw → 0) instead.

- Evidence, signal by signal (gtopt t_track 1e-6 s, tight tolerance):
  - The first difference is in the held PI states during the fault, at
    2.029 s.  The PIV is on Iqmax with u = 0.2251 p.u. at 2.1 s, and its
    state is 2.66e-3 p.u. above gtopt's.  That is T_aw·Kvi·u =
    1e-4 s · 120 /s · 0.2251 p.u. = 2.70e-3 p.u.  With T_aw = 1e-5 s and
    1e-6 s the gap is 2.66e-4 and 2.7e-5 p.u.: linear in T_aw.
  - The outputs agree while the PIs are held.  After the clearing the
    PIQ goes Vmin → Vmax → Vmin → free (2.196, 2.209, 2.246, 2.274 and
    2.288 s, the same instants in both tools), and every exit starts
    from the state offset.  The PIQ output differs by 1.1e-4 p.u., then
    Iqcmd (first > 1e-5 p.u. at 2.154 s), and then Vt (> 1e-5 p.u. from
    2.172 s, 7.1e-5 p.u. at 2.286 s).  VoltageControl has only the PIV
    and no PIQ limit run, so its floor is lower.
- Rerun of OpenIPSL with T_aw = 1e-5 s and 1e-6 s on both PIs
  (`reference/taw_sweep.mo`, `reference/run_taw_sweep.mos`; compare with
  `reference/taw_compare.py <gtopt.csv> <test>_taw<T>_res.csv`).  Max
  error [p.u.] of Vt / Iqcmd at tight tolerance, gtopt t_track in rows,
  OpenIPSL T_aw in columns:

| Test | t_track [s] | T_aw 1e-4 s | T_aw 1e-5 s | T_aw 1e-6 s |
|---|---|---|---|---|
| VoltageControl | 1e-5 | 6.4e-5 / 1.8e-4 | 5.8e-5 / 1.7e-4 | 5.8e-5 / 1.7e-4 |
| VoltageControl | 1e-6 | 1.2e-5 / 3.3e-5 | 6.2e-6 / 1.7e-5 | 6.2e-6 / 1.7e-5 |
| VoltageControlP | 1e-5 | 5.3e-5 / 1.7e-4 | 5.0e-5 / 1.6e-4 | 5.0e-5 / 1.6e-4 |
| VoltageControlP | 1e-6 | 7.6e-6 / 2.5e-5 | 5.0e-6 / 1.6e-5 | 5.0e-6 / 1.6e-5 |
| VoltageQControl | 1e-5 | 9.8e-5 / 3.0e-4 | 6.9e-5 / 2.0e-4 | 6.9e-5 / 2.0e-4 |
| VoltageQControl | 1e-6 | 7.1e-5 / 2.2e-4 | 9.7e-6 / 3.0e-5 | 7.3e-6 / 2.0e-5 |

With T_aw at 1e-5 s or below, VoltageQControl falls like the other two
tests.  It reaches 7.3e-6 p.u. (Vt) at t_track = 1e-6 s, against 7.1e-5
p.u. with the default T_aw.  The rest is gtopt's t_track and the
tolerance.  gtopt is not changed: the PSS/E hold is the specification,
and T_aw is OpenIPSL's regularisation of it.

### VoltageControlP at default tolerance

With P priority the circle Iqmax = √(Imax² − Ipcmd²), Ipcmd = Pord/Vf,
closes a positive loop during the fault:

- Vf falls, so Ipcmd rises (to 1.03 p.u. at 2.144 s) and Iqmax falls.
- The PIV is held on Iqmax, so Iqcmd falls, and so does Vt.

The trajectory is sensitive there.  At rtol 1e-6, the difference from
gtopt at tight tolerance passes 1e-4 p.u. (Vt) at 2.116 s and reaches
2.5e-3 p.u. at 2.152 s, whatever t_track.  That is the 2.4e-3 p.u. of
the table above, and it is integration error.  Against the tight run:
- rtol 1e-7 or 1e-8 alone: 8e-5 p.u.;
- h_max 1 ms alone: 1.6e-4 p.u.;
- atol 1e-9 alone: 2.6e-3 p.u. (no help).

The root chatter at t_track = 1e-6 s and default tolerance is something
else (2049 roots and 3831 steps, against 54 and 768 at 3e-5 s; REEC_B
2009 roots).  The trace log (`--log-level trace`, one line per root:
block, root, t, modes) shows which roots fire:
- `piv` root 0, the exit and re-entry of the upper limit: 1008 hits with
  exit_hyst = 1, 2000 without.
- `iqc` root 0, which follows it: 504 / 1000 hits.

They all fall between 2.156 and 2.168 s, after the clearing, one cycle
every ~10 µs: 2.9 µs held, 7.2 µs free.  The cycle:

- Vf recovers, so Ipcmd falls and Iqmax rises, at 12-31 p.u./s.
- The held PIV tracks the moving limit: x' = (Iqmax − v)/t_track.
- To stay on the limit it needs x' = Iqmax' − Kvp·u' = 25-46 p.u./s.
  That is below the free rate Kvi·u = 35-52 p.u./s, so the exact solution
  stays held until 2.168 s.
- The tracking gap is t_track·(Iqmax' − Kvp·u') ≈ 2.5e-5 p.u.  The exit
  slack (1 + exit_hyst)·t_track·Kvi·u is 3.5e-5 p.u. without hysteresis
  and 7e-5 p.u. with exit_hyst = 1, so the margin is ~1e-5 p.u.
- The integration error at rtol 1e-6 is larger.  BDF restarts after an
  event, and the Newton iterates switch between the free, tracking and
  frozen branches.  The gap overshoots the slack, the exit root fires,
  and the free PI, faster than the limit, re-enters 7 µs later.

So the chatter is the conditioning of the tracking exit at small t_track
and loose tolerance, not a model or kernel error.  The remedies, measured:
- rtol 1e-7 at t_track 1e-6 s: 52 roots.
- exit_hyst = 3: 60 roots and 817 steps (REEC_B 21 roots).  It costs
  accuracy elsewhere: VoltageQControl at default tolerance goes from
  2.7e-4 p.u. (exit_hyst 0) to 8.5e-4 (1), 2.2e-3 (3) and 4.5e-3 p.u. (10).
- The default t_track = 3e-5 s does not chatter.
- `--pi-sliding` changes nothing (bit-identical trajectories): it acts on the
  `pi` kernel, and REEC_A / REEC_B use `pi_vl`.

t_track = 1e-6 s therefore needs rtol ≤ 1e-7.  The defaults (t_track
3e-5 s, exit_hyst 0) stay.

### The circle limit

The circle limit √(Imax² − I²) uses the sqrt kernel with `eps` = 1e-12
p.u.² (docs/model-blocks.md): while the priority command sits on Imax
the argument is 0 only up to rounding, which a plain √ amplifies to
~1e-8 p.u. and, at tight tolerance, stalls the Newton (CurrentLimitQ hit
h_min at 2.0475 s without it).

## Differences from OpenIPSL (documented, not bent)

- dPmin / dPmax, three conventions:
  - WECC / PSS/E (gtopt `rate_convention: "wecc"`, the default): a rate
    limit on Pref, dPref/dt in [dPmin, dPmax] p.u./s (WECC REMTF 2014;
    EPRI 3002006525 §2; PSS/E REECA1), gtopt's `rate_limiter` with the
    filter `tpfilt` (default 0.02 s).
  - ANDES 2.0.0 (`rate_convention: "andes"`): `LagRate(u = Pref, T =
    tpfilt, rate_lower = dPmin, rate_upper = dPmax)`
    (`andes/models/renewable/reeca1.py`, `pfilt`), whose limits bound
    tpfilt·dPref/dt, so dPref/dt reaches dPmax/tpfilt.
  - OpenIPSL 46b137b: `limiter5(uMax = dPmax, uMin = dPmin)` on
    (Psel − Pord) before `integrator3(k = 1/Tpord)` (`REECA1.mo`), a
    limit on Tpord·dPord/dt; not reproduced (gtopt follows the
    specification).  The eight tests use ±99, so no limit is reached.
  Checked on the IEEE 14-bus system in ANDES (case not distributed
  here; Pref step of +0.2 p.u., dPmax
  0.1 p.u./s): "andes" has ANDES's slope 5 p.u./s (2.5e-4 p.u. on the
  ramp from ANDES's event timing, 2e-9 p.u. elsewhere); "wecc" follows
  the hand ramp 0.1 p.u./s to 4e-13 p.u. until the tpfilt lag at its end.
- Thld / Thld2 (the post-dip hold) and Iqfrz: not modelled by OpenIPSL;
  gtopt accepts them with a warning (`options.reec_thld: error` refuses
  them).
- QFunctionality 2: OpenIPSL feeds Vmod = V0 − Qsel to the PIV; gtopt
  likewise (the PSS/E Vref1 + Vbias).
- Vref0 = 0 selects the initial filtered voltage at graph construction
  (a constant gate, no runtime switch).

Model sources: WECC REMTF, *WECC Second Generation Wind Turbine Models*
(2014); EPRI 3002006525, *Model User Guide for Generic Renewable Energy
System Models* (2015); Siemens PSS/E Model Library (REECA1).

## Licence of the data

The data derived from OpenIPSL (<https://github.com/OpenIPSL/OpenIPSL>),
BSD-3-Clause, Copyright (c) 2016-2026 Luigi Vanfretti, ALSETLab
(formerly SmarTS Lab) and contributors, stay under that licence:
[`LICENSE-OpenIPSL`](LICENSE-OpenIPSL).
