# REEC_B electrical control vs OpenIPSL (openipsl-unverified)

OpenIPSL (<https://github.com/OpenIPSL/OpenIPSL>, BSD-3-Clause, checkout
46b137b) has no REECB1 unit tests, only `Tests.Renewable.PSSE.PVPlant`.
Its only plant runs REECB1 under a REPCA1.  These cases put REGCA1 +
REECB1 (OpenIPSL's `Electrical.Renewables.PSSE.PV`) on the network of the
OpenIPSL REECA1 unit tests (`../openipsl_reeca1`), with their eight data
sets.  OpenIPSL does not mark `ElectricalController.REECB1` as
`VerifiedModel`, so the registry entry `reecb` carries the label
`openipsl-unverified`.

- Network (`openipsl_reecb1.json`) and REGCA1 data: those of
  `../openipsl_reeca1` (`OpenIPSL.Tests.BaseClasses.SMIB` at 60 Hz, the
  load at constant impedance).
- `<Test>.dyn.json`, written by `make_cases.py`: the REECA1 record of the
  test without the fields REECB1 does not have (VDL1/VDL2, Vref1,
  Thld/Thld2, Iqfrz, PFLAG).  The VDL tables of the REECA1 tests are flat
  at 1.5 p.u. above Imax = 1.1 p.u., so they never act there.
- `reference/REECB1_Z.mo`: the OpenIPSL models.  `SMIBREECB1` is
  `SMIBREECA1` with `PV` and `REECB1` in place of `Wind` and `REECA1`.
  `PV` passes `pqflag` through: Iqmax = 1.0247 p.u. at t = 0 under P
  priority.

## Reproduce

```bash
python make_cases.py
OPENIPSL=<checkout> WORK=<scratch> reference/run_openmodelica.sh
python reference/select_columns.py <WORK> reference
gtopt_dyn --case openipsl_reecb1.json --dyn CurrentLimitQ.dyn.json \
  --t-end 6 --dt 0.001 --out out.csv
```

`reference/openipsl_REECB1<Test>.csv` has the same columns as the REECA1
references, plus the REECB1 signals:
- `piv` is the PIV output (`variableLimiter2`), `piq` is `limiter2`, and
  `iqinj` is `limiter`;
- `iqmax` and `ipmax` come from `ccl`.

The samples are every 5 ms, plus the event instants.

## Results

Max |gtopt − OpenIPSL| over 6 s, in p.u., away from the reference's event
instants (±2 ms).  Default tolerances are `bdf` with rtol 1e-6. Tight is
`--rtol 1e-8 --atol 1e-9 --h-max 0.001`.

| Test | Vt default | Iqcmd default | Ipcmd default | Vt tight | Iqcmd tight | Ipcmd tight |
|---|---|---|---|---|---|---|
| CurrentLimitP | 2.1e-4 | 6.2e-4 | 1.9e-4 | 5.6e-8 | 2.0e-7 | 4.0e-8 |
| CurrentLimitQ | 1.5e-4 | 1.4e-4 | 1.9e-3 | 1.9e-7 | 1.9e-7 | 3.4e-6 |
| CurrentLimitCircle | 4.8e-5 | 2.8e-5 | 1.6e-4 | 2.2e-8 | 1.2e-8 | 4.5e-8 |
| VoltageDipTiqHold | 4.8e-5 | 3.0e-5 | 2.1e-4 | 2.4e-8 | 1.8e-8 | 3.5e-8 |
| VoltageDipInjection | 4.4e-3 | 8.8e-3 | 2.2e-3 | 4.4e-3 | 8.8e-3 | 2.2e-3 |
| VoltageControl | 7.6e-1 | 1.7 | 4.9e-1 | 7.6e-1 | 1.7 | 4.9e-1 |
| VoltageControlP | 7.0e-1 | 1.6 | 2.0e-1 | 7.0e-1 | 1.6 | 2.0e-1 |
| VoltageQControl | 7.1e-1 | 1.7 | 4.3e-1 | 7.1e-1 | 1.7 | 4.3e-1 |

`test_reecb.cpp` reruns the first four at tight tolerance and gets the
same figures (Ipcmd of CurrentLimitQ 1.3e-6 p.u.).  These four tests do
not exercise the PIs, and the current limit, the dip freeze and the
always-on Iqinj all match OpenIPSL.

The last four tests are differences in OpenIPSL, documented and not
reproduced:

- **VoltageDipInjection** (Vref0 = 1.05 p.u. ≠ V0): OpenIPSL does not
  start at a steady state.
  - Its Tiq lag starts at Iqcmd0 − Iqinj0, but the lag's input is
    Qext/V = Iqcmd0.
  - So OpenIPSL's Iqcmd drifts towards Iqcmd0 + Iqinj0 with Tiq = 10 s: the
    difference is 8.8e-3 p.u. at 6 s.
  - gtopt solves Qext for the steady state.
- **VoltageControl, VoltageControlP, VoltageQControl**: OpenIPSL's REECB1
  PIQ and PIV are an integrator followed by an output limiter, so they
  wind up.
  - In VoltageControl the PIV state reaches 6.3 p.u. by the clearing at
    2.15 s.
  - Iqcmd then stays at Imax for another 0.1 s, and Vt rises to 1.507 p.u.
  - REECB1 has no anti-windup at all: a plain `Integrator` followed by a
    limiter.  REECA1 uses `PIwithVariableLimiter` /
    `PIwithNoVariableLimiter`, whose anti-windup OpenIPSL reworked in #467 /
    #476.  The symptoms are those #476 describes for REECA1 in Dymola before
    that fix.
  - Reproducer and a draft upstream report (not posted):
    `reference/upstream_reecb1_windup.md`, `reference/windup_check.py`.
  - gtopt uses the non-windup PI of PSS/E (`pi_vl`).
  - In these three tests REEC_B equals REEC_A to 1e-7 p.u.
    (`test_reecb.cpp`, REEC_A data with the controller swapped), and REEC_A
    follows the corrected REECA1 of OpenIPSL (`../openipsl_reeca1`).
  - Against that REECA1 at tight tolerance, VoltageQControl stops at
    7.1e-5 p.u. (Vt) as t_track falls.  That floor is OpenIPSL's
    anti-windup time constant T_aw = 1e-4 s: with T_aw = 1e-6 s it is
    7.3e-6 p.u.  At t_track = 1e-6 s and default tolerance,
    VoltageControlP chatters on the PIV tracking exit (2009 roots with
    REEC_B).  Both are in `../openipsl_reeca1/README.md`.

Other differences, which these tests do not reach:

- VFLAG = 0: gtopt uses the Q reference (PFsel) as the voltage reference,
  as WECC REEC_B does and as V_oc = Q_ext − V_t,flt does in
  PowerSimulationsDynamics.
  - OpenIPSL REECB1 uses Vref0 instead.
  - ANDES REECB1 uses 0.
  - In the tests, Q = V0 = Vref0 = 1, so all three agree at t = 0.
- ANDES REECB1 feeds Vsel to the PIV without subtracting Vf. gtopt does
  not follow this.

## Stiffness check (t_track)

The three voltage-control cases of `../openipsl_reeca1` complete at
t_track = 1e-6 s and default tolerance: 6 s in 0.3-0.7 s of wall time.
- h does not collapse.
- The cost is 2693-3831 steps against 736-944 at the default 3e-5 s,
  because the tracking exit root chatters (`docs/model-blocks.md`, REEC_A).

## Licence of the data

The data derived from OpenIPSL (<https://github.com/OpenIPSL/OpenIPSL>),
BSD-3-Clause, Copyright (c) 2016-2026 Luigi Vanfretti, ALSETLab
(formerly SmarTS Lab) and contributors, stay under that licence:
[`LICENSE-OpenIPSL`](LICENSE-OpenIPSL).
