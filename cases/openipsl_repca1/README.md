# REPC_A plant controller vs OpenIPSL (openipsl-unverified)

OpenIPSL (<https://github.com/OpenIPSL/OpenIPSL>, BSD-3-Clause, checkout
46b137b) tests REPCA1 only in `Tests.Renewable.PSSE.PVPlant`: REGCA1 +
REECB1 + REPCA1 (`Electrical.Renewables.PSSE.PV`) on the SMIB of
`Tests.BaseClasses.SMIBRenewable` at 60 Hz.  OpenIPSL does not mark
`PlantController.REPCA1` as `VerifiedModel`, so the registry entry
`repca` carries the label `openipsl-unverified`.

- Network (`openipsl_repca1.json`): GEN1 (the PV, 1.5 MW, |V| = 1 p.u.)
  to FAULT through `pwLine2` (r = x = 0.0025 p.u.), FAULT to GEN2 through
  `pwLine` and `pwLine1` (r = x = 0.025 p.u., b = 0.05 p.u.), GEN2 an
  infinite source (GENCLS, H = 0, X'd = 0.2 p.u.; gtopt
  `infinite_inertia`).  Fault at FAULT, R = X = 0.5 p.u., 2.00-2.15 s.
  S_b = M_b = 100 MVA.
- The plant measures the current from GEN1 into `pwLine2` and regulates
  GEN1: gtopt `line` = 1, `line_end` = `busr` = 1.
- `<Test>.dyn.json`, written by `make_cases.py`: OpenIPSL's REGCA1,
  REECB1 (vref0 = 1, QFunctionality ≥ 4: pfflag = vflag = qflag = 0) and
  REPCA1 (Kp = 2) data.
- `reference/REPCA1_Z.mo`: the variants.

| Test | QFunctionality / PFunctionality | gtopt flags | Note |
|---|---|---|---|
| PVPlant | 4 / 0 | refflag 0, fflag 0 | as is; REECB1 Trv = 0, gtopt trv = 1e-4 s |
| PVPlantQ | 4 / 0 | refflag 0, fflag 0 | Trv = 0.02 s |
| PVPlantQP | 4 / 1 | refflag 0, fflag 1 | Trv = 0.02 s, Ddn = 0 |
| PVPlantV | 5 / 1 | refflag 1, fflag 1 | line drop compensation, Vref = Vcomp0 |
| PVPlantVD | 5 / 1 | refflag 1, vcflag 0, fflag 1 | reactive droop, Vref = V0 + Kc·Q0 |
| PVPlantVref1 | 5 / 1 | (OpenIPSL only) | OpenIPSL's default Vref = v_0 = 1 |

With fflag the variants set Ddn = 0 in both tools: OpenIPSL's test
feeds the plant a constant frequency (fn), gtopt measures the frequency
of GEN1 (`bus.f`, `tf_meter` = 0.02 s).

## Reproduce

```bash
python make_cases.py
OPENIPSL=<checkout> WORK=<scratch> reference/run_openmodelica.sh
python reference/select_columns.py <WORK> reference
gtopt_dyn --case openipsl_repca1.json --dyn PVPlantV.dyn.json \
  --t-end 5 --dt 0.001 --out out.csv
```

`reference/openipsl_<Test>.csv`: t, |V| of GEN1 and FAULT, Pbranch,
Qbranch, the REPCA1 states (vf, qf, s2 = Q PI integral, qext, pf, s5 =
P PI integral, pg, pref), the REECB1 Ipcmd / Iqcmd and the REGCA1 Pgen /
Qgen [p.u.]; every 1 ms from 1.95 to 2.60 s, every 5 ms elsewhere, plus
the event instants.

## Results

Max |gtopt − OpenIPSL| over 5 s [p.u.], skipping ±2 ms around the fault
and its clearing.  Default: `bdf` rtol 1e-6; tight: `--rtol 1e-8 --atol
1e-9 --h-max 0.001`.

| Test | tol | Vt | Qext | Pref | Iqcmd | Ipcmd |
|---|---|---|---|---|---|---|
| PVPlant | default | 7.1e-6 | 2.6e-5 | 6.5e-15 | 6.7e-5 | 2.5e-7 |
| PVPlant | tight | 6.2e-6 | 2.0e-5 | 6.7e-15 | 6.7e-5 | 2.2e-7 |
| PVPlantQ | default | 5.7e-6 | 2.5e-5 | 6.5e-15 | 2.8e-5 | 1.5e-6 |
| PVPlantQ | tight | 7.2e-9 | 1.4e-8 | 6.6e-15 | 1.4e-8 | 2.2e-10 |
| PVPlantQP | default | 7.6e-6 | 3.8e-5 | 1.1e-7 | 3.5e-5 | 5.1e-6 |
| PVPlantQP | tight | 2.1e-7 | 1.5e-8 | 1.0e-7 | 3.1e-8 | 5.6e-6 |
| PVPlantV | default | 4.7e-6 | 2.8e-5 | 9.2e-8 | 1.8e-5 | 5.6e-6 |
| PVPlantV | tight | 2.0e-7 | 7.9e-8 | 9.0e-8 | 7.3e-8 | 5.5e-6 |
| PVPlantVD | default | 4.8e-6 | 2.8e-5 | 9.2e-8 | 1.8e-5 | 5.6e-6 |
| PVPlantVD | tight | 2.0e-7 | 9.6e-8 | 9.0e-8 | 8.9e-8 | 5.5e-6 |

`test_repca.cpp` reruns PVPlantQ/QP/V/VD and PVPlant at tight tolerance.
The REPC outputs (Qext, Pref) agree to 1e-7 p.u. in every plant mode.
The 5.5e-6 p.u. left in Ipcmd with P control is downstream of the REPC
(Pref agrees to 9e-8 p.u.): the REECB1 Pref → Ipcmd path, of the order of
the REECB1 CurrentLimitQ figure (`../openipsl_reecb1`).

Differences, documented and not reproduced:

- **PVPlant** (REECB1 Trv = 0): gtopt's voltage lag needs trv > 0;
  with trv = 1e-4 s, 6.7e-5 p.u. stays in Iqcmd at any tolerance.
- **The unused V path** (refflag 0): OpenIPSL starts its Vcomp lag at
  v_0, not at Vcomp0 (1.000104 p.u.), so that state moves by 1.0e-4 p.u.
  at the start; it feeds nothing under Q control.  With fflag 0
  OpenIPSL's P PI still integrates (2.6e-6 p.u. of drift through the
  fault); its output is not used.  gtopt gates the P PI's input.
- **PVPlantVref1**: with QFunctionality 5 OpenIPSL uses Vref = v_0
  (`Vref0` is declared but never used), 1.04e-4 p.u. below Vcomp0, so
  the plant does not start at a steady state.  gtopt solves Vref =
  Vcomp0 (`vref` = 0) or rejects a `vref` outside the deadband
  (`vref` = 1 with dbd = 0 is an initialisation error naming Vcomp0).
- **Pbranch / Qbranch**: OpenIPSL multiplies V(busr) by the line
  current; gtopt uses S = V·I* at `line_end`.  Here busr = line_end, so
  they agree.
- **P PI**: OpenIPSL's is integrator + Pmin/Pmax output limiter (with
  windup), gtopt's is non-windup (`pi_vl`).  Pmax/Pmin = ±999 never bind
  here.

## Licence of the data

The data derived from OpenIPSL (<https://github.com/OpenIPSL/OpenIPSL>),
BSD-3-Clause, Copyright (c) 2016-2026 Luigi Vanfretti, ALSETLab
(formerly SmarTS Lab) and contributors, stay under that licence:
[`LICENSE-OpenIPSL`](LICENSE-OpenIPSL).
