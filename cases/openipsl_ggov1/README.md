# GGOV1 governor-turbine vs OpenIPSL (PSS/E verified)

The SMIB test of the OpenIPSL GGOV1 model
(<https://github.com/OpenIPSL/OpenIPSL>, BSD-3-Clause, checkout
46b137b of 2026-12-04): `OpenIPSL.Tests.Controls.PSSE.TG.GGOV1`, whose
`Electrical.Controls.PSSE.TG.GGOV1` is marked `VerifiedModel`.

- GEN1: GENROU (as `cases/openipsl_esst4b`, 40 MW, constant field
  voltage) + GGOV1 with the test's parameters: isochronous (R = 0,
  Rselect 1), Flag 0, Kpgov 10, Kigov 2, Vmax 1, Vmin 0.15, Tact 0.5,
  Kturb 1.5, Wfnl 0.2, Tb 0.1, Tc 0, Tfload 3, Kpload 2, Kiload 0.67,
  Ldref 1, Ropen/Rclose ±0.1, Aset 0.1, Ka 10, Ta 0.1, Tsa 4, Tsb 5,
  DELT 1e-4.
- Two changes to the OpenIPSL test, both in `reference/GGOV1_Z.mo`:
  Teng = 0 (the test's 0.5 s transport delay is not modelled in
  gtopt-dynamics) and the load at constant impedance.
- GEN2: GENCLS H = 0 behind X'd 0.2; 50 Hz; bolted fault at FAULT
  2.00-2.15 s; 10 s.

`reference/openipsl_ggov1_fault.csv`: t, |V GEN1|, δ, Δω, Pm, P, FSR,
FSRN, FSRT, valve stroke, TEXM from OpenModelica 1.27.1 (DASSL, tol
1e-9); `reference/run_openmodelica.sh` regenerates it.  OpenModelica
reports "SymbolicJacobian failed" on the LV gate min() and falls back to
a numeric Jacobian; in this run the gate stays on FSRN throughout, so the
fallback only affects the solver.

The acceleration limiter is not exercised here.  OpenIPSL writes PSS/E's
discrete FSRA = FSR(previous step) + Ka·DELT·(Aset − a) as an algebraic
loop through min(), which has no solution once the limiter acts: a run
with R = 0.04, Flag 1, DELT 0.005 selects FSRA and diverges (ω + 0.38
p.u.), so OpenIPSL cannot be the reference for that path.

## Licence of the data

The data derived from OpenIPSL (<https://github.com/OpenIPSL/OpenIPSL>),
BSD-3-Clause, Copyright (c) 2016-2026 Luigi Vanfretti, ALSETLab
(formerly SmarTS Lab) and contributors, stay under that licence:
[`LICENSE-OpenIPSL`](LICENSE-OpenIPSL).
