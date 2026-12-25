# ESST4B static exciter vs OpenIPSL (PSS/E verified)

The SMIB test of the OpenIPSL ESST4B model
(<https://github.com/OpenIPSL/OpenIPSL>, BSD-3-Clause, checkout
46b137b1 of 2026-12-04): `OpenIPSL.Tests.Controls.PSSE.ES.ESST4B`, whose
`Electrical.Controls.PSSE.ES.ESST4B` is marked `VerifiedModel` (checked
against PSS/E by the OpenIPSL authors).

- GEN1: GENROU (H 4, D 0, Xd 1.41, Xq 1.35, X'd 0.3, X'q 0.6, X'' 0.2,
  Xl 0.12, T'd0 5, T''d0 0.05, T'q0 0.7, T''q0 0.1, S10 0.1, S12 0.5)
  + ESST4B with OpenIPSL's defaults (TR 0.3, KPR = KIR 2.97, VRMAX 1,
  VRMIN -0.87, TA 0.01, KPM 1, KIM 0.2, VMMAX 1, VMMIN -0.87, KG 0.1,
  KP 6.73, KI 0.1, VBMAX 8.41, KC 0.1, XL 0, THETAP 0), 40 MW.
- GEN2: GENCLS H = 0 behind X'd 0.2 (OpenIPSL's infinite bus).
- LOAD: 50 MW + j10 Mvar.  OpenIPSL's PSS/E load is P at constant
  current and Q at constant impedance with a low-voltage characteristic;
  the reference run sets it to constant impedance
  (`reference/ESST4B_Z.mo`, `a = 0, b = 1`), gtopt-dynamics's default,
  so the comparison tests the exciter, not the load model.
- 50 Hz; bolted fault at bus FAULT 2.00-2.15 s; 10 s.

`reference/openipsl_esst4b_fault.csv`: t, |V GEN1|, rotor angle [rad],
Δω, Efd, Xad·Ifd, IN, VB, VM, VR, P, Q every 5 ms from OpenModelica
1.27.1 (`openmodelica/openmodelica:v1.27.1-minimal`, MSL 4.1, DASSL
tolerance 1e-9); `reference/run_openmodelica.sh` regenerates it
(OPENIPSL = the checkout, WORK = a scratch dir).

gtopt-dynamics vs OpenIPSL (test "ESST4B: OpenIPSL SMIB fault vs
PSSE.ES.ESST4B"): |V GEN1| 2.5e-6 p.u., δ 1.6e-6 rad, Δω 3.3e-8 p.u.,
Efd 1.1e-5 p.u.  The initialisation matches OpenIPSL's to 7 digits
(EFD0 1.32747454, IN 0.0197085, VB 6.65894, VM 0.199352).

Differences of the two implementations that this case does not reach:
OpenIPSL limits the PI integrators at V/K (VRMAX/KPR); gtopt uses the
421.5 §E.7 non-windup PI.  The OEL low-value gate (VOEL = +inf here) is
not modelled in gtopt-dynamics.

## Licence of the data

The data derived from OpenIPSL (<https://github.com/OpenIPSL/OpenIPSL>),
BSD-3-Clause, Copyright (c) 2016-2026 Luigi Vanfretti, ALSETLab
(formerly SmarTS Lab) and contributors, stay under that licence:
[`LICENSE-OpenIPSL`](LICENSE-OpenIPSL).
