# ESAC7B rotating exciter vs OpenIPSL (not marked verified)

The SMIB test of the OpenIPSL AC7B model
(<https://github.com/OpenIPSL/OpenIPSL>, BSD-3-Clause, checkout
46b137b1 of 2026-12-04): `OpenIPSL.Tests.Controls.PSSE.ES.AC7B`.  Its
`Electrical.Controls.PSSE.ES.AC7B` is NOT marked `VerifiedModel`, so this
case pins agreement with OpenIPSL, not with PSS/E (registry label
`openipsl-unverified`).

- GEN1: GENROU (H 7.79, D 0, Xd 1.18, Xq 1.27, X'd 0.15, X'q 0.407,
  X'' 0.083, Xl 0.064, T'd0 6.9, T''d0 0.06, T'q0 1.5, T''q0 0.3, S10
  0.155, S12 0.58) + AC7B (TR 0, KPR 9, KIR 1.5, KDR 2.2, TDR 0.0167,
  VRMAX/VRMIN ±5.5, KPA 1, KIA 0.005, VAMAX/VAMIN ±5.5, KP 1, KL 99, TE
  0.8, KC 0, KD 0, KE 1, KF1 = KF2 = KF3 = 0, TF3 1, VEMIN 0, VFEMAX
  5.5, E1 2.75, SE1 0.08, E2 3.8, SE2 0.3), 40 MW.
- GEN2: GENCLS H = 0 behind X'd 0.2 (OpenIPSL's infinite bus).
- LOAD: 50 MW + j10 Mvar at constant impedance (`reference/AC7B_Z.mo`,
  `a = 0, b = 1`), as in `cases/openipsl_esst4b`.
- 50 Hz; bolted fault at bus FAULT 2.00-2.15 s; 10 s.

`reference/openipsl_esac7b_fault.csv`: t, |V GEN1|, rotor angle [rad],
Δω, EFD, VE, VFE every 5 ms from OpenModelica 1.27.1 (DASSL tolerance
1e-9); `reference/run_openmodelica.sh` regenerates it.

gtopt-dynamics vs OpenIPSL (test "ESAC7B: OpenIPSL SMIB fault vs
PSSE.ES.AC7B"): |V GEN1| 1.95e-4 p.u., δ 4.1e-4 rad, Δω 1.2e-6 p.u., EFD
1.7e-3 p.u.

Where the gap comes from (two smooth-disturbance checks, OpenModelica
1.27.1 vs gtopt-dynamics, rtol 1e-7, h_max 5 ms; the OpenModelica
models are in `reference/run_smooth_checks.md`):

- no switching, a 0.02 p.u. voltage reference step at 1 s (VOTHSG +
  VUEL, no fault): |V GEN1| 1.9e-6, δ 1.8e-6 rad, EFD 9.8e-6 p.u.;
- the same fault with KDR = 0 in both tools: |V GEN1| 3.6e-6, δ 1.4e-5
  rad, EFD 9.7e-6 p.u.

So the model matches; the gap needs the fault plus the derivative
kick.  The derivative state is continuous across both switchings in
both tools (it agrees to 1e-5 at 2.00 and 2.15 s): neither tool resets
it.  What differs is downstream: the kick drives the VA regulator
(KPA/KIA) into VAMAX = 5.5 for about 0.1 s.  gtopt-dynamics's
non-windup PI holds the integrator there (IEEE 421.5); OpenIPSL's
`PI_No_Windup` keeps integrating (its integrator grows from 1.31698 to
1.32063 during the limit: its reset test `abs(V_RMAX - y) <= eps and
der(integral.y) > 0` refers to the integrator's own derivative, which
the reset sets to zero, so it does not hold).  The 2.9e-3 offset of that
integrator then decays only with KIA and carries the EFD gap to the end
of the run.  Recorded as a reference difference; gtopt-dynamics keeps
the standard non-windup limit.  Reported upstream as OpenIPSL/OpenIPSL#483.

Minimal reproducer, `reference/pi_no_windup_hold.mo` (run with
`reference/run_pi_no_windup_hold.sh`; result in
`reference/pi_no_windup_hold_res.csv`): `PI_No_Windup` alone, K_P = K_I
= 1, limits ±1, input stepping to 2 at 1 s.  The output sits at V_RMAX
from 1 s on, but the integrator keeps integrating, x = 2 (t - 1), and
`reset_switch.u2` never turns true (OpenModelica 1.27.1, OpenIPSL at the
commit of `run_openmodelica.sh`).  An IEEE 421.5 non-windup PI holds
x = 0 there.

Known differences:

- OpenIPSL starts GENROU from P_0 and Q_0 rounded to the watt / var;
  its network then sits at |V GEN1| = 0.999998, not 1.0: EFD0 differs
  by 1.3e-5 p.u.
- OpenIPSL's PID resets its integrator at the VR limits; gtopt-dynamics
  uses the IEEE 421.5 non-windup PI plus the derivative, clamped to
  [VRMIN, VRMAX].  The test fault does not reach VRMAX.
- The test runs KC = KD = KF = 0: the rectifier, demagnetisation and
  feedback paths are covered by the unit tests (steady state, FD
  Jacobian), not by this reference.

## Licence of the data

The data derived from OpenIPSL (<https://github.com/OpenIPSL/OpenIPSL>),
BSD-3-Clause, Copyright (c) 2016-2026 Luigi Vanfretti, ALSETLab
(formerly SmarTS Lab) and contributors, stay under that licence:
[`LICENSE-OpenIPSL`](LICENSE-OpenIPSL).
