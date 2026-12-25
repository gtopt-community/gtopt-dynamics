# OpenIPSL PSS/E SMIB tests (machines and controls)

One network and one dyn file per OpenIPSL test of a PSS/E machine or
control (<https://github.com/OpenIPSL/OpenIPSL>, BSD-3-Clause, checkout
46b137b of 2026-12-04).  The equations of every gtopt-dynamics model are
reimplemented from the OpenIPSL `.mo` sources and the PSS/E / IEEE 421.5
documentation, with attribution; no OpenIPSL code is copied.  Status of
every OpenIPSL model and the measured errors:
[`docs/openipsl-coverage.md`](../../docs/openipsl-coverage.md).

## The case

Every OpenIPSL test extends `OpenIPSL.Tests.BaseClasses.SMIB`:

- GEN1: the unit under test, 40 MW, Q0 5.4166 Mvar, |V| 1.0 p.u.
- GEN2: GENCLS H = 0 behind X'd 0.2 (OpenIPSL's infinite bus).
- LOAD: 50 MW + j10 Mvar.  OpenIPSL's PSS/E load is P at constant current
  and Q at constant impedance with a low-voltage characteristic; the
  reference runs set it to constant impedance (`a = 0, b = 1` in
  `reference/<NAME>_Z.mo`), gtopt-dynamics's default, so the comparison
  tests the unit, not the load model.
- 50 Hz; bolted fault at bus FAULT 2.00-2.15 s; 10 s.

`openipsl_psse.json` is that network; `<case>.dyn.json` the machine and
controls of one test, with the test's parameters (OpenIPSL names mapped
to gtopt fields).

| case | OpenIPSL test | units at GEN1 |
|---|---|---|
| genrou, genroe, gensal, gensae | `Machines.PSSE.<M>` | the machine alone |
| esst1a, ac8b, esdc1a, ieeex1, dc4b, esac1a, exac1, exac2, scrx, sexs, ieeet1 | `Controls.PSSE.ES.<M>` | GENROU / GENROE / GENSAL + the exciter |
| gast, ieeeg1 | `Controls.PSSE.TG.<M>` | GENROU + IEEET1 + the governor |
| hygov | `Controls.PSSE.TG.HYGOV` | GENSAL + SCRX + HYGOV |
| tgov1 | `Controls.PSSE.TG.TGOV1` | GENROE + TGOV1 |
| ieeest, pss2b | `Controls.PSSE.PSS.<M>` | GENROE + ESST1A (VOS 1 / 2) + the PSS |
| pss1a | `Controls.PSSE.PSS.IEEEST` with A3..A6 = 0 (`reference/PSS1A_Z.mo`) | GENROE + ESST1A + PSS1A |

Parameter notes:

- **ESDC1A** (test `KE = 0`, `VRMAX = 0`) and **IEEEX1** (`KE = 0`): PSS/E
  computes them at initialisation (OpenIPSL
  `calculate_dc_exciter_params`): VRMAX = SE2·E2 when KE <= 0, VRMIN =
  −VRMAX when VRMAX was 0, KE = VRMAX/(10·EFD0) − SE(EFD0).
  gtopt-dynamics takes them explicit; the cases hold OpenIPSL's values
  (ESDC1A: VRMAX 2.115, VRMIN −2.115, KE 0.147755; IEEEX1: KE 0.272457),
  checked against the OpenModelica initial point (VR0 = VRMAX/10).
- **AC8B**: VPIDMAX/VPIDMIN = ±inf in the test: unset (off).
- **HYGOV**: OpenIPSL's `h0`, `e0` (initial head, gate error) have no
  gtopt field: the defaults (1, 0) are the PSS/E steady state.

## References

`reference/<name>.csv.zst`: t, |V GEN1|, rotor angle δ [rad], Δω, EFD,
PMECH (governor tests), P, Q, XADIFD, VOTHSG (PSS tests), every 5 ms,
from OpenModelica 1.27.1 (`openmodelica/openmodelica:v1.27.1-minimal`,
MSL 4.0.0, DASSL tolerance 1e-9).  Regenerate:

    OPENIPSL=<checkout> WORK=<scratch> reference/run_openmodelica.sh [NAME ...]
    python -I reference/extract_reference.py <scratch> NAME ...

## Defects of OpenIPSL found (issue texts drafted, not posted)

1. **PSS2A test does not initialise in OpenModelica 1.27.1** (also the
   unmodified test): "division by zero at time 0, (a=1.93e-07) / (b=0),
   where divisor b expression is: if abs(pSS2A.Leadlag2.T1 −
   pSS2A.Leadlag2.T2) < 2.22e-16 then pSS2A.Leadlag2.K else 0.0", then
   "Failed to solve the initialization problem with global homotopy".
   `NonElectrical.Continuous.LeadLag` writes `if abs(T1 − T2) < eps then
   y = K·u; else y = TF.y; end if`: the backend solves the initial system
   for a variable through the coefficient of the first branch, 0 when T1
   ≠ T2.  Draft issue: *"Tests.Controls.PSSE.PSS.PSS2A fails to initialize
   in OpenModelica 1.27.1: division by zero from LeadLag's conditional
   equation (Leadlag2, T1 = 0.47, T2 = 0.07).  Writing the bypass as `y =
   if abs(T1 - T2) < eps then K*u else TF.y` (or removing the branch:
   TF with b = {K*T1, K}, a = {T2, 1} is already K for T1 = T2) avoids
   it."*  PSS2A stays validated against PSS/E through
   PowerSimulationsDynamics (`cases/psse_pss2a`).
2. **ESURRY test does not initialise in OpenModelica 1.27.1** (also the
   unmodified test): "Solving non-linear system 170 failed at time=0"
   after the default linear solver fails.  To diagnose in wave 2 (ESURRY
   is not implemented yet).  Draft issue: *"Tests.Controls.PSSE.ES.ESURRY
   fails at initialization in OpenModelica 1.27.1 (nonlinear system 170,
   time 0); the test is marked VerifiedModel."*
3. **ESDC1A VRMAX rule with KE > 0** (suspected, to confirm against the
   PSS/E PAGV2 §15.2.4 text): `calculate_dc_exciter_params` uses `V_RMAX
   := S_EE_2 + K_E_init` when VRMAX = 0 and KE > 0, a sum of a
   saturation factor and a gain, while the KE <= 0 branch uses the
   voltage SE2·E2; the dimensionally consistent value would be (SE2 +
   KE)·E2, the regulator output that holds EFD = E2.  The OpenIPSL test
   (KE = 0) does not reach this branch.  Draft issue: *"ESDC1A / IEEEX1 /
   DC exciters: with VRMAX = 0 and KE > 0, calculate_dc_exciter_params
   sets VRMAX = SE2 + KE; should it be (SE2 + KE)·E2 (the VR that holds
   EFD = E2, like the SE2·E2 of the KE <= 0 branch)?"*

## Licence of the data

The data derived from OpenIPSL (<https://github.com/OpenIPSL/OpenIPSL>),
BSD-3-Clause, Copyright (c) 2016-2026 Luigi Vanfretti, ALSETLab
(formerly SmarTS Lab) and contributors, stay under that licence:
[`LICENSE-OpenIPSL`](LICENSE-OpenIPSL).
