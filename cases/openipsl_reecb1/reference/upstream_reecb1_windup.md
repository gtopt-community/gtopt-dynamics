# Upstream report: OpenIPSL REECB1 PIs wind up

Status: posted with the owner's approval as OpenIPSL/OpenIPSL#482 (2026-12-07).
(Checked against OpenIPSL 46b137b.)

## Title

REECB1: the PIQ and PIV PIs have no anti-windup (an integrator followed by a
limiter); Iqcmd stays at Iqmax after the fault clears

## Body

`OpenIPSL.Electrical.Renewables.PSSE.ElectricalController.REECB1` builds its
two PI controllers from `Modelica.Blocks.Continuous.Integrator` plus a
`Limiter` or `VariableLimiter` on the sum. The integrator state has no limit
and no hold:

- PIQ: `integrator` (k = Kqi), `gain` (Kqp), `add2`, `limiter2` [Vmin, Vmax].
- PIV: `integrator1` (k = Kvi), `gain1` (Kvp), `add5`, `variableLimiter2`
  [Iqmin, Iqmax].

The only hold is the voltage-dip freeze.  REECA1 uses `PIwithVariableLimiter`
and `PIwithNoVariableLimiter` for the same two PIs.  Their anti-windup was
reworked in #467 / #476.  The WECC REEC_B block diagram (REMTF 2014) draws
both PIs with non-windup limits, the same as REEC_A.

With the PI in the signal path (QFunctionality 2 or 3), the state integrates
far beyond the limit during a fault.  After the clearing, Iqcmd stays at its
limit until the state unwinds, and the terminal voltage rises.

### Reproducer

The models are in `REECB1_Z.mo`:

- `SMIBREECB1` is the SMIB of the REECA1 unit tests (`SMIBREECA1`, 60 Hz, a
  fault at 2.0 to 2.15 s), with `PV` (REGCA1 + REECB1) in place of `Wind`.
- The test models use the REECA1 test data of the same names.
- REECB1 has no unit tests in OpenIPSL.

Run them in OpenModelica 1.27.1:

```bash
OPENIPSL=<checkout> WORK=<scratch> ./run_openmodelica.sh
python3 windup_check.py <scratch>
```

The output of `windup_check.py`, with all values in p.u.:

| Test | PIV state max | PIV output max | Iqcmd at 2.2 s | Filtered Vt max |
|---|---|---|---|---|
| REECB1VoltageControl (QF = 2, Kvp 0.5, Kvi 120) | 6.457 at 2.159 s | 1.100 | 1.100 | 1.505 at 2.266 s |
| REECB1VoltageControlP (same, P priority) | 9.768 at 2.174 s | 1.067 | 1.056 | 1.500 at 2.342 s |
| REECB1VoltageQControl (QF = 3, + Kqp 0.5, Kqi 20) | 4.845 at 2.156 s | 1.100 | 1.100 | 1.489 at 2.228 s |

- PIQ state in REECB1VoltageQControl: −3.449 against its limits
  [0.9, 1.1].
- REECA1 with the same data (`REECA1VoltageControl`) has Iqcmd −0.263 p.u.
  at 2.2 s. Its voltage peak is 1.508 p.u. at 2.159 s, the clearing
  transient, and it falls right after.  REECB1 instead holds Iqcmd = Iqmax
  for about 0.1 s and peaks at 1.505 p.u. at 2.266 s.
- These are the symptoms #476 describes for REECA1 in Dymola before its
  fix: the state wound up to 5.3 p.u. and Iqcmd stayed on Iqmax for 0.1 s
  after the fault.

### Expected

The REECB1 PIs should behave like REECA1's: a non-windup PI that holds the
state at the limit. The likely fix is to reuse `PIwithVariableLimiter` (PIV)
and `PIwithNoVariableLimiter` / `PIwithVariableLimiter` (PIQ) from REECA1.

An independent implementation with a non-windup PI (gtopt-dynamics, REEC_B)
equals its own REEC_A to 1e-7 p.u. in these three tests.  That REEC_A
follows OpenIPSL REECA1 with the same data within 2.4e-3 p.u. in Vt at
default tolerance.  REEC_B and REEC_A coincide here because the VDL tables
are flat above Imax and Thld = 0.

### Other REECB1 notes (separate issues if wanted)

- **Vref0 as the voltage reference with VFLAG = 0.** With VFLAG = 0 the
  `VFlag` switch feeds Vref0 (the constant `VReF0`) to the PIV as the
  voltage reference.  WECC REEC_B uses the Q reference there: Qext, or the
  power factor reference with PFFLAG = 1.
- **Tiq lag initial value.** The Tiq lag starts at Iqcmd0 − Iqinj0 while its
  input is Qext/V = Iqcmd0. When Vref0 ≠ V0 the model does not start in
  steady state: in REECB1VoltageDipInjection Iqcmd drifts by 8.8e-3 p.u.
  over 6 s.
