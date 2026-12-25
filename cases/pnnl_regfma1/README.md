# PNNL REGFM_A1 validation cases

PNNL's seven validation cases of the WECC droop grid-forming inverter
model REGFM_A1 (W. Du, Y. Liu, F. K. Tuffner, R. Huang, Z. Huang,
"Model Specification of Droop-Controlled Grid-Forming Inverters
(REGFM_A1)", PNNL, 2021; W. Du et al., IEEE Trans. Power Delivery
39(3):1736-1748, 2024): a 0.1 MVA converter at bus 401 behind a short
line from an ideal source at bus 601 (S_b = 0.1 MVA, 60 Hz).

| case | event at 3 s |
|---|---|
| VoltStepDown / VoltStepUp | source voltage to 0.95 / 1.05 p.u. |
| FreqStepDown / FreqStepUp | source frequency to 59.8 / 60.2 Hz |
| Fault01s / Fault05s | bus 401 fault, Rf = 0.001 ohm, cleared after 0.1 / 0.5 s |
| Fault05sHI | the same with Rf = 0.032 ohm, 0.5 s |

Files:

- `make_cases.py`: writes `pnnl_regfma1.json` and the `<case>.dyn.json`
  (and the variants of the current limiter, see below); with an
  OpenIPSL checkout it also rewrites `reference/pnnl_<case>.csv`.
- `reference/pnnl_<case>.csv`: PNNL's PSS/E 36.4 results (BSD-3-Clause,
  `reference/LICENSE.md`), from OpenIPSL's
  `Resources/data/PNNL-Reference`; t [s], P, Q, V, I [p.u. on 0.1 MVA],
  SPD [p.u.].
- `reference/openipsl_<case>.csv`: the same cases in OpenIPSL
  (`OpenIPSL.Tests.GFCs.GFMs.REGFMA1.PNNL`) run in OpenModelica 1.27.1
  (dassl, tolerance 1e-9, 1 ms), plus `Fault01sVR`, `Fault05sVR`,
  `Fault05sHIVR` (virtual-resistor limiter) and `Fault05sHINoLimit` (no
  limiter) of `reference/PNNL_Limiters.mo`.  Regenerate with
  `reference/run_openmodelica.sh` (docker image
  `openmodelica/openmodelica:v1.27.1-minimal`; one omc at a time) and
  `reference/select_columns.py`.

Test: `test/source/test_gfm.cpp` ("REGFM_A1: PNNL validation cases vs
PSS/E 36.4", "REGFM_A1: PNNL cases vs OpenIPSL ...").  Errors are the
maximum |gtopt − reference| over 0-10 s, skipping 5 ms before and 15 ms
after each event (PSS/E's 4.2 ms step and its double sample at events).

## gtopt vs PSS/E 36.4 (PNNL)

| case | P | Q | V | I | SPD |
|---|---|---|---|---|---|
| VoltStepDown | 1.7e-4 | 9.2e-4 | 2.9e-5 | 3.1e-4 | 1.4e-6 |
| VoltStepUp | 2.6e-4 | 9.3e-4 | 3.3e-5 | 5.8e-4 | 2.2e-6 |
| FreqStepDown | 3.5e-3 | 8.6e-4 | 3.6e-5 | 3.6e-3 | 4.6e-5 |
| FreqStepUp | 3.6e-3 | 8.0e-4 | 2.6e-5 | 3.6e-3 | 4.6e-5 |
| Fault01s | 3.0e-2 | 1.7e-2 | 5.0e-4 | 2.5e-2 | 6.2e-4 |
| Fault05s | 3.5e-2 | 2.4e-2 | 5.4e-4 | 2.8e-2 | 7.1e-4 |
| Fault05sHI | 3.1e-2 | 1.2e-2 | 3.4e-4 | 2.6e-2 | 7.7e-4 |

(P, Q, I in p.u. on 0.1 MVA, V and SPD in p.u.)  The fault errors are
those of OpenIPSL itself against PSS/E (P 4.4e-2 on Fault05s, I 4.2e-2
and SPD 8.6e-4 on Fault05sHI, same skip windows): both DAE tools agree
with each other far closer than with PSS/E's fixed half-cycle step
through the fault.  Tolerances: steps P/Q/I 0.01, V 0.002, SPD 1e-4;
faults P/Q/I 0.04, V 0.002, SPD 1e-3.

## gtopt vs OpenIPSL (OpenModelica 1.27.1)

| case | limiter | P | Q | V | I | SPD |
|---|---|---|---|---|---|---|
| VoltStepDown | clamp | 8.7e-5 | 4.6e-4 | 1.2e-5 | 1.7e-4 | 1.7e-6 |
| VoltStepUp | clamp | 1.4e-4 | 4.9e-4 | 1.2e-5 | 3.0e-4 | 1.9e-6 |
| FreqStepDown | clamp | 2.9e-3 | 7.8e-4 | 1.7e-5 | 3.0e-3 | 2.6e-5 |
| FreqStepUp | clamp | 3.0e-3 | 7.1e-4 | 1.5e-5 | 3.0e-3 | 2.6e-5 |
| Fault01s | clamp | 1.3e-4 | 9.5e-5 | 6.9e-5 | 1.3e-4 | 4.0e-6 |
| Fault05s | clamp | 1.6e-2 | 3.4e-3 | 4.1e-4 | 1.6e-2 | 1.1e-5 |
| Fault05sHI | clamp | 1.0e-2 | 2.0e-3 | 6.5e-5 | 1.1e-2 | 1.5e-5 |
| Fault01sVR | virtual resistor | 1.1e-4 | 1.3e-4 | 1.1e-4 | 1.2e-4 | 2.0e-6 |
| Fault05sVR | virtual resistor | 3.1e-2 | 2.6e-2 | 6.6e-4 | 3.8e-10 | 6.0e-5 |
| Fault05sHIVR | virtual resistor | 2.6e-4 | 3.3e-3 | 2.2e-4 | 5.9e-4 | 5.1e-6 |
| Fault05sHINoLimit | none | 7.0e-4 | 4.1e-4 | 1.2e-3 | 2.6e-4 | 1.6e-5 |

With the virtual resistor the 0.5 s faults end in pole slips at
|I| = Imax after clearing, in both tools.  Fault05sVR keeps slipping and
is compared up to 3.65 s (its first slip); Fault05sHIVR resynchronises
and is compared outside [3.65, 4.3] s.  The largest remaining errors
(Fault05s, Fault05sVR) sit on the steep recovery right after clearing,
where a few ms of difference in the limiter exit is a large sample
error.

## Licence of the data

The data derived from OpenIPSL (<https://github.com/OpenIPSL/OpenIPSL>),
BSD-3-Clause, Copyright (c) 2016-2026 Luigi Vanfretti, ALSETLab
(formerly SmarTS Lab) and contributors, stay under that licence:
[`LICENSE-OpenIPSL`](LICENSE-OpenIPSL).
