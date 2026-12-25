English | [Español](README.es.md)

# Kundur two-area (TOPS validation version)

Data from `tops/ps_models/k2a_val.py` of
[TOPS](https://github.com/hallvar-h/TOPS) (MIT, commit 41d913dff6),
which reproduces the PowerFactory model of `powerfactory_model.pfd`:

- S_base = 900 MVA, 50 Hz, slack bus B3;
- 230 kV lines in p.u. per km on the 900 MVA base;
- G1–G4 with the sixth-order model (X''q = X''d, no saturation,
  D = 0) and the torque form of the swing equation;
- identical SEXS, TGOV1 and STAB1 controls on the four machines;
- constant-impedance loads and constant-admittance capacitors.

Event: bolted fault (1e6 p.u.) at B1 between 1.0 and 1.1 s. The
PowerFactory reference is in `reference/`.

Origen: P. Kundur, *Power System Stability and Control*, McGraw-Hill,
1994, ejemplo 12.6.

## `k2a_wave1.dyn.json`: the OpenIPSL wave 1 models end to end

Same network and fault, with the PSS/E models of OpenIPSL wave 1 on
the Kundur machines (control parameters from the OpenIPSL tests,
`cases/openipsl_psse/`): G1 GENROE + ESAC1A (VRMAX ±6: VR0 of G1
is above the OpenIPSL ±3) + TGOV1, G2 GENSAE + SCRX + TGOV1, G3
GENROE + ESST1A + GAST + PSS1A (the Kundur PSS gains: KS 20, TW 10 s,
(0.05, 0.02), (3, 5.4) s, speed input), G4 GENROU + ESDC1A (VRMAX
±5) + TGOV1; STAB1 PSS of the base case on G1, G2 and G4 (without
PSS the high-gain OpenIPSL exciters leave the inter-area mode
undamped).  GAST sits on G3: with GAST on G1 the 0.5 Hz inter-area
mode grows (relative speed 0.0030 pu at 2-6 s, 0.017 pu at 20-30 s);
on G3 it decays (0.0023 to 0.0001 pu).  Saturation S(1.0) = 0.05,
S(1.2) = 0.3, XL = 0.2.  No
external reference: the test (`test_openipsl_controls.cpp`) checks the
case validates, starts flat, rides through the fault and damps.

## `k2a_hydro_ieeeg3.dyn.json` / `k2a_hydro_hygov.dyn.json`: G4 hydro

The base case with G4 (700 MW on 900 MVA) turned into a hydro unit and
a +50 MW load step at bus 7 at 1 s (g = 0.0556 p.u. on 900 MVA) instead
of the fault; G1-G3 keep TGOV1, all four keep SEXS + STAB1.

- `k2a_hydro_ieeeg3`: PSS/E IEEEG3, TG 0.05 s, TP 0.04 s, UO/UC ±0.1
  p.u./s, PMAX 1, PMIN 0, σ 0.05, δ 0.3, TR 5 s, TW 1 s and the ideal
  lossless turbine of the IEEE 1973 report (a11 0.5, a13 1, a21 1.5,
  a23 1).  δ and TR follow Kundur's temporary-droop rule (§9.2:
  RT = [2.3 − (TW − 1)·0.15]·TW/TM = 0.19 for TM = 2H = 12.35 s, TR =
  [5 − (TW − 1)·0.5]·TW = 5 s), with margin on δ.
- `k2a_hydro_hygov`: the same unit on PSS/E HYGOV with the matching
  data (R 0.05, r 0.3, Tr 5 s, Tf 0.05 s, Tg 0.5 s, VELM 0.1, GMAX 1,
  GMIN 0, Tw 1 s, At 1, qNL 0, Dturb 0).  At rest h = 1 and q = g, so
  HYGOV's PMECH equals the gate, as IEEEG3's with a23 = 1: both reach
  the same steady state; the transients differ (HYGOV: filter + PI +
  gate servo and the nonlinear turbine; IEEEG3: pilot servo + dashpot +
  the linear water column).

`test_ieeeg3.cpp` ("Kundur two-area, G4 hydro, load step vs HYGOV")
runs both for 200 s and prints one table row each (nadir of G1 Δω and
its time, Δω at 200 s, G4 PMECH at 0, minimum, 200 s); it requires the
non-minimum-phase dip of G4 PMECH in both, nadirs within 25 % and the
same final Δω (5e-6 p.u.) and PMECH (0.1 %).  The test prints the
measured values; they are not repeated here.

## Licence of the data

The data derived from TOPS (<https://github.com/hallvar-h/TOPS>), MIT,
Copyright (c) 2022-present Hallvar Haugdal, stay under that licence:
[`LICENSE-TOPS`](LICENSE-TOPS).
