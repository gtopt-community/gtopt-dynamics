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

Origin: P. Kundur, *Power System Stability and Control*, McGraw-Hill,
1994, Example 12.6.
