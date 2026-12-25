# psse_psd_wave1 references

## PSS/E traces (PowerSimulationsDynamics.jl test data, BSD-3)

`ThreeBusMulti.raw`, `ThreeBus_*.dyr` and `TEST_*.csv` / `GAST_TEST.csv`
come from the PowerSimulationsDynamics.jl test suite (NREL-Sienna,
BSD-3-Clause; `../LICENSE-PowerSimulationsDynamics`), tests 16, 19, 20 and 21.  These are PSS/E outputs for the 3-bus network with line 101-102 tripped at
t = 1 s; δ is in degrees.

## ANDES 2.0 traces (`andes_<model>.csv.zst`)

ANDES 2.0.0 (GPL-3, run as an external program; never linked or imported
by gtopt-dynamics, and none of its files is here) on the same network and event, produced
by `run_andes_wave1.py`:

```bash
python -I run_andes_wave1.py ThreeBusMulti.raw <out dir> [model ...]
zstd -19 <out dir>/andes_<model>.csv -o andes_<model>.csv.zst
```

The parameter values come from `cases/openipsl_psse/<model>.dyn.json`
(the OpenIPSL test sets), on GENROU 102 with saturation
(S(1.0) = 0.1, S(1.2) = 0.8); gtopt runs `../andes_<model>.dyn.json`.
Columns: t, |V102|, δ (rad), ω (p.u.), EFD, PM.

Notes found while making the traces:

- ANDES dyr records are positional in ANDES' own order
  (`andes/io/psse-dyr.yaml`).  For ESST1A and ESAC1A that order is not
  the PSS/E CON order (`run_andes_wave1.py` writes them in ANDES order).
- ESDC1A: VRMAX = 2.115 of the OpenIPSL test is below VR0 of this
  machine.  Both tools use the IEEEX1 test limits (±3.9).  With the
  limiter option `allow_adjust` on (the default), ANDES 2.0 fails in
  `do_adjust_upper` (`'float' object does not support item
  assignment`), so the script turns `allow_adjust` off for every model.
  No limit is adjusted in any run.
- EXAC2: ANDES 2.0 fails to initialise this case and then never finishes
  the time-domain run, so there is no EXAC2 trace.  EXAC2 is validated
  against OpenIPSL only.
- ESAC1A: VR0 of this machine is above the OpenIPSL VRMAX = 3, so both
  tools use ±10 (with ±3 the gtopt case does not start in equilibrium).
- GAST: the OpenIPSL set has AT = 0.9, below PM0 = 1.0 of this machine,
  so there is no steady state; ANDES reports a failed initialisation and
  still integrates.  The ANDES GAST trace therefore uses the PSS/E
  `GAST_TEST` parameters (`../gast.dyn.json`).
- `ss.TDS.initialized` is true even when ANDES prints
  "Initialization FAILED": check the log, not the flag.

Agreement (max error, test `test_psse_psd_wave1.cpp`): ESST1A, IEEEX1,
EXAC1 and ESAC8B agree with gtopt to |V102| ≤ 1.1e-3, δ ≤ 5.8e-3 rad,
Δω ≤ 3.4e-5 and EFD ≤ 6.1e-2 p.u.

Where ANDES 2.0 differs from the PSS/E-verified references on this case:

- GAST: ANDES vs the PSS/E `GAST_TEST` trace of the same case, δ max
  error 8.1°.  gtopt vs PSS/E: 0.018°.
- ESAC1A: after the trip ANDES drops EFD from 2.15 to 0.57 p.u. and swings
  at 0.08 Hz.  gtopt matches OpenIPSL ESAC1A to 5e-6 and PSS/E (PSD test
  20) to 0.017°.
- ESDC1A: ANDES drifts to |V102| = 0.85 in 20 s.  gtopt matches OpenIPSL
  ESDC1A to 5e-6.

## Licence of the data

The data derived from PowerSimulationsDynamics.jl
(<https://github.com/NREL-Sienna/PowerSimulationsDynamics.jl>),
BSD-3-Clause, Copyright (c) 2020, 2023 Alliance for Sustainable Energy,
LLC and The Regents of the University of California, stay under that
licence:
[`../LICENSE-PowerSimulationsDynamics`](../LICENSE-PowerSimulationsDynamics).
