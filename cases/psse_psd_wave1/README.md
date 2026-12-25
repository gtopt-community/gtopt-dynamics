# psse_psd_wave1: one machine on the PSD.jl 3-bus network

A 100 MW unit at bus 102 and a slack at bus 101 feed 250 MW + j30 Mvar
(constant impedance) at bus 103; line 101-102 trips at 1 s and the run
lasts 20 s.  The same network (`psse_psd_wave1.json`) takes one dynamic
file per model:

| files | model under test | reference |
|---|---|---|
| `genroe`, `genroe_high_sat`, `gensae` | GENROE, GENSAE | PSS/E traces of PowerSimulationsDynamics.jl |
| `esac1a`, `esac1a_sat`, `gast` | ESAC1A, GAST | PSS/E traces of PowerSimulationsDynamics.jl |
| `andes_<model>` | ESST1A, ESDC1A, IEEEX1, ESAC1A, EXAC1, EXAC2, ESAC8B, GAST | our own runs of ANDES 2.0.0 (EXAC2: none, ANDES does not start it) |

## Source and licence

- The network, the machine data and the PSS/E traces come from the test
  suite of
  [PowerSimulationsDynamics.jl](https://github.com/NREL-Sienna/PowerSimulationsDynamics.jl)
  (tests 16, 19, 20 and 21), BSD-3-Clause:
  [`LICENSE-PowerSimulationsDynamics`](LICENSE-PowerSimulationsDynamics).
- The exciter parameters of the `andes_*.dyn.json` files are those of the
  OpenIPSL tests, BSD-3-Clause
  ([`../openipsl_psse`](../openipsl_psse/README.md)); GAST uses the
  PowerSimulationsDynamics.jl set.
- `reference/andes_*.csv.zst` is the output of running the ANDES program
  on those inputs.  No ANDES case file or source code is here.

## Reproduce

```bash
gtopt_dyn --case psse_psd_wave1.json --dyn esac1a.dyn.json --t-end 20
```

[`reference/README.md`](reference/README.md) has the ANDES command
(`run_andes_wave1.py`), the changed limits and the agreement per model.

Tests: `test/source/test_psse_psd_wave1.cpp` compares each trace;
`test/source/test_root_policy.cpp` also uses most of the dynamic files.
