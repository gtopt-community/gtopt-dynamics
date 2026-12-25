# PSS2A / PSS2B vs PSS/E (PSD tests 52 and 53)

One-machine infinite-bus case of PowerSimulationsDynamics.jl tests 52
(PSS2A) and 53 (PSS2B) (<https://github.com/NREL-Sienna/PowerSimulationsDynamics.jl>,
`test/test_case52_pss2a.jl`, `test_case53_pss2b.jl`, data in
`test/benchmarks/psse/PSS2A/` and `PSS2B/`, BSD-3-Clause), with the PSS/E
results those tests ship (`reference/pss2a_results_psse.csv`,
`pss2b_results_psse.csv`: t, Pe, |V1|, ω every 5 ms).
`reference/OMIB.raw` / `OMIB_GENCLS.dyr` are the PSS/E inputs as
shipped (the dyr has GENCLS: PSD replaces the machine and adds the
controls in the test script, as here).

- Bus 1: GENROU (H 4, D 0, Xd = Xq 2.2, X'd = X'q = X'' 0.3, Xl 0.2,
  T'd0 7, T'q0 0.4, no saturation) + SEXS (TA/TB 1, TB 1, K 120, TE 0.4,
  ±10) + PSS2A (ICS1 speed, ICS2 electrical power, M 5, N 1, TW1 = TW2 =
  TW3 1.5, TW4 0 (bypassed), T6 0, T7 1.5, KS2 0.1875, KS3 1, T8 0.5,
  T9 0.1, KS1 2, T1 = T3 0.59451, T2 = T4 0.0447, VST ±0.1); PSS2B adds
  T10 = T11 1 and the input limits VSI1 [-0.00055, 0.00035], VSI2
  [0.895, 0.915] (Pe0 = 0.9 sits inside).  90 MW.
- Bus 2: GENCLS H = 0 behind x 1e-5 (ZSORCE 0.01 on 100 000 MVA).
- Line x 0.45; 60 Hz.
- Event: `reference_change` of the SEXS Vref to 1.04691 at 1 s; 20 s.

The machine keeps PSD's T''d0 = T''q0 = 999 with X''d = X'd, X''q = X'q:
PSS/E's "no damper" convention.  The damper states then decouple
exactly, and `--check` gives a `degenerate.damper` warning instead of
the `range.order` error of T' < T''.

gtopt-dynamics vs PSS/E (PSD's acceptance: Pe 5e-3, |V| 2e-3, ω 1e-4):

| model | Pe [p.u.] | \|V1\| [p.u.] | ω [p.u.] |
|---|---|---|---|
| PSS2A | 3.6e-5 | 1.3e-5 | 5.9e-7 |
| PSS2B | 1.2e-4 | 2.8e-5 | 1.7e-6 |

## Licence of the data

The data derived from PowerSimulationsDynamics.jl
(<https://github.com/NREL-Sienna/PowerSimulationsDynamics.jl>),
BSD-3-Clause, Copyright (c) 2020, 2023 Alliance for Sustainable Energy,
LLC and The Regents of the University of California, stay under that
licence:
[`LICENSE-PowerSimulationsDynamics`](LICENSE-PowerSimulationsDynamics).
