# IEEEST stabiliser vs PSS/E (PSD test 30)

Three-bus case of PowerSimulationsDynamics.jl test 30
(<https://github.com/NREL-Sienna/PowerSimulationsDynamics.jl>,
`test/test_case30_ieeest.jl`, data in `test/benchmarks/psse/IEEEST/`,
BSD-3-Clause), with the PSS/E results that test ships
(`reference/IEEEST_SEXS_RESULTS_{NOFILT,FILT}.csv`: t, Efd, |V102|
[p.u.] every 5 ms; PSS/E writes the trip instant twice).  The `.raw` /
`.dyr` are the PSS/E inputs as shipped.

- Bus 101: PSS/E GENCLS with H = 0 behind ZSORCE x = 1e-5 (`h = 0`,
  `"infinite_inertia": true`).
- Bus 102: GENROU (S(1.0) 0.1, S(1.2) 0.8) + SEXS + IEEEST on speed
  (ICS 1), 100 MW.  `psse_ieeest_nofilt.dyn.json`: no filter, T4 0.02,
  T5 = T6 = 1.65, KS 100.  `psse_ieeest_filt.dyn.json`: A1 1.013, A2
  0.013, A5 1.013, A6 0.113, T2 0.02, T5 = T6 = 1.65, KS 3.  LSMAX/LSMIN
  ±0.1, no cut-off.
- Bus 103: 250 MW + j30 Mvar at constant impedance.
- Event: line 101-102 trips at 1 s; 20 s.

PSD accepts its own trajectory against these PSS/E results within 1e-2
p.u. on Efd and |V102|.  gtopt-dynamics matches them within Efd
3.2e-4 / 3.1e-4 p.u. and |V102| 1.8e-4 p.u. (without / with the filter);
the test ("IEEEST: 3-bus line trip vs PSS/E") requires 1e-3 and 5e-4.

## Licence of the data

The data derived from PowerSimulationsDynamics.jl
(<https://github.com/NREL-Sienna/PowerSimulationsDynamics.jl>),
BSD-3-Clause, Copyright (c) 2020, 2023 Alliance for Sustainable Energy,
LLC and The Regents of the University of California, stay under that
licence:
[`LICENSE-PowerSimulationsDynamics`](LICENSE-PowerSimulationsDynamics).
