# HYGOV hydro governor vs PSS/E (PSD test 31)

Three-bus case of PowerSimulationsDynamics.jl test 31
(<https://github.com/NREL-Sienna/PowerSimulationsDynamics.jl>,
`test/test_case31_hygov.jl`, data in `test/benchmarks/psse/HYGOV/`,
BSD-3-Clause), with the PSS/E results that test ships
(`reference/psse_hygov_line_trip.csv`: t, |V102| [p.u.], rotor angle
[deg], speed deviation [p.u.] every 5 ms; PSS/E writes the trip instant
twice).  `reference/ThreeBusMulti.raw` / `ThreeBus_HYGOV.dyr` are the
PSS/E inputs as shipped.

- Bus 101: PSS/E GENCLS with H = 0 behind ZSORCE x = 1e-5 (`h = 0`,
  `"infinite_inertia": true`).
- Bus 102: GENROU + SEXS + HYGOV, 100 MW on 100 MVA (Pm0 = 1 p.u.).
  HYGOV: R 0.05, r 0.075, Tr 12, Tf 0.5, Tg 20.5, VELM 0.1, GMAX 1,
  GMIN 0, Tw 15, At 1.5, Dturb 0, qNL 0.08.
- Bus 103: 250 MW + j30 Mvar at constant impedance (PSD converts it;
  gtopt-dynamics's default).
- Event: line 101-102 trips at 1 s; 20 s.

PSD accepts its own trajectory against these PSS/E results within 1e-3
p.u. (|V|, ω) and 1e-2 rad (δ).  gtopt-dynamics matches them within
|V102| 2.0e-4 p.u., δ 6.2e-3 deg, Δω 3.4e-6 p.u.; the test ("HYGOV:
3-bus line trip vs PSS/E") requires 5e-4 p.u., 0.02 deg and 1e-5 p.u.

## Licence of the data

The data derived from PowerSimulationsDynamics.jl
(<https://github.com/NREL-Sienna/PowerSimulationsDynamics.jl>),
BSD-3-Clause, Copyright (c) 2020, 2023 Alliance for Sustainable Energy,
LLC and The Regents of the University of California, stay under that
licence:
[`LICENSE-PowerSimulationsDynamics`](LICENSE-PowerSimulationsDynamics).
