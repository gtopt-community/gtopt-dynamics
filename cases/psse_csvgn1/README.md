# CSVGN1 static var compensator vs PSS/E (PSD test 49)

Three-bus case of PowerSimulationsDynamics.jl test 49
(<https://github.com/NREL-Sienna/PowerSimulationsDynamics.jl>,
`test/test_case49_csvgn1.jl`, data in
`test/benchmarks/psse/CSVGN1/`, BSD-3-Clause), with the PSS/E results
that test ships (`reference/psse_csvgn1_load_step.csv`: t, |V1|, |V2|,
|V3| [p.u.] every 0.1 ms).  `reference/3_BUS_System.raw` / `.dyr` are
the PSS/E inputs as shipped.

- Bus 1: PSS/E GENCLS with H = 0, which PSS/E takes as an
  infinite-inertia EMF behind ZSORCE (X = 0.24 on its 666.6 MVA MBASE),
  not a fixed terminal voltage (gtopt's `h = 0`): here `h = 0` with
  `"infinite_inertia": true`, `mbase` 666.6, `xdp` 0.24.  Then the 1-2 transformer (x =
  0.0255, ratio 0.9524 at bus 1).
- Bus 2: 455 MW + j1 Mvar load; bus 3: 140 MW + j95 Mvar load and the
  CSVGN1 holding 1.015 p.u. (a P = 0 generator in the load flow).
- Loads at constant impedance (PSD converts them; gtopt's default).
- CSVGN1: K 20, T1 0, T2 1, T3 0.154833, T4 1, T5 0.005167, RMIN 0,
  VMAX 1, VMIN 0, CBASE 60 Mvar, MBASE 500 Mvar (the values of the PSD
  test; the dyr only carries the GENCLS).
- Event: the bus-2 load steps from 455 MW to 400 MW at 5 ms.  The
  load is a constant impedance fixed at the load-flow voltage V2 =
  1.04728, so the step is a conductance ΔG = −0.55/V2² = −0.501461 p.u.
  (with −0.55, i.e. 55 MW at 1 p.u., the voltage jump is V2² = 9.7 %
  larger than in PSS/E); 70 ms.

PSD accepts its own trajectory against these PSS/E results within 1e-3
p.u. on each |V|.  gtopt-dynamics matches them within 1.9e-6 p.u.
(|V1| 6.8e-7, |V2| 1.2e-6, |V3| 1.9e-6); the test
("CSVGN1: 3-bus load step vs PSS/E") requires 1e-5.

## Licence of the data

The data derived from PowerSimulationsDynamics.jl
(<https://github.com/NREL-Sienna/PowerSimulationsDynamics.jl>),
BSD-3-Clause, Copyright (c) 2020, 2023 Alliance for Sustainable Energy,
LLC and The Regents of the University of California, stay under that
licence:
[`LICENSE-PowerSimulationsDynamics`](LICENSE-PowerSimulationsDynamics).
