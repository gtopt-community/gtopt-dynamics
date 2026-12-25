English | [Español](README.es.md)

# PSS/E reference trajectories (ThreeBusMulti)

- `TEST_GENROU.csv`, `TEST_GENROU_NO_SAT.csv`: t [s], rotor angle of the
  GENROU at bus 102 [degrees] (no header row);
- `SEXS_RESULTS.csv`: t, V102, P101-103, Q101-103, P103-101, Q103-101,
  Vf, τm (GENROU + SEXS).

Event: outage of line 101-102 at t = 1 s; constant-impedance loads.
Copied unchanged from
[PowerSimulationsDynamics.jl](https://github.com/NREL-Sienna/PowerSimulationsDynamics.jl)
(commit 03acde980e), `test/benchmarks/psse/{GENROU,SEXS}/`.

License: BSD 3-Clause, Copyright (c) 2020, 2023 Alliance for Sustainable
Energy, LLC and The Regents of the University of California.

## Licence of the data

The data derived from PowerSimulationsDynamics.jl
(<https://github.com/NREL-Sienna/PowerSimulationsDynamics.jl>),
BSD-3-Clause, Copyright (c) 2020, 2023 Alliance for Sustainable Energy,
LLC and The Regents of the University of California, stay under that
licence:
[`../LICENSE-PowerSimulationsDynamics`](../LICENSE-PowerSimulationsDynamics).
