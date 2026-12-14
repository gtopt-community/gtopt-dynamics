[English](README.md) | Español

# Trayectorias de referencia PSS/E (ThreeBusMulti)

- `TEST_GENROU.csv`, `TEST_GENROU_NO_SAT.csv`: t [s], ángulo del rotor
  del GENROU de la barra 102 [grados] (sin encabezado);
- `SEXS_RESULTS.csv`: t, V102, P101-103, Q101-103, P103-101, Q103-101,
  Vf, τm (GENROU + SEXS).

Evento: salida de la línea 101-102 en t = 1 s; cargas de impedancia
constante.  Copiado sin cambios de
[PowerSimulationsDynamics.jl](https://github.com/NREL-Sienna/PowerSimulationsDynamics.jl)
(commit 03acde980e), `test/benchmarks/psse/{GENROU,SEXS}/`.

Licencia: BSD 3-Clause, Copyright (c) 2020, 2023 Alliance for Sustainable
Energy, LLC and The Regents of the University of California.
