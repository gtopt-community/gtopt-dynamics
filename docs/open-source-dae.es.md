[English](open-source-dae.md) | Español

# Simuladores RMS de código abierto: qué copiar y qué no

Resumen del relevamiento de herramientas abiertas de estabilidad
transitoria (diciembre 2026). Sirve de justificación para el diseño del
núcleo DAE de gtopt-dynamics (`docs/solvers-dae.md`).

## Conclusión principal

Ningún código abierto hace hoy el trabajo de PowerFactory RMS a escala
de un sistema nacional (miles de barras, cientos de controles, eventos y
relés) con validación publicada. Las piezas existen, pero repartidas.

## Patrón industrial

Los dos desarrollos serios en C++ convergen en la misma receta:

- **Dynawo** (RTE, MPL-2.0, C++/Modelica);
- **GridKit** (ORNL, BSD, C++20, validado contra PowerWorld hasta
  10 000 barras).

La receta:

- DAE en forma residual F(t, x, x', y) = 0, resuelta en forma
  simultánea (no particionada);
- integrador: BDF de orden y paso variables (SUNDIALS IDA), o bien
  trapecio / Euler implícito de paso fijo con un Newton externo (KINSOL);
- Newton "deshonesto": Jacobiano y factorización reutilizados entre
  iteraciones y pasos;
- Jacobianos analíticos o por diferenciación automática, LU dispersa
  (KLU);
- eventos por funciones raíz (zero-crossing), localización de la raíz y
  reinicialización algebraica consistente después de cada evento;
- referencia de frecuencia en el centro de inercia (COI);
- inicialización desde el flujo de potencia.

**PowerFactory RMS** y **ANDES** usan trapecio implícito simultáneo.

## Herramientas con algo único

| Herramienta | Licencia | Aporte |
|---|---|---|
| VeraGrid (ex GridCal) | MPL | BDF1–5 + trapecio, pequeña señal con ARPACK; único con importador DGS/DSL de PowerFactory |
| STEPS | MIT, C++ | único con HVDC LCC y relés UFLS/UVLS |
| OpenIPSL | BSD | ecuaciones Modelica de referencia (PSS/E) |
| PowerDynamics.jl | MIT | modelos de inversores y nodos |
| PowerSimulationsDynamics.jl | BSD-3 | ~30 modelos PSS/E con trayectorias PSS/E de referencia (`test/benchmarks/psse`) |
| GridKit | BSD | componentes C++ con Jacobianos analíticos |
| TOPS | MIT | trayectorias de referencia PowerFactory (IEEE 39 barras, Kundur dos áreas) |

## Licencias

- BSD / MIT / MPL: se pueden portar ecuaciones o enlazar código; MPL
  mantiene copyleft a nivel de archivo.
- GPL (ANDES, PSAT): solo como oráculo externo en otro proceso, nunca
  enlazado ni portado.
- KLU (LGPL): solo como plugin cargado en tiempo de ejecución (ya es así
  en `gtopt::sparse_lu`).

## Decisión para gtopt-dynamics

1. **Solver A:** BDF propio de orden 1–5 y paso variable, al estilo
   IDA/DASSL, sobre la LU dispersa de gtopt; más un modo trapezoidal de
   paso fijo como línea base PowerFactory/ANDES. IDA de SUNDIALS queda
   como backend opcional detrás de `DaeSolverBackend`.
2. **Ecuaciones:** se portan desde PowerSimulationsDynamics.jl
   (GENROU, SEXS, …) y TOPS (modelo de sexto orden de PowerFactory), con
   atribución.
3. **Validación:** trayectorias PSS/E de PowerSimulationsDynamics.jl y
   PowerFactory de TOPS, guardadas como CSV pequeños con nota de
   licencia.
