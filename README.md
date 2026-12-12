# gtopt-dynamics

[![License: AGPL v3 or later](https://img.shields.io/badge/licencia-AGPL--3.0--or--later-blue)](LICENSE)
[![Ecosistema gtopt](https://img.shields.io/badge/ecosistema-gtopt-blue)](https://github.com/gtopt-community/gtopt)

Herramientas de análisis eléctrico y de **estabilidad dinámica** para el
ecosistema [gtopt](https://github.com/gtopt-community/gtopt): flujo AC,
cortocircuito (IEC 60909), N-1, PV/QV, pequeña señal y un **simulador RMS
en el dominio del tiempo** comparable con PowerFactory RMS o NEPLAN. A
futuro, EMT.

## Principios (decisión del proyecto)

- **Integrar, complementar y mejorar lo existente.** Usar pandapower y
  power-grid-model para flujo AC e IEC 60909. ANDES, Dynawo, OpenIPSL,
  PowerSimulationsDynamics.jl y los estudios del CEN en PowerFactory se usan
  como referencias de validación.
- **Lo que haya que implementar se hace en C++26, siguiendo la estructura y
  la filosofía del modelo de datos de gtopt.** Los objetos dinámicos se
  referencian por `uid` a Bus/Generator/Line existentes. Los datos dinámicos
  van en un side-car `*.dyn.json`, con contratos daw-json, compatible ida y
  vuelta con `.dyr`. El ensamblado DAE (`*_dae.cpp`) es análogo al LP
  (`*_lp.cpp`). Los integradores van como plugins (`DaeSolverBackend`, al
  estilo de los solvers LP; SUNDIALS IDA opcional).
- **Licencias:** no se enlaza GPL ni LGPL en el núcleo (LGPL solo como plugin
  cargable, GPL solo como proceso externo de validación). Ver
  `docs/estado-del-arte.md` §5.6, [`LICENSING.md`](LICENSING.md) y el
  análisis de licencia dual en
  [gtopt](https://github.com/gtopt-community/gtopt).

## Documentos

- [`docs/solvers-dae.md`](docs/solvers-dae.md): formulación DAE, uso de
  la LU de gtopt, solver A (BDF + trapecio) y solver B (Chebyshev).
- [`docs/validacion-dae.md`](docs/validacion-dae.md): tablas de
  validación, convergencia y costo.
- [`docs/codigo-abierto-dae.md`](docs/codigo-abierto-dae.md): qué hacen
  los simuladores abiertos y qué se adoptó.
- [`docs/estado-del-arte.md`](docs/estado-del-arte.md): panorama open
  source y comercial, núcleo numérico RMS, datos del SEN (bases
  PowerFactory del CEN, modelos genéricos obligatorios en Infotécnica),
  benchmarks, modelo de datos C++ propuesto y plan por fases F0–F7 con
  compuertas de validación.

## Estado (diciembre 2026)

Entregado en F0, F1 y F3 (detalle en `docs/solvers-dae.md` y
`docs/validacion-dae.md`):

- **F0**: side-car `*.dyn.json` con contratos daw_json_link (GENCLS,
  GENROU, sexto orden, SEXS, IEEET1, TGOV1, STAB1, ZIP, eventos) y
  casos validados: OMIB y ThreeBusMulti de PowerSimulationsDynamics.jl,
  Kundur dos áreas, IEEE 9 barras clásico. Sin importador raw/dyr/DGS
  todavía (el DGS lo cubre `pf2gtopt` en gtopt).
- **F1**: flujo AC con `gtopt::acpf` (Newton sobre la LU dispersa de
  gtopt) e inicialización en estado estacionario de cada modelo
  (residuo inicial < 1e-13).
- **F3**: núcleo DAE residual con Jacobianos analíticos (verificados
  contra diferencias finitas), red Y-bus por inyección de corriente,
  eventos con funciones raíz y reinicialización algebraica
  consistente, y tres integradores detrás de `DaeSolverBackend`:
  - BDF de orden 1–5 y paso variable (solver A);
  - trapecio de paso fijo (línea base de PowerFactory);
  - colocación de Chebyshev por ventanas (solver B), con el Newton de
    la ventana desacoplado por la forma real de Schur (RADAU5).

  Todos los sistemas se factorizan con la **LU builtin de gtopt**, la
  de referencia; KLU, Eigen y SuperLU sólo si se piden con `--lu`, sin
  respaldo automático.

  Validación frente a PSS/E (errores de 6e-5 a 1e-3 rad) y frente a
  PowerFactory (Kundur, igual precisión que TOPS).

## Plan resumido

| Fase | Entregable | Compuerta |
|---|---|---|
| F0 | Side-car `*.dyn.json` — **hecho**; importadores raw/dyr/DGS, casos WECC pendientes | Ida y vuelta `dyr` idéntica |
| F1 | Y-bus y Newton PF en C++ (`gtopt::acpf`) — **PF hecho**; SC pendiente | ±1e-6 pu vs pandapower/MATPOWER |
| F2 | N-1 paralelo, PV/QV, SCR | vs ANDES/pandapower |
| F3 | Motor RMS (BDF + trapecio + Chebyshev, eventos), GENROU, SEXS, TGOV1, ZIP — **hecho (núcleo)** | SMIB/IEEE 9/Kundur vs PSS/E y PowerFactory — **cumplida** |
| F4 | Pequeña señal | Modos IEEE PES TR-18 ±1 % |
| F5 | IBR WECC (REGC/REEC/REPC), plugin IDA | Pruebas de modelos genéricos WECC |
| F6 | SEN completo, ECF del CEN, integración con gtopt-market/anax | Nadir/RoCoF vs ECF |

## Ecosistema

- **gtopt**: modelo de datos y planning JSON.
- **gtopt-market**: *snapshots* de 30 s → N-1 y estabilidad transitoria.
  Respuesta de frecuencia en lugar del CPF cuasi-estático.
- **gtopt-anax**: visualización de trayectorias.
- **gtopt-obs**: casos diarios del CEN.
