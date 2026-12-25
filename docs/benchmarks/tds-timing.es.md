[English](tds-timing.md) | Español

# Tiempos de corrida del simulador RMS: gtopt-dynamics frente a ANDES, PowerSimulationsDynamics.jl, Dynaωo y la literatura

Pregunta: ¿gtopt-dynamics es rápido o lento? Para responderla se
corrieron los mismos casos y eventos con las herramientas abiertas de
referencia en la misma máquina, en el mismo núcleo, y se juntaron los
tiempos publicados. Los tiempos son de simulación propiamente tal (el
lazo de integración). La carga de archivos, la inicialización y la
escritura de resultados se reportan aparte.

## 1. Veredicto

**Rápido.** En la misma máquina, el mismo núcleo y con los mismos
modelos, la fase de simulación de gtopt-dynamics es:

- **30–215× más rápida que ANDES 2.0** con el mismo integrador
  (trapecio de ½ ciclo, los mismos 1 200 pasos), y 28–315× con
  integradores adaptativos (BDF frente a `qndf` + numba). La ventaja
  baja con el tamaño (ANDES amortiza su costo fijo de Python por paso)
  pero sigue en ≈ 30× con 243 barras.
- **13–162× más rápida que PowerSimulationsDynamics.jl 0.16** con el
  trapecio de ½ ciclo, y 3–42× con integradores adaptativos (BDF frente
  a Rodas5P) en la falla, siempre en sesión caliente (sin JIT). En la
  corrida plana Rodas5P da 8 pasos en 10 s frente a 109 de gtopt (el
  `h_max` por defecto de gtopt es 0.1 s) y en Kundur queda empatado.
  IDA de PSD no pasa el despeje de una falla franca en ningún caso,
  y PSD no logra armar WECC 240 (su flujo de carga, §3.1).
- **El SEN completo (3 932 barras, 8 481 incógnitas)**: falla de 10 s
  en 0.77 s (BDF, rtol 1e-4) o 2.1 s (trapecio de ½ ciclo) en un
  núcleo, 5–13× más rápido que el tiempo real. Normalizado,
  20–54 ms por segundo simulado por cada 1 000 barras: el mismo orden
  que las mejores cifras mono-núcleo publicadas (TSAT 89, PETSc/IIT
  107, ePHASORSIM 33–74) y mejor que PSS/E (421) y RAMSES mono-núcleo
  (458). Ojo: el SEN de este informe sólo tiene máquinas, sin
  reguladores.

**Dónde es lento**: (1) la salida proyectada (valor por defecto) se
lleva 51–66 % del tiempo BDF y ≈ 15–28 % del trapecio; (2) el
trapecio hace 3.7–4.6 iteraciones de Newton por paso en la falla;
(3) Chebyshev es 4–7× más lento que BDF en los casos grandes; (4) la
evaluación del residuo de la red y las cargas (26–39 % del tiempo)
rearma las admitancias de rama en cada llamada. La LU gtopt-lu no es el
cuello de botella (15–25 %).

**Las 3 palancas** (§8): salida proyectada barata (−51–66 % en BDF,
medido), residuo de red con admitancias en caché (−15–25 %, estimado),
Newton del trapecio con test de tasa y sin descartar el iterado
(−35–40 % del trapecio en falla, estimado).

**Exactitud**: gtopt-dynamics BDF y trapecio quedan en 0.25–4.7 mrad
del ángulo relativo frente a una referencia estricta, Chebyshev bajo
0.05 mrad. Entre herramientas, con la misma forma de la ecuación de
oscilación (`options.swing: power`, la de ANDES y PSD), WECC 179 coincide
con ANDES en 0.3–0.4 mrad y con PSD en 1.2–1.5 mrad; WECC 240 difiere de
ANDES en 12–13 mrad (5.7 de desfase inicial; el resto, probablemente
SEXS / TGOV1, queda abierto).  Kundur e IEEE 14 conservan diferencias de
modelo de 20–60 mrad con una de las dos herramientas (§6).

## 2. Método

### 2.1 Máquina y carga

- Host de referencia: 2 × Intel Xeon Gold 6230 a 2.10 GHz (2 × 20 núcleos,
  sin SMT, 4 nodos NUMA), L2 1 MiB por núcleo, L3 2 × 27.5 MiB, 247 GiB;
  Ubuntu 26.04, kernel 7.0.0-44.
- La máquina es compartida y estaba cargada: carga media de 1 minuto
  entre 18 y 68 durante las corridas (40 núcleos).
  Por eso cada proceso se fija a **un solo núcleo** (`taskset -c 37`,
  N = 1 para todas las herramientas, y un hilo de BLAS / numba / Julia),
  con `nice -n 10`, y se repite. Se reportan la mediana y el mínimo. El
  mínimo es el mejor estimador del costo sin interferencia; la mediana
  muestra el ruido (en esta máquina, ±20–50 %).
- Todas las herramientas corrieron en secuencia en el mismo núcleo y en
  la misma tanda (`tools/tds_bench/run_all.sh`).
- Retemporización de gtopt (2026-12-07, `run_gtopt_final.sh`, 9
  repeticiones, mismo núcleo 37, carga media de 1 minuto 12–29): sólo
  gtopt-dynamics se volvió a medir; las cifras de ANDES, PSD y Dynaωo
  son de la tanda original. Las razones de §3.1 mezclan por eso dos
  sesiones de la misma máquina.

### 2.2 Versiones y opciones

| Herramienta | Versión | Build / entorno | Opciones |
|---|---|---|---|
| gtopt-dynamics | `0f22649` + temporizadores de fase en µs en `gtopt_dyn` | g++ 15.2, `Release` `-O3 -DNDEBUG -g`, gtopt `d13ef0b` (`gtopt.lock`); gtopt-lu, la LU de gtopt (la única usada) | BDF: rtol 1e-4, atol 1e-6, h_max 0.1 s (valores por defecto). Trapecio: paso fijo ½ ciclo (8.33 ms a 60 Hz, 10 ms a 50 Hz), tolerancia de Newton 1e-3. Chebyshev: `--cheb-linear schur`, N inicial 8, ventana inicial 20 ms, rtol 1e-4. Salida cada 10 ms, con y sin proyección consistente (`--consistent-output 1/0`) |
| ANDES | 2.0.0 (CPython 3.12.13, NumPy 2.5.5, SciPy 1.18.1, kvxopt 1.3.3.4, numba 0.68.1) | venv con uv | trapecio de paso fijo ½ ciclo (`fixt=1`, `shrinkt=1`, `honest=0`, KLU), con y sin `Runtime.numba=1`; `qndf` (orden variable, `reltol=1e-4`, `abstol=1e-6`); `PV.pv2pq=1` en las mediciones de este informe (límites de Q); el arnés toma ahora `ANDES_PV2PQ` (por defecto 0, como la carga de flujo de gtopt-dynamics sin `--lf-q-limits 1`), porque un límite de Q que solo ANDES aplica parece una diferencia de inicialización (unidad 3731 de WECC 240); carga PQ → impedancia constante (por defecto) |
| PowerSimulationsDynamics.jl (PSD) | 0.16.2 (PowerSystems 5.12.5, PowerNetworkMatrices 0.20.0, OrdinaryDiffEq 6.111.0, Sundials 6.3.0), Julia 1.11.9 | entorno privado, `-t 1` | `ResidualModel` + IDA (rtol 1e-4, atol 1e-6); `MassMatrixModel` + `Trapezoid` de paso fijo ½ ciclo; `MassMatrixModel` + `Rodas5P` (rtol 1e-4, atol 1e-6); `saveat = 0.01`; cargas a impedancia constante; la primera repetición de cada proceso (compilación JIT) se descarta |
| Dynaωo | 1.8.0 (binario Linux oficial) | `dynawo.sh jobs` | ejemplos DynaSwing incluidos (IDA orden 2 de Dynaωo); 10 s |

### 2.3 Fases medidas

1. **Carga**: lectura y armado del caso.
2. **Inicialización**: flujo de carga y condiciones iniciales dinámicas.
3. **Simulación**: el lazo de integración (cifra principal).
4. **Escritura** de resultados.

- gtopt-dynamics: temporizadores `steady_clock` alrededor de
  `load_network_case`+`load_dynamic_system` (1), `Simulation::build`
  (2), `Simulation::run` (3, su `wall_seconds`: incluye el setup del
  integrador y el muestreo de la trayectoria en memoria cada 10 ms) y
  la escritura CSV (4, no usada en las corridas de tiempo).
- ANDES: (1) `andes.load` + `setup`; (2) `PFlow.run` + `TDS.init`;
  (3) `TDS.run` (guarda cada paso en memoria; sin archivos, sin
  gráficos); el `import andes` (1.3–3.2 s) queda fuera.
- PSD: (1) `System(raw, dyr)`; (2) `Simulation(...)` (flujo de carga e
  inicialización); (3) `execute!` en sesión caliente (repeticiones 2 a
  6, la 1 incluye JIT).
- Dynaωo: no separa fases con resolución útil (su log tiene marcas de
  1 s). Se mide el lanzador completo con `stopTime = 0` (armado +
  inicialización) y con 10 s; la simulación es la diferencia. Incluye
  la escritura de curvas.

### 2.4 Casos y armonización de modelos

Para comparar velocidad a igual modelo, los casos PSS/E (raw + dyr de
ANDES y de PSD) se armonizaron con lo que el simulador de
gtopt-dynamics implementa hoy (GENROU, GENSAL, GENCLS, SEXS, IEEET1,
TGOV1, STAB1): `tools/tds_bench/harmonize.py` escribe un `.dyr` con sólo
esos registros y `make_cases.py` el `*.dyn.json` equivalente. IEEEG1,
HYGOV, IEEEST y las excitatrices que el esquema aún no simula se
eliminan en las tres herramientas (Efd y Pm constantes).

| Caso | Barras | Modelos dinámicos (todas las herramientas) | Barra en falla | Incógnitas gtopt / ANDES (x + y) / PSD |
|---|---|---|---|---|
| Kundur dos áreas | 10 | 4 GENROU + 4 TGOV1 | 7 | 56 / 148 / 52 |
| IEEE 14 | 14 | 5 GENROU + 3 TGOV1 | 9 | 67 / 170 / 64 |
| WECC 179 | 179 | 29 GENROU | 47 | 532 / 1 025 / 532 |
| WECC 240 | 243 | 103 GENROU + 103 SEXS + 31 TGOV1 + 37 GENCLS | 4005 | 1 477 / 4 381 / — |
| SEN (CENp8) | 3 932 | 22 GENROU + 97 GENSAL | 2240 (Alto Jahuel 220 kV) | 8 481 / — / — |

Notas de armonización:

- WECC 179: las 13 inyecciones `inj*_BL` son cargas negativas del raw;
  ANDES y PSD las pasan a impedancia constante en el tiempo, y
  gtopt-dynamics igual (`unmodeled_generator = constant_impedance`).
- WECC 240: los 37 generadores renovables (REGCA1/REECB1/REPCA1 en el
  dyr) se reemplazan por GENCLS (H = 3 s en su MBASE, D = 0,
  X'd = ZSORCE) en las tres herramientas. El raw de ANDES/PSD es la
  variante `PSS32_fixed_shunts` de PSD; el caso de gtopt sale de otra
  variante del mismo caso y el ángulo relativo inicial difiere en
  5 mrad.
- SEN (CENp8): caso nacional exportado de PowerFactory (DGS 7.0) por
  `pf2gtopt`; sólo máquinas (22 GENROU + 97 GENSAL), sin controles, y
  las unidades sin máquina a impedancia constante (con potencia
  constante la falla diverge). Sólo lo corre gtopt-dynamics: ANDES y
  PSD no leen DGS.
- Falla: trifásica franca, r = 0, x = 1e-4 p.u., aplicada a t = 1.0 s y
  despejada a t = 1.1 s, sin abrir líneas. En WECC 179 la barra 107
  (500 kV) se descartó porque ANDES no converge al aplicar la falla; se
  usa la 47 (230 kV, 16 ramas).

## 3. Resultados

### 3.1 Resumen: tiempo de simulación, falla de 10 s, un núcleo

Mínimo de 9 (gtopt) o 5 (ANDES, PSD, sesión caliente) repeticiones, en
ms de pared de la fase de simulación. gtopt con la salida proyectada
(valor por defecto); entre paréntesis sin proyección.

| Caso | gtopt BDF | gtopt trapecio ½ ciclo | ANDES trapecio ½ ciclo + numba | ANDES qndf + numba | PSD trapecio ½ ciclo | PSD Rodas5P | PSD IDA |
|---|---|---|---|---|---|---|---|
| Kundur (10 barras) | 6.8 ms (2.4 ms) | 18.7 ms | 4 013 ms | 2 145 ms | 234 ms | 26.9 ms | falla |
| IEEE 14 | 9.0 ms (3.1 ms) | 23.5 ms | 3 673 ms | 2 415 ms | 360 ms | 28.0 ms | falla |
| WECC 179 | 49.5 ms (17.7 ms) | 127 ms | 6 091 ms | 1 758 ms | 20 593 ms | 2 056 ms | falla |
| WECC 240 (243 barras) | 238 ms (116 ms) | 495 ms | 14 735 ms | 6 701 ms | no corre (†) | no corre (†) | no corre (†) |
| SEN (3 932 barras) | 769 ms (376 ms) | 2 133 ms | — | — | — | — | — |

(†) PSD 0.16.2 no logra armar WECC 240 con PowerSystems 5.12.5 /
PowerFlows 0.16.4: primero `KeyError` por 6 unidades fuera de servicio
sin registro dinámico (se sacaron de una copia del raw sólo para PSD,
`psd_drop_unmodeled.py`), luego una aserción en el reparto de la
potencia activa de la barra de referencia y, al ensancharle los
límites, un error en el reparto de la potencia reactiva de una barra
PV (`Remove power can't be larger than the total active power`). Se
dejó ahí: arreglar el flujo de carga de PSD queda fuera del alcance.

Razones (tiempo de la otra herramienta / tiempo de gtopt, mismo caso):

| Comparación | Kundur | IEEE 14 | WECC 179 | WECC 240 |
|---|---|---|---|---|
| ANDES trapecio + numba / gtopt trapecio (mismos 1 200 pasos) | 215× | 156× | 48× | 30× |
| ANDES qndf + numba / gtopt BDF | 315× | 268× | 36× | 28× |
| PSD trapecio / gtopt trapecio (mismos 1 200 pasos) | 13× | 15× | 162× | — |
| PSD Rodas5P / gtopt BDF | 4.0× | 3.1× | 42× | — |

En la corrida plana (sin evento) PSD con Rodas5P o IDA da 8–11 pasos en
10 s y gtopt BDF 109 (su `h_max` por defecto es 0.1 s). En Kundur plano
PSD Rodas5P queda prácticamente igual a gtopt BDF (3.3 ms frente a
2.8 ms; 1.0 ms sin proyección); en WECC 179 plano, 183 ms frente a
20.6 ms (6.9 ms sin proyección).

Dynaωo 1.8.0 sólo se corrió en sus propios ejemplos (sus modelos
Modelica no leen el `.dyr` armonizado), así que no entra en las razones.
Simulación = mínimo(lanzador con 10 s) − mínimo(lanzador con
`stopTime = 0`), 6 repeticiones:

| Ejemplo Dynaωo | Variables | Pasos | Armado + init (mín) | Simulación 10 s (diferencia de mínimos) |
|---|---|---|---|---|
| WSCC 9, falla | 233 | 193 | 499 ms | < 50 ms (bajo el ruido) |
| IEEE 14, falla | 443 | 711 | 390 ms | ≈ 510 ms |
| IEEE 57, falla | 1 003 | 656 | 420 ms | ≈ 1 250 ms |
| Kundur, cambio de consigna | n/d | n/d | 399 ms | < 50 ms (bajo el ruido) |

Las medianas de Dynaωo son muy ruidosas (la primera corrida del
IEEE 14 compila el modelo: 5–7 s).

### 3.2 Tablas por caso

Columnas: incógnitas del DAE (gtopt: x + y; ANDES: x + y; PSD: estados
del modelo de masa o residuo); pasos aceptados; iteraciones de Newton
(gtopt) o evaluaciones de f (PSD); factorizaciones LU; tiempo de
simulación (mediana y mínimo); µs por paso y ms por segundo simulado,
ambos calculados con el mínimo; inicialización y carga (medianas). Las
filas de ANDES no tienen Newton ni LU porque ANDES no las expone por
corrida. "init" de ANDES y PSD incluye el flujo de carga; con numba,
la inicialización de ANDES incluye la compilación JIT de numba
(≈ 1 s).


#### Kundur dos áreas, falla trifásica franca 1.0–1.1 s, 10 s

| Herramienta / integrador | incógnitas | pasos | Newton / f-evals | LU | simulación ms (mediana) | mín ms | µs/paso | ms por s simulado | init ms | carga ms |
|---|---|---|---|---|---|---|---|---|---|---|
| gtopt BDF | 56 | 156 | 391 | 49 | 7.6 | 6.8 | 43.7 | 0.7 | 0.7 | 2.0 |
| gtopt BDF (sin proyección) | 56 | 156 | 391 | 49 | 2.7 | 2.4 | 15.4 | 0.2 | 0.7 | 2.0 |
| gtopt Chebyshev | 56 | 33 | 229 | 173 | 27.5 | 25.1 | 761 | 2.5 | 0.7 | 2.0 |
| gtopt Chebyshev (sin proyección) | 56 | 33 | 229 | 173 | 22.3 | 20.1 | 608 | 2.0 | 0.7 | 1.9 |
| gtopt trapecio | 56 | 1200 | 4 574 | 92 | 21.1 | 18.7 | 15.6 | 1.9 | 0.7 | 1.9 |
| gtopt trapecio (sin proyección) | 56 | 1200 | 4 574 | 92 | 16.4 | 15.3 | 12.7 | 1.5 | 0.7 | 1.9 |
| ANDES qndf + numba | 148 | 480 | — | — | 2 273 | 2 145 | 4 469 | 215 | 1 048 | 1 531 |
| ANDES trapecio | 148 | 1205 | — | — | 4 379 | 4 281 | 3 552 | 428 | 26.8 | 3 415 |
| ANDES trapecio + numba | 148 | 1205 | — | — | 4 102 | 4 013 | 3 331 | 401 | 1 146 | 1 719 |
| PSD IDA | 52 | falla | | | | | | | | |
| PSD Rodas5P | 52 | 85 | 770 | 96 | 28.2 | 26.9 | 316 | 2.7 | 15.2 | 25.0 |
| PSD trapecio | 52 | 1200 | 2 477 | 1 200 | 241 | 234 | 195 | 23.4 | 14.7 | 29.4 |

#### Kundur dos áreas, corrida plana, 10 s

| Herramienta / integrador | incógnitas | pasos | Newton / f-evals | LU | simulación ms (mediana) | mín ms | µs/paso | ms por s simulado | init ms | carga ms |
|---|---|---|---|---|---|---|---|---|---|---|
| gtopt BDF | 56 | 109 | 109 | 11 | 3.1 | 2.8 | 26.1 | 0.3 | 0.7 | 2.0 |
| gtopt BDF (sin proyección) | 56 | 109 | 109 | 11 | 1.1 | 1.0 | 9.2 | 0.1 | 0.7 | 1.9 |
| gtopt Chebyshev | 56 | 24 | 24 | 17 | 4.6 | 4.2 | 176 | 0.4 | 0.7 | 1.9 |
| gtopt Chebyshev (sin proyección) | 56 | 24 | 24 | 17 | 2.5 | 2.3 | 95.4 | 0.2 | 0.7 | 1.9 |
| gtopt trapecio | 56 | 1200 | 1 200 | 3 | 7.1 | 6.5 | 5.4 | 0.6 | 0.7 | 1.8 |
| gtopt trapecio (sin proyección) | 56 | 1200 | 1 200 | 3 | 5.2 | 4.6 | 3.8 | 0.5 | 0.7 | 1.9 |
| ANDES qndf + numba | 148 | 301 | — | — | 852 | 831 | 2 761 | 83.1 | 1 569 | 2 143 |
| ANDES trapecio | 148 | 1200 | — | — | 4 133 | 4 083 | 3 402 | 408 | 24.6 | 1 758 |
| ANDES trapecio + numba | 148 | 1200 | — | — | 3 539 | 3 504 | 2 920 | 350 | 912 | 1 387 |
| PSD IDA | 52 | 11 | 11 | 9 | 5.5 | 5.2 | 476 | 0.5 | 16.5 | 21.1 |
| PSD Rodas5P | 52 | 8 | 66 | 8 | 3.4 | 3.3 | 414 | 0.3 | 14.6 | 21.6 |
| PSD trapecio | 52 | 1200 | 2 401 | 1 200 | 238 | 232 | 193 | 23.2 | 14.4 | 20.7 |

#### IEEE 14, falla trifásica franca 1.0–1.1 s, 10 s

| Herramienta / integrador | incógnitas | pasos | Newton / f-evals | LU | simulación ms (mediana) | mín ms | µs/paso | ms por s simulado | init ms | carga ms |
|---|---|---|---|---|---|---|---|---|---|---|
| gtopt BDF | 67 | 203 | 421 | 75 | 9.5 | 9.0 | 44.3 | 0.9 | 0.8 | 2.0 |
| gtopt BDF (sin proyección) | 67 | 203 | 421 | 75 | 3.5 | 3.1 | 15.1 | 0.3 | 0.9 | 1.9 |
| gtopt Chebyshev | 67 | 54 | 254 | 144 | 22.1 | 18.7 | 346 | 1.9 | 0.9 | 1.9 |
| gtopt Chebyshev (sin proyección) | 67 | 54 | 254 | 144 | 15.5 | 13.7 | 254 | 1.4 | 0.8 | 1.9 |
| gtopt trapecio | 67 | 1205 | 4 300 | 44 | 25.3 | 23.5 | 19.5 | 2.3 | 0.9 | 1.9 |
| gtopt trapecio (sin proyección) | 67 | 1205 | 4 300 | 44 | 18.9 | 17.0 | 14.1 | 1.7 | 0.9 | 1.9 |
| ANDES qndf + numba | 170 | 511 | — | — | 2 439 | 2 415 | 4 725 | 241 | 721 | 1 012 |
| ANDES trapecio | 170 | 1205 | — | — | 4 763 | 4 653 | 3 861 | 465 | 35.7 | 2 076 |
| ANDES trapecio + numba | 170 | 1205 | — | — | 3 763 | 3 673 | 3 048 | 367 | 1 078 | 2 073 |
| PSD IDA | 64 | falla | | | | | | | | |
| PSD Rodas5P | 64 | 61 | 594 | 74 | 30.5 | 28.0 | 459 | 2.8 | 34.6 | 20.5 |
| PSD trapecio | 64 | 1200 | 2 565 | 1 200 | 369 | 360 | 300 | 36.0 | 34.3 | 68.3 |

#### IEEE 14, corrida plana, 10 s

| Herramienta / integrador | incógnitas | pasos | Newton / f-evals | LU | simulación ms (mediana) | mín ms | µs/paso | ms por s simulado | init ms | carga ms |
|---|---|---|---|---|---|---|---|---|---|---|
| gtopt BDF | 67 | 109 | 109 | 11 | 3.9 | 3.8 | 34.8 | 0.4 | 0.8 | 2.0 |
| gtopt BDF (sin proyección) | 67 | 109 | 109 | 11 | 1.3 | 1.3 | 11.5 | 0.1 | 0.8 | 1.9 |
| gtopt Chebyshev | 67 | 24 | 24 | 17 | 5.7 | 5.2 | 216 | 0.5 | 0.8 | 1.9 |
| gtopt Chebyshev (sin proyección) | 67 | 24 | 24 | 17 | 3.1 | 2.8 | 115 | 0.3 | 0.8 | 1.9 |
| gtopt trapecio | 67 | 1200 | 1 200 | 3 | 9.0 | 8.6 | 7.1 | 0.9 | 0.9 | 1.9 |
| gtopt trapecio (sin proyección) | 67 | 1200 | 1 200 | 3 | 6.2 | 5.8 | 4.8 | 0.6 | 0.9 | 1.9 |
| ANDES qndf + numba | 170 | 301 | — | — | 746 | 696 | 2 312 | 69.6 | 1 169 | 2 274 |
| ANDES trapecio | 170 | 1200 | — | — | 4 683 | 4 675 | 3 896 | 468 | 34.3 | 1 920 |
| ANDES trapecio + numba | 170 | 1200 | — | — | 3 733 | 3 655 | 3 045 | 365 | 1 218 | 1 555 |
| PSD IDA | 64 | 11 | 11 | 9 | 5.2 | 4.8 | 435 | 0.5 | 58.0 | 1 500 |
| PSD Rodas5P | 64 | 9 | 74 | 9 | 4.9 | 4.8 | 535 | 0.5 | 35.4 | 45.2 |
| PSD trapecio | 64 | 1200 | 2 401 | 1 200 | 375 | 358 | 299 | 35.8 | 35.3 | 36.3 |

#### WECC 179, falla trifásica franca 1.0–1.1 s, 10 s

| Herramienta / integrador | incógnitas | pasos | Newton / f-evals | LU | simulación ms (mediana) | mín ms | µs/paso | ms por s simulado | init ms | carga ms |
|---|---|---|---|---|---|---|---|---|---|---|
| gtopt BDF | 532 | 203 | 433 | 36 | 52.8 | 49.5 | 244 | 4.9 | 2.8 | 2.8 |
| gtopt BDF (sin proyección) | 532 | 203 | 433 | 36 | 19.4 | 17.7 | 87.1 | 1.8 | 2.9 | 2.7 |
| gtopt Chebyshev | 532 | 32 | 243 | 144 | 192 | 177 | 5 523 | 17.7 | 2.8 | 2.8 |
| gtopt Chebyshev (sin proyección) | 532 | 32 | 243 | 144 | 158 | 143 | 4 475 | 14.3 | 2.8 | 2.8 |
| gtopt trapecio | 532 | 1200 | 4 415 | 27 | 148 | 127 | 106 | 12.7 | 2.9 | 2.8 |
| gtopt trapecio (sin proyección) | 532 | 1200 | 4 415 | 27 | 112 | 99.0 | 82.5 | 9.9 | 2.9 | 2.8 |
| ANDES qndf + numba | 1025 | 343 | — | — | 1 773 | 1 758 | 5 127 | 176 | 707 | 1 030 |
| ANDES trapecio | 1025 | 1205 | — | — | 7 427 | 7 235 | 6 004 | 723 | 44.7 | 1 743 |
| ANDES trapecio + numba | 1025 | 1205 | — | — | 6 155 | 6 091 | 5 055 | 609 | 1 171 | 1 750 |
| PSD IDA | 532 | falla | | | | | | | | |
| PSD Rodas5P | 532 | 102 | 938 | 117 | 2 075 | 2 056 | 20 157 | 206 | 77.8 | 68.5 |
| PSD trapecio | 532 | 1200 | 2 440 | 1 200 | 20 884 | 20 593 | 17 161 | 2 059 | 86.1 | 74.7 |

#### WECC 179, corrida plana, 10 s

| Herramienta / integrador | incógnitas | pasos | Newton / f-evals | LU | simulación ms (mediana) | mín ms | µs/paso | ms por s simulado | init ms | carga ms |
|---|---|---|---|---|---|---|---|---|---|---|
| gtopt BDF | 532 | 109 | 109 | 11 | 21.5 | 20.6 | 189 | 2.1 | 2.9 | 2.8 |
| gtopt BDF (sin proyección) | 532 | 109 | 109 | 11 | 7.4 | 6.9 | 63.3 | 0.7 | 2.8 | 2.8 |
| gtopt Chebyshev | 532 | 24 | 24 | 17 | 33.8 | 29.4 | 1 227 | 2.9 | 2.9 | 2.7 |
| gtopt Chebyshev (sin proyección) | 532 | 24 | 24 | 17 | 19.0 | 18.4 | 768 | 1.8 | 2.8 | 2.8 |
| gtopt trapecio | 532 | 1200 | 1 200 | 3 | 50.6 | 43.2 | 36.0 | 4.3 | 2.9 | 2.7 |
| gtopt trapecio (sin proyección) | 532 | 1200 | 1 200 | 3 | 33.7 | 31.1 | 25.9 | 3.1 | 2.9 | 2.7 |
| ANDES qndf + numba | 1025 | 301 | — | — | 854 | 830 | 2 758 | 83.0 | 690 | 1 035 |
| ANDES trapecio | 1025 | 1200 | — | — | 5 226 | 5 166 | 4 305 | 517 | 43.0 | 1 814 |
| ANDES trapecio + numba | 1025 | 1200 | — | — | 4 086 | 4 038 | 3 365 | 404 | 1 113 | 1 671 |
| PSD IDA | 532 | 11 | 11 | 9 | 506 | 503 | 45 732 | 50.3 | 401 | 71.0 |
| PSD Rodas5P | 532 | 9 | 74 | 9 | 217 | 183 | 20 282 | 18.3 | 94.6 | 72.3 |
| PSD trapecio | 532 | 1200 | 2 401 | 1 200 | 21 669 | 21 117 | 17 597 | 2 112 | 90.5 | 86.3 |

#### WECC 240, falla trifásica franca 1.0–1.1 s, 10 s

| Herramienta / integrador | incógnitas | pasos | Newton / f-evals | LU | simulación ms (mediana) | mín ms | µs/paso | ms por s simulado | init ms | carga ms |
|---|---|---|---|---|---|---|---|---|---|---|
| gtopt BDF | 1477 | 437 | 936 | 71 | 279 | 238 | 544 | 23.8 | 28.6 | 3.6 |
| gtopt BDF (sin proyección) | 1477 | 437 | 936 | 71 | 133 | 116 | 264 | 11.6 | 28.8 | 3.7 |
| gtopt Chebyshev | 1477 | 47 | 272 | 216 | 1 136 | 1 083 | 23 039 | 108 | 28.6 | 3.5 |
| gtopt Chebyshev (sin proyección) | 1477 | 47 | 272 | 216 | 1 020 | 934 | 19 874 | 93.4 | 28.7 | 3.7 |
| gtopt trapecio | 1477 | 1206 | 4 409 | 45 | 548 | 495 | 411 | 49.5 | 28.4 | 3.6 |
| gtopt trapecio (sin proyección) | 1477 | 1206 | 4 409 | 45 | 446 | 380 | 315 | 38.0 | 29.3 | 3.7 |
| ANDES qndf + numba | 4381 | 460 | — | — | 6 883 | 6 701 | 14 567 | 670 | 1 147 | 1 473 |
| ANDES trapecio | 4381 | 1205 | — | — | 16 363 | 15 963 | 13 248 | 1 596 | 166 | 1 781 |
| ANDES trapecio + numba | 4381 | 1205 | — | — | 15 831 | 14 735 | 12 228 | 1 474 | 1 645 | 2 621 |

#### WECC 240, corrida plana, 10 s

| Herramienta / integrador | incógnitas | pasos | Newton / f-evals | LU | simulación ms (mediana) | mín ms | µs/paso | ms por s simulado | init ms | carga ms |
|---|---|---|---|---|---|---|---|---|---|---|
| gtopt BDF | 1477 | 109 | 109 | 11 | 82.6 | 71.1 | 653 | 7.1 | 28.5 | 3.5 |
| gtopt BDF (sin proyección) | 1477 | 109 | 109 | 11 | 25.1 | 21.1 | 194 | 2.1 | 29.3 | 3.6 |
| gtopt Chebyshev | 1477 | 24 | 24 | 17 | 127 | 104 | 4 338 | 10.4 | 28.9 | 3.5 |
| gtopt Chebyshev (sin proyección) | 1477 | 24 | 24 | 17 | 58.6 | 51.9 | 2 161 | 5.2 | 29.9 | 3.6 |
| gtopt trapecio | 1477 | 1200 | 1 200 | 3 | 197 | 176 | 147 | 17.6 | 28.7 | 3.7 |
| gtopt trapecio (sin proyección) | 1477 | 1200 | 1 200 | 3 | 147 | 124 | 103 | 12.4 | 30.8 | 3.6 |
| ANDES qndf + numba | 4381 | 301 | — | — | 1 911 | 1 815 | 6 028 | 181 | 834 | 1 091 |
| ANDES trapecio | 4381 | 1200 | — | — | 10 301 | 10 154 | 8 461 | 1 015 | 168 | 1 829 |
| ANDES trapecio + numba | 4381 | 1200 | — | — | 8 711 | 8 568 | 7 140 | 857 | 1 437 | 1 967 |

#### SEN (CENp8), falla trifásica franca 1.0–1.1 s, 10 s

| Herramienta / integrador | incógnitas | pasos | Newton / f-evals | LU | simulación ms (mediana) | mín ms | µs/paso | ms por s simulado | init ms | carga ms |
|---|---|---|---|---|---|---|---|---|---|---|
| gtopt BDF | 8481 | 298 | 764 | 78 | 839 | 769 | 2 580 | 76.9 | 160 | 12.3 |
| gtopt BDF (sin proyección) | 8481 | 298 | 764 | 78 | 432 | 376 | 1 261 | 37.6 | 165 | 11.8 |
| gtopt Chebyshev | 8481 | 38 | 447 | 442 | 7 006 | 6 812 | 179 254 | 681 | 163 | 12.5 |
| gtopt Chebyshev (sin proyección) | 8481 | 38 | 447 | 442 | 6 570 | 6 176 | 162 514 | 618 | 162 | 12.0 |
| gtopt trapecio | 8481 | 1000 | 4 640 | 378 | 2 279 | 2 133 | 2 133 | 213 | 157 | 12.7 |
| gtopt trapecio (sin proyección) | 8481 | 1000 | 4 640 | 378 | 1 900 | 1 818 | 1 818 | 182 | 170 | 12.5 |

#### SEN (CENp8), corrida plana, 10 s

| Herramienta / integrador | incógnitas | pasos | Newton / f-evals | LU | simulación ms (mediana) | mín ms | µs/paso | ms por s simulado | init ms | carga ms |
|---|---|---|---|---|---|---|---|---|---|---|
| gtopt BDF | 8481 | 109 | 109 | 11 | 270 | 246 | 2 260 | 24.6 | 161 | 12.3 |
| gtopt BDF (sin proyección) | 8481 | 109 | 109 | 11 | 103 | 98.8 | 906 | 9.9 | 157 | 12.5 |
| gtopt Chebyshev | 8481 | 24 | 24 | 17 | 404 | 369 | 15 354 | 36.9 | 157 | 12.3 |
| gtopt Chebyshev (sin proyección) | 8481 | 24 | 24 | 17 | 245 | 224 | 9 353 | 22.4 | 163 | 12.4 |
| gtopt trapecio | 8481 | 1000 | 1 000 | 3 | 572 | 530 | 530 | 53.0 | 166 | 12.4 |
| gtopt trapecio (sin proyección) | 8481 | 1000 | 1 000 | 3 | 429 | 382 | 382 | 38.2 | 163 | 12.4 |

## 4. Las otras fases: carga, inicialización, escritura, proyección

### 4.1 Carga e inicialización

Medianas, en ms:

| Caso | gtopt carga | gtopt init | ANDES carga | ANDES init (sin numba) | PSD carga | PSD init |
|---|---|---|---|---|---|---|
| Kundur | 2.0 | 0.7 | 3 415 | 26.8 | 29.4 | 14.7 |
| IEEE 14 | 2.0 | 0.8 | 2 076 | 35.7 | 68.3 | 34.3 |
| WECC 179 | 2.8 | 2.9 | 1 743 | 44.7 | 74.7 | 86.1 |
| WECC 240 | 3.6 | 28.6 | 1 781 | 166 | — | — |
| SEN | 12.3 | 160 | — | — | — | — |

La carga de ANDES incluye el `setup` (generación de código simbólico
en caché), y con numba la init suma ≈ 1 s de compilación JIT. La carga
de PSD es con la sesión caliente. En gtopt-dynamics la init del SEN
(160 ms: flujo de carga + condiciones iniciales de 119 máquinas) es
≈ 20 % de la simulación BDF de la falla. De esos 160 ms, ≈ 115 ms se
iban en intentar la tolerancia objetivo 1e-12 del flujo de carga
(`--lf-tol`, dfff6f3), que el SEN no alcanza: cada arranque se probaba
a 1e-12 con el tope completo de Newton antes de aceptar el respaldo
1e-10 (`--lf-fallback-mode exhaust`, la columna de la tabla).

Con el modo `stall` (por defecto desde fd82906: por arranque, primero
el respaldo y luego el objetivo mientras el desbalance siga bajando,
ventana de 4 iteraciones) y `acpf::Workspace` (gtopt 399c68e), mínimo
de 5 corridas, mismo núcleo, `Release`:

| Caso | init `stall` | init `exhaust` | sólo 1e-10 (`--lf-tol 1e-10`) | Newton (flujo) |
|---|---|---|---|---|
| IEEE 39 (alcanza 1e-12) | 1.1 ms | 1.0 ms | — | 6 |
| WECC 240 | 8.0 ms | 28.3 ms | 5.3 ms | 6 |
| SEN | 78.0 ms | 151 ms | 52 ms | 8 |

El punto de operación es idéntico en ambos modos (mismo arranque,
mismo desbalance: 2.25e-12 p.u. en WECC 240, 1.55e-11 p.u. en el SEN).
En un `StabilityEnv` (`rebind` por punto, perf test "StabilityEnv:
rebind vs rebuild per point") `initialize()` cuesta 0.13 ms (IEEE 39),
1.9 ms (WECC 240) y 8.8 ms (SEN) por punto, frente a 0.46 / 4.9 /
40.7 ms al reconstruir.

### 4.2 Escritura

gtopt-dynamics escribe la trayectoria completa en CSV: en el SEN
(8 481 columnas × 1 001 filas) toma 4–5 s, más que la simulación BDF.
En las corridas de tiempo no se escribe nada (`--out` vacío). ANDES y
PSD tampoco escriben (ANDES guarda la serie en memoria; PSD con
`saveat = 0.01`).

### 4.3 Proyección consistente de la salida

`--consistent-output 1` (valor por defecto) proyecta cada muestra de
salida interpolada sobre las restricciones algebraicas, evaluando el
residuo algebraico completo por muestra. Medición pareada (las corridas
con y sin proyección se intercalan), mínimos en ms:

| Caso, evento | BDF con | BDF sin | Ahorro | Trapecio con | Trapecio sin | Ahorro |
|---|---|---|---|---|---|---|
| Kundur, falla | 6.8 | 2.4 | 65 % | 18.7 | 15.3 | 18 % |
| IEEE 14, falla | 9.0 | 3.1 | 66 % | 23.5 | 17.0 | 28 % |
| WECC 179, falla | 49.5 | 17.7 | 64 % | 127 | 99.0 | 22 % |
| WECC 240, falla | 238 | 116 | 51 % | 495 | 380 | 23 % |
| SEN, falla | 769 | 376 | 51 % | 2 133 | 1 818 | 15 % |
| SEN, plana | 246 | 98.8 | 60 % | 530 | 382 | 28 % |

Son ≈ 60–70 µs por muestra en WECC 240 y ≈ 600 µs en el SEN: con
1 001 muestras eso es más que el integrador BDF entero.

## 5. Dónde se va el tiempo (perfil de los dos casos más grandes)

`perf record -F 4999` sobre el binario Release (`-O3 -g`), falla de
10 s, un núcleo, con la proyección de la salida activa (valor por
defecto). Porcentajes de muestras propias (self), agrupadas por función:

| Categoría | WECC 240 BDF | WECC 240 trapecio | SEN BDF | SEN trapecio |
|---|---|---|---|---|
| Residuo: red y cargas (`NetworkDae::residual`, `ZipLoadDae`, `__divdc3`, `hypot`) | 25.6 % | 27.5 % | 39.1 % | 39.1 % |
| Residuo: máquinas y controles (`solve_stator`, GENROU, diagramas de bloques, `sincos`) | 30.3 % | 34.0 % | 3.3 % | 3.0 % |
| Residuo: ensamblado (`DaeProblem::phi/residual`) | 2.9 % | 4.3 % | 4.7 % | 6.1 % |
| LU: solve | 11.8 % | 16.0 % | 15.4 % | 20.3 % |
| LU: factorización | 2.8 % | 1.0 % | 3.0 % | 5.2 % |
| Jacobiano (evaluación + `JacobianSink` + combinación) | 1.5 % | 1.6 % | 3.2 % | 7.3 % |
| Salida (interpolación + proyección) | 3.3 % | 1.9 % | 6.5 % | 1.9 % |
| Lógica del integrador (normas, predictor) | 5.1 % | 3.7 % | 4.9 % | 4.8 % |
| memcpy / memset | 1.4 % | 0.4 % | 4.7 % | 4.2 % |

La fila "Salida" subestima la proyección: cada muestra evalúa el
residuo algebraico completo, y ese costo cae en las filas de residuo.
La medición directa (§4.3) da el costo real.

Hallazgos:

1. **El residuo domina (55–65 % del tiempo), no la LU.** La LU gtopt-lu
   (factor + solve) es 15–25 %; la factorización, gracias a la
   reutilización del Jacobiano, es sólo 1–5 %.
2. **La red se re-arma en cada evaluación.** `NetworkDae::residual`
   recalcula los cuatro bloques de admitancia de cada rama
   (`blocks()`: dos divisiones complejas por rama, `__divdc3` de
   libgcc, 6–14 % del total) en cada evaluación del residuo, y
   `ZipLoadDae` usa `std::abs(complex)` (`hypot`, 2–8 %) y seis
   divisiones por carga.
3. **La salida proyectada cuesta tanto como la integración.** Cada
   muestra de salida (cada 10 ms → 1 001 muestras) evalúa el residuo
   algebraico completo aunque no haga falta proyectar. En las corridas
   BDF (100–450 pasos) eso son más evaluaciones de residuo que las del
   propio integrador.
4. **El trapecio hace 3.7–4.6 iteraciones de Newton por paso en la
   falla** (1.0 en la corrida plana): con el Jacobiano viejo, a la
   cuarta iteración el paso se descarta entero (`z = z0`) y se rehace
   con Jacobiano nuevo; la convergencia se declara sólo cuando el
   incremento es menor que la tolerancia (una iteración extra por
   paso, sin estimar la tasa de convergencia).
5. **Chebyshev no escala**: en WECC 240 y el SEN cada ventana factoriza
   ⌈N/2⌉ bloques de Schur de tamaño n; con n = 8 481 la falla toma
   8–14 s (BDF: 0.8–1.2 s). Es útil para exactitud alta en sistemas
   chicos, no para velocidad en grandes.

## 6. Exactitud

Error máximo en 0–10 s del ángulo relativo entre dos máquinas lejanas,
|Δ(δa − δb)| en rad, frente a una referencia de gtopt-dynamics con
tolerancias estrictas (BDF, rtol 1e-8, atol 1e-10, h_max 5 ms; en el
SEN BDF estricto no avanza tras t = 0.437 s y la referencia es el
trapecio con paso 0.5 ms). Grilla común de 10 ms.

| Caso (máquinas) | Recorrido del ángulo | gtopt BDF | gtopt trapecio ½ ciclo | gtopt Chebyshev | ANDES trapecio | ANDES qndf | PSD trapecio | PSD Rodas5P |
|---|---|---|---|---|---|---|---|---|
| Kundur (1 − 4) | 0.001 … 0.548 rad | 4.7e-3 | 7.7e-4 | 1.9e-5 | 2.1e-2 | 2.1e-2 | 1.0e-3 | 2.5e-3 |
| IEEE 14 (1 − 8) | 0.433 … 0.561 rad | 6.3e-4 | 1.5e-3 | 4.0e-6 | 2.8e-3 | 3.0e-3 | 1.8e-1 (5.9e-2 sin el desfase inicial) | 1.8e-1 (5.9e-2) |
| WECC 179 (3 − 161), `swing: power` | −0.648 … −0.284 rad | 8.2e-4 | 6.0e-4 | 1.3e-5 | 2.8e-4 | 3.7e-4 | 1.5e-3 | 1.2e-3 |
| WECC 240 (2630 − 8033), `swing: power` | −0.083 … 0.386 rad | 3.4e-4 | 2.2e-3 | 3.0e-5 | 1.24e-2 | 1.30e-2 | — | — |
| SEN (Angamos U1 − El Toro U1) | 0.370 … 0.650 rad | 2.5e-4 | 1.1e-3 | 2.9e-6 | — | — | — | — |

Lectura:

- **Error de integración de gtopt-dynamics** (columnas gtopt, mismo
  modelo que la referencia): BDF con rtol 1e-4 queda en 0.25–4.7 mrad;
  el trapecio de ½ ciclo en 0.6–2.1 mrad; Chebyshev bajo 0.05 mrad.
  Los tres son de sobra para estabilidad transitoria.
- **Diferencias entre herramientas** (modelo, no integración):
  - Kundur: PSD coincide con gtopt (1–2.5 mrad, del orden del error
    de integración); ANDES difiere en 21 mrad, y también de PSD
    (22 mrad entre ANDES y PSD).
  - IEEE 14: ANDES coincide (3 mrad). PSD parte de otro punto de
    operación (117 mrad de desfase inicial: su flujo de carga, con la
    barra `SLACK` del área pasada a PV, reparte distinto la potencia
    reactiva); quitando el desfase la excursión difiere en 59 mrad.
  - **La forma de la ecuación de oscilación** explicaba la diferencia
    de WECC 179 y la mayor parte de la de WECC 240: ANDES y PSD usan el
    par eléctrico igual a la potencia (`swing: power`), y gtopt-dynamics
    usaba por omisión la forma de PSS/E.  Con `options.swing: power` en
    el caso (a456d23) las dos filas quedan como en la tabla; antes eran
    45 mrad (ANDES trapecio 4.5e-2, qndf 4.4e-2; PSD 4.5e-2) en WECC 179
    y 50 mrad (ANDES 5.0e-2 / 4.9e-2) en WECC 240.  **Toda comparación
    con ANDES o PSD debe fijar `options.swing: power`.**
  - WECC 179: ANDES coincide en 0.28–0.37 mrad y PSD en 1.2–1.5 mrad,
    del orden del error de integración; ANDES y PSD entre sí: 0.88 mrad.
  - WECC 240: ANDES difiere en 12.4–13.0 mrad: 5.7 mrad de desfase
    inicial (el raw de ANDES/PSD es otra variante del caso) y 7.1 mrad
    de excursión (eran 56 mrad).  **Pendiente**: el resto es
    probablemente SEXS / TGOV1, cuyos modelos en las dos herramientas
    aún no se compararon uno a uno.  PSD no corre este caso.

## 7. Referencias publicadas y comparación normalizada

Cifras tomadas del texto o de las tablas de cada fuente (verificadas en
la versión del editor, arXiv, OSTI o la presentación del fabricante;
DOI comprobados en Crossref). **ms/s** = ms de pared por segundo
simulado; **ms/s/kbarra** = ms/s dividido por (barras / 1000). † =
derivado de una afirmación del texto o de un supuesto indicado, no un
número impreso.

| # | Herramienta / fuente | Sistema | Simulación | Integrador, paso | Hardware | Pared | ms/s | ms/s/kbarra |
|---|---|---|---|---|---|---|---|---|
| 1 | ANDES [1], §V-C | NPCC 140 barras | ≈10 s† | trapecio fijo 1/30 s | Ryzen 7 2700X, CPython 3.7 | 2.5 s (Kundur 1.2 s, IEEE 14 4.1 s) | ≈250† | ≈1 790† |
| 2 | ANDES docs v1.9.3 [2] | Kundur (10 barras) | 10 s, salida de línea | trapecio 33.3 ms, KLU, sin numba | n/d | 0.60 s | 60 | (caso diminuto) |
| 3 | Su et al. [3], Tabla II | IEEE 14 modificado | 10 s, salida de generador | paso 0.01 s | n/d | ANDES 1.27 s; PSID 0.05 s; Dynaωo 0.34 s | 127 / 5 / 34 | 9 070 / 357 / 2 430 |
| 4 | RAMSES [5], Tabla II | Hydro-Québec, 2 565 barras, 35 559 estados | 240 s, falla 6 ciclos | BDF2, 1 ciclo | Opteron 6238 | 282 s (1 núcleo); 47 s (24 núcleos) | 1 175 / 196 | 458 / 76 |
| 5 | RAMSES [5], Tabla IV | Nórdico + 146 redes de distribución, 14 653 barras, 143 462 estados | ≈180 s† | 1 ciclo | Opteron 6238 | 857 s (1 núcleo); 62 s (44 núcleos) | 4 760† / 344† | 325† / 23† |
| 6 | RAMSES [4] | Europa continental, 15 226 barras, 146 239 estados | 240 s | 20 → 50 ms | Opteron 6238, 24 núcleos | ≈240 s† (más rápido que tiempo real tras 13 s) | ≈1 000† | ≈66† |
| 7 | TSAT, Powertech [7] | 7 210 / 16 330 / 54 481 barras | 10 s | n/d | Xeon X5670, 1 núcleo | 6.4 / 39.5 / 243.7 s | 640 / 3 950 / 24 370 | 89 / 242 / 447 |
| 8 | PowerWorld v22 [8] | 23k WECC / 82k / 110k barras | minutos | ½ ciclo, multitasa | i7-5820K | pared/simulado = 20 / 36 / 80 | 20 000 / 36 000 / 80 000 | 870 / 439 / 727 |
| 9 | IIT/PETSc, Flueck [9] | 18 946 barras | 10 s, falla 12 ciclos | trapecio ½ ciclo, GMRES + Schwarz | Xeon E5-2667v4 | 20.4 s (1 núcleo); 4.95 s (14 núcleos) | 2 036 / 495 | 107 / 26 |
| 10 | PSS/E, en [10] Tabla II | 1 248 barras (32 × IEEE 39) | 1.58 s, falla | Euler modificado | n/d | 0.83 s | 525 | 421 |
| 11 | GPU, [10] Tabla II | 1 248 barras | 1.58 s | trapecio 10 ms | GTX 280 | 75 s | 47 600 | 38 100 |
| 12 | ePHASORSIM [12] | 9 984 barras | 10 s | 10 ms, 1 núcleo, tiempo real | n/d | 3.3 ms/paso (7.4 en la falla) | 328–743 | 33–74 |
| 13 | Dynaωo [11] | IEEE 57 | 20 s, falla | IDA | n/d | 1.35 s | 68 | 1 180 |

Sin cifra RMS utilizable: el artículo de PowerSimulationsDynamics.jl
[6] sólo da tiempos EMT (144 barras); GridPACK/PNNL [13] afirma "más
rápido que tiempo real" en WECC de 17 000 barras (resumen, sin tabla).

Advertencias: modelos, pasos y spans distintos; hardware de 2009 a
2024 (2–3× de diferencia mono-hilo); el costo por barra crece con el
tamaño; las cifras de fabricantes y diapositivas son fuentes más
débiles.

### Las mediciones de este informe en la misma escala

Mínimos de la falla de 10 s, un núcleo Xeon Gold 6230 (2019):

| Herramienta, caso | Barras | ms/s | ms/s/kbarra |
|---|---|---|---|
| gtopt-dynamics BDF, SEN | 3 932 | 77 (38 sin proyección) | 20 (9.6) |
| gtopt-dynamics trapecio ½ ciclo, SEN | 3 932 | 213 | 54 |
| gtopt-dynamics BDF, WECC 240 | 243 | 24 | 98 |
| gtopt-dynamics trapecio ½ ciclo, WECC 240 | 243 | 50 | 204 |
| ANDES 2.0 trapecio ½ ciclo + numba, WECC 240 | 243 | 1 474 | 6 060 |
| ANDES 2.0 qndf + numba, WECC 240 | 243 | 670 | 2 760 |
| PSD 0.16 Rodas5P, WECC 179 | 179 | 206 | 1 150 |
| PSD 0.16 trapecio ½ ciclo, WECC 179 | 179 | 2 059 | 11 500 |

Control de coherencia: lo medido aquí para ANDES y PSD calza con lo
publicado. ANDES en Kundur da ≈ 3.3 ms por paso (4.0 s con 1 205
pasos); [1] reporta 1.2 s con 300 pasos (4 ms por paso). PSD Rodas5P
en IEEE 14 toma 28 ms y [3] da 50 ms para PSID en un IEEE 14
modificado.

Lectura frente a la literatura (con las advertencias de arriba, y
sabiendo que el SEN de este informe sólo tiene máquinas, sin
controles):

- Con 20 ms/s/kbarra (BDF) o 54 ms/s/kbarra (trapecio ½ ciclo) en el
  SEN, gtopt-dynamics en un núcleo queda en el rango de las mejores
  cifras mono-núcleo publicadas para redes grandes: TSAT 89, PETSc/IIT
  107, ePHASORSIM 33–74 (tiempo real), y por debajo de PSS/E (421) y
  RAMSES mono-núcleo (458). Esas cifras son de redes 2–5× más grandes
  y de hardware de 2010–2017 (≈ 1.5–2× más lento por núcleo), así que
  lo honesto es decir "mismo orden", no "más rápido".
- Frente a las herramientas abiertas el margen sí es claro: ANDES
  queda 1–2 órdenes de magnitud por encima en ms/s/kbarra, PSD
  Rodas5P ≈ 10×.
- Un segundo simulado del SEN cuesta 0.08–0.21 s: la falla de 10 s
  corre 5–13× más rápido que el tiempo real en un solo núcleo.

### Referencias

1. H. Cui, F. Li, K. Tomsovic, "Hybrid Symbolic-Numeric Framework for Power System Modeling and Analysis," IEEE Trans. Power Syst. 36(2):1373–1384, 2021. doi:10.1109/TPWRS.2020.3017019 (arXiv:2002.09455).
2. ANDES 1.9.3, ejemplo "Simulate and Plot", https://docs.andes.app/en/v1.9.3/_examples/ex1.html
3. T. Su, J. Peng, A. Selim, J. Zhao, J. Tan, "A Survey of Open-Source Power System Dynamic Simulators with Grid-Forming Inverter for Machine Learning Applications," arXiv:2412.08065, 2024.
4. P. Aristidou, D. Fabozzi, T. Van Cutsem, "Dynamic Simulation of Large-Scale Power Systems Using a Parallel Schur-Complement-Based Decomposition Method," IEEE Trans. Parallel Distrib. Syst. 25(10):2561–2570, 2014. doi:10.1109/TPDS.2013.252
5. P. Aristidou, S. Lebeau, T. Van Cutsem, "Power System Dynamic Simulations Using a Parallel Two-Level Schur-Complement Decomposition," IEEE Trans. Power Syst. 31(5):3984–3995, 2016. doi:10.1109/TPWRS.2015.2509023 (span del Nórdico: PSCC 2014, doi:10.1109/PSCC.2014.7038478).
6. J. D. Lara et al., "PowerSimulationsDynamics.jl – An Open Source Modeling Package for Modern Power Systems with Inverter-Based Resources," arXiv:2308.02921v3, 2024.
7. L. Wang (Powertech Labs), "Applications of High Performance Computing for Dynamic Security Assessment of Power Systems," panel IEEE PES GM 2013, https://ewh.ieee.org/cmte/pes/etcc/L_Wang_HPC_Applications_For_Dynamic_Security_Assessment.pdf
8. T. J. Overbye et al., "Stability Considerations for a Synchronous Interconnection of the North American Eastern and Western Electric Grids," HICSS-55, 2022. doi:10.24251/HICSS.2022.441
9. A. J. Flueck, "High Fidelity, 'Faster than Real-Time' Simulator for Predicting Power System Dynamic Behavior – Final Technical Report," IIT, DOE-IIT-0000624, 2017. doi:10.2172/1369569
10. V. Jalili-Marandi, V. Dinavahi, "SIMD-Based Large-Scale Transient Stability Simulation on the Graphics Processing Unit," IEEE Trans. Power Syst. 25(3):1589–1599, 2010. doi:10.1109/TPWRS.2010.2042084
11. A. Guironnet et al., "Dynaωo – A Suite of Power System Simulation Tools using Modelica and the OpenModelica Compiler," OpenModelica Workshop 2021 (diapositivas).
12. OPAL-RT, ePHASORsim (diapositivas 2013, lámina 9).
13. R. Huang et al., "Faster than Real-Time Dynamic Simulation for Large-Size Power System with Detailed Dynamic Models using High-Performance Computing Platform," IEEE PES GM 2017. doi:10.1109/PESGM.2017.8274505

## 8. Las tres palancas de velocidad

1. **Salida proyectada barata.** Hoy cada muestra de salida
   (1 001 en 10 s) evalúa el residuo algebraico completo y proyecta,
   aunque el estado interpolado ya cumpla las restricciones. Opciones:
   proyectar sólo las muestras cercanas a un evento o donde el
   interpolante cruza un paso con cambio algebraico grande; evaluar
   sólo el bloque algebraico (sin las ecuaciones diferenciales); o
   reutilizar la factorización del último paso (sin chequeo de
   residuo previo). Ganancia **medida** con la proyección apagada:
   −51–66 % en BDF, −15–28 % en trapecio (§4.3). La cota real queda
   entre esos números y cero, según cuánto se conserve.
2. **Residuo de red con admitancias en caché.** `NetworkDae::blocks()`
   rearma por rama, en cada evaluación, los cuatro bloques de
   admitancia con dos divisiones complejas (`__divdc3`, 6–14 % del
   tiempo), y `ZipLoadDae` usa `std::abs(complex)` (`hypot`, 2–8 %) y
   seis divisiones por carga. Guardar Y-bus (CSR) y los coeficientes
   ZIP al construir (o al cambiar la topología por un evento) y usar
   `sqrt(norm)` deja el residuo de red como un producto disperso.
   Ganancia **estimada**: −15–25 % del tiempo total (la red y las
   cargas son 26–39 %).
   *Hecho para la red (2026-12-23)*: una sola Y comprimida, que se
   rearma por fila en una maniobra.  Solo el núcleo, en la red SEN de
   3932 barras: 113–121 → 31–32 µs por residuo.
   Las filas del Jacobiano de un grafo de control que son lineales entre
   cambios de modo se derivan una sola vez, y sus señales se evalúan una
   vez por llamada (prototipo, un Jacobiano: 1.3× en el caso SEN,
   1.5–1.7× en IEEE 39, Nordic y WECC 240, 2.5× en el SEN con
   controladores en grafo).
3. **Newton del trapecio.** `TrapezoidalSolver::step` usa Newton
   modificado con Jacobiano viejo; si no converge en 3 iteraciones,
   descarta el iterado (`z = z0`) y rehace con Jacobiano nuevo, y sólo
   declara convergencia cuando el incremento es menor que la
   tolerancia. Con un test de tasa de convergencia (estilo Hairer /
   SUNDIALS: parar cuando ρ/(1−ρ)·‖Δz‖ < tol), conservar el iterado al
   refactorizar y un predictor de orden 2, la falla debería bajar de
   3.7–4.6 a ≈ 2.5 iteraciones por paso. Ganancia **estimada**:
   −35–40 % del tiempo del trapecio en falla (0 en corrida plana, que
   ya va con 1 iteración por paso).

Otras observaciones, de menor impacto:

- En la corrida plana, `h_max = 0.1 s` obliga a 109 pasos BDF en 10 s;
  PSD con Rodas5P o IDA usa 8–11. Si el caso no tiene eventos, un
  `h_max` mayor bajaría la corrida plana ≈ 10×, pero el uso real
  siempre tiene eventos.
- Paralelismo: todo lo medido es de un núcleo. RAMSES muestra 6–14×
  con descomposición de Schur en 24–44 núcleos; es la palanca grande
  para redes de decenas de miles de barras, no para el SEN de hoy.

## 9. Reproducir

Los guiones están en `tools/tds_bench/` (ruta por defecto
`bench/` en el directorio actual, variable `BENCH_DIR`):

- `harmonize.py`, `make_cases.py`: casos armonizados (`h.dyr`,
  `flat.dyn.json`, `fault.dyn.json`).
- `run_all.sh`: corre en secuencia gtopt (`run_gtopt_final.sh`, 9
  repeticiones intercaladas con y sin proyección), ANDES
  (`run_andes.sh`, `andes_bench.py`), Dynaωo (`run_dynawo.sh`) y PSD
  (`run_psd.sh`, `psd_bench.jl`; `psd_install.sh` arma el entorno),
  todo con `taskset -c 37`.
- `run_acc.sh`, `compare.py`, `compare_cen.py`: trayectorias y
  errores de §6. `run_perf.sh` y `perf_cat.py`: perfil de §5.
  `make_tables.py`: tablas de §3.2.
- El binario es `standalone/gtopt_dyn` de un build `Release` en el
  árbol de build (no instalado). Las fases salen de la línea
  `phases [s]: load L, build+init B, integrate I, write W` de
  `gtopt_dyn` (los mismos cronómetros que `"phases"` del JSON de
  `--report`); los scripts las pasan a ms.

Entornos de terceros usados (fuera del repo, en `BENCH_DIR`): ANDES en
un venv propio (`andes-venv`), PSD en un proyecto Julia propio
(`psd-env`, Julia de juliaup), Dynaωo como binario descomprimido
(`dynawo`).

## 10. Motor de diagramas de bloques frente a modelos nativos

Pregunta: ¿cuánto cuesta escribir un controlador como grafo de bloques
(`BlockDiagramDae`) en vez de a mano? Casi todos los controladores del
SEN serán grafos (ESST4B 43 % de las excitatrices, GGOV1, PIDGOV,
PSS2A/B, REEC/REPC). IEEEG1 existe de las dos formas
(`options.ieeeg1_engine = native | graph`) con trayectorias idénticas
bit a bit, así que sirve de vara.

### 10.1 Qué se cambió (2026-12-07)

El perfil (`perf record`, `perf stat`) del grafo en WECC 240 con
IEEEG1 en los 103 GENROU mostró que el costo no era aritmética sino
memoria: 56.5 M fallos de L2 frente a 18.1 M del nativo (+21 % de
ciclos). El motor recorría el grafo hacia atrás desde cada fila,
llamaba a `kernel_info` (que arma una estructura de ~150 B) en cada
`output_is_unknown`, y cada dispositivo tocaba ~50 líneas de caché por
llamada en una docena de vectores; con cientos de dispositivos nada
queda en L2 entre dos llamadas.

Ahora `declare()` compila el grafo a un programa plano (un arreglo de
pasos de 32 B con los operandos ya resueltos: una incógnita leída de z
o una ranura de valor, y las constantes del kernel). `residual()` y
`roots()` evalúan cada señal una vez en un arreglo en la pila y forman
las filas desde ahí; `roots()` corre sólo los pasos que sus bloques
necesitan; `limit_overshoot()` revisa una lista compacta. Los kernels
sin paso propio (los genéricos de F5) corren su código de siempre y
leen sus entradas del arreglo de valores. Las expresiones son las mismas
funciones que usan `block_out`, `gen_row` y `gen_roots`: el resultado
es idéntico bit a bit (`tools/bitident_cases.sh` 30/30 contra 456459e,
nativo = grafo, golden pre-kernel de k2a, ESST4B y SEXS).

### 10.2 IEEEG1 nativo frente a grafo (tabla de F5)

Release (`-O3 -g`) g++-15, núcleo 37, `--t-end 10 --dt 1`,
2 × 9 corridas intercaladas (base y nueva, nativo y grafo, en cada
repetición); carga media de 1 minuto 15–30. Diferencia grafo/nativo en
mediana (entre paréntesis, en mínimo), cada tanda:

| Caso | Total antes | Total ahora | Integración antes | Integración ahora |
|---|---|---|---|---|
| WECC 179 (29 IEEEG1) | +10.6 % / +8.8 % | −1.5 % / +1.5 % | +34.1 % / +29.3 % | +4.1 % (+8.7 %) / +7.9 % (+3.9 %) |
| WECC 240, IEEEG1 en los 103 GENROU (sintético) | +24.0 % / +27.7 % | +6.2 % / +3.7 % | +44.5 % / +57.4 % | +13.3 % (+10.6 %) / +12.1 % (+15.1 %) |

Tiempos absolutos de integración (mediana): WECC 179 grafo
25.6 → 19.3 ms, nativo 19.1 → 18.5 ms; WECC 240 grafo 106.1 →
77.4 ms, nativo 73.4 → 68.3 ms (el "nativo" también baja: sus
excitatrices ya eran grafos). Con un cronómetro menos ruidoso,
`perf stat` sobre 60 s de WECC 240: grafo 1 024 M ciclos frente a
942 M del nativo (+8.7 %, antes +21 %), fallos de L2 28.8 M frente a
18.2 M (antes 56.5 M).

### 10.3 SEN con una mezcla sintética de controladores

No existe todavía un caso del SEN con sus controladores (el censo de
Infotécnica tiene familias y parámetros parciales, no un dyn). Para
medir el motor a escala SEN se armó un caso **sintético, sólo para
medir tiempos, que no son datos del SEN**: la red y las 119 máquinas
de cenp8 (§2.4) con, en cada GENROU / GENSAL, los mismos parámetros
genéricos de los casos de validación: ESST4B (`openipsl_esst4b`, grafo),
PSS2A (`psse_pss2a`, grafo) e IEEEG1 (el de las pruebas, nativo o
grafo). Generador: `tools/tds_bench/make_sen_controller_cases.py`
(escribe un README con esa advertencia junto a los dyn). Inicializa y
corre los 10 s plano y la falla de 100 ms en la barra 2240.

PSS2A: por omisión el registro de `psse_pss2a` con adelantos-atrasos
T1 = T3 = 0.15 s, T2 = T4 = 0.05 s (ganancia de alta frecuencia 18 con
KS1 = 2). T1 = T3 = 0.15 s es el valor de ejemplo de IEEE 421.5 que
OpenIPSL usa por omisión en su PSS2A (allí T2 = T4 = 0.025 s, "not
representative, need to be tuned"); 0.05 s reduce esa razón
adelanto/atraso a 3, dentro de la dispersión del censo de PSS2A de WECC
(razón media ~6.4, T. Overbye, TAMU ECEN 667). `--pss2a-set aggressive`
conserva los adelantos-atrasos del caso de validación (0.59451 /
0.0447 s, ganancia ~354): el PSS2A golpea su límite de salida en cada
oscilación tras la falla (478 cruces, 3 103 pasos BDF, 16 s de
integración) y la falla mide eventos y LU, no el motor.

Integración en ms (mediana; plano 5 repeticiones, falla 3), base
456459e frente a la versión nueva, release g++-15, núcleo 37.
La carga del nodo subió de 40 a 108 durante la tanda: los absolutos
son ruidosos, las razones dentro de cada fila valen más.

| Variante | Plano antes | Plano ahora | Falla antes | Falla ahora |
|---|---|---|---|---|
| sólo máquinas | 313 | 310 | 999 | 967 |
| + ESST4B (grafo) | 1 081 | 512 | 4 909 | 2 572 |
| + ESST4B + PSS2A (grafos) | 1 368 | 703 | 6 203 | 3 649 |
| + IEEEG1 nativo | 326 | 335 | 1 070 | 1 144 |
| + IEEEG1 grafo | 413 | 342 | 1 349 | 1 083 |
| ESST4B + PSS2A + IEEEG1 nativo | 1 341 | 716 | 7 274 | 4 421 |
| ESST4B + PSS2A + IEEEG1 grafo | 1 401 | 709 | 7 928 | 4 874 |

Por tipo de controlador (ahora, plano, sobre "sólo máquinas"): ESST4B
+202 ms, PSS2A +191 ms, IEEEG1 grafo +32 ms frente a +25 ms nativo.
Con los tres controladores, grafo y nativo quedan dentro del ruido en
plano (709 frente a 716 ms) y +10 % en la falla (mínimos 4 466 frente a
4 099 ms). Con el PSS2A moderado la falla con PSS2A pasa de 16.3 s
(conjunto agresivo) a 3.6 s. Las trayectorias nuevas son idénticas
byte a byte a las de la base en las 14 variantes, y nativo = grafo.

### 10.4 Salida: formato y señales

La escritura de la trayectoria (CSV de t y todas las incógnitas: 1 001
filas × 11 933 columnas, 234 MB) costaba ~4 s, casi tanto como la
integración. Dos opciones nuevas (entonces CSV era el formato por
omisión; ahora decide el nombre del archivo, docs/solvers-dae.es.md):

- `--out-format parquet`: la misma tabla con el escritor Parquet
  atómico de gtopt (zstd, sin diccionarios).
- `--out-signals standard`: V [p.u.] y θ [°] de cada barra, δ, Δω, Pe y
  Qe [p.u., base de la máquina] de cada máquina y las salidas de cada
  controlador; también una lista `a,b,...` de incógnitas o señales
  derivadas (`<barra>.vm`, `<barra>.va`, `<máquina>.pe`, `.qe`).

SEN sintético, falla, escritura a disco local (fase `write`, 3
repeticiones; ep = ESST4B + PSS2A, epg = + IEEEG1 grafo):

| Variante | CSV todas | CSV estándar | Parquet todas | Parquet estándar |
|---|---|---|---|---|
| ep | 3.5–4.1 s, 234 MB | 3.1–3.6 s, 161 MB | 1.07–1.23 s, 85 MB | 0.97–1.12 s, 61 MB |
| epg | 4.4–5.6 s, 251 MB | 3.1–3.6 s, 165 MB | 1.09–1.19 s, 91 MB | 1.05–1.12 s, 61 MB |

Parquet escribe ~3.5 veces más rápido y ocupa ~2.7 veces menos. El
conjunto estándar sigue grande en el SEN porque lo dominan las 2 913
barras (V y θ de cada una). Prueba: CSV y Parquet devuelven los mismos
números de doble precisión, todas y estándar
(`test_trajectory_output.cpp`).

### 10.5 PI deslizando en su límite (`--pi-sliding`)

En el ESST4B el PI interno (VM) se libera estando retenido: con x
congelado la parte proporcional lleva v dentro del límite, pero la
dinámica libre (x' = ki·u) lo empuja de vuelta. Las raíces alternan
retenido / libre a intervalos que se achican geométricamente (en el SEN
sintético, ESST4B 34–36: 2.25e-7 → 2.3e-10 s). Con
`--pi-sliding 1` (`BuildOptions::pi_sliding`, el valor por omisión) esa
liberación pasa a un modo deslizante: la salida queda en el límite y x
lo sigue (x' = (lím − kp·u − x) / 1e-4 s), la solución de Filippov sobre
v = lím; termina cuando v vuelve a pasar el límite (retenido) o cuando
la dinámica libre apunta hacia adentro (libre).

- SMIB ESST4B de OpenIPSL con VMMAX 0.6 / 0.5 / 0.45 p.u.: cruces
  10/12/15 → 4/7/7, duplicados 7/8/11 → 0/1/2; error de Efd con rtol
  1e-4 frente a una referencia con rtol 1e-9: 6.20e-4 / 2.17e-4 /
  3.31e-4 → 6.23e-4 / 2.22e-4 / 3.32e-4 p.u.; las dos referencias
  finas (apagado, encendido) coinciden en ≤ 1e-6 p.u.
- Los 15 casos × 2 solvers de `bitident_cases.sh`: idénticos byte a
  byte con la opción encendida (ningún PI se libera retenido).
- SEN sintético ESST4B + PSS2A, falla: pasos 353 → 346, cruces 10 → 4;
  diferencia máxima 4.08e-2 p.u. en Efd (ESST4B 35) en el tramo
  deslizante.

- SEN sintético con controladores ESST4B / PSS2A, 12 desconexiones de
  unidades, 10 s: con `--pi-sliding 0` dos de ellas no terminan nunca.
  Una raíz de un ESST4B cruza cada 1–50 µs de tiempo simulado desde
  9.525 s (desconexión 2) y desde 7.423 s (desconexión 5).  Deslizando
  terminan las 12: 242 y 252 pasos, 2 y 6 cruces; las otras diez no
  tienen cruces.
- Un pi cuya entrada decae (`test_pi_chatter.cpp`): 1 cruce deslizando,
  frente a 10 000 en 1.3 ms de tiempo simulado sin ello.

### 10.6 La grilla de salida no fuerza pasos

`--dt` no limita el paso: BDF y trapecio avanzan hasta el próximo
evento y las muestras salen del polinomio interpolante del paso
(`DaeSolverBackend::interpolate`). En el SMIB ESST4B y en IEEE 14 con
REGC_A (2.05 s, rtol 1e-8), con dt = 1e-2, 1e-3 y 1e-5 s los pasos son
idénticos (BDF 93 y 487, trapecio 20 500 y 20 504). Lo que crece con
dt chico es el trabajo por muestra: la proyección algebraica de cada
muestra (`--consistent-output 1`, por omisión; IEEE 14 REGC_A con
dt 1e-5: 119 412 iteraciones de Newton, integración 0.92 s frente a
0.12 s sin ella) y la escritura (205 001 filas: 3.5 s). La fase
"integrate" incluye la proyección de las muestras. Las muestras de dt
1e-3 y de dt 1e-5 en los mismos instantes coinciden en ≤ 1.4e-11 p.u.
