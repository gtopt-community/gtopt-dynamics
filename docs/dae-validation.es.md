[English](dae-validation.md) | Español

# Validación del núcleo DAE

Resultados de `test/source/test_validation.cpp` (doctest; cada caso
imprime una fila). Los errores se miden en los instantes de la
trayectoria de referencia, interpolando la salida cada 5 ms. Las
tolerancias de las pruebas son:

- BDF y Chebyshev: rtol = 1e-6, atol = 1e-8;
- trapecio: h = 5 ms.

Los tiempos vienen de un build RelWithDebInfo (g++-15, -O2) en la
máquina de referencia de desarrollo, con un hilo; cada tiempo es el mínimo de 3 a 9 corridas
(la máquina estaba compartida). Los tiempos de las tablas no incluyen
la proyección de la salida (§2b), que es un costo fijo por muestra
igual para los tres integradores. **Todos** los sistemas (BDF, trapecio,
ventanas de Chebyshev, reinicialización) se factorizan con la LU
gtopt-lu, que es la referencia; KLU, Eigen y SuperLU sólo se
usan si se piden con `--lu` (§5). Las tablas de exactitud no dependen
del tipo de build.

## 1. Casos y referencias

| Caso | Modelos | Evento | Referencia |
|---|---|---|---|
| `psd_omib` | GENCLS vs barra infinita | salida de 1 de 2 circuitos, t = 1 s | PSS/E (PowerSimulationsDynamics.jl, BSD-3) |
| `psd_three_bus` / genrou | GENROU con saturación, carga Z | salida de la línea 101-102, t = 1 s | PSS/E |
| `psd_three_bus` / genrou_nosat | GENROU, S(1.0) = 0 | ídem | PSS/E |
| `psd_three_bus` / sexs | GENROU + SEXS | ídem | PSS/E (V102, Efd) |
| `kundur_k2a` | 4 × sexto orden + SEXS + TGOV1 + STAB1 | falla franca en B1, 1.0–1.1 s | PowerFactory RMS (TOPS, MIT) |
| `ieee9_classical` | 3 × GENCLS, carga Z | falla en B7 a 1.0 s, despeje a 1.083 s abriendo L5-7 | integrador independiente (Kron + RK4, h = 1e-4) |
| `openipsl_psse` (25 casos) | máquinas y controles PSS/E de OpenIPSL (GENROU/GENROE/GENSAL/GENSAE; 13 excitatrices, 5 gobernadores, 3 PSS) | falla franca en la barra FAULT, 2.00–2.15 s | OpenModelica 1.27.1 sobre OpenIPSL (BSD-3); ver [`openipsl-coverage.md`](openipsl-coverage.md) |
| `kundur_k2a` + `k2a_wave1.dyn.json` | ola 1 OpenIPSL de punta a punta: GENROE + ESAC1A, GENSAE + SCRX, GENROE + ESST1A + GAST + PSS1A, GENROU + ESDC1A | falla franca en B1, 1.0–1.1 s | sin referencia externa: inicio plano, validación, estabilidad y amortiguamiento (20 s; Δω relativo en 18–20 s < 0.3 del pico, medido 0.05–0.09) |
| `psse_psd_wave1` | GENROE, GENSAE, ESAC1A, GAST (3 barras) | salida de la línea 101-102, t = 1 s | PSS/E (PowerSimulationsDynamics.jl, pruebas 16, 19, 20, 21) |

Hallazgos de modelado durante la validación:

1. **GENCLS (OMIB).** La trayectoria de PSS/E calza con la forma de
   potencia del swing, 2H Δω' = Pm − Te − D·Δω: el error baja de
   2.0e-3 a 0.95e-3 rad respecto de la forma PSS/E de GENROU. El caso
   usa `"swing": "power"`.
2. **GENROU.** S(1.0) = 0 apaga la saturación, como en PSS/E: el caso
   NO_SAT (S(1.0) = 0, S(1.2) = 1) sólo calza así (6e-5 rad contra
   6e-2 rad).
3. **Kundur.** Se encontró y corrigió un error de cableado: el PSS
   quedaba desconectado. Hay una prueba de regresión.

**Referencias de OpenIPSL (OpenModelica).** Cada prueba de OpenIPSL se
corre con la carga a impedancia constante (envoltorio
`cases/openipsl_psse/reference/<NOMBRE>_Z.mo`) en el contenedor
`openmodelica/openmodelica:v1.27.1-minimal` (MSL 4.0.0 instalada una vez
en el directorio de trabajo, `install_msl.mos`), DASSL con tolerancia
1e-9, 2000 intervalos en 10 s; `reference/run_openmodelica.sh` lo hace
para todos los envoltorios y `reference/extract_reference.py` guarda las
columnas de referencia comprimidas (`<nombre>.csv.zst`, zstd -19).  El
script toma `OPENIPSL` (el árbol de OpenIPSL) y `WORK` (un directorio
de trabajo).  Segunda y
tercera referencia: los resultados de PSS/E que publica PSD
(`psse_psd_wave1`) y ANDES 2.0 (corrido aparte, nunca enlazado;
`cases/psse_psd_wave1/reference/run_andes_wave1.py`) para los modelos que
ANDES tiene (ESST1A, ESDC1A, IEEEX1, ESAC1A, EXAC1, EXAC2, AC8B, GAST).

## 2. Exactitud y costo frente a la referencia

Errores máximo y medio de δ (rad), o de V y Efd (p.u.). Las columnas
de costo son:

- **wall**: tiempo de pared en ms, build RelWithDebInfo;
- **Newton**: iteraciones de Newton;
- **pasos**: pasos aceptados (Chebyshev: ventanas);
- **LU**: factorizaciones y refactorizaciones (Chebyshev: cada bloque
  de Schur cuenta una, ⌈N/2⌉ por ventana factorizada; §4).

| Caso | Solver | Error máx. | Error medio | wall ms | Newton | pasos | LU |
|---|---|---|---|---|---|---|---|
| OMIB δ (20 s) | bdf | 9.95e-04 | 4.16e-04 | 2 | 1494 | 761 | 22 |
| | trap | 1.32e-03 | 5.81e-04 | 5 | 11603 | 4000 | 5 |
| | cheb | 1.10e-03 | 4.81e-04 | 4 | 362 | 111 | 77 |
| GENROU δ (20 s) | bdf | 6.23e-05 | 1.29e-05 | 2 | 910 | 469 | 25 |
| | trap | 7.86e-05 | 1.66e-05 | 9 | 11764 | 4000 | 5 |
| | cheb | 6.42e-05 | 1.33e-05 | 6 | 375 | 109 | 60 |
| GENROU NO_SAT δ | bdf | 6.26e-05 | 1.44e-05 | 2 | 911 | 468 | 26 |
| | trap | 8.16e-05 | 1.85e-05 | 11 | 14709 | 4000 | 5 |
| | cheb | 6.67e-05 | 1.49e-05 | 6 | 409 | 109 | 60 |
| SEXS V102 / Efd | bdf | 1.80e-04 / 3.15e-04 | 2.2e-06 / 6.8e-06 | 2 | 906 | 466 | 25 |
| | trap | 2.17e-04 / 3.29e-04 | 2.4e-06 / 6.9e-06 | 12 | 13702 | 4000 | 5 |
| | cheb | 1.80e-04 / 3.15e-04 | 2.2e-06 / 6.8e-06 | 6 | 373 | 109 | 64 |
| Kundur δ peor máquina (10 s) | bdf | 5.35e-02 | 1.53e-02 | 9 | 1453 | 740 | 361 |
| | trap | 4.72e-02 | 1.27e-02 | 28 | 7639 | 2016 | 237 |
| | cheb | 5.35e-02 | 1.53e-02 | 48 | 571 | 110 | 364 |
| Kundur Δω peor máquina | bdf / cheb | 2.67e-04 | 4.37e-05 | | | | |
| | trap | 2.47e-04 | 4.12e-05 | | | | |
| IEEE 9 δij vs RK4 (3 s) | bdf | 5.65e-05 | 1.09e-05 | 1 | 403 | 180 | 47 |
| | trap | 3.01e-03 | 1.02e-03 | 3 | 1886 | 601 | 40 |
| | cheb | 3.92e-08 | 7.81e-09 | 9 | 158 | 27 | 108 |

Lectura de la tabla:

- **Frente a PSS/E**, los tres integradores dan el mismo error: la
  diferencia que queda es de modelo o de la referencia, no del
  integrador.
- **Frente a la referencia exacta** (IEEE 9 contra RK4 con h = 1e-4),
  Chebyshev llega a 4e-8, BDF a 6e-5 con rtol = 1e-6 y el trapecio a
  3e-3 con h = 5 ms.

Criterios de aceptación de las pruebas:

- PSS/E: los de PowerSimulationsDynamics.jl, es decir 2e-3 rad para
  OMIB y 1e-2 p.u. para V y Efd. Para GENROU se usa 5e-3 rad.
- Kundur: el de TOPS, error medio de δ < 0.02 rad.
- IEEE 9: 5e-3 rad.

**Kundur en contexto.** TOPS, que publica la referencia, obtiene un
error máximo de 5.26e-2 rad y medio de 1.30e-2 rad frente a PowerFactory.
Esos números son de su propio modelo, corrido aquí con RK45 de
`max_step = 5 ms`. gtopt-dynamics obtiene 5.35e-2 y 1.53e-2 rad, y la
diferencia máxima entre gtopt-dynamics y TOPS en G1 es de 6e-3 rad.
La brecha restante con PowerFactory es de modelo, no de integración:
los tres integradores coinciden entre sí.

## 2b. Salida densa consistente

El interpolante de cada integrador controla el error de las incógnitas
diferenciales, pero entre pasos deja un residuo en las ecuaciones
algebraicas (el balance de corriente de la red). Por omisión
(`SimulationOptions::consistent_output`, CLI `--consistent-output`)
cada muestra de salida se proyecta sobre phi_alg = 0 con las
diferenciales fijas (`AlgebraicProjector`: Newton simplificado con la
matriz de reinicialización, factorizada una vez y refactorizada sólo
si la iteración se frena). Kundur, 0–3 s, rtol 1e-6, máx |phi_alg| en
las muestras (prueba `Dense output satisfies the algebraic
constraints`):

| Solver | sin proyección (p.u.) | con proyección (p.u.) |
|---|---|---|
| BDF | 4.7e-07 | 7.5e-11 |
| trapecio | 5.6e-03 | 7.0e-11 |
| Chebyshev | 5.5e-09 | 1.0e-10 |

Con rtol 1e-4 el residuo sin proyección llega a ~1e-2 p.u. La
proyección cuesta ~1 iteración de Newton por muestra (Kundur 10 s,
salida cada 10 ms: 900 iteraciones, 2 factorizaciones, unos 5 ms);
`--consistent-output 0` da la salida anterior.

`--output-projection-tol X` (`SimulationOptions::output_projection_tol`,
1e-10 p.u. por omisión) termina la proyección de una muestra.  Con 1e-6
un caso nacional necesita la mitad de las iteraciones de Newton de la proyección
(4 241 → 2 101) y un tercio de sus factorizaciones (116 → 38), y |V|
cambia a lo más 1.1e-6 p.u., muy por debajo del error de integración con
el rtol por omisión.  La trayectoria misma no cambia.
`project_samples = false` omite la proyección cuando nadie lee una
incógnita algebraica; el resultado de la corrida, incluido un colapso de
tensión, es el mismo (`test_engine_collapse.cpp`).

## 3. A frente a B y convergencia (Kundur, 0–5 s)

La referencia es BDF con rtol = 1e-8, atol = 1e-10 y h_max = 10 ms. La
tabla da el error máximo de δ1 en la grilla de 5 ms; build
RelWithDebInfo.

| Estudio | Ajuste | Error máx. δ1 (rad) | wall ms | Newton | pasos/ventanas |
|---|---|---|---|---|---|
| BDF | rtol 1e-3 | 1.46e-03 | 4 | 606 | 307 |
| BDF | rtol 1e-4 | 5.14e-04 | 5 | 760 | 380 |
| BDF | rtol 1e-5 | 6.59e-05 | 6 | 977 | 491 |
| BDF | rtol 1e-6 | 3.32e-06 | 8 | 1205 | 640 |
| trapecio | h 10 ms | 1.57e-02 | 13 | 3330 | 518 |
| trapecio | h 5 ms | 7.40e-03 (÷2.1) | 19 | 5326 | 1019 |
| trapecio | h 2.5 ms | 2.86e-03 (÷2.6) | 27 | 8080 | 2011 |
| trapecio | h 1.25 ms | 1.22e-03 (÷2.3) | 43 | 14177 | 4017 |
| Chebyshev, H = 100 ms fijo | N = 4 | 8.31e-04 | 21 | 499 | 70 |
| | N = 6 | 2.46e-05 | 36 | 496 | 70 |
| | N = 8 | 3.91e-07 | 55 | 505 | 71 |
| | N = 10 | 3.97e-08 | 79 | 532 | 74 |
| | N = 12 | 4.25e-08 (piso de la referencia) | 106 | 494 | 70 |
| Chebyshev adaptativo | rtol 1e-6 | 3.61e-08 | 38 | 451 | 85 |

Notas:

- **BDF.** El error global sigue a la tolerancia: un orden de magnitud
  menos por cada década de rtol entre 1e-4 y 1e-6.
- **Trapecio.** Al partir h a la mitad el error cae entre 2.1 y 2.6
  veces, no 4: el orden 2 nominal se degrada a orden 1. Las causas son:
  - los dos pasos de Euler implícito que siguen a cada discontinuidad;
  - los ~25 cambios de modo de los limitadores (PSS ±0.03, techo del
    AVR), que el paso fijo atraviesa cada vez.

  Es el comportamiento conocido de los simuladores de paso fijo.
- **Chebyshev.** La convergencia en el grado es geométrica: el error se
  divide por 30–60 cada vez que N sube en 2, hasta el piso de la
  referencia (4e-8). Es la convergencia espectral esperada en ventanas
  suaves; los eventos sólo cortan ventanas.
- **Estimador de error de Chebyshev.** Es conservador: con rtol = 1e-4
  entrega 1.6e-7.
- **Amortiguación tras eventos.** En una primera versión había dos pasos
  de Euler implícito de 1 ms después de cada evento, que fijaban un piso
  de error de 8.8e-4 rad. La reinicialización ya es consistente, así que
  los pasos se quitaron; la opción `cheb_post_event_be_steps` sigue
  disponible.

## 4. Orden y costo del solver B frente a A

- **Orden.** En el extremo de la ventana es N + 1 si N es impar y N + 2
  si N es par. En una ventana suave el error decae en forma geométrica
  con N, lo que se confirma en §3.
- **Solve desacoplado (Schur, por defecto).** La matriz de Newton
  simplificado de la ventana es I⊗J + (2/H)·D⊗M, con D (N×N) la parte
  interior de la matriz de diferenciación. Como en RADAU5 (Hairer y
  Wanner, *Solving ODEs II*, §IV.8) se desacopla con una semejanza de
  D. Se eligió la **forma real de Schur** D = Q T Qᵀ y no la
  diagonalización D = V Λ V⁻¹, porque V se vuelve mal condicionada:

  | N | 2 | 4 | 6 | 8 | 10 | 12 | 14 | 16 |
  |---|---|---|---|---|---|---|---|---|
  | cond₁(V), vectores propios | 4.5 | 23 | 1.3e2 | 7.3e2 | 4.0e3 | 2.2e4 | 1.2e5 | 6.7e5 |
  | cond(Q), Schur | 1 | 1 | 1 | 1 | 1 | 1 | 1 | 1 |
  | bloques 2×2 (pares complejos) | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 |

  cond(V) crece ~2.3 veces por grado: a N = 16 perdería casi 6 dígitos
  en la transformación. Q es ortogonal, así que no se pierde nada a
  ningún N; el precio es que T es casi triangular superior y la
  solución es una sustitución hacia atrás por bloques (O(N²·n) flops
  densos, despreciables frente a la LU). Cada bloque 1×1 es
  J + (2/H)·t_kk·M (el patrón de la matriz de BDF) y cada par complejo,
  estandarizado con diagonal igual, el sistema real 2n×2n con las dos
  copias de cada incógnita intercaladas. Cada patrón se analiza **una
  vez** (`SymbolicCache` compartido entre grados) y se refactoriza
  cuando cambian H o J. Radau IIA (s = 3–5) no hizo falta: con Schur
  la colocación de Chebyshev no tiene problema de condicionamiento.
  El camino acoplado sigue disponible (`--cheb-linear coupled`); las
  dos trayectorias coinciden a 1e-9 rad (prueba `Schur and coupled
  Chebyshev windows give the same trajectory`).
- **Trabajo frente a precisión.** Error máximo de δ frente a BDF con
  rtol = 1e-10, atol = 1e-12, h_max = 5 ms (Kundur: δ1 en 0–5 s;
  IEEE 9: δ2 en 0–3 s), atol = rtol·1e-2, LU gtopt-lu:

  | Caso | Solver | rtol | Error máx. (rad) | wall ms | Newton | pasos | LU |
  |---|---|---|---|---|---|---|---|
  | Kundur | BDF | 1e-3 | 1.46e-03 | 4.9 | 606 | 307 | 194 |
  | | | 1e-4 | 5.14e-04 | 6.1 | 760 | 380 | 235 |
  | | | 1e-6 | 3.30e-06 | 8.8 | 1205 | 640 | 359 |
  | | | 1e-8 | 6.75e-08 | 13.5 | 1972 | 1040 | 499 |
  | | Chebyshev acoplado | 1e-3 | 1.48e-05 | 55.4 | 307 | 79 | 93 |
  | | | 1e-4 | 5.15e-07 | 67.1 | 355 | 76 | 98 |
  | | | 1e-6 | 1.02e-08 | 84.9 | 451 | 85 | 97 |
  | | | 1e-8 | 1.79e-09 | 119.1 | 534 | 85 | 108 |
  | | Chebyshev Schur | 1e-3 | 1.48e-05 | 22.6 | 307 | 79 | 250 |
  | | | 1e-4 | 5.15e-07 | 30.5 | 355 | 76 | 278 |
  | | | 1e-6 | 1.02e-08 | 36.8 | 451 | 85 | 309 |
  | | | 1e-8 | 1.79e-09 | 57.5 | 534 | 85 | 353 |
  | IEEE 9 | BDF | 1e-3 | 8.73e-03 | 0.7 | 185 | 87 | 33 |
  | | | 1e-4 | 2.70e-03 | 0.8 | 238 | 107 | 37 |
  | | | 1e-6 | 4.89e-05 | 1.2 | 403 | 180 | 47 |
  | | | 1e-8 | 5.01e-07 | 2.1 | 762 | 325 | 56 |
  | | Chebyshev acoplado | 1e-3 | 1.55e-04 | 6.8 | 134 | 24 | 42 |
  | | | 1e-4 | 2.65e-05 | 8.0 | 123 | 24 | 32 |
  | | | 1e-6 | 1.99e-08 | 13.1 | 158 | 27 | 35 |
  | | | 1e-8 | 9.80e-09 | 24.4 | 240 | 27 | 53 |
  | | Chebyshev Schur | 1e-3 | 1.55e-04 | 4.5 | 134 | 24 | 91 |
  | | | 1e-4 | 2.65e-05 | 5.2 | 123 | 24 | 88 |
  | | | 1e-6 | 1.99e-08 | 8.1 | 158 | 27 | 108 |
  | | | 1e-8 | 9.80e-09 | 16.7 | 240 | 27 | 155 |

  (prueba `Work-precision: BDF vs coupled and Schur Chebyshev`).
- **A igual exactitud alta (~1e-8–7e-8 rad en Kundur):**
  - BDF necesita rtol ≈ 1e-8: 13.5 ms y 6.75e-8 rad, 1040 pasos;
  - Chebyshev Schur con rtol 1e-6: 36.8 ms y 1.02e-8 rad, 85 ventanas
    (antes, con la ventana acoplada en KLU: 56 ms).

  Chebyshev usa 4 veces menos iteraciones de Newton y 12 veces menos
  pasos, y queda a 2.7 veces el tiempo de BDF (antes 4.7). Con el solve
  desacoplado cada ventana cuesta ⌈N/2⌉ factorizaciones del tamaño de
  BDF (n o 2n) en lugar de una de N·n con bloques densos N×N: 2.3
  veces menos tiempo que la ventana acoplada a igual trayectoria.
- **Lo que queda.** Con la LU ya barata, el perfil de una corrida de
  Kundur (10 s, rtol 1e-4) es: factorizaciones gtopt-lu 18 %, solves
  gtopt-lu 6 %, sustitución de Schur 5 %, coeficientes de Chebyshev y
  Clenshaw 5 % (con la tabla de cosenos; antes 8 %), y el resto en la
  evaluación de los modelos. Casi todas las ventanas se refactorizan:
  H cambia en cada ventana (la matriz depende de 2/H, por eso la
  comparación de H es exacta por omisión), y además cada raíz o evento
  reinicia la ventana y J se refresca cuando Newton se frena. Dos
  políticas de reutilización quedaron como opciones apagadas:
  - `--cheb-refactor-tol X` reutiliza la factorización mientras
    |H_f/H − 1| <= X. Con X = 0.1–0.5 ahorra a lo sumo 5 % de las
    factorizaciones en Kundur, y con X = 0.2 a rtol 1e-4 cambió el
    orden de dos conmutaciones de limitador (error 7.5e-2 rad en vez de
    9e-7): no compensa;
  - congelar H para crecimientos pequeños (RADAU5,
    `--cheb-h-freeze 1.2`) no ahorró factorizaciones en Kundur y en
    OMIB impidió que la ventana creciera (5 veces más ventanas). Las ⌈N/2⌉
  factorizaciones son independientes y se podrían repartir en el
  `WorkPool` de gtopt; con n = 82 cada una toma microsegundos y no
  compensa el costo de despacho, así que no se paralelizó.
- **En casos pequeños y suaves** (OMIB, GENROU, 3 barras), Chebyshev
  queda a 1.3–3 veces el tiempo de BDF, con 2–6 veces menos
  iteraciones.
- **Cuándo conviene B:**
  - cuando se necesita alta precisión;
  - cuando hacen falta salida densa espectral y raíces de eventos muy
    precisas;
  - como referencia de verificación (IEEE 9: 4e-8 frente a 6e-5 de BDF
    con rtol = 1e-6);
  - para paralelizar en el tiempo: las N evaluaciones por nodo y la
    descomposición por bloques son independientes (trabajo futuro).
- **Cuándo conviene A:** para producción con eventos frecuentes y
  tolerancias de ingeniería (1e-3 a 1e-4), BDF es el integrador
  correcto.

## 5. Backends de LU

La LU **gtopt-lu** de gtopt es la de referencia y la de omisión en todo
(BDF, trapecio, ventanas de Chebyshev y reinicialización). KLU, Eigen
y SuperLU corren **sólo si se piden** (`--lu klu|eigen|superlu`,
`DaeOptions::linear_solver`); `auto` es gtopt-lu. No hay respaldo
hacia otro backend: una falla del orden estático la re-pivotea la
misma gtopt-lu con pivoteo por umbral (`--lu-threshold-fallback`,
activo por omisión, disparador de crecimiento 1e4), y sólo una matriz
que también falla así termina la corrida con un error que nombra
`--lu`. El mismo caso se corre con todos los backends
(prueba `Kundur fault clearing on every LU backend`). Kundur, 10 s,
rtol = 1e-4, tiempo de pared (mínimo de 9 corridas):

| LU | BDF | Chebyshev Schur (omisión) | Chebyshev acoplado |
|---|---|---|---|
| gtopt-lu | 7 ms | **38 ms** | 78 ms |
| KLU | 8 ms | 37 ms | 53 ms |
| Eigen SparseLU | 17 ms | 93 ms | 173 ms |
| antes: gtopt-lu | 6 ms | — | 914 ms (1 081 ms re-medido) |

Notas:

- **Por qué la gtopt-lu tardaba 914 ms.** No era falta de pivoteo en la
  LU, era el uso: la ventana acoplada se ordenaba por nodo
  (j·n + p). En ese orden la diagonal lleva D_jj, que vale cero en el
  nodo central de todo N par, y el bloque D⊗M rellena entre todos los
  nodos. El perfil (perf) daba 80 % en `builtin_factor` (relleno
  masivo, pivote nulo al final) más el rescate silencioso con KLU de
  cada ventana. Arreglos:
  - **orden por incógnita con los nodos invertidos** (fin de la ventana
    primero) para la ventana acoplada: el bloque D de cada incógnita
    diferencial queda contiguo y, invertido, no tiene pivotes que se
    anulen (min |pivote| / max |D| ≥ 0.05 hasta N = 16, contra 1e-16
    en el orden por nodo con N par). `--cheb-node-major 1` vuelve al
    orden anterior, que con gtopt-lu falla con un error explícito;
  - el **solve desacoplado de Schur** (§4), con sistemas del tamaño de
    BDF en el orden del problema;
  - un `SymbolicCache` para no repetir el análisis por grado.
- **Reinicialización.** La matriz de reinicialización consistente
  (identidad en las filas diferenciales) se factoriza con gtopt-lu
  en el orden del problema. Sólo cuando se pide KLU explícitamente, y
  KLU la declara singular (su forma triangular por bloques se fija en
  `analyze` y ve un transversal numéricamente nulo aunque cond = 78),
  esa única matriz pasa a gtopt-lu y el paso siguiente vuelve a KLU.
- **gtopt no necesitó cambios**: gtopt-lu factoriza todas las
  matrices de gtopt-dynamics en el orden correcto, así que no se
  agregó pivoteo parcial a `sparse_lu`.

## 6. Cómo reproducir

```bash
# gtopt: the gtopt.lock commit (fetched), or -DGTOPT_SOURCE_DIR=<checkout
# at that commit>
cmake -S all -B build-rel -G Ninja -DCMAKE_BUILD_TYPE=RelWithDebInfo
cmake --build build-rel -j4 --target gtopt_stabilityTests gtopt_stabilityStandalone
ulimit -c unlimited
build-rel/test/gtopt_stabilityTests            # imprime las tablas
build-rel/standalone/gtopt_dyn --case cases/kundur_k2a/k2a.json \
  --dyn cases/kundur_k2a/k2a.dyn.json --solver cheb --out k2a.csv
```
