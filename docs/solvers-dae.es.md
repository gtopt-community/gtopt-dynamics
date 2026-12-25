[English](solvers-dae.md) | Español

# Núcleo DAE de gtopt-dynamics: formulación y los dos integradores

Este documento describe la formulación, el uso de la LU dispersa de
gtopt y los dos integradores. El solver A es BDF, con trapecio como modo
de referencia. El solver B es la colocación de Chebyshev. Los
resultados de validación están en `docs/dae-validation.es.md`.

## 1. Formulación

El sistema es una DAE semi-explícita de índice 1, escrita en forma
residual con matriz de masa diagonal:

    F(t, z, z') = M z' + φ(t, z) = 0,      M = diag(m_i).

- **Diferenciales** (m_i > 0): δ (m = 1, con δ' = ω_b Δω), Δω (m = 2H),
  flujos y f.e.m. de la máquina (m = T'd0, T''d0, …) y estados de
  control (m = T).
- **Algebraicas** (m_i = 0): tensiones de barra Vr, Vi, Pm del
  gobernador y la salida del PSS.

La red entra como un bloque de inyección de corriente Y·V − I(z) = 0.
Las ecuaciones del estator se resuelven de forma explícita en
(Id, Iq), así que la máquina no agrega incógnitas algebraicas. El
marco de referencia es síncrono a la frecuencia nominal; el COI queda
pendiente.

El Jacobiano de Newton es J = ∂φ/∂z + α·M. Cada modelo entrega sus
bloques analíticos ∂φ/∂z por medio de un `JacobianSink`. El patrón queda
fijo: cada modelo emite la misma secuencia (fila, columna) en cada
llamada y se graba una sola vez. Todos los bloques se verifican contra
diferencias centradas (`test_jacobian.cpp`, incluido un caso sintético
que lleva todos los modelos a la vez). Así quedan accesibles para el
análisis de pequeña señal (F4).

### Consumo de la LU de gtopt

- `DaeProblem::finalize` arma el patrón con `RawPatternBuilder`. Éste
  entrega el `Pattern` en CSC y el mapa de dispersión `slot`; ensamblar
  es sumar en `values[slot[k]]` sin búsquedas.
- `sparse_lu::analyze` crea el `Symbolic` **una vez** por patrón.
  `Numeric::refactor` se llama por cada actualización de J, reusando la
  secuencia de pivotes; `factor` sólo se usa si el refactor falla.
- El backend es la LU **gtopt-lu** de gtopt en todos los sistemas; KLU,
  Eigen y SuperLU sólo corren si se piden (`--lu`,
  `DaeOptions::linear_solver`; `auto` = gtopt-lu). No hay respaldo
  hacia otro backend. Una falla del orden estático (pivote diminuto, o
  crecimiento de elementos sobre `--lu-growth-trigger`, 1e4 por
  omisión) re-pivotea esa matriz con el pivoteo parcial por umbral de
  la misma gtopt-lu (`DaeOptions::lu_threshold_fallback`,
  `--lu-threshold-fallback`, activo por omisión; se cuenta en las
  estadísticas de la LU; `--lu-threshold-fallback 0` vuelve al orden
  estático estricto). Sólo una matriz que falla ambos termina la
  corrida con un error que nombra `--lu`.
- gtopt-lu usa primero **pivoteo estático**: el pivote k es la columna
  k en el orden dado. Para que ése sea el camino común:
  - la fila de balance de corriente **imaginaria** de una barra se
    asocia a Vr y la **real** a Vi, de modo que la diagonal es
    (B_kk, −B_kk) y no (G_kk ≈ 0, …);
  - las incógnitas de los dispositivos van primero, y las barras después
    en orden de grado mínimo;
  - si se pidió KLU y ésta rechaza la matriz de reinicialización (su
    forma triangular por bloques se fija en `analyze`), esa única
    matriz se factoriza con gtopt-lu.
- La reinicialización algebraica usa el mismo patrón, con las filas
  diferenciales reemplazadas por la identidad.
- Las ventanas de Chebyshev se resuelven desacopladas con la forma
  real de Schur de D (§ solver B): bloques del tamaño de BDF en el
  orden del problema. La ventana acoplada (opcional) se ordena por
  incógnita con los nodos invertidos, porque en el orden por nodo la
  diagonal D_jj se anula en el nodo central de todo N par.

## 2. Eventos

Los eventos programados son:

- falla en barra: admitancia en derivación, por defecto franca
  (1e6 p.u.);
- despeje de la falla;
- salida o cierre de una línea;
- escalón de admitancia.

Los limitadores son híbridos. Hay un anti-windup IEEE 421.5
(`NonWindup`) y una saturación de salida (`OutputClamp`). Sus cambios de
modo se detectan con funciones raíz g(t, z).

Después de cada paso o ventana aceptado:

1. Se buscan cambios de signo de g y la raíz se localiza con Illinois
   sobre la **salida densa** del integrador:
   - BDF: el polinomio de Lagrange de los últimos k + 1 puntos;
   - trapecio: Hermite cúbico;
   - Chebyshev: la serie de Chebyshev evaluada con Clenshaw.
2. Se interpola el estado en la raíz y se aplica el cambio de modo; un
   estado que queda fuera de su límite se proyecta sobre el límite.
3. `reinit_algebraic` resuelve las incógnitas algebraicas con las
   diferenciales congeladas y recalcula z'. Los modos se reevalúan y la
   solución se repite si alguno cambia.
   Con `--keep-reinit-factors 1` (`ReinitOptions::keep_factors`, apagado
   por omisión) `Simulation::run` conserva los factores LU de una
   re-inicialización a la siguiente: Newton simplificado con las mismas
   tolerancias, que refactoriza cuando una iteración reduce el residuo
   menos de 10 veces y después de cada cambio de topología o evento
   programado.  Una ronda que no converge en 10
   iteraciones (cerca de un colapso de tensión, a través de un quiebre de
   una carga) parte de nuevo desde su primer punto con un jacobiano y una
   LU por iteración, el camino de `keep_factors = false`;
   `reinit_fallbacks` en el resumen de la corrida cuenta esas rondas.
   Lo que promete la opción:
   (1) cada re-inicialización cumple las mismas pruebas de residuo y de
   paso que sin ella;
   (2) los resultados coinciden dentro del error propio del integrador, y
   operan las mismas etapas de protección y desprenden la misma carga;
   (3) la secuencia de eventos es la misma sólo si ningún relé ni límite
   roza su umbral.  Donde uno lo roza, cualquier cambio en los últimos
   dígitos puede agregar o quitar un arranque y su reposición: en el caso
   IEEE 39 con EDAC por frecuencia, rtol × (1 + 1e-9) por sí solo cambia
   107 re-inicializaciones por las 110 que da la opción.
   Una ronda que no cumple ninguna de las dos tolerancias se acepta igual
   si cada residuo algebraico está dentro de su piso de redondeo
   c·eps·sum_j |J_ij z_j| (c = `--roundoff-factor`): en una fuente de
   1e5 p.u. un ulp de V son 2e-11 p.u. de corriente, más que el 1e-11 de
   la prueba.
4. El integrador reinicia desde el punto consistente:
   - BDF: orden 1 y un punto virtual z0 − h·z'0;
   - trapecio: dos pasos de Euler implícito;
   - Chebyshev: arranque directo del polinomio desde el punto
     consistente; los pasos de Euler implícito de amortiguación son
     opcionales (`cheb_post_event_be_steps`, 0 por defecto) porque
     limitan la precisión.

## Validación de opciones (`gtopt_dyn`, `Simulation::run`)

Antes de integrar, `Simulation::run` revisa las opciones del solver y de
la simulación (`validate` en `source/simulation.cpp`); un valor malo
termina la corrida con `invalid options: <campo> must be > 0` sin
integrar nada:

| Campo | Regla |
|---|---|
| `DaeOptions.rtol`, `atol` | > 0 |
| `DaeOptions.h_min`, `h_max`, `h_init`, `h_fixed` | > 0, y `h_min <= h_max` |
| `DaeOptions.newton_tol`, `trap_newton_tol`, `cheb_newton_tol` | > 0 |
| `DaeOptions.cheb_window`, `cheb_window_max`, `cheb_be_step` | > 0 |
| `DaeOptions.cheb_h_freeze` | >= 1 |
| `ReinitOptions.tol`, `step_tol` | > 0 |
| `SimulationOptions.output_dt`, `t_end` | > 0 |

Cada prueba se escribe `!(x > 0)`, así que un NaN de una estructura
armada en código también la reprueba y nunca se integra.  En la línea de
comandos una opción numérica debe ser entera un número finito
(`std::from_chars`, sin locale): `--rtol nan`, `--rtol inf` o
`--rtol 1e-3x` es un error de uso (`--rtol: 'nan' is not a finite
number`) antes de las pruebas de arriba.

**Raíces de la lógica de relés (`--continue-logic-roots 1`).**  El
arranque o la reposición de un relé de tiempo definido no cambia ninguna
ecuación ni incógnita.  Con esta opción
(`DaeOptions::continue_logic_roots`, apagada por omisión) el paso BDF que
contiene esa raíz se conserva: las funciones de raíz se leen de nuevo, en
el resto del paso se busca una segunda raíz y el paso siguiente mantiene
su orden y tamaño.  Una raíz reinicia como antes si su dispositivo no la
declara como lógica (`DaeDevice::root_is_logic`; las etapas de tiempo
inverso nunca), si pide una maniobra, o si algún dispositivo cambia de
modo en ese punto.  `continued_roots` en el resumen de la corrida las
cuenta.

Medido en un prototipo del integrador, rtol de 1e-6 a 1e-3, contra una
referencia a 1e-8: IEEE 39 con UFLS, 10 s, 44 % menos pasos; WECC 240 con
UFLS, 5 s, 20 % menos.  El error de ángulo (rms, media geométrica) es
1.06 y 1.7 veces mayor a igual rtol.  Con rtol 1e-4 algunas etapas del
caso IEEE 39, cuya frecuencia roza sus umbrales, operan distinto; desde
1e-5 hacia abajo operan las mismas etapas de las dos formas.

**Límite de trabajo (anti-chatter).**  Un dispositivo que conmuta en
cada paso, o un paso que se achica sin llegar a `h_min`, tendría ocupada
la corrida para siempre en un mismo instante.  La corrida cuenta su
trabajo por ventana de 0.1 s de tiempo **simulado** (`WorkLimit`,
`SimulationOptions::work`) y termina cuando una cuenta pasa su cota:

| Cuenta en una ventana | Cota |
|---|---|
| Cruces de una misma raíz | 500 |
| Cruces de todas las raíces | 5 000 |
| Reinicios consistentes | 5 000 |
| Pasos aceptados | 20 000 + 2 · ventana / paso máximo |
| Cruces en toda la corrida | máx(10 000, 1000 · t_end), t_end en s |

No se lee tiempo de reloj: el mismo caso termina en el mismo instante en
cualquier máquina.  Una corrida terminada así **no tiene veredicto**.  Su
error empieza con `not evaluated: work limit at t = ...` y nombra el
dispositivo y la raíz que más conmutan; `Simulation::last_work_limit()`
da lo mismo como datos (tipo, instante, cuenta, dispositivo) y
`last_collapse()` queda vacío.  Quien llama no debe contar la
contingencia como estable ni como inestable.  `--work-limit 0` deja sólo
la cota de toda la corrida.  El arreglo está en el modelo: la política de
sostén de §2, o el modo deslizante de `--pi-sliding`.

## 3. Solver A: BDF de orden y paso variables (+ trapecio)

**Por qué.** Es el patrón de los simuladores industriales abiertos:
Dynawo y GridKit integran la DAE residual con SUNDIALS IDA
(`docs/open-source-dae.es.md`). Tres razones:

- es L-estable en órdenes 1–2 y estable en ángulo hasta el orden 5, con
  lo que amortigua los modos rígidos (T''d0 = 30 ms, TE = 0.1 s) y no
  hace falta un paso fijo pequeño;
- el control de error local y el orden variable adaptan el paso:
  pasos pequeños durante la falla y largos en la oscilación
  electromecánica lenta;
- el Newton deshonesto reutiliza la LU durante muchos pasos.

**Implementación** (`bdf_solver.cpp`, siguiendo Brenan, Campbell y
Petzold, *Numerical Solution of IVPs in DAEs*, SIAM 1996, y Hindmarsh et
al., *SUNDIALS*, ACM TOMS 31(3), 2005):

- **Coeficientes variables.** z'_{n+1} = α z_{n+1} + β, con los pesos
  exactos de Lagrange sobre los tiempos reales de la historia.
  α = Σ 1/(t_{n+1} − t_{n+1−j}). Un cambio de paso no exige interpolar
  la historia.
- **Predictor** con el polinomio por los últimos k + 1 puntos.
- **Error local.** LTE = c_k(t)·‖z_corr − z_pred‖, en la norma RMS
  ponderada por 1/(rtol·|z| + atol). Sólo entran las variables
  diferenciales, como `suppressalg` de IDA.
- **Selección de orden.** Se estima el error en k − 1 y k + 1 a partir de
  diferencias divididas de la historia y se elige el orden que permite
  el paso más largo. El orden sólo cambia tras k + 1 pasos con el mismo
  orden. La razón de paso queda en [0.5, 2] y la reducción tras un
  rechazo en [0.2, 0.9].
- **Newton deshonesto:**
  - ∂φ/∂z se guarda y se recombina con el α nuevo;
  - se refactoriza sólo si α/α_ref sale de [0.6, 1.67];
  - con un α desactualizado, la corrección se escala por 2/(1 + α/α_ref),
    como en IDA;
  - criterio de convergencia de IDA (tasa ρ, tolerancia 0.33, a lo más
    4 iteraciones);
  - si Newton falla con un Jacobiano viejo, se recalcula una vez antes
    de achicar el paso.

**Trapecio** (`trapezoidal_solver.cpp`). Es la línea base de
PowerFactory RMS, ANDES y PSS/E implícito:

- paso fijo h, con z'_{n+1} = (2/h)(z_{n+1} − z_n) − z'_n en las filas
  diferenciales;
- Newton simultáneo con un Jacobiano muy deshonesto, que se conserva
  entre pasos;
- se resuelven a lo más 12 iteraciones y el paso se parte en dos si
  Newton falla;
- dos pasos de Euler implícito después de cada discontinuidad
  amortiguan el "ringing" de las algebraicas, que el trapecio no
  disipa porque no es L-estable.

SUNDIALS IDA se puede agregar como un backend más de
`DaeSolverBackend` (opcional, BSD-3). No es necesario: el BDF propio
evita la dependencia y comparte la LU de gtopt.

## 4. Solver B: colocación de Chebyshev por ventanas

**Revisión de la literatura.**

- No hay trabajos publicados de colocación de Chebyshev en el tiempo
  para estabilidad transitoria.
- Lo más cercano son las soluciones semi-analíticas del grupo de Kai Sun
  (Adomian, series de potencias, transformación diferencial). Reportan
  aceleraciones de alrededor de 10 veces frente al trapecio.
- En matemática numérica, la colocación en los nodos de
  Chebyshev–Gauss–Lobatto (CGL) **es** un método de Runge–Kutta
  implícito con pesos de Clenshaw–Curtis. Sus propiedades:
  - es A-estable y "stiffly accurate" (el valor final cumple g = 0), pero
    **no** L-estable [Atallah & Bani Younes, arXiv:2211.14530;
    Vigo-Aguiar & Ramos 2007];
  - con N + 1 nodos, el orden en el extremo de la ventana es N + 1 si N
    es impar y N + 2 si N es par;
  - dentro de una ventana suave la precisión es espectral.
- Chebyshev–Gauss–Radau no es A-estable para la mayoría de los N.
- Para el criterio de truncamiento de la serie: Aurentz & Trefethen,
  *Chopping a Chebyshev series*, ACM TOMS 43(4), 2017.

**Método** (`chebyshev_solver.cpp`):

- **Polinomio por ventana.** En cada ventana [t0, t0 + H], cada incógnita
  es un polinomio de grado N en los N + 1 nodos CGL (nodo 0 = el inicio,
  consistente). Las N·n incógnitas nodales Z_1..Z_N resuelven

      M·(2/H) Σ_k D_jk Z_k + φ(t_j, Z_j) = 0,   j = 1..N,

  con D la matriz de diferenciación de Trefethen (*Spectral Methods in
  MATLAB*, 2000), con nodos ascendentes.
- **Newton sobre la ventana completa.** La matriz es I⊗J + (2/H)·D_sub⊗M.
  - En el Newton simplificado, J se congela al inicio de la ventana (una
    suma de Kronecker exacta) y se reutiliza mientras H, N y J no
    cambien.
  - Si no converge, se recalcula J y luego se pasa al Newton con
    Jacobianos por nodo.
  - **Solve desacoplado** (`cheb_linear = "schur"`, por omisión): con
    la forma real de Schur D_sub = Q T Qᵀ (Q ortogonal; la base de
    vectores propios tiene cond(V) ≈ 7e2 a N = 8 y 7e5 a N = 16), la
    matriz se transforma en I⊗J + (2/H)·T⊗M, casi triangular superior
    por nodos. Cada bloque 1×1 es J + (2/H)·t_kk·M, con el patrón de
    BDF, y cada par complejo un sistema real 2n×2n con las copias
    intercaladas: ⌈N/2⌉ LU gtopt-lu por ventana, analizadas una vez
    (`SymbolicCache`) y refactorizadas cuando cambian H o J. Es la idea
    de RADAU5 (Hairer y Wanner, §IV.8).
  - **Ventana acoplada** (`cheb_linear = "coupled"`, y siempre en el
    Newton con Jacobianos por nodo): el patrón I⊗P(J) ∪ D_sub⊗P(M) se
    analiza una vez por grado, en orden por incógnita con los nodos
    invertidos (`cheb_coupled_node_major` restaura el orden por nodo).
  - `cheb_h_freeze` (apagado): mantener H si el crecimiento propuesto
    está en [1, X], para reutilizar las factorizaciones.
- **Error y adaptatividad:**
  - el error es la cola |a_{N−1}| + |a_N| de los coeficientes de
    Chebyshev, en la norma ponderada de las diferenciales;
  - H sigue la regla err ∝ H^{N+1};
  - N se mueve de a 2 entre los límites, según la tasa de decaimiento
    observada de los coeficientes.
- **Salida densa** con la serie de Chebyshev (Clenshaw). La misma serie
  localiza las raíces de los eventos.
- **Reinicio** directo desde el punto consistente. Como el método no
  es L-estable, se pueden pedir pasos de Euler implícito de
  amortiguación (`cheb_post_event_be_steps`). Están apagados por
  defecto: en Kundur, dos pasos de 1 ms fijan un piso de error de
  8.8e-4 rad.

**Costo frente a A.**

- Por ventana se resuelve un sistema de N·n incógnitas, con fill-in de
  bloques densos N×N por cada incógnita diferencial.
- A cambio, una ventana de grado N avanza un H equivalente a muchos
  pasos BDF y las evaluaciones son por nodo (paralelizables).
- La comparación medida (iteraciones de Newton, factorizaciones,
  ventanas, tiempo) está en `docs/dae-validation.es.md`.

**Trabajo futuro:**

- desacoplar el sistema por autovalores de D (RADAU5 / Butcher), que es
  seguro sólo hasta unos 8–10 nodos por el condicionamiento de los
  autovectores;
- correcciones diferidas espectrales (SDC) como alternativa de orden
  alto con sistemas del tamaño de un paso.

## Opciones de línea de comandos de `gtopt_dyn` documentadas aquí

Opciones de los integradores anteriores que lista `gtopt_dyn --help`
(los interruptores numéricos toman `0|1`):

| Opción | Por defecto | Efecto |
|---|---|---|
| `--h S` | `0.005` | Paso fijo del integrador trapezoidal [s] |
| `--degree N` | `8` | Grado inicial de Chebyshev (N+1 nodos CGL por ventana) |
| `--window S` | `0.02` | Ventana inicial de Chebyshev [s] |
| `--cheb-fixed 0\|1` | `0` | Ventana y grado fijos, sin test de error (estudios de convergencia) |
| `--cheb-be-steps N` | `0` | Pasos de Euler implícito de amortiguación tras cada evento (la colocación CGL es A- pero no L-estable; apagado por defecto porque cada reinicio ya es consistente) |
| `--cheb-be-step S` | `1e-3` | Largo de esos pasos [s] |
| `--newton-noise-floor 0\|1` | `0` | El test de Newton también acepta una corrección cuyas componentes, cada una descontada de su piso de redondeo c·eps·s_i (`--roundoff-factor`), quedan bajo la cota de la primera iteración de IDA: una corrección hecha de redondeo cuenta como convergida sea cual sea la tasa |
| `--algebraic-weight-floor 0\|1` | `0` | Peso de error de una incógnita algebraica 1/(rtol\|z_i\| + max(atol, c·eps·s_i)), su precisión alcanzable (las diferenciales conservan atol) |
| `--roundoff-stats 0\|1` | `0` | Registra \|dz_i\|/(eps·s_i) de las correcciones de Newton de las incógnitas algebraicas (el piso de redondeo observado) en las estadísticas del integrador |
| `--lu-threshold-fallback 0\|1` | `1` | Una falla de la LU en orden estático (pivote diminuto, crecimiento) se re-pivotea en gtopt-lu con pivoteo parcial por umbral antes de reportarse (nunca otro backend); `0`: el orden estático estricto |
| `--lu-profile 0\|1` | `0` | Mide el tiempo de factorizar y resolver con la LU en las estadísticas y la línea `newton lu` (sólo tiempos; la corrida es idéntica bit a bit) |
| `--continue-logic-roots 0\|1` | `0` | El arranque, la reposición o el temporizador de un relé de tiempo definido no reinicia el integrador (bdf); usar con rtol ≤ 3e-5, ver abajo |
| `--keep-reinit-factors 0\|1` | `0` | Conserva los factores LU de una re-inicialización a la siguiente: menos factorizaciones, resultados iguales hasta la tolerancia de Newton, no bit a bit |
| `--work-limit 0\|1` | `1` | Una corrida cuyos pasos o conmutaciones se acumulan en 0.1 s de tiempo simulado termina como "no evaluada" y nombra el dispositivo; `0`: sólo la cota de raíces de toda la corrida |
| `--pi-sliding 0\|1` | `1` | Un limitador PI sin windup se desliza sobre su límite (solución de Filippov) en vez de oscilar entre retenido y libre; `0`: sólo la conmutación retenido / libre de IEEE 421.5 |
| `--progress 0\|1` | `0` | Imprime el tiempo simulado cada ~1/200 de `t_end` |
| `--out-format NOMBRE` | según el nombre de `--out` | Formato de la trayectoria, `csv` o `parquet` (zstd). Sin la opción: deciden los nombres `.csv` y `.parquet`, `--out -` es CSV y cualquier otro nombre es Parquet (CSV en una compilación sin Arrow, donde pedir Parquet es un error) |
| `--column NOMBRE` | — | Agrega una señal a las columnas de la trayectoria (repetible), junto a `--out-signals` |
| `--dump-models[=A,B,...]` | — | Imprime los grafos de bloques compilados como `models.json` (todos los modelos o los listados) y termina |
