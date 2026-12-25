English | [Español](solvers-dae.es.md)

# gtopt-dynamics DAE core: formulation and the two integrators

This document describes the formulation, the use of gtopt's sparse LU
and the two integrators. Solver A is BDF, with the trapezoidal rule as
a reference mode. Solver B is Chebyshev collocation. The validation
results are in `docs/dae-validation.md`.

## 1. Formulation

The system is a semi-explicit index-1 DAE, written in residual form
with a diagonal mass matrix:

    F(t, z, z') = M z' + φ(t, z) = 0,      M = diag(m_i).

- **Differential** (m_i > 0): δ (m = 1, with δ' = ω_b Δω), Δω (m = 2H),
  machine fluxes and EMFs (m = T'd0, T''d0, …) and control states
  (m = T).
- **Algebraic** (m_i = 0): bus voltages Vr, Vi, governor Pm and the PSS
  output.

The network enters as a current-injection block Y·V − I(z) = 0. The
stator equations are solved explicitly in (Id, Iq), so the machine adds
no algebraic unknowns. The reference frame is synchronous at nominal
frequency; the COI is pending.

The Newton Jacobian is J = ∂φ/∂z + α·M. Each model provides its
analytic blocks ∂φ/∂z through a `JacobianSink`. The pattern is fixed:
each model emits the same (row, column) sequence on every call and it
is recorded only once. All blocks are checked against central
differences (`test_jacobian.cpp`, including a synthetic case that
carries all the models at once). This way they are available for
small-signal analysis (F4).

### Use of the gtopt LU

- `DaeProblem::finalize` builds the pattern with `RawPatternBuilder`.
  It delivers the `Pattern` in CSC and the scatter map `slot`;
  assembling is adding into `values[slot[k]]` without lookups.
- `sparse_lu::analyze` creates the `Symbolic` **once** per pattern.
  `Numeric::refactor` is called on each update of J, reusing the pivot
  sequence; `factor` is only used if the refactor fails.
- The backend is gtopt's **gtopt-lu** on all systems; KLU, Eigen and
  SuperLU only run if requested (`--lu`, `DaeOptions::linear_solver`;
  `auto` = gtopt-lu). There is no fallback to another backend.
- The gtopt-lu uses **static pivoting** first: pivot k is column k in
  the given order. A static-order failure (tiny pivot, or element
  growth above `--lu-growth-trigger`, default 1e4) re-pivots that
  matrix with gtopt-lu's threshold partial pivoting
  (`DaeOptions::lu_threshold_fallback`, `--lu-threshold-fallback`,
  default on; still gtopt-lu, counted in the LU statistics); only a
  matrix that fails both ends the run with an error that names `--lu`.
  `--lu-threshold-fallback 0` restores the strict static order. To keep
  the static order the common path:
  - the **imaginary** current-balance row of a bus is paired with Vr
    and the **real** one with Vi, so that the diagonal is
    (B_kk, −B_kk) and not (G_kk ≈ 0, …);
  - the device unknowns go first, and the buses after them in
    minimum-degree order;
  - if KLU was requested and it rejects the re-initialization matrix
    (its block triangular form is fixed in `analyze`), that single
    matrix is factorized with the gtopt-lu.
- The algebraic re-initialization uses the same pattern, with the
  differential rows replaced by the identity.
- The Chebyshev windows are solved decoupled with the real Schur form
  of D (§ solver B): blocks of BDF size in the order of the problem.
  The (optional) coupled window is ordered by unknown with the nodes
  reversed, because in node order the diagonal D_jj vanishes at the
  central node for every even N.

### Condicionamiento de la matriz de Newton (`--newton-condest`)

El equivalente del kappa de un LP es cond(M) de la matriz que factoriza
el integrador, M = (α/h)·∂F/∂z' + ∂F/∂z. Con `--newton-condest 1`
(`DaeOptions::newton_condest`, apagado por defecto) cada factorización
del integrador (bdf, trap, cheb: bloques de Schur, ventana acoplada,
pasos de Euler) agrega una estimación

  κ₁(M) = ‖M‖₁ · est ‖M⁻¹‖₁,

con ‖M‖₁ la mayor suma de columna (O(nnz)) y est ‖M⁻¹‖₁ el estimador
de Hager–Higham (N. J. Higham, *FORTRAN codes for estimating the
one-norm of a real or complex matrix, with applications to condition
estimation*, ACM TOMS 14(4):381–396, 1988; LAPACK `xLACON`/`xLACN2`):

1. x = e/n, y = M⁻¹x, ξ = sign(y), z = M⁻ᵀξ, j = argmax |z_j|;
2. x = e_j, y = M⁻¹x; si sign(y) repite ξ o ‖y‖₁ no crece, termina;
   si no, ξ = sign(y), z = M⁻ᵀξ y vuelve a 2 (a lo más 5 vueltas);
3. la estimación alternativa x_i = ±(1 + (i−1)/(n−1)) protege de los
   contraejemplos de Hager: est = max(est, 2‖M⁻¹x‖₁/(3n)).

Es una cota inferior de ‖M⁻¹‖₁, exacta o dentro de un factor 3 en la
práctica, con unas 4–5 soluciones con los factores de M: las de Mᵀ con
`sparse_lu::Numeric::solve_transpose` de gtopt (barridos triangulares
Uᵀ y Lᵀ sobre los mismos factores, permutaciones al revés: ninguna
factorización extra, nada reservado; gtopt-lu, KLU y SuperLU; Eigen no
la tiene y cuenta como falla). ‖M‖₁ se toma al factorizar (O(nnz),
sólo con la opción). Los factores de M y las
iteraciones de Newton no cambian: la trayectoria es bit a bit la de la
corrida sin la opción, y apagada no se calcula ni se reserva nada.

`SolverStats::condition` guarda min, mediana (histograma logarítmico de
10 casillas por década: ±10^0.05), máx, el tiempo y el evento del máximo
(`jacobian`: ∂F/∂z nuevo; `alpha`: ∂F/∂z viejo con un α nuevo;
`window`, `window_exact`, `be_step` en cheb), el número de estimaciones,
de fallas (una solución falló) y de soluciones. El informe
(`--report`) los lleva en `newton_condition` (null sin la opción).
El factor de crecimiento de la LU, max|U|/max|A| de cada factorización
del gtopt-lu, va en `SolverStats::lu` y en las líneas de resumen (ver
«LU estabilizada»).

El costo es de ~5 soluciones y una pasada O(nnz) por factorización; la
opción está apagada por defecto.

### Newton–Krylov con la LU congelada (`--newton-krylov`)

El Newton deshonesto de BDF reusa la LU de M(α_ref) mientras
α/α_ref ∈ [0.6, 1.67] y corrige el paso con 2/(1 + α/α_ref) (IDA): es
una iteración de Richardson sobre M(α_ref)⁻¹·M(α), que diverge cuando
ρ(I − M⁻¹J) > 1 (un α cuatro veces mayor, una falla que cambia la red).
Con `--newton-krylov 1` (`DaeOptions::newton_krylov`, apagado por
defecto) la ecuación lineal de cada iteración de Newton,
M(α)·dz = −F, se resuelve con FGMRES reiniciado (Saad, *A flexible
inner-outer preconditioned GMRES algorithm*, SIAM J. Sci. Comput.
14(2), 1993; `include/gtopt_stability/fgmres.hpp`), precondicionado
por la derecha con la LU congelada de la última factorización:

- la matriz de FGMRES es M(α) = ∂φ/∂z + α·M con el ∂φ/∂z guardado y el
  α exacto del paso (sin el factor 2/(1 + α/α_ref));
- la LU se conserva mientras α/α_ref ∈ [1/W, W], W =
  `--newton-krylov-alpha-window` (4; ≥ 1.67), en vez de [0.6, 1.67]: el
  ahorro de refactorizaciones que da el método;
- con la LU exacta FGMRES converge en una iteración; con una vieja, en
  pocas (sonda IEEE 39: 3–19 iteraciones donde Richardson necesita
  36–69 o diverge). Arioli, Duff, Gratton y Pralet (2007): FGMRES con
  un precondicionador LU perturbado o viejo es estable hacia atrás bajo
  hipótesis razonables;
- parada: ‖r‖₂ ≤ `--newton-krylov-tol`·‖b‖₂ (1e-8, en el orden de la
  LU), a lo más `--newton-krylov-max-iter` (50) iteraciones, reinicio
  cada `--newton-krylov-restart` (20) vectores (memoria 2·20·n). Si no
  alcanza la tolerancia devuelve su mejor iterado y decide el test de
  Newton, como con la solución directa.

`SolverStats::krylov_*` (soluciones, iteraciones totales y máximas, no
convergidas, mayor residuo relativo) van a las líneas de resumen de la
corrida y al log. Sólo bdf; trap y cheb la ignoran. Apagada, la
trayectoria es bit a bit la de antes.

### LU estabilizada (`--lu-refine`, `--lu-pivot-perturbation`, `--lu-block-pivots`)

La LU gtopt-lu de gtopt pivota en un orden estático (el del problema) con
un test relativo |d_k| > tol·s_k, s_k la escala de la fila. Tres
remedios opcionales de `sparse_lu::Options`, todos apagados por defecto
(apagados, los factores y la trayectoria son bit a bit los de antes):

- `--lu-refine N` (`DaeOptions::lu_refine`, 0): refinamiento iterativo
  de cada solución de Newton de bdf, trap y cheb (Arioli, Demmel y Duff
  1989): a lo más N correcciones con el residuo de la matriz
  factorizada (escalada, si hay `--lu-scaling` / `--var-scaling`), y el
  error hacia atrás por componente berr = max|r|/(|A||x| + |b|); para
  cuando berr ≤ eps o deja de bajar a la mitad, y un paso que no baja
  berr se deshace. Guarda una copia de los valores factorizados (nnz).
  Sólo se refina la solución del paso de Newton
  (`DaeLinearSolver::solve_step`): las de `--newton-condest` (M y Mᵀ) y
  las del precondicionador de FGMRES no, así la estimación de κ₁ es
  la misma con o sin la opción.
- `--lu-pivot-perturbation 1` (`lu_pivot_perturbation`): un pivote que
  falla el test se reemplaza por ±sqrt(eps)·s_k (Li y Demmel,
  SuperLU_DIST), a lo más 32 por factorización, en vez de fallar. Los
  factores son los de A + E: exige `--lu-refine` ≥ 1, o bdf con
  `--newton-krylov 1` (FGMRES corrige cada solución: `caller_refines`).
  La CLI rechaza las otras combinaciones.
- `--lu-block-pivots 1` (`lu_block_pivots`, bdf y trap): pivotes 2x2 en
  los pares declarados, (Vr, Vi) de cada barra (adyacentes en el orden
  de la LU) y (δ, Δω) de cada máquina (`DaeProblem::declare_pivot_pair`,
  usado si quedan adyacentes; `DaeProblem::block_pivot_starts`). Se
  toma el bloque cuando el pivote escalar falla el test; el patrón
  simbólico es el de la unión de cada par. cheb lo ignora (sus bloques
  de Schur complejos intercalan otro orden).

`SolverStats::lu` (`LuTally`) suma las factorizaciones vistas, el
crecimiento máximo y el último (siempre, gtopt-lu), los pivotes
perturbados (y en cuántas factorizaciones), los pivotes 2x2, las
soluciones refinadas, sus pasos (total y máximo) y el mayor berr antes y
después del refinamiento. Van a las líneas de resumen (`newton lu`,
`newton lu refinement`), al log y al informe (`--report`, objeto
`newton_linear`, junto con las cifras de FGMRES) con `--lu-stats 1`
(`DaeOptions::lu_stats`) o con cualquiera de `--lu-refine`,
`--lu-pivot-perturbation`, `--lu-block-pivots`, `--newton-krylov`
encendida: las cifras del banco que elige los valores por defecto. Sin
ninguna, la salida es la de antes (el crecimiento se lee igual, O(1) por
factorización, sin mostrarse).

### Escalado de la matriz de Newton (`--lu-scaling`)

`--lu-scaling none|row|weights` (`DaeOptions::lu_scaling`, `none` por
defecto) escala cada matriz de Newton de los tres integradores antes de
la LU: se factoriza S = D_r·M·D_c y se resuelve

  S·(D_c⁻¹·Δz) = D_r·r,   Δz = D_c·(S⁻¹·D_r·r).

- `row`: D_r = 1/max_j |m_ij| (equilibrado de filas, como KLU), D_c = I.
- `weights`: D_c = 1/w (los pesos de error: cada incógnita en unidades
  de su tolerancia rtol|z_i| + atol), luego D_r equilibra las filas de
  M·D_c. Cheb: bloques de Schur (un par complejo lleva w_p en sus dos
  copias intercaladas) y pasos de Euler; la ventana acoplada
  (`--cheb-linear coupled`) toma sólo D_r.
  **Obsoleta (redundante) bajo `--var-scaling nominal`**: allí los
  pesos ya llevan las escalas características (w usa atol·s_i) y
  `nominal` factoriza R·M·S, que es lo que `weights` buscaba con una
  escala que cambia con z. Se mantiene alcanzable (con `none` y con
  `nominal`) para comparar; no se recomienda combinarla con `nominal`.

Los factores son potencias de dos exactas (`frexp`/`ldexp`, como
LAPACK `xGEEQUB`): S y sus factores son el reescalado exacto de los de
M, sin redondeo agregado. Mientras la LU acepte todos los pivotes, Δz es
bit a bit el de `none`; lo que cambia es lo que ven los tests de la LU
gtopt-lu (pivote estático) y el κ de `--newton-condest`, que es el de S:

- el test relativo de pivote |d_k| > tol·max(max|a_kj|, max|u_kj|) es
  **invariante** bajo D_r (fila k de A, de U y d_k escalan por el mismo
  factor): `row` no rescata un pivote que `none` rechaza;
- el test de crecimiento max|U| > `growth_limit`·max|A| pasa a ser por
  fila: con S, max|U'| / max|S| = max_k max|U_k| / max|M_k| ≥ max|U| /
  max|M|. Nunca es más laxo que `none` y es más estricto donde una fila
  grande (una ganancia K_A = 1e4) oculta el crecimiento de una chica;
- D_c cambia ambos tests: con `weights` miden en unidades de peso de
  error (un pivote chico frente a una ganancia grande se acepta si la
  incógnita del pivote tiene una tolerancia proporcionalmente mayor).

Costo O(nnz) por factorización (máximos de fila, un producto por
entrada; D_r·r y D_c·y en cada solución) y ninguna reserva de memoria
después de `setup`. El piso c·eps·s_i (`--roundoff-factor`) no cambia:
con S y z' = D_c⁻¹z, Σ_j |S_ij z'_j| / |S_ii| = s_i / d_c,i, es decir s_i
de nuevo en las unidades de z_i (D_r se cancela, D_c se cancela con z').

### Escalado característico de las incógnitas (`--var-scaling`)

Principio: cuando una variable tiene una escala
característica se la reescala, para que **una sola tolerancia** valga
para todas; nunca se compensa con un atol por variable.

`--var-scaling none|nominal` (`DaeOptions::var_scaling`, `none` por
defecto). Con `nominal` los tres
integradores trabajan en z̃ = z/s:

  F̃(t, z̃, z̃') = R·F(t, S·z̃, S·z̃'),   ∂F̃/∂z̃ = R·J·S,

con una sola rtol/atol para todo z̃_i.

**Qué significa la tolerancia escalada.** En unidades físicas la
tolerancia absoluta de la incógnita i es atol·s_i: los estados con
s_i > 1 se integran con una tolerancia absoluta MÁS LAXA que con
`none` (atol·1), y los con s_i < 1 con una más estricta; los eventos
cuyo cruce depende de esos estados se mueven en consecuencia (ESAC7B:
la segunda liberación de VR, alimentada por VRI y VRD, se movía 1,3e-9
s con escala 2 contra 3,3e-10 s con `none`).  Quien necesite tiempos de
evento más ajustados baja atol.  Por eso la prueba de exactitud de
`nominal` compara contra `none` con la MISMA tolerancia efectiva
(atol·s_i por incógnita, `DaeOptions::scaled_atol`, gancho interno sin
opción de CLI; `test_var_scaling.cpp`, "nominal is invariant at its own
tolerance"); la comparación con `none` a la misma atol escalar es solo
informativa (trabajo-precisión, banco).

**Escalas.** Cada `DaeDevice` declara en `declare` una escala FIJA s_i
por incógnita (`DaeProblem::set_var_scale`; 1 si no declara nada): el
tamaño de su excursión (un estado de desviación vale 0 en el
equilibrio; los ceros 1e-24..1e-16 del TR-18 no entran en ninguna
parte). Tras la inicialización la escala de cada incógnita sube una vez
a |z_init| (`DaeProblem::raise_var_scales`): s = max(|z_init|, escala
de desviación), el límite solo como tope de la de desviación (ESAC7B
VA: |z0| 1,318, Δ 7,6e-4, escala 4 → 1). Valores por omisión:

| incógnita | s_i |
|---|---|
| Vr, Vi (barras), ψ, e′, e″, flujos, efd, salidas de excitatriz, corrientes de IBR (base de máquina), P, Q | 1 p.u. |
| δ, ángulos (θ del medidor de frecuencia, PLL) | 1 rad |
| Δω de máquina, Δf del medidor de barra, ω de los GFM (REGFM_A1/B1 `w`, `dwm`; dVOC `w`) | 1e-2 p.u. (`k_scale_deviation_pu`) |
| estados de grafos de bloques | regla de grafos (abajo) |
| STAB1 (escrito a mano) | la misma regla: w = \|K\|·s_Δω, l1 = \|K\|/T·s_Δω, l2 = max(1, a1)·l1, vs = min(HLIM, max(1, a2)·l2) |

1e-2 p.u. para Δω/Δf es la excursión de una perturbación grande.

Todas las escalas se redondean HACIA ABAJO a una potencia de dos
(`scale_pow2`: la potencia de dos <= s; bajo `nominal` la tolerancia
absoluta de una incógnita es atol·s, así una escala nunca es más laxa
que su propia estimación; acotadas a
[2⁻⁴⁰, 2⁴⁰]): z/s es exacto.

**Regla de grafos** (`graph_scales`, `block_scales.cpp`; Jackson 1970,
escala de nodos; SUNDIALS/DASSL: abstol = nivel de ruido). Al construir
el dispositivo, en orden de dependencias (por todos los cables; un lazo
de realimentación se corta en el bloque de menor índice, cuya entrada
realimentada lee 1):

  s_out = min(escala del límite, s_in·‖H_{u→x}‖∞).

- Entradas: `machine.dw`, `bus.df`, `bus.f` 1e-2 p.u.; P, Q, V, I, Efd,
  Ifd, referencias y ranuras 1 p.u. (base de máquina).
- `sum`: Σ s_k; con una entrada de referencia (extremo `init`: Vref,
  Pref) es una unión de error y vale el máximo de las demás entradas
  (la desviación medida, no la suma de escalas absolutas: el error de
  tensión del ESAC7B salía 4–8 p.u.); `gain`: |k|·s; `lag`: |k|·s,
  acotado por su límite
  non-windup.
- `lead_lag`: estado s, salida max(1, |a|)·s.
- `washout`: estado |k|·s (`washout_ff`: s), salida min(lím, |k|/T·s)
  (PSS1A: w = KS·T5·u filtrado).
- `lead_lag2`: x1 = s·‖1/den‖∞ (1 con polos reales, 1/(2ζ√(1−ζ²))
  resonante), x2 = s/a1 (orden 2 y 1; orden 0: s), salida
  s·‖num/den‖∞ (malla de 400 frecuencias más ω → ∞). RTF: x1 = s, x2 =
  s/(2·T9), el caso a1 = 2·T9 de la misma fórmula.
- `integrator`, `rate_integrator`, `freeze_integrator` (T x' = k·u):
  min(lím, |k/T|·s·T_c); `pi` (x' = ki·u, salida kp·u + x): estado
  min(lím, |ki|·s·T_c), salida min(lím, (|kp| + |ki|·T_c)·s); `pi_vl`
  igual con el tope de sus señales de límite.  Un integrador no tiene
  pico finito (‖ki/s‖∞ = ∞): su excursión es lo que acumula en el tiempo
  que tardan en actuar las dinámicas del propio modelo, T_c = la mayor
  constante de tiempo de la instancia según sus datos (lags, lead-lags,
  washouts, campos de excitatriz, limitadores de tasa, a1 y √a2 de los
  segundo orden), 1 s si no tiene.  El límite es solo un tope: un
  límite muy por encima del rango de operación sobreestimaba los
  estados PI del ESAC7B (VR en 5,5 p.u. mientras su integral se movía
  0,11).
- `limiter` (vss, vst): min(s, max(|VSTMIN|, |VSTMAX|)).
- compuertas y `select_switch`: max de las entradas; `product` s1·s2;
  `divide` s1/s2; `sqrt` √s; `power` s^n; `table` max |y_i|;
  excitatrices, rectificadores, saturación: 1 p.u.; `timer` 1 s.

Estados absolutos (x = k·u con u O(1)): max(|x0|, excursión).

Las estimaciones exactas se propagan por la cadena de bloques; la
potencia de dos en o bajo cada una se toma una sola vez, al guardarla
(`DaeProblem::set_var_scale`; redondear cada salida antes del bloque
siguiente compondría hasta un factor 2 por bloque).  Ejemplo, PSS1A de
G07 (TR-18): Δω 0,01; f, f_d, ll 2⁻⁷ (0,01); ll_d 2⁻⁴ (0,01/a1 =
0,083); salida de ll 50·0,01 = 0,5; w 2⁵ (KS·T5·0,5 = 37,5); vss 2⁻³
(0,2).

**Sobrescritura.** `--var-scale CLAVE=S` (repetible;
`DaeOptions::var_scale_overrides`): CLAVE es el nombre completo de una
incógnita (`G07.pss.w`, una instancia) o `<modelo>.<estado>` (`pss1a.w`,
todos los dispositivos de ese modelo). Una clave que no coincide con
nada o una escala no positiva es un error; `Simulation::run` vuelve
primero a las escalas declaradas. (La biblioteca DSL tendrá su propia
entrada cuando exista el dispositivo DslDae, M2 de `dsl-compiler.md`.)

**Filas.** R no es fija: es el equilibrado de filas de J·S en cada
factorización (potencias de dos, O(nnz), la misma pasada de `--lu-scaling
row`). Una R fija calculada una vez («residuo característico» m_i·s_i +
|∂φ_i/∂z| s) no alcanza el resultado medido: en el bloque PSS1A de G07,
con h de 1e-5 a 1e-1, da κ₂ de 1,7e6 a 230, porque la diagonal M/h
cambia el tamaño de las filas con h.

**Resultado clave** (probe `probe_block_scaling.py`, test
`test_var_scaling.cpp`), bloque PSS1A de G07 (ll, ll_d, w, vss):

| matriz | κ₂ (h 1e-5..1e-1) | κ₁ (h 1e-5..1e-1) |
|---|---|---|
| J sin escalar | 2e5–1,2e6 | 1,9e5–1,4e6 |
| J·S (sólo columnas) | **peor**: 6e6–1,9e8 | 4,5e6–1,3e8 (potencias de dos) |
| R·J·S, escalas exactas | 67–70 | 40–56 |
| R·J·S, potencias de dos | 40–47 | 29–40 |

Por eso `nominal` aplica filas y columnas juntas; S sin R no se ofrece
(sólo existe dentro del test, para mostrarlo).

**Implementación: z̃ exacto con z físico.** Con s_i y los factores de R
potencias de dos, cada operación del integrador en z̃ (combinaciones
lineales de la historia, correcciones de Newton, normas ponderadas) da
los mismos bits que en z con los pesos de z̃ escritos para z:

  w_i = 1 / (rtol·|z_i| + atol·s_i),  |Δz_i|·w_i = |Δz̃_i| / (rtol·|z̃_i| + atol)

(`DaeProblem::error_weights(..., VarScaling, ...)`). Por eso el
integrador guarda z en unidades físicas y sólo cambian sus pesos y su
LU: `DaeLinearSolver` factoriza R·M·S (`LuConditioning::var_scaling`,
D_c = S de `set_variable_scales`, D_r el equilibrado de M·S) y devuelve
Δz = S·Δz̃. No es un atol por variable elegido a mano: es la única
tolerancia de z̃ expresada en z; s_i sale del modelo.

Todo lo de afuera queda en unidades físicas sin desescalar nada: los
dispositivos, las salidas, las raíces y sus umbrales (un relé o un
limitador cruza en el mismo instante), los relés, el observador, la
reinicialización consistente y la proyección (su propia LU sin escalar),
σ_min(∂g/∂y) (`SigmaMinEstimator`: siempre ∂g/∂y sin escalar, en p.u.
por fila), el κ de `--newton-condest` (que informa la matriz medida:
`matrix` = "M", "Dr*M", "Dr*M*W" o "R*M*S" en `newton_condition`).

**Combinaciones.**

| `--var-scaling` | `--lu-scaling` | la LU factoriza |
|---|---|---|
| none | none | M (antes) |
| none | row | D_r·M |
| none | weights | D_r·M·W, W = 1/w |
| nominal | none | R·M·S |
| nominal | row | R·M·S, bit a bit igual a nominal/none (R·M·S ya está equilibrada: la pasada de filas es la identidad) |
| nominal | weights | D_r·M·W: W = 1/w ya contiene S (w usa atol·s_i). **Obsoleta/redundante** bajo nominal; se mantiene alcanzable para comparar |

La ventana acoplada de Chebyshev (`--cheb-linear coupled`) toma sólo el
equilibrado de filas, como con `--lu-scaling`; los bloques de Schur
llevan s_p en las dos copias de un par complejo.

**Piso de redondeo.** Con `--roundoff-factor` c, el piso de z̃ es
c·eps·max(1, σ_i/s_i), σ_i la magnitud de los términos de la fila
(algebraicas) o |z_i| (diferenciales): en z, c·eps·max(s_i, σ_i). El
peso algebraico con piso compara con atol·s_i.

**Pequeña señal.** Con `--var-scaling nominal` el camino denso resuelve
S⁻¹AS (exacta con potencias de dos): los autovalores y los factores de
participación son invariantes bajo la semejanza diagonal; los
autovectores vuelven a unidades físicas (v = S·ṽ, w = S⁻¹·w̃), así que
las formas modales se informan sin escalar. Arnoldi trabaja sobre el
haz sin escalar.

## 2. Eventos

The scheduled events are:

- bus fault: shunt admittance, bolted by default (1e6 p.u.);
- fault clearing;
- opening or closing of a line;
- admittance step.

The limiters are hybrid. There is an IEEE 421.5 anti-windup
(`NonWindup`) and an output saturation (`OutputClamp`). Their mode
changes are detected with root functions g(t, z).

After each accepted step or window:

1. Sign changes of g are searched for and the root is located with
   Illinois on the integrator's **dense output**:
   - BDF: the Lagrange polynomial through the last k + 1 points;
   - trapezoidal: cubic Hermite;
   - Chebyshev: the Chebyshev series evaluated with Clenshaw.
2. The state is interpolated at the root and the mode change is
   applied; a state that ends up outside its limit is projected onto
   the limit.
3. `reinit_algebraic` solves the algebraic unknowns with the
   differential ones frozen and recomputes z'. The modes are
   re-evaluated and the solve is repeated if any of them changes.
   With `--keep-reinit-factors 1` (`ReinitOptions::keep_factors`, off by
   default) `Simulation::run` keeps the LU factors from one
   re-initialization to the next: simplified Newton with
   the same tolerances, factored again when an iteration reduces the
   residual less than 10 times and after every topology switch or
   scheduled event.  A round that does not converge in 10 iterations
   (near a voltage collapse, across a kink of a load) starts again from
   its first point with a Jacobian and an LU per iteration, the path of
   `keep_factors = false`; `reinit_fallbacks` in the run summary counts
   these rounds.
   What the option promises:
   (1) every re-initialization meets the same residual and step tests as
   without it;
   (2) the results agree within the integrator's own error, and the same
   protection stages operate and shed the same load;
   (3) the sequence of events is the same only when no relay or limit
   grazes its threshold.  Where one does, any change of the last digits
   can add or remove a pickup and its reset: in the IEEE 39 UFLS case
   rtol × (1 + 1e-9) alone changes 107 re-initializations into the 110
   that the option gives.
   A round that meets neither tolerance is still accepted when every
   algebraic residual is within its roundoff floor
   c·eps·sum_j |J_ij z_j| (c = `--roundoff-factor`): at a source of
   1e5 p.u. one ulp of V is 2e-11 p.u. of current, above the 1e-11 of
   the test.
4. The integrator restarts from the consistent point:
   - BDF: order 1 and a virtual point z0 − h·z'0;
   - trapezoidal: two implicit Euler steps;
   - Chebyshev: direct start of the polynomial from the consistent
     point; the damping implicit Euler steps are optional
     (`cheb_post_event_be_steps`, 0 by default) because they limit the
     accuracy.

### Política de sostén de raíces (obligatoria en cada dispositivo)

Una magnitud que ronda su umbral (|V| en `vlow` ± 5e-8, una entrada de
recorte en su cota) hace castañetear el modo de un dispositivo que no
lo sostiene: cada reinicio relee el signo en un punto que la proyección
movió ~1e-10 al otro lado.  El motor tiene los dos mecanismos
(`DaeOptions::root_hold`: la máscara de re-armado con el lado del modo,
`DaeDevice::root_hold_sign`; `DaeOptions::mode_hold`: `update_modes`
conserva el modo dentro de `mode_hold_tol` · escala), pero solo actúan
si el dispositivo los usa.  Por eso **cada raíz declara su política**
(`DaeDevice::root_policy(k)`, `RootPolicy` en `dae_problem.hpp`):

- `RootPolicy::held("razón")`: el dispositivo sostiene el modo.
  `root_hold_sign(k)` devuelve el signo de g del lado en que el modo
  actual se sostiene (+1 / −1) donde la raíz puede rondar, y
  `update_modes` no cambia el modo mientras la magnitud de decisión
  esté a menos de `mode_hold_tol()` · `root_scale(k)` de la superficie.
- `RootPolicy::not_held("razón")`: no se sostiene, y la razón dice por
  qué no hace falta.  `root_hold_sign(k)` es 0.  Casos válidos: evento
  de un solo disparo o programado (g = t − t_k, interruptores,
  disparos), entrada lógica 0/1 que salta, histéresis propia del
  dispositivo (pickup/dropout de un relé, ε/2..ε del `sqrt`, las
  bandas de las válvulas LCC) o un estado libre que nada recorta (una
  máscara lo dejaría pasar su cota por la banda).

La razón es una línea, literal (`std::string_view` estático).  Sin
declaración (`RootHold::undeclared`, el defecto de `DaeDevice`):

- en producción `Simulation::build` emite **una advertencia por tipo de
  dispositivo** ("undeclared root policy, treated as held/old path",
  `DaeProblem::undeclared_root_models`) y la raíz se re-arma como antes
  (los dispositivos de plugins siguen funcionando);
- con `options.strict_root_policy: true` (side-car) o
  `--strict-root-policy 1` (CLI, prevalece sobre el side-car) es un
  error de construcción;
- en una compilación de depuración (sin `NDEBUG`) siempre es un error,
  de modo que toda prueba que construye un modelo también lo vigila;
- `gtopt_dyn --check` siempre lo reporta como error (regla
  `model.root_policy`, familia "models").

La prueba de guarda (`test_root_policy.cpp`, "Root hold policy: every
registered kind") tiene una fábrica por tipo del registro
(`kind_factories`: un par de casos incluidos, el caso de todos los
modelos de las pruebas de Jacobiano, o un registro propio de la prueba
para REGFM_B1, dVOC, UEL1, UEL2C, SCL1C y TGOV5, que ningún caso
incluido tiene); construye cada uno con `strict_root_policy` y exige
una política con razón en cada raíz; `not_held` además exige
`root_hold_sign(k) == 0`.  Un tipo registrado sin fábrica hace fallar
la prueba: un modelo nuevo no puede saltarse la guarda.  "every
bundled case" recorre además cada `.dyn.json` de `cases/` con su red.
La tabla de los núcleos de bloque
(`BlockDiagramDae::kernel_root_policy`) se comprueba aparte
(`test_root_hold_limiters.cpp`).  La política no cambia el solver: con
`--root-hold 0` / `--mode-hold 0` vuelve el camino anterior.

Estado de las decisiones en una raíz (`DaeOptions::event_state`, CLI
`--event-state consistent|interpolant`, bdf y trap; defecto
`interpolant`).  Con `consistent` la raíz se localiza en el interpolante del paso y, en el
tiempo hallado, las incógnitas algebraicas se proyectan sobre
phi_alg = 0 con las diferenciales del interpolante
(`AlgebraicProjector`, `locate_event`); si la función de raíz
proyectada aún no cruzó (el error algebraico del interpolante adelantó
el cruce), el cruce se vuelve a localizar sobre estados proyectados
hasta el fin del paso, y `on_root` decide sobre ese estado.  Con el
interpolante (`interpolant`, el camino de siempre) una liberación de un
no-windup decidida con un drive interpolado (y interpolada con error
3.7e-5 tras un reinicio de orden 1) la deshacía el `update_modes` del
reinicio consistente (drive +3.7e-5 > 0: re-entra) y la raíz volvía a
disparar: tres golpes por liberación en el toy de
`test_nonwindup_entry.cpp` ("one hit per entry and per release").
Bajo `consistent` el reinicio tras la raíz parte del estado que el
proyector del evento dejó consistente (residuo <=
`k_event_projection_tol` = 1e-10, `ReinitOptions::accept_tol`): no se
vuelve a resolver, así las decisiones de modo y el reinicio leen el
mismo estado (una re-solución a 1e-11 movía el drive de una
liberación recién decidida 4.9e-13 hacia afuera y la re-entraba).
Además, bajo `consistent` (`DaeDevice::release_floor`), un drive
dentro del piso de redondeo r = c·eps·max(1, |x|) (`--roundoff-factor`)
es cero y el cero nunca cambia un modo: la raíz de liberación de un
no-windup es f + m en el máximo (−f + m en el mínimo), m = r + la
deriva del estado más allá de su límite (`release_margin`: la
liberación lo devuelve al límite, lo que mueve el drive de un lag
f = u − x en esa deriva hacia afuera), localizada donde el drive sale
del margen, y `on_root` libera solo con f <= −m (piso de decisión, no
histéresis).  Bajo `interpolant` la liberación sigue al signo del
drive, como antes, bit a bit.  `consistent` no reemplaza al pi sliding
(`BuildOptions::pi_sliding`, encendido por omisión): quita los cruces
duplicados del ESST4B sobre VMMAX (`test_pi_sliding.cpp`), pero no el
vaivén de un pi al que el lado retenido mete y el lado libre saca del
límite, que no tiene solución sin el modo deslizante (en el SEN
sintético no termina con `consistent`, trapecio ni rtol 1e-5).

Cómo elegir:

1. ¿La raíz es t − t_k, o la cruza una magnitud que salta (0/1, un
   interruptor)?  `not_held`, razón "programado" / "entrada 0/1".
2. ¿El dispositivo ya tiene una banda propia mayor que la de re-armado
   (1e-7 · escala) en la raíz **y** en `update_modes`?  `not_held` con
   esa banda en la razón.  No implementar dos histéresis.
3. Si no: `held`.  Una raíz que es la misma función a ambos lados
   (g = |V| − vlow, g = u − umbral) tiene signo de sostén = el signo de
   g en el modo actual; un recorte cuyas raíces son positivas mientras
   el modo vale (`OutputClamp`, `bk_clamp_roots`) tiene +1.  Un estado
   no-windup libre guarda su cota sin recorte: signo 0 ahí, y +1 en la
   cota (la condición de liberación).
4. Prueba de ronda (`test/source/root_hover.hpp`, modelo
   `test_load_models.cpp` "exp_load: a voltage hovering at vhigh"): la
   magnitud en ±{0.1, 0.5, 0.9}·mode_hold del umbral (signos
   alternados, nunca sobre el umbral mismo: nada depende del redondeo
   en un cero exacto) durante 200 puntos da un solo cambio de modo, la
   máscara queda con el lado del modo, y una sola salida justo fuera de
   la banda (2·mode_hold, o `Hover::exit` si el dispositivo tiene una
   banda propia mayor) se detecta; sin sostén cambia en cada punto.

Pruebas de ronda por familia: REGC_A (`test_inverter.cpp`),
ExpRecoveryLoad (`test_load_models.cpp`), recortes y anti-windup
nativos, `table` y `timer` (`test_root_hold_limiters.cpp`), IBR
ride-through (`test_ibr_protection.cpp`), LTC (`test_ltc_shunts.cpp`),
VSC-HVDC (`test_hvdc.cpp`), switches de `AdDevice` con CMPLDW
(`test_cmpldw.cpp`), rotor bloqueado del motor CIM5 con un arnés de Te
prescrito (`test_load_models.cpp`: en reposo Te es lineal en V).

Ejemplos:

```cpp
// la misma función a ambos lados: el lado del modo
int ExpRecoveryLoadDae::root_hold_sign(int /*k*/) const
{
  return m_low_ ? -1 : 1;
}
RootPolicy ExpRecoveryLoadDae::root_policy(int /*k*/) const
{
  return RootPolicy::held("|V| - vlow, the same function on both sides");
}
// un temporizador
return RootPolicy::not_held("scheduled: t - deadline");
// ayudantes compartidos: delegar, sin segunda histéresis
int SexsDae::root_hold_sign(int /*k*/) const { return m_lim_.hold_sign(); }
RootPolicy SexsDae::root_policy(int /*k*/) const
{
  return NonWindup::policy();
}
// update_modes pasa la banda del dispositivo
return m_lim_.update(x, f, mode_hold_tol());
```

Un dispositivo nuevo con raíces: implementar `root_policy` para cada
raíz (y `root_hold_sign` + la banda en `update_modes` si es `held`),
añadir una prueba de ronda con `root_hover.hpp`, y un caso o fixture
que la prueba de guarda alcance.

Inventario (todas las raíces de los dispositivos; "antes" = antes de
esta política):

| Dispositivo (archivo) | Raíz | Antes | Política |
|---|---|---|---|
| `ExpLoadDae` (load_dae.cpp:137) | 0 \|V\| − vlow; 1 \|V\| − vhigh | sostén | held |
| `ExpRecoveryLoadDae` (load_dae.cpp:346) | 0 \|V\| − vlow | nada | held |
| `ZipLoadDae` (control_dae.cpp) | ninguna: `pq_break` hard es un quiebre C0 dentro de phi, smooth la curva C¹ PQBRAK; ningún modo | — | sin raíces |
| `MotorDae` (load_dae.cpp:590) | 0 libre 1 − s / bloqueado Te − Tm(0+) | nada | held (bloqueado: −1 y banda en la liberación; libre: 0, estado sin recorte) |
| `NonWindup` (control_dae.cpp:52): SEXS, IEEET1, TGOV1, SVC, HYGOV, IEEEG1 nativos y bloques `lag`/`integrator` | 0 vmax − x / f; 1 x − vmin / −f | grafos: signo en la cota; nativos: nada | held (cota +1, libre 0) + banda en la liberación; la entrada (`on_root`) usa el mismo umbral que la liberación de `update` (`release_tol`: banda, piso c·eps·max(1, \|x\|), c = `--roundoff-factor`, sin fijar `k_default_roundoff_factor` = 1e3, la misma c de los pisos del bdf): con la derivada hacia adentro no entra y deja x sobre la cota, y la liberación devuelve x a la cota (deriva de redondeo 1e-14 en el modo acotado) |
| `OutputClamp` (control_dae.cpp:95): STAB1, SVC, HYGOV/IEEEG1 tasa y bloques | 0, 1 | grafos: sostén; nativos: nada | held (+1, banda en `update`); el modo libre sostenido con u más allá del límite (dentro de la banda) sigue la ley libre y = u hasta la banda (`OutputClamp::held`; `var_clamp` igual): sin quiebre dentro del modo |
| `RegcaDae` (inverter_dae.cpp:263) | zerox, brkpt, iq_rate_max/min, lvpnt0/1, volim, iolim | nada | held (signo del modo) |
| `RegcaDae` | ip_lim, ip_rate | nada | not_held: redefinidas en cada cambio, `settle_ip` reinicia el estado sobre LVPL |
| `AdDevice` (ad_device.hpp:579): REGC_B/C (`RegcVsDae`), REGFM_A1/B1, dVOC (`GfmBase`), CMPLDW | cada `m.sw(s)` | nada | held (modo = s > 0, la misma función a ambos lados) |
| `GfmBase` (gfm_dae.hpp:124) | fin de rampa t − t1 (las 3 primeras) | nada | not_held: programado |
| `VscHvdcDae` (hvdc_dae.cpp:653) | sitios u − lo, hi − u | banda propia 1e-10 / 1e-9 (< ruido de proyección) | held (banda de `update` max(1e-10, mode_hold): una banda por debajo del ruido de proyección es una fuente segura de castañeteo) |
| `LccHvdcDae` (lcc_hvdc_dae.cpp:358) | sitios | igual | held |
| `LccHvdcDae` | U_i − u_cf (falla de conmutación) | nada | not_held: dura al menos t_cf |
| `LccHvdcDae` | t − fin de la falla | — | not_held: programado |
| `LccHvdcDae` | válvulas | histéresis propia 1e-6 / 1e-4 | not_held |
| `LtcDae`, `SwitchedShuntDae` (discrete_control_dae.cpp:70) | 0 V − v_hi; 1 V − v_lo; 3 V − v_block | banda propia `k_band_eps` en `update` + raíz continua | held (signo del lado de la banda; la banda de `update` ya es la de re-armado) |
| `LtcDae`, `SwitchedShuntDae` | 2 t − plazo | — | not_held: programado |
| `RelayDae` (protection_dae.cpp:413) | condición con dropout > 0 | pickup/dropout | not_held: histéresis propia |
| `RelayDae` | condición sin dropout | banda muerta 1e-4 · escala en `update_modes` + re-armado por el lado lejano | not_held, salvo IBR |
| `RelayDae` de `ibr_protection` (curvas de ride-through, RoCoF, salto de fase) | condición | igual, y sin banda de reposición | held (signo de `holds`) |
| `RelayDae` | medida discreta (flag, línea abierta / cerrada) | g = 1 | not_held: entrada 0/1 |
| `RelayDae` | temporizador (t − plazo, integral inversa − 1) | — | not_held: programado |
| `PowerSwingDae` (protection_dae.cpp:733) | 0, 1 regiones | banda muerta 1e-4 + raíz continua | not_held |
| `PowerSwingDae` | 2, 3 temporizadores | — | not_held: programado |
| `TeleprotectionDae` (protection_dae.cpp:1009) | 0 canal, 1 interruptor | — | not_held: programado |
| `BlockDiagramDae` (block_kernels.cpp:786) `limiter`, `var_clamp`, `deadband`, `rate_limiter`, `max_gate`, `min_gate`, `select_switch` | todas | sostén | held |
| `BlockDiagramDae` `pi` | 0, 1 recorte | sostén fuera del deslizamiento | held (deslizando: 0) |
| `BlockDiagramDae` `pi`, `pi_vl` | 2 ki·u (sostén anti-windup 421.5 §E.7) | nada | held |
| `BlockDiagramDae` `pi_vl` | 0, 1 recorte; 3 congelamiento | nada | held |
| `BlockDiagramDae` `rate_integrator` | 0, 1 tasa; 2, 3 no-windup | nada | held |
| `BlockDiagramDae` `lag_freeze`, `freeze_integrator`, `timer` | congelamiento / u − umbral | nada | held |
| `BlockDiagramDae` `table` | 0, 1 bordes del tramo | nada | held |
| `BlockDiagramDae` `exciter_field_vl`, no-windup | cota / libre | sostén en la cota | held (+ banda en la liberación) |
| `BlockDiagramDae` `sqrt` (eps > 0) | entra en eps, sale en eps/2 | histéresis propia | not_held |
| Máquinas, red, `BusFrequencyDae`, `FrequencyMeterDae`, `RegcVsDae` sin límites | ninguna | — | sin raíces |

### Quiebres de phi y colapso de tensión

Una carga ZIP o exponencial pasa de potencia constante a impedancia
constante bajo `vlow` (PQBRAK de PSS/E): phi es continua pero su
derivada salta en |V| = vlow.  Dos fallas distintas aparecen ahí, y el
motor las separa:

- **Punto con solución, Newton que no la encuentra.**  La proyección de
  la salida (`AlgebraicProjector`) usa Newton simplificado: una matriz
  factorizada al lado potencia constante, con el iterado ya del lado
  impedancia, oscila a través del quiebre con residuo creciente.  Si
  sus 10 iteraciones fallan, `robust_algebraic_newton` reparte desde la
  muestra: hasta 8 pasos de Newton completos (Jacobiano nuevo en cada
  iterado, sin búsqueda lineal: el primero puede subir el residuo al
  cruzar el quiebre y el segundo cae en la solución) y luego Newton
  amortiguado con búsqueda lineal de Armijo sobre |phi_alg|_2^2.  La
  tolerancia (1e-10) no cambia.  La reinicialización ya usa Newton
  completo; cuando falla en todos los modos que prueba, sigue con la
  parte amortiguada desde el iterado de menor residuo.
- **Punto sin solución (colapso de tensión).**  Si la búsqueda lineal no
  logra bajar |phi_alg|_2 (paso < 1/4096) o no lo reduce a la mitad en
  la segunda mitad de sus 40 iteraciones, con un residuo sobre 1e3 · tol,
  el residuo tiene un mínimo local lejos de cero: no hay solución
  algebraica cerca de la trayectoria (pasado la nariz de una curva PV, o
  un pliegue no suave: la rama de potencia constante de la carga, al
  volver sobre vlow, no la alimenta la red; det J cambia de signo a
  través del quiebre).  El error es de un tipo propio
  (`k_no_algebraic_solution`, `is_no_algebraic_solution`, el
  diagnóstico en `Simulation::last_collapse()`):
  `voltage collapse at t = …, bus B7 (|V| = … p.u.): no algebraic
  solution near the trajectory (…: Newton with a line search stalls at
  max |phi_alg| = … on 'B7.vr'; lowest bus |V|: …)`.  Lo detectan la
  reinicialización, la proyección y, cuando un paso falla (h_min,
  Newton), una sonda: las diferenciales del último punto aceptado
  avanzan 1e-4 s a lo largo de z' y se resuelven las algebraicas ahí;
  si se estanca, la trayectoria llegó a un pliegue (punto de impasse del
  DAE) y el mensaje del integrador queda a continuación.  Sin falla, no
  hay sonda: las corridas que avanzan no cambian.

Los tres casos de `cases/kundur_edac/collapse` (README.md) son los
gemelos de Kundur de cada situación.

#### σ_min(∂g/∂y): ¿pliegue físico o falla numérica?

El residuo estancado no dice por sí solo si el sistema llegó a un
pliegue de las ecuaciones algebraicas (la nariz de una curva PV) o si
Newton falló sobre un Jacobiano regular.  El menor valor singular del
Jacobiano algebraico g_y = ∂g/∂y (diferenciales congeladas) lo separa:
es el índice de estabilidad de tensión de Löf, Smed, Andersson y Hill
[L92].  En un estancamiento de un phi suave, el punto de menor residuo
cumple J^T·phi = 0 con phi ≠ 0: J es singular ahí.  Un pliegue no suave
(el quiebre PQBRAK, un limitador) se estanca con J regular.

- **Cálculo** (`SigmaMinEstimator`, `algebraic_sigma_min`): la matriz
  de reinicialización [[I, 0], [g_x, g_y]] SIN escalar (filas de
  corriente en p.u. de la base del sistema; su propia LU gtopt-lu, sea
  cual sea `--lu-scaling`).  Con los lados derechos restringidos a las
  algebraicas, sus soluciones directa y transpuesta son exactamente
  g_y^-1 y g_y^-T.  σ_min: iteración inversa sobre (g_y^T g_y)^-1,
  x ← g_y^-1 g_y^-T v, σ ≈ 1/‖g_y^-T v‖ (cota superior que converge a
  σ_min; 2 soluciones por iteración, hasta 40, tolerancia relativa
  1e-8).  σ_max: iteración de potencia con productos (sin LU).  Una LU
  que rechaza g_y (pivote nulo) da σ_min = 0.  También el componente
  mayor del vector singular (la incógnita crítica) y la fracción de su
  norma en tensiones de barra (~1: un modo de red).
- **En el estancamiento: siempre.**  `describe_algebraic_collapse` lo
  calcula una vez (un análisis, una factorización y ≤ 80 soluciones,
  sólo en la ruta de falla; las corridas que avanzan no cambian):
  `AlgebraicCollapse::sigma_min`, `sigma_max`, `sigma_var`,
  `sigma_bus_share` y `evidence`: `near_singular` si σ_min ≤
  `k_sigma_near_singular_pu` = 1e-2 p.u., si no `regular`.  El mensaje
  del colapso lo agrega (`sigma_min(dg/dy) = … p.u. … near-singular, a
  fold of the algebraic equations (physical)` / `regular, a non-smooth
  fold or a numerical failure`).  `CollapseInfo` del oráculo trae
  `sigma_min` y `evidence` (C++; el JSON de `err` no cambia, su límite
  de 256 bytes se mantiene).  Cuando un paso falla y la sonda NO se
  estanca, el error del integrador agrega σ_min en el último punto
  aceptado: `regular` = falla numérica, no colapso.  El umbral es
  absoluto porque las filas son corrientes en p.u.: una red sana tiene
  σ_min del orden de la admitancia de cortocircuito de su barra más
  débil (0,1–10 p.u.); en la nariz es 0.
- **A lo largo de la trayectoria: opción.**  `--collapse-sigma-min 1`
  (`SimulationOptions::sigma_min_trajectory`, por defecto 0) lo calcula
  en t = 0 y en cada muestra de salida (tras su proyección): una LU y
  ≤ 80 soluciones por muestra, la trayectoria no cambia.  Resultado en
  `RunReport::sigma_min` (`SigmaSample`), en el reporte (`sigma_min`:
  muestras, mínimo con su tiempo e incógnita, primero, último y las
  series t, σ_min, σ_max; null si está apagado) y en la línea de estado;
  si la corrida falla, la línea de error da el mínimo y el último hasta
  la falla (`Simulation::sigma_min_trajectory()`).  La caída de σ_min
  hacia 0 es la proximidad al colapso.
- **Verificación**: dos barras, carga PQ constante S alimentada desde
  1∠0 por jX.  La corriente I(V) = (1 − V)/(jX) − S̄/V̄ tiene Jacobiano
  dV ↦ a·dV + b·dV̄ con |a| = 1/X, |b| = |S|/|V|², cuyos valores
  singulares son |a| ± |b|: σ_min = |1/X − |S|/|V|²|, 0 en la nariz
  P_max = 1/(2X), |V|² = 1/2 (`test_collapse_sigma_min.cpp`).

[L92] B. Löf, T. Smed, G. Andersson, D. J. Hill, "Fast calculation of a
voltage stability index", *IEEE Trans. Power Systems* 7(1):54–64, 1992.

## Option validation (`gtopt_dyn`, `Simulation::run`)

Before a run starts, `Simulation::run` checks the solver and simulation
options (`validate` in `source/simulation.cpp`); a bad value ends the
run with `invalid options: <field> must be > 0` and nothing is
integrated:

| Field | Rule |
|---|---|
| `DaeOptions.rtol`, `atol` | > 0 |
| `DaeOptions.h_min`, `h_max`, `h_init`, `h_fixed` | > 0, and `h_min <= h_max` |
| `DaeOptions.newton_tol`, `trap_newton_tol`, `cheb_newton_tol` | > 0 |
| `DaeOptions.cheb_window`, `cheb_window_max`, `cheb_be_step` | > 0 |
| `DaeOptions.cheb_h_freeze` | >= 1 |
| `ReinitOptions.tol`, `step_tol` | > 0 |
| `SimulationOptions.output_dt`, `t_end` | > 0 |

Every test is written `!(x > 0)`, so a NaN in a structure built in code
fails it too and is never integrated.  On the command line a numeric
option must be a finite number in full (`std::from_chars`, locale
independent): `--rtol nan`, `--rtol inf` or `--rtol 1e-3x` is a usage
error (`--rtol: 'nan' is not a finite number`) before any check above.

**Roots of relay logic (`--continue-logic-roots 1`).**  The pick-up or
reset of a definite-time relay changes no equation and no unknown.  With
this option (`DaeOptions::continue_logic_roots`, off by default) the BDF
step that contains such a root stands: the root functions are read again,
the rest of the step is searched for a second root, and the next step
keeps its order and size.  A root restarts as before when its device does
not declare it as logic (`DaeDevice::root_is_logic`; inverse-time stages
never do), when it posts a switching action, or when any device changes a
mode at that point.  `continued_roots` in the run summary counts them.

Measured on a prototype of the integrator, rtol 1e-6 to 1e-3, against a
reference at 1e-8: IEEE 39 with UFLS, 10 s, 44 % fewer steps; WECC 240
with UFLS, 5 s, 20 % fewer.  The angle error (rms, geometric mean) is
1.06 and 1.7 times larger at equal rtol.  At rtol 1e-4 some stages of the
IEEE 39 case, whose frequency grazes their thresholds, operate
differently; from 1e-5 down both ways operate the same stages.

**Work limit (anti-chatter).**  A device that switches at every step, or
a step size that collapses without reaching `h_min`, would keep the run
busy for ever at one instant.  The run counts its work per window of
0.1 s of **simulated** time (`WorkLimit`, `SimulationOptions::work`) and
ends when a count passes its bound:

| Count in a window | Bound |
|---|---|
| Crossings of one root | 500 |
| Crossings of all the roots | 5 000 |
| Consistent restarts | 5 000 |
| Accepted steps | 20 000 + 2 · window / largest step |
| Crossings in the whole run | max(10 000, 1000 · t_end), t_end in s |

No wall time is read: the same case ends at the same instant on every
machine.  A run ended this way has **no verdict**.  Its error starts with
`not evaluated: work limit at t = ...` and names the device and the root
that switch most; `Simulation::last_work_limit()` gives the same as data
(kind, instant, count, device), and `last_collapse()` stays empty.  A
caller must not count the contingency as stable or unstable.
`--work-limit 0` leaves only the bound on the whole run.  The fix is in
the model: the hold policy of §2, or the sliding mode of `--pi-sliding`.

## 3. Solver A: BDF de orden y paso variables (+ trapecio)

**Why.** It is the pattern of the open industrial simulators: Dynawo
and GridKit integrate the residual DAE with SUNDIALS IDA
(`docs/open-source-dae.md`). Three reasons:

- it is L-stable at orders 1–2 and A(α)-stable up to order 5, so it
  damps the stiff modes (T''d0 = 30 ms, TE = 0.1 s) and no small fixed
  step is needed;
- local error control and variable order adapt the step: small steps
  during the fault and long ones in the slow electromechanical
  oscillation;
- the dishonest Newton reuses the LU over many steps.

**Implementation** (`bdf_solver.cpp`, following Brenan, Campbell and
Petzold, *Numerical Solution of IVPs in DAEs*, SIAM 1996, and Hindmarsh
et al., *SUNDIALS*, ACM TOMS 31(3), 2005):

- **Variable coefficients.** z'_{n+1} = α z_{n+1} + β, with the exact
  Lagrange weights over the actual times of the history.
  α = Σ 1/(t_{n+1} − t_{n+1−j}). A step change does not require
  interpolating the history.
- **Predictor** with the polynomial through the last k + 1 points.
- **Local error.** LTE = c_k(t)·‖z_corr − z_pred‖, in the RMS norm
  weighted by 1/(rtol·|z| + atol). Only the differential variables
  enter, like IDA's `suppressalg`.
- **Order selection.** The error at k − 1 and k + 1 is estimated from
  divided differences of the history and the order that allows the
  longest step is chosen. The order only changes after k + 1 steps at
  the same order. The step ratio stays in [0.5, 2] and the reduction
  after a rejection in [0.2, 0.9].
- **Dishonest Newton:**
  - ∂φ/∂z is stored and recombined with the new α;
  - it is refactorized only if α/α_ref leaves [0.6, 1.67];
  - with an outdated α, the correction is scaled by 2/(1 + α/α_ref),
    as in IDA;
  - IDA's convergence criterion (rate ρ, tolerance 0.33, at most 4
    iterations);
  - if Newton fails with an old Jacobian, it is recomputed once before
    shrinking the step.

**Trapezoidal** (`trapezoidal_solver.cpp`). It is the baseline of
PowerFactory RMS, ANDES and implicit PSS/E:

- fixed step h, with z'_{n+1} = (2/h)(z_{n+1} − z_n) − z'_n in the
  differential rows;
- simultaneous Newton with a very dishonest Jacobian, kept between
  steps;
- at most 12 iterations are solved and the step is halved if Newton
  fails;
- two implicit Euler steps after each discontinuity damp the "ringing"
  of the algebraic variables, which the trapezoidal rule does not
  dissipate because it is not L-stable.

SUNDIALS IDA can be added as one more backend of `DaeSolverBackend`
(optional, BSD-3). It is not necessary: the in-house BDF avoids the
dependency and shares gtopt's LU.

## 4. Solver B: windowed Chebyshev collocation

**Literature review.**

- There is no published work on Chebyshev collocation in time for
  transient stability.
- The closest are the semi-analytical solutions of Kai Sun's group
  (Adomian, power series, differential transformation). They report
  speed-ups of about 10 times over the trapezoidal rule.
- In numerical mathematics, collocation at the
  Chebyshev–Gauss–Lobatto (CGL) nodes **is** an implicit Runge–Kutta
  method with Clenshaw–Curtis weights. Its properties:
  - it is A-stable and stiffly accurate (the final value satisfies
    g = 0), but **not** L-stable [Atallah & Bani Younes,
    arXiv:2211.14530; Vigo-Aguiar & Ramos 2007];
  - with N + 1 nodes, the order at the window end is N + 1 if N is odd
    and N + 2 if N is even;
  - inside a smooth window the accuracy is spectral.
- Chebyshev–Gauss–Radau is not A-stable for most N.
- For the series truncation criterion: Aurentz & Trefethen,
  *Chopping a Chebyshev series*, ACM TOMS 43(4), 2017.

**Method** (`chebyshev_solver.cpp`):

- **Polynomial per window.** In each window [t0, t0 + H], each unknown
  is a polynomial of degree N on the N + 1 CGL nodes (node 0 = the
  start, consistent). The N·n nodal unknowns Z_1..Z_N solve

      M·(2/H) Σ_k D_jk Z_k + φ(t_j, Z_j) = 0,   j = 1..N,

  with D the Trefethen differentiation matrix (*Spectral Methods in
  MATLAB*, 2000), with ascending nodes.
- **Newton over the whole window.** The matrix is
  I⊗J + (2/H)·D_sub⊗M.
  - In the simplified Newton, J is frozen at the start of the window
    (an exact Kronecker sum) and reused as long as H, N and J do not
    change.
  - If it does not converge, J is recomputed and then it switches to
    Newton with per-node Jacobians.
  - **Decoupled solve** (`cheb_linear = "schur"`, the default): with
    the real Schur form D_sub = Q T Qᵀ (Q orthogonal; the eigenvector
    basis has cond(V) ≈ 7e2 at N = 8 and 7e5 at N = 16), the matrix is
    transformed into I⊗J + (2/H)·T⊗M, quasi-upper-triangular by nodes.
    Each 1×1 block is J + (2/H)·t_kk·M, with the BDF pattern, and each
    complex pair a real 2n×2n system with the copies interleaved:
    ⌈N/2⌉ gtopt-lus per window, analyzed once (`SymbolicCache`) and
    refactorized when H or J change. It is the idea of RADAU5 (Hairer
    and Wanner, §IV.8).
  - **Coupled window** (`cheb_linear = "coupled"`, and always in the
    Newton with per-node Jacobians): the pattern I⊗P(J) ∪ D_sub⊗P(M)
    is analyzed once per degree, in order by unknown with the nodes
    reversed (`cheb_coupled_node_major` restores the node order).
  - `cheb_h_freeze` (off): keep H if the proposed growth is in [1, X],
    to reuse the factorizations.
- **Error and adaptivity:**
  - the error is the tail |a_{N−1}| + |a_N| of the Chebyshev
    coefficients, in the weighted norm of the differential variables;
  - H follows the rule err ∝ H^{N+1};
  - N moves by 2 between the limits, according to the observed decay
    rate of the coefficients.
- **Dense output** with the Chebyshev series (Clenshaw). The same
  series locates the event roots.
- **Restart** directly from the consistent point. Since the method is
  not L-stable, damping implicit Euler steps can be requested
  (`cheb_post_event_be_steps`). They are off by default: in Kundur,
  two 1 ms steps set an error floor of 8.8e-4 rad.

**Cost compared with A.**

- Per window a system of N·n unknowns is solved, with fill-in of dense
  N×N blocks for each differential unknown.
- In exchange, a window of degree N advances an H equivalent to many
  BDF steps and the evaluations are per node (parallelizable).
- The measured comparison (Newton iterations, factorizations, windows,
  time) is in `docs/dae-validation.md`.

**Future work:**

- decoupling the system by the eigenvalues of D (RADAU5 / Butcher),
  which is safe only up to about 8–10 nodes because of the
  conditioning of the eigenvectors;
- spectral deferred corrections (SDC) as a high-order alternative with
  systems the size of one step.

## Command-line options of `gtopt_dyn` documented here

Options of the solvers above that `gtopt_dyn --help` lists (numeric
switches take `0|1`):

| Option | Default | Effect |
|---|---|---|
| `--h S` | `0.005` | Fixed step of the trapezoidal integrator [s] |
| `--degree N` | `8` | Initial Chebyshev degree (N+1 CGL nodes per window) |
| `--window S` | `0.02` | Initial Chebyshev window [s] |
| `--cheb-fixed 0\|1` | `0` | Fixed window and degree, no error test (convergence studies) |
| `--cheb-be-steps N` | `0` | Backward-Euler damping steps after each event (CGL collocation is A- but not L-stable; off by default because every restart is already consistent) |
| `--cheb-be-step S` | `1e-3` | Length of those steps [s] |
| `--newton-noise-floor 0\|1` | `0` | The Newton test also accepts a correction whose components, each deflated by its roundoff floor c·eps·s_i (`--roundoff-factor`), are below IDA's first-iterate bound: a correction made of roundoff counts as converged whatever the rate |
| `--algebraic-weight-floor 0\|1` | `0` | Error weight of an algebraic unknown 1/(rtol\|z_i\| + max(atol, c·eps·s_i)), its achievable accuracy (differential unknowns keep atol) |
| `--roundoff-stats 0\|1` | `0` | Record \|dz_i\|/(eps·s_i) of the Newton corrections of the algebraic unknowns (the observed roundoff floor) in the solver statistics |
| `--lu-threshold-fallback 0\|1` | `1` | A static-order LU failure (tiny pivot, growth) is re-pivoted by gtopt-lu with threshold partial pivoting before it is reported (never another backend); `0`: the strict static order |
| `--lu-profile 0\|1` | `0` | Time the LU factor and solve calls into the solver statistics and the `newton lu` summary line (timing only; the run is bit for bit the same) |
| `--continue-logic-roots 0\|1` | `0` | The pick-up, reset or running timer of a definite-time relay does not restart the integrator (bdf); use rtol ≤ 3e-5 with it, see below |
| `--keep-reinit-factors 0\|1` | `0` | Keep the LU factors from one re-initialization to the next: fewer factorizations, results equal to the Newton tolerance, not bit for bit |
| `--work-limit 0\|1` | `1` | A run whose steps or switchings pile up within 0.1 s of simulated time ends as "not evaluated", naming the device; `0`: only the bound on the roots of the whole run |
| `--pi-sliding 0\|1` | `1` | A non-windup PI limiter slides on its limit (Filippov solution) instead of chattering between held and free; `0`: the IEEE 421.5 held / free switching only |
| `--progress 0\|1` | `0` | Print the simulated time about every 1/200 of `t_end` |
| `--out-format NAME` | by the name of `--out` | Trajectory file format, `csv` or `parquet` (zstd). Without it: `.csv` and `.parquet` names tell, `--out -` is CSV, and any other name is Parquet (CSV in a build without Arrow, where asking for Parquet is an error) |
| `--column NAME` | — | Add a signal to the trajectory columns (repeatable), next to `--out-signals` |
| `--dump-models[=A,B,...]` | — | Print the compiled block graphs as `models.json` (all models, or the listed ones) and exit |
