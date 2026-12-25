# Análisis de pequeña señal (modal)

`gtopt_dyn --small-signal 1` linealiza la DAE en un punto de operación
(la inicialización, o el estado en t > 0 tras una simulación hasta t) y
calcula los modos del sistema: valores propios, amortiguamiento,
frecuencia, vectores propios derechos e izquierdos, factores de
participación y formas modales (ángulos y velocidades). Sin la opción,
el programa hace la simulación temporal de siempre.

Código: `include/gtopt_stability/small_signal.hpp`,
`source/small_signal.cpp`, `source/lapack_dense.cpp`; pruebas en
`test/source/test_small_signal.cpp`.

## 1. Matriz de estado

La DAE es M z' + φ(t, z) = 0, con M = diag(m) y m > 0 en las incógnitas
diferenciales x; las demás son algebraicas y. Con J = ∂φ/∂z
(`DaeProblem::jacobian_phi`, el mismo Jacobiano analítico del
integrador):

    A = −M_x⁻¹ (F_x − F_y G_y⁻¹ G_x)

No se forma G_y⁻¹. Se reutiliza la matriz de reinicialización
consistente R = [I 0; G_x G_y] (`AssemblyMode::algebraic_reinit`), que
`DaeLinearSolver` factoriza **una vez** con la LU gtopt-lu de gtopt (la
misma del integrador; KLU/Eigen/SuperLU sólo con `--lu`). Por cada
estado k se resuelve R s = e_k, con lo que s = [e_k; −G_y⁻¹ G_x e_k] es
la columna k de la dirección consistente, y A e_k = −M_x⁻¹ (J s)_x: una
factorización, n_x sustituciones y n_x productos J·s.

Una unidad fuera de servicio (`active: false`, `out_of_service.hpp`) no
da modos: el punto de linealización es el de t = 0 con su máquina
disparada (el evento `out_of_service_<nombre>` de toda corrida) y sus
controles (excitatriz, regulador, PSS, ...) fuera, con las incógnitas
congeladas (`Simulation::in_service_initial_state`); un estado
congelado no entra en A.  A y los valores propios son los del caso sin
la unidad (`test_out_of_service.cpp`, a 1e-9 relativo: el DAE con la
unidad congelada factoriza otra matriz).

## 2. Valores propios

| Método | Uso | Implementación |
|---|---|---|
| `dense` | n_x ≤ `--ss-dense-max` (1500); el SEN actual (617 estados) cae aquí | LAPACK `dgeevx` (balanceo 'B'), vectores derechos e izquierdos de todos los modos |
| `arnoldi` | sistemas grandes (SEN) | shift-invert sobre el haz (J, M) completo con la LU gtopt-lu + Krylov–Schur complejo |
| `auto` (defecto) | elige `dense` o `arnoldi` según n_x | — |

**Por qué LAPACK para el denso.** `dgeevx` (Hessenberg + QR con
desplazamientos implícitos) entrega todos los modos y ambos vectores en
O(n³), es la referencia de MATLAB/ANDES/PST y está disponible en todas
las máquinas (dependencia BLAS/LAPACK de gtopt). Se enlaza vía
prototipos Fortran (`extern "C"`), sin LAPACKE. Opción de CMake
`GTOPT_STABILITY_LAPACK` (ON); sin LAPACK el método denso devuelve un
error y el `arnoldi` sigue disponible salvo la etapa de Schur (que usa
`zgees`/`ztrsen`/`ztrevc` sobre la matriz pequeña de Krylov).

**Por qué shift-invert sobre el haz y no sobre A.** En el SEN A es densa
(n_x × n_x con n_x ~ 10³–10⁴) aunque J sea rala. El operador
(J + σM)⁻¹M trabaja con J rala y tiene los mismos valores propios
finitos: λ = σ − 1/θ. Los modos electromecánicos de interés (0.1–2 Hz)
se cubren con varios desplazamientos σ = j2πf (`--ss-shifts`, por
defecto cada 0.1 Hz entre 0.1 y 2 Hz) y `--ss-nev` modos por
desplazamiento (12); los repetidos entre desplazamientos se eliminan.
Arnoldi encuentra los modos más cercanos a cada σ, no garantiza el
espectro completo de una banda: en el SEN (§5.3) la grilla de 0.1 Hz
encontró todos los modos con ζ < 0.1, pero no algunos modos intraplanta
bien amortiguados (ζ ≥ 0.11). Los valores propios infinitos del haz
(θ ≈ 0, direcciones algebraicas) se descartan.

**Sistema complejo con la LU gtopt-lu (real).** (J + σM) es complejo. Se
resuelve en la forma real entrelazada de 2n × 2n (bloques 2 × 2
[a −b; b a] por entrada). La LU gtopt-lu usa pivoteo estático, y la
fila del ángulo del rotor tiene J_ii = 0, así que cada fila se multiplica
por conj(d)/|d|: la diagonal queda real y positiva. Si aun así un pivote
falla, esa fila se rota otros 90° y se refactoriza (hasta 64 veces;
`flips` en las notas); luego hasta 3 pasos de refinamiento iterativo.

**Krylov–Schur** (Stewart 2001), complejo: ortogonalización CGS2,
`zgees` + `ztrsen` para reordenar y conservar p = min(m−1,
nev + (m−nev)/2) vectores en cada reinicio, convergencia por el
residuo de Ritz (`--ss-tol`, 1e-10). Al final se reporta el residuo del
haz ‖(J + λM)z‖/‖z‖ de cada modo.

**Vectores izquierdos (rala).** Iteración inversa sobre
Jᵀ + (λ̄ + δ)M, δ = 1e-6·max(1, |λ|)·(1+j)/√2 (sube ×100 hasta 1e-2 si
la factorización falla); el vector izquierdo de A es w = M_x u_x.

**Escalado característico (`--var-scaling nominal`).** El camino denso
resuelve Ã = S⁻¹·A·S, S = diag(s_i) las escalas características de los
estados (potencias de dos: Ã es exacta; `solvers-dae.md`, «Escalado
característico»). Los valores propios y los factores de participación
son invariantes bajo esa semejanza; los vectores vuelven a unidades
físicas (v = S·ṽ, w = S⁻¹·w̃), así que las formas modales se informan
sin escalar y la matriz A informada sigue siendo la física. El camino ralo
(Arnoldi) trabaja sobre el haz sin escalar. Con `none` (por defecto)
nada cambia.

## 3. Resultados por modo

- f = Im λ / 2π, ζ = −Re λ / |λ| (0 en un modo de referencia).
- **Referencia**: λ no se distingue de cero dentro de su propio error. Es
  el ángulo común de un sistema sin barra infinita (un cero doble si no
  hay reguladores ni amortiguamiento) o un estado sin término
  restaurador. No tiene razón de amortiguamiento ni dice nada de la
  estabilidad: va al final de la lista, marcado `ref`, y nunca entra en
  una selección con `--ss-damping-max`. El umbral es 100 veces el error de
  primer orden de λ: eps·‖A‖/s (A balanceada, s la condición de λ,
  `RCONDE` de dgeevx; en el camino ralo, el error del haz y su residuo)
  más el efecto del residuo de las ecuaciones algebraicas en el punto de
  linealización; cerca de un par defectivo, sqrt(error·distancia al
  vecino). Medido en las matrices A de 27 casos: los ceros quedan a lo más
  en 14 veces ese error, los demás modos a partir de 2.8e4 veces.
- Participación p_k = v_k ψ_k con ψ_k = conj(w_k)/(wᴴ v): Σ_k p_k = 1
  (complejo); se reporta |p_k| / max|p|.
- **Electromecánico**: Im λ > 1e-3 y (Σ_{δ,ω}|p| > Σ_resto|p|, o el
  estado de mayor participación es un ángulo o velocidad de rotor).
  El segundo criterio hace falta con AVR/PSS: en Kundur con STAB1 el
  modo interárea tiene 52 % de participación en estados de control.
- Forma modal: componentes de velocidad y ángulo de cada máquina,
  escaladas al mayor módulo de cada tipo (magnitud y ángulo en grados).

Selección: `--ss-fmin`, `--ss-fmax` (Hz), `--ss-damping-max` (ζ
estrictamente menor), `--ss-em-only 1`.

## 4. CLI y salidas

```
gtopt_dyn --case red.net.json --dyn din.dyn.json --small-signal 1 \
  [--ss-time 0] [--ss-method auto|dense|arnoldi] [--ss-dense-max 1500] \
  [--ss-shifts 0.1,0.5,...] [--ss-shift-real 0] [--ss-nev 12] \
  [--ss-krylov 0] [--ss-tol 1e-10] [--ss-fmin F] [--ss-fmax F] \
  [--ss-damping-max Z] [--ss-em-only 0|1] [--ss-top 5] \
  [--ss-out DIR] [--ss-format csv|parquet]
```

Con `--ss-time t > 0` se simula hasta t (con los eventos del caso) y se
linealiza en el estado final, previa reinicialización algebraica.
`--ss-out` escribe con los escritores de gtopt (CsvRows / Parquet zstd,
escritura atómica):

| Archivo | Columnas |
|---|---|
| `modes` | mode, real, imag, freq_hz, damping, electromechanical, em_ratio, residual, shift, top_state, top_device, reference |
| `participation` | mode, state, device, role, p_norm, p_re, p_im |
| `mode_shapes` | mode, machine, speed_mag, speed_deg, angle_mag, angle_deg |
| `state_matrix` | row, col, row_state, col_state, value: las entradas no nulas de A (solo método denso; filas y columnas en el orden de los estados de `participation`) |

El log trae una tabla con los modos seleccionados y sus estados de
mayor participación.

## 5. Validación

### 5.1 Pruebas unitarias

`test/source/test_small_signal.cpp` (6 casos, 273 aserciones):

| Caso | Qué verifica |
|---|---|
| DAE lineal con A conocida | A = A₁ − B D⁻¹ C a 1e-13 con 1 factorización y 3 sustituciones; normalización wᴴv = 1, Σp = 1, A v = λ v |
| valores propios conocidos | −1 ± 2j y −3: f = 2/2π Hz, ζ = 1/√5; denso y Arnoldi |
| `PencilSolver` | (J + σM) z = b y su transpuesta con una fila de ángulo (J_ii = 0): residuo < 1e-13 |
| SMIB clásica (`psd_omib`) | modo de oscilación vs la fórmula analítica λ = (−D ± √(8 H ω_b K_s − D²)) / 4H, error relativo < 1e-6; p = 0.5 en δ y Δω; Arnoldi con un desplazamiento y con 12 modos pedidos (sin valores propios infinitos) |
| Kundur dos áreas (`kundur_k2a`, TOPS) | 3 modos EM (interárea 0.4695 Hz ζ 0.193, locales 1.0036/1.0481 Hz); Arnoldi = denso a 1e-7; linealización en t = 0.5 s = t = 0 a 1e-5 |
| archivos | modos, participación y formas modales en CSV y Parquet; Σ p_norm de la fila de participación |

### 5.2 Literatura y ANDES

Los casos PSS/E (raw + dyr) se convirtieron con `psse2gtopt --dyr`
(swing en forma de potencia, como ANDES) y se compararon con el
`EIG` de ANDES 2.0.0 (GPL-3, corrido aparte, nunca enlazado; cargas
PQ → Z, `pv2pq = 0`). Cada modo EM de gtopt-dynamics se empareja con
el valor propio de ANDES más cercano; método denso (Arnoldi da los
mismos números: mismo máximo por caso).

| Caso | Estados | Modos EM | máx \|Δf\| [Hz] | máx \|Δζ\| | mediana \|Δλ\| [1/s] | máx \|Δλ\| [1/s] |
|---|---|---|---|---|---|---|
| Kundur 4 máq. GENCLS | 8 | 3 | 1.8e-7 | ≈ 0 | 9.9e-7 | 1.1e-6 |
| Kundur GENROU | 24 | 3 | 2.5e-7 | 2.2e-8 | 9.6e-7 | 1.6e-6 |
| Kundur GENROU + TGOV1 | 32 | 4 | 2.4e-7 | 2.3e-8 | 9.6e-7 | 1.5e-6 |
| IEEE 68 / NETS-NYPS, 16 GENROU (datos TOPS) | 96 | 16 | 5.6e-7 | 1.2e-7 | 1.3e-6 | 3.6e-6 |
| NPCC 140 barras, 21 GENCLS + 27 GENROU + TGOV1 | 262 | 48 | 1.6e-3 | 3.2e-4 | 6.5e-5 | 1.0e-2 |
| IEEE 14 GENROU | 30 | 4 | 1.4e-2 | 4.6e-2 | 9.2e-2 | 3.1e-1 |
| WECC 179 GENROU | 174 | 28 | 9.8e-3 | 3.2e-3 | 4.6e-3 | 6.3e-2 |
| WECC 179 GENROU + IEEEG1 | 289 | 29 | 7.3e-3 | 1.0e-2 | 8.3e-3 | 5.0e-2 |

Kundur, IEEE 68 y la mayoría de los modos NPCC coinciden a la
precisión de ANDES (|Δλ| ~ 1e-6 1/s): misma linealización y mismo
álgebra. IEEE 14 y WECC difieren en 1e-3–1e-2 Hz; anular la saturación
(S(1.0) = S(1.2) = 0) no cambia la diferencia, así que no viene del
modelo de saturación ni del solver (denso y Arnoldi coinciden): queda
abierta (punto de operación o mapeo de datos del conversor en esos dos
casos). IEEE 39 de ANDES no se pudo comparar: tres GENROU tienen
X''d < Xl, que la validación de entrada rechaza.

**Literatura.** Kundur dos áreas, modelo de Cañizares et al. (2017,
IEEE PES TR "Benchmark models for the analysis and control of
small-signal oscillatory dynamics", tabla 2; sexto orden + DC1A +
PSS1A): locales 1.13/1.16 Hz (−0.656 ± j7.09, −0.660 ± j7.29),
interárea 0.61 Hz (0.006 ± j3.84, inestable sin PSS en PSS/E). Con
los datos de ANDES (GENROU, sin AVR) gtopt-dynamics da locales
1.0965/1.1297 Hz y el interárea 0.6374 Hz con ζ = 0.031; con los datos
TOPS (SEXS + STAB1) el interárea baja a 0.4695 Hz con ζ = 0.193. Las
frecuencias caen en el rango publicado (interárea 0.5–0.65 Hz, locales
1.0–1.2 Hz); los modelos de excitación no son los mismos, por eso la
comparación fina se hace contra ANDES con datos idénticos.

### 5.3 Sistema grande

En una red de 3 932 barras con 119 máquinas sin controles (8 481
incógnitas, 617 estados) el método denso (el que elige `auto`) y el de
Arnoldi con desplazamientos coinciden a \|Δλ\| ≤ 2e-11 en los modos que
Arnoldi encuentra.  Con ese número de estados el denso es claramente
más rápido; Arnoldi queda para sistemas de más de ~1500 estados, y su
costo está en las factorizaciones complejas de 2n × 2n (una por
desplazamiento y una por modo para el vector izquierdo).
