# Revisión C++26 y numérica de gtopt-dynamics

Revisión de `feat/dae-core` (94b7568), diciembre de 2026, con foco en
corrección, numérica DAE, duplicación, fronteras de módulos, costo del
camino caliente, índices tipados y validación de entradas. Prioridades:

- **P0**: error de resultado, comportamiento indefinido o violación de
  una regla del dueño;
- **P1**: riesgo numérico, costo evitable en el camino caliente,
  duplicación que ya divergió, o hueco de pruebas en un camino crítico;
- **P2**: estilo, claridad y modernización.

Las secciones 1–6 cubren los archivos que aplica esta rama
(`feat/review-refactor`). La sección 7 trae los hallazgos de los archivos
del agente LU/Chebyshev, y la sección 8 la interfaz de modelos propuesta
para el agente F5. Las secciones 9–11 cubren el estado de lo aplicado,
la tabla de reúso de gtopt y lo pendiente.

## 1. `dae_problem.{hpp,cpp}`

- **P1 – Asignación en el camino caliente.** `assemble`
  (dae_problem.cpp:263) copia `m_override_row_` a un `std::vector` nuevo
  en cada ensamblado del Jacobiano. Corrección: precalcular las dos
  máscaras (paso y reinicialización) en `finalize`.
- **P1 – El patrón se verifica sólo al grabarlo.** En modo valor,
  `JacobianSink::add` escribe en `m_slot_[k]` sin verificar que
  `k < m_num_device_entries_`. Si un modelo emite más entradas que al
  grabar (una rama condicional), se escribe fuera del arreglo: UB.
  Corrección: tras `run_jacobian`, comparar la cuenta (`assert` más un
  error con nombre del dispositivo en debug), y una prueba que lo
  ejercite. Es justo el error que cometerá un modelo nuevo (F5).
- **P1 – Orden de mínimo grado O(n²) por paso.** `stab_min_degree_order`
  busca el nodo de grado mínimo con un barrido lineal y usa
  `std::set<int>` por nodo. Es O(n²·d) en total: va bien para Kundur,
  pero no para el SEN completo (F6, miles de barras). Corrección: un
  bucket por grado (o la AMD de gtopt si se expone), con una prueba de
  equivalencia del orden en los casos actuales.
- **P2 – Duplicado.** `on_root` repite la búsqueda de `root_owner`:
  usar `root_owner` y despachar.
- **P2 – `error_weights` promete `atol_i`** (comentario en el .hpp) pero
  aplica un `atol` escalar a rad, p.u. y estados de control. Proponer
  `VarInfo::atol` (por defecto `DaeOptions::atol`).
- **P2 – Índices.** `int` para incógnitas, filas y posiciones LU, y
  `Index` para los slots CSC; 28 `static_cast` (ver §6).

## 2. Modelos de máquina (`machine_dae.{hpp,cpp}`)

- **P1 – Doble solución del estator por residuo.** `MachineDae::residual`
  llama a `stator(z)` y después a `current(z)`, que vuelve a llamar a
  `stator(z)` (dos `sin`/`cos`, la solución 2×2 y los gradientes).
  `jacobian` vuelve a calcular `sin`/`cos`. GENROU llama a `emfs` tres
  veces por evaluación (estator, `field_terms` y `state_*`). Corrección:
  `current(z, s)` a partir del `StatorEval` ya calculado; `δ`, `sin` y
  `cos` dentro de `StatorEval`. El resultado es idéntico bit a bit, porque
  se repiten las mismas operaciones en el mismo orden.
- **P1 – Bucle de inicialización de GENROU.** Con `it == 29` devuelve
  "did not converge" aunque la corrección de la iteración 29 sí haya
  convergido. Además, la tolerancia absoluta `1e-13` no se escala con
  |I|. Corrección: probar la convergencia después de actualizar y
  reportar el residuo alcanzado.
- **P1 – Supuesto X''q = X''d no validado.** Sixth y GENROU usan una
  sola X'' en el estator. La entrada no tiene `xqpp`, pero la condición
  `X'q > X''d` (de la que dependen las divisiones `xqp − xl`) no se
  verificaba. Ahora la verifica `validate_case` (§9).
- **P2 – Saturación cuadrática con A < 0.** Si S(1.2) < 1.2·S(1.0), el
  umbral A es negativo y Se(x) = B(x − A)²/x crece cuando x → 0. Ahora es
  un aviso en `validate_case`; S(1.2) < S(1.0) es un error.
- **P2 – Duplicación.** `machine_dense_solve` (LU densa 5×5) duplica la
  LU densa de `chebyshev_solver` / `dense_schur` (rama del agente LU).
  Propuesta: una sola LU densa pequeña en `include/gtopt_stability/
  dense_lu.hpp`, usada por los dos.
- **P2 – `emfs(z, ed&, g_ed&, eq&, g_eq&)`** con parámetros de salida:
  devolver `struct Emf {double ed, eq; Grad g_ed, g_eq;}`.

## 3. Controles y cargas (`control_dae.{hpp,cpp}`)

- **P1 – Fórmulas repetidas entre `residual`, `jacobian`, `roots` y
  `update_modes`.** La salida del lead-lag de SEXS y el término de
  accionamiento de TGOV1 se escriben tres veces. STAB1 calcula `out1`
  e `y1` en `residual` y otra vez en `unclamped`. Corrección: un
  `drive(z)` por modelo que entregue el valor y su gradiente, y que
  usen las cuatro funciones.
- **P1 – El Jacobiano de los modos limitados no se probaba.** El test
  de diferencias finitas sólo corre con los limitadores libres.
  Agregado: FD en cada modo (libre, en máximo, en mínimo) de
  `NonWindup` y `OutputClamp` (§9).
- **P2 – `NonWindup::on_root` fija `x` en el límite**, pero
  `OutputClamp` no toca la variable algebraica, que la reinicialización
  resuelve. Es correcto; queda documentado en el encabezado.
- **P2 – Ayudantes `zv`/`zr`/`pr`** con `static_cast` escondido: los
  reemplazan `at(z, VarIdx)` y `row(phi, EqIdx)` de `indices.hpp`.

## 4. Red (`network_dae.{hpp,cpp}`)

- **P1 – Y-bus recalculada en cada residuo y en cada Jacobiano.**
  `blocks(br)` hace dos divisiones complejas por rama y por llamada, y
  el Jacobiano de la red no depende de z: sólo cambia con los eventos.
  Corrección: guardar los bloques por rama (y las entradas del
  Jacobiano) e invalidarlos en `set_branch_active`/`set_event_shunt`.
  Ojo: la suma en otro orden puede cambiar el último dígito. Por eso se
  mantiene el mismo orden de suma (rama a rama) y sólo se guardan los
  coeficientes.
- **P1 – `clear_fault` borraba los escalones de carga.** Las fallas y los
  `load_step` comparten `m_y_event_`, y `clear_fault` lo pone en cero, lo
  que también borra un escalón de carga anterior en la misma barra.
  Corrección: separar el shunt de falla del de escalón de carga. Ningún
  caso de validación tiene `load_step`, así que los números no cambian.
- **P2 – `adjacency()`** agrega aristas duplicadas para ramas
  paralelas. El orden de mínimo grado las ignora (usa `std::set`), así
  que es inocuo.

## 5. Construcción y eventos (`simulation.{hpp,cpp}`)

- **P0 – Datos inválidos llegaban al modelo.** No había validación:
  - un exciter SEXS y un IEEET1 sobre la misma máquina se conectaban
    los dos y ganaba el último;
  - dos `zip_load` por demanda: ganaba el último;
  - un evento con tipo o barra desconocidos fallaba recién a mitad de la
    corrida;
  - NaN/Inf (por ejemplo `1e400`) o T = 0 producían divisiones por cero;
  - X' > X o T'' > T' se aceptaban.

  Corrección aplicada: `validate_case` (§9), que reúne todos los errores
  antes de construir.
- **P1 – El comentario "events (validated now, applied in run)"** era
  falso: sólo se copiaban. Ahora se validan en `validate_case`.
- **P1 – Selección de modelos cableada.** `build` recorre
  `gencls_array`, `genrou_array` y `sixth_array` con código copiado por
  modelo. Cada modelo nuevo de F5 obliga a editar `build`, que es el
  punto de conflicto entre ramas. Propuesta en §8.
- **P1 – Reparto de generación en la barra.** `solve_load_flow` reparte
  Q por partes iguales entre los generadores de una barra y pisa el
  `qgen` programado de un generador PQ que comparte barra con uno PV.
  Además, busca los generadores de cada barra en O(nb·ng). Propuesta:
  reparto de Q proporcional a `mbase` (como PSS/E) y respetar los PQ.
  Cambia resultados sólo en casos con varios generadores por barra, que
  no hay en la validación. Queda pendiente de decisión del dueño, porque
  es un cambio de modelo.
- **P2 – Lectura de archivos con `std::ifstream`**: migrada a
  `gtopt::read_text_file` (sandbox de rutas y `.json.gz`/`.json.zst`).

## 6. Conversiones e índices tipados

Conteo de `static_cast` en la base (94b7568):

| Archivo | casts |
|---|---|
| models/machine_dae.cpp | 30 |
| dae_problem.cpp | 28 |
| chebyshev_solver.cpp (agente LU) | 27 |
| bdf_solver.cpp (agente LU) | 21 |
| simulation.cpp | 20 |
| test_validation.cpp | 20 |
| test_jacobian.cpp | 16 |
| models/network_dae.cpp | 15 |
| chebyshev.cpp (agente LU) | 8 |
| dae_solver.cpp (agente LU) | 7 |
| trapezoidal_solver.cpp (agente LU) | 6 |
| models/context.hpp | 5 |
| models/control_dae.cpp | 3, más los escondidos en `zv`/`zr`/`pr`, ~60 usos |

Casi todos son `int ↔ std::size_t` al indexar `std::span<double>` con una
incógnita (`int`). Hay varios dominios mezclados sin tipo:

- incógnita DAE y fila de ecuación (`BusVars::kcl_re()` devuelve la
  incógnita `vi` como fila);
- posición LU, slot CSC y ordinal de entrada;
- barra, rama, generador y demanda (índices de arreglo frente a `Uid`);
- función raíz y nodo de Chebyshev.

**Tipos definidos en `include/gtopt_stability/indices.hpp`.** Reusan
`gtopt::Idx<Tag>`, `Count<Tag>`, `MaybeIdx<Tag>`,
`IndexVector<Idx<Tag>, T>` y `narrow_idx`; no se inventó un mecanismo
nuevo. Son `VarIdx`, `EqIdx`, `LuPos`, `BusIdx`, `BranchIdx`, `GenIdx`,
`DemandIdx`, `DeviceIdx`, `RootIdx` y `NodeIdx`. También reexporta
`CscSlot`/`EntryOrd` de `sparse_lu`, los contenedores `VarVector`,
`BusVector`, etc., los puentes `eq_of`/`var_of_eq`/`lu_row`/`lu_col` y el
acceso tipado `at(z, VarIdx)` / `row(phi, EqIdx)` sobre los `std::span`
de los integradores. `test_indices.cpp` comprueba en compilación
(`requires`) que mezclar dominios no compila.

**Plan de adopción** (cambia la interfaz de dispositivo, ver §8):

1. `BusVars {VarIdx vr, vi; EqIdx kcl_re() const; EqIdx kcl_im() const;}`;
   `DaeProblem::add_var → VarIdx`; `JacobianSink::add(EqIdx, VarIdx,
   double)`; `mark_override_row(EqIdx)`.
2. Miembros de los modelos (`m_delta_`, `m_x1_`, …) como `VarIdx`; puertos
   `connect_efd(VarIdx)`, `MaybeVar` en lugar de `-1`.
3. `DaeContext::bus` como `BusVector<BusVars>`; `NetBranch::from/to` como
   `BusIdx`; `Common::bus` como `BusIdx`.
4. `DaeProblem`: `m_lu_of_var_` como `VarVector<LuPos>`, `m_diag_slot_`
   como `VarVector<CscSlot>`, el patrón con `PatternBuilder<LuRow, LuCol>`
   tipado y `slot` como `IndexVector<EntryOrd, CscSlot>`.
5. Agente LU: `is_differential(VarIdx)`, `RootHit::index` y
   `AdvanceResult::root_index` como `MaybeIdx<RootTag>`, y nodos de
   Chebyshev como `NodeIdx`/`NodeCount`.

## 7. Para el agente LU/Chebyshev (archivos de su propiedad, no editados)

Revisión de `dae_solver`, `bdf_solver`, `trapezoidal_solver`, `chebyshev`
y `chebyshev_solver`. Las líneas son de 94b7568.

**P0**

- **Regla del dueño: sólo LU builtin.** La violan:
  - `CMakeLists.txt:52-62`: `GTOPT_STABILITY_PIVOTING_LU` está en ON por
    defecto y activa Eigen y KLU;
  - `dae_solver.hpp:88-89`: `linear_solver` vale `"auto"` por defecto;
  - `dae_solver.cpp:22-34`: `pivoting_backends()`;
  - `dae_solver.cpp:60-68`: `auto` llena `m_fallbacks_`;
  - `dae_solver.cpp:99-106`: el bucle de respaldo;
  - `dae_solver.cpp:115-145`: `rescue()`;
  - `chebyshev_solver.cpp:89-91`: fuerza `pivoting` en la ventana.

  En la ventana de Chebyshev hay que ordenar las incógnitas para que el
  pivote estático no vea ceros (algebraicas primero, nodo-mayor) o hacer
  un emparejamiento máximo (transversal) en `degree()`. Debe haber una
  prueba de factorización builtin frente a una densa.
  `test_validation.cpp:333` ("every LU backend") pasa a sólo builtin.
- **Raíz exactamente en g = 0** (`dae_solver.cpp:272-273`). El cruce es
  estricto: si g1 == 0 justo al final del paso, el paso siguiente
  empieza con g0 == 0 y la raíz nunca se reporta. Corrección: tratar
  `g0 != 0 && g1 == 0` como cruce y `g0 == 0` como no cruce.
- **Modos que oscilan** (`dae_solver.cpp:199,247-250`). Tras 8 rondas,
  `reinit_algebraic` sale en silencio aunque `update_modes` siga
  cambiando. Debe devolver error con t.
- **`m_res_[0] = err` como canal lateral** (`bdf_solver.cpp:292,450`): es
  UB con n = 0. Devolver el error en el resultado de `try_step`.
- **Historia inconsistente tras una raíz** (`bdf_solver.cpp:430-439`;
  igual en trap y cheb). `m_t_`/`m_z_` quedan en la raíz, pero la
  historia sigue en t_new; `reinit` es obligatorio. Documentarlo una vez
  en `dae_solver.hpp`, o reconstruir la historia.
- **Aliasing en `combine(m_be_vals_, alpha, m_be_vals_)`**
  (`chebyshev_solver.cpp:360`): `std::ranges::copy` con origen y destino
  iguales. Usar búferes separados.
- **`dg.h_fact != h`** (`chebyshev_solver.cpp:241`). La comparación
  exacta de doubles hace que casi cada ventana refactorice, porque h se
  multiplica por `fgrow`. Corrección: cuantizar h, o refactorizar sólo
  si |h/h_fact − 1| > 0.2, escalando la corrección como en BDF.

**P1**

- **Convergencia de `reinit_algebraic`** (`dae_solver.cpp:211,238`).
  Usa `max|phi| < 1e-11` absoluto, con unidades mezcladas, y
  `1e-14` relativo, que está en el piso de redondeo. Conviene una norma
  ponderada y tolerancias en `DaeOptions` (`reinit_tol`,
  `reinit_max_iter`, `reinit_max_rounds`), más un paso con retroceso.
- **Pruebas de convergencia de Newton distintas** en los tres solvers
  (BDF con tasa IDA; trapecio y Chebyshev sin tasa). Propuesta: un solo
  `newton_converged(nrm, old, m, tol)`.
- **Asignaciones por paso o por iteración:**
  - BDF: `predict`, `try_step`, `dd_norm`, `interpolate`, y la historia
    en un `std::deque` de vectores. Propuesta: un anillo de 8 ranuras
    plano.
  - Trapecio: tres copias de vector por paso.
  - Chebyshev: unos 15 vectores por ventana, más `coef` como
    vector de vectores. Propuesta: un `WindowWorkspace` por grado.
  - `locate_root` crea `zt` y `g`, y se arma un `std::function` por paso.
    Propuesta: `std::function_ref`.
- **Rescate del Jacobiano viejo.** BDF nunca refresca el Jacobiano por
  edad, sólo por fallo; refrescar cada ~20 pasos, como IDA.
  `be_step` de Chebyshev refactoriza en cada iteración.
- **El trapecio no tiene control de error.** Documentarlo, o agregar un
  estimador de Milne.
- **Estimador de Chebyshev.** La cola |a_{N−1}| + |a_N| no mide el
  defecto entre nodos y deja sin controlar el error algebraico. Además,
  `err > 1` frente al objetivo de 0.25 es poco margen.
- **`chebyshev.cpp`:**
  - `n == 0` divide por cero;
  - las diferencias `x_i − x_j` pierden precisión cerca de los
    extremos; usar la identidad trigonométrica;
  - `coefficients` es O(N²), con `cos` dentro del bucle, y se llama por
    incógnita y por ventana; cachear la tabla por grado.
- **Constantes mágicas:** `17` (órdenes), `16` (grado máximo), `8`/`40`
  (reinit) y `12` (trapecio); nombrarlas.

**Duplicación entre los tres solvers.** Propuesta de módulos comunes:

- `RootTracker`, con `g_old`/`g_new` y la regla de cruce corregida;
- `newton_converged`;
- `update_step_stats`;
- `Weights` (pesos más máscara);
- una base `SolverBase` con `m_problem_`, `m_opts_`, `m_stats_`,
  `m_t_`, `m_z_` y los accesores.

La nota "reinit es obligatorio tras una raíz" queda en un solo lugar.

**Pruebas que faltan.** Un problema DAE mínimo (decaimiento escalar,
par índice 1) para:

- el orden de convergencia por solver (BDF k = 1…5, trapecio 2,
  Chebyshev espectral);
- `lte_factor` frente a la forma cerrada;
- `reinit_algebraic`: consistencia, oscilación de modos y caso
  singular;
- `locate_root`: raíz al inicio, g1 == 0, dos raíces en un paso y
  empates;
- la ventana de Chebyshev con builtin frente a una solución densa.

## 8. Interfaz de modelos de dispositivo (propuesta, requiere OK)

`DaeDevice` ya existe y es una buena frontera: `declare`, `residual`,
`jacobian`, `initialize`, `roots`, `on_root` y `update_modes`. Lo que
obliga a tocar el núcleo por cada modelo nuevo es otra cosa:

1. **El cableado en `Simulation::build`**: un bucle por arreglo del
   side-car, conexiones `connect_efd`/`connect_pm`/`connect_vs`
   específicas por tipo, y la búsqueda del exciter para el PSS.
2. **La validación por modelo** (ahora en `validate_case`).

Propuesta: un registro de modelos.

```cpp
struct ModelPorts {           // salidas que otros modelos leen
  MaybeVar efd, pm, vs;       // de exciter, gobernador y PSS
};
struct ModelBinding {         // lo que build entrega a un modelo
  const DaeContext& ctx;
  GenIdx gen;                 // o DemandIdx, BusIdx según el modelo
  MachineDae* machine;        // nullptr para modelos de máquina o carga
};
struct ModelKind {
  std::string_view array;     // "esst1a_array"
  enum class Role { machine, exciter, governor, pss, load, ibr } role;
  // construye los dispositivos de ese arreglo del side-car
  std::function<std::expected<void, std::string>(
      const DynamicSystem&, ModelBinding&, DaeProblem&)> build;
  // reglas de validación de ese arreglo: una familia de
  // gtopt::CheckRegistry<CaseView> (gtopt::CheckFamily<CaseView>::RunFn)
  std::function<void(gtopt::ValidationResult&, const CaseView&)> validate;
};
std::span<const ModelKind> model_registry();
```

- `build` recorre el registro en orden de rol: máquinas, luego
  exciters, gobernadores, PSS y cargas. Las conexiones pasan por
  `ModelPorts` del rol (el PSS publica `vs`; el exciter del mismo
  generador lo lee), así que el núcleo deja de nombrar tipos concretos.
- Cada modelo F5 (ESST1A, ESST4B, HYGOV, IEEEG1, PSS2A, REGC/REEC/REPC)
  agrega su `struct`, su contrato JSON, su `*_dae.cpp` y una entrada en
  el registro, sin tocar `simulation.cpp` ni `validate_case.cpp`.
- Con índices tipados (§6), la firma de los dispositivos pasa a
  `JacobianSink::add(EqIdx, VarIdx, double)` y `BusVars` tipado. Es un
  cambio que rompe los modelos en curso de F5, por eso se coordina.

**No aplicado**: espera el OK del coordinador.

## 9. Aplicado en `feat/review-refactor`

Ver los commits de la rama. Cada uno trae sus pruebas y no cambia los
números de `docs/validacion-dae.md`, salvo que su mensaje diga otra
cosa.

- `indices.hpp` + `test_indices.cpp`: dominios tipados y pruebas de
  compilación.
- `validate_case` (nivel 1, siempre activo). Familias `network`,
  `machines`, `controllers`, `loads`, `names` y `events`, con
  `Diagnostic` estructurado (regla, arreglo, uid, nombre, campo, valor y
  mensaje) sobre un adaptador local con la forma del marco compartido
  de gtopt. `Simulation::build` rechaza un caso con errores y los lista
  todos. Pruebas: los casos entregados pasan, cada regla salta sobre una
  copia corrompida, y el orden es determinista.
- Lectura de casos por `gtopt::read_text_file`.
- Índices tipados en los solvers (§6, paso 5): `RootIdx` en
  `RootHit`, `AdvanceResult` y `DaeProblem::on_root` / `root_owner`;
  `is_differential(VarIdx)` y `differential_mask()`.
- Revisión del orden de raíces: `on_root` y `root_owner` comparten una
  búsqueda O(log dispositivos); el contrato de `locate_root` (la más
  temprana, empates al índice menor, el resto del instante en `also`,
  una raíz en 0 al inicio del paso no se repite) queda documentado y
  probado; `RootScratch` por solver (sin asignación por paso).
- P1 de LU / solvers: `min_degree_order` con un conjunto de prioridad
  (mismo orden que el barrido, O((n + relleno) log n)); `ReinitOptions`
  (las tolerancias de `reinit_algebraic` como opciones, mismos valores);
  constantes nombradas (`k_cheb_degree_cap`, `k_fixed_newton_max_iter`,
  `root_time_tol`); Chebyshev sin división por N = 0, nodos en forma de
  seno y diferencias por producto de senos, tabla de cosenos por grado.
- Estadísticas por spdlog (`run_log.hpp`): resumen en info, detalle en
  debug, avisos de construcción en warn; `--log-level` en el CLI.
- Cruces por dispositivo y raíz en `--report` (`root_events`, siempre
  activo, un contador por raíz).  En IEEE 39 con EDAC los ~470 eventos
  de modo de 30 s eran de los escalones EDAC: un escalón que ya actuó
  seguía evaluando sus condiciones (~27 cruces cada uno, ignorados por
  `on_root` pero cada uno una detención y un reinicio del integrador).
  Corrección: funciones raíz constantes en escalones disparando o
  actuados.  Opción aparte: diferencial de arranque/reposición
  (`f_dropout_hz`, defecto `options.relay_f_dropout_hz` = 0, el
  comportamiento anterior).  Prueba: el nadir de IEEE 39 no cambia más
  de 0.1 mHz con una perturbación de 1e-10 p.u. del punto inicial, sin
  diferencial y con 0.02 Hz.
- Lazos de impedancia nula de `--gtopt-case` (gtopt 0fb268c4e6,
  `model_options.ac_check_tie_mode`): sin `zero_impedance` explícito la
  red de estabilidad usa el modo con que el AC check de gtopt resolvió
  el punto (`gtopt_run_tie_mode` = `AcCheckConfig::from`, sin umbral
  propio; los lazos son `LineBranch::tie` de gtopt); otro modo es error
  (`allow_tie_mode_mismatch`: aviso en `approximations`).  Hasta el
  bump de `gtopt.lock` a tanda16 el modo del run es `floor` (el AC check
  de cb940f8); dos puentes `if constexpr` marcados TODO se quitan ahí.
- Paso 6 (gtopt cb940f8): `NetworkDae` estampa con
  `acpf::branch_blocks` (el π de gtopt) y la carga de impedancia nula
  sigue `acpf::ZeroImpedanceMode` (`options.zero_impedance`: floor |
  open; sin valor, error); un slack por isla (una isla sin slack toma
  la barra de su mayor unidad PV, con aviso; sin fuente, error); la
  tensión del punto de operación (`vm`/`va_deg`, que `--gtopt-case`
  llena) es el punto inicial del flujo, que sólo lo repara
  (`dv_operating_point` en `--report`); la Q de una barra se reparte
  con `acpf::split_bus_q` sobre `qmin`/`qmax` (rangos no acotados:
  partes iguales, como antes) y `LoadFlowOptions::q_limits`
  (`--lf-q-limits`) activa la conmutación PV → PQ de acpf; etapa de
  flujo e inicialización en `--check` (`--check=structural` la omite).
- Tolerancia del flujo de carga como opción (`LoadFlowOptions`,
  `--lf-tol`, `--lf-tol-fallback`): objetivo 1e-12; si no se alcanza,
  1e-10 con un aviso de construcción que da el desbalance logrado
  (`load_flow_mismatch` / `load_flow_tolerance` en `--report`); si
  tampoco, error.
- Modo de respaldo del flujo (`LoadFlowOptions::fallback_mode`,
  `--lf-fallback-mode stall|exhaust`, por defecto `stall`): por
  arranque, en el orden fijo (dado, plano, desplazado, DC), primero la
  tolerancia de respaldo (converge en la iteración k) y luego el
  objetivo con tope de Newton k + w, +w mientras el mejor desbalance
  siga bajando; si no baja nada en w iteraciones (piso de redondeo), se
  acepta el respaldo.  w = `stall_window` (`--lf-stall-window`, 4): con
  una ventana de 2 y una prueba de reducción a la mitad, WECC 179 se
  cortaba en la iteración 9 aunque alcanza 1e-12 en la 10 (cola de
  redondeo, desbalance ≈ 1.6e-12 p.u.).  Las iteraciones
  de Newton de acpf no dependen de la tolerancia, así que un objetivo
  alcanzado da el resultado de `exhaust` bit a bit y uno estancado da el
  respaldo de `exhaust` desde el mismo arranque.  Única diferencia: si
  un arranque se estanca y uno posterior alcanzaría el objetivo,
  `exhaust` toma el posterior y `stall` el primero.  Con `q_limits` (las
  rondas de conmutación dependen de la tolerancia) o con barrido antes de
  Newton, el sondeo usa el tope completo.  `--report` da el arranque
  ganador (`load_flow_start`) y el desbalance logrado.
- `LoadFlowWorkspace`: un `acpf::Workspace` por isla, la estructura
  (índice de barras, islas, adyacencia, unidades por barra; se rehace si
  cambian barras, extremos, líneas energizadas o el modo de impedancia
  nula) y todo el espacio de trabajo se conservan entre puntos;
  `Simulation` guarda uno y `rebind` resuelve en un punto auxiliar que
  se intercambia al aceptar.  Con la sobrecarga de `acpf::split_bus_q`
  sobre `span` (gtopt 399c68e) el `rebind` completo, flujo incluido, no
  asigna memoria tras el calentamiento (prueba de asignaciones).
- Entorno de estabilidad (pasos 8 y 8b, `docs/stability-env.md` §9):
  `Simulation::reset` y `rebind` (punto nuevo en el DAE construido, sin
  reasignar: patrón y análisis simbólico del LU reutilizados vía un
  `sparse_lu::SymbolicCache` de la simulación, `DaeOptions::
  symbolic_cache`); `TopologyManager::refresh_islands` sin asignaciones
  (búferes de trabajo y una reserva de listas de barras), de modo que el
  lado DAE de un punto re-vinculado y `reset` asignan 0 veces (prueba
  con un `operator new` contador en su propia TU: inlinado, g++-15
  marca `-Wmismatched-new-delete`).
- Arranque del flujo de carga por entorno (paso 8c,
  `docs/stability-env.md` §9): referencia fija por omisión (tensiones y
  tolerancia cumplida del primer punto), `cold` y `previous` opcionales;
  sin intento plano conocido como divergente; SEN re-vinculado en
  18,3 ms vs 174,9 ms de reconstrucción en frío (10,4 %).  Búsquedas
  por uid O(n²) del flujo de carga reemplazadas por un índice
  (`uid_index`).
- Limitadores de salida (STAB1, limitador del grafo de bloques,
  `var_clamp`, PI, limitadores de tasa, SVC): en el modo libre la
  salida es clip(u) algebraicamente, no sólo por detección de raíz.
  Un cruce que BDF saltaba entre dos pasos (g del mismo signo en ambos
  extremos; la banda de re-armado, 1e-7, no lo enmascaraba) dejaba la
  salida de STAB1 de G1 en Kundur 1,2 % más allá de su límite y movía δ
  1e-2 rad ante un cambio de 5e-15 en el arranque del flujo de carga;
  ahora 6e-12 rad (prueba).  Invariante barato en cada paso aceptado:
  `RunReport::limit_violations` / `limit_violations` en `--report`
  (dispositivo, pasos y sobrepaso relativo máximo por encima de
  `rtol`); prueba: vacío en los 15 casos incluidos con bdf, trap y
  cheb.
- `GTOPT_STABILITY_FIND_GTOPT=ON` contra un gtopt instalado
  (d13ef0b37e, `GTOPT_INSTALL_LIBRARY`/`_HEADERS`): la configuración
  pasa aportando `strong_type` y `daw::daw-json-link` (gtopt los
  enlaza pero no los instala); la compilación se detiene en
  `gtopt/kappa_mode_default.hpp`, cabecera generada que la instalación
  no copia.  Ambos son huecos del empaquetado de gtopt (reportados).

- Interfaz de fuentes de señal (`models/signal_source.hpp`): los grafos
  de bloques leen y conducen un `SignalSource` en vez de un
  `MachineDae`.  `MachineDae` (ámbito `machine`) y `RegcaDae` (ámbito
  `converter`: `vt`, `vf`, `ip`, `iq`, `ip_out`, `iq_out`, `pe`, `qe`
  con gradiente; sumideros `ipcmd`, `iqcmd`) la implementan;
  `GraphDecl::target` elige a qué dispositivo se ata un registro, rol
  `converter_control` para REEC_A/B, `ControllerBuild::converter_for`.
  Las 30 trayectorias de los 15 casos incluidos (bdf y trap) quedan
  idénticas byte a byte; prueba con un controlador de convertidor
  mínimo (inicialización hacia atrás por fórmula, Jacobiano vs
  diferencias finitas, falla, errores de enlace).

## 10. Reúso de la infraestructura de gtopt

| Componente de gtopt | Uso en stability | Estado |
|---|---|---|
| `strict_index.hpp`, `index_vector.hpp` (`Idx`, `Count`, `MaybeIdx`, `IndexVector`, `narrow_idx`) | índices DAE, barra, rama, raíz, nodo | **adoptado** (`indices.hpp`) |
| `sparse_lu.hpp` `LuRow`/`LuCol`/`CscSlot`/`PatternBuilder<>` tipado | patrón del Jacobiano | adopción planificada (§6, paso 4) |
| `compressed_text_file.hpp` `read_text_file`, `resolve_json_file` | lectura de `*.json` / `*.dyn.json` (+ `.gz`/`.zst`, sandbox) | **adoptado** |
| `path_sandbox.hpp` | confinar lecturas y escrituras del caso | heredado vía `read_text_file`; instalarlo en el CLI queda pendiente |
| `csv_table_writer.hpp` (`CsvRows`, `read_csv_strings_file`) | trayectoria CSV, referencias | ya usado |
| `file_io.hpp`, `atomic_file.hpp` | escritura atómica de la trayectoria | pendiente: verificar que `CsvRows::write` es atómico; si no, usar `write_file_atomic` |
| salida Parquet (`output_*`, `output_compression` zstd) | trayectoria en Parquet, CSV por opción | pendiente; `output_context`/`output_plan` dependen del modelo LP de escenas/etapas, así que se necesita un escritor de tabla Arrow genérico (**a generalizar en gtopt**) |
| `json/json_parse_policy.hpp` (`StrictParsePolicy`, `json_document`) | contratos `*.dyn.json` | ya usado |
| `validate_planning.hpp` (`ValidationResult`) y el marco de validación compartido | nivel 1 | forma replicada en un adaptador local; migración mecánica cuando se publique la API |
| spdlog + `log_format.hpp`, `log_flush.hpp`, `log_redact.hpp`, `log_and_throw.hpp` | avisos de validación, resumen de corrida | en uso: `run_log.hpp` (estadísticas y avisos de construcción, `gtopt::log::dur`, `make_log_formatter`); el CLI conserva en stdout las líneas que leen los parsers de benchmarks |
| `cli_options.hpp`, `main_options.hpp`, `config_file.hpp`, `enum_option.hpp`, `--set` | CLI `gtopt_stab` | pendiente; `main_options` es específico de Planning, y el analizador genérico de `cli_options` se puede reusar |
| `signal_manager.hpp` | SIGTERM/SIGINT con parada ordenada, SIGUSR1 checkpoint | pendiente; incluye `planning_enums.hpp` por `SignalHandling` (**a separar en gtopt**) |
| `solver_status.hpp`, `solver_status_document.hpp` | estado vivo para `gtopt_monitor` | pendiente; el documento tiene forma SDDP (cotas, aperturas, cortes): hace falta un bloque genérico de "progreso de integración" (t/t_end, pasos, Newton, LU, eventos) (**a generalizar en gtopt**) |
| `work_pool.hpp`, `work_pool_diagnostics.hpp` | lotes de contingencias, validadores paralelos | pendiente; el runner paralelo de validación viene del marco compartido |
| `resource_pool.hpp`, `plugin_loader.hpp`, `merge_by_uid` (gtopt_core) | entornos en paralelo, plugins, conjuntos de archivos | **adoptado** (`StabilityEnvPool`, `case_files.hpp`) |
| `cpu_monitor.hpp`, `memory_monitor.hpp`, `solver_monitor.hpp` | monitoreo de corridas largas | pendiente |
| `units.hpp` | unidades (p.u., rad, s) | no aplicable por ahora: el catálogo es SI y los modelos dinámicos trabajan en p.u. por base de máquina |
| `uid.hpp`, `element_index.hpp` | Uid frente a índice | `Uid` ya usado; `ElementIndex` está atado a `System`/LP, así que no aplica |
| `test/source/tmp_dir_helpers.hpp`, `test_paths.hpp` | pruebas | pendiente: las pruebas de stability no escriben archivos aún; `GTOPT_STAB_CASES_DIR` cumple el rol de `GTOPT_TEST_*` |
| `fuzz/` + `tools/run_fuzzers.sh` | arneses libFuzzer | hecho: 5 arneses de stability (`case_json`, `dyn_build`, `case_files`, `op_point`, `protection_library`), build clang ASan + UBSan con `GTOPT_STABILITY_BUILD_FUZZERS=ON`, corpus repetido en ctest (`-L fuzz`) |

## 11. Pendiente

- Interfaz de registro de modelos e índices tipados en la firma de
  dispositivo (§8, requiere OK).
- Nivel 2 en Python (`gtopt_stability_check_input` y `_output`) sobre la
  infraestructura de `gtopt_shared`, cuando esté publicada.
- Fuzzing del CLI (argumentos) y de los eventos: falta; los cargadores
  de casos ya tienen arneses (§10). No hay importador `.dyr` en C++
  (solo los guiones de `tools/tds_bench`), así que no hay nada que
  fuzzear ahí.
- Parquet, spdlog, señales, estado vivo y WorkPool (tabla §10).
