[English](stability-env.md) | Español

# StabilityEnv: simulador reutilizable para el oráculo de estabilidad

Nota de diseño (paso 8 / M7), diciembre de 2026. **Revisión 2**, con
las observaciones del coordinador: márgenes y sensibilidades,
determinismo, identidad por uid, conjunto de archivos, `PluginLoader`,
códigos de error, parada temprana y memoria medida. Nada implementado
todavía; el código espera al paso 6.

## 1. Objetivo

Hoy `Simulation::build` arma todo (flujo de carga, dispositivos,
patrón del Jacobiano, LU simbólica, estado inicial) y `run` integra una
sola vez: los dispositivos guardan sus modos, así que cada corrida es un
`build` nuevo. Para el oráculo (gtopt pregunta "¿este despacho es
estable ante estas contingencias, y con qué margen?" muchas veces por
bloque) eso repite el trabajo caro que no cambia entre consultas.

El oráculo existe para producir cortes de SDDP / UC (#953: duales de la
parte convexa y cortes de factibilidad desde la simulación). Por eso el
resultado son **márgenes con signo y, opcionalmente, sus gradientes**
respecto de las entradas del despacho, no un booleano (§3).

`StabilityEnv` separa lo que depende de la **topología** (se arma una
vez) de lo que depende del **punto de operación** y del **evento** (se
cambia con mutadores baratos), y corre en modo oráculo: sin trayectoria,
solo márgenes.

## 2. Vida útil

```cpp
class StabilityEnv {
public:
  // ruta en proceso (misma biblioteca, mismo namespace): structs ya
  // leídos y combinados por uid, sin ida y vuelta por JSON
  static std::expected<std::unique_ptr<StabilityEnv>, EnvError>
  build(const NetworkCase&, const DynamicSystem&, const EnvOptions&);
  // ruta por archivos: el conjunto de archivos del caso, combinado con
  // gtopt::merge_by_uid (regla de casos multi-archivo)
  static std::expected<std::unique_ptr<StabilityEnv>, EnvError>
  build(std::span<const std::filesystem::path> files, const EnvOptions&);

  // identidad: uid -> índice, resuelto una vez tras build
  [[nodiscard]] std::optional<GenIdx> lookup_generator(Uid) const;
  // (ídem barra, rama, demanda)

  // punto de operación (por bloque): por índice y en bloque
  void set_generators(std::span<const GenIdx>, std::span<const double> p,
                      std::span<const double> q,
                      std::span<const std::uint8_t> in_service);
  void set_demands(/* ídem */);
  void set_bus_voltages(std::span<const BusIdx>,
                        std::span<const std::complex<double>> v);
  void set_branch_status(std::span<const BranchIdx>,
                         std::span<const std::uint8_t> in_service);
  std::expected<InitReport, EnvError> initialize();  // determinista (§2.1)

  // contingencias sobre el mismo punto
  [[nodiscard]] SnapshotHandle snapshot();           // varias ranuras
  void restore(SnapshotHandle);
  void release(SnapshotHandle);
  std::expected<OracleResult, EnvError>
  solve(std::span<const Contingency> list, const OracleOptions&);
};
```

`EnvError` lleva el mismo código que el enum C de §6 más el mensaje.

- **build** (por topología): `DaeProblem::finalize` (patrón grabado),
  orden y análisis simbólico de la LU builtin, admitancias de rama y
  Y-bus (`acpf::branch_blocks`, paso 6), constantes ZIP, bancos de
  frecuencia de barra, relés. Un cambio de estado de servicio **no**
  rehace el patrón: los elementos fuera de servicio quedan en el patrón
  con valores nulos (lo que ya hace `TopologyManager`), así que el
  simbólico sobrevive.
- **set_\*** (por punto de operación): escriben los datos del punto,
  por índice y en bloque (un punto del SEN son miles de valores: una
  llamada por arreglo, no una por elemento). Los índices son un detalle
  privado del env; gtopt y el proyector reducido → completo trabajan con
  uid y los traducen con `lookup` una sola vez, tras crear el env.
- **initialize()**: flujo de carga (gtopt acpf) e inicialización de los
  dispositivos, siempre desde el punto recibido (§2.1); repara solo si
  el punto no cumple y reporta ΔV en `InitReport`.
- **snapshot / restore** (por contingencia): `SnapshotHandle` con
  varias ranuras en C++ (p. ej. el punto base y el punto perturbado de
  un gradiente); la tabla C expone una sola. Copia de `z0`, de los modos
  discretos de cada dispositivo (limitadores, raíces, ventanas de los
  relés), de los estados de servicio y de los bancos de eventos. Un
  `restore` deja el env exactamente como tras `initialize()`;
  requisito: `DaeDevice` gana `save_modes(std::span<std::byte>)` /
  `load_modes(...)` (tamaño fijo por dispositivo, declarado en
  `declare`), sin asignación dinámica.
- **solve**: por cada contingencia, `restore`, aplica los eventos,
  integra hasta `t_end` o hasta que el veredicto queda fijo (§3.2), y
  acumula márgenes. No reconstruye nada.

### 2.1 Determinismo

SDDP tiene que ser reproducible, así que el resultado no puede depender
de qué consultas vio antes el env que el pool entregó a la tarea:

- `initialize()` parte **siempre** del V del punto de operación
  recibido, o de un arranque plano fijo si el punto no trae V; nunca del
  estado que dejó la consulta anterior. Se reutiliza solo lo que no
  depende del punto: patrón, orden y simbólico de la LU, admitancias por
  topología.
- Sin estado oculto entre consultas: los contadores de reutilización
  del Jacobiano, el paso sugerido y el orden de BDF se reinician en
  `initialize()` y en `restore`.
- Prueba: el mismo (punto, contingencia) en dos envs con historias
  distintas (uno nuevo, otro tras diez consultas con otros puntos y
  estados de servicio) da resultados **idénticos bit a bit**: márgenes,
  gradientes y estadísticas.

## 3. Modo oráculo: márgenes, no trayectoria

`OracleOptions { bool trajectory = false; Criteria criteria;
EarlyStop stop; Gradients gradients; }`. Con `trajectory = false` no hay
`Trajectory`, ni salida proyectada a la grilla, ni CSV; todo se acumula
en `on_step_accepted` (gancho de f7a1609).

### 3.1 Resultado

Cada criterio da un **margen con signo** (positivo = cumple, negativo
= viola), en la unidad del criterio, frente a su umbral de `Criteria`:

| Margen | Unidad | Definición | Umbral por omisión |
|---|---|---|---|
| separación angular | rad | umbral − máx_t (máx δ_i − mín δ_i), δ respecto del centro de inercia de la isla | π rad |
| nadir de frecuencia | Hz | mín_t f_isla − umbral | 48.8 Hz (sistema de 50 Hz; 58.8 Hz en 60 Hz) |
| RoCoF | Hz/s | umbral − máx_t \|df/dt\| (ventana del medidor de la barra) | 2 Hz/s |
| tensión | p.u. | mín sobre barras vigiladas de (\|V\| − umbral), tras el despeje y la ventana de recuperación | 0.8 p.u. |
| tiempo crítico de despeje (opcional) | s | CCT − tiempo de despeje, por bisección sobre el despeje | apagado |

```cpp
struct Margin {
  double value;               // con signo, en la unidad del criterio
  int contingency;            // la que lo fija (índice en la lista)
  std::array<Uid, 2> where;   // par de máquinas / barra / isla
  double t;                   // instante en que se alcanza [s]
};
struct OracleResult {
  bool stable;                // todos los márgenes >= 0
  Margin angle, nadir, rocof, voltage;
  std::optional<Margin> cct;
  // con Gradients::on: d margen / d p_g [unidad / p.u.] y
  // d margen / d estado_g (fuera menos en servicio), un valor por
  // generador de la lista de gradientes
  std::vector<double> d_angle_dp, d_nadir_dp, d_rocof_dp, d_voltage_dp;
  std::vector<double> d_angle_dst, d_nadir_dst, d_rocof_dst, d_voltage_dst;
  Metrics m;    // MW desconectados (EDAC), generación disparada [MW]
  RunStats s;   // pasos, Newton, LU, numeric_bytes, symbolic_bytes
};
```

Sobre una lista de contingencias, `solve` devuelve el mínimo de cada
margen con la contingencia y los elementos que lo fijan: los cortes de
SDDP / UC necesitan la restricción activa, no solo el veredicto.

**Gradientes** (`Gradients { bool on = false; double dp = 1e-3;
std::vector<GenIdx> gens; }`, apagado por omisión para que el caso
común siga barato). Primera versión: diferencias finitas sobre el env
(snapshot del punto, perturbar p_g en dp [p.u.], `initialize` +
`solve` de la contingencia activa, `restore`); el estado de servicio,
como diferencia entre fuera y en servicio. Restringido a los
generadores pedidos (por omisión, los de la isla de la contingencia
activa con modelo dinámico). Después, sensibilidades de trayectoria
(una solución adjunta por margen, reutilizando las LU del paso).

### 3.2 Parada temprana

`EarlyStop` (opciones con valores por omisión):

- `angle_spread = π` [rad]: por encima, pérdida de sincronismo; el
  margen angular ya es negativo y no se recupera;
- `frequency_band = 0.2` [Hz] y `damping_window = 2.0` [s]: la
  frecuencia de cada isla queda dentro de la banda alrededor de su
  valor final y la envolvente de la separación angular decrece durante
  una ventana completa;
- `min_time` = el último evento programado + `damping_window`.

La parada temprana **no puede cambiar el veredicto ni los márgenes**
respecto de una corrida completa: corta la cola después de que todos
los márgenes quedaron fijos. Prueba: Kundur EDAC, IEEE 39 UFLS y
WECC 179 con y sin parada temprana dan el mismo `stable` y los mismos
márgenes (el de tensión, dentro de la tolerancia de la salida).

## 4. Memoria por workspace

Con n incógnitas y nnz no ceros del Jacobiano:

| Bloque | Tamaño | Compartible entre workers |
|---|---|---|
| patrón CSC, orden, simbólico LU | 4·nnz + 8·n + simbólico | sí (solo lectura tras build) |
| valores del Jacobiano + factores LU | 8·nnz + 12·nnz(L+U) | no |
| historia del integrador (BDF orden ≤ 5) | 8·7·n | no |
| z, z', residuo, temporales de Newton | 8·6·n | no |
| modos de dispositivos + snapshots | ranuras × Σ modos (pequeño) | no |
| datos del caso y parámetros | O(elementos) | sí |

**SEN medido** (3 932 barras, falla de 1.5 s, BDF y trapecio,
línea `sizes:` de `gtopt_dyn`): 8 481 incógnitas, nnz del Jacobiano
54 067, nnz(L+U) de la LU builtin 62 188 (relleno 1.15×). Parte
numérica por workspace:

| Bloque | Bytes |
|---|---|
| valores del Jacobiano y copia de dφ/dz (2 × 8 × 54 067) | 0.87 MB |
| factores LU (12 × 62 188) | 0.75 MB |
| historia de BDF (8 × 7 × 8 481) | 0.47 MB |
| z, z', residuo, temporales (8 × 6 × 8 481) | 0.41 MB |
| **total** | **≈ 2.5 MB** |

Es decir, menos que las dos estimaciones previas (10–20 MB de la
revisión 1, 4–7 MB del coordinador). El proceso completo (biblioteca,
datos del caso, una corrida) ocupa 61–62 MB de RSS máximo; la parte
compartida (patrón, simbólico, datos) se paga una vez. `RunStats`
llevará `numeric_bytes` y `symbolic_bytes` (de `fill_nnz()` de la LU
builtin) para que el pool decida cuántos envs mantener tibios.

## 5. Modelo de hilos

- **Un env por worker**, nunca compartido entre hilos mientras resuelve.
  Lo compartido es inmutable (patrón, simbólico, datos del caso), con
  `std::shared_ptr<const TopologyData>`.
- Los envs se reutilizan como los entornos de CPLEX, sin que eso afecte
  el resultado (§2.1): un `ResourcePool<Env>` (a generalizar en gtopt
  desde el pool de entornos de solver; objetivo de mantener tibios =
  núcleos físicos, crece a demanda y **nunca bloquea**) da un env por
  tarea.
- La tarea típica es (bloque, lista de contingencias): `set_*` +
  `initialize()` una vez, y `solve` sobre la lista.
- Las tareas corren en `AdaptiveWorkPool` de gtopt (el mismo de los
  validadores y del chequeo AC); sin pools ad hoc.

## 6. Plugin oráculo: tabla de operaciones C

gtopt carga el oráculo como plugin (`libgtopt_oracle_stability.so`, en
el directorio de plugins de gtopt bajo `~/opt/gtopt`) con el **único
`PluginLoader<Kind>` previsto para libgtopt_core**, no con una copia
del cargador de `sparse_lu_backend`: mismas reglas de cerrado por
defecto (solo el árbol propio de gtopt, verificación de identidad,
`--allow-external-plugins` explícito). La tabla sigue el patrón de
`sparse_lu_backend.hpp`: un `extern "C"` que devuelve una tabla
versionada, sin estado global, ningún punto de entrada lanza
excepciones.

```c
#define GTOPT_ORACLE_ABI 1

typedef enum gtopt_oracle_status {  /* estable en la ABI, documentado */
  GTOPT_ORACLE_OK = 0,
  GTOPT_ORACLE_E_ABI = 1,           /* versión de tabla distinta */
  GTOPT_ORACLE_E_INPUT = 2,         /* caso ilegible o inválido */
  GTOPT_ORACLE_E_LOOKUP = 3,        /* uid inexistente */
  GTOPT_ORACLE_E_INDEX = 4,         /* índice fuera de rango */
  GTOPT_ORACLE_E_LOAD_FLOW = 5,     /* el punto no se repara */
  GTOPT_ORACLE_E_INIT = 6,          /* inicialización de dispositivos */
  GTOPT_ORACLE_E_SOLVE = 7,         /* el integrador no avanza */
  GTOPT_ORACLE_E_STATE = 8,         /* llamada fuera de orden */
  GTOPT_ORACLE_E_MEMORY = 9,
  GTOPT_ORACLE_E_INTERNAL = 10
} gtopt_oracle_status;

typedef enum gtopt_oracle_kind {
  GTOPT_ORACLE_BUS = 0, GTOPT_ORACLE_GENERATOR = 1,
  GTOPT_ORACLE_DEMAND = 2, GTOPT_ORACLE_BRANCH = 3
} gtopt_oracle_kind;

typedef struct gtopt_oracle_margin {
  double value;             /* con signo, unidad del criterio */
  int32_t contingency;      /* índice en la lista de solve; -1 si no aplica */
  int64_t uid_a, uid_b;     /* máquinas / barra / isla que lo fijan */
  double t;                 /* [s] */
} gtopt_oracle_margin;

typedef struct gtopt_oracle_result {
  int32_t stable;
  gtopt_oracle_margin angle;    /* [rad] */
  gtopt_oracle_margin nadir;    /* [Hz] */
  gtopt_oracle_margin rocof;    /* [Hz/s] */
  gtopt_oracle_margin voltage;  /* [p.u.] */
  int32_t has_cct;
  gtopt_oracle_margin cct;      /* [s] */
  /* gradientes: arreglos del llamador de largo n_grad (NULL = no
     pedidos), en el orden de set_gradient_generators;
     d/dp en [unidad del margen / p.u.], d/dst = fuera − en servicio */
  size_t n_grad;
  double* d_angle_dp;  double* d_nadir_dp;
  double* d_rocof_dp;  double* d_voltage_dp;
  double* d_angle_dst; double* d_nadir_dst;
  double* d_rocof_dst; double* d_voltage_dst;
  double shed_mw, tripped_mw;   /* [MW] */
  int64_t steps, newton, factorizations;
  uint64_t numeric_bytes;
} gtopt_oracle_result;

typedef struct gtopt_oracle_ops {
  uint32_t abi;                 /* GTOPT_ORACLE_ABI */
  const char* name;             /* "stability" */
  const char* (*version)(void);
  /* conjunto de archivos del caso, combinados por uid */
  gtopt_oracle_status (*create)(const char* const* files, size_t n_files,
                                const gtopt_oracle_options* opts,
                                void** env, char* err, size_t err_len);
  void (*destroy)(void* env);
  size_t (*workspace_bytes)(const void* env);
  /* uid -> índice, una vez tras create */
  gtopt_oracle_status (*lookup)(const void* env, gtopt_oracle_kind kind,
                                int64_t uid, int32_t* index);
  /* punto de operación, en bloque, p.u. del sistema */
  gtopt_oracle_status (*set_generators)(void* env, const int32_t* idx,
                                        const double* p, const double* q,
                                        const int32_t* in_service, size_t n);
  gtopt_oracle_status (*set_demands)(void* env, const int32_t* idx,
                                     const double* p, const double* q,
                                     const int32_t* in_service, size_t n);
  gtopt_oracle_status (*set_bus_voltages)(void* env, const int32_t* idx,
                                          const double* vr, const double* vi,
                                          size_t n);
  gtopt_oracle_status (*set_branch_status)(void* env, const int32_t* idx,
                                           const int32_t* in_service,
                                           size_t n);
  gtopt_oracle_status (*set_gradient_generators)(void* env,
                                                 const int32_t* idx,
                                                 size_t n);
  gtopt_oracle_status (*initialize)(void* env, char* err, size_t err_len);
  /* una ranura en C (el C++ tiene handles) */
  gtopt_oracle_status (*snapshot)(void* env);
  gtopt_oracle_status (*restore)(void* env);
  gtopt_oracle_status (*solve)(void* env,
                               const gtopt_oracle_contingency* list,
                               size_t n_contingencies,
                               const gtopt_oracle_solve_options* opts,
                               gtopt_oracle_result* out,
                               char* err, size_t err_len);
} gtopt_oracle_ops;

const gtopt_oracle_ops* gtopt_oracle_stability_v1(void);
```

`gtopt_oracle_options`, `gtopt_oracle_solve_options` (criterios,
parada temprana, gradientes) y `gtopt_oracle_contingency` (lista de
eventos) son structs C planos con la unidad documentada en cada campo;
los arreglos del resultado los pone el llamador, el plugin no entrega
memoria propia.

En proceso (misma biblioteca), gtopt usa directamente
`StabilityEnv::build(const NetworkCase&, const DynamicSystem&, ...)`
con los structs ya combinados: sin JSON ni tabla C.

## 7. Palancas de rendimiento (por orden)

Ordenadas por fracción medida × facilidad (benchmarks de
`docs/benchmarks/tds-timing.md`):

1. **Salida proyectada barata** (55–70 % del tiempo de BDF): apagada en
   modo oráculo (§3). Fuera de él, proyectar solo en los puntos de
   salida, con la LU ya factorizada y la derivada consistente, sin
   Newton adicional cuando el residuo algebraico interpolado ya cumple.
2. **Parada de Newton por tasa en el trapecio** (3.7–4.6 iteraciones
   por paso en falla; −35 a −40 % estimado): criterio por tasa de
   contracción (estimar ρ con dos correcciones y parar cuando
   ρ/(1 − ρ)·‖Δ‖ < tol) y conservar el iterado como predictor del paso
   siguiente.
3. **Admitancias y constantes ZIP en caché por topología** (residuo de
   red y cargas 26–39 %; −15 a −25 % estimado): `NetworkDae` sobre
   `acpf::branch_blocks` con los bloques 2×2 por rama precalculados y
   recalculados solo al cambiar el estado de servicio (paso 6).

## 8. Pruebas previstas

- `restore` + `solve` repetido da resultados idénticos bit a bit a un
  `build` + `run` nuevo, para cada contingencia de Kundur EDAC e IEEE 39
  UFLS.
- Determinismo (§2.1): el mismo (punto, contingencia) en dos envs con
  historias distintas, bit a bit.
- Modo oráculo frente a modo trayectoria: los mismos márgenes (nadir,
  separación angular, MW desconectados) dentro de la tolerancia de la
  salida.
- Parada temprana (§3.2): el mismo veredicto y los mismos márgenes que
  la corrida completa.
- Gradientes por diferencias finitas: frente a una diferencia centrada
  con un paso menor (signo y dos cifras); en Kundur EDAC, el margen de
  nadir crece al bajar el despacho de la máquina que sale.
- `lookup` de un uid inexistente, índices fuera de rango y llamadas
  fuera de orden devuelven su código del enum, sin abortar.
- Workers concurrentes (TSan) sobre un mismo `TopologyData`.
- La tabla C: un cliente C mínimo carga el plugin por `PluginLoader`,
  crea desde un conjunto de archivos, resuelve y destruye; una ABI
  distinta se rechaza con `GTOPT_ORACLE_E_ABI`.

## 9. Estado de la implementación (pasos 7, 8, 8b y 8c)

Hecho (`include/gtopt_stability/stability_env.hpp`,
`case_files.hpp`):

- `StabilityEnv::build(NetworkCase, DynamicSystem)`, `lookup_*`,
  los cuatro setters en bloque (p.u. del sistema; una unidad fuera de
  servicio entra al flujo con 0 y se dispara en t = 0), `initialize()`
  determinista, `snapshot` / `restore` / `release` con N ranuras,
  `EnvStatus` con los códigos de la tabla C (§6), `solve` en modo
  oráculo con los márgenes de §3.1 (unidades en `Margin::unit`) y la
  parada temprana de §3.2 (no cambia veredicto ni márgenes: prueba).
- `Simulation::reset()`: deshace la conmutación de los eventos y
  recalcula el punto inicial igual que `build`; la corrida siguiente es
  idéntica bit a bit (prueba sobre todos los casos incluidos).
- Re-vinculación (paso 8b): `Simulation::rebind(nc)` lleva un punto
  nuevo al DAE ya construido: el flujo de carga del punto, la potencia
  de flujo de cada dispositivo (máquinas, convertidores, SVC, cargas,
  inyecciones fijas), las tensiones de las fuentes ideales y el estado
  de las ramas, y el punto inicial.  No reconstruye nada: dispositivos,
  patrón del jacobiano (contiene todas las ramas: un cambio de estado
  cambia valores, no el patrón) y análisis simbólico del LU (un
  `sparse_lu::SymbolicCache` de la simulación) se conservan.  Otro
  sistema (elementos, extremos, parámetros de línea, barras slack, una
  carga o inyección que aparece o desaparece, un CIM5 dimensionado por P
  con otra P, un SVC con P ≠ 0) se rechaza antes de cambiar nada y el
  entorno reconstruye (`InitReport::rebound` / `rebind_refusal`).
  `EnvOptions::rebind = false` conserva la reconstrucción por punto.
  Pruebas: punto re-vinculado = construcción nueva, bit a bit, en los 15
  casos incluidos (y de vuelta al punto original); estado de rama;
  rechazos sin efecto; entorno con y sin re-vinculación iguales.
- Asignaciones por punto tras el calentamiento (operator new contador):
  el lado DAE de `rebind` (rebind − flujo de carga) y `reset` asignan
  0 veces; el resto es el flujo de carga de gtopt (`acpf`, 310
  asignaciones / 24 kB en Kundur), pendiente de un espacio de trabajo
  reutilizable en libgtopt_core (fase 2; la prueba se endurece entonces
  a `rebind` completo).
- Varios entornos en paralelo: `StabilityEnvPool` = `ResourcePool` de
  gtopt (`make_env_pool`).
- Conjunto de archivos del caso (paso 7): `--case` / `--dyn` /
  `--gtopt-case` repetibles, unidos con `gtopt::merge_by_uid` (la regla
  de `gtopt --dump-case`, el fixture compartido de gtopt corre aquí).

`initialize()` por punto, re-vincular vs reconstruir (RelWithDebInfo,
8 puntos con la demanda escalada 0,98–1,02):

| Caso | Re-vincular | Reconstruir | Asignaciones / punto | RSS |
|------|-------------|-------------|----------------------|-----|
| IEEE 39 | 0,24 ms | 0,43 ms | 927 vs 1943 (0,12 vs 0,34 MB) | sin cambio |
| WECC 240 | 31,3 ms | 33,1 ms | 26 237 vs 33 959 (4,3 vs 6,8 MB) | sin cambio |
| SEN (cenp8) | 215 ms | 239 ms | 397 427 vs 446 042 (51 vs 70 MB) | +3 MB una vez |

Ambos caminos ejecutan el flujo de carga (gtopt `acpf`) y el punto
inicial; la re-vinculación ahorra la construcción del DAE: −45 % en
IEEE 39, −5 % en WECC 240 y −10 % en SEN, donde el resto domina.

Paso 8c, el arranque del flujo de carga (`EnvOptions::load_flow_start`):

- `reference` (por omisión): todo punto arranca de la referencia fija
  del entorno, las tensiones convergidas del primer punto y la
  tolerancia que éstas cumplieron (`LoadFlowReference`, calculada una
  vez en `build`; el primer punto se vuelve a resolver desde ella).  Un
  objetivo que la referencia no alcanzó (SEN: 1e-12 fuera de alcance,
  1e-10 cumplido) no se reintenta en cada punto.  Contrato: N puntos en
  un entorno = N entornos nuevos con la misma referencia
  (`EnvOptions::load_flow_reference`), bit a bit, sea re-vinculando o
  reconstruyendo; el orden de los puntos no importa (prueba barajada).
- `cold`: el arranque propio de la construcción (= un entorno nuevo en
  el punto, el comportamiento del paso 8b).
- `previous`: las tensiones del punto anterior (opcional; el resultado
  depende del orden, y en SEN y WECC 240 es más lento: 206 y 274
  iteraciones de Newton por punto).
- Sin punto de operación (sin `vm` / `va_deg`) y con desfases de grupo
  de conexión (≥ 15°, Yd 30°/150°) el flujo arranca del arranque
  desfasado, nunca del plano que se sabe que diverge (SEN).  Con el
  punto de operación de gtopt (`vm` / `va`) arranca de él; las barras
  que no lo traen (añadidas o fusionadas) toman la consigna (o 1 p.u.)
  y el ángulo de la barra vecina más cercana que sí lo trae.
- El valor inicial de un estado no-windup fuera de sus límites sólo por
  redondeo (p. ej. una válvula en 0 calculada −9e-16) queda en el
  límite (tolerancia relativa 1e-9); más allá sigue siendo error.

`initialize()` por punto (mismos 8 puntos):

| Caso | Re-vincular (referencia) | Reconstruir (referencia) | Reconstruir en frío (paso 8) | Re-vincular / frío |
|------|------|------|------|------|
| IEEE 39 | 0,19 ms | 0,32 ms | 0,33 ms | 59 % |
| WECC 240 | 2,68 ms | 4,12 ms | 27,6 ms | 9,7 % |
| SEN (cenp8) | 18,3 ms | 37,8 ms | 174,9 ms | 10,4 % |

Desglose de un punto re-vinculado en SEN: antes (frío) 159 ms = flujo
de carga 157 ms (5 resoluciones de `acpf`, 111 iteraciones: el objetivo
1e-12 inalcanzable se intenta desde cada arranque antes de aceptar
1e-10) + punto inicial 0,54 ms + resto 2,2 ms; ahora (referencia)
16,6 ms = flujo 15,3 ms (1 resolución, 5 iteraciones) + 0,52 ms +
0,75 ms.  Asignaciones por punto en SEN: 84 437 (antes 397 427).  Lo
que queda es `acpf` (factorización LU 28 %, Newton 26 %, sincos 11 %),
trabajo de libgtopt_core.

Por qué el SEN no alcanza 1e-12 (diagnóstico, `LoadFlowPoint::
mismatch_bus`, que el aviso `lf.tolerance` de `--check` ahora nombra):
el mayor desbalance queda en «PFV ANDES SOLAR IV 33kV B1», detrás de
un transformador de r = 0, x = 1e-3 p.u.; el caso tiene 538 ramas con
|z| en [1e-4, 1e-3) y 866 en [1e-3, 1e-2), ninguna bajo 1e-9 (|z|
mínimo 1e-4).  Con admitancias de 1e3–1e4 p.u. el redondeo de las
inyecciones (≈ eps·|y|·grado) deja el desbalance en 1e-11: es un piso
de precisión, no de convergencia.  Fusionando las barras unidas por
|z| < 6e-4 (448 barras) el flujo cumple 1e-12 en una resolución (22
iteraciones; < 1e-3: 533 barras, 10 iteraciones); con < 1e-4 o < 3e-4
no.  La fusión de enlaces X≈0 de gtopt (`ac_check_tie_mode = merge`,
tanda16) usa |z| < 1e-9 y no toca ninguna rama de este SEN: tras
subir el lock, la tolerancia de referencia del SEN sigue en 1e-10,
salvo que un umbral de fusión de ~6e-4 resulte físicamente aceptable
(funde transformadores reales; no se propone por omisión).

Pendiente: los gradientes, el plugin C (§6).
