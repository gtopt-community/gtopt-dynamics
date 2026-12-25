English | [Español](stability-env.es.md)

# StabilityEnv: reusable simulator for the stability oracle

Design note (step 8 / M7), December 2026. **Revision 2**, with the
coordinator's comments: margins and sensitivities, determinism, identity
by uid, file set, `PluginLoader`, error codes, early stopping and
measured memory. Nothing implemented yet; the code waits for step 6.

## 1. Goal

Today `Simulation::build` assembles everything (power flow, devices,
Jacobian pattern, symbolic LU, initial state) and `run` integrates only
once: the devices keep their modes, so each run is a new `build`. For
the oracle (gtopt asks "is this dispatch stable under these
contingencies, and with what margin?" many times per block) that
repeats the expensive work that does not change between queries.

The oracle exists to produce SDDP / UC cuts (duals of the convex
part and feasibility cuts from the simulation). That is why the result
is **signed margins and, optionally, their gradients** with respect to
the dispatch inputs, not a boolean (§3).

`StabilityEnv` separates what depends on the **topology** (assembled
once) from what depends on the **operating point** and the **event**
(changed with cheap mutators), and runs in oracle mode: no trajectory,
only margins.

## 2. Lifetime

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
  // el punto completo, para consultas repetidas
  std::expected<void, EnvError> set_operating_point(const OperatingPoint&);
  std::expected<InitReport, EnvError> initialize();  // determinista (§2.1)

  // contingencias sobre el mismo punto
  [[nodiscard]] SnapshotHandle snapshot();           // varias ranuras
  void restore(SnapshotHandle);
  void release(SnapshotHandle);
  std::expected<OracleResult, EnvError>
  solve(std::span<const Contingency> list, const OracleOptions&);
};
```

`EnvError` carries the same code as the C enum of §6 plus the message.

- **build** (por topología): `DaeProblem::finalize` (patrón grabado),
  orden y análisis simbólico de la LU gtopt-lu, admitancias de rama y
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
  Una unidad con `in_service = 0` queda como `active = false` en el caso
  del punto (`point_case`) y sigue el único camino de
  `out_of_service.hpp`, el mismo de la CLI con `active: false` en la red:
  sale del flujo de carga (P = Q = 0, sin `v_set`, su barra pasa a PQ si
  nadie más la sostiene) y la simulación dispara su máquina en t = 0
  (`Simulation::build` / `rebind`).  Un caso con `active: false` arranca
  el env con esa unidad fuera de servicio.
- **What a point keeps.**  The four partial setters change the elements
  they list and nothing else: an element that is not listed keeps the
  value of the previous query, and so does the service state when
  `in_service` is empty (C: NULL).  A caller that means zero says zero.
  `set_operating_point` takes every vector whole (a missing or non-finite
  value is an input error, and nothing changes), so nothing of the
  previous query survives; without `bus_v` the point has no voltages.  A C
  host gets the same by listing every element, with `in_service`, at every
  point.  P = 0 with `in_service = 1` is a synchronised unit (inertia,
  voltage control, governor); with `in_service = 0` it is off.  They are
  two systems and can have opposite verdicts: the env never infers one
  from the other.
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

### 2.1 Determinism

SDDP has to be reproducible, so the result cannot depend on which
queries the env that the pool handed to the task saw before:

- `initialize()` **always** starts from the V of the received operating
  point, or from a fixed flat start if the point carries no V; never
  from the state left by the previous query. Only what does not depend
  on the point is reused: pattern, ordering and symbolic analysis of the
  LU, admittances per topology.
- No hidden state between queries: the Jacobian reuse counters, the
  suggested step and the BDF order are reset in `initialize()` and in
  `restore`.
- Test: the same (point, contingency) on two envs with different
  histories (one new, the other after ten queries with other points and
  in-service statuses) gives **bit-for-bit identical** results: margins,
  gradients and statistics.

## 3. Oracle mode: margins, not trajectory

`OracleOptions { bool trajectory = false; Criteria criteria;
EarlyStop stop; Gradients gradients; }`. With `trajectory = false` there
is no `Trajectory`, no output projected onto the grid, and no CSV;
everything is accumulated in `on_step_accepted` (hook from f7a1609).

### 3.1 Result

Each criterion gives a **signed margin** (positive = complies, negative
= violates), in the criterion's unit, against its threshold in
`Criteria`:

| Margin | Unit | Definition | Default threshold |
|---|---|---|---|
| angle spread | rad | threshold − max_t (max δ_i − min δ_i), δ relative to the island's center of inertia | π rad |
| frequency nadir | Hz | min_t f_island − threshold | 48.8 Hz (50 Hz system; 58.8 Hz at 60 Hz) |
| RoCoF | Hz/s | threshold − max_t \|df/dt\| (bus meter window) | 2 Hz/s |
| voltage | p.u. | min over monitored buses of (\|V\| − threshold), after clearing and the recovery window | 0.8 p.u. |
| critical clearing time (optional) | s | CCT − clearing time, by bisection over the clearing | off |

```cpp
struct Margin {
  double value;               // con signo, en la unidad del criterio
  int contingency;            // la que lo fija (índice en la lista)
  std::array<Uid, 2> where;   // par de máquinas / barra / isla
  double t;                   // instante en que se alcanza [s]
  Verdict verdict;            // pass | fail | not_evaluated
};
struct OracleResult {
  bool stable;                // todos los criterios medidos y >= 0
  Verdict verdict;            // de todos los márgenes juntos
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

Over a list of contingencies, `solve` returns the minimum of each
margin with the contingency and the elements that fix it: SDDP / UC
cuts need the active constraint, not just the verdict.

**Not evaluated.**  A criterion that a run did not measure is
`Verdict::not_evaluated` (its margin stays infinite) and never counts as
met: `stable` is true only when every criterion of every contingency was
measured and met.  It happens when the horizon ends before the last
event + `voltage_recovery_s` (voltage), or when no energised island has a
synchronous machine (angle, nadir, RoCoF).  With no violation, the cause
is `not_evaluated` and `OracleResult::not_evaluated` names the
contingency and the criterion.  A run that ends at a loss of synchronism
or a collapse may leave the later criteria unmeasured too; the cause is
then the violation.  A run that reaches its work limit
(`OracleOptions::work`: it chatters or its step collapses) is not
evaluated either: it does not end the solve, `stats.work_limits` counts
it and `not_evaluated->reason` names the device and the instant.  A CCT
search with such a trial has no CCT, and a perturbed run of that kind
gives a NaN gradient.  An event at or after `t_end` is an `E_INPUT` error.

**Colapso de tensión.**  Una contingencia cuya corrida termina sin
solución algebraica cerca de la trayectoria (`Simulation::last_collapse`,
docs/solvers-dae.md, "Quiebres de phi y colapso de tensión") no es un
error `E_SOLVE` sino un resultado inseguro: los márgenes hasta el
colapso, el de tensión el de una barra colapsada (|V| = 0, es decir
−umbral) en la barra y el instante del colapso, `stable = false` y
`OracleStats::collapses` cuenta esas corridas.  En la búsqueda del CCT
un ensayo que colapsa cuenta como inestable.

**Causa de la inseguridad.**  `OracleResult::cause` (`InsecureCause`)
dice por qué un resultado es inseguro, el primero que se cumpla en este
orden: `voltage_collapse` (un colapso termina su corrida),
`loss_of_synchronism` (margen angular < 0), `voltage`,
`frequency_nadir`, `rocof`, `cct`, `not_evaluated`; `none` si es
estable.  Una corrida
sin solución algebraica no es siempre un colapso del sistema: si la
barra de |V| mínimo es el borne de un convertidor (REGC_A/B/C,
REGFM_A1/B1, dVOC, VSC-HVDC) con |V| < 1e-3 p.u., la causa es
`ibr_terminal_zero` (el convertidor lleva su propia barra a cero: una
falla del modelo o de sus datos, `CollapseInfo::device` lo nombra); si
esa barra quedó fuera de la isla principal (el grupo de barras más
grande acopladas por dφ/dz en el punto), `islanded_bus`.  Con un colapso,
`OracleResult::collapse` (`CollapseInfo`) da la contingencia de menor
índice que colapsó, el instante, la barra de la fila peor con su |V| y
la barra de |V| mínimo; `stats.collapses` las cuenta todas.  Así un
corte de gtopt distingue un colapso de tensión (ningún despacho cercano
tiene trayectoria: el margen de tensión −umbral es una cota, no una
distancia) de una pérdida de sincronismo (margen angular con signo y
gradiente).

**Gradientes** (`Gradients { bool on = false; double dp = 1e-3;
std::vector<GenIdx> gens; }`, apagado por omisión para que el caso
común siga barato). Primera versión: diferencias finitas sobre el env
(snapshot del punto, perturbar p_g en dp [p.u.], `initialize` +
`solve` de la contingencia activa, `restore`); el estado de servicio,
como diferencia entre fuera y en servicio. Restringido a los
generadores pedidos (por omisión, los de la isla de la contingencia
activa con modelo dinámico).  `Gradients::injection` / `state`
(`MarginMask`) eligen qué márgenes y qué derivadas se calculan; en la
tabla C, un arreglo NULL no se calcula.  El cociente arrastra un error de
(error del margen a `rtol`) / dp: con `rtol = 1e-4` y `dp = 1e-3` puede
superar al gradiente e invertir su signo; usar `rtol <= 1e-6`.  Después, sensibilidades de trayectoria
(una solución adjunta por margen, reutilizando las LU del paso).

### 3.2 Early stopping

`EarlyStop` (options with default values):

- `on = true`: a run ends when the angle spread of an island passes
  `angle_spread = π` [rad].  That is a loss of synchronism: the verdict is
  fixed (insecure); the margins are those up to that instant, so a full
  run's can be lower.  A run that keeps synchronism goes to `t_end` and
  its margins are those of a full run;
- `settled = false`: with `true` a run also ends when it looks settled:
  after the last scheduled event + `damping_window = 2.0` [s], with every
  island's frequency within `frequency_band = 0.2` [Hz] over the window,
  when the angle spread, the frequency drop and the lowest voltage decay
  between the two halves of the window and that decay, extrapolated,
  stays within the extreme each one already set.

`settled` is an approximation, off by default and not in the C table.
Measured on the trips of 138 units of WECC 240, one at a time (`t_end`
10 s, applied to recorded trajectories):

| Stop | Mean end [s] | Runs with a margin off by > 1e-3 |
|---|---|---|
| "the spread decreases over one window" (up to 2026-12) | 3.7 | 61 (and one insecure case called secure) |
| `settled`, window 2 s | 8.7 | 2 (0.029 at most) |
| `settled`, window 4 s | 9.5 | 0 |
| loss of synchronism only (default) | 9.7 | 0 |

The earlier rule overlooked the second swing: after the trip of unit 135
the spread is falling 2 s later and synchronism is lost at 7.8 s.

After a loss of synchronism only the verdict and its instant mean
something.  The angle margin is then whatever the run had reached when it
ended (just below 0 at the stop, hundreds of radians at a later
`t_end`), so neither its size nor its gradient is a distance to security:
do not put them in a cut.  WECC 240 with its load-shedding relays and the
trips of units 87 and 100 loses synchronism at 1.660 s for every `rtol`
from 1e-3 to 1e-7.

### 3.3 Only the verdict, and the order of the list

`OracleOptions::verdict_only`: a run ends at its first violated criterion
and the list at its first violated contingency.  `stable` and `verdict`
are those of the full solve; `OracleResult::complete` is then false and
the margins are upper bounds, not to be used in a cut.  With
`stop.settled` it extrapolates to the thresholds instead of the recorded
extremes.  It is an input error with `cct` or `gradients`.

`OracleOptions::order` is the order in which the contingencies run (a
permutation of the list).  A complete result does not depend on it; with
`verdict_only`, the critical contingency first makes an insecure point
cost one short run.  `critical_first(result.contingencies)` gives that
order from an earlier result (a nearby point, the previous iteration), by
`ContingencyResult::severity`: the smallest margin over its criterion's
scale.  `OracleResult::contingencies` has the margins, verdict and cause
of every contingency.

## 4. Memory per workspace

With n unknowns and nnz Jacobian nonzeros:

| Block | Size | Shareable between workers |
|---|---|---|
| CSC pattern, ordering, symbolic LU | 4·nnz + 8·n + symbolic | yes (read-only after build) |
| Jacobian values + LU factors | 8·nnz + 12·nnz(L+U) | no |
| integrator history (BDF order ≤ 5) | 8·7·n | no |
| z, z', residual, Newton temporaries | 8·6·n | no |
| device modes + snapshots | slots × Σ modes (small) | no |
| case data and parameters | O(elements) | yes |

**Measured SEN** (3 932 buses, 1.5 s fault, BDF and trapezoidal,
`sizes:` line of `gtopt_dyn`): 8 481 unknowns, Jacobian nnz
54 067, nnz(L+U) of gtopt-lu 62 188 (fill 1.15×). Numeric part
per workspace:

| Block | Bytes |
|---|---|
| Jacobian values and copy of dφ/dz (2 × 8 × 54 067) | 0.87 MB |
| LU factors (12 × 62 188) | 0.75 MB |
| BDF history (8 × 7 × 8 481) | 0.47 MB |
| z, z', residual, temporaries (8 × 6 × 8 481) | 0.41 MB |
| **total** | **≈ 2.5 MB** |

That is, less than the two previous estimates (10–20 MB from revision
1, 4–7 MB from the coordinator). The full process (library, case data,
one run) takes 61–62 MB of maximum RSS; the shared part (pattern,
symbolic, data) is paid once. `RunStats` will carry `numeric_bytes` and
`symbolic_bytes` (from `fill_nnz()` of the gtopt-lu) so that the pool
can decide how many envs to keep warm.

## 5. Threading model

- **One env per worker**, never shared between threads while solving.
  What is shared is immutable (pattern, symbolic, case data), with
  `std::shared_ptr<const TopologyData>`.
- Envs are reused like CPLEX environments, without that affecting the
  result (§2.1): a `ResourcePool<Env>` (to be generalized in gtopt from
  the solver environment pool; keep-warm target = physical cores, grows
  on demand and **never blocks**) gives one env per task.
- The typical task is (block, contingency list): `set_*` +
  `initialize()` once, and `solve` over the list.
- Tasks run in gtopt's `AdaptiveWorkPool` (the same one used by the
  validators and the AC check); no ad hoc pools.

## 6. Oracle plugin: C operations table

gtopt loads the oracle as a plugin (`libgtopt_oracle_stability.so`, in
the gtopt plugin directory under `~/opt/gtopt`) with the **single
`PluginLoader<Kind>` planned for libgtopt_core**, not with a copy of the
`sparse_lu_backend` loader: same closed-by-default rules (only gtopt's
own tree, identity verification, explicit `--allow-external-plugins`).
The table follows the pattern of `sparse_lu_backend.hpp`: an
`extern "C"` that returns a versioned table, no global state, no entry
point throws exceptions.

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

`gtopt_oracle_options`, `gtopt_oracle_solve_options` (criteria, early
stopping, gradients) and `gtopt_oracle_contingency` (event list) are
plain C structs with the unit documented on each field; the result
arrays are supplied by the caller, the plugin hands out no memory of its
own.

La tabla C no tiene un campo de causa (ABI 1, sin cambio de enum ni de
struct): en un `solve` que devuelve `GTOPT_ORACLE_OK` con `stable = 0`,
el buffer `err` lleva el detalle de la inseguridad (`insecure_detail`),
un objeto JSON compacto escrito con daw_json_link; con `stable = 1`,
`""` (sin objeto).  Los contratos están en
`include/gtopt_stability/json/json_oracle_detail.hpp`: el anfitrión lo
lee con esos mismos contratos (`daw::json::from_json`), nunca a mano.
Ejemplos (valores ilustrativos):

```json
{"cause":"voltage_collapse","contingency":0,"t":4.033793,"bus":7,"vm":0.6744,"vmin_bus":7,"vmin":0.6744,"collapses":1}
{"cause":"loss_of_synchronism","contingency":1,"margin":-0.52,"t":2.31,"uid_a":1,"uid_b":3}
```

| objeto | campos (tipo) |
|--------|---------------|
| `OracleDetailCollapse` (`cause` = `"voltage_collapse"`, `"ibr_terminal_zero"` o `"islanded_bus"`) | `cause` (string), `contingency` (int, índice en la lista), `t` (double, s), `bus` (uid, la barra de la fila peor), `vm` (double, p.u.), `vmin_bus` (uid), `vmin` (double, p.u.), `collapses` (int, corridas que colapsaron), `device` (string, el convertidor de `ibr_terminal_zero`, si no `""`) |
| `OracleDetailMargin` (las demás causas) | `cause` (string), `contingency` (int), `margin` (double, unidad del criterio), `t` (double, s), `uid_a`, `uid_b` (uid: los de `gtopt_oracle_margin`) |
| `OracleDetailNotEvaluated` (`cause` = `"not_evaluated"`) | `cause` (string), `contingency` (int), `criterion` (string: `angle_spread`, `nadir`, `rocof`, `voltage`, `cct`) |
| `OracleDetailCause` (respaldo) | `cause` (string) |

`cause` es uno de `voltage_collapse`, `loss_of_synchronism`, `voltage`,
`frequency_nadir`, `rocof`, `cct`, `ibr_terminal_zero`, `islanded_bus`,
`not_evaluated`
(`InsecureCause`).  Sin contar el nombre de `device`, el objeto más
largo mide menos de 256 bytes (prueba "oracle detail JSON"): un `err`
de 256 bytes o más siempre recibe el objeto completo.  Nunca se trunca
a JSON inválido: si el objeto no cabe, `err` recibe solo
`{"cause":"..."}` (`OracleDetailCause`); si tampoco cabe, `""`.  El
estado sigue siendo `GTOPT_ORACLE_OK` y `stable` dice si hay causa.  Un
llamador que no lee `err` en OK no ve cambio.

En proceso (misma biblioteca), gtopt usa directamente
`StabilityEnv::build(const NetworkCase&, const DynamicSystem&, ...)`
with the already merged structs: no JSON and no C table.

## 7. Performance levers (in order)

Ordered by measured fraction × ease (benchmarks in
`docs/benchmarks/tds-timing.md`):

1. **Cheap projected output** (55–70 % of the BDF time): off in oracle
   mode (§3). Outside it, project only at the output points, with the
   LU already factorized and the consistent derivative, with no
   additional Newton when the interpolated algebraic residual already
   complies.
2. **Rate-based Newton stopping in the trapezoidal rule** (3.7–4.6
   iterations per step during the fault; −35 to −40 % estimated):
   criterion based on the contraction rate (estimate ρ with two
   corrections and stop when ρ/(1 − ρ)·‖Δ‖ < tol) and keep the iterate
   as the predictor of the next step.
3. **Admittances and ZIP constants cached per topology** (network and
   load residual 26–39 %; −15 to −25 % estimated): `NetworkDae` over
   `acpf::branch_blocks` with the 2×2 blocks per branch precomputed and
   recomputed only when the in-service status changes (step 6).

## 8. Planned tests

- Repeated `restore` + `solve` gives bit-for-bit identical results to a
  new `build` + `run`, for each contingency of Kundur EDAC and IEEE 39
  UFLS.
- Determinism (§2.1): the same (point, contingency) on two envs with
  different histories, bit for bit.
- Oracle mode versus trajectory mode: the same margins (nadir, angle
  spread, MW disconnected) within the output tolerance.
- Early stopping (§3.2): the same verdict and the same margins as the
  full run.
- Finite-difference gradients: against a centered difference with a
  smaller step (sign and two digits); in Kundur EDAC, the nadir margin
  grows when lowering the dispatch of the machine that trips.
- `lookup` of a nonexistent uid, out-of-range indices and out-of-order
  calls return their enum code, without aborting.
- Concurrent workers (TSan) over the same `TopologyData`.
- The C table: a minimal C client loads the plugin through
  `PluginLoader`, creates from a file set, solves and destroys; a
  different ABI is rejected with `GTOPT_ORACLE_E_ABI`.

## 9. Implementation status (steps 7, 8, 8b and 8c)

Done (`include/gtopt_stability/stability_env.hpp`,
`case_files.hpp`):

- `StabilityEnv::build(NetworkCase, DynamicSystem)`, `lookup_*`, the
  four bulk setters (system p.u.; an out-of-service unit enters the
  power flow with 0 and is tripped at t = 0), deterministic
  `initialize()`, `snapshot` / `restore` / `release` with N slots,
  `EnvStatus` with the codes of the C table (§6), `solve` in oracle
  mode with the margins of §3.1 (units in `Margin::unit`) and the early
  stopping of §3.2 (changes neither verdict nor margins: tested).
- `Simulation::reset()`: undoes the switching of the events and
  recomputes the initial point the same way as `build`; the next run is
  bit-for-bit identical (test over all the included cases).
- Rebinding (step 8b): `Simulation::rebind(nc)` brings a new point to
  the already built DAE: the point's power flow, the flow power of each
  device (machines, converters, SVC, loads, fixed injections), the
  voltages of the ideal sources and the status of the branches, and the
  initial point.  It rebuilds nothing: devices, Jacobian pattern (it
  contains all branches: a status change changes values, not the
  pattern) and the LU symbolic analysis (a `sparse_lu::SymbolicCache` of
  the simulation) are kept.  The system is fixed: every load and every
  unit of the case has its device whatever its power at the first point,
  so zero ↔ non-zero, other slack buses, units and branches in or out,
  a CIM5 sized by P and new HVDC powers are all a rebind.  Another
  system (elements, endpoints, line parameters, bus shunts, bases) is
  rejected before changing anything and the environment rebuilds
  (`InitReport::rebound` / `rebind_refusal`).  A point at which a model
  has no steady state (a motor with P < 0, an SVC with P ≠ 0) is an
  error with the message of a build.  `EnvOptions::rebind =
  false` keeps the per-point rebuild.  Tests: rebound point = new
  build, bit for bit, in the 15 included cases (and back to the
  original point); branch status; refusals without effect; environment
  with and without rebinding equal.
- Shared pre-event segment: with `SimulationOptions::share_pre_event`
  the first run of a point keeps its steps up to the first event and the
  other contingencies that start at the same time begin there, with the
  same bits and statistics.  A run that cannot share integrates from
  t = 0 and says why (`RunReport::shared_refusal`).
- Allocations per point after warm-up (counting operator new): the DAE
  side of `rebind` (rebind − power flow) and `reset` allocate 0 times;
  the rest is gtopt's power flow (`acpf`, 310 allocations / 24 kB in
  Kundur), pending a reusable workspace in libgtopt_core (phase 2; the
  test is then tightened to the full `rebind`).
- Several environments in parallel: `StabilityEnvPool` = gtopt's
  `ResourcePool` (`make_env_pool`).
- Case file set (step 7): repeatable `--case` / `--dyn` /
  `--gtopt-case`, joined with `gtopt::merge_by_uid` (the rule of
  `gtopt --dump-case`; gtopt's shared fixture runs here).

`initialize()` per point, rebind vs rebuild (RelWithDebInfo,
8 points with the scaled demand 0.98–1.02):

| Case | Rebind | Rebuild | Allocations / point | RSS |
|------|-------------|-------------|----------------------|-----|
| IEEE 39 | 0.24 ms | 0.43 ms | 927 vs 1943 (0.12 vs 0.34 MB) | no change |
| WECC 240 | 31.3 ms | 33.1 ms | 26 237 vs 33 959 (4.3 vs 6.8 MB) | no change |
| SEN (cenp8) | 215 ms | 239 ms | 397 427 vs 446 042 (51 vs 70 MB) | +3 MB once |

Both paths run the power flow (gtopt `acpf`) and the initial point;
rebinding saves the construction of the DAE: −45 % in IEEE 39, −5 % in
WECC 240 and −10 % in SEN, where the rest dominates.

Step 8c, the power-flow start (`EnvOptions::load_flow_start`):

- `reference` (default): every point starts from the environment's
  fixed reference, the converged voltages of the first point and the
  tolerance they met (`LoadFlowReference`, computed once in `build`;
  the first point is solved again from it).  A target that the
  reference did not reach (SEN: 1e-12 out of reach, 1e-10 met) is not
  retried at each point.  Contract: N points in one environment = N new
  environments with the same reference
  (`EnvOptions::load_flow_reference`), bit for bit, whether rebinding or
  rebuilding; the order of the points does not matter (shuffled test).
- `cold`: the construction's own start (= a new environment at the
  point, the behavior of step 8b).
- `previous`: the voltages of the previous point (optional; the result
  depends on the order, and in SEN and WECC 240 it is slower: 206 and
  274 Newton iterations per point).
- Without an operating point (no `vm` / `va_deg`) and with
  vector-group phase shifts (≥ 15°, Yd 30°/150°) the power flow starts
  from the phase-shifted start, never from the flat start that is known
  to diverge (SEN).  With gtopt's operating point (`vm` / `va`) it
  starts from it; the buses that do not carry it (added or merged) take
  the setpoint (or 1 p.u.) and the angle of the nearest neighbouring bus
  that does carry it.
- The initial value of a non-windup state outside its limits only by
  rounding (e.g. a valve at 0 computed as −9e-16) is placed at the
  limit (relative tolerance 1e-9); beyond that it is still an error.

`initialize()` per point (same 8 points):

| Case | Rebind (reference) | Rebuild (reference) | Cold rebuild (step 8) | Rebind / cold |
|------|------|------|------|------|
| IEEE 39 | 0.19 ms | 0.32 ms | 0.33 ms | 59 % |
| WECC 240 | 2.68 ms | 4.12 ms | 27.6 ms | 9.7 % |
| SEN (cenp8) | 18.3 ms | 37.8 ms | 174.9 ms | 10.4 % |

Breakdown of a rebound point in SEN: before (cold) 159 ms = power flow
157 ms (5 `acpf` solves, 111 iterations: the unreachable 1e-12 target
is attempted from each start before accepting 1e-10) + initial point
0.54 ms + rest 2.2 ms; now (reference) 16.6 ms = power flow 15.3 ms (1
solve, 5 iterations) + 0.52 ms + 0.75 ms.  Allocations per point in
SEN: 84 437 (before 397 427).  What remains is `acpf` (LU
factorization 28 %, Newton 26 %, sincos 11 %), work for libgtopt_core.

Why the SEN does not reach 1e-12 (diagnosis, `LoadFlowPoint::
mismatch_bus`, which the `lf.tolerance` warning of `--check` now
names): the largest mismatch stays at «PFV ANDES SOLAR IV 33kV B1»,
behind a transformer with r = 0, x = 1e-3 p.u.; the case has 538
branches with |z| in [1e-4, 1e-3) and 866 in [1e-3, 1e-2), none below
1e-9 (minimum |z| 1e-4).  With admittances of 1e3–1e4 p.u. the
rounding of the injections (≈ eps·|y|·degree) leaves the mismatch at
1e-11: it is a precision floor, not a convergence floor.  Merging the
buses joined by |z| < 6e-4 (448 buses) the power flow meets 1e-12 in
one solve (22 iterations; < 1e-3: 533 buses, 10 iterations); with
< 1e-4 or < 3e-4 it does not.  gtopt's X≈0 tie merging
(`ac_check_tie_mode = merge`) uses |z| < 1e-9 and touches no
branch of this SEN: the SEN reference tolerance
stays at 1e-10, unless a merge threshold of ~6e-4 turns out to be
physically acceptable (it merges real transformers; not proposed as
default).

Pending: the trajectory sensitivities (adjoint) of §3.1.
