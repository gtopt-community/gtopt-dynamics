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

The oracle exists to produce SDDP / UC cuts (#953: duals of the convex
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

- **build** (per topology): `DaeProblem::finalize` (recorded pattern),
  ordering and symbolic analysis of the builtin LU, branch admittances
  and Y-bus (`acpf::branch_blocks`, step 6), ZIP constants, bus
  frequency banks, relays. A change of in-service status does **not**
  redo the pattern: out-of-service elements stay in the pattern with
  zero values (which `TopologyManager` already does), so the symbolic
  analysis survives.
- **set_\*** (per operating point): write the point's data, by index and
  in bulk (one SEN point is thousands of values: one call per array, not
  one per element). The indices are a private detail of the env; gtopt
  and the reduced → full projector work with uids and translate them
  with `lookup` only once, after creating the env.
- **initialize()**: power flow (gtopt acpf) and initialization of the
  devices, always from the received point (§2.1); it repairs only if the
  point does not comply, and reports ΔV in `InitReport`.
- **snapshot / restore** (per contingency): `SnapshotHandle` with
  several slots in C++ (e.g. the base point and the perturbed point of a
  gradient); the C table exposes only one. Copy of `z0`, of the discrete
  modes of each device (limiters, roots, relay windows), of the
  in-service statuses and of the event banks. A `restore` leaves the env
  exactly as after `initialize()`; requirement: `DaeDevice` gains
  `save_modes(std::span<std::byte>)` / `load_modes(...)` (fixed size per
  device, declared in `declare`), with no dynamic allocation.
- **solve**: for each contingency, `restore`, apply the events,
  integrate up to `t_end` or until the verdict is fixed (§3.2), and
  accumulate margins. It rebuilds nothing.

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

Over a list of contingencies, `solve` returns the minimum of each
margin with the contingency and the elements that fix it: SDDP / UC
cuts need the active constraint, not just the verdict.

**Gradients** (`Gradients { bool on = false; double dp = 1e-3;
std::vector<GenIdx> gens; }`, off by default so that the common case
stays cheap). First version: finite differences over the env (snapshot
of the point, perturb p_g by dp [p.u.], `initialize` + `solve` of the
active contingency, `restore`); the in-service status, as the
difference between out of service and in service. Restricted to the
requested generators (by default, those of the island of the active
contingency with a dynamic model). Later, trajectory sensitivities (one
adjoint solution per margin, reusing the step's LUs).

### 3.2 Early stopping

`EarlyStop` (options with default values):

- `angle_spread = π` [rad]: above it, loss of synchronism; the angle
  margin is already negative and does not recover;
- `frequency_band = 0.2` [Hz] and `damping_window = 2.0` [s]: the
  frequency of each island stays within the band around its final value
  and the envelope of the angle spread decreases over a full window;
- `min_time` = the last scheduled event + `damping_window`.

Early stopping **cannot change the verdict or the margins** with
respect to a full run: it cuts the tail after all margins have become
fixed. Test: Kundur EDAC, IEEE 39 UFLS and WECC 179 with and without
early stopping give the same `stable` and the same margins (the voltage
one, within the output tolerance).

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
54 067, nnz(L+U) of the builtin LU 62 188 (fill 1.15×). Numeric part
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
`symbolic_bytes` (from `fill_nnz()` of the builtin LU) so that the pool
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

In process (same library), gtopt directly uses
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
  the simulation) are kept.  Another system (elements, endpoints, line
  parameters, slack buses, a load or injection that appears or
  disappears, a CIM5 sized by P with another P, an SVC with P ≠ 0) is
  rejected before changing anything and the environment rebuilds
  (`InitReport::rebound` / `rebind_refusal`).  `EnvOptions::rebind =
  false` keeps the per-point rebuild.  Tests: rebound point = new
  build, bit for bit, in the 15 included cases (and back to the
  original point); branch status; refusals without effect; environment
  with and without rebinding equal.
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
(`ac_check_tie_mode = merge`, tanda16) uses |z| < 1e-9 and touches no
branch of this SEN: after bumping the lock, the SEN reference tolerance
stays at 1e-10, unless a merge threshold of ~6e-4 turns out to be
physically acceptable (it merges real transformers; not proposed as
default).

Pending: the gradients, the C plugin (§6).
