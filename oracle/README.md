English | [Español](README.es.md)

# gtopt_oracle — stability oracle prototype

The **stability oracle** in executable form: it receives the state of a
power system + a contingency, instantiates the dynamic models declared
in a `models.json` by generator uid, runs the RMS simulation with the
`gtopt_dyn` engine and returns the verdict — stable or not, with a
signed margin per criterion (whitepaper `docs/whitepaper-oracle.md`
§3–4).

It is the *minimal wiring* plus a one-shot CLI. It is **not**:

- the `libgtopt_oracle_stability.so` plugin with the C table
  `gtopt_oracle_ops`: that is `plugin/` + `source/oracle_plugin.cpp`
  (oracle ABI 2 of gtopt's `include/gtopt/oracle_plugin.h`, with
  `create/set_*/solve/destroy`, snapshot/restore, CCT and gradients);
  this binary uses none of it;
- the gtopt consumer that queries per block inside the optimization:
  the master-slave loop is demonstrated today through
  files — a process invokes this binary and reads the JSON verdict.

## Build and run

From the super-project (`all/`):

```sh
cmake -S all -B build -G Ninja -DCMAKE_BUILD_TYPE=CIFast \
      -DGTOPT_SOURCE_DIR=<gtopt checkout>
cmake --build build -j --target gtopt_oracle
```

Usage:

```
gtopt_oracle REQUEST.json [--out VERDICT.json] [--trajectory RUN.csv]
              [--solver bdf|trap|cheb] [--t-end S] [--rtol X] [--atol X]
              [--dt S]
```

Without `--out` the verdict goes to stdout. `--trajectory` implies
`record_trajectories` and also writes the sampled trajectory: CSV for a
`.csv` name, Parquet for `.parquet` (the default of any other name; CSV in
a build without Arrow).
Exit codes: **0** = verdict written (whatever it says), **1** = error
(parsing, build, integration; the message goes to stderr with its
`EnvStatus` code), **2** = usage.

Minimal example case (3-bus network, two machines, TGOV1 governor from
`models.json`):

```sh
build/oracle/gtopt_oracle examples/oracle/line_trip.json
# → "stable": true, márgenes de nadir/RoCoF/voltage/angle_spread ≥ 0
build/oracle/gtopt_oracle examples/oracle/fault_slow_clear.json
# → "stable": false, angle_spread −0.17 rad (máquinas 21/22, t = 0.63 s)
```

See `examples/oracle/README.md` for the details of the case.

## C++ API (the reusable piece)

`include/gtopt_stability/oracle.hpp`:

```cpp
namespace gtopt::stab {

struct ModelInstance {          // una instancia de models.json
  Uid uid; Name name; Uid generator;   // ← el generador que anima (uid)
  Name model;                        // ← definición en el models.json
  OptName role;                      // governor (default) | exciter | pss
  std::map<Name, Real> params;       // los CON de la instancia (r, t1, …)
};

struct OracleRequest {          // system_state + contingency + horizon_t
  std::vector<std::filesystem::path> models_files;  // el models.json
  NetworkCase system;           // buses/líneas/gens/demandas (contrato gtopt)
  DynamicSystem dynamics;       // máquinas/loads (shape del dyn.json)
  std::vector<ModelInstance> model_instances;       // instancia por uid
  Contingency contingency;      // eventos con uids de elementos
  double horizon_t;             // horizonte [s]
  OracleOptions options;        // criterios, early stop, solver
  bool record_trajectories;     // opt-in: trayectoria en el veredicto
  double output_dt;             // muestreo de la trayectoria [s]
};

struct OracleMetric {           // un margen firmado por criterio
  std::string_view name;        // angle_spread | nadir | rocof | voltage
  Margin margin;                // value firmado (+ cumple / − violado),
                                // unit, where (uids), t
  double criterion;             // el umbral contra el que se mide
};

struct OracleVerdict {
  bool stable;
  std::vector<OracleMetric> metrics;
  double shed_mw, tripped_mw;
  OracleStats stats;            // pasos, Newton, factorizaciones, t_final
  std::optional<Trajectory> trajectories;
};

// El cableado en sí: un BuildOptions::extra_controllers que instancia
// cada ModelInstance vía ModelLoader::compile → BlockDiagramDae, con el
// mismo cableado que un array de registros del registry
// (bound_source machine.*, resolve_buses/branches, cb.built,
// cb.controllers). El loader debe sobrevivir al build (las vistas del
// grafo compilado apuntan a él).
std::expected<ExtraControllersFn, std::string>
make_model_instance_wiring(ModelLoader&, std::span<const ModelInstance>);

// Un tiro: valida → ModelLoader → StabilityEnv::build (el cableado
// entra por EnvOptions::build.extra_controllers) → solve(contingencia)
// → veredicto. Determinista: mismo request, mismo veredicto bit a bit.
std::expected<OracleVerdict, EnvError> oracle_evaluate(const OracleRequest&);

// JSON de entrada/salida (contratos en json/json_oracle.hpp)
std::expected<OracleRequest, std::string>
parse_oracle_request(std::string text, const std::filesystem::path& base_dir);
std::string oracle_verdict_to_json(const OracleVerdict&);
}
```

The complete programmatic path: `models.json + system state →
ModelLoader → BlockDiagramDae (instancia por uid) → Simulation::build →
Simulation::run` — implemented in `source/oracle.cpp` on top of
`StabilityEnv` (which is `Simulation::build/run` + `MarginTracker`, the
oracle mode without trajectory).

## Input schema (`gtopt-stab-oracle/1`)

A request is a network case + a dynamic side-car + the reference to the
`models.json` + the contingency + the horizon, in a single JSON. The
field names are those of the gtopt contract (mirror of the stability
case, `json_network.hpp` / `json_dynamic.hpp`), so what gtopt emits can
be consumed almost verbatim.

```jsonc
{
  "format": "gtopt-stab-oracle/1",
  "models_file": "models.json",        // relativo al directorio del request
  "system": {
    "options": {"s_base": 100, "f_base": 50},   // f_base default 50 (contract;
                                                // 0 o negativo: error)
    "bus_array":     [{"uid": 1, "name": "b1", "type": "slack",
                        "vm": 1.0, "va_deg": 0.0}, ...],
    "line_array":    [{"uid": 11, "name": "l12", "bus_a": 1, "bus_b": 2,
                        "r": 0.02, "x": 0.10}, ...],
    "generator_array": [{"uid": 21, "name": "g1", "bus": 1, "pgen": 20,
                          "v_set": 1.0}, ...],
    "demand_array":  [{"uid": 31, "name": "d1", "bus": 3, "p": 80, "q": 10,
                       "zip": {"pz": 0.5, "pi": 0.2, "pp": 0.3}}, ...]
  },                                   // zip opcional; ausente = PQ fijo
  "dynamics": {                         // shape del dyn.json (v2)
    "gencls_array": [{"uid": 41, "name": "m1", "generator": 21,
                      "h": 2.5, "d": 0.5, "xdp": 0.30}, ...]
  },                                    // máquina por uid de generador
  "model_instance_array": [            // instancias del models.json
    {"uid": 51, "name": "g2_gov", "generator": 22, "model": "tgov1",
     "role": "governor",
     "params": {"r": 0.05, "t1": 0.3, "t2": 0.1, "t3": 0.4, "dt": 0.02,
                "vmin": 0.1, "vmax": 1.1}}
  ],
  "contingency": [                     // eventos con uids de elementos
    {"uid": 61, "name": "trip_l13", "time": 0.1, "type": "line_trip",
     "line": 13}
  ],
  "horizon_t": 10.0,                   // s (default 10)
  "options": {                         // todo opcional
    "solver": "bdf", "rtol": 1e-6, "atol": 1e-8,
    "nadir_hz": 48.8, "rocof_hz_s": 2.0, "rocof_window_s": 0.1,
    "angle_spread_rad": 3.141592653589793, "voltage_pu": 0.8,
    "voltage_recovery_s": 1.0, "early_stop": true,
    "record_trajectories": false, "output_dt": 0.01
  }
}
```

Notes:

- `f_base` (`system.options`) feeds all verdicts in Hz; default 50,
  value ≤ 0 rejected.
- `demand.zip` (`pz pi pp qz qi qp`): impedance/current/power shares.
  Absent → constant power (fixed PQ, the agreed default); a completely
  absent triple also falls back to constant power; when given, each
  triple must sum to 1. The engine default (no zip record) is
  all-impedance and is **not** exposed through this gate.
- `model_instance_array` implements the `model_instance_array` of the
  foreign `dynamics` section of the planning: the
  element→model link is the `generator` field (uid) + `model` (name of
  the definition in models.json), with the parameters (CON) per
  instance.
- The generator's machine lives in `dynamics.*_array` with `generator`
  = uid (side-car contract); the governor/AVR/PSS lives in the
  models.json and is instantiated through `model_instance_array`.
- The `contingency` uses the `event_array` shape of the side-car:
  `type` (`bus_fault`, `clear_fault`, `line_trip`, `line_close`,
  `load_step`, `generator_trip`, `generation_reduce`, `load_shed`,
  `load_reconnect`, `reference_change`) with `bus` / `line` /
  `generator` / `demand` = element **uids**.  Every event must come
  before `horizon_t`: one at or after it is an error, not ignored.

## Output schema (`gtopt-stab-oracle-result/1`)

```jsonc
{
  "format": "gtopt-stab-oracle-result/1",
  "stable": false,
  "metrics": [                         // un margen firmado por criterio
    {"name": "angle_spread", "verdict": "fail", "unit": "rad",
     "margin": -0.17220484729656427,   // firmado: + cumple / − violado
     "criterion": 3.141592653589793,
     "where": [22, 21],                // uids que lo fijan (máquinas)
     "t": 0.6354876596568432},         // cuándo
    {"name": "nadir", "verdict": "pass", "unit": "Hz",
     "margin": 1.2, "criterion": 48.8,
     "where": [21], "t": 0},
    {"name": "rocof", "verdict": "fail", "unit": "Hz/s",
     "margin": -1.0817370717184644,
     "criterion": 2, "where": [21], "t": 0.22330815340541724},
    {"name": "voltage", "verdict": "not_evaluated", "unit": "p.u.",
     "criterion": 0.8, "where": [], "t": 0}
                                       // "margin" se omite (null) cuando el
  ],                                   // criterio no se midió (not_evaluated)
  "shed_mw": 0, "tripped_mw": 0,
  "stats": {"steps": 32, "newton_iters": 57, "factorizations": 23,
            "mode_events": 1, "t_final": 0.6354876596568432,
            "stopped_early": 1},
  "trajectories": { … }                // solo con record_trajectories
}
```

`stable` = every criterion measured and met.  A criterion the run did not
measure is `not_evaluated`, never met: the voltage when the horizon ends
before the last event + `voltage_recovery_s`, or the angle, nadir and
RoCoF of a system without synchronous machines.  The margins are those of
`StabilityEnv` (§3.1 of `docs/stability-env.md`): nadir and RoCoF of the
COI frequency per island, rotor angle spread per island, minimum |V| in
a post-event window; each one with the signature (uids, t) of whoever
set it — the response level of whitepaper §4.4.

## What is missing (the explicit gap)

Towards the **.so plugin**:

- The C table `gtopt_oracle_ops` (ABI 1, `create/destroy/set_*/solve/
  snapshot/restore` on top of `StabilityEnv`) and the entry point
  `gtopt_oracle_stability_v1()`; here everything is in-process C++ per
  request.
- Distribution of files *by content* in `create` (models.json
  self-identifies with `"format"`), instead of the request's
  `models_file`.
- Bulk setters for the operating point already exist in `StabilityEnv`
  (`set_generators/set_demands/...`) but are not exposed; neither are
  snapshot/restore.
- Gradients ∂margin/∂p (finite differences + rebind): not implemented.
- Cancellation / timeouts per evaluation (ABI v2 of the whitepaper).

Towards the **gtopt consumer**:

- The `dynamic_model` field in the planning elements and the
  `dynamic_check_array` with `check_points` — on the gtopt side;
  here the equivalent (`model_instance_array`) is already consumed.
- `--emit-operating-points` from `ac_check` and the master-slave loop
  around the PCP; the agreed Phase 0 (subprocess + files) can use
  `gtopt_oracle` today as that subprocess, one request per (block,
  contingency).
- Coherence validators V1–V7 (network hash per block, V of the
  operating point, etc.): the prototype does not validate coherence
  with the master.
- Full consumption of the gtopt contract: `f_base` and `zip` already
  come in through the request, but the path
  `--gtopt-case … --operating-point …` is still that of `gtopt_dyn`.

## Tests

`test/source/test_oracle.cpp`: schema parsing (zip, format), validation
of `f_base`, the instance-by-uid wiring (device `tgov1` on generator 22;
errors for unknown model/role/uid), bit-for-bit reproducible
stable/unstable verdicts, optional trajectories, round-trip of the
output JSON, and the e2e of the binary on the example case (when the
build includes the `gtopt_oracle` target).
