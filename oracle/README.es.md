[English](README.md) | Español

# gtopt_oracle — prototipo del oráculo de estabilidad

El **oráculo de estabilidad** en su forma ejecutable: recibe el estado de
un sistema eléctrico + una contingencia, instancia los modelos dinámicos
declarados en un `models.json` por uid de generador, corre la simulación
RMS con el motor de `gtopt_dyn` y devuelve el veredicto — estable o no,
con un margen firmado por criterio (whitepaper `docs/whitepaper-oracle.md`
§3–4).

Es el *cableado mínimo* más un CLI de un solo tiro. **No** es:

- el plugin `libgtopt_oracle_stability.so` con la tabla C
  `gtopt_oracle_ops`: eso es `plugin/` + `source/oracle_plugin.cpp`
  (ABI 2 del oráculo de `include/gtopt/oracle_plugin.h` de gtopt, con
  `create/set_*/solve/destroy`, snapshot/restore, CCT y gradientes);
  este binario no usa nada de eso;
- el consumer de gtopt que pregunte por bloques dentro de la
  optimización: el lazo master-slave se demuestra hoy por archivos —
  un proceso invoca este binario y lee el veredicto JSON.

## Construir y correr

Desde el super-proyecto (`all/`):

```sh
cmake -S all -B build -G Ninja -DCMAKE_BUILD_TYPE=CIFast \
      -DGTOPT_SOURCE_DIR=<gtopt checkout>
cmake --build build -j --target gtopt_oracle
```

Uso:

```
gtopt_oracle REQUEST.json [--out VERDICT.json] [--trajectory RUN.csv]
              [--solver bdf|trap|cheb] [--t-end S] [--rtol X] [--atol X]
              [--dt S]
```

Sin `--out` el veredicto va a stdout. `--trajectory` implica
`record_trajectories` y escribe además la trayectoria muestreada: CSV si
el nombre termina en `.csv`, Parquet si termina en `.parquet` (también con
cualquier otro nombre; CSV en una compilación sin Arrow).
Exit codes: **0** = veredicto escrito (diga lo que diga), **1** = error
(parseo, build, integración; el mensaje va a stderr con su código
`EnvStatus`), **2** = uso.

Caso mínimo de ejemplo (red de 3 buses, dos máquinas, gobernador TGOV1
desde `models.json`):

```sh
build/oracle/gtopt_oracle examples/oracle/line_trip.json
# → "stable": true, márgenes de nadir/RoCoF/voltage/angle_spread ≥ 0
build/oracle/gtopt_oracle examples/oracle/fault_slow_clear.json
# → "stable": false, angle_spread −0.17 rad (máquinas 21/22, t = 0.63 s)
```

Ver `examples/oracle/README.md` para el detalle del caso.

## API C++ (la pieza reusable)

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

La vía programática completa: `models.json + system state →
ModelLoader → BlockDiagramDae (instancia por uid) → Simulation::build →
Simulation::run` — implementada en `source/oracle.cpp` sobre
`StabilityEnv` (que es `Simulation::build/run` + `MarginTracker`, el modo
oráculo sin trayectoria).

## Schema de entrada (`gtopt-stab-oracle/1`)

Un request es un caso de red + un side-car dinámico + la referencia al
`models.json` + la contingencia + el horizonte, en un solo JSON. Los
nombres de campo son los del contrato gtopt (mirror del caso de
estabilidad, `json_network.hpp` / `json_dynamic.hpp`), así lo que gtopt
emite es consumible casi textual.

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

Notas:

- `f_base` (`system.options`) alimenta todos los veredictos en Hz; default
  50, valor ≤ 0 rechazado.
- `demand.zip` (`pz pi pp qz qi qp`): shares de impedancia/corriente/
  potencia. Ausente → potencia constante (PQ fijo, el default acordado);
  un triple totalmente ausente también cae en potencia constante; dado,
  cada triple debe sumar 1. El default del motor (sin registro zip) es
  todo-impedancia y **no** se expone por esta puerta.
- `model_instance_array` implementa el `model_instance_array` de la
  sección extranjera `dynamics` del planning: el vínculo
  elemento→modelo es el campo `generator` (uid) + `model` (nombre de la
  definición en models.json), con los parámetros (CON) por instancia.
- La máquina del generador vive en `dynamics.*_array` con `generator` =
  uid (contrato del side-car); el gobernador/AVR/PSS vive en el
  models.json y se instancia por `model_instance_array`.
- La `contingency` usa el shape de `event_array` del side-car: `type`
  (`bus_fault`, `clear_fault`, `line_trip`, `line_close`, `load_step`,
  `generator_trip`, `generation_reduce`, `load_shed`, `load_reconnect`,
  `reference_change`) con `bus` / `line` / `generator` / `demand` =
  **uids** de elementos.  Todo evento va antes de `horizon_t`: uno en él
  o después es un error, no se ignora.

## Schema de salida (`gtopt-stab-oracle-result/1`)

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

`stable` = todos los criterios medidos y cumplidos.  Un criterio que la
corrida no midió es `not_evaluated`, nunca cumplido: la tensión cuando el
horizonte termina antes del último evento + `voltage_recovery_s`, o el
ángulo, el nadir y el RoCoF de un sistema sin máquinas síncronas.  Los
márgenes son los del
`StabilityEnv` (§3.1 de `docs/stability-env.md`): nadir y RoCoF de la f
de COI por isla, spread de ángulo rotorico por isla, |V| mínimo en
ventana post-evento; cada uno con la firma (uids, t) de quien lo fijó —
el nivel de respuesta del whitepaper §4.4.

## Qué falta (el gap explícito)

Hacia el **plugin .so**:

- La tabla C `gtopt_oracle_ops` (ABI 1, `create/destroy/set_*/solve/
  snapshot/restore` sobre `StabilityEnv`) y la entry point
  `gtopt_oracle_stability_v1()`; aquí todo es C++ in-process por request.
- Reparto de archivos *por contenido* en `create` (models.json se
  autoidentifica con `"format"`), en vez del `models_file` del request.
- Setters bulk del punto de operación ya existen en `StabilityEnv`
  (`set_generators/set_demands/...`) pero no se exponen; snapshot/restore
  tampoco.
- Gradientes ∂margen/∂p (finite differences + rebind): no implementados.
- Cancelación / timeouts por evaluación (ABI v2 del whitepaper).

Hacia el **consumer gtopt**:

- El campo `dynamic_model` en los elementos del planning y el
  `dynamic_check_array` con `check_points` — del lado gtopt; aquí
  se consume el equivalente (`model_instance_array`) ya.
- `--emit-operating-points` desde `ac_check` y el lazo master-slave
  alrededor del PCP; la Fase 0 acordada (subproceso + archivos) puede
  usar hoy `gtopt_oracle` como ese subproceso, un request por (bloque,
  contingencia).
- Validadores de coherencia V1–V7 (hash de red por bloque, V del punto
  operación, etc.): el prototipo no valida coherencia con el master.
- Consumo pleno del contrato gtopt: `f_base` y `zip` ya entran por el
  request, pero el camino `--gtopt-case … --operating-point …`
  sigue siendo el de `gtopt_dyn`.

## Tests

`test/source/test_oracle.cpp`: parseo del schema (zip, format), validación
de `f_base`, el cableado instancia-por-uid (device `tgov1` en el
generador 22; errores de modelo/rol/uid desconocidos), veredictos
estable/inestable reproducibles bit a bit, trayectorias opcionales,
round-trip del JSON de salida, y el e2e del binario sobre el caso de
ejemplo (cuando el build incluye el target `gtopt_oracle`).
