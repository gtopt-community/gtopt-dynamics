[English](input-validation.md) | Español

# Validación de las entradas

Qué revisa gtopt-dynamics sobre un caso (red + sistema dinámico +
protecciones) **antes** de armar el DAE, cómo se reporta y cómo se
usa desde la línea de comandos y desde C++.

## 1. Infraestructura

La validación usa el marco de gtopt (`gtopt/validation/`), sin tipos
propios:

- `case_check_registry()` devuelve un `gtopt::CheckRegistry<CaseView>`
  con una familia por grupo de elementos (§2). `CaseView` es de solo
  lectura: `{net, dyn, opts}`.
- `validate_case(net, dyn, opts)` corre el registro con
  `gtopt::run_checks` (un hilo: un caso de estabilidad es pequeño) y
  devuelve un `gtopt::ValidationResult`: errores y advertencias con su
  `DiagnosticMeta` (familia, regla, clase de elemento, uid, nombre,
  campo, valor).
- Cada hallazgo se escribe con `add_finding`, que fija el texto
  `<arreglo>[uid=<uid> '<nombre>'].<campo>: <mensaje> [<regla>]`.
- El reporte JSON es el de gtopt (`gtopt::validation_result_to_json`),
  así que las herramientas de gtopt (GUI, `gtopt_check_json`) lo leen
  sin adaptadores.

`ValidateOptions { std::optional<double> t_end; }`: con el horizonte
fijado, los eventos posteriores son errores.

## 2. Familias y reglas

Todas las familias son baratas (lineales en el tamaño del caso) y
corren siempre, también dentro de `Simulation::build`.

| Familia | Qué revisa | Reglas |
|---|---|---|
| `network` | opciones, barras, líneas, generadores, demandas | `enum.bus_type`, `enum.swing`, `enum.frequency_form`, `enum.frequency_reference`, `enum.unmodeled_generator`, `range.*`, `ref.bus`, `uid.duplicate`, `unique.uid` |
| `machines` | rangos, orden de reactancias y asignación de los modelos de máquina | `range.positive`, `range.order`, `range.saturation`, `ref.generator`, `unique.machine_model`, `suspect.ra`, `share.unmodeled_constant_power` |
| `converters` | REGC_A: rangos y referencias | `enum.converter_rate_convention`, `enum.lvplsw`, `range.*`, `ref.generator` |
| `controllers` | excitatrices, reguladores, PSS | `range.*`, `ref.machine_model`, `ref.exciter`, `unique.exciter`, `unique.governor`, `unique.pss` |
| `loads` | ZIP, exponenciales, motores CIM5 | `range.zip_sum`, `range.fraction`, `enum.it`, `ignored.vi`, `ignored.accel`, `ref.demand`, `unique.load_model`, `unique.zip_load` |
| `names` | nombres únicos de barras y dispositivos | `name.empty`, `unique.name` |
| `events` | tipo, referencias y tiempos de los eventos | `enum.event_type`, `event.time`, `event.horizon`, `event.missing_ref`, `event.admittance`, `event.clear_order`, `event.clear_without_fault` |
| `protections` | medidores, relés, EDAC / EDAG | `enum.protection`, `protection.*`, `range.protection`, `edac.total_share`, `ref.line`, `ref.loop` |

Además, un caso que no se puede leer produce un único error de la
familia `load`, regla `load.parse`, con el mensaje del parser.

Etapa de flujo de carga e inicialización (`gtopt_dyn --check`, por
defecto; `--check=structural` la omite; `CheckOptions::load_flow`): si
la validación estructural no tiene errores, se construye la simulación
sin integrar (flujo de carga de acpf, un slack por isla, e
inicialización de los dispositivos):

| Familia | Regla | Severidad | Qué |
|---|---|---|---|
| `network` | `lf.no_convergence` | error | el flujo de carga no converge |
| `network` | `lf.tolerance` | advertencia | sólo se alcanzó la tolerancia de respaldo (1e-10), con el desbalance logrado |
| `network` | `lf.q_limits` | advertencia | la Q de una barra queda fuera de la suma de los rangos `qmin`/`qmax` de sus unidades |
| `machines` | `init.failed` | error | la inicialización de un dispositivo falla |
| `machines` | `init.residual` | advertencia > 1e-9, error > 1e-6 | max \|F(0, z0, 0)\|: el punto inicial no es un equilibrio |

Reglas de red relacionadas: `count.slack` (dos slack en una isla, o una
isla sin slack ni unidad que sostenga la tensión), `slack.auto`
(advertencia: una isla sin slack toma la barra de su mayor unidad PV),
`range.impedance` (línea de impedancia nula sin
`options.zero_impedance`), `enum.zero_impedance` y
`range.operating_point` (`vm` sin `va_deg` o al revés).

Severidad:

- **Error**: el caso no se simula (dato fuera de dominio, referencia
  rota, evento imposible).
- **Advertencia**: el caso se simula pero conviene revisarlo:
  - `suspect.ra`: resistencia de estator > 0.05 p.u., o mayor o igual
    que X''d (X'd en GENCLS); típico de un dato en ohm o en otra base;
  - `share.unmodeled_constant_power`: los generadores sin modelo
    dinámico tomados como potencia constante superan el 20 % de los MW
    programados (`options.unmodeled_generator` elige otra forma);
  - `ignored.*`: un campo leído que el modelo no usa.

## 3. Línea de comandos

```bash
gtopt_dyn --check --case caso.net.json --dyn caso.dyn.json
```

Valida sin simular, escribe el reporte JSON de gtopt en la salida
estándar y termina con 0 si no hay errores y con 1 si los hay (las
advertencias no cambian el código de salida). Ejemplo de un hallazgo:

```json
{"severity":"error","family":"machines","rule":"range.positive",
 "element_class":"genrou_array","uid":3,"name":"G3","field":"h",
 "value":"0","message":"genrou_array[uid=3 'G3'].h: must be > 0 [range.positive]"}
```

## 4. Desde C++

```cpp
const auto r = gtopt::stab::validate_case(net, dyn, {.t_end = 10.0});
if (!r.ok()) {
  spdlog::error("{}", gtopt::stab::error_text(r));
}
```

- `count_rule(r, "range.positive")` cuenta los hallazgos de una regla
  (lo usan las pruebas).
- Una familia nueva se agrega en `case_check_registry()` con
  `CheckCost::cheap` y una descripción; las reglas de un `ModelKind`
  nuevo van en su gancho `validate`
  (`gtopt::CheckFamily<CaseView>::RunFn`).

## 5. Pruebas

`test/source/test_validate_case.cpp` cubre cada regla con un caso
mínimo que la dispara y otro que no, el orden y las familias del
registro, el texto de los mensajes y `--check` (código de salida y
JSON). Los modelos con reglas propias (motores, protecciones, REGC_A)
las prueban en sus archivos (`test_load_models.cpp`,
`test_protection_*.cpp`, `test_regca.cpp`).

## 6. Nivel 2 (Python): `gtopt_stability_check_input` / `_output`

El paquete `python/gtopt_stability_checks` agrega revisiones que no
pertenecen al motor, sobre `gtopt_shared.checks` (Finding,
CheckRegistry, reporte JSON) de gtopt; no hay tipos propios.

```bash
GTOPT_SOURCE_DIR=<checkout de gtopt.lock> python/setup_env.sh
python/.venv/bin/gtopt_stability_check_input \
  --case caso.json --dyn caso.dyn.json [--manifest gtopt_manifest.json --stage 1]
python/.venv/bin/gtopt_stability_check_output --trajectory t.csv \
  --report r.json --protection-out prot/ [--profile cen --t-event 1 --t-clear 1.1]
```

- **Motor cerrado por defecto** (gtopt #798): `GTOPT_DYN_BIN` o un
  build de este checkout (`build*/standalone/gtopt_dyn`); el `PATH`
  solo con `GTOPT_ALLOW_PATH_TOOLS=1`, con advertencia (el mismo
  resolvedor de `gtopt_shared.gtopt_binary`). `gtopt_shared` y
  `gtopt_check_fingerprint` se instalan desde el checkout de gtopt del
  build, nunca desde PyPI.
- **Entrada**: el nivel 1 es `gtopt_dyn --check` y su JSON va sin
  cambios bajo `tier1`. Revisiones de nivel 2: `param_bands` (datos de
  máquina fuera de las bandas típicas; solo advertencias),
  `unit_rating` (P programada [MW] sobre `mbase` [MVA]) y `fingerprint`
  (las filas de red de `--fingerprint --rows` re-hasheadas con
  `gtopt_check_fingerprint`, y con `--manifest` comparadas con la red de
  la etapa de la corrida de gtopt).
- **Salida**: revisiones físicas siempre (`finite`, `report`:
  invariante de límites y tolerancia del flujo de carga,
  `angle_separation`: dispersión de ángulos de rotor > 180°, sin las
  unidades desconectadas de `events.csv`, `settling`: dw aún varía al
  final) y criterios por perfil. Nadir y RoCoF se leen de
  `frequency_metrics.csv` (los calcula el motor). `reference`
  (costosa, `--costly`): la trayectoria contra una CSV de referencia.
- Código de salida 1 con un error de nivel 1 o un hallazgo CRITICAL.

### Bandas de parámetros (`data/param_bands.json`)

Tabla de datos, no código; cada banda lleva su fuente. Fuera de una
banda: advertencia (nunca error). Fuente principal, legible y citada
por página: Xu, Birchfield, Shetye, Overbye, *Creation of synthetic
electric grid models for transient stability studies*, IREP 2017,
fig. 10 p. 4 (rangos aceptables, según el PSS/E Program Application
Guide); copia en `~/data/fuentes/papers/stability_params/`. Las cotas
se aplican inclusivas; la cota inferior 4·DELT (cuatro pasos) no se
aplica.

| modelo | campo | banda | unidad |
|--------|-------|-------|--------|
| máquinas | h | 1–10 | s |
| máquinas | d | 0–3 | p.u. |
| máquinas | td0p | 1–10 | s |
| máquinas | td0pp / tq0pp | ≤ 0,2 | s |
| genrou, sixth | tq0p | 0,2–1,5 | s |
| máquinas | xd | ≤ 2,5 | p.u. |
| tgov1 | r / dt | ≤ 0,1 / ≤ 0,5 | p.u. |
| tgov1 | t1 / t3 | ≤ 0,5 / ≤ 10 | s |
| tgov1 | vmax / vmin | 0,5–1,2 / 0–1 | p.u. |
| sexs | ta_tb | 0,05–1 | - |
| sexs | tb / te | 5–20 / ≤ 0,5 | s |
| sexs | k / emax | 20–100 / 3–6 | p.u. |

Bandas con `"status": "unverified"` (fuente sin copia legible: Kundur
1994, tabla 4.2, para xdpp 0,12–0,35, xl 0,1–0,2 y ra
0,0015–0,02 p.u.) dan solo un hallazgo INFO hasta verificarlas.

### Criterios (`data/criteria.json`)

`generic` (por defecto) es neutro: solo las revisiones físicas.
`--profile cen` aplica la NTSyCS 2026 (CNE, Res. Ex. 45, 2026-01-28,
<https://www.cne.cl/wp-content/uploads/2026/02/2026.01.28_NTSyCS_RES45.pdf>):

| criterio | valor | artículo |
|----------|-------|----------|
| frecuencia mínima | 48,30 Hz | 5-35 (ST ≥ 200 kV; la tolerancia de 200 ms bajo 200 kV no se aplica) |
| RoCoF | 2 Hz/s en 500 ms (advertencia) | 3-11 c) |
| tensión 50 ms después del despeje | ≥ 0,70 p.u. | 5-34 |
| tensión bajo 0,80 p.u. | ≤ 1 s | 5-34 |
| banda ±10 % del valor final | dentro de 20 s | 5-34 |

El amortiguamiento ≥ 5 % (art. 5-38/5-39) necesita la potencia activa
de la línea más cargada, que la trayectoria aún no trae: queda fuera.
`--criteria FILE` reemplaza la tabla completa.
