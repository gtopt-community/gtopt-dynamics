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
| `machines` | rangos, orden de reactancias y asignación de los modelos de máquina | `range.positive`, `range.order`, `range.saturation`, `ref.generator`, `unique.machine_model`, `suspect.ra`, `share.unmodeled_constant_power`, `status.online_zero_mw` |
| `converters` | REGC_A: rangos y referencias | `enum.converter_rate_convention`, `enum.lvplsw`, `range.*`, `ref.generator` |
| `controllers` | excitatrices, reguladores, PSS | `range.*`, `ref.machine_model`, `ref.exciter`, `unique.exciter`, `unique.governor`, `unique.pss` |
| `loads` | ZIP, exponenciales, restaurativas, motores CIM5 | `range.zip_sum`, `range.fraction`, `enum.it`, `enum.pq_break`, `ignored.vi`, `ignored.accel`, `ref.demand`, `unique.load_model`, `unique.zip_load` |
| `playback` | fuentes de reproducción (`validacion-eventos.md`) | `ref.generator`, `playback.bus`, `playback.series`, `playback.frame` |
| `names` | nombres únicos de barras y dispositivos | `name.empty`, `unique.name` |
| `events` | tipo, referencias y tiempos de los eventos | `enum.event_type`, `event.time`, `event.horizon`, `event.missing_ref`, `event.admittance`, `event.clear_order`, `event.clear_without_fault`, `enum.fault_type`, `range.fraction`, `ref.ltc` (consigna de un LTC) |
| `protections` | medidores, relés, EDAC / EDAG | `enum.protection`, `protection.*`, `range.protection`, `edac.total_share`, `ref.line`, `ref.loop` |
| `discrete_controls` | LTC y shunts conmutables ([`ltc-shunts.md`](ltc-shunts.md)) | `ref.line`, `ref.bus`, `unique.ltc`, `enum.direction`, `ltc.direction`, `enum.timer`, `range.positive`, `range.non_negative`, `range.order`, `range.nonzero`, `range.steps_on`, `ltc.initial_tap`; avisos `ltc.hunting`, `switched_shunt.steps_on` |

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
  - `status.online_zero_mw`: una máquina sincrónica rotante (GENCLS
    con H > 0, GENROU, GENSAL, GENROE, GENSAE, sexto orden; no un SVC,
    un convertidor formador de red ni una fuente de playback, para los
    que 0 MW es lo normal; no la de la barra slack, cuya `pgen` es solo
    un valor inicial) con `pgen` = 0 y sin estado explícito (`active`
    sin fijar) queda en línea a 0 MW, girando, con su inercia, AVR y
    regulador.  Es legítimo (condensador sincrónico, reserva en giro),
    por eso es advertencia; `active = false` la saca (fuera del flujo de
    carga y disparo en t = 0, `out_of_service.hpp`) y `active = true`
    confirma que gira.  `tools/scan_online_zero_mw.py [cases/]` aplica la
    misma regla sobre los JSON sin el binario (los casos incluidos no
    tienen ninguna: g13 del Nordic es condensador sincrónico y G 02 del
    IEEE 39 es la unidad de referencia del original, ambas con
    `active = true`);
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

- `t_end` es el horizonte de la corrida: un evento en él o después es un
  error (`event.horizon`), porque la corrida lo dejaría fuera.  La línea
  de comandos rechaza esa corrida (salida 2; `--check` con `--t-end` la
  informa), y también `StabilityEnv::solve` y el oráculo (`E_INPUT`).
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
  --report r.json --protection-out prot/ [--profile cen --ntsycs-out ntsycs/]
```

- **Motor cerrado por defecto**: `GTOPT_DYN_BIN` o un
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
  `frequency_metrics.csv` y los veredictos NTSyCS de
  `ntsycs_compliance.{csv,parquet}` (`--ntsycs-out`); los calcula el
  motor. `reference`
  (costosa, `--costly`): la trayectoria contra una CSV de referencia.
- Código de salida 1 con un error de nivel 1 o un hallazgo CRITICAL.

### Bandas de parámetros (`data/param_bands.json`)

Tabla de datos, no código; cada banda lleva su fuente. Fuera de una
banda: advertencia (nunca error). Fuente principal, legible y citada
por página: Xu, Birchfield, Shetye, Overbye, *Creation of synthetic
electric grid models for transient stability studies*, IREP 2017,
fig. 10 p. 4 (rangos aceptables, según el PSS/E Program Application
Guide). Las cotas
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
<https://www.cne.cl/wp-content/uploads/2026/02/2026.01.28_NTSyCS_RES45.pdf>).

Los criterios de la NTSyCS tienen una sola fuente: el motor
(`gtopt_dyn --ntsycs 1 --ntsycs-out DIR`, `docs/ntsycs-metricas.md`).
Con `--profile cen` la revisión `ntsycs` lee su tabla
`ntsycs_compliance` (CSV o Parquet, con pyarrow) y da un hallazgo por
criterio: INFO si todas las filas cumplen (con el elemento de menor
margen), y si no la severidad de `ntsycs_engine.severity` en
`criteria.json` (CRITICAL; `voltage_settling` WARNING) con el peor
elemento, valor, límite, margen y unidad, y hasta cinco elementos más
que fallan. Un detalle "operating point" (la barra ya estaba bajo el
umbral antes de la contingencia) se señala en la acción.

| criterio | valor | artículo | dónde |
|----------|-------|----------|-------|
| `voltage_min`, `voltage_low_time`, `voltage_settling` | 0,70 p.u. a 50 ms del despeje; ≤ 1 s bajo 0,80 p.u.; ±10 % en 20 s | 5-34 | motor |
| `damping` | ζ ≥ 5 % | 5-38 / 5-39 | motor |
| `rotor_angle` | ≤ 120° respecto del eje inercial | 5-43 | motor |
| `frequency_band`, `frequency_min` | tiempos del art. 3-10; 0 s bajo 48,30 Hz | 3-10 / 5-37, 5-35 | motor |
| RoCoF | 2 Hz/s en 500 ms (advertencia) | 3-11 c) | Python, de `frequency_metrics.csv` (el motor no lo evalúa) |

**Sin la tabla** el perfil `cen` falla (CRITICAL) y pide correr de nuevo
con `--ntsycs 1 --ntsycs-out DIR`. No se recalcula en Python: las
métricas necesitan la red (tensión nominal de las barras, líneas
cercanas a la contingencia, H·S de las máquinas) y el registro de
eventos, que solo tiene el motor, y no hay enlace de Python a la
biblioteca C++; reimplementarlas sería volver a tener dos convenciones.
Invocar el motor desde aquí tampoco sirve: habría que repetir la
simulación completa, que no es una revisión barata.

La dispersión de ángulos > 180° (`angle_separation`) se mantiene: es la
revisión física de pérdida de sincronismo de todos los perfiles, no el
criterio de 120° del art. 5-43.

**`--voltage-check legacy`** (obsoleta; `FutureWarning` y un hallazgo
NOTE) vuelve a la convención anterior de Python para la tensión
(art. 5-34) y la frecuencia mínima (art. 5-35), sin leer la tabla. Las
diferencias con el motor:

| criterio | `legacy` (Python) | motor |
|----------|-------------------|-------|
| 0,70 p.u. | necesita `--t-clear` a mano; mínimo en las muestras desde t_despeje + 50 ms | despeje tomado de los eventos; interpola en t_despeje + 50 ms |
| bajo 0,80 p.u. | intervalo más largo desde t = 0, incluida la falla, entre muestras (sin interpolar) | desde el despeje, cruces interpolados; marca "operating point" |
| banda ±10 % | desviación máxima después de t_evento + 20 s respecto de la última muestra; una corrida más corta da solo una NOTE | tiempo hasta entrar sin salir a la banda en torno al promedio del último 1 s; falla si no entra |
| barras | todas las de la trayectoria | las energizadas; `ntsycs_bus_kv_min` filtra por tensión nominal |
| 48,30 Hz | nadir de cada señal de `frequency_metrics.csv` | tiempo bajo 48,30 Hz de la frecuencia del COI (u otras, `ntsycs_f_signals`) |
| amortiguamiento, ángulo 5-43, bandas 3-10 | no se evalúan | sí |

Un perfil sin `ntsycs_engine` (una tabla propia con `--criteria`) sigue
aplicando sus criterios `v_*` y `f_min_hz` de Python, sin advertencia.
`--criteria FILE` reemplaza la tabla completa.
