# Revisión crítica: código compartido y duplicado entre gtopt y gtopt-dynamics

Fecha: 2026-12-06.  Revisión de lectura (no se compiló nada); una sola
medición numérica (§3.1).  Complementa
`docs/gtopt-integration.md` (D1–D19, V1–V7, diseño del oráculo); no repite
lo que ese documento ya dice salvo para corregirlo.

Principio rector (dueño, 2026-12-06): **gtopt-dynamics vive en el
namespace `gtopt` (sub-namespaces `gtopt::stab`, …), reusa las bibliotecas
ya validadas de gtopt y no duplica nada.**  Cada pieza de estabilidad con
equivalente en gtopt se clasifica:

- **(a) idéntica** → se borra y se usa la de gtopt;
- **(b) copia divergida** → se muestran las diferencias semánticas, gana
  la validada de gtopt, se listan los sitios a migrar;
- **(c) falta en gtopt** → dónde va en gtopt, generalizada, para que
  estabilidad la consuma.

Restricciones de arquitectura (dueño): existen **los dos** front-ends,
`gtopt_stab` (CLI, archivos) y `libgtopt_stability_oracle.so` (plugin
dlopen'd por gtopt, como los solvers), sobre **un solo** motor; y el
oráculo se diseña como los entornos de CPLEX en gtopt: **se construye una
vez y se reusa** cambiando solo números.

Prefijos de cita:

| Prefijo | Árbol | Commit |
|---|---|---|
| `g:` | gtopt `origin/master` | 70769bdf49 |
| `gv:` | gtopt `ready/parallel-validators` | 7908c540d1 |
| `gc:` | gtopt `feat/coherence-p0-v2` (local, `~/tmp/wt-coh-v15`) | ecaa51c8a4 (incluye 04da1dc9a4) |
| `gpf:` | gtopt `origin/ready/pf2gtopt-dyn-schema` | 5cc7ec3e6a |
| `s:` | stability `feat/review-refactor` | c149928 |
| `sc:` | stability `feat/gtopt-case-loader` | 3ef6282 |
| `sp:` | stability `feat/protections` | a0fc355 |
| `sg:` | stability `origin/feat/gui` | 6943e05 |

---

## 0. Resumen: lista P0 primero

### 0.1 Duplicaciones P0 (bloquean la coherencia o rompen hoy)

| # | Qué | Clase | Evidencia | Arreglo |
|---|---|---|---|---|
| DUP-1 | **Regla de unión multi-archivo: 3 implementaciones con 3 semánticas** (gtopt planning, protecciones C++, GUI Python) | (b) | `g:include/gtopt/collection.hpp:166-203` (duplicado = error siempre); `sp:source/protection_library.cpp:34-62` (duplicado idéntico según `daw::to_json` = aceptado; sin chequeo de nombre); `sg:gui/server/stabgui/layers.py:105-119,210-250` (idéntico según `json.dumps(sort_keys)` con 10.0≡10; nombre repetido = error) | Una sola función C++ en gtopt (`gtopt::merge_by_uid`, §2.9) usada por planning, dinámica y protecciones; la GUI la llama vía `gtopt_stab --check` / binding, nunca la reimplementa |
| DUP-2 | **Fingerprint de red: 4 constructores de filas** (gtopt C++, stab C++, gtopt Python, GUI Python) con aritmética distinta → hashes distintos para la misma red | (b) | `gc:source/ac_network.cpp:195-281`; `sc:source/gtopt_case.cpp:541-600` (`stab_network_rows`); `gc:scripts/gtopt_check_fingerprint/_network.py:50-67`; `sg:gui/server/stabgui/fingerprint.py:53-96` | Filas **solo** desde `acpf::network_rows` de gtopt; estabilidad y GUI piden las filas a gtopt (o a `gtopt_stab --fingerprint --rows`, que llama a gtopt), nunca las recalculan desde p.u. (§3.1) |
| DUP-3 | **Reparto de Q por máquina: 2 copias divergidas** | (b) | `gc:source/ac_check.cpp:3372-3462` (solo unidades PV con `qscale>0`, sin recorte de f) contra `sc:source/gtopt_case.cpp:814-864` (todas las máquinas de la barra, f recortado a [0,1]) | Exportar `acpf::split_bus_q(...)` desde gtopt; el operating point ya lleva Q por unidad: estabilidad **no** reparte, lee `q` (§3.2) |
| DUP-4 | **Armado de `acpf::Network` y estampado π en estabilidad** (aún con su propio `solve_load_flow`, sin Q-limits, una slack, sin piso de z) | (b) | `s:source/simulation.cpp:199-362`, `s:source/models/network_dae.cpp:29-43`, `sp:source/simulation.cpp:589` (`1.0/complex{r,x}`) contra `gc:include/gtopt/ac_network.hpp` (`network_from_system`) y `gc:include/gtopt/ac_power_flow.hpp` (`branch_blocks`) | `NetworkDae` toma `acpf::BranchBlocks`; la inicialización es el PF de gtopt (o el V del operating point), no un PF propio |
| DUP-5 | **Framework de validación: tipos homónimos con semántica distinta** (`Severity` con el **orden invertido**) | (b) | `gv:include/gtopt/validation/diagnostic.hpp:39-43` (`warning=0, error=1`) contra `s:include/gtopt_stability/validate_case.hpp:56-60` (`error=0, warning=1`); además `Diagnostic`, `ValidationResult`, `CheckFamily` duplicados | Borrar los de `gtopt::stab`; las familias de `validate_case` se registran en `gtopt::CheckRegistry<CaseView>` |
| DUP-6 | **Build: módulos CMake copiados y ya divergidos; gtopt sin pin** | (b) | `s:CMakeLists.txt:8-12` ("never pinned by SHA"), `:39-46` (default `../gtopt`); `s:cmake_local/CompilerWarnings.cmake:44-45` (clang ≥ 23) contra `g:cmake_local/CompilerWarnings.cmake:44-47` (clang ≥ 22); `Ccache.cmake` 79 líneas de diferencia | Consumir `gtopt::` por paquete CMake exportado con versión + build tag; borrar las copias (§6) |

### 0.2 Defectos P0 de la integración actual (no son duplicación, pero rompen la cadena)

| # | Hallazgo | Evidencia | Escenario de falla |
|---|---|---|---|
| P0-A | **El cargador de caso gtopt no se simula**: `--gtopt-case` solo calcula el fingerprint | `sc:standalone/source/main.cpp:58-59,81-87`; `load_gtopt_case` solo lo llaman tests y `fingerprint_command` | La afirmación "P0-6 hecho" es falsa: hoy ningún punto de gtopt llega a la DAE |
| P0-B | **Enlaces DC como dos demandas con el mismo uid** (= uid del enlace) | `sc:source/gtopt_case.cpp:475-490` | En cuanto se cablee P0-A, `validate_case` rechaza el caso (`unique.uid`, `s:source/validate_case.cpp:347`) para **cualquier** red con un enlace DC; si el uid coincide con una demanda real, un `ZipLoad` de esa demanda se aplica también al enlace (`sp:source/simulation.cpp:606-614`) |
| P0-C | **Rama de impedancia cero → 1/(0+0j) en la DAE** | `sc:source/gtopt_case.cpp` copia `lb.br.r/x` crudos (modo `floor` no los modifica, `gc:source/ac_network.cpp:76-78,171`); `sp:source/simulation.cpp:589` | El PF converge (acpf aplica el piso 1e-9) y la DAE recibe `y_series = (inf, nan)`: Newton diverge en el primer paso en todo caso con acopladores/ties (DGS de pf2gtopt los tiene) |
| P0-D | **Varias islas → "more than one slack bus"** | `sc:source/gtopt_case.cpp:365` marca una slack por isla desde el punto; `sp:source/simulation.cpp:228-231` exige una | Todo punto multi-isla de `ac_check` se rechaza (D2 deja de ser "truncado": ahora es error duro) |
| P0-E | **Columna ausente o nula → valor por omisión silencioso** | `sc:source/gtopt_case.cpp:67-100`: `num` devuelve NaN, `integer` devuelve −1 | Un `status` faltante (punto viejo) da −1 ≠ 0 → **todas** las unidades en servicio; un `in_service` faltante da −1 ≠ 1 → **todas** las líneas fuera; P nulo → `pgen = NaN` sin error |
| P0-F | **Estabilidad compila contra un gtopt arbitrario**: sin SHA, `find_package(gtopt)` sin versión, fallback a `../gtopt` | `s:CMakeLists.txt:39-82` | `feat/gtopt-case-loader` incluye `<gtopt/ac_network.hpp>`, que **no existe** en gtopt master (`g:include/gtopt/` no lo tiene): construido con el default falla; construido con la rama local `wt-coh-v15`, el resultado no es reproducible por nadie más |
| P0-G | **Un `Simulation` = una corrida**: todo punto y toda contingencia reconstruyen el sistema entero | `sp:source/simulation.cpp:999-1001` ("one run per build"), `:528-875` (`build` mezcla validación, PF, armado, patrón e init) | El oráculo tal como está costaría un `build` completo por (punto × contingencia): ver §5 |

### 0.3 Propuesta de biblioteca compartida (5 líneas)

1. `libgtopt_core.so` (shared, PIC, exportada como `gtopt::core`): tipos
   básicos, índices fuertes, daw contracts, I/O (Arrow/Parquet/CSV), spdlog,
   WorkPool, sparse LU, `acpf` + `ac_network` + fingerprint, framework de
   validación, `merge_by_uid`, `PluginLoader<Kind>`.
2. `libgtopt.so` (LP/SDDP) y `libgtopt_stab_engine.so` (`gtopt::stab`: DAE,
   modelos, protecciones, `StabilityEnv`) dependen **solo** de `gtopt::core` (el
   motor, tras `PlanningNetworkView`, §4.1); nunca entre sí.
3. `gtopt_stab` (CLI) y `libgtopt_stability_oracle.so` (plugin) son front-ends
   de < 500 líneas cada uno sobre el motor; ninguna lógica fuera del motor.
4. El plugin expone una tabla de funciones C versionada (patrón
   `sparse_lu::Symbolic::Ops`), cargada por el mismo `PluginLoader` que
   solvers/NLP/LU, con build tag y build-id.
5. Pin: estabilidad fija un SHA de gtopt en `gtopt.lock`; el nightly de gtopt
   construye estabilidad en su lock y contra master.

---

## 1. Cómo consume estabilidad a gtopt hoy

### 1.1 C++ / CMake

- **Mecanismo.**  `find_package(gtopt CONFIG QUIET)` si
  `GTOPT_STABILITY_PREFER_INSTALLED` (ON por omisión), si no
  `CPMAddPackage(NAME gtopt SOURCE_DIR ${GTOPT_SOURCE_DIR})`
  (`s:CMakeLists.txt:46,69-82`).  Sin submódulo, sin FetchContent por
  URL, sin fuentes copiadas.  Se enlaza `gtopt::gtopt` PUBLIC (`:94`).
- **Pin: ninguno, por diseño.**  El comentario lo dice
  (`s:CMakeLists.txt:8-12`).  `GTOPT_SOURCE_DIR` por omisión es
  `../gtopt` (`:39-45`): el checkout principal del
  dueño, en master **con archivos sin seguimiento** (estado del git de
  esta sesión).  El paquete instalado de gtopt declara
  `COMPATIBILITY SameMajorVersion` y versión 1.3.0
  (`g:CMakeLists.txt:1028-1046`), pero master cambia ABI sin cambiar la
  versión: el `find_package` sin versión ni build tag no protege de nada.
- **Propagación de un cambio de gtopt.**  Implícita: el próximo
  configure de estabilidad ve lo que haya en el directorio.  Nadie en
  gtopt sabe que rompió estabilidad (no hay CI inversa).
- **Dependencias de terceros.**  Se heredan vía el subproyecto gtopt
  (spdlog, daw 3.31.0, strong_type, xxhash, Arrow con su pin
  `tools/dep_audit.lock`): bien.  Excepción: doctest se trae otra vez
  con `VERSION 2.5.0` **sin `GIT_TAG` SHA** (`s:test/CMakeLists.txt:17-25`),
  mientras gtopt lo fija por commit (`g:test/CMakeLists.txt:62-65`).
- **Módulos CMake copiados** (455 líneas, 7 archivos):
  `BuildTypeDefault`, `CxxStandard`, `FastLinker`, `CompilerCheck`,
  `CPM` (idénticos, clase a) y `CompilerWarnings`, `Ccache` (divergidos,
  clase b).  Efecto oculto: CMake define funciones en ámbito global, así
  que con gtopt desde fuente la `target_set_warnings` de gtopt
  (`g:CMakeLists.txt:1015`) **reemplaza** a la de estabilidad, y con gtopt
  instalado se usa la copia vieja.  El mismo árbol compila con otras
  banderas según cómo se encontró gtopt: con clang 22 y gtopt instalado,
  `-Wpedantic` marca `__COUNTER__` (que `s:test/CMakeLists.txt:24` define
  para doctest) y `-Werror` lo vuelve error; la copia de estabilidad solo
  lo silencia desde clang 23 (`s:cmake_local/CompilerWarnings.cmake:44-45`).

### 1.2 Python

- La GUI importa `gtopt_shared.atomic_write`, `safe_archive`,
  `output_reader`, `parquet` (`sg:gui/server/stabgui/runs.py:29-31`,
  `results.py:25-26`, `workspace.py:30-31`) y, por `importlib`, el módulo
  **privado** `gtopt_check_fingerprint._network`
  (`sg:gui/server/stabgui/fingerprint.py:40-45`).
- **Ninguno está declarado** en `sg:gui/server/pyproject.toml`
  (dependencies: fastapi, uvicorn, pydantic, pyarrow, numpy, jsonschema,
  python-multipart).  En un venv limpio, `import stabgui.runs` falla.
- `_network.py` existe solo en `gc:` (no en `g:`): con gtopt master la
  GUI cae **en silencio** al algoritmo propio `stabgui-net-v0`
  (`fingerprint.py:48-50,99-118`) y toda comparación con un punto de
  gtopt da `unknown`.  Dos algoritmos de hash para "la misma red" es en
  sí una duplicación (clase b): el fallback debe desaparecer y la falta
  de gtopt debe ser un error explícito.

### 1.3 Dirección de dependencias

- Hoy es **una vía**: estabilidad → gtopt.  En gtopt no hay
  `#include <gtopt_stability/...>` ni dependencia CMake (buscado en
  `g:` y `gc:`).
- Pero ya hay **acoplamiento inverso por convención**: comentarios y
  contratos de gtopt que describen a estabilidad
  (`gc:source/ac_check.cpp:3376-3377` "gtopt-dynamics's
  `split_machine_q` applies the same rule";
  `gc:include/gtopt/ac_network.hpp:9-11`).
  Un comentario no es un contrato: DUP-3 muestra que la regla ya no es
  la misma.
- El plan del oráculo agrega `include/gtopt/stability_oracle.hpp` en
  gtopt.  Eso **no** crea ciclo si la interfaz vive en `gtopt::core` y
  el motor la implementa; sí lo crea si la interfaz usa tipos del motor
  (`Contingency` de estabilidad, `Check`, márgenes) definidos en el
  repo de estabilidad.  Regla: el header de la interfaz es de gtopt y
  solo usa tipos de `gtopt::core`.

---

## 2. Inventario por componente

Columnas: dueño de la versión validada; cuántas implementaciones; clase;
fuente única propuesta.  Las líneas son de los archivos citados.

| Componente | Implementaciones | Clase | Fuente única |
|---|---|---|---|
| Índices fuertes (`Idx<Tag>`, `IndexVector`, `MaybeIdx`, `narrow_idx`) | 1 (gtopt); estabilidad define tags propios sobre ellos (`s:include/gtopt_stability/indices.hpp:39-104`) | (a) correcto | gtopt.  Pendiente menor: `OpKey{int scenario, stage, block}` (`sc:include/gtopt_stability/gtopt_case.hpp`) debe usar `ScenarioUid/StageUid/BlockUid` (`g:include/gtopt/scenario.hpp:68`, `stage.hpp:166`, `block.hpp:68`) |
| `Uid`, `Real`, `OptReal`, `Name` | 1 (gtopt, `g:include/gtopt/basic_types.hpp:39-63`) | (a) correcto | gtopt |
| Esquema de red bus/línea/gen/demanda | 2: planning (`g:include/gtopt/{bus,line,generator,demand}.hpp`) y `NetworkCase` (`s:include/gtopt_stability/network.hpp:37-100` + `json/json_network.hpp`, 238 líneas) | (b) | Planning.  `NetworkCase` queda como estructura **interna** construida solo desde el planning; `*.net.json` deja de ser entrada (sigue como volcado de depuración) |
| Contratos JSON/registro de esquema | 2 mecanismos: gtopt genera `json_contracts.json` con regex sobre los headers (`g:scripts/gtopt_shared/json_contracts.py:12,38`); estabilidad lo vuelca desde C++ (`--dump-schema`, `s:source/schema.cpp`, 889 líneas) | (c) | El mecanismo de estabilidad (introspección C++) es **mejor**: generalizarlo a `gtopt --dump-schema` en `gtopt::core` y retirar el regex.  El espejo a mano `gpf:scripts/gtopt_shared/dyn_schema.py` (292 líneas) se genera desde el registro |
| Opciones / CLI | 2: `gtopt::cli_options`/`main_options` (`g:include/gtopt/cli_options.hpp`, `--set`) y un `if (a == "--case")…` a mano (`sp:standalone/source/main.cpp:72-140`) | (b) | gtopt; en particular `--set key=value` y la precedencia JSON < `--set` < bandera |
| Logging | gtopt: spdlog (compartido salvo build sellado, `g:CMakeLists.txt:125-144`); estabilidad: **ninguno** (0 usos de spdlog en `sp:`; 15 `std::cerr`/`print`) | (c)→(a) | spdlog de gtopt, logger por componente (`gtopt.stab`); en modo plugin, el sink del host (§4.4) |
| WorkPool | gtopt (`g:include/gtopt/work_pool.hpp`); estabilidad no tiene paralelismo | (a) futuro | gtopt; los lotes de bloques/contingencias van por `AdaptiveWorkPool` |
| LU dispersa | 1 (gtopt builtin + plugins KLU/SuperLU, Eigen opcional) | (a) correcto | gtopt.  `SymbolicCache` existe y estabilidad lo usa en Chebyshev (`sp:include/gtopt_stability/chebyshev_solver.hpp:164`), no en BDF/trapecio/reinit (§5.2) |
| AC power flow (`acpf::solve`) | 1 solver; **3 armados** de `Network` (dos en gtopt antes de `gc:`; uno en `s:source/simulation.cpp:199-290`) | (b) | `gc:acpf::network_from_system` + `acpf::Solver` ligado a la topología (`g:include/gtopt/ac_power_flow.hpp:316-335`) |
| Estampado π | `gc:acpf::branch_blocks` (`gc:include/gtopt/ac_power_flow.hpp`, `BranchBlocks`) y `NetworkDae::blocks` (`s:source/models/network_dae.cpp:29-43`) | (b) | `branch_blocks` (con piso de z; la copia de estabilidad no lo tiene: P0-C) |
| Impedancia cero | **dentro de gtopt** 2 enums: `acpf::ZeroImpedance{floor,open}` (`gc:include/gtopt/ac_power_flow.hpp:115`) y `acpf::ZeroImpedanceMode{floor,open,merge}` (`gc:include/gtopt/ac_network.hpp:67`); estabilidad: ninguno | (b) en gtopt | Un solo enum en gtopt antes de que `gc:` entre a master |
| `network_from_system` | 1 (`gc:`), estabilidad lo llama (`sc:source/gtopt_case.cpp:341`) | (a) | gtopt |
| Fingerprint / filas canónicas | 4 (DUP-2) | (b) | `acpf::network_rows` + `canonical_row` de gtopt; Python solo **parsea** filas, no las calcula |
| Reparto de Q | 2 (DUP-3) | (b) | gtopt |
| Q-limits por unidad (`qmin/qmax` o ±√(smax²−P²)) | 2: `gc:source/ac_check.cpp:3455-3462` (`q_range`) y `sc:source/gtopt_case.cpp:403-412` | (a) hoy idénticas | Exportar `acpf::q_range` |
| Lector del operating point (Arrow) | `OpTable` propio por escalar (`sc:source/gtopt_case.cpp:58-125`) frente a los lectores de gtopt con guardas (`g:include/gtopt/array_index_traits.hpp:56-165`, `arrow_input_guards.hpp:34`) | (b) | Lector de gtopt; columnas requeridas = error (P0-E) |
| Escritura CSV/Parquet | gtopt (`csv_table_writer.hpp`), estabilidad la reusa (`sp:source/simulation.cpp:22`, `frequency_metrics.cpp:15`) | (a) correcto | gtopt |
| Lectura de texto/JSON comprimido | gtopt `read_text_file` + `resolve_json_file`, reusado (`sp:source/simulation.cpp:47`, `protection_library.cpp:456`) | (a) correcto | gtopt |
| Unión multi-archivo | 3 (DUP-1) | (b) | gtopt (§2.9) |
| Framework de validación | 2 (DUP-5); además `gtopt_shared.checks` (`gv:scripts/gtopt_shared/checks/finding.py`) frente al `Issue` de la GUI (`sg:gui/server/stabgui/schema.py`) | (b) | `gtopt::validation` (C++) y `gtopt_shared.checks` (Python) |
| Verificadores de coherencia V1–V7 | 2: C++ `gc:source/coherence_checks.cpp` (1 329 líneas) y Python `sg:gui/server/stabgui/coherence.py` (`_v1`…`_v7`, 342 líneas) | (b) | C++ de gtopt; la GUI muestra el informe JSON (`validation_result_to_json`), no recalcula |
| Errores (`std::expected<T, std::string>`) | ambos igual | (a) | gtopt.  Falta (c): un `gtopt::Error{code, message, context}` común; hoy los dos usan `std::string` y no se puede distinguir "dato" de "bug" en el plugin |
| Utilidades (texto, rangos) | `sim_lower` (`sp:source/simulation.cpp:78`), `split_list` (`gc:source/ac_check.cpp:84`), `sim_index_of` lineal (`sp:source/simulation.cpp:72`) | (b) menores | `gtopt/utils.hpp` |
| p.u. / bases | `acpf::impedance_base` (`gc:include/gtopt/ac_network.hpp`), `CaseOptions::sbase()` (`s:network.hpp:43`), conversiones a mano `/ sb`, `* sb` (`sc:source/gtopt_case.cpp:569-571`, `sg:fingerprint.py:86-88`) | (b) | Un header `gtopt/per_unit.hpp` con tipos `MvaBase`, `KvBase`, funciones `to_pu/from_pu`; nadie divide por `sb` a mano |
| `f_base` | solo estabilidad, 50 Hz fijo (`s:network.hpp:44`; `sc:gtopt_case.hpp:132`, sin bandera CLI) | (c) | `model_options.f_base` en gtopt (P1-4 del plan); **corrección**: el caso de 60 Hz es Perú (SEIN), no Bolivia (50 Hz) como dice `gtopt-integration.md` §4.2 |
| `bus_frequency` / métricas de frecuencia | solo estabilidad (`sp:include/gtopt_stability/frequency_metrics.hpp`) | — | Estabilidad (no es infraestructura) |
| Convertidores PF/PSS-E | solo gtopt (pf2gtopt, psse2gtopt); dentro de psse2gtopt **dos lectores RAW** (`gpf:scripts/psse2gtopt/raw_parser.py` 512 líneas, rev 32/33, y `ac_raw.py` 669 líneas, rev 32–35) y **dos escritores de `net.json`** (`gpf:scripts/pf2gtopt/stab_network.py` 167, `gpf:scripts/psse2gtopt/stab_case.py` 524) | (b) en gtopt | Un lector RAW (`ac_raw`, superconjunto); los dos escritores de `net.json` se borran cuando el cargador de planning esté cableado (P0-A) |
| Plugins (dlopen) | **3 cargadores en gtopt**: solvers (`g:source/solver_registry.cpp`, 2 047 líneas), NLP (`g:source/nlp_registry.cpp:246-277`), LU (`g:source/sparse_lu.cpp:701-757`), con `plugin_integrity.hpp` común | (b) en gtopt | `PluginLoader<Kind>` genérico antes de agregar el cuarto (oráculo): §4.3 |
| Nombres de tipos | 7 homónimos `gtopt::X` / `gtopt::stab::X`: `CheckFamily`, `Diagnostic`, `Provenance`, `Severity`, `Simulation`, `SolverStats`, `ValidationResult` | (b) | Los 5 primeros: se borran del lado stab; `Simulation` (stab) → `Simulator`/`StabilityEnv`; `SolverStats` (stab) → `DaeStats` |

### 2.9 La unión multi-archivo, en detalle (DUP-1)

Entrada mínima donde las tres implementaciones discrepan.  Archivo `a.json`
`{"edac_array":[{"uid":1,"name":"e1","delay":null}]}`, archivo `b.json`
`{"edac_array":[{"uid":1,"name":"e1"}]}`:

| Implementación | Resultado |
|---|---|
| gtopt planning (si fuera un elemento del planning) | error `non-unique uid` aunque sean idénticos (`g:include/gtopt/collection.hpp:166-203`) |
| protecciones C++ | **aceptado**: ambos parsean a `delay = nullopt` y `daw::to_json` da el mismo texto (`sp:source/protection_library.cpp:34-37,52`) |
| GUI | **error**: `{"delay": null}` ≠ `{}` en `json.dumps(sort_keys)` (`sg:layers.py:117-119,224`) |

Más diferencias:
- Nombre repetido con otro uid: gtopt y GUI dan error; protecciones C++
  no lo mira.
- Duplicado dentro del **mismo** archivo: protecciones lo deduplica en
  silencio si es idéntico (`pl_merge` con `dst` vacío,
  `sp:protection_library.cpp:487-495`); gtopt da error.
- Costo: `pl_merge` es O(n²) (`std::ranges::find` por registro,
  `:48`).

La regla §4.1 de `gtopt-integration.md` ("duplicado = error salvo hash
canónico idéntico") **no está implementada en gtopt**: el planning es más
estricto que la regla.  Hay que decidir una vez y escribirla una vez:

```cpp
// gtopt::core, include/gtopt/merge_by_uid.hpp
struct MergeConflict { std::string array; Uid uid; std::string first_file,
                       second_file; std::string kind; };  // uid | name
template<class T>                     // T con contrato daw
auto merge_by_uid(std::string_view array, Array<T>& dst, Array<T>&& src,
                  std::string_view file, MergeLog& log)
    -> std::expected<void, std::vector<MergeConflict>>;
```

- Igualdad = `daw::to_json` del **struct parseado** (como protecciones):
  es la única que no depende de la forma del texto; la GUI la consume
  llamando al motor, no recalculándola.
- Índice por uid (`flat_map`), no búsqueda lineal.
- `Planning::merge` y `merge_protection_library` pasan a usarla.

---

## 3. Divergencias semánticas nuevas (no cubiertas por D1–D19 / V1–V7)

### 3.1 El fingerprint redondeado no es una tolerancia (medido)

`canonical_row` imprime `{:.9e}` y su comentario afirma que "float noise
below 1e-10 relative does not change the hash"
(`gc:include/gtopt/ac_network.hpp:214-216`).  Es falso: un redondeo a 10
cifras cambia de lado con ruido arbitrariamente pequeño si el valor está
cerca del borde.

gtopt calcula `r = R/(V²/1)` (`gc:source/ac_network.cpp`, base 1 MVA);
estabilidad y GUI calculan `(R/(V²/100))/100` desde p.u.
(`sc:source/gtopt_case.cpp:569-571`; `sg:fingerprint.py:86-88`).
Medición (2·10⁶ líneas aleatorias, V ∈ {13.8 … 500} kV,
R ∈ [0.01, 80] Ω): **2 discrepancias, 1·10⁻⁶ por valor**.  Ejemplo:
V = 66 kV, R = 51.81500378538001 Ω → `1.189508811e-02` contra
`1.189508810e-02`.

Escala: la red SEN completa (~3 000 líneas × r, x, b ≈ 10⁴ valores)
tiene ~1 % de probabilidad de un falso "mismatch" por red y por
herramienta.  Con P0-A cableado, estabilidad **se niega a correr** ante
mismatch (`sc:source/gtopt_case.cpp:324-331`): falla aleatoria,
irreproducible al cambiar de base.

Arreglo: las filas canónicas se calculan **en un solo lugar** (gtopt, desde
los valores físicos del planning) y viajan como datos; o bien se cuantiza
a una rejilla absoluta en unidades físicas (por ejemplo r, x en
múltiplos de 1e-12 Ω/kV² con `std::round`), que es estable ante ruido
menor que medio paso.

### 3.2 Q por máquina (DUP-3)

Barra con una unidad PV (Q ∈ [−50, 50] MVAr) y una unidad PQ (Q = 10,
rango [0, 20]); el PF da Q_PV de la barra = 40 MVAr:

| | gtopt `fill_operating_point` | stab `split_machine_q` |
|---|---|---|
| Quién participa | solo PV con `qscale > 0` (`gc:ac_check.cpp:3405-3407`) | todas las máquinas de la barra (`sc:gtopt_case.cpp:821-824`) |
| Resultado | PV = 40, PQ = 10 | Σlo = −50, Σhi = 70, f = 0.75 → PV = 25, PQ = 15 |
| Fuera de rango | f sin recortar (la unidad queda fuera de su límite) | f recortado y se informa `beyond_limits` |
| Expansión no construida (`qscale = 0`) | excluida | incluida |

Hoy `split_machine_q` no tiene llamadores de producción (solo tests);
`Simulation::build` sigue repartiendo en partes iguales
(`sp:source/simulation.cpp:348-352`).  Como el operating point de gtopt
ya trae Q por unidad (`OperatingPoint::Generator::q`), la decisión
correcta es **no repartir en estabilidad**: usar `q` del punto, y borrar
`split_machine_q`.

### 3.3 El V del punto se descarta y se resuelve otro PF

`OperatingPoint::Bus` trae `vm`, `va`
(`sc:include/gtopt_stability/gtopt_case.hpp`),
pero `NetworkCase` no tiene campos de V y `Simulation::build` vuelve a
resolver su propio PF sin límites de Q (`sp:source/simulation.cpp:544`,
`:199-362`).  Si en gtopt una PV pasó a PQ por límite, estabilidad
converge a **otro** punto con la misma P.  T1 ("|ΔV| < 1e-8") no puede
pasar en ese caso.  Arreglo: el V del punto **es** la condición inicial;
el PF de estabilidad solo verifica el residuo (‖S(V) − S_esp‖ < tol) y,
si falla, es V4 declarada.

### 3.4 Otras

- **Unidad comprometida en barra desenergizada se descarta en silencio**
  (`sc:source/gtopt_case.cpp:386-389`): `continue` sin aviso; la P
  despachada por gtopt desaparece de la simulación.  Debe ser
  advertencia con MW.
- **Unidades/demandas del planning ausentes del punto**: se ignoran sin
  aviso (el bucle recorre `op.generators`, no el planning).  V4 lo debe
  contar.
- **`f_base` no viaja** (§2): `GtoptCaseOptions::f_base = 50`, el CLI no
  lo expone; un caso peruano corre a 50 Hz y ω_b sale 17 % bajo.
- **`shift` ida y vuelta rad↔deg** en tres lugares (`gc:ac_network.cpp:71,212`,
  `sc:gtopt_case.cpp:466`, `sp:simulation.cpp:592`): inocuo hoy, pero es
  la misma clase de ruido que §3.1 si entra al hash.

---

## 4. Capas, plugin y ABI

### 4.1 Capas objetivo

```
                 gtopt::core  (libgtopt_core.so, repo gtopt)
   basic_types, strict_index, json contracts + merge_by_uid, I/O,
   spdlog setup, WorkPool, sparse_lu (+ plugins), acpf + ac_network
   + fingerprint + per_unit, validation framework, PluginLoader<Kind>,
   stability_oracle.hpp (interfaz C, sin tipos del motor)
          ▲                                   ▲
          │                                   │
  libgtopt.so (LP, SDDP, ac_check,     libgtopt_stab_engine.so (repo
  ac_opf, oracle host loop)            stability; gtopt::stab: DAE,
          ▲                            modelos, protecciones, case
          │                            loader, StabilityEnv)
  gtopt (CLI)                             ▲                 ▲
                                          │                 │
                                   gtopt_stab (CLI)   libgtopt_stability_
                                                      oracle.so (plugin)
```

- El motor depende de `gtopt::core` y, **solo para el cargador de
  planning**, de `libgtopt.so` (necesita `SystemLP`/`StageLP` para
  `network_from_system`).  Para cortar esa arista, `network_from_system`
  debe aceptar una vista mínima (`PlanningNetworkView`: buses, líneas,
  generadores, demandas con sus parámetros por etapa) que vive en core;
  `SystemLP` la produce.  Así el plugin no arrastra el LP.
- **Por qué shared y no static.**  Hoy los plugins enlazan
  `gtopt::gtopt` estático en `PRIVATE`
  (`g:cmake_local/GtoptPlugin.cmake:99,131-135`;
  el propio comentario: "the plugin embeds instrumented gtopt objects").
  Para un solver eso son pocas funciones.  Para el oráculo sería media
  gtopt dentro del `.so` con **sus propios estáticos**: registro de
  plugins LU (el plugin redescubriría KLU por su cuenta), modo sellado,
  señales, el default logger en build sellado
  (`g:CMakeLists.txt:125-133`: con `GTOPT_STATIC_BUILD` spdlog es
  estático y cada `.so` tiene su registro).  Con `libgtopt_core.so`
  hay una sola copia por proceso.

### 4.2 Front-ends

| | `gtopt_stab` | `libgtopt_stability_oracle.so` |
|---|---|---|
| Entrada | archivos (planning set, dyn, protecciones, eventos) + CLI | tabla de funciones C, datos en memoria |
| Crea | `StabilityEnv` desde archivos | `StabilityEnv` desde `PlanningNetworkView` + archivos dyn |
| Salida | trayectorias, CSV, informe JSON | métricas (+ sensibilidades) en buffers del llamador |
| Lógica propia | parseo de CLI, escritura de archivos | traducción C ↔ C++ |

Ninguno de los dos contiene reglas de modelo, validación ni unión.

### 4.3 Reuso de la maquinaria de plugins de gtopt

Lo que ya existe y sirve **tal cual**:
- descubrimiento cerrado por omisión (`<prefix>/lib/gtopt/plugins/`,
  `GTOPT_PLUGIN_DIR` solo dentro del árbol, `--allow-external-plugins`)
  vía `closed_plugin_search_dirs`/`sealed::plugin_search_dirs`
  (`g:source/nlp_registry.cpp:144-150`);
- integridad: build-id manifest, build tag, runpath shadowing,
  `PluginCheckMode` (`g:include/gtopt/plugin_integrity.hpp:39-375`);
- `gtopt_plugin_build_tag` y `gtopt_plugin_linked_libraries` comunes
  (`g:cmake_local/GtoptPlugin.cmake:95-101`).

Lo que está **triplicado** y hay que generalizar antes del cuarto tipo:
- la secuencia "dlopen → dlsym de `*_abi_version` → comparar → build
  tag" existe en `solver_registry.cpp:795-849`, `nlp_registry.cpp:246-277`
  y `sparse_lu.cpp:701-757`, cada una con su prefijo (`libgtopt_solver_`,
  `libgtopt_nlp_`, LU) y su mensaje.
- Propuesta: `template<class Kind> class PluginLoader` en core, con
  `Kind::prefix`, `Kind::abi_symbol`, `Kind::abi_version`,
  `Kind::entry_symbol`, `Kind::Entry` (tipo del puntero), y un
  `PluginRegistry<Kind>` con carga perezosa y `probe()`.  Los tres
  registros actuales pasan a ser instancias; el oráculo es la cuarta
  (`libgtopt_stab_*.so`).  `cmake_local/GtoptPlugin.cmake` gana
  `gtopt_add_plugin(KIND stab ...)`.

### 4.4 Qué cruza la frontera

gtopt ya usa dos estilos:
- solvers: factoría `extern "C"` que devuelve una clase C++ virtual
  (`SolverBackend`), protegida por `k_solver_abi_version = 20`
  (`g:include/gtopt/solver_backend.hpp:48`) + build tag;
- LU: tabla de punteros a función con `abi` y tipos C++ del layer
  (`g:include/gtopt/sparse_lu_backend.hpp:35-74`).

Para el oráculo, **tabla C** (estilo LU) con POD puro, porque el motor se
construye en otro repo, a otro ritmo, y la frontera debe sobrevivir a un
cambio de `std::expected`/`flat_map`/libstdc++:

```c
/* include/gtopt/stability_oracle.h  (gtopt::core, C puro) */
#define GTOPT_STAB_ORACLE_ABI 1
typedef struct { const double* p; size_t n; } gso_dspan;
typedef struct { const int64_t* p; size_t n; } gso_ispan;
typedef void (*gso_log_fn)(void* ctx, int level, const char* msg, size_t n);
typedef struct gso_env gso_env;          /* opaco */
typedef struct {
  uint32_t abi, struct_size;
  uint64_t capabilities;                 /* bits: transient, rocof, nadir,
                                            small_signal, sensitivities */
  int  (*create)(const gso_network_view*, const char* const* dyn_files,
                 size_t n_files, gso_log_fn, void* log_ctx,
                 gso_env** out, char* err, size_t err_n);
  void (*destroy)(gso_env*);
  int  (*set_injections)(gso_env*, gso_ispan uids, gso_dspan p_mw,
                         gso_dspan q_mvar);
  int  (*set_unit_status)(gso_env*, gso_ispan uids, const uint8_t* on);
  int  (*set_vset)(gso_env*, gso_ispan uids, gso_dspan vset_pu);
  int  (*set_taps)(gso_env*, gso_ispan line_uids, gso_dspan tap,
                   gso_dspan shift_deg);
  int  (*set_contingency)(gso_env*, int64_t contingency_uid);
  int  (*evaluate)(gso_env*, uint64_t checks, gso_metrics* out,
                   gso_sens* sens_or_null, char* err, size_t err_n);
  size_t (*workspace_bytes)(const gso_env*);
} gso_ops;
const gso_ops* gtopt_stab_oracle_ops(void);   /* símbolo de entrada */
```

- **Excepciones**: ninguna cruza; el lado del plugin atrapa todo y
  devuelve código + mensaje.
- **Asignadores**: el plugin nunca libera memoria del host ni al revés;
  buffers de salida los da el llamador (`gso_metrics` tamaño fijo,
  `gso_sens` con capacidad declarada).  Con jemalloc enlazado solo en el
  ejecutable `gtopt` (CLAUDE.md), esto evita `free` cruzados.
- **Logs**: `gso_log_fn` llega en `create`; el motor registra un sink de
  spdlog que reenvía al host.  En build sellado (spdlog estático por
  `.so`) es el único modo de que los mensajes lleguen al log de gtopt.
- **Versionado**: `abi` exacto + `struct_size` (extensión hacia atrás
  agregando campos al final) + build tag de gtopt::core (el mismo
  chequeo de los solvers).  `capabilities` reemplaza a "probar y ver".
- La interfaz C++ `StabilityOracle` de `gtopt-integration.md` §7.5 se
  conserva **dentro** de gtopt como envoltorio RAII sobre `gso_ops`; no
  cruza el dlopen.

### 4.5 Pruebas de los dos front-ends contra el mismo motor

1. `gtoptStabTests` prueba el motor (`StabilityEnv`) directamente: es
   donde viven todas las pruebas de modelo, unión, validación.
2. Prueba de paridad en el repo de estabilidad: el mismo caso por
   `gtopt_stab` (subproceso, informe JSON) y por el plugin cargado con
   `PluginLoader<StabKind>` de gtopt::core → métricas **bit a bit**
   iguales.
3. En gtopt: un plugin falso (`libgtopt_stab_fake.so`, construido en el
   árbol de pruebas de gtopt) prueba el bucle del host (filas monótonas,
   parada tras iteración limpia) sin depender del repo de estabilidad.
4. El nightly de gtopt construye estabilidad en su `gtopt.lock` **y**
   contra master, y corre 2 + la paridad (§6).

---

## 5. El oráculo como entorno reusable (`StabilityEnv`)

### 5.1 El modelo a copiar, en gtopt

- `LinearInterface`: se arma una vez, se cambian números (`set_obj_coeff`,
  cotas, rhs; `g:include/gtopt/linear_interface.hpp:1552`) y se
  re-resuelve; el backend se puede liberar y reconstruir con replay
  (`release_backend`/`ensure_backend`, `:474,944`; fases
  `Frozen → BackendReleased → Reconstructed`, `:604-618`).
- Base guardada en vez de LP vivo (`g:include/gtopt/basis.hpp:55`), y la
  cadena de aperturas `per_scene`: un clon por (escena, fase), cada
  apertura arranca de la base de la anterior
  (`g:source/sddp_aperture_pass.cpp:1150-1234`).
- `acpf::Solver`: árbol/lazos y orden de Newton construidos **una vez por
  topología**, `solve` const y thread-safe, reusado por todos los bloques
  de una etapa (`g:include/gtopt/ac_power_flow.hpp:316-335`).  Es
  exactamente el patrón que estabilidad no usa: llama a `acpf::solve`
  suelto hasta 30 veces por build (`sp:source/simulation.cpp:292-316`).

**No existe en gtopt un pool genérico de entornos** (búsqueda de
`env_pool`, `keep_warm`, `EnvPool` en `g:source`, `g:include`,
`g:plugins`: nada).  Los entornos CPLEX se crean y destruyen por uso
(`g:plugins/cplex/cplex_solver_backend.hpp:46-60`, `CplexEnvLp`), y la
regla del dueño ("adaptive pools never block": objetivo de núcleos
físicos que se mantienen calientes, crecer bajo demanda sin esperar,
cerrar al devolver bajo presión de memoria) es una **política**, no un
código.  Antes de escribir el pool del oráculo hay que escribir
`gtopt::ResourcePool<Env>` en core (objetivo de retención, creación
inmediata de extras, cierre al devolver, cuenta en el `memory_clamp`
de `g:include/gtopt/work_pool.hpp:349-371`, estadísticas para
`gtopt_monitor`), y usarlo **también** para entornos de solver si se
miden más baratos.  Un pool por tipo de recurso sería la duplicación que
el dueño prohíbe.

### 5.2 Qué se reconstruye hoy y no debe

| Pieza | Hoy | Debe ser | Evidencia |
|---|---|---|---|
| Parseo del caso + unión de archivos | por `build` | por corrida | `sp:source/simulation.cpp:156-197` |
| Validación tier-1 | por `build` | por corrida (y por cambio estructural) | `:538-543` |
| PF de inicialización | por `build`, frío o DC, hasta 30 rondas, `acpf::solve` suelto | por punto, **caliente desde el V anterior**, con `acpf::Solver` por topología | `:199-362`, `:544` |
| Dispositivos (máquinas, controles, cargas, protecciones), `DaeContext` | por `build`; guardan estado del punto en miembros (`m_vref_`, `m_pref_`, `m_e_`; `sp:source/models/control_dae.cpp:211,360,450`, `machine_dae.cpp:355`) | estructura por corrida; los valores de init en el **workspace** | `:600-850` |
| Patrón del Jacobiano + scatter map | `finalize` por `build` | por topología | `sp:source/dae_problem.cpp:216-306` |
| Análisis simbólico LU | por `run`: integrador `setup` + `reinit_lu.setup` + `projector.setup` = hasta 3 análisis del **mismo** patrón, sin `SymbolicCache` (solo Chebyshev lo usa) | uno por topología, compartido read-only | `sp:source/simulation.cpp:1004-1020`; `sp:include/gtopt_stability/dae_solver.hpp:142,181`; `chebyshev_solver.hpp:164` |
| Admitancias de rama | **en cada residuo y cada Jacobiano**: `blocks(br)` hace 3 divisiones complejas por rama (`/t2`, `/conj(t)`, `/t`) | por topología/tap; recalcular solo la rama conmutada | `sp:source/models/network_dae.cpp:29-43,79-88,108-113` (el perfil del dueño: `__divdc3` 6–14 %) |
| Re-ejecución | prohibida: `"one run per build"` | N contingencias por punto desde un snapshot del estado inicializado | `sp:source/simulation.cpp:999-1001` |
| Trayectoria | todas las incógnitas en cada muestra, `vector<vector<double>>` (una asignación por muestra) + un `std::string` por incógnita | modo oráculo: solo métricas | `sp:include/gtopt_stability/simulation.hpp:114-130`; `sp:source/simulation.cpp:1030,1055,1112` |
| Proyección "consistent output" | por `run` (duplica el tiempo: 1.18 s vs 0.54 s en la falla SEN, dato del dueño) | apagada en modo oráculo | `:1018-1024` |

Lo que ya está bien y se reusa: el cambio de topología por conmutación
mantiene el patrón fijo (rama disparada estampa ceros, dispositivo fuera
congela incógnitas) y solo refactoriza
(`sp:include/gtopt_stability/switching.hpp:15-21`).  **Ese es el
mecanismo** para `set_unit_status` y `set_contingency`: ningún cambio de
estado de unidad o de rama reconstruye nada.

### 5.3 API propuesta

```cpp
namespace gtopt::stab
{
class StabilityModel;   // inmutable, compartido read-only entre hilos:
                        // caso unido, topología, patrón, Symbolic, grafos
                        // de bloques, tablas de protección, contingencias,
                        // mapa reducido↔completo y factores de participación
class StabilityEnv      // uno por hilo, del ResourcePool
{
public:
  explicit StabilityEnv(std::shared_ptr<const StabilityModel>);
  void set_injections(std::span<const Uid>, std::span<const double> p_mw,
                      std::span<const double> q_mvar);
  void set_unit_status(std::span<const Uid>, std::span<const std::uint8_t>);
  void set_vset(std::span<const Uid>, std::span<const double>);
  void set_taps(std::span<const Uid>, std::span<const double> tap,
                std::span<const double> shift_deg);
  void set_contingency(Uid);         // restaura el snapshot inicializado
  void set_options(const EnvOptions&);
  [[nodiscard]] std::expected<PointState, Error> solve_point(); // PF caliente
                                                                // + init DAE
  [[nodiscard]] std::expected<Metrics, Error> simulate(ChecksMask,
                                                       Sensitivities*);
  [[nodiscard]] std::size_t workspace_bytes() const noexcept;
};
}
```

- Clave del modelo = fingerprint de red (§3.1, ya corregido) + hash de la
  biblioteca dyn + lista de contingencias.  Otra topología **estructural**
  (líneas nuevas, no aperturas) = otro modelo.
- `solve_point` guarda `V`, `z₀` en el workspace; `set_contingency`
  restaura `z₀` por copia (8 481 doubles = 68 KB), no re-inicializa.

### 5.4 Presupuesto de memoria (estimación, a medir)

SEN: n = 8 481 incógnitas.  Supuestos: ~8 no ceros por fila (≈ 68 k nnz)
y relleno LU 3–4× con el orden de la LU builtin.

| Ítem | Por workspace |
|---|---|
| Vectores de estado/historia (BDF hasta orden 5 + Newton, ~15 vectores) | 15 × 8 481 × 8 B ≈ 1.0 MB |
| Valores del Jacobiano | 68 k × 8 B ≈ 0.5 MB |
| LU numérica (200–270 k entradas, valor + índice) | ≈ 2.4–3.3 MB |
| Snapshot `z₀`, V, métricas | < 0.2 MB |
| Ventanas Chebyshev (si se usan; ~16 nodos × 2 vectores) | ≈ 2.2 MB |
| **Total** | **≈ 4–7 MB** |

Compartido (modelo): patrón, `Symbolic`, dispositivos, grafos ≈ 10–50 MB.
En un host de 20 núcleos: ≈ 50 + 20 × 7 ≈ 0.2 GB, **< 1 %** de los
≈ 25 GiB del SDDP CEN 2y.  En cambio la trayectoria completa actual, a
1 ms durante 10 s, son 10⁴ × 8 481 × 8 B ≈ **680 MB por simulación**:
con 20 hilos, 13 GB.  Desactivarla en modo oráculo no es optimización
opcional, es condición de viabilidad.

Del init de 88 ms en el SEN (dato del dueño), no se pudo separar sin
perfilar.  Por la estructura del código, reusable = parseo + validación +
armado de dispositivos + `finalize` + análisis simbólico; por punto =
PF numérico (caliente: 1–3 Newton) + init de dispositivos + una
refactorización.  Medir con el build RelWithDebInfo antes de prometer
cifras.

### 5.5 Cambios, ordenados por ganancia (CPU/memoria)

| # | Cambio | Dónde | Ganancia |
|---|---|---|---|
| R1 | Modo oráculo sin trayectoria ni proyección de salida; métricas en línea | `sp:source/simulation.cpp:1004-1112`, `simulation.hpp:114-130` | memoria ÷ 100+, tiempo ÷ 2 |
| R2 | Permitir N `run` por build: snapshot/restore de `z₀`; quitar `m_ran_` | `sp:source/simulation.cpp:999-1001` | contingencias sin rebuild |
| R3 | Separar `StabilityModel` (inmutable) de `StabilityEnv` (estado): sacar valores de init (`m_vref_`, `m_pref_`, …) de los dispositivos al workspace | `sp:source/models/*.cpp` (ver §5.2) | modelo compartido entre hilos |
| R4 | `SymbolicCache` compartido para integrador, reinit y proyector | `sp:source/simulation.cpp:1004-1020`, `dae_solver.cpp:75-88` | 2–3 análisis menos por corrida |
| R5 | Cachear las 4 admitancias por rama; invalidar al conmutar/tap | `sp:source/models/network_dae.cpp:29-43,79-113` | 6–14 % del residuo |
| R6 | PF por `acpf::Solver` de la topología, caliente desde el V anterior; o directamente el V del punto (§3.3) | `sp:source/simulation.cpp:199-362` | 30 rondas frías → 1–3 Newton |
| R7 | `set_unit_status` por máscara (mecanismo de `switching.hpp`), nunca `build` | `sp:source/switching.cpp` | sin reconstrucción por commitment |
| R8 | `ResourcePool<Env>` en core + monitor | g: nuevo `include/gtopt/resource_pool.hpp` | workspaces sin realocar |

---

## 6. Versiones y pines

Hoy: nada asegura que los dos repos usen el mismo gtopt (§1.1).  Lo que
sí coincide por herencia: C++26, daw 3.31.0, spdlog 1.17.0, Arrow con su
pin (`tools/dep_audit.lock`), porque estabilidad construye gtopt como
subproyecto.  Lo que diverge: doctest (sin SHA), banderas de warnings y
ccache (copias de CMake), y el compilador (nada obliga a que el plugin y
el host usen el mismo; solo el build tag lo detectaría al cargar).

Mecanismo propuesto:
1. `gtopt.lock` en estabilidad: SHA de gtopt + `k_stab_oracle_abi`.
   `CMakeLists.txt` lo lee; con `GTOPT_SOURCE_DIR` verifica que el HEAD
   del checkout **sea** ese SHA (o descendiente, con aviso).
   Sin `GTOPT_SOURCE_DIR`, CPM baja exactamente ese SHA.  Se acabó el default del checkout local.
2. gtopt exporta `gtoptConfig.cmake` con `GTOPT_GIT_SHA` y
   `GTOPT_BUILD_TAG`; `find_package(gtopt 1.3 CONFIG REQUIRED)` +
   comprobación del SHA.
3. Estabilidad borra sus `cmake_local/*` y `cmake/*` e incluye los de
   gtopt (`${gtopt_SOURCE_DIR}/cmake_local`, o instalados con el
   paquete).
4. Nightly de gtopt (`tools/nightly_full.sh`): construir estabilidad en
   su lock (verde obligatorio) y contra master (informativo; rojo =
   issue antes de que estabilidad suba el lock).
5. Subir el lock es un commit propio en estabilidad, nunca implícito.

---

## 7. Proyector reducido↔completo y oráculo: crítica

Diseño en discusión: gtopt resuelve la red reducida (~10× menor), las
inyecciones se proyectan a la red completa, PF AC con slack
distribuida, y los duales vuelven por regla de la cadena por el mapa
#958.

Lo que el código soporta hoy:
- slack distribuida en acpf: **sí**
  (`g:include/gtopt/ac_power_flow.hpp:101-120,245,282`);
- mapa verificado completo↔reducido: **sí, en Python**
  (`gc:scripts/gtopt_reduce_network/_network_map.py`, reglas M1–M3,
  A1–A3).

Bloqueos, en orden:
1. **El mapa #958 solo vale para reducciones hechas por
   `gtopt_reduce_network`.**  M3 exige que cada elemento del caso
   completo esté en el reducido **con el mismo uid**
   (`_network_map.py`, docstring M3).  Los casos CEN reales (plp_2y,
   PCP) no salen de esa reducción: vienen de plp2gtopt/plexos2gtopt
   con uids PLP, y la red completa vendría de pf2gtopt con uids
   **secuenciales** (`gpf:scripts/pf2gtopt/gtopt_writer.py:118,182`).
   No hay mapa entre esos dos espacios de uid.  Requisito previo: uids
   estables en pf2gtopt (`stable_uid` de cen2gtopt) y una tabla
   central PLP ↔ unidades PF.
2. **El mapa no tiene consumidor C++.**  El oráculo y el proyector son
   C++; hace falta un lector del mapa en core (clase c).
3. **Las cuotas de demanda son estáticas.**  A1 compara `lmax`
   escalares; los campos por bloque dan solo advertencia.  Proyectar la
   demanda de una barra reducida a sus barras completas con cuotas fijas
   ignora que los perfiles de cada barra difieren por bloque: el error se
   propaga al flujo de cada corredor.  Las cuotas deben ser por bloque
   (o por perfil), y V4 debe medir el error proyectado.
4. **Flujo de corredor ≠ Σ flujos de sus miembros** cuando hay lazos
   dentro de un clúster: el chequeo "corredor" debe comparar la suma de
   miembros en la red completa con el límite del corredor, no con el
   flujo reducido.
5. **Duales por regla de la cadena.**  ∂g_full/∂P_r = Σ_{i∈r} PTDF(i)·s_i
   es lineal solo con cuotas s_i fijas y PTDF de la red completa en el
   punto: exige una factorización de la red completa en gtopt (o en el
   motor) por etapa; memoria a contar junto al SDDP.  Con slack
   distribuida, el PTDF debe referirse a la misma distribución que el
   PF, si no los cortes vuelven con sesgo.
6. **Contingencias con uids completos** no tienen variable en el LP
   reducido: el corte debe expresarse vía LODF/PTDF completo sobre las
   inyecciones reducidas; `Contingency` de gtopt referencia líneas del
   planning cargado (reducido).
7. **El fingerprint del punto**: `ac_check` emite el punto sobre la red
   reducida; el cargador exige igualdad de fingerprint con el planning
   (`sc:gtopt_case.cpp:324-331`).  El proyector debe emitir un punto
   **nuevo**, con el fingerprint de la red completa y la procedencia
   (fingerprint reducido + mapa).

Orden de construcción: (1) uids estables + tabla PLP↔PF → (2) lector C++
del mapa en core → (3) proyector de inyecciones con cuotas por bloque y
V4 cuantitativa → (4) PF completo con slack distribuida en
`StabilityEnv::solve_point` → (5) oráculo sin cortes (solo veredictos) →
(6) PTDF/LODF completo y cortes por regla de la cadena.

---

## 8. Duplicación entre las ramas de los últimos días y orden de merge

### 8.1 Solapes

| Tema | Ramas | Conflicto |
|---|---|---|
| Framework de validación | `gv:` (gtopt) y `s:validate_case.hpp` (stab, adaptador local "until its API is published") | DUP-5; `Severity` invertido |
| Coherencia V1–V7 | `gc:source/coherence_checks.cpp` y `sg:stabgui/coherence.py` | dos implementaciones |
| Fingerprint | `gc:` C++ y Python, `sc:` C++, `sg:` Python | DUP-2 |
| Unión | `g:` planning, `sp:` protecciones, `sg:` capas | DUP-1 |
| Q por máquina | `gc:ac_check.cpp`, `sc:gtopt_case.cpp` | DUP-3 |
| Esquema dyn | `s:schema/registry.json` (generado) y `gpf:gtopt_shared/dyn_schema.py` (a mano) | espejo |
| Archivos calientes en estabilidad | `sp:`, `ibr`, `review` (WIP), `sc:` tocan `simulation.cpp`, `json_dynamic.hpp`, `validate_case.cpp`, `schema.cpp` | `~/tmp/wt-stab-ibr` está **a mitad de un merge** de protecciones con `UU` en `simulation.cpp` y `json_dynamic.hpp`; `~/tmp/wt-stab-review` tiene 1 362 líneas sin commit en 18 archivos (incl. `block_kernels.cpp` nuevo) |
| `net.json` | `gpf:` lo escribe (2 escritores); `sc:` lo vuelve innecesario | rama pf2gtopt 108 commits detrás de master |
| `feat/coherence-p0` (v1) y `scratch/coherence-v15` | superadas por `-v2` | borrar para que nadie construya sobre ellas |

### 8.2 Orden de merge que minimiza el churn

1. gtopt `ready/parallel-validators` (3 commits sobre master).
2. gtopt: commit nuevo que unifica `ZeroImpedance`/`ZeroImpedanceMode`
   y cambia el fingerprint a filas calculadas una sola vez (§3.1)
   **antes** de que `gtopt-network-v1` se publique; si no, se publica
   `v2` a la semana.
3. gtopt `feat/coherence-p0-v2` (rebase sobre 1–2).
4. estabilidad: commitear y cerrar el WIP de `review-refactor`
   (`wt-stab-review`) y mergearlo; agregar `gtopt.lock` = SHA de 3.
5. estabilidad: borrar `Severity/Diagnostic/ValidationResult/CheckFamily`
   locales y portar `validate_case` a `gtopt::CheckRegistry` (mecánico).
6. estabilidad `feat/gtopt-case-loader`, con P0-A…P0-E corregidos.
7. estabilidad `feat/protections`, con `merge_protection_library` sobre
   `gtopt::merge_by_uid`; luego `feat/ibr-models` (resolver ahí el
   merge a medias, no en paralelo).
8. estabilidad `feat/gui`: borrar fallback de hash, V1–V7 y unión en
   Python; declarar `gtopt-scripts` como dependencia.
9. gtopt `ready/pf2gtopt-dyn-schema`: rebase (108 detrás), quitar los
   escritores de `net.json`, uids estables, `dyn_schema.py` generado.
10. estabilidad `feat/dsl-compiler` (WIP sin pruebas) al final.

---

## 9. Licencias y empaquetado

- Estabilidad declara la misma licencia dual que gtopt
  (`s:LICENSING.md:3-8`) pero **no incluye** `LICENSE` ni
  `LICENSE-COMMERCIAL.md`: remite a los de gtopt.  Cada repo
  distribuido necesita sus propios archivos de licencia y la declaración
  de titularidad que hace posible la licencia comercial.
- `sg:gui/server/pyproject.toml` declara `license = "AGPL-3.0-or-later"`
  a secas, contra el SPDX dual de cada archivo: corregir a la expresión
  dual.
- Código portado de PowerSimulationsDynamics.jl (BSD-3) y TOPS (MIT)
  (`s:LICENSING.md:16-19`): compatibles con AGPL y con comercial, pero
  la distribución binaria comercial debe incluir esos avisos (un
  `THIRD_PARTY_NOTICES` empaquetado con `gtopt_stab` y con el plugin).
- KLU (LGPL-2.1) como plugin dlopen: correcto.  Riesgo: un build
  sellado/estático (`GTOPT_STATIC_BUILD`) que lo enlazara estático
  traería obligaciones de re-enlace; dejarlo explícitamente fuera del
  build estático.
- Ipopt (EPL-2.0) como plugin NLP: separado, aceptable; no enlazarlo
  nunca en `gtopt::core`.
- El plugin del oráculo: mismo titular y misma licencia que gtopt; sin
  conflicto.  Un servicio remoto (backend gRPC) activa AGPL §13 (ya
  señalado en `gtopt-integration.md` §7.5).

---

## 10. Plan de migración (namespace, directorios, pasos)

Estado de namespaces: estabilidad ya está en `gtopt::stab` (36
aperturas de namespace, `gtopt::stab::{cheb,dense,detail}`); no hay
namespace propio de primer nivel.  Lo que falta es borrar lo duplicado
y alinear la ruta de headers.

Pasos, cada uno con las dos suites verdes:

| Paso | Repo | Cambio | Pruebas que lo cubren |
|---|---|---|---|
| M1 | g | `PluginLoader<Kind>` + `ResourcePool<Env>` + `merge_by_uid` + `per_unit.hpp` en `include/gtopt/`, sin cambiar comportamiento; los 3 registros de plugins pasan a ser instancias | las de solver/NLP/LU existentes |
| M2 | g | Partir `gtopt` en `gtopt_core` (shared) + `gtopt` (LP); `PlanningNetworkView` | ctest completo de gtopt |
| M3 | s | `gtopt.lock`; borrar `cmake_local/`, `cmake/`; enlazar `gtopt::core` | `gtoptStabTests` |
| M4 | s | Borrar tipos de validación locales; familias en `CheckRegistry` | `test_validate_case`, `test_validation` |
| M5 | s | `NetworkDae` usa `acpf::branch_blocks`; admitancias cacheadas | `test_jacobian` (bit a bit contra la copia vieja antes de borrarla: T3) |
| M6 | s | Cargador de planning cableado en `Simulation`; V del punto como init; `net.json` solo volcado | T1, T4, `test_gtopt_case` |
| M7 | s | `StabilityModel`/`StabilityEnv`; R1–R7 | nuevas: N contingencias = N builds bit a bit |
| M8 | s | `libgtopt_stab_engine` + `gtopt_stab` + plugin | paridad CLI↔plugin (§4.5) |
| M9 | g | Bucle del host con plugin falso | test del bucle |
| M10 | s/g | Ruta de headers `include/gtopt/stab/…` (opcional, cosmético) | compilación |

---

## 11. Tamaño del problema

Conteo de líneas duplicadas o paralelas (archivos citados; `wc -l`):

| Bloque | Líneas | Archivos |
|---|---|---|
| CMake copiado (`cmake_local/*`, `cmake/*` de estabilidad) | 455 | 7 |
| `NetworkCase` + contratos (`network.hpp`, `json_network.hpp`) | 238 | 2 |
| PF propio (`solve_load_flow`) | 164 | 1 |
| Tipos de validación locales (parte de `validate_case.hpp`) | ~80 | 1 |
| `stab_network_rows`, `split_machine_q`, `OpTable` | 197 | 1 |
| Estampado π propio | 15 | 1 |
| Unión de protecciones (`pl_merge` y su plomería) | ~100 | 1 |
| CLI a mano | ~140 | 1 |
| **Subtotal C++/CMake en estabilidad** | **≈ 1 390** | **≈ 15** |
| GUI: fingerprint (165), capas/unión (616), coherencia (342), checks (250) | 1 373 | 4 |
| gtopt: `dyn_schema.py` a mano (292), 2 escritores `net.json` (691), 2º lector RAW (512 solapadas con `ac_raw.py`) | ≈ 1 495 | 4 |
| gtopt: 3 cargadores de plugins (secuencia dlopen/ABI/tag repetida) | ≈ 150 | 3 |
| **Total** | **≈ 4 400 líneas** | **≈ 26 archivos** |

No todo se borra: la GUI necesita una capa de presentación y el lector
RAW de rev 32/33 puede quedar como alias del completo.  Lo que **sí**
se borra entero: CMake copiado, PF propio, tipos de validación, filas de
fingerprint, reparto de Q, `OpTable`, estampado π, fallback de hash,
V1–V7 en Python, los dos escritores de `net.json` y el espejo a mano del
esquema: ≈ 2 800 líneas.
