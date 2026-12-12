# Integración gtopt ↔ gtopt-dynamics: revisión crítica y plan

Fecha: 2026-12-06.  Ramas revisadas: gtopt `master` (70769bdf49) y
`origin/ready/pf2gtopt-dyn-schema` (aeaa110e4f); gtopt-dynamics
`origin/feat/review-refactor` (c149928), con un vistazo a
`feat/f5-models-importers`.  Es una revisión de lectura: no se compiló
ni se corrió nada.  Toda afirmación sobre el código cita `archivo:línea`.
"No encontrado" significa que se buscó y no existe.

Prefijos de las citas: `g:` = gtopt master, `gpf:` = gtopt
`origin/ready/pf2gtopt-dyn-schema`, `s:` = gtopt-dynamics
`origin/feat/review-refactor`.

Pregunta del dueño: integrar ambos pronto, como maestro–esclavo o como
herramientas escalonadas, **asegurando modelos coherentes**: mismas
líneas, mismas unidades, mismos costos y mismos parámetros para AC, flujo
de potencia, commitment y lo demás.

---

## 0. Resumen ejecutivo

1. **Ya hay una base técnica compartida, y es más de lo que dice la
   documentación.**  gtopt-dynamics enlaza `gtopt::gtopt`
   (`s:CMakeLists.txt:66-94`).  Su flujo de potencia de inicialización
   **es** el `acpf::solve` de gtopt (`s:source/simulation.cpp:194-357`) y
   su DAE resuelve con la LU builtin de gtopt
   (`s:include/gtopt_stability/dae_solver.hpp:21,39`).  Reusa también
   los índices fuertes (`s:include/gtopt_stability/indices.hpp:34-37`)
   y los contratos daw_json.  La regla "LU builtin en todas partes" ya se
   cumple.

2. **El problema de coherencia está en los datos, no en el álgebra.**
   Hoy un convertidor escribe **dos copias paralelas** de la misma red:
   - el planning de gtopt (Ω, kV, MW): `gpf:scripts/pf2gtopt/gtopt_writer.py:152-172`;
   - un `NetworkCase` reducido de estabilidad (p.u. sobre `s_base`):
     `gpf:scripts/pf2gtopt/stab_network.py:94-248` y
     `gpf:scripts/psse2gtopt/stab_case.py:160-400`.

   Las dos copias pueden divergir: reparaciones de impedancia (`z_floor`),
   islas descartadas, slack degradada, P de generadores desde `pgini` en
   vez del despacho de gtopt.  Ningún código comprueba que coincidan.  El
   campo `planning` del dyn.json se guarda y **no se usa**
   (`s:include/gtopt_stability/dynamic.hpp:370`).

3. **gtopt-dynamics no puede leer un planning de gtopt ni un punto de
   operación de gtopt.**  No hay código que lleve una solución por
   bloque (`generation_sol`, `status_sol`, `vac_sol`) a un caso de
   estabilidad.  gtopt sí tiene un chequeo AC por bloque
   (`g:include/gtopt/ac_check.hpp:8-70`) y una AC-OPF
   (`g:include/gtopt/ac_opf.hpp:1-31`).  Esas son las piezas para
   construir el puente.

4. **La carga multi-archivo de gtopt *agrega*, no *sobrescribe*.**
   - Los arreglos de elementos se concatenan (`g:include/gtopt/utils.hpp:231-251`,
     `g:source/system.cpp:1211-1250`).
   - Un uid o nombre repetido es un error fatal
     (`g:include/gtopt/collection.hpp:166-203`).
   - Las opciones son "el último gana" por campo
     (`g:docs/planning-options.md:1260-1279`).

   Es la base correcta para una **biblioteca de modelos por archivos**:
   un elemento tiene una sola definición y las extensiones se enlazan por
   uid.  Falta un mecanismo explícito de *override* con procedencia.  La
   sección 4.1 lo diseña.

5. **Las redes no son las mismas en los casos CEN.**  El SDDP 2y y el
   PCP corren sobre redes reducidas de unas 245 barras.  La estabilidad
   necesita la red DIgSILENT completa.  Hace falta un mapa explícito y
   verificado (§4.6).  Sin él, "mismas líneas" no se puede cumplir.

6. **Optimización y oráculo** (§6–§7):
   - la AC-OPF de gtopt (Ipopt/SLP), en modo `validate`, da la condición
     inicial factible;
   - para la TSC-OPF: SIME primero, cortes por sensibilidad después, DAE
     simultánea nunca en producción;
   - estabilidad en gtopt: un filtro agregado (inercia, RoCoF, nadir) en
     SDDP y un oráculo completo en bucle externo en el MIP de operación,
     detrás de una interfaz `StabilityOracle` con tres backends (en
     proceso, memoria compartida, servicio).

7. **Recomendación.**
   - **Ya (2–4 semanas):** (a) herramientas escalonadas, con
     gtopt-dynamics leyendo **el mismo conjunto de archivos** que gtopt
     más el punto de operación de un bloque.  Se elimina `*.net.json`
     como fuente.
   - **Después (≈ 2 meses):** (b) maestro–esclavo, reutilizando los
     enganches que gtopt ya tiene: `InertiaZone`, `ReserveZone.inertia_coef`,
     `reactive_req` / `fault_level_req` / `scr_min`, contingencias y
     user constraints.  El patrón de iteración monótona ya existe en
     `ac_check_calibrate` (`g:include/gtopt/ac_check.hpp:38-52`).
   - **Ya es medio realidad, y se termina en paralelo:** (c) una
     biblioteca.

---

## 1. Inventario: cómo representa cada lado cada elemento

### 1.1 Convenciones de unidades y bases (la divergencia de fondo)

| Aspecto | gtopt (planning) | gtopt-dynamics (`NetworkCase`) |
|---|---|---|
| Impedancia de línea | `resistance`/`reactance` en Ω con `voltage` [kV]; en p.u. si se omite `voltage` (`g:include/gtopt/line.hpp:95-106`) | `r`, `x` en p.u. sobre `s_base` (`s:include/gtopt_stability/network.hpp:67-68`) |
| Base MVA | **ninguna** en el DC: x = X/V² [Ω/kV²] (`g:source/kirchhoff_node_angle.cpp:72-91`, `:216`); el chequeo AC usa p.u. sobre **1 MVA** (`g:include/gtopt/ac_power_flow.hpp:12`; `g:source/ac_check.cpp:2981-2988`), y `ac_check_base_mva` = 100 solo para líneas sin `voltage` (`g:include/gtopt/model_options.hpp:1009-1011`) | `s_base` (por defecto 100 MVA, `s:network.hpp:40,43`) |
| Carga de línea | `Line.shunt_q` [MVAr a V nominal] = b en p.u. sobre 1 MVA, escalar, no por etapa (`g:line.hpp:612-614`) | `b` [p.u. sobre `s_base`] (`s:network.hpp:69`) |
| Tap / desfase | `tap_ratio` (por etapa, `g:line.hpp:365-370`), `phase_shift_deg` (`:372-376`), ambos en `bus_a` | `tap`, `shift` [grados] en `bus_a` (`s:network.hpp:70-71`) |
| Shunt de barra | `Bus.shunt_q` [MVAr a 1 p.u.] (`g:include/gtopt/bus.hpp:73`); `Capacitor` (`g:include/gtopt/capacitor.hpp:41-77`) | `g_shunt` [MW], `b_shunt` [MVAr] (`s:network.hpp:55-56`) |
| Frecuencia nominal | no encontrado como campo del planning | `f_base`, por defecto **50 Hz** (`s:network.hpp:41,44`) |
| Potencias | MW / MVAr por (escenario, etapa, bloque) | MW / MVAr de un solo punto |

Las dos bases son correctas, cada una por su cuenta.  Pero una
comparación ingenua de `x` entre los dos lados falla por un factor
`s_base/V²`.  Toda verificación de coherencia tiene que normalizar a una
sola convención, propuesta: Ω, S, MW, MVAr y kV físicos.  La sección
4.2 lo trata.

### 1.2 Barras

| | gtopt | stability |
|---|---|---|
| id | `uid`, `name` (`g:bus.hpp:51-52`) | `uid`, `name` (`s:network.hpp:49-50`) |
| kV | `voltage` [kV] (`g:bus.hpp:57`) | `voltage` [kV], **solo metadato** (`s:network.hpp:54`) |
| tipo / referencia | `type` es una etiqueta libre (`g:bus.hpp:54`); la referencia es la barra con `reference_theta` (`g:bus.hpp:59`), y gtopt fija una por isla si falta (`g:source/bus_island.cpp:196-224`) | `type` = "slack"/"pv"/"pq" (`s:network.hpp:53`); exactamente una slack, si no el flujo falla (`s:source/simulation.cpp:224-233`) |
| islas | Union-Find, una referencia por isla (`g:include/gtopt/bus_island.hpp:9-19`) | una sola isla; el convertidor descarta las demás (`gpf:scripts/pf2gtopt/stab_network.py:27-32`, `:79-88`) |
| V inicial | `vac_sol`/`thetaac_sol` del chequeo AC (`g:include/gtopt/bus_lp.hpp:37-39`) | no encontrado (sin vm/va de partida) |

**Divergencias.**
- (D1) La slack de estabilidad la elige el convertidor: "la de mayor kV"
  (`gpf:stab_network.py:111-116`).  En gtopt, en cambio, es
  `reference_theta`, y en el chequeo AC es "la de más generación"
  (`g:ac_check.hpp:30-31`).  Pueden ser barras distintas, y entonces el
  reparto de pérdidas difiere.
- (D2) Un caso multi-isla se trunca en estabilidad.  El LP de gtopt
  despacha todas las islas.

### 1.3 Líneas, cables y transformadores

| | gtopt | stability |
|---|---|---|
| π | r, x, `shunt_q` (`g:line.hpp:97-106,614`) | r, x, b (`s:network.hpp:67-69`) |
| 3 devanados | **no encontrado** en `include/gtopt`; psse2gtopt lo expande a estrella con barra ficticia (`STAR_BUS_OFFSET`, `gpf:scripts/psse2gtopt/stab_case.py:27-30,43`) | igual: estrella explícita, sin tipo propio |
| HVDC | una `Line` sin `reactance` (`g:line.hpp:100`; `g:source/ac_check.cpp:2977-2979`) | no encontrado |
| ratings | `tmax_ab/ba` [MW] (`g:line.hpp:192-193`), normal, `overload_*`, `ste_/lte_rating_*` (`:323-530`), `smax` [MVA] (`:619`); `contingency_rating` ste→lte→normal (`g:model_options.hpp:1196-1198`) | **ninguno** (`s:network.hpp:59-72`) |
| estado | `active` por etapa, `in_service` por bloque (`g:line.hpp:203`), `scenario_in_service` (`:211`) | `active` en t = 0 (`s:network.hpp:64`) |
| magnetización / shunts de extremo | no encontrado (solo `shunt_q` simétrico) | psse2gtopt los pliega en shunts de barra (`gpf:stab_case.py:20-21,92`); pf2gtopt no |

**Convención π.**  Las tres implementaciones usan MATPOWER: carga
`jb/2` en el lado serie del tap, escalada por 1/t² en `from`.
- acpf: `g:source/ac_power_flow.cpp:744-751` y `:1117-1120`.
- AC-OPF: `g:source/ac_opf_model.cpp:278-290`.
- DAE de estabilidad: `s:source/models/network_dae.cpp:29-43`.

Hoy coinciden, pero son **tres copias** del mismo estampado.  La DAE
construye además su `NetBranch` aparte, desde `NetworkCase`
(`s:source/simulation.cpp:571-590`), y no desde el `acpf::Network` que
ya armó para el flujo (`:266-284`).

**Divergencias.**
- (D3) **pf2gtopt `z_floor`.**  Una rama con |z| < 1e-4 p.u. (o 1e-3 si
  tiene tap) pasa a `x = z_min` **solo en `net.json`**
  (`gpf:stab_network.py:217-238`).  El planning conserva la X original,
  o la trata como `tie` si es diminuta (`g:include/gtopt/line_enums.hpp:1192-1208`).
  gtopt optimiza y estabilidad simula redes distintas.  Está registrado
  en `network_repair_array`, pero ningún verificador lo cruza.
- (D4) **`tmax = rate_mva`.**  pf2gtopt pone un rating en MVA como
  límite en MW (`gpf:gtopt_writer.py:155,167-168`).  gtopt tiene `smax`
  [MVA] para eso (`g:line.hpp:615-619`).  Es una incoherencia de
  unidades dentro del mismo planning.
- (D5) psse2gtopt incluye magnetización y shunts de extremo en el caso
  de estabilidad.  El planning no los tiene: la Q del chequeo AC de
  gtopt difiere de la de estabilidad.
- (D6) Una línea fuera de servicio en un bloque (`in_service`) o
  conmutada por el LP (`SwitchName`, `g:include/gtopt/line_lp.hpp:72`) no
  tiene un canal hacia `StabLine.active`.

### 1.4 Generadores

| | gtopt | stability |
|---|---|---|
| P | `pmin`/`pmax` [MW] por bloque (`g:include/gtopt/generator.hpp:242-243`); la solución `generation_sol` | `pgen` [MW], un valor; en la slack es solo un valor inicial (`s:network.hpp:79`) |
| Q | `qmin`/`qmax` [MVAr] escalares (`g:generator.hpp:418-419`), `smax` [MVA] (`:446`), `q_capability_pu`/`s_rating_pu` (`:425,429`); sin curva de capabilidad (no encontrado) | `qgen` solo para PQ (`s:network.hpp:80`); **sin Qmin/Qmax** |
| V | `vset` [p.u.] (`g:generator.hpp:441`) | `v_set` [p.u.] (`s:network.hpp:81`) |
| base de máquina | no encontrado en `Generator`; lo más cercano es `InertiaProvision.rated_power` [MVA] (`g:include/gtopt/inertia_provision.hpp:71`) | `mbase` en el registro dinámico (`s:dynamic.hpp:38,52,69,87`), por defecto la base del sistema |
| inercia | `InertiaProvision.inertia_constant` H [s] (`g:inertia_provision.hpp:70`) | `h` en Gencls/Genrou/Gensal/Sixth (`s:dynamic.hpp:39,54,71,88`) |
| commitment | `Commitment.pmin` (mínimo técnico condicional, `g:include/gtopt/commitment.hpp:233`) ≠ `Generator.pmin` (con pmin > 0 la unidad es must-run de hecho); `must_run` (`:287`); salida `status` (`g:include/gtopt/commitment_lp.hpp:39`) | **no existe**: toda unidad del arreglo está en servicio |
| costos | `gcost`, combustible × heat rate, arranque, sin carga (`g:generator.hpp:248-273`; `g:commitment.hpp:201-213`) | no aplica (no los usa) |

**Divergencias.**
- (D7) **Q de varias máquinas en una barra.**  Estabilidad la reparte en
  partes iguales (`s:source/simulation.cpp:345-351`), sin mirar límites,
  `mbase` ni la consigna.  El chequeo AC de gtopt suma por barra los rangos
  [qmin, qmax] de las unidades **en servicio** (o ±√(smax² − P²)), toma
  la `vset` de la primera y avisa si otra difiere
  (`g:source/ac_check.cpp:3895-3923`).  Las
  condiciones iniciales de los AVR salen distintas para el mismo punto.
- (D8) **Sin límites Q en estabilidad.**  `solve_load_flow` no llena
  `q_min`/`q_max` ni activa `Options::q_limits`
  (`s:source/simulation.cpp:212-290`).  Contradice su propio diseño, §2.4
  "PF AC (incluyendo límites Q de PV)"
  (`s:docs/estado-del-arte.md:243`).  El flujo de gtopt sí los aplica
  (`g:include/gtopt/ac_power_flow.hpp:208-215`).
- (D9) **H y `mbase` duplicados.**  Viven en `InertiaProvision` (el
  planning, la restricción de inercia del LP) y en el registro de
  máquina (dyn).  pf2gtopt rellena H desde Infotécnica o Kundur
  (`gpf:scripts/pf2gtopt/inertia.py:1-30`) para el dyn.  Nada obliga a
  `InertiaProvision.inertia_constant == Genrou.h` ni a
  `rated_power == mbase`.  Si difieren, gtopt despacha con una inercia y
  estabilidad simula otra.
- (D10) **pf2gtopt con `dispatch=fixed`.**  Fija `pmin = pmax = p0` en
  el planning (`gpf:gtopt_writer.py:207-215`), y el `net.json` usa
  `pgen = pgini` (`gpf:stab_network.py:20-21,141-151`).  Es coherente
  **solo** en ese modo.  Con despacho libre, estabilidad simula el punto
  de PowerFactory, no el de gtopt.
- (D11) **Los SVC son `Generator`** en el planning (con qmin/qmax/vset,
  `gpf:gtopt_writer.py:15`).  En estabilidad son generadores sin modelo,
  y `unmodeled_generator` decide su comportamiento
  (`s:dynamic.hpp:319-326`).  No hay elemento SVC/STATCOM en ninguno de
  los dos lados.

### 1.5 Demandas, shunts y almacenamiento

| | gtopt | stability |
|---|---|---|
| P | `lmax`/`lmin` [MW] por bloque, `fcost`, `fail_segments`, `demand_fail_cost` (`g:include/gtopt/demand.hpp:126-144`; `g:model_options.hpp:261`) | `p` [MW] (`s:network.hpp:89`) |
| Q | `qload` [MVAr] o `power_factor` (`g:demand.hpp:178-184`) | `q` [MVAr] (`s:network.hpp:90`) |
| ZIP | no encontrado | `ZipLoad` por uid de demanda (`s:dynamic.hpp:294-301`) |
| demanda negativa | pf2gtopt la vuelve **generador** en el planning | demanda con P < 0 y **un uid nuevo** (`gpf:stab_network.py:157-162`) |
| batería | `Battery`, expandida a Generator + Demand + Converter (`g:include/gtopt/battery.hpp:162-489`) | no encontrado (sin IBR ni almacenamiento) |
| ERNC | `GeneratorProfile` [p.u.] (`g:include/gtopt/generator_profile.hpp:64-67`) | generador sin modelo IBR (REGC/REEC/REPC no encontrados) |

**Divergencias.**
- (D12) **Uid nuevo para la demanda negativa.**
  `next_uid = max(load uid) + 1` (`gpf:stab_network.py:154-161`).  Ese
  uid no existe en el planning: un registro del dyn que lo apunte no
  tiene contraparte en gtopt.
- (D13) **Demanda servida contra demanda nominal.**  gtopt puede servir
  menos que `lmax` (falla, flexibilidad, `sink_price`).  El `p` de
  estabilidad sale del convertidor, no del `load_sol` del bloque.
- (D14) **ZIP de psse2gtopt.**  Lo reduce a P/Q constante en la tensión
  resuelta (`gpf:stab_case.py:18-19`).  Si además se emite `ZipLoad`,
  bien; si no, la dinámica de la carga se pierde sin aviso.

### 1.6 Estructura temporal

gtopt resuelve escenario × etapa × bloque
(`g:include/gtopt/simulation.hpp:57-64`), con salida en formato largo
`<Clase>/<campo>_sol.parquet` y columnas scenario, stage, block, uid,
value (`g:source/output_context.cpp:319-330,718-760`).

gtopt-dynamics simula un único instante (`NetworkCase`).  El
"snapshot" de un (escenario, etapa, bloque) está diseñado
(`s:docs/estado-del-arte.md:621-623`) pero **no implementado**.

---

## 2. Puentes existentes

| Puente | Estado | Cita |
|---|---|---|
| pf2gtopt → planning + `net.json` + `dyn.json` | rama `ready/pf2gtopt-dyn-schema`, aún no en master | `gpf:scripts/pf2gtopt/pf2gtopt.py:164-240` |
| psse2gtopt → planning + `net.json` + `dyn.json` (`.raw`/`.dyr`) | misma rama | `gpf:scripts/psse2gtopt/stab_case.py`, `dyr.py`, `ac_planning.py` |
| espejo Python del esquema dyn | **a mano** (deriva posible frente al C++) | `gpf:scripts/gtopt_shared/dyn_schema.py:1-25` contra `s:include/gtopt_stability/json/json_dynamic.hpp`; el registro generado `s:schema/registry.json` existe y no se usa para validar el espejo |
| dyn.json → planning por uid | solo por convención; `planning` se guarda y no se lee | `s:dynamic.hpp:370`; `s:json/json_dynamic.hpp:772` |
| despacho de gtopt → flujo AC | **sí, dentro de gtopt**: `ac_check` por bloque, en paralelo, con P de las filas de balance, Q, PV con límites, taps y shunts | `g:include/gtopt/ac_check.hpp:8-34`; `g:source/ac_check.cpp:2960-3010,3880-4010` |
| despacho de gtopt → condición inicial de estabilidad | **no encontrado** | — |
| gtopt2pp (pandapower) | DC-OPF desde las **entradas** del planning; no lee ninguna solución; ignora `Line.voltage` (D17) | `g:scripts/gtopt2pp/convert.py:394-397,595,874-907` |
| infotec2gtopt `_acflow` | pandapower por bloque sobre puntos de operación en Parquet | `g:scripts/infotec2gtopt/_acflow.py:1054-1064` |
| validadores `include/gtopt/validation/*`, `ready/parallel-validators` | **no encontrados** (en ninguna rama remota) | — |

### 2.1 Notas por convertidor

#### Convertidores que solo escriben planning (master)

| Convertidor | X de línea | Tap / desfase | Q, `vset`, shunts | uids |
|---|---|---|---|---|
| psse2gtopt | p.u. sobre SBASE, **sin `voltage`** (`g:scripts/psse2gtopt/gtopt_writer.py:296-315`), con piso 1e-5 (`raw_parser.py:100,406-410`) | **no** en el planning | no (`gtopt_writer.py:181-222`); se descartan los shunts | bus = número PSS/E (`:138`); resto secuencial |
| pp2gtopt | p.u. sin `voltage` por defecto; Ω + kV con pérdidas (`g:scripts/pp2gtopt/convert.py:364-382`) | sí (`:446-512`) | no | índice pp + 1 |
| plp2gtopt | Ω + kV (`g:scripts/plp2gtopt/line_writer.py:221-247`) | no | no | número PLP (`:222`) |
| plexos2gtopt | p.u. sobre 100 MVA con `voltage = 10` (`g:scripts/plexos2gtopt/gtopt_writer.py:141-143,1434-1452`) | no | no | secuencial |

#### Convertidores de las ramas pf2gtopt

**pf2gtopt** escribe tres archivos (`gpf:scripts/pf2gtopt/pf2gtopt.py:164-240`):
- el planning, con Ω, kV, `shunt_q`, tap, desfase, `qmin`/`qmax`/`vset`
  y `qload` (`gpf:gtopt_writer.py:152-282`);
- `net.json` (`gpf:stab_network.py`);
- `dyn.json`.  `mbase` = sgn·ngnum se escribe solo en el dyn
  (`gpf:scripts/pf2gtopt/dynamics.py:496`).

Sus uids son **secuenciales por orden de enumeración**
(`gpf:gtopt_writer.py:118,182,226,271`).  Dos exportaciones DGS con otro
orden renumeran todo, y con eso el dyn y cualquier override por uid.

**psse2gtopt** (rama dyn-schema) busca los uids de estabilidad **por
nombre del planning**.  Lo que falta recibe un uid nuevo y una
reparación `not_in_planning` (`gpf:stab_case.py:185-191`).

**cen2gtopt** usa `stable_uid(name)`, un hash sha256 de 31 bits
(`g:scripts/cen2gtopt/_normalize.py:32-40`).  Es el único esquema de uid
estable ante reordenamientos, y es el modelo a seguir.

#### Divergencias que agrega este inventario

- (D15) **Base de X distinta según el convertidor.**  psse2gtopt y
  pp2gtopt escriben p.u. sin `voltage` (V = 1).  pf2gtopt y plp2gtopt
  escriben Ω con kV.  plexos2gtopt escribe p.u. con V = 10.  Cada caso es
  coherente por separado.  **Mezclar archivos de distintos convertidores
  en un mismo caso** —justo lo que permite la unión multi-archivo— da un
  error de 100× en B si hay líneas de los dos estilos en la misma isla
  (`g:include/gtopt/line.hpp:65-69,95-106`).
  `check_line_impedance` lo detecta solo como valor atípico
  (`g:source/validate_planning_sanity.cpp:556-670`).
- (D16) **psse2gtopt omite tap y desfase.**  Los deja fuera del planning
  (DC) y los pone en `net.json`: un PST existe para estabilidad y no
  para el despacho.
- (D17) **gtopt2pp lee mal las líneas.**  Trata `reactance` siempre como
  p.u. sobre 100 MVA e ignora `Line.voltage`
  (`g:scripts/gtopt2pp/convert.py:394-397,667-682`), con 110 kV por
  defecto (`:506`).  Los casos Ω/kV (pf2gtopt, plp2gtopt) y V = 10
  (plexos2gtopt) salen mal.  Además no lee ninguna solución de gtopt
  (P = 0.5·pmax, `:595`).  **No sirve como puente** sin corregirlo.
- (D18) **Tres flujos AC con convenciones propias.**
  `g:scripts/infotec2gtopt/_acflow.py:198-279` corre pandapower por
  bloque sobre puntos de operación en Parquet, con su propia base
  (`ac_extras.json`).  Con `ac_check` (C++) y estabilidad, ya son tres
  flujos AC con convenciones distintas.

### 2.2 Flujo AC: ¿duplicado?

- **No hay solver duplicado.**  Estabilidad llama a `acpf::solve`
  (`s:source/simulation.cpp:295`).  Sí está duplicado *el armado* del
  `acpf::Network`, en **tres lugares**:
  1. `g:source/ac_check.cpp:2960-2994` (planning → acpf, chequeo AC);
  2. `g:source/ac_opf_system.cpp:589-641` (planning → acpf, AC-OPF), con
     la misma regla de `zbase`;
  3. `s:source/simulation.cpp:194-284` (`NetworkCase` → acpf), con otra
     base y sin límites Q.
- **Y-bus.**  Hay tres estampados π (§1.3).  Coinciden en convención,
  pero no comparten código.
- **LU.**  Es compartida, la builtin de gtopt (`g:include/gtopt/sparse_lu.hpp`;
  `s:dae_solver.hpp:21-39`).  Los backends klu/eigen/superlu corren solo
  si se piden (`s:CMakeLists.txt:47-62`).  Cumple la regla del dueño.
- **Conductancia de shunt.**  acpf solo modela `b_shunt`.  Estabilidad
  itera G|V|² como carga, hasta 30 rondas (`s:source/simulation.cpp:310-322`).
  Conviene agregar `g_shunt` a `acpf::Network` (gtopt) y borrar ese bucle.

---

## 3. Arquitecturas de integración

### (a) Herramientas escalonadas (recomendada para "prontamente")

```
gtopt (UC/despacho, N-1 DC, reservas, inercia)
   └─ por bloque seleccionado: OperatingPoint (§4.4)
        └─ acpf compartido (mismo armado que ac_check) → V, θ, Q
             └─ gtopt-dynamics: init + TDS / N-1 transitorio / CCT /
                nadir-RoCoF / (F4) pequeña señal
                  └─ veredictos por (bloque, contingencia) en Parquet
```

- gtopt-dynamics lee **el mismo conjunto de archivos** que gtopt
  (`planning_files`, §4.1), más los archivos de dinámica, más el punto
  de operación.  `net.json` deja de ser una fuente; queda, si acaso, como
  volcado de depuración.
- La selección de bloques usa el mismo criterio que el chequeo AC: punta
  neta, punta solar, noche; todos para la validación final.  Los bloques
  corren en paralelo con `WorkPool`.
- Esfuerzo: M a L.  Sin cambios al LP.

### (b) Maestro–esclavo (cortes y restricciones de vuelta a gtopt)

Iteración tipo Benders o de calibración: gtopt resuelve, estabilidad
evalúa los bloques críticos, se agregan o endurecen restricciones, y
gtopt resuelve de nuevo.  Termina cuando no aparecen violaciones nuevas.
El patrón ya existe y es monótono en `ac_check_calibrate`: el
requerimiento "nunca baja" (`g:include/gtopt/ac_check.hpp:38-52`).  Hay
que **reutilizarlo**, no inventar otro bucle.

| Resultado de estabilidad | Cómo vuelve a gtopt (elemento existente) |
|---|---|
| inercia mínima por zona (nadir/RoCoF) | `InertiaZone.requirement` [MWs] (`g:include/gtopt/inertia_zone.hpp:98`), con `InertiaProvision` (`g:inertia_provision.hpp:53-80`) |
| reserva dependiente de inercia (RoCoF, FFR) | `ReserveZone.inertia_coef` [MW/MWs] + `inertia_zone` (`g:include/gtopt/reserve_zone.hpp:75,181`) |
| mínimo de unidades síncronas | `InertiaRequirementCredit.units` / `integer` (`g:inertia_zone.hpp:75-79`), o una user constraint sobre `status` |
| límite de transferencia por CCT o estabilidad angular | `Line.security_limit_ab/ba` [MW] (`g:line.hpp:508-517`) por bloque, o una user constraint sobre la suma de flujos del corredor |
| fortaleza de red / estabilidad de tensión | `ReserveZone.fault_level_req`, `scr_min`, `reactive_req` (`g:reserve_zone.hpp:246-270`) |
| contingencia crítica | `Contingency` (`g:include/gtopt/contingency.hpp:69-72`) con `contingency_mode=preventive` |

Reglas:
- Los cortes son **por bloque** y **monótonos**.
- Cada corte guarda su procedencia: bloque, evento y archivo de
  dinámica.
- Con SDDP/cascade se aplican en el nivel MIP de operación (PCP), no en
  el SDDP de largo plazo.

Esfuerzo: L, sobre (a).

### (c) Una sola biblioteca

Ya está medio hecha: el enlace, la LU, `acpf`, los índices y daw_json.
Falta:
- leer `Planning` directamente, con `parse_planning_files`
  (`g:source/gtopt_json_io_parse.cpp:242-300`);
- `ValidationResult` común, hoy replicado localmente
  (`s:include/gtopt_stability/validate_case.hpp:32-37`);
- `WorkPool`, spdlog y CLI, todos "pendiente" en
  `s:docs/review-cpp26.md:364-386`;
- el estampado π compartido.

Es el destino natural de (a): (a) **es** el primer paso de (c).

**Recomendación: (a) ahora; (c) en paralelo, por piezas, sin bloquear
a nadie; (b) cuando (a) entregue veredictos confiables en al menos un
caso real.**

---

## 4. Garantías de coherencia (núcleo del pedido)

### 4.1 Fuente única de verdad: la misma biblioteca de archivos, unidos por uid

**Cómo funciona hoy la unión en gtopt.**
- `parse_planning_files` procesa los archivos en orden y hace
  `Planning::merge` (`g:source/gtopt_json_io_parse.cpp:242-300`;
  `g:include/gtopt/planning.hpp:88-92`).
- Los arreglos de elementos **se concatenan** (`g:include/gtopt/utils.hpp:231-251`;
  `g:source/system.cpp:1211-1250`).
- Un uid **o** un nombre repetido dentro de una clase lanza
  `non-unique uid … or name …` (`g:include/gtopt/collection.hpp:166-203`).
- Las opciones: el último archivo que fija un campo gana; los
  sub-objetos se unen campo a campo (`g:docs/planning-options.md:1260-1279`;
  `g:include/gtopt/utils.hpp:405-421`, `merge_opt`).
- `--set` y las banderas de CLI tienen precedencia sobre los JSON
  (`g:docs/planning-options.md:1274-1280`).
- Cada archivo leído queda en el manifiesto de la corrida
  (`record_input_file`, `g:include/gtopt/run_manifest.hpp:214`;
  `g:source/gtopt_json_io_parse.cpp:279`).
- Las credenciales de caso firman el hash de cada archivo de planning
  (`g:source/case_credential.cpp:815-901`).

**Consecuencia.**  Hoy *no se puede* redefinir un elemento en un archivo
posterior: es un error.  Eso es bueno para la física.  El orden de los
archivos no cambia ningún elemento, porque un uid tiene una sola
definición.  Solo cambia opciones escalares.

**Diseño propuesto** (mismo patrón que `InertiaProvision`: extensiones
en arreglos propios que apuntan por uid):

```
lib/
  machines/genrou_typical.json      # biblioteca de modelos de máquina (tipo → parámetros)
  controls/ieeet1_*.json, dsl/*.json# excitadores, gobernadores, PSS, bloques DSL
  plant_types/sen_plant_types.json  # tipo de planta → (máquina, AVR, GOV, PSS) por nombre de tipo
case/<sen|sin|cl-bo>/
  network.json                      # Bus, Line, Generator, Demand… (planning)
  costs_uc.json                     # Commitment, Fuel, gcost…
  dyn_params.json                   # instancias: generator uid → plant_type + overrides
  events_<study>.json               # escenarios de falla / eventos
```

- **gtopt** carga `network.json costs_uc.json …` como siempre.  Las
  claves de dinámica son arreglos que gtopt **ignora con conocimiento**:
  la lista de claves desconocidas permitidas vive en un solo lugar (ver
  P0-3).  gtopt nunca ignora en silencio.
- **gtopt-dynamics** carga **los mismos archivos, en el mismo orden**,
  más `lib/*`, `dyn_params.json` y `events_*.json`.  Usa el mismo
  `parse_planning_files` de gtopt para la parte de red: un solo parser.
- **Biblioteca reutilizable.**  `lib/` no tiene uids de red: tiene
  *tipos* con nombre.  Un `dyn_params.json` por caso asocia `generator`
  (uid del planning) → `plant_type` (nombre) y, si hace falta,
  `overrides` campo a campo.  SEN, SIN y CL-BO comparten `lib/`.
- **Semántica de unión para la dinámica** (igual a la de gtopt, más un
  override explícito):
  1. Elemento por uid: **una sola definición** entre todos los archivos.
     Un duplicado es un error, aunque los valores sean iguales, salvo
     cuando su hash canónico coincide (se acepta como idempotente y se
     registra).
  2. Un tipo de biblioteca por nombre: una sola definición.  Dos
     bibliotecas que definen `GENROU_hydro_typ` con valores distintos
     dan error.
  3. Override: **solo** en `overrides` de la instancia, nunca
     redefiniendo el tipo.  Cada override registra `{campo, valor_tipo,
     valor_override, archivo}`.
  4. Consecuencia: **el orden de los archivos no puede cambiar la física
     en silencio**.  Las reglas 1 a 3 no dependen del orden.  Las únicas
     claves con "último gana" son opciones numéricas o de solver, y se
     listan en el informe de procedencia.
- **Procedencia por valor.**  El cargador guarda, para cada
  `(clase, uid, campo)`, el archivo (y la línea, si daw lo entrega) de
  donde vino el valor efectivo.  El fingerprint y el verificador corren
  **sobre el resultado unido** e informan la procedencia de cada
  diferencia.
- **Convertidores.**  pf2gtopt y psse2gtopt escriben `network.json`,
  `dyn_params.json` y, opcionalmente, tipos nuevos de `lib/`.  **Dejan
  de escribir `net.json`.**  Las reparaciones (`z_floor` y demás) se
  aplican **al planning** y se registran allí.  Si una reparación es
  solo numérica para el Newton de la DAE, la aplica estabilidad al
  cargar, con una opción explícita y registrada, nunca el convertidor en
  una copia aparte.

### 4.2 Unidades y bases declaradas una sola vez

- Las **unidades canónicas** son las del planning de gtopt: Ω, kV, MW,
  MVAr, MVA, s, Hz.  El p.u. es solo interno a cada solver.
- La conversión a p.u. vive en **una función de gtopt**:
  `acpf::network_from_system(const SystemLP&, stage, block, s_base)`.
  - Reemplaza las dos copias de gtopt (`ac_check.cpp:2960-2994`,
    `ac_opf_system.cpp:589-641`).
  - La usa estabilidad con su `s_base`.
  - Un único `zbase = V²/S_base` con las reglas de `voltage` ausente y
    de las ties de `classify_line_reactance`.
- `f_base`: hoy solo existe en estabilidad, con 50 Hz por defecto
  (`s:network.hpp:44`).  Propuesta: `options.model_options.f_base` en el
  planning, para que un caso de 60 Hz (CL-BO) no dependa del valor por
  defecto.
- `mbase` y H: **una sola fuente**.
  - Propuesta: `Generator.rated_power` [MVA] y `Generator.inertia_constant`
    [s] como campos AC opcionales del planning, junto a `vset` y `smax`.
  - `InertiaProvision` y los modelos de máquina los **leen** por omisión.
  - Si un archivo los da con otro valor, el verificador falla (V3).

### 4.3 Verificador de coherencia y fingerprint

Hay que crear una **familia de validadores "network coherence"**.  El
framework `include/gtopt/validation/*` **no existe** en ninguna rama
remota de gtopt (buscado en todas).  Por eso se monta sobre
`ValidationResult` (`g:include/gtopt/validate_planning.hpp:24-32`).  El
`DiagnosticSink` local de estabilidad
(`s:include/gtopt_stability/validate_case.hpp:32-37,79-94`) migra cuando
el framework se publique.

| Id | Verificación | Falla si… |
|---|---|---|
| V1 | Red | Cada `Line` AC activa en el bloque tiene la misma (r, x, b, tap, shift) en unidades físicas en los dos lados, con tolerancia relativa 1e-9.  Las reparaciones solo se aceptan si están en `network_repair_array` y aplicadas en el planning. |
| V2 | Topología | Mismo conjunto de barras y líneas activas, mismas islas.  La slack de estabilidad = la referencia de gtopt en esa isla. |
| V3 | Máquinas | `mbase == rated_power`, `h == inertia_constant`.  Cada generador con `status = 1` en el bloque tiene modelo (o `unmodeled_generator` explícito).  Ninguna unidad con `status = 0` aparece en servicio. |
| V4 | Punto de operación | P de cada unidad = `generation_sol` (±1e-6 MW).  P de cada demanda = la demanda servida.  Pérdidas AC − DC por debajo de un umbral informado [MW]. |
| V5 | Q y V | `v_set` = `Generator.vset`.  Límites Q = `qmin`/`qmax` (o √(smax² − P²)) en los dos flujos. |
| V6 | Costos | `gcost`, `Commitment.*` y `demand_fail_cost` **no** se tocan en la ruta de estabilidad: hash de las secciones de costo antes y después del ciclo maestro–esclavo. |
| V7 | Esquema | El espejo Python del dyn = `gtopt_stab --dump-schema` (`s:schema/registry.json`). |

**Fingerprint.**
- Hash canónico (`XXH3`/SHA-256 de un volcado ordenado por clase y uid,
  en unidades físicas) de: red, máquinas y controles, y punto de
  operación.
- Se escribe en el manifiesto de gtopt (`run_manifest`) y en el reporte
  de estabilidad (`s:include/gtopt_stability/run_output.hpp:45-65`).
- Estabilidad **se niega a correr** si el hash de red difiere del que
  gtopt registró para ese bloque, salvo con `--allow-network-mismatch`,
  que deja aviso.
- Reutiliza la infraestructura de `gtopt_check_fingerprint`
  (`g:scripts/gtopt_check_fingerprint/_manifest.py`, `_fingerprint.py`).

### 4.4 Pruebas de ida y vuelta

| Prueba | Qué demuestra |
|---|---|
| T1 | ieee9 / k2a / ieee39: chequeo AC de gtopt en el bloque b contra `solve_load_flow` de estabilidad con el mismo `OperatingPoint` → |ΔV| < 1e-8 p.u., Δθ < 1e-8 rad, ΔP/ΔQ de la slack < 1e-6 MW/MVAr |
| T2 | Ω↔p.u. para S_base ∈ {1, 100} MVA y V ∈ {13.8, 220, 500} kV: r, x y b iguales después del viaje de ida y vuelta (doctest, gtopt) |
| T3 | El estampado π compartido es idéntico bit a bit a las tres copias actuales (antes de borrarlas) |
| T4 | Flat run de 10 s sin evento desde el punto de gtopt → ‖f(x₀,y₀)‖∞ < 1e-6 (`s:docs/estado-del-arte.md:251-252`) |
| T5 | Permutar el orden de los archivos de biblioteca → fingerprint idéntico; un duplicado con otro valor da error y nombra los dos archivos |
| T6 | DC (gtopt, `use_kirchhoff`) contra AC sobre la misma red sin pérdidas (r = 0, b = 0, tap = 1) → flujos iguales dentro de la aproximación DC (|V| = 1 p.u.) |
| T7 | `pf2gtopt`/`psse2gtopt`: V1 y V3 pasan sobre wscc9 e ieee39 (`s:cases/pf2gtopt_*`) |

### 4.5 Formato de entrega del punto de operación

`OperatingPoint` (JSON pequeño o Parquet largo, con la misma clave que
la salida de gtopt):

```json
{
  "fingerprint": {"network": "xxh3:…", "planning_files": ["…"]},
  "scenario": 1, "stage": 3, "block": 17,
  "generator": [{"uid": 12, "status": 1, "p": 85.0, "q": 12.3, "vset": 1.02}],
  "demand":    [{"uid": 4, "p": 120.0, "q": 35.0}],
  "line":      [{"uid": 7, "in_service": true, "tap": 1.0125}],
  "bus":       [{"uid": 1, "vm": 1.02, "va": 0.0, "slack": true}],
  "capacitor": [{"uid": 2, "steps": 3}]
}
```

- **Fuentes.**
  - `status_sol` (`g:commitment_lp.hpp:39`), `generation_sol`,
    `load_sol`;
  - `vac_sol`/`thetaac_sol` (`g:bus_lp.hpp:37-39`);
  - los pasos de `Capacitor` del chequeo AC (`ac_check_shunt_control`,
    `g:ac_check.hpp:24-26`);
  - `tap`/`switch` de línea (`g:line_lp.hpp:72,76`).
- **Se escribe desde gtopt.**  Una opción nueva,
  `--emit-operating-points=<selector de bloques>`, la llena desde el
  mismo `ac_check`, porque ese ya tiene P, Q, V, taps y shunts por
  bloque.

---

### 4.6 La red de gtopt no es la red de estabilidad en los casos CEN (D19, #958)

Los casos operativos que gtopt resuelve hoy usan **redes reducidas**:
- CEN 2y: 245 barras y 343 líneas (caso interno de planificación de 2 años);
- PCP semanal: 237–251 barras y unas 1 770 unidades
  (caso interno de programación diaria).

La simulación de estabilidad necesita la red DIgSILENT completa del
SEN, con miles de barras (`s:docs/estado-del-arte.md:313`).  Las dos no
pueden ser "la misma línea" elemento a elemento.

Para estos casos, la coherencia tiene que ser **por mapeo explícito**:
- un archivo `network_map.json` red completa → red reducida, con un uid
  completo → uid reducido por barra, línea y unidad;
- las unidades deben ser **las mismas** (mismo uid de `Generator`) en
  los dos lados;
- el verificador comprueba que Σ P inyectada por barra reducida, Σ
  carga, el estado de commitment y la Q y V de las unidades coincidan.

`scripts/gtopt_reduce_network` (proyector completo → reducido) y
`gridrecon2gtopt` (expansión reducido → completo) pueden producir y
consumir ese mapa (#958).  La cascada multi-fidelidad (red reducida en
los niveles SDDP, red completa en el nivel de operación) también se
apoya en ese mismo mapa verificado (#958).  La meta de
largo plazo es que gtopt opere directamente sobre la red completa que
genera pf2gtopt.

Hasta entonces, en SDDP/PCP el oráculo trabaja sobre la red completa
**reconstruida** desde el punto de operación reducido, más el mapa.
Nunca trabaja sobre la red de 245 barras como si fuera la física.

---

## 6. Optimización dentro de gtopt-dynamics (OPF, AC-OPF, OPF con restricciones de estabilidad)

### 6.1 Reutilizar la AC-OPF de gtopt, no duplicarla

gtopt ya tiene:
- una AC-OPF por bloque, por SLP sobre los plugins LP o por Ipopt a
  través del plugin NLP (`g:include/gtopt/ac_opf.hpp:1-31`;
  `g:include/gtopt/nlp_backend.hpp:46-185`;
  `g:plugins/ipopt/ipopt_nlp_plugin.cpp`);
- un modo "validate", que minimiza el redespacho Σ|P_g − P_g⁰| y lo usa
  `ac_check` con `validator = opf` (`g:include/gtopt/ac_check.hpp:187-191,287-289`);
- sensibilidades ∂|V|/∂P, ∂|V|/∂Q en un punto resuelto
  (`g:include/gtopt/ac_power_flow.hpp:297-312`).

**Uso en estabilidad.**  Cuando el punto DC de gtopt no converge en
AC, o viola los límites Q/V, se toma el punto AC factible más cercano
con `acopf::Objective::validate` sobre el `acpf::Network` común
(P0-1).  Ese punto, y no un Newton forzado, es la condición inicial de
la DAE.  El redespacho se reporta en MW por unidad, para que gtopt sepa
que el punto simulado no es exactamente el que optimizó: es una
violación de coherencia V4 **declarada**, nunca silenciosa.

No se escribe otra OPF en gtopt-dynamics.

### 6.2 OPF con restricciones de estabilidad transitoria (TSC-OPF)

| Opción | Idea | Costo | Precisión | Qué falta en el motor |
|---|---|---|---|---|
| (i) cortes por sensibilidad | Simular cada contingencia en p₀ y calcular un margen m(p₀): CCT − t_despeje, TSI = (360° − δ_max)/(360° + δ_max), margen SIME o amortiguamiento ζ − ζ_min.  Con ∇ₚm se agrega a la OPF el corte lineal m(p₀) + ∇ₚm·(p − p₀) ≥ 0 y se itera. | 1 simulación + 1 sensibilidad por (punto, contingencia, iteración).  La sensibilidad directa cuesta ~(1 + n_p/10) simulaciones si se reusa la factorización de Newton; la adjunta cuesta ~2 simulaciones por margen, con cualquier n_p. | Local.  Con márgenes no suaves (δ_max es un máximo, la CCT es un umbral) el corte vale cerca de p₀; hace falta una región de confianza y comprobar el corte con una simulación. | **No encontrado**: solver de sensibilidades (directo o adjunto), funciones de margen y ∂x₀/∂p (inicialización diferenciable: flujo + init).  Lo que **sí** existe: Jacobiano exacto y masa diagonal `M z' = f(z)` (`s:include/gtopt_stability/dae_problem.hpp:19,66,236`), y la LU con caché simbólica (`s:dae_solver.hpp:131-181`), sobre la que se resuelve el sistema de sensibilidad con la misma matriz de Newton. |
| (ii) DAE discretizada simultánea dentro de la NLP | Las ecuaciones de la DAE, discretizadas (trapecio o colocación), son restricciones de la AC-OPF en Ipopt. | Variables = n_x × n_pasos × n_contingencias.  Viable solo con < 50 máquinas, una o dos contingencias y ~1 s de horizonte. | Exacta en la discretización. | Una `NlpProblem` (`g:nlp_backend.hpp:46-85`) que exponga los residuos y Jacobianos de `DaeProblem` por paso, más un Hessiano (o L-BFGS de Ipopt).  Es investigación, no producto. |
| (iii) SIME / desplazamiento de generación | SIME reduce el sistema a un OMIB (máquinas críticas contra el resto) y da un margen η y la potencia a desplazar, ΔP ≈ η/(…), de las máquinas críticas al resto. | 1–3 simulaciones por contingencia. | Buena en la práctica para estabilidad de primera oscilación; no cubre la multi-oscilación. | Identificar las máquinas críticas (ordenar por δ al instante de inestabilidad) y la fórmula del margen OMIB.  Es post-proceso de la trayectoria: no toca el integrador.  **Es la opción más barata de implementar.** |

**Recomendación: (iii) primero, (i) después, (ii) nunca en producción.**
- (iii) ya entrega una "dirección de redespacho" con unidades físicas
  (MW), y es directamente un corte lineal: Σ_{g∈críticas} P_g ≤ P_crit
  [MW].
- (i) necesita sensibilidades, que de paso sirven para la pequeña señal
  y para estimar parámetros.

### 6.3 OPF con restricciones de pequeña señal (SSSC-OPF)

- **Requisito previo** (F4 del plan de estabilidad,
  `s:docs/estado-del-arte.md:757`).  Linealizar en el equilibrio:
  A = −(f_x − f_y g_y⁻¹ g_x), con la masa.  Luego, los modos menos
  amortiguados por un método de desplazamiento e inversión (Arnoldi
  sobre (A − σI)⁻¹ con la LU builtin) y no con `eig` denso.  **No
  encontrado** hoy: el Jacobiano solo se "deja accesible"
  (`s:dae_problem.hpp:19,236`).
- **Sensibilidad del autovalor.**  ∂λ/∂p = wᵀ (∂A/∂p) v / (wᵀ v), con
  v y w los vectores propios derecho e izquierdo.  ∂A/∂p con respecto al
  despacho p se obtiene por diferencias del punto de equilibrio, o por
  derivación implícita del flujo.
- **Corte.**  ζ(p₀) + ∇ζ·(p − p₀) ≥ ζ_min (por ejemplo 5 %), del mismo
  tipo que (i).
- **Costo.**  Un Arnoldi de unos 20 modos por punto, sin simulación
  temporal: barato frente a la simulación transitoria.

---

## 7. Estabilidad dentro de gtopt

### 7.1 Escalonado fuera de línea: estudios → datos que gtopt ya entiende

| Resultado del estudio | Elemento de gtopt (existente) | Qué falta |
|---|---|---|
| Inercia mínima por zona [MWs] | `InertiaZone.requirement` (`g:include/gtopt/inertia_zone.hpp:98`), `InertiaProvision` H·S (`g:inertia_provision.hpp:53-80`) | Requerimiento **en función del estado** (no solo por bloque) → usar 7.1.3 |
| Mínimo de unidades síncronas por zona | `InertiaRequirementCredit.units`/`integer` (`g:inertia_zone.hpp:75-79`); o `UserConstraint` sobre `status` (`g:include/gtopt/user_constraint.hpp:101-182`, expresión AMPL, `rhs` por bloque, `penalty` opcional) | Nada (expresable hoy) |
| Nomograma de transferencia según las unidades en línea: F_corr ≤ a₀ + Σ_g a_g·u_g [MW] | `UserConstraint` con flujos de línea y `status` de `Commitment` (`g:commitment_lp.hpp:39`) | Nada para la forma lineal en u.  Un nomograma por tramos en función de la demanda → varias filas, o big-M con binarios |
| Seguridad de frecuencia (RoCoF): RoCoF = ΔP_max·f₀/(2·E_k) ≤ RoCoF_max ⇒ E_k = Σ H_g S_g u_g ≥ ΔP_max f₀/(2 RoCoF_max) | `InertiaZone.requirement` con ΔP_max fijo; si ΔP_max es la unidad mayor en línea (variable): `UserConstraint` Σ H S u ≥ k·P_g para cada g candidata (una fila por unidad grande) | f₀ en el planning (P1-4) |
| Nadir (QSS linealizado, FCUC de la literatura: Ahmadi–Ghandhari 2014, Badesa et al. 2019): E_k·R ≥ ΔP²·T_d/(4·Δf_max) es bilineal → linealizar en R o E_k (tramos, o cono de segundo orden) | `ReserveZone` con `inertia_coef` [MW/MWs] e `inertia_zone` (`g:reserve_zone.hpp:75,181`): reserva primaria R ≥ α − β·E_k, la forma lineal por tramos | Formulación en cono rotado (MISOCP) en el LP: **no encontrada** (gtopt es LP/MIP).  Basta con PWL: varias filas `R ≥ αᵢ − βᵢ E_k` |
| Δf de régimen (QSS): ΔP/(D + Σ 1/R_g) ≤ Δf_ss | `ReserveZone` (`urreq`, provisiones) | Estatismo R_g en el planning: **no encontrado** (solo en `dyn`: TGOV1 R) → derivarlo de la biblioteca dyn (V3) |
| Fortaleza de red / SCR | `fault_level_req`, `scr_min` (`g:reserve_zone.hpp:257-270`) | Nada |

**Coherencia.**
- Los coeficientes (H, S, R, ΔP_max) se leen **de la misma biblioteca
  dyn** (§4.1), no de una tabla aparte.
- El verificador V3 comprueba que H·S de `InertiaProvision` sea igual a
  la de la máquina.

### 7.2 Bucle maestro–esclavo en línea

**Esquema por iteración k:**
1. gtopt resuelve el UC/despacho.
2. Se extraen los puntos de operación de los bloques candidatos (§4.5).
3. Un filtro barato descarta lo seguro: inercia y RoCoF analíticos, más
   la caché (§7.4).
4. El oráculo evalúa en paralelo los pares (bloque × contingencia)
   restantes.
5. Las violaciones vuelven a gtopt como filas.
6. Se repite.

**Tipos de corte:**

| Tipo | Forma | Validez |
|---|---|---|
| Local (sensibilidad, §6.2-i/iii) | m(p₀) + ∇m·(p − p₀) ≥ 0, o Σ_{críticas} P ≤ P_crit | Solo cerca de p₀.  **No es un corte válido global**: puede eliminar puntos estables (es conservador) o no eliminar inestables lejanos.  Por eso se verifica en la siguiente iteración. |
| Combinatorio (conjunto de unidades) | Si el patrón de commitment U del bloque es inestable para la contingencia c con una transferencia > F̄: Σ_{g∉U} u_g ≥ 1 ∨ F ≤ F̄.  Forma no-good: Σ_{g∈U} (1 − u_g) + Σ_{g∉U} u_g ≥ 1 cuando el patrón entero es inaceptable. | Exacto para ese patrón.  Débil (elimina un solo vértice) → preferir la forma "mínimo de síncronas" con el conjunto agregado. |
| Agregado (requisito) | `InertiaZone.requirement` ↑ o `security_limit` ↓ por bloque, monótono como en `ac_check_calibrate` (`g:ac_check.hpp:38-52`) | Heurístico, monótono, converge en un número finito de pasos. |

**Parada y anti-ciclo:**
- Se para cuando no hay violaciones nuevas, o cuando se llega a
  `stab_max_iterations`.
- Las filas **nunca se quitan**; los requisitos solo suben (monotonía).
- Se usa una región de confianza en los cortes locales:
  |p − p₀| ≤ Δ, y se reduce Δ si el corte no se confirma.
- Se informa la brecha de costo: costo con cortes − costo sin cortes
  [USD], por bloque.

**Encaje en los métodos de gtopt:**
- **PCP semanal (MIP monolítico):** el bucle externo de la sección 7.3.
- **SDDP / cascade:** la sección 7.3.
- **Expansión:** los cortes agregados entran en las líneas candidatas
  como `security_limit` por bloque.

### 7.3 Puntos de llamada concretos

#### SDDP: paso forward

- En cada tarea por (escena, fase) del pool, después de
  `li.resolve(fwd_opts)` (`g:source/sddp_forward_pass.cpp:470`) y antes
  de pasar a la fase p + 1, se extraen los puntos de los bloques de la
  fase y se consulta el oráculo (de forma asíncrona, §7.4).
- **Lo que se agrega es una restricción local de la fase, no un corte
  de optimalidad de Benders.**  Son filas sobre las variables de la
  propia fase (despacho, `status`, flujos).  No involucran α (costo
  futuro) ni variables de estado.
- Hay dos formas de instalarlas:
  1. en el LP base de la fase, con `add_rows`.  El mismo mecanismo ya
     instala cortes de factibilidad en la fase previa
     (`g:sddp_forward_pass.cpp:865-880`, `CutType::Feasibility`,
     `g:include/gtopt/sddp_cut_store_enums.hpp:21-25`).
  2. guardadas en el `cut store` con un tipo nuevo,
     `CutType::Stability`, para que `low_memory` (reconstrucción de
     snapshots) y las ejecuciones con *hot start* las reinstalen.
- **Backward.**  Los clones de apertura salen del LP de la fase, así que
  heredan las filas.  La recursión resuelve el mismo problema que el
  forward, más restringido: el LB y el UB siguen siendo cotas de **un
  mismo problema**, el restringido.

  En el instante en que se agrega una fila, el LB y el UB anteriores
  pertenecían al problema menos restringido.
  - El LB sigue siendo válido como cota inferior: restringir solo sube
    el óptimo.
  - El UB de iteraciones anteriores puede quedar por debajo del óptimo
    nuevo.

  Por eso el criterio de convergencia debe exigir **una iteración
  completa sin filas nuevas**, y la brecha se calcula solo desde ahí.
  Este mismo patrón ya está aceptado para cortes ajenos ("LB > UB OK"
  en la memoria del proyecto).
- **Compartir cortes.**  Las filas de estabilidad son de la fase y del
  bloque, y no dependen de la hidrología *si* se expresan sobre
  `status` y flujos.  Se comparten entre escenas solo si el punto de
  operación cae en el mismo patrón de commitment (clave de caché, §7.4).
  Si no, quedan locales a la escena.  `sddp_capacity_cuts` ya ignora
  los cortes de factibilidad (`g:include/gtopt/sddp_capacity_cuts.hpp:88`);
  los de estabilidad necesitan la misma exclusión.
- **Elastic.**  Si una fila de estabilidad vuelve infactible la fase,
  el filtro elástico existente (`g:sddp_forward_pass.cpp:603-700`) la
  relaja con penalización.  Las filas se emiten **blandas**, con
  `penalty` en USD/MW: un déficit de estabilidad nunca debe matar el
  SDDP.

**Sustancia (crítica).**  En el SDDP de largo plazo (red reducida, 270
bloques de 5–10 horas cada uno) **no tiene sentido** correr
simulaciones dinámicas completas.  Ahí corresponde solo el filtro
agregado:
- inercia y RoCoF analíticos;
- requisitos de `InertiaZone`/`ReserveZone` precalibrados fuera de línea
  (7.1).

El oráculo de simulación completa se llama en el nivel de operación.

#### UC MIP (PCP)

- La interfaz de plugins **no tiene callbacks de restricciones
  perezosas** (lazy constraints).  `SolverBackend` solo expone callbacks
  de interrupción (`g:include/gtopt/solver_backend.hpp:1277-1304`), y
  los plugins de CPLEX y HiGHS no tienen código de callback de MIP:
  0 coincidencias de "callback" en `plugins/cplex/*.cpp`; las 17 de
  `plugins/highs/highs_solver_backend.cpp` son de interrupción.
- **Recomendado ahora:** el bucle externo.
  - Se resuelve el MIP y se evalúan los bloques.
  - Se agregan filas (`add_rows`) y se re-resuelve **con arranque en
    caliente**, usando la solución anterior como *MIP start*
    (`g:include/gtopt/mip_start.hpp`, `g:source/mip_start.cpp`), que
    se repara si la fila nueva la vuelve infactible.
  - Son 2–4 iteraciones típicas (FCUC en la literatura).
- **Después, opcional:** una API `set_lazy_constraint_callback` en
  `SolverBackend`, implementada para CPLEX (`CPXcallbacksetfunc`, contexto
  `CANDIDATE`) y Gurobi (`GRB_CB_MIPSOL` + `cbLazy`).  HiGHS 1.16 tiene
  callbacks de MIP; **no se verificó aquí** si permiten agregar
  restricciones perezosas de forma general.  Hay que confirmarlo contra
  `~/opt/highs-1.16.1` antes de comprometerse.  La ventaja es un solo árbol
  de B&B; la desventaja es que el oráculo queda **dentro** del callback
  (latencia, determinismo).  Solo tiene sentido con un filtro analítico
  muy rápido.  La simulación completa sigue en el bucle externo.

#### Cascade

- **Nivel 0 y 1 (SDDP, LP):** solo el filtro agregado (7.1).
- **Último nivel (MIP de operación, el PCP o el cascade L1 MIP):**
  oráculo completo, en bucle externo.  La tarea (`CascadeLevel`,
  `g:include/gtopt/cascade_options.hpp:261`) recibe una opción
  `stability_oracle` por nivel, sobrecargable con
  `--set cascade_options.level_array.N...`, igual que el resto.

### 7.4 Caché, asincronía y presupuesto

**Caché.**
- Clave = fingerprint de red (§4.3) + hash del punto de operación,
  cuantizado:
  - commitment exacto;
  - P a 1 MW;
  - V a 1e-3 p.u.;
  - líneas fuera de servicio;
  - más la contingencia y la versión del modelo dyn.
- El mismo patrón de commitment con P cercano da el mismo veredicto.
  Para un margen (CCT, TSI), la caché guarda el margen y su gradiente:
  un punto vecino se evalúa por Taylor si |Δp| < Δ, y si no, se simula.
- La caché persiste en Parquet entre corridas, con el fingerprint en el
  nombre.

**Asincronía.**
- El forward de la escena s sigue a la fase p + 1 mientras el oráculo
  evalúa la fase p.  Las filas se instalan **al inicio de la iteración
  siguiente**: es retraso de una iteración, aceptable porque el criterio
  de parada exige una iteración limpia.
- En el PCP, el MIP siguiente arranca cuando llegan todas las
  respuestas, o con las que llegaron, si hay un plazo administrativo
  (solo para la entrega, nunca para el cómputo).

**Presupuesto (estimación; no medido).**  Supuestos: TDS de 10 s sobre
la red del SEN, 1–5 s de pared por simulación con el núcleo actual en
un core, y 20 contingencias críticas.

| Caso | Puntos | Llamadas por iteración | Pared por iteración (32 cores) | Con caché y filtro |
|---|---|---|---|---|
| CEN 2y SDDP (52 fases, 270 bloques, 4 escenas, 20 iteraciones) | 4 × 270 = 1 080 por iteración | 21 600 | 11–56 min (frente a ≈ 1.9 min por iteración de PLP: inaceptable) | Solo el filtro agregado: < 1 s por iteración.  TDS **fuera** del SDDP. |
| PCP semana (110–168 bloques, 1 escena) | 132 | 2 640 | 1.4–7 min | Patrones repetidos entre bloques → ~10–30 % únicos → 0.2–2 min por iteración; 2–4 iteraciones |

**Backend por caso:**

| Uso | Backend | Por qué |
|---|---|---|
| Filtro agregado dentro de SDDP | en proceso (biblioteca) | microsegundos; el costo de llamada domina |
| PCP, un host | en proceso o memoria compartida | 2 640 llamadas × 1–5 s: el costo de llamada (ms) es despreciable; la memoria compartida aísla los crashes de la DAE |
| PCP / estudios en varios hosts, GUI, mercado | servicio (gRPC o HTTP) | escalar a varios hosts de cómputo; colas |

### 7.5 Mecanismo de acoplamiento

| | (a) en proceso / plugin `dlopen` | (b) proceso aparte + memoria compartida | (c) servicio (gRPC/HTTP) |
|---|---|---|---|
| Latencia por llamada | ~µs (copia cero del `acpf::Network`) | ~0.1–1 ms (Arrow IPC sobre `mmap`; gtopt ya usa `arrow::ipc` en `g:source/output_context.cpp:42,1646`) | ~1–10 ms en LAN, más serialización |
| Frente a 0.1–10 s de simulación | irrelevante | irrelevante | irrelevante salvo en el filtro agregado |
| Aislamiento de crashes | **ninguno**: un SIGSEGV de la DAE mata el SDDP | bueno (el proceso hijo muere; se reintenta) | total |
| Licencia | estabilidad y gtopt con la misma licencia dual (AGPL / comercial, `s:LICENSING.md`) → sin conflicto; un plugin LGPL (KLU) ya es `dlopen` | igual | un servicio de red AGPL obliga a ofrecer el código a los usuarios remotos (AGPL §13): aceptable para uso interno, a revisar para el mercado |
| Varios hosts | no | no (un host) | sí |
| Determinismo | total (mismo binario, mismos hilos) | total si el pedido lleva todas las opciones | igual, **más** la versión del servicio en la respuesta |
| Paralelismo | `WorkPool` de gtopt (`g:include/gtopt/work_pool.hpp:2166`) | pool del proceso hijo | colas del servicio |

**Recomendación:** una sola interfaz C++, `StabilityOracle`, con tres
backends intercambiables.  El de memoria compartida y el de servicio
serializan el mismo pedido en Arrow IPC o protobuf.

```cpp
namespace gtopt::stab_oracle
{
inline constexpr int k_oracle_abi_version = 1;

enum class Check : std::uint8_t { inertia_rocof, nadir_qss, transient,
                                  small_signal, voltage };

struct OperatingPointRef      // §4.5, units: MW, MVAr, p.u. of V
{
  std::string network_fingerprint;   // §4.3 — refused on mismatch
  std::string dyn_fingerprint;       // merged dynamic library
  ScenarioUid scenario; StageUid stage; BlockUid block;
  std::span<const UnitPoint> units;  // uid, status, p, q, vset
  std::span<const LoadPoint> loads;  // uid, p, q (served)
  std::span<const BranchState> branches;  // uid, in_service, tap
};

struct Request
{
  int abi_version {k_oracle_abi_version};
  std::vector<OperatingPointRef> points;
  std::vector<Contingency> contingencies;  // gtopt Contingency uids / events
  std::vector<Check> checks;
  bool want_sensitivities {false};
  std::uint64_t seed {0};             // determinism
};

struct Verdict
{
  std::size_t point, contingency; Check check;
  bool secure;
  double margin;            // with unit: s (CCT−t_clear), deg, Hz/s, %
  std::string margin_unit;
  std::vector<std::pair<Uid, double>> gradient;  // ∂margin/∂P_g [unit/MW]
  std::vector<Uid> critical_units;               // SIME / mode shape
  bool from_cache;
};

struct SuggestedCut          // ready for UserConstraint / add_rows
{
  BlockUid block;
  std::vector<std::pair<ColumnRef, double>> coeffs;  // P, status, flow
  double rhs; double penalty;  // USD/MW (soft)
  std::string provenance;      // point, contingency, check, versions
};

struct Response
{
  int abi_version; std::string engine_version;
  std::vector<Verdict> verdicts;
  std::vector<SuggestedCut> cuts;
  std::vector<std::string> warnings;  // V-family coherence findings
};

class StabilityOracle
{
public:
  virtual ~StabilityOracle() = default;
  [[nodiscard]] virtual std::expected<Response, std::string>
  evaluate(const Request&) = 0;                        // synchronous
  [[nodiscard]] virtual std::future<std::expected<Response, std::string>>
  submit(Request) = 0;                                 // async (§7.4)
};
// backends: InProcessOracle (links gtopt_stability), ShmOracle (child
// process, Arrow IPC over mmap), RemoteOracle (gRPC) — chosen by option
// `stability_oracle = off|inprocess|shm|remote:<host:port>`.
}  // namespace gtopt::stab_oracle
```

**Versionado.**
- `abi_version` va en la cabecera del pedido; una versión distinta se
  rechaza, igual que `k_solver_abi_version` de los plugins.
- `engine_version` y los dos fingerprints van en cada `Verdict` en
  caché.
- Un cambio en la biblioteca dyn invalida la caché, porque cambia el
  fingerprint.

---

### 7.6 Dirección inversa: optimización → estabilidad (#956)

Las secciones 7.1–7.5 cubren estabilidad → optimización: cortes del
oráculo en SDDP y UC (#953), UC con restricciones de frecuencia (#954)
y TSC-OPF (#955).  Esta sección cubre lo contrario: usar la
optimización para **producir** sistemas que simular, y para **diseñar**
los controles que la estabilidad evalúa.

| Uso | Qué existe en gtopt | Qué falta |
|---|---|---|
| **Puntos de operación AC factibles** | AC-OPF `validate` (redespacho mínimo Σ\|P − P⁰\|), con elasticidad ℓ1 en P/Q que dice cuánto soporte falta y dónde (`g:include/gtopt/ac_opf.hpp:12-21`); `ac_check` con `validator = opf` (`g:include/gtopt/ac_check.hpp:187-191`) | Escribirlos como `OperatingPoint` (§4.5, P0-4).  El redespacho se declara en MW por unidad (V4) |
| **Control preventivo** | N-1 preventivo de ramas: filas LODF perezosas + re-solve en caliente hasta que no queden violaciones (`g:include/gtopt/model_options.hpp:1176-1210`, `contingency_mode = preventive`, solo monolítico).  Es **el mismo bucle** que necesita el oráculo de estabilidad (§7.2): el oráculo debe reutilizar ese mecanismo de rondas, topes y filas, no duplicarlo | Una fuente de filas "estabilidad" además de "sobrecarga LODF" |
| **Control correctivo** | `contingency_mode = corrective` está **reservado y se rechaza** (`g:model_options.hpp:1180-1181`) | Variables de redespacho, desconexión de generación o carga y conmutación de líneas post-contingencia por (bloque, contingencia), con costo; se verifican por simulación (la acción correctiva tiene que llegar antes de que el sistema pierda estabilidad: retardo de actuación del EDAC/EDAG y de los automatismos) |
| **Diseño óptimo de EDAC** (desconexión automática de carga por subfrecuencia) | Costo de falla escalonado por demanda: `fail_segments` (`g:include/gtopt/demand.hpp:140`) y `demand_fail_cost`.  Un elemento EDAC (escalones de frecuencia, retardos, % de carga por escalón y por zona) **no se encontró** | Problema de diseño: elegir los escalones (umbral [Hz], retardo [s], fracción [p.u.]) que minimizan el costo esperado de carga desconectada, sujeto a nadir ≥ f_min para el conjunto de contingencias × puntos de operación.  Bucle de dos niveles: la optimización propone los escalones, el oráculo simula los casos críticos con los relés de la DAE, y devuelve el nadir y su sensibilidad a cada escalón.  En review-refactor solo hay `load_step` programado (`s:include/gtopt_stability/dynamic.hpp:308-317`); los relés de frecuencia, df/dt y tensión, los esquemas EDAC/EDAG/ERAG y la conmutación dinámica están **en curso** en `feat/protections` (trabajo sin commit al 2026-12-06: `include/gtopt_stability/protection.hpp:108-151`, `Edac` = scheme, stage, demand/bus, meter_bus, f_hz, rocof_hz_s, delay, breaker_time, shed_fraction; `Edag` con mode trip/reduce) |

**Coherencia en esta dirección.**  Todo punto que la optimización
entrega a estabilidad pasa por V1–V5 (§4.3).  El EDAC diseñado vive
**en la biblioteca multi-archivo** (§4.1), como un archivo propio que
gtopt (costo de falla y reserva) y estabilidad (relés) leen igual.
**Ese archivo usa el esquema de `feat/protections` (`Edac`, `Edag`) tal
cual**; el diseño no define otro.  Dos pedidos a esa rama, para la
coherencia:
1. `demand`, `bus`, `meter_bus` y `line` son hoy `OptInt`; deben ser
   `Uid` del planning, como el resto del dyn (V2/V3 los cruzan contra
   el planning);
2. `Edag.generators` (`Array<Int>`) debe ser una lista de uids de
   `Generator`.

---

## 8. Plan de trabajo priorizado

**Prioridad del dueño: la consistencia de los sistemas que se
simulan.**  Todo lo marcado #957 —caso multi-archivo con fuente única,
fingerprint, validadores de coherencia, pruebas de ida y vuelta,
entrega del punto de operación— va **antes** que cualquier cosa de
#953–#956.  Ningún corte de estabilidad ni ningún punto de operación
es confiable mientras V1–V5 no pasen.

Tamaños: S ≤ días, M = 1–2 semanas, L ≥ 3 semanas.  La columna "ya"
marca lo que **se puede empezar sin tocar** los archivos de las ramas
activas de estabilidad: review-refactor, f5-models-importers, gui,
dsl-compiler y protections.

### P0: coherencia mínima y puente escalonado (≈ 3–4 semanas)

| # | Ítem | Repo / archivos | Prueba | Tam. | Ya |
|---|---|---|---|---|---|
| P0-1 (#957) | `acpf::network_from_system(...)` único; `ac_check` y `ac_opf_system` lo usan; se agrega `g_shunt` a `acpf::Network` | g: `include/gtopt/ac_power_flow.hpp`, `source/ac_check.cpp:2960-2994`, `source/ac_opf_system.cpp:589-641` | T2, más los tests de `ac_check` sin cambios | M | sí (gtopt) |
| P0-2 (#957) | `acpf::branch_blocks(const Branch&)` (π MATPOWER) usado por acpf y AC-OPF; después estabilidad | g: `source/ac_power_flow.cpp:744-751,1117-1120`, `ac_opf_model.cpp:278-290` | T3 | S | sí (gtopt) |
| P0-3 (#957) | Claves de dinámica toleradas por el parser estricto de gtopt (lista blanca en un lugar, con aviso), para que el mismo conjunto de archivos cargue en ambos | g: `source/gtopt_json_io_parse.cpp`, `json_strict` | test: el planning con `dyn_params` carga; una clave desconocida fuera de la lista sigue fallando | S | sí |
| P0-4 (#957, #956) | `--emit-operating-points` desde `ac_check` (§4.5) | g: `source/ac_check.cpp`, `model_options` | T1 (lado gtopt) | M | sí |
| P0-5 (#957) | Fingerprint de red en unidades físicas, en el manifiesto | g: `run_manifest`, `scripts/gtopt_check_fingerprint` | T5 | S | sí |
| P0-6 (#957) | Cargador `Planning` + `OperatingPoint` → `NetworkCase` en estabilidad (reemplaza `net.json` como entrada; `net.json` queda como volcado); Q-limits y Q por máquina según capacidad (corrige D7 y D8) | s: archivo **nuevo** `source/gtopt_case.cpp` + `include/gtopt_stability/gtopt_case.hpp`; un solo punto de entrada en `simulation.cpp` | T1, T4 | M | archivo nuevo sí; el enganche en `simulation.cpp` hay que coordinarlo con review-refactor |
| P0-7 (#957) | Validadores V1–V5 (familia "coherence") | g: `source/validate_coherence.cpp` (nuevo), compartido por ambos | T7 y casos sintéticos de cada falla | M | sí |
| P0-8 (#957) | pf2gtopt: `z_floor`, isla y slack **en el planning**; `tmax` desde MW, MVA en `smax` (D3, D4); sin uids nuevos para demandas negativas (D12) | g: rama pf2gtopt (`gtopt_writer.py`, `stab_network.py`) | T7 | S–M | coordinar con el dueño de la rama pf2gtopt |

### P1: biblioteca de dinámica multi-archivo y fuente única de H/mbase (≈ 4–6 semanas)

| # | Ítem | Repo / archivos | Prueba | Tam. |
|---|---|---|---|---|
| P1-1 (#957) | Esquema `lib/` (tipos por nombre) + `dyn_params` (instancia por uid + overrides) + `events_*`; reglas de unión §4.1 y procedencia por valor | s: `dynamic.hpp`, `json_dynamic.hpp`, `validate_case.cpp` (**coordinar con f5-models-importers y dsl-compiler**, que tocan modelos y DSL) | T5; un duplicado da error; un override se registra | L |
| P1-2 (#957, #954) | `Generator.rated_power`, `Generator.inertia_constant`; `InertiaProvision` y las máquinas los heredan; V3 | g: `generator.hpp`, `json_generator.hpp`, `inertia_provision_lp.cpp` | V3 y sus tests de LP | M |
| P1-3 (#957) | Espejo Python del dyn generado desde `registry.json` (V7) | g: `gtopt_shared/dyn_schema.py` + test | V7 | S |
| P1-4 (#957, #954) | `model_options.f_base` en el planning | g | test de parseo + V2 | S |
| P1-5 (#957, #953) | Corridas escalonadas por lote de bloques (`WorkPool`), con N-1 transitorio y veredictos en Parquet | s: CLI (**coordinar con review-refactor**) | e2e ieee39, 3 bloques × N-1 | M–L |

### P2: maestro–esclavo y una sola biblioteca

| # | Ítem | Tam. |
|---|---|---|
| P2-1 (#953, #954) | CCT, nadir y RoCoF por bloque y contingencia (estabilidad, F2/F6 de `s:docs/estado-del-arte.md:755,759`) | L |
| P2-2 (#953) | Bucle de calibración monótona (patrón de `ac_check_calibrate`): `InertiaZone.requirement`, `ReserveZone.inertia_coef`, `security_limit_*`, `fault_level_req` por bloque; criterio de parada; V6 | L |
| P2-3 (#957) | Estampado π de la DAE desde `acpf::branch_blocks` (fin de la tercera copia) | S (después de P0-2) |
| P2-4 (#957) | `WorkPool`, spdlog, CLI y `ValidationResult` comunes (`s:docs/review-cpp26.md:376-381`) | M |
| P2-5 (#957, #956) | Elementos AC faltantes en el planning: transformador de 3 devanados, magnetización, SVC/STATCOM, curva de capabilidad, IBR | L |
| P2-6 (#953) | API opcional `set_lazy_constraint_callback` en `SolverBackend` (CPLEX, Gurobi) para el filtro analítico (§7.3) | M |
| P2-7 (#955) | TSC-OPF por cortes de sensibilidad (§6.2-i): solver de sensibilidad directo/adjunto + funciones de margen + ∂x₀/∂p | L |
| P2-8 (#955) | Pequeña señal: Arnoldi con desplazamiento e inversión sobre la LU builtin + sensibilidad de autovalores (§6.3) | L |
| P2-9 (#953) | Backend `RemoteOracle` (gRPC) para varios hosts, GUI y mercado; revisión AGPL §13 | M |
| P2-10 (#953) | Oráculo en el forward de SDDP (solo filtro agregado) con `CutType::Stability`, exclusión en `sddp_capacity_cuts`, criterio "una iteración limpia" (§7.3) | M |

### Ítems de los capítulos 4.6, 6 y 7, intercalados por prioridad

| # | Ítem | Repo / archivos | Prueba | Tam. | Prio |
|---|---|---|---|---|---|
| O-1 (#957, #958) | `network_map.json` red completa ↔ reducida (CEN 245 barras) + verificador de sumas por barra reducida (D19) | g: `scripts/gtopt_reduce_network`, validador V4 | ieee39 reducido → mismas Σ P/Q por grupo (±1e-6 MW) | M | P0 |
| O-2 (#953) | Interfaz `StabilityOracle` + `InProcessOracle` (§7.5) | g: `include/gtopt/stability_oracle.hpp` (nuevo, sin dependencias); s: implementación | test con un oráculo falso: el bucle agrega filas y para tras una iteración limpia | M | P1 |
| O-3 (#954) | Filtro agregado (inercia, RoCoF y nadir QSS por tramos) como `UserConstraint`/`InertiaZone`/`ReserveZone` generados desde la biblioteca dyn (§7.1) | g: script Python `gtopt_stab_constraints` (nuevo) | caso de 3 barras: RoCoF analítico = simulado ±2 % | M | P1 |
| O-4 (#953) | Bucle externo PCP: MIP → oráculo → `add_rows` → re-solve con `mip_start` (§7.3) | g: `source/` (nuevo `stability_loop.cpp`), opción `stability_oracle` | PCP pequeño sintético: 2 iteraciones, filas monótonas, costo ↑ | M | P1 |
| O-5 (#955) | SIME / desplazamiento de generación (§6.2-iii) sobre la trayectoria | s: post-proceso (archivo nuevo) | OMIB: η = 0 en la CCT conocida (Kundur) ±1 ciclo | M | P1 |
| O-6 (#956) | Condición inicial vía AC-OPF `validate` cuando el Newton no converge (§6.1) | s: `gtopt_case.cpp` (P0-6) | caso con Q insuficiente: redespacho reportado en MW, T4 pasa | S | P1 |
| O-7 (#953) | `ShmOracle` (proceso hijo, Arrow IPC sobre `mmap`) + caché persistente en Parquet (§7.4–7.5) | g + s | crash forzado del hijo → reintento sin caída de gtopt; aciertos de caché contados | M | P2 |
| O-8 (#956) | Puntos AC factibles de la AC-OPF `validate` → `OperatingPoint`, con redespacho declarado | g: `ac_check.cpp` (junto a P0-4) | caso de Q insuficiente: punto factible y V4 informa el redespacho [MW] | S | P1 |
| O-9 (#956) | Fuente de filas "estabilidad" en el bucle `contingency_mode = preventive` (reutilizarlo, no duplicarlo) | g: código del N-1 preventivo | test: el oráculo falso agrega filas por la misma ruta de rondas y topes | M | P1 |
| O-10 (#956) | Modo `corrective` (acciones post-contingencia con costo) | g: `model_options`, formulación §5.6 | caso de 3 barras: la acción correctiva es más barata que la preventiva | L | P2 |
| O-11 (#956) | Diseño óptimo de EDAC sobre los relés y esquemas de `feat/protections` (el archivo de escalones usa su esquema `Edac`/`Edag`): bucle de diseño + sensibilidad del nadir a cada escalón | g + s (después de que `feat/protections` entre; coordinar con ese agente) | OMIB + carga: el nadir con EDAC ≥ f_min; la sensibilidad al escalón concuerda con diferencias finitas | L | P2 |

### Riesgos

- **Ramas paralelas en estabilidad.**  P0-6, P1-1 y P1-5 tocan
  `simulation.cpp` y `dynamic.hpp`.  Hay que hacerlos en archivos
  nuevos, con un enganche mínimo, después de que review-refactor se
  asiente.
- **Parser estricto de gtopt (P0-3).**  Relajarlo mal deja pasar
  errores tipográficos.  Mitigación: lista blanca cerrada y versionada.
- **pf2gtopt aún no está en master.**  Los arreglos D3, D4 y D12 deben
  entrar antes de que el formato `net.json` se consolide.
- **Rendimiento.**  En el SEN (~3000 barras) el flujo por bloque es
  barato.  La TDS N-1 por bloque no lo es: el selector de bloques es
  obligatorio y la opción por omisión es un subconjunto.
- **Maestro–esclavo con MIP.**  Los cortes de estabilidad no son
  convexos en general.  Los límites por bloque son heurísticos
  (calibración monótona), no cortes de Benders válidos.  Hay que
  documentarlo y no prometer optimalidad global.
