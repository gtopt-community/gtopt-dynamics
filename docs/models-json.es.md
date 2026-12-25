[English](models-json.md) | Español

# `models.json` — formato `gtopt-stab-models/1`

Contrato entre los archivos de modelos de estabilidad y el cargador
`ModelLoader` (`include/gtopt_stability/models/model_loader.hpp`,
contratos daw-json-link en `include/gtopt_stability/json/json_models.hpp`).
**El cargador es la definición del formato**: lo que acepta con sus
validaciones es el formato; este documento lo describe.  El análisis es
estricto (`StrictParsePolicy`, mapeo exacto): un miembro desconocido o
mal escrito es un error, nunca se ignora.  Todo corre antes de que algo
llegue al motor: el grafo compilado es **bit-idéntico** con o sin las
extensiones de este documento.

Un archivo define un registro de modelos declarativos: el mismo grafo
de bloques que producen las tablas compiladas (`GraphDecl<P>` en
`controller_graphs.cpp`), escrito como datos.  Formato raíz:

| Miembro | Tipo | Contenido |
|---|---|---|
| `format` | texto | `gtopt-stab-models/1` (otro valor: error) |
| `model_array` | arreglo | un registro por modelo; nombres únicos (en el archivo y contra los ya cargados: no hay *shadowing*) |

## Definición de un modelo

| Miembro | Tipo | Contenido |
|---|---|---|
| `model` | texto | nombre único del modelo (p. ej. `sexs`) |
| `reference` | texto | contra qué se validó el modelo (biblioteca/manual).  Obligatorio en un modelo que declara sus bloques; un modelo derivado puede omitirlo (hereda el del base) o poner el suyo |
| `base` | texto | opcional: nombre de otro modelo del que este se deriva (sección «Modelos derivados») |
| `target` | texto | `machine` (omitted) o `converter`; un derivado no lo declara: se hereda del base |
| `inputs` / `outputs` | arreglo | señales del modelo (id, `label`, `unit`, `endpoint`, `optional`, `param`, `select`/`choices`, `bus`, `branch`, `init_fallback`); un derivado puede **añadir** señales |
| `blocks` | arreglo | bloques del grafo (id, `kernel`, `params`, `limit`/`lim_min`/`lim_max`, `state`, `signs`, `label`, `init_state`, `init_from`); un derivado puede **añadir** bloques |
| `edges` | arreglo | cables: `{"from": "<entrada>\|<bloque>.out\|<inst>.<puerto>", "to": "<salida>\|<bloque>.in<k>\|<inst>.<puerto>", "state": ...}` |
| `instances` | arreglo | instancias de otros modelos dentro de este (sección «Instancias de modelos») |
| `param_overrides` | objeto | solo con `base`: overrides de parámetros por bloque |
| `layout` | objeto | la capa gráfica (sección «Capa gráfica»); puramente declarativa |
| `fanout` / `init_finish` | texto | *hooks* nativos: ninguno soportado aún; cualquier valor es error de carga |

Vocabularios cerrados (error con el nombre del modelo y la razón):
kernels en `kernel_from_name` (`runtime_graph.hpp`), límites
`windup | nonwindup | output`, endpoints fuente/pozo según `target`.
Límites duros del cargador: 96 bloques (`k_graph_max_blocks`), 32
señales por lado (`k_model_max_signals`).  Las reglas estructurales del
grafo son `visit_runtime_graph_problems` (el espejo runtime de
`static_assert(graph_ok(...))`).

## Modelos derivados (`base` + extensiones + `param_overrides`)

Un modelo puede definirse **a partir de otro**: una biblioteca base
(p. ej. un gobernador genérico) y derivados por unidad real que
reajustan `R` y las constantes de tiempo.  El derivado **hereda el
grafo resuelto del base** y puede, encima:

- **`param_overrides`**: rebinda parámetros de bloques (heredados o
  añadidos), por bloque: `{"<block-id>": {"<param>": <CON o número>}}` —
  el mismo vocabulario de valores que `params` de un bloque declarado
  (nombre de CON del registro, o literal).  El bloque debe existir
  (error con candidatos ante un posible typo: *"did you mean 'exc'?"*)
  y el parámetro debe ser uno del kernel del bloque (igual con
  candidatos).  La existencia del CON se resuelve por registro en la
  compilación, como siempre.
- **extender la topología**: declarar `blocks`/`edges`/`inputs`/
  `outputs` **adicionales**, que se **añaden** sobre la heredada —
  redeclarar es un error claro que nombra ambos modelos: *"block 'exc'
  is already declared by the base model 'sexs'"* (igual para aristas,
  con su par `(from, to)`, y para señales).  Las aristas nuevas pueden
  colgar de puertos de bloques heredados y de los nuevos (la
  validación del grafo resuelto revisa ambos lados, como siempre).
- declarar `instances` adicionales (sección «Instancias de modelos»);
  repetir un `id` de instancia heredado es el mismo error de
  redeclaración.
- llevar un `layout` que se fusiona campo a campo sobre el del base
  (sección «Capa gráfica»).

Lo que sigue **prohibido** en un derivado (se hereda del base):
`target` (*"must not declare a target; it is inherited from the base"*)
y los *hooks* nativos.  Resolución: el base se resuelve primero → la
topología declarada se fusiona (heredada + nueva) → se aplican los
`param_overrides` → se aplana la composición → el layout → la
validación del grafo.

Cadenas permitidas: un derivado puede ser base de otro.  El cargador
resuelve en **postorden** (el base primero, con memoización) en dos
pasadas por archivo: primero los modelos planos (un base puede estar
en cualquier posición del mismo archivo o en uno cargado antes; uno en
un archivo cargado después es *"unknown base model"* — las cargas son
secuenciales) y luego los derivados; una instancia o un base pueden
resolver un def del mismo archivo por demanda (la memoización lo
comparte).  Un **ciclo** es un error que nombra la cadena:
*"derivation cycle: a -> b -> a"*.  La profundidad de cadena está
limitada a **32** (*"derivation chain too deep ... 32 max"*).

Resultado: el mismo `RuntimeGraph` que tendría el modelo escrito a
mano.  El cache de compilación usa un *fingerprint* del contenido
resuelto (señales y bloques en orden, aristas sin orden — la
compilación no depende del orden de los cables —, no el nombre): un
derivado y su gemelo explícito **comparten** la entrada del cache
(`compiled_cache_size()` lo expone), y lo mismo ocurre entre un modelo
compuesto y su gemelo aplanado a mano.

## Instancias de modelos (composición)

Un modelo puede llevar un arreglo `instances`: bloques cuyo contenido
es **otro modelo**.  Declaración (miembro de la definición del modelo,
no de un bloque — `params` de un bloque tiene otra forma, y `kernel`
sigue siendo obligatorio):

```json
"instances": [
  {"id": "avr1", "model": "avr_roe",
   "params": {"exc": {"k": 55.0, "t": 0.4}}}
]
```

- `id`: nombre de la instancia en el modelo padre (sin `.`, único
  contra bloques, señales e instancias del padre, heredados incluidos:
  *"instance 'avr1' collides with a block, signal or instance ..."*).
- `model`: el modelo instanciado.  **Mismas reglas de visibilidad que
  las bases**: un modelo del mismo archivo (en cualquier posición) o de
  uno ya cargado; uno de un archivo cargado después es *"unknown model
  '\<m>' for instance '\<id>'"*.  El submodelo debe ser un modelo
  válido por sí mismo (usa sus entradas y cablea sus salidas exactamente
  una vez): esas señales son los **puertos**.
- `params` (opcional): overrides **por instancia**, con la misma forma
  y validación que `param_overrides` (bloques y parámetros existentes
  del modelo instanciado, candidatos ante typo): `{"<bloque del
  submodelo>": {"<param>": <CON o número>}}`.  Dos instancias del mismo
  modelo se retunan independientemente.

**Puertos.** Las señales del submodelo se referencian desde las aristas
del padre namespacéadas con punto: `{"from": "avr1.efd", "to": ...}` en
el lado fuente nombra una **salida** del submodelo; `{"to": "avr1.vref"}`
en el lado destino, una **entrada**.  Reglas (errores que nombran la
instancia y el modelo):

- El puerto debe existir: *"instance 'avr1' (model 'avr_roe') has no
  input port 'vrefs' (did you mean 'vref'?)"*.
- La dirección debe calzar: *"'vref' is an input port of instance
  'avr1' (model 'avr_roe'); an instance source must name one of its
  output ports"*.
- Cada puerto de entrada se cablea **exactamente una vez** (el
  *fan-out* a los destinos internos ocurre dentro de la instancia):
  *"input port 'vs' of instance 'avr1' ... is wired 0 times (exactly
  once)"*.  Cada puerto de salida se usa **al menos una vez**:
  *"output port 'efd' ... is not wired (every instance output must be
  used)"*.

**Aplanado (flattening).** El cargador resuelve la instancia **en el
grafo del padre**: el `RuntimeGraph` almacenado (y el
`CompiledGraph` resultante) es el **grafo plano equivalente**:

- Los bloques del submodelo entran como `"<instancia>$<bloque>"` (p. ej.
  `avr1$exc`); los `state` e `init_from` se namespacéan igual
  (`avr1$efd`): dos instancias del mismo modelo no colisionan en
  nombres de variable del DAE.  Un modelo compuesto es **bit-idéntico**
  a su gemelo escrito a mano aplanado — mismo orden de bloques: orden
  de declaración de las instancias, orden de bloques dentro de cada
  submodelo —, y **comparte con él la entrada del cache** de
  compilación.
- Las aristas internas del submodelo se conservan (referencias
  namespacéadas); las aristas del submodelo que tocaban sus señales
  (los *stubs* de puerto) se absorben y las aristas del padre que
  nombraban puertos se reescriben sobre los bloques internos (con
  *fan-out* 1→N si la señal del submodelo alimenta varios puertos
  internos).

Anidamiento: un submodelo puede a su vez llevar instancias (el aplanado
es recursivo; los ids se componen: `w1$avr1$sum`).  Un **ciclo de
instanciación** (a instancia b y b instancia a, incluida la
autoinstancia) es *"instantiation cycle: a -> b -> a"*; el anidamiento
está limitado a **32** (*"instance nesting too deep ... 32 max"*).

**Layout.** La instancia es una **entrada de layout normal del padre**
(`layout.blocks[]` con su `id`, `x/y/w/h/icon/label/color`); el ícono
por defecto es `generic` salvo que la entrada lo fije (el submodelo no
declara ícono representativo: la entrada del padre es el mecanismo).
El **layout interno** del submodelo aplica al renderizar expandido, con
convención de coordenadas anidadas: **el origen del sub-lienzo es la
esquina superior izquierda de la caja de la instancia, escala 1:1** (un
bloque del submodelo en `(x, y)` dibuja en `(caja.x + x, caja.y + y)`;
una instancia anidada compone el mismo desplazamiento).  Las entradas
`layout.edges[]` del padre nombran las aristas **declaradas**: el cable
`{"from": "vt", "to": "avr1.vt"}` sigue pudiendo llevar *waypoints* y
`label` aunque el aplanado lo haya reescrito a `avr1$sum.in2`.

## Capa gráfica (`layout`)

Diagrama de bloques de la definición, consumido por el exportador
`tools/draw_models` (`python -m tools.draw_models model.json -o
model.svg`, stdlib-only).  El motor no la lee jamás.

Por bloque o instancia (`layout.blocks[]`, `id` = un bloque del modelo
resuelto **o una instancia suya**):

| Miembro | Tipo | Contenido |
|---|---|---|
| `x`, `y` | número | posición de la caja (esquina sup. izq.), unidades del canvas |
| `w`, `h` | número | tamaño de la caja (omitted: 72×56 del exportador) |
| `icon` | texto | clave del registro canónico de íconos (sección siguiente); string libre en el cargador — el exportador dibuja `generic` y lista los desconocidos al final del SVG |
| `label` | texto | etiqueta que dibuja la caja (omitted: el id del bloque) |
| `color` | texto | `#rrggbb` o un color de la paleta nombrada |
| `rot` | entero | rotación del glifo: `0`, `90`, `180` o `270` |

Por arista (`layout.edges[]`, `from`/`to` = una arista del modelo):

| Miembro | Tipo | Contenido |
|---|---|---|
| `points` | arreglo | *waypoints* `{"x","y"}` de la polilínea (máx. **1024**); omitted: ruteo ortogonal automático |
| `label` | texto | etiqueta de la arista |

Por modelo: `layout.canvas = {"w", "h", "grid"}` (tamaño del plano y
retícula del auto-posicionamiento; omitted: el exportador calcula uno).

Validación (en el cargador, errores que nombran el modelo y el campo):
coordenadas y *waypoints* finitos con `|v| <= 1e6`; `color` con regex
`#rrggbb` o paleta; `rot` en el conjunto; `label` de hasta **256**
bytes; `icon` de 1..**64** bytes; `canvas.w/h/grid` positivos y dentro
del rango; entradas `blocks`/`edges` de `layout` que no correspondan a
un bloque, instancia o arista **declarada** del modelo resuelto son
error (con candidatos ante un posible typo — la caja de una instancia
es candidato); entradas repetidas también.

**Herencia de layout (derivados × capa gráfica):** un modelo derivado
**hereda el layout completo del base**; sus entradas declaradas se
**fusionan campo a campo** sobre él: una entrada de bloque se empareja
por `id` (los campos presentes ganan, los ausentes heredan; un `id`
nuevo se agrega), una de arista por su par `(from, to)`, y el canvas
campo por campo.  Un derivado sin `layout` dibuja exactamente como su
base.

**Renderizado de instancias (colapsado / expandido):** por defecto el
exportador dibuja una instancia como **caja colapsada** (su entrada de
layout; ícono `generic` salvo que la entrada fije otro).  `--expand
<instancia>` (repetible; ids compuestos como `w1$avr1` para anidados)
abre esa instancia: dibuja el contenido del submodelo recursivamente
sobre su propio layout, con el origen del sub-lienzo en la esquina de
la caja y escala 1:1; `--expand-all` abre todas.  Expander una
instancia anidada abre también sus ancestros.  Los nombres de
`--expand` que no sean instancias del modelo son error que lista las
disponibles.

## Registro canónico de íconos

Constante en el exportador (`tools/draw_models/registry.py:ICONS`),
glifos SVG propios dibujados a mano, escalables y rotables:

`machine_round` (M en círculo), `machine_salient` (M, polos
salientes), `machine_cls` (G en círculo), `turbine_steam`,
`turbine_hydro`, `turbine_gas`, `turbine_wind` (trapecio de turbina
con vapor/gotita/llama/aspa), `governor` (R% en círculo), `exciter` (E
en rectángulo), `avr` (+V en rectángulo), `pss` (triángulo con ~),
`bus` (barra), `line` (Z), `transformer` (doble círculo), `breaker`
(x en cuadrado), `load` (flecha a caja), `motor` (M en círculo),
`svc` (ΔQ), `inverter` (puente H), `battery` (celda con bornes),
`solar` (panel en cuadrícula), `generic` (caja con ?).  Cualquier otra
clave cae a `generic` y se lista al final del SVG como *"unknown
icons"*.  Paleta nombrada: `red`, `orange`, `yellow`, `green`, `cyan`,
`blue`, `purple`, `magenta`, `gray`, `black`, `white`.

## Ejemplo completo

`examples/models/tgov1_family.json` (cargado por un test del binario
doctest): biblioteca base TGOV1 con layout e íconos, y dos unidades
derivadas — una solo reajusta constantes, la otra además recoloca y
recolorea un bloque.  El JSON es el archivo, salvo que aquí se
abrevian las aristas del layout (las 7 completas están en el repo):

```json
{
  "format": "gtopt-stab-models/1",
  "model_array": [
    {
      "model": "tgov1",
      "reference": "PSS/E TGOV1 (steam turbine-governor), PSS/E Model Library",
      "target": "machine",
      "inputs": [
        {"id": "dw", "label": "Δω", "unit": "p.u.", "endpoint": "machine.dw"},
        {"id": "pref", "label": "Pref", "unit": "p.u.", "endpoint": "init"}
      ],
      "outputs": [
        {"id": "pm", "label": "Pm", "unit": "p.u.", "endpoint": "machine.pm"}
      ],
      "blocks": [
        {"id": "sum1", "kernel": "sum", "signs": "+-"},
        {"id": "droop", "kernel": "gain_inv", "params": {"den": "r"}},
        {"id": "valve", "kernel": "lag", "params": {"t": "t1"},
         "limit": "nonwindup", "lim_min": "vmin", "lim_max": "vmax",
         "state": "x1"},
        {"id": "turbine", "kernel": "lead_lag_inc",
         "params": {"t1": "t2", "t2": "t3"}, "state": "x2"},
        {"id": "damp", "kernel": "gain", "params": {"k": "dt"}},
        {"id": "sum2", "kernel": "sum", "state": "pm", "signs": "+-"}
      ],
      "edges": [
        {"from": "pref", "to": "sum1.in"},
        {"from": "dw", "to": "sum1.in2"},
        {"from": "sum1.out", "to": "droop.in"},
        {"from": "droop.out", "to": "valve.in"},
        {"from": "valve.out", "to": "turbine.in"},
        {"from": "turbine.out", "to": "sum2.in"},
        {"from": "dw", "to": "damp.in"},
        {"from": "damp.out", "to": "sum2.in2"},
        {"from": "sum2.out", "to": "pm"}
      ],
      "layout": {
        "canvas": {"w": 760, "h": 300, "grid": 20},
        "blocks": [
          {"id": "sum1", "x": 80, "y": 60, "icon": "generic",
           "color": "#3060c0"},
          {"id": "droop", "x": 180, "y": 60, "icon": "governor",
           "color": "purple", "label": "droop"},
          {"id": "valve", "x": 290, "y": 52, "icon": "generic",
           "color": "blue", "label": "valve"},
          {"id": "turbine", "x": 410, "y": 52, "icon": "turbine_steam",
           "color": "orange", "label": "turbine"},
          {"id": "damp", "x": 180, "y": 190, "icon": "generic",
           "color": "gray", "label": "damp"},
          {"id": "sum2", "x": 560, "y": 120, "icon": "generic",
           "color": "#3060c0", "label": "Σ"}
        ],
        "edges": [
          {"from": "turbine.out", "to": "sum2.in",
           "points": [{"x": 540, "y": 82}, {"x": 540, "y": 142}]}
        ]
      }
    },
    {
      "model": "tgov1_andina_u1",
      "reference": "TGOV1 retuned for the Andina U1 unit",
      "base": "tgov1",
      "param_overrides": {"valve": {"t": 0.4}, "turbine": {"t1": 0.8}}
    },
    {
      "model": "tgov1_andina_u2",
      "reference": "TGOV1 retuned for the Andina U2 unit",
      "base": "tgov1",
      "param_overrides": {"droop": {"den": 0.04}, "damp": {"k": 0.01}},
      "layout": {"blocks": [
        {"id": "droop", "x": 180, "y": 52, "color": "red", "label": "droop u2"}
      ]}
    }
  ]
}
```

`u1` hereda el layout entero (dibuja como el base); `u2` mueve y
recolorea solo `droop`.  `examples/models/sexs.json` es el modelo real
del repo (SEXS) con su SVG de referencia, regenerable con
`DRAW_MODELS_REGEN=1 pytest tools/draw_models/tests`.

## Ejemplo de composición

`examples/models/unit_andina.json` (también cargado por el doctest):
la biblioteca `machine_roe` / `avr_roe` / `gov_tgov` (submodelos con su
propio layout), el modelo plano `gen_roe_gov`, un derivado
**extendido** `gen_roe_gov_andina` (reajusta `gvalve`/`gturbine` y
**añade** el PSS `pss_w` + `pss_g` con su salida `vstab`, todo colgado
de la señal heredada `dw`), y el modelo compuesto `unit_andina` que
**instancia** `gov1` + `mach1` + `avr1` con overrides por instancia:

```json
"instances": [
  {"id": "gov1", "model": "gov_tgov",
   "params": {"droop": {"den": 0.035}}},
  {"id": "mach1", "model": "machine_roe"},
  {"id": "avr1", "model": "avr_roe",
   "params": {"exc": {"k": 55.0, "t": 0.4}}}
],
"edges": [
  {"from": "pref", "to": "gov1.pref"},
  {"from": "gov1.pm", "to": "mach1.pm"},
  {"from": "mach1.dw", "to": "gov1.dw"},
  {"from": "vref", "to": "avr1.vref"},
  {"from": "vs", "to": "avr1.vs"},
  {"from": "mach1.vt", "to": "avr1.vt"},
  {"from": "avr1.efd", "to": "mach1.efd"},
  {"from": "avr1.efd", "to": "efd"},
  {"from": "gov1.pm", "to": "pm"}
]
```

El archivo completo (con el layout de cada submodelo y las cajas de
instancia) está en el repo, con sus SVG de referencia colapsado
(`unit_andina.svg`) y expandido (`unit_andina_expanded.svg`,
`--expand-all`).

## Carga y validación

Un models.json es entrada no confiable, igual que un dyn.json.
`ModelLoader` (`include/gtopt_stability/models/model_loader.hpp`) lo
revisa entero antes de que nada llegue al motor, y cada error nombra el
archivo, el modelo y el motivo.  Los pasos, en orden:

1. **Capa de archivos**: se lee con la capa de archivos de gtopt (el
   sandbox de rutas; `.json.gz` y `.json.zst` se descomprimen en
   memoria).  `format` debe ser `gtopt-stab-models/1`; cualquier otro
   valor se rechaza.
2. **Esquema**: vocabularios cerrados (kernels de bloque, tipos de
   límite, `target` = `machine` | `converter`), los topes de la tabla de
   abajo y los tamaños de `meta`.
3. **Nombres**: un nombre de modelo que el cargador ya tiene, **venga del
   archivo que venga**, es un error de carga.  Nada oculta a nada.  La
   biblioteca incluida (`library/models` o `GTOPT_STAB_LIBRARY`) aplica la
   misma regla entre sus archivos.
4. **Derivación y composición**: `base` e `instances` se resuelven contra
   modelos del mismo archivo o de archivos cargados antes.  Son errores
   los ciclos, las bases desconocidas, una profundidad mayor a 32, los
   overrides de bloques que no existen y los ids de instancia vacíos o
   con punto.
5. **Validación del grafo**: `visit_runtime_graph_problems`, el gemelo en
   tiempo de ejecución de `graph_ok`.  Detecta aristas colgantes (desde o
   hacia un bloque o puerto que no existe), puertos y salidas que no
   están cableados exactamente una vez, bloques y entradas sin usar,
   lazos algebraicos (un ciclo sin estado), ids repetidos de bloque,
   estado o señal, parámetros de kernel desconocidos y endpoints de
   fuente o pozo que no corresponden al `target`.
6. **Compilación y caché**: el grafo compilado se guarda por (formato,
   huella del contenido resuelto).

Varios archivos se fusionan con colisión dura: si dos archivos definen
el mismo nombre de modelo, la carga falla.  El `schema_version` por
archivo y el arreglo `stability.models_files` de gtopt, con
`models_file` por chequeo  **aún no existen**.
Mientras tanto, una variante calibrada de un modelo de la biblioteca
necesita otro nombre, por ejemplo un modelo derivado con `base` y
`param_overrides`.

## Límites

| Límite | Valor |
|---|---|
| bloques por modelo | 96 (`k_graph_max_blocks`), contados tras el aplanado |
| señales por lado | 16 (`k_model_max_signals`) |
| profundidad de cadena de derivación | 32 (`k_max_model_derivation_depth`) |
| profundidad de anidamiento de instancias | 32 (`k_max_model_instantiation_depth`) |
| coordenada / waypoint | finito, `|v| <= 1e6` (`k_layout_coord_max`) |
| waypoints por arista | 1024 (`k_layout_max_points`) |
| `label` de bloque/arista | 256 bytes (`k_layout_max_label`) |
| `icon` | 64 bytes (`k_layout_max_icon`) |
