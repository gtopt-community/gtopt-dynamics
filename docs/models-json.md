English | [Español](models-json.es.md)

# `models.json` — `gtopt-stab-models/1` format

Contract between the stability model files and the `ModelLoader` loader
(`include/gtopt_stability/models/model_loader.hpp`, daw-json-link
contracts in `include/gtopt_stability/json/json_models.hpp`).  **The
loader is the definition of the format**: what it accepts with its
validations is the format; this document describes it.  Parsing is
strict (`StrictParsePolicy`, exact mapping): an unknown or misspelled
member is an error, never ignored.  Everything runs before anything
reaches the engine: the compiled graph is **bit-identical** with or
without the extensions of this document.

A file defines a registry of declarative models: the same block graph
that the compiled tables produce (`GraphDecl<P>` in
`controller_graphs.cpp`), written as data.  Root format:

| Member | Type | Content |
|---|---|---|
| `format` | text | `gtopt-stab-models/1` (any other value: error) |
| `model_array` | array | one record per model; unique names (within the file and against those already loaded: there is no *shadowing*) |

## Model definition

| Member | Type | Content |
|---|---|---|
| `model` | text | unique name of the model (e.g. `sexs`) |
| `reference` | text | what the model was validated against (library/manual).  Mandatory in a model that declares its blocks; a derived model may omit it (inherits the base's) or set its own |
| `base` | text | optional: name of another model this one is derived from (section "Derived models") |
| `target` | text | `machine` (omitted) or `converter`; a derived model does not declare it: it is inherited from the base |
| `inputs` / `outputs` | array | model signals (id, `label`, `unit`, `endpoint`, `optional`, `param`, `select`/`choices`, `bus`, `branch`, `init_fallback`); a derived model may **add** signals |
| `blocks` | array | graph blocks (id, `kernel`, `params`, `limit`/`lim_min`/`lim_max`, `state`, `signs`, `label`, `init_state`, `init_from`); a derived model may **add** blocks |
| `edges` | array | wires: `{"from": "<entrada>\|<bloque>.out\|<inst>.<puerto>", "to": "<salida>\|<bloque>.in<k>\|<inst>.<puerto>", "state": ...}` |
| `instances` | array | instances of other models inside this one (section "Model instances") |
| `param_overrides` | object | only with `base`: per-block parameter overrides |
| `layout` | object | the graphics layer (section "Graphics layer"); purely declarative |
| `fanout` / `init_finish` | text | native *hooks*: none supported yet; any value is a load error |

Closed vocabularies (error with the model name and the reason): kernels
in `kernel_from_name` (`runtime_graph.hpp`), limits
`windup | nonwindup | output`, source/sink endpoints according to
`target`.  Hard limits of the loader: 96 blocks (`k_graph_max_blocks`),
32 signals per side (`k_model_max_signals`).  The structural rules of
the graph are `visit_runtime_graph_problems` (the runtime mirror of
`static_assert(graph_ok(...))`).

## Derived models (`base` + extensions + `param_overrides`)

A model can be defined **from another one**: a base library (e.g. a
generic governor) and derived models per real unit that retune `R` and
the time constants.  The derived model **inherits the resolved graph of
the base** and can, on top of it:

- **`param_overrides`**: rebinds block parameters (inherited or added),
  per block: `{"<block-id>": {"<param>": <CON o número>}}` — the same
  value vocabulary as `params` of a declared block (CON name from the
  registry, or literal).  The block must exist (error with candidates
  for a possible typo: *"did you mean 'exc'?"*) and the parameter must
  be one of the block's kernel (same, with candidates).  The existence
  of the CON is resolved per registry at compilation, as always.
- **extend the topology**: declare **additional**
  `blocks`/`edges`/`inputs`/`outputs`, which are **added** on top of the
  inherited ones — redeclaring is a clear error that names both models:
  *"block 'exc' is already declared by the base model 'sexs'"* (the same
  for edges, with their `(from, to)` pair, and for signals).  The new
  edges can hang from ports of inherited blocks and of new ones (the
  validation of the resolved graph checks both sides, as always).
- declare additional `instances` (section "Model instances"); repeating
  an inherited instance `id` is the same redeclaration error.
- carry a `layout` that is merged field by field over the base's
  (section "Graphics layer").

What remains **forbidden** in a derived model (inherited from the
base): `target` (*"must not declare a target; it is inherited from the
base"*) and the native *hooks*.  Resolution: the base is resolved first
→ the declared topology is merged (inherited + new) → the
`param_overrides` are applied → the composition is flattened → the
layout → the graph validation.

Allowed chains: a derived model can be the base of another.  The loader
resolves in **postorder** (the base first, with memoization) in two
passes per file: first the plain models (a base can be at any position
of the same file or in one loaded earlier; one in a file loaded later
is *"unknown base model"* — loads are sequential) and then the derived
ones; an instance or a base can resolve a def of the same file on
demand (memoization shares it).  A **cycle** is an error that names the
chain: *"derivation cycle: a -> b -> a"*.  The chain depth is limited
to **32** (*"derivation chain too deep ... 32 max"*).

Result: the same `RuntimeGraph` that the model written by hand would
have.  The compilation cache uses a *fingerprint* of the resolved
content (signals and blocks in order, edges unordered — compilation
does not depend on the order of the wires —, not the name): a derived
model and its explicit twin **share** the cache entry
(`compiled_cache_size()` exposes it), and the same happens between a
composite model and its hand-flattened twin.

## Model instances (composition)

A model can carry an `instances` array: blocks whose content is
**another model**.  Declaration (member of the model definition, not of
a block — `params` of a block has another shape, and `kernel` is still
mandatory):

```json
"instances": [
  {"id": "avr1", "model": "avr_roe",
   "params": {"exc": {"k": 55.0, "t": 0.4}}}
]
```

- `id`: name of the instance in the parent model (no `.`, unique
  against blocks, signals and instances of the parent, inherited ones
  included: *"instance 'avr1' collides with a block, signal or instance
  ..."*).
- `model`: the instantiated model.  **Same visibility rules as bases**:
  a model of the same file (at any position) or of one already loaded;
  one from a file loaded later is *"unknown model '\<m>' for instance
  '\<id>'"*.  The submodel must be a valid model on its own (it uses its
  inputs and wires its outputs exactly once): those signals are the
  **ports**.
- `params` (optional): **per-instance** overrides, with the same shape
  and validation as `param_overrides` (existing blocks and parameters
  of the instantiated model, candidates for a typo):
  `{"<bloque del submodelo>": {"<param>": <CON o número>}}`.  Two
  instances of the same model are retuned independently.

**Ports.** The submodel's signals are referenced from the parent's
edges, namespaced with a dot: `{"from": "avr1.efd", "to": ...}` on the
source side names an **output** of the submodel; `{"to": "avr1.vref"}`
on the destination side, an **input**.  Rules (errors that name the
instance and the model):

- The port must exist: *"instance 'avr1' (model 'avr_roe') has no input
  port 'vrefs' (did you mean 'vref'?)"*.
- The direction must match: *"'vref' is an input port of instance
  'avr1' (model 'avr_roe'); an instance source must name one of its
  output ports"*.
- Each input port is wired **exactly once** (the *fan-out* to the
  internal destinations happens inside the instance): *"input port 'vs'
  of instance 'avr1' ... is wired 0 times (exactly once)"*.  Each output
  port is used **at least once**: *"output port 'efd' ... is not wired
  (every instance output must be used)"*.

**Flattening.** The loader resolves the instance **in the parent's
graph**: the stored `RuntimeGraph` (and the resulting `CompiledGraph`)
is the **equivalent flat graph**:

- The submodel's blocks enter as `"<instancia>$<bloque>"` (e.g.
  `avr1$exc`); the `state` and `init_from` are namespaced the same way
  (`avr1$efd`): two instances of the same model do not collide in DAE
  variable names.  A composite model is **bit-identical** to its
  hand-written flattened twin — same block order: declaration order of
  the instances, block order within each submodel —, and **shares the
  compilation cache entry with it**.
- The submodel's internal edges are kept (namespaced references); the
  submodel's edges that touched its signals (the port *stubs*) are
  absorbed and the parent's edges that named ports are rewritten onto
  the internal blocks (with *fan-out* 1→N if the submodel's signal feeds
  several internal ports).

Nesting: a submodel can in turn carry instances (flattening is
recursive; ids compose: `w1$avr1$sum`).  An **instantiation cycle** (a
instantiates b and b instantiates a, self-instantiation included) is
*"instantiation cycle: a -> b -> a"*; nesting is limited to **32**
(*"instance nesting too deep ... 32 max"*).

**Layout.** The instance is a **normal layout entry of the parent**
(`layout.blocks[]` with its `id`, `x/y/w/h/icon/label/color`); the
default icon is `generic` unless the entry sets it (the submodel does
not declare a representative icon: the parent's entry is the
mechanism).  The submodel's **internal layout** applies when rendering
expanded, with a nested-coordinates convention: **the origin of the
sub-canvas is the top-left corner of the instance box, scale 1:1** (a
submodel block at `(x, y)` draws at `(caja.x + x, caja.y + y)`; a
nested instance composes the same offset).  The parent's
`layout.edges[]` entries name the **declared** edges: the wire
`{"from": "vt", "to": "avr1.vt"}` can still carry *waypoints* and
`label` even though flattening has rewritten it to `avr1$sum.in2`.

## Graphics layer (`layout`)

Block diagram of the definition, consumed by the `tools/draw_models`
exporter (`python -m tools.draw_models model.json -o model.svg`,
stdlib-only).  The engine never reads it.

Per block or instance (`layout.blocks[]`, `id` = a block of the
resolved model **or one of its instances**):

| Member | Type | Content |
|---|---|---|
| `x`, `y` | number | position of the box (top-left corner), canvas units |
| `w`, `h` | number | size of the box (omitted: the exporter's 72×56) |
| `icon` | text | key of the canonical icon registry (next section); free string in the loader — the exporter draws `generic` and lists the unknown ones at the end of the SVG |
| `label` | text | label drawn by the box (omitted: the block id) |
| `color` | text | `#rrggbb` or a color from the named palette |
| `rot` | integer | glyph rotation: `0`, `90`, `180` or `270` |

Per edge (`layout.edges[]`, `from`/`to` = an edge of the model):

| Member | Type | Content |
|---|---|---|
| `points` | array | polyline *waypoints* `{"x","y"}` (max. **1024**); omitted: automatic orthogonal routing |
| `label` | text | edge label |

Per model: `layout.canvas = {"w", "h", "grid"}` (size of the plane and
grid for auto-positioning; omitted: the exporter computes one).

Validation (in the loader, errors that name the model and the field):
finite coordinates and *waypoints* with `|v| <= 1e6`; `color` with regex
`#rrggbb` or palette; `rot` in the set; `label` of up to **256** bytes;
`icon` of 1..**64** bytes; `canvas.w/h/grid` positive and within range;
`layout` `blocks`/`edges` entries that do not correspond to a block,
instance or **declared** edge of the resolved model are an error (with
candidates for a possible typo — an instance box is a candidate);
repeated entries too.

**Layout inheritance (derived models × graphics layer):** a derived
model **inherits the full layout of the base**; its declared entries are
**merged field by field** over it: a block entry is matched by `id`
(present fields win, absent ones inherit; a new `id` is added), an edge
entry by its `(from, to)` pair, and the canvas field by field.  A
derived model without `layout` draws exactly like its base.

**Rendering of instances (collapsed / expanded):** by default the
exporter draws an instance as a **collapsed box** (its layout entry;
`generic` icon unless the entry sets another).  `--expand <instancia>`
(repeatable; composite ids such as `w1$avr1` for nested ones) opens that
instance: it draws the submodel's content recursively over its own
layout, with the origin of the sub-canvas at the box corner and scale
1:1; `--expand-all` opens them all.  Expanding a nested instance also
opens its ancestors.  `--expand` names that are not instances of the
model are an error that lists the available ones.

## Canonical icon registry

Constant in the exporter (`tools/draw_models/registry.py:ICONS`), custom
hand-drawn SVG glyphs, scalable and rotatable:

`machine_round` (M in a circle), `machine_salient` (M, salient poles),
`machine_cls` (G in a circle), `turbine_steam`, `turbine_hydro`,
`turbine_gas`, `turbine_wind` (turbine trapezoid with
steam/droplet/flame/blade), `governor` (R% in a circle), `exciter` (E in
a rectangle), `avr` (+V in a rectangle), `pss` (triangle with ~), `bus`
(bus bar), `line` (Z), `transformer` (double circle), `breaker` (x in a
square), `load` (arrow to a box), `motor` (M in a circle), `svc` (ΔQ),
`inverter` (H bridge), `battery` (cell with terminals), `solar` (panel
in a grid), `generic` (box with ?).  Any other key falls back to
`generic` and is listed at the end of the SVG as *"unknown icons"*.
Named palette: `red`, `orange`, `yellow`, `green`, `cyan`, `blue`,
`purple`, `magenta`, `gray`, `black`, `white`.

## Complete example

`examples/models/tgov1_family.json` (loaded by a test of the doctest
binary): TGOV1 base library with layout and icons, and two derived
units — one only retunes constants, the other also moves and recolors a
block.  The JSON is the file, except that the layout edges are
abbreviated here (all 7 are in the repo):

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

`u1` inherits the whole layout (draws like the base); `u2` moves and
recolors only `droop`.  `examples/models/sexs.json` is the repo's real
model (SEXS) with its reference SVG, regenerable with
`DRAW_MODELS_REGEN=1 pytest tools/draw_models/tests`.

## Composition example

`examples/models/unit_andina.json` (also loaded by the doctest): the
`machine_roe` / `avr_roe` / `gov_tgov` library (submodels with their own
layout), the plain model `gen_roe_gov`, an **extended** derived model
`gen_roe_gov_andina` (retunes `gvalve`/`gturbine` and **adds** the PSS
`pss_w` + `pss_g` with its output `vstab`, all hanging from the
inherited signal `dw`), and the composite model `unit_andina` that
**instantiates** `gov1` + `mach1` + `avr1` with per-instance overrides:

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

The complete file (with the layout of each submodel and the instance
boxes) is in the repo, with its collapsed (`unit_andina.svg`) and
expanded (`unit_andina_expanded.svg`, `--expand-all`) reference SVGs.

## Loading and validation

A models.json is untrusted input, like a dyn.json: `ModelLoader`
(`include/gtopt_stability/models/model_loader.hpp`) checks all of it
before anything reaches the engine, and every error names the file, the
model and the reason.  The steps, in order:

1. **File layer**: read through gtopt's file layer (the path sandbox;
   `.json.gz` / `.json.zst` are decompressed in memory).  `format` must
   be `gtopt-stab-models/1`; any other value is rejected.
2. **Schema check**: closed vocabularies (block kernels, limit kinds,
   `target` = `machine` | `converter`), the limits in the table below,
   and `meta` sizes (description, references, an ISO `updated` date).
3. **Names**: a model name that the loader already holds, **from any
   file**, is a load error.  Nothing shadows anything; the error names
   both definitions.  The bundled library (`library/models`, or
   `GTOPT_STAB_LIBRARY`) applies the same rule across its package
   files.
4. **Derivation and composition**: `base` and `instances` resolve
   against models from the same file or from files loaded earlier.
   Cycles, unknown bases, depth past 32, override blocks that do not
   exist, and empty or dotted instance ids are errors.
5. **Graph validation**: `visit_runtime_graph_problems`, the runtime
   twin of the compile-time `graph_ok`.  It catches dangling edges
   (an edge from or to a block or port that does not exist), ports and
   outputs not wired exactly once, unused blocks and inputs, algebraic
   loops (a cycle with no state), duplicate block, state or signal ids,
   unknown kernel parameters, and unknown source or sink endpoints for
   the `target`.
6. **Compile and cache**: the compiled graph is cached by (format,
   resolved-content fingerprint).  A derived model and its explicit
   twin share one entry, and so do a composed model and its
   hand-flattened twin.

### Where models.json files come from

| Caller | Files | Order |
|---|---|---|
| bundled library | every `*.json` under `library/models` (or `$GTOPT_STAB_LIBRARY`), recursively | path order |
| oracle request (`gtopt-stab-oracle/1`) | `models_file`, relative to the request | one file |

Several files merge with a hard collision: two files that define the
same model name fail the load.  Per-file `schema_version` and the
gtopt-side `stability.models_files` array with a per-check
`models_file`  are **not implemented yet**.  Until
they are, a calibrated variant of a library model needs a new name,
for example a derived model with `base` and `param_overrides`.

## Limits

| Limit | Value |
|---|---|
| blocks per model | 96 (`k_graph_max_blocks`), counted after flattening |
| signals per side | 32 (`k_model_max_signals`) |
| derivation chain depth | 32 (`k_max_model_derivation_depth`) |
| instance nesting depth | 32 (`k_max_model_instantiation_depth`) |
| coordinate / waypoint | finite, `|v| <= 1e6` (`k_layout_coord_max`) |
| waypoints per edge | 1024 (`k_layout_max_points`) |
| block/edge `label` | 256 bytes (`k_layout_max_label`) |
| `icon` | 64 bytes (`k_layout_max_icon`) |
