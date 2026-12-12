# Block graph of a device model (for `--dump-schema`)

What the GUI needs from each dynamic model to draw and edit its
controller block diagram.  Emitted per model inside the schema registry
(`documents[].models[].blocks`), generated from the same C++
declaration the DAE assembly uses, so the schema-sync test covers it.
JSON through daw_json_link, like the rest of the registry.

## Shape

```jsonc
{
  "name": "sexs",                       // existing SchemaModel fields ...
  "key": "sexs_array",
  "role": "exciter",
  "fields": [ ... ],
  "blocks": {                            // new, optional (absent: no diagram)
    "version": 1,
    "reference": "PSS/E SEXS, PSS/E Model Library 35 §10.x",  // drawing it follows
    "inputs": [                          // signals the model READS
      {"id": "vt",   "label": "|Vt|", "unit": "p.u.", "source": "machine.vt"},
      {"id": "vref", "label": "Vref", "unit": "p.u.", "source": "init"},
      {"id": "vs",   "label": "Vs",   "unit": "p.u.", "source": "slot.pss.vs",
       "optional": true}                 // 0 when the slot is empty
    ],
    "outputs": [                         // signals the model WRITES
      {"id": "efd", "label": "Efd", "unit": "p.u.", "sink": "machine.efd"}
    ],
    "blocks": [
      {"id": "sum", "type": "sum", "signs": "+-+",
       "inputs": ["vref", "vt", "vs"]},
      {"id": "leadlag", "type": "lead_lag",
       "params": {"t1": "=ta_tb*tb", "t2": "tb"}},   // field name or =expression
      {"id": "exc", "type": "lag", "params": {"k": "k", "t": "te"},
       "limits": {"min": "emin", "max": "emax", "kind": "nonwindup"},
       "state": "efd"}                   // engine unknown name suffix
    ],
    "edges": [                           // signal wires, port = "<block>.<port>"
      {"from": "sum.out",     "to": "leadlag.in"},
      {"from": "leadlag.out", "to": "exc.in", "state": "x1"},
      {"from": "exc.out",     "to": "efd"}       // a model output
    ]
  }
}
```

## Fields

| Field | Meaning |
|---|---|
| `inputs[].source` | where the signal comes from: `machine.<sig>` (vt, vt_re, vt_im, it, it_re, it_im, pe, pm, pacc, qe, ifd, w, dw, delta, efd0…), `bus.f` (absolute frequency of the machine's bus, 1 + Δf [p.u.]) and `bus.df` (its deviation Δf [p.u.]), both from one shared meter per (bus, T_f, T_w) with `param` = T_f, `network.<sig>` (bus vr / vi), `slot.<role>.<sig>` (another device of the same machine, e.g. the PSS output into the AVR), `init` (set by initialisation: Vref, Pref), `const` |
| `inputs[].init_fallback` | a `slot.*` input solved at initialisation (like `init`) while no producer drives it; driven, it reads the producer's output and the producer initialises to the value solved here (REEC_A / REEC_B `pref` / `qext` under REPC_A) |
| `inputs[].bus` | `bus.*` / `branch.*` inputs: the model field holding the uid of the measured bus (absent, or the field at 0: the bus of the device); for `branch.*` it names the measured end of the line (absent or 0: the from end). Present only when set (REPC_A `busr`, `line_end`) |
| `inputs[].branch` | `branch.*` inputs: the model field holding the uid of the measured line (REPC_A `line`). Present only when set |
| `inputs[].select` | optional: name of the model's integer field that picks the source (e.g. `ics` of IEEEST / PSS2A); `source` is then absent or the default |
| `inputs[].choices` | with `select`: map field value → source endpoint, keys as strings (`{"1": "machine.dw", "2": "bus.f", "5": ""}`); `""` marks a value the engine does not support |
| `inputs[].param` | optional: a field name or a number qualifying the source; for `bus.f` and `bus.df` the frequency meter's filter time constant T_f (sources with the same bus, T_f and T_w share one meter) |
| `outputs[].sink` | `machine.efd`, `machine.pm`, `slot.exciter.vs`, `network.current` (IBR), … |
| `blocks[].type` | one of a closed vocabulary the GUI draws: `gain`, `sum`, `mult`, `div`, `lag`, `lead_lag`, `washout`, `integrator` (`T x' = k·in`, params `k`, `t`, optional non-windup `limits`), `pi`, `pid`, `deadband`, `limiter`, `rate_limiter`, `saturation`, `abs`, `min`, `max`, `switch`, `lookup` (table), `delay`, `custom` (with `label`) |
| `blocks[].params` | block parameter → model field name, or `=expression` over field names (display only; the engine keeps the maths) |
| `blocks[].limits` | `min` / `max` (field names or numbers), `kind`: `windup` \| `nonwindup` \| `output` |
| `blocks[].state` / `edges[].state` | the engine unknown carried by that block / wire (`<device name>.<state>`), so the GUI can show live values and plot it from a run |
| `edges[]` | `from` / `to` are block ports (`<id>.in`, `<id>.in2`, `<id>.out`) or model input / output ids |
| `sum.signs` | one sign per input, in order |
| `reference` | the published diagram the graph follows (IEEE 421.5 section, PSS/E model library page, WECC spec) |

## Rules

- Every `params` / `limits` name must be a field of the same model
  (checked by the schema test), so the inspector and the diagram edit
  the same value.
- Block ids are stable (they key saved layouts and DGS page matches).
- No layout in the engine: positions come from the DGS controller page
  (matched by block id or name), a GUI template, or ELK.
- Machines may declare `blocks` too (swing equation, flux dynamics) but
  it is optional; the slot frame needs only `inputs` / `outputs` of the
  controllers to draw the wires between slots.

## How the GUI uses it

- **Block diagram view**: inputs left, outputs right, blocks layered by
  the edges; feedback edges dashed below.  Summing junctions place each
  input where its wire comes from and print its sign from `signs`.
  Limited blocks show `min` / `max` values and the limit `kind`.
- **Selector inputs** (`select` + `choices`) are drawn as a selector box:
  the record's value and its source (`ics = 2 → bus.f`), the other
  choices greyed out, `param` and its value underneath.  In the inspector
  the selector field becomes a drop-down listing each value with its
  meaning ("2 → bus frequency 1 + Δf [p.u.] (bus.f)"); unsupported values
  are disabled.

