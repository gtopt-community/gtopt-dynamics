# gtopt-dynamics GUI: design

Status: proposal, 2026-12-06.  Survey with sources:
[`survey.md`](survey.md) (deep-research notes in four parts: commercial
tools, open tools, general editors + gamification, web libraries).

## 1. The problem

Stability data is edited as **many small subsystems**, not as one
picture: a plant (machine, step-up transformer, AVR/PSS/governor,
auxiliaries), a zone of a few buses, one branch with its parallel
circuits and taps, one controller block diagram, one event sequence.
A whole-system diagram of the SEN (≈ 1 000 substations) is useless for
that work; it is only a map to find the subsystem.

## 2. What the survey says (short)

| Finding | Evidence | Consequence |
|---|---|---|
| The established answer to "part of a network" is a **generated neighbourhood diagram**: PowerFactory's Diagram Layout Tool "K-neighbourhood", PowSyBl NAD `voltage_level_ids` + `depth`, PSS/E auto-draw from a bus | [DIgSILENT: Network Model Diagrams](https://www.digsilent.de/en/paper-reader-pf-en/network-model-diagrams-in-powerfactory.html), [pypowsybl NAD](https://powsybl.readthedocs.io/projects/pypowsybl/en/stable/user_guide/network_visualization.html) | Focus views generated around the selection, k hops, are the core view |
| **Discrete levels of detail**, not continuous semantic zoom: PowerFactory substations as Composite Node / Design View / Detailed Graphic; no tool documents semantic zoom | DIgSILENT (same page) | A ladder of named levels with breadcrumbs, each with its own layout |
| Controllers attach to machines through **typed slots** (PowerFactory composite frame: vco, pss, …) or a per-machine list of model records (PSS/E dyr, PowerWorld) | [DIgSILENT FAQ, slots](https://www.digsilent.de/en/faq-reader-powerfactory/what-are-the-definitions-for-the-slots-like-vco-pss-used-in-the-standard-composite-frames-included-in-the-global-library.html), [PowerWorld Model Explorer](https://www.powerworld.com/WebHelp/Content/MainDocumentation_HTML/Transient_Stability_Data_Model_Explorer.htm) | Plant view = a frame with slots by role (from the schema's `role` / `attach`) |
| **Bulk editing lives in tables** per model class (PowerWorld Model Explorer adds the chosen model's parameters as columns; PSS/E dynamics spreadsheet) | PowerWorld (same), [psspy forum](https://psspy.org/psse-help-forum/answers/1005/revisions/) | A Model Explorer table per class, multi-select + fill |
| Parameter dialogs generated from block parameters, with prompts, units, help, enable rules: **Simulink masks**; OMEdit shows units and descriptions inline | general-editors notes | Schema-driven forms are the industry pattern; keep them |
| **Templates with per-instance overrides** (Unity prefabs, Figma components; identity fields excluded; key list overrides by stable key, not row index) | general-editors notes | "Copy plant as template" with override tracking |
| **Errors stay on the node** and an errors panel has "Locate" (ComfyUI, Node-RED status badges); no power tool badges errors on its diagrams | general-editors and commercial notes | Badges on tree, diagram and field + Problems panel with Locate: a real gap we can fill |
| Results on diagrams: PowerWorld transient contour steps through stored results; PowerFactory colours by results | commercial notes | Time scrubber colouring the focused view |
| One gesture = one undo step (tldraw marks); Grafana encodes selection in the URL | general-editors notes | zundo with grouped steps; view state in the URL |
| Gamification: effects small and contextual (g ≈ 0.26, education); **rewards tied to completion can lower intrinsic motivation** (Deci, Koestner & Ryan 1999); Stack Overflow badges steer aggregates, most users indifferent | general-editors notes | Informational feedback only (completeness, validity, next task); no points, leaderboards, streak nags |
| React Flow (MIT, v13, hundreds of nodes fine, ~1 000 complex nodes anecdotal limit); ELK layered with ports (EPL-2.0 OR GPL-3.0, 438 KB gz → worker, lazy); uPlot (MIT, fastest canvas time series, synced cursors); cmdk + uFuzzy; zundo | web-libraries notes | Stack below |
| `@powsybl/network-viewer` 3.9 (MPL-2.0) renders NAD/SLD from **Java-generated SVG + metadata**, peers React 19.2 + MUI 9, pins deck.gl ~9.3 | open-tools and web-libraries notes | Not now: our SLD source is the operator's own PowerFactory drawings (§3) |

## 3. First-class input: the operator's own diagrams (PowerFactory DGS)

PowerFactory DGS exports carry the diagrams; `pf2gtopt` will write them
as a side-car `<case>.diagram.json` (branch `ready/pf2gtopt-graphics`
in gtopt, `scripts/pf2gtopt/graphics.py`):

- CEN SEN (`CEN_dgs_v2.dgs`): 752 `IntGrfnet` pages, one per
  substation / voltage level ("Andalien 66 kV"); 51 430 symbols
  (`IntGrf`: centre, size, rotation, symbol name, `pDataObj` → element);
  53 001 connector polylines (`IntGrfcon`); GPS on 949 substations.
- `gb_reduced_complete_static_dynamic.dgs`: controller pages (e.g.
  "Graphic WECC REEC_C") with block symbols, ports and positions.

Use in the GUI:

| View | Source, in order of preference |
|---|---|
| Substation / voltage-level focus | the operator's page from `diagram.json`; ELK only where no page exists |
| Overview | GPS of substations (MapLibre + deck.gl, free vector tiles: OpenFreeMap or a self-hosted Protomaps PMTiles; never Google/Bing/Esri); without GPS a schematic overview (deck.gl `OrthographicView`) |
| Controller block diagram | the controller page as the starting layout; else a template layout per model; else ELK |
| Plant, branch, neighbourhood | generated (ELK layered), symbols reused from the SLD style |

The data are CEN / operator public data republished by VeraGrid: they
stay in the data directory; tests use synthetic or small subsets.

## 4. Views

Level ladder (breadcrumbs always visible; `Esc` goes one level up):

```
System ▸ Zone ▸ Substation ▸ Plant ▸ Device ▸ Controller
```

### 4.1 Layout of the screen

```
┌──────────────────────────────────────────────────────────────────────────┐
│ kundur_k2a ▾  System ▸ Area 1 ▸ B1 20 kV ▸ Plant G1      ⌘K  ↶ ↷  ● 3 ⚠ 1 │
├──────────────┬────────────────────────────────────────┬──────────────────┤
│ NAVIGATOR    │ FOCUS VIEW  [Plant] Substation Branch  │ INSPECTOR        │
│ ▾ Area 1  92%│ Neighbourhood k=2  Zone   ⟲ layout     │ G1 · SIXTH       │
│   ▾ B1 ●     │                                        │ ── machine ──    │
│     G1  ✓    │     ┌─────┐  ┌─────┐  ┌─────┐          │ h   6.5   s      │
│   ▸ B2 ●     │     │ AVR │  │ PSS │  │ GOV │  slots   │ xd  1.8   p.u.   │
│ ▸ Area 2  71%│     │SEXS │  │STAB1│  │TGOV1│          │ xdp 0.30  p.u. ⚠ │
│              │     └──┬──┘  └──┬──┘  └──┬──┘          │  X'd ≥ X''d ok;  │
│ MODELS       │        └───efd──┴──ω────pm             │  typical 0.2–0.4 │
│ Machines (4) │          ┌───────────┐                 │ td0p 8.0  s      │
│ Exciters (4) │  B1 ═════│  G1  ~    │═T1═ B5 ═ L5-6  │ ── controllers ──│
│ Governors(4) │          └───────────┘                 │ + attach PSS ▾   │
│ PSS (4)      │                                        │ ─────────────────│
│ Events (2)   │ ▁▂▃▅▇ time ├────●──────────┤ 1.05 s   │ Quick test ▸     │
├──────────────┴────────────────────────────────────────┴──────────────────┤
│ PROBLEMS 1   RUN ● bdf 3.0 s ▮▮▮▮▮▮▮▯▯ 72 %   PLOTS   COMPARE   LOG      │
└──────────────────────────────────────────────────────────────────────────┘
```

- **Navigator** (left): tree Zone → Substation (voltage level) → Plant
  / Bus, with a completeness figure per node; below it the **Model
  Explorer** (one entry per model class with counts, PowerWorld style)
  opening a bulk table.
- **Focus view** (centre): one subsystem at a time, tabs for the focus
  kinds below; double-click any element to refocus on it.
- **Inspector** (right): schema-driven form of the selection.
- **Dock** (bottom): Problems, Run, Plots, Compare, Log; the time
  scrubber of the current run sits under the focus view.

### 4.2 Focus kinds

| Kind | Content | Layout |
|---|---|---|
| Plant | machine + step-up transformer + its controllers as **slots** (AVR, PSS, governor, IBR REGC/REEC/REPC), auxiliary load; empty slots show "attach ▾" | fixed frame template (slots around the machine), the electrical part by ELK |
| Substation | buses of one site / voltage level, its branches leaving to neighbours (stubs labelled with the far bus) | operator page from `diagram.json`, else ELK layered |
| Branch | one line / transformer with its parallel circuits, taps, both terminal buses | template |
| Neighbourhood | everything within k hops of the selection (k = 1–4 slider) | ELK layered, stress fallback for meshes |
| Zone | buses of an `ElmZone` / area, boundary branches as stubs | ELK, or GPS when present |
| Controller | block diagram of one device | §4.3 |
| Events | timeline of the event sequence | §4.4 |

The whole-system overview exists only to navigate (map with GPS,
schematic otherwise); clicking it opens a focus view.

### 4.3 Controller block diagrams

React Flow with ELK (ports, orthogonal edges).  Blocks show their live
parameter values and limits, edits go to the same schema field as the
inspector (one source of truth).  Layout source: the PowerFactory
controller page when the case came from a DGS, else a template per
model (IEEE 421.5 / WECC drawings encoded once as JSON in
`gui/web/src/templates/`), else plain ELK.

**Decision:** the block *structure* (blocks, ports, which parameter
feeds which block) is not in the daw contracts today.  It will come
from the engine registry: each model's DAE assembly declares its block
graph next to its states, `--dump-schema` emits it (`blocks` per
model), and the schema-sync test covers it.  Until then the controller
view is the **slot frame** of §4.2 plus the parameter form; templates
and DGS pages render read-only diagrams.

### 4.4 Events

A timeline (time axis, one lane per element) with drag-to-move,
paired fault / clear markers drawn as a bar (duration visible),
line trip / close as markers.  Creating "fault at B7 for 100 ms" is one
gesture from the bus context menu.  The table view stays available.

## 5. Interactions

- **Command palette** `⌘K` / `Ctrl+K` (cmdk + uFuzzy): elements by name,
  model, bus, substation ("genrou ralco"), and actions in context
  ("attach PSS", "open neighbourhood k=2", "run", "compare with
  reference").  Linear-style: actions follow the selection.
- **Keyboard first:** `F` frame selection, `Enter` refocus, `Esc` level
  up, `[ ]` previous / next problem, `R` run, `.` quick test.
- **Bulk edit:** multi-select in a view or the navigator → "edit in
  table" with the model class columns; fill-down, paste from a
  spreadsheet, per-cell validation.
- **Undo / redo:** zustand + zundo; one gesture = one step; history
  survives refocus.
- **Diff vs saved case:** changed fields marked in forms and tables,
  a "changes" list with revert per field; save writes the workspace,
  "save as" / export zip writes the case.
- **Templates:** copy a plant (machine + controllers) as a template and
  apply it to other generators; identity fields (`uid`, `name`,
  `generator`, `mbase`) are excluded; overrides tracked per field
  with "revert to template" (Unity prefab / Figma component).
- **URL state:** focus, selection and run in the URL (Grafana), so a
  view can be bookmarked or shared.

## 6. Validation and health

- **Inline** red (error) / amber (warning) badges on navigator rows,
  diagram symbols and form fields, from the input checker (today the
  backend's schema checks; the C++ `check-input` report drops in behind
  the same interface, element / field / value / rule / message).
- **Problems panel** with Locate (refocuses the view on the element)
  and **fix-it** actions where the rule has one: typical-value tables
  per model (Kundur, IEEE Std 1110, PSS/E model docs; source shown),
  consistency rules (Xd > X'd > X''d, T'do > T''do, ZIP shares sum to
  1, R > 0 for governors).
- The run button is disabled with a reason while errors remain.
- **Health score** per plant, substation and zone: share of plants
  with (1) dynamic data present for every slot the plant needs, (2) no
  error, (3) initialised (residual of the last quick test or run below
  tolerance).  Shown as "38/52 plants validated" on the navigator node,
  never as points.

## 7. Instant feedback: quick tests

Short runs of the focused subsystem, seconds, with a plot in place:

| Test | Case built by the backend |
|---|---|
| Plant vs infinite bus (SMIB) | the plant's machine and step-up transformer, a Thevenin equivalent of the rest of the network at the terminal bus (from Z-bus of the load-flow point), fault at the HV bus |
| AVR step | machine open-circuit or SMIB, +5 % voltage reference step |
| Governor step | plant on an isolated load, −0.2 Hz equivalent load step |

They use the same engine binary and the builtin LU; the full run stays
an explicit action.  The quick test result also sets the plant's
"initialised" health.

## 8. Results tied to the diagram

- Click a bus → V(t); a machine → δ, ω, Pe, Efd; a governor → Pm;
  a line → P, Q.  Plots in the dock (uPlot, synced cursor, min/max
  decimation to pixel width).
- **Time scrubber** under the focus view colours buses by |V| and
  machines by ω deviation at the scrubbed time, and animates on play.
- **Compare** two runs or a run and a reference CSV: overlay + error
  trace + max/RMS error (the backend computes them).
- Output verdicts of the engine's `check-output` (stability flag,
  frequency nadir, RoCoF, settling, V range, reference error) as a row
  of tiles at the top of the results dock.

## 9. Gamification: decisions

The survey's evidence (above) favours *informational* feedback that
supports competence and autonomy and warns against rewards that feel
controlling.  So:

| Idea | Decision | Reason |
|---|---|---|
| Progress per area ("38/52 plants with validated dynamics") | **Adopt** | Informational, matches real completion criteria |
| "Next incomplete" queue (`]` jumps to the next plant needing work) | **Adopt** | Turns the meter into an action |
| Guided tour on the Kundur tutorial case | **Adopt** | First-run onboarding; skippable, replayable |
| Quests as engineering checklists ("initialise this plant", "damp the 0.6 Hz mode below 5 % → tune the PSS") | **Adopt, opt-in** | Real tasks with a measurable end state; the damping quest waits for the small-signal engine (F4) |
| Challenge mode (make a fault scenario stable with the smallest parameter change, scored by the normalised change) | **Adopt later, opt-in, tutorial cases only** | Good for training; scoring needs the quick tests first |
| Achievements | **Adopt quietly**: milestone markers in the case history ("all plants validated", "first run matching the reference within 1e-3") | Marks real milestones; no badges wall |
| Points, leaderboards, streaks, loss-aversion nags | **Reject** | Controlling rewards; childish for a professional tool |

## 10. Stack

| Need | Choice | Notes |
|---|---|---|
| App | React 19 + TypeScript (strict) + Vite | anax stack |
| State | zustand 5 + zundo (undo) | grouped steps |
| Node graphs (plant frame, focus views, controller diagrams) | @xyflow/react 13 (MIT) | memoised custom nodes; hundreds of nodes fine |
| Layout | elkjs 0.12 (EPL-2.0) in a Web Worker, lazy-loaded | layered + ports |
| Overview | deck.gl + MapLibre, OpenFreeMap / Protomaps PMTiles | only for the overview |
| SLD | operator pages from `diagram.json` drawn with our own SVG symbol set | @powsybl/network-viewer rejected for now (needs Java-generated SVG, MUI 9 peer, deck.gl ~9.3 pin); revisit with a pypowsybl export |
| Plots | uPlot | synced cursors |
| Palette / search | cmdk + uFuzzy | |
| Data | Arrow IPC from the backend (apache-arrow) | |
| Backend | FastAPI (`gui/server`), gtopt_shared, guiservice security | done |

## 11. Phases

| Phase | Scope |
|---|---|
| M1 (done) | `--dump-schema` registry + sync test, `--report`, backend with tests |
| M2 editor | navigator + Model Explorer tables, inspector forms (schema-driven, vitest), plant slot frame with attach / detach, neighbourhood focus (ELK), events timeline + table, command palette, undo / redo, diff, Problems panel with badges |
| M3 run + results | run panel (status document, Stop / Checkpoint / Kill), plots, compare, operating point, scrubber colouring, export; Playwright smoke on Kundur (open, edit, run, plot) |
| M4 operator diagrams | `diagram.json` substation pages and overview map with GPS, quick tests (SMIB, AVR step, governor step), health scores |
| M5 | controller block diagrams from the engine's block graph, templates with overrides, tour and quests |
