# gtopt-dynamics GUI

Web editor and result viewer for gtopt-dynamics cases (network `*.json` +
dynamic side-car `*.dyn.json`).  Design and decisions:
[`docs/design.md`](docs/design.md); survey: [`docs/survey.md`](docs/survey.md).

- `server/`: FastAPI backend (package `stabgui`): cases and workspaces,
  schema-driven validation, engine runs, results (Arrow IPC / CSV /
  Parquet), comparisons.
- `web/`: React 19 + TypeScript + Vite frontend; forms, tables and
  diagrams are generated from the engine's schema registry
  (`gtopt_stab --dump-schema`, committed as `schema/registry.json`).

Everything binds to 127.0.0.1 and talks only to the local backend: no
external services, no telemetry, no map tiles.

## Start

```bash
# once: engine, backend venv, frontend
cmake --build build                      # builds build/standalone/gtopt_stab
bash gui/server/setup_env.sh             # uv venv + gtopt_shared + stabgui
# (gtopt as for the C++ build: GTOPT_SOURCE_DIR, else the gtopt.lock commit)
(cd gui/web && npm ci && npm run build)  # gui/web/dist

# run (serves the built frontend and the API)
cd gui/server && .venv/bin/python -m stabgui      # http://127.0.0.1:8765
```

- Engine: `GTOPT_STAB_BIN`, else `build*/standalone/gtopt_stab` of the
  checkout, else the self-contained install prefix
  `$GTOPT_STABILITY_PREFIX/bin/gtopt_stab` (default
  `~/opt/gtopt-stability`, one directory; nothing is installed into
  `~/.local` or `/usr/local`), never `PATH`.  Every run starts under `ulimit -c unlimited`;
  `STABGUI_NICE=10` adds `nice -n 10`.
- Cases: the checkout's `cases/` plus `STABGUI_ROOTS` (`:`-separated);
  workspaces live in `STABGUI_WORKDIR` (default
  `~/.cache/gtopt-stability-gui`).
- Binding to anything but loopback needs a token
  (`GTOPT_GUI_AUTH_TOKEN`, the guiservice rules); the launcher prints the
  login URL.

Frontend development with hot reload: run the backend as above, then
`cd gui/web && npm run dev` (Vite on 127.0.0.1:5173, `/api` proxied to
`STABGUI_BACKEND`, default `http://127.0.0.1:8765`).

## Using it

- Pick a case (or upload the two JSON files / a zip); you edit a
  workspace copy.  **Save** writes the workspace, **Export zip** /
  save-as writes a case.
- **Navigator**: plants with completeness dots and meter, buses, the
  model explorer (one table per model, bulk "Set field to value" on the
  selected rows), event timeline.
- **Focus views**: Plant (slots per role: machine, AVR, PSS, governor;
  attach from the schema's models, detach), Block diagram (the
  controller's transfer-function blocks from the engine's own block
  graph, `x-blocks`; parameter values shown, a click focuses the field;
  the active or latest run's values on the wires at the result cursor,
  with a time slider),
  Neighbourhood (k hops around the selection, ELK layout), Operator page
  (the PowerFactory pages of a pf2gtopt `<case>.diagram.json` side-car;
  click selects the gtopt element), Map (substations by GPS, no tiles),
  Events (timeline + table + quick tests: cleared fault, fault cleared by
  a line opening, line trip, load step), Table.
- **Health** of every plant (Navigator icons, checklist in the Plant
  view): inputs validated; initialised in equilibrium (no speed or angle
  drift before the first event of the latest run); quick test passed
  (swing relative to the centre of inertia and final speed after the
  disturbance).  **Zones** (the diagram's substations, else islands of
  equal nominal voltage): inputs validated, final voltages, worst plant
  quick test.  A run on other inputs (or unsaved edits) is not used to
  judge: the steps ask for a new run.
- **Multi-file cases** (docs/gtopt-integration.md §4.1): a side-car may
  name more files (`network` as a list, `files`, `protection_files`):
  plant-type libraries, instance files, event files.  They are merged by
  uid like gtopt's planning files: an element has one definition (an
  identical repeat is accepted, a different one is a problem naming both
  files and blocks runs); options merge field by field, last file wins.
  The Navigator lists the files; the inspector shows where each element
  comes from and, for devices of a plant type, which fields come from
  the type, are overridden or derived.  Edits go to the file the element
  came from (new ones to the instance file, events to the events file);
  an edit of a typed device is an override of that plant, unless "Edit
  the type instead" is confirmed (then every plant of the type that does
  not override the value follows, and the library copy changes).  A
  library record (uid'd, e.g. protections) is read-only until confirmed.
  The run gets the merged documents.  Example: `cases/kundur_k2a_lib`.
- **Plant types** (Plant view, "Plant type"): from the libraries of the
  case and the default `lib/plant_types/*.json` (steam unit with the
  Kundur data, salient-pole hydro, classical machine).  Applying one
  makes the plant an instance (`plant_array`: generator uid → type +
  overrides) in one undo step; a default library a plant uses joins the
  case's `files` on save.  mbase is the generator's `rated_power`, else
  the type's, else pgen / pf.
- **Guided tour** of the Kundur case ("Tour" in the top bar or the
  palette): eight steps that open each view and outline what they
  explain; it never edits or runs anything.
- **Inspector**: form generated from the schema with units, bounds,
  references and inline errors; changed fields are marked.
- `Ctrl K` command palette (elements and actions), `Ctrl Z` / `Ctrl
  Shift Z` undo / redo, `Ctrl S` save, `Esc` clears the selection.
- **Run**: solver, horizon, tolerances, max step, linear solver
  (`builtin` default).  Runs are refused while the input check has
  errors.  No timeout.  Stop sends SIGTERM (the engine writes what it
  has), Checkpoint SIGUSR1 (when the engine announces it), Kill SIGKILL
  only after confirmation.
- **Plots**: signals by element, presets (rotor angles, speeds, bus
  voltages, Efd, Pm, line flows), one chart per unit with synced cursors,
  a time scrubber that also labels bus |V| in the neighbourhood view,
  CSV / Parquet export.  **Compare** a signal with another run or a
  reference CSV (scale, offset, angle unwrap): overlay (B dashed), error
  chart with a zero line, the shaded tolerance band and the largest error
  marked, and a match verdict against the tolerance.
- **Verdicts** of a finished run (screening, not a grid-code check):
  initialisation residual, rotor-angle spread relative to the centre of
  inertia (90 / 120 / 180 deg steps), damping of the dominant swing after
  the last event (5 % / 3 % / 0), final bus voltage, final speed
  deviation.  Each tile shows good / warning / serious / critical with an
  icon and a word; a click moves the result cursor to the time.  The
  engine's own check-output verdicts, when written, come first.
  **Operating point**: the load flow at t = 0.
- **Start from** a gtopt operating point (`--emit-operating-points`,
  docs/gtopt-integration.md §4.5): pick (scenario, stage, block) among
  the points in the workspace's `ops/` (a case's `operating_points/` is
  copied there; import a gtopt output directory or upload a file).  The
  point's network fingerprint is compared with the case's: a mismatch,
  or one that cannot be verified, refuses the run (HTTP 409) unless
  "run anyway" is ticked.  Such a run is NOT COHERENT with its case: the
  reason is in run.json, and a red "NOT COHERENT with case" badge marks
  every verdict tile, the plant health, the navigator, every plot and
  the comparison; its CSV / Parquet exports carry a first column
  `NOT_COHERENT_with_case` (Parquet: the reason in the schema metadata),
  a `.NOT_COHERENT.` file name and an `X-GTOpt-Coherence` header.
  The run gets the case with the point applied (P/Q/V setpoints, units
  out of service removed with their models, demands, line status and
  taps, slack); the workspace documents stay as they are.  The
  fingerprint is gtopt's (`gtopt-network-v1`), and only
  the engine computes it: `gtopt_stab --case NET --fingerprint` on the
  case's network.  The GUI builds no rows and has no hash of its own;
  an engine without `--fingerprint` leaves the case's fingerprint
  unknown (said in the picker), so no point can be verified and every
  run from a point needs "run anyway".  A point without its own
  fingerprint takes its stage's from an imported `gtopt_manifest.json`
  (`network_fingerprints`).
- **Coherence** (dock tab, §4.3): the seven checks V1-V7 between the
  stability case and gtopt, every row from gtopt's coherence report,
  imported with the operating points (`coherence.json` in the validation
  framework's report format, `validation_result_to_json`, rules such as
  `V1.zero_impedance`).  The GUI recomputes none of them; without a
  report each row says it needs one.
- **Same verdict as the engine**: on open, save and run the merged case
  is also judged by `gtopt_stab --check` (when the build has it; same
  report format as gtopt's validation framework), on
  the documents as the engine would load the files (arrays concatenated,
  identical repeats dropped), so the GUI never accepts what the engine
  rejects.  `tests/test_engine_parity.py` holds the parity fixtures.

## Tests

```bash
cd gui/server && .venv/bin/python -m pytest -q --cov    # backend, >= 90 % branch
cd gui/server && .venv/bin/ruff check . && .venv/bin/pylint stabgui tests && .venv/bin/mypy stabgui
cd gui/web && npm test            # vitest: schema -> form generator, case model, chart helpers
cd gui/web && npm run lint && npm run typecheck
cd gui/web && npm run e2e         # build + Playwright headless on kundur_k2a
```

The e2e test starts its own backend on port 8799 with a temporary
workdir; `STABGUI_SCREENSHOTS=<dir>` saves the screenshots used in
`docs/screenshots/`.  Browsers: `npx playwright install chromium` once.
