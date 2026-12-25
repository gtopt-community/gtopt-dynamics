English | [Español](input-validation.es.md)

# Input validation

What gtopt-dynamics checks on a case (network + dynamic system +
protections) **before** assembling the DAE, how it is reported, and how
it is used from the command line and from C++.

## 1. Infrastructure

Validation uses the gtopt framework (`gtopt/validation/`), with no types
of its own:

- `case_check_registry()` returns a `gtopt::CheckRegistry<CaseView>`
  with one family per group of elements (§2). `CaseView` is read-only:
  `{net, dyn, opts}`.
- `validate_case(net, dyn, opts)` runs the registry with
  `gtopt::run_checks` (one thread: a stability case is small) and
  returns a `gtopt::ValidationResult`: errors and warnings with their
  `DiagnosticMeta` (family, rule, element class, uid, name, field,
  value).
- Each finding is written with `add_finding`, which fixes the text
  `<arreglo>[uid=<uid> '<nombre>'].<campo>: <mensaje> [<regla>]`.
- The JSON report is gtopt's (`gtopt::validation_result_to_json`), so
  the gtopt tools (GUI, `gtopt_check_json`) read it without adapters.

`ValidateOptions { std::optional<double> t_end; }`: with the horizon
set, events after it are errors.

## 2. Families and rules

All families are cheap (linear in the size of the case) and always
run, also inside `Simulation::build`.

| Family | What it checks | Rules |
|---|---|---|
| `network` | options, buses, lines, generators, demands | `enum.bus_type`, `enum.swing`, `enum.frequency_form`, `enum.frequency_reference`, `enum.unmodeled_generator`, `range.*`, `ref.bus`, `uid.duplicate`, `unique.uid` |
| `machines` | ranges, reactance ordering and assignment of the machine models | `range.positive`, `range.order`, `range.saturation`, `ref.generator`, `unique.machine_model`, `suspect.ra`, `share.unmodeled_constant_power` |
| `converters` | REGC_A: ranges and references | `enum.converter_rate_convention`, `enum.lvplsw`, `range.*`, `ref.generator` |
| `controllers` | exciters, governors, PSS | `range.*`, `ref.machine_model`, `ref.exciter`, `unique.exciter`, `unique.governor`, `unique.pss` |
| `loads` | ZIP, exponential, CIM5 motors | `range.zip_sum`, `range.fraction`, `enum.it`, `ignored.vi`, `ignored.accel`, `ref.demand`, `unique.load_model`, `unique.zip_load` |
| `names` | unique names of buses and devices | `name.empty`, `unique.name` |
| `events` | type, references and times of the events | `enum.event_type`, `event.time`, `event.horizon`, `event.missing_ref`, `event.admittance`, `event.clear_order`, `event.clear_without_fault` |
| `protections` | meters, relays, EDAC / EDAG | `enum.protection`, `protection.*`, `range.protection`, `edac.total_share`, `ref.line`, `ref.loop` |

In addition, a case that cannot be read produces a single error of the
`load` family, rule `load.parse`, with the parser's message.

Load-flow and initialization stage (`gtopt_dyn --check`, by default;
`--check=structural` skips it; `CheckOptions::load_flow`): if the
structural validation has no errors, the simulation is built without
integrating (acpf load flow, one slack per island, and initialization
of the devices):

| Family | Rule | Severity | What |
|---|---|---|---|
| `network` | `lf.no_convergence` | error | the load flow does not converge |
| `network` | `lf.tolerance` | warning | only the fallback tolerance (1e-10) was reached, with the mismatch achieved |
| `network` | `lf.q_limits` | warning | the Q of a bus falls outside the sum of the `qmin`/`qmax` ranges of its units |
| `machines` | `init.failed` | error | the initialization of a device fails |
| `machines` | `init.residual` | warning > 1e-9, error > 1e-6 | max \|F(0, z0, 0)\|: the initial point is not an equilibrium |

Related network rules: `count.slack` (two slacks in one island, or an
island with neither a slack nor a unit that holds the voltage),
`slack.auto` (warning: an island without a slack takes the bus of its
largest PV unit), `range.impedance` (zero-impedance line without
`options.zero_impedance`), `enum.zero_impedance` and
`range.operating_point` (`vm` without `va_deg` or vice versa).

Severity:

- **Error**: the case is not simulated (data out of domain, broken
  reference, impossible event).
- **Warning**: the case is simulated but should be reviewed:
  - `suspect.ra`: stator resistance > 0.05 p.u., or greater than or
    equal to X''d (X'd in GENCLS); typical of data in ohm or in another
    base;
  - `share.unmodeled_constant_power`: the generators without a dynamic
    model taken as constant power exceed 20 % of the scheduled MW
    (`options.unmodeled_generator` selects another form);
  - `ignored.*`: a field that is read but not used by the model.

## 3. Command line

```bash
gtopt_dyn --check --case caso.net.json --dyn caso.dyn.json
```

Validates without simulating, writes the gtopt JSON report to standard
output and exits with 0 if there are no errors and with 1 if there are
(warnings do not change the exit code). Example of a finding:

```json
{"severity":"error","family":"machines","rule":"range.positive",
 "element_class":"genrou_array","uid":3,"name":"G3","field":"h",
 "value":"0","message":"genrou_array[uid=3 'G3'].h: must be > 0 [range.positive]"}
```

## 4. From C++

```cpp
const auto r = gtopt::stab::validate_case(net, dyn, {.t_end = 10.0});
if (!r.ok()) {
  spdlog::error("{}", gtopt::stab::error_text(r));
}
```

- `t_end` is the horizon of the run: an event at or after it is an error
  (`event.horizon`), because the run would leave it out.  The command
  line refuses such a run (exit 2; `--check` with `--t-end` reports it),
  and so do `StabilityEnv::solve` and the oracle (`E_INPUT`).
- `count_rule(r, "range.positive")` counts the findings of a rule (used
  by the tests).
- A new family is added in `case_check_registry()` with
  `CheckCost::cheap` and a description; the rules of a new `ModelKind`
  go in its `validate` hook
  (`gtopt::CheckFamily<CaseView>::RunFn`).

## 5. Tests

`test/source/test_validate_case.cpp` covers each rule with a minimal
case that triggers it and another that does not, the order and the
families of the registry, the text of the messages and `--check` (exit
code and JSON). The models with rules of their own (motors,
protections, REGC_A) test them in their own files
(`test_load_models.cpp`, `test_protection_*.cpp`, `test_regca.cpp`).

## 6. Tier 2 (Python): `gtopt_stability_check_input` / `_output`

The `python/gtopt_stability_checks` package adds checks that do not
belong in the engine, on top of gtopt's `gtopt_shared.checks` (Finding,
CheckRegistry, JSON report); there are no types of its own.

```bash
GTOPT_SOURCE_DIR=<checkout de gtopt.lock> python/setup_env.sh
python/.venv/bin/gtopt_stability_check_input \
  --case caso.json --dyn caso.dyn.json [--manifest gtopt_manifest.json --stage 1]
python/.venv/bin/gtopt_stability_check_output --trajectory t.csv \
  --report r.json --protection-out prot/ [--profile cen --t-event 1 --t-clear 1.1]
```

- **Engine closed by default**: `GTOPT_DYN_BIN` or a build
  of this checkout (`build*/standalone/gtopt_dyn`); `PATH` only with
  `GTOPT_ALLOW_PATH_TOOLS=1`, with a warning (the same resolver as
  `gtopt_shared.gtopt_binary`). `gtopt_shared` and
  `gtopt_check_fingerprint` are installed from the gtopt checkout of
  the build, never from PyPI.
- **Input**: tier 1 is `gtopt_dyn --check` and its JSON goes unchanged
  under `tier1`. Tier-2 checks: `param_bands` (machine data outside the
  typical bands; warnings only), `unit_rating` (scheduled P [MW] over
  `mbase` [MVA]) and `fingerprint` (the network rows of
  `--fingerprint --rows` re-hashed with `gtopt_check_fingerprint`, and
  with `--manifest` compared with the network of the stage of the gtopt
  run).
- **Output**: physical checks always (`finite`, `report`: limit
  invariant and load-flow tolerance, `angle_separation`: spread of
  rotor angles > 180°, without the units disconnected in `events.csv`,
  `settling`: dw still varies at the end) and per-profile criteria.
  Nadir and RoCoF are read from `frequency_metrics.csv` (computed by
  the engine). `reference` (costly, `--costly`): the trajectory against
  a reference CSV.
- Exit code 1 with a tier-1 error or a CRITICAL finding.

### Parameter bands (`data/param_bands.json`)

A data table, not code; each band carries its source. Outside a band:
warning (never error). Main source, readable and cited by page: Xu,
Birchfield, Shetye, Overbye, *Creation of synthetic electric grid
models for transient stability studies*, IREP 2017, fig. 10 p. 4
(acceptable ranges, according to the PSS/E Program Application Guide). The bounds are
applied inclusively; the lower bound 4·DELT (four steps) is not
applied.

| model | field | band | unit |
|--------|-------|-------|--------|
| machines | h | 1–10 | s |
| machines | d | 0–3 | p.u. |
| machines | td0p | 1–10 | s |
| machines | td0pp / tq0pp | ≤ 0.2 | s |
| genrou, sixth | tq0p | 0.2–1.5 | s |
| machines | xd | ≤ 2.5 | p.u. |
| tgov1 | r / dt | ≤ 0.1 / ≤ 0.5 | p.u. |
| tgov1 | t1 / t3 | ≤ 0.5 / ≤ 10 | s |
| tgov1 | vmax / vmin | 0.5–1.2 / 0–1 | p.u. |
| sexs | ta_tb | 0.05–1 | - |
| sexs | tb / te | 5–20 / ≤ 0.5 | s |
| sexs | k / emax | 20–100 / 3–6 | p.u. |

Bands with `"status": "unverified"` (source without a readable copy:
Kundur 1994, table 4.2, for xdpp 0.12–0.35, xl 0.1–0.2 and ra
0.0015–0.02 p.u.) give only an INFO finding until they are verified.

### Criteria (`data/criteria.json`)

`generic` (the default) is neutral: only the physical checks.
`--profile cen` applies the NTSyCS 2026 (CNE, Res. Ex. 45, 2026-01-28,
<https://www.cne.cl/wp-content/uploads/2026/02/2026.01.28_NTSyCS_RES45.pdf>):

| criterion | value | article |
|----------|-------|----------|
| minimum frequency | 48.30 Hz | 5-35 (ST ≥ 200 kV; the 200 ms tolerance below 200 kV is not applied) |
| RoCoF | 2 Hz/s over 500 ms (warning) | 3-11 c) |
| voltage 50 ms after clearing | ≥ 0.70 p.u. | 5-34 |
| voltage below 0.80 p.u. | ≤ 1 s | 5-34 |
| ±10 % band around the final value | within 20 s | 5-34 |

Damping ≥ 5 % (art. 5-38/5-39) needs the active power of the most
heavily loaded line, which the trajectory does not carry yet: it is
left out. `--criteria FILE` replaces the whole table.
