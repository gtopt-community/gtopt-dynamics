# Changelog

All notable changes to gtopt-dynamics are recorded here.  The format
follows [Keep a Changelog](https://keepachangelog.com/en/1.1.0/) and
releases use [Semantic Versioning](https://semver.org/).  Each release
names the gtopt release it builds against (`gtopt.lock`).

## [Unreleased]

## [1.1.0] - 2026-12-25

Builds against **gtopt 1.5.0** (`gtopt.lock`: the public tag `v1.5.0`).

### Added

- **Oracle plugin** (`plugin/`, option
  `GTOPT_STABILITY_BUILD_ORACLE_PLUGIN`, Linux):
  `libgtopt_oracle_stability.so` behind gtopt's `gtopt_oracle_ops` table
  (oracle ABI 2), with signed margins, critical clearing times and
  gradients.  gtopt 1.5.0 has the header and the plugin loader; its
  option that queries the oracle per block is not in that release.
- **Small-signal analysis** (`--small-signal`): dense and shift-invert
  Arnoldi eigenvalues, damping, participation, mode shapes.
- **Short circuit** (`--short-circuit`): IEC 60909-0:2016 currents and
  the SCR, ESCR, WSCR, CSCR and MIESCR of converter plants.
- **Unbalanced faults and single-pole opening** in the
  positive-sequence engine, with sequence data in `*.sc.json`.
- **Models**: machines GENROE and GENSAE; exciters ESAC1A, ESAC8B, ESDC1A,
  ESDC4B, EXAC1, EXAC2, IEEEX1, SCRX; governors GAST and IEEEG3;
  excitation limiters OEL2C, UEL1, UEL2C, SCL1C; converters REGC_B, REGC_C,
  REEC_C, REEC_D, REGFM_A1, REGFM_B1 and dVOC; VSC and LCC HVDC links;
  the composite load CMPLDW and exponential-recovery loads; LTCs and
  switched shunts, with a long-term mode (`--long-term`).
- **Protections**: distance relays with teleprotection, power-swing
  blocking and out-of-step tripping, IBR ride-through protection and
  special protection schemes.
- **Model library as data** (`library/`, `docs/library/`): the controller
  models are `models.json` files with a page and a block diagram each,
  read at run time; `--dump-models` prints them.  A small declarative
  model language compiles to the same form
  (`docs/dsl-compiler.md`).
- **Measured events**: playback of recorded voltage and frequency
  (`playback_array`), readers for CSV and COMTRADE
  (`gtopt_stab_playback`) and parameter calibration
  (`gtopt_stab_calibrate`).
- **Grid-code metrics** of the Chilean NTSyCS (`--ntsycs`).
- **OpenIPSL export** (`gtopt_stab_openipsl_export`,
  `gtopt_stab_openipsl_run`): a case as a Modelica model, simulated with
  OpenModelica and compared signal by signal.
- **Projection of a reduced dispatch onto the full network**
  (`network_projection.hpp`).
- **Numerics**: declared hold policy of every root, characteristic
  variable scaling, roundoff floors, condition estimates, Newton-Krylov
  with a frozen LU, 2x2 pivots (options, off by default unless noted in
  `gtopt_dyn --help`), and a deterministic work limit.
- `--version`, `--quiet`, `--verbose` and `--signal-handling`.
- New reference cases, among them IEEE 39-bus (TR-18), the Nordic
  test system, Dynawo HVDC and WECC PV cases, PNNL REGFM_A1, and the
  measured events of Great Britain (2019) and Chile (2021).

### Changed

- **Trajectory format by file name**: `--out x.csv` writes CSV,
  `x.parquet` Parquet, any other name Parquet (CSV in a build without
  Arrow).  Before, the default was always CSV.
- **Exit codes** follow gtopt's table: usage and input errors 2, internal
  errors 3, a run stopped on request 4 or 5, a forced exit 6, an output
  failure 7; 1 also when a criterion of `--ntsycs` fails.  Errors and logs
  go to stderr.
- SIGTERM, SIGINT and SIGHUP stop the integration and write the results
  up to that instant.
- Non-windup PI blocks slide on their limit by default
  (`--pi-sliding 0` restores the former behaviour).
- Relays have a pickup/reset band by default (0.02 Hz for frequency;
  `--relay-reset-band 0` turns it off).
- An event at or after the end of the run, and a `generation_reduce`
  without `fraction`, are errors.
- The sparse LU is the library gtopt-lu (`--lu gtopt-lu`); a factor that
  fails with the static order is pivoted again with a threshold.

### Fixed

- Sign of the local error factor of the BDF integrator.
- The air-gap power of the machines includes the stator loss, and the Pm
  and accelerating-power signals include the governor runback.
- REGC_A reactive-current rate limits depend on the sign of the initial
  reactive power.
- SCRX without a crowbar when `rc_rfd` is 0; lead-lag blocks with both
  time constants 0 are a unit gain.
- Units out of service need no machine model and give no modes.
- GUI: a folder with sequence data (`*.sc.json`) opens with its network
  file; the sequence data goes with the workspace to the engine check, the
  runs, the export and the saved case.  Saving a case never writes to the
  network file of another case.
- GUI: a dynamic file that names no network opens with the network of its
  own name (`nordic_b.gov.dyn.json` with `nordic_b.net.json`), not with the
  first one of the folder.
- GUI: the block diagram of REEC_D shows the points of its VDL tables.
- The schema accepts a negative IEEEST `a5` and `a6`, as the engine does.
- `bangladesh_1995_NB_fault`: the fault clearing names its bus.
- `kundur_k2a_lib`: the example operating points carry the current
  fingerprint of the case's network.

### Removed

- Cases whose data has no clear redistribution license or comes under
  the GPL: `andes_ieee14_fload`, `andes_ieee14_motor`,
  `andes_ieee14_regca`, `andes_wecc179` and `psid_wecc240`, with the
  tests that need them.  The license file of every remaining third-party
  source is now next to its data (`LICENSING.md`).

## [1.0.0] - 2026-12-14

First public release.  Builds against **gtopt 1.4.0** (`gtopt.lock`:
the public tag `v1.4.0`).

### Added

- **`gtopt_dyn`**, the RMS (phasor) time-domain simulator: reads a
  network `*.json` plus its `*.dyn.json` side-car, or a gtopt planning
  case plus an emitted AC operating point, initializes from gtopt's AC
  power flow and integrates the DAE with variable-order BDF (1–5),
  fixed-step trapezoidal or windowed Chebyshev collocation.  Events,
  trajectories (CSV / Parquet), frequency metrics (nadir, RoCoF, QSS)
  and verdicts.  The binary was called `gtopt_stab` before the release.
- **Model library as data**: synchronous machines (GENCLS, GENROU,
  GENSAL, sixth order), exciters (SEXS, IEEET1, ESAC7B, ESST4B),
  turbine–governors (TGOV1, TGOV5, IEEEG1, HYGOV, GGOV1, PIDGOV),
  stabilizers (STAB1, IEEEST, PSS1A, PSS2A), ZIP and exponential loads
  and WECC IBR models (REGC/REEC/REPC), declared by uid.
- **`models.json`** (`gtopt-stab-models/1`): block-graph models as data,
  with derived models, model-instance composition and a graphic layout
  layer; `tools/draw_models` renders their block diagrams as SVG.
- **Protections and defense schemes**: dynamic topology switching,
  frequency measurement, relays and under-frequency load-shedding
  stages, with per-stage shed reports.
- **Stability oracle prototype** (`gtopt_oracle`): the system-state
  request API that answers "is this dispatch dynamically secure, and by
  what margin?" for gtopt, with example requests in `examples/oracle/`.
- **Validation** against PSS®E (via PowerSimulationsDynamics.jl),
  PowerFactory (via TOPS), ANDES, OpenIPSL, PSD and an official study of
  the Chilean system operator; 28 reference cases in `cases/`.
- **Browser GUI** (`gui/`) to browse, edit, run and compare cases.
- **White paper**: *gtopt-dynamics — The Stability Oracle*
  (`docs/whitepaper-oracle.md`, LaTeX in `docs/white_paper/`).

[Unreleased]: https://github.com/gtopt-community/gtopt-dynamics/compare/v1.1.0...HEAD
[1.1.0]: https://github.com/gtopt-community/gtopt-dynamics/compare/v1.0.0...v1.1.0
[1.0.0]: https://github.com/gtopt-community/gtopt-dynamics/releases/tag/v1.0.0
