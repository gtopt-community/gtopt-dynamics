# Changelog

All notable changes to gtopt-dynamics are recorded here.  The format
follows [Keep a Changelog](https://keepachangelog.com/en/1.1.0/) and
releases use [Semantic Versioning](https://semver.org/).  Each release
names the gtopt release it builds against (`gtopt.lock`).

## [Unreleased]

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

[Unreleased]: https://github.com/gtopt-community/gtopt-dynamics/compare/v1.0.0...HEAD
[1.0.0]: https://github.com/gtopt-community/gtopt-dynamics/releases/tag/v1.0.0
