# gtopt-dynamics

[![License: AGPL-3.0-or-later or commercial](https://img.shields.io/badge/license-AGPL--3.0--or--later%20%7C%20commercial-blue)](LICENSING.md)

**gtopt-dynamics** is the open-source **RMS (phasor) time-domain
simulator** of the [gtopt](https://github.com/gtopt-community/gtopt)
ecosystem — built to be the fastest, most stable, most flexible, most
open, most auditable and most secure way to run power-system dynamic
studies. It plays the role that DIgSILENT PowerFactory RMS, NEPLAN,
PSS®E or ANDES play in a study workflow, with one difference that
matters: **the network the simulator sees is the same network the
optimizer sees.** No second model to keep in sync, no silent divergence
between planning and stability.

It serves two roles:

1. **Standalone program** — the `gtopt_dyn` binary (formerly
   `gtopt_stab`) reads a case (a
   `*.json` network plus its `*.dyn.json` dynamic side-car, or a gtopt
   planning case plus an emitted operating point) and runs the dynamic
   analysis: initialization AC power flow, DAE time integration, events,
   trajectories, frequency metrics (nadir, RoCoF, QSS) and verdicts.
2. **Oracle plugin.** The same engine built as
   `libgtopt_oracle_stability.so` (directory `plugin/`, option
   `GTOPT_STABILITY_BUILD_ORACLE_PLUGIN`, Linux) behind the C
   operations table `gtopt_oracle_ops` of the oracle ABI published in
   gtopt (`include/gtopt/oracle_plugin.h`, oracle ABI 2 in gtopt
   1.5.0), with signed margins, critical clearing times and gradients:
   "is this dispatch dynamically secure, and by what margin?".  gtopt
   1.5.0 ships the header and the plugin loader; the gtopt option that
   queries the oracle for each block is **not in that release yet**.  The
   one-shot program `gtopt_oracle` ([`oracle/`](oracle/README.md))
   answers the same question from a JSON request today.
   Design: [`docs/stability-env.md`](docs/stability-env.md);
   product paper: [`docs/whitepaper-oracle.md`](docs/whitepaper-oracle.md).

<p align="center">
  <img src="docs/figures/ieee9_classical_swing.png" width="720"
       alt="Rotor angles of the IEEE 9-bus system after a cleared fault, BDF and trapezoidal">
</p>

*The textbook IEEE 9-bus (WSCC) system with classical machines (P. M.
Anderson and A. A. Fouad, Power System Control and Stability, 2nd ed.,
Example 2.6; also in Sauer & Pai): a three-phase fault at bus 7 at
t = 1 s, cleared after 83 ms by opening line 5–7.  Rotor angles of G2
and G3 relative to G1, from `gtopt_dyn` with the variable-order BDF
(lines) and the fixed-step trapezoidal integrator (markers).  The BDF
trajectory matches an independent Kron-reduction + RK4 reference to
6·10⁻⁵ rad ([validation](docs/dae-validation.md)).  Case:
[`cases/ieee9_classical`](cases/ieee9_classical/); figure script:
[`docs/figures/plot_ieee9_swing.py`](docs/figures/plot_ieee9_swing.py).*

## Capabilities

- **RMS time-domain simulation** — DAE core with analytic Jacobians
  (verified against finite differences), three interchangeable
  integrators behind one backend: variable-order BDF (1–5), fixed-step
  trapezoidal (the PowerFactory RMS baseline) and windowed Chebyshev
  collocation with a Schur-decoupled Newton
  ([solvers](docs/solvers-dae.md)).
- **One sparse core** — every system factors with
  [gtopt-lu](https://github.com/gtopt-community/gtopt-lu), the sparse LU
  library of gtopt (the reference); KLU, Eigen and SuperLU run only as explicitly named
  runtime plugins, never as a silent fallback
  ([validation](docs/dae-validation.md) §5).
- **Model library in data, not in code** — synchronous machines
  (GENCLS, GENROU, GENSAL, GENROE, GENSAE, sixth-order), exciters
  (SEXS, SCRX, IEEET1, IEEEX1, EXAC1/2, ESAC1A/7B/8B, ESDC1A/4B,
  ESST1A/4B), excitation limiters (OEL, UEL, SCL), turbine–governors
  (TGOV1, TGOV5, IEEEG1/G3, HYGOV, GAST, GGOV1, PIDGOV), power-system
  stabilizers (STAB1, IEEEST, PSS1A, PSS2A), ZIP, exponential, motor and
  composite (CMPLDW) loads, WECC IBR models (REGC_A/B/C, REEC_A/B/C/D,
  REPC_A), grid-forming converters (REGFM_A1, REGFM_B1, dVOC), HVDC links
  (VSC and LCC), LTCs and switched shunts,
  declared in the `*.dyn.json` side-car by uid — the assembly mirrors
  gtopt's LP assembly ([model blocks](docs/model-blocks.md),
  [dyn-json](docs/dyn-json.md)).  Block-graph models are plain
  `models.json` files ([models.json](docs/models-json.md)), also written
  in a small declarative language ([DSL](docs/dsl-compiler.md)); the
  [model library](docs/library/index.md) has one page and one block
  diagram per model.
- **Small-signal analysis** — `--small-signal`: state matrix, dense
  LAPACK or shift-invert Arnoldi eigenvalues, damping, participation and
  mode shapes ([small signal](docs/small-signal.md)).
- **Short circuit and system strength** — `--short-circuit`: IEC 60909
  currents (3ph, 2ph, 2ph-G, 1ph) and SCR, ESCR, WSCR and CSCR
  ([short circuit](docs/short-circuit.md)).
- **Unbalanced faults and long-term dynamics** — sequence networks for
  asymmetric faults and single-pole opening
  ([unbalanced faults](docs/fallas-desbalanceadas.md)); LTC, shunt and
  load-recovery dynamics over minutes ([LTC](docs/ltc-shunts.md)).
- **Initialization = gtopt's AC power flow** — `acpf::solve` (Newton on
  gtopt's sparse LU) with per-model steady-state initialization
  (initial residual < 1e-13) and consistent algebraic re-initialization
  at events, with root functions for switching and limiter mode changes
  ([solvers](docs/solvers-dae.md) §2).
- **Multi-platform validation** — reference trajectories and eigen
  results from PSS®E (via PowerSimulationsDynamics.jl), PowerFactory
  (via TOPS), ANDES, OpenIPSL, Dynawo and PSD, plus the official dynamic study
  of the Coordinador Eléctrico Nacional de Chile (case `cen_cta_tgov5`:
  TGOV5 of TER Andina U1, study NTSyCS doc. 126760): maximum angle
  errors of 6e-5–1e-3 rad against PSS®E, PowerFactory-grade agreement on
  Kundur ([validation](docs/dae-validation.md),
  [input validation](docs/input-validation.md)).
- **Reproducible and auditable** — case files merged by uid, network
  fingerprints, a pinned `gtopt.lock` commit for the gtopt dependency,
  and deterministic reruns ([validation](docs/dae-validation.md) §6).
- **Protections and defense schemes** — dynamic topology switching,
  frequency measurement, relays, UFLS stages, distance protection with
  teleprotection, power-swing blocking and out-of-step tripping, IBR
  ride-through and special protection schemes
  ([protections](docs/protections.md)).
- **Measured events** — playback of recorded voltage and frequency
  (CSV, COMTRADE) and parameter calibration
  ([event validation](docs/validacion-eventos.md),
  [calibration](docs/calibracion.md)); compliance metrics of the Chilean
  grid code ([NTSyCS metrics](docs/ntsycs-metricas.md)).
- **OpenIPSL export** — a case written as a Modelica model on OpenIPSL,
  simulated with OpenModelica and compared signal by signal
  ([coverage](docs/openipsl-coverage.md)).

Some comparisons quoted in the documents (the ANDES cases and the WECC
179- and 240-bus systems) use case files whose licence does not let us
redistribute them here; the documents give the results and the source.

## Run your first case

```bash
git clone https://github.com/gtopt-community/gtopt-dynamics.git
cd gtopt-dynamics
cmake -S all -B build -DCMAKE_BUILD_TYPE=RelWithDebInfo && cmake --build build -j
./build/standalone/gtopt_dyn --case cases/kundur_k2a/k2a.json \
    --dyn cases/kundur_k2a/k2a.dyn.json --t-end 10 \
    --out k2a.csv --report k2a-report.json
```

`cases/kundur_k2a` is the classic Kundur two-area system with a
three-phase fault at bus B1 (1.0–1.1 s). The trajectory lands in
`k2a.csv`; the run summary and the AC operating point in
`k2a-report.json`. Every case directory under [`cases/`](cases) carries
its own README with the data source, the event and the exact command —
including cases that read a gtopt planning case and its emitted
operating point directly (`--gtopt-case PLANNING.json --operating-point
DIR --block s,t,b`).

## Command-line conventions

- **Output**: stdout carries the data and the status lines; errors,
  diagnostics and logs go to stderr.  `-q` drops the status lines, `-v`
  raises the log to debug.  With `--out -` (CSV) or `--report -` the data
  goes to stdout and the status lines to stderr.
- **Exit codes** (the table of gtopt, `gtopt/exit_code.hpp`): 0 ok; 1 the
  run failed, or `--check` found errors; 2 usage or input; 3 internal
  error; 4 stopped on request, outputs written up to that point; 5
  stopped with incomplete outputs; 6 forced exit; 7 output failure.
- **Signals**: the first SIGTERM, SIGINT or SIGHUP stops the integration
  after the current step and writes the trajectory and the report up to
  that instant (`t_stopped` in the report); a second SIGTERM stops at
  once without outputs, a second SIGINT forces the exit.
  `--signal-handling os` keeps the default behaviour of the system.
- **Files** are written to a temporary next to the target and renamed, so
  a failure never leaves a half-written file.

## Documentation

Most documentation is in English.  Documents first written in Spanish
keep the Spanish version next to the English one as `<name>.es.md`; a few
newer documents (marked *es* below), and some sections of `dyn-json.md`,
`protections.md`, `solvers-dae.md` and `stability-env.md`, are still in
Spanish only.

- [`docs/solvers-dae.md`](docs/solvers-dae.md) — DAE formulation, the
  gtopt sparse LU, solver A (BDF + trapezoid) and solver B (Chebyshev).
- [`docs/dae-validation.md`](docs/dae-validation.md) — validation tables,
  accuracy, convergence, cost, how to reproduce.
- [`docs/stability-env.md`](docs/stability-env.md) — the embeddable
  engine (StabilityEnv) and the oracle design: signed margins, gradients.
- [`docs/whitepaper-oracle.md`](docs/whitepaper-oracle.md) — the oracle
  white paper: master–slave decomposition, ABI, model layer, roadmap.
- [`docs/model-blocks.md`](docs/model-blocks.md) — models as block
  graphs (ModelKind + BlockDiagramDae).
- [`docs/dyn-json.md`](docs/dyn-json.md) — the `*.dyn.json` side-car
  schema, model by model.
- [`docs/models-json.md`](docs/models-json.md) — the `models.json`
  format: block graphs, derived models, instances, layout.
- [`docs/dsl-compiler.md`](docs/dsl-compiler.md),
  [`docs/library/index.md`](docs/library/index.md) — the model language
  and the model library.
- [`docs/small-signal.md`](docs/small-signal.md) — modal analysis (*es*).
- [`docs/short-circuit.md`](docs/short-circuit.md) — IEC 60909 short
  circuit, SCR and ESCR.
- [`docs/protections.md`](docs/protections.md) — protections and defense
  schemes.
- [`docs/fallas-desbalanceadas.md`](docs/fallas-desbalanceadas.md) —
  unbalanced faults and single-pole opening (*es*).
- [`docs/limitadores-excitacion.md`](docs/limitadores-excitacion.md) —
  excitation limiters (*es*).
- [`docs/ltc-shunts.md`](docs/ltc-shunts.md) — LTCs, switched shunts,
  long-term simulation (*es*).
- [`docs/hvdc.md`](docs/hvdc.md) — VSC and LCC links (*es*).
- [`docs/validacion-eventos.md`](docs/validacion-eventos.md),
  [`docs/calibracion.md`](docs/calibracion.md) — measured events and
  parameter calibration (*es*).
- [`docs/ntsycs-metricas.md`](docs/ntsycs-metricas.md) — grid-code
  metrics (*es*).
- [`docs/openipsl-coverage.md`](docs/openipsl-coverage.md) — coverage of
  the OpenIPSL models and the exporter (*es*).
- [`docs/open-source-dae.md`](docs/open-source-dae.md) — what the
  open-source RMS simulators do and what was adopted.
- [`docs/state-of-the-art.md`](docs/state-of-the-art.md) — state of the
  art, the SEN data landscape, the phased plan F0–F7.
- [`docs/input-validation.md`](docs/input-validation.md) —
  input validation (CLI, C++, Python checkers).

## Ecosystem

- [**gtopt**](https://github.com/gtopt-community/gtopt) — the master:
  multi-scale LP/MIP planning and operation (expansion, SDDP, unit
  commitment), the AC power flow, the sparse LU and the oracle ABI this
  repository plugs into.
- [**gtopt-lu**](https://github.com/gtopt-community/gtopt-lu) — the
  sparse LU library that gtopt and this engine factor with (MIT OR
  Apache-2.0).
- [**gtopt-cases**](https://github.com/gtopt-community/gtopt-cases) —
  ready-to-run real-system cases of nine countries.
- Ready-to-run real-system work validated against official CEN dynamic
  studies lives in [`cases/cen_cta_tgov5`](cases/cen_cta_tgov5).

## Disclaimer

**Read this before using the cases and data in this repository.**

The cases under [`cases/`](cases) were built by the gtopt-dynamics
authors from data published by third parties — system operators,
coordinators, vendors and researchers — and from the reference outputs
of third-party tools. They have been checked **only as far as the
authors are able to**, and they have **not** been reviewed, validated or
endorsed by the institutions or vendors that published the source data;
those institutions bear no responsibility for them. The cases are
provided for **research, education, software testing and benchmarking
only**; they must not be used, in any case, as a reference for the
analysis, review or audit of the official operation, dispatch or
stability studies of any power system, nor for financial, commercial,
investment, regulatory or legal decisions. For those purposes use the
official data and results published by the competent institutions.

THE SOFTWARE, CASES, DATA AND DOCUMENTATION ARE PROVIDED **"AS IS"**,
WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING BUT NOT
LIMITED TO THE WARRANTIES OF ACCURACY, COMPLETENESS, MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
THE AUTHORS, CONTRIBUTORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM,
DAMAGES OR OTHER LIABILITY ARISING FROM THE USE OF THE SOFTWARE OR THE
CASES.

All rights to the original cases, models and data belong to their
authors and/or to the institutions that published them — in particular
the Coordinador Eléctrico Nacional (CEN), Chile, for the dynamic-study
data used by `cases/cen_cta_tgov5`, the NREL Sienna team
(PowerSimulationsDynamics.jl), Hallvar H. Otterholt (TOPS), the ANDES,
OpenIPSL and PSD authors, and PSS®E data owners. Each case directory
names its source and license in its README; this repository claims no
ownership of them and grants no license over them. See
[`LICENSING.md`](LICENSING.md).

The gtopt-dynamics project is not affiliated with, sponsored by or
endorsed by DIgSILENT (PowerFactory), Siemens (PSS®E), NEPLAN, EPRI
(OpenIPSL), NREL, the CEN or any other institution mentioned here; all
product names are used only nominatively, to identify the file formats
and tools the data come from or that results are compared against, and
all trademarks belong to their respective owners.

## Third-party software & data

gtopt-dynamics is built on gtopt's sparse LU, AC power flow and JSON
machinery, and ports model equations from the open literature:

- **PowerSimulationsDynamics.jl** (NREL Sienna, BSD-3-Clause) — model
  equations and PSS®E reference trajectories.
- **TOPS** (MIT) — model equations and the PowerFactory-grade Kundur
  reference.
- **Eigen** (MPL-2.0) — compiled in; **KLU** (LGPL) and **SuperLU** —
  runtime LU plugins only, loaded only when named.
- **ANDES** and **PSAT** — used strictly as external reference oracles,
  never linked, ported or distributed.
- **Case data** from OpenIPSL and PNNL (BSD-3-Clause), Dynawo and
  VeraGrid (MPL-2.0), STEPSS (Apache-2.0) and open data sets (CC BY 4.0,
  NESO Open Data Licence): each case directory has its licence notice.

The full list, with the linking policy of the dual license (no GPL/LGPL
in the core, no linking exception needed), is in
[`LICENSING.md`](LICENSING.md).

## Publications & how to cite

If you use gtopt-dynamics in your work, please cite it as described in
[`PUBLICATIONS.md`](PUBLICATIONS.md) — a software citation with a Zenodo
archive (DOI pending) and the bibliography the engine is built and
validated on (Kundur; IEEE PES-TR1 TGOV5; PowerSimulationsDynamics.jl;
TOPS; ANDES; the CEN NTSyCS study).

## License

Dual-licensed, exactly like [gtopt](https://github.com/gtopt-community/gtopt):

- **AGPL-3.0-or-later** ([`LICENSE`](LICENSE)) for open use;
- **commercial license** ([`LICENSE-COMMERCIAL.md`](LICENSE-COMMERCIAL.md))
  for those who cannot comply with the AGPL.

Unlike gtopt, no solver-plugin linking exception is needed: the dynamic
core never links optimization libraries. See
[`LICENSING.md`](LICENSING.md).

Copyright (c) 2024-2026 Marcelo Matus and gtopt-dynamics contributors.
