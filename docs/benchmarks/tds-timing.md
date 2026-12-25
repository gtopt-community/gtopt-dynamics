English | [Español](tds-timing.es.md)

# RMS simulator run times: gtopt-dynamics versus ANDES, PowerSimulationsDynamics.jl, Dynaωo and the literature

Question: is gtopt-dynamics fast or slow? To answer it, the same cases
and events were run with the reference open tools on the same machine,
on the same core, and the published timings were collected. The times
are of the simulation proper (the integration loop). File loading,
initialization and result writing are reported separately.

## 1. Verdict

**Fast.** On the same machine, the same core and with the same models,
the simulation phase of gtopt-dynamics is:

- **30–215× faster than ANDES 2.0** with the same integrator
  (½-cycle trapezoidal, the same 1 200 steps), and 28–315× with
  adaptive integrators (BDF versus `qndf` + numba). The advantage
  shrinks with size (ANDES amortizes its fixed Python cost per step)
  but stays at ≈ 30× with 243 buses.
- **13–162× faster than PowerSimulationsDynamics.jl 0.16** with the
  ½-cycle trapezoidal rule, and 3–42× with adaptive integrators (BDF
  versus Rodas5P) on the fault, always in a warm session (no JIT). On
  the flat run Rodas5P takes 8 steps in 10 s versus 109 for gtopt (the
  default `h_max` of gtopt is 0.1 s) and on Kundur it is a tie.
  PSD's IDA does not get past the clearing of a bolted fault in any
  case, and PSD cannot build WECC 240 (its load flow, §3.1).
- **The full SEN (3 932 buses, 8 481 unknowns)**: 10 s fault
  in 0.77 s (BDF, rtol 1e-4) or 2.1 s (½-cycle trapezoidal) on one
  core, 5–13× faster than real time. Normalized,
  20–54 ms per simulated second per 1 000 buses: the same order
  as the best published single-core figures (TSAT 89, PETSc/IIT
  107, ePHASORSIM 33–74) and better than PSS/E (421) and single-core
  RAMSES (458). Caveat: the SEN in this report has only machines, no
  controllers.

**Where it is slow**: (1) the projected output (default) takes 51–66 %
of the BDF time and ≈ 15–28 % of the trapezoidal time; (2) the
trapezoidal rule does 3.7–4.6 Newton iterations per step on the fault;
(3) Chebyshev is 4–7× slower than BDF on the large cases; (4) the
evaluation of the network and load residual (26–39 % of the time)
rebuilds the branch admittances on every call. The gtopt-lu is not
the bottleneck (15–25 %).

**The 3 levers** (§8): cheap projected output (−51–66 % in BDF,
measured), network residual with cached admittances (−15–25 %,
estimated), trapezoidal Newton with a rate test and without discarding
the iterate (−35–40 % of the trapezoidal time on the fault, estimated).

**Accuracy**: gtopt-dynamics BDF and trapezoidal stay within
0.25–4.7 mrad of the relative angle against a strict reference,
Chebyshev below 0.05 mrad. Across tools, with the same form of the swing
equation (`options.swing: power`, the one of ANDES and PSD), WECC 179
matches ANDES within 0.3–0.4 mrad and PSD within 1.2–1.5 mrad; WECC 240
differs from ANDES by 12–13 mrad (5.7 of initial offset; the rest,
probably SEXS / TGOV1, remains open).  Kundur and IEEE 14 keep model
differences of 20–60 mrad with one of the two tools (§6).

## 2. Method

### 2.1 Machine and load

- Reference host: 2 × Intel Xeon Gold 6230 at 2.10 GHz (2 × 20 cores,
  no SMT, 4 NUMA nodes), L2 1 MiB per core, L3 2 × 27.5 MiB, 247 GiB;
  Ubuntu 26.04, kernel 7.0.0-44.
- The machine is shared and was loaded: 1-minute load average
  between 18 and 68 during the runs (40 cores).
  Therefore each process is pinned to **a single core** (`taskset -c 37`,
  N = 1 for all tools, and one BLAS / numba / Julia thread),
  with `nice -n 10`, and repeated. The median and the minimum are
  reported. The minimum is the best estimator of the interference-free
  cost; the median shows the noise (on this machine, ±20–50 %).
- All tools ran in sequence on the same core and in the same batch
  (`tools/tds_bench/run_all.sh`).
- gtopt re-timing (2026-12-07, `run_gtopt_final.sh`, 9
  repetitions, same core 37, 1-minute load average 12–29): only
  gtopt-dynamics was measured again; the ANDES, PSD and Dynaωo figures
  are from the original batch. The ratios of §3.1 therefore mix two
  sessions on the same machine.

### 2.2 Versions and options

| Tool | Version | Build / environment | Options |
|---|---|---|---|
| gtopt-dynamics | `0f22649` + phase timers in µs in `gtopt_dyn` | g++ 15.2, `Release` `-O3 -DNDEBUG -g`, gtopt `d13ef0b` (`gtopt.lock`); gtopt-lu (the only one used) | BDF: rtol 1e-4, atol 1e-6, h_max 0.1 s (defaults). Trapezoidal: fixed ½-cycle step (8.33 ms at 60 Hz, 10 ms at 50 Hz), Newton tolerance 1e-3. Chebyshev: `--cheb-linear schur`, initial N 8, initial window 20 ms, rtol 1e-4. Output every 10 ms, with and without consistent projection (`--consistent-output 1/0`) |
| ANDES | 2.0.0 (CPython 3.12.13, NumPy 2.5.5, SciPy 1.18.1, kvxopt 1.3.3.4, numba 0.68.1) | venv with uv | fixed-step ½-cycle trapezoidal (`fixt=1`, `shrinkt=1`, `honest=0`, KLU), with and without `Runtime.numba=1`; `qndf` (variable order, `reltol=1e-4`, `abstol=1e-6`); `PV.pv2pq=1` in the measurements of this report (Q limits); the harness now takes `ANDES_PV2PQ` (default 0, like the gtopt-dynamics load flow without `--lf-q-limits 1`), because a Q limit that only ANDES applies looks like an initialization difference (unit 3731 of WECC 240); PQ load → constant impedance (default) |
| PowerSimulationsDynamics.jl (PSD) | 0.16.2 (PowerSystems 5.12.5, PowerNetworkMatrices 0.20.0, OrdinaryDiffEq 6.111.0, Sundials 6.3.0), Julia 1.11.9 | private environment, `-t 1` | `ResidualModel` + IDA (rtol 1e-4, atol 1e-6); `MassMatrixModel` + fixed-step ½-cycle `Trapezoid`; `MassMatrixModel` + `Rodas5P` (rtol 1e-4, atol 1e-6); `saveat = 0.01`; constant-impedance loads; the first repetition of each process (JIT compilation) is discarded |
| Dynaωo | 1.8.0 (official Linux binary) | `dynawo.sh jobs` | bundled DynaSwing examples (Dynaωo's order-2 IDA); 10 s |

### 2.3 Measured phases

1. **Load**: reading and building the case.
2. **Initialization**: load flow and dynamic initial conditions.
3. **Simulation**: the integration loop (headline figure).
4. **Writing** of results.

- gtopt-dynamics: `steady_clock` timers around
  `load_network_case`+`load_dynamic_system` (1), `Simulation::build`
  (2), `Simulation::run` (3, its `wall_seconds`: includes the integrator
  setup and the in-memory sampling of the trajectory every 10 ms) and
  the CSV writing (4, not used in the timing runs).
- ANDES: (1) `andes.load` + `setup`; (2) `PFlow.run` + `TDS.init`;
  (3) `TDS.run` (stores every step in memory; no files, no
  plots); the `import andes` (1.3–3.2 s) is left out.
- PSD: (1) `System(raw, dyr)`; (2) `Simulation(...)` (load flow and
  initialization); (3) `execute!` in a warm session (repetitions 2 to
  6, the 1st includes JIT).
- Dynaωo: does not separate phases with useful resolution (its log has
  1 s marks). The full launcher is measured with `stopTime = 0` (build +
  initialization) and with 10 s; the simulation is the difference. It
  includes the writing of curves.

### 2.4 Cases and model harmonization

To compare speed with equal models, the PSS/E cases (raw + dyr of
ANDES and of PSD) were harmonized with what the gtopt-dynamics
simulator implements today (GENROU, GENSAL, GENCLS, SEXS, IEEET1,
TGOV1, STAB1): `tools/tds_bench/harmonize.py` writes a `.dyr` with only
those records and `make_cases.py` the equivalent `*.dyn.json`. IEEEG1,
HYGOV, IEEEST and the exciters that the schema does not simulate yet are
removed in all three tools (constant Efd and Pm).

| Case | Buses | Dynamic models (all tools) | Faulted bus | Unknowns gtopt / ANDES (x + y) / PSD |
|---|---|---|---|---|
| Kundur two-area | 10 | 4 GENROU + 4 TGOV1 | 7 | 56 / 148 / 52 |
| IEEE 14 | 14 | 5 GENROU + 3 TGOV1 | 9 | 67 / 170 / 64 |
| WECC 179 | 179 | 29 GENROU | 47 | 532 / 1 025 / 532 |
| WECC 240 | 243 | 103 GENROU + 103 SEXS + 31 TGOV1 + 37 GENCLS | 4005 | 1 477 / 4 381 / — |
| SEN (CENp8) | 3 932 | 22 GENROU + 97 GENSAL | 2240 (Alto Jahuel 220 kV) | 8 481 / — / — |

Harmonization notes:

- WECC 179: the 13 `inj*_BL` injections are negative loads in the raw;
  ANDES and PSD turn them into constant impedance in time, and so does
  gtopt-dynamics (`unmodeled_generator = constant_impedance`).
- WECC 240: the 37 renewable generators (REGCA1/REECB1/REPCA1 in the
  dyr) are replaced by GENCLS (H = 3 s on its MBASE, D = 0,
  X'd = ZSORCE) in all three tools. The ANDES/PSD raw is PSD's
  `PSS32_fixed_shunts` variant; the gtopt case comes from another
  variant of the same case and the initial relative angle differs by
  5 mrad.
- SEN (CENp8): national case exported from PowerFactory (DGS 7.0) by
  `pf2gtopt`; machines only (22 GENROU + 97 GENSAL), no controls, and
  the units without a machine at constant impedance (with constant
  power the fault diverges). Only gtopt-dynamics runs it: ANDES and
  PSD do not read DGS.
- Fault: three-phase bolted, r = 0, x = 1e-4 p.u., applied at t = 1.0 s
  and cleared at t = 1.1 s, without opening lines. In WECC 179 bus 107
  (500 kV) was discarded because ANDES does not converge when applying
  the fault; bus 47 (230 kV, 16 branches) is used.

## 3. Results

### 3.1 Summary: simulation time, 10 s fault, one core

Minimum of 9 (gtopt) or 5 (ANDES, PSD, warm session) repetitions, in
wall-clock ms of the simulation phase. gtopt with the projected output
(default); in parentheses without projection.

| Case | gtopt BDF | gtopt ½-cycle trapezoidal | ANDES ½-cycle trapezoidal + numba | ANDES qndf + numba | PSD ½-cycle trapezoidal | PSD Rodas5P | PSD IDA |
|---|---|---|---|---|---|---|---|
| Kundur (10 buses) | 6.8 ms (2.4 ms) | 18.7 ms | 4 013 ms | 2 145 ms | 234 ms | 26.9 ms | fails |
| IEEE 14 | 9.0 ms (3.1 ms) | 23.5 ms | 3 673 ms | 2 415 ms | 360 ms | 28.0 ms | fails |
| WECC 179 | 49.5 ms (17.7 ms) | 127 ms | 6 091 ms | 1 758 ms | 20 593 ms | 2 056 ms | fails |
| WECC 240 (243 buses) | 238 ms (116 ms) | 495 ms | 14 735 ms | 6 701 ms | does not run (†) | does not run (†) | does not run (†) |
| SEN (3 932 buses) | 769 ms (376 ms) | 2 133 ms | — | — | — | — | — |

(†) PSD 0.16.2 cannot build WECC 240 with PowerSystems 5.12.5 /
PowerFlows 0.16.4: first a `KeyError` for 6 out-of-service units
without a dynamic record (they were removed from a copy of the raw for
PSD only, `psd_drop_unmodeled.py`), then an assertion in the
allocation of the active power of the reference bus and, after widening
its limits, an error in the allocation of the reactive power of a PV
bus (`Remove power can't be larger than the total active power`). It
was left there: fixing PSD's load flow is out of scope.

Ratios (time of the other tool / gtopt time, same case):

| Comparison | Kundur | IEEE 14 | WECC 179 | WECC 240 |
|---|---|---|---|---|
| ANDES trapezoidal + numba / gtopt trapezoidal (same 1 200 steps) | 215× | 156× | 48× | 30× |
| ANDES qndf + numba / gtopt BDF | 315× | 268× | 36× | 28× |
| PSD trapezoidal / gtopt trapezoidal (same 1 200 steps) | 13× | 15× | 162× | — |
| PSD Rodas5P / gtopt BDF | 4.0× | 3.1× | 42× | — |

On the flat run (no event) PSD with Rodas5P or IDA takes 8–11 steps in
10 s and gtopt BDF 109 (its default `h_max` is 0.1 s). On flat Kundur
PSD Rodas5P is practically equal to gtopt BDF (3.3 ms versus
2.8 ms; 1.0 ms without projection); on flat WECC 179, 183 ms versus
20.6 ms (6.9 ms without projection).

Dynaωo 1.8.0 was only run on its own examples (its Modelica models do
not read the harmonized `.dyr`), so it does not enter the ratios.
Simulation = minimum(launcher with 10 s) − minimum(launcher with
`stopTime = 0`), 6 repetitions:

| Dynaωo example | Variables | Steps | Build + init (min) | 10 s simulation (difference of minimums) |
|---|---|---|---|---|
| WSCC 9, fault | 233 | 193 | 499 ms | < 50 ms (below the noise) |
| IEEE 14, fault | 443 | 711 | 390 ms | ≈ 510 ms |
| IEEE 57, fault | 1 003 | 656 | 420 ms | ≈ 1 250 ms |
| Kundur, setpoint change | n/a | n/a | 399 ms | < 50 ms (below the noise) |

The Dynaωo medians are very noisy (the first run of IEEE 14 compiles
the model: 5–7 s).

### 3.2 Per-case tables

Columns: DAE unknowns (gtopt: x + y; ANDES: x + y; PSD: states
of the mass-matrix or residual model); accepted steps; Newton iterations
(gtopt) or f evaluations (PSD); LU factorizations; simulation time
(median and minimum); µs per step and ms per simulated second,
both computed with the minimum; initialization and load (medians). The
ANDES rows have no Newton or LU because ANDES does not expose them per
run. "init" of ANDES and PSD includes the load flow; with numba,
the ANDES initialization includes the numba JIT compilation
(≈ 1 s).


#### Kundur two-area, three-phase bolted fault 1.0–1.1 s, 10 s

| Tool / integrator | unknowns | steps | Newton / f-evals | LU | simulation ms (median) | min ms | µs/step | ms per simulated s | init ms | load ms |
|---|---|---|---|---|---|---|---|---|---|---|
| gtopt BDF | 56 | 156 | 391 | 49 | 7.6 | 6.8 | 43.7 | 0.7 | 0.7 | 2.0 |
| gtopt BDF (no projection) | 56 | 156 | 391 | 49 | 2.7 | 2.4 | 15.4 | 0.2 | 0.7 | 2.0 |
| gtopt Chebyshev | 56 | 33 | 229 | 173 | 27.5 | 25.1 | 761 | 2.5 | 0.7 | 2.0 |
| gtopt Chebyshev (no projection) | 56 | 33 | 229 | 173 | 22.3 | 20.1 | 608 | 2.0 | 0.7 | 1.9 |
| gtopt trapezoidal | 56 | 1200 | 4 574 | 92 | 21.1 | 18.7 | 15.6 | 1.9 | 0.7 | 1.9 |
| gtopt trapezoidal (no projection) | 56 | 1200 | 4 574 | 92 | 16.4 | 15.3 | 12.7 | 1.5 | 0.7 | 1.9 |
| ANDES qndf + numba | 148 | 480 | — | — | 2 273 | 2 145 | 4 469 | 215 | 1 048 | 1 531 |
| ANDES trapezoidal | 148 | 1205 | — | — | 4 379 | 4 281 | 3 552 | 428 | 26.8 | 3 415 |
| ANDES trapezoidal + numba | 148 | 1205 | — | — | 4 102 | 4 013 | 3 331 | 401 | 1 146 | 1 719 |
| PSD IDA | 52 | fails | | | | | | | | |
| PSD Rodas5P | 52 | 85 | 770 | 96 | 28.2 | 26.9 | 316 | 2.7 | 15.2 | 25.0 |
| PSD trapezoidal | 52 | 1200 | 2 477 | 1 200 | 241 | 234 | 195 | 23.4 | 14.7 | 29.4 |

#### Kundur two-area, flat run, 10 s

| Tool / integrator | unknowns | steps | Newton / f-evals | LU | simulation ms (median) | min ms | µs/step | ms per simulated s | init ms | load ms |
|---|---|---|---|---|---|---|---|---|---|---|
| gtopt BDF | 56 | 109 | 109 | 11 | 3.1 | 2.8 | 26.1 | 0.3 | 0.7 | 2.0 |
| gtopt BDF (no projection) | 56 | 109 | 109 | 11 | 1.1 | 1.0 | 9.2 | 0.1 | 0.7 | 1.9 |
| gtopt Chebyshev | 56 | 24 | 24 | 17 | 4.6 | 4.2 | 176 | 0.4 | 0.7 | 1.9 |
| gtopt Chebyshev (no projection) | 56 | 24 | 24 | 17 | 2.5 | 2.3 | 95.4 | 0.2 | 0.7 | 1.9 |
| gtopt trapezoidal | 56 | 1200 | 1 200 | 3 | 7.1 | 6.5 | 5.4 | 0.6 | 0.7 | 1.8 |
| gtopt trapezoidal (no projection) | 56 | 1200 | 1 200 | 3 | 5.2 | 4.6 | 3.8 | 0.5 | 0.7 | 1.9 |
| ANDES qndf + numba | 148 | 301 | — | — | 852 | 831 | 2 761 | 83.1 | 1 569 | 2 143 |
| ANDES trapezoidal | 148 | 1200 | — | — | 4 133 | 4 083 | 3 402 | 408 | 24.6 | 1 758 |
| ANDES trapezoidal + numba | 148 | 1200 | — | — | 3 539 | 3 504 | 2 920 | 350 | 912 | 1 387 |
| PSD IDA | 52 | 11 | 11 | 9 | 5.5 | 5.2 | 476 | 0.5 | 16.5 | 21.1 |
| PSD Rodas5P | 52 | 8 | 66 | 8 | 3.4 | 3.3 | 414 | 0.3 | 14.6 | 21.6 |
| PSD trapezoidal | 52 | 1200 | 2 401 | 1 200 | 238 | 232 | 193 | 23.2 | 14.4 | 20.7 |

#### IEEE 14, three-phase bolted fault 1.0–1.1 s, 10 s

| Tool / integrator | unknowns | steps | Newton / f-evals | LU | simulation ms (median) | min ms | µs/step | ms per simulated s | init ms | load ms |
|---|---|---|---|---|---|---|---|---|---|---|
| gtopt BDF | 67 | 203 | 421 | 75 | 9.5 | 9.0 | 44.3 | 0.9 | 0.8 | 2.0 |
| gtopt BDF (no projection) | 67 | 203 | 421 | 75 | 3.5 | 3.1 | 15.1 | 0.3 | 0.9 | 1.9 |
| gtopt Chebyshev | 67 | 54 | 254 | 144 | 22.1 | 18.7 | 346 | 1.9 | 0.9 | 1.9 |
| gtopt Chebyshev (no projection) | 67 | 54 | 254 | 144 | 15.5 | 13.7 | 254 | 1.4 | 0.8 | 1.9 |
| gtopt trapezoidal | 67 | 1205 | 4 300 | 44 | 25.3 | 23.5 | 19.5 | 2.3 | 0.9 | 1.9 |
| gtopt trapezoidal (no projection) | 67 | 1205 | 4 300 | 44 | 18.9 | 17.0 | 14.1 | 1.7 | 0.9 | 1.9 |
| ANDES qndf + numba | 170 | 511 | — | — | 2 439 | 2 415 | 4 725 | 241 | 721 | 1 012 |
| ANDES trapezoidal | 170 | 1205 | — | — | 4 763 | 4 653 | 3 861 | 465 | 35.7 | 2 076 |
| ANDES trapezoidal + numba | 170 | 1205 | — | — | 3 763 | 3 673 | 3 048 | 367 | 1 078 | 2 073 |
| PSD IDA | 64 | fails | | | | | | | | |
| PSD Rodas5P | 64 | 61 | 594 | 74 | 30.5 | 28.0 | 459 | 2.8 | 34.6 | 20.5 |
| PSD trapezoidal | 64 | 1200 | 2 565 | 1 200 | 369 | 360 | 300 | 36.0 | 34.3 | 68.3 |

#### IEEE 14, flat run, 10 s

| Tool / integrator | unknowns | steps | Newton / f-evals | LU | simulation ms (median) | min ms | µs/step | ms per simulated s | init ms | load ms |
|---|---|---|---|---|---|---|---|---|---|---|
| gtopt BDF | 67 | 109 | 109 | 11 | 3.9 | 3.8 | 34.8 | 0.4 | 0.8 | 2.0 |
| gtopt BDF (no projection) | 67 | 109 | 109 | 11 | 1.3 | 1.3 | 11.5 | 0.1 | 0.8 | 1.9 |
| gtopt Chebyshev | 67 | 24 | 24 | 17 | 5.7 | 5.2 | 216 | 0.5 | 0.8 | 1.9 |
| gtopt Chebyshev (no projection) | 67 | 24 | 24 | 17 | 3.1 | 2.8 | 115 | 0.3 | 0.8 | 1.9 |
| gtopt trapezoidal | 67 | 1200 | 1 200 | 3 | 9.0 | 8.6 | 7.1 | 0.9 | 0.9 | 1.9 |
| gtopt trapezoidal (no projection) | 67 | 1200 | 1 200 | 3 | 6.2 | 5.8 | 4.8 | 0.6 | 0.9 | 1.9 |
| ANDES qndf + numba | 170 | 301 | — | — | 746 | 696 | 2 312 | 69.6 | 1 169 | 2 274 |
| ANDES trapezoidal | 170 | 1200 | — | — | 4 683 | 4 675 | 3 896 | 468 | 34.3 | 1 920 |
| ANDES trapezoidal + numba | 170 | 1200 | — | — | 3 733 | 3 655 | 3 045 | 365 | 1 218 | 1 555 |
| PSD IDA | 64 | 11 | 11 | 9 | 5.2 | 4.8 | 435 | 0.5 | 58.0 | 1 500 |
| PSD Rodas5P | 64 | 9 | 74 | 9 | 4.9 | 4.8 | 535 | 0.5 | 35.4 | 45.2 |
| PSD trapezoidal | 64 | 1200 | 2 401 | 1 200 | 375 | 358 | 299 | 35.8 | 35.3 | 36.3 |

#### WECC 179, three-phase bolted fault 1.0–1.1 s, 10 s

| Tool / integrator | unknowns | steps | Newton / f-evals | LU | simulation ms (median) | min ms | µs/step | ms per simulated s | init ms | load ms |
|---|---|---|---|---|---|---|---|---|---|---|
| gtopt BDF | 532 | 203 | 433 | 36 | 52.8 | 49.5 | 244 | 4.9 | 2.8 | 2.8 |
| gtopt BDF (no projection) | 532 | 203 | 433 | 36 | 19.4 | 17.7 | 87.1 | 1.8 | 2.9 | 2.7 |
| gtopt Chebyshev | 532 | 32 | 243 | 144 | 192 | 177 | 5 523 | 17.7 | 2.8 | 2.8 |
| gtopt Chebyshev (no projection) | 532 | 32 | 243 | 144 | 158 | 143 | 4 475 | 14.3 | 2.8 | 2.8 |
| gtopt trapezoidal | 532 | 1200 | 4 415 | 27 | 148 | 127 | 106 | 12.7 | 2.9 | 2.8 |
| gtopt trapezoidal (no projection) | 532 | 1200 | 4 415 | 27 | 112 | 99.0 | 82.5 | 9.9 | 2.9 | 2.8 |
| ANDES qndf + numba | 1025 | 343 | — | — | 1 773 | 1 758 | 5 127 | 176 | 707 | 1 030 |
| ANDES trapezoidal | 1025 | 1205 | — | — | 7 427 | 7 235 | 6 004 | 723 | 44.7 | 1 743 |
| ANDES trapezoidal + numba | 1025 | 1205 | — | — | 6 155 | 6 091 | 5 055 | 609 | 1 171 | 1 750 |
| PSD IDA | 532 | fails | | | | | | | | |
| PSD Rodas5P | 532 | 102 | 938 | 117 | 2 075 | 2 056 | 20 157 | 206 | 77.8 | 68.5 |
| PSD trapezoidal | 532 | 1200 | 2 440 | 1 200 | 20 884 | 20 593 | 17 161 | 2 059 | 86.1 | 74.7 |

#### WECC 179, flat run, 10 s

| Tool / integrator | unknowns | steps | Newton / f-evals | LU | simulation ms (median) | min ms | µs/step | ms per simulated s | init ms | load ms |
|---|---|---|---|---|---|---|---|---|---|---|
| gtopt BDF | 532 | 109 | 109 | 11 | 21.5 | 20.6 | 189 | 2.1 | 2.9 | 2.8 |
| gtopt BDF (no projection) | 532 | 109 | 109 | 11 | 7.4 | 6.9 | 63.3 | 0.7 | 2.8 | 2.8 |
| gtopt Chebyshev | 532 | 24 | 24 | 17 | 33.8 | 29.4 | 1 227 | 2.9 | 2.9 | 2.7 |
| gtopt Chebyshev (no projection) | 532 | 24 | 24 | 17 | 19.0 | 18.4 | 768 | 1.8 | 2.8 | 2.8 |
| gtopt trapezoidal | 532 | 1200 | 1 200 | 3 | 50.6 | 43.2 | 36.0 | 4.3 | 2.9 | 2.7 |
| gtopt trapezoidal (no projection) | 532 | 1200 | 1 200 | 3 | 33.7 | 31.1 | 25.9 | 3.1 | 2.9 | 2.7 |
| ANDES qndf + numba | 1025 | 301 | — | — | 854 | 830 | 2 758 | 83.0 | 690 | 1 035 |
| ANDES trapezoidal | 1025 | 1200 | — | — | 5 226 | 5 166 | 4 305 | 517 | 43.0 | 1 814 |
| ANDES trapezoidal + numba | 1025 | 1200 | — | — | 4 086 | 4 038 | 3 365 | 404 | 1 113 | 1 671 |
| PSD IDA | 532 | 11 | 11 | 9 | 506 | 503 | 45 732 | 50.3 | 401 | 71.0 |
| PSD Rodas5P | 532 | 9 | 74 | 9 | 217 | 183 | 20 282 | 18.3 | 94.6 | 72.3 |
| PSD trapezoidal | 532 | 1200 | 2 401 | 1 200 | 21 669 | 21 117 | 17 597 | 2 112 | 90.5 | 86.3 |

#### WECC 240, three-phase bolted fault 1.0–1.1 s, 10 s

| Tool / integrator | unknowns | steps | Newton / f-evals | LU | simulation ms (median) | min ms | µs/step | ms per simulated s | init ms | load ms |
|---|---|---|---|---|---|---|---|---|---|---|
| gtopt BDF | 1477 | 437 | 936 | 71 | 279 | 238 | 544 | 23.8 | 28.6 | 3.6 |
| gtopt BDF (no projection) | 1477 | 437 | 936 | 71 | 133 | 116 | 264 | 11.6 | 28.8 | 3.7 |
| gtopt Chebyshev | 1477 | 47 | 272 | 216 | 1 136 | 1 083 | 23 039 | 108 | 28.6 | 3.5 |
| gtopt Chebyshev (no projection) | 1477 | 47 | 272 | 216 | 1 020 | 934 | 19 874 | 93.4 | 28.7 | 3.7 |
| gtopt trapezoidal | 1477 | 1206 | 4 409 | 45 | 548 | 495 | 411 | 49.5 | 28.4 | 3.6 |
| gtopt trapezoidal (no projection) | 1477 | 1206 | 4 409 | 45 | 446 | 380 | 315 | 38.0 | 29.3 | 3.7 |
| ANDES qndf + numba | 4381 | 460 | — | — | 6 883 | 6 701 | 14 567 | 670 | 1 147 | 1 473 |
| ANDES trapezoidal | 4381 | 1205 | — | — | 16 363 | 15 963 | 13 248 | 1 596 | 166 | 1 781 |
| ANDES trapezoidal + numba | 4381 | 1205 | — | — | 15 831 | 14 735 | 12 228 | 1 474 | 1 645 | 2 621 |

#### WECC 240, flat run, 10 s

| Tool / integrator | unknowns | steps | Newton / f-evals | LU | simulation ms (median) | min ms | µs/step | ms per simulated s | init ms | load ms |
|---|---|---|---|---|---|---|---|---|---|---|
| gtopt BDF | 1477 | 109 | 109 | 11 | 82.6 | 71.1 | 653 | 7.1 | 28.5 | 3.5 |
| gtopt BDF (no projection) | 1477 | 109 | 109 | 11 | 25.1 | 21.1 | 194 | 2.1 | 29.3 | 3.6 |
| gtopt Chebyshev | 1477 | 24 | 24 | 17 | 127 | 104 | 4 338 | 10.4 | 28.9 | 3.5 |
| gtopt Chebyshev (no projection) | 1477 | 24 | 24 | 17 | 58.6 | 51.9 | 2 161 | 5.2 | 29.9 | 3.6 |
| gtopt trapezoidal | 1477 | 1200 | 1 200 | 3 | 197 | 176 | 147 | 17.6 | 28.7 | 3.7 |
| gtopt trapezoidal (no projection) | 1477 | 1200 | 1 200 | 3 | 147 | 124 | 103 | 12.4 | 30.8 | 3.6 |
| ANDES qndf + numba | 4381 | 301 | — | — | 1 911 | 1 815 | 6 028 | 181 | 834 | 1 091 |
| ANDES trapezoidal | 4381 | 1200 | — | — | 10 301 | 10 154 | 8 461 | 1 015 | 168 | 1 829 |
| ANDES trapezoidal + numba | 4381 | 1200 | — | — | 8 711 | 8 568 | 7 140 | 857 | 1 437 | 1 967 |

#### SEN (CENp8), three-phase bolted fault 1.0–1.1 s, 10 s

| Tool / integrator | unknowns | steps | Newton / f-evals | LU | simulation ms (median) | min ms | µs/step | ms per simulated s | init ms | load ms |
|---|---|---|---|---|---|---|---|---|---|---|
| gtopt BDF | 8481 | 298 | 764 | 78 | 839 | 769 | 2 580 | 76.9 | 160 | 12.3 |
| gtopt BDF (no projection) | 8481 | 298 | 764 | 78 | 432 | 376 | 1 261 | 37.6 | 165 | 11.8 |
| gtopt Chebyshev | 8481 | 38 | 447 | 442 | 7 006 | 6 812 | 179 254 | 681 | 163 | 12.5 |
| gtopt Chebyshev (no projection) | 8481 | 38 | 447 | 442 | 6 570 | 6 176 | 162 514 | 618 | 162 | 12.0 |
| gtopt trapezoidal | 8481 | 1000 | 4 640 | 378 | 2 279 | 2 133 | 2 133 | 213 | 157 | 12.7 |
| gtopt trapezoidal (no projection) | 8481 | 1000 | 4 640 | 378 | 1 900 | 1 818 | 1 818 | 182 | 170 | 12.5 |

#### SEN (CENp8), flat run, 10 s

| Tool / integrator | unknowns | steps | Newton / f-evals | LU | simulation ms (median) | min ms | µs/step | ms per simulated s | init ms | load ms |
|---|---|---|---|---|---|---|---|---|---|---|
| gtopt BDF | 8481 | 109 | 109 | 11 | 270 | 246 | 2 260 | 24.6 | 161 | 12.3 |
| gtopt BDF (no projection) | 8481 | 109 | 109 | 11 | 103 | 98.8 | 906 | 9.9 | 157 | 12.5 |
| gtopt Chebyshev | 8481 | 24 | 24 | 17 | 404 | 369 | 15 354 | 36.9 | 157 | 12.3 |
| gtopt Chebyshev (no projection) | 8481 | 24 | 24 | 17 | 245 | 224 | 9 353 | 22.4 | 163 | 12.4 |
| gtopt trapezoidal | 8481 | 1000 | 1 000 | 3 | 572 | 530 | 530 | 53.0 | 166 | 12.4 |
| gtopt trapezoidal (no projection) | 8481 | 1000 | 1 000 | 3 | 429 | 382 | 382 | 38.2 | 163 | 12.4 |


## 4. The other phases: load, initialization, writing, projection

### 4.1 Load and initialization

Medians, in ms:

| Case | gtopt load | gtopt init | ANDES load | ANDES init (no numba) | PSD load | PSD init |
|---|---|---|---|---|---|---|
| Kundur | 2.0 | 0.7 | 3 415 | 26.8 | 29.4 | 14.7 |
| IEEE 14 | 2.0 | 0.8 | 2 076 | 35.7 | 68.3 | 34.3 |
| WECC 179 | 2.8 | 2.9 | 1 743 | 44.7 | 74.7 | 86.1 |
| WECC 240 | 3.6 | 28.6 | 1 781 | 166 | — | — |
| SEN | 12.3 | 160 | — | — | — | — |

The ANDES load includes the `setup` (cached symbolic code
generation), and with numba the init adds ≈ 1 s of JIT compilation. The
PSD load is with the warm session. In gtopt-dynamics the SEN init
(160 ms: load flow + initial conditions of 119 machines) is
≈ 20 % of the BDF simulation of the fault. Of those 160 ms, ≈ 115 ms
went into attempting the 1e-12 target tolerance of the load flow
(`--lf-tol`, dfff6f3), which the SEN does not reach: each start was
tried at 1e-12 with the full Newton cap before accepting the 1e-10
fallback (`--lf-fallback-mode exhaust`, the column of the table).

With the `stall` mode (default since fd82906: per start, first
the fallback and then the target while the mismatch keeps decreasing,
4-iteration window) and `acpf::Workspace` (gtopt 399c68e), minimum
of 5 runs, same core, `Release`:

| Case | init `stall` | init `exhaust` | 1e-10 only (`--lf-tol 1e-10`) | Newton (flow) |
|---|---|---|---|---|
| IEEE 39 (reaches 1e-12) | 1.1 ms | 1.0 ms | — | 6 |
| WECC 240 | 8.0 ms | 28.3 ms | 5.3 ms | 6 |
| SEN | 78.0 ms | 151 ms | 52 ms | 8 |

The operating point is identical in both modes (same start,
same mismatch: 2.25e-12 p.u. in WECC 240, 1.55e-11 p.u. in the SEN).
In a `StabilityEnv` (`rebind` per point, perf test "StabilityEnv:
rebind vs rebuild per point") `initialize()` costs 0.13 ms (IEEE 39),
1.9 ms (WECC 240) and 8.8 ms (SEN) per point, versus 0.46 / 4.9 /
40.7 ms when rebuilding.

### 4.2 Writing

gtopt-dynamics writes the full trajectory to CSV: on the SEN
(8 481 columns × 1 001 rows) it takes 4–5 s, more than the BDF
simulation. In the timing runs nothing is written (`--out` empty).
ANDES and PSD do not write either (ANDES keeps the series in memory;
PSD with `saveat = 0.01`).

### 4.3 Consistent output projection

`--consistent-output 1` (default) projects each interpolated output
sample onto the algebraic constraints, evaluating the full algebraic
residual per sample. Paired measurement (the runs with and without
projection are interleaved), minimums in ms:

| Case, event | BDF with | BDF without | Savings | Trapezoidal with | Trapezoidal without | Savings |
|---|---|---|---|---|---|---|
| Kundur, fault | 6.8 | 2.4 | 65 % | 18.7 | 15.3 | 18 % |
| IEEE 14, fault | 9.0 | 3.1 | 66 % | 23.5 | 17.0 | 28 % |
| WECC 179, fault | 49.5 | 17.7 | 64 % | 127 | 99.0 | 22 % |
| WECC 240, fault | 238 | 116 | 51 % | 495 | 380 | 23 % |
| SEN, fault | 769 | 376 | 51 % | 2 133 | 1 818 | 15 % |
| SEN, flat | 246 | 98.8 | 60 % | 530 | 382 | 28 % |

That is ≈ 60–70 µs per sample in WECC 240 and ≈ 600 µs in the SEN:
with 1 001 samples that is more than the whole BDF integrator.

## 5. Where the time goes (profile of the two largest cases)

`perf record -F 4999` on the Release binary (`-O3 -g`), 10 s fault,
one core, with output projection active (default). Percentages of
self samples, grouped by function:

| Category | WECC 240 BDF | WECC 240 trapezoidal | SEN BDF | SEN trapezoidal |
|---|---|---|---|---|
| Residual: network and loads (`NetworkDae::residual`, `ZipLoadDae`, `__divdc3`, `hypot`) | 25.6 % | 27.5 % | 39.1 % | 39.1 % |
| Residual: machines and controls (`solve_stator`, GENROU, block diagrams, `sincos`) | 30.3 % | 34.0 % | 3.3 % | 3.0 % |
| Residual: assembly (`DaeProblem::phi/residual`) | 2.9 % | 4.3 % | 4.7 % | 6.1 % |
| LU: solve | 11.8 % | 16.0 % | 15.4 % | 20.3 % |
| LU: factorization | 2.8 % | 1.0 % | 3.0 % | 5.2 % |
| Jacobian (evaluation + `JacobianSink` + combination) | 1.5 % | 1.6 % | 3.2 % | 7.3 % |
| Output (interpolation + projection) | 3.3 % | 1.9 % | 6.5 % | 1.9 % |
| Integrator logic (norms, predictor) | 5.1 % | 3.7 % | 4.9 % | 4.8 % |
| memcpy / memset | 1.4 % | 0.4 % | 4.7 % | 4.2 % |

The "Output" row underestimates the projection: each sample evaluates
the full algebraic residual, and that cost falls in the residual rows.
The direct measurement (§4.3) gives the real cost.

Findings:

1. **The residual dominates (55–65 % of the time), not the LU.** The
   gtopt-lu (factor + solve) is 15–25 %; the factorization, thanks to
   Jacobian reuse, is only 1–5 %.
2. **The network is rebuilt on every evaluation.** `NetworkDae::residual`
   recomputes the four admittance blocks of each branch
   (`blocks()`: two complex divisions per branch, libgcc's `__divdc3`,
   6–14 % of the total) on every residual evaluation, and
   `ZipLoadDae` uses `std::abs(complex)` (`hypot`, 2–8 %) and six
   divisions per load.
3. **The projected output costs as much as the integration.** Each
   output sample (every 10 ms → 1 001 samples) evaluates the full
   algebraic residual even when no projection is needed. In the BDF
   runs (100–450 steps) that is more residual evaluations than those of
   the integrator itself.
4. **The trapezoidal rule does 3.7–4.6 Newton iterations per step on
   the fault** (1.0 on the flat run): with the old Jacobian, at the
   fourth iteration the step is discarded entirely (`z = z0`) and redone
   with a new Jacobian; convergence is declared only when the
   increment is smaller than the tolerance (one extra iteration per
   step, without estimating the convergence rate).
5. **Chebyshev does not scale**: in WECC 240 and the SEN each window
   factorizes ⌈N/2⌉ Schur blocks of size n; with n = 8 481 the fault
   takes 8–14 s (BDF: 0.8–1.2 s). It is useful for high accuracy on
   small systems, not for speed on large ones.

## 6. Accuracy

Maximum error over 0–10 s of the relative angle between two distant
machines, |Δ(δa − δb)| in rad, against a gtopt-dynamics reference with
strict tolerances (BDF, rtol 1e-8, atol 1e-10, h_max 5 ms; on the
SEN strict BDF does not advance past t = 0.437 s and the reference is
the trapezoidal rule with a 0.5 ms step). Common 10 ms grid.

| Case (machines) | Angle range | gtopt BDF | gtopt ½-cycle trapezoidal | gtopt Chebyshev | ANDES trapezoidal | ANDES qndf | PSD trapezoidal | PSD Rodas5P |
|---|---|---|---|---|---|---|---|---|
| Kundur (1 − 4) | 0.001 … 0.548 rad | 4.7e-3 | 7.7e-4 | 1.9e-5 | 2.1e-2 | 2.1e-2 | 1.0e-3 | 2.5e-3 |
| IEEE 14 (1 − 8) | 0.433 … 0.561 rad | 6.3e-4 | 1.5e-3 | 4.0e-6 | 2.8e-3 | 3.0e-3 | 1.8e-1 (5.9e-2 without the initial offset) | 1.8e-1 (5.9e-2) |
| WECC 179 (3 − 161), `swing: power` | −0.648 … −0.284 rad | 8.2e-4 | 6.0e-4 | 1.3e-5 | 2.8e-4 | 3.7e-4 | 1.5e-3 | 1.2e-3 |
| WECC 240 (2630 − 8033), `swing: power` | −0.083 … 0.386 rad | 3.4e-4 | 2.2e-3 | 3.0e-5 | 1.24e-2 | 1.30e-2 | — | — |
| SEN (Angamos U1 − El Toro U1) | 0.370 … 0.650 rad | 2.5e-4 | 1.1e-3 | 2.9e-6 | — | — | — | — |

Reading:

- **gtopt-dynamics integration error** (gtopt columns, same
  model as the reference): BDF with rtol 1e-4 stays within
  0.25–4.7 mrad; the ½-cycle trapezoidal rule within 0.6–2.1 mrad;
  Chebyshev below 0.05 mrad. All three are more than enough for
  transient stability.
- **Differences between tools** (model, not integration):
  - Kundur: PSD matches gtopt (1–2.5 mrad, of the order of the
    integration error); ANDES differs by 21 mrad, and also from PSD
    (22 mrad between ANDES and PSD).
  - IEEE 14: ANDES matches (3 mrad). PSD starts from another operating
    point (117 mrad of initial offset: its load flow, with the area's
    `SLACK` bus turned into PV, allocates the reactive power
    differently); removing the offset, the excursion differs by
    59 mrad.
  - **The form of the swing equation** explained the difference
    in WECC 179 and most of the one in WECC 240: ANDES and PSD take the
    electrical torque equal to the power (`swing: power`), and
    gtopt-dynamics used the PSS/E form by default.  With
    `options.swing: power` in the case (a456d23) the two rows are as in
    the table; before they were 45 mrad (ANDES trapezoidal 4.5e-2, qndf
    4.4e-2; PSD 4.5e-2) in WECC 179 and 50 mrad (ANDES 5.0e-2 / 4.9e-2)
    in WECC 240.  **Every comparison with ANDES or PSD must set
    `options.swing: power`.**
  - WECC 179: ANDES matches within 0.28–0.37 mrad and PSD within
    1.2–1.5 mrad, of the order of the integration error; ANDES and PSD
    with each other: 0.88 mrad.
  - WECC 240: ANDES differs by 12.4–13.0 mrad: 5.7 mrad of initial
    offset (the ANDES/PSD raw is another variant of the case) and
    7.1 mrad of excursion (it was 56 mrad).  **Pending**: the rest is
    probably SEXS / TGOV1, whose models in the two tools have not yet
    been compared one to one.  PSD does not run this case.

## 7. Published references and normalized comparison

Figures taken from the text or tables of each source (checked in
the publisher's version, arXiv, OSTI or the vendor's presentation;
DOIs checked in Crossref). **ms/s** = wall-clock ms per simulated
second; **ms/s/kbus** = ms/s divided by (buses / 1000). † =
derived from a statement in the text or from a stated assumption, not a
printed number.

| # | Tool / source | System | Simulation | Integrator, step | Hardware | Wall clock | ms/s | ms/s/kbus |
|---|---|---|---|---|---|---|---|---|
| 1 | ANDES [1], §V-C | NPCC 140 buses | ≈10 s† | fixed trapezoidal 1/30 s | Ryzen 7 2700X, CPython 3.7 | 2.5 s (Kundur 1.2 s, IEEE 14 4.1 s) | ≈250† | ≈1 790† |
| 2 | ANDES docs v1.9.3 [2] | Kundur (10 buses) | 10 s, line outage | trapezoidal 33.3 ms, KLU, no numba | n/a | 0.60 s | 60 | (tiny case) |
| 3 | Su et al. [3], Table II | modified IEEE 14 | 10 s, generator outage | step 0.01 s | n/a | ANDES 1.27 s; PSID 0.05 s; Dynaωo 0.34 s | 127 / 5 / 34 | 9 070 / 357 / 2 430 |
| 4 | RAMSES [5], Table II | Hydro-Québec, 2 565 buses, 35 559 states | 240 s, 6-cycle fault | BDF2, 1 cycle | Opteron 6238 | 282 s (1 core); 47 s (24 cores) | 1 175 / 196 | 458 / 76 |
| 5 | RAMSES [5], Table IV | Nordic + 146 distribution networks, 14 653 buses, 143 462 states | ≈180 s† | 1 cycle | Opteron 6238 | 857 s (1 core); 62 s (44 cores) | 4 760† / 344† | 325† / 23† |
| 6 | RAMSES [4] | Continental Europe, 15 226 buses, 146 239 states | 240 s | 20 → 50 ms | Opteron 6238, 24 cores | ≈240 s† (faster than real time after 13 s) | ≈1 000† | ≈66† |
| 7 | TSAT, Powertech [7] | 7 210 / 16 330 / 54 481 buses | 10 s | n/a | Xeon X5670, 1 core | 6.4 / 39.5 / 243.7 s | 640 / 3 950 / 24 370 | 89 / 242 / 447 |
| 8 | PowerWorld v22 [8] | 23k WECC / 82k / 110k buses | minutes | ½ cycle, multirate | i7-5820K | wall/simulated = 20 / 36 / 80 | 20 000 / 36 000 / 80 000 | 870 / 439 / 727 |
| 9 | IIT/PETSc, Flueck [9] | 18 946 buses | 10 s, 12-cycle fault | trapezoidal ½ cycle, GMRES + Schwarz | Xeon E5-2667v4 | 20.4 s (1 core); 4.95 s (14 cores) | 2 036 / 495 | 107 / 26 |
| 10 | PSS/E, in [10] Table II | 1 248 buses (32 × IEEE 39) | 1.58 s, fault | modified Euler | n/a | 0.83 s | 525 | 421 |
| 11 | GPU, [10] Table II | 1 248 buses | 1.58 s | trapezoidal 10 ms | GTX 280 | 75 s | 47 600 | 38 100 |
| 12 | ePHASORSIM [12] | 9 984 buses | 10 s | 10 ms, 1 core, real time | n/a | 3.3 ms/step (7.4 on the fault) | 328–743 | 33–74 |
| 13 | Dynaωo [11] | IEEE 57 | 20 s, fault | IDA | n/a | 1.35 s | 68 | 1 180 |

No usable RMS figure: the PowerSimulationsDynamics.jl paper
[6] only gives EMT times (144 buses); GridPACK/PNNL [13] claims "faster
than real time" on a 17 000-bus WECC (abstract, no table).

Caveats: different models, steps and spans; hardware from 2009 to
2024 (2–3× single-thread difference); the cost per bus grows with
size; vendor figures and slides are weaker sources.

### The measurements of this report on the same scale

Minimums of the 10 s fault, one Xeon Gold 6230 core (2019):

| Tool, case | Buses | ms/s | ms/s/kbus |
|---|---|---|---|
| gtopt-dynamics BDF, SEN | 3 932 | 77 (38 without projection) | 20 (9.6) |
| gtopt-dynamics ½-cycle trapezoidal, SEN | 3 932 | 213 | 54 |
| gtopt-dynamics BDF, WECC 240 | 243 | 24 | 98 |
| gtopt-dynamics ½-cycle trapezoidal, WECC 240 | 243 | 50 | 204 |
| ANDES 2.0 ½-cycle trapezoidal + numba, WECC 240 | 243 | 1 474 | 6 060 |
| ANDES 2.0 qndf + numba, WECC 240 | 243 | 670 | 2 760 |
| PSD 0.16 Rodas5P, WECC 179 | 179 | 206 | 1 150 |
| PSD 0.16 ½-cycle trapezoidal, WECC 179 | 179 | 2 059 | 11 500 |

Consistency check: what was measured here for ANDES and PSD agrees with
what was published. ANDES on Kundur gives ≈ 3.3 ms per step (4.0 s with
1 205 steps); [1] reports 1.2 s with 300 steps (4 ms per step). PSD
Rodas5P on IEEE 14 takes 28 ms and [3] gives 50 ms for PSID on a
modified IEEE 14.

Reading against the literature (with the caveats above, and
knowing that the SEN of this report has only machines, no
controls):

- With 20 ms/s/kbus (BDF) or 54 ms/s/kbus (½-cycle trapezoidal) on the
  SEN, gtopt-dynamics on one core is in the range of the best
  published single-core figures for large networks: TSAT 89, PETSc/IIT
  107, ePHASORSIM 33–74 (real time), and below PSS/E (421) and
  single-core RAMSES (458). Those figures are for networks 2–5× larger
  and on 2010–2017 hardware (≈ 1.5–2× slower per core), so the
  honest statement is "same order", not "faster".
- Against the open tools the margin is clear: ANDES
  is 1–2 orders of magnitude higher in ms/s/kbus, PSD
  Rodas5P ≈ 10×.
- One simulated second of the SEN costs 0.08–0.21 s: the 10 s fault
  runs 5–13× faster than real time on a single core.

### References

1. H. Cui, F. Li, K. Tomsovic, "Hybrid Symbolic-Numeric Framework for Power System Modeling and Analysis," IEEE Trans. Power Syst. 36(2):1373–1384, 2021. doi:10.1109/TPWRS.2020.3017019 (arXiv:2002.09455).
2. ANDES 1.9.3, example "Simulate and Plot", https://docs.andes.app/en/v1.9.3/_examples/ex1.html
3. T. Su, J. Peng, A. Selim, J. Zhao, J. Tan, "A Survey of Open-Source Power System Dynamic Simulators with Grid-Forming Inverter for Machine Learning Applications," arXiv:2412.08065, 2024.
4. P. Aristidou, D. Fabozzi, T. Van Cutsem, "Dynamic Simulation of Large-Scale Power Systems Using a Parallel Schur-Complement-Based Decomposition Method," IEEE Trans. Parallel Distrib. Syst. 25(10):2561–2570, 2014. doi:10.1109/TPDS.2013.252
5. P. Aristidou, S. Lebeau, T. Van Cutsem, "Power System Dynamic Simulations Using a Parallel Two-Level Schur-Complement Decomposition," IEEE Trans. Power Syst. 31(5):3984–3995, 2016. doi:10.1109/TPWRS.2015.2509023 (Nordic span: PSCC 2014, doi:10.1109/PSCC.2014.7038478).
6. J. D. Lara et al., "PowerSimulationsDynamics.jl – An Open Source Modeling Package for Modern Power Systems with Inverter-Based Resources," arXiv:2308.02921v3, 2024.
7. L. Wang (Powertech Labs), "Applications of High Performance Computing for Dynamic Security Assessment of Power Systems," IEEE PES GM 2013 panel, https://ewh.ieee.org/cmte/pes/etcc/L_Wang_HPC_Applications_For_Dynamic_Security_Assessment.pdf
8. T. J. Overbye et al., "Stability Considerations for a Synchronous Interconnection of the North American Eastern and Western Electric Grids," HICSS-55, 2022. doi:10.24251/HICSS.2022.441
9. A. J. Flueck, "High Fidelity, 'Faster than Real-Time' Simulator for Predicting Power System Dynamic Behavior – Final Technical Report," IIT, DOE-IIT-0000624, 2017. doi:10.2172/1369569
10. V. Jalili-Marandi, V. Dinavahi, "SIMD-Based Large-Scale Transient Stability Simulation on the Graphics Processing Unit," IEEE Trans. Power Syst. 25(3):1589–1599, 2010. doi:10.1109/TPWRS.2010.2042084
11. A. Guironnet et al., "Dynaωo – A Suite of Power System Simulation Tools using Modelica and the OpenModelica Compiler," OpenModelica Workshop 2021 (slides).
12. OPAL-RT, ePHASORsim (2013 slides, slide 9).
13. R. Huang et al., "Faster than Real-Time Dynamic Simulation for Large-Size Power System with Detailed Dynamic Models using High-Performance Computing Platform," IEEE PES GM 2017. doi:10.1109/PESGM.2017.8274505

## 8. The three speed levers

1. **Cheap projected output.** Today each output sample
   (1 001 in 10 s) evaluates the full algebraic residual and projects,
   even when the interpolated state already satisfies the constraints.
   Options: project only the samples close to an event or where the
   interpolant crosses a step with a large algebraic change; evaluate
   only the algebraic block (without the differential equations); or
   reuse the factorization of the last step (without a prior residual
   check). **Measured** gain with the projection turned off:
   −51–66 % in BDF, −15–28 % in trapezoidal (§4.3). The real bound lies
   between those numbers and zero, depending on how much is kept.
2. **Network residual with cached admittances.** `NetworkDae::blocks()`
   rebuilds per branch, on every evaluation, the four admittance blocks
   with two complex divisions (`__divdc3`, 6–14 % of the
   time), and `ZipLoadDae` uses `std::abs(complex)` (`hypot`, 2–8 %) and
   six divisions per load. Storing the Y-bus (CSR) and the ZIP
   coefficients at build time (or when an event changes the topology)
   and using `sqrt(norm)` leaves the network residual as a sparse
   product. **Estimated** gain: −15–25 % of the total time (network and
   loads are 26–39 %).
   *Done for the network (2026-12-23)*: one compressed Y, restamped by
   row at a switching.  The kernel alone, on the 3932-bus SEN network:
   113–121 → 31–32 µs per residual.
   The Jacobian rows of a control graph that are linear between mode
   changes are differentiated once, and its signals are evaluated once
   per call (prototype, one Jacobian: 1.3× on the 2602 SEN case, 1.5–1.7×
   on IEEE 39, Nordic and WECC 240, 2.5× on SEN with graph controllers).
3. **Trapezoidal Newton.** `TrapezoidalSolver::step` uses modified
   Newton with an old Jacobian; if it does not converge in 3 iterations,
   it discards the iterate (`z = z0`) and redoes it with a new Jacobian,
   and only declares convergence when the increment is smaller than the
   tolerance. With a convergence-rate test (Hairer /
   SUNDIALS style: stop when ρ/(1−ρ)·‖Δz‖ < tol), keeping the iterate
   when refactorizing and an order-2 predictor, the fault should drop
   from 3.7–4.6 to ≈ 2.5 iterations per step. **Estimated** gain:
   −35–40 % of the trapezoidal time on the fault (0 on the flat run,
   which already runs with 1 iteration per step).

Other observations, of lower impact:

- On the flat run, `h_max = 0.1 s` forces 109 BDF steps in 10 s;
  PSD with Rodas5P or IDA uses 8–11. If the case has no events, a
  larger `h_max` would cut the flat run by ≈ 10×, but real use
  always has events.
- Parallelism: everything measured is single-core. RAMSES shows 6–14×
  with Schur decomposition on 24–44 cores; it is the big lever
  for networks of tens of thousands of buses, not for today's SEN.

## 9. Reproducing

The scripts are in `tools/tds_bench/` (default paths
`bench/` under the current directory, variable `BENCH_DIR`):

- `harmonize.py`, `make_cases.py`: harmonized cases (`h.dyr`,
  `flat.dyn.json`, `fault.dyn.json`).
- `run_all.sh`: runs in sequence gtopt (`run_gtopt_final.sh`, 9
  repetitions interleaved with and without projection), ANDES
  (`run_andes.sh`, `andes_bench.py`), Dynaωo (`run_dynawo.sh`) and PSD
  (`run_psd.sh`, `psd_bench.jl`; `psd_install.sh` sets up the
  environment), all with `taskset -c 37`.
- `run_acc.sh`, `compare.py`, `compare_cen.py`: trajectories and
  errors of §6. `run_perf.sh` and `perf_cat.py`: profile of §5.
  `make_tables.py`: tables of §3.2.
- The binary is `standalone/gtopt_dyn` from a `Release` build in the
  build tree (not installed). The phases come from the line
  `phases [s]: load L, build+init B, integrate I, write W` of
  `gtopt_dyn` (the same stopwatches as `"phases"` in the `--report`
  JSON); the scripts convert them to ms.

Third-party environments used (outside the repo, under `BENCH_DIR`):
ANDES in its own venv (`andes-venv`), PSD in its own Julia project
(`psd-env`, Julia from juliaup), Dynaωo as an unpacked binary
(`dynawo`).

## 10. Block-diagram engine versus native models

Question: how much does it cost to write a controller as a block graph
(`BlockDiagramDae`) instead of by hand? Almost all SEN controllers
will be graphs (ESST4B 43 % of the exciters, GGOV1, PIDGOV,
PSS2A/B, REEC/REPC). IEEEG1 exists in both forms
(`options.ieeeg1_engine = native | graph`) with bit-for-bit identical
trajectories, so it serves as a yardstick.

### 10.1 What was changed (2026-12-07)

The profile (`perf record`, `perf stat`) of the graph on WECC 240 with
IEEEG1 on the 103 GENROU showed that the cost was not arithmetic but
memory: 56.5 M L2 misses versus 18.1 M for the native one (+21 % of
cycles). The engine walked the graph backwards from each row,
called `kernel_info` (which builds a ~150 B structure) on each
`output_is_unknown`, and each device touched ~50 cache lines per
call across a dozen vectors; with hundreds of devices nothing
stays in L2 between two calls.

Now `declare()` compiles the graph to a flat program (an array of
32 B steps with the operands already resolved: an unknown read from z
or a value slot, and the kernel constants). `residual()` and
`roots()` evaluate each signal once into an array on the stack and form
the rows from there; `roots()` runs only the steps its blocks
need; `limit_overshoot()` checks a compact list. Kernels
without their own step (the generic ones of F5) run their usual code and
read their inputs from the value array. The expressions are the same
functions used by `block_out`, `gen_row` and `gen_roots`: the result
is bit-for-bit identical (`tools/bitident_cases.sh` 30/30 against
456459e, native = graph, pre-kernel golden of k2a, ESST4B and SEXS).

### 10.2 Native versus graph IEEEG1 (F5 table)

Release (`-O3 -g`) g++-15, core 37, `--t-end 10 --dt 1`,
2 × 9 interleaved runs (base and new, native and graph, in each
repetition); 1-minute load average 15–30. Graph/native difference in
the median (in parentheses, in the minimum), each batch:

| Case | Total before | Total now | Integration before | Integration now |
|---|---|---|---|---|
| WECC 179 (29 IEEEG1) | +10.6 % / +8.8 % | −1.5 % / +1.5 % | +34.1 % / +29.3 % | +4.1 % (+8.7 %) / +7.9 % (+3.9 %) |
| WECC 240, IEEEG1 on the 103 GENROU (synthetic) | +24.0 % / +27.7 % | +6.2 % / +3.7 % | +44.5 % / +57.4 % | +13.3 % (+10.6 %) / +12.1 % (+15.1 %) |

Absolute integration times (median): WECC 179 graph
25.6 → 19.3 ms, native 19.1 → 18.5 ms; WECC 240 graph 106.1 →
77.4 ms, native 73.4 → 68.3 ms (the "native" one also drops: its
exciters were already graphs). With a less noisy stopwatch,
`perf stat` over 60 s of WECC 240: graph 1 024 M cycles versus
942 M for the native one (+8.7 %, before +21 %), L2 misses 28.8 M
versus 18.2 M (before 56.5 M).

### 10.3 SEN with a synthetic controller mix

There is not yet a SEN case with its controllers (the Infotécnica
census has families and partial parameters, not a dyn). To
measure the engine at SEN scale a **synthetic case was built, only
for measuring times; it is not SEN data**: the network and the 119
machines of cenp8 (§2.4) with, on each GENROU / GENSAL, the same
generic parameters as the validation cases: ESST4B (`openipsl_esst4b`,
graph), PSS2A (`psse_pss2a`, graph) and IEEEG1 (the one from the tests,
native or graph). Generator: `tools/tds_bench/make_sen_controller_cases.py`
(writes a README with that warning next to the dyn files). It
initializes and runs the 10 s flat run and the 100 ms fault at bus 2240.

PSS2A: by default the `psse_pss2a` record with lead-lags
T1 = T3 = 0.15 s, T2 = T4 = 0.05 s (high-frequency gain 18 with
KS1 = 2). T1 = T3 = 0.15 s is the IEEE 421.5 example value that
OpenIPSL uses by default in its PSS2A (there T2 = T4 = 0.025 s, "not
representative, need to be tuned"); 0.05 s reduces that lead/lag ratio
to 3, within the spread of the WECC PSS2A census
(mean ratio ~6.4, T. Overbye, TAMU ECEN 667). `--pss2a-set aggressive`
keeps the lead-lags of the validation case (0.59451 /
0.0447 s, gain ~354): the PSS2A hits its output limit on every
oscillation after the fault (478 crossings, 3 103 BDF steps, 16 s of
integration) and the fault measures events and LU, not the engine.

Integration in ms (median; flat 5 repetitions, fault 3), base
456459e versus the new version, release g++-15, core 37.
The node load rose from 40 to 108 during the batch: the absolute values
are noisy, the ratios within each row are worth more.

| Variant | Flat before | Flat now | Fault before | Fault now |
|---|---|---|---|---|
| machines only | 313 | 310 | 999 | 967 |
| + ESST4B (graph) | 1 081 | 512 | 4 909 | 2 572 |
| + ESST4B + PSS2A (graphs) | 1 368 | 703 | 6 203 | 3 649 |
| + IEEEG1 native | 326 | 335 | 1 070 | 1 144 |
| + IEEEG1 graph | 413 | 342 | 1 349 | 1 083 |
| ESST4B + PSS2A + IEEEG1 native | 1 341 | 716 | 7 274 | 4 421 |
| ESST4B + PSS2A + IEEEG1 graph | 1 401 | 709 | 7 928 | 4 874 |

Per controller type (now, flat, over "machines only"): ESST4B
+202 ms, PSS2A +191 ms, IEEEG1 graph +32 ms versus +25 ms native.
With the three controllers, graph and native stay within the noise on
the flat run (709 versus 716 ms) and +10 % on the fault (minimums 4 466
versus 4 099 ms). With the moderate PSS2A the fault with PSS2A goes from
16.3 s (aggressive set) to 3.6 s. The new trajectories are byte-for-byte
identical to those of the base in the 14 variants, and native = graph.

### 10.4 Output: format and signals

Writing the trajectory (CSV of t and all unknowns: 1 001
rows × 11 933 columns, 234 MB) cost ~4 s, almost as much as the
integration. Two new options (CSV was the default then; now the name of
the file decides, docs/solvers-dae.md):

- `--out-format parquet`: the same table with gtopt's atomic Parquet
  writer (zstd, no dictionaries).
- `--out-signals standard`: V [p.u.] and θ [°] of each bus, δ, Δω, Pe
  and Qe [p.u., machine base] of each machine and the outputs of each
  controller; also a list `a,b,...` of unknowns or derived signals
  (`<barra>.vm`, `<barra>.va`, `<máquina>.pe`, `.qe`).

Synthetic SEN, fault, writing to local disk (`write` phase, 3
repetitions; ep = ESST4B + PSS2A, epg = + IEEEG1 graph):

| Variant | CSV all | CSV standard | Parquet all | Parquet standard |
|---|---|---|---|---|
| ep | 3.5–4.1 s, 234 MB | 3.1–3.6 s, 161 MB | 1.07–1.23 s, 85 MB | 0.97–1.12 s, 61 MB |
| epg | 4.4–5.6 s, 251 MB | 3.1–3.6 s, 165 MB | 1.09–1.19 s, 91 MB | 1.05–1.12 s, 61 MB |

Parquet writes ~3.5 times faster and takes ~2.7 times less space. The
standard set is still large on the SEN because it is dominated by the
2 913 buses (V and θ of each). Test: CSV and Parquet return the same
double-precision numbers, all and standard
(`test_trajectory_output.cpp`).

### 10.5 PI sliding on its limit (`--pi-sliding`)

In the ESST4B the internal PI (VM) is released while held: with x
frozen the proportional part brings v inside the limit, but the
free dynamics (x' = ki·u) push it back. The roots alternate
held / free at geometrically shrinking intervals (in the synthetic
SEN, ESST4B 34–36: 2.25e-7 → 2.3e-10 s). With
`--pi-sliding 1` (`BuildOptions::pi_sliding`, the default) that
release becomes a sliding mode: the output stays on the limit and x
follows it (x' = (lim − kp·u − x) / 1e-4 s), the Filippov solution on
v = lim; it ends when v crosses the limit again (held) or when
the free dynamics point inwards (free).

- OpenIPSL SMIB ESST4B with VMMAX 0.6 / 0.5 / 0.45 p.u.: crossings
  10/12/15 → 4/7/7, duplicates 7/8/11 → 0/1/2; Efd error with rtol
  1e-4 against a reference with rtol 1e-9: 6.20e-4 / 2.17e-4 /
  3.31e-4 → 6.23e-4 / 2.22e-4 / 3.32e-4 p.u.; the two fine references
  (off, on) agree within ≤ 1e-6 p.u.
- The 15 cases × 2 solvers of `bitident_cases.sh`: byte-for-byte
  identical with the option on (no PI is released while held).
- Synthetic SEN ESST4B + PSS2A, fault: steps 353 → 346, crossings
  10 → 4; maximum difference 4.08e-2 p.u. in Efd (ESST4B 35) in the
  sliding segment.

- Synthetic SEN with ESST4B / PSS2A controllers, 12 unit trips, 10 s:
  with `--pi-sliding 0` two of them never finish.  One root of one
  ESST4B crosses every 1–50 µs of simulated time from 9.525 s (trip 2)
  and from 7.423 s (trip 5).  Sliding, the 12 finish: 242 and 252
  steps, 2 and 6 crossings; the other ten have no crossing.
- A pi whose input decays (`test_pi_chatter.cpp`): 1 crossing sliding,
  against 10 000 within 1.3 ms of simulated time without it.

### 10.6 The output grid does not force steps

`--dt` does not limit the step: BDF and trapezoidal advance up to the
next event and the samples come from the step's interpolating polynomial
(`DaeSolverBackend::interpolate`). In the SMIB ESST4B and in IEEE 14 with
REGC_A (2.05 s, rtol 1e-8), with dt = 1e-2, 1e-3 and 1e-5 s the steps
are identical (BDF 93 and 487, trapezoidal 20 500 and 20 504). What grows
with a small dt is the work per sample: the algebraic projection of each
sample (`--consistent-output 1`, default; IEEE 14 REGC_A with
dt 1e-5: 119 412 Newton iterations, integration 0.92 s versus
0.12 s without it) and the writing (205 001 rows: 3.5 s). The
"integrate" phase includes the projection of the samples. The samples of
dt 1e-3 and of dt 1e-5 at the same instants agree within
≤ 1.4e-11 p.u.
