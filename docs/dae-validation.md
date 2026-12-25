English | [Español](dae-validation.es.md)

# Validation of the DAE core

Results of `test/source/test_validation.cpp` (doctest; each case prints
one row). Errors are measured at the time instants of the reference
trajectory, interpolating the output every 5 ms. The test tolerances
are:

- BDF and Chebyshev: rtol = 1e-6, atol = 1e-8;
- trapezoidal: h = 5 ms.

Timings come from a RelWithDebInfo build (g++-15, -O2) on the
development reference machine, with one thread; each timing is the minimum of 3 to 9 runs (the machine was
shared). The timings in the tables do not include the output projection
(§2b), which is a fixed cost per sample, equal for the three
integrators. **All** systems (BDF, trapezoidal, Chebyshev windows,
reinitialization) are factorized with gtopt's gtopt-lu, which is the
reference; KLU, Eigen and SuperLU are only used if requested with
`--lu` (§5). The accuracy tables do not depend on the build type.

## 1. Cases and references

| Case | Models | Event | Reference |
|---|---|---|---|
| `psd_omib` | GENCLS vs infinite bus | outage of 1 of 2 circuits, t = 1 s | PSS/E (PowerSimulationsDynamics.jl, BSD-3) |
| `psd_three_bus` / genrou | GENROU with saturation, Z load | outage of line 101-102, t = 1 s | PSS/E |
| `psd_three_bus` / genrou_nosat | GENROU, S(1.0) = 0 | same | PSS/E |
| `psd_three_bus` / sexs | GENROU + SEXS | same | PSS/E (V102, Efd) |
| `kundur_k2a` | 4 × sixth order + SEXS + TGOV1 + STAB1 | bolted fault at B1, 1.0–1.1 s | PowerFactory RMS (TOPS, MIT) |
| `ieee9_classical` | 3 × GENCLS, Z load | fault at B7 at 1.0 s, cleared at 1.083 s by opening L5-7 | independent integrator (Kron + RK4, h = 1e-4) |
| `bangladesh_1995` | 103 buses, 27 machines (24 GENROU, 2 GENSAL, swing GENCLS as the infinite interconnection), no exciters/governors/PSS | the dataset's reference test: bus fault at bus 140, 0.12–0.24 s, applied through a `*.dyn.json` event overlay | the dataset's documented stable outcome (both load cases), IEEE DataPort kdr1-6d12, CC BY 4.0; the converged load flow also reproduces the RAW's printed solution (max \|dangle\| = 5e-5 deg, the RAW's print resolution). Converted with the retired `tools/psse2gtopt` (see the case README); "not validated" per the dataset — see the case README |

Modelling findings during the validation:

1. **GENCLS (OMIB).** The PSS/E trajectory matches the power form of
   the swing equation, 2H Δω' = Pm − Pe − D·Δω: the error drops from
   2.0e-3 to 0.95e-3 rad with respect to the PSS/E form of GENROU. The
   case uses `"swing": "power"`.
2. **GENROU.** S(1.0) = 0 switches saturation off, as in PSS/E: the
   NO_SAT case (S(1.0) = 0, S(1.2) = 1) only matches this way (6e-5 rad
   against 6e-2 rad).
3. **Kundur.** A wiring error was found and fixed: the PSS was left
   disconnected. There is a regression test.

## 2. Accuracy and cost against the reference

Maximum and mean errors of δ (rad), or of V and Efd (p.u.). The cost
columns are:

- **wall**: wall-clock time in ms, RelWithDebInfo build;
- **Newton**: Newton iterations;
- **steps**: accepted steps (Chebyshev: windows);
- **LU**: factorizations and refactorizations (Chebyshev: each Schur
  block counts as one, ⌈N/2⌉ per factorized window; §4).

| Case | Solver | Max. error | Mean error | wall ms | Newton | steps | LU |
|---|---|---|---|---|---|---|---|
| OMIB δ (20 s) | bdf | 9.95e-04 | 4.16e-04 | 2 | 1494 | 761 | 22 |
| | trap | 1.32e-03 | 5.81e-04 | 5 | 11603 | 4000 | 5 |
| | cheb | 1.10e-03 | 4.81e-04 | 4 | 362 | 111 | 77 |
| GENROU δ (20 s) | bdf | 6.23e-05 | 1.29e-05 | 2 | 910 | 469 | 25 |
| | trap | 7.86e-05 | 1.66e-05 | 9 | 11764 | 4000 | 5 |
| | cheb | 6.42e-05 | 1.33e-05 | 6 | 375 | 109 | 60 |
| GENROU NO_SAT δ | bdf | 6.26e-05 | 1.44e-05 | 2 | 911 | 468 | 26 |
| | trap | 8.16e-05 | 1.85e-05 | 11 | 14709 | 4000 | 5 |
| | cheb | 6.67e-05 | 1.49e-05 | 6 | 409 | 109 | 60 |
| SEXS V102 / Efd | bdf | 1.80e-04 / 3.15e-04 | 2.2e-06 / 6.8e-06 | 2 | 906 | 466 | 25 |
| | trap | 2.17e-04 / 3.29e-04 | 2.4e-06 / 6.9e-06 | 12 | 13702 | 4000 | 5 |
| | cheb | 1.80e-04 / 3.15e-04 | 2.2e-06 / 6.8e-06 | 6 | 373 | 109 | 64 |
| Kundur δ worst machine (10 s) | bdf | 5.35e-02 | 1.53e-02 | 9 | 1453 | 740 | 361 |
| | trap | 4.72e-02 | 1.27e-02 | 28 | 7639 | 2016 | 237 |
| | cheb | 5.35e-02 | 1.53e-02 | 48 | 571 | 110 | 364 |
| Kundur Δω worst machine | bdf / cheb | 2.67e-04 | 4.37e-05 | | | | |
| | trap | 2.47e-04 | 4.12e-05 | | | | |
| IEEE 9 δij vs RK4 (3 s) | bdf | 5.65e-05 | 1.09e-05 | 1 | 403 | 180 | 47 |
| | trap | 3.01e-03 | 1.02e-03 | 3 | 1886 | 601 | 40 |
| | cheb | 3.92e-08 | 7.81e-09 | 9 | 158 | 27 | 108 |

Reading the table:

- **Against PSS/E**, the three integrators give the same error: the
  remaining difference comes from the model or from the reference, not
  from the integrator.
- **Against the exact reference** (IEEE 9 against RK4 with h = 1e-4),
  Chebyshev reaches 4e-8, BDF 6e-5 with rtol = 1e-6 and the trapezoidal
  rule 3e-3 with h = 5 ms.

Acceptance criteria of the tests:

- PSS/E: those of PowerSimulationsDynamics.jl, i.e. 2e-3 rad for OMIB
  and 1e-2 p.u. for V and Efd. For GENROU 5e-3 rad is used.
- Kundur: that of TOPS, mean error of δ < 0.02 rad.
- IEEE 9: 5e-3 rad.

**Kundur in context.** TOPS, which publishes the reference, obtains a
maximum error of 5.26e-2 rad and a mean error of 1.30e-2 rad against
PowerFactory. Those numbers are from its own model, run here with RK45
with `max_step = 5 ms`. gtopt-dynamics obtains 5.35e-2 and 1.53e-2 rad,
and the maximum difference between gtopt-dynamics and TOPS at G1 is
6e-3 rad. The remaining gap to PowerFactory is a modeling gap, not an
integration one: the three integrators agree with each other.

## 2b. Consistent dense output

The interpolant of each integrator controls the error of the
differential unknowns, but between steps it leaves a residual in the
algebraic equations (the network current balance). By default
(`SimulationOptions::consistent_output`, CLI `--consistent-output`)
each output sample is projected onto phi_alg = 0 with the differential
variables fixed (`AlgebraicProjector`: simplified Newton with the
reinitialization matrix, factorized once and refactorized only if the
iteration stalls). Kundur, 0–3 s, rtol 1e-6, max |phi_alg| over the
samples (test `Dense output satisfies the algebraic constraints`):

| Solver | without projection (p.u.) | with projection (p.u.) |
|---|---|---|
| BDF | 4.7e-07 | 7.5e-11 |
| trapezoidal | 5.6e-03 | 7.0e-11 |
| Chebyshev | 5.5e-09 | 1.0e-10 |

With rtol 1e-4 the residual without projection reaches ~1e-2 p.u. The
projection costs ~1 Newton iteration per sample (Kundur 10 s, output
every 10 ms: 900 iterations, 2 factorizations, about 5 ms);
`--consistent-output 0` gives the previous output.

`--output-projection-tol X` (`SimulationOptions::output_projection_tol`,
default 1e-10 p.u.) ends the projection of a sample.  With 1e-6 a national case
needs half the projection's Newton iterations (4 241 → 2 101) and a third
of its factorizations (116 → 38), and |V| changes by at most 1.1e-6 p.u.,
far below the integration error at the default rtol.  The trajectory
itself does not change.  `project_samples = false` skips the projection
when nobody reads an algebraic unknown; the outcome of the run, a voltage
collapse included, is the same (`test_engine_collapse.cpp`).

## 3. A versus B and convergence (Kundur, 0–5 s)

The reference is BDF with rtol = 1e-8, atol = 1e-10 and h_max = 10 ms.
The table gives the maximum error of δ1 on the 5 ms grid;
RelWithDebInfo build.

| Study | Setting | Max. error δ1 (rad) | wall ms | Newton | steps/windows |
|---|---|---|---|---|---|
| BDF | rtol 1e-3 | 1.46e-03 | 4 | 606 | 307 |
| BDF | rtol 1e-4 | 5.14e-04 | 5 | 760 | 380 |
| BDF | rtol 1e-5 | 6.59e-05 | 6 | 977 | 491 |
| BDF | rtol 1e-6 | 3.32e-06 | 8 | 1205 | 640 |
| trapezoidal | h 10 ms | 1.57e-02 | 13 | 3330 | 518 |
| trapezoidal | h 5 ms | 7.40e-03 (÷2.1) | 19 | 5326 | 1019 |
| trapezoidal | h 2.5 ms | 2.86e-03 (÷2.6) | 27 | 8080 | 2011 |
| trapezoidal | h 1.25 ms | 1.22e-03 (÷2.3) | 43 | 14177 | 4017 |
| Chebyshev, fixed H = 100 ms | N = 4 | 8.31e-04 | 21 | 499 | 70 |
| | N = 6 | 2.46e-05 | 36 | 496 | 70 |
| | N = 8 | 3.91e-07 | 55 | 505 | 71 |
| | N = 10 | 3.97e-08 | 79 | 532 | 74 |
| | N = 12 | 4.25e-08 (reference floor) | 106 | 494 | 70 |
| adaptive Chebyshev | rtol 1e-6 | 3.61e-08 | 38 | 451 | 85 |

Notes:

- **BDF.** The global error follows the tolerance: one order of
  magnitude less for each decade of rtol between 1e-4 and 1e-6.
- **Trapezoidal.** Halving h reduces the error by a factor between 2.1
  and 2.6, not 4: the nominal order 2 degrades to order 1. The causes
  are:
  - the two implicit Euler steps that follow each discontinuity;
  - the ~25 mode changes of the limiters (PSS ±0.03, AVR ceiling),
    which the fixed step steps across every time.

  This is the known behavior of fixed-step simulators.
- **Chebyshev.** Convergence in the degree is geometric: the error is
  divided by 30–60 each time N increases by 2, down to the reference
  floor (4e-8). This is the spectral convergence expected on smooth
  windows; events only cut windows.
- **Chebyshev error estimator.** It is conservative: with rtol = 1e-4
  it delivers 1.6e-7.
- **Damping after events.** A first version had two implicit Euler
  steps of 1 ms after each event, which set an error floor of
  8.8e-4 rad. The reinitialization is now consistent, so those steps
  were removed; the option `cheb_post_event_be_steps` is still
  available.

## 4. Order and cost of solver B versus A

- **Order.** At the end of the window it is N + 1 if N is odd and
  N + 2 if N is even. On a smooth window the error decays geometrically
  with N, which is confirmed in §3.
- **Decoupled solve (Schur, default).** The simplified Newton matrix of
  the window is I⊗J + (2/H)·D⊗M, with D (N×N) the interior part of the
  differentiation matrix. As in RADAU5 (Hairer and Wanner, *Solving
  ODEs II*, §IV.8) it is decoupled with a similarity transformation of
  D. The **real Schur form** D = Q T Qᵀ was chosen rather than the
  diagonalization D = V Λ V⁻¹, because V becomes ill-conditioned:

  | N | 2 | 4 | 6 | 8 | 10 | 12 | 14 | 16 |
  |---|---|---|---|---|---|---|---|---|
  | cond₁(V), eigenvectors | 4.5 | 23 | 1.3e2 | 7.3e2 | 4.0e3 | 2.2e4 | 1.2e5 | 6.7e5 |
  | cond(Q), Schur | 1 | 1 | 1 | 1 | 1 | 1 | 1 | 1 |
  | 2×2 blocks (complex pairs) | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 |

  cond(V) grows ~2.3 times per degree: at N = 16 it would lose almost 6
  digits in the transformation. Q is orthogonal, so nothing is lost at
  any N; the price is that T is quasi-upper-triangular and the solution
  is a block back substitution (O(N²·n) dense flops, negligible
  compared with the LU). Each 1×1 block is J + (2/H)·t_kk·M (the
  pattern of the BDF matrix) and each complex pair, standardized with
  equal diagonal, is the real 2n×2n system with the two copies of each
  unknown interleaved. Each pattern is analysed **once**
  (`SymbolicCache` shared across degrees) and refactorized when H or J
  change. Radau IIA (s = 3–5) was not needed: with Schur, Chebyshev
  collocation has no conditioning problem. The coupled path is still
  available (`--cheb-linear coupled`); the two trajectories agree to
  1e-9 rad (test `Schur and coupled Chebyshev windows give the same
  trajectory`).
- **Work versus precision.** Maximum error of δ against BDF with
  rtol = 1e-10, atol = 1e-12, h_max = 5 ms (Kundur: δ1 over 0–5 s;
  IEEE 9: δ2 over 0–3 s), atol = rtol·1e-2, gtopt-lu:

  | Case | Solver | rtol | Max. error (rad) | wall ms | Newton | steps | LU |
  |---|---|---|---|---|---|---|---|
  | Kundur | BDF | 1e-3 | 1.46e-03 | 4.9 | 606 | 307 | 194 |
  | | | 1e-4 | 5.14e-04 | 6.1 | 760 | 380 | 235 |
  | | | 1e-6 | 3.30e-06 | 8.8 | 1205 | 640 | 359 |
  | | | 1e-8 | 6.75e-08 | 13.5 | 1972 | 1040 | 499 |
  | | coupled Chebyshev | 1e-3 | 1.48e-05 | 55.4 | 307 | 79 | 93 |
  | | | 1e-4 | 5.15e-07 | 67.1 | 355 | 76 | 98 |
  | | | 1e-6 | 1.02e-08 | 84.9 | 451 | 85 | 97 |
  | | | 1e-8 | 1.79e-09 | 119.1 | 534 | 85 | 108 |
  | | Schur Chebyshev | 1e-3 | 1.48e-05 | 22.6 | 307 | 79 | 250 |
  | | | 1e-4 | 5.15e-07 | 30.5 | 355 | 76 | 278 |
  | | | 1e-6 | 1.02e-08 | 36.8 | 451 | 85 | 309 |
  | | | 1e-8 | 1.79e-09 | 57.5 | 534 | 85 | 353 |
  | IEEE 9 | BDF | 1e-3 | 8.73e-03 | 0.7 | 185 | 87 | 33 |
  | | | 1e-4 | 2.70e-03 | 0.8 | 238 | 107 | 37 |
  | | | 1e-6 | 4.89e-05 | 1.2 | 403 | 180 | 47 |
  | | | 1e-8 | 5.01e-07 | 2.1 | 762 | 325 | 56 |
  | | coupled Chebyshev | 1e-3 | 1.55e-04 | 6.8 | 134 | 24 | 42 |
  | | | 1e-4 | 2.65e-05 | 8.0 | 123 | 24 | 32 |
  | | | 1e-6 | 1.99e-08 | 13.1 | 158 | 27 | 35 |
  | | | 1e-8 | 9.80e-09 | 24.4 | 240 | 27 | 53 |
  | | Schur Chebyshev | 1e-3 | 1.55e-04 | 4.5 | 134 | 24 | 91 |
  | | | 1e-4 | 2.65e-05 | 5.2 | 123 | 24 | 88 |
  | | | 1e-6 | 1.99e-08 | 8.1 | 158 | 27 | 108 |
  | | | 1e-8 | 9.80e-09 | 16.7 | 240 | 27 | 155 |

  (test `Work-precision: BDF vs coupled and Schur Chebyshev`).
- **At equal high accuracy (~1e-8–7e-8 rad on Kundur):**
  - BDF needs rtol ≈ 1e-8: 13.5 ms and 6.75e-8 rad, 1040 steps;
  - Schur Chebyshev with rtol 1e-6: 36.8 ms and 1.02e-8 rad, 85 windows
    (before, with the coupled window on KLU: 56 ms).

  Chebyshev uses 4 times fewer Newton iterations and 12 times fewer
  steps, and ends up at 2.7 times the BDF time (before 4.7). With the
  decoupled solve each window costs ⌈N/2⌉ factorizations of BDF size
  (n or 2n) instead of one of size N·n with dense N×N blocks: 2.3 times
  less time than the coupled window for the same trajectory.
- **What remains.** With the LU now cheap, the profile of a Kundur run
  (10 s, rtol 1e-4) is: gtopt-lu factorizations 18 %, gtopt-lu solves
  6 %, Schur substitution 5 %, Chebyshev coefficients and Clenshaw 5 %
  (with the cosine table; before 8 %), and the rest in the evaluation
  of the models. Almost every window is refactorized: H changes in
  every window (the matrix depends on 2/H, which is why the comparison
  of H is exact by default), and in addition each root or event
  restarts the window and J is refreshed when Newton stalls. Two reuse
  policies were left as options switched off:
  - `--cheb-refactor-tol X` reuses the factorization while
    |H_f/H − 1| <= X. With X = 0.1–0.5 it saves at most 5 % of the
    factorizations on Kundur, and with X = 0.2 at rtol 1e-4 it changed
    the order of two limiter switchings (error 7.5e-2 rad instead of
    9e-7): it does not pay off;
  - freezing H for small growths (RADAU5, `--cheb-h-freeze 1.2`) saved
    no factorizations on Kundur and on OMIB it prevented the window from
    growing (5 times more windows). The ⌈N/2⌉
  factorizations are independent and could be distributed over gtopt's
  `WorkPool`; with n = 82 each one takes microseconds and does not
  outweigh the dispatch cost, so it was not parallelized.
- **On small, smooth cases** (OMIB, GENROU, 3 buses), Chebyshev ends up
  at 1.3–3 times the BDF time, with 2–6 times fewer iterations.
- **When B is the better choice:**
  - when high precision is needed;
  - when spectral dense output and very precise event roots are
    required;
  - as a verification reference (IEEE 9: 4e-8 versus 6e-5 for BDF with
    rtol = 1e-6);
  - to parallelize in time: the N evaluations per node and the block
    decomposition are independent (future work).
- **When A is the better choice:** for production with frequent events
  and engineering tolerances (1e-3 to 1e-4), BDF is the right
  integrator.

## 5. LU backends

gtopt's **gtopt-lu** is the reference and the default everywhere
(BDF, trapezoidal, Chebyshev windows and reinitialization). KLU, Eigen
and SuperLU run **only if requested** (`--lu klu|eigen|superlu`,
`DaeOptions::linear_solver`); `auto` is gtopt-lu. There is no fallback
to another backend: a static-order failure is re-pivoted by gtopt-lu
itself with threshold pivoting (`--lu-threshold-fallback`, default on,
growth trigger 1e4), and only a matrix that fails that too ends the run
with an error that names `--lu`. The same case is run with every backend (test
`Kundur fault clearing on every LU backend`). Kundur, 10 s,
rtol = 1e-4, wall-clock time (minimum of 9 runs):

| LU | BDF | Schur Chebyshev (default) | coupled Chebyshev |
|---|---|---|---|
| gtopt-lu | 7 ms | **38 ms** | 78 ms |
| KLU | 8 ms | 37 ms | 53 ms |
| Eigen SparseLU | 17 ms | 93 ms | 173 ms |
| before: gtopt-lu | 6 ms | — | 914 ms (1 081 ms re-measured) |

Notes:

- **Why gtopt-lu took 914 ms.** It was not a lack of pivoting in the
  LU, it was the usage: the coupled window was ordered by node
  (j·n + p). In that order the diagonal carries D_jj, which is zero at
  the central node for every even N, and the D⊗M block causes fill-in
  between all nodes. The profile (perf) showed 80 % in
  `builtin_factor` (massive fill-in, zero pivot at the end) plus the
  silent rescue of every window with KLU. Fixes:
  - **ordering by unknown with the nodes reversed** (end of the window
    first) for the coupled window: the D block of each differential
    unknown becomes contiguous and, reversed, has no vanishing pivots
    (min |pivot| / max |D| ≥ 0.05 up to N = 16, against 1e-16 in the
    node ordering with even N). `--cheb-node-major 1` returns to the
    previous ordering, which with gtopt-lu fails with an explicit error;
  - the **decoupled Schur solve** (§4), with systems of BDF size in the
    problem's ordering;
  - a `SymbolicCache` so the analysis is not repeated per degree.
- **Reinitialization.** The consistent reinitialization matrix
  (identity in the differential rows) is factorized with gtopt-lu in
  the problem's ordering. Only when KLU is explicitly requested, and KLU
  declares it singular (its block triangular form is fixed in
  `analyze` and sees a numerically null transversal even though
  cond = 78), that single matrix goes to gtopt-lu and the next step
  returns to KLU.
- **gtopt needed no changes**: the gtopt-lu factorizes all
  gtopt-dynamics matrices in the right ordering, so no partial pivoting
  was added to `sparse_lu`.

## 6. How to reproduce

```bash
# gtopt: the gtopt.lock commit (fetched), or -DGTOPT_SOURCE_DIR=<checkout
# at that commit>
cmake -S all -B build-rel -G Ninja -DCMAKE_BUILD_TYPE=RelWithDebInfo
cmake --build build-rel -j4 --target gtopt_stabilityTests gtopt_stabilityStandalone
ulimit -c unlimited
build-rel/test/gtopt_stabilityTests            # imprime las tablas
build-rel/standalone/gtopt_dyn --case cases/kundur_k2a/k2a.json \
  --dyn cases/kundur_k2a/k2a.dyn.json --solver cheb --out k2a.csv
```
