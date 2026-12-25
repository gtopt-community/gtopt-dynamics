# The gtopt-dynamics Stability Oracle

*Embedding RMS simulation in energy-system optimization.*
Product paper — December 2026 (revised for gtopt 1.5.0 and gtopt-lu 0.2.0).
Status annotations are explicit: **[shipped]** is on the repository's
main branch today; **[in development]** is
designed and scheduled but not merged; **[planned]** is specified, not
scheduled.

---

## 1. Introduction and vision: coherence as a principle

GTOpt was built around one idea: **one consistent model, from minutes to
decades** — the same elements and the same formulation of the energy
system carry a dispatch, an SDDP policy and a 30-year expansion plan, so
results stay consistent across time scales. This paper extends that idea
to the last scale that today lives outside the optimizer: **electromechanical
dynamics**.

The situation it addresses is familiar to every planning engineer. The
expansion study and the stability study start from the same grid, and
then each keeps its own copy: different file formats, different base
conventions, different repairs, different slack buses, a dispatch that
the stability run quietly re-balances. By the time the expansion plan is
"checked" against stability, the two networks have diverged, and the
check certifies a system that is not the one the optimizer chose. The
divergence is silent — nothing in either tool complains.

gtopt-dynamics removes the second copy. It is the RMS (phasor)
time-domain simulator of the gtopt ecosystem — the component that plays,
in this ecosystem, the role DIgSILENT PowerFactory, NEPLAN or PSS®E play
in a classical workflow — and it consumes **the same case files as the
optimizer**, merged by `uid` under the same rules. Economic signals flow
one way (the optimizer's operating point is the simulator's initial
condition), dynamic constraints flow the other (violated stability
margins return to the optimization as rows and cuts), and a set of
coherence validators and fingerprints makes any remaining divergence a
*declared, named error* instead of a silent assumption.

The engine is the same in both directions. That is the point of this
paper: one simulator, two roles.

## 2. The two roles

**Role 1 — standalone analyzer [shipped].** The `gtopt_dyn` binary is a
complete RMS study tool: it reads a case (a `*.json` network plus its
`*.dyn.json` dynamic side-car, or a gtopt planning case plus an emitted
operating point), runs the initialization AC power flow, integrates the
DAE through events, and writes trajectories (CSV/Parquet), a run report
and frequency metrics — nadir, RoCoF, quasi-steady-state deviation —
with verdicts against selectable criteria. This is the DIgSILENT /
NEPLAN / PSS®E / ANDES role: case in, trajectories and metrics out.

**Role 2 — oracle plugin [shipped; its gtopt consumer planned].** The
same engine is wrapped as `libgtopt_oracle_stability.so`, a run-time plugin implementing the C
operations table `gtopt_oracle_ops` of the oracle ABI published by
gtopt. In this role the engine answers a different question, many times
per optimization run and in milliseconds: *"given this operating point
and this list of contingencies, which dynamic criteria are violated, by
what signed margin, and how does each margin move if generator p
changes?"* No trajectory is written; the result is margins and
gradients, sized for living inside a MIP callback.

Both roles run the identical numerical core: the initialization power
flow is gtopt's own `acpf::solve` (Newton on gtopt's sparse LU, the
[gtopt-lu](https://github.com/gtopt-community/gtopt-lu) library, 0.2.0
with gtopt 1.5.0), the DAE
is assembled and integrated by the same code, and the same event system
drives switching, limiter mode changes and protection operation. A
result reproducible in the standalone program is, bit for bit, what the
oracle reports inside the optimization.

## 3. Master–slave decomposition

### 3.1 The loop

GTOpt is the **master**: it owns the planning and operation problem
— investment plus operation LP, SDDP for the long term, the PCP MIP for
operation — and it decides *what operating points to ask about*.
gtopt-dynamics is the **slave**: an RMS evaluator that, given an
operating point and a contingency list, simulates and returns signed
margins and sensitivities. One evaluation is indexed by
(scenario, stage, block, contingency): exactly the coordinates of the
master's operation problem.

```
            ┌─────────────────────────── MASTER ────────────────────────────┐
            │ gtopt:  investment + operation LP                             │
            │ SDDP (long-term policy)  ·  PCP MIP (operation)               │
            │ ac_check operating-point emit  ·  coherence V1–V7             │
            └──────┬──────────────────────────────────────────▲─────────────┘
                   │ set_generators / set_demands /           │ OracleResult:
                   │ set_branch_status (x̂: P, Q,             │ margins < 0,
                   │ status, vset, taps)                      │ uid, t, ∂m/∂p,
                   │ + contingency list                       │ shed MW
                   ▼                                          │
            ┌─────────────────────────── SLAVE ─────────────────────────────┐
            │ libgtopt_oracle_stability.so   (gtopt-dynamics engine)        │
            │                                                               │
            │ per contingency:  acpf::solve → steady-state init →           │
            │ DAE integration (BDF | trapezoid | Chebyshev) →               │
            │ angle spread · nadir · RoCoF · voltage · CCT                  │
            │ signed margins  (+ met / − violated)  + ∂/∂p gradients        │
            └───────────────────────────────────────────────────────────────┘
```

Formally, at iteration k the master holds a candidate operating point
x̂ for block b — generator P/Q and in-service status, demands, branch
states and taps. The oracle evaluates the contingency set C at x̂ and
returns, for each criterion, the worst signed margin m(x̂) (positive:
met) and, optionally, the gradients ∂m/∂p_g of each violated margin with
respect to each generator's active power. The master installs one of
three row types: a **monotone requirement** — the `ac_check_calibrate`
pattern the planner already uses for reactive reserve and fault level:
raise an inertia requirement, tighten a security limit, and *never lower
it again* within the run; a **local sensitivity cut** — m(x̂) +
∇m·(x − x̂) ≥ 0, guarded by a trust region |x − x̂| ≤ Δ and verified by
re-simulation next iteration (a local cut is not globally valid, and the
loop says so); or a **combinatorial no-good** — a linear constraint over
the status binaries that removes a commitment pattern found unstable for
a contingency.

The master re-optimizes with the new rows; the loop repeats. Rows are
never removed; monotone requirements only increase. Termination is
guaranteed in a finite number of steps: the loop stops when an iteration
finds no new violated margin (the last solution is dynamically
certified) or when the iteration budget `stab_max_iterations` is spent —
in which case the gap, cost-with-cuts minus cost-without, is reported
per block so the planner sees exactly what the stability constraints
cost.

### 3.2 Where the loop runs — and where it must not

The full oracle loop runs at the **operation level, around the PCP MIP
forward passes**: unit commitment and dispatch are where the operating
point is decided block by block, where the contingency set is
meaningful, and where a violated margin can still be repaired by
redispatch, commitment change or a monotone requirement. This is the
level at which the `ac_check_calibrate` iteration pattern — cheap
evaluation, monotone tightening, re-solve — already exists in gtopt.

It does **not** run inside the long-term SDDP. SDDP's cuts must be
*valid* everywhere (supporting hyperplanes of a convex value function),
and a margin that comes from a time-domain simulation is a local,
non-smooth object — a nadir is a minimum over a trajectory, a critical
clearing time is a threshold. Simulation-based rows inside SDDP would
silently corrupt the policy. The long-term model keeps **aggregated
filters** instead, expressed with elements gtopt already has and fed by
the same dynamic data library: minimum inertia per zone (`InertiaZone`),
primary-reserve requirements coupled to inertia (`ReserveZone` with
`inertia_coef`), fault-level and short-circuit-ratio requirements
(`fault_level_req`, `scr_min`), and minimum synchronous units as user
constraints. The expensive physics is compressed, once, into the
coefficients of those filters; the full oracle checks the result where
checking is affordable.

For the same reason, the design rejects simultaneous approaches on
principle: discretizing the DAE inside the NLP (the TSC-OPF literature's
"exact" route) is research-scale, not product-scale. The planned path is
the classical one — SIME-style single-machine-equivalent margins first,
sensitivity cuts second — with the simulator, not a surrogate, as the
source of every number.

### 3.3 What comes back: an example

A PCP block schedules 1,850 MW of thermal generation in a zone whose
inertia the filter passed, but the contingency "loss of the largest
unit" at that point gives nadir = 48.62 Hz against a 48.8 Hz criterion
(margin −0.18 Hz), with ∂nadir/∂p strongest (−0.9 Hz/p.u.) on the two
machines with the fastest governors. The master installs a local cut on
those units' P, a monotone inertia-requirement raise for the zone, and
re-solves; the next iteration's simulation confirms the margin (now
+0.04 Hz) and the loop closes. The planner sees, in the run manifest,
both the constraint and its price.

## 4. The oracle interface

### 4.1 The C operations table

The contract between master and slave is a plain C table —
`gtopt_oracle_ops`, oracle ABI 2 — owned by gtopt (the host defines the ABI,
as it does for the sparse-LU and NLP plugin tables) and implemented by
the plugin behind one entry point:

```c
extern "C" const gtopt_oracle_ops* gtopt_oracle_stability_v1(void);
```

The table, after its own `struct_size` and `abi`: `version` · `create` · `destroy` · `workspace_bytes` · `lookup` ·
`set_generators` · `set_demands` · `set_bus_voltages` ·
`set_branch_status` · `set_gradient_generators` · `initialize` ·
`solve` · `snapshot` · `restore`. The call order is a state machine:
`create` → setters → `initialize` → `solve` (any number of times,
each with its own contingency list and solve options) → `destroy`.
A setter invalidates the point until the next `initialize`;
`snapshot`/`restore` give the master a cheap way to explore neighboring
commitment patterns without rebuilding the environment.

The header is `include/gtopt/oracle_plugin.h` in the gtopt repository
(ABI 2, shipped with gtopt 1.5.0 together with the plugin loader
`load_oracle_plugin`); this paper follows that document, which is
normative.

### 4.2 ABI stability

The boundary is designed to survive different build paces and different
C++ runtimes on the two sides:

- every options struct carries `abi` and `struct_size`, so a newer host
  can call an older plugin and vice versa; a mismatch is a status code,
  never a crash (`GTOPT_ORACLE_E_ABI`);
- the operations table itself leads with `struct_size` (ABI 2): the host
  refuses a table too small for the entry it is about to call, so an
  ABI 1 plugin is refused, never called through garbage pointers;
- every input count (files, events, contingencies, uids) is checked
  against `GTOPT_ORACLE_MAX_INPUT_ENTRIES` before the caller's arrays
  are walked: a hostile case fails with `GTOPT_ORACLE_E_INPUT`, never
  with an out-of-memory crash;
- no entry point throws — failures are `gtopt_oracle_status` codes plus
  a NUL-terminated message in the caller's buffer;
- the plugin never frees host memory nor hands out its own: result and
  gradient arrays are caller-owned;
- one env is used by one thread at a time; distinct envs run
  concurrently, so the master can evaluate blocks and contingencies in
  parallel across plugin instances;
- units are fixed in the ABI: powers in p.u. of the case's `s_base`,
  times in seconds, every margin in its criterion's unit.

### 4.3 Files by content, merged by uid

`create` takes a file set and splits it **by content, not by name**:
the first `n_network_files` files are the network, the rest are dynamic
data; each set is merged by `uid` under gtopt's multi-file merge rules
(a repeated `uid` is a fatal error naming both files). A `models.json`
declares itself with a `"format"` field and its own schema, so new
model libraries arrive as data files beside the case, not as code
releases (§5). The same file set, byte for byte, is what `gtopt_dyn`
reads in the standalone role — one truth, two doors.

### 4.4 Margins with signatures, gradients with meaning

`OracleResult` is not a boolean. Each criterion returns a **signed
margin** — angle spread [rad], nadir [Hz], RoCoF [Hz/s] over a window,
voltage [p.u.] with a recovery-time allowance, and critical clearing
time (CCT minus the fault's clearing time [s], by bisection on the
fault-clearing events) — and each margin carries the **signature** of
what set it: the machine, bus or island `uid`s and the time `t`.
"The nadir margin is −0.18 Hz, set by the loss of unit 1964 at t = 1.7 s"
is the level of answer a planner can act on; "unstable" is not.

With `gradients` enabled, the oracle fills caller-owned arrays with
∂margin/∂p for the generators registered via `set_gradient_generators` —
finite-difference perturbations, in [margin unit / p.u.], with rebind so
the rebuilt DAE stays bit-identical — plus ∂margin/∂status (margin with
the unit out minus in service), which prices the *commitment* decision
directly. Early stopping (loss of synchronism, frequency band, damping
window) is guaranteed never to change the verdict nor the margins. The
result also reports what the evaluation cost — steps, Newton iterations,
factorizations, peak numeric memory — and how much defense the case
needed: shed and tripped MW. A master that pays per oracle call can
budget; a researcher can reproduce.

### 4.5 Options that matter

`OracleOptions` fixes the semantics of the evaluation: whether a new
point rebinds the built DAE or rebuilds it (bit-identical either way);
how each point starts its load flow — from the case's own reference
(order-independent), cold, or from the previous point (order-dependent,
faster inside a MIP neighborhood search); and whether the case's own
events run inside every contingency or only the contingency's. The
defaults are the reference, order-independent path: inside an optimizer,
the reproducible default must also be the safe one.

## 5. The model layer: models as data

### 5.1 Block graphs, not releases

Every dynamic model in the library — synchronous machines (GENCLS,
GENROU, GENSAL, sixth-order), exciters (SEXS, IEEET1, ESAC7B, ESST4B),
turbine–governors (TGOV1, TGOV5, IEEEG1, HYGOV, GGOV1, PIDGOV),
stabilizers (STAB1, IEEEST, PSS1A, PSS2A), loads (ZIP, exponential,
motors) and the WECC IBR family (REGC/REEC/REPC) — is a **directed
block graph**: standard kernels (`Lag`, `LeadLag`, `Washout`, non-windup
lags and PIs, rate limiters, clamps, algebraic functions, saturation)
wired by edges, parameters named exactly as the side-car schema names
them. The vocabulary follows IEEE Std 421.5-2016 for excitation systems
and the PSS®E model library and WECC guides for governors and IBR, so a
data sheet or an Infotécnica parameter table maps one-to-one onto the
declaration. The consequence: **a model the library does not have yet is
a JSON file, not a release.** A vendor model or a researcher's
controller ships as `models.json` next to the case, is validated by the
same graph checker that validates the compiled tables (schema, closed
vocabularies, hard caps on blocks and signals per model, no shadowing of
a library name), and compiles to the same internal graph the built-in
models produce.

### 5.2 Derived models and layout [shipped]

Two extensions complete the format (`docs/models-json.md`):
**derived models** — a declaration that names a base model and
overrides selected parameters, so a fleet of units sharing a structure
is one graph plus a table of deltas, and the base fix propagates
automatically; and **layout** — iconography and drawing hints per block
and port, so the same declaration that the engine executes is also the
diagram a reviewer reads, rendered automatically (`draw_models`, SVG).
Model **instances** compose a model from others. The loader
(`ModelLoader`: schema check → graph validation → compile → cache)
produces a graph bit-identical to the compiled tables; the oracle
already instantiates `models.json` models by generator uid, while the
standalone build still takes its models from the compiled library and
the case side-car (§7, item 1).

### 5.3 An OpenIPSL-style library, with a different center of gravity

The design goal is an open, inspectable model library in the spirit of
OpenIPSL — equations you can read, cases you can rerun — but centered on
the optimizer's needs: every model initializes from the same AC power
flow the optimizer uses (steady-state initialization with residuals
below 1e-13, verified per model), every parameter has a declared unit
and base, and every model that can be validated against a commercial
reference is (`cases/openipsl_*`, `cases/psd_*`, `cases/andes_*`).

## 6. Trust and verification

### 6.1 Multi-platform validation

The engine is validated where the industry keeps its reference
trajectories: against PSS®E results (via PowerSimulationsDynamics.jl)
on OMIB, GENROU-with-saturation and governor cases to 6e-5–1e-3 rad;
against PowerFactory RMS on the Kundur two-area system (via TOPS, to
the same precision as the reference); against ANDES and OpenIPSL model
by model; and — the case this repository treats as the ceiling of
seriousness — against the **official dynamic study of the Coordinador
Eléctrico Nacional de Chile**: the TGOV5 of TER Andina U1, parameterized
from the CEN's NTSyCS implementation report (document 126760,
Infotécnica unit 1964), reduced and checked case
(`cases/cen_cta_tgov5`). Three integrators (variable-order BDF,
fixed-step trapezoid, windowed Chebyshev collocation) cross-validate
each other on every case.

### 6.2 Reproducibility

A study is a file set plus a pinned dependency: `gtopt.lock` fixes the
exact gtopt commit the engine builds against; the standalone program
prints a network fingerprint (`--fingerprint`) that the optimizer's
manifest can compare; and every case directory carries its source, its
event list and its exact command. Rerunning a number from a paper is a
command, not a request to the authors.

### 6.3 Audit: coherence validators

The coherence promise is enforced, not asserted. Validators V1–V7
(run-time, on both sides of the boundary) check: **V1 network** — every
active AC branch has the same (r, x, b, tap, shift) in physical units on
both sides (1e-9 relative), repairs only as declared; **V2 topology** —
same buses, branches, islands, and the stability slack is gtopt's
reference of that island; **V3 machines** — machine base and inertia
constant match the planning's rated values, every committed unit has a
model (or an explicit `unmodeled_generator`), no out-of-service unit
simulates; **V4 operating point** — unit P equals the LP solution to
1e-6 MW, DC–AC losses reported; **V5 Q and V** — setpoints and Q limits
consistent in both power flows; **V6 costs** — the stability path never
touches cost data (hash-checked); **V7 schema** — the Python mirror
equals `--dump-schema`. A stability run whose network hash differs from
the one the optimizer registered for that block **refuses to run**,
unless the operator explicitly allows the mismatch — declared, never
silent.

### 6.4 Security

An optimizer that calls an external engine per block is an attack
surface, and the ABI is drawn accordingly: plugins load race-free and
only from gtopt's own install tree unless the operator opts in; every
input — case files, `models.json`, operating points, contingency lists —
is untrusted, schema-checked, capped (graph size, signal count, string
lengths) and validated *before* any of it reaches the engine; no entry
point throws across the boundary; and the SHM backend (§7) will put an
address-space wall between the master and any crash the slave can
produce.

## 7. Roadmap

The honest order of construction:

1. **Loader → build wiring [in development].** The oracle already
   builds its machines from `models.json` by generator uid; next, the
   loader of §5 merges into the general DAE factory: runtime model declarations become
   first-class citizens of `Simulation::build`, and the compiled library
   shrinks to the validated core.
2. **The gtopt consumer [planned].** The gtopt side of the ABI ships
   with gtopt 1.5.0 (the `oracle_plugin.h` header, ABI 2, and the
   oracle plugin-loader kind), and so does the operating-point emit
   (`model_options.ac_check_emit_operating_points`, block operating
   points written by `ac_check`); the consumer option that queries the
   oracle per block — the master–slave loop of §3.2 around the PCP — is
   the integration milestone and is not in 1.5.0. Until it lands, the standalone program already reads a
   planning case and its emitted operating point directly
   (`--gtopt-case … --operating-point … --block s,t,b`).
3. **Next ABI revision [planned].** (ABI 2 went to the table's
   `struct_size` and the input caps of §4.2.) Per-contingency margin detail in the result
   (today the result carries the worst margin per criterion plus its
   signature), and a cancellation channel so a MIP stop or a timeout
   aborts a batch of evaluations cleanly.
4. **Shared-memory backend [planned].** The oracle behind a SHM
   transport instead of in-process calls: a crash in the simulator
   becomes a failed evaluation the master can retry or refuse, never a
   lost optimization — the same isolation argument that justifies the
   plugin architecture, one level up.
5. **Applications [planned].** The coherence loop is the enabler for
   work that today is manual: EDAC/UFLS stage design (choose thresholds,
   delays and shed fractions that minimize expected unserved energy
   subject to a nadir criterion — the oracle returns the nadir and its
   sensitivity to each stage), security-constrained commitment with
   dynamic margins, and — as power markets move from audited costs to
   bids — market clearing that already prices the stability constraints
   it must live with. The Chilean ECF context (generic mandatory models
   per the NTSyCS) is the first deployment; the pattern is not
   Chile-specific.

## 8. References and citation

The engine and this paper build on: P. Kundur, *Power System Stability
and Control* (McGraw-Hill, 1994); IEEE PES, *Dynamic Models for
Turbine-Governors in Power System Studies*, PES-TR1 (2013); IEEE Std
421.5-2016; J. D. Lara et al., *PowerSimulationsDynamics.jl*,
arXiv:2308.02921; TOPS ([github.com/hallvar-h/TOPS](https://github.com/hallvar-h/TOPS),
MIT); H. Cui et al., ANDES, *IEEE Trans. Power Systems* 36(2), 2021,
doi:10.1109/TPWRS.2020.3017019; L. Vanfretti et al., iPSL,
*SoftwareX* 5, 2016, doi:10.1016/j.softx.2016.05.001; and the CEN's
NTSyCS dynamic-study data (doc. 126760,
[Infotécnica](https://api-infotecnica.coordinador.cl/v1/unidades-generadoras/1964/)).
The full list is in [`PUBLICATIONS.md`](../PUBLICATIONS.md).

To cite this paper and the software:

M. Matus, *gtopt-dynamics: Open-Source RMS/Transient Simulation for
Power-System Planning and Operation*, 2026.
[github.com/gtopt-community/gtopt-dynamics](https://github.com/gtopt-community/gtopt-dynamics)
— Zenodo archive, DOI pending.

Companion documents: the engine design ([`stability-env.md`](stability-env.md)),
the ABI (`gtopt_oracle_ops` in the gtopt repository,
`include/gtopt/oracle_plugin.h`), the model
declarations ([`model-blocks.md`](model-blocks.md)) and the validation
record ([`dae-validation.md`](dae-validation.md)).
