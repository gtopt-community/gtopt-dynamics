English | [Español](state-of-the-art.es.md)

# gtopt-dynamics — State of the art and recommendation

> Research document (November 2026). Goal: define how to build
> **gtopt-dynamics**, a set of electrical analysis tools for Chile's SEN
> that ranges from AC power flow and the classic indicators (IEC 60909 /
> ANSI short circuit, N-1, PV/QV voltage stability, small-signal) to an
> **RMS (phasor) time-domain dynamic simulator** comparable to DIgSILENT
> PowerFactory RMS, NEPLAN or PSS/E, with EMT as a possible future
> extension.
>
> Convention: statements that could not be confirmed against a primary
> source during this review are marked **(not verified)**. Versions and
> dates correspond to what was observed in November 2026.

**Design constraint from the project owner** (guides all of section 5):

> *Integrate, complement and improve what is available; but whatever has
> to be implemented, implement it directly in C++ following the structure
> and the philosophy of the gtopt data model.*

---

## Contents

1. [Tool landscape](#1-tool-landscape)
2. [Mathematical and numerical core of an RMS simulator](#2-mathematical-and-numerical-core-of-an-rms-simulator)
3. [Model and data sources for Chile](#3-model-and-data-sources-for-chile)
4. [Validation benchmarks](#4-validation-benchmarks)
5. [Recommendation for gtopt-dynamics](#5-recommendation-for-gtopt-dynamics)
6. [References](#6-references)

---

## 1. Tool landscape

### 1.1 Summary table (open source)

| Tool | License | Language | Scope | RMS dynamics | Maturity / maintenance 2025-26 |
|---|---|---|---|---|---|
| [pandapower](https://github.com/e2nIEE/pandapower) | BSD-3 ([PyPI](https://pypi.org/project/pandapower/)) | Python (numba) | AC PF, OPF, IEC 60909 SC, state estimation, topology | No | Very active; v3.5.6 (Oct-2026) |
| [power-grid-model](https://github.com/PowerGridModel/power-grid-model) | MPL-2.0 | C++ (core) + Python/C API | PF, state estimation, short circuit; distribution focus, massive batch | No | Very active (LF Energy) |
| [PyPSA](https://github.com/PyPSA/pypsa) | MIT | Python | Optimization/planning, simple linear and nonlinear PF | No | Very active |
| [ANDES](https://github.com/CURENT/andes) | **GPL-3.0** | Python (SymPy → numerical code) | PF, TDS, eigenvalues, CPF, SE; reads PSS/E raw/dyr | **Yes** (GENROU, GENCLS, IEEE exciters, TGOV1/IEEEG1/HYGOV, PSS, REGC/REEC/REPC, …) | Active; **v2.0.0 (Mar-2026)** ([PyPI](https://pypi.org/project/andes/)) |
| [PowerSimulationsDynamics.jl](https://github.com/NREL-Sienna/PowerSimulationsDynamics.jl) | BSD-3 | Julia (DifferentialEquations.jl) | RMS, focus on IBR/grid-forming, eigenvalues | Yes | Active (NREL Sienna) |
| [PowerDynamics.jl](https://github.com/JuliaEnergy/PowerDynamics.jl) | MIT (+ MPL-2.0 files derived from Dynawo and BSD-3 from OpenIPSL) | Julia (ModelingToolkit + NetworkDynamics.jl) | RMS, symbolic models | Yes | Rewritten 2024-25, OpPoDyn project (2024-2027) |
| [VeraGrid](https://github.com/SanPen/VeraGrid) (formerly GridCal) | MPL-2.0 | Python | PF, OPF, unbalanced SC, contingencies; "RMS simulation in positive sequence", "EMT in ABC" | Partial (maturity not verified) | Very active (>16,000 commits) |
| [DPsim](https://github.com/sogno-platform/dpsim) | MPL-2.0 | C++ + Python | PF, **dynamic phasor (DP)**, EMT, real time (step ≥ 50 µs) | Yes (DP / SP) | Active (RWTH/SOGNO, LF Energy) |
| [ParaEMT](https://github.com/NREL/ParaEMT_public) | BSD-3 | Python (numba) | Nodal trapezoidal EMT, large scale with IBR | No (EMT) | In development; parallel BBD solver disabled (depended on nxmetis) |
| [OpenModelica](https://openmodelica.org) + [OpenIPSL](https://github.com/OpenIPSL/OpenIPSL) | OSMC-PL/GPL-3 (OMC) (not verified); OpenIPSL BSD-3 | Modelica | Library of phasor models validated against PSS/E and PSAT | Yes | Active (ALSETLab, RPI) |
| [Dynaωo](https://github.com/dynawo/dynawo) | MPL-2.0 | C++ + Modelica | Short- and long-term stability (DynaFlow, DynaWaltz, DynaSwing…) | Yes | Active (RTE, LF Energy); v1.8.0 |
| [PowSyBl](https://www.powsybl.org) + powsybl-dynawo | MPL-2.0 | Java (+ pypowsybl) | IIDM network model, CGMES, PF (OpenLoadFlow), security, integration with Dynawo | Via Dynawo ([docs](https://powsybl.readthedocs.io/projects/pypowsybl/en/latest/user_guide/dynamic.html)) | Very active (RTE and other TSOs) |
| [PSAT](http://faraday1.ucd.ie/psat.html) / Dome | GPL (PSAT); Dome not free (not verified) | MATLAB/Octave; Dome Python/C | PF, CPF, OPF, small-signal, TDS | Yes | PSAT without active development; Dome for academic use (not verified) |
| [MATPOWER](https://matpower.org) / MATDYN | BSD-3 | MATLAB/Octave | Reference PF/OPF; MATDYN: simple TDS | Basic (MATDYN) | MATPOWER active; MATDYN stagnant (not verified) |
| pypower-dynamics | BSD-3 (not verified) | Python | Educational TDS on top of PYPOWER | Basic | Abandoned (not verified) |
| [PowerModels.jl](https://github.com/lanl-ansi/PowerModels.jl) | BSD-3 | Julia/JuMP | OPF formulations (AC, relaxations) | No | Active |
| [GridPACK](https://github.com/GridOPTICS/GridPACK) | BSD-2 | C++ (MPI/PETSc) + Python | PF, **HPC dynamics**, contingencies, SE; EMT in development | Yes | Active (PNNL), v3.x |
| [OpenDSS](https://sourceforge.net/projects/electricdss/) | BSD-3 | Pascal/C++ (DSS C-API) | Three-phase distribution, time series, limited "dynamics" mode | Limited | Active (EPRI) |

### 1.2 Comments per tool

**pandapower.** De facto Python reference for AC power flow
(Newton-Raphson, with optional power-grid-model backend), **IEC 60909 short
circuit** (three-phase, single-phase, two-phase; maximum/minimum, `ip`,
`ith`, contribution of static generation) and state estimation. No
dynamics. BSD license: compatible with any gtopt licensing scheme. It is
the natural candidate to **validate** (or directly use) PF and SC.

**power-grid-model.** C++ core (MPL-2.0, Alliander/LF Energy), very fast in
massive (batch) PF/SE/SC calculation, designed for three-phase
distribution. The short-circuit scope follows IEC 60909 in a simplified
way (not verified in this review). MPL-2.0 is weak file-level copyleft: it
can be linked from proprietary or permissive code as long as modifications
to MPL files are published.

**ANDES (CURENT LTB).** It is the most complete academic reference in
Python: symbolically defined models (SymPy), automatic generation of
numerical code and Jacobians, simultaneous solution of the DAE with
implicit trapezoidal, native reading of PSS/E `.raw`/`.dyr` (every
implemented model automatically becomes available from `.dyr`),
eigenvalues, CPF. Its library includes the **second generation of WECC
generic models** (REGCA1, REECA1, REPCA1 and variants) and standard
machine/exciter/governor models. **GPL-3.0**: code must not be linked into
or derived into gtopt's C++ core; it can be used as an **external
validation oracle** (separate process, trajectory comparison).

**PowerSimulationsDynamics.jl (NREL Sienna).** BSD-3 Julia library with
machine models, grid-following and grid-forming inverters (droop, VSM,
dVOC), algebraic and dynamic network formulations (lines with RL
dynamics), and small-signal analysis. Very good as a **reference for
grid-forming IBR models**, relevant for the SEN (recent studies conclude
that without grid-forming the 2030 SEN does not meet dynamic voltage
recovery; see §3). Permissive license: ideas/equations can be ported
without restriction.

**PowerDynamics.jl.** Rewritten on top of
ModelingToolkit/NetworkDynamics.jl; the current `LICENSE` is MIT, with
MPL-2.0 files derived from Dynawo and BSD-3 from OpenIPSL. Interesting as
an example of **reusing Dynawo/OpenIPSL Modelica models** outside
Modelica.

**VeraGrid (formerly GridCal).** General-purpose tool (MPL-2.0) with GUI,
PF, OPF, unbalanced SC, contingencies, PSS/E, CGMES and PowerFactory
`.dgs` importers (DGS importer not verified in this review). Its README
lists "RMS simulation in positive sequence" and three-phase EMT, but the
maturity and coverage of standard dynamic models **was not verified**.

**DPsim.** C++ (MPL-2.0) with EMT, **dynamic phasor** and static phasor
(SP) domains, oriented to co-simulation and real time (VILLASnode). Useful
as a **C++ architecture** reference (components with `mnaApply*`, MNA
solvers with KLU) and for a future EMT/DP extension.

**ParaEMT (NREL).** EMT in Python/numba, nodal trapezoidal formulation,
Kundur, IEEE 9/39, WECC 179/240 test cases. Interesting for the EMT phase;
the parallel BBD solver is disabled.

**OpenModelica + OpenIPSL.** OpenIPSL is the phasor library best
**documented as validated against PSS/E** (GENROU, GENSAL, ESST1A, IEEET1,
HYGOV, GAST, PSS2A, REGC/REEC/REPC models, etc., replicating PSS/E and
PSAT). BSD-3: its **equations and test cases are reusable** as a reference
specification for implementing in C++.

**Dynaωo (RTE).** Hybrid C++/Modelica suite (MPL-2.0): models are written
in Modelica and compiled to C++; the solver is its own (simplified, fixed
step, implicit Euler) or **SUNDIALS IDA**, with **KLU** (SuiteSparse) for
the linear algebra. RTE uses it for planning and security studies; it is
integrated into PowSyBl (CGMES → IIDM → Dynawo). It is the **closest open
industrial project** to what gtopt-dynamics pursues and, given its MPL-2.0
license, it can be integrated as an external tool or its models studied.

**PowSyBl.** Java ecosystem of European TSOs: IIDM model,
CGMES/UCTE/PSS/E/MATPOWER importers, OpenLoadFlow, security analysis and
dynamic simulation via Dynawo (`pypowsybl.dynamic`). If CGMES with the DY
profile is available, it is the shortest route to an open dynamic
simulation; PowSyBl's support for reading the CGMES DY profile **could not
be verified**.

**GridPACK (PNNL).** BSD-2 C++ on top of PETSc/MPI for HPC dynamics
(massive dynamic contingencies). Reference for **contingency parallelism**
and for reading PSS/E `.raw`/`.dyr` in C++.

**PSAT / Dome, MATPOWER / MATDYN, pypower-dynamics.** Mainly didactic
value and as a source of cases; they are not a basis for an industrial
tool.

**PowerModels.jl, PyPSA.** Optimization; they contribute no dynamics but
do provide AC-OPF formulations useful if gtopt-dynamics incorporates
preventive redispatch (SCOPF) based on dynamic results.

**OpenDSS.** Unbalanced distribution; outside the main scope (SEN
transmission) except for PMGD/distributed generation studies.

### 1.3 Commercial references

| Product | Dynamic formats | Notes |
|---|---|---|
| DIgSILENT PowerFactory | `.pfd` (database), `.dgs` (text), DSL (model language), PSS/E and CGMES export | Official CEN tool for RMS (Procedimiento de Modelación, §5.1.7). RMS solver: implicit trapezoidal with optional adaptive step (not verified in detail). |
| Siemens PSS/E | `.raw` (network), `.dyr` (dynamics), `.seq`, user models `.dll` (FLECS) | De facto standard for dynamic data exchange; the CEN "may require" generic RMS models for PSS/E. |
| GE PSLF | `.epc`, `.dyd` | Used in WECC; WECC generic models are defined and validated in PSS/E and PSLF. |
| NEPLAN | own formats, PSS/E/CGMES import | Strong in central Europe. |
| MATLAB Simscape Electrical (formerly SimPowerSystems) | `.slx` | Context: detailed control models; the CEN accepts Simulink compiled to DLL for EMTP. |
| EMTP / PSCAD | — | EMT tools required by the CEN (EMTP mandatory, PSCAD optional). |

---

## 2. Mathematical and numerical core of an RMS simulator

### 2.1 Formulation

The RMS simulator (phasor, quasi-stationary network) solves a
semi-explicit index-1 DAE:

$$
\dot x = f(x, y, u, t), \qquad 0 = g(x, y, u, t)
$$

- $x$: device states (rotor angle and speed, fluxes
  $e'_q, e'_d, \psi''$, AVR/PSS/governor states, IBR filters and PLL…).
- $y$: algebraic variables — bus phasor voltages ($V_r, V_i$ or
  $|V|,\theta$), injection currents, internal algebraic variables of the
  models.
- $g$ contains the network equation $I(x,y) = Y_{bus} V$ and the internal
  algebraic equations of the devices.
- Index 1 ⇔ $\partial g/\partial y$ nonsingular along the trajectory. It is
  lost at voltage collapse (saddle-node bifurcation point) — which is
  informative, not a bug.

### 2.2 Solution schemes

| Approach | Description | Who uses it |
|---|---|---|
| **Partitioned (alternating)** | Explicit integration (e.g. modified Euler/RK2) of $x$ and solution of the network $Y V = I(x)$ between steps | Classic PSS/E (modified Euler), PSLF, MATDYN, GridPACK (not verified in detail) |
| **Simultaneous implicit** | Discretize $\dot x$ with trapezoidal and solve $[x,y]$ together with Newton | ANDES, PowerFactory (not verified in detail), PSAT |
| **Variable order/step BDF** | IDA (SUNDIALS) on the residual $F(t, z, \dot z) = 0$ | Dynawo (optional), PowerSimulationsDynamics (via DifferentialEquations.jl/IDA) |

Implicit trapezoidal (A-stable, without artificial numerical damping,
2nd order) applied to $\dot x = f$:

$$
x_{n+1} - x_n - \tfrac{h}{2}\big(f_{n+1} + f_n\big) = 0, \qquad g_{n+1} = 0
$$

Newton on $z=[x;y]$ with Jacobian

$$
J = \begin{bmatrix} I - \tfrac{h}{2} f_x & -\tfrac{h}{2} f_y \\ g_x & g_y \end{bmatrix}.
$$

Practical recommendations:

- **Very dishonest Newton (VDHN)**: reuse the numerical factorization
  across iterations and steps; refactor only on events or
  non-convergence. It is the performance key of PSS/E and PowerFactory.
- **Numerical oscillations of the trapezoidal rule** after algebraic
  discontinuities ("ringing" oscillation in algebraic variables): mitigate
  with 1–2 implicit Euler steps after each event (typical EMTP/CDA
  strategy) or with TR-BDF2.
- **Step**: ½ cycle (10 ms at 50 Hz) is customary for electromechanical
  studies; ¼ cycle (5 ms) or less with IBR (fast current controls, PLL).
  A variable step with local error estimation (BDF) speeds up long
  simulations (frequency control, AGC, 60–600 s).
- **Multi-rate / two time scales**: long-term frequency control
  simulations (such as the CEN's ECF) tolerate 50–100 ms steps in the
  post-transient regime.

### 2.3 Events and non-smooth nonlinearities

- Faults (shunt to ground with impedance), openings/closings, generation/
  load disconnection, tap changes, operation of EDAC/EDAG (the SEN's
  automatic load/generation disconnection schemes) and protections.
- **Root-based event detection** (zero crossing with bisection or
  interpolation of the integrator's continuity polynomial), consistent
  reinitialization of algebraic variables after the event.
- **Limiters**: distinguish *windup* (limiter at the output, the integrator
  keeps integrating) from **anti-windup / non-windup** per IEEE 421.5-2016
  Annex E: the state is frozen at the limit and only leaves it when the
  derivative changes sign. Implement as hybrid states with explicit logic
  (ANDES has a good taxonomy: `Limiter`, `AntiWindup`, `HardLimiter`,
  `Deadband`…).
- Deadbands with hysteresis (governors), mode *switches* in IBR
  (LVRT/HVRT, PLL freezing, reactive current priority in REEC), pure delays
  (Padé approximation or buffer).

### 2.4 Initialization from the power flow

1. Solve the AC PF (including Q limits of PV buses).
2. For each machine: with $(P, Q, V, \theta)$ compute the current, the
   internal angle $\delta$, the fluxes and the initial $E_{fd}$; then the
   AVR backwards ($V_{ref}$) and the governor ($P_{ref}$), the PSS at zero.
3. For IBR: currents $I_p, I_q$ of REGC, references of REEC/REPC.
4. Loads: convert the PF $P,Q$ to ZIP coefficients or induction motor
   (initial slip).
5. **Verification**: $\|f(x_0, y_0)\|_\infty < 10^{-6}$ (a 10 s *flat run*
   without disturbance must stay flat). It is the first automatic test of
   every model.

### 2.5 Network: Y-bus, current injections and frequency

- Network as a constant $Y_{bus}$ except at events, in rectangular
  coordinates (equations linear in $V$) with devices as **current
  injections** (Norton). This leaves $g_y$ with the structure of $Y_{bus}$
  plus device blocks: very sparse, suitable for KLU.
- **Kron reduction** only for didactic cases or small eigenvalue problems;
  for 3000 buses it is counterproductive (it destroys sparsity).
- **Frequency**: the phasor network is referred to a synchronous
  frequency. Options: (a) fixed 50 Hz reference (machine speeds in pu,
  $\omega_{COI}$ computed as an output); (b) **COI reference frame**
  (center of inertia) to avoid angular drift in long simulations; (c)
  frequency dependence of the network (reactances $X\cdot\omega$) —
  PowerFactory offers it optionally (not verified). For IBR the bus
  frequency is estimated with a PLL or a filtered angle derivative (the
  "BusFreq" block of PSS/E / ANDES).

### 2.6 Sparse linear algebra

| Library | License | Comment |
|---|---|---|
| [KLU](https://github.com/DrTimothyAldenDavis/SuiteSparse) (SuiteSparse) | **LGPL-2.1+** (with commercial license available) | Standard in circuits/power systems (Dynawo, DPsim, Xyce). Numerical refactorization on a fixed pattern, very fast. |
| Eigen `SparseLU` | MPL-2.0 | Header-only, no external dependency; slower than KLU for these matrices (not verified quantitatively). |
| SUNDIALS (IDA, KINSOL) | BSD-3 | Integrates KLU, SuperLU_MT, and iterative solvers; IDA is BDF of order 1–5. |
| SuperLU / SuperLU_MT | BSD-3 (variant) | Permissive alternative. |
| cuDSS / cuSOLVER (NVIDIA) | proprietary | Sparse factorization on GPU; useful only for many contingencies in batch. |

### 2.7 Jacobians: automatic differentiation

| Option | License | Fit with gtopt (Clang 21, C++26) |
|---|---|---|
| **Own forward differentiation** (template `Dual<N>` type) | own | Models written as `template<class T> residual(...)`; dense local Jacobian per device (≤ 20×20) and *scatter* into the global one. Zero dependencies. **Recommended.** |
| [Enzyme](https://enzyme.mit.edu) | Apache-2.0 with LLVM exception | LLVM/Clang plugin: IR-level AD, very efficient; requires a toolchain matching Clang 21. Optional. |
| [CppAD](https://github.com/coin-or/CppAD) | EPL-2.0 or GPL-2.0+ | *Tape* recording; mature but slower in repeated evaluation. |
| [SymEngine](https://github.com/symengine/symengine) | MIT | Symbolic differentiation (what ANDES does with SymPy) and offline C++ code generation. |
| Hand-written Jacobians | — | PSS/E and PowerFactory (DSL) derive them; error-prone, verify with finite differences in tests. |

Suggested strategy: own forward AD in the model code + a unit test for each
model comparing against centered finite differences.

### 2.8 Small-signal analysis

Linearize at the equilibrium point and eliminate the algebraic variables:

$$
A = f_x - f_y\, g_y^{-1} g_x .
$$

- For ~10⁴ states, the dense computation (LAPACK `dgeev`) is feasible
  (minutes); for modes of interest use sparse methods on the **generalized
  pencil** $(\begin{smallmatrix} f_x & f_y \\ g_x & g_y
  \end{smallmatrix}, \begin{smallmatrix} I & 0\\0&0\end{smallmatrix})$
  with *shift-invert* (Arnoldi; [Spectra](https://github.com/yixuan/spectra),
  MPL-2.0, or ARPACK-ng, BSD-3) around frequencies of 0.1–2 Hz
  (inter-area modes; the SEN, given its ~3000 km length, has relevant
  north–south inter-area modes).
- Outputs: damping, participation factors, *mode shapes*, residues for PSS
  tuning.

### 2.9 Target performance for the SEN (~3000 buses, ~500 machines)

Size estimate (order of magnitude):

| Block | States per unit | Units | States |
|---|---|---|---|
| 6th-order machine (GENROU) | 6 | ~500 | 3,000 |
| AVR + PSS + governor | ~10 | ~500 | 5,000 |
| IBR (REGC/REEC/REPC + PLL) | ~15 | ~300 | 4,500 |
| Dynamic loads (motors) | 2–3 | ~100 | 300 |
| **Total differential** | | | **~13,000** |
| Algebraic (rectangular network + internal) | | | **~10,000** |

- A Newton system of ~25,000 unknowns and ~150,000 nonzeros; a KLU
  refactorization of this size takes on the order of milliseconds (not
  verified; estimate by scaling published cases).
- Goal **G-perf-1**: 20 s simulated with a 5 ms step (4,000 steps) in
  **< 20 s of wall time on one core** (faster than real time), with VDHN.
- Goal **G-perf-2**: dynamic N-1 sweep of ~3000 contingencies in < 1 h on a
  32-core machine (parallelism per contingency, like GridPACK; reuse
  gtopt's `WorkPool`).
- **GPU**: the evidence (GridPACK, cuDSS studies) indicates that for a
  single case of this size the GPU does not pay off; it does for
  contingency *batches* or for vectorized residual evaluation of thousands
  of identical devices. Postpone; design SoA structures per model type so
  as not to close the door (gtopt already has `gpu_monitor`).

---

## 3. Model and data sources for Chile

### 3.1 DIgSILENT databases published by the CEN — **they do exist**

The Coordinador publishes in
[Modelación del SEN](https://www.coordinador.cl/modelacion-sen/) SEN
databases **in DIgSILENT PowerFactory format**, per horizon:

- [Operación](https://www.coordinador.cl/modelacion-sen/documentos/bd-operacion/)
  (2021–2026): current state of the system, with projects that entered
  operation in the last month, change log; published ~monthly (ZIP files
  of the form `2610-BD-OP-COORD-…zip`).
- Short term (2021–2025),
  [Medium term](https://www.coordinador.cl/modelacion-sen/documentos/mediano-plazo/)
  (up to 5 years), Long term (2020–2025).
- [Publication calendar](https://www.coordinador.cl/modelacion-sen/documentos/calendario/).
- Databases associated with studies: e.g.
  [Estudios de inercia y cortocircuito 2025–2030 (PowerFactory)](https://www.coordinador.cl/desarrollo/documentos/estudios-de-planificacion/estudios-de-inercia-y-cortocircuito/estudios-2025-2030-digsilent-power-factory/),
  [Propuesta de expansión 2021](https://www.coordinador.cl/desarrollo/documentos/desarrollo-de-la-transmision/propuesta-de-expansion-de-transmision-del-sen-2021/propuesta-2021/bases-de-datos/),
  [Estudio de operación sin centrales a carbón](https://www.coordinador.cl/desarrollo/documentos/estudios-de-planificacion/estudio-de-operacion-y-desarrollo-del-sen-sin-centrales-a-carbon/base-datos-estudio-operacion-y-desarrollo-sen-sin-centrales-a-carbon/).

The download appears to be **open, without registration**. Not verified:
the required PowerFactory version, whether the ZIP contains a complete
exported `.pfd`, or whether it includes **all dynamic models** (DSL) or
only the generic ones. Recent theses (USM 2026, UdeC 2025-2026) use CEN
databases in PowerFactory for dynamic simulations of the 2030 SEN
([USM](https://repositorio.usm.cl/bitstreams/2a65afb2-93df-4a8a-9a5a-14b591bc96e5/download),
[UdeC](https://repositorio.udec.cl/bitstreams/6a83ee1d-0aec-4648-82c7-3d3ff507fd81/download)),
which suggests that they do contain dynamics (not verified directly).

**Practical limitation**: reading a `.pfd` requires a PowerFactory license
(proprietary binary format). Extraction routes:

1. **DGS export** (DIgSILENT's text exchange format, tables per class
   `ElmTerm`, `ElmLne`, `ElmSym`, `TypSym`, `ElmDsl`…) → own parser in
   Python/C++ (`pf2gtopt`, analogous to `plp2gtopt`). Requires a PF
   license only to export once per database version.
2. **PowerFactory Python API** (`powerfactory` module) to dump objects and
   parameters of composite models (`ElmComp`/`BlkDef`) to JSON.
3. **PSS/E export** `.raw` + `.dyr` from PowerFactory: the network exports
   well; the export of dynamic models only works for models with a
   standard PSS/E equivalent (not verified in detail).
4. **CGMES export** (IEC 61970-600 / ENTSO-E CGMES 2.4.15 / 3.0) with the
   **DY** profile (IEC 61970-302, standard dynamics models): PowerFactory
   exports CGMES; support for the DY profile and its coverage **not
   verified**.

### 3.2 Infotécnica and the obligation of generic models

The
[Procedimiento de Modelación y Homologación de Instalaciones del SEN](https://www.coordinador.cl/wp-content/uploads/2022/03/Procedimiento-Modelacion-y-Homologacion-de-Instalaciones-del-SEN-Version-1.pdf)
(v1, 2022; replaces the 2019 Guide "Homologación de modelos dinámicos" v3)
establishes:

- For RMS, each installation delivers **two classes of model**: a detailed
  one and a **standard equivalent or generic one "for public use (for
  example: IEEE, IEC, WECC library models, etc.)"**, not encrypted,
  aggregated and scalable (§5.1.1–5.1.2).
- Citing **Art. 6-24 of the NTSyCS**, "the models of the installation must
  be published in a format such that any user can model it in a tool
  different from the one used by the Coordinador. For this purpose, the
  generic standard models of the RMS models shall be used, which must be
  loaded in the **Infotécnica** database together with all the
  documentation".
- Required software: PowerFactory (RMS) and EMTP (EMT); the CEN may also
  require the generic model in **PSS/E** (RMS) and PSCAD (EMT) (§5.1.7).

**Direct consequence for gtopt-dynamics**: Chilean regulation guarantees
the public existence of parameters of **IEEE/IEC/WECC generic models** for
every relevant installation. Faithfully implementing that standard library
(and an Infotécnica importer) gives access to SEN dynamic data **without
depending on proprietary DSL**. The actual coverage and the download
format in Infotécnica must be verified (not verified: existence of an API
or bulk export).

### 3.3 CEN studies useful as reference

- **Estudio de Control de Frecuencia y Determinación de Reservas (ECF)**,
  NTSyCS Title 6-8 / NT SSCC Title 3-2: RMS simulations of generation
  contingencies, frequency evolution, nadir, RoCoF, CPF/CSF reserves. Main
  source for validating frequency response (the 2026 edition was not
  located in this review).
- **Estudio de Control de Tensión y Requerimientos de Potencia Reactiva**
  (preliminary results Jun-2026,
  [press release](https://www.reporteminero.cl/noticia/noticias/2026/06/coordinador-descarta-riesgo-de-colapso-de-tension-pero-alerta-por-elevados-requerimientos-de-potencia-reactiva-en-el-sen)):
  reference for PV/QV curves.
- **Estudios de inercia y cortocircuito 2025–2030**: reference for
  validating IEC 60909 and short-circuit level (SCR) in zones with high IBR
  penetration.
- **EAS** (Estudio de Análisis de Seguridad / Esquemas de Desconexión
  Automática) and EDAC/EDAG studies: events with load shedding.
- CEN **fault reports** (EAF), in particular the total blackout of
  25-Feb-2025 (sequence details not verified in this review): real
  records for post-event validation.

### 3.4 Import routes in other tools

| Tool | PSS/E raw/dyr | CGMES (incl. DY) | PowerFactory |
|---|---|---|---|
| ANDES | Yes (raw v32/33, dyr) | No (not verified) | No |
| PowSyBl / Dynawo | raw yes (PowSyBl); dynamics via Dynawo DSL | CGMES EQ/SSH/TP/SV yes; DY not verified | No |
| VeraGrid | raw yes | Yes (static) | DGS (not verified) |
| pandapower | Partial MATPOWER/PSS/E converter (not verified) | Static CGMES converter | PowerFactory converter via PF API (`pandapower.converter.powerfactory`) (not verified) |
| OpenIPSL | Via external tools (not verified) | Via CIM2Modelica (not verified) | No |

---

## 4. Validation benchmarks

| Case | Size | Use | Reference source |
|---|---|---|---|
| SMIB (single machine–infinite bus) | 2 buses | Unit test of each machine/AVR/PSS model | Kundur (1994) Ex. 13.2; OpenIPSL |
| IEEE 9-bus (WSCC 3 machines) | 9 / 3 | First multimachine case; three-phase fault | Anderson & Fouad; ANDES `ieee9`; ParaEMT |
| Kundur 2-area | 11 / 4 | Inter-area mode, PSS | Kundur Ex. 12.6; IEEE PES TR-18 |
| Dynamic IEEE 14 | 14 / 5 | Small-signal, AVR | IEEE PES TR-18 |
| IEEE 39 (New England) | 39 / 10 | Transient stability, eigenvalues | IEEE PES TR-18; OpenIPSL; ANDES |
| IEEE 68 (NETS-NYPS) | 68 / 16 | Inter-area, PSS | IEEE PES TR-18 |
| NPCC 140-bus | 140 / 48 | Medium scale, PST (Chow) | Power System Toolbox (not verified) |
| WECC 179-bus | 179 / 29 | Long/radial system (analogous to the SEN) | ANDES, ParaEMT, PSS/E |
| WECC 240-bus (reduced) | 240 | With IBR, WECC generic models | NREL (ParaEMT) |
| ACTIVSg2000 / ACTIVSg10k (Texas A&M synthetic) | 2,000 / 10,000 | **SEN scale**, public raw+dyr | [Electric Grid Test Case Repository](https://electricgrids.engr.tamu.edu) |
| WECC REGC/REEC/REPC cases | single plant | Validation of 2nd-gen. IBR models | WECC REMTF guides (PSS/E and PSLF) |

Key reference: **IEEE PES TR-18 (2015)**, *Benchmark Systems for
Small-Signal Stability Analysis and Control* (Canizares et al.), with data
and reference eigenvalue results for Kundur 2-area, IEEE 14, 39, 68 and
others.

### 4.1 Cross-validation strategy

1. **Per model (unit)**: SMIB + step in $V_{ref}$, $P_{ref}$, fault;
   compare with OpenIPSL (BSD-3, run in OpenModelica) and ANDES (external
   process). Tolerance: RMS error < 1 % of the excursion.
2. **Per system**: IEEE 9/39, Kundur, WECC 179 against ANDES, Dynawo and,
   when published, PSS/E traces.
3. **Small-signal**: TR-18 modes within ±1 % in frequency and ±0.5 pp in
   damping.
4. **SEN**: (a) PF against PowerFactory (voltages and flows of the
   exported CEN database); (b) short circuits against the inertia and
   short-circuit study; (c) frequency response (nadir, RoCoF, time to
   nadir, settling frequency) against the **ECF** cases; (d) real events
   (EAF, CEN PMU/WAMS records when available).
5. **Regression**: each reference trajectory is stored in Parquet with a
   *fingerprint* (analogous to `gtopt_check_output`) and compared in CI.

---

## 5. Recommendation for gtopt-dynamics

### 5.1 Decision: integrate what exists, implement what is new in C++26 in the gtopt style

| Layer | Decision | Tool / implementation |
|---|---|---|
| AC PF (Newton) | **Integrate first, then own C++ core** | Phase 1: pandapower / power-grid-model as reference and as Python *backend*. An own C++ PF is needed anyway to **initialize the DAE** within the same process and share $Y_{bus}$, so it is implemented in C++ and validated against pandapower. |
| IEC 60909 / ANSI short circuit | **Integrate** | pandapower (BSD-3) as the computation engine in Python; if needed in C++ (massive N-1, SCR), port IEC 60909 onto the same C++ $Y_{bus}$ with validation against pandapower. |
| Static N-1 contingencies, PV/QV | C++ on top of the own PF | CPF (predictor–corrector) in C++; validate against ANDES/pandapower. |
| **RMS DAE engine, dynamic library, small-signal** | **Implement in C++26** | New core, gtopt structure. |
| EMT | Later | References DPsim (MPL-2.0) and ParaEMT (BSD-3). |
| Validation | **External, never linked** | ANDES (GPL-3), OpenIPSL/OpenModelica, Dynawo/PowSyBl, PowerFactory (CEN results). |
| Contribute *upstream* | Yes | Fixes to pandapower/power-grid-model (SEN cases, SC bugs); SEN cases and comparisons to OpenIPSL/ANDES. |

Why not adopt Dynawo or ANDES as the engine? Dynawo is the closest at the
industrial level, but its Modelica modeling + OpenModelica compilation
chain is foreign to gtopt's data model and toolchain; ANDES is Python and
GPL-3. Both are used as a **validation reference and source of
equations** (Dynawo MPL-2.0 and OpenIPSL BSD-3 allow studying and
reimplementing with attribution; with ANDES, implement from the original
standards/papers — IEEE 421.5, WECC reports — and do not transcribe its
code).

### 5.2 What gtopt already offers (code reading)

Reviewed in gtopt's `include/gtopt/` tree:

- **Elements as aggregate `struct`s** (`Bus`, `Generator`, `Line`,
  `Demand`, …) with `Uid uid`, `Name name`, `OptActive active`, `OptName
  type/description`, foreign references `SingleId bus` (uid or name) and
  optional fields `OptReal`, `OptTRealFieldSched` (per stage) or
  `OptTBRealFieldSched` (per stage×block), where `FieldSched<T> =
  std::variant<T, Vector, FileSched>` (scalar, inline array or
  Parquet/CSV file).
- **JSON contracts** with daw-json-link in
  `include/gtopt/json/json_<elem>.hpp` (`json_data_contract<T>` with
  `json_variant_null<"pmax", …>` and `to_json_data`).
- **`System`** with `Array<Bus> bus_array`, `Array<Generator>
  generator_array`, `Array<Line> line_array`, … and auxiliary elements
  that reference others by `SingleId` (e.g. `InertiaProvision{SingleId
  generator; OptReal inertia_constant, rated_power;}` — **the exact
  pattern to imitate for the dynamics**).
- **LP layer** `*_lp.hpp/cpp`: `GeneratorLP : CapacityObjectLP<Generator>`
  with `add_to_lp(SystemContext&, const ScenarioLP&, const StageLP&,
  LinearProblem&)` and `add_to_output(OutputContext&)`; column names as
  `static constexpr std::string_view`.
- **Solvers as plugins** (`libgtopt_solver_*.so`) behind the abstract
  interface `SolverBackend` (`solver_backend.hpp`, with no dependencies on
  external libraries, with `k_solver_abi_version`) and `SolverRegistry`.
- `WorkPool` for parallelism, Parquet output, `Line` already has
  `resistance`, `reactance` [Ω] and `voltage` [kV]; `Bus` has `voltage`
  [kV] and `type` (`"pq"/"pv"/"slack"`).

Missing for AC/dynamics: line charging susceptance, transformers (tap,
phase shift, $X$ in pu of their own base), bus shunts, generator
$Q_{min}/Q_{max}$ and $V_{set}$, machine MVA base, zero/negative sequence
impedances (for asymmetric IEC 60909).

### 5.3 Proposed data model (C++26, gtopt style)

Repository `gtopt-dynamics` with the same structure as `gtopt-market`
(`include/gtopt_stability/`, `source/`, `standalone/`, `test/`,
`scripts/`, `cases/`), linking the `gtopt` library for the data model.
Dynamic data go in a **side-car JSON** `*.dyn.json` (just like
gtopt-market's `*.market.json`) that references by `uid`/name the elements
of gtopt's `planning.json`.

**(a) Missing AC/sequence attributes** — two options: (i) add `Opt*`
fields in gtopt *upstream* (`Line::charging`, `Generator::qmin/qmax`, …),
which does not break the LP because they are optional; or (ii) side-car
elements `AcBus`, `AcBranch`, `AcGenerator`, `Transformer`, `Shunt`.
Recommended: **(i) for the generic** (shunts, line charging,
transformers) and **(ii) for what is exclusive to stability**.

**(b) Dynamic elements** — `InertiaProvision` pattern:

```cpp
namespace gtopt::stab
{
/// Máquina síncrona: GENCLS / GENSAL / GENROU / 6º orden (Sauer-Pai).
struct SyncMachine
{
  static constexpr LPClassName class_name {"SyncMachine"};

  Uid uid {unknown_uid};
  Name name {};
  OptActive active {};
  OptName description {};

  SingleId generator {unknown_uid};  ///< FK a gtopt::Generator
  Name model {"genrou"};             ///< "gencls" | "gensal" | "genrou" | "sixth"

  OptReal mbase {};   ///< Base de máquina [MVA]
  OptReal h {};       ///< Constante de inercia [s]
  OptReal d {};       ///< Amortiguamiento [pu]
  OptReal ra {}, xd {}, xq {}, xdp {}, xqp {}, xdpp {}, xl {};  ///< [pu mbase]
  OptReal td0p {}, tq0p {}, td0pp {}, tq0pp {};                 ///< [s]
  OptReal s10 {}, s12 {};  ///< Saturación (formato PSS/E)
};

/// Excitador IEEE 421.5 — parámetros tipados por modelo.
struct Sexs  { OptReal tb_ta, tb, k, te, emin, emax; };
struct Ieeet1 { /* … */ };
struct Esst1a { /* … */ };
struct Esac7b { /* … */ };
struct Exciter
{
  Uid uid {unknown_uid};
  Name name {};
  OptActive active {};
  SingleId machine {unknown_uid};  ///< FK a SyncMachine
  std::variant<Sexs, Ieeet1, Esst1a, Esac7b> params {};  ///< etiqueta "model"
};

struct Governor  { /* TGOV1, HYGOV, GAST, IEEEG1 — mismo patrón */ };
struct Pss       { /* IEEEST, PSS2A/PSS2B */ };
struct IbrPlant  { /* REGC_A/B/C + REEC_A/B/D + REPC_A; FK generator */ };
struct LoadModel { /* ZIP, CMPLDW simplificado, motor de inducción; FK demand */ };

struct DynamicSystem
{
  Array<SyncMachine> sync_machine_array {};
  Array<Exciter> exciter_array {};
  Array<Governor> governor_array {};
  Array<Pss> pss_array {};
  Array<IbrPlant> ibr_plant_array {};
  Array<LoadModel> load_model_array {};
  Array<Event> event_array {};  ///< fallas, aperturas, escalones
};
}  // namespace gtopt::stab
```

- `json_<elem>.hpp` contracts with daw-json-link; the parameter `variant`
  is mapped with a variant tagged by `"model"` (`json_tagged_variant`).
- Scalar parameters (`OptReal`), not `FieldSched`: the dynamics simulates
  a *snapshot*. The *snapshot* (dispatch) is taken from the
  `planning.json` + gtopt output for a given (scenario, stage, block), or
  from gtopt-market.
- **`.dyr` importer** (C++ or Python `dyr2gtopt`): each PSS/E record
  `IBUS 'GENROU' ID p1 … pN /` maps 1:1 to a typed element; the PSS/E
  parameter order is documented in a `constexpr` array of names per model,
  so that the side-car JSON and the `.dyr` are **bidirectional**
  (exporting `.dyr` makes it possible to run the same case in ANDES/PSS/E
  for validation). Analogues: `raw2gtopt`, `pf2gtopt` (DGS),
  `infotecnica2gtopt`.

**(c) DAE assembly layer** — analogous to the LP layer:

| LP (existing) | DAE (proposed) |
|---|---|
| `GeneratorLP`, `generator_lp.cpp` | `SyncMachineDae`, `sync_machine_dae.cpp` |
| `add_to_lp(SystemContext&, ScenarioLP&, StageLP&, LinearProblem&)` | `add_to_dae(DaeContext&, DaeProblem&)` → registers state/algebraic indices and sparsity pattern |
| `LinearProblem` (columns, rows, coefficients) | `DaeProblem` (vectors $x$, $y$, fixed CSC pattern of $J$) |
| — | `initialize(const PfSolution&, DaeState&)` |
| — | `template<class T> residual(t, x, xdot, y, std::span<T> r)` (instantiated with `double` and with `Dual<N>`) |
| — | `on_event(const Event&, DaeState&)`, `roots(...)` for limiters/events |
| `add_to_output(OutputContext&)` | `add_to_output(TrajectoryContext&)` → Parquet per variable/time |

Each model type is grouped in an SoA container (`std::vector` per
parameter) for vectorized evaluation; the local Jacobians are obtained by
forward AD and scattered into a global CSC with a fixed pattern computed
only once.

**(d) Integration backend as a plugin** — imitate `SolverBackend`:

```cpp
inline constexpr int k_dae_solver_abi_version = 1;

class DaeSolverBackend
{
public:
  virtual ~DaeSolverBackend() = default;
  virtual std::string_view name() const noexcept = 0;
  virtual bool setup(const DaeProblem& problem, const DaeOptions& opts) = 0;
  virtual StepOutcome step_to(double t_out, DaeState& state) = 0;
  virtual void reinit(const DaeState& state) = 0;  // tras eventos
};
```

- **Built-in** integrator (core): implicit trapezoidal + post-event
  implicit Euler + VDHN, with an interchangeable linear solver.
- Plugin `libgtopt_dae_ida.so`: SUNDIALS IDA (BSD-3) for variable step and
  long simulations (frequency control).
- Linear solver: **Eigen `SparseLU`** (MPL-2.0) in the core by default;
  **KLU** (LGPL-2.1+) as plugin `libgtopt_linsolve_klu.so` loaded
  dynamically — keeps the core free of LGPL static-linking obligations.

**(e) Layers and binaries**

```
gtopt (modelo de datos, JSON, Parquet, WorkPool, plugins)
  └─ gtopt-dynamics
       ├─ ac/        Y-bus, PF Newton (polar/rectangular), CPF, PV/QV
       ├─ sc/        IEC 60909 / ANSI C37 (validado contra pandapower)
       ├─ linear/    linealización, eigenvalores, participación
       ├─ dae/       DaeProblem, integradores, eventos, backends
       ├─ models/    sync_machine, exciters, governors, pss, ibr, loads
       ├─ io/        dyr, raw, dgs, infotécnica, export dyr
       └─ standalone/gtopt_dyn  (pf | sc | n1 | pv | qv | ssa | tds)
```

### 5.4 Prioritized model roadmap for the SEN

| Priority | Models | SEN rationale |
|---|---|---|
| P0 | GENCLS, GENROU, GENSAL; SEXS, IEEET1, ESST1A; TGOV1, **HYGOV**, GAST, IEEEG1; ZIP; IEEEST | Conventional thermal and hydro plants; inertia and CPF |
| P0 | **REGC_A, REEC_A, REPC_A** (+ REGC_B/C, REEC_D, WTGT/WTGA for type 3/4 wind) | >40 % of IBR capacity; generic models required by the CEN |
| P1 | ESAC7B, ESST4B, PSS2A/PSS2B, IEEEG3/WEHGOV, GGOV1 | Modern exciters and PSS of major plants; combined cycles |
| P1 | Induction motors, simplified CMPLDW | Mining loads in the north |
| P1 | Underfrequency/undervoltage EDAC/EDAG, simplified distance relays | ECF / EAS events |
| P2 | Grid-forming (WECC REGFM_A1/B1, VSM, droop) | Future SEN requirement (2030 studies) |
| P2 | Generic LCC/VSC HVDC (Kimal–Lo Aguirre ±600 kV link) | SEN HVDC project under construction (commissioning date not verified) |
| P2 | SVC/STATCOM (SVSMO, CSTCNT), synchronous condensers | Voltage control in the north |

### 5.5 Integration with the ecosystem

- **gtopt (planning/dispatch)**: the `planning.json` + gtopt solution
  (dispatch per block) defines the operating point; the AC PF
  "reconciles" the DC dispatch with the AC network (Q, voltages, losses)
  before the dynamics. In the future, stability results (inertia margins,
  dynamic transfer limits) return to gtopt as constraints
  (`InertiaZone`/`InertiaProvision` already exist as a hook).
- **gtopt-market**: its 30 s mock computes balance, CPF and Δf in a
  quasi-static way (`rt.csv`). Integrations:
  1. Export *snapshots* (state at 30 s) → `gtopt_dyn n1` / `tds` for the
     dynamic security of each schedule/rescheduling.
  2. Replace the quasi-static CPF with a reduced **frequency response
     model** (multi-machine SFR with real governors, linearized from the
     library) for Δf, nadir and RoCoF after trips (`trip.csv`), and
     optionally with the full RMS simulation for selected events.
- **gtopt-anax**: visualization of trajectories (Parquet, time ×
  variable), mode maps and *mode shapes* over the SEN geography.

### 5.6 Licenses

Observed situation: the gtopt repo's `LICENSE` is *Unlicense* (public
domain) and the headers declare `BSD-3-Clause`; a **dual license** is
planned (details not verified). To preserve that freedom:

| Component | License | Permitted use in gtopt-dynamics |
|---|---|---|
| pandapower | BSD-3 | Free use, even porting code with attribution |
| power-grid-model | MPL-2.0 | Link/use; modifications to its files are published |
| Dynawo, DPsim, VeraGrid, PowSyBl | MPL-2.0 | Reference and external tool; copy files only keeping them MPL |
| OpenIPSL, PowerSimulationsDynamics.jl, ParaEMT, MATPOWER | BSD-3 | Port equations and cases with attribution |
| PowerDynamics.jl | MIT (+MPL/BSD per file) | Same |
| GridPACK | BSD-2 | Same |
| **ANDES** | **GPL-3.0** | **External validation only** (another process, separate comparison scripts); do not copy code or translate it line by line |
| PSAT | GPL | Same as ANDES |
| OpenModelica (OMC) | OSMC-PL/GPL-3 (not verified) | Only as an external tool to run OpenIPSL |
| SUNDIALS | BSD-3 | Plugin (or direct linking) |
| KLU / SuiteSparse | LGPL-2.1+ | **Dynamic plugin**; never static in the core |
| Eigen | MPL-2.0 | Header-only, unmodified → no practical obligations |
| Enzyme | Apache-2.0 + LLVM exception | Optional |
| CppAD | EPL-2.0 / GPL-2.0+ | Avoid (prefer own AD) |

Operating rule: **no GPL/LGPL code is statically linked into the C++
core**; LGPL only via a `.so` plugin; GPL only as an external validation
process. The models are implemented from the primary specifications
(IEEE 421.5-2016, WECC REMTF reports, PSS/E model documentation,
Kundur/Sauer-Pai/Milano).

### 5.7 Phased plan with milestones and validation gates

| Phase | Estimated duration | Deliverables | Validation gate |
|---|---|---|---|
| **F0 – Data** | 1–2 months | AC fields in gtopt (*upstream*), side-car `*.dyn.json`, JSON contracts, `raw`/`dyr` importers (C++), `pf2gtopt` (DGS) prototype; IEEE 9/39, Kundur, WECC 179, ACTIVSg2000 cases | Identical `dyr → json → dyr` round trip; exported SEN case loads without errors |
| **F1 – PF and SC** | 2 months | Y-bus, C++ Newton PF, Q limits; Python wrapper to pandapower (PF + IEC 60909) | C++ PF = pandapower/MATPOWER ±1e-6 pu on IEEE and SEN; pandapower SC vs CEN short-circuit study ±2 % |
| **F2 – Advanced static** | 1–2 months | Parallel N-1 (`WorkPool`), CPF, PV/QV curves, SCR per IBR bus | PV/QV vs ANDES/pandapower; margins consistent with the CEN voltage control study |
| **F3 – Minimal RMS engine** | 3 months | `DaeProblem`, trapezoidal + VDHN, Eigen/KLU, fault/opening events, GENCLS/GENROU, SEXS/IEEET1, TGOV1/HYGOV, ZIP, Parquet output | 10 s *flat run* with drift < 1e-6; SMIB and IEEE 9 vs OpenIPSL/ANDES RMS error < 1 % |
| **F4 – Small-signal** | 1–2 months | Linearization (AD), dense and *shift-invert* eigenvalues, participation | IEEE PES TR-18 modes (Kundur, 39, 68) ±1 % frequency |
| **F5 – IBR and SEN** | 3–4 months | REGC/REEC/REPC, ESST1A, GAST/IEEEG1, PSS2A, IEEE 421.5 non-windup limiters, IDA plugin, Infotécnica importer | WECC tests of generic models; IEEE 39 with IBR vs Dynawo/ANDES; G-perf-1 performance on ACTIVSg2000 |
| **F6 – SEN validation** | 2–3 months | Full SEN case; ECF reproduced; gtopt-market integration (snapshots + SFR) and gtopt-anax | Nadir/RoCoF/settling frequency within ±0.05 Hz / ±10 % vs ECF; qualitative reconstruction of a real event (EAF) |
| **F7 – Extensions** | ongoing | Grid-forming, HVDC, protections, EMT/DP (DPsim/ParaEMT references) | Case dependent |

Main risk: **access to complete SEN dynamic data**. Mitigation: (1)
prioritize Infotécnica generic models (mandatory under NTSyCS Art. 6-24);
(2) obtain a DGS/PSS/E export from the CEN or from an academic
collaborator with a PowerFactory license; (3) meanwhile, validate
scalability with ACTIVSg2000/10k.

---

## 6. References

**Tools**

1. pandapower — <https://github.com/e2nIEE/pandapower>, <https://pypi.org/project/pandapower/>
2. power-grid-model — <https://github.com/PowerGridModel/power-grid-model>
3. ANDES — <https://github.com/CURENT/andes>, <https://pypi.org/project/andes/>;
   H. Cui, F. Li, K. Tomsovic, "Hybrid Symbolic-Numeric Framework for Power
   System Modeling and Analysis", IEEE Trans. Power Syst., 2021,
   [doi:10.1109/TPWRS.2020.3017019](https://doi.org/10.1109/TPWRS.2020.3017019)
4. PowerSimulationsDynamics.jl — <https://github.com/NREL-Sienna/PowerSimulationsDynamics.jl>
5. PowerDynamics.jl — <https://github.com/JuliaEnergy/PowerDynamics.jl>
6. VeraGrid (formerly GridCal) — <https://github.com/SanPen/VeraGrid>
7. DPsim — <https://github.com/sogno-platform/dpsim>
8. ParaEMT — <https://github.com/NREL/ParaEMT_public>
9. OpenIPSL — <https://github.com/OpenIPSL/OpenIPSL>; OpenModelica — <https://openmodelica.org>
10. Dynaωo — <https://github.com/dynawo/dynawo>, <https://dynawo.github.io>
11. PowSyBl dynamic simulation — <https://powsybl.readthedocs.io/projects/pypowsybl/en/latest/user_guide/dynamic.html>;
    CGMES import — <https://powsybl.readthedocs.io/projects/powsybl-core/en/latest/grid_exchange_formats/cgmes/import.html>
12. GridPACK — <https://github.com/GridOPTICS/GridPACK>
13. MATPOWER — <https://matpower.org>; PSAT — <http://faraday1.ucd.ie/psat.html>
14. PowerModels.jl — <https://github.com/lanl-ansi/PowerModels.jl>; PyPSA — <https://github.com/PyPSA/pypsa>
15. OpenDSS — <https://sourceforge.net/projects/electricdss/>
16. SuiteSparse/KLU (license) — <https://github.com/DrTimothyAldenDavis/SuiteSparse/blob/dev/KLU/Doc/License.txt>
17. SUNDIALS — <https://computing.llnl.gov/projects/sundials>; Enzyme — <https://enzyme.mit.edu>;
    CppAD — <https://github.com/coin-or/CppAD>; SymEngine — <https://github.com/symengine/symengine>;
    Spectra — <https://github.com/yixuan/spectra>

**Standards and texts**

18. IEEE Std 421.5-2016, *Recommended Practice for Excitation System Models
    for Power System Stability Studies* (Annex E: windup / non-windup
    limiters).
19. IEC 60909-0:2016, *Short-circuit currents in three-phase a.c. systems*.
20. IEC 61970-302, *CIM for dynamics specification*; ENTSO-E CGMES 2.4.15 —
    <https://www.entsoe.eu/Documents/CIM_documents/Grid_Model_CIM/140807_ENTSOE_CGMES_v2.4.15.pdf>
21. IEEE PES TR-18 (2015), *Benchmark Systems for Small-Signal Stability
    Analysis and Control*.
22. WECC REMTF, *Second Generation Renewable Energy System Models* and
    validation guides (WECC, 2014–2023).
23. P. Kundur, *Power System Stability and Control*, McGraw-Hill, 1994.
24. P. W. Sauer, M. A. Pai, *Power System Dynamics and Stability*, 1998.
25. F. Milano, *Power System Modelling and Scripting*, Springer, 2010.
26. Texas A&M Electric Grid Test Case Repository — <https://electricgrids.engr.tamu.edu>

**Chile / CEN**

27. CEN, Modelación del SEN (DIgSILENT databases) — <https://www.coordinador.cl/modelacion-sen/>
28. CEN, BD Operación — <https://www.coordinador.cl/modelacion-sen/documentos/bd-operacion/>
29. CEN, Procedimiento de Modelación y Homologación de Instalaciones del
    SEN v1 (2022) — <https://www.coordinador.cl/wp-content/uploads/2022/03/Procedimiento-Modelacion-y-Homologacion-de-Instalaciones-del-SEN-Version-1.pdf>
30. CEN, Estudios de inercia y cortocircuito 2025–2030 — <https://www.coordinador.cl/desarrollo/documentos/estudios-de-planificacion/estudios-de-inercia-y-cortocircuito/estudios-2025-2030-digsilent-power-factory/>
31. CNE, NTSyCS (May 2018 version) — <https://www.cne.cl/wp-content/uploads/2015/06/NTSyCS_May18.pdf>;
    NT de Servicios Complementarios — <https://www.cne.cl/wp-content/uploads/2020/05/NT-SSCC.pdf>
32. USM thesis 2026 (dynamic stability of the 2030 SEN with CEN database) —
    <https://repositorio.usm.cl/bitstreams/2a65afb2-93df-4a8a-9a5a-14b591bc96e5/download>
33. UdeC thesis (reduced dynamic equivalent of the SEN) —
    <https://repositorio.udec.cl/bitstreams/6a83ee1d-0aec-4648-82c7-3d3ff507fd81/download>
