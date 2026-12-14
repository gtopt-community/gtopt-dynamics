English | [Español](open-source-dae.es.md)

# Open-source RMS simulators: what to copy and what not to

Summary of the survey of open transient-stability tools (December 2026).
It serves as the rationale for the design of the DAE core of gtopt-dynamics
(`docs/solvers-dae.md`).

## Main conclusion

No open-source code today does the work of PowerFactory RMS at the scale of
a national system (thousands of buses, hundreds of controls, events and
relays) with published validation. The pieces exist, but they are scattered.

## Industrial pattern

The two serious C++ developments converge on the same recipe:

- **Dynawo** (RTE, MPL-2.0, C++/Modelica);
- **GridKit** (ORNL, BSD, C++20, validated against PowerWorld up to
  10 000 buses).

The recipe:

- DAE in residual form F(t, x, x', y) = 0, solved simultaneously (not
  partitioned);
- integrator: variable-order, variable-step BDF (SUNDIALS IDA), or else
  fixed-step trapezoidal / implicit Euler with an external Newton (KINSOL);
- "dishonest" Newton: Jacobian and factorization reused across iterations
  and steps;
- analytical or automatic-differentiation Jacobians, sparse LU (KLU);
- events through root functions (zero-crossing), root location and
  consistent algebraic reinitialization after each event;
- frequency reference at the center of inertia (COI);
- initialization from the power flow.

**PowerFactory RMS** and **ANDES** use the simultaneous implicit trapezoidal
rule.

## Tools with something unique

| Tool | License | Contribution |
|---|---|---|
| VeraGrid (formerly GridCal) | MPL | BDF1–5 + trapezoidal, small-signal with ARPACK; the only one with a PowerFactory DGS/DSL importer |
| STEPS | MIT, C++ | the only one with LCC HVDC and UFLS/UVLS relays |
| OpenIPSL | BSD | reference Modelica equations (PSS/E) |
| PowerDynamics.jl | MIT | inverter and node models |
| PowerSimulationsDynamics.jl | BSD-3 | ~30 PSS/E models with reference PSS/E trajectories (`test/benchmarks/psse`) |
| GridKit | BSD | C++ components with analytical Jacobians |
| TOPS | MIT | PowerFactory reference trajectories (IEEE 39-bus, Kundur two-area) |

## Licenses

- BSD / MIT / MPL: equations can be ported or code linked; MPL keeps
  copyleft at the file level.
- GPL (ANDES, PSAT): only as an external oracle in another process, never
  linked or ported.
- KLU (LGPL): only as a plugin loaded at run time (already the case in
  `gtopt::sparse_lu`).

## Decision for gtopt-dynamics

1. **Solver A:** in-house BDF of order 1–5 and variable step, in the style
   of IDA/DASSL, on top of gtopt's sparse LU; plus a fixed-step trapezoidal
   mode as the PowerFactory/ANDES baseline. SUNDIALS IDA remains an
   optional backend behind `DaeSolverBackend`.
2. **Equations:** ported from PowerSimulationsDynamics.jl (GENROU, SEXS, …)
   and TOPS (PowerFactory sixth-order model), with attribution.
3. **Validation:** PSS/E trajectories from PowerSimulationsDynamics.jl and
   PowerFactory trajectories from TOPS, stored as small CSVs with a license
   note.
