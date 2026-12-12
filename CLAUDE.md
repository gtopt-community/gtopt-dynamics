# CLAUDE.md — gtopt-dynamics

- New engines (PF Newton, RMS DAE, small-signal, model library) in **C++26
  following gtopt conventions** (see the gtopt repository,
  <https://github.com/gtopt-community/gtopt>: naming, strong types,
  daw-json contracts, `#pragma once`, trailing commas, doctest).
- Reuse before implementing: pandapower / power-grid-model (PF, IEC 60909)
  via Python wrappers; ANDES (GPL) and Dynawo only as external validation.
- Never link GPL/LGPL code into the core; LGPL only as a runtime plugin.
- Every model needs a validation test against a reference (OpenIPSL,
  ANDES, PowerSimulationsDynamics.jl, PowerFactory results) with tolerances.
- Core dumps on: `ulimit -c unlimited` before running binaries/tests.
