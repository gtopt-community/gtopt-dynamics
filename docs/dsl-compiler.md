# PowerFactory DSL compiler

This compiler takes DIgSILENT PowerFactory DSL models, as exported in
DGS files, and builds gtopt-dynamics dynamic devices from them. A
vendor model then runs as it was delivered, with no hand mapping.

Status: M1 (parser, library and corpus) and part of M2 (expression
tape with exact derivatives, composite flattening) are in place. The
DAE device, initialisation and frame wiring come in M2–M4.

## Data flow

```
DGS (BlkDef, ElmComp, ElmDsl, BlkSlot, BlkRef, BlkSig)
  └─ pf2gtopt dsl_export ─┬─ <name>.dsl.json   model library (reusable)
                          └─ dyn.json           instances (case)
gtopt-dynamics
  library set (merge, collisions fail) + instances
  └─ parse (parser.cpp) → flatten (flatten.cpp) → tape (tape.cpp)
     → DslDae device (M2) → initialisation (M3)
```

## Library vs instances

A case can be split over several merged JSON files. The compiled
models therefore live in a **library** file, kept apart from the case:

- File root: `{"dsl_library": {...}}`, with schema
  `gtopt-dsl-library/1`.
- Each `block_def` is keyed by `name@version`.
- The version is a content hash: the first 12 hex digits of the SHA-256
  of the canonical JSON, with provenance excluded.
- Every definition carries its provenance: source file and DGS ids.

Example: one CEN library can serve SEN, SIN and CL-BO.

**Merging libraries.** Libraries are merged by `DslLibrarySet::add`:

- The same key with the same content is accepted, so libraries can
  overlap.
- The same key with different content fails loudly, naming the key and
  the library.
- A lookup by name alone fails when several versions exist.

**Instances.** The case files hold only instances:

- `dsl_model_array`: one entry per ElmDsl, giving the model, the
  version, the parameter values and the tables.
- `dsl_frame_array`: one entry per ElmComp, giving the frame and, for
  each slot, the DSL model uid, the generator uid and the bus uid.

## Parser

`parse_program` reads the equations of one BlkDef row by row:

- `&` continuation rows.
- `!` comments.

It accepts these statements:

- Assignments: `y = ...`
- Derivatives: `x. = ...`
- `inc`, `inc0`, `incfix`, `loopinc`, `newtoninc`
- `limits`, `limfix` (intervals)
- `vardef` (unit and description)
- `output`, `event`

Expressions use the Fortran-style operators `.and.`, `.or.`, `.not.`,
the comparisons `<`, `<=`, `>`, `>=`, `=`, `<>`, and `^` / `**`.

Anything else fails with a `DslError`. Its message names the model,
the line, the construct and the reason:
`DSL model 'X@v' line 3: <reason> [construct]`. Nothing fails
silently.

## Flattening (macros, composites)

A model is its definition with every diagram expanded, recursively.
The `@file` comment of `flatten.hpp` gives the semantics; the main
points follow.

**Block references (BlkRef).**

- A BlkRef binds the parent's names positionally to the child's
  `sParams`, `sStates`, `sIntern`, `sUpLimPar` and `sLowLimPar`.
- A child's states or internals that the reference does not list stay
  private to the child.
- A bound entry can be a number or an expression, not only a name.

**Wires (BlkSig).** The port sides are 0 for a block input, 1 for the
input side of a boundary, 2 for an output, 3 for a lower limiting input
and 4 for an upper limiting input.

- A wire's name, with its `(k)` branch suffix removed, is also a
  variable of the parent, so `inc(Se) = ...` can read it.
- At a composite boundary, a port is resolved by signal name first and
  by index second. The DGS boundary indices can disagree with the list
  order (avr_IEEET1S).

**Diagram primitives.**

- `sum`: one sign per port (`+`, `-`, or unused).
- `mul`
- `div`: port 0 divided by the product of the others. This convention
  is assumed and not yet verified against PowerFactory output.
- `const`
- `goto` / `from`: signal tags.

**Unwired inputs.** An input that no wire reaches is *free*: a constant
fixed at initialisation. This is how PowerFactory handles references
such as `inc(usetp) = u`.

**Out of range parameters.** By default they produce warnings, because
the corpus ships vendor defaults outside their own `limits()`. The
option `strict_ranges` makes them errors.

## Expression tape and the Jacobian

A `Tape` is a DAG in dependency order:

- Constant sub-expressions are folded.
- One forward sweep computes the values.
- One reverse sweep per residual row gives the exact gradient over the
  columns (reverse-mode AD).
- The structural support of each row (`support`) covers every branch,
  so the Jacobian pattern is fixed when the device is finalized.

**Discrete operators.**

- Comparisons, `truth` and `lim` read a mode bit or clamp state that
  the device stores per node. The modes change only at roots. This is
  the existing hybrid-mode machinery: `num_roots`, `roots`, `on_root`.
- With `live = true` (initialisation), they are evaluated from the
  values instead.
- Derivatives follow the active branch. Conditions have zero
  derivative.

**Tests.** `test_dsl_tape.cpp` checks AD against central finite
differences for each operator and each discrete branch.

## Still open (to be filled in M2–M4)

- Assigning unknowns: states, outputs that cross a device, and
  algebraic loop cuts.
- Accepted-step hook for `delay` and `lastvalue`.
- Two-phase initialisation, using the gtopt-lu only.
- Endpoint map for frames, and the `missing_endpoint_policy` option.
- The PF `pt` to gtopt `pm` base conversion.
