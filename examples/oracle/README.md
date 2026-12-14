English | [Español](README.es.md)

# Minimal oracle case: 3-bus network

A small network with two classical machines (GENCLS) and a TGOV1
governor **declared in `models.json`** (not compiled into the library):
the oracle wiring instantiates that model by generator
uid when the DAE is built.

Network (100 MVA base, 50 Hz):

- `b1` (slack) — `g1` (GENCLS, h = 2.5 s) — `l12` (x = 0.10) — `b2` —
  `g2` (GENCLS, h = 3.0 s + **TGOV1 from models.json**) — `l23`
  (x = 0.12) — `b3` (load 80 + j10 MW, fixed PQ: no `zip`, the default
  of the #1062 contract); in parallel `l13` (x = 0.15) between b1 and
  b3.

## How to run it

From the super-project build (see `oracle/README.md`):

```sh
# estable: se abre l13 a t = 0.1 s (N-1) → estable
build/oracle/gtopt_oracle examples/oracle/line_trip.json

# inestable: falta bolted en b2 a t = 0.1 s, clearing lento (t = 2.0 s,
# abriendo l12) → pérdida de sincronismo g2 vs g1 a t ≈ 0.64 s
build/oracle/gtopt_oracle examples/oracle/fault_slow_clear.json
```

With trajectory (CSV) and the verdict written to a file:

```sh
build/oracle/gtopt_oracle examples/oracle/fault_slow_clear.json \
    --out /tmp/verdict.json --trajectory /tmp/run.csv
```

## What to expect

`line_trip.json` → `"stable": true`. Margins (typical values from the
CIFast build): nadir ≈ +1.18 Hz, RoCoF ≈ +1.97 Hz/s, voltage ≈
+0.15 p.u., angle_spread ≈ +3.04 rad; the early stop ends the run at
≈ 2.1 s.

`fault_slow_clear.json` → `"stable": false`. The margin that signs it
is `angle_spread` ≈ −0.17 rad, set by machines 22 (g2) and 21 (g1) at
t ≈ 0.64 s; the loss-of-synchronism early stop cuts the run there
(`stopped_early: 1`, `t_final` ≈ 0.64 s). RoCoF ≈ −1.08 Hz/s at
t ≈ 0.22 s.

The exact numbers are reproducible bit for bit (same request → same
verdict); the test `test_oracle.cpp` checks it in both directions.
