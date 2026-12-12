# WECC 240 (reduced WECC model), power flow and initialisation

The reduced 240-bus WECC dynamic model of NREL (raw / dyr
`240busWECC_2018_PSS`: 243 buses, 447 branches, 140 generators), as
used by the PowerSimulationsDynamics.jl tests, imported with
psse2gtopt.  `wecc240.dyn.json` keeps the 103 GENROU, 103 SEXS and
31 TGOV1 (the set of the ANDES / PSD timing comparison), and
generators without a machine model are constant power
(`options.unmodeled_generator`).  `wecc240_full.dyn.json` adds the 25
HYGOV and 10 IEEEST of the dyr, GENCLS for the 37 units ANDES models as
classical, and `options.swing = "power"` (ANDES's swing equation); the
47 GAST and the 37 REGCA1/REECB1/REPCA1 stay unmapped (no model yet).

Why it is here: its power flow needs the starting point from the summed
transformer vector-group shifts (3ea85e1) and units with a scheduled Q
keeping it (11f9e50); without them the Newton fails ("no convergence in
100 iterations").  `test_wecc240.cpp` pins that: the load flow
converges, the case validates and initialises at a steady state.

The timing and accuracy comparison against ANDES is in
`docs/benchmarks/tds-timing.md` (§3, §6).

`wecc240_ufls.dyn.json` (+ `ufls.json`, built by `make_ufls.py`): the
same machines, a double unit trip at 1 s (g4131_H and g5031_H, 13.4 GW,
9.7 % of the load) and four UFLS stages of 5 % (59.5 / 59.3 / 59.1 /
58.9 Hz, 0.3 s) on the ten largest demands: the root re-arm band
(`root_rearm_tol`) on a large case with relays (`test_wecc240.cpp`).

## HYGOV and IEEEST against ANDES 2.0.0

Bus fault at 4005 (x = 1e-4 p.u.) from 1.0 to 1.1 s, 10 s.  gtopt: BDF,
rtol 1e-8, atol 1e-10, h <= 5 ms; ANDES: trapezoid, h = 1/120 s, the
same dyr (GENROU, SEXS, TGOV1, GENCLS, HYGOV, IEEEST).  Metric: rotor
angle of each of the 103 GENROU relative to their unweighted mean,
sampled every 10 ms (the fault instants excluded); "excursion" removes
the t = 0 offset.

| Set (both tools) | max excursion error | median per machine |
|------------------|--------------------:|-------------------:|
| GENROU/SEXS/TGOV1 only (baseline) | 2.42 deg | 0.66 deg |
| + HYGOV + IEEEST, dyr as is | 17.95 deg | 7.08 deg |
| + IEEEST only (HYGOV removed in both) | 17.72 deg | 7.26 deg |
| + HYGOV + IEEEST, IEEEST `a5 = a6 = 0` | 2.42 deg | 0.71 deg |
| + HYGOV only | 2.42 deg | 0.76 deg |

- **IEEEST**: the whole gap comes from the IEEEST filter.  The data
  have A3 = A4 = 0 with A5 = 1.013, A6 = 0.113, i.e. the filter
  (1 + A5 s + A6 s²)/((1 + A1 s + A2 s²)(1 + A3 s + A4 s²)).  ANDES 2.0
  realises the second factor as its own biquad and, when A4 = 0,
  bypasses it (`LeadLag2ndOrd`, `zero_out`: y = u), dropping the
  numerator 1 + A5 s + A6 s² (its docstring names this IEEEST case).
  gtopt-dynamics keeps the PSS/E filter, validated against PSS/E in
  `cases/psse_ieeest`.  With A5 = A6 = 0 in both tools the error is the
  baseline's again.
- **HYGOV**: with the IEEEST effect removed the error is the baseline's
  (2.42 deg).  The HYGOV effect itself (angle with HYGOV minus angle
  without, per tool) differs by at most 0.57 deg (5031 'H'; 0.06 to
  0.57 deg over the 25 units); ANDES's effect is the larger one.  Its
  HYGOV integrator gain is 1 instead of PSS/E's 1/(r Tr) (1.11 for
  these units), which alone would make it smaller, so the rest of the
  difference was not traced; gtopt-dynamics's HYGOV is validated
  against PSS/E in `cases/psse_hygov`.
- The largest absolute error, 14.9 deg, is a static offset at t = 0 on
  3731 'NH' in every set, the baseline included.  It is the benchmark's
  power flow, not the GENROU initialisation: the harness runs ANDES with
  `PV.pv2pq = 1`, and the raw's solved Q of that unit (-1.89 p.u.) is
  below its Qmin (-1.21), so ANDES clamps Q to -1.21 and |V| rises to
  1.0185; the rotor then starts at 29.4 deg instead of 43.3 deg (ANDES
  with `pv2pq = 0`; gtopt-dynamics, which keeps the raw's dispatch,
  43.8 deg, remote regulation of bus 3701).  The ANDES harnesses now
  take `ANDES_PV2PQ` (default 0) so that ANDES's Q limits follow
  gtopt-dynamics's load flow (`--lf-q-limits 1` ↔ `ANDES_PV2PQ=1`).
- GENROU initialisation checked on an SMIB with exactly that machine
  (S(1.0) = 0.03, S(1.2) = 0.4, P = 2.22, Q = -1.889 p.u., V =
  0.99905): delta - theta_V = 64.2981 deg in gtopt-dynamics, ANDES 2.0
  and the unsaturated phasor angle(V + j Xq I); |psi''| = 0.911 is below
  the PSS/E knee A = 0.933, so Se = 0.  PowerSimulationsDynamics gives
  64.116 deg: its quadratic Se = B (x - A)^2 / x has no knee (non-zero
  below A); with S(1.0) = S(1.2) = 0 it gives 64.2981 deg too.
