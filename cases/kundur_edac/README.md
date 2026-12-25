English | [Español](README.es.md)

# Kundur two-area with EDAC

Network and dynamics of `../kundur_k2a` (TOPS `k2a_val.py`, Kundur 1994,
Example 12.6), without the fault: at t = 1.0 s G1 is disconnected
(700 MW of 2819 MW).  Without shedding the frequency drops to a nadir of
49.19 Hz at B9 and settles at 49.38 Hz (5 % droop of G2–G4).

`edac.json` is a protection library (`ProtectionLibrary`,
docs/protections.md) that `k2a_edac.dyn.json` includes with
`protection_files` (one definition per uid).  It contains frequency
meters at B7 and B9 and one EDAC table per load with the structure of
the CEN table (absolute-frequency steps and one supervised rate-of-change
step): 49.3, 49.1 and 48.9 Hz, and f < 49.5 Hz with df/dt < −0.6 Hz/s;
5 % of the initial load each, 0.1 s delay, 0.08 s breaker.  The
thresholds are shifted upwards with respect to the Chilean EDAC
(48.9–48.3 Hz) so that they act on the loss of G1 in this small system.

Result (BDF, default rtol): the rate-of-change step of L1 acts (1.54 s,
48.35 MW), as does step 1 of L1 and L2 (2.97 s and 3.18 s, 136.7 MW);
nadir at B9 49.29 Hz, final frequency 49.54 Hz.  The angle jump at B7
when G1 is disconnected produces a spike of the measured frequency below
all thresholds for about 13 ms; the 0.1 s delay filters it out (the steps
pick up and reset without tripping).

```bash
gtopt_dyn --case ../kundur_k2a/k2a.json --dyn k2a_edac.dyn.json \
  --t-end 20 --out traj.csv --protection-out salida --t-event 1.0
```

## Variants without EDAC and with constant-power load

`k2a_trip.dyn.json` is `k2a_edac.dyn.json` without `protection_files`
(no EDAC): an overlay file cannot remove an entry of an array (arrays
are concatenated when files are merged), so the variant without load
shedding is a file of its own.  `zip_constant_power.dyn.json` is an
overlay that makes L1 and L2 constant-power ZIP loads (`pp = qp = 1`);
below `vlow` = 0.7 p.u. the constant-power part becomes constant
impedance (PQBRAK of PSS/E).  The test `oracle: constant-power loads
give the textbook state gradient` (test_oracle_plugin.cpp) uses both
with loads × 0.5.

```bash
gtopt_dyn --case ../kundur_k2a/k2a.json --dyn k2a_trip.dyn.json \
  --dyn zip_constant_power.dyn.json --t-end 8 --out traj.csv
```

## Licence of the data

The data derived from TOPS (<https://github.com/hallvar-h/TOPS>), MIT,
Copyright (c) 2022-present Hallvar Haugdal, stay under that licence:
[`LICENSE-TOPS`](LICENSE-TOPS).
