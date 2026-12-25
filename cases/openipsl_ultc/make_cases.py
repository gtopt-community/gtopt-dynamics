"""Write the gtopt-dynamics inputs of OpenIPSL Tests.Branches.Generic.ULTC.

openipsl_ultc.json: the four-bus network of the test (50 Hz, S_b
100 MVA); ultc.dyn.json: the infinite bus, the ULTC as an LTC on the
transformer branch, the exponential-recovery load and the opening /
reclosing of Line12_b.  Run from this directory: python make_cases.py

Mapping (OpenIPSL 46b137b):
- InfiniteBus slack v_0 = 1.05 -> a GENCLS with h = 0 (fixed terminal
  voltage) at B1.
- Electrical.Branches.Generic.ULTC between B2 (p) and B3 (n): V3 = m V2,
  ideal.  gtopt's branch has the ratio at bus_a (V_a / t is the internal
  voltage), so bus_a = B3, bus_b = B2, tap = m: V2 = V3 / m.  A branch
  needs a series impedance: x = 1e-4 p.u. (|V| shifts by ~1e-4 p.u.,
  reference/ultc_twin.py --xt 1e-4).  The controlled bus B3 is bus_a, so
  a higher ratio raises |V3|: direction +1 (the default for bus_a).
- ULTC data: m0 = 1.0375, Ttap = 20 s, band [1.04, 1.06], m in
  [0.9, 1.1], step 0.0125; Hiskens' timer integrates the time outside
  the band and is cleared only by a step -> timer "integrate".
- Electrical.Loads.PSAT.ExponentialRecovery: P_0 = 40 MW, Q_0 = 0,
  Tp = Tq = 5 s, alpha_s = beta_s = 0, alpha_t = beta_t = 2.
- Line12_b (t1 = 20 s, t2 = 200 s): line_trip at 20 s, line_close at
  200 s.
"""

import json
from pathlib import Path

HERE = Path(__file__).resolve().parent

NETWORK = {
    "options": {"name": "openipsl_ultc", "s_base": 100.0, "f_base": 50.0},
    "bus_array": [
        {"uid": 1, "name": "B1", "type": "slack"},
        {"uid": 2, "name": "B2", "type": "pq"},
        {"uid": 3, "name": "B3", "type": "pq"},
        {"uid": 4, "name": "B4", "type": "pq"},
    ],
    "line_array": [
        {"uid": 1, "name": "Line12_a", "bus_a": 1, "bus_b": 2, "r": 0.0, "x": 0.65},
        {"uid": 2, "name": "Line12_b", "bus_a": 1, "bus_b": 2, "r": 0.0, "x": 0.40625},
        {
            "uid": 3,
            "name": "ultc",
            "bus_a": 3,
            "bus_b": 2,
            "r": 0.0,
            "x": 1e-4,
            "tap": 1.0375,
        },
        {"uid": 4, "name": "Line34", "bus_a": 3, "bus_b": 4, "r": 0.0, "x": 0.8},
    ],
    "generator_array": [
        {"uid": 1, "name": "slack", "bus": 1, "pgen": 40.0, "v_set": 1.05},
    ],
    "demand_array": [
        {"uid": 1, "name": "load", "bus": 4, "p": 40.0, "q": 0.0},
    ],
}

DYN = {
    "network": "openipsl_ultc.json",
    "gencls_array": [
        {"uid": 1, "name": "slack", "generator": 1, "h": 0.0, "xdp": 1e-4},
    ],
    "exp_recovery_load_array": [
        {
            "uid": 1,
            "name": "load",
            "demand": 1,
            "tp": 5.0,
            "tq": 5.0,
            "alpha_s": 0.0,
            "alpha_t": 2.0,
            "beta_s": 0.0,
            "beta_t": 2.0,
        },
    ],
    "ltc_array": [
        {
            "uid": 1,
            "name": "ultc",
            "line": 3,
            "bus": 3,
            "v_set": 1.05,
            "deadband": 0.01,
            "tap_min": 0.9,
            "tap_max": 1.1,
            "tap_step": 0.0125,
            "delay_first": 20.0,
            "delay_next": 20.0,
            "timer": "integrate",
        },
    ],
    "event_array": [
        {
            "uid": 1,
            "name": "open_Line12_b",
            "time": 20.0,
            "type": "line_trip",
            "line": 2,
        },
        {
            "uid": 2,
            "name": "close_Line12_b",
            "time": 200.0,
            "type": "line_close",
            "line": 2,
        },
    ],
}


def main():
    for name, data in (("openipsl_ultc.json", NETWORK), ("ultc.dyn.json", DYN)):
        (HERE / name).write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
