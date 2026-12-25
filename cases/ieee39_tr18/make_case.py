#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Build the IEEE 39-bus case of the IEEE PES TR-18 small-signal benchmark.

Source: I. Hiskens, "IEEE 10-generator, 39-bus system", MATLAB study
report of the IEEE PES Task Force on Benchmark Systems for Stability
Controls (2013), the base case of IEEE PES TR-18 (Canizares et al.,
"Benchmark models for the analysis and control of small-signal
oscillatory dynamics in power systems", IEEE Trans. Power Syst. 32(1),
2017, doi:10.1109/TPWRS.2016.2561263).  Every number below is a table
of that report (data on the 100 MVA system base, 60 Hz); the mapping to
gtopt-dynamics models is described in README.md.

Writes ieee39_tr18.net.json, ieee39_tr18.dyn.json (modal analysis, no
events) and ieee39_tr18_fault.dyn.json (the report's time-domain run).
Re-run after changing a setting: python3 make_case.py
"""

import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
S_BASE = 100.0  # [MVA]
F_BASE = 60.0  # [Hz]

# Subtransient time constants [s] of the sixth-order model standing in for
# the report's two-axis (fourth-order) model: gtopt-dynamics has no
# two-axis machine and its sixth-order model needs T''d0, T''q0 > 0.  With
# T'' -> 0 the sixth-order model is the two-axis one exactly (README.md
# section "Maquinas"); 1e-5 s puts the two extra states at ~ -1e5 1/s and
# moves the modes by < 0.005 % (the error is linear in T'').
T_SUBTRANSIENT = 1.0e-5

# Table 2 (generator data) + Table 1 (H) + section 1.1.2 (T'q0 of unit 10
# changed from 0 to 0.1 s by the report): unit, bus, H, Ra, x'd, x'q, xd,
# xq, T'd0, T'q0, xl.
GENERATORS = [
    (1, 39, 500.0, 0.0, 0.006, 0.008, 0.02, 0.019, 7.0, 0.7, 0.003),
    (2, 31, 30.3, 0.0, 0.0697, 0.17, 0.295, 0.282, 6.56, 1.5, 0.035),
    (3, 32, 35.8, 0.0, 0.0531, 0.0876, 0.2495, 0.237, 5.7, 1.5, 0.0304),
    (4, 33, 28.6, 0.0, 0.0436, 0.166, 0.262, 0.258, 5.69, 1.5, 0.0295),
    (5, 34, 26.0, 0.0, 0.132, 0.166, 0.67, 0.62, 5.4, 0.44, 0.054),
    (6, 35, 34.8, 0.0, 0.05, 0.0814, 0.254, 0.241, 7.3, 0.4, 0.0224),
    (7, 36, 26.4, 0.0, 0.049, 0.186, 0.295, 0.292, 5.66, 1.5, 0.0322),
    (8, 37, 24.3, 0.0, 0.057, 0.0911, 0.29, 0.28, 6.7, 0.41, 0.028),
    (9, 38, 34.5, 0.0, 0.057, 0.0587, 0.2106, 0.205, 4.79, 1.96, 0.0298),
    (10, 30, 42.0, 0.0, 0.031, 0.008, 0.1, 0.069, 10.2, 0.1, 0.0125),
]

# Table 8 (setpoints): unit -> (P [MW], |V| [p.u.]); unit 2 is the slack
# (its P is the load-flow result, 520.81 MW in Table 9: initial guess).
SETPOINTS = {
    1: (1000.0, 1.03),
    2: (520.81, 0.982),
    3: (650.0, 0.9831),
    4: (632.0, 0.9972),
    5: (508.0, 1.0123),
    6: (650.0, 1.0493),
    7: (560.0, 1.0635),
    8: (540.0, 1.0278),
    9: (830.0, 1.0265),
    10: (250.0, 1.0475),
}
SLACK_BUS = 31

# Table 3 (AVR "smp_lim"): identical for every unit, Vsetpoint aside (it
# equals the Table 8 voltage).
AVR = {"tr": 0.01, "ka": 200.0, "ta": 0.015, "tb": 10.0, "tc": 1.0}
EFD_MAX = 5.0
EFD_MIN = -5.0

# Table 4 (PSS "conv"): unit -> (K*120*pi, TW, T1, T2, T3, T4); the
# report's gain K multiplies the speed in rad/s, so K*120*pi is the gain
# on the speed deviation in p.u.
PSS = {
    1: (1.0, 10.0, 5.0, 0.60, 3.0, 0.50),
    2: (0.5, 10.0, 5.0, 0.40, 1.0, 0.10),
    3: (0.5, 10.0, 3.0, 0.20, 2.0, 0.20),
    4: (2.0, 10.0, 1.0, 0.10, 1.0, 0.30),
    5: (1.0, 10.0, 1.5, 0.20, 1.0, 0.10),
    6: (4.0, 10.0, 0.5, 0.10, 0.5, 0.05),
    7: (7.5, 10.0, 0.2, 0.02, 0.5, 0.10),
    8: (2.0, 10.0, 1.0, 0.20, 1.0, 0.10),
    9: (2.0, 10.0, 1.0, 0.50, 2.0, 0.10),
    10: (1.0, 10.0, 1.0, 0.05, 3.0, 0.50),
}
VPSS_MAX = 0.2

# Table 6 (loads at the initial voltage) [p.u. on 100 MVA]: bus -> (P, Q).
# Bus 24: Q = -0.922, the value of Table 9 and of the report's y0 (Tables
# 6 and 8 print -0.920 / -92 MVAr, a rounding of the same load).
LOADS = {
    3: (3.220, 0.024),
    4: (5.000, 1.840),
    7: (2.338, 0.840),
    8: (5.220, 1.760),
    12: (0.075, 0.880),
    15: (3.200, 1.530),
    16: (3.290, 0.323),
    18: (1.580, 0.300),
    20: (6.280, 1.030),
    21: (2.740, 1.150),
    23: (2.475, 0.846),
    24: (3.086, -0.922),
    25: (2.240, 0.472),
    26: (1.390, 0.170),
    27: (2.810, 0.755),
    28: (2.060, 0.276),
    29: (2.835, 0.269),
    31: (0.092, 0.046),
    39: (11.040, 2.500),
}

# Table 7 (network data): from, to, R, X, B, tap (None: line).  The tap
# is on the "from" bus (MATPOWER convention, as gtopt-dynamics's
# `bus_a`).
BRANCHES = [
    (1, 2, 0.0035, 0.0411, 0.6987, None),
    (1, 39, 0.001, 0.025, 0.75, None),
    (2, 3, 0.0013, 0.0151, 0.2572, None),
    (2, 25, 0.007, 0.0086, 0.146, None),
    (3, 4, 0.0013, 0.0213, 0.2214, None),
    (3, 18, 0.0011, 0.0133, 0.2138, None),
    (4, 5, 0.0008, 0.0128, 0.1342, None),
    (4, 14, 0.0008, 0.0129, 0.1382, None),
    (5, 6, 0.0002, 0.0026, 0.0434, None),
    (5, 8, 0.0008, 0.0112, 0.1476, None),
    (6, 7, 0.0006, 0.0092, 0.113, None),
    (6, 11, 0.0007, 0.0082, 0.1389, None),
    (7, 8, 0.0004, 0.0046, 0.078, None),
    (8, 9, 0.0023, 0.0363, 0.3804, None),
    (9, 39, 0.001, 0.025, 1.2, None),
    (10, 11, 0.0004, 0.0043, 0.0729, None),
    (10, 13, 0.0004, 0.0043, 0.0729, None),
    (13, 14, 0.0009, 0.0101, 0.1723, None),
    (14, 15, 0.0018, 0.0217, 0.366, None),
    (15, 16, 0.0009, 0.0094, 0.171, None),
    (16, 17, 0.0007, 0.0089, 0.1342, None),
    (16, 19, 0.0016, 0.0195, 0.304, None),
    (16, 21, 0.0008, 0.0135, 0.2548, None),
    (16, 24, 0.0003, 0.0059, 0.068, None),
    (17, 18, 0.0007, 0.0082, 0.1319, None),
    (17, 27, 0.0013, 0.0173, 0.3216, None),
    (21, 22, 0.0008, 0.014, 0.2565, None),
    (22, 23, 0.0006, 0.0096, 0.1846, None),
    (23, 24, 0.0022, 0.035, 0.361, None),
    (25, 26, 0.0032, 0.0323, 0.513, None),
    (26, 27, 0.0014, 0.0147, 0.2396, None),
    (26, 28, 0.0043, 0.0474, 0.7802, None),
    (26, 29, 0.0057, 0.0625, 1.029, None),
    (28, 29, 0.0014, 0.0151, 0.249, None),
    (12, 11, 0.0016, 0.0435, 0.0, 1.006),
    (12, 13, 0.0016, 0.0435, 0.0, 1.006),
    (6, 31, 0.0, 0.025, 0.0, 1.07),
    (10, 32, 0.0, 0.02, 0.0, 1.07),
    (19, 33, 0.0007, 0.0142, 0.0, 1.07),
    (20, 34, 0.0009, 0.018, 0.0, 1.009),
    (22, 35, 0.0, 0.0143, 0.0, 1.025),
    (23, 36, 0.0005, 0.0272, 0.0, 1.0),
    (25, 37, 0.0006, 0.0232, 0.0, 1.025),
    (2, 30, 0.0, 0.0181, 0.0, 1.025),
    (29, 38, 0.0008, 0.0156, 0.0, 1.025),
    (19, 20, 0.0007, 0.0138, 0.0, 1.06),
]

# Section 4: three-phase fault at bus 16 at t = 0.5 s, fault impedance
# 0.001 p.u. (a reactance: the reference trajectory gives V/I = j0.001
# at bus 16 during the fault), cleared at t = 0.7 s.
FAULT_BUS = 16
FAULT_X = 0.001
FAULT_ON = 0.5
FAULT_OFF = 0.7

NET_FILE = "ieee39_tr18.net.json"


def buses() -> list[dict]:
    """Buses 1..39, bus 31 the slack (unit 2, Table 8)."""
    out = []
    for b in range(1, 40):
        bus: dict = {"uid": b, "name": f"Bus {b:02d}"}
        if b == SLACK_BUS:
            bus["type"] = "slack"
        out.append(bus)
    return out


def branches() -> list[dict]:
    """Lines and transformers of Table 7."""
    out = []
    for k, (fb, tb, r, x, b, tap) in enumerate(BRANCHES, start=1):
        kind = "Line" if tap is None else "Trf"
        line: dict = {
            "uid": k,
            "name": f"{kind} {fb:02d} - {tb:02d}",
            "bus_a": fb,
            "bus_b": tb,
            "r": r,
            "x": x,
            "b": b,
        }
        if tap is not None:
            line["tap"] = tap
        out.append(line)
    return out


def network() -> dict:
    """The network case: buses, branches, generators, loads."""
    gens = []
    for unit, bus, *_ in GENERATORS:
        p, v = SETPOINTS[unit]
        gens.append(
            {
                "uid": unit,
                "name": f"G{unit:02d}",
                "active": True,
                "bus": bus,
                "pgen": p,
                "v_set": v,
            }
        )
    demands = [
        {
            "uid": k,
            "name": f"Load {bus:02d}",
            "bus": bus,
            "p": round(p * S_BASE, 6),
            "q": round(q * S_BASE, 6),
        }
        for k, (bus, (p, q)) in enumerate(sorted(LOADS.items()), start=1)
    ]
    return {
        "options": {"name": "ieee39_tr18", "s_base": S_BASE, "f_base": F_BASE},
        "bus_array": buses(),
        "line_array": branches(),
        "generator_array": gens,
        "demand_array": demands,
    }


GEN_FIELDS = (
    "unit",
    "bus",
    "h",
    "ra",
    "xdp",
    "xqp",
    "xd",
    "xq",
    "td0p",
    "tq0p",
    "xl",
)


def machines() -> list[dict]:
    """Sixth-order machines reduced to the two-axis model (README.md)."""
    out = []
    for row in GENERATORS:
        g = dict(zip(GEN_FIELDS, row, strict=True))
        assert g["ra"] == 0.0, "the sixth-order model has no Ra"
        out.append(
            {
                "uid": g["unit"],
                "name": f"G{g['unit']:02d}",
                "generator": g["unit"],
                "mbase": S_BASE,
                "h": g["h"],
                "d": 0.0,
                "xd": g["xd"],
                "xq": g["xq"],
                "xdp": g["xdp"],
                "xqp": g["xqp"],
                # X''d = X''q <= min(X'd, X'q): with T'' -> 0 the stator
                # then sees X'd on the d axis and X'q on the q axis
                "xdpp": min(g["xdp"], g["xqp"]),
                "td0p": g["td0p"],
                "tq0p": g["tq0p"],
                "td0pp": T_SUBTRANSIENT,
                "tq0pp": T_SUBTRANSIENT,
                "swing": "power",
            }
        )
    return out


def exciters() -> list[dict]:
    """ESST1A records equal to the report's static AVR "smp_lim"."""
    return [
        {
            "uid": unit,
            "name": f"G{unit:02d}.avr",
            "generator": unit,
            "uel": 1,
            "vos": 1,
            "tr": AVR["tr"],
            "tc": AVR["tc"],
            "tb": AVR["tb"],
            "ka": AVR["ka"],
            "ta": AVR["ta"],
            # the report's Efd limiter is a non-windup limit on the
            # KA/(1 + s TA) output: ESST1A's VA limits
            "vamax": EFD_MAX,
            "vamin": EFD_MIN,
            # no VT-proportional output clamp in the report
            "vrmax": 99.0,
            "vrmin": -99.0,
            "kc": 0.0,
            "kf": 0.0,
            "tf": 1.0,
        }
        for unit, *_ in GENERATORS
    ]


def stabilizers() -> list[dict]:
    """PSS1A records equal to the report's "conv" PSS."""
    out = []
    for unit, *_ in GENERATORS:
        k, tw, t1, t2, t3, t4 = PSS[unit]
        out.append(
            {
                "uid": unit,
                "name": f"G{unit:02d}.pss",
                "generator": unit,
                "ics": 1,
                "a1": 0.0,
                "a2": 0.0,
                "t1": t1,
                "t2": t2,
                "t3": t3,
                "t4": t4,
                # washout K s TW / (1 + s TW): PSS1A's KS T5 s / (1 + s T6)
                "t5": tw,
                "t6": tw,
                "ks": k,
                "vstmax": VPSS_MAX,
                "vstmin": -VPSS_MAX,
                "vcu": 0.0,
                "vcl": 0.0,
            }
        )
    return out


def loads() -> list[dict]:
    """Constant impedance loads (report section 1.2.1, t > 0)."""
    return [
        {
            "uid": k,
            "name": f"Load {bus:02d}.zip",
            "demand": k,
            "pz": 1.0,
            "pi": 0.0,
            "pp": 0.0,
            "qz": 1.0,
            "qi": 0.0,
            "qp": 0.0,
        }
        for k, bus in enumerate(sorted(LOADS), start=1)
    ]


def dynamic(events: list[dict]) -> dict:
    """The side-car with every model; `events` is the event_array."""
    dyn: dict = {
        "version": 2,
        "source": {
            "format": "IEEE PES TR-18 MATLAB study report (Hiskens 2013)",
            "version": "2013-11-19",
            "file": "IEEE39 New England Reduced Model MATLAB study report",
        },
        "network": NET_FILE,
        "options": {"frequency_reference": "synchronous", "swing": "power"},
        "sixth_array": machines(),
        "esst1a_array": exciters(),
        "pss1a_array": stabilizers(),
        "zip_load_array": loads(),
    }
    if events:
        dyn["event_array"] = events
    return dyn


def write(name: str, data: dict) -> None:
    """Write one JSON file (json library, 2-space indent)."""
    (HERE / name).write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8")


def main() -> None:
    """Write the three case files next to this script."""
    write(NET_FILE, network())
    write("ieee39_tr18.dyn.json", dynamic([]))
    fault = [
        {
            "uid": 1,
            "name": f"fault_B{FAULT_BUS}",
            "time": FAULT_ON,
            "type": "bus_fault",
            "bus": FAULT_BUS,
            "r": 0.0,
            "x": FAULT_X,
        },
        {
            "uid": 2,
            "name": f"clear_B{FAULT_BUS}",
            "time": FAULT_OFF,
            "type": "clear_fault",
            "bus": FAULT_BUS,
        },
    ]
    write("ieee39_tr18_fault.dyn.json", dynamic(fault))


if __name__ == "__main__":
    main()
