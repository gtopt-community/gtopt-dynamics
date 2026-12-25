#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""IEEE 39 (New England) as DIgSILENT's PowerFactory report specifies it.

Source: DIgSILENT GmbH, "39 Bus New England System" (PowerFactory model
description, Rev.2).  The report is not copied here.  Every number below
is transcribed from its tables (network data of [1] = Athay, Podmore, Virmani, IEEE
Trans. PAS-98(2), 1979, as the report gives them):

* Table 1 loads, Table 2 dispatch (G 02 the slack), Table 3 lines and
  Table 5 transformers (100 MVA base, MATPOWER convention: tap at the
  from bus);
* Table 8 machines (machine base; x''d = x''q): the sixth-order
  standard model (``sixth_array``) for G 01 - G 09, GENSAL for G 10 (a
  salient-pole machine in PowerFactory, T'q0 = 0); no saturation data;
* Table 9 IEEE T1 exciters (G 02 - G 10; G 01 constant excitation),
  saturation SE(Efd) = A exp(B Efd) through (E1, Se1), (E2, Se2);
* Sec. 2.2.1 loads: P ~ U^1, Q ~ U^2 in 0.8 - 1.2 p.u., constant
  impedance outside -> exp_load np = 1, nq = 2, vlow = 0.8, vhigh = 1.2
  ;
* governors (IEEE G1 / G3): types only, no parameters -> not modelled;
  PSSs disabled in the report -> none.

Writes the network, the dynamic side-car (and its GENROU variant, the
model-equivalence check) and one event side-car per report study case
(Sec. 3.2.1).  Re-run: python3 make_case.py
"""

from __future__ import annotations

import json
import math
from pathlib import Path

HERE = Path(__file__).resolve().parent
NAME = "ieee39_digsilent_ref"
SOURCE = (
    "DIgSILENT GmbH, '39 Bus New England System' (PowerFactory, Rev.2)"
)

# Table 1: load, bus, P [MW], Q [Mvar]
LOADS = [
    (3, 322.0, 2.4),
    (4, 500.0, 184.0),
    (7, 233.8, 84.0),
    (8, 522.0, 176.0),
    (12, 7.5, 88.0),
    (15, 320.0, 153.0),
    (16, 329.0, 32.3),
    (18, 158.0, 30.0),
    (20, 628.0, 103.0),
    (21, 274.0, 115.0),
    (23, 247.5, 84.6),
    (24, 308.6, -92.2),
    (25, 224.0, 47.2),
    (26, 139.0, 17.0),
    (27, 281.0, 75.5),
    (28, 206.0, 27.6),
    (29, 283.5, 26.9),
    (31, 9.2, 4.6),
    (39, 1104.0, 250.0),
]

# Table 2: unit, bus, P [MW] (the slack: Table 11, 520.81), V [p.u.]
UNITS = [
    (1, 39, 1000.0, 1.0300),
    (2, 31, 520.81, 0.9820),
    (3, 32, 650.0, 0.9831),
    (4, 33, 632.0, 0.9972),
    (5, 34, 508.0, 1.0123),
    (6, 35, 650.0, 1.0493),
    (7, 36, 560.0, 1.0635),
    (8, 37, 540.0, 1.0278),
    (9, 38, 830.0, 1.0265),
    (10, 30, 250.0, 1.0475),
]
SLACK_UNIT = 2

# Table 3: from, to, R, X, B [p.u., 100 MVA]
LINES = [
    (1, 2, 0.0035, 0.0411, 0.6987),
    (1, 39, 0.0010, 0.0250, 0.7500),
    (2, 3, 0.0013, 0.0151, 0.2572),
    (2, 25, 0.0070, 0.0086, 0.1460),
    (3, 4, 0.0013, 0.0213, 0.2214),
    (3, 18, 0.0011, 0.0133, 0.2138),
    (4, 5, 0.0008, 0.0128, 0.1342),
    (4, 14, 0.0008, 0.0129, 0.1382),
    (5, 6, 0.0002, 0.0026, 0.0434),
    (5, 8, 0.0008, 0.0112, 0.1476),
    (6, 7, 0.0006, 0.0092, 0.1130),
    (6, 11, 0.0007, 0.0082, 0.1389),
    (7, 8, 0.0004, 0.0046, 0.0780),
    (8, 9, 0.0023, 0.0363, 0.3804),
    (9, 39, 0.0010, 0.0250, 1.2000),
    (10, 11, 0.0004, 0.0043, 0.0729),
    (10, 13, 0.0004, 0.0043, 0.0729),
    (13, 14, 0.0009, 0.0101, 0.1723),
    (14, 15, 0.0018, 0.0217, 0.3660),
    (15, 16, 0.0009, 0.0094, 0.1710),
    (16, 17, 0.0007, 0.0089, 0.1342),
    (16, 19, 0.0016, 0.0195, 0.3040),
    (16, 21, 0.0008, 0.0135, 0.2548),
    (16, 24, 0.0003, 0.0059, 0.0680),
    (17, 18, 0.0007, 0.0082, 0.1319),
    (17, 27, 0.0013, 0.0173, 0.3216),
    (21, 22, 0.0008, 0.0140, 0.2565),
    (22, 23, 0.0006, 0.0096, 0.1846),
    (23, 24, 0.0022, 0.0350, 0.3610),
    (25, 26, 0.0032, 0.0323, 0.5130),
    (26, 27, 0.0014, 0.0147, 0.2396),
    (26, 28, 0.0043, 0.0474, 0.7802),
    (26, 29, 0.0057, 0.0625, 1.0290),
    (28, 29, 0.0014, 0.0151, 0.2490),
]

# Table 5: from, to, R, X [p.u., 100 MVA], tap at the from bus
TRANSFORMERS = [
    (12, 11, 0.0016, 0.0435, 1.006),
    (12, 13, 0.0016, 0.0435, 1.006),
    (6, 31, 0.0000, 0.0250, 1.070),
    (10, 32, 0.0000, 0.0200, 1.070),
    (19, 33, 0.0007, 0.0142, 1.070),
    (20, 34, 0.0009, 0.0180, 1.009),
    (22, 35, 0.0000, 0.0143, 1.025),
    (23, 36, 0.0005, 0.0272, 1.000),
    (25, 37, 0.0006, 0.0232, 1.025),
    (2, 30, 0.0000, 0.0181, 1.025),
    (29, 38, 0.0008, 0.0156, 1.025),
    (19, 20, 0.0007, 0.0138, 1.060),
]

# Sec. 1 nominal voltages: 345 kV except these
BUS_KV = {12: 138.0, 20: 230.0, **{b: 16.5 for b in range(30, 39)}}

# Table 8: unit, Sr [MVA], H [s], x'd, x'q, xd, xq, T'd0, T'q0, xl, x'',
# T''d0, T''q0 (machine base; Ra = 0).  G 05 is two parallel 300 MVA
# machines in PowerFactory (Table 8 lists one; 2 x 300 MVA transformer,
# Sec. 2.2.1 and Table 6; the DGS of the same model has ngnum = 2 at
# 254 MW each; Table 7 H = 26.0 s on 100 MVA = 4.333 s x 600 MVA): one
# equivalent machine of 600 MVA, the same per-unit values.
MACHINES = [
    (
        1,
        10000.0,
        5.000,
        0.6000,
        0.8000,
        2.0000,
        1.9000,
        7.000,
        0.7000,
        0.3000,
        0.4000,
        0.050,
        0.035,
    ),
    (
        2,
        700.0,
        4.329,
        0.4879,
        1.1900,
        2.0650,
        1.9740,
        6.560,
        1.5000,
        0.2450,
        0.3500,
        0.050,
        0.035,
    ),
    (
        3,
        800.0,
        4.475,
        0.4248,
        0.7008,
        1.9960,
        1.8960,
        5.700,
        1.5000,
        0.2432,
        0.3600,
        0.050,
        0.035,
    ),
    (
        4,
        800.0,
        3.575,
        0.3488,
        1.3280,
        2.0960,
        2.0640,
        5.690,
        1.5000,
        0.2360,
        0.2800,
        0.050,
        0.035,
    ),
    (
        5,
        600.0,
        4.333,
        0.3960,
        0.4980,
        2.0100,
        1.8600,
        5.400,
        0.4400,
        0.1620,
        0.2670,
        0.050,
        0.035,
    ),
    (
        6,
        800.0,
        4.350,
        0.4000,
        0.6512,
        2.0320,
        1.9280,
        7.300,
        0.4000,
        0.1792,
        0.3200,
        0.050,
        0.035,
    ),
    (
        7,
        700.0,
        3.771,
        0.3430,
        1.3020,
        2.0650,
        2.0440,
        5.660,
        1.5000,
        0.2254,
        0.3080,
        0.050,
        0.035,
    ),
    (
        8,
        700.0,
        3.471,
        0.3990,
        0.6377,
        2.0300,
        1.9600,
        6.700,
        0.4100,
        0.1960,
        0.3150,
        0.050,
        0.035,
    ),
    (
        9,
        1000.0,
        3.450,
        0.5700,
        0.5870,
        2.1060,
        2.0500,
        4.790,
        1.9600,
        0.2980,
        0.4500,
        0.050,
        0.035,
    ),
]
# G 10, salient pole: Sr, H, x'd, xd, xq, T'd0, xl, x'', T''d0, T''q0
SALIENT = (
    10,
    1000.0,
    4.200,
    0.3100,
    1.0000,
    0.6900,
    10.200,
    0.1250,
    0.2500,
    0.050,
    0.035,
)

# Table 9: unit, Ka, Ta, Vrmin, Vrmax, Ke, Te, Kf, Tf, Se1, Se2, E1, E2
AVRS = [
    (
        2,
        6.2,
        0.05,
        -1.0,
        1.0,
        -0.6330,
        0.405,
        0.0570,
        0.500,
        0.660,
        0.880,
        3.036437,
        4.048583,
    ),
    (
        3,
        5.0,
        0.06,
        -1.0,
        1.0,
        -0.0198,
        0.500,
        0.0800,
        1.000,
        0.130,
        0.340,
        2.342286,
        3.123048,
    ),
    (
        4,
        5.0,
        0.06,
        -1.0,
        1.0,
        -0.0525,
        0.500,
        0.0800,
        1.000,
        0.080,
        0.314,
        2.868069,
        3.824092,
    ),
    (
        5,
        40.0,
        0.02,
        -10.0,
        10.0,
        1.0000,
        0.785,
        0.0300,
        1.000,
        0.070,
        0.910,
        3.926702,
        5.235602,
    ),
    (
        6,
        5.0,
        0.02,
        -1.0,
        1.0,
        -0.0419,
        0.471,
        0.0754,
        1.246,
        0.064,
        0.251,
        3.586801,
        4.782401,
    ),
    (
        7,
        40.0,
        0.02,
        -6.5,
        6.5,
        1.0000,
        0.730,
        0.0300,
        1.000,
        0.530,
        0.740,
        2.801724,
        3.735632,
    ),
    (
        8,
        5.0,
        0.02,
        -1.0,
        1.0,
        -0.0470,
        0.528,
        0.0854,
        1.260,
        0.072,
        0.282,
        3.191489,
        4.255319,
    ),
    (
        9,
        40.0,
        0.02,
        -10.5,
        10.5,
        1.0000,
        1.400,
        0.0300,
        1.000,
        0.620,
        0.850,
        4.256757,
        5.675676,
    ),
    (
        10,
        5.0,
        0.06,
        -1.0,
        1.0,
        -0.0485,
        0.250,
        0.0400,
        1.000,
        0.080,
        0.260,
        3.546099,
        4.728132,
    ),
]

# Sec. 3.2.1 study cases: name, fault bus, tripped line (from, to) or
# None, clearing time [s] after the fault, report verdict
STUDIES = [
    ("fault_bus16_stable", 16, None, 0.180, "stable"),
    ("fault_bus16_unstable", 16, None, 0.200, "unstable"),
    ("fault_bus31_stable", 31, None, 0.210, "stable"),
    ("fault_bus31_unstable", 31, None, 0.230, "unstable (G 02)"),
    ("fault_line02_03_stable", 2, (2, 3), 0.230, "stable"),
    ("fault_line02_03_unstable", 2, (2, 3), 0.250, "unstable (G 09)"),
]
T_FAULT = 1.0


def bus_name(b: int) -> str:
    """PowerFactory bus name."""
    return f"Bus {b:02d}"


def network() -> dict:
    """The load-flow case (Tables 1, 2, 3, 5)."""
    buses = []
    for b in range(1, 40):
        rec: dict = {"uid": b, "name": bus_name(b), "voltage": BUS_KV.get(b, 345.0)}
        if b == UNITS[SLACK_UNIT - 1][1]:
            rec["type"] = "slack"
        buses.append(rec)
    lines = []
    for k, (a, b, r, x, bc) in enumerate(LINES, start=1):
        lines.append(
            {
                "uid": k,
                "name": f"Line {a:02d} - {b:02d}",
                "bus_a": a,
                "bus_b": b,
                "r": r,
                "x": x,
                "b": bc,
            }
        )
    for k, (a, b, r, x, tap) in enumerate(TRANSFORMERS, start=len(LINES) + 1):
        lines.append(
            {
                "uid": k,
                "name": f"Trf {a:02d} - {b:02d}",
                "bus_a": a,
                "bus_b": b,
                "r": r,
                "x": x,
                "tap": tap,
            }
        )
    gens = [
        {
            "uid": u,
            "name": f"G {u:02d}",
            "active": True,
            "bus": b,
            "pgen": p,
            "v_set": v,
        }
        for u, b, p, v in UNITS
    ]
    demands = [
        {"uid": k, "name": f"Load {b:02d}", "bus": b, "p": p, "q": q}
        for k, (b, p, q) in enumerate(LOADS, start=1)
    ]
    return {
        "options": {"name": NAME, "s_base": 100.0, "f_base": 60.0},
        "bus_array": buses,
        "line_array": lines,
        "generator_array": gens,
        "demand_array": demands,
    }


def saturation(se1: float, se2: float, e1: float, e2: float) -> tuple[float, float]:
    """A, B of SE(Efd) = A exp(B Efd) through (E1, Se1), (E2, Se2)."""
    b = math.log(se2 / se1) / (e2 - e1)
    return se2 / math.exp(b * e2), b


def provenance(array: str, uid: int, table: str) -> dict:
    """Where a record's parameters come from (report table)."""
    return {"array": array, "uid": uid, "block": table, "notes": [SOURCE]}


MACHINE_FIELDS = (
    "generator", "mbase", "h", "xdp", "xqp", "xd", "xq", "td0p", "tq0p",
    "xl", "xdpp", "td0pp", "tq0pp",
)  # fmt: skip
SALIENT_FIELDS = (
    "generator", "mbase", "h", "xdp", "xd", "xq", "td0p", "xl", "xdpp",
    "td0pp", "tq0pp",
)  # fmt: skip
AVR_FIELDS = (
    "generator", "ka", "ta", "vrmin", "vrmax", "ke", "te", "kf", "tf",
    "se1", "se2", "e1", "e2",
)  # fmt: skip


def machine_records(model: str) -> list[dict]:
    """G 01 - G 09: the sixth-order model, or GENROU (no leakage use in
    the sixth-order model; GENROU takes xl, Ra = 0)."""
    out = []
    for row in MACHINES:
        m = dict(zip(MACHINE_FIELDS, row, strict=True))
        u = m["generator"]
        xl = m.pop("xl")
        rec = {"uid": u, "name": f"G {u:02d}", **m, "d": 0.0}
        if model == "genrou":
            rec |= {"xl": xl, "ra": 0.0}
        out.append(rec)
    return out


def gensal_record() -> dict:
    """G 10, the salient-pole machine."""
    m = dict(zip(SALIENT_FIELDS, SALIENT, strict=True))
    u = m["generator"]
    return {"uid": 1, "name": f"G {u:02d}", **m, "d": 0.0, "ra": 0.0}


def avr_records() -> list[dict]:
    """IEEE T1 of G 02 - G 10 (Table 9), exponential saturation."""
    out = []
    for k, row in enumerate(AVRS, start=1):
        a = dict(zip(AVR_FIELDS, row, strict=True))
        sat_a, sat_b = saturation(a.pop("se1"), a.pop("se2"), a.pop("e1"), a.pop("e2"))
        u = a["generator"]
        out.append(
            {"uid": k, "name": f"G {u:02d}.avr", **a, "tr": 0.0}
            | {"sat_a": sat_a, "sat_b": sat_b}
        )
    return out


def load_records() -> list[dict]:
    """P ~ U, Q ~ U^2 in 0.8 - 1.2 p.u., constant impedance outside."""
    return [
        {
            "uid": k,
            "name": f"Load {b:02d}",
            "demand": k,
            "np": 1.0,
            "nq": 2.0,
            "vlow": 0.8,
            "vhigh": 1.2,
        }
        for k, (b, _, _) in enumerate(LOADS, start=1)
    ]


def dynamics(model: str) -> dict:
    """The side-car; ``model`` sixth (report) | genrou (equivalence)."""
    machines = machine_records(model)
    gensal = gensal_record()
    avrs = avr_records()
    loads = load_records()
    prov = [provenance(f"{model}_array", m["uid"], "Table 8") for m in machines]
    prov.append(provenance("gensal_array", 1, "Table 8 (salient pole)"))
    prov += [provenance("ieeet1_array", a["uid"], "Table 9") for a in avrs]
    prov += [
        provenance("exp_load_array", x["uid"], "Sec. 2.2.1, Eqs. (1)-(2)")
        for x in loads
    ]
    return {
        "version": 2,
        "network": f"{NAME}.net.json",
        f"{model}_array": machines,
        "gensal_array": [gensal],
        "ieeet1_array": avrs,
        "exp_load_array": loads,
        "provenance_array": prov,
        "unmapped_array": [
            {
                "block": "IEEE G1 governor",
                "reason": "type only in the report (Sec. 2.2.5), no parameters",
                "count": 8,
                "units": [f"G {u:02d}" for u in range(2, 10)],
            },
            {
                "block": "IEEE G3 governor",
                "reason": "type only in the report (Sec. 2.2.5), no parameters",
                "count": 1,
                "units": ["G 10"],
            },
            {
                "block": "PSS",
                "reason": "disabled in the report (Sec. 2.2.4)",
                "count": 9,
                "units": [f"G {u:02d}" for u in range(2, 11)],
            },
        ],
    }


def study(fault_bus: int, line: tuple[int, int] | None, t_clear: float) -> dict:
    """A fault at ``T_FAULT``, cleared (and the line tripped) after
    ``t_clear``."""
    t_off = T_FAULT + t_clear
    ev = [
        {
            "uid": 1,
            "name": "fault",
            "time": T_FAULT,
            "type": "bus_fault",
            "bus": fault_bus,
        },
        {
            "uid": 2,
            "name": "clear",
            "time": t_off,
            "type": "clear_fault",
            "bus": fault_bus,
        },
    ]
    if line is not None:
        uid = 1 + [row[:2] for row in LINES].index(line)
        ev.append(
            {"uid": 3, "name": "trip", "time": t_off, "type": "line_trip", "line": uid}
        )
    return {"version": 2, "event_array": ev}


def write(path: Path, data: dict) -> None:
    """JSON through the json module."""
    path.write_text(json.dumps(data, indent=1) + "\n", encoding="utf-8")


def main() -> None:
    """Write the network, the two side-cars and the study events."""
    write(HERE / f"{NAME}.net.json", network())
    write(HERE / f"{NAME}.dyn.json", dynamics("sixth"))
    write(HERE / f"{NAME}_genrou.dyn.json", dynamics("genrou"))
    studies = HERE / "studies"
    studies.mkdir(exist_ok=True)
    for name, bus, line, t_clear, _ in STUDIES:
        write(studies / f"{name}.json", study(bus, line, t_clear))


if __name__ == "__main__":
    main()
