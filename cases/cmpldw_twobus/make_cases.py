"""Write the CMPLDW two-bus play-in case.

cmpldw_twobus.json: an ideal source (bus 1, GENCLS H = 0) feeding through
a line (x = 0.05 p.u. on 100 MVA) a 100 MW, 20 Mvar demand at bus 2,
represented by the WECC composite load CMPLDW with the parameters of
Q. Huang et al., "A Reference Implementation of WECC Composite Load
Model in Matlab and GridPACK", arXiv:1708.00939 (2017), Appendix (the
CMPLDW of bus 90 of their modified IEEE 300-bus case): 50 % motor A,
30 % motor D (single-phase A/C), 20 % static.

<case>.dyn.json: voltage play-in at the source bus (event
source_voltage), the FIDVR test of the CMPLDW literature:
  - dip50: |V| = 0.5 p.u. for 0.1 s (motor D stalls),
  - dip80: |V| = 0.8 p.u. for 0.1 s (no stall),
  - fault: a bus fault at bus 2 for 0.08 s (Huang et al. Sec. V.D).
Run from this directory: python make_cases.py
"""

import json
from pathlib import Path

HERE = Path(__file__).resolve().parent

NETWORK = {
    "options": {"name": "cmpldw_twobus", "s_base": 100.0, "f_base": 60.0},
    "bus_array": [
        {"uid": 1, "name": "SRC", "type": "slack", "voltage": 1.0},
        {"uid": 2, "name": "LOAD", "type": "pq", "voltage": 1.0},
    ],
    "line_array": [
        {"uid": 1, "name": "line", "bus_a": 1, "bus_b": 2, "r": 0.005, "x": 0.05},
    ],
    "generator_array": [
        {"uid": 1, "name": "src", "bus": 1, "pgen": 0.0, "v_set": 1.0},
    ],
    "demand_array": [
        {"uid": 1, "name": "LD", "bus": 2, "p": 100.0, "q": 20.0},
    ],
}

SOURCE = {"uid": 1, "name": "src", "generator": 1, "h": 0.0, "xdp": 0.0001}

CMPLDW = {
    "uid": 1,
    "name": "cmp3",
    "demand": 1,
    "mva": -0.8,
    "bss": 0.04,
    "rfdr": 0.04,
    "xfdr": 0.04,
    "fb": 0.0,
    "xxf": 0.06,
    "tfixhs": 1.0,
    "tfixls": 1.0,
    "ltc": 0,
    "tmin": 0.9,
    "tmax": 1.1,
    "step": 0.00625,
    "vmin": 1.0,
    "vmax": 1.04,
    "tdel": 30.0,
    "ttap": 5.0,
    "rcmp": 0.0,
    "xcmp": 0.0,
    "fma": 0.5,
    "fmb": 0.0,
    "fmc": 0.0,
    "fmd": 0.3,
    "fel": 0.0,
    "pfel": 0.9,
    "vd1": 0.8,
    "vd2": 0.7,
    "frcel": 0.0,
    "pfs": 0.9,
    "p1e": 2.0,
    "p1c": 1.0,
    "p2e": 1.0,
    "p2c": 0.0,
    "pfrq": 1.0,
    "q1e": 2.0,
    "q1c": 1.0,
    "q2e": 1.0,
    "q2c": 0.0,
    "qfrq": -1.0,
    "mtpa": 3,
    "mtpb": 3,
    "mtpc": 3,
    "mtpd": 1,
}
A = {
    "lfm": 0.8,
    "rs": 0.01,
    "ls": 3.1,
    "lp": 0.1779,
    "lpp": 0.1539,
    "tpo": 1.634,
    "tppo": 0.0045,
    "h": 0.3,
    "etrq": 0.0,
    "vtr1": 0.0,
    "ttr1": 999.0,
    "ftr1": 0.0,
    "vrc1": 999.0,
    "trc1": 999.0,
    "vtr2": 0.0,
    "ttr2": 999.0,
    "ftr2": 0.0,
    "vrc2": 999.0,
    "trc2": 999.0,
}
B = {
    "lfm": 0.8,
    "rs": 0.02,
    "ls": 3.6,
    "lp": 0.18,
    "lpp": 0.18,
    "tpo": 1.6,
    "tppo": 0.02,
    "h": 0.5,
    "etrq": 2.0,
    "vtr1": 0.8,
    "ttr1": 2.0,
    "ftr1": 1.0,
    "vrc1": 1.0,
    "trc1": 999.0,
    "vtr2": 0.6,
    "ttr2": 0.16,
    "ftr2": 1.0,
    "vrc2": 999.0,
    "trc2": 999.0,
}
C = dict(B, h=0.1)
for m, d in (("a", A), ("b", B), ("c", C)):
    for k, v in d.items():
        CMPLDW[k + m] = v
CMPLDW.update(
    {
        "lfmd": 0.8,
        "comppf": 0.97,
        "vstall": 0.6,
        "rstall": 0.124,
        "xstall": 0.114,
        "tstall": 0.033,
        "frst": 0.0,
        "vrst": 0.9,
        "trst": 999.0,
        "fuvr": 0.0,
        "vtr1d": 0.0,
        "ttr1d": 0.2,
        "vtr2d": 0.0,
        "ttr2d": 5.0,
        "vc1off": 0.45,
        "vc2off": 0.35,
        "vc1on": 0.5,
        "vc2on": 0.4,
        "tth": 10.0,
        "th1t": 1.3,
        "th2t": 4.3,
        "tv": 0.05,
    }
)


def dip(level, t0=1.0, dt=0.1):
    return [
        {
            "uid": 1,
            "name": "dip",
            "time": t0,
            "type": "source_voltage",
            "bus": 1,
            "value": level,
        },
        {
            "uid": 2,
            "name": "recover",
            "time": t0 + dt,
            "type": "source_voltage",
            "bus": 1,
            "value": 1.0,
        },
    ]


CASES = {
    "dip50": dip(0.5),
    "dip80": dip(0.8),
    "fault": [
        {
            "uid": 1,
            "name": "fault",
            "time": 1.0,
            "type": "bus_fault",
            "bus": 2,
            "r": 0.0,
            "x": 0.02,
        },
        {"uid": 2, "name": "clear", "time": 1.08, "type": "clear_fault", "bus": 2},
    ],
}


def main():
    (HERE / "cmpldw_twobus.json").write_text(
        json.dumps(NETWORK, indent=2) + "\n", encoding="utf-8"
    )
    for case, events in CASES.items():
        (HERE / f"{case}.dyn.json").write_text(
            json.dumps(
                {
                    "gencls_array": [SOURCE],
                    "cmpldw_array": [CMPLDW],
                    "event_array": events,
                },
                indent=2,
            )
            + "\n",
            encoding="utf-8",
        )


if __name__ == "__main__":
    main()
