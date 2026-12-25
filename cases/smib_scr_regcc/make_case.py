"""Write the SMIB weak-grid sweep of a REGC_C converter: SCR 3 -> 1.5.

A 100 MW (100 MVA) GFL plant, REGC_C (inner current loops, PLL) +
REEC_D, behind a step-up transformer X 0.1 p.u. at a 220 kV POI fed
from an infinite source through a line of reactance X_g:
SCR = S''k(POI) / P = (S_base / X_g) / P, so X_g = 1 / SCR [p.u. on
100 MVA] (the source's X'd 1e-4 p.u. aside).  AT IBR 2026 (CNE) Art.
4-8 asks SCR >= 3 and ESCR >= 1.5 at the POI of a GFL IBR; below them
gtopt_dyn --short-circuit --scr warns that the RMS model is not
reliable and recommends an EMT study.

Files: scr_<k>.json (k = 3.0, 2.5, 2.0, 1.5), regcc.sc.json (POI = the
220 kV bus for --scr), regcc.dyn.json (a 3-phase
fault at the POI, X_f = 0.05 p.u., 150 ms).  The plant starts at
P = 0.8 p.u. (80 MW) with |V(POI)| = 1 p.u. (the plant also
supplies the line's reactive power).
Run from this directory: python make_case.py
"""

import cmath
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
SCRS = (3.0, 2.5, 2.0, 1.5)
P0 = 0.8  # [p.u. on 100 MVA]
X_TR = 0.1  # [p.u.]


def lv_voltage(x_g: float) -> float:
    """|V| at the converter bus for P0 with |V(POI)| = 1 p.u. [p.u.]."""
    # the POI angle for P0 into a 1 p.u. source through x_g
    d = cmath.asin(P0 * x_g).real
    v_poi = cmath.rect(1.0, d)
    i = (v_poi - 1.0) / (1j * x_g)  # POI -> source
    return abs(v_poi + 1j * X_TR * i)


def network(scr: float) -> dict:
    x_g = 1.0 / scr
    return {
        "options": {"name": f"smib_scr_{scr}", "s_base": 100, "f_base": 50},
        "bus_array": [
            {"uid": 1, "name": "INF", "type": "slack", "voltage": 220.0},
            {"uid": 2, "name": "POI", "type": "pq", "voltage": 220.0},
            {"uid": 3, "name": "LV", "type": "pv", "voltage": 33.0},
        ],
        "line_array": [
            {
                "uid": 1,
                "name": "GRID",
                "bus_a": 2,
                "bus_b": 1,
                "r": 0.0,
                "x": round(x_g, 6),
            },
            {"uid": 2, "name": "TR", "bus_a": 3, "bus_b": 2, "r": 0.0, "x": X_TR},
        ],
        "generator_array": [
            {"uid": 1, "name": "GINF", "bus": 1, "pgen": 0, "v_set": 1.0},
            {
                "uid": 2,
                "name": "PV",
                "bus": 3,
                "pgen": P0 * 100,
                "v_set": round(lv_voltage(x_g), 7),
            },
        ],
    }


DYN = {
    "gencls_array": [
        {"uid": 1, "name": "INFS", "generator": 1, "h": 0.0, "xdp": 0.0001}
    ],
    "regcc_array": [
        {
            "uid": 1,
            "name": "PV",
            "generator": 2,
            "mbase": 100.0,
            "rrpwr": 10.0,
            "tfltr": 0.02,
            "iqrmax": 999.0,
            "iqrmin": -999.0,
            "xe": 0.15,
            "re": 0.005,
            "te": 0.005,
            "rateflg": 0,
            "imax": 1.1,
            "kip": 3.0,
            "kii": 20.0,
            "kppll": 30.0,
            "kipll": 300.0,
            "wmax": 31.4159,
            "wmin": -31.4159,
            "vdip": 0.2,
        }
    ],
    "reecd_array": [
        {
            "uid": 1,
            "name": "REEC",
            "generator": 2,
            "pfflag": 0,
            "vflag": 1,
            "qflag": 1,
            "pqflag": 0,
            "vdip": 0.9,
            "vup": 1.1,
            "trv": 0.02,
            "dbd1": -0.05,
            "dbd2": 0.05,
            "kqv": 2.0,
            "iqh1": 1.1,
            "iql1": -1.1,
            "vref0": 0.0,
            "tp": 0.05,
            "qmax": 0.5,
            "qmin": -0.5,
            "vmax": 1.1,
            "vmin": 0.9,
            "kqp": 0.0,
            "kqi": 0.1,
            "kvp": 1.0,
            "kvi": 20.0,
            "vref1": 0.0,
            "tiq": 0.02,
            "dpmax": 99.0,
            "dpmin": -99.0,
            "pmax": 1.0,
            "pmin": 0.0,
            "imax": 1.1,
            "tpord": 0.02,
            "rc": 0.0,
            "xc": 0.0,
            "kc": 0.0,
            "tr1": 0.02,
            "ke": 0.0,
            "vblkl": -1.0,
            "vblkh": 99.0,
            "tblkdelay": 0.0,
        }
    ],
    "event_array": [
        {
            "uid": 1,
            "name": "fault",
            "time": 0.5,
            "type": "bus_fault",
            "bus": 2,
            "x": 0.05,
        },
        {"uid": 2, "name": "clear", "time": 0.65, "type": "clear_fault", "bus": 2},
    ],
}


# Short-circuit side-car: the plant (100 MVA rating) with its POI at the
# 220 kV bus 2, so that --scr measures S''k where the design puts it
# (without it the POI is the plant's own 33 kV bus, behind the
# transformer).
SC = {
    "sc_machine_array": [
        {
            "uid": 1,
            "name": "PV",
            "generator": 2,
            "kind": "full_converter",
            "sn_mva": 100.0,
            "p_rated_mw": 100.0,
            "poi": 2,
        }
    ]
}


def main() -> None:
    (HERE / "regcc.sc.json").write_text(
        json.dumps(SC, indent=2) + "\n", encoding="utf-8"
    )
    for scr in SCRS:
        (HERE / f"scr_{scr}.json").write_text(
            json.dumps(network(scr), indent=2) + "\n", encoding="utf-8"
        )
    (HERE / "regcc.dyn.json").write_text(
        json.dumps(DYN, indent=2) + "\n", encoding="utf-8"
    )


if __name__ == "__main__":
    main()
