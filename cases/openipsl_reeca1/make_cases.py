"""Write the gtopt-dynamics inputs of the OpenIPSL REECA1 SMIB tests.

openipsl_reeca1.json: the network of OpenIPSL.Tests.BaseClasses.SMIB
(60 Hz, as SMIBREECA1); one <test>.dyn.json per unit test, with the
REGCA1 / REECA1 data of SMIBREECA1 and the overrides of the test.
Run from this directory: python make_cases.py
"""

import json
from pathlib import Path

HERE = Path(__file__).resolve().parent

NETWORK = {
    "options": {"name": "openipsl_reeca1", "s_base": 100.0, "f_base": 60.0},
    "bus_array": [
        {"uid": 1, "name": "GEN1", "type": "pv", "voltage": 1.0},
        {"uid": 2, "name": "LOAD", "type": "pq", "voltage": 1.0},
        {"uid": 3, "name": "SHUNT", "type": "pq", "voltage": 1.0},
        {"uid": 4, "name": "FAULT", "type": "pq", "voltage": 1.0},
        {"uid": 5, "name": "GEN2", "type": "slack", "voltage": 1.0},
    ],
    "line_array": [
        {"uid": 1, "name": "pwLine", "bus_a": 1, "bus_b": 2, "r": 0.001, "x": 0.2},
        {"uid": 2, "name": "pwLine1", "bus_a": 2, "bus_b": 3, "r": 0.0005, "x": 0.1},
        {"uid": 3, "name": "pwLine2", "bus_a": 3, "bus_b": 5, "r": 0.0005, "x": 0.1},
        {"uid": 4, "name": "pwLine3", "bus_a": 2, "bus_b": 4, "r": 0.0005, "x": 0.1},
        {"uid": 5, "name": "pwLine4", "bus_a": 4, "bus_b": 5, "r": 0.0005, "x": 0.1},
    ],
    "generator_array": [
        {"uid": 1, "name": "wind", "bus": 1, "pgen": 40.0, "v_set": 1.0},
        {"uid": 2, "name": "G2", "bus": 5, "pgen": 10.01711, "v_set": 1.0},
    ],
    "demand_array": [
        {"uid": 1, "name": "constantLoad", "bus": 2, "p": 50.0, "q": 10.0}
    ],
}

REGCA = {
    "uid": 1,
    "name": "RenewableGenerator",
    "generator": 1,
    "mbase": 100.0,
    "lvplsw": 0,
    "tg": 0.02,
    "rrpwr": 10.0,
    "brkpt": 0.9,
    "zerox": 0.5,
    "lvpl1": 1.22,
    "volim": 2.0,
    "lvpnt1": 0.3,
    "lvpnt0": 0.2,
    "iolim": -1.3,
    "tfltr": 0.02,
    "khv": 0.7,
    "iqrmax": 999.0,
    "iqrmin": -999.0,
}

REECA = {
    "uid": 1,
    "name": "RenewableController",
    "generator": 1,
    "pfflag": 0,
    "vflag": 0,
    "qflag": 0,
    "pflag": 0,
    "pqflag": 1,
    "vdip": 0.9,
    "vup": 1.1,
    "trv": 0.02,
    "dbd1": 0.0,
    "dbd2": 0.0,
    "kqv": 5.0,
    "iqh1": 1.5,
    "iql1": -1.5,
    "vref0": 0.0,
    "iqfrz": 0.0,
    "thld": 0.0,
    "thld2": 0.0,
    "tp": 0.05,
    "qmax": 0.5,
    "qmin": -0.5,
    "vmax": 1.1,
    "vmin": 0.9,
    "kqp": 0.0,
    "kqi": 0.1,
    "kvp": 0.0,
    "kvi": 0.0,
    "vref1": 0.0,
    "tiq": 0.02,
    "dpmax": 99.0,
    "dpmin": -99.0,
    "pmax": 1.0,
    "pmin": 0.0,
    "imax": 1.1,
    "tpord": 0.04,
}
for k in range(1, 5):
    REECA[f"vq{k}"] = [0.0, 0.5, 1.0, 2.0][k - 1]
    REECA[f"iq{k}"] = 1.5
for k in range(1, 5):
    REECA[f"vp{k}"] = [0.0, 0.5, 1.0, 2.0][k - 1]
    REECA[f"ip{k}"] = 1.5

# QFunctionality of OpenIPSL's Wind: 1 constant Q, 2 local V, 3 V/Q
QFUNC = {1: (0, 0), 2: (0, 1), 3: (1, 1)}  # (vflag, qflag)

TESTS = {
    "CurrentLimitP": {"pqflag": 1, "kqv": 5.0, "xf": 0.15},
    "CurrentLimitQ": {"pqflag": 0, "kqv": 2.0, "xf": 0.05},
    "CurrentLimitCircle": {
        "pqflag": 0, "kqv": 0.0, "vdip": -99.0, "vup": 99.0, "xf": 0.2,
    },
    "VoltageDipInjection": {
        "pqflag": 1, "kqv": 0.5, "vref0": 1.05, "tiq": 10.0, "xf": 0.25,
    },
    "VoltageDipTiqHold": {"pqflag": 1, "kqv": 0.0, "xf": 0.25},
    "VoltageControl": {
        "pqflag": 0, "kqv": 0.0, "vdip": -99.0, "vup": 99.0, "xf": 0.1,
        "qfunc": 2, "kvp": 0.5, "kvi": 120.0,
    },
    "VoltageControlP": {
        "pqflag": 1, "kqv": 0.0, "vdip": -99.0, "vup": 99.0, "xf": 0.1,
        "qfunc": 2, "kvp": 0.5, "kvi": 120.0,
    },
    "VoltageQControl": {
        "pqflag": 0, "kqv": 0.0, "vdip": -99.0, "vup": 99.0, "xf": 0.1,
        "qfunc": 3, "kqp": 0.5, "kqi": 20.0, "kvp": 0.5, "kvi": 120.0,
    },
}


def dyn_of(test: dict) -> dict:
    reeca = dict(REECA)
    t = dict(test)
    xf = t.pop("xf")
    vflag, qflag = QFUNC[t.pop("qfunc", 1)]
    reeca.update(t, vflag=vflag, qflag=qflag)
    return {
        "network": "openipsl_reeca1.json",
        "gencls_array": [
            {
                "uid": 1, "name": "gENCLS", "generator": 2, "mbase": 100.0,
                "h": 0.0, "d": 0.0, "xdp": 0.2, "infinite_inertia": True,
            }
        ],
        "regca_array": [REGCA],
        "reeca_array": [reeca],
        "event_array": [
            {"uid": 1, "name": "pwFault", "time": 2.0, "type": "bus_fault",
             "bus": 4, "r": xf / 10.0, "x": xf},
            {"uid": 2, "name": "pwFault_clear", "time": 2.15,
             "type": "clear_fault", "bus": 4},
        ],
    }


def main() -> None:
    (HERE / "openipsl_reeca1.json").write_text(
        json.dumps(NETWORK, indent=2) + "\n", encoding="utf-8")
    for name, test in TESTS.items():
        (HERE / f"{name}.dyn.json").write_text(
            json.dumps(dyn_of(test), indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
