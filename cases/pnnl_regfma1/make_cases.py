"""Write the gtopt-dynamics inputs of PNNL's seven REGFM_A1 validation cases.

pnnl_regfma1.json: PNNL's two-bus network (S_b = 0.1 MVA, 60 Hz): the
converter at bus 401, the line R = 0.001248, X = 0.02497 p.u., and bus
601, an ideal source whose voltage or frequency steps (events
source_voltage / source_frequency).  One <case>.dyn.json per case with the
REGFM_A1 data of PNNL's PSS/E case (OpenIPSL.Tests.GFCs.GFMs.REGFMA1.PNNL).

reference/pnnl_<case>.csv: PNNL's PSS/E 36.4 results (BSD-3-Clause,
reference/LICENSE.md), converted from OpenIPSL's Resources/data/
PNNL-Reference/<case>.txt; columns t [s], P, Q, V, I [p.u. on 0.1 MVA],
SPD [p.u.].

Run from this directory: python make_cases.py [<OpenIPSL checkout>]
(the reference CSVs are rewritten only when the checkout is given).
reference/openipsl_<case>.csv: OpenIPSL's result of the same cases in
OpenModelica 1.27.1 (reference/run_openmodelica.sh), the seven above
with the clamp and the fault cases of VARIANTS with the virtual
resistor or no limiter.
"""

import csv
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent

NETWORK = {
    "options": {"name": "pnnl_regfma1", "s_base": 0.1, "f_base": 60.0},
    "bus_array": [
        {"uid": 401, "name": "B401", "type": "pv", "voltage": 1.0},
        {"uid": 601, "name": "B601", "type": "slack", "voltage": 1.0},
    ],
    "line_array": [
        {
            "uid": 1,
            "name": "line",
            "bus_a": 401,
            "bus_b": 601,
            "r": 0.001248,
            "x": 0.02497,
        },
    ],
    "generator_array": [
        {"uid": 1, "name": "GFC", "bus": 401, "pgen": 0.06, "v_set": 1.0},
        {"uid": 2, "name": "grid", "bus": 601, "pgen": 0.0, "v_set": 1.0},
    ],
}

REGFMA1 = {
    "uid": 1,
    "name": "GFC",
    "generator": 1,
    "mbase": 0.1,
    "qvflag": 1,
    "vflag": 1,
    "re": 0.03,
    "xl": 0.15,
    "mp": 0.01,
    "mq": 0.05,
    "tpf": 0.01,
    "tqf": 0.01,
    "tvf": 0.01,
    "emax": 1.15,
    "emin": 0.0,
    "kpv": 0.0,
    "kiv": 5.86,
    "pmax": 0.9,
    "pmin": 0.0,
    "kppmax": 0.01,
    "kipmax": 0.1,
    "qmax": 0.44,
    "qmin": -0.44,
    "kpqmax": 3.0,
    "kiqmax": 20.0,
    "imax": 2.0,
    "current_limiter": "clamp",
}

GRID = {"uid": 1, "name": "grid", "generator": 2, "h": 0.0, "xdp": 0.0001}

# PNNL's playback steps bus 601 at 3 s (PSS/E's first sample with the
# step is 3.003 s); the faults are PSS/E's tf1 / tf2.
T_STEP = 3.0
RF_LO = 0.001 / 2.304  # 0.001 ohm at 0.48 kV, p.u. on 0.1 MVA
RF_HI = 0.032 / 2.304


def source(kind, value):
    return [
        {
            "uid": 1,
            "name": kind,
            "time": T_STEP,
            "type": kind,
            "bus": 601,
            "value": value,
        },
    ]


def fault(rf, t1, t2):
    return [
        {
            "uid": 1,
            "name": "fault",
            "time": t1,
            "type": "bus_fault",
            "bus": 401,
            "r": rf,
            "x": 0.0,
        },
        {"uid": 2, "name": "clear", "time": t2, "type": "clear_fault", "bus": 401},
    ]


CASES = {
    "VoltStepDown": source("source_voltage", 0.95),
    "VoltStepUp": source("source_voltage", 1.05),
    "FreqStepDown": source("source_frequency", 59.8),
    "FreqStepUp": source("source_frequency", 60.2),
    "Fault01s": fault(RF_LO, 3.003, 3.1038),
    "Fault05s": fault(RF_LO, 3.003, 3.5028),
    "Fault05sHI": fault(RF_HI, 3.003, 3.5028),
}


# The fault cases with OpenIPSL's other current limiters (reference/
# PNNL_Limiters.mo); compared with OpenIPSL only (PSS/E's REGFMA1 has the
# clamp alone).
VARIANTS = {
    "Fault01sVR": ("Fault01s", "virtual_resistor"),
    "Fault05sVR": ("Fault05s", "virtual_resistor"),
    "Fault05sHIVR": ("Fault05sHI", "virtual_resistor"),
    "Fault05sHINoLimit": ("Fault05sHI", "none"),
}


def write_json(path, data):
    path.write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8")


def convert_reference(openipsl):
    src = Path(openipsl) / "OpenIPSL" / "Resources" / "data" / "PNNL-Reference"
    for case in CASES:
        rows = []
        with (src / f"{case}.txt").open(encoding="utf-8") as fh:
            for line in fh:
                if line[:1] in "#d" or not line.strip():
                    continue
                rows.append(next(csv.reader([line])))
        out = HERE / "reference" / f"pnnl_{case}.csv"
        with out.open("w", newline="", encoding="utf-8") as fh:
            w = csv.writer(fh)
            w.writerow(["t", "P", "Q", "V", "I", "SPD"])
            w.writerows(rows)


def main():
    write_json(HERE / "pnnl_regfma1.json", NETWORK)
    for case, events in CASES.items():
        write_json(
            HERE / f"{case}.dyn.json",
            {
                "gencls_array": [GRID],
                "regfma1_array": [REGFMA1],
                "event_array": events,
            },
        )
    for case, (base, limiter) in VARIANTS.items():
        write_json(
            HERE / f"{case}.dyn.json",
            {
                "gencls_array": [GRID],
                "regfma1_array": [REGFMA1 | {"current_limiter": limiter}],
                "event_array": CASES[base],
            },
        )
    if len(sys.argv) > 1:
        convert_reference(sys.argv[1])


if __name__ == "__main__":
    main()
