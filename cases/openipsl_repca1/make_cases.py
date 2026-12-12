"""Write the gtopt-dynamics inputs of the OpenIPSL REPCA1 plant tests.

OpenIPSL.Tests.Renewable.PSSE.PVPlant (REGCA1 + REECB1 + REPCA1 in
OpenIPSL's PV, the SMIB of OpenIPSL.Tests.BaseClasses.SMIBRenewable at
60 Hz) and its variants of reference/REPCA1_Z.mo:
  PVPlant      the test as it is (REECB1 Trv = 0: gtopt takes trv = 1e-4 s);
  PVPlantQ     plant Q control (QFunctionality 4), REECB1 Trv = 0.02 s;
  PVPlantQP    PVPlantQ with P control (PFunctionality 1, fflag);
  PVPlantV     plant V control (QFunctionality 5) with line drop
               compensation, Vref = Vcomp0 (a steady start), fflag;
  PVPlantVD    PVPlantV with reactive droop (vcflag false).
With fflag the variants set Ddn = 0 in both tools: OpenIPSL's test feeds
the plant a constant 60 Hz, gtopt measures the frequency of GEN1.
The plant measures the current from GEN1 into pwLine2 (pwCurrent) and
regulates GEN1.  Run from this directory: python make_cases.py
"""

import json
from pathlib import Path

HERE = Path(__file__).resolve().parent

NETWORK = {
    "options": {"name": "openipsl_repca1", "s_base": 100.0, "f_base": 60.0},
    "bus_array": [
        {"uid": 1, "name": "GEN1", "type": "pv", "voltage": 1.0},
        {"uid": 2, "name": "FAULT", "type": "pq", "voltage": 1.0},
        {"uid": 3, "name": "GEN2", "type": "slack", "voltage": 1.0},
    ],
    "line_array": [
        {"uid": 1, "name": "pwLine2", "bus_a": 1, "bus_b": 2,
         "r": 0.0025, "x": 0.0025},
        {"uid": 2, "name": "pwLine", "bus_a": 2, "bus_b": 3,
         "r": 0.025, "x": 0.025, "b": 0.05},
        {"uid": 3, "name": "pwLine1", "bus_a": 2, "bus_b": 3,
         "r": 0.025, "x": 0.025, "b": 0.05},
    ],
    "generator_array": [
        {"uid": 1, "name": "pV", "bus": 1, "pgen": 1.5, "v_set": 1.0},
        {"uid": 2, "name": "gENCLS2_1", "bus": 3, "pgen": -1.49880503,
         "v_set": 1.0},
    ],
}

# OpenIPSL REGCA1 defaults (PV's RenewableGenerator)
REGCA = {
    "uid": 1, "name": "RenewableGenerator", "generator": 1, "mbase": 100.0,
    "lvplsw": 1, "tg": 0.02, "rrpwr": 10.0, "brkpt": 0.9, "zerox": 0.5,
    "lvpl1": 1.22, "volim": 1.2, "lvpnt1": 0.8, "lvpnt0": 0.4,
    "iolim": -1.3, "tfltr": 0.02, "khv": 0.7, "iqrmax": 9999.0,
    "iqrmin": -9999.0,
}

# OpenIPSL REECB1 defaults, vref0 = 1 (PVPlant); QFunctionality >= 4:
# pfflag = vflag = qflag = 0, pqflag = 1 (BaseREECB default)
REECB = {
    "uid": 1, "name": "RenewableController", "generator": 1,
    "pfflag": 0, "vflag": 0, "qflag": 0, "pqflag": 1,
    "vdip": -99.0, "vup": 99.0, "trv": 0.02, "dbd1": -0.05, "dbd2": 0.05,
    "kqv": 0.0, "iqh1": 1.05, "iql1": -1.05, "vref0": 1.0, "tp": 0.05,
    "qmax": 0.436, "qmin": -0.436, "vmax": 1.1, "vmin": 0.9,
    "kqp": 0.0, "kqi": 0.1, "kvp": 0.0, "kvi": 40.0, "tiq": 0.02,
    "dpmax": 99.0, "dpmin": -99.0, "pmax": 1.0, "pmin": 0.0,
    "imax": 1.82, "tpord": 0.02,
}

# OpenIPSL REPCA1 defaults, Kp = 2 (PVPlant); Vref: see TESTS
REPCA = {
    "uid": 1, "name": "PlantController", "generator": 1, "reec": [1],
    "busr": 1, "line": 1, "line_end": 1,
    "vcflag": 1, "refflag": 0, "fflag": 0,
    "tfltr": 0.02, "kp": 2.0, "ki": 5.0, "tft": 0.0, "tfv": 0.075,
    "vfrz": 0.0, "rc": 0.0025, "xc": 0.0025, "kc": 0.02,
    "emax": 0.1, "emin": -0.1, "dbd1": 0.0, "dbd2": 0.0,
    "qmax": 0.436, "qmin": -0.436, "kpg": 0.1, "kig": 0.05, "tp": 0.25,
    "fdbd1": 0.0, "fdbd2": 0.0, "femax": 999.0, "femin": -999.0,
    "pmax": 999.0, "pmin": -999.0, "tg": 0.1, "ddn": 20.0, "dup": 0.0,
    "vref": 0.0,
}

TESTS = {
    "PVPlant": {"reecb": {"trv": 1e-4}, "repca": {}},
    "PVPlantQ": {"reecb": {}, "repca": {}},
    "PVPlantQP": {"reecb": {}, "repca": {"fflag": 1, "ddn": 0.0}},
    "PVPlantV": {"reecb": {}, "repca": {"refflag": 1, "fflag": 1,
                                        "ddn": 0.0}},
    "PVPlantVD": {"reecb": {}, "repca": {"refflag": 1, "fflag": 1,
                                         "ddn": 0.0, "vcflag": 0}},
}


def dyn_of(test: dict) -> dict:
    return {
        "network": "openipsl_repca1.json",
        "gencls_array": [
            {"uid": 1, "name": "gENCLS2_1", "generator": 2, "mbase": 100.0,
             "h": 0.0, "d": 0.0, "xdp": 0.2, "infinite_inertia": True},
        ],
        "regca_array": [REGCA],
        "reecb_array": [dict(REECB, **test["reecb"])],
        "repca_array": [dict(REPCA, **test["repca"])],
        "event_array": [
            {"uid": 1, "name": "pwFault", "time": 2.0, "type": "bus_fault",
             "bus": 2, "r": 0.5, "x": 0.5},
            {"uid": 2, "name": "pwFault_clear", "time": 2.15,
             "type": "clear_fault", "bus": 2},
        ],
    }


def main() -> None:
    (HERE / "openipsl_repca1.json").write_text(
        json.dumps(NETWORK, indent=2) + "\n", encoding="utf-8")
    for name, test in TESTS.items():
        (HERE / f"{name}.dyn.json").write_text(
            json.dumps(dyn_of(test), indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
