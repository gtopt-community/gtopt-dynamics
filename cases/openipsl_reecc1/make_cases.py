"""Write the gtopt-dynamics inputs of the OpenIPSL REECCU1 (REEC_C) tests.

OpenIPSL.Tests.Renewable.PSSE.BESSPlant (REGCA1 + REECCU1 + REPCA1 in
OpenIPSL's BESS, the SMIB of OpenIPSL.Tests.BaseClasses.SMIBRenewable at
60 Hz, the network of ../openipsl_repca1) and its variants of
reference/REECC1_Z.mo:
  BESSPlant         the test as it is (T = 999 s: the SOC does not move);
  BESSPlantSOCmin   T = 0.1 s, SOCini = 0.3: discharging at P0 = 0.015
                    p.u., the SOC reaches SOCmin = 0.2 and Ipmax drops
                    to 0, with OpenIPSL's SOC integrator started at
                    y_start = 0 (its default p00 starts the SOC at
                    SOCini - p00);
  BESSPlantSOCminAsIs  the same with OpenIPSL's y_start = p00 (OpenIPSL
                    only: the documented difference).
Run from this directory: python make_cases.py
"""

import importlib.util
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
_SPEC = importlib.util.spec_from_file_location(
    "repca1_cases", HERE.parent / "openipsl_repca1" / "make_cases.py"
)
assert _SPEC is not None and _SPEC.loader is not None
REPCA1 = importlib.util.module_from_spec(_SPEC)
_SPEC.loader.exec_module(REPCA1)

NETWORK = {
    **REPCA1.NETWORK,
    "options": dict(REPCA1.NETWORK["options"], name="openipsl_reecc1"),
}

# BESSPlant's REGCA1 (OpenIPSL defaults with the test's overrides).
# The test sets Brkpt = 0.1 below the default Zerox = 0.5, so OpenIPSL's
# LVPL (BaseClasses/LVPL.mo) is a step: 0 below 0.5 p.u., Lvpl1 above.
# gtopt requires zerox < brkpt (range.order): zerox = 0.05 keeps the
# test's Brkpt and gives the same Lvpl1 while Vt > 0.5 p.u., which holds
# here (the R = X = 0.5 p.u. fault of SMIBRenewable is shallow).
REGCA = dict(
    REPCA1.REGCA,
    tg=0.017,
    brkpt=0.1,
    zerox=0.05,
    lvpnt1=0.2,
    lvpnt0=0.05,
    iqrmax=99.0,
    iqrmin=-99.0,
    lvplsw=1,
)

# BESSPlant's REECCU1: the test's values, OpenIPSL defaults elsewhere
REECC = {
    "uid": 1,
    "name": "RenewableController",
    "generator": 1,
    "pfflag": 0,
    "vflag": 0,
    "qflag": 0,
    "pqflag": 0,
    "vdip": -99.0,
    "vup": 99.0,
    "trv": 0.01,
    "dbd1": -0.05,
    "dbd2": 0.05,
    "kqv": 15.0,
    "iqh1": 0.75,
    "iql1": -0.75,
    "vref0": 1.0,
    "tp": 0.05,
    "qmax": 0.75,
    "qmin": -0.75,
    "vmax": 1.1,
    "vmin": 0.9,
    "kqp": 0.0,
    "kqi": 1.0,
    "kvp": 0.0,
    "kvi": 1.0,
    "vref1": 0.0,
    "tiq": 0.017,
    "dpmax": 99.0,
    "dpmin": -99.0,
    "pmax": 1.0,
    "pmin": -0.667,
    "imax": 1.11,
    "tpord": 0.017,
    "vq1": 0.0,
    "iq1": 0.75,
    "vq2": 0.2,
    "iq2": 0.75,
    "vq3": 0.5,
    "iq3": 0.75,
    "vq4": 1.0,
    "iq4": 0.75,
    "vp1": 0.2,
    "ip1": 1.11,
    "vp2": 0.5,
    "ip2": 1.11,
    "vp3": 0.75,
    "ip3": 1.11,
    "vp4": 1.0,
    "ip4": 1.11,
    "t": 999.0,
    "socini": 0.5,
    "socmax": 0.8,
    "socmin": 0.2,
}

TESTS = {
    "BESSPlant": {},
    "BESSPlantSOCmin": {"t": 0.1, "socini": 0.3},
}


def dyn_of(test: dict) -> dict:
    dyn = REPCA1.dyn_of({"reecb": {}, "repca": {}})
    dyn["network"] = "openipsl_reecc1.json"
    dyn["regca_array"] = [REGCA]
    del dyn["reecb_array"]
    dyn["reecc_array"] = [dict(REECC, **test)]
    return dyn


def main() -> None:
    (HERE / "openipsl_reecc1.json").write_text(
        json.dumps(NETWORK, indent=2) + "\n", encoding="utf-8"
    )
    for name, test in TESTS.items():
        (HERE / f"{name}.dyn.json").write_text(
            json.dumps(dyn_of(test), indent=2) + "\n", encoding="utf-8"
        )


if __name__ == "__main__":
    main()
