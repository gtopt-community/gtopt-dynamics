"""Write the gtopt-dynamics inputs of the REECB1 SMIB tests.

REGCA1 + REECB1 on the network of OpenIPSL's REECA1 unit tests with
their eight data sets (reference/REECB1_Z.mo): the network and the
REGCA1 data are those of ../openipsl_reeca1/make_cases.py, the REECB1
record is its REECA1 record without VDL1/VDL2, Vref1, Thld/Thld2, Iqfrz
and PFLAG.  Run from this directory: python make_cases.py
"""

import importlib.util
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
_SPEC = importlib.util.spec_from_file_location(
    "reeca1_cases", HERE.parent / "openipsl_reeca1" / "make_cases.py"
)
assert _SPEC is not None and _SPEC.loader is not None
REECA1 = importlib.util.module_from_spec(_SPEC)
_SPEC.loader.exec_module(REECA1)

NOT_IN_REECB = {"pflag", "vref1", "iqfrz", "thld", "thld2"} | {
    f"{n}{k}" for n in ("vq", "iq", "vp", "ip") for k in range(1, 5)
}


def dyn_of(test: dict) -> dict:
    dyn = REECA1.dyn_of(test)
    dyn["network"] = "openipsl_reecb1.json"
    reeca = dyn.pop("reeca_array")[0]
    dyn["reecb_array"] = [{k: v for k, v in reeca.items() if k not in NOT_IN_REECB}]
    return dyn


def main() -> None:
    net = dict(REECA1.NETWORK)
    net["options"] = dict(net["options"], name="openipsl_reecb1")
    (HERE / "openipsl_reecb1.json").write_text(
        json.dumps(net, indent=2) + "\n", encoding="utf-8"
    )
    for name, test in REECA1.TESTS.items():
        (HERE / f"{name}.dyn.json").write_text(
            json.dumps(dyn_of(test), indent=2) + "\n", encoding="utf-8"
        )


if __name__ == "__main__":
    main()
