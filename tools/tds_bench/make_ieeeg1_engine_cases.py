"""IEEEG1 native-vs-graph timing cases (options.ieeeg1_engine).

w179: cases/andes_wecc179/wecc179_ieeeg1.dyn.json (29 IEEEG1) as is;
w240: cases/psid_wecc240 with IEEEG1 on every GENROU (103) instead of
TGOV1, and a 100 ms bolted fault at bus 1001.  Writes
w{179,240}_ieeeg1_{native,graph}.dyn.json into OUT_DIR.

    python make_ieeeg1_engine_cases.py CASES_DIR OUT_DIR
"""

import json
import sys
from pathlib import Path

IEEEG1 = {
    "k": 20.0, "t1": 0.1, "t2": 0.0, "t3": 0.2, "uo": 1.0, "uc": -1.0,
    "pmax": 50.0, "pmin": -50.0, "t4": 0.1, "k1": 0.0, "k2": 0.0,
    "t5": 0.0, "k3": 0.0, "k4": 0.0, "t6": 0.0, "k5": 0.3, "k6": 0.0,
    "t7": 8.72, "k7": 0.7, "k8": 0.0,
}  # fmt: skip


def write(d: dict, out: Path, stem: str) -> None:
    """One file per engine."""
    for eng in ("native", "graph"):
        d.setdefault("options", {})["ieeeg1_engine"] = eng
        with open(out / f"{stem}_{eng}.dyn.json", "w", encoding="utf-8") as f:
            json.dump(d, f, indent=1)


def main() -> None:
    """Entry point."""
    cases, out = Path(sys.argv[1]), Path(sys.argv[2])
    out.mkdir(parents=True, exist_ok=True)
    with open(cases / "psid_wecc240/wecc240.dyn.json", encoding="utf-8") as f:
        d = json.load(f)
    d.pop("tgov1_array", None)
    d["ieeeg1_array"] = [
        {"uid": i, "name": f"G1 {g['generator']}", "generator": g["generator"]} | IEEEG1
        for i, g in enumerate(d["genrou_array"], start=1)
    ]
    d["event_array"] = [
        {"uid": 1, "name": "fault", "time": 1.0, "type": "bus_fault",
         "bus": 1001, "r": 0.0, "x": 0.01},
        {"uid": 2, "name": "clear", "time": 1.1, "type": "clear_fault",
         "bus": 1001},
    ]  # fmt: skip
    write(d, out, "w240_ieeeg1")
    with open(cases / "andes_wecc179/wecc179_ieeeg1.dyn.json", encoding="utf-8") as f:
        write(json.load(f), out, "w179_ieeeg1")
    print(len(d["ieeeg1_array"]), "IEEEG1 in w240")


if __name__ == "__main__":
    main()
