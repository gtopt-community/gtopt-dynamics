"""Build the WECC 240 UFLS variant: wecc240_ufls.dyn.json + ufls.json.

The machines of wecc240.dyn.json, a double unit trip at 1 s (g4131_H,
7418.7 MW, and g5031_H, 5976.0 MW: 13.4 GW, 9.7 % of the 138.8 GW
load) and four UFLS stages of 5 % at 59.5 / 59.3 / 59.1 / 58.9 Hz,
0.3 s delay, on the ten largest demands (the settings of the IEEE 39
UFLS study, cases/ieee39_ufls).  Purpose: the root re-arm band
(`root_rearm_tol`) on a large case with relays.  Re-run after changing
the settings: python3 make_ufls.py
"""

import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
TRIPS = ("g4131_H", "g5031_H")
STAGES = ((59.5, 0.05), (59.3, 0.05), (59.1, 0.05), (58.9, 0.05))
DELAY = 0.3
N_LOADS = 10


def main() -> None:
    net = json.loads((HERE / "wecc240.net.json").read_text(encoding="utf-8"))
    dyn = json.loads((HERE / "wecc240.dyn.json").read_text(encoding="utf-8"))
    by_name = {g["name"]: g for g in net["generator_array"]}
    dyn["event_array"] = [
        {
            "uid": k,
            "name": f"trip_{name}",
            "time": 1.0,
            "type": "generator_trip",
            "generator": by_name[name]["uid"],
        }
        for k, name in enumerate(TRIPS, start=1)
    ]
    dyn["protection_files"] = ["ufls.json"]
    loads = sorted(net["demand_array"], key=lambda d: -d["p"])[:N_LOADS]
    edac = []
    for d in sorted(loads, key=lambda d: d["uid"]):
        for s, (f_hz, frac) in enumerate(STAGES, start=1):
            edac.append(
                {
                    "uid": len(edac) + 1,
                    "name": f"UFLS_{d['name']}_s{s}",
                    "scheme": "ufls",
                    "stage": s,
                    "demand": d["uid"],
                    "f_hz": f_hz,
                    "delay": DELAY,
                    "breaker_time": 0.0,
                    "shed_fraction": frac,
                }
            )
    (HERE / "wecc240_ufls.dyn.json").write_text(
        json.dumps(dyn, indent=2) + "\n", encoding="utf-8"
    )
    (HERE / "ufls.json").write_text(
        json.dumps({"version": 1, "edac_array": edac}, indent=2) + "\n",
        encoding="utf-8",
    )


if __name__ == "__main__":
    main()
