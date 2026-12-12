"""Build the IEEE 39 UFLS study side-car from cases/pf2gtopt_ieee39.

GENCLS machines of the pf2gtopt case (H, X'd from Athay et al. 1979 via
Pai 1989) plus a TGOV1 governor per unit (5 % droop on the unit's
rating, 10 % headroom) and the UFLS library `ufls.json`.  Re-run after
changing the settings: python3 make_case.py
"""

import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
SRC = HERE.parent / "pf2gtopt_ieee39"

# Governor droop on the unit rating; rating = the load-flow dispatch
# (G 01, the slack, 1526.74 MW in the load flow of the DGS case; G 02 is
# scheduled at 0 MW, its rating is its IEEE 39 dispatch of 520.81 MW,
# Athay et al. 1979).  Spinning reserve: none (governor limit `vmax` =
# the dispatch), the 0 % reserve case of Li et al. 2020 (Sec. V-A).
RATING_P = {1: 1526.74, 2: 520.81}
DROOP = 0.05
RESERVE = 0.0
# Inertia scale of the `_hli` variant: Li et al. 2020, Fig. 12 (830 MW,
# stage-by-stage, digitized in li2020/), falls 0.478 Hz between 1.056 s
# and 1.556 s, an initial RoCoF of -0.957 Hz/s, i.e. a total
# sum(H S) = 830 MW * 60 Hz / (2 * 0.957 Hz/s) = 26 019 MW s against the
# 78 270 MW s of this case (Athay et al. data): 0.3324.
K_H_LI = 0.3324
# above the load-flow round-off of the initial valve position [p.u.]
VMAX_TOL = 1e-6


def main() -> None:
    net = json.loads((SRC / "IEEE_39.net.json").read_text(encoding="utf-8"))
    dyn = json.loads((SRC / "IEEE_39.dyn.json").read_text(encoding="utf-8"))
    sbase = net["options"]["s_base"]
    mbase = {g["generator"]: g.get("mbase", sbase) for g in dyn["gencls_array"]}
    tgov = []
    for k, g in enumerate(net["generator_array"], start=1):
        p = RATING_P.get(g["uid"], g["pgen"])
        dispatch = p if g["uid"] != 2 else 0.0
        mb = mbase[g["uid"]]
        tgov.append(
            {
                "uid": k,
                "name": f"{g['name']}.gov",
                "generator": g["uid"],
                # droop DROOP on the rating, expressed on mbase
                "r": DROOP * mb / p,
                "t1": 0.5,
                "vmax": ((dispatch + (RESERVE * p)) / mb) + VMAX_TOL,
                "vmin": 0.0,
                "t2": 3.0,
                "t3": 10.0,
                "dt": 0.0,
            }
        )
    out = {
        "version": 2,
        "network": "../pf2gtopt_ieee39/IEEE_39.net.json",
        # Li et al.'s scheme is pickup thresholds and delays only (Table
        # I): the stages reset at the threshold (no dropout differential)
        "options": {**dyn.get("options", {}), "relay_f_dropout_hz": 0.0},
        "gencls_array": dyn["gencls_array"],
        "tgov1_array": tgov,
        "event_array": [
            {
                "uid": 1,
                "name": "trip_G09",
                "time": 1.0,
                "type": "generator_trip",
                "generator": 9,
            }
        ],
        "protection_files": ["ufls.json"],
        "provenance_array": dyn.get("provenance_array", []),
    }
    (HERE / "ieee39_ufls.dyn.json").write_text(
        json.dumps(out, indent=2) + "\n", encoding="utf-8"
    )
    # variant with the inertia of Li et al.'s model: every H scaled so the
    # initial RoCoF of the 830 MW trip matches their Fig. 12
    hli = json.loads(json.dumps(out))
    for g in hli["gencls_array"]:
        g["h"] = round(g["h"] * K_H_LI, 4)
    (HERE / "ieee39_ufls_hli.dyn.json").write_text(
        json.dumps(hli, indent=2) + "\n", encoding="utf-8"
    )

    # UFLS table on every load: (stage, f [Hz], share of the initial load,
    # delay [s]): the conventional stage scheme of C. Li et al., IEEE Trans.
    # PWRS 35(2), 2020, doi:10.1109/TPWRS.2019.2943150, Sec. V-A, Table I
    # (four 7 % stages at 59.5/59.3/59.1/58.9 Hz with 0.3 s delay, and the
    # long-time stage 5: 2.5 % at 59.5 Hz after 10 s)
    stages = [
        (1, 59.5, 0.07, 0.3),
        (2, 59.3, 0.07, 0.3),
        (3, 59.1, 0.07, 0.3),
        (4, 58.9, 0.07, 0.3),
        (5, 59.5, 0.025, 10.0),
    ]
    rows = []
    uid = 1
    for d in net["demand_array"]:
        for stage, f_hz, share, delay in stages:
            rows.append(
                {
                    "uid": uid,
                    "name": f"UFLS_{d['name']}_s{stage}",
                    "scheme": "ufls",
                    "stage": stage,
                    "demand": d["uid"],
                    "f_hz": f_hz,
                    "delay": delay,
                    "breaker_time": 0.0,
                    "shed_fraction": share,
                }
            )
            uid += 1
    lib = {"version": 1, "edac_array": rows}
    (HERE / "ufls.json").write_text(json.dumps(lib, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
