"""Build the IEEE 39 UFLS study side-car from cases/pf2gtopt_ieee39.

GENCLS machines and load models (exp_load) of the pf2gtopt case (H, X'd
from Athay et al. 1979 via Pai 1989) plus a TGOV1 governor per unit (5 % droop on the unit's
rating, 10 % headroom) and the UFLS library `ufls.json`.  Re-run after
changing the settings: python3 make_case.py
"""

import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
SRC = HERE.parent / "pf2gtopt_ieee39"

# Governor droop on the unit rating; rating = the load-flow dispatch
# (G 02, the slack as in DIgSILENT's report, Sec. 2.1.2: 523.353 MW in
# the load flow of the DGS case, rounded up to 0.01 MW so `vmax` holds
# it; the other units: their pgen, G 01 = 1000 MW).  Spinning reserve:
# none (governor limit `vmax` = the dispatch), the 0 % reserve case of
# Li et al. 2020 (Sec. V-A).
RATING_P = {2: 523.36}
DROOP = 0.05
RESERVE = 0.0
# Inertia scale of the `_hli` variant: Li et al. 2020, Fig. 12 (830 MW,
# stage-by-stage, read off the figure), falls 0.478 Hz between 1.056 s
# and 1.556 s, an initial RoCoF of -0.957 Hz/s, i.e. a total
# sum(H S) = 830 MW * 60 Hz / (2 * 0.957 Hz/s) = 26 019 MW s against the
# 78 270 MW s of this case (Athay et al. data): 0.3324.
K_H_LI = 0.3324
# above the load-flow round-off of the initial valve position [p.u.]
VMAX_TOL = 1e-6


def governors(net: dict, dyn: dict) -> list[dict]:
    """One TGOV1 per unit: DROOP on its rating, `vmax` at its dispatch."""
    sbase = net["options"]["s_base"]
    mbase = {g["generator"]: g.get("mbase", sbase) for g in dyn["gencls_array"]}
    tgov = []
    for k, g in enumerate(net["generator_array"], start=1):
        p = RATING_P.get(g["uid"], g["pgen"])
        mb = mbase[g["uid"]]
        tgov.append(
            {
                "uid": k,
                "name": f"{g['name']}.gov",
                "generator": g["uid"],
                # droop DROOP on the rating, expressed on mbase
                "r": DROOP * mb / p,
                "t1": 0.5,
                "vmax": ((p + (RESERVE * p)) / mb) + VMAX_TOL,
                "vmin": 0.0,
                "t2": 3.0,
                "t3": 10.0,
                "dt": 0.0,
            }
        )
    return tgov


def ufls_library(net: dict) -> dict:
    """The stepped UFLS of Li et al. 2020 on every load."""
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
    return {"version": 1, "edac_array": rows}


def main() -> None:
    """Write the two study side-cars and the UFLS library."""
    net = json.loads((SRC / "IEEE_39.net.json").read_text(encoding="utf-8"))
    dyn = json.loads((SRC / "IEEE_39.dyn.json").read_text(encoding="utf-8"))
    out = {
        "version": 2,
        "network": "../pf2gtopt_ieee39/IEEE_39.net.json",
        # Li et al.'s scheme gives pickup thresholds and delays only (Table
        # I); the stages reset with the relay's dropout differential (the
        # default, options.relay_f_dropout_hz, docs/protections.md §3):
        # a reset at the threshold made them chatter (~300 pickup / reset
        # per run).  `--relay-reset-band 0` restores that reset.
        "options": dict(dyn.get("options", {})),
        "gencls_array": dyn["gencls_array"],
        # the base case's load model (pf2gtopt: the DGS TypLod), so this
        # study and its base simulate the same loads
        "exp_load_array": dyn.get("exp_load_array", []),
        "tgov1_array": governors(net, dyn),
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
    (HERE / "ufls.json").write_text(
        json.dumps(ufls_library(net), indent=2) + "\n", encoding="utf-8"
    )


if __name__ == "__main__":
    main()
