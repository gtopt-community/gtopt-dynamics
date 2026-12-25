# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Write the Kundur two-area unbalanced-fault cases (gtopt inputs).

The models of cases/kundur_k2a/k2a.dyn.json with other events, and the
sequence data k2a.sc.json:

- G1..G4: X2 = X''d = 0.25 p.u. on 900 MVA, unearthed (behind the delta
  of the step-up transformer);
- T1..T4: Dyn (delta on the generator side = bus_a, HV star solidly
  earthed), 900 MVA;
- lines: Z0 = 3·Z1 (the side-car default, written out here).

Events (fault on circuit 1 of line 7-8, at 5 % from bus 7, t = 1 s,
cleared after 100 ms):

- k2a_1ft_spr: 1F-T, the faulted pole opens at both ends, the fault
  extinguishes during the dead time, single-pole reclose after 0.8 s;
- k2a_1ft_3pr: 1F-T, three-pole opening and reclose after 0.8 s;
- k2a_1ft_spr_fail: 1F-T, single-pole reclose onto the persisting
  fault, three-pole trip 100 ms later (definitive);
- k2a_<type>_trip: a fault of each type cleared by the three-pole trip
  of the circuit (no reclose): the CCT cases of cct_sweep.py.

    python make_cases.py
"""

from __future__ import annotations

import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
BASE = HERE.parent / "kundur_k2a"

LINE = 3  # L7-8-1
T_F = 1.0
T_C = 1.1
T_R = 1.9


def event(uid, name, t, typ, **kw):
    e = {"uid": uid, "name": name, "time": t, "type": typ}
    e.update(kw)
    return e


def fault(kind):
    return event(
        1,
        f"{kind}_L7-8-1",
        T_F,
        "line_fault",
        line=LINE,
        fraction=0.05,
        fault_type=kind,
    )


def write(name, events):
    dyn = json.loads((BASE / "k2a.dyn.json").read_text())
    dyn["event_array"] = events
    (HERE / f"{name}.dyn.json").write_text(json.dumps(dyn, indent=1) + "\n")


def main() -> None:
    net = json.loads((BASE / "k2a.json").read_text())
    dyn = json.loads((BASE / "k2a.dyn.json").read_text())
    sc = {
        "sc_machine_array": [
            {
                "uid": g["generator"],
                "name": f"G{g['generator']}.sc",
                "generator": g["generator"],
                "kind": "synchronous",
                "sn_mva": g["mbase"],
                "xdpp": g["xdpp"],
                "x2": g["xdpp"],
                "ra": 0.0,
            }
            for g in dyn["sixth_array"]
        ],
        "sc_transformer_array": [
            {
                "uid": ln["uid"],
                "name": f"{ln['name']}.sc",
                "line": ln["uid"],
                "vector_group": "Dyn",
                "sn_mva": 900.0,
            }
            for ln in net["line_array"]
            if ln["name"].startswith("T")
        ],
        "sc_line_array": [
            {
                "uid": ln["uid"],
                "name": f"{ln['name']}.sc",
                "line": ln["uid"],
                "r0": round(3 * ln["r"], 9),
                "x0": round(3 * ln["x"], 9),
            }
            for ln in net["line_array"]
            if ln["name"].startswith("L")
        ],
    }
    (HERE / "k2a.sc.json").write_text(json.dumps(sc, indent=1) + "\n")
    clr = event(3, "clear_L7-8-1", T_C, "clear_fault", line=LINE)
    write(
        "k2a_1ft_spr",
        [
            fault("1ph"),
            event(2, "pole_open", T_C, "pole_open", line=LINE),
            clr,
            event(4, "pole_close", T_R, "pole_close", line=LINE),
        ],
    )
    write(
        "k2a_1ft_3pr",
        [
            fault("1ph"),
            event(2, "trip", T_C, "line_trip", line=LINE),
            clr,
            event(4, "reclose", T_R, "line_close", line=LINE),
        ],
    )
    write(
        "k2a_1ft_spr_fail",
        [
            fault("1ph"),
            event(2, "pole_open", T_C, "pole_open", line=LINE),
            event(4, "pole_close", T_R, "pole_close", line=LINE),
            event(5, "trip", T_R + 0.1, "line_trip", line=LINE),
            event(6, "clear", T_R + 0.1, "clear_fault", line=LINE),
        ],
    )
    for kind in ("3ph", "2phg", "2ph", "1ph"):
        write(
            f"k2a_{kind}_trip",
            [
                fault(kind),
                event(2, "trip", T_C, "line_trip", line=LINE),
                clr,
            ],
        )


if __name__ == "__main__":
    main()
