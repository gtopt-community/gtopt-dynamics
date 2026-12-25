# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Write the A&F 9-bus unbalanced-fault cases (gtopt inputs).

Network and machines of cases/ieee9_classical; sequence data
ieee9.sc.json (X2 = X'd, Δ–YN step-up transformers, line Z0 = 3·Z1).
Every case: a fault at t = 1 s cleared at 1.083 s by opening line 5-7.

- ieee9_<type>_b7: a fault of each type at bus 7 (3ph, 2phg, 2ph, 1ph);
- ieee9_1ph_l57: a 1F-T at the midpoint of line 5-7 (line_fault).

    python make_cases.py
"""

from __future__ import annotations

import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
BASE = HERE.parent / "ieee9_classical"


def ev(uid, name, t, typ, **kw):
    e = {"uid": uid, "name": name, "time": t, "type": typ}
    e.update(kw)
    return e


def write(name, events):
    dyn = json.loads((BASE / "ieee9.dyn.json").read_text())
    dyn["event_array"] = events
    (HERE / f"{name}.dyn.json").write_text(json.dumps(dyn, indent=1) + "\n")


def main() -> None:
    trip = ev(3, "open_L5-7", 1.083, "line_trip", line=6)
    for kind in ("3ph", "2phg", "2ph", "1ph"):
        write(
            f"ieee9_{kind}_b7",
            [
                ev(1, "fault_B7", 1.0, "bus_fault", bus=7, fault_type=kind),
                ev(2, "clear_B7", 1.083, "clear_fault", bus=7),
                trip,
            ],
        )
    write(
        "ieee9_1ph_l57",
        [
            ev(
                1,
                "fault_L5-7",
                1.0,
                "line_fault",
                line=6,
                fraction=0.5,
                fault_type="1ph",
            ),
            ev(2, "clear_L5-7", 1.083, "clear_fault", line=6),
            trip,
        ],
    )


if __name__ == "__main__":
    main()
