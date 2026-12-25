#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Reduce IEEE 39 (cases/pf2gtopt_ieee39) to 18 buses with gtopt's reducer.

The partition is fixed (9 HV groups + the 9 generator buses 30-38, see
README.md); the corridor equivalents are gtopt_reduce_network's own
``aggregate_lines`` (series-parallel reactance, loss-preserving R).  A
single-member corridor keeps its member's tap and charging (it is the
same element); a multi-member corridor gets the sum of its members'
charging.  Branches inside a group are dropped, as the reducer does.

Writes ``ieee39_r18.net.json`` (stability network case) and
``ieee39_r18.network_map.json`` .

    python3 -I make_case.py --gtopt-scripts <gtopt>/scripts
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
FULL = HERE.parent / "pf2gtopt_ieee39" / "IEEE_39.net.json"

# representative bus uid -> member full buses
GROUPS: dict[int, list[int]] = {
    39: [1, 9, 39],
    2: [2, 3, 25],
    6: [4, 5, 6, 7, 8],
    10: [10, 11, 12, 13],
    14: [14, 15],
    16: [16, 17, 18, 21, 24],
    19: [19, 20],
    22: [22, 23],
    26: [26, 27, 28, 29],
}
GEN_BUSES = [30, 31, 32, 33, 34, 35, 36, 37, 38]


def cluster_of_bus() -> dict[int, int]:
    out: dict[int, int] = {}
    for rep, members in GROUPS.items():
        for b in members:
            out[b] = rep
    for b in GEN_BUSES:
        out[b] = b
    return out


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--gtopt-scripts", type=Path, required=True)
    args = ap.parse_args()
    sys.path.insert(0, str(args.gtopt_scripts))
    from gtopt_reduce_network._aggregate import aggregate_lines

    full = json.loads(FULL.read_text(encoding="utf-8"))
    cl = cluster_of_bus()
    if sorted(cl) != sorted(b["uid"] for b in full["bus_array"]):
        raise SystemExit("partition does not cover the 39 buses")
    lines = full["line_array"]
    by_uid = {ln["uid"]: ln for ln in lines}
    agg, linemap = aggregate_lines(
        [ln["uid"] for ln in lines],
        [ln["bus_a"] for ln in lines],
        [ln["bus_b"] for ln in lines],
        [ln["x"] for ln in lines],
        [ln["r"] for ln in lines],
        [9999.0] * len(lines),
        [9999.0] * len(lines),
        cl,
        next_line_uid=101,
    )
    red_lines = []
    for a in agg:
        rec: dict = {
            "uid": a.uid,
            "name": a.name,
            "bus_a": a.bus_a_uid,
            "bus_b": a.bus_b_uid,
            "r": a.resistance,
            "x": a.reactance,
            "b": sum(by_uid[m].get("b", 0.0) for m in a.absorbed),
        }
        if len(a.absorbed) == 1:
            m = by_uid[a.absorbed[0]]
            if "tap" in m and (not a.absorbed_forward or a.absorbed_forward[0]):
                rec["tap"] = m["tap"]
        red_lines.append(rec)

    reps = sorted(set(cl.values()))
    full_bus = {b["uid"]: b for b in full["bus_array"]}
    red_buses = []
    for r in reps:
        b = {"uid": r, "name": f"R{r}", "voltage": full_bus[r].get("voltage", 345.0)}
        if any(full_bus[m].get("type") == "slack" for m, g in cl.items() if g == r):
            b["type"] = "slack"
        red_buses.append(b)
    reduced = {
        "options": {"name": "IEEE_39_r18", "s_base": 100.0, "f_base": 60.0},
        "bus_array": red_buses,
        "line_array": red_lines,
        "generator_array": [
            {**g, "bus": cl[g["bus"]]} for g in full["generator_array"]
        ],
        "demand_array": [{**d, "bus": cl[d["bus"]]} for d in full["demand_array"]],
    }
    netmap = {
        "name": "ieee39_r18",
        "bus_array": [{"full_uid": b, "reduced_uid": cl[b]} for b in sorted(cl)],
        "line_array": sorted(
            (
                {"full_uid": row.original_line_uid}
                if row.equivalent_line_uid is None
                else {
                    "full_uid": row.original_line_uid,
                    "reduced_uid": row.equivalent_line_uid,
                }
                for row in linemap
            ),
            key=lambda e: e["full_uid"],
        ),
        "generator_array": [
            {"full_uid": g["uid"], "reduced_uid": g["uid"]}
            for g in full["generator_array"]
        ],
        "demand_array": [
            {"full_uid": d["uid"], "reduced_uid": d["uid"]}
            for d in full["demand_array"]
        ],
    }
    (HERE / "ieee39_r18.net.json").write_text(
        json.dumps(reduced, indent=1) + "\n", encoding="utf-8"
    )
    (HERE / "ieee39_r18.network_map.json").write_text(
        json.dumps(netmap, indent=1) + "\n", encoding="utf-8"
    )
    print(f"{len(red_buses)} buses, {len(red_lines)} corridors")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
