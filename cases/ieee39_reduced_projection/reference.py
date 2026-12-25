#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Independent reference of the IEEE 39 reduced -> full round trip.

A plain numpy Newton-Raphson (polar, MATPOWER pi model: tap and shift at
bus_a, half the charging per end on the series side of the tap) solves
the reduced network for each operating point, projects the dispatch on
the full network with the §4.7 rule (1:1 units and demands here) and
solves the full network.  Writes ``reference.csv`` (one row per
operating point and corridor), ``reference_summary.csv`` and the
projected full network of the 5 % load point
(``ieee39_load105_projected.net.json``); the C++
test (test_network_projection.cpp) checks gtopt-dynamics's projection
against them.  Nothing here is shared with the C++ code.

    python3 -I reference.py
"""

from __future__ import annotations

import csv
import json
import math
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
FULL = HERE.parent / "pf2gtopt_ieee39" / "IEEE_39.net.json"
RED = HERE / "ieee39_r18.net.json"
MAP = HERE / "ieee39_r18.network_map.json"


def ybus(case: dict) -> tuple[np.ndarray, dict[int, int]]:
    ix = {b["uid"]: i for i, b in enumerate(case["bus_array"])}
    n = len(ix)
    y = np.zeros((n, n), dtype=complex)
    for ln in case["line_array"]:
        if not ln.get("active", True):
            continue
        f, t = ix[ln["bus_a"]], ix[ln["bus_b"]]
        ys = 1.0 / complex(ln["r"], ln["x"])
        bc = ln.get("b", 0.0) or 0.0
        tau = ln.get("tap", 1.0) or 1.0
        th = math.radians(ln.get("shift", 0.0) or 0.0)
        tc = tau * complex(math.cos(th), math.sin(th))
        y[f, f] += (ys + 1j * bc / 2) / tau**2
        y[f, t] += -ys / tc.conjugate()
        y[t, f] += -ys / tc
        y[t, t] += ys + 1j * bc / 2
    for b in case["bus_array"]:
        i = ix[b["uid"]]
        y[i, i] += (
            complex(b.get("g_shunt", 0.0) or 0.0, b.get("b_shunt", 0.0) or 0.0)
            / case["options"]["s_base"]
        )
    return y, ix


def newton(case: dict, tol: float = 1e-12) -> dict:
    sb = case["options"]["s_base"]
    y, ix = ybus(case)
    n = len(ix)
    p = np.zeros(n)
    q = np.zeros(n)
    vset = np.ones(n)
    kind = ["pq"] * n
    for g in case["generator_array"]:
        i = ix[g["bus"]]
        p[i] += g["pgen"] / sb
        if g.get("v_set") is not None:
            vset[i] = g["v_set"]
            kind[i] = "pv"
        else:
            q[i] += (g.get("qgen") or 0.0) / sb
    for d in case["demand_array"]:
        i = ix[d["bus"]]
        p[i] -= d["p"] / sb
        q[i] -= d["q"] / sb
    for b in case["bus_array"]:
        if b.get("type") == "slack":
            kind[ix[b["uid"]]] = "slack"
    vm = np.where(np.array(kind) == "pq", 1.0, vset)
    va = np.zeros(n)
    pvpq = [i for i in range(n) if kind[i] != "slack"]
    pq = [i for i in range(n) if kind[i] == "pq"]
    for it in range(30):
        v = vm * np.exp(1j * va)
        s = v * np.conj(y @ v)
        mis = np.concatenate([(s.real - p)[pvpq], (s.imag - q)[pq]])
        if np.max(np.abs(mis)) < tol:
            break
        dv = np.diag(v)
        ibus = y @ v
        ds_dva = 1j * dv @ np.conj(np.diag(ibus) - y @ dv)
        ds_dvm = dv @ np.conj(y @ np.diag(v / np.abs(v))) + np.conj(
            np.diag(ibus)
        ) @ np.diag(v / np.abs(v))
        j = np.block(
            [
                [ds_dva.real[np.ix_(pvpq, pvpq)], ds_dvm.real[np.ix_(pvpq, pq)]],
                [ds_dva.imag[np.ix_(pq, pvpq)], ds_dvm.imag[np.ix_(pq, pq)]],
            ]
        )
        dx = np.linalg.solve(j, -mis)
        va[pvpq] += dx[: len(pvpq)]
        vm[pq] += dx[len(pvpq) :]
    else:
        raise RuntimeError("no convergence")
    v = vm * np.exp(1j * va)
    s = v * np.conj(y @ v) * sb
    slack = next(i for i in range(n) if kind[i] == "slack")
    flows = {}
    for ln in case["line_array"]:
        if not ln.get("active", True):
            flows[ln["uid"]] = (0.0, 0.0)
            continue
        f, t = ix[ln["bus_a"]], ix[ln["bus_b"]]
        ys = 1.0 / complex(ln["r"], ln["x"])
        bc = ln.get("b", 0.0) or 0.0
        tau = ln.get("tap", 1.0) or 1.0
        th = math.radians(ln.get("shift", 0.0) or 0.0)
        tc = tau * complex(math.cos(th), math.sin(th))
        i_f = (ys + 1j * bc / 2) / tau**2 * v[f] - ys / tc.conjugate() * v[t]
        i_t = -ys / tc * v[f] + (ys + 1j * bc / 2) * v[t]
        flows[ln["uid"]] = (
            (v[f] * np.conj(i_f)).real * sb,
            (v[t] * np.conj(i_t)).real * sb,
        )
    load_at_slack = sum(d["p"] for d in case["demand_array"] if ix[d["bus"]] == slack)
    other_gen_at_slack = 0.0
    return {
        "ix": ix,
        "v": v,
        "flows": flows,
        "slack": slack,
        "slack_p": s[slack].real + load_at_slack - other_gen_at_slack,
        "iterations": it,
        "losses": sum(a + b for a, b in flows.values()),
    }


def operating_point(red: dict, op: str) -> dict:
    case = json.loads(json.dumps(red))
    if op == "load105":
        for d in case["demand_array"]:
            d["p"] *= 1.05
            d["q"] *= 1.05
        for g in case["generator_array"]:
            g["pgen"] *= 1.05
    elif op == "g10_off":
        # a unit that is not the slack (G 02) goes out: commitment
        case["generator_array"] = [g for g in case["generator_array"] if g["uid"] != 10]
    return case


def project(full: dict, red_case: dict, red_sol: dict, netmap: dict) -> dict:
    """§4.7 with 1:1 units/demands: P, Q, status and v_set of the reduced
    dispatch; the slack's P is the reduced solution's (an initial guess)."""
    case = json.loads(json.dumps(full))
    gens = {g["uid"]: g for g in red_case["generator_array"]}
    red_slack_bus = red_case["bus_array"][red_sol["slack"]]["uid"]
    out = []
    for g in case["generator_array"]:
        if g["uid"] not in gens:
            continue
        rg = gens[g["uid"]]
        g["pgen"] = red_sol["slack_p"] if rg["bus"] == red_slack_bus else rg["pgen"]
        out.append(g)
    case["generator_array"] = out
    dems = {d["uid"]: d for d in red_case["demand_array"]}
    for d in case["demand_array"]:
        d["p"] = dems[d["uid"]]["p"]
        d["q"] = dems[d["uid"]]["q"]
    return case


def main() -> int:
    full = json.loads(FULL.read_text(encoding="utf-8"))
    red = json.loads(RED.read_text(encoding="utf-8"))
    netmap = json.loads(MAP.read_text(encoding="utf-8"))
    group = {e["full_uid"]: e["reduced_uid"] for e in netmap["bus_array"]}
    members: dict[int, list[int]] = {}
    for e in netmap["line_array"]:
        if "reduced_uid" in e:
            members.setdefault(e["reduced_uid"], []).append(e["full_uid"])
    full_lines = {ln["uid"]: ln for ln in full["line_array"]}
    base_full = newton(full)
    rows = []
    summary = []
    for op in ("base", "load105", "g10_off"):
        rc = operating_point(red, op)
        rs = newton(rc)
        pc = project(full, rc, rs, netmap)
        if op == "load105":
            # the projected full network of this point: the regression
            # trajectory of tools/bitident_cases.sh (flat run, IEEE_39.dyn.json)
            pc["options"]["name"] = "IEEE_39_load105_projected"
            (HERE / "ieee39_load105_projected.net.json").write_text(
                json.dumps(pc, indent=1) + "\n", encoding="utf-8"
            )
        fs = newton(pc)
        errs = []
        for cor in rc["line_array"]:
            p_red = rs["flows"][cor["uid"]][0]
            p_full = 0.0
            for m in members.get(cor["uid"], []):
                ln = full_lines[m]
                fwd = group[ln["bus_a"]] == cor["bus_a"]
                pf, pt = fs["flows"][m]
                p_full += pf if fwd else pt
            err = p_full - p_red
            errs.append((cor["uid"], err, p_red))
            rows.append(
                {
                    "op": op,
                    "corridor": cor["uid"],
                    "members": len(members.get(cor["uid"], [])),
                    "p_reduced_mw": f"{p_red:.9f}",
                    "p_full_mw": f"{p_full:.9f}",
                    "error_mw": f"{err:.9f}",
                }
            )
        # voltages at the representative buses (full bus uid = reduced uid)
        dvm = 0.0
        dva = 0.0
        # angle reference: the reduced case's slack bus and its full
        # representative (same uid), as network_projection.cpp does
        ref_uid = rc["bus_array"][rs["slack"]]["uid"]
        ref_r = rs["ix"][ref_uid]
        ref_f = fs["ix"][ref_uid]
        for b in rc["bus_array"]:
            i_r = rs["ix"][b["uid"]]
            i_f = fs["ix"][b["uid"]]
            dvm = max(dvm, abs(abs(fs["v"][i_f]) - abs(rs["v"][i_r])))
            a = math.degrees(
                np.angle(fs["v"][i_f]) - np.angle(fs["v"][ref_f])
            ) - math.degrees(np.angle(rs["v"][i_r]) - np.angle(rs["v"][ref_r]))
            dva = max(dva, abs(math.remainder(a, 360.0)))
        worst = max(errs, key=lambda e: abs(e[1]))
        pct = max(100 * abs(e) / abs(p) for _, e, p in errs if abs(p) >= 1.0)
        # round trip: the base projection reproduces the original full flow
        dv_rt = (
            float(np.max(np.abs(fs["v"] - base_full["v"])))
            if op == "base"
            else float("nan")
        )
        summary.append(
            {
                "op": op,
                "max_error_mw": f"{abs(worst[1]):.9f}",
                "worst_corridor": worst[0],
                "rms_error_mw": f"{math.sqrt(sum(e * e for _, e, _ in errs) / len(errs)):.9f}",
                "max_error_pct": f"{pct:.6f}",
                "max_dvm_pu": f"{dvm:.9f}",
                "max_dva_deg": f"{dva:.6f}",
                "losses_reduced_mw": f"{rs['losses']:.9f}",
                "losses_full_mw": f"{fs['losses']:.9f}",
                "slack_redispatch_mw": f"{fs['slack_p'] - rs['slack_p']:.9f}",
                "round_trip_max_dv_pu": f"{dv_rt:.3e}",
            }
        )
    with (HERE / "reference.csv").open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    with (HERE / "reference_summary.csv").open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(summary[0]))
        w.writeheader()
        w.writerows(summary)
    for s in summary:
        print(s)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
