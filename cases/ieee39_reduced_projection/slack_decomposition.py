#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Split the projection's corridor error into its two sources.

For each slack placement this solves, with the plain
numpy Newton-Raphson of ``reference.py``:

* ``R``: the reduced network (its slack closes the reduced balance);
* ``F_single``: the projected full network with the whole reduced-vs-full
  mismatch (losses 46 vs 29 MW) on the one full slack -- what
  ``project_and_solve`` does with ``slack_distribution = single``;
* ``F_dist``: the same projected full network with the mismatch shared by
  every in-service unit pro rata of its scheduled P (outer fixed point
  over the slack's redispatch: the C++ ``pro_rata`` rule);
* lossless DC flows of the full and the reduced network under the same
  balanced injections: the reduction alone, slack-independent.

Errors per corridor (P at the corridor's bus_a end, MW):

* (i)  reduction = F_dist - R  (same dispatch, the loss mismatch spread);
* (ii) allocation = F_single - F_dist  (the mismatch on one slack);
* total = F_single - R = (i) + (ii)  (what ``reference.csv`` reports).

Placements:

* ``s39``: slack Bus 39 (G 01), G 02 scheduled at its 0 MW placeholder
  (an earlier source case: G 01 closes 1527 MW);
* ``s31``: slack Bus 31 (G 02), G 01 at 1000 MW (the source case now);
* ``s39_same``: slack Bus 39 (G 01), G 02 scheduled at the P that ``s31``
  gives it: the dispatch of ``s31``, only the slack moves.

Writes ``slack_decomposition.csv`` (placement x operating point x
corridor) and ``slack_decomposition_summary.csv``.

    python3 -I slack_decomposition.py
"""

from __future__ import annotations

import csv
import importlib.util
import json
import math
from pathlib import Path
from types import ModuleType
from typing import Any

import numpy as np

HERE = Path(__file__).resolve().parent
OPS = ("base", "load105", "g10_off")
KINDS = ("reduction", "allocation", "total", "dc_reduction")


def _load_reference() -> ModuleType:
    spec = importlib.util.spec_from_file_location("reference", HERE / "reference.py")
    if spec is None or spec.loader is None:
        raise SystemExit("cannot load reference.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


ref = _load_reference()


def _copy(case: dict) -> dict:
    out: dict = json.loads(json.dumps(case))
    return out


def with_slack(case: dict, bus: int) -> dict:
    """The case with its slack moved to ``bus``."""
    out = _copy(case)
    for b in out["bus_array"]:
        b.pop("type", None)
        if b["uid"] == bus:
            b["type"] = "slack"
    return out


def set_pgen(case: dict, uid: int, p: float) -> dict:
    """The case with unit ``uid`` scheduled at ``p`` MW."""
    out = _copy(case)
    for g in out["generator_array"]:
        if g["uid"] == uid:
            g["pgen"] = p
    return out


def slack_unit(case: dict) -> dict:
    """The (first) unit at the slack bus."""
    sb = next(b["uid"] for b in case["bus_array"] if b.get("type") == "slack")
    unit: dict = next(g for g in case["generator_array"] if g["bus"] == sb)
    return unit


def solve_distributed(case: dict, tol_mw: float = 1e-9) -> dict:
    """Pro-rata distributed slack by an outer fixed point: the slack's
    redispatch goes back to every unit by its scheduled P (the slack's
    own share included), until the slack takes nothing."""
    cur = _copy(case)
    w = {g["uid"]: max(g["pgen"], 0.0) for g in cur["generator_array"]}
    tot = sum(w.values())
    for _ in range(50):
        sol: dict = ref.newton(cur)
        d = sol["slack_p"] - slack_unit(cur)["pgen"]
        if abs(d) < tol_mw:
            return sol
        for g in cur["generator_array"]:
            g["pgen"] += d * w[g["uid"]] / tot
    raise RuntimeError("distributed slack: no convergence")


def dc_flows(case: dict, inj: dict[int, float]) -> dict[int, float]:
    """Lossless DC flows (x only) under balanced injections [MW]."""
    ix = {b["uid"]: i for i, b in enumerate(case["bus_array"])}
    n = len(ix)
    bmat = np.zeros((n, n))
    lines = [ln for ln in case["line_array"] if ln.get("active", True)]
    for ln in lines:
        f, t = ix[ln["bus_a"]], ix[ln["bus_b"]]
        y = 1.0 / ln["x"]
        bmat[f, f] += y
        bmat[t, t] += y
        bmat[f, t] -= y
        bmat[t, f] -= y
    p = np.zeros(n)
    for uid, v in inj.items():
        p[ix[uid]] += v
    th = np.zeros(n)
    th[1:] = np.linalg.solve(bmat[1:, 1:], p[1:])
    return {
        ln["uid"]: float(th[ix[ln["bus_a"]]] - th[ix[ln["bus_b"]]]) / ln["x"]
        for ln in lines
    }


class Topology:  # pylint: disable=too-few-public-methods
    """The map: group of every full bus, members of every corridor."""

    def __init__(self, full: dict, netmap: dict) -> None:
        self.group = {e["full_uid"]: e["reduced_uid"] for e in netmap["bus_array"]}
        self.members: dict[int, list[int]] = {}
        for e in netmap["line_array"]:
            if "reduced_uid" in e:
                self.members.setdefault(e["reduced_uid"], []).append(e["full_uid"])
        self.lines = {ln["uid"]: ln for ln in full["line_array"]}

    def corridor(self, cor: dict, flows: dict[int, Any]) -> float:
        """Σ member flows at the corridor's bus_a end (AC: (p_from, p_to)
        tuples; DC: the a -> b flow)."""
        s = 0.0
        for m in self.members.get(cor["uid"], []):
            fwd = self.group[self.lines[m]["bus_a"]] == cor["bus_a"]
            f = flows[m]
            if isinstance(f, tuple):
                s += f[0] if fwd else f[1]
            else:
                s += f if fwd else -f
        return s


def dc_pair(
    topo: Topology, pc: dict, rc: dict, sbus: int
) -> tuple[dict[int, float], dict[int, float]]:
    """DC flows of the projected full and the reduced network under the
    projected schedule (the slack bus balances the lossless injections)."""
    inj: dict[int, float] = {}
    for g in pc["generator_array"]:
        inj[g["bus"]] = inj.get(g["bus"], 0.0) + g["pgen"]
    for d in pc["demand_array"]:
        inj[d["bus"]] = inj.get(d["bus"], 0.0) - d["p"]
    inj[sbus] -= sum(inj.values())
    inj_red: dict[int, float] = {}
    for b, v in inj.items():
        inj_red[topo.group[b]] = inj_red.get(topo.group[b], 0.0) + v
    return dc_flows(pc, inj), dc_flows(rc, inj_red)


def unit_p(case: dict, sol: dict, uid: int) -> float:
    """A unit's P after the load flow (the slack's from the solution)."""
    g = next(g for g in case["generator_array"] if g["uid"] == uid)
    p: float = sol["slack_p"] if g is slack_unit(case) else g["pgen"]
    return p


def summarize(errs: dict[str, list[tuple[int, float]]]) -> dict[str, Any]:
    """Max (and its corridor) and RMS of every error kind [MW]."""
    rec: dict[str, Any] = {}
    for k, v in errs.items():
        worst = max(v, key=lambda t: abs(t[1]))
        rec[f"max_{k}_mw"] = f"{abs(worst[1]):.3f}"
        rec[f"worst_{k}"] = worst[0]
        rms = math.sqrt(sum(x * x for _, x in v) / len(v))
        rec[f"rms_{k}_mw"] = f"{rms:.3f}"
    return rec


def decompose(
    topo: Topology, cases: tuple[dict, dict, dict, int], op: str
) -> tuple[list[dict], dict[str, Any]]:
    """Corridor rows and the summary of one placement (``cases``: reduced,
    full, map, slack bus) and operating point."""
    rc = ref.operating_point(cases[0], op)
    rs = ref.newton(rc)
    pc = ref.project(cases[1], rc, rs, cases[2])
    sol = {"single": ref.newton(pc), "dist": solve_distributed(pc)}
    dcf, dcr = dc_pair(topo, pc, rc, cases[3])
    rows: list[dict] = []
    errs: dict[str, list[tuple[int, float]]] = {k: [] for k in KINDS}
    for cor in rc["line_array"]:
        p = {
            "reduced": rs["flows"][cor["uid"]][0],
            "full_single": topo.corridor(cor, sol["single"]["flows"]),
            "full_dist": topo.corridor(cor, sol["dist"]["flows"]),
        }
        e = {
            "reduction": p["full_dist"] - p["reduced"],
            "allocation": p["full_single"] - p["full_dist"],
            "total": p["full_single"] - p["reduced"],
            "dc_reduction": topo.corridor(cor, dcf) - dcr[cor["uid"]],
        }
        for k, v in e.items():
            errs[k].append((cor["uid"], v))
        rows.append(
            {
                "op": op,
                "corridor": cor["uid"],
                **{f"p_{k}_mw": f"{v:.6f}" for k, v in p.items()},
                **{f"err_{k}_mw": f"{v:.6f}" for k, v in e.items()},
            }
        )
    fs = sol["single"]
    rec: dict[str, Any] = {"op": op, **summarize(errs)}
    rec["g01_mw"] = f"{unit_p(pc, fs, 1):.3f}"
    rec["g02_mw"] = f"{unit_p(pc, fs, 2):.3f}"
    rec["losses_reduced_mw"] = f"{rs['losses']:.3f}"
    rec["losses_full_mw"] = f"{fs['losses']:.3f}"
    rec["slack_redispatch_mw"] = f"{fs['slack_p'] - rs['slack_p']:.3f}"
    return rows, rec


def write_csv(path: Path, rows: list[dict]) -> None:
    """``rows`` to ``path`` (header from the first row)."""
    with path.open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)


def main() -> int:
    """Decompose every placement and operating point; write the CSVs."""
    full0 = json.loads(ref.FULL.read_text(encoding="utf-8"))
    red0 = json.loads(ref.RED.read_text(encoding="utf-8"))
    netmap = json.loads(ref.MAP.read_text(encoding="utf-8"))
    topo = Topology(full0, netmap)
    # G 02's P when it closes the reduced balance at Bus 31
    p_g02 = ref.newton(with_slack(red0, 31))["slack_p"]
    placements: dict[str, tuple[int, float | None]] = {
        "s39": (39, None),
        "s31": (31, None),
        "s39_same": (39, p_g02),
    }
    rows: list[dict] = []
    summary: list[dict] = []
    for name, (sbus, g02) in placements.items():
        red = with_slack(red0, sbus)
        full = with_slack(full0, sbus)
        if g02 is not None:
            red = set_pgen(red, 2, g02)
            full = set_pgen(full, 2, g02)
        for op in OPS:
            r, s = decompose(topo, (red, full, netmap, sbus), op)
            rows += [{"placement": name, **x} for x in r]
            summary.append({"placement": name, **s})
            print(summary[-1])
    write_csv(HERE / "slack_decomposition.csv", rows)
    write_csv(HERE / "slack_decomposition_summary.csv", summary)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
