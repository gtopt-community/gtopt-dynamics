#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Probe: how far a corridor-reactance fit (PTDF-matched equivalent) gets.

The reduction error of ``aggregate_lines`` (slack_decomposition.py,
error (i)) is measured here in lossless DC, where it is exactly
``(C·PTDF_full − PTDF_red·A)·p``: ``C`` sums each corridor's members,
``A`` adds the full injections of each group, ``p`` the full injections.
It depends on ``p`` -- the operating point -- and on nothing else (a
balanced lossless injection has no slack).

The probe fits the 21 corridor reactances (log-parametrised, least
squares on the corridor flows) on a training set of operating points and
evaluates them on all of them:

* ``aggregate``: the shipped equivalent (series-parallel x);
* ``fit_<op>``: fitted on one operating point (a per-operating-point
  equivalent);
* ``fit_all``: fitted on every operating point at once (one equivalent
  for the whole set);
* ``<eq>+shifts_s31_base``: ``aggregate`` or ``fit_all`` plus DC phase
  shifts on the corridors (min norm) that cancel the error at ``s31
  base``: the DC error lies in the loop space (both networks meet the
  group KCL), which the shifts span, so they are exact at the calibration
  point; elsewhere the equivalent's PTDF mismatch remains.

Operating points: the projected full injections of slack_decomposition's
placements (``s39``: G 01 closes 1527 MW, G 02 at 0; ``s31``: G 01 at
1000 MW, G 02 closes 523 MW) for ``base``, ``load105`` and ``g10_off``.
Writes ``ptdf_fit_probe.csv`` (max / RMS corridor error per equivalent
and operating point, MW).

    python3 -I ptdf_fit_probe.py
"""

from __future__ import annotations

import importlib.util
import json
import math
from pathlib import Path
from types import ModuleType

import numpy as np
from scipy.optimize import least_squares

HERE = Path(__file__).resolve().parent


def _load(name: str) -> ModuleType:
    spec = importlib.util.spec_from_file_location(name, HERE / f"{name}.py")
    if spec is None or spec.loader is None:
        raise SystemExit(f"cannot load {name}.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


ref = _load("reference")
dec = _load("slack_decomposition")


def ptdf(bus_uids: list[int], lines: list[tuple[int, int, float]]) -> np.ndarray:
    """Branch x bus PTDF, first bus the (irrelevant, lossless) reference."""
    ix = {b: i for i, b in enumerate(bus_uids)}
    n = len(bus_uids)
    bmat = np.zeros((n, n))
    inc = np.zeros((len(lines), n))
    for k, (a, b, x) in enumerate(lines):
        y = 1.0 / x
        i, j = ix[a], ix[b]
        bmat[i, i] += y
        bmat[j, j] += y
        bmat[i, j] -= y
        bmat[j, i] -= y
        inc[k, i] = y
        inc[k, j] = -y
    xinv = np.zeros((n, n))
    xinv[1:, 1:] = np.linalg.inv(bmat[1:, 1:])
    return inc @ xinv


def corridor_matrix(
    cors: list[dict], fl: list[dict], netmap: dict, group: dict[int, int]
) -> np.ndarray:
    """Corridor x full branch: member sums, oriented as the corridor."""
    member = {
        e["full_uid"]: e["reduced_uid"]
        for e in netmap["line_array"]
        if "reduced_uid" in e
    }
    cix = {c["uid"]: k for k, c in enumerate(cors)}
    cmat = np.zeros((len(cors), len(fl)))
    for j, ln in enumerate(fl):
        if ln["uid"] in member:
            k = cix[member[ln["uid"]]]
            cmat[k, j] = 1.0 if group[ln["bus_a"]] == cors[k]["bus_a"] else -1.0
    return cmat


class Model:
    """Full corridor PTDF, group aggregation and the reduced topology."""

    def __init__(self, full: dict, red: dict, netmap: dict) -> None:
        group = {e["full_uid"]: e["reduced_uid"] for e in netmap["bus_array"]}
        self.fbus = [b["uid"] for b in full["bus_array"]]
        self.rbus = [b["uid"] for b in red["bus_array"]]
        self.cors = red["line_array"]
        fl = [ln for ln in full["line_array"] if ln.get("active", True)]
        lines = [(ln["bus_a"], ln["bus_b"], ln["x"]) for ln in fl]
        cmat = corridor_matrix(self.cors, fl, netmap, group)
        self.pf = cmat @ ptdf(self.fbus, lines)
        rix = {b: i for i, b in enumerate(self.rbus)}
        self.amat = np.zeros((len(self.rbus), len(self.fbus)))
        for i, b in enumerate(self.fbus):
            self.amat[rix[group[b]], i] = 1.0
        self.x0 = np.array([c["x"] for c in self.cors])

    def error(self, x: np.ndarray, p: np.ndarray) -> np.ndarray:
        """Reduced minus full corridor flows [MW] for corridor x ``x``."""
        lines = [(c["bus_a"], c["bus_b"], x[k]) for k, c in enumerate(self.cors)]
        red: np.ndarray = ptdf(self.rbus, lines) @ (self.amat @ p)
        return red - self.pf @ p

    def shift_response(self, x: np.ndarray) -> np.ndarray:
        """Corridor flows [MW] per unit DC phase shift [MW-equivalent rad
        x b] on each corridor, no injections: f = Bd (A^T th - phi) with
        A Bd (A^T th - phi) = 0."""
        rix = {b: i for i, b in enumerate(self.rbus)}
        inc = np.zeros((len(self.cors), len(self.rbus)))
        for k, c in enumerate(self.cors):
            inc[k, rix[c["bus_a"]]] = 1.0
            inc[k, rix[c["bus_b"]]] = -1.0
        bd = np.diag(1.0 / x)
        bbus = inc.T @ bd @ inc
        th = np.zeros((len(self.rbus), len(self.cors)))
        th[1:, :] = np.linalg.solve(bbus[1:, 1:], (inc.T @ bd)[1:, :])
        h: np.ndarray = bd @ (inc @ th - np.eye(len(self.cors)))
        return h

    def loop_shifts(self, x: np.ndarray, e_cal: np.ndarray) -> np.ndarray:
        """Corridor flow correction of the min-norm phase shifts that
        cancel ``e_cal`` (exact when it lies in the loop space)."""
        h = self.shift_response(x)
        phi = np.linalg.lstsq(h, -e_cal, rcond=None)[0]
        corr: np.ndarray = h @ phi
        return corr

    def fit(self, ops: list[np.ndarray]) -> np.ndarray:
        """Corridor x fitted on ``ops`` (log-parametrised least squares; a
        weak pull to the aggregate x, 1 MW per decade, places the
        corridors the flows do not see)."""
        lx0 = np.log(self.x0)
        dec10 = math.log(10.0)

        def res(lx: np.ndarray) -> np.ndarray:
            mis = [self.error(np.exp(lx), p) for p in ops]
            return np.concatenate([*mis, (lx - lx0) / dec10])

        sol = least_squares(res, lx0, bounds=(lx0 - 3 * dec10, lx0 + 3 * dec10))
        x: np.ndarray = np.exp(sol.x)
        return x


def operating_points(
    full0: dict, red0: dict, netmap: dict, fbus: list[int]
) -> dict[str, np.ndarray]:
    """Projected full injections (lossless, the slack bus balancing)."""
    fix = {b: i for i, b in enumerate(fbus)}
    ops: dict[str, np.ndarray] = {}
    for name, sbus in (("s39", 39), ("s31", 31)):
        red = dec.with_slack(red0, sbus)
        full = dec.with_slack(full0, sbus)
        for op in dec.OPS:
            rc = ref.operating_point(red, op)
            pc = ref.project(full, rc, ref.newton(rc), netmap)
            p = np.zeros(len(fbus))
            for g in pc["generator_array"]:
                p[fix[g["bus"]]] += g["pgen"]
            for d in pc["demand_array"]:
                p[fix[d["bus"]]] -= d["p"]
            p[fix[sbus]] -= p.sum()
            ops[f"{name}_{op}"] = p
    return ops


def _row(m: Model, ename: str, op: str, e: np.ndarray) -> dict:
    k = int(np.argmax(np.abs(e)))
    return {
        "equivalent": ename,
        "op": op,
        "max_error_mw": f"{abs(e[k]):.3f}",
        "worst_corridor": m.cors[k]["uid"],
        "rms_error_mw": f"{math.sqrt(float(np.mean(e * e))):.3f}",
    }


def main() -> int:
    """Fit, evaluate every equivalent on every operating point, write CSV."""
    full0 = json.loads(ref.FULL.read_text(encoding="utf-8"))
    red0 = json.loads(ref.RED.read_text(encoding="utf-8"))
    netmap = json.loads(ref.MAP.read_text(encoding="utf-8"))
    m = Model(full0, red0, netmap)
    ops = operating_points(full0, red0, netmap, m.fbus)
    eqs: dict[str, np.ndarray] = {"aggregate": m.x0}
    for o in ("s39_base", "s31_base"):
        eqs[f"fit_{o}"] = m.fit([ops[o]])
    eqs["fit_all"] = m.fit(list(ops.values()))
    rows = [
        _row(m, ename, o, m.error(x, p))
        for ename, x in eqs.items()
        for o, p in ops.items()
    ]
    # loop shifts calibrated at s31 base on top of a fixed equivalent:
    # exact there, the PTDF mismatch of the equivalent elsewhere
    for ename in ("aggregate", "fit_all"):
        x = eqs[ename]
        corr = m.loop_shifts(x, m.error(x, ops["s31_base"]))
        rows += [
            _row(m, f"{ename}+shifts_s31_base", o, m.error(x, p) + corr)
            for o, p in ops.items()
        ]
    for r in rows:
        print(r)
    dec.write_csv(HERE / "ptdf_fit_probe.csv", rows)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
