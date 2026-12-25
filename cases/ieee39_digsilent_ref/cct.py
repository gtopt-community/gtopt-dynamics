#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Critical clearing times of the report's study cases (Sec. 3.2.1).

For each fault location (Bus 16, Bus 31, Line 02 - 03 tripped) a
bisection on the clearing time (5 ms) with gtopt_dyn, then the verdict
at the report's two clearing times.  Unstable: a rotor angle leaves the
centre of inertia (H S weighted) by more than 180 deg within 10 s.
Writes ``cct_results_vhigh.csv`` next to this script (or --csv).

    python3 cct.py --bin gtopt_dyn --out RUN_DIR [--dyn FILE ...]
        [--typical-ieeeg1] [--typical-ieeeg3]

Every run also writes its ``--report`` JSON; the script prints and
records the exp_load vhigh root hits (``root_events``, model exp_load,
root 1, summed over the loads) and their duplicates (re-crossings within
the duplicate window: chatter), and the vlow ones (root 0) beside them.

The side-cars carry the loads' vhigh = 1.2 (constant impedance above
1.2 p.u.); the script refuses a gtopt_dyn whose schema
(``--dump-schema``) has no exp_load ``vhigh``, which would ignore it.
``cct_results.csv`` is the earlier run without vhigh (batch-2 binary).

--typical-ieeeg1 adds IEEEG1 governors to G 02 - G 09 with typical
values (Kundur 1994 / PSS/E example), NOT the report's (it gives none):
a labelled sensitivity, never the validation result.  --typical-ieeeg3
adds the IEEEG3 hydro governor the report names for G 10 (gensal, 1000
MVA, 250 MW), also with typical values (TYPICAL_IEEEG3: the ideal
turbine of the IEEE 1973 report, TW 1 s, Kundur's temporary droop):
the same kind of labelled sensitivity.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import subprocess
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from typing import NamedTuple

HERE = Path(__file__).resolve().parent
NET = HERE / "ieee39_digsilent_ref.net.json"
T_FAULT = 1.0
T_END = 10.0
# fault bus, tripped line uid (Table 3 order), report (stable, unstable) [s]
SCENARIOS = {
    "bus16": (16, None, (0.180, 0.200)),
    "bus31": (31, None, (0.210, 0.230)),
    "line02_03": (2, 3, (0.230, 0.250)),
}
TYPICAL_IEEEG1 = {
    "k": 20.0,
    "t1": 0.0,
    "t2": 0.0,
    "t3": 0.1,
    "uo": 1.0,
    "uc": -1.0,
    "pmax": 1.0,
    "pmin": 0.0,
    "t4": 0.3,
    "k1": 0.3,
    "k2": 0.0,
    "t5": 7.0,
    "k3": 0.4,
    "k4": 0.0,
    "t6": 0.6,
    "k5": 0.3,
    "k6": 0.0,
    "t7": 0.0,
    "k7": 0.0,
    "k8": 0.0,
}


# IEEEG3 (G 10): PSS/E typical servo, sigma 0.05, delta 0.3, TR 5 s, TW
# 1 s, ideal lossless turbine (IEEE 1973: a11 0.5, a13 1, a21 1.5, a23 1)
TYPICAL_IEEEG3 = {
    "tg": 0.05,
    "tp": 0.04,
    "uo": 0.1,
    "uc": -0.1,
    "pmax": 1.0,
    "pmin": 0.0,
    "sigma": 0.05,
    "delta": 0.3,
    "tr": 5.0,
    "tw": 1.0,
    "a11": 0.5,
    "a13": 1.0,
    "a21": 1.5,
    "a23": 1.0,
}


def events(bus: int, line: int | None, dur: float) -> dict:
    """The fault, its clearing and the line trip of one run."""
    ev = [
        {"uid": 1, "name": "fault", "time": T_FAULT, "type": "bus_fault", "bus": bus},
        {
            "uid": 2,
            "name": "clear",
            "time": T_FAULT + dur,
            "type": "clear_fault",
            "bus": bus,
        },
    ]
    if line is not None:
        ev.append(
            {
                "uid": 3,
                "name": "trip",
                "time": T_FAULT + dur,
                "type": "line_trip",
                "line": line,
            }
        )
    return {"version": 2, "event_array": ev}


class Verdict(NamedTuple):
    """One run: stability, its worst machine and the vhigh root hits."""

    stable: bool
    deg: float  # largest |delta - delta_COI| [deg]
    machine: str
    vhigh_hits: int  # exp_load root 1 (vhigh) crossings, all loads
    vhigh_duplicates: int  # of which re-crossings within the duplicate window
    vlow_hits: int  # exp_load root 0 (vlow), for comparison
    vlow_duplicates: int


def root_hits(report: Path, root: int) -> tuple[int, int]:
    """Sum over the loads of the hits and duplicates of exp_load root
    ``root`` (0 vlow, 1 vhigh) in a run (``--report``: ``root_events``)."""
    rep = json.loads(report.read_text(encoding="utf-8"))
    ev = [
        e
        for e in rep.get("root_events", [])
        if e.get("model") == "exp_load" and e.get("root") == root
    ]
    return sum(e["count"] for e in ev), sum(e["duplicates"] for e in ev)


class Runner:
    """gtopt_dyn runs of one side-car."""

    def __init__(self, binary: str, dyn: Path, out: Path) -> None:
        self.binary = binary
        self.dyn = dyn
        self.out = out / dyn.name.removesuffix(".dyn.json")
        self.max_hits: dict[str, int] = {}  # per case, over every run
        d = json.loads(dyn.read_text(encoding="utf-8"))
        self.weights = {
            m["name"]: m["h"] * m["mbase"]
            for arr in ("sixth_array", "genrou_array", "gensal_array")
            for m in d.get(arr, [])
        }

    def verdict(self, name: str, dur: float) -> Verdict:
        """Run one clearing time; prints its vhigh root hits."""
        d = self.out / name
        d.mkdir(parents=True, exist_ok=True)
        ev = d / f"ev_{dur * 1e3:.1f}.json"
        ev.write_text(
            json.dumps(events(*SCENARIOS[name][:2], dur)) + "\n", encoding="utf-8"
        )
        traj = d / f"tr_{dur * 1e3:.1f}.csv"
        with open(traj.with_suffix(".log"), "w", encoding="utf-8") as log:
            rc = subprocess.run(
                self.command(ev, traj),
                stdout=log,
                stderr=subprocess.STDOUT,
                check=False,
            ).returncode
        if rc != 0:
            raise RuntimeError(
                f"gtopt_dyn failed (rc {rc}): {traj.with_suffix('.log')}"
            )
        worst, who = self.separation(traj)
        deg = math.degrees(worst)
        hits = root_hits(traj.with_suffix(".report.json"), 1)
        low = root_hits(traj.with_suffix(".report.json"), 0)
        self.max_hits[name] = max(self.max_hits.get(name, 0), hits[0])
        print(
            f"{self.dyn.name} {name} {dur * 1e3:.1f} ms: "
            f"{'stable' if deg < 180.0 else 'unstable'}, "
            f"vhigh root hits {hits[0]} (duplicates {hits[1]}), "
            f"vlow {low[0]} ({low[1]})",
            flush=True,
        )
        return Verdict(deg < 180.0, deg, who, *hits, *low)

    def command(self, ev: Path, traj: Path) -> list[str]:
        """The gtopt_dyn command line of one run."""
        return [
            *("nice", "-n", "19", self.binary),
            *("--case", str(NET), "--dyn", str(self.dyn), "--dyn", str(ev)),
            *("--t-end", str(T_END), "--out-signals", "standard", "--out", str(traj)),
            *("--report", str(traj.with_suffix(".report.json"))),
        ]

    def separation(self, traj: Path) -> tuple[float, str]:
        """Largest |delta - delta_COI| [rad] of a trajectory, its machine."""
        tot = sum(self.weights.values())
        worst, who = 0.0, ""
        with open(traj, encoding="utf-8") as fh:
            r = csv.reader(fh)
            head = next(r)
            idx = {n: head.index(f"{n}.delta") for n in self.weights}
            for row in r:
                x = [float(v) for v in row]
                coi = sum(self.weights[n] * x[i] for n, i in idx.items()) / tot
                for n, i in idx.items():
                    if abs(x[i] - coi) > worst:
                        worst, who = abs(x[i] - coi), n
        return worst, who

    def cct(self, name: str) -> dict:
        """Bisection bracket and the verdicts at the report's times."""
        lo, hi = 0.05, 0.60
        if not self.verdict(name, lo).stable or self.verdict(name, hi).stable:
            raise RuntimeError(f"{name}: no bracket in [{lo}, {hi}] s")
        while hi - lo > 0.0051:
            mid = round((lo + hi) / 2 / 0.0025) * 0.0025
            if self.verdict(name, mid).stable:
                lo = mid
            else:
                hi = mid
        t_ok, t_bad = SCENARIOS[name][2]
        ok, bad = self.verdict(name, t_ok), self.verdict(name, hi)
        at_bad = self.verdict(name, t_bad)
        edge = self.verdict(name, lo)  # the last stable clearing time
        return {
            "side_car": self.dyn.name,
            "case": name,
            "cct_stable_ms": round(lo * 1e3, 1),
            "cct_unstable_ms": round(hi * 1e3, 1),
            "report_stable_ms": round(t_ok * 1e3, 1),
            "report_unstable_ms": round(t_bad * 1e3, 1),
            "inside": t_ok <= lo and hi <= t_bad,
            "at_report_stable": "stable" if ok.stable else "unstable",
            "at_report_unstable": "stable" if at_bad.stable else "unstable",
            "unstable_machine": bad.machine,
            "vhigh_hits_cct_stable": edge.vhigh_hits,
            "vhigh_duplicates_cct_stable": edge.vhigh_duplicates,
            "vhigh_hits_cct_unstable": bad.vhigh_hits,
            "vhigh_duplicates_cct_unstable": bad.vhigh_duplicates,
            "vhigh_hits_max_any_run": self.max_hits.get(name, 0),
            "vlow_hits_cct_stable": edge.vlow_hits,
            "vlow_duplicates_cct_stable": edge.vlow_duplicates,
        }


def with_governors(dyn: Path, out: Path, ieeeg1: bool, ieeeg3: bool) -> Path:
    """The side-car plus the typical IEEEG1 of G 02 - G 09 and / or the
    typical IEEEG3 of G 10 (sensitivity)."""
    d = json.loads(dyn.read_text(encoding="utf-8"))
    tag = ""
    if ieeeg1:
        d["ieeeg1_array"] = [
            {"uid": k, "name": f"G {u:02d}.gov", "generator": u, **TYPICAL_IEEEG1}
            for k, u in enumerate(range(2, 10), start=1)
        ]
        tag += "_typical_ieeeg1"
    if ieeeg3:
        d["ieeeg3_array"] = [
            {"uid": 1, "name": "G 10.gov", "generator": 10, **TYPICAL_IEEEG3}
        ]
        tag += "_typical_ieeeg3"
    base = dyn.name.removesuffix(".dyn.json")
    path = out / f"{base}{tag}.dyn.json"
    path.write_text(json.dumps(d, indent=1) + "\n", encoding="utf-8")
    return path


def exp_load_fields(binary: str) -> set[str]:
    """The exp_load fields of the binary's schema registry."""
    out = subprocess.run(
        [binary, "--dump-schema"], capture_output=True, check=True, text=True
    ).stdout
    found: set[str] = set()

    def walk(x: object) -> None:
        if isinstance(x, dict):
            if x.get("key") == "exp_load_array" and "fields" in x:
                found.update(f["name"] for f in x["fields"])
            for v in x.values():
                walk(v)
        elif isinstance(x, list):
            for v in x:
                walk(v)

    walk(json.loads(out))
    return found


def uses_vhigh(dyn: Path) -> bool:
    """True when a side-car sets vhigh on some exp_load."""
    d = json.loads(dyn.read_text(encoding="utf-8"))
    return any("vhigh" in x for x in d.get("exp_load_array", []))


def main() -> None:
    """Run the searches, two gtopt_dyn processes at most."""
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--bin", required=True, help="gtopt_dyn binary")
    ap.add_argument("--out", type=Path, required=True, help="run directory")
    ap.add_argument(
        "--dyn",
        type=Path,
        action="append",
        help="side-car(s) (default: the case's two)",
    )
    ap.add_argument("--typical-ieeeg1", action="store_true")
    ap.add_argument("--typical-ieeeg3", action="store_true")
    ap.add_argument("--csv", type=Path, default=HERE / "cct_results_vhigh.csv")
    args = ap.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    dyns = args.dyn or [
        HERE / "ieee39_digsilent_ref.dyn.json",
        HERE / "ieee39_digsilent_ref_genrou.dyn.json",
    ]
    if any(uses_vhigh(d) for d in dyns) and "vhigh" not in exp_load_fields(args.bin):
        ap.error(f"{args.bin} has no exp_load vhigh (older binary)")
    if args.typical_ieeeg1 or args.typical_ieeeg3:
        dyns = [
            with_governors(d, args.out, args.typical_ieeeg1, args.typical_ieeeg3)
            for d in dyns
        ]
    runners = [Runner(args.bin, d, args.out) for d in dyns]
    rows = []
    for name in SCENARIOS:
        with ThreadPoolExecutor(max_workers=2) as pool:
            rows += list(pool.map(lambda r, n=name: r.cct(n), runners))
    with open(args.csv, "w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    for row in rows:
        print(row)


if __name__ == "__main__":
    main()
