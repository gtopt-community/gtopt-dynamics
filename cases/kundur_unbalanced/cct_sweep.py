# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Critical clearing time of each fault type on Kundur's two areas.

A fault on circuit 1 of line 7-8 at 5 % from bus 7 (t = 1 s), cleared
by the three-pole trip of the circuit after d seconds (k2a_<type>_trip):
bisection on d with gtopt_dyn runs; unstable when |δ1 − δ3| exceeds π
within the run.  Prints a Markdown table (CCT [ms] per fault type).

    python -I cct_sweep.py --gtopt-stab BIN [--t-end 6] [--tol 0.001]
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import subprocess
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
NET = HERE.parent / "kundur_k2a" / "k2a.json"


def stable(exe: str, kind: str, d: float, t_end: float, work: Path) -> bool:
    dyn = json.loads((HERE / f"k2a_{kind}_trip.dyn.json").read_text())
    for e in dyn["event_array"]:
        if e["type"] != "line_fault":
            e["time"] = 1.0 + d
    path = work / f"{kind}.dyn.json"
    path.write_text(json.dumps(dyn))
    out = work / f"{kind}.csv"
    r = subprocess.run(
        [
            exe,
            "--case",
            str(NET),
            "--dyn",
            str(path),
            "--sc",
            str(HERE / "k2a.sc.json"),
            "--t-end",
            str(t_end),
            "--dt",
            "0.01",
            "--out",
            str(out),
            "--quiet",
        ],
        capture_output=True,
        text=True,
        check=False,
    )
    if r.returncode != 0:
        return False
    with out.open(newline="") as f:
        rows = list(csv.DictReader(f))
    swing = max(abs(float(x["G1.delta"]) - float(x["G3.delta"])) for x in rows)
    return swing < math.pi


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--gtopt-stab", required=True)
    ap.add_argument("--t-end", type=float, default=6.0)
    ap.add_argument("--tol", type=float, default=1e-3)
    ap.add_argument("--max", type=float, default=1.0)
    a = ap.parse_args()
    print("| fault | CCT [ms] |\n|---|---|")
    with tempfile.TemporaryDirectory() as tmp:
        work = Path(tmp)
        for kind in ("3ph", "2phg", "2ph", "1ph"):
            lo, hi = 0.0, a.max
            if stable(a.gtopt_stab, kind, hi, a.t_end, work):
                print(f"| {kind} | > {1000 * hi:.0f} |")
                continue
            while hi - lo > a.tol:
                mid = 0.5 * (lo + hi)
                if stable(a.gtopt_stab, kind, mid, a.t_end, work):
                    lo = mid
                else:
                    hi = mid
            print(f"| {kind} | {1000 * lo:.1f} |")


if __name__ == "__main__":
    main()
