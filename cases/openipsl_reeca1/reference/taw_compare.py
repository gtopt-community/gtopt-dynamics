#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Compare a gtopt_stab REEC_A trajectory with an OpenModelica REECA1 run.

Usage: taw_compare.py GTOPT_CSV OM_RES_CSV

GTOPT_CSV: gtopt_stab --out-signals all --dt 0.001 --out.
OM_RES_CSV: a <test>_res.csv of run_openmodelica.mos or
run_taw_sweep.mos.  Prints max |gtopt - OpenIPSL|
[p.u.] of Vt, Iqcmd, the PIV state and the PIQ output on the 1 ms grid,
away from the fault and its clearing (+-2 ms of 2.00 / 2.15 s).
"""

import bisect
import csv
import math
import sys

C = "wind.RenewableController."
R = "RenewableController."
EVENTS = (2.0, 2.15)


def read(path: str) -> dict[str, list[float]]:
    """Columns of a CSV file as floats (OpenModelica booleans as 0 / 1)."""
    with open(path, newline="", encoding="utf-8") as f:
        rows = csv.reader(f)
        header = next(rows)
        cols: dict[str, list[float]] = {k: [] for k in header}
        for row in rows:
            for k, v in zip(header, row):
                cols[k].append(
                    1.0 if v == "true" else 0.0 if v == "false" else float(v)
                )
    return cols


def main() -> None:
    g = read(sys.argv[1])
    o = read(sys.argv[2])
    tg = g["t"]
    vt = [math.hypot(a, b) for a, b in zip(g["GEN1.vr"], g["GEN1.vi"])]

    def at(y: list[float], t: float) -> float:
        i = min(max(bisect.bisect_left(tg, t), 1), len(tg) - 1)
        t0, t1 = tg[i - 1], tg[i]
        return y[i] if t1 == t0 else y[i - 1] + (y[i] - y[i - 1]) * (t - t0) / (t1 - t0)

    pairs = (
        ("Vt", vt, o["GEN1.v"]),
        ("Iqcmd", g[R + "iqcmd"], o[C + "Iqcmd"]),
        ("PIV state", g[R + "piv"], o[C + "pI_No_Windup.integral.y"]),
        ("PIQ output", g[R + "v_lim"], o[C + "pI_No_Windup_notVariable.y"]),
    )
    for name, gy, oy in pairs:
        worst, t_worst = 0.0, 0.0
        for t, y in zip(o["time"], oy):
            if abs(t * 1000 - round(t * 1000)) > 1e-6:
                continue
            if any(abs(t - te) < 2e-3 for te in EVENTS):
                continue
            e = abs(at(gy, t) - y)
            if e > worst:
                worst, t_worst = e, t
        print(f"{name}: max {worst:.2e} p.u. at {t_worst:.3f} s")


if __name__ == "__main__":
    main()
