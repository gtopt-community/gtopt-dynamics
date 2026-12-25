"""Compare a gtopt-dynamics run of the ULTC case with OpenModelica's.

Usage: python3 compare.py OPENIPSL_CSV GTOPT_CSV
  OPENIPSL_CSV: openipsl_ULTC_ss.csv (run_openmodelica.sh)
  GTOPT_CSV:    gtopt_dyn --case openipsl_ultc.json --dyn ultc.dyn.json
                --t-end 350 --out-signals B3.vm,B4.vm,ultc.tap,load.xp
                --out gtopt.csv
Prints the tap instants of both tools [s] and the max |gtopt - OpenIPSL|
of |V3|, |V4| [p.u.], the ratio m and the load P [p.u., S_b 100 MVA]
over the samples of the reference, away (> 0.05 s) from its steps and
switchings, where a sample may fall on either side of the jump.
"""

import csv
import sys
from bisect import bisect_left

TP, P0 = 5.0, 0.4


def read(path):
    with open(path, newline="", encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    return {k: [float(r[k]) for r in rows] for k in rows[0]}


def interp(t, y, tq):
    k = min(max(bisect_left(t, tq), 1), len(t) - 1)
    a = (tq - t[k - 1]) / (t[k] - t[k - 1]) if t[k] > t[k - 1] else 1.0
    return y[k - 1] + a * (y[k] - y[k - 1])


def steps(t, m):
    return [t[k] for k in range(1, len(t)) if abs(m[k] - m[k - 1]) > 1e-6]


def main():
    ref, gt = read(sys.argv[1]), read(sys.argv[2])
    tr, tg = ref["time"], gt["time"]
    s_ref, s_gt = steps(tr, ref["ultc.m"]), steps(tg, gt["ultc.tap"])
    print("tap steps OpenIPSL [s]:", ", ".join(f"{x:.3f}" for x in s_ref))
    print("tap steps gtopt    [s]:", ", ".join(f"{x:.3f}" for x in s_gt))
    v0 = gt["B4.vm"][0]
    p_gt = [x / TP + P0 * (v / v0) ** 2 for x, v in zip(gt["load.xp"], gt["B4.vm"])]
    jumps = sorted(set(s_ref + s_gt + [20.0, 200.0]))
    err = {"V3": 0.0, "V4": 0.0, "m": 0.0, "P": 0.0}
    for k, t in enumerate(tr):
        if any(abs(t - j) < 0.05 for j in jumps):
            continue
        for key, r, g in (
            ("V3", ref["B3.v"][k], interp(tg, gt["B3.vm"], t)),
            ("V4", ref["B4.v"][k], interp(tg, gt["B4.vm"], t)),
            ("m", ref["ultc.m"][k], interp(tg, gt["ultc.tap"], t)),
            ("P", ref["load.P"][k], interp(tg, p_gt, t)),
        ):
            err[key] = max(err[key], abs(g - r))
    print("| |V3| | |V4| | m | P |")
    print("|---|---|---|---|")
    print("| " + " | ".join(f"{err[k]:.1e}" for k in ("V3", "V4", "m", "P")) + " |")


if __name__ == "__main__":
    main()
