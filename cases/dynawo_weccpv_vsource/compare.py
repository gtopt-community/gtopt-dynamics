"""Max |gtopt - Dynawo| of the WECC PV voltage-source examples.

Usage: python compare.py CASE GTOPT_OUT.csv
  CASE: vs2_regcb | vs4_regcc
Reads reference/dynawo_<CASE>.csv and the gtopt-dynamics CSV (columns
t, HV.vm, LV.vm, PV.p, PV.q on 100 MVA) and prints, per signal [p.u.],
the max deviation over 20 s away from the event instants (+-2 ms) and
in three windows: before the dip (0-4 s), the dip (4-8 s), the
recovery and the frequency step (8-20 s).
"""

import csv
import math
import sys
from bisect import bisect_left
from pathlib import Path

HERE = Path(__file__).resolve().parent
EVENTS = (4.0, 8.0, 16.0, 16.5)
X_TR = 0.15  # transformer reactance [p.u.]
WINDOWS = {"0-4 s": (0.0, 4.0), "4-8 s": (4.0, 8.0), "8-20 s": (8.0, 20.0)}


def read(path: Path) -> dict[str, list[float]]:
    with path.open(encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    return {k: [float(r[k]) for r in rows] for k in rows[0]}


def interp(t: list[float], y: list[float], x: float) -> float:
    k = min(max(bisect_left(t, x), 1), len(t) - 1)
    t0, t1 = t[k - 1], t[k]
    w = 0.0 if t1 == t0 else (x - t0) / (t1 - t0)
    return y[k - 1] + (w * (y[k] - y[k - 1]))


def main() -> None:
    case, out = sys.argv[1], Path(sys.argv[2])
    ref = read(HERE / "reference" / f"dynawo_{case}.csv")
    g = read(out)
    p, q, v = g["PV.p"], g["PV.q"], g["LV.vm"]
    # the PCC (HV) side of a lossless transformer: Q - X |I|^2
    g["q_hv"] = [
        qi - X_TR * (pi * pi + qi * qi) / (vi * vi) for pi, qi, vi in zip(p, q, v)
    ]
    pairs = {
        "u_hv": "HV.vm",
        "u_lv": "LV.vm",
        "p_lv": "PV.p",
        "q_lv": "PV.q",
        "q_hv": "q_hv",
    }
    print(f"{'signal':8} {'all':>10} " + " ".join(f"{w:>10}" for w in WINDOWS))
    for r, c in pairs.items():
        dev = {w: 0.0 for w in ("all", *WINDOWS)}
        for t, y in zip(ref["t"], ref[r]):
            if any(abs(t - e) < 2e-3 for e in EVENTS) or t > g["t"][-1]:
                continue
            d = abs(interp(g["t"], g[c], t) - y)
            if math.isnan(d):
                continue
            dev["all"] = max(dev["all"], d)
            for w, (a, b) in WINDOWS.items():
                if a <= t < b:
                    dev[w] = max(dev[w], d)
        print(f"{r:8} " + " ".join(f"{dev[w]:10.2e}" for w in dev))


if __name__ == "__main__":
    main()
