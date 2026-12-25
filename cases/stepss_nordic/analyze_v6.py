"""Summarise a Nordic V6 run against the report (cases/stepss_nordic).

Usage: analyze_v6.py TRAJ_CSV EVENTS_CSV LOG T_END
Prints the first tap, the tap counts, the OEL actuation order (first
drop of OEL_<g>.iref by 1e-3 p.u.), |V1041| at a few instants and the
times it falls below 0.9 / 0.8 / 0.7 p.u., and the integrator's steps
and roots per simulated second (from the bdf: line of the log).
"""

import csv
import math
import re
import sys


def main():
    traj, events, log, t_end = sys.argv[1], sys.argv[2], sys.argv[3], float(sys.argv[4])
    with open(traj, newline="", encoding="utf-8") as f:
        rd = csv.reader(f)
        hdr = next(rd)
        rows = [[float(x) for x in r] for r in rd]
    col = {h: i for i, h in enumerate(hdr)}
    t = [r[0] for r in rows]
    cr, ci = col["1041.vr"], col["1041.vi"]
    v = [math.hypot(r[cr], r[ci]) for r in rows]
    with open(events, newline="", encoding="utf-8") as f:
        ev = list(csv.DictReader(f))
    taps = [e for e in ev if e["action"] in ("tap_up", "tap_down")]
    first = min((float(e["t_s"]) for e in taps), default=float("nan"))
    down = sum(e["action"] == "tap_down" for e in taps)
    print(f"taps: {len(taps)} ({down} down), first at {first:.2f} s")
    acts = []
    for h, c in col.items():
        if h.startswith("OEL_") and h.endswith(".iref"):
            i0 = rows[0][c]
            k = next((i for i, r in enumerate(rows) if r[c] < i0 - 1e-3), None)
            if k is not None:
                acts.append((t[k], h[4:-5]))
    print("OEL order:", ", ".join(f"{g} {tt:.0f} s" for tt, g in sorted(acts)))
    for ts in (20, 100, 180, 300, 600, 1000):
        k = min(range(len(t)), key=lambda i: abs(t[i] - ts))
        if abs(t[k] - ts) < 1.5:
            print(f"|V1041| at {ts} s: {v[k]:.4f} p.u.")
    for thr in (0.9, 0.8, 0.7):
        k = next((i for i, x in enumerate(v) if x < thr), None)
        print(
            f"|V1041| < {thr} p.u.: " + (f"{t[k]:.0f} s" if k is not None else "never")
        )
    with open(log, encoding="utf-8") as f:
        m = re.search(r"steps (\d+).*roots (\d+)", f.read())
    if m:
        span = t[-1] if t else t_end
        steps, roots = int(m.group(1)), int(m.group(2))
        print(
            f"steps {steps} ({steps / span:.0f}/s), roots {roots} "
            f"({roots / span:.0f} per simulated s) over {span:.0f} s"
        )


if __name__ == "__main__":
    main()
