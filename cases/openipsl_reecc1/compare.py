"""Max |gtopt - OpenIPSL| of the REECCU1 BESS cases, with the LVPL guard.

Usage: python compare.py TEST GTOPT_OUT.csv
  TEST: BESSPlant | BESSPlantSOCmin
Reads reference/openipsl_<TEST>.csv (select_columns.py) and the
gtopt-dynamics CSV (columns t, GEN1.vm, FAULT.vm, RenewableController.soc;
GEN1.vr / .vi instead of .vm also work)
and prints, per signal [p.u.], the max deviation over the run away from
the fault instants (+-2 ms).

LVPL guard: both sides use Zerox = 0.05, Brkpt = 0.1 (REECC1_Z.mo and
make_cases.py).  OpenIPSL's unmodified BESSPlant (Zerox = 0.5 above
Brkpt = 0.1) is the same model only while Vt > 0.5 p.u.; every sample
with Vt < 0.5 p.u. on either side is listed, and the exit code is 1, so
that a reference produced with the default Zerox is caught there.
"""

import csv
import math
import sys
from bisect import bisect_left
from pathlib import Path

HERE = Path(__file__).resolve().parent
EVENTS = (2.0, 2.15)  # fault on, cleared [s]
VT_LVPL = 0.5  # OpenIPSL's default Zerox [p.u.]
PAIRS = {"vt": "GEN1.vm", "vfault": "FAULT.vm", "soc": "RenewableController.soc"}


def read(path: Path) -> dict[str, list[float]]:
    with path.open(encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    return {k: [float(r[k]) for r in rows] for k in rows[0]}


def interp(t: list[float], y: list[float], x: float) -> float:
    k = min(max(bisect_left(t, x), 1), len(t) - 1)
    t0, t1 = t[k - 1], t[k]
    w = 0.0 if t1 == t0 else (x - t0) / (t1 - t0)
    return y[k - 1] + (w * (y[k] - y[k - 1]))


def low_vt(side: str, t: list[float], vt: list[float]) -> list[str]:
    return [
        f"{side}: Vt = {v:.4f} p.u. < {VT_LVPL} p.u. at t = {x:.4f} s"
        for x, v in zip(t, vt)
        if v < VT_LVPL
    ]


def main() -> int:
    test, out = sys.argv[1], Path(sys.argv[2])
    ref = read(HERE / "reference" / f"openipsl_{test}.csv")
    g = read(out)
    for bus in ("GEN1", "FAULT"):  # --out-signals all: vr, vi only
        if f"{bus}.vm" not in g and f"{bus}.vr" in g:
            g[f"{bus}.vm"] = [
                math.hypot(a, b) for a, b in zip(g[f"{bus}.vr"], g[f"{bus}.vi"])
            ]
    flags = low_vt("OpenIPSL", ref["t"], ref["vt"]) + low_vt(
        "gtopt", g["t"], g["GEN1.vm"]
    )
    print(f"{'signal':8} {'max dev [p.u.]':>15}")
    for r, c in PAIRS.items():
        if c not in g:
            print(f"{r:8} {'(no ' + c + ')':>15}")
            continue
        dev = 0.0
        for t, y in zip(ref["t"], ref[r]):
            if any(abs(t - e) < 2e-3 for e in EVENTS) or t > g["t"][-1]:
                continue
            d = abs(interp(g["t"], g[c], t) - y)
            if not math.isnan(d):
                dev = max(dev, d)
        print(f"{r:8} {dev:15.2e}")
    if flags:
        print(
            f"LVPL guard: {len(flags)} samples with Vt < {VT_LVPL} p.u.; "
            "Zerox matters there, check that both sides use 0.05"
        )
        for line in flags[:20]:
            print("  " + line)
        return 1
    print(f"LVPL guard: Vt >= {VT_LVPL} p.u. on both sides")
    return 0


if __name__ == "__main__":
    sys.exit(main())
