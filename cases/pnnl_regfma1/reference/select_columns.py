#!/usr/bin/env python3
"""Reduce OpenModelica result files <case>_res.csv to t,P,Q,V,I,SPD.

P, Q: power out of the converter pin (pu on S_b), V: terminal voltage
magnitude (pu), I: current magnitude (pu), SPD: omega_dev of the
P-f droop (pu).  Keeps every 1 ms point in [2.9, 4.0] s (the events)
and one per 10 ms elsewhere, 9 significant digits.  Writes
<out>/openipsl_<case>.csv.
"""

import csv
import math
import sys
from pathlib import Path


def reduce_file(src: Path, dst: Path) -> None:
    """Write the reduced columns of one OpenModelica result file."""
    with src.open(newline="", encoding="utf-8") as fin:
        rows = list(csv.DictReader(fin))
    spd = next(k for k in rows[0] if k.endswith("omega_dev"))
    with dst.open("w", newline="", encoding="utf-8") as fout:
        out = csv.writer(fout)
        out.writerow(["t", "P", "Q", "V", "I", "SPD"])
        last = None
        for r in rows:
            t = float(r["time"])
            if t == last:  # events repeat the time: keep the post-event point
                continue
            last = t
            if not 2.9 <= t <= 4.0 and round(t * 1000.0) % 10 != 0:
                continue
            vr, vi = float(r["GFC.p.vr"]), float(r["GFC.p.vi"])
            ir, ii = -float(r["GFC.p.ir"]), -float(r["GFC.p.ii"])
            out.writerow(
                [
                    f"{x:.9g}"
                    for x in (
                        t,
                        vr * ir + vi * ii,
                        vi * ir - vr * ii,
                        math.hypot(vr, vi),
                        math.hypot(ir, ii),
                        float(r[spd]),
                    )
                ]
            )


def main() -> None:
    """Reduce every <case>_res.csv of argv[1] into argv[2]."""
    work, out = Path(sys.argv[1]), Path(sys.argv[2])
    for src in sorted(work.glob("*_res.csv")):
        case = src.name.removesuffix("_res.csv")
        reduce_file(src, out / f"openipsl_{case}.csv")


if __name__ == "__main__":
    main()
