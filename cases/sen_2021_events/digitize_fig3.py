# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Extract the two SEN frequency records of Quiroz et al. (2023), Fig. 3,
from the vector paths of the PDF (page 4): the green polylines, mapped to
time / frequency through the grey grid lines and their tick labels.

Usage: python digitize_fig3.py quiroz2023_processes_11_2612.pdf OUT_DIR
(needs pymupdf; writes OUT_DIR/<event>_f.csv)
"""

import csv
import sys

import pymupdf

GRAY = (0.6901959776878357,) * 3
PANELS = {
    # name: (y-range of the panel, first labelled time tick (s of day) at
    # grid line index 1, tick step [s], frequency of the bottom grid line,
    # frequency step [Hz])
    "event1_2021-06-09": ((180, 300), 18 * 3600 + 12 * 60 + 50, 8.0, 49.65, 0.05),
    "event2_2021-06-10": ((340, 455), 18 * 3600 + 32 * 60 + 19, 6.0, 49.70, 0.05),
}


def main(pdf, outdir):
    page = pymupdf.open(pdf)[3]
    dr = page.get_drawings()
    for name, ((y0, y1), t1, dt, fbot, df) in PANELS.items():
        vx, hy, curve = [], [], None
        for d in dr:
            r = d["rect"]
            if not (y0 <= r.y0 and r.y1 <= y1 + 5):
                continue
            it = d["items"]
            if d.get("color") == GRAY and len(it) == 1 and it[0][0] == "l":
                a, b = it[0][1], it[0][2]
                if abs(a.x - b.x) < 1e-6:
                    vx.append(a.x)
                elif abs(a.y - b.y) < 1e-6:
                    hy.append(a.y)
            elif len(it) > 1000:
                curve = d
        vx.sort()
        hy.sort(reverse=True)  # bottom first
        # time: linear fit through the labelled ticks (index >= 1)
        xs = vx[1:]
        n = len(xs)
        mx = sum(xs) / n
        ts = [t1 + dt * k for k in range(n)]
        mt = sum(ts) / n
        s = sum((x - mx) * (t - mt) for x, t in zip(xs, ts, strict=True)) / sum(
            (x - mx) ** 2 for x in xs
        )
        resid_t = max(abs(mt + s * (x - mx) - t) for x, t in zip(xs, ts, strict=True))
        # frequency: through all horizontal lines
        fs = [fbot + df * k for k in range(len(hy))]
        my = sum(hy) / len(hy)
        mf = sum(fs) / len(fs)
        sf = sum((y - my) * (f - mf) for y, f in zip(hy, fs, strict=True)) / sum(
            (y - my) ** 2 for y in hy
        )
        resid_f = max(abs(mf + sf * (y - my) - f) for y, f in zip(hy, fs, strict=True))
        pts = []
        for it in curve["items"]:
            for p in (it[1], it[-1]):
                pts.append((mt + s * (p.x - mx), mf + sf * (p.y - my)))
        # dedupe consecutive equal points, keep order
        out = [pts[0]]
        for p in pts[1:]:
            if p != out[-1]:
                out.append(p)
        path = f"{outdir}/{name}_f.csv"
        with open(path, "w", newline="", encoding="utf-8") as fh:
            w = csv.writer(fh)
            w.writerow(["t_s_of_day_local", "f_hz"])
            for t, f in out:
                w.writerow([f"{t:.4f}", f"{f:.5f}"])
        print(
            name,
            len(out),
            "points",
            f"{out[0][0]:.2f}..{out[-1][0]:.2f} s",
            f"{min(f for _, f in out):.4f}..{max(f for _, f in out):.4f} Hz",
            f"tick fit max resid {resid_t:.3f} s, {resid_f * 1000:.4f} mHz",
            f"scale {s:.5f} s/pt {abs(sf) * 1000:.4f} mHz/pt",
        )


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
