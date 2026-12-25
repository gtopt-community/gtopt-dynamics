# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Digitize Fig. 19 of Quiroz et al. (2022), Energies 15(9) 3384.

The figure is a raster (1018 x 549 px, extracted from page 13 of the
PDF with ``pdfimages -png``): blue = filtered PMU record of the 345 MW
event, orange = the authors' simulated model.  The axes are calibrated
on the grid lines (11 horizontal lines 49.90 ... 49.40 Hz, 39 vertical
lines 0.3 ... 11.7 s); each curve is the colour-weighted centroid of
its pixels per column.  Where both curves overlap (first 0.2 s) the
line is grey and is taken for both.

Usage: python digitize_fig19.py fig19_page13.png OUT_DIR
"""

from __future__ import annotations

import csv
import sys
from pathlib import Path

import numpy as np
from PIL import Image

ROWS = np.array([156, 191, 226, 260, 295, 329, 365, 399, 434, 468, 503], float)
COLS = np.array(
    [91, 115.5, 139, 163, 187.5, 211, 235, 258.5, 283, 306, 330.5, 355, 378]
    + [402.5, 426, 450, 474.5, 498, 522, 545.5, 570, 593, 617.5, 642, 665]
    + [689.5, 713, 737, 760.5, 785, 809, 832, 857, 880, 904, 929, 952, 976, 1000]
)


def main(png: str, out: str) -> None:
    """Write OUT/filtered.csv and OUT/simulated.csv (t [s], f_hz [Hz])."""
    im = np.array(Image.open(png).convert("RGB")).astype(float)
    f_grid = 49.90 - 0.05 * np.arange(ROWS.size)
    ay, by = np.polyfit(ROWS, f_grid, 1)
    t_grid = 0.3 * (1 + np.arange(COLS.size))
    ax, bx = np.polyfit(COLS, t_grid, 1)
    r, g, b = im[..., 0], im[..., 1], im[..., 2]
    gray = ((np.abs(r - g) < 8) & (np.abs(g - b) < 8) & (r < 200)) * (255.0 - r)
    for y0 in ROWS.astype(int):  # mask the grid lines
        gray[y0 - 1 : y0 + 2, :] = 0.0
    curves = {
        "filtered": np.clip(b - r - 20.0, 0.0, None),
        "simulated": np.clip(r - b - 20.0, 0.0, None),
    }
    for name, weight in curves.items():
        pts = []
        for x in range(70, 1012):
            col = weight[150:510, x]
            if col.sum() < 30:
                col = gray[150:510, x]
                if col.sum() < 30 or x > 200:
                    continue
            y = 150 + (np.arange(col.size) * col).sum() / col.sum()
            pts.append((ax * x + bx, ay * y + by))
        with (Path(out) / f"{name}.csv").open("w", newline="", encoding="utf-8") as fh:
            w = csv.writer(fh)
            w.writerow(["t", "f_hz"])
            w.writerows([f"{t:.4f}", f"{f:.5f}"] for t, f in pts)
        a = np.array(pts)
        i = int(a[:, 1].argmin())
        print(
            f"{name}: {len(pts)} points, t {a[0, 0]:.3f}..{a[-1, 0]:.3f} s, "
            f"min {a[i, 1]:.4f} Hz at {a[i, 0]:.2f} s"
        )
    res_y = np.abs(np.polyval([ay, by], ROWS) - f_grid).max() * 1e3
    res_x = np.abs(np.polyval([ax, bx], COLS) - t_grid).max()
    print(
        f"grid fit residual {res_y:.2f} mHz, {res_x:.3f} s; "
        f"scale {abs(ay) * 1e3:.2f} mHz/px, {ax:.4f} s/px"
    )


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
