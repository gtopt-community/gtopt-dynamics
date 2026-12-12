"""Digitize the 830 MW stage-by-stage curve of Li et al. 2020, Fig. 12.

C. Li et al., "Continuous Under-Frequency Load Shedding Scheme for Power
System Adaptive Frequency Control", IEEE Trans. Power Systems 35(2),
2020, doi:10.1109/TPWRS.2019.2943150; accepted manuscript
https://www.osti.gov/servlets/purl/1823370, page 7, Fig. 12 ("Generator
tripping events of New England model with no spinning reserve", COI
frequency).  The raster image is extracted with
``pdfimages -f 7 -l 7 -png osti_1823370.pdf fig`` (746 x 367 px, 220 ppi);
it is not redistributed here, only the digitized points.

Method (WebPlotDigitizer-style, automatic): the axes are calibrated on
the image's own marks -- x ticks t = 0, 5, 10, 15, 20 s at columns 111.5,
251.5, 391.5, 530.5, 670.5 (27.95 px/s), the grey grid lines f = 60.0
and 59.5 Hz at rows 62 and 131 (138 px/Hz) -- then the green dashed (stage-by-stage) 830 MW curve is
followed column by column from t = 20 s back to t = 0 (it is the
highest curve at the end; the curves overlap near the nadir): in each column the topmost green
pixel within 8 px of the last accepted point is taken (the 830 MW event
has the smallest loss, so its curve is the highest one).  Columns without a green pixel (dash gaps,
the red curves drawn on top) are skipped, and the legend's line sample
is masked.  Resolution: 0.036 s and
0.0072 Hz per pixel; line width ~2 px.

Usage: python3 digitize_fig12.py FIG.png OUT.csv
"""

import csv
import sys

import numpy as np
from PIL import Image

X0, X20 = 111.5, 670.5  # columns of t = 0 s and t = 20 s
Y60, Y595 = 62.0, 131.0  # rows of f = 60.0 Hz and 59.5 Hz
TRACK = 8  # [px] largest jump between successive accepted points
LEGEND = (355, 425, 235, 275)  # x0, x1, y0, y1 of the legend's line marks


def main() -> None:
    img = np.asarray(Image.open(sys.argv[1]).convert("RGB")).astype(int)
    r, g, b = img[:, :, 0], img[:, :, 1], img[:, :, 2]
    green = (g > 100) & (r < 90) & (b < 90) & (g - r > 40)
    green[LEGEND[2] : LEGEND[3], LEGEND[0] : LEGEND[1]] = False
    rows = []
    # traced right to left from the highest curve at t = 20 s (the
    # curves overlap around the nadir, the 830 MW one ends highest)
    y_prev = float(np.nonzero(green[:, int(X20) - 2])[0].min())
    for x in range(int(X20) - 1, int(X0) + 1, -1):
        ys = np.nonzero(green[:, x])[0]
        # follow the curve: green pixels within TRACK px of the last
        # point (a dash gap or another curve further away is skipped),
        # the topmost of them (the 830 MW curve is the highest)
        near = ys[np.abs(ys - y_prev) <= TRACK]
        if near.size == 0:
            continue
        y = float(near.min()) + 0.5
        y_prev = y
        t = 20.0 * (x - X0) / (X20 - X0)
        f = 60.0 - 0.5 * (y - Y60) / (Y595 - Y60)
        rows.append((round(t, 4), round(f, 4)))
    rows.reverse()
    with open(sys.argv[2], "w", newline="", encoding="utf-8") as fh:
        w = csv.writer(fh)
        w.writerow(["t_s", "f_hz"])
        w.writerows(rows)


if __name__ == "__main__":
    main()
