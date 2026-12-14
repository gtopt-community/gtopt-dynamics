#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Swing curves of cases/ieee9_classical (README figure).

    for s in bdf trap; do
      gtopt_dyn --case cases/ieee9_classical/ieee9.json \\
        --dyn cases/ieee9_classical/ieee9.dyn.json --solver $s \\
        --t-end 3 --dt 0.002 --out DIR/ieee9_$s.csv
    done
    python3 docs/figures/plot_ieee9_swing.py DIR   # -> DIR/ieee9_classical_swing.png
"""
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

d = sys.argv[1]
b = pd.read_csv(f"{d}/ieee9_bdf.csv")
t = pd.read_csv(f"{d}/ieee9_trap.csv")
deg = 180 / np.pi
c1, c2, ink, ink2 = "#257de0", "#f47230", "#191919", "#666666"
fig, ax = plt.subplots(figsize=(8, 4.2), dpi=200)
fig.patch.set_facecolor("white")
ax.axvspan(1.0, 1.083, color="#efefef", zorder=0)
ax.text(0.97, 0.47, "fault at B7, 1.0 s\ncleared 1.083 s\n(line 5–7 opened)", transform=ax.get_xaxis_transform(),
        ha="right", va="top", fontsize=8, color=ink2)
for col, c, lab in (("G2", c1, "δ₂ − δ₁"), ("G3", c2, "δ₃ − δ₁")):
    ax.plot(b.t, (b[f"{col}.delta"] - b["G1.delta"]) * deg, color=c, lw=2, label=f"{lab}  BDF")
    ax.plot(t.t[::15], ((t[f"{col}.delta"] - t["G1.delta"]) * deg)[::15], ls="none", marker="o",
            ms=4, mfc="white", mec=c, mew=1.2, label=f"{lab}  trapezoidal")
ax.set_xlabel("time [s]", color=ink)
ax.set_ylabel("rotor angle relative to G1 [deg]", color=ink)
ax.set_title("IEEE 9-bus (WSCC), classical machines — Anderson & Fouad, Example 2.6",
             fontsize=10, color=ink, loc="left")
ax.grid(color="#e6e6e6", lw=0.8)
for s in ("top", "right"):
    ax.spines[s].set_visible(False)
for s in ("left", "bottom"):
    ax.spines[s].set_color("#bbbbbb")
ax.tick_params(colors=ink2)
ax.set_xlim(0, 3)
ax.legend(frameon=False, fontsize=8, ncol=1, loc="upper left")
fig.tight_layout()
fig.savefig(f"{d}/ieee9_classical_swing.png")
print((b.t.iloc[-1]), float(((b["G2.delta"]-b["G1.delta"])*deg).max()), float(((b["G3.delta"]-b["G1.delta"])*deg).max()))
