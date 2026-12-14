#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""COI frequency of cases/ieee39_ufls (calibrated H) with and without UFLS,
UFLS scheme of Li et al., IEEE Trans. PWRS 35(2), 2020, Table I.

    python3 plot_ufls.py CASE_DIR OUT_DIR
OUT_DIR holds ieee39_ufls_hli.csv, ieee39_ufls_hli/shed_by_stage.csv and
noufls_hli.csv (gtopt_dyn runs, 20 s, dt 0.01 s)."""
import csv
import json
import sys
from pathlib import Path

import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

case, out = Path(sys.argv[1]), Path(sys.argv[2])
F0, TRIPPED = 60.0, "G 09"


def cols(p):
    with open(p, encoding="utf-8") as fh:
        rows = list(csv.reader(fh))
    a = np.array([[float(v) for v in r] for r in rows[1:]])
    return {h: a[:, k] for k, h in enumerate(rows[0])}


def coi(tr):
    dyn = json.loads((case / "ieee39_ufls_hli.dyn.json").read_text(encoding="utf-8"))
    num, den = np.zeros_like(tr["t"]), 0.0
    for g in dyn["gencls_array"]:
        if g["name"] == TRIPPED:
            continue
        hs = g["h"] * g.get("mbase", 100.0)
        num += hs * tr[f"{g['name']}.dw"]
        den += hs
    return F0 * (1.0 + num / den)


w = cols(out / "ieee39_ufls_hli.csv")
n = cols(out / "noufls_hli.csv")
shed = list(csv.DictReader(open(out / "ieee39_ufls_hli" / "shed_by_stage.csv", encoding="utf-8")))

c1, c2, ink, ink2 = "#257de0", "#f47230", "#191919", "#666666"
fig, ax = plt.subplots(figsize=(8, 4.2), dpi=200)
fig.patch.set_facecolor("white")
for f in (59.5, 59.3, 59.1, 58.9):
    ax.axhline(f, color="#d9d9d9", lw=0.8, ls="--", zorder=0)
ax.text(19.8, 58.85, "UFLS thresholds 59.5 / 59.3 / 59.1 / 58.9 Hz", ha="right", va="top",
        fontsize=7.5, color=ink2)
ax.plot(n["t"], coi(n), color=c2, lw=2, label="gtopt_dyn, no UFLS")
ax.plot(w["t"], coi(w), color=c1, lw=2, label="gtopt_dyn, with UFLS")
fw = coi(w)
for s in shed:
    t0 = float(s["t_first_s"])
    y = float(np.interp(t0, w["t"], fw))
    ax.annotate(f"stage {s['stage']}: −{float(s['shed_mw']):.0f} MW", xy=(t0, y),
                xytext={"1": (4.0, 59.75), "2": (5.5, 59.55), "5": (12.5, 58.95)}.get(s["stage"], (t0 + 1, y - 0.3)), fontsize=7.5,
                color=ink2, arrowprops={"arrowstyle": "-", "color": "#999999", "lw": 0.8})
ax.set_xlim(0, 20)
ax.set_xlabel("time [s]", color=ink)
ax.set_ylabel("centre-of-inertia frequency [Hz]", color=ink)
ax.set_title("IEEE 39-bus, loss of G09 (830 MW) at t = 1 s: under-frequency load shedding",
             fontsize=10, color=ink, loc="left")
ax.grid(color="#efefef", lw=0.8)
for sp in ("top", "right"):
    ax.spines[sp].set_visible(False)
for sp in ("left", "bottom"):
    ax.spines[sp].set_color("#bbbbbb")
ax.tick_params(colors=ink2)
ax.legend(frameon=False, fontsize=8, loc="lower left")
fig.tight_layout()
fig.savefig(out / "ieee39_ufls_frequency.png")
print("nadir with", fw.min(), "no-ufls end", coi(n)[-1])
