"""Compare gtopt_stab IEEE 39 UFLS runs with Li et al. 2020, Fig. 12.

Reference: fig12_830mw_stage.csv (digitize_fig12.py), the COI frequency
of the 830 MW trip (generator 38) with the stage-by-stage scheme and no
spinning reserve.  Our COI frequency is sum(H_i dw_i) / sum(H_i) over the
machines still connected (the tripped unit excluded), f = 60 (1 + .).

Usage:
  python3 compare.py OUT.csv LABEL:DYN.json:TRAJ.csv:SHED.csv [...]

Writes one row per run: nadir and its time, f at 20 s (the end of the
figure) and at 60 s, RMS and max error against the digitized curve on
[1, 20] s, and the shed per stage (MW).  The paper gives no shed amounts
(figure only), so those columns have no reference.
"""

import csv
import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
TRIPPED = "G 09"  # generator 38 in the paper
F0 = 60.0


def read_cols(path: str) -> dict[str, np.ndarray]:
    with open(path, encoding="utf-8") as fh:
        rows = list(csv.reader(fh))
    head = rows[0]
    data = np.array([[float(v) for v in r] for r in rows[1:]])
    return {h: data[:, k] for k, h in enumerate(head)}


def coi(dyn_path: str, traj: dict[str, np.ndarray]) -> np.ndarray:
    dyn = json.loads(Path(dyn_path).read_text(encoding="utf-8"))
    num = np.zeros_like(traj["t"])
    den = 0.0
    for g in dyn["gencls_array"]:
        if g["name"] == TRIPPED:
            continue
        hs = g["h"] * g.get("mbase", 100.0)
        num += hs * traj[f"{g['name']}.dw"]
        den += hs
    return F0 * (1.0 + num / den)


def main() -> None:
    ref = read_cols(str(HERE / "fig12_830mw_stage.csv"))
    rt, rf = ref["t_s"], ref["f_hz"]
    k = int(np.argmin(rf))
    out_rows = [
        {
            "run": "Li et al. 2020 Fig. 12 (digitized)",
            "nadir_hz": rf[k],
            "t_nadir_s": rt[k],
            "f_20s_hz": float(np.interp(19.9, rt, rf)),
        }
    ]
    for spec in sys.argv[2:]:
        label, dyn, traj_path, shed_path = spec.split(":")
        tr = read_cols(traj_path)
        t, f = tr["t"], coi(dyn, tr)
        n = int(np.argmin(f))
        win = (rt >= 1.0) & (rt <= 19.9)
        err = np.interp(rt[win], t, f) - rf[win]
        row = {
            "run": label,
            "nadir_hz": f[n],
            "t_nadir_s": t[n],
            "f_20s_hz": float(np.interp(19.9, t, f)),
            "f_60s_hz": float(np.interp(60.0, t, f)) if t[-1] >= 60.0 else "",
            "rms_err_hz": float(np.sqrt(np.mean(err**2))),
            "max_err_hz": float(np.max(np.abs(err))),
            "err_nadir_hz": f[n] - rf[k],
            "err_t_nadir_s": t[n] - rt[k],
            "err_f_20s_hz": float(np.interp(19.9, t, f) - np.interp(19.9, rt, rf)),
        }
        with open(shed_path, encoding="utf-8") as fh:
            for s in csv.DictReader(fh):
                row[f"shed_stage{s['stage']}_mw"] = float(s["shed_mw"])
        out_rows.append(row)
    keys: list[str] = []
    for r in out_rows:
        keys += [c for c in r if c not in keys]
    with open(sys.argv[1], "w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=keys)
        w.writeheader()
        w.writerows(out_rows)


if __name__ == "__main__":
    main()
