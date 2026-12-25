#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Compare a gtopt-dynamics run of ieee39_tr18 with the TR-18 MATLAB files.

The reference files (IEEE PES TR-18 task force, MATLAB base case of the
IEEE 39-bus system: Ared, Aeig, x0, y0, time, x) have no licence and are
NOT part of this repository: pass the directory that holds them
(``--ref DIR``; file names ``IEEE39__data__base__<name>.<ext>`` as
fetched from the Internet Archive copy of
http://www.sel.eesc.usp.br/ieee/IEEE39/data/base/, or plain
``<name>.<ext>``).  Nothing is executed from that directory; the .mat
trajectory needs scipy, everything else reads the CSV copies.

Inputs from gtopt_dyn (README.md, "Reproducir"):
  --ss DIR      --small-signal 1 --ss-out DIR (modes.csv, participation.csv,
                and state_matrix.csv when the build writes it)
  --init FILE   --out FILE of a short flat run (every unknown at t = 0)
  --report FILE --report FILE of that run (generator P, Q)
  --traj FILE   --out FILE of the fault run (G<k>.delta, G<k>.dw)

Prints the comparison tables (markdown) and, with --out-dir, writes them
as CSV.

    python3 -I compare.py --ref REF --ss ss --init init.csv --traj traj.csv
"""

from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np

N_GEN = 10
N_STATES = 209
OMEGA_S = 120.0 * math.pi  # [rad/s] the report's speed is in rad/s
# Reference state layout (report section 5.1, checked on x0 and the zero
# rows of Ared): 4 per machine (E'q, E'd, delta, omega [rad/s]) from 1,
# AVR (Vf, Efd, xi, Efd limit, VREF) from 110, PSS (xW, xP, xQ, limits)
# from 160 (1-based).
GEN_STATES = ("eqp", "edp", "delta", "omega")
AVR_FIRST = 110
AVR_STATES = ("vf", "efd", "xi", "efdmax", "vref")
PSS_FIRST = 160
PSS_STATES = ("xw", "xp", "xq", "max", "min")
# y0: 13 per machine (Vr, Vi, Ir, Ii, ...), network Vr, Vi, Ir, Ii per bus
# from 131 (1-based)
Y_GEN = 13
Y_BUS_FIRST = 131
# Table 10 of the report: the indices (1-based, into Aeig) it lists
TABLE10 = (27, 29, 31, 33, 35, 37, 39, 41, 57)


def ref_file(ref: Path, name: str, ext: str) -> Path:
    """The reference file, with or without the archive prefix."""
    for cand in (ref / f"IEEE39__data__base__{name}.{ext}", ref / f"{name}.{ext}"):
        if cand.is_file():
            return cand
    raise FileNotFoundError(f"{name}.{ext} not in {ref}")


def read_matrix(path: Path) -> np.ndarray:
    """A numeric CSV (no header) through the csv module."""
    with path.open(newline="", encoding="utf-8") as f:
        rows = [[float(v) for v in r] for r in csv.reader(f) if r]
    return np.array(rows)


def read_eigs(path: Path) -> np.ndarray:
    """Aeig.csv: header Real,Imaginary."""
    with path.open(newline="", encoding="utf-8") as f:
        rows = list(csv.DictReader(f, skipinitialspace=True))
    return np.array([complex(float(r["Real"]), float(r["Imaginary"])) for r in rows])


def ref_names() -> dict[int, str]:
    """0-based reference state index -> gtopt-like name."""
    names = {}
    for g in range(N_GEN):
        for j, s in enumerate(GEN_STATES):
            names[4 * g + j] = f"G{g + 1:02d}.{s}"
        for j, s in enumerate(AVR_STATES):
            names[AVR_FIRST - 1 + 5 * g + j] = f"G{g + 1:02d}.avr.{s}"
        for j, s in enumerate(PSS_STATES):
            names[PSS_FIRST - 1 + 5 * g + j] = f"G{g + 1:02d}.pss.{s}"
    return names


def modal(a: np.ndarray):
    """Eigenvalues, right vectors and participation (p = v * w, W = V^-1)."""
    lam, v = np.linalg.eig(a)
    w = np.linalg.inv(v)
    p = v * w.T
    return lam, p


def ref_modes(a: np.ndarray) -> list[dict]:
    """Oscillatory reference modes (Im > 0) with machine participations."""
    names = ref_names()
    lam, p = modal(a)
    out = []
    for i, li in enumerate(lam):
        if li.imag <= 1e-3:
            continue
        mag = np.abs(p[:, i])
        em = sum(mag[4 * g + 2] + mag[4 * g + 3] for g in range(N_GEN))
        top = int(np.argmax(mag))
        machine = np.array(
            [mag[4 * g + 2] + mag[4 * g + 3] for g in range(N_GEN)], dtype=float
        )
        out.append(
            {
                "lambda": complex(li),
                "em": em > mag.sum() - em or top % 4 in (2, 3) and top < 40,
                "machine": machine,
                "top": names.get(top, str(top)),
            }
        )
    return out


def read_csv_rows(path: Path) -> list[dict]:
    """A CSV with a header, as dicts."""
    with path.open(newline="", encoding="utf-8") as f:
        return list(csv.DictReader(f))


def gtopt_modes(ss: Path) -> list[dict]:
    """gtopt modes with machine participations (from participation.csv)."""
    modes = {
        int(r["mode"]): {
            "lambda": complex(float(r["real"]), float(r["imag"])),
            "em": r["electromechanical"] == "1",
            "machine": np.zeros(N_GEN),
            "top": r["top_state"],
        }
        for r in read_csv_rows(ss / "modes.csv")
    }
    for r in read_csv_rows(ss / "participation.csv"):
        if r["role"] not in ("rotor_angle", "rotor_speed"):
            continue
        m = modes.get(int(r["mode"]))
        if m is not None:
            g = int(r["device"].lstrip("G")) - 1
            m["machine"][g] += abs(complex(float(r["p_re"]), float(r["p_im"])))
    return [m for m in modes.values() if m["lambda"].imag > 1e-3]


def similarity(a: np.ndarray, b: np.ndarray) -> float:
    """Cosine of two machine-participation vectors."""
    na = float(np.linalg.norm(a))
    nb = float(np.linalg.norm(b))
    return float(a @ b) / (na * nb) if na > 0.0 and nb > 0.0 else 0.0


def match(ref: list[dict], got: list[dict]) -> list[tuple[dict, dict, float]]:
    """One-to-one match by mode shape (machine participation), greedy on
    the cosine; ties broken by the eigenvalue distance."""
    cand = sorted(
        (
            (-similarity(r["machine"], g["machine"]), abs(r["lambda"] - g["lambda"]))
            + (i, j)
            for i, r in enumerate(ref)
            for j, g in enumerate(got)
        ),
    )
    used_r: set[int] = set()
    used_g: set[int] = set()
    out = []
    for neg_s, _d, i, j in cand:
        if i in used_r or j in used_g:
            continue
        used_r.add(i)
        used_g.add(j)
        out.append((ref[i], got[j], -neg_s))
    return out


def freq(lam: complex) -> float:
    """Frequency [Hz]."""
    return lam.imag / (2.0 * math.pi)


def zeta(lam: complex) -> float:
    """Damping ratio [-]."""
    return -lam.real / abs(lam)


def em_table(ref: list[dict], got: list[dict]) -> list[dict]:
    """Electromechanical modes, matched by shape."""
    rows = []
    for r, g, s in match([m for m in ref if m["em"]], [m for m in got if m["em"]]):
        rows.append(
            {
                "machines": "+".join(
                    f"G{k + 1}"
                    for k in np.argsort(-r["machine"])[:2]
                    if r["machine"][k] > 0.3 * r["machine"].max()
                ),
                "f_ref_hz": freq(r["lambda"]),
                "f_gtopt_hz": freq(g["lambda"]),
                "df_pct": 100.0 * (freq(g["lambda"]) / freq(r["lambda"]) - 1.0),
                "zeta_ref_pct": 100.0 * zeta(r["lambda"]),
                "zeta_gtopt_pct": 100.0 * zeta(g["lambda"]),
                "dzeta_pp": 100.0 * (zeta(g["lambda"]) - zeta(r["lambda"])),
                "shape_cos": s,
                "ref_lambda": r["lambda"],
                "gtopt_lambda": g["lambda"],
            }
        )
    return sorted(rows, key=lambda x: -x["f_ref_hz"])


def table10(eigs: np.ndarray, got: list[dict]) -> list[dict]:
    """The report's Table 10, each matched to the nearest gtopt mode."""
    rows = []
    for idx in TABLE10:
        lam = complex(eigs[idx - 1])
        g = min(got, key=lambda m, lam=lam: abs(m["lambda"] - lam))
        rows.append(
            {
                "index": idx,
                "ref_lambda": lam,
                "gtopt_lambda": g["lambda"],
                "abs_dlambda": abs(g["lambda"] - lam),
                "gtopt_top": g["top"],
            }
        )
    return rows


def first_row(path: Path) -> dict[str, float]:
    """The t = 0 row of a gtopt trajectory CSV."""
    with path.open(newline="", encoding="utf-8") as f:
        row = next(csv.DictReader(f))
    return {k: float(v) for k, v in row.items()}


def report_powers(report: Path | None) -> dict[str, complex]:
    """Generator P + jQ [p.u. on 100 MVA] of a gtopt_dyn --report."""
    if report is None:
        return {}
    data = json.loads(report.read_text(encoding="utf-8"))
    return {
        g["name"]: complex(g["p_mw"], g["q_mvar"]) / 100.0 for g in data["generators"]
    }


def bus_rows(y0: np.ndarray, z: dict[str, float]) -> list[dict]:
    """Bus |V| and angle: the report's y0 against gtopt's t = 0 row."""
    rows = []
    for b in range(1, 40):
        i = Y_BUS_FIRST - 1 + 4 * (b - 1)
        vr = complex(y0[i], y0[i + 1])
        vg = complex(z[f"Bus {b:02d}.vr"], z[f"Bus {b:02d}.vi"])
        rows.append({"quantity": f"Bus {b:02d} |V|", "ref": abs(vr), "gtopt": abs(vg)})
        rows.append(
            {
                "quantity": f"Bus {b:02d} angle [deg]",
                "ref": math.degrees(np.angle(vr)),
                "gtopt": math.degrees(np.angle(vg)),
            }
        )
    return rows


def machine_rows(
    x0: np.ndarray, y0: np.ndarray, z: dict[str, float], sg: dict[str, complex]
) -> list[dict]:
    """Machine states, Efd and P, Q of each unit."""
    rows = []
    for g in range(N_GEN):
        name = f"G{g + 1:02d}"
        for j, s in ((0, "eqp"), (1, "edp"), (2, "delta")):
            rows.append(
                {
                    "quantity": f"{name}.{s}",
                    "ref": x0[4 * g + j],
                    "gtopt": z[f"{name}.{s}"],
                }
            )
        rows.append(
            {
                "quantity": f"{name}.efd",
                "ref": x0[AVR_FIRST + 5 * g],
                "gtopt": z[f"{name}.avr.efd"],
            }
        )
        yi = Y_GEN * g
        s_ref = (
            complex(y0[yi], y0[yi + 1]) * complex(y0[yi + 2], y0[yi + 3]).conjugate()
        )
        s_got = sg.get(name, complex(math.nan, math.nan))
        rows.append(
            {"quantity": f"{name} P [p.u.]", "ref": s_ref.real, "gtopt": s_got.real}
        )
        rows.append(
            {"quantity": f"{name} Q [p.u.]", "ref": s_ref.imag, "gtopt": s_got.imag}
        )
    return rows


def init_table(ref: Path, init: Path, report: Path | None) -> list[dict]:
    """Load flow (bus V, angle, generator P, Q) and machine / AVR initial
    states."""
    x0 = read_matrix(ref_file(ref, "x0", "csv")).ravel()
    y0 = read_matrix(ref_file(ref, "y0", "csv")).ravel()
    z = first_row(init)
    rows = bus_rows(y0, z) + machine_rows(x0, y0, z, report_powers(report))
    for r in rows:
        r["diff"] = r["gtopt"] - r["ref"]
    return rows


def read_state_matrix(path: Path) -> tuple[np.ndarray, dict[str, int]]:
    """gtopt's state_matrix.csv: A (dense) and the state -> index map."""
    states: dict[str, int] = {}
    entries = []
    for r in read_csv_rows(path):
        states.setdefault(r["row_state"], int(r["row"]))
        states.setdefault(r["col_state"], int(r["col"]))
        entries.append((int(r["row"]), int(r["col"]), float(r["value"])))
    n = max(states.values()) + 1
    a = np.zeros((n, n))
    for i, j, v in entries:
        a[i, j] = v
    return a, states


def eliminate_fast(
    a: np.ndarray, states: dict[str, int]
) -> tuple[np.ndarray, dict[str, int]]:
    """Singular perturbation: the subtransient states (T'' -> 0) in
    quasi-steady state, A_ss - A_sf A_ff^-1 A_fs."""
    n = a.shape[0]
    fast = [k for s, k in states.items() if s.endswith((".eqpp", ".edpp"))]
    if not fast:
        return a, states
    slow = [k for k in range(n) if k not in fast]
    a_s = a[np.ix_(slow, slow)] - a[np.ix_(slow, fast)] @ np.linalg.solve(
        a[np.ix_(fast, fast)], a[np.ix_(fast, slow)]
    )
    pos = {k: i for i, k in enumerate(slow)}
    return a_s, {s: pos[k] for s, k in states.items() if k in pos}


# report state -> gtopt state name, and its scale: gtopt's dw is in p.u.
# of the speed, the report's omega in rad/s, so A_ref[i, j] = s_i A[i, j]
# / s_j
GTOPT_STATE = {"eqp": ("eqp", 1.0), "edp": ("edp", 1.0), "delta": ("delta", 1.0)}
GTOPT_STATE["omega"] = ("dw", OMEGA_S)


def state_matrix_table(ref: Path, ss: Path) -> list[dict]:
    """Machine block of A (rows / columns E'q, E'd, delta, omega) against
    Ared, gtopt's subtransient states eliminated (singular perturbation)
    and omega scaled to rad/s.  Needs ss/state_matrix.csv."""
    path = ss / "state_matrix.csv"
    if not path.is_file():
        return []
    ared = read_matrix(ref_file(ref, "Ared", "csv"))
    a_s, pos = eliminate_fast(*read_state_matrix(path))
    # (reference index, gtopt index, scale, label)
    keys = [
        (
            4 * g + i,
            pos[f"G{g + 1:02d}.{GTOPT_STATE[s][0]}"],
            GTOPT_STATE[s][1],
            f"G{g + 1:02d}.{s}",
        )
        for g in range(N_GEN)
        for i, s in enumerate(GEN_STATES)
        if f"G{g + 1:02d}.{GTOPT_STATE[s][0]}" in pos
    ]
    return [
        {
            "row": ki[3],
            "col": kj[3],
            "ref": ared[ki[0], kj[0]],
            "gtopt": a_s[ki[1], kj[1]] * ki[2] / kj[2],
            "diff": a_s[ki[1], kj[1]] * ki[2] / kj[2] - ared[ki[0], kj[0]],
        }
        for ki in keys
        for kj in keys
        if ared[ki[0], kj[0]] != 0.0 or a_s[ki[1], kj[1]] != 0.0
    ]


def series(rows: list[dict], name: str, keep: np.ndarray) -> np.ndarray:
    """One column of a trajectory, the kept samples."""
    return np.array([float(r[name]) for r in rows])[keep]


def traj_table(ref: Path, traj: Path) -> list[dict]:
    """Rotor angles (relative to unit 1) and speeds [p.u.] of the fault
    run, the gtopt trajectory interpolated on the reference times."""
    from scipy.io import loadmat  # pylint: disable=import-outside-toplevel

    x = next(
        v
        for k, v in loadmat(ref_file(ref, "x", "mat")).items()
        if not k.startswith("__")
    )
    t_ref = read_matrix(ref_file(ref, "time", "csv")).ravel()
    with traj.open(newline="", encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    t = np.array([float(r["t"]) for r in rows])
    keep = np.r_[np.diff(t) > 0.0, True]  # the last sample of an event time
    out = []
    d1 = series(rows, "G01.delta", keep)
    for g in range(N_GEN):
        name = f"G{g + 1:02d}"
        ed = np.interp(t_ref, t[keep], series(rows, f"{name}.delta", keep) - d1)
        ed -= x[4 * g + 2] - x[2]
        ew = np.interp(t_ref, t[keep], series(rows, f"{name}.dw", keep))
        ew -= x[4 * g + 3] / OMEGA_S
        out.append(
            {
                "machine": name,
                "max_ddelta_rad": float(np.max(np.abs(ed))),
                "rms_ddelta_rad": float(np.sqrt(np.mean(ed**2))),
                "max_dw_ref_pu": float(np.max(np.abs(x[4 * g + 3] / OMEGA_S))),
                "max_ddw_pu": float(np.max(np.abs(ew))),
                "rms_ddw_pu": float(np.sqrt(np.mean(ew**2))),
            }
        )
    return out


def fmt(v) -> str:
    """Cell text."""
    if isinstance(v, complex):
        return f"{v.real:.4f}{v.imag:+.4f}j"
    if isinstance(v, float):
        return "" if math.isnan(v) else f"{v:.6g}"
    return str(v)


def show(title: str, rows: list[dict], out_dir: Path | None, name: str) -> None:
    """Print a markdown table; write it as CSV with --out-dir."""
    if not rows:
        print(f"\n## {title}\n\n(no data)")
        return
    keys = list(rows[0])
    print(f"\n## {title}\n")
    print("| " + " | ".join(keys) + " |")
    print("|" + "---|" * len(keys))
    for r in rows:
        print("| " + " | ".join(fmt(r[k]) for k in keys) + " |")
    if out_dir is not None:
        out_dir.mkdir(parents=True, exist_ok=True)
        with (out_dir / f"{name}.csv").open("w", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=keys)
            w.writeheader()
            w.writerows({k: fmt(r[k]) for k in keys} for r in rows)


def main() -> None:
    """Command line."""
    ap = argparse.ArgumentParser(description=__doc__.split("\n", 1)[0])
    ap.add_argument("--ref", type=Path, required=True)
    ap.add_argument("--ss", type=Path, required=True)
    ap.add_argument("--init", type=Path)
    ap.add_argument("--report", type=Path)
    ap.add_argument("--traj", type=Path)
    ap.add_argument("--out-dir", type=Path)
    args = ap.parse_args()

    ared = read_matrix(ref_file(args.ref, "Ared", "csv"))
    assert ared.shape == (N_STATES, N_STATES), ared.shape
    eigs = read_eigs(ref_file(args.ref, "Aeig", "csv"))
    ref = ref_modes(ared)
    got = gtopt_modes(args.ss)
    show("Electromechanical modes", em_table(ref, got), args.out_dir, "em_modes")
    show("Table 10 of the report", table10(eigs, got), args.out_dir, "table10")
    osc = [
        {
            "ref_lambda": r["lambda"],
            "gtopt_lambda": g["lambda"],
            "abs_dlambda": abs(g["lambda"] - r["lambda"]),
            "shape_cos": s,
            "ref_top": r["top"],
            "gtopt_top": g["top"],
        }
        for r, g, s in match(ref, got)
        if r["lambda"].imag > 0.1
    ]
    show(
        "Every oscillatory mode (shape matched)",
        sorted(osc, key=lambda x: -x["ref_lambda"].imag),
        args.out_dir,
        "all_modes",
    )
    if args.init is not None:
        show(
            "Initial state",
            init_table(args.ref, args.init, args.report),
            args.out_dir,
            "init",
        )
    show(
        "State matrix, machine block",
        state_matrix_table(args.ref, args.ss),
        args.out_dir,
        "state_matrix",
    )
    if args.traj is not None:
        show("Fault run", traj_table(args.ref, args.traj), args.out_dir, "traj")


if __name__ == "__main__":
    main()
