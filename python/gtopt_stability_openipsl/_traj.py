# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""gtopt_dyn trajectory vs OpenModelica result: the error table.

The signal map of the export (``signals.json``) names, for each
``gtopt_dyn --out-signals standard`` column, the Modelica variable, its
scale to the gtopt unit and its family.  The OpenModelica series is
interpolated onto the gtopt time grid (common time span), samples within
``guard`` of a switching instant are left out (both simulators jump
there, at slightly different times), and each signal gets its maximum
absolute error (with units), RMS error, time of the maximum and a
pass / fail against its family's tolerance.
"""

from __future__ import annotations

import csv
import json
import math
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np
from numpy.typing import NDArray

FloatArray = NDArray[np.float64]  # pylint: disable=invalid-name

#: Default tolerance by family (absolute, in the family's unit).
FAMILY_TOL: dict[str, float] = {
    "voltage": 5e-3,  # p.u.
    "bus_angle": 0.5,  # deg
    "rotor_angle": 1e-2,  # rad
    "speed": 2e-4,  # p.u.
    "power": 2e-2,  # p.u. (machine base)
    "control": 2e-2,  # p.u.
}


def read_series(path: Path) -> tuple[FloatArray, dict[str, FloatArray]]:
    """Time and columns of a CSV (``t`` or ``time`` first)."""
    with path.open(newline="", encoding="utf-8") as fh:
        rows = list(csv.reader(fh))
    if not rows:
        raise ValueError(f"{path}: empty")
    head = [h.strip() for h in rows[0]]
    data = np.array(
        [[float(x) if x.strip() else math.nan for x in r] for r in rows[1:] if r],
        dtype=np.float64,
    )
    if data.size == 0:
        raise ValueError(f"{path}: no samples")
    tcol = 0
    for k, h in enumerate(head):
        if h in ("t", "time"):
            tcol = k
            break
    t = data[:, tcol]
    cols = {h: data[:, k] for k, h in enumerate(head) if k != tcol}
    # OpenModelica repeats the sample of an event: keep the last one
    keep = np.append(np.diff(t) > 0, True)
    return t[keep], {k: v[keep] for k, v in cols.items()}


@dataclass(frozen=True)
class SignalError:
    """The error of one signal."""

    signal: str
    family: str
    unit: str
    max_abs: float
    rms: float
    t_max: float
    tol: float
    samples: int

    @property
    def passed(self) -> bool:
        """Within the family tolerance."""
        return self.max_abs <= self.tol

    def row(self) -> dict[str, Any]:
        """CSV row."""
        return {
            "signal": self.signal,
            "family": self.family,
            "unit": self.unit,
            "max_abs_error": f"{self.max_abs:.6g}",
            "rms_error": f"{self.rms:.6g}",
            "t_max_s": f"{self.t_max:.6g}",
            "tolerance": f"{self.tol:.6g}",
            "samples": self.samples,
            "pass": "pass" if self.passed else "FAIL",
        }


@dataclass
class Comparison:
    """All signal errors plus what could not be compared."""

    errors: list[SignalError]
    missing_gtopt: list[str]
    missing_modelica: list[str]

    @property
    def passed(self) -> bool:
        """Every compared signal within tolerance (and at least one)."""
        return bool(self.errors) and all(e.passed for e in self.errors)


def compare_series(
    signals: Sequence[Mapping[str, Any]],
    gtopt: tuple[FloatArray, dict[str, FloatArray]],
    omc: tuple[FloatArray, dict[str, FloatArray]],
    *,
    switching: Sequence[float] = (),
    guard: float = 1e-3,
    tol: Mapping[str, float] | None = None,
) -> Comparison:
    # pylint: disable=too-many-locals
    """Errors of every mapped signal present in both series."""
    tols = {**FAMILY_TOL, **(tol or {})}
    tg, gcols = gtopt
    to, ocols = omc
    lo, hi = max(tg[0], to[0]), min(tg[-1], to[-1])
    mask = (tg >= lo) & (tg <= hi)
    for ts in switching:
        mask &= np.abs(tg - ts) > guard
    t = tg[mask]
    errors: list[SignalError] = []
    miss_g: list[str] = []
    miss_o: list[str] = []
    for s in signals:
        name, var = str(s["gtopt"]), str(s["modelica"])
        if name not in gcols:
            miss_g.append(name)
            continue
        if var not in ocols:
            miss_o.append(var)
            continue
        g = gcols[name][mask]
        o = np.interp(t, to, ocols[var] * float(s.get("scale", 1.0)))
        if s.get("relative"):
            g = g - gcols[name][0]
            o = o - ocols[var][0] * float(s.get("scale", 1.0))
        d = np.abs(g - o)
        if d.size == 0:
            continue
        k = int(np.nanargmax(d))
        fam = str(s.get("family", "control"))
        errors.append(
            SignalError(
                signal=name,
                family=fam,
                unit=str(s.get("unit", "")),
                max_abs=float(d[k]),
                rms=float(np.sqrt(np.nanmean(d * d))),
                t_max=float(t[k]),
                tol=float(tols.get(fam, FAMILY_TOL["control"])),
                samples=int(d.size),
            )
        )
    return Comparison(errors, miss_g, miss_o)


_COLUMNS = (
    "signal",
    "family",
    "unit",
    "max_abs_error",
    "rms_error",
    "t_max_s",
    "tolerance",
    "samples",
    "pass",
)


def write_tables(cmp: Comparison, out_dir: Path, title: str = "") -> tuple[Path, Path]:
    """``errors.csv`` and ``errors.md`` (by family, worst first)."""
    out_dir.mkdir(parents=True, exist_ok=True)
    rows = sorted(cmp.errors, key=lambda e: (e.family, -e.max_abs))
    csv_path = out_dir / "errors.csv"
    with csv_path.open("w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=_COLUMNS)
        w.writeheader()
        for e in rows:
            w.writerow(e.row())
    md = [f"# {title or 'gtopt_dyn vs OpenModelica'}", ""]
    md.append(
        "| familia | tolerancia | señales | pasan | peor señal | error máx. | RMS "
        "| t máx. [s] |"
    )
    md.append("|---|---|---|---|---|---|---|---|")
    fams: dict[str, list[SignalError]] = {}
    for e in rows:
        fams.setdefault(e.family, []).append(e)
    for fam, es in sorted(fams.items()):
        worst = max(es, key=lambda e: e.max_abs)
        md.append(
            f"| {fam} | {worst.tol:.3g} {worst.unit} | {len(es)} | "
            f"{sum(e.passed for e in es)} | `{worst.signal}` | "
            f"{worst.max_abs:.3g} {worst.unit} | {worst.rms:.3g} {worst.unit} | "
            f"{worst.t_max:.4g} |"
        )
    md += [
        "",
        "| señal | error máx. | RMS | t máx. [s] | resultado |",
        "|---|---|---|---|---|",
    ]
    for e in rows:
        md.append(
            f"| `{e.signal}` | {e.max_abs:.3g} {e.unit} | {e.rms:.3g} {e.unit} | "
            f"{e.t_max:.4g} | {'pasa' if e.passed else 'FALLA'} |"
        )
    if cmp.missing_gtopt or cmp.missing_modelica:
        md += ["", "Sin comparar:", ""]
        md += [
            f"- `{s}`: no está en la trayectoria de gtopt_dyn"
            for s in cmp.missing_gtopt
        ]
        md += [
            f"- `{s}`: no está en el resultado de OpenModelica"
            for s in cmp.missing_modelica
        ]
    md_path = out_dir / "errors.md"
    md_path.write_text("\n".join(md) + "\n", encoding="utf-8")
    return csv_path, md_path


def compare_files(
    signals_json: Path,
    gtopt_csv: Path,
    omc_csv: Path,
    out_dir: Path,
    *,
    tol: Mapping[str, float] | None = None,
    guard: float = 1e-3,
) -> Comparison:
    """Compare and write the tables (signal map from ``signals.json``)."""
    doc = json.loads(signals_json.read_text(encoding="utf-8"))
    cmp = compare_series(
        doc["signals"],
        read_series(gtopt_csv),
        read_series(omc_csv),
        switching=doc.get("switching_times", []),
        guard=guard,
        tol=tol,
    )
    write_tables(
        cmp, out_dir, title=f"{doc.get('case', '')}: gtopt_dyn vs OpenModelica"
    )
    return cmp
