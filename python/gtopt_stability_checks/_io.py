# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Run outputs of ``gtopt_dyn`` read through pyarrow / json."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import numpy as np
import pyarrow as pa
import pyarrow.csv as pacsv
import pyarrow.parquet as pq


@dataclass
class Table:
    """Named float columns of a table (``t`` first in a trajectory)."""

    columns: dict[str, np.ndarray]

    def names(self) -> list[str]:
        """Column names in file order."""
        return list(self.columns)

    def get(self, name: str) -> np.ndarray:
        """Column *name* (``KeyError`` when absent)."""
        return self.columns[name]


def read_csv(
    path: Path, text_columns: tuple[str, ...] = ()
) -> tuple[Table, dict[str, list[str]]]:
    """Numeric columns as float arrays, *text_columns* as strings."""
    convert = pacsv.ConvertOptions(
        column_types={c: "string" for c in text_columns}, strings_can_be_null=False
    )
    tab = pacsv.read_csv(path, convert_options=convert)
    nums: dict[str, np.ndarray] = {}
    texts: dict[str, list[str]] = {}
    for name in tab.column_names:
        col = tab.column(name)
        if name in text_columns:
            texts[name] = [str(v) for v in col.to_pylist()]
        else:
            nums[name] = np.asarray(col.to_numpy(zero_copy_only=False), dtype=float)
    return Table(nums), texts


#: Columns of the engine's ``ntsycs_compliance`` table (write_ntsycs).
NTSYCS_TEXT = ("criterion", "article", "element", "unit", "verdict", "detail")
#: Values of its ``verdict`` column.  ``not_evaluated``: the run did not
#: measure the criterion, which is not a pass.
NTSYCS_VERDICTS = ("pass", "fail", "not_evaluated")
NTSYCS_REAL = ("value", "limit", "margin", "t_s")
NTSYCS_STEM = "ntsycs_compliance"


@dataclass(frozen=True)
class NtsycsRow:
    """One verdict row of the engine (one criterion, one element)."""

    criterion: str
    article: str
    element: str
    value: float
    limit: float
    margin: float
    unit: str
    verdict: str
    t_s: float
    detail: str


def find_ntsycs(path: Path) -> list[Path]:
    """The ``ntsycs_compliance`` tables under *path* (a file, or the
    ``--ntsycs-out`` directory: ``.parquet`` and / or ``.csv``)."""
    if path.is_file():
        return [path]
    return [
        f
        for f in (path / f"{NTSYCS_STEM}.parquet", path / f"{NTSYCS_STEM}.csv")
        if f.is_file()
    ]


def read_ntsycs(path: Path) -> list[NtsycsRow]:
    """The rows of an engine ``ntsycs_compliance`` table, CSV or Parquet
    (``ValueError`` on a missing column or an unknown verdict)."""
    if path.suffix == ".parquet":
        tab = pq.read_table(path)
    else:
        convert = pacsv.ConvertOptions(
            column_types={c: pa.string() for c in NTSYCS_TEXT},
            strings_can_be_null=False,
        )
        tab = pacsv.read_csv(path, convert_options=convert)
    missing = [c for c in (*NTSYCS_TEXT, *NTSYCS_REAL) if c not in tab.column_names]
    if missing:
        raise ValueError(
            f"{path}: not an engine ntsycs_compliance table "
            f"(missing column(s) {', '.join(missing)})"
        )
    cols = {c: tab.column(c).to_pylist() for c in (*NTSYCS_TEXT, *NTSYCS_REAL)}
    rows: list[NtsycsRow] = []
    for k in range(tab.num_rows):
        verdict = str(cols["verdict"][k])
        if verdict not in NTSYCS_VERDICTS:
            raise ValueError(f"{path}: row {k + 1}: verdict {verdict!r}")
        rows.append(
            NtsycsRow(
                criterion=str(cols["criterion"][k]),
                article=str(cols["article"][k]),
                element=str(cols["element"][k]),
                value=_real(cols["value"][k]),
                limit=_real(cols["limit"][k]),
                margin=_real(cols["margin"][k]),
                unit=str(cols["unit"][k]),
                verdict=verdict,
                t_s=_real(cols["t_s"][k]),
                detail=str(cols["detail"][k] or ""),
            )
        )
    return rows


def _real(x: object) -> float:
    """A table cell as float (a null is NaN)."""
    if isinstance(x, (int, float)):
        return float(x)
    return float("nan") if x is None else float(str(x))


def read_trips(path: Path) -> dict[str, float]:
    """``target -> t_s`` of the generator trips of an ``events.csv``."""
    table, texts = read_csv(path, ("device", "action", "target", "detail"))
    out: dict[str, float] = {}
    for k, action in enumerate(texts["action"]):
        if action == "trip_generator":
            out.setdefault(texts["target"][k], float(table.get("t_s")[k]))
    return out


def read_trajectory(path: Path) -> Table:
    """A ``--out`` trajectory (``.parquet``, else CSV): ``t`` and every
    unknown."""
    if path.suffix == ".parquet":
        tab = pq.read_table(path)
        table = Table(
            {
                name: tab.column(name).to_numpy(zero_copy_only=False)
                for name in tab.column_names
            }
        )
    else:
        table, _ = read_csv(path)
    if "t" not in table.columns:
        raise ValueError(f"{path}: no 't' column (not a gtopt_dyn trajectory)")
    return table


def machines(traj: Table) -> list[str]:
    """Names of the machines with both ``.delta`` [rad] and ``.dw`` [p.u.]."""
    out = []
    for name in traj.names():
        if name.endswith(".delta"):
            stem = name[: -len(".delta")]
            if f"{stem}.dw" in traj.columns:
                out.append(stem)
    return out


def frozen_from(traj: Table, machine: str) -> int | None:
    """First sample from which the machine's ``.delta`` and ``.dw`` stay
    exactly constant to the end, when they moved before it (a tripped
    unit: the engine freezes its states); ``None`` while in service."""
    cols = [traj.get(f"{machine}.delta"), traj.get(f"{machine}.dw")]
    n = len(cols[0])
    first = 0
    for col in cols:
        moved = np.flatnonzero(col != col[-1])
        first = max(first, int(moved[-1]) + 1 if moved.size else 0)
    return first if 0 < first < n - 1 else None


def buses(traj: Table) -> list[str]:
    """Names of the buses with ``.vr`` and ``.vi`` columns [p.u.]."""
    out = []
    for name in traj.names():
        if name.endswith(".vr"):
            stem = name[: -len(".vr")]
            if f"{stem}.vi" in traj.columns:
                out.append(stem)
    return out


def vmag(traj: Table, bus: str) -> np.ndarray:
    """|V| of *bus* [p.u.]."""
    out: np.ndarray = np.hypot(traj.get(f"{bus}.vr"), traj.get(f"{bus}.vi"))
    return out


def longest_run(t: np.ndarray, mask: np.ndarray) -> float:
    """Longest contiguous time [s] where *mask* holds, from the first to
    the last sample of each run (a lower bound between samples)."""
    best = 0.0
    start: float | None = None
    for k, on in enumerate(mask):
        if on and start is None:
            start = float(t[k])
        if start is not None and on:
            best = max(best, float(t[k]) - start)
        if not on:
            start = None
    return best
