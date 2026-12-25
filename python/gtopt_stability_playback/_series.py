# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Time series: uniform resampling, angle unwrapping, Arrow file I/O."""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
import pyarrow as pa
import pyarrow.csv as pacsv
import pyarrow.parquet as pq

#: Float array type of the series.
FloatArray = np.ndarray


@dataclass
class Series:
    """Named float columns on one time axis ``t`` [s] (ascending)."""

    t: FloatArray
    columns: dict[str, FloatArray] = field(default_factory=dict)

    def __post_init__(self) -> None:
        self.t = np.asarray(self.t, dtype=float)
        if self.t.ndim != 1:
            raise ValueError("t must be one-dimensional")
        if self.t.size > 1 and not np.all(np.diff(self.t) > 0.0):
            raise ValueError("t must be strictly increasing")
        for name, col in list(self.columns.items()):
            arr = np.asarray(col, dtype=float)
            if arr.shape != self.t.shape:
                raise ValueError(
                    f"column {name!r} has {arr.size} samples, t has {self.t.size}"
                )
            self.columns[name] = arr

    def get(self, name: str) -> FloatArray:
        """Column *name* (``KeyError`` naming the columns when absent)."""
        if name not in self.columns:
            raise KeyError(f"no column {name!r} (have: {', '.join(self.columns)})")
        return self.columns[name]

    def window(self, t0: float, t1: float) -> Series:
        """The samples with ``t0 <= t <= t1``."""
        keep = (self.t >= t0) & (self.t <= t1)
        return Series(self.t[keep], {k: v[keep] for k, v in self.columns.items()})

    def shifted(self, dt: float) -> Series:
        """The same samples at ``t + dt``."""
        return Series(self.t + dt, dict(self.columns))


def interp(t: FloatArray, tq: FloatArray, y: FloatArray) -> FloatArray:
    """Linear interpolation of ``(t, y)`` at *tq*; NaN outside ``[t0, t1]``."""
    out: FloatArray = np.interp(tq, t, y, left=np.nan, right=np.nan)
    return out


def uniform_grid(t0: float, t1: float, dt: float) -> FloatArray:
    """``t0, t0 + dt, ...`` up to *t1* (inclusive within dt/1e6)."""
    if dt <= 0.0:
        raise ValueError("dt must be > 0")
    n = int(np.floor((t1 - t0) / dt + 1e-6)) + 1
    return t0 + dt * np.arange(n)


def resample(
    s: Series, dt: float, t0: float | None = None, t1: float | None = None
) -> Series:
    """*s* linearly interpolated on a uniform grid of step *dt*."""
    a = s.t[0] if t0 is None else t0
    b = s.t[-1] if t1 is None else t1
    grid = uniform_grid(a, b, dt)
    return Series(grid, {k: interp(s.t, grid, v) for k, v in s.columns.items()})


def unwrap_deg(angle_deg: FloatArray) -> FloatArray:
    """Angles [deg] made continuous (no ±360 jumps)."""
    return np.rad2deg(np.unwrap(np.deg2rad(np.asarray(angle_deg, dtype=float))))


def read_table(path: Path) -> Series:
    """A CSV or Parquet file (pyarrow) with a ``t`` column, numeric columns
    only (others are dropped)."""
    table = pq.read_table(path) if path.suffix == ".parquet" else pacsv.read_csv(path)
    return table_to_series(table, "t")


def table_to_series(table: pa.Table, time_column: str) -> Series:
    """The numeric columns of *table* on its *time_column*."""
    if time_column not in table.column_names:
        raise KeyError(f"no time column {time_column!r}")
    cols: dict[str, FloatArray] = {}
    t = np.asarray(
        table.column(time_column).to_numpy(zero_copy_only=False), dtype=float
    )
    for name in table.column_names:
        if name == time_column:
            continue
        typ = table.schema.field(name).type
        if pa.types.is_integer(typ) or pa.types.is_floating(typ):
            cols[name] = np.asarray(
                table.column(name).to_numpy(zero_copy_only=False), dtype=float
            )
    return Series(t, cols)


def write_table(path: Path, s: Series, columns: list[str] | None = None) -> Path:
    """*s* as CSV or Parquet (by suffix) with ``t`` first, through pyarrow."""
    names = list(s.columns) if columns is None else columns
    table = pa.table({"t": s.t, **{n: s.get(n) for n in names}})
    path.parent.mkdir(parents=True, exist_ok=True)
    if path.suffix == ".parquet":
        pq.write_table(table, path, compression="zstd")
    else:
        pacsv.write_csv(table, path)
    return path
