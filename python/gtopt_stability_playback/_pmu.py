# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Archived PMU (IEEE C37.118) CSV exports through pyarrow.

PMU archives (openPDC / openHistorian exports, PMU Connection Tester
captures, utility and lab data sets) are CSV files with a timestamp
column and one column per measurement: positive-sequence (or phase)
voltage / current magnitude and angle, frequency, ROCOF, sometimes P and
Q.  The names differ by source, so the columns are given explicitly
(:class:`PmuColumns`); timestamps are numbers of seconds or date-times
that pyarrow parses (ISO 8601 by default, or ``time_format``).
"""

from __future__ import annotations

import re
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import pyarrow as pa
import pyarrow.compute as pc
import pyarrow.csv as pacsv

from gtopt_stability_playback._series import FloatArray, Series, unwrap_deg


@dataclass
class PmuColumns:
    """Column names of a PMU export (None: not in the file)."""

    time: str = "Timestamp"
    vm: str | None = None  #: voltage magnitude
    va: str | None = None  #: voltage angle [deg]
    f: str | None = None  #: frequency [Hz]
    im: str | None = None  #: current magnitude
    ia: str | None = None  #: current angle [deg]
    p: str | None = None
    q: str | None = None


def _split_fraction(
    col: pa.ChunkedArray, time_format: str
) -> tuple[pa.ChunkedArray, str, FloatArray]:
    """Arrow's strptime has no ``%f``: a format ending in ``<sep>%f``
    (e.g. ``%H:%M:%S.%f``) is parsed as the date-time before the separator
    plus the decimal fraction of a second after it."""
    sep = time_format[-3]
    # call_function: these kernels are generated, invisible to linters
    parts = pc.call_function(
        "extract_regex",
        [col],
        pc.ExtractRegexOptions(rf"^(?P<main>.*){re.escape(sep)}(?P<frac>[0-9]+)$"),
    )
    main = pc.call_function("struct_field", [parts], pc.StructFieldOptions(["main"]))
    frac = pc.call_function("struct_field", [parts], pc.StructFieldOptions(["frac"]))
    dec = pc.call_function("binary_join_element_wise", ["0.", frac, ""])
    sub: FloatArray = np.asarray(
        pc.cast(dec, pa.float64()).to_numpy(zero_copy_only=False), dtype=float
    )
    return main, time_format[:-3], sub


def _seconds(col: pa.ChunkedArray, time_format: str | None) -> FloatArray:
    """A time column as seconds from its first value."""
    typ = col.type
    sub: FloatArray | float = 0.0
    if time_format and time_format.endswith("%f") and len(time_format) > 3:
        col, time_format, sub = _split_fraction(col, time_format)
    if pa.types.is_string(typ) or pa.types.is_large_string(typ):
        col = (
            pc.call_function(
                "strptime",
                [col],
                pc.StrptimeOptions(time_format, "us", error_is_null=False),
            )
            if time_format
            else pc.cast(col, pa.timestamp("us"))  # ISO 8601
        )
        typ = col.type
    if pa.types.is_timestamp(typ):
        us = np.asarray(
            pc.cast(col, pa.timestamp("us"))
            .cast(pa.int64())
            .to_numpy(zero_copy_only=False),
            dtype=np.int64,
        )
        sec: FloatArray = (us - us[0]).astype(float) * 1e-6 + sub
        return sec - float(sec[0])
    t: FloatArray = np.asarray(col.to_numpy(zero_copy_only=False), dtype=float)
    rel: FloatArray = t - float(t[0])
    return rel


def _unique_names(names: list[str]) -> list[str]:
    """Repeated header names get ``.1``, ``.2``, ... in order of
    appearance (exports of several lines repeat ``VA:Magnitude`` ...)."""
    seen: dict[str, int] = {}
    out = []
    for n in names:
        k = seen.get(n, 0)
        seen[n] = k + 1
        out.append(f"{n}.{k}" if k else n)
    return out


def read_pmu_csv(
    path: Path,
    cols: PmuColumns,
    *,
    v_base: float = 1.0,
    i_base: float = 1.0,
    s_base: float = 1.0,
    phases: int = 3,
    time_format: str | None = None,
) -> Series:
    """The PMU export *path* as a :class:`Series` with the columns ``vm``
    (/v_base), ``va`` [deg, unwrapped], ``f``, ``im`` (/i_base), ``ia``,
    ``p``, ``q`` that the file has.  Without ``p`` / ``q`` columns but with
    a current phasor, S = phases·V·conj(I)/s_base (V, I as recorded).
    Rows with an empty or NaN cell in a used column, and repeated or
    backward time stamps, are dropped.  A repeated column name gets a
    ``.1``, ``.2`` suffix (the second line of a two-line export)."""
    convert = pacsv.ConvertOptions(
        timestamp_parsers=[time_format] if time_format else None,
        column_types={cols.time: pa.string()} if time_format else None,
    )
    table = pacsv.read_csv(path, convert_options=convert)
    table = table.rename_columns(_unique_names(table.column_names))
    if cols.time not in table.column_names:
        raise KeyError(
            f"no time column {cols.time!r} (have: {', '.join(table.column_names)})"
        )
    t = _seconds(table.column(cols.time), time_format)
    raw: dict[str, FloatArray] = {}
    for key in ("vm", "va", "f", "im", "ia", "p", "q"):
        name = getattr(cols, key)
        if name is None:
            continue
        if name not in table.column_names:
            raise KeyError(f"no column {name!r} for {key}")
        raw[key] = np.asarray(
            pc.cast(table.column(name), pa.float64()).to_numpy(zero_copy_only=False),
            dtype=float,
        )
    keep = np.isfinite(t)
    for v in raw.values():
        keep &= np.isfinite(v)
    t = t[keep]
    raw = {k: v[keep] for k, v in raw.items()}
    # strictly increasing time (duplicated frames dropped)
    mono = np.concatenate(([True], np.diff(t) > 0.0))
    while not mono.all():
        t = t[mono]
        raw = {k: v[mono] for k, v in raw.items()}
        mono = np.concatenate(([True], np.diff(t) > 0.0))
    scale = {"vm": v_base, "f": 1.0, "im": i_base}
    out: dict[str, FloatArray] = {
        k: (unwrap_deg(v) if k in ("va", "ia") else v / scale[k])
        for k, v in raw.items()
        if k not in ("p", "q")
    }
    if "p" in raw and "q" in raw:
        out["p"] = raw["p"] / s_base
        out["q"] = raw["q"] / s_base
    elif {"vm", "va", "im", "ia"} <= raw.keys():
        v = raw["vm"] * np.exp(1j * np.deg2rad(raw["va"]))
        i = raw["im"] * np.exp(1j * np.deg2rad(raw["ia"]))
        s = phases * v * np.conj(i) / s_base
        out["p"] = s.real
        out["q"] = s.imag
    return Series(t, out)
