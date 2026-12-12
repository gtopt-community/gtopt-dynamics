# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Run results: trajectories, derived quantities, comparisons, exports.

The trajectory is read Parquet first (gtopt's writer), CSV as fallback.
Derived columns are added on read: ``<bus>.vm`` / ``<bus>.va`` (|V| in
p.u., angle in degrees) from the ``vr`` / ``vi`` unknowns, and
``<line>.p`` / ``<line>.q`` (MW / MVAr leaving ``bus_a``, pi model with
the tap at ``bus_a``, zero while the line is tripped by an event).
"""

from __future__ import annotations

import csv
import io
import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Literal

import numpy as np
import pyarrow as pa
import pyarrow.csv as pacsv
import pyarrow.parquet as pq
from gtopt_shared.output_reader import read_csv_file
from gtopt_shared.parquet import probe_parquet_codec
from pydantic import BaseModel, Field

from .runs import REPORT_FILE, trajectory_path
from .schema import JsonDict, SchemaRegistry
from .workspace import CaseError

FloatArray = np.ndarray[Any, np.dtype[np.float64]]

# Units of the engine's unknowns by suffix (machine / controller states).
_UNITS = {
    "delta": "rad",
    "dw": "p.u.",
    "vr": "p.u.",
    "vi": "p.u.",
    "vm": "p.u.",
    "va": "deg",
    "p": "MW",
    "q": "MVAr",
    "efd": "p.u.",
    "pm": "p.u.",
    "vs": "p.u.",
    "eqp": "p.u.",
    "edp": "p.u.",
    "eqpp": "p.u.",
    "edpp": "p.u.",
    "psikd": "p.u.",
    "psikq": "p.u.",
}


class Column(BaseModel):
    """One plottable series."""

    name: str
    element: str
    variable: str
    kind: str
    unit: str | None = None
    derived: bool = False


@dataclass
class Trajectory:
    """Time + named columns (float64)."""

    table: pa.Table

    @property
    def t(self) -> FloatArray:
        """Output times [s]."""
        return self.column("t")

    def column(self, name: str) -> FloatArray:
        """One column as float64 numpy."""
        if name not in self.table.column_names:
            raise CaseError(f"no column {name!r}")
        arr = self.table.column(name).to_numpy()
        return np.asarray(arr, dtype=np.float64)


def read_trajectory(run_dir: Path) -> pa.Table:
    """The raw engine trajectory (Parquet first, CSV fallback)."""
    path = trajectory_path(run_dir)
    if path is None:
        raise CaseError("the run has no trajectory")
    if path.suffix == ".parquet":
        return pq.read_table(path)
    return read_csv_file(path)


def _line_active(network: JsonDict, dynamic: JsonDict, t: FloatArray) -> dict[int, Any]:
    """In-service mask over ``t`` of every line (initial state + events)."""
    out: dict[int, Any] = {}
    events = sorted(
        (e for e in dynamic.get("event_array") or [] if isinstance(e, dict)),
        key=lambda e: float(e.get("time", 0.0)),
    )
    for line in network.get("line_array") or []:
        uid = line["uid"]
        mask = np.full(t.shape, bool(line.get("active", True)))
        for ev in events:
            if ev.get("line") != uid:
                continue
            kind = ev.get("type")
            if kind in ("line_trip", "line_close"):
                # the engine applies the event after the samples at its time
                mask[t > float(ev["time"])] = kind == "line_close"
        out[uid] = mask
    return out


def derive(table: pa.Table, network: JsonDict, dynamic: JsonDict) -> pa.Table:
    """Add bus |V| / angle and line P / Q columns."""
    names = set(table.column_names)
    t = np.asarray(table.column("t").to_numpy(), dtype=np.float64)
    volts: dict[int, Any] = {}
    for bus in network.get("bus_array") or []:
        name = bus["name"]
        if f"{name}.vr" not in names or f"{name}.vi" not in names:
            continue
        v = np.asarray(table.column(f"{name}.vr").to_numpy(), dtype=np.float64) + (
            1j * np.asarray(table.column(f"{name}.vi").to_numpy(), dtype=np.float64)
        )
        volts[bus["uid"]] = v
        table = table.append_column(f"{name}.vm", pa.array(np.abs(v)))
        table = table.append_column(f"{name}.va", pa.array(np.degrees(np.angle(v))))
    return _line_flows(table, network, dynamic, t, volts)


def _line_flows(
    table: pa.Table,
    network: JsonDict,
    dynamic: JsonDict,
    t: FloatArray,
    volts: dict[int, Any],
) -> pa.Table:
    """Append ``<line>.p`` / ``<line>.q`` leaving ``bus_a`` [MW / MVAr]."""
    sbase = float((network.get("options") or {}).get("s_base") or 100.0)
    active = _line_active(network, dynamic, t)
    for line in network.get("line_array") or []:
        va, vb = volts.get(line["bus_a"]), volts.get(line["bus_b"])
        if va is None or vb is None:
            continue
        ys = 1.0 / complex(line.get("r", 0.0), line.get("x", 0.0))
        tap = float(line.get("tap") or 1.0)
        shift = math.radians(float(line.get("shift") or 0.0))
        tc = tap * complex(math.cos(shift), math.sin(shift))
        bc = float(line.get("b") or 0.0)
        i_from = (ys + 0.5j * bc) / tap**2 * va - ys / tc.conjugate() * vb
        s = va * np.conj(i_from) * sbase * active[line["uid"]]
        table = table.append_column(f"{line['name']}.p", pa.array(s.real))
        table = table.append_column(f"{line['name']}.q", pa.array(s.imag))
    return table


def load_trajectory(run_dir: Path, network: JsonDict, dynamic: JsonDict) -> Trajectory:
    """Engine trajectory plus derived columns."""
    return Trajectory(derive(read_trajectory(run_dir), network, dynamic))


def catalog(
    columns: list[str], network: JsonDict, dynamic: JsonDict, reg: SchemaRegistry
) -> list[Column]:
    """Classify columns by element (bus, line, machine, controller role)."""
    kinds: dict[str, str] = {}
    for bus in network.get("bus_array") or []:
        kinds[bus["name"]] = "bus"
    for line in network.get("line_array") or []:
        kinds[line["name"]] = "line"
    for gen in network.get("generator_array") or []:
        kinds[gen["name"]] = "machine"
    for model in reg.document("dynamic").models:
        if model.kind != "array" or model.role == "machine":
            continue
        for elem in dynamic.get(model.key) or []:
            if isinstance(elem, dict) and elem.get("name"):
                kinds[str(elem["name"])] = model.role
    derived_suffix = {"vm", "va", "p", "q"}
    out: list[Column] = []
    for name in columns:
        if name == "t":
            continue
        element, _, variable = name.rpartition(".")
        kind = kinds.get(element, "other")
        out.append(
            Column(
                name=name,
                element=element,
                variable=variable,
                kind=kind,
                unit=_UNITS.get(variable),
                derived=variable in derived_suffix and kind in ("bus", "line"),
            )
        )
    return out


def select(traj: Trajectory, columns: list[str], max_points: int | None) -> pa.Table:
    """``t`` + the requested columns, decimated to ``max_points`` rows."""
    wanted = ["t", *[c for c in columns if c != "t"]]
    missing = [c for c in wanted if c not in traj.table.column_names]
    if missing:
        raise CaseError(f"unknown columns: {', '.join(missing)}")
    table = traj.table.select(wanted)
    n = table.num_rows
    if max_points and n > max_points >= 2:
        idx = np.unique(np.linspace(0, n - 1, max_points).round().astype(np.int64))
        table = table.take(pa.array(idx))
    return table


def to_arrow_ipc(table: pa.Table) -> bytes:
    """Arrow IPC stream bytes (``application/vnd.apache.arrow.stream``)."""
    sink = pa.BufferOutputStream()
    with pa.ipc.new_stream(sink, table.schema) as writer:
        writer.write_table(table)
    return bytes(sink.getvalue().to_pybytes())


#: column (CSV) and schema metadata key (Parquet) that mark the export of
#: a run NOT COHERENT with its case (a fingerprint mismatch run anyway)
NOT_COHERENT = "NOT_COHERENT_with_case"


def export(
    table: pa.Table, fmt: Literal["csv", "parquet"], not_coherent: str | None = None
) -> bytes:
    """CSV (pyarrow) or Parquet (gtopt codec convention) bytes.

    A run NOT COHERENT with its case is marked in the file itself: a
    first CSV column ``NOT_COHERENT_with_case`` (1 on every row), and in
    Parquet the same column plus the reason in the schema metadata.
    """
    if not_coherent:
        flag = pa.array([1] * table.num_rows, type=pa.int8())
        table = table.add_column(0, NOT_COHERENT, flag)
        meta = dict(table.schema.metadata or {})
        meta[NOT_COHERENT.encode()] = not_coherent.encode()
        table = table.replace_schema_metadata(meta)
    sink = pa.BufferOutputStream()
    if fmt == "csv":
        pacsv.write_csv(table, sink)
    else:
        pq.write_table(table, sink, compression=probe_parquet_codec("zstd"))
    return bytes(sink.getvalue().to_pybytes())


# ---- reference trajectories ---------------------------------------------


def read_reference(path: Path) -> pa.Table:
    """A reference CSV; without a header the columns are ``col0..colN``.

    The first column is renamed ``t``.
    """
    with path.open(newline="", encoding="utf-8") as f:
        first = next(csv.reader(f), [])
    if not first:
        raise CaseError(f"{path.name} is empty")
    has_header = not all(_is_number(cell) for cell in first)
    read_opts = pacsv.ReadOptions(autogenerate_column_names=not has_header)
    table = pacsv.read_csv(path, read_options=read_opts)
    names = list(table.column_names)
    if not has_header:
        names = [f"col{i}" for i in range(len(names))]
    names[0] = "t"
    return table.rename_columns(names)


def _is_number(text: str) -> bool:
    try:
        float(text)
    except ValueError:
        return False
    return True


# ---- comparison -----------------------------------------------------------


class SeriesRef(BaseModel):
    """A series of a run or of a reference CSV, with a linear transform."""

    source: Literal["run", "reference"] = "run"
    run: str | None = None
    file: str | None = None
    column: str
    scale: float = 1.0
    offset: float = 0.0
    unwrap: bool = False


class CompareRequest(BaseModel):
    """Two series: ``b`` is interpolated onto the times of ``a``."""

    a: SeriesRef
    b: SeriesRef
    max_points: int | None = Field(2000, ge=2)


class CompareResult(BaseModel):
    """Aligned series and error statistics over their common interval."""

    t: list[float]
    a: list[float]
    b: list[float]
    error: list[float]
    max_abs: float
    rms: float
    mean_abs: float
    t_at_max: float
    samples: int


def transform(ref: SeriesRef, y: FloatArray) -> FloatArray:
    """``scale * (unwrap(y)) + offset``."""
    if ref.unwrap:
        y = np.asarray(np.unwrap(y), dtype=np.float64)
    return ref.scale * y + ref.offset


def compare(
    ta: FloatArray, ya: FloatArray, tb: FloatArray, yb: FloatArray, max_points: int
) -> CompareResult:
    """Interpolate b onto a's times inside the common interval."""
    lo, hi = max(ta[0], tb[0]), min(ta[-1], tb[-1])
    keep = (ta >= lo - 1e-12) & (ta <= hi + 1e-12)
    if not keep.any():
        raise CaseError("the two series do not overlap in time")
    t = ta[keep]
    a = ya[keep]
    b = np.interp(t, tb, yb)
    err = a - b
    k = int(np.argmax(np.abs(err)))
    stats = {
        "max_abs": float(np.abs(err[k])),
        "rms": float(np.sqrt(np.mean(err**2))),
        "mean_abs": float(np.mean(np.abs(err))),
        "t_at_max": float(t[k]),
        "samples": int(t.size),
    }
    if t.size > max_points:
        idx = np.unique(np.linspace(0, t.size - 1, max_points).round().astype(int))
        t, a, b, err = t[idx], a[idx], b[idx], err[idx]
    return CompareResult(
        t=t.tolist(), a=a.tolist(), b=b.tolist(), error=err.tolist(), **stats
    )


# ---- AC operating point --------------------------------------------------


class OperatingPoint(BaseModel):
    """Load-flow point of a run: buses, generators, demands, branch flows."""

    report: JsonDict | None = None
    buses: list[JsonDict] = Field(default_factory=list)
    generators: list[JsonDict] = Field(default_factory=list)
    demands: list[JsonDict] = Field(default_factory=list)
    lines: list[JsonDict] = Field(default_factory=list)


def operating_point(
    run_dir: Path, network: JsonDict, dynamic: JsonDict
) -> OperatingPoint:
    """From the engine's ``report.json`` plus the t = 0 trajectory row."""
    report_path = run_dir / REPORT_FILE
    report: JsonDict | None = None
    if report_path.is_file():
        report = json.loads(report_path.read_text(encoding="utf-8"))
    point = OperatingPoint(report=report)
    if report is not None:
        point.buses = list(report.get("buses", []))
        point.generators = list(report.get("generators", []))
        point.report = {
            k: v for k, v in report.items() if k not in ("buses", "generators")
        }
    point.demands = [
        {
            "uid": d["uid"],
            "name": d["name"],
            "bus": d["bus"],
            "p_mw": d["p"],
            "q_mvar": d["q"],
        }
        for d in network.get("demand_array") or []
    ]
    try:
        traj = load_trajectory(run_dir, network, dynamic)
    except CaseError:
        return point
    if not point.buses:
        for bus in network.get("bus_array") or []:
            name = bus["name"]
            if f"{name}.vm" in traj.table.column_names:
                point.buses.append(
                    {
                        "uid": bus["uid"],
                        "name": name,
                        "type": bus.get("type", ""),
                        "vm": float(traj.column(f"{name}.vm")[0]),
                        "va_deg": float(traj.column(f"{name}.va")[0]),
                    }
                )
    for line in network.get("line_array") or []:
        name = line["name"]
        if f"{name}.p" in traj.table.column_names:
            point.lines.append(
                {
                    "uid": line["uid"],
                    "name": name,
                    "bus_a": line["bus_a"],
                    "bus_b": line["bus_b"],
                    "p_mw": float(traj.column(f"{name}.p")[0]),
                    "q_mvar": float(traj.column(f"{name}.q")[0]),
                }
            )
    return point


def csv_text(rows: list[JsonDict]) -> str:
    """Rows as CSV text through the csv module (operating-point tables)."""
    if not rows:
        return ""
    buf = io.StringIO()
    writer = csv.DictWriter(buf, fieldnames=list(rows[0]))
    writer.writeheader()
    writer.writerows(rows)
    return buf.getvalue()
