# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""The simulator in the loop: ``gtopt_dyn`` on a modified side-car.

For a parameter vector the base dynamic side-car is copied with the
target fields changed (``scale``: typical x value, ``set``: value), the
event's extra files are merged by uid (``--dyn`` repeated), the run's
trajectory keeps only the machine speeds and the centre-of-inertia
frequency is formed here (weights ``h * mbase`` of the machine records,
the tripped generators left out).  Every run gets its own directory;
identical parameter vectors are served from a cache.

A tripped unit is checked in the run's ``events.csv`` (the protection
log): the generator named by the event file must appear there, so a
mis-indexed trip stops the calibration instead of fitting
the wrong event.
"""

from __future__ import annotations

import copy
import csv
import json
import os
import subprocess
from collections.abc import Callable, Mapping
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Protocol

import numpy as np
import pyarrow.parquet as pq

from gtopt_stability_calibration._signals import Trace, coi_frequency
from gtopt_stability_calibration._spec import (
    MACHINE_ARRAYS,
    CalibrationSpec,
    EventSpec,
    Parameter,
    Target,
)


class EngineError(RuntimeError):
    """A run failed or produced an unusable output."""


class Simulator(Protocol):
    """Anything that turns parameter values into a simulated trace."""

    def simulate(self, values: Mapping[str, float], ev: EventSpec) -> Trace:
        """The simulated frequency of event *ev* on ``tau``."""
        ...


def _matches(rec: dict[str, Any], t: Target) -> bool:
    if t.uids is not None and rec.get("uid") not in t.uids:
        return False
    return not (t.generators is not None and rec.get("generator") not in t.generators)


def target_records(doc: dict[str, Any], t: Target) -> list[dict[str, Any]]:
    """The records of *doc* a target acts on (error when none)."""
    recs = [r for r in doc.get(t.array, []) if _matches(r, t)]
    if not recs:
        raise ValueError(f"target {t.array}.{t.field}: no matching record")
    return recs


def typical_values(doc: dict[str, Any], p: Parameter) -> list[float]:
    """The base values of every field a parameter acts on."""
    out = []
    for t in p.targets:
        for r in target_records(doc, t):
            if t.field not in r:
                raise ValueError(
                    f"parameter {p.name}: {t.array}[uid={r.get('uid')}] has no "
                    f"field {t.field!r} (a scale needs a base value)"
                )
            out.append(float(r[t.field]))
    return out


def apply_parameters(
    base: dict[str, Any], params: list[Parameter], values: Mapping[str, float]
) -> dict[str, Any]:
    """A copy of *base* with every parameter applied."""
    doc = copy.deepcopy(base)
    for p in params:
        v = values.get(p.name, p.typical)
        for t in p.targets:
            for r in target_records(doc, t):
                if p.mode == "scale":
                    if t.field not in r:
                        raise ValueError(
                            f"parameter {p.name}: {t.array}[uid={r.get('uid')}]"
                            f" has no field {t.field!r}"
                        )
                    r[t.field] = float(r[t.field]) * v / p.typical
                else:
                    r[t.field] = v
    return doc


def machine_weights(
    dyn: dict[str, Any], gen_names: Mapping[int, str], exclude: list[int]
) -> dict[str, float]:
    """``<generator name>.dw`` -> ``h * mbase`` [MW s] of every machine
    record whose generator is not in *exclude*."""
    out: dict[str, float] = {}
    for arr in MACHINE_ARRAYS:
        for r in dyn.get(arr, []):
            g = r.get("generator")
            if g in exclude or g not in gen_names:
                continue
            h, mb = float(r.get("h", 0.0)), float(r.get("mbase", 0.0))
            if h > 0.0 and mb > 0.0:
                out[f"{gen_names[g]}.dw"] = out.get(f"{gen_names[g]}.dw", 0.0) + h * mb
    return out


def generator_names(case_files: list[Path]) -> dict[int, str]:
    """uid -> name of the generators of the network files."""
    out: dict[int, str] = {}
    for f in case_files:
        doc = json.loads(Path(f).read_text(encoding="utf-8"))
        for g in doc.get("generator_array", []):
            out[int(g["uid"])] = str(g["name"])
    return out


def tripped_generators(files: list[Path]) -> list[int]:
    """The generators of the ``generator_trip`` events of side-car files."""
    out = []
    for f in files:
        doc = json.loads(Path(f).read_text(encoding="utf-8"))
        for e in doc.get("event_array", []):
            if e.get("type") == "generator_trip" and "generator" in e:
                out.append(int(e["generator"]))
    return out


@dataclass
class EngineSimulator:
    """``Simulator`` running ``gtopt_dyn`` (see the module docstring)."""

    spec: CalibrationSpec
    workdir: Path
    #: test hook: replaces subprocess.run
    runner: Callable[..., subprocess.CompletedProcess[str]] | None = None
    runs: int = 0
    _base: dict[str, dict[str, Any]] = field(default_factory=dict, init=False)
    _names: dict[str, dict[int, str]] = field(default_factory=dict, init=False)
    _cache: dict[tuple[str, tuple[float, ...]], Trace] = field(
        default_factory=dict, init=False
    )

    def __post_init__(self) -> None:
        self.workdir.mkdir(parents=True, exist_ok=True)

    def case_of(self, ev: EventSpec) -> tuple[list[Path], Path]:
        """The network files and the base side-car of an event (its own,
        else the spec's)."""
        case = ev.case if ev.case else self.spec.case
        dyn = ev.base_dyn if ev.base_dyn is not None else self.spec.base_dyn
        return list(case), Path(dyn)

    def _load(self, ev: EventSpec) -> tuple[dict[str, Any], dict[int, str]]:
        case, dyn = self.case_of(ev)
        key = str(dyn)
        if key not in self._base:
            self._base[key] = json.loads(dyn.read_text(encoding="utf-8"))
        nkey = "|".join(str(c) for c in case)
        if nkey not in self._names:
            self._names[nkey] = generator_names(case)
        return self._base[key], self._names[nkey]

    def _key(self, values: Mapping[str, float]) -> tuple[float, ...]:
        return tuple(
            round(float(values.get(p.name, p.typical)), 12)
            for p in self.spec.parameters
        )

    def command(self, dyn_path: Path, ev: EventSpec, out: Path) -> list[str]:
        """The engine command line of one run."""
        eng = self.spec.engine
        cmd: list[str] = []
        if eng.nice is not None:
            cmd += ["nice", "-n", str(eng.nice)]
        cmd.append(eng.binary)
        for c in self.case_of(ev)[0]:
            cmd += ["--case", str(c)]
        cmd += ["--dyn", str(dyn_path)]
        for d in ev.dyn_extra:
            cmd += ["--dyn", str(d)]
        cmd += [
            *eng.args,
            "--t-end",
            f"{ev.t_end:g}",
            "--dt",
            f"{eng.dt:g}",
            "--out",
            str(out / "traj.parquet"),
            "--out-format",
            "parquet",
            "--out-signals",
            "standard",
            "--protection-out",
            str(out / "prot"),
            "--t-event",
            f"{ev.t_event_sim:g}",
            "-q",
        ]
        return cmd

    def simulate(self, values: Mapping[str, float], ev: EventSpec) -> Trace:
        """Run (or fetch from the cache) one event at *values*."""
        key = (ev.name, self._key(values))
        if key in self._cache:
            return self._cache[key]
        self.runs += 1
        out = self.workdir / f"run{self.runs:04d}_{ev.name}"
        out.mkdir(parents=True, exist_ok=True)
        base, _ = self._load(ev)
        doc = apply_parameters(base, self.spec.parameters, values)
        dyn_path = out / "dyn.json"
        dyn_path.write_text(json.dumps(doc), encoding="utf-8")
        (out / "values.json").write_text(json.dumps(dict(values)), encoding="utf-8")
        env = {**os.environ, **self.spec.engine.env}
        run = self.runner if self.runner is not None else subprocess.run
        proc = run(
            self.command(dyn_path, ev, out),
            capture_output=True,
            text=True,
            check=False,
            env=env,
            timeout=self.spec.engine.timeout_s,
        )
        (out / "stderr.txt").write_text(proc.stderr or "", encoding="utf-8")
        if proc.returncode != 0:
            raise EngineError(
                f"run {out.name}: exit {proc.returncode}: {(proc.stderr or '')[-1500:]}"
            )
        trace = self._read(out, ev, doc)
        self._cache[key] = trace
        return trace

    def _read(self, out: Path, ev: EventSpec, doc: dict[str, Any]) -> Trace:
        _, names = self._load(ev)
        trips = tripped_generators(ev.dyn_extra)
        self._check_trips(out, trips, names)
        table = pq.read_table(out / "traj.parquet")
        t = np.asarray(table.column("t").to_numpy(zero_copy_only=False), dtype=float)
        exclude = sorted(set(trips) | set(ev.coi_exclude_generators))
        w = machine_weights(doc, names, exclude)
        dw = {
            n: np.asarray(table.column(n).to_numpy(zero_copy_only=False), dtype=float)
            for n in w
            if n in table.column_names
        }
        if not dw:
            raise EngineError(f"run {out.name}: no machine speed column in traj")
        f = coi_frequency(t, dw, {n: w[n] for n in dw}, self.spec.f_nominal)
        return Trace(t - ev.t_event_sim, f)

    def _check_trips(
        self, out: Path, trips: list[int], names: Mapping[int, str]
    ) -> None:
        if not trips:
            return
        log = out / "prot" / "events.csv"
        if not log.exists():
            raise EngineError(f"run {out.name}: no events.csv to verify the trip")
        with log.open(encoding="utf-8", newline="") as fh:
            text = " ".join(" ".join(row) for row in csv.reader(fh))
        for g in trips:
            name = names.get(g, str(g))
            if name not in text:
                raise EngineError(
                    f"run {out.name}: generator {g} ({name}) is not in events.csv;"
                    " the engine tripped another unit (converter-ordering bug?)"
                )
