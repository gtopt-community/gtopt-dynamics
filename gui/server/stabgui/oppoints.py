# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Operating points from gtopt (docs/gtopt-integration.md §4.5).

gtopt's ``--emit-operating-points`` (being written) writes, per chosen
(scenario, stage, block), the unit statuses and P/Q/V setpoints, the
demands, line states and the network fingerprint.  This module lists
such files, checks their fingerprint against the case, and applies one
to the documents of a run.  A run is refused when the fingerprints
differ (or cannot be compared) unless the user allows the mismatch,
which the run records (§4.3).

Fingerprints are gtopt's (``fingerprint``); a point without one takes
its stage's from an imported gtopt run manifest
(``network_fingerprints``).  A point that cannot be verified is refused
like a mismatch.
"""

from __future__ import annotations

import copy
import json
import re
import shutil
from pathlib import Path
from typing import Any

from pydantic import BaseModel, Field, ValidationError

from .fingerprint import Match, compare, normalize
from .schema import JsonDict, read_json_object
from .validation_report import parse_report

#: gtopt's run manifest (per-stage network fingerprints)
MANIFEST_FILE = "gtopt_manifest.json"
#: gtopt's coherence report (§4.3), stored next to the points
REPORT_FILE = "coherence.json"
#: the check id (V1..V7) in a coherence diagnostic's rule
RULE = re.compile(r"(?:^|[.:_])V([1-7])(?:$|[.:_])")
_SAFE = re.compile(r"[^A-Za-z0-9_.-]+")


class Fingerprint(BaseModel):
    """Hashes the point was computed against."""

    network: str = ""
    planning_files: list[str] = Field(default_factory=list)


class GeneratorPoint(BaseModel):
    """One unit of the point."""

    uid: int
    status: int = 1
    p: float | None = None
    q: float | None = None
    vset: float | None = None


class DemandPoint(BaseModel):
    """One demand of the point."""

    uid: int
    p: float | None = None
    q: float | None = None


class LinePoint(BaseModel):
    """One line of the point."""

    uid: int
    in_service: bool = True
    tap: float | None = None


class BusPoint(BaseModel):
    """One bus of the point."""

    uid: int
    vm: float | None = None
    va: float | None = None
    slack: bool = False


class OperatingPoint(BaseModel):
    """The §4.5 format."""

    fingerprint: Fingerprint = Field(default_factory=Fingerprint)
    scenario: int | None = None
    stage: int | None = None
    block: int | None = None
    generator: list[GeneratorPoint] = Field(default_factory=list)
    demand: list[DemandPoint] = Field(default_factory=list)
    line: list[LinePoint] = Field(default_factory=list)
    bus: list[BusPoint] = Field(default_factory=list)
    capacitor: list[dict[str, Any]] = Field(default_factory=list)


class PointInfo(BaseModel):
    """A listed operating point."""

    id: str
    source: str
    scenario: int | None
    stage: int | None
    block: int | None
    #: the point's (or its stage's in the manifest), normalized
    fingerprint: str
    match: Match
    #: the case's fingerprint in the point's algorithm
    case_fingerprint: str
    generators: int
    demands: int
    out_of_service: int


class PointError(Exception):
    """An operating point that cannot be read or applied."""


def parse_points(data: Any) -> list[OperatingPoint]:
    """Points of a JSON document: one point, a list, or ``{"operating_points": []}``."""
    if isinstance(data, dict) and isinstance(data.get("operating_points"), list):
        data = data["operating_points"]
    raw = data if isinstance(data, list) else [data]
    try:
        points = [OperatingPoint.model_validate(p) for p in raw]
    except ValidationError as exc:
        raise PointError(f"not an operating point: {exc.errors()[0]['msg']}") from exc
    if any(not (p.generator or p.demand or p.line or p.bus) for p in points):
        raise PointError("not an operating point: no generator, demand, line or bus")
    return points


def point_id(stem: str, index: int, p: OperatingPoint) -> str:
    """Stable id of a point in a file."""
    parts = [
        f"s{p.scenario}" if p.scenario is not None else "",
        f"t{p.stage}" if p.stage is not None else "",
    ]
    parts.append(f"b{p.block}" if p.block is not None else f"#{index}")
    return f"{_SAFE.sub('_', stem)}:{'-'.join(x for x in parts if x)}"


def is_report(data: Any) -> bool:
    """Whether a JSON document is a validation report, not points."""
    return parse_report(data) is not None


class PointStore:
    """Operating-point files of a workspace (``<ws>/ops/*.json``)."""

    def __init__(self, ws_dir: Path) -> None:
        self.dir = ws_dir / "ops"

    def add(self, name: str, data: bytes) -> list[OperatingPoint]:
        """Store an uploaded file (validated first).

        A coherence report is kept as ``coherence.json`` (no points).
        """
        try:
            doc = json.loads(data)
            if is_report(doc):
                self.dir.mkdir(exist_ok=True)
                (self.dir / REPORT_FILE).write_bytes(data)
                return []
            points = parse_points(doc)
        except ValueError as exc:
            raise PointError(f"{name}: {exc}") from exc
        self.dir.mkdir(exist_ok=True)
        stem = _SAFE.sub("_", Path(name).stem) or "points"
        (self.dir / f"{stem}.json").write_bytes(data)
        return points

    def import_path(self, path: Path) -> int:
        """Copy the operating-point files of a file or a gtopt output directory."""
        files = [path] if path.is_file() else sorted(path.glob("*.json"))
        manifest = path / MANIFEST_FILE
        if path.is_dir() and manifest.is_file():
            # the per-stage network fingerprints of the gtopt run
            self.dir.mkdir(exist_ok=True)
            shutil.copyfile(manifest, self.dir / MANIFEST_FILE)
            files.remove(manifest)
        if path.is_dir() and (path / "operating_points").is_dir():
            files += sorted((path / "operating_points").glob("*.json"))
        count = 0
        report = False
        for f in files:
            try:
                count += len(self.add(f.name, f.read_bytes()))
            except PointError:
                continue
            report = report or (self.dir / REPORT_FILE).is_file()
        if not count and not report:
            raise PointError(f"no operating points in {path}")
        return count

    def all(self) -> list[tuple[str, str, OperatingPoint]]:
        """(id, file, point) of every stored point."""
        out = []
        files = sorted(self.dir.glob("*.json")) if self.dir.is_dir() else []
        for f in (f for f in files if f.name not in (REPORT_FILE, MANIFEST_FILE)):
            try:
                points = parse_points(json.loads(f.read_text(encoding="utf-8")))
            except (ValueError, PointError):
                continue
            out += [(point_id(f.stem, i, p), f.name, p) for i, p in enumerate(points)]
        return out

    def get(self, pid: str) -> OperatingPoint:
        """One point by id."""
        for i, _, p in self.all():
            if i == pid:
                return p
        raise PointError(f"no operating point {pid!r}")

    def stage_fingerprints(self) -> dict[int, str]:
        """``stage_uid -> network hash`` of the imported gtopt manifest."""
        data = read_json_object(self.dir / MANIFEST_FILE)
        entries = (data or {}).get("network_fingerprints")
        out: dict[int, str] = {}
        for e in entries if isinstance(entries, list) else []:
            if isinstance(e, dict) and isinstance(e.get("stage_uid"), int):
                out[e["stage_uid"]] = str(e.get("network") or "")
        return out

    def fingerprint_of(self, p: OperatingPoint) -> str:
        """The point's network fingerprint, or its stage's in the manifest."""
        if p.fingerprint.network:
            return normalize(p.fingerprint.network)
        if p.stage is not None:
            return normalize(self.stage_fingerprints().get(p.stage, ""))
        return ""

    def verdict(self, case_fp: str | None, p: OperatingPoint) -> tuple[Match, str]:
        """(match against the case's fingerprint, the point's fingerprint)."""
        fp = self.fingerprint_of(p)
        return compare(case_fp, fp), fp

    def listing(self, case_fp: str | None) -> list[PointInfo]:
        """Every point with its verdict against the case's fingerprint."""
        out = []
        for i, f, p in self.all():
            match, fp = self.verdict(case_fp, p)
            out.append(
                PointInfo(
                    id=i,
                    source=f,
                    scenario=p.scenario,
                    stage=p.stage,
                    block=p.block,
                    fingerprint=fp,
                    match=match,
                    case_fingerprint=case_fp or "",
                    generators=len(p.generator),
                    demands=len(p.demand),
                    out_of_service=sum(1 for g in p.generator if g.status == 0),
                )
            )
        return out


def apply_point(  # pylint: disable=too-many-branches,too-many-locals
    network: JsonDict, dynamic: JsonDict, p: OperatingPoint
) -> tuple[JsonDict, JsonDict, list[str]]:
    """The documents of a run at the point, and notes on what was done.

    Units with status 0 leave the case with their dynamic models (the
    stability network has no unit status).  Elements the case lacks are
    errors.
    """
    net = copy.deepcopy(network)
    dyn = copy.deepcopy(dynamic)
    notes: list[str] = []

    def index(key: str) -> dict[Any, JsonDict]:
        return {e.get("uid"): e for e in net.get(key) or [] if isinstance(e, dict)}

    gens, dems, lines, buses = (
        index("generator_array"),
        index("demand_array"),
        index("line_array"),
        index("bus_array"),
    )
    missing = [f"generator {g.uid}" for g in p.generator if g.uid not in gens]
    missing += [f"demand {d.uid}" for d in p.demand if d.uid not in dems]
    missing += [f"line {ln.uid}" for ln in p.line if ln.uid not in lines]
    missing += [f"bus {b.uid}" for b in p.bus if b.uid not in buses]
    if missing:
        raise PointError("the case has no " + ", ".join(missing))
    off = set()
    for g in p.generator:
        e = gens[g.uid]
        if g.status == 0:
            off.add(g.uid)
            continue
        for src, dst in ((g.p, "pgen"), (g.q, "qgen"), (g.vset, "v_set")):
            if src is not None:
                e[dst] = src
    if off:
        net["generator_array"] = [
            e for e in net["generator_array"] if e.get("uid") not in off
        ]
        for key, arr in dyn.items():
            if key.endswith("_array") and isinstance(arr, list):
                dyn[key] = [
                    e
                    for e in arr
                    if not (isinstance(e, dict) and e.get("generator") in off)
                ]
        notes.append(f"{len(off)} unit(s) out of service removed with their models")
    for d in p.demand:
        for src, dst in ((d.p, "p"), (d.q, "q")):
            if src is not None:
                dems[d.uid][dst] = src
    for ln in p.line:
        lines[ln.uid]["active"] = ln.in_service
        if ln.tap is not None:
            lines[ln.uid]["tap"] = ln.tap
    slack = [b.uid for b in p.bus if b.slack]
    if slack:
        for b in buses.values():
            if b.get("type") == "slack" and b.get("uid") not in slack:
                b["type"] = "pv"
        for uid in slack:
            buses[uid]["type"] = "slack"
    if p.capacitor:
        notes.append(
            f"{len(p.capacitor)} capacitor step(s) ignored (no capacitor model)"
        )
    return net, dyn, notes
