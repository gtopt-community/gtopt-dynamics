# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Screening verdicts of a finished run, computed from its trajectory.

These are first-look indicators for a person reading the results, not
grid-code compliance checks: initialisation residual, rotor-angle spread
relative to the centre of inertia (loss of synchronism), damping of the
dominant swing, final bus voltages and final speed deviation.  Each one
carries a status from the four-step scale good / warning / serious /
critical (``info`` when it cannot be judged) and the reason in words.
The engine's own ``check-output`` verdicts, when it writes them, come
first; these complete them.
"""

from __future__ import annotations

import json
import math
from itertools import pairwise
from pathlib import Path
from typing import Any, Literal

import numpy as np
from pydantic import BaseModel

from .results import FloatArray, load_trajectory
from .runs import REPORT_FILE, RUN_FILE, trajectory_path
from .schema import JsonDict, SchemaRegistry, read_json_object
from .workspace import DYNAMIC_FILE, NETWORK_FILE, CaseError, read_json

Status = Literal["good", "warning", "serious", "critical", "info"]

#: thresholds (inclusive lower bounds of the worse step)
ANGLE_DEG = (90.0, 120.0, 180.0)  # warning, serious, critical
DAMPING = (0.05, 0.03, 0.0)  # good above 5 %, critical below 0
INIT_RESIDUAL = (1e-8, 1e-4)  # warning, serious
SPEED_PU = (1e-3, 5e-3)  # warning, serious
VOLT_GOOD = (0.95, 1.05)
VOLT_WARN = (0.90, 1.10)
VOLT_COLLAPSE = 0.80


class Verdict(BaseModel):
    """One indicator."""

    id: str
    label: str
    value: float | None = None
    unit: str = ""
    status: Status = "info"
    detail: str = ""
    element: str | None = None
    t: float | None = None


def _num(x: Any) -> float | None:
    return float(x) if isinstance(x, (int, float)) and math.isfinite(x) else None


def init_verdict(report: JsonDict | None) -> Verdict:
    """Residual of the initial state (the DAE at t = 0)."""
    res = _num((report or {}).get("init_residual"))
    v = Verdict(id="init", label="Initialisation", unit="p.u.", value=res)
    if res is None:
        v.detail = "the run report has no initial residual"
    elif res < INIT_RESIDUAL[0]:
        v.status, v.detail = "good", "the case starts in equilibrium"
    elif res < INIT_RESIDUAL[1]:
        v.status, v.detail = "warning", "small mismatch at t = 0: check the set points"
    else:
        v.status, v.detail = (
            "serious",
            "not in equilibrium at t = 0: the first seconds are not a"
            " disturbance response",
        )
    return v


def coi_relative(
    angles: dict[str, FloatArray], weights: dict[str, float]
) -> dict[str, FloatArray]:
    """Angles minus their H·S-weighted mean (machines without a weight: 1)."""
    if not angles:
        return {}
    w = np.array([weights.get(k, 1.0) for k in angles])
    stack = np.vstack(list(angles.values()))
    coi = (w[:, None] * stack).sum(axis=0) / w.sum()
    return {k: v - coi for k, v in zip(angles, stack, strict=True)}


def angle_verdict(t: FloatArray, rel: dict[str, FloatArray]) -> Verdict:
    """Largest spread between machine angles (relative to the COI)."""
    v = Verdict(id="angle_spread", label="Rotor angle spread", unit="deg")
    if len(rel) < 2:
        v.detail = "needs two machines or more"
        return v
    stack = np.degrees(np.vstack(list(rel.values())))
    spread = stack.max(axis=0) - stack.min(axis=0)
    k = int(np.argmax(spread))
    names = list(rel)
    v.value = float(spread[k])
    v.t = float(t[k])
    v.element = names[int(np.argmax(np.abs(stack[:, k])))]
    if v.value >= ANGLE_DEG[2]:
        v.status, v.detail = "critical", "machines pull apart: loss of synchronism"
    elif v.value >= ANGLE_DEG[1]:
        v.status, v.detail = "serious", "close to the stability limit"
    elif v.value >= ANGLE_DEG[0]:
        v.status, v.detail = "warning", "large swing, still synchronous"
    else:
        v.status, v.detail = "good", "machines stay in step"
    return v


def damping_ratio(y: FloatArray) -> float | None:
    """Damping ratio from the logarithmic decrement of successive peaks.

    The signal is taken about its final mean; peaks of |y| with alternating
    signs are half periods apart, so the decrement over one period is the
    ratio of every other peak.  None with fewer than three peaks.
    """
    tail = max(1, len(y) // 5)
    x = y - float(np.mean(y[-tail:]))
    s = np.sign(x)
    cross = np.flatnonzero(s[1:] * s[:-1] < 0)
    if cross.size < 3:
        return None
    peaks = np.array(
        [float(np.max(np.abs(x[a + 1 : b + 1]))) for a, b in pairwise(cross)]
    )
    peaks = peaks[peaks > 1e-9]
    if peaks.size < 3:
        return None
    # per full period (two half periods), averaged over the swings seen
    dec = math.log(peaks[0] / peaks[-1]) / ((peaks.size - 1) / 2.0)
    return dec / math.sqrt(4.0 * math.pi**2 + dec**2)


def damping_verdict(
    t: FloatArray, rel: dict[str, FloatArray], t_start: float
) -> Verdict:
    """Damping of the machine with the largest swing after the last event."""
    v = Verdict(id="damping", label="Swing damping", unit="%")
    if not rel:
        v.detail = "no machine angles in the output"
        return v
    after = t > t_start
    if after.sum() < 10:
        v.detail = "too few samples after the last event"
        return v
    name = max(rel, key=lambda k: float(np.ptp(rel[k][after])))
    v.element = name
    zeta = damping_ratio(rel[name][after])
    if zeta is None:
        v.detail = "fewer than three swings: run longer to judge"
        return v
    v.value = 100.0 * zeta
    if zeta >= DAMPING[0]:
        v.status, v.detail = "good", "swings die out"
    elif zeta >= DAMPING[1]:
        v.status, v.detail = "warning", "lightly damped"
    elif zeta >= DAMPING[2]:
        v.status, v.detail = "serious", "poorly damped: check the PSS tuning"
    else:
        v.status, v.detail = "critical", "growing oscillation"
    return v


def voltage_verdict(t: FloatArray, vm: dict[str, FloatArray]) -> Verdict:
    """Worst bus voltage at the end of the run."""
    v = Verdict(id="voltage", label="Final bus voltage", unit="p.u.")
    if not vm:
        v.detail = "no bus voltages in the output"
        return v
    final = {k: float(a[-1]) for k, a in vm.items()}
    name = max(final, key=lambda k: abs(final[k] - 1.0))
    v.value, v.element, v.t = final[name], name, float(t[-1])
    x = final[name]
    if x < VOLT_COLLAPSE:
        v.status, v.detail = "critical", "voltage collapse"
    elif VOLT_GOOD[0] <= x <= VOLT_GOOD[1]:
        v.status, v.detail = "good", "all buses within 0.95-1.05 p.u."
    elif VOLT_WARN[0] <= x <= VOLT_WARN[1]:
        v.status, v.detail = "warning", "outside 0.95-1.05 p.u."
    else:
        v.status, v.detail = "serious", "outside 0.90-1.10 p.u."
    return v


def speed_verdict(
    t: FloatArray, dw: dict[str, FloatArray], t_event: float = 0.0
) -> Verdict:
    """Largest final speed deviation (has the frequency settled?)."""
    v = Verdict(id="speed", label="Final speed deviation", unit="p.u.")
    if not dw:
        v.detail = "no machine speeds in the output"
        return v
    final = {k: abs(float(a[-1])) for k, a in dw.items()}
    name = max(final, key=lambda k: final[k])
    v.value, v.element, v.t = final[name], name, float(t[-1])
    if v.value < SPEED_PU[0]:
        v.status, v.detail = "good", "speeds have settled"
    elif v.value < SPEED_PU[1]:
        need = needed_horizon(t_event, float(t[-1]))
        v.detail = f"not judged: run too short, still settling (needs >= {need:.0f} s)"
    else:
        v.status, v.detail = "serious", "far from nominal speed at the end"
    return v


def machine_weights(
    registry: SchemaRegistry, network: JsonDict, dynamic: JsonDict
) -> dict[str, float]:
    """H · S_base per generator name (the GUI's COI weights)."""
    names = {
        g["uid"]: str(g.get("name", g["uid"]))
        for g in network.get("generator_array") or []
        if isinstance(g, dict) and "uid" in g
    }
    out: dict[str, float] = {}
    for model in registry.document("dynamic").models:
        if model.role != "machine" or model.kind != "array":
            continue
        for e in dynamic.get(model.key) or []:
            if not isinstance(e, dict) or e.get("generator") not in names:
                continue
            h = _num(e.get("h")) or 1.0
            s = _num(e.get("mbase")) or 1.0
            out[names[e["generator"]]] = max(h, 1e-9) * max(s, 1e-9)
    return out


def last_event_time(dynamic: JsonDict) -> float:
    """Time of the last scheduled event (0 without events)."""
    times = [
        float(e["time"])
        for e in dynamic.get("event_array") or []
        if isinstance(e, dict) and _num(e.get("time")) is not None
    ]
    return max(times, default=0.0)


def screen(run_dir: Path, registry: SchemaRegistry) -> list[Verdict]:
    """Every screening verdict of a run directory."""
    network = read_json(run_dir / NETWORK_FILE)
    dynamic = read_json(run_dir / DYNAMIC_FILE)
    report_path = run_dir / REPORT_FILE
    report = None
    if report_path.is_file():
        try:
            report = json.loads(report_path.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            report = None
    out = [init_verdict(report if isinstance(report, dict) else None)]
    traj = load_trajectory(run_dir, network, dynamic)
    t = traj.t
    cols = traj.table.column_names
    gens = [
        str(g.get("name"))
        for g in network.get("generator_array") or []
        if isinstance(g, dict)
    ]
    angles = {g: traj.column(f"{g}.delta") for g in gens if f"{g}.delta" in cols}
    rel = coi_relative(angles, machine_weights(registry, network, dynamic))
    dw = {g: traj.column(f"{g}.dw") for g in gens if f"{g}.dw" in cols}
    vm = {
        str(b["name"]): traj.column(f"{b['name']}.vm")
        for b in network.get("bus_array") or []
        if isinstance(b, dict) and f"{b.get('name')}.vm" in cols
    }
    out += [
        angle_verdict(t, rel),
        damping_verdict(t, rel, last_event_time(dynamic)),
        voltage_verdict(t, vm),
        speed_verdict(t, dw, last_event_time(dynamic)),
    ]
    return out


_CACHE: dict[tuple[str, int], list[Verdict]] = {}


def screen_cached(run_dir: Path, registry: SchemaRegistry) -> list[Verdict] | None:
    """Verdicts once the trajectory exists (cached per trajectory version)."""
    path = trajectory_path(run_dir)
    if path is None:
        return None
    key = (str(run_dir), path.stat().st_mtime_ns)
    if key not in _CACHE:
        try:
            verdicts = screen(run_dir, registry)
        except (CaseError, OSError, ValueError, KeyError):
            return None
        if len(_CACHE) >= 64:
            _CACHE.pop(next(iter(_CACHE)))
        _CACHE[key] = verdicts
    return list(_CACHE[key])


# ---- per-element health (plants and zones) --------------------------------

INIT_DW = (1e-5, 1e-3)  # warning, serious: max |dw| before the first event
INIT_DRIFT = (1e-4, 1e-2)  # rad: rotor drift before the first event

_RANK: dict[Status, int] = {
    "info": 0,
    "good": 1,
    "warning": 2,
    "serious": 3,
    "critical": 4,
}


def worst(*statuses: Status) -> Status:
    """The worse of several statuses (info only when all are info)."""
    return max(statuses, key=lambda s: _RANK[s])


class Check(BaseModel):
    """One health step of an element."""

    status: Status = "info"
    detail: str = ""
    value: float | None = None


class MachineHealth(BaseModel):
    """Initialised in equilibrium; survived the run's disturbance."""

    init: Check
    response: Check


class RunHealth(BaseModel):
    """Per-element health of one run."""

    run: str
    has_events: bool
    #: the run's inputs are the workspace's saved documents
    current: bool
    machines: dict[str, MachineHealth]
    #: worst final |V| status per bus
    buses: dict[str, Check]
    #: why the run is NOT COHERENT with its case (fingerprint mismatch run
    #: anyway), shown on every verdict of the run
    not_coherent: str | None = None


def _steps(x: float, limits: tuple[float, float]) -> Status:
    return "good" if x < limits[0] else "warning" if x < limits[1] else "serious"


def machine_init(t: FloatArray, delta: FloatArray, dw: FloatArray, t0: float) -> Check:
    """Speed and angle drift before the first event (or over the run)."""
    pre = t <= t0 if t0 > 0 else np.ones_like(t, dtype=bool)
    if pre.sum() < 2:
        return Check(detail="no samples before the first event")
    dw_max = float(np.max(np.abs(dw[pre])))
    drift = float(np.max(np.abs(delta[pre] - delta[0])))
    status = worst(_steps(dw_max, INIT_DW), _steps(drift, INIT_DRIFT))
    detail = (
        "steady before the disturbance"
        if status == "good"
        else f"moves before any event: max |dw| {dw_max:.2g} p.u.,"
        f" drift {math.degrees(drift):.2g} deg"
    )
    return Check(status=status, detail=detail, value=dw_max)


def machine_response(
    rel: FloatArray, dw: FloatArray, t: FloatArray, t0: float
) -> Check:
    """Swing (relative to the COI) after the first event, and the end speed."""
    after = t > t0
    if after.sum() < 2:
        return Check(detail="no samples after the first event")
    swing = float(np.degrees(np.max(np.abs(rel[after] - rel[0]))))
    end = abs(float(dw[-1]))
    if swing >= ANGLE_DEG[2]:
        angle: Status = "critical"
    elif swing >= ANGLE_DEG[1]:
        angle = "serious"
    elif swing >= ANGLE_DEG[0]:
        angle = "warning"
    else:
        angle = "good"
    speed = _steps(end, SPEED_PU)
    if speed == "warning" and _RANK[angle] < _RANK["serious"]:
        # still settling, nothing alarming: the run ends too early to judge
        need = needed_horizon(t0, float(t[-1]))
        return Check(
            detail=f"not judged: run too short (needs >= {need:.0f} s; swing"
            f" {swing:.0f} deg, |dw| {end:.1e} p.u. at the end)",
            value=swing,
        )
    status = worst(angle, speed)
    angle_words = {
        "good": f"swing {swing:.0f} deg",
        "warning": f"large swing ({swing:.0f} deg)",
        "serious": f"close to losing step (swing {swing:.0f} deg)",
        "critical": f"loses synchronism (swing {swing:.0f} deg)",
    }
    reasons = [angle_words[angle]]
    if speed != "good":
        reasons.append(f"still settling at the end (|dw| {end:.1e} p.u.)")
    head = (
        "rides through the disturbance"
        if status == "good"
        else "; ".join(reasons if angle != "good" else reasons[1:])
    )
    detail = f"{head} ({reasons[0]})" if status == "good" else head
    return Check(status=status, detail=detail, value=swing)


def needed_horizon(t_event: float, t_end: float) -> float:
    """A horizon that lets a disturbance settle: 10 s after it, at least 10 s,
    and longer than the run that was too short."""
    need = max(10.0, t_event + 10.0)
    return float(math.ceil(need if need > t_end else 2.0 * t_end))


def bus_final(v: float) -> Check:
    """Final |V| band of one bus."""
    if v < VOLT_COLLAPSE:
        status: Status = "critical"
    elif VOLT_GOOD[0] <= v <= VOLT_GOOD[1]:
        status = "good"
    elif VOLT_WARN[0] <= v <= VOLT_WARN[1]:
        status = "warning"
    else:
        status = "serious"
    return Check(status=status, detail=f"final |V| {v:.3f} p.u.", value=v)


def first_event_time(dynamic: JsonDict) -> float:
    """Time of the first scheduled event (0 without events)."""
    times = [
        float(e["time"])
        for e in dynamic.get("event_array") or []
        if isinstance(e, dict) and _num(e.get("time")) is not None
    ]
    return min(times, default=0.0)


def run_health(  # pylint: disable=too-many-locals
    run_dir: Path, registry: SchemaRegistry, saved: tuple[Path, Path] | None = None
) -> RunHealth:
    """Health of every machine and bus in a finished run."""
    network = read_json(run_dir / NETWORK_FILE)
    dynamic = read_json(run_dir / DYNAMIC_FILE)
    traj = load_trajectory(run_dir, network, dynamic)
    t = traj.t
    cols = set(traj.table.column_names)
    t0 = first_event_time(dynamic)
    has_events = bool(dynamic.get("event_array"))
    gens = [str(g.get("name")) for g in network.get("generator_array") or []]
    angles = {g: traj.column(f"{g}.delta") for g in gens if f"{g}.delta" in cols}
    rel = coi_relative(angles, machine_weights(registry, network, dynamic))
    machines: dict[str, MachineHealth] = {}
    for g, delta in angles.items():
        dw = traj.column(f"{g}.dw") if f"{g}.dw" in cols else np.zeros_like(t)
        response = (
            machine_response(rel[g], dw, t, t0)
            if has_events
            else Check(detail="no disturbance in this run: add a quick test")
        )
        machines[g] = MachineHealth(
            init=machine_init(t, delta, dw, t0 if has_events else 0.0),
            response=response,
        )
    buses = {
        str(b["name"]): bus_final(float(traj.column(f"{b['name']}.vm")[-1]))
        for b in network.get("bus_array") or []
        if isinstance(b, dict) and f"{b.get('name')}.vm" in cols
    }
    # a run from an operating point keeps the documents it was made from
    sources = (run_dir / "source.network.json", run_dir / "source.dynamic.dyn.json")
    used = (
        sources
        if all(p.is_file() for p in sources)
        else (run_dir / NETWORK_FILE, run_dir / DYNAMIC_FILE)
    )
    current = saved is not None and all(
        a.is_file() and a.read_bytes() == b.read_bytes()
        for a, b in zip(saved, used, strict=True)
    )
    return RunHealth(
        run=run_dir.name,
        has_events=has_events,
        current=current,
        machines=machines,
        buses=buses,
        not_coherent=(read_json_object(run_dir / RUN_FILE) or {}).get("not_coherent"),
    )
