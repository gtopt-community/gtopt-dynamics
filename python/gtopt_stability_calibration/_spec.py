# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""The calibration spec: parameters, events, weights and options (JSON).

A parameter acts on one field of a set of dynamic records (``targets``):

* ``mode = "scale"`` (default): every target field is its typical value
  (the one in the base side-car) times the parameter.  The parameter is
  dimensionless, typical 1; the optimiser works on its logarithm, so the
  bounds are ratios (e.g. 0.25 .. 4).  Fits a group whose members carry
  different typical values (droops from the data sheets) with one
  number.
* ``mode = "set"``: every target field takes the parameter's value (its
  unit is the field's); the optimiser works on ``(v - typical) / scale``.

``prior_sigma`` is the width of the regularisation toward the typical
value (log units for ``scale``, the field's unit for ``set``); a
parameter with ``fixed = true`` stays at its typical value (it is still
reported in the identifiability analysis when ``probe_fixed`` is set).

Paths in the spec are relative to the spec file.
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

#: Arrays of synchronous machines (their ``h`` and ``mbase`` weight the
#: centre-of-inertia frequency).
MACHINE_ARRAYS = ("genrou_array", "gensal_array", "gencls_array", "sixth_array")


@dataclass
class Target:
    """One field of a set of records of one dynamic array."""

    array: str
    field: str
    #: record uids, or ``None`` for every record of the array
    uids: list[int] | None = None
    #: or the records whose ``generator`` is in this list
    generators: list[int] | None = None


@dataclass
class Parameter:
    """One calibration parameter (see the module docstring)."""

    name: str
    targets: list[Target]
    mode: str = "scale"
    typical: float = 1.0
    lower: float = 0.25
    upper: float = 4.0
    prior_sigma: float = 0.7
    scale: float = 1.0  #: ``set`` only: the unit of the optimiser variable
    fixed: bool = False
    group: str = ""
    unit: str = ""
    description: str = ""

    def __post_init__(self) -> None:
        if self.mode not in ("scale", "set"):
            raise ValueError(f"parameter {self.name}: mode {self.mode!r}")
        if not self.lower <= self.typical <= self.upper:
            raise ValueError(
                f"parameter {self.name}: typical {self.typical} outside "
                f"[{self.lower}, {self.upper}]"
            )
        if self.mode == "scale" and self.lower <= 0.0:
            raise ValueError(f"parameter {self.name}: scale bounds must be > 0")
        if self.prior_sigma <= 0.0 or self.scale <= 0.0:
            raise ValueError(f"parameter {self.name}: prior_sigma, scale > 0")
        if not self.targets:
            raise ValueError(f"parameter {self.name}: no targets")

    # ---- the optimiser variable z ------------------------------------
    def to_z(self, value: float) -> float:
        """The optimiser variable of *value* (0 at the typical value)."""
        if self.mode == "scale":
            return math.log(value / self.typical)
        return (value - self.typical) / self.scale

    def from_z(self, z: float) -> float:
        """The parameter value of the optimiser variable *z*."""
        if self.mode == "scale":
            return self.typical * math.exp(z)
        return self.typical + self.scale * z

    @property
    def z_bounds(self) -> tuple[float, float]:
        """Bounds of z."""
        return self.to_z(self.lower), self.to_z(self.upper)

    @property
    def z_sigma(self) -> float:
        """The prior width in z units."""
        if self.mode == "scale":
            return self.prior_sigma
        return self.prior_sigma / self.scale


@dataclass
class Weights:
    """Standard deviations of the residuals (each residual is divided by
    its sigma); ``None`` drops the term."""

    traj_sigma_hz: float | None = 0.01  #: per resampled trajectory sample
    traj_dt_s: float = 0.1  #: resampling step of the trajectory term
    nadir_sigma_hz: float | None = 0.01  #: nadir deviation
    t_nadir_sigma_s: float | None = 0.5
    rocof_sigma_hz_s: float | None = 0.02
    qss_sigma_hz: float | None = 0.01
    #: quasi-steady-state window, seconds after the event
    qss_window_s: tuple[float, float] = (15.0, 20.0)
    rocof_window_s: float = 0.5
    #: centred moving average [s] applied to both traces before the point
    #: metrics (nadir, RoCoF, quasi-steady state): the extreme of noisy
    #: sliding slopes is biased (it picks the noise); 0 = none
    feature_smooth_s: float = 0.2

    def n_terms(self) -> int:
        """Independent terms of one event (the trajectory counts one)."""
        return sum(
            s is not None
            for s in (
                self.traj_sigma_hz,
                self.nadir_sigma_hz,
                self.t_nadir_sigma_s,
                self.rocof_sigma_hz_s,
                self.qss_sigma_hz,
            )
        )


@dataclass
class EventSpec:  # pylint: disable=too-many-instance-attributes
    """One recorded event and its simulation."""

    name: str
    measured: Path  #: CSV / Parquet with the time and frequency columns
    time_column: str = "t"
    f_column: str = "f_hz"
    t_event_record: float = 0.0  #: the disturbance in the record's time [s]
    t_event_sim: float = 1.0  #: the disturbance in the simulation [s]
    #: residual window, seconds relative to the event
    window_s: tuple[float, float] = (-1.0, 20.0)
    t_end_sim: float | None = None  #: default t_event_sim + window end
    #: extra side-car files (the event itself), merged by uid
    dyn_extra: list[Path] = field(default_factory=list)
    #: generators left out of the centre of inertia (the tripped ones)
    coi_exclude_generators: list[int] = field(default_factory=list)
    role: str = "fit"  #: "fit" or "validate"
    weights: Weights = field(default_factory=Weights)
    #: free text: date, MW lost, demand, inertia, source
    context: dict[str, Any] = field(default_factory=dict)
    #: the event's own network files / base side-car (e.g. a one-bus
    #: equivalent per event); default: the spec's.  The parameters act
    #: on it with the same targets.
    case: list[Path] = field(default_factory=list)
    base_dyn: Path | None = None

    def __post_init__(self) -> None:
        if self.role not in ("fit", "validate"):
            raise ValueError(f"event {self.name}: role {self.role!r}")
        if self.window_s[1] <= max(0.0, self.window_s[0]):
            raise ValueError(f"event {self.name}: empty window")

    @property
    def t_end(self) -> float:
        """End of the simulation [s]."""
        if self.t_end_sim is not None:
            return self.t_end_sim
        return self.t_event_sim + self.window_s[1]


@dataclass
class Options:
    """Optimiser and identifiability options."""

    fd_step: float = 0.02  #: forward-difference step in z
    max_iter: int = 25
    lambda0: float = 1e-2  #: initial Levenberg-Marquardt damping
    tol_cost: float = 1e-6  #: relative cost decrease that stops
    tol_step: float = 1e-5  #: step norm (z units) that stops
    regularization: float = 1.0  #: multiplies every prior residual
    #: identifiability: a parameter whose RMS scaled sensitivity is below
    #: this share of the largest one is not estimable
    sensitivity_min_ratio: float = 0.05
    collinearity_max: float = 10.0  #: Brun's gamma above which a set is not
    probe_fixed: bool = True  #: fixed parameters enter the analysis too
    workers: int = 1  #: parallel engine runs (1 on a shared host)


@dataclass
class EngineSpec:
    """How to run the simulator."""

    binary: str = "gtopt_dyn"
    args: list[str] = field(default_factory=lambda: ["--solver", "bdf"])
    dt: float = 0.02  #: output interval [s]
    nice: int | None = None
    env: dict[str, str] = field(default_factory=dict)
    timeout_s: float | None = None


@dataclass
class CalibrationSpec:
    """The whole calibration problem."""

    name: str
    case: list[Path]
    base_dyn: Path
    parameters: list[Parameter]
    events: list[EventSpec]
    engine: EngineSpec = field(default_factory=EngineSpec)
    options: Options = field(default_factory=Options)
    #: the frequency the records are measured around [Hz]
    f_nominal: float = 50.0
    source: str = ""  #: provenance text of the calibrated file

    def __post_init__(self) -> None:
        names = [p.name for p in self.parameters]
        if len(set(names)) != len(names):
            raise ValueError("duplicate parameter names")
        enames = [e.name for e in self.events]
        if len(set(enames)) != len(enames):
            raise ValueError("duplicate event names")
        if not any(e.role == "fit" for e in self.events):
            raise ValueError("no event with role 'fit'")

    @property
    def free(self) -> list[Parameter]:
        """The parameters the optimiser moves."""
        return [p for p in self.parameters if not p.fixed]

    def events_with(self, role: str) -> list[EventSpec]:
        """The events of one role."""
        return [e for e in self.events if e.role == role]


def _paths(base: Path, items: Any) -> list[Path]:
    if isinstance(items, str):
        items = [items]
    return [(base / p).resolve() for p in items]


def _target(d: dict[str, Any]) -> Target:
    return Target(
        array=d["array"],
        field=d["field"],
        uids=d.get("uids"),
        generators=d.get("generators"),
    )


def _weights(d: dict[str, Any] | None) -> Weights:
    if not d:
        return Weights()
    w = Weights(**{k: v for k, v in d.items() if k not in ("qss_window_s",)})
    if "qss_window_s" in d:
        a, b = d["qss_window_s"]
        w.qss_window_s = (float(a), float(b))
    return w


def spec_from_dict(doc: dict[str, Any], base: Path) -> CalibrationSpec:
    """A spec from its parsed JSON; paths relative to *base*."""
    params = [
        Parameter(
            **{k: v for k, v in p.items() if k != "targets"},
            targets=[_target(t) for t in p["targets"]],
        )
        for p in doc["parameters"]
    ]
    events = []
    for e in doc["events"]:
        kw = {
            k: v
            for k, v in e.items()
            if k
            not in ("measured", "dyn_extra", "weights", "window_s", "case", "base_dyn")
        }
        events.append(
            EventSpec(
                **kw,
                measured=_paths(base, e["measured"])[0],
                dyn_extra=_paths(base, e.get("dyn_extra", [])),
                case=_paths(base, e.get("case", [])),
                base_dyn=_paths(base, e["base_dyn"])[0] if "base_dyn" in e else None,
                weights=_weights(e.get("weights")),
                window_s=tuple(e.get("window_s", (-1.0, 20.0))),
            )
        )
    eng = EngineSpec(**doc.get("engine", {}))
    opts = Options(**doc.get("options", {}))
    return CalibrationSpec(
        name=doc["name"],
        case=_paths(base, doc["case"]),
        base_dyn=_paths(base, doc["base_dyn"])[0],
        parameters=params,
        events=events,
        engine=eng,
        options=opts,
        f_nominal=float(doc.get("f_nominal", 50.0)),
        source=doc.get("source", ""),
    )


def load_spec(path: Path) -> CalibrationSpec:
    """Read a spec file (JSON)."""
    doc = json.loads(path.read_text(encoding="utf-8"))
    return spec_from_dict(doc, path.resolve().parent)
