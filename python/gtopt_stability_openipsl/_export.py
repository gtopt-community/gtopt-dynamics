# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""A stability case as one OpenIPSL model.

Two steps, so that the engine's own load flow seeds the Modelica start
values:

1. :func:`plan_export` decides, without a load flow, what is exported and
   how: each record's OpenIPSL class, what is unsupported (an error that
   lists every item, or -- ``skip_unsupported`` -- a flagged replacement)
   and the side-car the reference ``gtopt_dyn`` run must use
   (:attr:`ExportPlan.dyn`, which mirrors every replacement, so both
   simulators run the same model);
2. :func:`build_model` instantiates the OpenIPSL components with the
   operating point of ``gtopt_dyn --report`` and writes the signal map
   (``gtopt_dyn --out-signals standard`` column -> Modelica variable).

Network conventions (``acpf::branch_blocks``, MATPOWER): a branch with
``tap == 1`` and ``shift == 0`` is a ``PwLine`` (G, B per end = half
the charging); otherwise a PSS/E ``TwoWindingTransformer`` (ratio and
magnetising admittance at ``bus_a``: ``B = b / (2 tap^2)``) plus a
``Shunt(B = b/2)`` at ``bus_b``.  A demand is a PSS/E ``Load`` with the
case's ZIP shares (all constant impedance when it has none, the engine's
default).
"""

# pylint: disable=too-many-lines  # one table / one pass per element kind
from __future__ import annotations

import copy
import csv
import math
from collections.abc import Callable, Iterable
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

from gtopt_stability_openipsl import _mapping as mp
from gtopt_stability_openipsl._case import (
    BusPoint,
    Case,
    PowerFlow,
    without_out_of_service,
)
from gtopt_stability_openipsl._mo import (
    MODELICA_EPS,
    Component,
    Model,
    NameTable,
    Raw,
    Value,
    ident,
)

#: Smallest series impedance of a branch (``acpf::k_min_branch_z``).
MIN_BRANCH_Z = 1e-9

SYSTEM_BASE = "OpenIPSL.Electrical.SystemBase"
BUS = "OpenIPSL.Electrical.Buses.Bus"
PWLINE = "OpenIPSL.Electrical.Branches.PwLine"
TRAFO = "OpenIPSL.Electrical.Branches.PSSE.TwoWindingTransformer"
SHUNT = "OpenIPSL.Electrical.Banks.PSSE.Shunt"
LOAD = "OpenIPSL.Electrical.Loads.PSSE.Load"
VOLT_LOAD = "OpenIPSL.Electrical.Loads.PSAT.VoltageDependent"
FAULT = "OpenIPSL.Electrical.Events.PwFault"
BREAKER = "OpenIPSL.Electrical.Events.Breaker"
CSVGN1 = "OpenIPSL.Electrical.Banks.PSSE.CSVGN1"
PWCURRENT = "OpenIPSL.Electrical.Sensors.PwCurrent"
PWVOLTAGE = "OpenIPSL.Electrical.Sensors.PwVoltage"
CONSTANT = "Modelica.Blocks.Sources.Constant"
REALEXPR = "Modelica.Blocks.Sources.RealExpression"

#: Unmodelled-generator policy -> (current share, impedance share).
INJECTION_SHARES = {
    "constant_power": (0.0, 0.0),
    "constant_current": (1.0, 0.0),
    "constant_impedance": (0.0, 1.0),
}


class UnsupportedError(ValueError):
    """The case has elements the exporter cannot map (every one listed)."""

    def __init__(self, issues: list[Issue]) -> None:
        self.issues = issues
        lines = [f"  - {i.kind} {i.element!r}: {i.reason}" for i in issues]
        super().__init__(
            f"{len(issues)} unsupported element(s) for the OpenIPSL export "
            "(--skip-unsupported replaces each with a flagged constant "
            "injection / neutral input):\n" + "\n".join(lines)
        )


@dataclass(frozen=True)
class Issue:
    """One unsupported element and what ``skip_unsupported`` does with it."""

    kind: str  # array / record kind (genrou, esst1a, event, ...)
    element: str  # record / event name
    reason: str
    action: str = ""  # the replacement with skip_unsupported

    def as_dict(self) -> dict[str, str]:
        """JSON form."""
        return {
            "kind": self.kind,
            "element": self.element,
            "reason": self.reason,
            "action": self.action,
        }


@dataclass
class ExportOptions:
    """What the export does with what it cannot map, and the run setup."""

    skip_unsupported: bool = False
    #: protection switching log (``gtopt_dyn --protection-out``) replayed
    #: as timed events; protections are dropped then
    replay_events: Path | None = None
    t_end: float = 10.0
    intervals: int = 0  # 0: t_end / 0.005 s
    tolerance: float = 1e-6
    model_name: str = ""


@dataclass
class Plant:
    """A converter plant (REGC + REEC [+ REPC]) on one generator."""

    regc: dict[str, Any]
    reec: dict[str, Any] | None = None
    reec_kind: str = ""  # reeca | reecb
    repc: dict[str, Any] | None = None
    qfunc: int = 0
    pfunc: int = 0


@dataclass
class ExportPlan:  # pylint: disable=too-many-instance-attributes
    """The decisions of the export (no load flow needed)."""

    case: Case
    dyn: dict[str, Any]  # side-car of the reference gtopt run
    machines: dict[int, tuple[str, dict[str, Any]]]  # gen uid -> (array, rec)
    exciters: dict[int, tuple[str, dict[str, Any]]]
    governors: dict[int, tuple[str, dict[str, Any]]]
    stabilisers: dict[int, tuple[str, dict[str, Any]]]
    plants: dict[int, Plant]
    svcs: dict[int, dict[str, Any]]  # gen uid -> csvgn1 record
    injections: dict[int, str]  # gen uid -> policy (unmodelled generators)
    infinite: dict[int, str]  # gen uid -> component name (infinite buses)
    zip_loads: dict[int, dict[str, Any]]  # demand uid -> zip record
    exp_loads: dict[int, dict[str, Any]]  # demand uid -> exp_load record
    events: list[dict[str, Any]]
    issues: list[Issue] = field(default_factory=list)
    aligned: list[str] = field(default_factory=list)
    warnings: list[str] = field(default_factory=list)

    def report(self) -> dict[str, Any]:
        """The export report (JSON)."""
        return {
            "case": self.case.name,
            "unsupported": [i.as_dict() for i in self.issues],
            "aligned": list(self.aligned),
            "warnings": list(self.warnings),
            "counts": {
                "buses": len(self.case.array("net", "bus_array")),
                "branches": len(self.case.array("net", "line_array")),
                "demands": len(self.case.array("net", "demand_array")),
                "machines": len(self.machines),
                "exciters": len(self.exciters),
                "governors": len(self.governors),
                "stabilisers": len(self.stabilisers),
                "converter_plants": len(self.plants),
                "svcs": len(self.svcs),
                "injections": len(self.injections),
                "infinite_buses": len(self.infinite),
                "events": len(self.events),
            },
        }


# ---------------------------------------------------------------------------
# planning


def _recs(dyn: dict[str, Any], array: str) -> list[dict[str, Any]]:
    v = dyn.get(array) or []
    return [dict(r) for r in v] if isinstance(v, list) else []


def _swing_of(rec: dict[str, Any], dyn: dict[str, Any]) -> str:
    return str(rec.get("swing") or (dyn.get("options") or {}).get("swing") or "")


def read_switching_log(path: Path, case: Case) -> list[dict[str, Any]]:
    """The events of a ``gtopt_dyn --protection-out`` ``events.csv``.

    ``open_branch`` / ``close_branch`` -> ``line_trip`` / ``line_close``,
    ``trip_generator`` -> ``generator_trip``, ``shed_load`` -> ``load_shed``
    (``amount_mw`` / demand P as the fraction), ``reconnect_load`` ->
    ``load_reconnect``, ``reduce_generation`` -> ``generation_reduce``.
    """
    lines = {str(x["name"]): int(x["uid"]) for x in case.array("net", "line_array")}
    gens = {str(x["name"]): int(x["uid"]) for x in case.array("net", "generator_array")}
    dems = {
        str(x["name"]): (int(x["uid"]), float(x.get("p", 0.0)))
        for x in case.array("net", "demand_array")
    }
    out: list[dict[str, Any]] = []
    with path.open(newline="", encoding="utf-8") as fh:
        for k, row in enumerate(csv.DictReader(fh)):
            t = float(row["t_s"])
            act = row["action"]
            tgt = row["target"]
            name = f"replay{k + 1}_{row.get('device', '')}"
            ev: dict[str, Any] = {"uid": 900000 + k, "name": name, "time": t}
            if act in ("open_branch", "close_branch"):
                ev.update(
                    type="line_trip" if act == "open_branch" else "line_close",
                    line=lines[tgt],
                )
            elif tgt in case.out_of_service and act in (
                "trip_generator",
                "reduce_generation",
            ):
                continue  # the t = 0 trip of a unit out of service (removed)
            elif act == "trip_generator":
                ev.update(type="generator_trip", generator=gens[tgt])
            elif act == "reduce_generation":
                ev.update(type="generation_reduce", generator=gens[tgt])
            elif act in ("shed_load", "reconnect_load"):
                uid, p = dems[tgt]
                if act == "shed_load":
                    amount = float(row.get("amount_mw") or 0.0)
                    ev.update(
                        type="load_shed",
                        demand=uid,
                        fraction=amount / p if p else 1.0,
                    )
                else:
                    ev.update(type="load_reconnect", demand=uid)
            else:
                raise ValueError(f"{path}: unknown action {act!r}")
            out.append(ev)
    return out


def plan_export(case: Case, opts: ExportOptions) -> ExportPlan:
    # pylint: disable=too-many-locals,too-many-branches,too-many-statements
    """What the export of *case* does (raises :class:`UnsupportedError`
    unless ``opts.skip_unsupported``)."""
    # units out of service (active = false): no machine, controller or event
    case, aligned = without_out_of_service(case)
    dyn = copy.deepcopy(case.dyn)
    issues: list[Issue] = []
    warnings: list[str] = []
    gens = {int(g["uid"]): g for g in case.array("net", "generator_array")}
    buses = {int(b["uid"]): b for b in case.array("net", "bus_array")}
    lines = {int(x["uid"]): x for x in case.array("net", "line_array")}
    options = dict(dyn.get("options") or {})

    # -- arrays the exporter does not know
    for key, val in list(dyn.items()):
        if key in mp.HANDLED_ARRAYS or key in mp.INFORMATIVE:
            continue
        if key in mp.PROTECTION_ARRAYS:
            continue
        if not val:
            continue
        reason = mp.UNSUPPORTED_ARRAYS.get(key, "array not mapped by the exporter")
        names = (
            [
                str(r.get("name", r.get("uid"))) if isinstance(r, dict) else str(r)
                for r in val
            ]
            if isinstance(val, list)
            else [key]
        )
        for n in names:
            act = (
                "machine replaced by a constant injection"
                if key == "sixth_array"
                else "dropped"
            )
            issues.append(Issue(key.removesuffix("_array"), n, reason, act))
        if key == "sixth_array":
            continue  # the machines are handled below (as unmodelled)
        dyn.pop(key, None)

    # -- protections
    prot = [k for k in mp.PROTECTION_ARRAYS if dyn.get(k)]
    replay: list[dict[str, Any]] = []
    if prot:
        if opts.replay_events is not None:
            replay = read_switching_log(opts.replay_events, case)
            aligned.append(
                f"protections ({', '.join(prot)}) replaced by their switching "
                f"log {opts.replay_events} ({len(replay)} events)"
            )
        else:
            for k in prot:
                issues.append(
                    Issue(
                        "protection",
                        k,
                        "protection logic has no OpenIPSL equivalent "
                        "(replay its switching log: --replay-events)",
                        "dropped",
                    )
                )
        for k in prot:
            dyn.pop(k, None)
    elif opts.replay_events is not None:
        replay = read_switching_log(opts.replay_events, case)

    # -- machines
    machines: dict[int, tuple[str, dict[str, Any]]] = {}
    infinite: dict[int, str] = {}
    unmodelled_by_skip: set[int] = set()
    for rec in _recs(dyn, "sixth_array"):
        unmodelled_by_skip.add(int(rec["generator"]))
    for array in ("gencls_array", *mp.MACHINES):
        for rec in _recs(dyn, array):
            g = int(rec["generator"])
            if g in machines or g in infinite:
                issues.append(
                    Issue(array[:-6], rec["name"], "second machine on a generator")
                )
                continue
            reasons = []
            if rec.get("cosn") not in (None, 1, 1.0):
                reasons.append("cosn != 1 (rated power factor) not mapped")
            if reasons:
                issues.append(
                    Issue(
                        array[:-6],
                        rec["name"],
                        "; ".join(reasons),
                        "machine replaced by a constant injection",
                    )
                )
                unmodelled_by_skip.add(g)
                continue
            if array == "gencls_array":
                if float(rec.get("h", 0.0)) == 0.0 and not rec.get("infinite_inertia"):
                    infinite[g] = rec["name"]
                    continue
                ra = float(rec.get("ra") or 0.0)
                want = "power_terminal" if ra else "power"
                ok = {"power", "power_terminal"} if not ra else {"power_terminal"}
                if _swing_of(rec, dyn) not in ok and not rec.get("infinite_inertia"):
                    aligned.append(
                        f"gencls {rec['name']!r}: swing "
                        f"{_swing_of(rec, dyn) or 'pss_e'}"
                        f" -> {want} (OpenIPSL GENCLS power form)"
                    )
                    rec["swing"] = want
            elif _swing_of(rec, dyn) not in ("", "pss_e"):
                aligned.append(
                    f"{array[:-6]} {rec['name']!r}: swing {_swing_of(rec, dyn)} -> "
                    "pss_e (OpenIPSL PSS/E machines)"
                )
                rec["swing"] = "pss_e"
            machines[g] = (array, rec)
    for array in ("gencls_array", *mp.MACHINES):
        if not dyn.get(array):
            continue
        kept = []
        for r in dyn[array]:
            g = int(r["generator"])
            if g in unmodelled_by_skip:
                continue
            if (
                g in machines
                and machines[g][0] == array
                and machines[g][1]["name"] == r["name"]
            ):
                r = machines[g][1]
            kept.append(r)
        dyn[array] = kept
    if unmodelled_by_skip and dyn.get("sixth_array"):
        dyn["sixth_array"] = []

    # -- controllers
    def controllers(
        table: dict[str, mp.ControlMap], what: str
    ) -> dict[int, tuple[str, dict[str, Any]]]:
        out: dict[int, tuple[str, dict[str, Any]]] = {}
        for array, cm in table.items():
            keep = []
            for rec in _recs(dyn, array):
                g = int(rec["generator"])
                reasons = list(cm.unsupported(rec))
                if g in unmodelled_by_skip:
                    reasons.append("its machine is replaced")
                elif g not in machines:
                    reasons.append(
                        "its generator has no exported machine"
                        if g not in infinite
                        else "its generator is an infinite bus"
                    )
                elif machines[g][0] == "gencls_array" and what != "stabiliser":
                    reasons.append(f"GENCLS has no {what} input in OpenIPSL")
                elif machines[g][0] == "gencls_array":
                    reasons.append("GENCLS has no PSS outputs in OpenIPSL")
                if g in out:
                    reasons.append(f"second {what} on generator {g}")
                if reasons:
                    issues.append(
                        Issue(
                            array[:-6],
                            rec["name"],
                            "; ".join(reasons),
                            "dropped (neutral input)",
                        )
                    )
                    continue
                warnings.extend(
                    f"{array[:-6]} {rec['name']!r}: {w}" for w in cm.warnings(rec)
                )
                out[g] = (array, rec)
                keep.append(rec)
            if array in dyn:
                dyn[array] = keep
        return out

    exciters = controllers(mp.EXCITERS, "exciter")
    governors = controllers(mp.GOVERNORS, "governor")
    stabilisers = controllers(mp.STABILISERS, "stabiliser")
    for g in list(stabilisers):
        if g not in exciters:
            array, rec = stabilisers.pop(g)
            issues.append(
                Issue(
                    array[:-6],
                    rec["name"],
                    "no exported exciter takes its output",
                    "dropped",
                )
            )
            dyn[array] = [r for r in dyn.get(array, []) if r["name"] != rec["name"]]

    # -- converters
    plants: dict[int, Plant] = {}
    regcs = {int(r["generator"]): r for r in _recs(dyn, "regca_array")}
    reecs: dict[int, tuple[str, dict[str, Any]]] = {}
    for kind in ("reeca", "reecb"):
        for r in _recs(dyn, f"{kind}_array"):
            reecs[int(r["generator"])] = (kind, r)
    repcs: dict[int, dict[str, Any]] = {}
    for r in _recs(dyn, "repca_array"):
        repcs[int(r["generator"])] = r
    bad_plants: set[int] = set()
    for g, regc in regcs.items():
        reasons = []
        conv = regc.get("rate_convention") or options.get("converter_rate_convention")
        if conv not in (None, "", "wecc"):
            reasons.append(f"rate_convention {conv} (OpenIPSL: WECC dI/dt)")
        kind, reec = reecs.get(g, ("", None))
        if reec is None:
            reasons.append("REGC without REEC (OpenIPSL PV / Wind need one)")
        else:
            if int(reec.get("pflag") or 0):
                reasons.append("REEC pflag = 1 (Pref x speed) not supported")
            if reec.get("rate_convention") not in (None, "", "wecc"):
                reasons.append("REEC rate_convention andes")
        repc = repcs.get(g)
        refflag = None
        pfunc = 0
        if repc is not None:
            reec_uids = [int(u) for u in repc.get("reec") or []]
            if (
                reec is None
                or len(reec_uids) > 1
                or (reec_uids and reec_uids[0] != int(reec["uid"]))
            ):
                reasons.append("REPC drives other / several REECs")
            refflag = int(repc.get("refflag", 1))
            pfunc = int(repc.get("fflag", 1))
        qf = None
        if reec is not None:
            qf = mp.q_functionality(
                int(reec.get("pfflag") or 0),
                int(reec.get("vflag") or 0),
                int(reec.get("qflag") or 0),
                refflag,
            )
            if qf is None:
                reasons.append(
                    "REEC flags (pfflag, vflag, qflag) = "
                    f"({reec.get('pfflag', 0)}, {reec.get('vflag', 0)}, "
                    f"{reec.get('qflag', 0)}) have no OpenIPSL QFunctionality"
                )
        if g in machines:
            reasons.append("generator has a machine too")
        if reasons:
            issues.append(
                Issue(
                    "regca",
                    regc["name"],
                    "; ".join(reasons),
                    "plant replaced by a constant injection",
                )
            )
            bad_plants.add(g)
            continue
        assert reec is not None and qf is not None
        if reec.get("thld") not in (None, 0, 0.0):
            warnings.append(
                f"{kind} {reec['name']!r}: Thld != 0 (gtopt treats it as 0)"
            )
        plants[g] = Plant(regc, reec, kind, repc, qf, pfunc if qf >= 4 else 0)
    for g, (kind, reec) in reecs.items():
        if g not in regcs:
            issues.append(Issue(kind, reec["name"], "REEC without REGC", "dropped"))
            bad_plants.add(g)
    if bad_plants:
        for a in ("regca_array", "reeca_array", "reecb_array", "repca_array"):
            if dyn.get(a):
                dyn[a] = [r for r in dyn[a] if int(r["generator"]) not in bad_plants]
    unmodelled_by_skip |= bad_plants

    svcs = {int(r["generator"]): r for r in _recs(dyn, "csvgn1_array")}

    # -- generators without a model
    policy = str(options.get("unmodeled_generator") or "error")
    injections: dict[int, str] = {}
    slack_buses = {u for u, b in buses.items() if b.get("type") == "slack"}
    for g, gen in gens.items():
        if g in machines or g in infinite or g in plants or g in svcs:
            continue
        if int(gen["bus"]) in slack_buses:
            infinite[g] = str(gen["name"])
            continue
        pol = policy
        if pol == "error":
            if g not in unmodelled_by_skip:
                issues.append(
                    Issue(
                        "generator",
                        str(gen["name"]),
                        "no machine model and unmodeled_generator = error",
                        "constant impedance injection",
                    )
                )
            pol = "constant_impedance"
        injections[g] = pol
    if injections and policy == "error":
        options["unmodeled_generator"] = "constant_impedance"
        aligned.append("options.unmodeled_generator: error -> constant_impedance")
    # one policy for every injection (the engine's option is global)
    if injections:
        pol = str(options.get("unmodeled_generator") or "constant_impedance")
        injections = {g: pol for g in injections}

    # -- loads
    zip_loads = {int(r["demand"]): r for r in _recs(dyn, "zip_load_array")}
    for r in zip_loads.values():
        if any(float(r.get(k) or 0.0) for k in ("pp", "pi", "qp", "qi")):
            warnings.append(
                f"zip_load {r['name']!r}: constant P / I shares -- below 0.7 p.u. "
                "OpenIPSL (PQBRAK) and gtopt (all-Z) differ"
            )
    exp_loads: dict[int, dict[str, Any]] = {}
    for r in _recs(dyn, "exp_load_array"):
        freq = [k for k in ("kpf", "kqf") if float(r.get(k) or 0.0)]
        if freq:
            issues.append(
                Issue(
                    "exp_load",
                    str(r["name"]),
                    f"frequency-dependent exponential load ({', '.join(freq)} != 0; "
                    "OpenIPSL PSAT.VoltageDependent has no frequency term)",
                    "frequency terms dropped (kpf = kqf = 0)",
                )
            )
            for k in ("kpf", "kqf"):
                r.pop(k, None)
        exp_loads[int(r["demand"])] = r
    if exp_loads:
        dyn["exp_load_array"] = list(exp_loads.values())  # the mirrored side-car
        warnings.append(
            f"exp_load ({len(exp_loads)}): PSAT.VoltageDependent keeps P0 (V/V0)^np "
            "at every voltage -- gtopt turns to constant impedance below vlow "
            "(0.7 p.u. by default); the trajectories differ only below it"
        )
    # -- events
    events: list[dict[str, Any]] = []
    keep_events = []
    for ev in sorted(
        [*_recs(dyn, "event_array"), *replay], key=lambda e: float(e["time"])
    ):
        t = str(ev.get("type"))
        reason = ""
        if t in (
            "reference_change",
            "source_voltage",
            "source_frequency",
            "source_phase",
        ):
            reason = f"event type {t} not exported"
        elif t == "generation_reduce":
            reason = "generation_reduce (a PMECH step) not exported"
        elif t in ("line_trip", "line_close") and int(ev["line"]) not in lines:
            reason = f"unknown line {ev['line']}"
        elif t == "line_close" and lines[int(ev["line"])].get("active") is False:
            reason = "closing a branch out of service at t = 0"
        elif t == "generator_trip":
            g = int(ev["generator"])
            if g in infinite and int(gens[g]["bus"]) in slack_buses:
                reason = "tripping the infinite bus"
        if reason:
            issues.append(Issue("event", str(ev.get("name")), reason, "dropped"))
            continue
        events.append(ev)
        if int(ev.get("uid", 0)) < 900000:
            keep_events.append(ev)
    if "event_array" in dyn or replay:
        dyn["event_array"] = [
            *keep_events,
            *[e for e in events if e not in keep_events],
        ]

    dyn["options"] = options
    if issues and not opts.skip_unsupported:
        raise UnsupportedError(issues)
    return ExportPlan(
        case=case,
        dyn=dyn,
        machines=machines,
        exciters=exciters,
        governors=governors,
        stabilisers=stabilisers,
        plants=plants,
        svcs=svcs,
        injections=injections,
        infinite=infinite,
        zip_loads=zip_loads,
        exp_loads=exp_loads,
        events=events,
        issues=issues,
        aligned=aligned,
        warnings=warnings,
    )


# ---------------------------------------------------------------------------
# model building


@dataclass(frozen=True)
class Signal:
    """A ``gtopt_dyn`` trajectory column and its Modelica variable."""

    gtopt: str
    modelica: str
    family: str  # voltage | bus_angle | rotor_angle | speed | power | control
    unit: str
    scale: float = 1.0
    #: compare deviations from t = 0 (the reference angle differs)
    relative: bool = False

    def as_dict(self) -> dict[str, Any]:
        """JSON form."""
        return {
            "gtopt": self.gtopt,
            "modelica": self.modelica,
            "family": self.family,
            "unit": self.unit,
            "scale": self.scale,
            "relative": self.relative,
        }


@dataclass
class ExportResult:
    """The model, its signal map and the plan it came from."""

    model: Model
    signals: list[Signal]
    plan: ExportPlan
    names: NameTable


def branch_current(
    line: dict[str, Any], va: complex, vb: complex
) -> tuple[complex, complex]:
    """Currents into a branch at ``bus_a`` and ``bus_b`` [p.u. system base]
    (MATPOWER pi: tap and shift at ``bus_a``)."""
    z = complex(float(line.get("r", 0.0)), float(line.get("x", 0.0)))
    if abs(z) < MIN_BRANCH_Z:
        z = complex(0.0, MIN_BRANCH_Z)
    ys = 1.0 / z
    b = float(line.get("b") or 0.0)
    tau = float(line.get("tap") or 1.0)
    th = math.radians(float(line.get("shift") or 0.0))
    t = complex(tau * math.cos(th), tau * math.sin(th))
    yff = (ys + 1j * b / 2) / (tau * tau)
    yft = -ys / t.conjugate()
    ytf = -ys / t
    ytt = ys + 1j * b / 2
    return yff * va + yft * vb, ytf * va + ytt * vb


def repc_vref(
    rec: dict[str, Any], v: complex, i_branch: complex, s_base: float, m_base: float
) -> float:
    """The REPC voltage reference the engine solves at initialisation
    (``vref = 0``): ``|V - (Rc + jXc) I|`` (``vcflag = 1``) or
    ``|V| + Kc Q`` (``vcflag = 0``); I and Q on the plant's base."""
    i_mb = i_branch * s_base / m_base
    if int(rec.get("vcflag", 1)):
        zc = complex(float(rec.get("rc", 0.0025)), float(rec.get("xc", 0.0025)))
        return abs(v - zc * i_mb)
    q = (v * i_mb.conjugate()).imag
    return abs(v) + float(rec.get("kc", 0.02)) * q


def _pf_mods(pt: BusPoint, p_mw: float, q_mvar: float) -> dict[str, Value]:
    return {
        "P_0": p_mw * 1e6,
        "Q_0": q_mvar * 1e6,
        "v_0": pt.vm,
        "angle_0": pt.va_rad,
    }


def build_model(plan: ExportPlan, pf: PowerFlow, opts: ExportOptions) -> ExportResult:
    # pylint: disable=too-many-locals,too-many-branches,too-many-statements
    """The OpenIPSL model of *plan* at the operating point *pf*."""
    case = plan.case
    pf.check(case)
    s_base = case.s_base
    model = Model(
        name=ident(opts.model_name or case.name),
        comment=f"gtopt-dynamics case {case.name} (gtopt_stab_openipsl_export)",
    )
    names = NameTable(reserved={"SysData"})
    model.header = [
        "Generated by gtopt_stab_openipsl_export (gtopt-dynamics).",
        f"Case: {case.name}; load flow: {pf.source}.",
        "OpenIPSL (BSD-3) classes are instantiated by name; no equations copied.",
    ]
    for i in plan.issues:
        model.header.append(
            f"UNSUPPORTED {i.kind} {i.element}: {i.reason} -> {i.action}"
        )
    for a in plan.aligned:
        model.header.append(f"ALIGNED {a}")
    model.add(
        Component(
            SYSTEM_BASE,
            "SysData",
            {"S_b": s_base * 1e6, "fn": case.f_base},
            inner=True,
        )
    )
    signals: list[Signal] = []

    buses = {int(b["uid"]): b for b in case.array("net", "bus_array")}
    gens = {int(g["uid"]): g for g in case.array("net", "generator_array")}
    demands = {int(d["uid"]): d for d in case.array("net", "demand_array")}
    lines = {int(x["uid"]): x for x in case.array("net", "line_array")}
    bus_of: dict[int, str] = {}
    for uid, b in buses.items():
        n = names.take(str(b["name"]), "bus")
        bus_of[uid] = n
        pt = pf.buses[uid]
        model.add(Component(BUS, n, {"v_0": pt.vm, "angle_0": pt.va_rad}))
        signals.append(Signal(f"{b['name']}.vm", f"{n}.v", "voltage", "p.u."))
        signals.append(
            Signal(f"{b['name']}.va", f"{n}.angle", "bus_angle", "deg", 180.0 / math.pi)
        )
        g_sh = float(b.get("g_shunt") or 0.0)
        b_sh = float(b.get("b_shunt") or 0.0)
        if g_sh or b_sh:
            sn = names.take(f"{b['name']}_shunt", "shunt")
            model.add(Component(SHUNT, sn, {"G": g_sh / s_base, "B": b_sh / s_base}))
            model.connect(f"{sn}.p", f"{n}.p")

    def pin_of(bus: int) -> str:
        return f"{bus_of[bus]}.p"

    # -- branches (with their switching events)
    trips: dict[int, list[tuple[str, float]]] = {}
    for ev in plan.events:
        if ev["type"] in ("line_trip", "line_close"):
            trips.setdefault(int(ev["line"]), []).append(
                (ev["type"], float(ev["time"]))
            )
    zero_mode = str((case.net.get("options") or {}).get("zero_impedance") or "")
    line_comp: dict[int, str] = {}
    line_pins: dict[int, tuple[str, str]] = {}
    for uid, ln in lines.items():
        if ln.get("active") is False:
            continue
        r, x = float(ln.get("r", 0.0)), float(ln.get("x", 0.0))
        if math.hypot(r, x) < MIN_BRANCH_Z:
            if zero_mode == "open":
                continue
            r, x = 0.0, MIN_BRANCH_Z
        bch = float(ln.get("b") or 0.0)
        tau = float(ln.get("tap") or 1.0)
        shift = float(ln.get("shift") or 0.0)
        n = names.take(str(ln["name"]), "branch")
        line_comp[uid] = n
        sw = trips.get(uid, [])
        t_open = [t for k, t in sw if k == "line_trip"]
        t_close = [t for k, t in sw if k == "line_close"]
        if tau == 1.0 and shift == 0.0:
            mods: dict[str, Value] = {"R": r, "X": x, "G": 0.0, "B": bch / 2}
            if len(t_open) <= 1 and len(t_close) <= (1 if t_open else 0):
                if t_open:
                    mods["t1"] = t_open[0]
                    mods["t2"] = t_close[0] if t_close else math.inf
                    mods["opening"] = 1
                model.add(Component(PWLINE, n, mods))
                line_pins[uid] = (f"{n}.p", f"{n}.n")
                model.connect(pin_of(int(ln["bus_a"])), f"{n}.p")
                model.connect(f"{n}.n", pin_of(int(ln["bus_b"])))
                continue
            model.add(Component(PWLINE, n, mods))
        else:
            model.add(
                Component(
                    TRAFO,
                    n,
                    {
                        "R": r,
                        "X": x,
                        "G": 0.0,
                        "B": bch / (2 * tau * tau),
                        "t1": tau,
                        "ANG1": math.radians(shift),
                    },
                )
            )
            if bch:
                sn = names.take(f"{ln['name']}_b_to", "shunt")
                model.add(Component(SHUNT, sn, {"G": 0.0, "B": bch / 2}))
                model.connect(f"{sn}.p", f"{n}.n")
        line_pins[uid] = (f"{n}.p", f"{n}.n")
        if sw:
            brk = names.take(f"{ln['name']}_breaker", "breaker")
            t_o = min(t_open) if t_open else math.inf
            mods_b: dict[str, Value] = {"enableTrigger": False, "t_o": t_o}
            if t_close:
                mods_b.update(rc_enabled=True, t_rc=min(t_close))
            model.add(Component(BREAKER, brk, mods_b, comment="branch switching"))
            model.connect(pin_of(int(ln["bus_a"])), f"{brk}.s")
            model.connect(f"{brk}.r", f"{n}.p")
        else:
            model.connect(pin_of(int(ln["bus_a"])), f"{n}.p")
        model.connect(f"{n}.n", pin_of(int(ln["bus_b"])))

    # -- generator trips: a breaker between the unit and its bus
    gen_trip = {
        int(ev["generator"]): float(ev["time"])
        for ev in plan.events
        if ev["type"] == "generator_trip"
    }

    def attach(gen: int, pin: str, label: str) -> None:
        bus_pin = pin_of(int(gens[gen]["bus"]))
        if gen in gen_trip:
            brk = names.take(f"{label}_breaker", "breaker")
            model.add(
                Component(
                    BREAKER,
                    brk,
                    {"enableTrigger": False, "t_o": gen_trip[gen]},
                    comment="generator_trip",
                )
            )
            model.connect(pin, f"{brk}.s")
            model.connect(f"{brk}.r", bus_pin)
        else:
            model.connect(pin, bus_pin)

    def const(value: float, label: str) -> str:
        cn = names.take(label, "constant")
        model.add(Component(CONSTANT, cn, {"k": value}))
        return f"{cn}.y"

    # -- machines
    for g, (array, rec) in plan.machines.items():
        gen = gens[g]
        pt = pf.buses[int(gen["bus"])]
        p_mw, q_mvar = pf.gens[g]
        m_b = float(rec.get("mbase") or s_base)
        n = names.take(str(rec["name"]), "machine")
        if array == "gencls_array":
            h = 0.0 if rec.get("infinite_inertia") else float(rec.get("h", 0.0))
            mods = {
                "M_b": m_b * 1e6,
                "H": h * m_b / s_base,
                "D": float(rec.get("d") or 0.0) * m_b / s_base,
                "R_a": float(rec.get("ra") or 0.0),
                "X_d": float(rec.get("xdp", 0.0)),
                **_pf_mods(pt, p_mw, q_mvar),
            }
            model.add(Component(mp.GENCLS_CLS, n, mods))
            speed = f"{n}.omega"
        else:
            mm = mp.MACHINES[array]
            mods = {p.oipsl: p.value(rec) for p in mm.params}
            if array in ("genrou_array", "genroe_array"):
                mods["Xpp"] = mods["Xppd"]
            mods["M_b"] = m_b * 1e6
            mods.update(_pf_mods(pt, p_mw, q_mvar))
            model.add(Component(mm.cls, n, mods))
            speed = f"{n}.w"
        exc = plan.exciters.get(g)
        series = exc is not None and mp.EXCITERS[exc[0]].in_series
        if not series:
            attach(g, f"{n}.p", str(gen["name"]))
        gname = str(gen["name"])
        signals += [
            Signal(f"{gname}.delta", f"{n}.delta", "rotor_angle", "rad", relative=True),
            Signal(f"{gname}.dw", speed, "speed", "p.u."),
            Signal(
                f"{gname}.pe", f"{n}.P", "power", "p.u. (machine base)", s_base / m_b
            ),
            Signal(
                f"{gname}.qe", f"{n}.Q", "power", "p.u. (machine base)", s_base / m_b
            ),
        ]
        if array == "gencls_array":
            continue
        out_of = {
            "ETERM": f"{n}.ETERM",
            "XADIFD": f"{n}.XADIFD",
            "EFD0": f"{n}.EFD0",
            "SPEED": f"{n}.SPEED",
            "PELEC": f"{n}.PELEC",
            "PMECH0": f"{n}.PMECH0",
        }
        # stabiliser
        pss_out = None
        if g in plan.stabilisers:
            array_s, srec = plan.stabilisers[g]
            cm = mp.STABILISERS[array_s]
            sn = names.take(str(srec["name"]), "pss")
            cls = cm.class_for(srec)
            mods_s = cm.modifiers(srec)
            if cls.endswith("PSS2B"):
                mods_s.update({p.oipsl: p.value(srec) for p in mp.PSS2B_EXTRA})
            model.add(Component(cls, sn, mods_s))
            for inp, src in cm.inputs(srec).items():
                model.connect(
                    _wire_src(src, out_of, None, const, sn, inp), f"{sn}.{inp}"
                )
            pss_out = f"{sn}.VOTHSG"
            signals.append(Signal(f"{srec['name']}.vs", pss_out, "control", "p.u."))
        # exciter
        if exc is not None:
            array_e, erec = exc
            cm = mp.EXCITERS[array_e]
            en = names.take(str(erec["name"]), "exciter")
            model.add(Component(cm.class_for(erec), en, cm.modifiers(erec)))
            for inp, src in cm.inputs(erec).items():
                model.connect(
                    _wire_src(src, out_of, pss_out, const, en, inp), f"{en}.{inp}"
                )
            model.connect(f"{en}.EFD", f"{n}.EFD")
            if series:
                model.connect(f"{n}.p", f"{en}.Gen_terminal")
                attach(g, f"{en}.Bus", gname)
            signals.append(
                Signal(f"{erec['name']}.efd", f"{en}.EFD", "control", "p.u.")
            )
        else:
            model.connect(f"{n}.EFD0", f"{n}.EFD")
        # governor
        if g in plan.governors:
            array_g, grec = plan.governors[g]
            cm = mp.GOVERNORS[array_g]
            gn = names.take(str(grec["name"]), "governor")
            mods_g = cm.modifiers(grec)
            if array_g == "ieeeg1_array":
                mods_g = {"P0": p_mw / m_b, **mods_g}
            model.add(Component(cm.class_for(grec), gn, mods_g))
            for inp, src in cm.inputs(grec).items():
                model.connect(
                    _wire_src(src, out_of, None, const, gn, inp), f"{gn}.{inp}"
                )
            model.connect(f"{gn}.{cm.output}", f"{n}.PMECH")
            signals.append(
                Signal(f"{grec['name']}.pm", f"{gn}.{cm.output}", "control", "p.u.")
            )
        else:
            model.connect(f"{n}.PMECH0", f"{n}.PMECH")

    # -- infinite buses
    for g, label in plan.infinite.items():
        gen = gens[g]
        pt = pf.buses[int(gen["bus"])]
        p_mw, q_mvar = pf.gens[g]
        n = names.take(label, "infinite bus")
        model.add(Component(mp.INFINITE_BUS_CLS, n, _pf_mods(pt, p_mw, q_mvar)))
        attach(g, f"{n}.p", str(gen["name"]))

    # -- converter plants
    for g, plant in plan.plants.items():
        gen = gens[g]
        pt = pf.buses[int(gen["bus"])]
        p_mw, q_mvar = pf.gens[g]
        m_b = float(plant.regc.get("mbase") or s_base)
        n = names.take(str(gen["name"]), "converter plant")
        container = mp.REN + ("Wind" if plant.reec_kind == "reeca" else "PV")
        comp = Component(
            container,
            n,
            {
                "M_b": m_b * 1e6,
                **_pf_mods(pt, p_mw, q_mvar),
                "QFunctionality": plant.qfunc,
                "PFunctionality": plant.pfunc,
            },
        )
        regc = Component(
            mp.REN + "InverterInterface.REGCA1",
            "RenewableGenerator",
            {p.oipsl: p.value(plant.regc) for p in mp.REGCA_PARAMS},
            redeclare=True,
        )
        assert plant.reec is not None
        rp = mp.REECA_PARAMS if plant.reec_kind == "reeca" else mp.REECB_PARAMS
        reec = Component(
            mp.REN
            + "ElectricalController."
            + ("REECA1" if plant.reec_kind == "reeca" else "REECB1"),
            "RenewableController",
            {p.oipsl: p.value(plant.reec) for p in rp},
            redeclare=True,
        )
        comp.sub = {"RenewableGenerator": regc, "RenewableController": reec}
        if plant.reec_kind == "reeca":
            # OpenIPSL Wind needs a drive train; REECA with pflag = 0 does
            # not use its speed (the OpenIPSL REECA1 tests' setup)
            comp.mods.update(TOscillation=0, W0=0.0)
            comp.sub["DriveTrain"] = Component(
                mp.REN + "WindDriveTrain.WTDTA1", "DriveTrain", redeclare=True
            )
        if plant.repc is not None:
            rec = plant.repc
            mods_p = {p.oipsl: p.value(rec) for p in mp.REPCA_PARAMS}
            line = lines[int(rec["line"])]
            end = int(rec.get("line_end") or 0) or int(line["bus_a"])
            busr = int(rec.get("busr") or 0) or int(gen["bus"])
            va = pf.buses[int(line["bus_a"])].phasor
            vb = pf.buses[int(line["bus_b"])].phasor
            ia, ib = branch_current(line, va, vb)
            # the measured current flows from the end bus into the line
            i_meas = ia if end == int(line["bus_a"]) else ib
            vref = float(rec.get("vref") or 0.0)
            if vref == 0.0:
                vref = repc_vref(rec, pf.buses[busr].phasor, i_meas, s_base, m_b)
            mods_p["Vref"] = vref
            comp.sub["PlantController"] = Component(
                mp.REN + "PlantController.REPCA1",
                "PlantController",
                mods_p,
                redeclare=True,
            )
            # sensors: branch current at the measured end, regulated voltage
            cs = names.take("pwCurrent", "sensor")
            vs = names.take("pwVoltage", "sensor")
            model.add(Component(PWCURRENT, cs))
            model.add(Component(PWVOLTAGE, vs))
            model.connect(f"{vs}.p", pin_of(busr))
            model.connect(f"{n}.regulate_vr", f"{vs}.vr")
            model.connect(f"{n}.regulate_vi", f"{vs}.vi")
            model.connect(f"{n}.branch_ir", f"{cs}.ir")
            model.connect(f"{n}.branch_ii", f"{cs}.ii")
            model.connect(f"{n}.FREQ", const(case.f_base, f"{gen['name']}_freq"))
            # re-route the measured line end through the sensor
            lu = int(rec["line"])
            if lu in line_pins:
                pin = line_pins[lu][0 if end == int(line["bus_a"]) else 1]
                old = pin_of(end)
                model.connections = [
                    (a, b) for a, b in model.connections if {a, b} != {old, pin}
                ]
                model.connect(pin_of(end), f"{cs}.p")
                model.connect(f"{cs}.n", pin)
        model.add(comp)
        attach(g, f"{n}.pwPin", str(gen["name"]))

    # -- static var compensators
    for g, rec in plan.svcs.items():
        gen = gens[g]
        pt = pf.buses[int(gen["bus"])]
        p_mw, q_mvar = pf.gens[g]
        n = names.take(str(rec["name"]), "svc")
        mods = {
            **_pf_mods(pt, p_mw, q_mvar),
            "K": float(rec.get("k", 1.0)),
            "T1": float(rec.get("t1", 0.0)),
            "T2": float(rec.get("t2", 0.0)),
            "T3": float(rec.get("t3", 0.0)),
            "T4": float(rec.get("t4", 0.0)),
            "T5": float(rec.get("t5", 0.01)),
            "RMIN": float(rec.get("rmin", 0.0)) * 1e6,
            "VMAX": float(rec.get("vmax", 1.0)),
            "VMIN": float(rec.get("vmin", 0.0)),
            "CBASE": float(rec.get("cbase", 0.0)) * 1e6,
            "MBASE": float(rec.get("mbase") or s_base) * 1e6,
        }
        model.add(Component(CSVGN1, n, mods))
        bus_n = bus_of[int(gen["bus"])]
        vexp = names.take(f"{rec['name']}_v", "expression")
        model.add(Component(REALEXPR, vexp, {"y": Raw(f"{bus_n}.v")}))
        model.connect(f"{vexp}.y", f"{n}.V")
        model.connect(const(0.0, f"{rec['name']}_vothsg"), f"{n}.VOTHSG")
        attach(g, f"{n}.p", str(gen["name"]))

    # -- unmodelled generators: negative loads at the load-flow injection
    for g, pol in plan.injections.items():
        gen = gens[g]
        pt = pf.buses[int(gen["bus"])]
        p_mw, q_mvar = pf.gens[g]
        ai, bz = INJECTION_SHARES[pol]
        n = names.take(f"{gen['name']}_injection", "injection")
        model.add(
            Component(
                LOAD,
                n,
                {
                    **_pf_mods(pt, -p_mw, -q_mvar),
                    "a": complex(ai, ai),
                    "b": complex(bz, bz),
                },
                comment=f"generator {gen['name']} without machine: {pol} injection",
            )
        )
        attach(g, f"{n}.p", f"{gen['name']}_injection")

    # -- loads (with their shedding events)
    shed: dict[int, list[tuple[float, float, float]]] = {}  # (t, frac, t_rc)
    for ev in plan.events:
        if ev["type"] == "load_shed":
            shed.setdefault(int(ev["demand"]), []).append(
                (float(ev["time"]), float(ev.get("fraction") or 1.0), math.inf)
            )
        elif ev["type"] == "load_reconnect":
            parts = shed.get(int(ev["demand"]), [])
            shed[int(ev["demand"])] = [
                (t, f, min(rc, float(ev["time"])) if rc == math.inf else rc)
                for t, f, rc in parts
            ]
    for d, dem in demands.items():
        pt = pf.buses[int(dem["bus"])]
        zr = plan.zip_loads.get(d)
        if zr is None:
            ia_, zb_ = complex(0.0, 0.0), complex(1.0, 1.0)
        else:
            ia_ = complex(float(zr.get("pi") or 0.0), float(zr.get("qi") or 0.0))
            zb_ = complex(float(zr.get("pz") or 0.0), float(zr.get("qz") or 0.0))
        p, q = float(dem.get("p", 0.0)), float(dem.get("q", 0.0))
        parts = shed.get(d, [])
        rest = 1.0 - sum(f for _, f, _ in parts)
        n = names.take(str(dem["name"]), "load")
        er = plan.exp_loads.get(d)
        load_cls = LOAD if er is None else VOLT_LOAD
        shares: dict[str, Value] = (
            {"a": ia_, "b": zb_}
            if er is None
            else {
                "alphap": float(er.get("np") or 0.0),
                "alphaq": float(er.get("nq") or 0.0),
            }
        )
        model.add(
            Component(load_cls, n, {**_pf_mods(pt, p * rest, q * rest), **shares})
        )
        model.connect(f"{n}.p", pin_of(int(dem["bus"])))
        for k, (t, f, t_rc) in enumerate(parts):
            pn = names.take(f"{dem['name']}_shed{k + 1}", "load")
            bn = names.take(f"{dem['name']}_shed{k + 1}_breaker", "breaker")
            model.add(
                Component(
                    load_cls,
                    pn,
                    {**_pf_mods(pt, p * f, q * f), **shares},
                    comment="load_shed part",
                )
            )
            mods_b = {"enableTrigger": False, "t_o": t}
            if t_rc < math.inf:
                mods_b.update(rc_enabled=True, t_rc=t_rc)
            model.add(Component(BREAKER, bn, mods_b))
            model.connect(f"{pn}.p", f"{bn}.r")
            model.connect(f"{bn}.s", pin_of(int(dem["bus"])))

    # -- faults and load steps
    open_faults: dict[int, str] = {}
    for ev in plan.events:
        t = ev["type"]
        if t in ("bus_fault", "load_step"):
            if ev.get("r") is not None or ev.get("x") is not None:
                z = complex(float(ev.get("r") or 0.0), float(ev.get("x") or 0.0))
            else:
                y = complex(float(ev.get("g") or 0.0), float(ev.get("b") or 0.0))
                z = 1.0 / y if abs(y) > 0 else complex(MODELICA_EPS, MODELICA_EPS)
            n = names.take(str(ev.get("name") or f"fault{ev.get('uid')}"), "event")
            model.add(
                Component(
                    FAULT,
                    n,
                    {"R": z.real, "X": z.imag, "t1": float(ev["time"]), "t2": math.inf},
                    comment=t,
                )
            )
            model.connect(f"{n}.p", pin_of(int(ev["bus"])))
            if t == "bus_fault":
                open_faults[int(ev["bus"])] = n
        elif t == "clear_fault":
            bus = int(ev["bus"])
            if bus in open_faults:
                model.components[open_faults.pop(bus)].mods["t2"] = float(ev["time"])

    dt = opts.t_end / opts.intervals if opts.intervals else 0.005
    model.experiment = {
        "StartTime": 0.0,
        "StopTime": opts.t_end,
        "Interval": dt,
        "Tolerance": opts.tolerance,
    }
    return ExportResult(model=model, signals=signals, plan=plan, names=names)


def _wire_src(
    src: str,
    out_of: dict[str, str],
    pss_out: str | None,
    const: Callable[[float, str], str],
    comp: str,
    inp: str,
) -> str:
    """The connector driving input *inp* of *comp* (see ``mp.Wiring``)."""
    if src == "pss":
        return pss_out if pss_out else const(0.0, f"{comp}_{inp}")
    if src.startswith("const:"):
        v = src.removeprefix("const:")
        val = math.inf if v == "inf" else -math.inf if v == "-inf" else float(v)
        return const(val, f"{comp}_{inp}")
    if src.startswith("sig:"):
        return out_of[mp.PSS_SIGNALS[int(src.removeprefix("sig:"))]]
    return out_of[src]


def mapping_table() -> str:
    """The mapping tables as Markdown (``docs/openipsl-coverage.md``)."""
    out = [
        "| side-car | OpenIPSL | parámetros (OpenIPSL ← side-car) | entradas |",
        "|---|---|---|---|",
    ]

    def row(array: str, cls: str, params: Iterable[mp.P], inputs: str) -> None:
        ps = ", ".join(
            f"`{p.oipsl}`←" + (f"`{p.src}`" if p.const is None else f"{p.const}")
            for p in params
        )
        out.append(
            f"| `{array}` | `{cls.removeprefix('OpenIPSL.Electrical.')}` | "
            f"{ps} | {inputs} |"
        )

    for mm in mp.MACHINES.values():
        row(mm.array, mm.cls, mm.params, "PMECH, EFD")
    for table in (mp.EXCITERS, mp.GOVERNORS, mp.STABILISERS):
        for cm in table.values():
            wiring = cm.inputs({})
            row(
                cm.array,
                cm.cls,
                cm.params,
                ", ".join(f"{k}←{v}" for k, v in wiring.items()),
            )
    row("regca_array", mp.REN + "InverterInterface.REGCA1", mp.REGCA_PARAMS, "")
    row("reeca_array", mp.REN + "ElectricalController.REECA1", mp.REECA_PARAMS, "")
    row("reecb_array", mp.REN + "ElectricalController.REECB1", mp.REECB_PARAMS, "")
    row(
        "repca_array",
        mp.REN + "PlantController.REPCA1",
        mp.REPCA_PARAMS,
        "FREQ←fn, branch_ir/ii←PwCurrent, regulate_vr/vi←PwVoltage",
    )
    out.append(
        "| `zip_load_array` | `Loads.PSSE.Load` | `a`←(`pi`, `qi`), `b`←(`pz`, `qz`), "
        "P_0/Q_0/v_0/angle_0←flujo | |"
    )
    out.append(
        "| `exp_load_array` | `Loads.PSAT.VoltageDependent` | `alphap`←`np`, "
        "`alphaq`←`nq`, P_0/Q_0/v_0/angle_0←flujo (`kpf`/`kqf` no soportados) | |"
    )
    out.append("")
    out.append("| sin equivalente | motivo |")
    out.append("|---|---|")
    for k, v in mp.UNSUPPORTED_ARRAYS.items():
        out.append(f"| `{k}` | {v} |")
    return "\n".join(out) + "\n"
