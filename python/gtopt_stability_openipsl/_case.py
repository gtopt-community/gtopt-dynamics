# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""A stability case as the exporter reads it: network, dyn, load flow.

One network file and one dyn file are read as JSON (what the engine's
``load_network_case`` / ``load_dynamic_system`` read); several files of
one kind are merged with gtopt's one rule (``gtopt --dump-case``, through
:mod:`gtopt_shared.merge_by_uid`), never re-implemented here.  The
``network`` member of a dyn file names its network relative to that file.

The load flow (start values of every OpenIPSL component) comes from the
engine: ``gtopt_dyn --report FILE.json`` writes the AC operating point
(bus |V| and angle, generator P and Q).  A case that gives ``vm`` /
``va_deg`` for every bus and ``qgen`` for every generator can be exported
without it (``PowerFlow.from_case``).
"""

from __future__ import annotations

import json
import math
from collections.abc import Sequence
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any


class CaseError(ValueError):
    """The case files cannot be read or do not fit together."""


def _read_json(path: Path) -> dict[str, Any]:
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        raise CaseError(f"{path}: {exc}") from exc
    if not isinstance(data, dict):
        raise CaseError(f"{path}: not a JSON object")
    return data


def _absolute_refs(doc: dict[str, Any], base: Path) -> dict[str, Any]:
    """A dyn document with ``network`` / ``protection_files`` absolute."""
    out = dict(doc)
    if isinstance(out.get("network"), str):
        out["network"] = str((base / out["network"]).resolve())
    if isinstance(out.get("protection_files"), list):
        out["protection_files"] = [
            str((base / p).resolve()) for p in out["protection_files"]
        ]
    return out


def merge_documents(docs: Sequence[tuple[str, dict[str, Any]]]) -> dict[str, Any]:
    """One document, or the gtopt merge of several (``gtopt --dump-case``)."""
    if len(docs) == 1:
        return docs[0][1]
    from gtopt_shared.merge_by_uid import merge_documents as _merge  # pylint: disable=import-outside-toplevel

    rep = _merge(list(docs))
    if not rep.ok:
        msgs = "; ".join(str(i.get("message", i)) for i in rep.issues)
        raise CaseError(f"case files do not merge: {msgs}")
    return dict(rep.merged)


@dataclass
class Case:
    """The merged network and dyn documents of one case."""

    net: dict[str, Any]
    dyn: dict[str, Any]
    net_files: list[Path] = field(default_factory=list)
    dyn_files: list[Path] = field(default_factory=list)
    # names of the generators taken out (``without_out_of_service``)
    out_of_service: list[str] = field(default_factory=list)

    @property
    def name(self) -> str:
        """The case name (``options.name``, else the first dyn file stem)."""
        opt = self.net.get("options") or {}
        if opt.get("name"):
            return str(opt["name"])
        if self.dyn_files:
            return self.dyn_files[0].name.removesuffix(".json").removesuffix(".dyn")
        return "case"

    @property
    def s_base(self) -> float:
        """System base [MVA] (default 100)."""
        return float((self.net.get("options") or {}).get("s_base") or 100.0)

    @property
    def f_base(self) -> float:
        """Nominal frequency [Hz] (default 50)."""
        return float((self.net.get("options") or {}).get("f_base") or 50.0)

    def array(self, doc: str, name: str) -> list[dict[str, Any]]:
        """``net`` / ``dyn`` array *name* (empty when absent)."""
        src = self.net if doc == "net" else self.dyn
        v = src.get(name) or []
        return list(v) if isinstance(v, list) else []


# dyn record members that name the generator a model belongs to
GENERATOR_REFS = (
    "generator",
    "generator_a",
    "generator_b",
    "generator_r",
    "generator_i",
)


def is_out_of_service(gen: dict[str, Any]) -> bool:
    """``active = false``: the engine's ``out_of_service``
    (``include/gtopt_stability/out_of_service.hpp``); unset is in service."""
    return gen.get("active") is False


def without_out_of_service(case: Case) -> tuple[Case, list[str]]:
    """*case* with every generator out of service removed, and what was done.

    The engine's rule (``out_of_service.hpp``): an out-of-service unit is off
    the load flow and its machine tripped at t = 0, so it gives no machine,
    no controller and no event.  Removed here: the generator, every dyn
    record that names it (``GENERATOR_REFS``) and its ``generator_trip`` /
    ``generation_reduce`` events; a ``pv`` / ``slack`` bus no remaining unit
    holds (``v_set``) becomes ``pq``, as ``apply_out_of_service`` does.
    The case itself is not changed (a copy when any unit is out)."""
    out = {
        int(g["uid"]): str(g.get("name", g["uid"]))
        for g in case.array("net", "generator_array")
        if is_out_of_service(g)
    }
    if not out:
        return case, []
    net = dict(case.net)
    gens = [g for g in case.array("net", "generator_array") if int(g["uid"]) not in out]
    net["generator_array"] = gens
    held = {int(g["bus"]) for g in gens if g.get("v_set") is not None}
    buses = []
    for b in case.array("net", "bus_array"):
        if b.get("type") in ("pv", "slack") and int(b["uid"]) not in held:
            b = {**b, "type": "pq"}
        buses.append(b)
    net["bus_array"] = buses
    dyn = dict(case.dyn)
    dropped = 0
    for key, val in case.dyn.items():
        if not isinstance(val, list):
            continue
        kept = [
            r
            for r in val
            if not (
                isinstance(r, dict)
                and any(
                    isinstance(r.get(k), int) and r[k] in out for k in GENERATOR_REFS
                )
            )
        ]
        if len(kept) != len(val):
            dropped += len(val) - len(kept)
            dyn[key] = kept
    names = sorted(out.values())
    notes = [
        f"generators out of service (active = false) removed: {', '.join(names)} "
        f"({dropped} dyn records naming them dropped)"
    ]
    return (
        Case(
            net=net,
            dyn=dyn,
            net_files=list(case.net_files),
            dyn_files=list(case.dyn_files),
            out_of_service=[*case.out_of_service, *names],
        ),
        notes,
    )


def load_case(dyn_files: Sequence[Path], net_files: Sequence[Path] = ()) -> Case:
    """Read a case: *dyn_files* and *net_files* (default: the dyn's
    ``network`` member)."""
    if not dyn_files:
        raise CaseError("no dyn file")
    dyns = [
        (p.name, _absolute_refs(_read_json(p), p.resolve().parent)) for p in dyn_files
    ]
    dyn = merge_documents(dyns)
    nets = list(net_files)
    if not nets:
        ref = dyn.get("network")
        if not ref:
            if dyn.get("planning"):
                raise CaseError(
                    "the dyn side-car names a gtopt planning, not a stability "
                    "network: pass the network case (--case) explicitly"
                )
            raise CaseError("the dyn side-car names no network: pass --case")
        nets = [Path(ref)]
    net = merge_documents([(p.name, _read_json(p)) for p in nets])
    return Case(net=net, dyn=dyn, net_files=list(nets), dyn_files=list(dyn_files))


@dataclass(frozen=True)
class BusPoint:
    """Load-flow voltage of a bus."""

    vm: float  # [p.u.]
    va_rad: float  # [rad]

    @property
    def phasor(self) -> complex:
        """The voltage phasor [p.u.]."""
        return complex(self.vm * math.cos(self.va_rad), self.vm * math.sin(self.va_rad))


@dataclass(frozen=True)
class PowerFlow:
    """The operating point the OpenIPSL start values come from."""

    buses: dict[int, BusPoint]  # bus uid -> point
    gens: dict[int, tuple[float, float]]  # generator uid -> (P [MW], Q [Mvar])
    source: str = ""

    @staticmethod
    def from_report(path: Path) -> PowerFlow:
        """The operating point of a ``gtopt_dyn --report`` file."""
        doc = _read_json(path)
        if "buses" not in doc or "generators" not in doc:
            raise CaseError(f"{path}: not a gtopt_dyn --report file (no buses)")
        buses = {
            int(b["uid"]): BusPoint(float(b["vm"]), math.radians(float(b["va_deg"])))
            for b in doc["buses"]
        }
        gens = {
            int(g["uid"]): (float(g["p_mw"]), float(g["q_mvar"]))
            for g in doc["generators"]
        }
        return PowerFlow(buses=buses, gens=gens, source=str(path))

    @staticmethod
    def from_case(case: Case) -> PowerFlow:
        """The operating point the network case itself gives (``vm`` /
        ``va_deg`` on every bus, ``qgen`` on every generator)."""
        buses: dict[int, BusPoint] = {}
        for b in case.array("net", "bus_array"):
            if b.get("vm") is None or b.get("va_deg") is None:
                raise CaseError(
                    f"bus {b.get('name')!r} has no vm / va_deg: give the load "
                    "flow (--pf: a gtopt_dyn --report file)"
                )
            buses[int(b["uid"])] = BusPoint(
                float(b["vm"]), math.radians(float(b["va_deg"]))
            )
        gens: dict[int, tuple[float, float]] = {}
        for g in case.array("net", "generator_array"):
            if g.get("qgen") is None:
                raise CaseError(
                    f"generator {g.get('name')!r} has no qgen: give the load "
                    "flow (--pf: a gtopt_dyn --report file)"
                )
            gens[int(g["uid"])] = (float(g.get("pgen", 0.0)), float(g["qgen"]))
        return PowerFlow(buses=buses, gens=gens, source="case operating point")

    def check(self, case: Case) -> None:
        """Every bus and generator of *case* has a point."""
        miss_b = [
            str(b.get("name"))
            for b in case.array("net", "bus_array")
            if int(b["uid"]) not in self.buses
        ]
        miss_g = [
            str(g.get("name"))
            for g in case.array("net", "generator_array")
            if int(g["uid"]) not in self.gens
        ]
        if miss_b or miss_g:
            raise CaseError(
                f"load flow {self.source}: missing buses {miss_b} / generators "
                f"{miss_g} (is it the report of this case?)"
            )
