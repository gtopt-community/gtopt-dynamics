# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Structural (semantic) comparison of an exported model with a
hand-written one.

The hand-written model is flattened by :mod:`._moparse` into a
*snapshot* (JSON: components with explicit and effective parameter
values, connections); the class defaults of the OpenIPSL classes the
exporter uses are a second snapshot.  Both are made where an OpenIPSL
tree is available (``tools/openipsl_flat_snapshots.py``) and committed,
so the comparison runs without one.

Compared: each component's class (up to declared equivalences) and the
effective value of every parameter either side sets; the electrical
connection sets (a ``PwLine`` is symmetric); the driver of every signal
input (a constant by its value).  Load-flow start values are compared
with a looser tolerance (they come from two load-flow solutions) and
the start values of buses are not compared (OpenIPSL only uses them as
initial guesses).
"""

# pylint: disable=too-many-return-statements  # value conversion by type
from __future__ import annotations

import contextlib
import math
from collections.abc import Iterable, Mapping
from dataclasses import dataclass
from typing import Any

from gtopt_stability_openipsl._mo import (
    MODELICA_INF,
    Model,
    flatten_components,
    norm_value,
    semantics_of,
)
from gtopt_stability_openipsl._moparse import (
    CONSTANTS,
    EvalError,
    FlatModel,
    Library,
    Mod,
    evaluate,
)

#: Load-flow start values: parameter -> absolute tolerance.
PF_PARAMS = {
    "P_0": 1e3,  # [W]
    "Q_0": 1e3,  # [var]
    "v_0": 1e-5,  # [p.u.]
    "angle_0": 1e-5,  # [rad]
    "P0": 1e-5,  # IEEEG1 [p.u.]
    "Vref": 1e-5,  # REPCA1 [p.u.]
}

#: Classes the comparison treats as the same (hand -> exporter).
CLASS_EQUIVALENT = {
    "OpenIPSL.Electrical.Loads.PSSE.Load_variation": (
        "OpenIPSL.Electrical.Loads.PSSE.Load"
    ),
}

#: Classes whose components are compared only through the signals they
#: drive (sources) or not at all.
_SKIP_CLASSES = (
    "Modelica.Blocks.Sources.Constant",
    "Modelica.Blocks.Sources.RealExpression",
)

#: Parameters never compared (display / documentation switches).
_SKIP_PARAMS = frozenset(
    {
        "displayPF",
        "enabledisplayPF",
        "enableS_b",
        "enableV_b",
        "enablefn",
        "enablev_0",
        "enableangle_0",
        "enableP_0",
        "enableQ_0",
        "V_b",
    }
)


# ---------------------------------------------------------------------------
# JSON snapshots


def to_json_value(v: Any) -> Any:
    """A parameter value as JSON (complex, ±inf, lists)."""
    if isinstance(v, bool):
        return v
    if isinstance(v, complex):
        return {"re": to_json_value(v.real), "im": to_json_value(v.imag)}
    if isinstance(v, (int, float)):
        f = float(v)
        if math.isinf(f) or abs(f) >= MODELICA_INF:
            return "inf" if f > 0 else "-inf"
        return v
    if isinstance(v, list):
        return [to_json_value(x) for x in v]
    if isinstance(v, str):
        return {"str": v}
    return {"repr": repr(v)}


def from_json_value(v: Any) -> Any:
    """Inverse of :func:`to_json_value`."""
    if v == "inf":
        return math.inf
    if v == "-inf":
        return -math.inf
    if isinstance(v, dict):
        if "re" in v:
            return complex(from_json_value(v["re"]), from_json_value(v["im"]))
        if "str" in v:
            return v["str"]
        return v.get("repr")
    if isinstance(v, list):
        return [from_json_value(x) for x in v]
    return v


def snapshot(fm: FlatModel) -> dict[str, Any]:
    """The JSON snapshot of a flattened model."""
    return {
        "model": fm.name,
        "components": {
            path: {
                "cls": c.cls,
                "explicit": {k: to_json_value(v) for k, v in c.explicit.items()},
                "effective": {k: to_json_value(v) for k, v in c.effective.items()},
            }
            for path, c in fm.components.items()
        },
        "connections": [list(c) for c in fm.connections],
    }


_SYS_DATA = {"SysData.S_b": 100e6, "SysData.fn": 50.0}


def _default_value(
    name: str, pmods: Mapping[str, Mod], vals: dict[str, Any], depth: int = 0
) -> Any:
    """The value of class parameter *name* from its default expression
    (other parameters, constants and SysData only)."""
    if name in CONSTANTS:
        return CONSTANTS[name]
    if name.startswith("C.") and name[2:] in CONSTANTS:
        return CONSTANTS[name[2:]]
    if name in _SYS_DATA:
        return _SYS_DATA[name]
    if name in vals:
        return vals[name]
    m = pmods.get(name)
    if m is None or m.value is None or depth > 40:
        raise EvalError(name)
    return evaluate(m.value, lambda n: _default_value(n, pmods, vals, depth + 1))


def class_defaults(lib: Library, classes: Iterable[str]) -> dict[str, dict[str, Any]]:
    """The defaults of *classes* that evaluate to constants (JSON)."""
    out: dict[str, dict[str, Any]] = {}
    for cls in sorted(set(classes)):
        pmods, _ = lib.class_parameters(cls)
        vals: dict[str, Any] = {}
        for k, m in pmods.items():
            if m.value is None:
                continue
            with contextlib.suppress(EvalError, RecursionError):
                vals[k] = _default_value(k, pmods, vals)
        out[cls] = {k: to_json_value(v) for k, v in vals.items()}
    return out


# ---------------------------------------------------------------------------
# comparison


@dataclass(frozen=True)
class Diff:
    """One difference."""

    kind: str  # class | param | pf | missing | extra | pins | driver | unverified
    path: str
    detail: str

    def __str__(self) -> str:
        return f"{self.kind} {self.path}: {self.detail}"


def _close(a: Any, b: Any, atol: float, rtol: float = 1e-9) -> bool:
    a, b = norm_value(a), norm_value(b)
    if isinstance(a, complex) or isinstance(b, complex):
        a, b = complex(a), complex(b)
        return _close(a.real, b.real, atol, rtol) and _close(a.imag, b.imag, atol, rtol)
    if isinstance(a, float) and isinstance(b, float):
        if math.isinf(a) or math.isinf(b):
            return a == b
        return abs(a - b) <= atol + rtol * max(abs(a), abs(b))
    return bool(a == b)


def _pin_key(pin: str, symmetric: set[str]) -> str:
    comp, _, conn = pin.rpartition(".")
    if comp in symmetric and conn in ("p", "n"):
        return f"{comp}.*"
    return pin


def compare(
    exported: Model,
    snap: Mapping[str, Any],
    defaults: Mapping[str, Mapping[str, Any]],
    *,
    ignore: Iterable[tuple[str, str]] = (),
) -> list[Diff]:
    # pylint: disable=too-many-locals,too-many-branches,too-many-statements
    """Differences between *exported* and the hand-written *snap*.

    *ignore*: ``(component path, parameter)`` pairs (``"*"`` for any
    component) declared equivalent by the caller (each with its reason).
    """
    ign = set(ignore)
    diffs: list[Diff] = []
    e_comps = flatten_components(exported.components)
    h_comps = {
        p: (c["cls"], {k: from_json_value(v) for k, v in c["explicit"].items()})
        for p, c in snap["components"].items()
    }
    h_eff = {
        p: {k: from_json_value(v) for k, v in c["effective"].items()}
        for p, c in snap["components"].items()
    }

    def default(cls: str, p: str) -> Any:
        d = defaults.get(cls, {})
        return from_json_value(d[p]) if p in d else None

    def skipped(cls: str) -> bool:
        return cls.startswith(_SKIP_CLASSES)

    for path, (hcls, hmods) in h_comps.items():
        if skipped(hcls):
            continue
        if path not in e_comps:
            diffs.append(Diff("missing", path, f"{hcls} not exported"))
            continue
        ecls, emods = e_comps[path]
        if CLASS_EQUIVALENT.get(hcls, hcls) != ecls:
            diffs.append(Diff("class", path, f"hand {hcls} vs exported {ecls}"))
            continue
        if hcls.endswith("Load_variation") and float(hmods.get("d_P", 0.0) or 0.0):
            diffs.append(Diff("class", path, "Load_variation with d_P != 0"))
        bus = ecls == "OpenIPSL.Electrical.Buses.Bus"
        for p in sorted(set(emods) | set(hmods)):
            if p in _SKIP_PARAMS or (path, p) in ign or ("*", p) in ign:
                continue
            if bus and p in ("v_0", "angle_0"):
                continue
            if hcls.endswith("Load_variation") and p in ("d_P", "d_t", "t1"):
                continue
            ev = emods[p] if p in emods else default(ecls, p)
            hv = h_eff[path].get(p, hmods.get(p, default(hcls, p)))
            if ev is None or hv is None:
                diffs.append(
                    Diff("unverified", f"{path}.{p}", f"exported {ev!r} / hand {hv!r}")
                )
                continue
            if p in PF_PARAMS:
                if not _close(ev, hv, PF_PARAMS[p], 1e-6):
                    diffs.append(
                        Diff("pf", f"{path}.{p}", f"exported {ev!r} vs hand {hv!r}")
                    )
            elif not _close(ev, hv, 1e-12):
                diffs.append(
                    Diff("param", f"{path}.{p}", f"exported {ev!r} vs hand {hv!r}")
                )
    for path, (ecls, _) in e_comps.items():
        if skipped(ecls) or path in h_comps:
            continue
        diffs.append(Diff("extra", path, f"{ecls} only in the export"))

    # connections
    h_sem = semantics_of(h_comps, [(str(a), str(b)) for a, b in snap["connections"]])
    e_sem = semantics_of(e_comps, exported.connections)
    sym = {
        p
        for p, (c, _) in {**h_comps, **e_comps}.items()
        if c == "OpenIPSL.Electrical.Branches.PwLine"
    }
    h_pins = {frozenset(_pin_key(x, sym) for x in s) for s in h_sem.pin_sets}
    e_pins = {frozenset(_pin_key(x, sym) for x in s) for s in e_sem.pin_sets}
    for s in sorted(h_pins - e_pins, key=sorted):
        diffs.append(
            Diff("pins", ", ".join(sorted(s)), "connection set only in the hand model")
        )
    for s in sorted(e_pins - h_pins, key=sorted):
        diffs.append(
            Diff("pins", ", ".join(sorted(s)), "connection set only in the export")
        )
    for inp in sorted(set(h_sem.drivers) | set(e_sem.drivers)):
        comp = inp.rsplit(".", 1)[0]
        if comp in h_comps and skipped(h_comps[comp][0]):
            continue
        if comp in e_comps and skipped(e_comps[comp][0]):
            continue
        hd = h_sem.drivers.get(inp, "absent")
        ed = e_sem.drivers.get(inp, "absent")
        if hd == ed:
            continue
        if hd.startswith("const:") and ed.startswith("const:"):
            hv = float(hd.removeprefix("const:"))
            ev = float(ed.removeprefix("const:"))
            if _close(ev, hv, 1e-12):
                continue
        diffs.append(Diff("driver", inp, f"hand {hd} vs exported {ed}"))
    return diffs
