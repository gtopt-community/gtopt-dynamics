# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""A flat Modelica model of OpenIPSL components: build, render, compare.

The exporter builds a :class:`Model` (components with parameter
modifiers, nested modifications / redeclarations, ``connect`` pairs) and
renders it as one ``.mo`` file.  :func:`semantics` reduces a model to
what the comparison looks at -- each component's class and parameter
values, the electrical connection sets and the driver of every signal
input -- the same reduction :mod:`._moparse` applies to a parsed
hand-written model, so both meet on equal terms.
"""

# pylint: disable=too-many-return-statements  # value formatting by type
from __future__ import annotations

import math
import re
from collections.abc import Iterable, Mapping
from dataclasses import dataclass, field

#: Modelica.Constants.inf (ModelicaServices.Machine.inf).
MODELICA_INF = 1e60
#: Modelica.Constants.eps (ModelicaServices.Machine.eps).
MODELICA_EPS = 1e-15


@dataclass(frozen=True)
class Raw:
    """A Modelica expression written as is (``SHUNT.v``, ``C.eps``)."""

    text: str


Value = bool | int | float | complex | str | Raw


@dataclass
class Component:
    """One component declaration: ``cls name(mods, sub(...))``.

    ``sub`` holds nested modifications (``RenewableController(Trv=0.02)``)
    and, with ``redeclare`` set on the child, redeclarations
    (``redeclare OpenIPSL...REECA1 RenewableController(...)``).
    """

    cls: str
    name: str
    mods: dict[str, Value] = field(default_factory=dict)
    sub: dict[str, Component] = field(default_factory=dict)
    redeclare: bool = False
    inner: bool = False
    comment: str = ""


@dataclass
class Model:
    """A flat model: components, ``connect`` pairs, experiment setup."""

    name: str
    comment: str = ""
    header: list[str] = field(default_factory=list)
    components: dict[str, Component] = field(default_factory=dict)
    connections: list[tuple[str, str]] = field(default_factory=list)
    experiment: dict[str, float] = field(default_factory=dict)

    def add(self, comp: Component) -> Component:
        """Add *comp* (its name must be new)."""
        if comp.name in self.components:
            raise ValueError(f"duplicate component name {comp.name!r}")
        self.components[comp.name] = comp
        return comp

    def connect(self, a: str, b: str) -> None:
        """``connect(a, b)``."""
        self.connections.append((a, b))


# ---------------------------------------------------------------------------
# identifiers

_KEYWORDS = frozenset(
    [
        "algorithm",
        "and",
        "annotation",
        "block",
        "break",
        "class",
        "connect",
        "connector",
        "constant",
        "constrainedby",
        "der",
        "discrete",
        "each",
        "else",
        "elseif",
        "elsewhen",
        "encapsulated",
        "end",
        "enumeration",
        "equation",
        "expandable",
        "extends",
        "external",
        "false",
        "final",
        "flow",
        "for",
        "function",
        "if",
        "import",
        "impure",
        "in",
        "initial",
        "inner",
        "input",
        "loop",
        "model",
        "not",
        "operator",
        "or",
        "outer",
        "output",
        "package",
        "parameter",
        "partial",
        "protected",
        "public",
        "pure",
        "record",
        "redeclare",
        "replaceable",
        "return",
        "stream",
        "then",
        "true",
        "type",
        "when",
        "while",
        "within",
    ]
)


def ident(name: str) -> str:
    """*name* as a Modelica identifier (non-word characters to ``_``, a
    leading digit prefixed with ``x``, keywords suffixed with ``_``)."""
    s = re.sub(r"\W", "_", name.strip(), flags=re.ASCII)
    if not s:
        s = "x"
    if s[0].isdigit():
        s = "x" + s
    if s in _KEYWORDS:
        s += "_"
    return s


class NameTable:
    """Unique Modelica identifiers for the elements of a case."""

    def __init__(self, reserved: Iterable[str] = ()) -> None:
        self._used: set[str] = set(reserved)
        self.renamed: list[tuple[str, str, str]] = []  # (kind, name, ident)

    def take(self, name: str, kind: str) -> str:
        """A fresh identifier for *name* (``_2``, ``_3``... on a clash)."""
        base = ident(name)
        out = base
        k = 2
        while out in self._used:
            out = f"{base}_{k}"
            k += 1
        self._used.add(out)
        if out != name:
            self.renamed.append((kind, name, out))
        return out


# ---------------------------------------------------------------------------
# rendering


def fmt(v: Value) -> str:
    """A value as Modelica text."""
    if isinstance(v, Raw):
        return v.text
    if isinstance(v, bool):
        return "true" if v else "false"
    if isinstance(v, int):
        return str(v)
    if isinstance(v, complex):
        return f"Complex({fmt(v.real)}, {fmt(v.imag)})"
    if isinstance(v, float):
        if math.isinf(v) or abs(v) >= MODELICA_INF:
            return "Modelica.Constants.inf" if v > 0 else "-Modelica.Constants.inf"
        if math.isnan(v):
            raise ValueError("NaN has no Modelica value")
        return repr(v)
    if isinstance(v, str):
        return '"' + v.replace("\\", "\\\\").replace('"', '\\"') + '"'
    raise TypeError(f"no Modelica text for {v!r}")


def _mod_text(comp: Component, indent: str) -> str:
    args = [f"{k}={fmt(v)}" for k, v in comp.mods.items()]
    for child in comp.sub.values():
        inner = _mod_text(child, indent + "  ")
        if child.redeclare:
            args.append(f"redeclare {child.cls} {child.name}{inner}")
        else:
            args.append(f"{child.name}{inner}")
    if not args:
        return ""
    sep = ",\n" + indent + "  "
    return "(\n" + indent + "  " + sep.join(args) + ")"


def render(model: Model) -> str:
    """*model* as the text of a ``.mo`` file."""
    lines: list[str] = []
    for h in model.header:
        lines.append(f"// {h}" if h else "//")
    comment = f' "{model.comment}"' if model.comment else ""
    lines.append(f"model {model.name}{comment}")
    for comp in model.components.values():
        prefix = "inner " if comp.inner else ""
        note = f' "{comp.comment}"' if comp.comment else ""
        lines.append(f"  {prefix}{comp.cls} {comp.name}{_mod_text(comp, '  ')}{note};")
    lines.append("equation")
    for a, b in model.connections:
        lines.append(f"  connect({a}, {b});")
    if model.experiment:
        exp = ", ".join(f"{k}={fmt(float(v))}" for k, v in model.experiment.items())
        lines.append(f"  annotation (experiment({exp}));")
    lines.append(f"end {model.name};")
    return "\n".join(lines) + "\n"


# ---------------------------------------------------------------------------
# semantics

#: Electrical (``PwPin``) connectors of the OpenIPSL classes used.
ELECTRICAL_PINS = frozenset({"p", "n", "pwPin", "Gen_terminal", "Bus", "s", "r"})

#: Output connectors by component role (``role_of``).
OUTPUTS: dict[str, frozenset[str]] = {
    "machine": frozenset(
        {"ETERM", "XADIFD", "EFD0", "PMECH0", "SPEED", "PELEC", "ISORCE", "ANGLE"}
    ),
    "exciter": frozenset({"EFD", "VE"}),
    "governor": frozenset({"PMECH", "PMECH_HP", "PMECH_LP"}),
    "pss": frozenset({"VOTHSG", "Vs"}),
    "sensor": frozenset({"vr", "vi", "v", "ir", "ii"}),
    "block": frozenset({"y"}),
    "facts": frozenset({"Y"}),
}


def role_of(cls: str) -> str:
    """The role of an OpenIPSL / MSL class (decides its output connectors)."""
    c = cls.removeprefix("OpenIPSL.")
    if c.startswith("Electrical.Machines."):
        return "machine"
    if c.startswith("Electrical.Controls.PSSE.ES."):
        return "exciter"
    if c.startswith("Electrical.Controls.PSSE.TG."):
        return "governor"
    if c.startswith("Electrical.Controls.PSSE.PSS."):
        return "pss"
    if c.startswith("Electrical.Sensors."):
        return "sensor"
    if c.startswith("Modelica.Blocks."):
        return "block"
    if c.startswith("Electrical.Banks.PSSE.CSVGN1"):
        return "facts"
    return "other"


def norm_value(v: object) -> object:
    """Values compared by the semantics: ints and bools as numbers, ±inf
    folded (``Modelica.Constants.inf`` = 1e60)."""
    if isinstance(v, bool):
        return 1.0 if v else 0.0
    if isinstance(v, int):
        return float(v)
    if isinstance(v, float):
        if math.isinf(v) or abs(v) >= MODELICA_INF:
            return math.copysign(math.inf, v)
        return v
    if isinstance(v, complex):
        return complex(float(norm_value(v.real)), float(norm_value(v.imag)))  # type: ignore[arg-type]
    return v


@dataclass
class Semantics:
    """What two models are compared on."""

    #: component path -> (class, {parameter: value})
    components: dict[str, tuple[str, dict[str, object]]]
    #: electrical connection sets (pins as ``comp.pin``)
    pin_sets: list[frozenset[str]]
    #: signal input ``comp.conn`` -> its driver (``comp.out`` / ``const:v``
    #: / ``expr:text`` / ``undriven``)
    drivers: dict[str, str]


class _UnionFind:
    def __init__(self) -> None:
        self.parent: dict[str, str] = {}

    def find(self, a: str) -> str:
        """The root of *a*."""
        self.parent.setdefault(a, a)
        while self.parent[a] != a:
            self.parent[a] = self.parent[self.parent[a]]
            a = self.parent[a]
        return a

    def union(self, a: str, b: str) -> None:
        """Join the sets of *a* and *b*."""
        ra, rb = self.find(a), self.find(b)
        if ra != rb:
            self.parent[rb] = ra

    def groups(self) -> list[list[str]]:
        """The sets."""
        out: dict[str, list[str]] = {}
        for a in self.parent:
            out.setdefault(self.find(a), []).append(a)
        return list(out.values())


def flatten_components(
    comps: Mapping[str, Component],
) -> dict[str, tuple[str, dict[str, Value]]]:
    """``path -> (class, mods)`` with nested components as ``a.b``."""
    out: dict[str, tuple[str, dict[str, Value]]] = {}

    def walk(prefix: str, comp: Component) -> None:
        path = f"{prefix}{comp.name}"
        out[path] = (comp.cls, dict(comp.mods))
        for child in comp.sub.values():
            walk(path + ".", child)

    for comp in comps.values():
        walk("", comp)
    return out


def semantics_of(
    components: Mapping[str, tuple[str, Mapping[str, object]]],
    connections: Iterable[tuple[str, str]],
) -> Semantics:
    """The semantics of flat *components* (already evaluated values) and
    *connections*."""
    cls_of = {path: cls for path, (cls, _) in components.items()}
    elec = _UnionFind()
    sig = _UnionFind()
    for a, b in connections:
        if a.rsplit(".", 1)[-1] in ELECTRICAL_PINS:
            elec.union(a, b)
        else:
            sig.union(a, b)
    pin_sets = [frozenset(g) for g in elec.groups()]
    drivers: dict[str, str] = {}
    for group in sig.groups():
        source = "undriven"
        for end in group:
            comp, conn = end.rsplit(".", 1)
            cls = cls_of.get(comp, "")
            role = role_of(cls)
            if conn not in OUTPUTS.get(role, frozenset()):
                continue
            if cls == "Modelica.Blocks.Sources.Constant":
                k = components[comp][1].get("k", 1.0)
                source = f"const:{norm_value(k)!r}"
            elif cls == "Modelica.Blocks.Sources.RealExpression":
                y = components[comp][1].get("y", "")
                source = f"expr:{y.text if isinstance(y, Raw) else y}"
            else:
                source = end
        for end in group:
            comp, conn = end.rsplit(".", 1)
            role = role_of(cls_of.get(comp, ""))
            if conn in OUTPUTS.get(role, frozenset()):
                continue
            drivers[end] = source
    comps = {
        path: (cls, {k: norm_value(v) for k, v in mods.items()})
        for path, (cls, mods) in components.items()
    }
    return Semantics(components=comps, pin_sets=pin_sets, drivers=drivers)


def semantics(model: Model) -> Semantics:
    """The semantics of an exporter-built model."""
    return semantics_of(flatten_components(model.components), model.connections)
