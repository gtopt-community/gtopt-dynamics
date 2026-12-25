# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Schema registry of the engine's input contracts and its JSON Schema form.

The registry comes from ``gtopt_dyn --dump-schema`` (walked at compile
time from the daw_json_link contracts) or, without an engine, from the
committed ``schema/registry.json``.  ``json_schema`` turns one document
of it into a draft 2020-12 JSON Schema with ``x-`` extensions (unit, role,
reference) that the frontend form generator consumes; ``validate``
checks a document against it plus the cross references (uids of buses,
lines, generators and demands) and the uniqueness of uids.
"""

from __future__ import annotations

import json
import re
import subprocess
from functools import lru_cache
from pathlib import Path
from typing import Any

import jsonschema
from pydantic import BaseModel, Field

JsonDict = dict[str, Any]


#: annotation arrays (importer provenance, left-out source models): their
#: records describe elements of other arrays (``provenance_array`` repeats a
#: uid across its ``array`` field), so their uids are not element keys
ANNOTATION_KEYS = frozenset({"provenance_array", "unmapped_array"})


class SchemaField(BaseModel):
    """One contract member."""

    name: str
    type: str
    required: bool = False
    default_number: float | None = None
    default_string: str | None = None
    default_bool: bool | None = None
    unit: str | None = None
    minimum: float | None = None
    maximum: float | None = None
    reference: str | None = None
    choices: list[str] | None = None
    description: str | None = None

    def default(self) -> float | str | bool | None:
        """The value of a value-initialised element."""
        for value in (self.default_number, self.default_string, self.default_bool):
            if value is not None:
                if self.type == "integer" and isinstance(value, float):
                    return int(value)
                return value
        return None


class SchemaModel(BaseModel):
    """One array (or object) member of a document."""

    name: str
    key: str
    kind: str
    role: str
    attach: str | None = None
    description: str | None = None
    fields: list[SchemaField] = Field(default_factory=list)
    #: controller block graph (gui/docs/block-graph-schema.md), passed through
    blocks: JsonDict | None = None


class SchemaDocument(BaseModel):
    """A file kind: the network case or the dynamic side-car."""

    name: str
    suffix: str
    models: list[SchemaModel] = Field(default_factory=list)

    def model(self, name: str) -> SchemaModel | None:
        """The model called ``name`` (or with that JSON key)."""
        return next((m for m in self.models if name in (m.name, m.key)), None)


class SchemaRegistry(BaseModel):
    """Every input document of the engine."""

    format: str
    version: int
    documents: list[SchemaDocument]
    source: str = ""

    def document(self, name: str) -> SchemaDocument:
        """The document ``name`` (``network`` | ``dynamic``)."""
        for doc in self.documents:
            if doc.name == name:
                return doc
        raise KeyError(name)


def registry_from_text(text: str, source: str) -> SchemaRegistry:
    """Parse a registry dump."""
    reg = SchemaRegistry.model_validate_json(text)
    reg.source = source
    return reg


#: ``--help`` of the engine: an admin probe, not a solve
ENGINE_HELP_TIMEOUT_S = 120


@lru_cache(maxsize=8)
def engine_flags(engine: str) -> frozenset[str]:
    """The ``--flags`` that ``gtopt_dyn --help`` lists (empty on failure)."""
    try:
        out = subprocess.run(
            [engine, "--help"],
            capture_output=True,
            text=True,
            timeout=ENGINE_HELP_TIMEOUT_S,
            check=False,
        )
    except (OSError, subprocess.SubprocessError):
        return frozenset()
    return frozenset(re.findall(r"--[a-z][a-z0-9-]*", out.stdout + out.stderr))


def dump_schema(engine: Path) -> str:
    """``gtopt_dyn --dump-schema`` (raises on failure)."""
    return subprocess.run(
        [str(engine), "--dump-schema"],
        capture_output=True,
        text=True,
        check=True,
        timeout=60,  # admin probe, not a solve
    ).stdout


def read_json_object(path: Path) -> JsonDict | None:
    """A JSON object file, or None when missing, unreadable or not an object."""
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None
    return data if isinstance(data, dict) else None


def load_registry(engine: Path | None, committed: Path) -> SchemaRegistry:
    """The engine's registry, or the committed one without an engine."""
    if engine is not None:
        try:
            return registry_from_text(dump_schema(engine), f"engine:{engine}")
        except (OSError, subprocess.SubprocessError, ValueError):
            pass
    return registry_from_text(committed.read_text(encoding="utf-8"), str(committed))


_JSON_TYPES = {
    "number": "number",
    "integer": "integer",
    "string": "string",
    "boolean": "boolean",
}


_CONTAINER = re.compile(r"^(array|list|map|object)\s*<\s*(\w+)\s*>$")
_CONTAINER_ALIASES = {
    "string_array": ("array", "string"),
    "number_array": ("array", "number"),
    "array": ("array", "string"),
    "string_map": ("map", "string"),
    "number_map": ("map", "number"),
    "map": ("map", "string"),
    "object": ("map", "string"),
}


def type_schema(type_name: str) -> JsonDict:
    """JSON Schema of a registry type: scalars, ``array<T>`` and ``map<T>``.

    Containers (string lists and string-keyed maps of the dyn.json v2
    provenance blocks) get ``items`` / ``additionalProperties``; a type
    the GUI does not know is accepted as is (``x-unsupported``), never
    turned into a validation error.
    """
    if type_name in _JSON_TYPES:
        return {"type": _JSON_TYPES[type_name]}
    match = _CONTAINER.match(type_name)
    kind, item = (
        (match.group(1), match.group(2))
        if match
        else _CONTAINER_ALIASES.get(type_name, (None, None))
    )
    if kind is None or item not in _JSON_TYPES:
        return {"x-unsupported": type_name}
    inner = {"type": _JSON_TYPES[item]}
    if kind in ("array", "list"):
        return {"type": "array", "items": inner}
    return {"type": "object", "additionalProperties": inner}


def field_schema(field: SchemaField) -> JsonDict:
    """JSON Schema of one member."""
    out: JsonDict = type_schema(field.type)
    if field.description:
        out["description"] = field.description
    if field.unit:
        out["x-unit"] = field.unit
    if field.minimum is not None:
        out["minimum"] = field.minimum
    if field.maximum is not None:
        out["maximum"] = field.maximum
    if field.choices:
        # the registry spells every choice as text: a numeric member's
        # choices are numbers in the document (ggov1 flag 0 | 1)
        cast = {"integer": int, "number": float}.get(out.get("type", ""))
        out["enum"] = [cast(c) for c in field.choices] if cast else list(field.choices)
    if field.reference:
        out["x-reference"] = field.reference
    default = field.default()
    if default is not None:
        out["default"] = default
    return out


def model_schema(model: SchemaModel) -> JsonDict:
    """JSON Schema of one element of ``model``."""
    out: JsonDict = {
        "type": "object",
        "title": model.name,
        "additionalProperties": False,
        "properties": {f.name: field_schema(f) for f in model.fields},
        "required": [f.name for f in model.fields if f.required],
        "x-role": model.role,
        "x-key": model.key,
        "x-kind": model.kind,
    }
    if model.attach:
        out["x-attach"] = model.attach
    if model.description:
        out["description"] = model.description
    if model.blocks:
        out["x-blocks"] = model.blocks
    return out


def json_schema(doc: SchemaDocument) -> JsonDict:
    """Draft 2020-12 JSON Schema of a whole document."""
    defs = {m.name: model_schema(m) for m in doc.models}
    props: JsonDict = {}
    for m in doc.models:
        ref = {"$ref": f"#/$defs/{m.name}"}
        props[m.key] = {"type": "array", "items": ref} if m.kind == "array" else ref
    if doc.name == "dynamic":
        # dyn.json v2 root list: protection files merged into the case
        props.setdefault(
            "protection_files", {"type": "array", "items": {"type": "string"}}
        )
    return {
        "$schema": "https://json-schema.org/draft/2020-12/schema",
        "$id": f"gtopt-dynamics.{doc.name}",
        "title": f"gtopt-dynamics {doc.name} ({doc.suffix})",
        "type": "object",
        # Root scalars (dyn.json v2 "version", "planning", "network") are not
        # models; unknown arrays / objects are still rejected.
        "additionalProperties": {"type": ["string", "number", "boolean"]},
        "properties": props,
        "$defs": defs,
    }


class Issue(BaseModel):
    """One validation message, located by a JSON path.

    Same shape as the engine's ``check-input`` report (element, field,
    value, rule, message), so the built-in checks below can be swapped
    for it without touching the frontend.
    """

    document: str
    path: str
    message: str
    severity: str = "error"
    element: str | None = None
    field: str | None = None
    value: Any = None
    rule: str | None = None


def _path(parts: list[str | int]) -> str:
    return "/".join(str(p) for p in parts)


def _uids(data: JsonDict, key: str) -> set[int]:
    items = data.get(key) or []
    return {e["uid"] for e in items if isinstance(e, dict) and "uid" in e}


def validate(reg: SchemaRegistry, network: JsonDict, dynamic: JsonDict) -> list[Issue]:
    """Schema errors plus dangling references and repeated uids."""
    issues: list[Issue] = []
    docs = {"network": network, "dynamic": dynamic}
    for name, data in docs.items():
        validator = jsonschema.Draft202012Validator(json_schema(reg.document(name)))
        for err in sorted(validator.iter_errors(data), key=lambda e: list(e.path)):
            issues.append(
                Issue(document=name, path=_path(list(err.path)), message=err.message)
            )
    targets = {
        "bus": _uids(network, "bus_array"),
        "line": _uids(network, "line_array"),
        "generator": _uids(network, "generator_array"),
        "demand": _uids(network, "demand_array"),
    }
    for name, data in docs.items():
        for model in reg.document(name).models:
            if model.kind != "array":
                continue
            items = data.get(model.key) or []
            # a record that annotates another array's element (provenance:
            # `array` + that element's `uid`) is keyed by both
            keyed_by_array = any(f.name == "array" for f in model.fields)
            seen: set[tuple[str, int]] = set()
            for i, elem in enumerate(items):
                if not isinstance(elem, dict):
                    continue
                uid = elem.get("uid")
                if isinstance(uid, int) and model.key not in ANNOTATION_KEYS:
                    key = (str(elem.get("array", "")) if keyed_by_array else "", uid)
                    if key in seen:
                        issues.append(
                            Issue(
                                document=name,
                                path=_path([model.key, i, "uid"]),
                                message=f"uid {uid} repeated in {model.key}",
                            )
                        )
                    seen.add(key)
                for f in model.fields:
                    value = elem.get(f.name)
                    if (
                        f.reference in targets
                        and isinstance(value, int)
                        and value not in targets[f.reference]
                    ):
                        issues.append(
                            Issue(
                                document=name,
                                path=_path([model.key, i, f.name]),
                                message=f"no {f.reference} with uid {value}",
                            )
                        )
    issues.extend(_attach_issues(reg, dynamic))
    return issues


def _attach_issues(reg: SchemaRegistry, dynamic: JsonDict) -> list[Issue]:
    """Two devices of one role on the same owner (two machines on G1).

    Controllers and protections stack (an EDAC table has one row per
    stage and load), so only the other roles are checked.
    """
    issues: list[Issue] = []
    owners: dict[tuple[str, int], str] = {}
    for model in reg.document("dynamic").models:
        if not model.attach or model.role in ("other", "controller", "protection"):
            continue
        for i, elem in enumerate(dynamic.get(model.key) or []):
            owner = elem.get(model.attach) if isinstance(elem, dict) else None
            if not isinstance(owner, int):
                continue
            slot = (model.role, owner)
            here = f"{model.key}/{i}"
            if slot in owners:
                issues.append(
                    Issue(
                        document="dynamic",
                        path=f"{here}/{model.attach}",
                        message=(
                            f"{model.attach} {owner} already has a {model.role} "
                            f"({owners[slot]})"
                        ),
                        severity="warning",
                    )
                )
            else:
                owners[slot] = here
    return issues


def dumps(data: JsonDict) -> str:
    """A document as the engine reads it (pretty JSON, final newline)."""
    return json.dumps(data, indent=2, ensure_ascii=False) + "\n"
