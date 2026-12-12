# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Multi-file cases: layers merged by uid, with per-value provenance.

A case is an ordered list of JSON files (layers) per document.  The
merge of elements and members is gtopt's one rule
(``gtopt_shared.merge_by_uid``, i.e. ``gtopt --dump-case``: an element
has ONE definition per array, an identical repeat is dropped, a
different one is an error naming both files; one name on two uids of an
array from two files is an error; other members merge field by field, a
null never overrides).  This module adds only what the GUI needs on top
of it:

- provenance: the file of every element (from gtopt's report) and of
  every non-array field (the last file that sets it);
- plant types: libraries hold named **plant types**
  (``plant_type_array``), never network uids; a case instantiates them in
  ``plant_array`` (``{uid, name, generator, plant_type, overrides}``);
  ``overrides`` are ``"<role>.<field>": value`` (``"<role>": null`` drops
  a device); a type name has one definition among all libraries;
- ``split``: an edited effective document routed back to the files.
"""

from __future__ import annotations

import copy
import json
import math
import re
from collections.abc import Iterable, Mapping
from typing import Any, Literal

from gtopt_shared.merge_by_uid import MergeReport, merge_documents
from pydantic import BaseModel, Field

from .protections import (
    OVERRIDE_KEY,
    PROTECTION_KEYS,
    ProtectionEdit,
    apply_overrides,
    apply_protection_edits,
    number_overrides,
    split_protection,
)
from .schema import Issue, JsonDict

PLANT_TYPE_KEY = "plant_type_array"
PLANT_KEY = "plant_array"
#: layer-structure keys of a dynamic file, never part of the effective document
STRUCTURE_KEYS = ("files", "protection_files")
_KEEP = ("uid", "name", "generator")

LayerKind = Literal["instance", "library", "events"]
DocName = Literal["network", "dynamic"]


class Layer(BaseModel):
    """One file of a case."""

    #: path as the case names it (relative to the case directory)
    name: str
    document: DocName
    kind: LayerKind
    #: added by the GUI (a default library), not named by the case
    implicit: bool = False


class Origin(BaseModel):
    """Where an effective element comes from."""

    file: str
    kind: LayerKind
    #: plant instance this device was expanded from (uid), if any
    plant: int | None = None
    plant_type: str | None = None
    library: str | None = None
    role: str | None = None
    #: field -> "type" | "override" | "derived" (expanded devices only)
    fields: dict[str, str] = Field(default_factory=dict)


class Merged(BaseModel):
    """Result of merging the layers of a case."""

    network: JsonDict
    dynamic: JsonDict
    #: "<document>:<array key>/<uid>" -> origin
    elements: dict[str, Origin] = Field(default_factory=dict)
    #: "<document>:<member>.<field>" or "<document>:<member>" -> file
    fields: dict[str, str] = Field(default_factory=dict)
    instances: list[JsonDict] = Field(default_factory=list)
    #: plant type name -> type (with "library": file)
    plant_types: dict[str, JsonDict] = Field(default_factory=dict)
    issues: list[Issue] = Field(default_factory=list)
    #: what the engine sees when it loads the same files the way gtopt
    #: does (arrays concatenated; only identical repeats dropped, §4.1
    #: rule 1): conflicting elements are all there, for its verdict
    raw_network: JsonDict = Field(default_factory=dict)
    #: the instance's ``protection_override_array`` (applied to ``dynamic``)
    protection_overrides: list[JsonDict] = Field(default_factory=list)
    raw_dynamic: JsonDict = Field(default_factory=dict)


def classify(data: JsonDict) -> LayerKind:
    """Kind of a dynamic file from its content."""
    arrays = {
        k for k, v in data.items() if isinstance(v, list) and k.endswith("_array")
    }
    if arrays and arrays <= {PLANT_TYPE_KEY}:
        return "library"
    if arrays and arrays <= {"event_array"}:
        return "events"
    return "instance"


def _normal(value: Any) -> Any:
    """JSON value with integral floats as ints (10.0 and 10 are one value:
    the browser cannot tell them apart) and null members dropped (the
    engine reads ``{"delay": null}`` as ``{}``: an unset optional)."""
    if isinstance(value, float) and value.is_integer():
        return int(value)
    if isinstance(value, dict):
        return {k: _normal(v) for k, v in value.items() if v is not None}
    if isinstance(value, list):
        return [_normal(v) for v in value]
    return value


def canonical(value: Any) -> str:
    """Canonical text of a JSON value (sorted keys, 10.0 == 10)."""
    return json.dumps(_normal(value), sort_keys=True, separators=(",", ":"))


def element_id(document: str, key: str, uid: Any) -> str:
    """Key of an element in the provenance map."""
    return f"{document}:{key}/{uid}"


def _issue(document: str, path: str, message: str) -> Issue:
    return Issue(document=document, path=path, message=message, severity="error")


def machine_base(pgen: float, pf: float) -> float:
    """MVA base of a plant of ``pgen`` MW at power factor ``pf`` (10 MVA steps)."""
    return float(max(10, math.ceil(abs(pgen) / pf / 10) * 10))


def derived_mbase(
    gen: Mapping[str, Any] | None,
    plant_type: Mapping[str, Any],
    type_value: Any = None,
) -> float:
    """mbase of a typed machine: the generator's rated power (one source,
    docs/gtopt-integration.md §4.2), else the type's mbase, else from the
    scheduled power and the type's power factor."""
    g = gen or {}
    rated = g.get("rated_power")
    if isinstance(rated, (int, float)):
        return float(rated)
    if isinstance(type_value, (int, float)):
        return float(type_value)
    pgen = g.get("pgen", 0.0)
    pf = plant_type.get("pf", 0.85)
    return machine_base(
        float(pgen) if isinstance(pgen, (int, float)) else 0.0,
        float(pf) if isinstance(pf, (int, float)) else 0.85,
    )


class _Merger:
    # pylint: disable=too-few-public-methods
    def __init__(self, layers: list[tuple[Layer, JsonDict]]) -> None:
        self.layers = layers
        self.out = Merged(network={}, dynamic={})
        #: conflicting elements left out of the effective documents
        self.extra: dict[str, dict[str, list[Any]]] = {"network": {}, "dynamic": {}}

    def run(self) -> Merged:
        """Merge every document with gtopt's rule, then expand the plants."""
        for document in ("network", "dynamic"):
            self._document(document)
        self._expand()
        apply_overrides(self.out)
        self.out.raw_network = _with_extra(self.out.network, self.extra["network"])
        self.out.raw_dynamic = _with_extra(self.out.dynamic, self.extra["dynamic"])
        return self.out

    def _plain(self, layer: Layer, data: JsonDict) -> JsonDict:
        """The members gtopt merges: no plant / layer-structure keys; a
        library contributes its elements, never options."""
        if not isinstance(data, dict):
            return data  # gtopt reports it (invalid_json)
        out: JsonDict = {}
        for key, value in copy.deepcopy(data).items():
            if key == PLANT_TYPE_KEY and isinstance(value, list):
                self._types(layer, value)
            elif key == PLANT_KEY and isinstance(value, list):
                self._instances(layer, value)
            elif not self._dropped(layer, key, value):
                out[key] = value
        return out

    @staticmethod
    def _dropped(layer: Layer, key: str, value: object) -> bool:
        """A dynamic document's layer structure (STRUCTURE_KEYS, an inline
        network) and a library's non-element members are not merged."""
        if layer.document == "dynamic" and (
            key in STRUCTURE_KEYS or (key == "network" and not isinstance(value, str))
        ):
            return True
        is_elements = key.endswith("_array") and isinstance(value, list)
        return layer.kind == "library" and not is_elements

    def _document(self, document: str) -> None:
        layers = [(lay, d) for lay, d in self.layers if lay.document == document]
        if not layers:
            return
        plain = [(lay, self._plain(lay, d)) for lay, d in layers]
        report = merge_documents([(lay.name, d) for lay, d in plain])
        names = _layer_names(report, [lay.name for lay, _ in plain])
        if document == "network":
            self.out.network = report.merged
        else:
            self.out.dynamic = report.merged
        kinds = {lay.name: lay.kind for lay, _ in plain}
        for e in report.elements:
            f = names.get(str(e.get("file")), str(e.get("file")))
            self.out.elements[
                element_id(document, str(e.get("path")), _uid_value(e.get("uid")))
            ] = Origin(file=f, kind=kinds.get(f, "instance"))
        for issue in report.issues:
            self.out.issues.append(
                _issue(
                    document,
                    str(issue.get("path", "")),
                    _rename(str(issue.get("message", "")), names),
                )
            )
            self._extra(document, issue, names, plain)
        self._field_provenance(document, plain)

    def _extra(
        self,
        document: str,
        issue: Mapping[str, Any],
        names: Mapping[str, str],
        plain: list[tuple[Layer, JsonDict]],
    ) -> None:
        """The conflicting element of the second file, for ``raw_*``."""
        if issue.get("kind") not in ("uid_conflict", "name_conflict"):
            return
        path = str(issue.get("path", ""))
        second = names.get(str(issue.get("second_file")))
        uid = _uid_value(issue.get("uid"))
        for lay, data in plain:
            if lay.name != second or not isinstance(data, dict):
                continue
            for e in data.get(path) or []:
                if isinstance(e, dict) and e.get("uid") == uid:
                    self.extra[document].setdefault(path, []).append(e)
                    return

    def _field_provenance(
        self, document: str, plain: list[tuple[Layer, JsonDict]]
    ) -> None:
        """The file that sets each non-array member (a null sets nothing)."""
        for lay, data in plain:
            if not isinstance(data, dict):
                continue
            for key, value in data.items():
                if value is None or (
                    key.endswith("_array") and isinstance(value, list)
                ):
                    continue
                if isinstance(value, dict):
                    for field, v in value.items():
                        if v is not None:
                            self.out.fields[f"{document}:{key}.{field}"] = lay.name
                self.out.fields[f"{document}:{key}"] = lay.name

    def _types(self, layer: Layer, types: list[Any]) -> None:
        for t in types:
            if not isinstance(t, dict) or not isinstance(t.get("name"), str):
                self.out.issues.append(
                    _issue(
                        "dynamic",
                        PLANT_TYPE_KEY,
                        f"{layer.name}: a plant type has no name",
                    )
                )
                continue
            prev = self.out.plant_types.get(t["name"])
            entry = {**t, "library": layer.name}
            if prev is not None:
                same = canonical({**prev, "library": None}) == canonical(
                    {**entry, "library": None}
                )
                if not same:
                    self.out.issues.append(
                        _issue(
                            "dynamic",
                            PLANT_TYPE_KEY,
                            f"plant type {t['name']!r} is defined in {prev['library']} "
                            f"and again, different, in {layer.name}",
                        )
                    )
                continue
            self.out.plant_types[t["name"]] = entry

    def _instances(self, layer: Layer, items: list[Any]) -> None:
        uids = {i.get("uid") for i in self.out.instances}
        for p in items:
            if not isinstance(p, dict):
                continue
            if p.get("uid") in uids:
                self.out.issues.append(
                    _issue(
                        "dynamic",
                        PLANT_KEY,
                        f"plant instance uid {p.get('uid')} repeats in {layer.name}",
                    )
                )
                continue
            uids.add(p.get("uid"))
            self.out.instances.append({**p, "file": layer.name})

    def _expand(self) -> None:
        gens = {
            g.get("uid"): g
            for g in self.out.network.get("generator_array", [])
            if isinstance(g, dict)
        }
        for inst in self.out.instances:
            t = self.out.plant_types.get(str(inst.get("plant_type")))
            gen = gens.get(inst.get("generator"))
            label = f"plant {inst.get('name', inst.get('uid'))}"
            if t is None:
                self.out.issues.append(
                    _issue(
                        "dynamic",
                        PLANT_KEY,
                        f"{label}: unknown plant type {inst.get('plant_type')!r}",
                    )
                )
                continue
            if gen is None:
                self.out.issues.append(
                    _issue(
                        "dynamic",
                        PLANT_KEY,
                        f"{label}: no generator uid {inst.get('generator')}",
                    )
                )
                continue
            for dev in t.get("devices", []):
                self._device(inst, t, gen, dev)

    def _device(  # pylint: disable=too-many-locals
        self, inst: JsonDict, t: JsonDict, gen: JsonDict, dev: JsonDict
    ) -> None:
        role = str(dev.get("role"))
        ov: Mapping[str, Any] = inst.get("overrides") or {}
        if role in ov and ov[role] is None:
            return
        key = f"{dev.get('model')}_array"
        dest = self.out.dynamic.setdefault(key, [])
        g = gen["uid"]
        conflict = any(isinstance(e, dict) and e.get("generator") == g for e in dest)
        fields: dict[str, str] = dict.fromkeys(dev.get("values", {}), "type")
        values = dict(dev.get("values", {}))
        if role == "machine":
            mbase = derived_mbase(gen, t, values.get("mbase"))
            if mbase != values.get("mbase"):
                fields["mbase"] = "derived"
            values["mbase"] = mbase
        name = f"{gen.get('name', g)}.{dev.get('suffix', role)}"
        fields["name"] = "derived"
        prefix = f"{role}."
        for k, v in ov.items():
            if k.startswith(prefix):
                field = k[len(prefix) :]
                if field == "name":
                    name = str(v)
                else:
                    values[field] = v
                    if v is None:  # an override to "unset" drops the type's value
                        values.pop(field)
                fields[field] = "override"
        used = {e.get("uid") for e in dest if isinstance(e, dict)}
        uid = max((u for u in used if isinstance(u, int)), default=0) + 1
        element = {"uid": uid, "name": name, "generator": g, **values}
        if conflict:
            self.out.issues.append(
                _issue(
                    "dynamic",
                    key,
                    f"generator {gen.get('name', g)} has an explicit "
                    f"{dev.get('model')} and one from plant type {t['name']!r}",
                )
            )
            self.extra["dynamic"].setdefault(key, []).append(element)
            return
        dest.append(element)
        self.out.elements[element_id("dynamic", key, uid)] = Origin(
            file=str(inst.get("file")),
            kind="instance",
            plant=inst.get("uid"),
            plant_type=t["name"],
            library=t.get("library"),
            role=role,
            fields=fields,
        )


def _layer_names(report: MergeReport, names: list[str]) -> dict[str, str]:
    """gtopt's report names layer i ``<i:03d>_<name>.json``: back to names."""
    out: dict[str, str] = {}
    files = {str(e.get("file")) for e in report.elements}
    for issue in report.issues:
        files |= {str(issue.get("first_file")), str(issue.get("second_file"))}
    for f in files:
        m = re.match(r"(?:.*/)?(\d{3})_", f)
        if m is not None and int(m.group(1)) < len(names):
            out[f] = names[int(m.group(1))]
    return out


def _rename(message: str, names: Mapping[str, str]) -> str:
    """A gtopt message with the layer names instead of the temp files."""
    for f, name in sorted(names.items(), key=lambda kv: -len(kv[0])):
        message = message.replace(f, name)
    return message


def _uid_value(text: Any) -> Any:
    """A uid from its JSON text (gtopt's report)."""
    try:
        return json.loads(str(text))
    except json.JSONDecodeError:
        return text


def _with_extra(doc: JsonDict, extra: Mapping[str, list[Any]]) -> JsonDict:
    """A copy of ``doc`` with the conflicting elements appended."""
    out = copy.deepcopy(doc)
    for key, elements in extra.items():
        out[key] = [*out.get(key, []), *copy.deepcopy(elements)]
    return out


def merge(layers: list[tuple[Layer, JsonDict]]) -> Merged:
    """Merge the layers (in order) into the effective documents."""
    return _Merger(layers).run()


# ---- split: effective documents back to the files ---------------------------


class LibraryEdit(BaseModel):
    """Change a plant type's value (all plants of the type), asked first."""

    plant_type: str
    role: str
    field: str
    value: Any


def _target(layers: list[tuple[Layer, JsonDict]], document: str, key: str) -> str:
    """File where a new element of ``key`` goes: events to an events file."""
    docs = [layer for layer, _ in layers if layer.document == document]
    if key == "event_array":
        events = [layer for layer in docs if layer.kind == "events"]
        if events:
            return events[0].name
    inst = [layer for layer in docs if layer.kind == "instance"]
    return (inst or docs)[0].name


def _expanded_keys(
    instances: Iterable[JsonDict], types: Mapping[str, JsonDict]
) -> dict[tuple[str, Any], tuple[JsonDict, JsonDict]]:
    """(array key, generator uid) -> (instance, type device) of typed plants."""
    out: dict[tuple[str, Any], tuple[JsonDict, JsonDict]] = {}
    for inst in instances:
        t = types.get(str(inst.get("plant_type")))
        for dev in (t or {}).get("devices", []):
            out[(f"{dev.get('model')}_array", inst.get("generator"))] = (inst, dev)
    return out


def split(  # pylint: disable=too-many-locals
    layers: list[tuple[Layer, JsonDict]],
    old: Merged,
    effective: Mapping[str, JsonDict],
    instances: list[JsonDict],
    library_edits: Iterable[LibraryEdit] = (),
    protection_edits: Iterable[ProtectionEdit] = (),
) -> list[tuple[Layer, JsonDict]]:
    """New contents of the layers for edited effective documents.

    Elements go back to the file they came from (new ones to the
    instance file, events to the events file); devices of typed plants
    become the instance's overrides (a library edit changes the type);
    a changed setting of a library protection record becomes a
    ``protection_override_array`` record of the instance file, unless a
    ``ProtectionEdit`` changes the library.
    """
    files: dict[str, JsonDict] = {layer.name: dict(data) for layer, data in layers}
    apply_protection_edits(files, old, list(protection_edits))
    old_overrides = [
        o
        for layer, _ in layers
        if layer.document == "dynamic" and layer.kind != "library"
        for o in files[layer.name].get(OVERRIDE_KEY) or []
        if isinstance(o, dict)
    ]
    prot_overrides: list[JsonDict] = []
    types = {k: dict(v) for k, v in old.plant_types.items()}
    for edit in library_edits:
        t = types.get(edit.plant_type)
        if t is None:
            continue
        t["devices"] = [
            {**d, "values": {**d.get("values", {}), edit.field: edit.value}}
            if d.get("role") == edit.role
            else d
            for d in t.get("devices", [])
        ]
        types[edit.plant_type] = t
        lib = files[str(t["library"])]
        lib[PLANT_TYPE_KEY] = [
            {k: v for k, v in t.items() if k != "library"}
            if isinstance(x, dict) and x.get("name") == edit.plant_type
            else x
            for x in lib.get(PLANT_TYPE_KEY, [])
        ]
    gens = {
        g.get("uid"): g
        for g in effective["network"].get("generator_array", [])
        if isinstance(g, dict)
    }
    typed = _expanded_keys(instances, types)
    overrides: dict[Any, dict[str, Any]] = {i.get("uid"): {} for i in instances}
    present: set[tuple[Any, str]] = set()
    for document in ("network", "dynamic"):
        doc = effective[document]
        # arrays rebuilt from scratch in every file of this document
        doc_files = [layer.name for layer, _ in layers if layer.document == document]
        rebuilt: dict[str, dict[str, list[Any]]] = {f: {} for f in doc_files}
        for key, value in doc.items():
            if not (key.endswith("_array") and isinstance(value, list)):
                continue
            for e in value:
                gen = e.get("generator") if isinstance(e, dict) else None
                hit = typed.get((key, gen)) if document == "dynamic" else None
                if hit is not None:
                    inst, dev = hit
                    present.add((inst.get("uid"), str(dev.get("role"))))
                    overrides[inst.get("uid")].update(
                        _overrides_of(
                            e, inst, dev, types[str(inst["plant_type"])], gens.get(gen)
                        )
                    )
                    continue
                uid = e.get("uid") if isinstance(e, dict) else None
                origin = old.elements.get(element_id(document, key, uid))
                if key in PROTECTION_KEYS:
                    e = _library_protection(
                        e, key, origin, files, old_overrides, prot_overrides
                    )
                f = (
                    origin.file
                    if origin is not None
                    and origin.plant is None
                    and origin.file in rebuilt
                    else _target(layers, document, key)
                )
                rebuilt[f].setdefault(key, []).append(e)
        for f in doc_files:
            data = files[f]
            for key in [
                k
                for k, v in data.items()
                if k.endswith("_array") and isinstance(v, list)
            ]:
                if key not in (PLANT_TYPE_KEY, PLANT_KEY):
                    del data[key]
            data.update(rebuilt[f])
        _split_members(layers, old, document, doc, files)
    target = files[_target(layers, "dynamic", OVERRIDE_KEY)]
    target.pop(OVERRIDE_KEY, None)
    if prot_overrides:
        target[OVERRIDE_KEY] = number_overrides(prot_overrides)
    _write_instances(layers, files, instances, types, overrides, present)
    return [(layer, files[layer.name]) for layer, _ in layers]


def _library_protection(  # pylint: disable=too-many-arguments,too-many-positional-arguments
    e: Any,
    key: str,
    origin: Origin | None,
    files: Mapping[str, JsonDict],
    old_overrides: list[JsonDict],
    out: list[JsonDict],
) -> Any:
    """The record to keep for a protection element (overrides into ``out``)."""
    if origin is None or origin.kind != "library" or origin.file not in files:
        return e
    lib = next(
        (
            x
            for x in files[origin.file].get(key) or []
            if isinstance(x, dict) and x.get("uid") == e.get("uid")
        ),
        None,
    )
    if lib is None:
        return e
    kept, ovs = split_protection(e, lib, key, old_overrides)
    out += ovs
    return kept


def _write_instances(  # pylint: disable=too-many-arguments,too-many-positional-arguments
    layers: list[tuple[Layer, JsonDict]],
    files: dict[str, JsonDict],
    instances: list[JsonDict],
    types: Mapping[str, JsonDict],
    overrides: dict[Any, dict[str, Any]],
    present: set[tuple[Any, str]],
) -> None:
    """Plant instances with their overrides; a missing role is dropped (null)."""
    by_name = {layer.name for layer, _ in layers}
    by_file: dict[str, list[JsonDict]] = {}
    for inst in instances:
        t = types.get(str(inst.get("plant_type")))
        ov = overrides.get(inst.get("uid"), {})
        for dev in (t or {}).get("devices", []):
            if (inst.get("uid"), str(dev.get("role"))) not in present:
                ov[str(dev.get("role"))] = None
        record = {k: v for k, v in inst.items() if k not in ("file", "overrides")}
        if ov:
            record["overrides"] = dict(sorted(ov.items()))
        f = str(inst.get("file") or _target(layers, "dynamic", PLANT_KEY))
        by_file.setdefault(
            f if f in by_name else _target(layers, "dynamic", PLANT_KEY), []
        ).append(record)
    for layer, _ in layers:
        if layer.document != "dynamic":
            continue
        data = files[layer.name]
        if layer.name in by_file:
            data[PLANT_KEY] = by_file[layer.name]
        else:
            data.pop(PLANT_KEY, None)


def _overrides_of(
    e: JsonDict, inst: JsonDict, dev: JsonDict, t: JsonDict, gen: JsonDict | None
) -> dict[str, Any]:
    """Overrides that make the type's device equal to the effective element."""
    role = str(dev.get("role"))
    values = dev.get("values", {})
    out: dict[str, Any] = {}
    default_name = (
        f"{(gen or {}).get('name', inst.get('generator'))}.{dev.get('suffix', role)}"
    )
    if e.get("name") != default_name:
        out[f"{role}.name"] = e.get("name")
    for k, v in e.items():
        if k in _KEEP:
            continue
        if k == "mbase" and role == "machine":
            if v != derived_mbase(gen, t, values.get("mbase")):
                out[f"{role}.mbase"] = v
            continue
        if k not in values or canonical(values[k]) != canonical(v):
            out[f"{role}.{k}"] = v
    for k in values:
        if k not in e:
            out[f"{role}.{k}"] = None
    return out


def _split_members(
    layers: list[tuple[Layer, JsonDict]],
    old: Merged,
    document: str,
    doc: JsonDict,
    files: dict[str, JsonDict],
) -> None:
    """Non-array members: changed fields go to the file that set them."""
    before = old.network if document == "network" else old.dynamic
    target = _target(layers, document, "")
    for key, value in doc.items():
        if key.endswith("_array") and isinstance(value, list):
            continue
        if canonical(before.get(key)) == canonical(value):
            continue
        if isinstance(value, dict) and isinstance(before.get(key), dict):
            for field, v in value.items():
                if canonical(before[key].get(field)) == canonical(v):
                    continue
                f = old.fields.get(f"{document}:{key}.{field}", target)
                files[f].setdefault(key, {})[field] = v
            for field in before[key]:
                if field not in value:
                    f = old.fields.get(f"{document}:{key}.{field}", target)
                    files[f].get(key, {}).pop(field, None)
        else:
            f = old.fields.get(f"{document}:{key}", target)
            files[f][key] = value
    for key in before:
        if key not in doc:
            f = old.fields.get(f"{document}:{key}", target)
            files[f].pop(key, None)
