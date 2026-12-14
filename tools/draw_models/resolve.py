# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Resolve a models.json document the way the C++ loader does
(docs/models-json.md): derived models (base + param_overrides) expand
to the resolved declaration of their base, chains in postorder, then
the overrides and the layout merge apply.

Only the structure the drawing needs is produced: the merged model def
(blocks, edges, signals, layout).  Parameter values are not evaluated
(the SVG is a diagram, not a data sheet); overrides of the *set* of
bound parameters do not change the drawing either, so they are applied
only to keep the resolved def faithful.
"""

from __future__ import annotations

import copy
import json
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

FORMAT = "gtopt-stab-models/1"
MAX_DERIVATION_DEPTH = 32
MAX_INSTANCE_DEPTH = 32
MAX_POINTS = 1024


class ModelError(ValueError):
    """A load/derivation error, naming the model like the loader does."""


@dataclass
class ResolvedModel:
    """One model with its derivation chain resolved."""

    name: str
    model: dict[str, Any]  # the merged def (blocks/edges/signals/layout)
    depth: int = 0


@dataclass
class Document:
    """The merged model set of one or more files."""

    models: dict[str, ResolvedModel] = field(default_factory=dict)

    def names(self) -> list[str]:
        return sorted(self.models)


def load_files(paths: list[Path]) -> Document:
    """Parse every file and resolve all models (plain and derived)."""
    by_name: dict[str, dict[str, Any]] = {}
    for path in paths:
        try:
            raw = json.loads(path.read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError) as e:
            raise ModelError(f"{path}: JSON: {e}") from e
        if not isinstance(raw, dict) or raw.get("format") != FORMAT:
            raise ModelError(
                f"{path}: unsupported format {raw.get('format')!r} "
                f"(expected {FORMAT})"
            )
        for defn in raw.get("model_array", []):
            name = defn.get("model", "")
            if not name:
                raise ModelError(f"{path}: a model with an empty name")
            if name in by_name:
                raise ModelError(
                    f"{path}: model {name!r} is already loaded (no shadowing)"
                )
            by_name[name] = defn
    doc = Document()
    memo: dict[str, ResolvedModel] = {}

    def resolve(name: str, stack: list[str]) -> ResolvedModel:
        if name in memo:
            return memo[name]
        defn = by_name.get(name)
        if defn is None:
            raise ModelError(f"unknown base model {name!r}")
        base = defn.get("base")
        if not base:
            model = ResolvedModel(name=name, model=defn)
            memo[name] = model
            doc.models[name] = model
            return model
        if base not in by_name:
            raise ModelError(f"model {name!r}: unknown base model {base!r}")
        if base in stack:
            chain = stack[stack.index(base):]
            if name != base:
                chain = chain + [name]
            chain = chain + [base]
            raise ModelError(
                f"model {name!r}: derivation cycle: {' -> '.join(chain)}"
            )
        base_model = resolve(base, stack + [name])
        depth = base_model.depth + 1
        if depth > MAX_DERIVATION_DEPTH:
            raise ModelError(
                f"model {name!r}: derivation chain too deep "
                f"({MAX_DERIVATION_DEPTH} max)"
            )
        merged = copy.deepcopy(base_model.model)
        merged["model"] = name
        if defn.get("reference"):
            merged["reference"] = defn["reference"]
        _extend(name, merged, defn)
        _apply_overrides(name, merged, defn.get("param_overrides") or {})
        _merge_layout(name, merged, defn.get("layout"))
        model = ResolvedModel(name=name, model=merged, depth=depth)
        memo[name] = model
        doc.models[name] = model
        return model

    for defn in by_name.values():
        resolve(defn["model"], [])
    return doc


def _extend(name: str, merged: dict[str, Any], defn: dict[str, Any]) -> None:
    """Merge a derived model's own declaration over the base's (the C++
    loader's ml_merge_extension): members are ADDED, an id collision
    with the base is a load error naming both."""
    base_blocks = {b["id"] for b in merged.get("blocks", [])}
    base_signals = {s["id"] for s in merged.get("inputs", [])}
    base_signals |= {s["id"] for s in merged.get("outputs", [])}
    for b in defn.get("blocks") or []:
        bid = b.get("id", "")
        if bid in base_blocks:
            raise ModelError(
                f"model {name!r}: block {bid!r} is already declared by "
                "the base model (a derived model may only add blocks, "
                "never redeclare them)"
            )
        if bid in base_signals:
            raise ModelError(
                f"model {name!r}: block {bid!r} of the derived model "
                "collides with a signal of the base model"
            )
        merged.setdefault("blocks", []).append(copy.deepcopy(b))
    base_edges = {(e["from"], e["to"]) for e in merged.get("edges", [])}
    for e in defn.get("edges") or []:
        key = (e.get("from", ""), e.get("to", ""))
        if key in base_edges:
            raise ModelError(
                f"model {name!r}: edge {key[0]!r} -> {key[1]!r} is already "
                "declared by the base model (a derived model may only add "
                "edges, never redeclare them)"
            )
        merged.setdefault("edges", []).append(copy.deepcopy(e))
    for what in ("inputs", "outputs"):
        known = {s["id"] for s in merged.get("inputs", [])}
        known |= {s["id"] for s in merged.get("outputs", [])}
        for s in defn.get(what) or []:
            sid = s.get("id", "")
            if sid in known:
                raise ModelError(
                    f"model {name!r}: {what[:-1]} {sid!r} is already "
                    "declared by the base model"
                )
            merged.setdefault(what, []).append(copy.deepcopy(s))
    base_insts = {i["id"] for i in merged.get("instances", [])}
    known = {b["id"] for b in merged.get("blocks", [])}
    known |= {s["id"] for s in merged.get("inputs", [])}
    known |= {s["id"] for s in merged.get("outputs", [])}
    for i in defn.get("instances") or []:
        iid = i.get("id", "")
        if iid in base_insts:
            raise ModelError(
                f"model {name!r}: instance {iid!r} is already declared by "
                "the base model (a derived model may only add instances, "
                "never redeclare them)"
            )
        if iid in known:
            raise ModelError(
                f"model {name!r}: instance {iid!r} of the derived model "
                "collides with a block or signal of the base model"
            )
        merged.setdefault("instances", []).append(copy.deepcopy(i))


def _apply_overrides(
    name: str, merged: dict[str, Any], overrides: dict[str, dict[str, Any]]
) -> None:
    blocks = {b["id"]: b for b in merged.get("blocks", [])}
    for block_id, params in overrides.items():
        block = blocks.get(block_id)
        if block is None:
            raise ModelError(
                f"model {name!r}: override names unknown block {block_id!r}"
            )
        bound = block.setdefault("params", {})
        for param, value in params.items():
            bound[param] = value


def _merge_layout(name: str, merged: dict[str, Any], layout: Any) -> None:
    base_layout = merged.setdefault(
        "layout", {"canvas": None, "blocks": [], "edges": []}
    )
    if not layout:
        return
    canvas = layout.get("canvas")
    if canvas:
        base_canvas = base_layout.setdefault("canvas", {})
        for key in ("w", "h", "grid"):
            if key in canvas:
                base_canvas[key] = canvas[key]
    blocks = {b["id"]: b for b in base_layout.get("blocks", [])}
    order = [b["id"] for b in base_layout.get("blocks", [])]
    for entry in layout.get("blocks", []):
        bid = entry.get("id", "")
        if not bid:
            raise ModelError(f"model {name!r}: layout: a block entry with an empty id")
        existing = blocks.get(bid)
        if existing is None:
            blocks[bid] = dict(entry)
            order.append(bid)
        else:
            for key, value in entry.items():
                if key != "id":
                    existing[key] = value
    base_layout["blocks"] = [blocks[bid] for bid in order]
    edges = {(e["from"], e["to"]): e for e in base_layout.get("edges", [])}
    eorder = [(e["from"], e["to"]) for e in base_layout.get("edges", [])]
    for entry in layout.get("edges", []):
        key = (entry.get("from", ""), entry.get("to", ""))
        if not all(key):
            raise ModelError(f"model {name!r}: layout: an edge entry needs from/to")
        existing = edges.get(key)
        if existing is None:
            edges[key] = dict(entry)
            eorder.append(key)
        else:
            if entry.get("points"):
                existing["points"] = list(entry["points"])
            if "label" in entry:
                existing["label"] = entry["label"]
    base_layout["edges"] = [edges[key] for key in eorder]



# ---- instance flattening (the C++ loader's ml_flatten_instances) --------


@dataclass
class FlatEdge:
    """One wire of the flat graph, with its layout coordinates: `scope`
    is the tuple of instance ids the wire belongs to (() = the top
    model's own wires); `key` is its declared (from, to) spelling in
    that scope's model — what a layout edge entry names there."""

    from_ref: str
    to_ref: str
    state: str
    scope: tuple[str, ...]
    key: tuple[str, str]


@dataclass
class InstInfo:
    """One flattened instance: the namespaced id, the instantiated
    model, the parent's scope and the direct member block ids (its own
    submodel's blocks, namespaced)."""

    inst_id: str  # "avr1", "u$avr1"
    model: str
    parent: tuple[str, ...]
    members: list[str]


@dataclass
class FlatView:
    """The flat form of one model (what the C++ loader stores)."""

    blocks: dict[str, dict]  # flat block id -> block dict (+__layout__)
    edges: list[FlatEdge]
    inputs: list[dict]
    outputs: list[dict]
    instances: dict[str, InstInfo]  # namespaced id -> info
    models: dict[tuple[str, ...], dict]  # scope -> resolved def there


def flatten(doc: Document, name: str, overrides: Any = None,
            _depth: int = 0) -> FlatView:
    """Flatten the instances of one resolved model, the way the C++
    loader does: ids namespaced "<instance>$<block>", the submodel's
    signals becoming ports ("<instance>.<signal>" wires absorbed into
    flat wires).  `overrides` are the root's per-instance params (an
    instance block's params).  Wiring is NOT re-validated here — the
    C++ loader is the validator; this tool only draws what it accepts.
    The nesting depth is capped like the loader's (a self-referencing
    model recurses into the cap)."""
    if _depth > MAX_INSTANCE_DEPTH:
        raise ModelError(
            f"instance nesting too deep ({MAX_INSTANCE_DEPTH} max)"
        )
    root = doc.models.get(name)
    if root is None:
        raise ModelError(f"model {name!r} is not loaded")
    model = copy.deepcopy(root.model)
    if overrides:
        _apply_overrides(name, model, overrides)
    view = FlatView(
        blocks={},
        edges=[],
        inputs=copy.deepcopy(model.get("inputs", [])),
        outputs=copy.deepcopy(model.get("outputs", [])),
        instances={},
        models={(): model},
    )
    prefix = ""
    for b in model.get("blocks", []):
        fb = copy.deepcopy(b)
        fb["id"] = prefix + b["id"]
        fb["__layout__"] = _block_layout(model, b["id"])
        view.blocks[fb["id"]] = fb
    for e in model.get("edges", []):
        view.edges.append(
            FlatEdge(
                from_ref=e.get("from", ""),
                to_ref=e.get("to", ""),
                state=e.get("state", ""),
                scope=(),
                key=(e.get("from", ""), e.get("to", "")),
            )
        )
    for inst in model.get("instances", []):
        _flatten_instance(doc, model, inst, (), view, _depth)
    return view


def _flatten_instance(
    doc: Document,
    model: dict,
    inst: dict,
    scope: tuple[str, ...],
    view: FlatView,
    depth: int,
) -> None:
    """Flatten one instance declaration of `model` (which lives at
    `scope`) into `view`: the submodel's flat content is merged in
    (prefixed), the wires of `scope` that touch its ports are rewired,
    its top-level port stubs are absorbed."""
    prefix = "$".join(scope) + ("$" if scope else "")
    iid = prefix + inst["id"]
    if inst.get("model", "") not in doc.models:
        raise ModelError(
            f"unknown model {inst.get('model', '')!r} for instance "
            f"{iid!r} (not in this file nor loaded before)"
        )
    sub_view = flatten(doc, inst["model"], inst.get("params"),
                       _depth=depth + 1)
    # the submodel's top wires that carry its signals are the port
    # stubs; everything deeper is internal content to merge in
    in_ids = {s["id"] for s in sub_view.inputs}
    out_ids = {s["id"] for s in sub_view.outputs}
    in_ports: dict[str, list[tuple[str, str]]] = {}
    out_ports: dict[str, str] = {}
    for fe in sub_view.edges:
        if fe.scope != ():
            continue
        if fe.from_ref in in_ids:
            in_ports.setdefault(fe.from_ref, []).append(
                _split_port(fe.to_ref)
            )
            continue
        if fe.to_ref in out_ids:
            out_ports[fe.to_ref] = fe.from_ref
    # rewire this scope's wires against the ports
    pfx = iid + "."

    def _ports_of(ref: str) -> str:
        return ref[len(pfx):] if ref.startswith(pfx) else ""

    rewired: list[FlatEdge] = []
    for fe in view.edges:
        if fe.scope != scope:
            rewired.append(fe)
            continue
        out = fe
        port = _ports_of(out.from_ref)
        if port:
            if port not in out_ports:
                raise ModelError(
                    f"instance {iid!r} (model {inst['model']!r}) has no "
                    f"output port {port!r}"
                )
            out.from_ref = iid + "$" + out_ports[port]
        port = _ports_of(out.to_ref)
        if port:
            if port not in in_ports:
                raise ModelError(
                    f"instance {iid!r} (model {inst['model']!r}) has no "
                    f"input port {port!r}"
                )
            for blk, prt in in_ports[port]:
                rewired.append(
                    FlatEdge(
                        from_ref=out.from_ref,
                        to_ref=iid + "$" + blk + "." + prt,
                        state=out.state,
                        scope=out.scope,
                        key=out.key,
                    )
                )
            continue
        rewired.append(out)
    view.edges = rewired
    # merge the submodel's content in, namespaced
    sub_prefix = iid + "$"
    for bid, b in sub_view.blocks.items():
        fb = copy.deepcopy(b)
        fb["id"] = sub_prefix + bid
        view.blocks[fb["id"]] = fb
    for fe in sub_view.edges:
        if fe.scope == ():
            if fe.from_ref in in_ids or fe.to_ref in out_ids:
                continue  # the absorbed port stubs
            view.edges.append(
                FlatEdge(
                    from_ref=sub_prefix + fe.from_ref,
                    to_ref=sub_prefix + fe.to_ref,
                    state=fe.state,
                    scope=(inst["id"],),
                    key=fe.key,
                )
            )
            continue
        view.edges.append(
            FlatEdge(
                from_ref=sub_prefix + fe.from_ref,
                to_ref=sub_prefix + fe.to_ref,
                state=fe.state,
                scope=(inst["id"],) + fe.scope,
                key=fe.key,
            )
        )
    for sid, info in sub_view.instances.items():
        view.instances[sub_prefix + sid] = InstInfo(
            inst_id=sub_prefix + sid,
            model=info.model,
            parent=(inst["id"],) + info.parent,
            members=[sub_prefix + m for m in info.members],
        )
    for sc, m in sub_view.models.items():
        view.models[(inst["id"],) + sc] = m
    view.instances[iid] = InstInfo(
        inst_id=iid,
        model=inst["model"],
        parent=scope,
        members=[sub_prefix + b for b in sub_view.blocks],
    )


def _split_port(ref: str) -> tuple[str, str]:
    block, _, port = ref.rpartition(".")
    return (block, port)


def _block_layout(model: dict, bid: str) -> dict:
    for b in (model.get("layout") or {}).get("blocks", []):
        if b.get("id") == bid:
            return dict(b)
    return {}
