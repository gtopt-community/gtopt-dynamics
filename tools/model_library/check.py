# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""The drawing agrees with the graph.

For one library model:

- every block has a layout position, and every layout entry names a
  block of the model (the loader checks the second too);
- no two boxes overlap;
- the rendered SVG has exactly one box per block and one wire per edge
  whose two ends are drawn;
- every parameter text a box shows is a binding of that block (a CON,
  a number or an expression of the model), never free text.
"""

from __future__ import annotations

import re
from pathlib import Path
from typing import Any

from tools.draw_models import Document, ResolvedModel, kernels, render_svg

from .paths import MODELS
from .split import read_model_file


def _boxes(model: dict[str, Any]) -> dict[str, tuple[float, float, float, float]]:
    entries = {e["id"]: e for e in (model.get("layout") or {}).get("blocks", [])}
    out = {}
    for b in model.get("blocks", []):
        e = entries.get(b["id"], {})
        if e.get("x") is None or e.get("y") is None:
            continue
        w, h = kernels.box_size(b)
        out[b["id"]] = (
            float(e["x"]),
            float(e["y"]),
            float(e.get("w") or w),
            float(e.get("h") or h),
        )
    return out


def render(model: dict[str, Any]) -> str:
    """The library drawing of a model (kernel boxes)."""
    resolved = ResolvedModel(name=model["model"], model=model)
    return render_svg(
        resolved, Document(models={model["model"]: resolved}), kernel_boxes=True
    )


def problems(model: dict[str, Any]) -> list[str]:
    """Every disagreement between the layout, the drawing and the graph."""
    out: list[str] = []
    name = model.get("model", "?")
    blocks = {b["id"]: b for b in model.get("blocks", [])}
    entries = [e["id"] for e in (model.get("layout") or {}).get("blocks", [])]
    for eid in entries:
        if eid not in blocks:
            out.append(f"{name}: layout entry '{eid}' names no block")
    boxes = _boxes(model)
    for bid in blocks:
        if bid not in boxes:
            out.append(f"{name}: block '{bid}' has no layout position")
    items = sorted(boxes.items())
    for i, (a, (ax, ay, aw, ah)) in enumerate(items):
        for b, (bx, by, bw, bh) in items[i + 1 :]:
            if ax < bx + bw and bx < ax + aw and ay < by + bh and by < ay + ah:
                out.append(f"{name}: boxes '{a}' and '{b}' overlap")
    svg = render(model)
    drawn = re.findall(r'class="blk" data-id="([^"]*)"', svg)
    if sorted(drawn) != sorted(blocks):
        out.append(f"{name}: {len(drawn)} boxes drawn for {len(blocks)} blocks")
    signals = {s["id"] for s in model.get("inputs", []) + model.get("outputs", [])}

    def drawn_end(ref: str) -> bool:
        return ref in signals or ref.rpartition(".")[0] in blocks

    wires = sum(
        1 for e in model.get("edges", []) if drawn_end(e["from"]) and drawn_end(e["to"])
    )
    n_wires = svg.count('class="wire"')
    if n_wires != wires:
        out.append(f"{name}: {n_wires} wires drawn for {wires} edges")
    for bid, blk in blocks.items():
        shown = " ".join(kernels.transfer_lines(blk))
        bound = {kernels.param_text(v) for v in (blk.get("params") or {}).values()}
        for m in re.finditer(r"[A-Za-z_][A-Za-z_0-9]*", shown):
            word = m.group(0)
            if m.start() > 0 and shown[m.start() - 1].isdigit():
                continue  # the exponent of a numeric literal ("1e30")
            if word in _KERNEL_WORDS:
                continue
            if not any(re.search(rf"\b{re.escape(word)}\b", t) for t in bound):
                out.append(f"{name}: block '{bid}' shows '{word}', not a binding")
    return out


#: Words the kernel boxes print that are not parameters.
_KERNEL_WORDS = {
    "s",
    "SE",
    "rate",
    "deadband",
    "f",
    "x",
    "HV",
    "LV",
    "max",
    "min",
    "limit",
    "clamp",
    "in2",
    "in3",
    "switch",
    "FEX",
    "IN",
    "VE",
    "timer",
}


def meta_problems(model: dict[str, Any]) -> list[str]:
    """The `meta` documentation requirements of a committed library
    model: a description, an author, at least one reference with a
    link, the last update and the validation state (a README is
    generated from these fields)."""
    who = model.get("model", "?")
    meta = model.get("meta")
    if meta is None:
        return [f"{who}: no meta (description, authors, references, "
                f"updated, validation) — curate tools/model_library/meta.py"]
    out = []
    if not meta.get("description"):
        out.append(f"{who}: meta has no description")
    if not meta.get("authors"):
        out.append(f"{who}: meta has no authors")
    refs = meta.get("references", [])
    if not refs:
        out.append(f"{who}: meta has no references (the source of the "
                   f"equations, with its link)")
    elif not any(r.get("url") for r in refs):
        out.append(f"{who}: meta references carry no link")
    if not meta.get("updated"):
        out.append(f"{who}: meta has no updated date")
    if not meta.get("validation"):
        out.append(f"{who}: meta has no validation state")
    return out


def check_all(root: Path = MODELS) -> list[str]:
    """`problems` of every library file under `root`, plus the meta
    documentation requirements."""
    out: list[str] = []
    for path in sorted(root.rglob("*.json")):
        model = read_model_file(path)
        out.extend(problems(model))
        out.extend(meta_problems(model))
    return out
