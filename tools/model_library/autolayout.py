# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""First ``layout`` of a model: a layered left-to-right placement.

Graphviz ``dot`` ranks the block graph (inputs as sources, outputs as
sinks, feedback edges reversed by dot itself) and places every block;
the positions are converted to the models.json canvas (y down, box
top-left corner), snapped to the grid and written into the model's
``layout.blocks``.  Box sizes are the kernel-box sizes of the renderer
(tools.draw_models.kernels), so the placement leaves room for the
transfer-function text.  Only blocks without a position are placed
unless ``force``: a hand-tuned position is never overwritten.

Graphviz reads its own DOT language (not JSON or CSV) and answers in
JSON (``-Tjson``), parsed with the json module.
"""

from __future__ import annotations

import json
import shutil
import subprocess
from typing import Any

from tools.draw_models import kernels

#: Canvas geometry around the placed blocks.
LEFT = 110.0  # room for the input column and its labels
TOP = 70.0  # room for the title and the reference line
RIGHT = 90.0  # room for the output column
BOTTOM = 40.0
SNAP = 2.0
POINTS_PER_INCH = 72.0


def _dot_id(text: str) -> str:
    """A quoted DOT identifier (ids are model ids: no quotes expected,
    escaped anyway)."""
    return '"' + text.replace("\\", "\\\\").replace('"', '\\"') + '"'


def _endpoint(ref: str, blocks: set[str], kind: str) -> str | None:
    """The DOT node of an edge endpoint: a block (by its port), or a
    model signal."""
    block, dot, _port = ref.rpartition(".")
    if dot and block in blocks:
        return f"b:{block}"
    if ref in blocks:
        return f"b:{ref}"
    if "." in ref:
        return None  # an instance port: instances are not placed here
    return f"{kind}:{ref}"


def dot_source(model: dict[str, Any]) -> str:
    """The DOT text of the model's graph (sizes in inches)."""
    blocks = {b["id"]: b for b in model.get("blocks", [])}
    lines = [
        "digraph g {",
        "  rankdir=LR; nodesep=0.35; ranksep=0.45; splines=ortho;",
        "  node [shape=box, fixedsize=true];",
    ]
    for bid, blk in blocks.items():
        w, h = kernels.box_size(blk)
        lines.append(
            f"  {_dot_id('b:' + bid)} [width={w / POINTS_PER_INCH:.4f}, "
            f"height={h / POINTS_PER_INCH:.4f}];"
        )
    for side, rank in (("inputs", "source"), ("outputs", "sink")):
        ids = [s["id"] for s in model.get(side, [])]
        if not ids:
            continue
        kind = "in" if side == "inputs" else "out"
        nodes = " ".join(
            f"{_dot_id(kind + ':' + i)} [width=0.2, height=0.2]" for i in ids
        )
        lines.append(f"  {{ rank={rank}; {nodes} }}")
    for e in model.get("edges", []):
        src = _endpoint(e["from"], set(blocks), "in")
        dst = _endpoint(e["to"], set(blocks), "out")
        if src and dst:
            lines.append(f"  {_dot_id(src)} -> {_dot_id(dst)};")
    lines.append("}")
    return "\n".join(lines) + "\n"


def dot_positions(model: dict[str, Any]) -> dict[str, tuple[float, float]]:
    """Center of every block, in points, y up (dot's frame)."""
    exe = shutil.which("dot")
    if exe is None:
        raise RuntimeError("Graphviz 'dot' not found (apt install graphviz)")
    out = subprocess.run(
        [exe, "-Tjson"],
        input=dot_source(model),
        capture_output=True,
        text=True,
        check=True,
    ).stdout
    graph = json.loads(out)
    pos: dict[str, tuple[float, float]] = {}
    for obj in graph.get("objects", []):
        name = obj.get("name", "")
        if name.startswith("b:") and "pos" in obj:
            x, y = (float(v) for v in obj["pos"].split(","))
            pos[name[2:]] = (x, y)
    return pos


def _snap(v: float) -> float:
    return round(v / SNAP) * SNAP


def place(model: dict[str, Any], force: bool = False) -> bool:
    """Write layout positions (and the canvas) into `model`; returns
    whether anything changed."""
    blocks = model.get("blocks", [])
    if not blocks:
        return False
    layout = model.setdefault("layout", {})
    entries = {e["id"]: e for e in layout.setdefault("blocks", [])}
    todo = [
        b["id"] for b in blocks if force or entries.get(b["id"], {}).get("x") is None
    ]
    if not todo:
        return False
    centers = dot_positions(model)
    sizes = {b["id"]: kernels.box_size(b) for b in blocks}
    # dot frame (points, y up) -> canvas (y down, top-left corner)
    min_x = min(centers[b][0] - sizes[b][0] / 2 for b in centers)
    max_y = max(centers[b][1] + sizes[b][1] / 2 for b in centers)
    for b in blocks:
        bid = b["id"]
        if bid not in todo or bid not in centers:
            continue
        cx, cy = centers[bid]
        w, h = sizes[bid]
        entry = entries.get(bid)
        if entry is None:
            entry = {"id": bid}
            layout["blocks"].append(entry)
            entries[bid] = entry
        entry["x"] = _snap(LEFT + (cx - w / 2 - min_x))
        entry["y"] = _snap(TOP + (max_y - (cy + h / 2)))
    # canvas around every placed box
    right = max(
        float(e["x"]) + float(e.get("w") or sizes[e["id"]][0])
        for e in layout["blocks"]
        if e.get("x") is not None and e["id"] in sizes
    )
    bottom = max(
        float(e["y"]) + float(e.get("h") or sizes[e["id"]][1])
        for e in layout["blocks"]
        if e.get("y") is not None and e["id"] in sizes
    )
    canvas = layout.setdefault("canvas", {})
    canvas["w"] = _snap(right + RIGHT)
    canvas["h"] = _snap(bottom + BOTTOM)
    canvas.setdefault("grid", 10)
    # block order of the layout = block order of the model
    order = {b["id"]: i for i, b in enumerate(blocks)}
    layout["blocks"].sort(key=lambda e: order.get(e["id"], len(order)))
    return True
