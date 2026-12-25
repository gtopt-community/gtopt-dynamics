# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Render a resolved models.json model as a block-diagram SVG.

Boxes carry the canonical glyph of their ``icon`` (registry.py) and
their label; edges are polylines through the declared waypoints, with
an orthogonal (Manhattan) fallback and an arrowhead at the target.
Blocks and signals without coordinates are auto-placed on the canvas
grid.  Icon keys outside the registry draw the ``generic`` glyph and
are listed in a note at the bottom of the drawing.

A model instance is a normal box of the parent's diagram (its layout
entry: x/y/w/h/icon/label/color; icon default ``generic``).  With
``expand`` (a set of instance ids, or "all"), those instances are drawn
expanded: the submodel's own layout places its blocks inside the
instance box — the sub-canvas origin is the box's top-left corner, the
scale is 1:1, and a nested instance composes the same way.  Without it
the instance stays a collapsed box; wires cross its boundary.

Everything is hand-written stdlib-only SVG: no external fonts, no
scripts.  Output is deterministic (declaration order, fixed number
formatting) so a committed reference SVG compares byte for byte.
"""

from __future__ import annotations

from typing import Any
from xml.sax.saxutils import escape

from . import kernels
from .registry import FALLBACK_ICON, ICONS, color_value
from .resolve import Document, FlatView, ModelError, ResolvedModel, flatten

#: Default geometry (canvas coordinates).
GRID = 20
MARGIN = 24
BLOCK_W = 72
BLOCK_H = 56
SIGNAL_R = 7
ROW_WRAP = 4
NOTE_H = 20

ARROW = "arrowhead"


def _num(v: float) -> str:
    """Deterministic coordinate formatting (whole numbers stay ints)."""
    if v == int(v):
        return str(int(v))
    return f"{v:.2f}".rstrip("0").rstrip(".")


class _Node:
    """A drawable endpoint: a block box, an instance box or a signal."""

    def __init__(self, kind: str, ident: str, x: float, y: float, w: float,
                 h: float) -> None:
        self.kind = kind  # "block" | "instance" | "input" | "output"
        self.id = ident
        self.x, self.y, self.w, self.h = x, y, w, h

    @property
    def left(self) -> tuple[float, float]:
        return (self.x, self.y + self.h / 2)

    @property
    def right(self) -> tuple[float, float]:
        return (self.x + self.w, self.y + self.h / 2)

    @property
    def center(self) -> tuple[float, float]:
        return (self.x + self.w / 2, self.y + self.h / 2)


def _split_port(ref: str) -> tuple[str, str] | None:
    if "." not in ref:
        return None
    block, _, port = ref.rpartition(".")
    return (block, port)


def _layout_blocks(model: dict[str, Any]) -> dict[str, dict[str, Any]]:
    layout = model.get("layout") or {}
    return {b.get("id", ""): b for b in layout.get("blocks", [])}


def _layout_edges(
    model: dict[str, Any]
) -> dict[tuple[str, str], dict[str, Any]]:
    layout = model.get("layout") or {}
    return {
        (e.get("from", ""), e.get("to", "")): e
        for e in layout.get("edges", [])
    }


def _auto_place(idx: int, grid: float, canvas_w: float) -> tuple[float, float]:
    """Row-major placement on the grid, at most ROW_WRAP boxes a row."""
    pitch_x = BLOCK_W + 1.5 * grid
    per_row = max(1, min(int((canvas_w - 2 * MARGIN + grid) // pitch_x), ROW_WRAP))
    col = idx % per_row
    row = idx // per_row
    return (MARGIN + col * pitch_x, MARGIN + 40 + row * (BLOCK_H + grid))


def _anchor(node: _Node, ref: str, is_source: bool) -> tuple[float, float]:
    """Where a wire leaves (right side) or enters (left side) a node."""
    return node.right if is_source else node.left


def _route(src: _Node, dst: _Node, entry: dict[str, Any],
           src_ref: str, dst_ref: str) -> list[tuple[float, float]]:
    """Polyline: through the declared waypoints, else orthogonal."""
    p0 = _anchor(src, src_ref, is_source=True)
    p1 = _anchor(dst, dst_ref, is_source=False)
    way = [(float(p["x"]), float(p["y"])) for p in entry.get("points") or []]
    if way:
        return [p0, *way, p1]
    (x0, y0), (x1, y1) = p0, p1
    if abs(y1 - y0) < 1e-9 or abs(x1 - x0) < 1e-9:
        return [p0, p1]
    # Manhattan: leave right, bend at mid-x, enter left.  For feedback
    # wires (target on the left) bend at mid-y instead.
    if x1 > x0:
        mid_x = (x0 + x1) / 2
        return [p0, (mid_x, y0), (mid_x, y1), p1]
    mid_y = (y0 + y1) / 2
    return [p0, (x0, mid_y), (x1, mid_y), p1]


def _glyph(body: list[str], node: _Node, entry: dict[str, Any], label: str,
           unknown_icons: list[str]) -> None:
    """One box: rect + canonical glyph + label (blocks and instances)."""
    color = color_value(entry.get("color"))
    icon = str(entry.get("icon") or "generic")
    if icon not in ICONS:
        if icon not in unknown_icons:
            unknown_icons.append(icon)
        icon = FALLBACK_ICON
    rot = int(entry.get("rot") or 0)
    body.append(f'<g transform="translate({_num(node.x)} {_num(node.y)})">')
    body.append(
        f'<rect width="{_num(node.w)}" height="{_num(node.h)}" rx="6" '
        f'fill="#fff" stroke="{color}" stroke-width="1.8"/>'
    )
    glyph_size = min(node.w, node.h) - 12
    transform = (
        f"translate({_num((node.w - glyph_size) / 2)} 4) "
        f"scale({_num(glyph_size / 100)})"
    )
    if rot:
        transform += f" rotate({rot} 50 50)"
    # fill/stroke as presentation attributes too (not only the .glyph
    # CSS rule): some renderers skip class styles inside nested
    # transformed groups
    body.append(
        f'<g class="glyph" fill="none" stroke="currentColor" '
        f'color="{color}" transform="{transform}">{ICONS[icon]}</g>'
    )
    body.append(
        f'<text x="{_num(node.w / 2)}" y="{_num(node.h - 5)}" '
        f'text-anchor="middle" fill="#222">{escape(label)}</text>'
    )
    body.append("</g>")


def _kernel_box(body: list[str], node: _Node, blk: dict[str, Any],
                entry: dict[str, Any]) -> None:
    """One block as a kernel box (kernels.py): what it computes, its
    limits, and its id in small grey text below."""
    color = color_value(entry.get("color"))
    kernel = str(blk.get("kernel", ""))
    w, h = node.w, node.h
    body.append(
        f'<g class="blk" data-id="{escape(node.id)}" '
        f'transform="translate({_num(node.x)} {_num(node.y)})">'
    )
    if kernel == "sum":
        r = min(w, h) / 2
        body.append(
            f'<circle cx="{_num(w / 2)}" cy="{_num(h / 2)}" r="{_num(r)}" '
            f'fill="#fff" stroke="{color}" stroke-width="1.6"/>'
        )
        body.append(
            f'<text x="{_num(w / 2)}" y="{_num(h / 2 + 5)}" '
            f'text-anchor="middle" font-size="14" fill="#222">Σ</text>'
        )
        signs = str(blk.get("signs", "")).replace("-", "\u2212")
        body.append(
            f'<text x="{_num(-2)}" y="{_num(-3)}" font-size="9" '
            f'fill="#444">{escape(signs)}</text>'
        )
    elif kernel in ("gain", "gain_inv"):
        body.append(
            f'<path d="M0 0 L{_num(w)} {_num(h / 2)} L0 {_num(h)} Z" '
            f'fill="#fff" stroke="{color}" stroke-width="1.6"/>'
        )
        text = kernels.transfer_lines(blk)[0]
        body.append(
            f'<text x="{_num(w * 0.4)}" y="{_num(h / 2 + 4)}" '
            f'text-anchor="middle" fill="#222">{escape(text)}</text>'
        )
    else:
        body.append(
            f'<rect width="{_num(w)}" height="{_num(h)}" fill="#fff" '
            f'stroke="{color}" stroke-width="1.6"/>'
        )
        lines = kernels.transfer_lines(blk)
        if len(lines) == 2:
            body.append(
                f'<text x="{_num(w / 2)}" y="{_num(h / 2 - 5)}" '
                f'text-anchor="middle" fill="#222">{escape(lines[0])}</text>'
            )
            body.append(
                f'<line x1="6" y1="{_num(h / 2)}" x2="{_num(w - 6)}" '
                f'y2="{_num(h / 2)}" stroke="#222" stroke-width="1"/>'
            )
            body.append(
                f'<text x="{_num(w / 2)}" y="{_num(h / 2 + 13)}" '
                f'text-anchor="middle" fill="#222">{escape(lines[1])}</text>'
            )
        else:
            body.append(
                f'<text x="{_num(w / 2)}" y="{_num(h / 2 + 4)}" '
                f'text-anchor="middle" fill="#222">{escape(lines[0])}</text>'
            )
    limits = kernels.limit_texts(blk)
    if limits is not None:
        hi, lo = limits
        body.append(
            f'<text x="{_num(w)}" y="-3" text-anchor="end" font-size="9" '
            f'fill="#a33">{escape(hi)}</text>'
        )
        body.append(
            f'<text x="{_num(w)}" y="{_num(h + 10)}" text-anchor="end" '
            f'font-size="9" fill="#a33">{escape(lo)}</text>'
        )
    body.append(
        f'<text x="0" y="{_num(h + 10)}" font-size="8" '
        f'fill="#888">{escape(node.id)}</text>'
    )
    body.append("</g>")


def _place_signals(nodes: dict[str, _Node], signals: list[dict[str, Any]],
                   kind: str, canvas_w: float, content_h: float) -> None:
    if not signals:
        return
    x = MARGIN - SIGNAL_R if kind == "input" else canvas_w - MARGIN - SIGNAL_R
    # spread the column around the content's vertical center, clear
    # of the title row
    mid = (MARGIN + 40 + content_h) / 2
    span = (BLOCK_H + GRID) * (len(signals) - 1)
    topmost = MARGIN + 46
    for i, sig in enumerate(signals):
        sid = sig.get("id", f"{kind}{i}")
        y = mid + i * (BLOCK_H + GRID) - span / 2 - SIGNAL_R
        nodes[sid] = _Node(kind, sid, x, max(y, topmost), 2 * SIGNAL_R,
                           2 * SIGNAL_R)


def _node_of(nodes: dict[str, _Node], ref: str) -> _Node | None:
    """The node a wire endpoint hangs on: the exact id (a signal), else
    the box of the block/instance the port names."""
    if ref in nodes:
        return nodes[ref]
    part = (_split_port(ref) or ("", ""))[0]
    return nodes.get(part)


def render_svg(resolved: ResolvedModel, doc: Document | None = None,
               expand: tuple[str, ...] = (), kernel_boxes: bool = False) -> str:
    """Draw one resolved model; returns the SVG document text.  With
    `expand` (instance ids, or "all") those instances are drawn
    expanded — this needs `doc`, the model set the submodels come from.
    Instances outside `expand` stay collapsed boxes.  With
    `kernel_boxes`, a block whose layout entry sets no icon is drawn as
    a kernel box (kernels.py: sum circle, gain triangle, transfer
    function, limits); blocks with an icon keep their glyph."""
    if expand:
        if doc is None:
            raise ModelError(
                "rendering expanded instances needs the model set "
                "(the submodels)"
            )
        view = flatten(doc, resolved.name)
        want = set(view.instances) if "all" in expand else set(expand)
        unknown = sorted(want - set(view.instances))
        if unknown:
            have = ", ".join(sorted(view.instances))
            raise ModelError(
                f"model {resolved.name!r} has no instance "
                f"{', '.join(repr(u) for u in unknown)} (have: {have})"
            )
        return _render_flat(resolved, view, want)
    return _render_declared(resolved, kernel_boxes)


def _render_declared(
    resolved: ResolvedModel, kernel_boxes: bool = False
) -> str:
    """The collapsed diagram: blocks, instance boxes and signals of the
    (derived-resolved) declaration; a wire to an instance hangs on its
    box."""
    model = resolved.model
    blocks = model.get("blocks", [])
    edges = model.get("edges", [])
    inputs = model.get("inputs", [])
    outputs = model.get("outputs", [])
    instances = model.get("instances", [])
    lay_blocks = _layout_blocks(model)
    lay_edges = _layout_edges(model)
    canvas = (model.get("layout") or {}).get("canvas") or {}
    grid = float(canvas.get("grid") or GRID)

    # ---- geometry ------------------------------------------------------
    pitch_x = BLOCK_W + 1.5 * grid
    nodes: dict[str, _Node] = {}
    placed: list[tuple[float, float, float, float]] = []
    for i, blk in enumerate(blocks):
        bid = blk.get("id", f"block{i}")
        entry = lay_blocks.get(bid, {})
        dflt_w, dflt_h = (
            kernels.box_size(blk)
            if kernel_boxes and not entry.get("icon")
            else (BLOCK_W, BLOCK_H)
        )
        w = float(entry.get("w") or dflt_w)
        h = float(entry.get("h") or dflt_h)
        if entry.get("x") is not None and entry.get("y") is not None:
            x, y = float(entry["x"]), float(entry["y"])
        else:
            x, y = _auto_place(i, grid, float(canvas.get("w") or 4 * pitch_x))
        nodes[bid] = _Node("block", bid, x, y, w, h)
        placed.append((x, y, w, h))
    for j, inst in enumerate(instances):
        iid = inst.get("id", f"inst{j}")
        entry = lay_blocks.get(iid, {})
        w = float(entry.get("w") or BLOCK_W)
        h = float(entry.get("h") or BLOCK_H)
        if entry.get("x") is not None and entry.get("y") is not None:
            x, y = float(entry["x"]), float(entry["y"])
        else:
            x, y = _auto_place(
                len(blocks) + j, grid, float(canvas.get("w") or 4 * pitch_x)
            )
        nodes[iid] = _Node("instance", iid, x, y, w, h)
        placed.append((x, y, w, h))

    content_w = max((x + w for x, y, w, h in placed), default=MARGIN + BLOCK_W)
    content_h = max((y + h for x, y, w, h in placed), default=MARGIN + BLOCK_H)
    canvas_w = float(canvas.get("w") or content_w + MARGIN + (2 * MARGIN if outputs else 0))
    canvas_h = float(canvas.get("h") or content_h + MARGIN)

    nodes_final: dict[str, _Node] = {}
    nodes_final.update(nodes)
    _place_signals(nodes_final, inputs, "input", canvas_w, content_h)
    _place_signals(nodes_final, outputs, "output", canvas_w, content_h)

    unknown_icons: list[str] = []

    # ---- body ----------------------------------------------------------
    body: list[str] = []
    title = escape(str(model.get("model", resolved.name)))
    reference = escape(str(model.get("reference", "")))
    body.append(
        f'<text x="{_num(MARGIN)}" y="{_num(MARGIN + 4)}" '
        f'font-size="15" font-weight="bold">{title}</text>'
    )
    if reference:
        body.append(
            f'<text x="{_num(MARGIN)}" y="{_num(MARGIN + 20)}" '
            f'fill="#666">{reference}</text>'
        )

    # edges first (under the boxes)
    for e in edges:
        src_ref = e.get("from", "")
        dst_ref = e.get("to", "")
        src = _node_of(nodes_final, src_ref)
        dst = _node_of(nodes_final, dst_ref)
        if src is None or dst is None:
            continue
        entry = lay_edges.get((src_ref, dst_ref), {})
        pts = _route(src, dst, entry, src_ref, dst_ref)
        d = "M" + " L".join(f"{_num(x)} {_num(y)}" for x, y in pts)
        body.append(f'<path class="wire" d="{d}" marker-end="url(#{ARROW})"/>')
        label = entry.get("label")
        if label:
            mx, my = pts[len(pts) // 2]
            body.append(
                f'<text x="{_num(mx + 4)}" y="{_num(my - 4)}" fill="#555">'
                f"{escape(str(label))}</text>"
            )

    # boxes: blocks, then instance boxes (same look, generic icon default)
    for blk in blocks:
        bid = blk.get("id", "")
        node = nodes_final[bid]
        entry = lay_blocks.get(bid, {})
        if kernel_boxes and not entry.get("icon"):
            _kernel_box(body, node, blk, entry)
            continue
        label = str(entry.get("label") or bid)
        _glyph(body, node, entry, label, unknown_icons)
    for j, inst in enumerate(instances):
        iid = inst.get("id", f"inst{j}")
        node = nodes_final[iid]
        entry = lay_blocks.get(iid, {})
        label = str(entry.get("label") or iid)
        _glyph(body, node, entry, label, unknown_icons)

    # signal nodes (circles on the canvas edges, labels above them so a
    # declared canvas never clips the text)
    for sig in inputs + outputs:
        sid = sig.get("id", "")
        node = nodes_final.get(sid)
        if node is None:
            continue
        cx, cy = node.center
        label = escape(str(sig.get("label") or sid))
        body.append(
            f'<circle cx="{_num(cx)}" cy="{_num(cy)}" r="{_num(SIGNAL_R)}" '
            f'fill="#fff" stroke="#333" stroke-width="1.6"/>'
        )
        body.append(
            f'<text x="{_num(cx)}" y="{_num(cy - SIGNAL_R - 4)}" '
            f'text-anchor="middle" fill="#222">{label}</text>'
        )

    return _document(resolved.name, body, unknown_icons, canvas_w, canvas_h,
                     content_h)


def _render_flat(resolved: ResolvedModel, view: FlatView,
                 expand: set[str]) -> str:
    """The expanded diagram: instance boxes opened over the submodel's
    own layout — the sub-canvas origin is the box's top-left corner, the
    scale is 1:1 (nested instances compose by offsetting)."""
    root = view.models[()]
    canvas = (root.get("layout") or {}).get("canvas") or {}
    grid = float(canvas.get("grid") or GRID)
    scope_model = view.models
    # expanding a nested instance opens its ancestors too
    effective = set(expand)
    for iid in list(expand):
        head = iid
        while "$" in head:
            head, _, _ = head.rpartition("$")
            effective.add(head)
    expand = effective

    def _canvas_of(scope: tuple[str, ...]) -> dict[str, Any]:
        return (scope_model[scope].get("layout") or {}).get("canvas") or {}

    def _grid_of(scope: tuple[str, ...]) -> float:
        return float(_canvas_of(scope).get("grid") or grid or GRID)

    def _canvas_w_of(scope: tuple[str, ...]) -> float:
        return float(_canvas_of(scope).get("w")
                     or 4 * (BLOCK_W + 1.5 * _grid_of(scope)))

    # ---- phase A: relative positions inside every scope -------------
    # a scope's own blocks first (declaration order), then its direct
    # instance boxes; missing coordinates auto-place on the scope's grid
    scope_of: dict[str, tuple[str, ...]] = {}
    inst_scope: dict[str, tuple[str, ...]] = {}
    for iid, info in view.instances.items():
        sc = (*info.parent, iid.rsplit("$", 1)[-1])
        inst_scope[iid] = sc
        for m in info.members:
            scope_of[m] = sc
    rel_block: dict[tuple[tuple[str, ...], str], tuple[float, float]] = {}
    rel_inst: dict[tuple[tuple[str, ...], str], tuple[float, float]] = {}
    for scope in scope_model:
        idx = 0
        for bid, blk in view.blocks.items():
            if scope_of.get(bid) != scope:
                continue
            declared = bid.rsplit("$", 1)[-1]
            layout = blk.get("__layout__") or {}
            if layout.get("x") is not None and layout.get("y") is not None:
                pos = (float(layout["x"]), float(layout["y"]))
            else:
                pos = _auto_place(idx, _grid_of(scope), _canvas_w_of(scope))
                idx += 1
            rel_block[(scope, declared)] = pos
        for iid, info in view.instances.items():
            if info.parent != scope:
                continue
            entry = _layout_blocks(scope_model[scope]).get(
                iid.rsplit("$", 1)[-1], {}
            )
            if entry.get("x") is not None and entry.get("y") is not None:
                pos = (float(entry["x"]), float(entry["y"]))
            else:
                pos = _auto_place(idx, _grid_of(scope), _canvas_w_of(scope))
                idx += 1
            rel_inst[(scope, iid.rsplit("$", 1)[-1])] = pos

    # ---- phase B: instance box sizes (content-driven when expanded) --
    box_size: dict[str, tuple[float, float]] = {}

    def _size_of(iid: str) -> tuple[float, float]:
        if iid not in box_size:
            info = view.instances[iid]
            entry = _layout_blocks(scope_model[info.parent]).get(
                iid.rsplit("$", 1)[-1], {}
            )
            if entry.get("w") and entry.get("h"):
                size = (float(entry["w"]), float(entry["h"]))
            elif iid in expand:
                scope = inst_scope[iid]
                prefix = "$".join(scope) + ("$" if scope else "")
                w = h = 0.0
                for (sc, declared), (x, y) in rel_block.items():
                    if sc != scope:
                        continue
                    layout = (view.blocks.get(prefix + declared)
                              or {}).get("__layout__") or {}
                    w = max(w, x + float(layout.get("w") or BLOCK_W))
                    h = max(h, y + float(layout.get("h") or BLOCK_H))
                for (psc, name), (x, y) in rel_inst.items():
                    if psc != scope:
                        continue
                    child = "$".join(psc) + ("$" if psc else "") + name
                    if child in view.instances:
                        cw, ch = _size_of(child)
                        w = max(w, x + cw)
                        h = max(h, y + ch)
                size = (max(w + MARGIN, BLOCK_W), max(h + MARGIN, BLOCK_H))
            else:
                size = (BLOCK_W, BLOCK_H)
            box_size[iid] = size
        return box_size[iid]

    # ---- phase C: absolute positions ----------------------------------
    origin: dict[tuple[str, ...], tuple[float, float]] = {(): (0.0, 0.0)}

    def _origin(scope: tuple[str, ...]) -> tuple[float, float]:
        if scope not in origin:
            parent = _origin(scope[:-1])
            x, y = rel_inst[(scope[:-1], scope[-1])]
            origin[scope] = (parent[0] + x, parent[1] + y)
        return origin[scope]

    box: dict[str, tuple[float, float, float, float]] = {}
    for iid in view.instances:
        bx, by = rel_inst[(view.instances[iid].parent,
                           iid.rsplit("$", 1)[-1])]
        pw, ph = _origin(view.instances[iid].parent)
        w, h = _size_of(iid)
        box[iid] = (pw + bx, ph + by, w, h)

    def _hidden(bid: str) -> bool:
        """A block inside a collapsed instance has no node of its own."""
        part = bid
        while "$" in part:
            head, _, _ = part.rpartition("$")
            if head in view.instances and head not in expand:
                return True
            part = head
        return False

    nodes: dict[str, _Node] = {}
    placed: list[tuple[float, float, float, float]] = []
    for bid, blk in view.blocks.items():
        if _hidden(bid):
            continue
        scope = scope_of.get(bid, ())
        ox, oy = _origin(scope)
        rx, ry = rel_block[(scope, bid.rsplit("$", 1)[-1])]
        layout = blk.get("__layout__") or {}
        w = float(layout.get("w") or BLOCK_W)
        h = float(layout.get("h") or BLOCK_H)
        nodes[bid] = _Node("block", bid, ox + rx, oy + ry, w, h)
        placed.append((ox + rx, oy + ry, w, h))
    for iid, (bx, by, bw, bh) in box.items():
        nodes[iid] = _Node("instance", iid, bx, by, bw, bh)
        placed.append((bx, by, bw, bh))

    content_w = max((x + w for x, y, w, h in placed), default=MARGIN + BLOCK_W)
    content_h = max((y + h for x, y, w, h in placed), default=MARGIN + BLOCK_H)
    canvas_w = float(canvas.get("w") or content_w + MARGIN
                     + (2 * MARGIN if view.outputs else 0))
    canvas_h = float(canvas.get("h") or content_h + MARGIN)

    nodes_final: dict[str, _Node] = {}
    nodes_final.update(nodes)
    _place_signals(nodes_final, view.inputs, "input", canvas_w, content_h)
    _place_signals(nodes_final, view.outputs, "output", canvas_w, content_h)

    # a wire endpoint: the deepest collapsed ancestor box of its block,
    # else the block node itself, else a top signal node
    def _endpoint(ref: str) -> _Node | None:
        if ref in nodes_final:
            return nodes_final[ref]
        part = (_split_port(ref) or ("", ""))[0]
        if part in nodes_final:
            return nodes_final[part]
        prefixes: list[str] = []
        head = part
        while "$" in head:
            head, _, _ = head.rpartition("$")
            prefixes.append(head)
        for ancestor in prefixes:  # innermost first
            if ancestor in view.instances and ancestor not in expand:
                return nodes_final.get(ancestor)
        return None

    def _inst_entry(iid: str) -> dict[str, Any]:
        info = view.instances[iid]
        return _layout_blocks(scope_model[info.parent]).get(
            iid.rsplit("$", 1)[-1], {}
        )

    # ---- body ----------------------------------------------------------
    body: list[str] = []
    title = escape(str(root.get("model", resolved.name)))
    reference = escape(str(root.get("reference", "")))
    body.append(
        f'<text x="{_num(MARGIN)}" y="{_num(MARGIN + 4)}" '
        f'font-size="15" font-weight="bold">{title}</text>'
    )
    if reference:
        body.append(
            f'<text x="{_num(MARGIN)}" y="{_num(MARGIN + 20)}" '
            f'fill="#666">{reference}</text>'
        )

    def _scope_layout_edges(scope: tuple[str, ...]
                            ) -> dict[tuple[str, str], dict[str, Any]]:
        return _layout_edges(scope_model[scope])

    for fe in view.edges:
        src = _endpoint(fe.from_ref)
        dst = _endpoint(fe.to_ref)
        if src is None or dst is None or src is dst:
            continue  # a wire hidden inside one collapsed box
        entry = _layout_edges(scope_model[fe.scope]).get(fe.key, {})
        off = _origin(fe.scope)
        moved = dict(entry)
        if entry.get("points"):
            moved["points"] = [
                {"x": float(p["x"]) + off[0], "y": float(p["y"]) + off[1]}
                for p in entry["points"]
            ]
        pts = _route(src, dst, moved, fe.from_ref, fe.to_ref)
        d = "M" + " L".join(f"{_num(x)} {_num(y)}" for x, y in pts)
        body.append(f'<path class="wire" d="{d}" marker-end="url(#{ARROW})"/>')
        label = entry.get("label")
        if label:
            mx, my = pts[len(pts) // 2]
            body.append(
                f'<text x="{_num(mx + 4)}" y="{_num(my - 4)}" fill="#555">'
                f"{escape(str(label))}</text>"
            )

    # expanded instance frames (over the wires; fill none so crossing
    # wires stay visible) with their label and the submodel's name
    for iid in sorted(expand):
        if iid not in box:
            continue
        bx, by, bw, bh = box[iid]
        info = view.instances[iid]
        entry = _inst_entry(iid)
        color = color_value(entry.get("color"))
        body.append(
            f'<g transform="translate({_num(bx)} {_num(by)})">'
        )
        body.append(
            f'<rect width="{_num(bw)}" height="{_num(bh)}" rx="8" '
            f'fill="none" stroke="{color}" stroke-width="1.4" '
            f'stroke-dasharray="6 3"/>'
        )
        label = escape(str(entry.get("label") or iid.rsplit("$", 1)[-1]))
        body.append(
            f'<text x="{_num(MARGIN / 2)}" y="{_num(MARGIN / 2 + 4)}" '
            f'font-weight="bold" fill="#222">{label}</text>'
        )
        body.append(
            f'<text x="{_num(MARGIN / 2)}" y="{_num(MARGIN / 2 + 18)}" '
            f'fill="#666">{escape(info.model)}</text>'
        )
        body.append("</g>")

    # boxes: visible blocks, then collapsed instance boxes
    unknown_icons: list[str] = []
    for bid, blk in view.blocks.items():
        node = nodes.get(bid)
        if node is None:
            continue
        layout = blk.get("__layout__") or {}
        label = str(layout.get("label") or bid.rsplit("$", 1)[-1])
        _glyph(body, node, layout, label, unknown_icons)
    for iid, (bx, by, bw, bh) in box.items():
        if iid in expand:
            continue
        info = view.instances[iid]
        entry = _inst_entry(iid)
        node = _Node("instance", iid, bx, by, bw, bh)
        label = str(entry.get("label") or iid.rsplit("$", 1)[-1])
        _glyph(body, node, entry, label, unknown_icons)

    for sig in view.inputs + view.outputs:
        sid = sig.get("id", "")
        node = nodes_final.get(sid)
        if node is None:
            continue
        cx, cy = node.center
        label = escape(str(sig.get("label") or sid))
        body.append(
            f'<circle cx="{_num(cx)}" cy="{_num(cy)}" r="{_num(SIGNAL_R)}" '
            f'fill="#fff" stroke="#333" stroke-width="1.6"/>'
        )
        body.append(
            f'<text x="{_num(cx)}" y="{_num(cy - SIGNAL_R - 4)}" '
            f'text-anchor="middle" fill="#222">{label}</text>'
        )

    return _document(resolved.name, body, unknown_icons, canvas_w, canvas_h,
                     content_h)


def _document(name: str, body: list[str], unknown_icons: list[str],
              canvas_w: float, canvas_h: float,
              content_h: float) -> str:
    """The SVG document around a drawn body (deterministic output)."""
    # unknown icons note at the bottom of the drawing
    if unknown_icons:
        names = ", ".join(unknown_icons)
        note_y = content_h + MARGIN + NOTE_H - 6
        canvas_h = max(canvas_h, note_y + MARGIN - 6)
        body.append(
            f'<text x="{_num(MARGIN)}" y="{_num(note_y)}" fill="#a00">'
            f"unknown icons (drawn as generic): {escape(names)}</text>"
        )
    head = [
        "<defs>",
        (
            f'<marker id="{ARROW}" viewBox="0 0 10 10" refX="9" refY="5" '
            f'markerWidth="7" markerHeight="7" orient="auto-start-reverse">'
            f'<path d="M0 0 L10 5 L0 10 Z" fill="#333"/></marker>'
        ),
        "</defs>",
        "<style>",
        ".glyph{fill:none;stroke:currentColor;stroke-width:4;"
        "stroke-linecap:round;stroke-linejoin:round}",
        ".glyph-thick{fill:none;stroke:currentColor;stroke-width:9}",
        ".glyph-fill{fill:currentColor;stroke:none}",
        ".glyph-label{fill:currentColor;stroke:none;font-size:30px;"
        "font-weight:bold;text-anchor:middle}",
        ".wire{fill:none;stroke:#333;stroke-width:1.6}",
        "</style>",
    ]
    svg_open = (
        f'<svg xmlns="http://www.w3.org/2000/svg" '
        f'width="{_num(canvas_w)}" height="{_num(canvas_h)}" '
        f'viewBox="0 0 {_num(canvas_w)} {_num(canvas_h)}" '
        f'font-family="sans-serif" font-size="11">'
    )
    return "\n".join([svg_open, *head, *body, "</svg>"]) + "\n"
