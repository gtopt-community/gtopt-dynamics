# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Schematic positions of the buses (no map: the cases carry no coordinates).

A deterministic force-directed layout (Fruchterman-Reingold, circular
start) in a unit box; positions the user drags are saved in the workspace
and take precedence.  Buses with ``longitude`` / ``latitude`` (if a
future schema has them) keep their geographic position.
"""

from __future__ import annotations

import math
from typing import Any

import numpy as np

from .schema import JsonDict


def force_layout(
    n: int, edges: list[tuple[int, int]], iterations: int = 300
) -> np.ndarray[Any, np.dtype[np.float64]]:
    """Positions in [0, 1]^2 for ``n`` nodes."""
    if n == 0:
        return np.zeros((0, 2))
    if n == 1:
        return np.array([[0.5, 0.5]])
    angle = np.linspace(0.0, 2.0 * math.pi, n, endpoint=False)
    pos = np.column_stack([np.cos(angle), np.sin(angle)])
    k = 1.0 / math.sqrt(n)
    temp = 0.1
    for _ in range(iterations):
        delta = pos[:, None, :] - pos[None, :, :]
        dist = np.maximum(np.linalg.norm(delta, axis=-1), 1e-6)
        disp = np.sum(delta / dist[..., None] * (k * k / dist)[..., None], axis=1)
        for a, b in edges:
            d = pos[a] - pos[b]
            length = max(float(np.linalg.norm(d)), 1e-6)
            f = d / length * (length * length / k)
            disp[a] -= f
            disp[b] += f
        norm = np.maximum(np.linalg.norm(disp, axis=1), 1e-9)
        pos += disp / norm[:, None] * np.minimum(norm, temp)[:, None]
        temp = max(temp * 0.98, 0.002)
    lo, hi = pos.min(axis=0), pos.max(axis=0)
    span = np.where(hi - lo > 1e-9, hi - lo, 1.0)
    out: np.ndarray[Any, np.dtype[np.float64]] = 0.05 + 0.9 * (pos - lo) / span
    return out


def bus_positions(network: JsonDict, saved: JsonDict | None) -> dict[str, Any]:
    """``{"mode": "schematic"|"geo", "buses": {uid: [x, y]}}``."""
    buses = network.get("bus_array") or []
    if buses and all("longitude" in b and "latitude" in b for b in buses):
        return {
            "mode": "geo",
            "buses": {
                str(b["uid"]): [float(b["longitude"]), float(b["latitude"])]
                for b in buses
            },
        }
    index = {b["uid"]: i for i, b in enumerate(buses)}
    edges = [
        (index[ln["bus_a"]], index[ln["bus_b"]])
        for ln in network.get("line_array") or []
        if ln.get("bus_a") in index and ln.get("bus_b") in index
    ]
    pos = force_layout(len(buses), edges)
    out = {
        str(b["uid"]): [float(pos[i, 0]), float(pos[i, 1])] for i, b in enumerate(buses)
    }
    saved_buses = (saved or {}).get("buses") or {}
    for uid, xy in saved_buses.items():
        if uid in out and isinstance(xy, list) and len(xy) == 2:
            out[uid] = [float(xy[0]), float(xy[1])]
    return {"mode": "schematic", "buses": out}
