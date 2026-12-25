# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""The imported PSS/E case balances at the voltages printed in the RAW.

``bangladesh_1995`` was converted from a PSS/E RAW file that is not kept
here.  The solved
``vm`` / ``va_deg`` of the case are an independent check of loads,
impedances, ratios and shunts: a misread field leaves MW of mismatch.
"""

# pylint: disable=missing-function-docstring
from __future__ import annotations

import cmath
import json
import math
from collections import defaultdict
from pathlib import Path
from typing import Any

import pytest

CASES = Path(__file__).resolve().parents[2] / "cases"


def _mismatch(case: dict[str, Any]) -> dict[int, complex]:
    """Bus mismatch [MVA]; P only where a unit holds the voltage."""
    base = case["options"]["s_base"]
    bus = {b["uid"]: b for b in case["bus_array"]}
    v = {u: cmath.rect(b["vm"], math.radians(b["va_deg"])) for u, b in bus.items()}
    s: dict[int, complex] = defaultdict(complex)
    for u, b in bus.items():
        s[u] += abs(v[u]) ** 2 * complex(b.get("g_shunt", 0), -b.get("b_shunt", 0))
    for ln in case["line_array"]:
        a, b = ln["bus_a"], ln["bus_b"]
        t = cmath.rect(ln.get("tap", 1.0), math.radians(ln.get("shift", 0.0)))
        y = 1.0 / complex(ln["r"], ln["x"])
        half = 0.5j * ln.get("b", 0.0)
        ia = (y + half) / abs(t) ** 2 * v[a] - y / t.conjugate() * v[b]
        ib = (y + half) * v[b] - y / t * v[a]
        s[a] += v[a] * ia.conjugate() * base
        s[b] += v[b] * ib.conjugate() * base
    for d in case["demand_array"]:
        s[d["bus"]] += complex(d["p"], d["q"])
    held = set()
    for g in case["generator_array"]:
        s[g["bus"]] -= complex(g["pgen"], g.get("qgen", 0.0))
        if "v_set" in g:
            held.add(g["bus"])
    slack = {u for u, b in bus.items() if b.get("type") == "slack"}
    return {
        u: complex(s[u].real, 0.0 if u in held else s[u].imag)
        for u in bus
        if u not in slack
    }


@pytest.mark.parametrize(
    ("name", "tol"),
    [
        ("bangladesh_1995/bangladesh_1995_NB", 0.12),
    ],
)
def test_balance_at_the_raw_voltages(name: str, tol: float) -> None:
    case = json.loads((CASES / f"{name}.net.json").read_text(encoding="utf-8"))
    worst = max(abs(d) for d in _mismatch(case).values())
    assert worst < tol  # MVA
    # a wrong reading would show: 1 % on one load is more than the tolerance
    big = max(case["demand_array"], key=lambda d: d["p"])
    big["p"] *= 1.01
    assert max(abs(d) for d in _mismatch(case).values()) > tol
