#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""List the units the validator warns about as ``status.online_zero_mw``.

The same rule as ``CaseValidator::online_zero_mw`` (source/validate_case.cpp),
over the case JSONs, without the engine: a generator with

- a rotating synchronous machine model (GENCLS with H > 0 or
  ``infinite_inertia``, GENROU, GENSAL, GENROE, GENSAE, sixth order),
- no converter model (REGC_A / B / C, VSC or LCC HVDC terminal),
- ``pgen`` = 0 (absent = 0, as the network parser reads it),
- not on a ``slack`` bus,
- ``active`` unset (absent or null)

is online at 0 MW, spinning.  Each dyn file that names its ``network`` is
one case (event-only side-cars name none and are skipped).

    tools/scan_online_zero_mw.py [CASES_DIR ...]   # default: cases/

One ``dyn: generator (uid, bus, models)`` line per unit; exit 1 when any.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import Any

SYNCHRONOUS = (
    "gencls_array",
    "genrou_array",
    "gensal_array",
    "genroe_array",
    "gensae_array",
    "sixth_array",
)
CONVERTER = {
    "regca_array": ("generator",),
    "regcb_array": ("generator",),
    "regcc_array": ("generator",),
    "vsc_hvdc_array": ("generator_a", "generator_b"),
    "lcc_hvdc_array": ("generator_r", "generator_i"),
}


def _read(path: Path) -> dict[str, Any] | None:
    try:
        doc = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, UnicodeDecodeError, json.JSONDecodeError):
        return None
    return doc if isinstance(doc, dict) else None


def _records(dyn: dict[str, Any], array: str) -> list[dict[str, Any]]:
    v = dyn.get(array) or []
    return [r for r in v if isinstance(r, dict)] if isinstance(v, list) else []


def flagged(net: dict[str, Any], dyn: dict[str, Any]) -> list[dict[str, Any]]:
    """The generators of *net* the rule warns about, with their models."""
    models: dict[int, list[str]] = {}
    converter: set[int] = set()
    infinite: set[int] = set()
    synchronous: set[int] = set()
    for array in SYNCHRONOUS:
        for r in _records(dyn, array):
            g = int(r["generator"])
            models.setdefault(g, []).append(array.removesuffix("_array"))
            if (
                array == "gencls_array"
                and float(r.get("h", 0.0) or 0.0) == 0.0
                and not r.get("infinite_inertia")
            ):
                infinite.add(g)
            synchronous.add(g)
    for array, refs in CONVERTER.items():
        for r in _records(dyn, array):
            for k in refs:
                if r.get(k) is not None:
                    converter.add(int(r[k]))
    for r in _records(dyn, "playback_array"):
        infinite.add(int(r["generator"]))
    slack = {
        int(b["uid"])
        for b in net.get("bus_array") or []
        if str(b.get("type") or "").lower() == "slack"
    }
    out = []
    for g in net.get("generator_array") or []:
        uid = int(g["uid"])
        if (
            g.get("active") is not None
            or float(g.get("pgen", 0.0) or 0.0) != 0.0
            or uid not in synchronous
            or uid in infinite
            or uid in converter
            or int(g["bus"]) in slack
        ):
            continue
        out.append(
            {
                "name": g.get("name"),
                "uid": uid,
                "bus": int(g["bus"]),
                "models": models.get(uid, []),
            }
        )
    return out


def scan(roots: list[Path]) -> list[tuple[Path, Path, dict[str, Any]]]:
    """Every (dyn file, network file, flagged unit) under *roots*."""
    hits = []
    for root in roots:
        for dyn_path in sorted(root.rglob("*.json")):
            dyn = _read(dyn_path)
            if dyn is None or not isinstance(dyn.get("network"), str):
                continue
            net_path = (dyn_path.parent / dyn["network"]).resolve()
            net = _read(net_path)
            if net is None:
                continue
            for unit in flagged(net, dyn):
                hits.append((dyn_path, net_path, unit))
    return hits


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("roots", nargs="*", type=Path, default=[Path("cases")])
    args = ap.parse_args(argv)
    hits = scan(args.roots)
    for dyn_path, net_path, u in hits:
        print(
            f"{dyn_path}: {u['name']} (uid {u['uid']}, bus {u['bus']}, "
            f"{'+'.join(u['models'])}; network {net_path.name})"
        )
    return 1 if hits else 0


if __name__ == "__main__":
    sys.exit(main())
