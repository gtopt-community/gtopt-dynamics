# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Typical parameter bands (data/param_bands.json): WARNING outside a
band, INFO for a band whose source is still unverified; never errors."""

from __future__ import annotations

import math
from collections.abc import Iterable, Iterator, Mapping
from typing import Any

from gtopt_shared.checks import Finding, Severity

from gtopt_stability_checks._common import finding, load_data

CHECK_ID = "param_bands"


def load_bands(table: Mapping[str, Any] | None = None) -> list[dict[str, Any]]:
    """The bands of *table* (default: the shipped table)."""
    data = load_data("param_bands.json") if table is None else table
    bands: list[dict[str, Any]] = list(data["bands"])
    for b in bands:
        if not b.get("source"):
            raise ValueError(f"band {b.get('field')!r} has no source")
        if not b["min"] < b["max"]:
            raise ValueError(f"band {b['field']!r}: min must be < max")
    return bands


def check_bands(
    dyn: Mapping[str, Any], bands: Iterable[Mapping[str, Any]]
) -> Iterator[Finding]:
    """A WARNING per record field outside its band."""
    for b in bands:
        for model in b["models"]:
            for rec in dyn.get(f"{model}_array", []) or []:
                value = rec.get(b["field"])
                if not isinstance(value, (int, float)) or isinstance(value, bool):
                    continue
                if math.isfinite(value) and b["min"] <= value <= b["max"]:
                    continue
                unit = b["unit"]
                unverified = b.get("status") == "unverified"
                yield finding(
                    CHECK_ID,
                    Severity.INFO if unverified else Severity.WARNING,
                    f"{model}_array[uid={rec.get('uid')} '{rec.get('name', '')}']"
                    f".{b['field']} = {value} {unit} outside the typical "
                    f"{b['min']} .. {b['max']} {unit}"
                    f"{' (unverified band)' if unverified else ''} ({b['source']})",
                    action="check the data source and its base (machine MVA)",
                )
