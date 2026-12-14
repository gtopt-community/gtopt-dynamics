# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""draw_models: models.json block diagrams as SVG.

    python -m tools.draw_models model.json -o model.svg

The package mirrors the C++ loader's rules (docs/models-json.md):
derived models resolve from their base (chains, cycle and depth-cap
checks included), the layout inherits field-wise, and icon keys
outside the canonical registry (registry.ICONS) draw the ``generic``
glyph and are listed at the bottom of the SVG.
"""

from __future__ import annotations

from .registry import FALLBACK_ICON, ICONS, NAMED_COLORS, color_value
from .resolve import (
    FORMAT,
    MAX_DERIVATION_DEPTH,
    MAX_INSTANCE_DEPTH,
    Document,
    FlatView,
    ModelError,
    ResolvedModel,
    flatten,
    load_files,
)
from .render import render_svg

__all__ = [
    "Document",
    "FALLBACK_ICON",
    "FORMAT",
    "FlatView",
    "ICONS",
    "MAX_DERIVATION_DEPTH",
    "MAX_INSTANCE_DEPTH",
    "ModelError",
    "NAMED_COLORS",
    "ResolvedModel",
    "color_value",
    "flatten",
    "load_files",
    "render_svg",
]
