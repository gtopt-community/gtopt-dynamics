# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Canonical icon registry and named color palette of the models.json
graphic layer (docs/models-json.md).

The registry is the single source the exporter draws from: every key
maps to hand-drawn glyph markup in a 100x100 unit box (stroked with
``currentColor``, filled none).  The loader accepts any icon string; a
key that is not here renders as ``generic`` and is listed in the SVG's
"unknown icons" note at the end of the drawing.
"""

from __future__ import annotations

#: Canonical icon keys -> glyph markup (100x100 box).
ICONS: dict[str, str] = {
    # synchronous machines: round rotor / salient poles / classical
    "machine_round": (
        '<circle cx="50" cy="50" r="36"/>'
        '<text x="50" y="58" class="glyph-label">M</text>'
    ),
    "machine_salient": (
        '<circle cx="50" cy="50" r="36"/>'
        '<line x1="50" y1="8" x2="50" y2="22"/>'
        '<line x1="50" y1="78" x2="50" y2="92"/>'
        '<line x1="8" y1="50" x2="22" y2="50"/>'
        '<line x1="78" y1="50" x2="92" y2="50"/>'
        '<text x="50" y="58" class="glyph-label">M</text>'
    ),
    "machine_cls": (
        '<circle cx="50" cy="50" r="36"/>'
        '<text x="50" y="58" class="glyph-label">G</text>'
    ),
    # turbines: casing trapezoid + a distinguisher
    "turbine_steam": (
        '<path d="M14 30 L74 42 L74 58 L14 70 Z"/>'
        '<line x1="74" y1="50" x2="90" y2="50"/>'
        '<line x1="24" y1="42" x2="62" y2="49"/>'
        '<line x1="24" y1="58" x2="62" y2="51"/>'
    ),
    "turbine_hydro": (
        '<path d="M14 30 L74 42 L74 58 L14 70 Z"/>'
        '<line x1="74" y1="50" x2="90" y2="50"/>'
        '<path d="M40 44 c-6 8 -6 12 0 15 c6 -3 6 -7 0 -15 Z"/>'
    ),
    "turbine_gas": (
        '<path d="M14 30 L74 42 L74 58 L14 70 Z"/>'
        '<line x1="74" y1="50" x2="90" y2="50"/>'
        '<path d="M40 60 c-8 -6 -4 -14 0 -18 c1 5 4 6 4 10 c4 -2 5 -6 4 -10'
        ' c6 6 6 14 -8 18 Z"/>'
    ),
    "turbine_wind": (
        '<path d="M14 30 L74 42 L74 58 L14 70 Z"/>'
        '<line x1="74" y1="50" x2="90" y2="50"/>'
        '<circle cx="42" cy="50" r="4"/>'
        '<line x1="42" y1="50" x2="42" y2="28"/>'
        '<line x1="42" y1="50" x2="61" y2="61"/>'
        '<line x1="42" y1="50" x2="23" y2="61"/>'
    ),
    # controls
    "governor": (
        '<circle cx="50" cy="50" r="36"/>'
        '<text x="50" y="58" class="glyph-label">R%</text>'
    ),
    "exciter": (
        '<rect x="16" y="28" width="68" height="44"/>'
        '<text x="50" y="57" class="glyph-label">E</text>'
    ),
    "avr": (
        '<rect x="16" y="28" width="68" height="44"/>'
        '<text x="50" y="57" class="glyph-label">+V</text>'
    ),
    "pss": (
        '<path d="M50 16 L88 78 L12 78 Z"/>'
        '<text x="50" y="68" class="glyph-label">~</text>'
    ),
    # network
    "bus": (
        '<line x1="50" y1="8" x2="50" y2="92" class="glyph-thick"/>'
        '<line x1="26" y1="30" x2="74" y2="30"/>'
        '<line x1="26" y1="70" x2="74" y2="70"/>'
    ),
    "line": '<text x="50" y="62" class="glyph-label">Z</text>',
    "transformer": (
        '<circle cx="36" cy="50" r="24"/>'
        '<circle cx="64" cy="50" r="24"/>'
    ),
    "breaker": (
        '<rect x="22" y="22" width="56" height="56"/>'
        '<line x1="30" y1="30" x2="70" y2="70"/>'
        '<line x1="70" y1="30" x2="30" y2="70"/>'
    ),
    # loads and units
    "load": (
        '<rect x="20" y="30" width="60" height="40"/>'
        '<line x1="4" y1="50" x2="26" y2="50"/>'
        '<path d="M26 44 L38 50 L26 56 Z" class="glyph-fill"/>'
    ),
    "motor": (
        '<circle cx="50" cy="50" r="36"/>'
        '<text x="50" y="58" class="glyph-label">M</text>'
    ),
    "svc": '<text x="50" y="62" class="glyph-label">&#916;Q</text>',
    "inverter": (
        '<rect x="14" y="26" width="72" height="48"/>'
        '<line x1="34" y1="34" x2="34" y2="66"/>'
        '<line x1="66" y1="34" x2="66" y2="66"/>'
        '<line x1="34" y1="50" x2="66" y2="50"/>'
        '<line x1="20" y1="26" x2="26" y2="20"/>'
        '<line x1="80" y1="26" x2="74" y2="20"/>'
        '<line x1="20" y1="74" x2="26" y2="80"/>'
        '<line x1="80" y1="74" x2="74" y2="80"/>'
    ),
    "battery": (
        '<rect x="30" y="18" width="40" height="52"/>'
        '<line x1="40" y1="70" x2="60" y2="70"/>'
        '<line x1="50" y1="64" x2="50" y2="76"/>'
        '<line x1="30" y1="30" x2="70" y2="30"/>'
        '<line x1="30" y1="46" x2="70" y2="46"/>'
        '<line x1="50" y1="6" x2="50" y2="14"/>'
        '<line x1="50" y1="86" x2="50" y2="94"/>'
    ),
    "solar": (
        '<path d="M22 38 L66 38 L78 74 L34 74 Z"/>'
        '<line x1="30" y1="50" x2="70" y2="50"/>'
        '<line x1="34" y1="62" x2="74" y2="62"/>'
        '<line x1="42" y1="38" x2="48" y2="74"/>'
        '<line x1="56" y1="38" x2="62" y2="74"/>'
    ),
    # fallback
    "generic": (
        '<rect x="18" y="18" width="64" height="64" rx="10"/>'
        '<text x="50" y="60" class="glyph-label">?</text>'
    ),
}

#: The named colors of the format (validated by the C++ loader); the
#: exporter maps them to concrete strokes.
NAMED_COLORS: dict[str, str] = {
    "red": "#d62728",
    "orange": "#ff7f0e",
    "yellow": "#b89a00",
    "green": "#2ca02c",
    "cyan": "#17becf",
    "blue": "#1f77b4",
    "purple": "#9467bd",
    "magenta": "#e377c2",
    "gray": "#7f7f7f",
    "black": "#000000",
    "white": "#ffffff",
}

#: The icon every block gets when its key is not in the registry, and
#: which never appears in the "unknown icons" list.
FALLBACK_ICON = "generic"


def color_value(color: str | None, default: str = "#444444") -> str:
    """Resolve a format color (#rrggbb or palette name) to #rrggbb."""
    if not color:
        return default
    if color.startswith("#"):
        return color
    return NAMED_COLORS.get(color, default)
