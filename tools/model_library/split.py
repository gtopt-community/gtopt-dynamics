# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Split a ``gtopt_dyn --dump-models`` document into library files.

One file per model, ``library/models/<Package>/<model>.json``.  The
graph members come from the dump, verbatim (never edited by hand: the
C++ table, and after the move the library file, is the source); an
existing file's ``layout`` is kept, so re-exporting never loses the
drawing.  Empty optional members of the dump are dropped for
readability (the loader reads an absent member as empty).
"""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any

from .meta import apply_meta
from .paths import FORMAT, REGISTRY, model_file, package_of

#: Members the dump writes even when empty, dropped when empty.
_DROP_EMPTY = ("instances", "param_overrides", "choices")


def _clean(value: Any) -> Any:
    """Drop the empty optional members (recursively)."""
    if isinstance(value, dict):
        return {
            k: _clean(v)
            for k, v in value.items()
            if not (k in _DROP_EMPTY and v in ([], {}, None))
        }
    if isinstance(value, list):
        return [_clean(v) for v in value]
    return value


def roles(registry: Path = REGISTRY) -> dict[str, str]:
    """Registry role of every dynamic model, by name."""
    reg = json.loads(registry.read_text(encoding="utf-8"))
    out: dict[str, str] = {}
    for doc in reg["documents"]:
        for m in doc["models"]:
            out[m["name"]] = m.get("role", "")
    return out


def write_model_file(path: Path, definition: dict[str, Any]) -> None:
    """One model per file, 2-space JSON, keys in the dump's order."""
    path.parent.mkdir(parents=True, exist_ok=True)
    doc = {"format": FORMAT, "model_array": [definition]}
    path.write_text(
        json.dumps(doc, indent=2, ensure_ascii=False) + "\n", encoding="utf-8"
    )


def read_model_file(path: Path) -> dict[str, Any]:
    """The single model definition of a library file."""
    doc = json.loads(path.read_text(encoding="utf-8"))
    if doc.get("format") != FORMAT or len(doc.get("model_array", [])) != 1:
        raise ValueError(f"{path}: not a one-model {FORMAT} file")
    return dict(doc["model_array"][0])


def split(dump: Path, registry: Path = REGISTRY) -> list[Path]:
    """Write (or refresh) the library file of every model of the dump;
    returns the files written.  A model with native hooks (fanout /
    init_finish) stays compiled: it cannot load as data, so it gets no
    library file."""
    doc = json.loads(dump.read_text(encoding="utf-8"))
    if doc.get("format") != FORMAT:
        raise ValueError(f"{dump}: format {doc.get('format')!r}, not {FORMAT}")
    role_of = roles(registry)
    written = []
    for raw in doc["model_array"]:
        definition = _clean(raw)
        if definition.get("fanout") or definition.get("init_finish"):
            continue  # native hooks: the model stays compiled (REPC_A)
        name = definition["model"]
        apply_meta(definition)
        path = model_file(package_of(role_of.get(name, "")), name)
        if path.exists():
            old = read_model_file(path)
            if "layout" in old:
                definition["layout"] = old["layout"]
            if "meta" in old and "meta" not in definition:
                definition["meta"] = old["meta"]
        write_model_file(path, definition)
        written.append(path)
    return written
