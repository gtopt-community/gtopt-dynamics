# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Operator diagrams: the ``<case>.diagram.json`` side-car of pf2gtopt.

The side-car (format ``gtopt-diagram`` v1) carries the PowerFactory
pages of a case: symbols keyed by gtopt element (``array`` + ``uid``),
connector polylines and GPS.  A national case is tens of MB, so the
GUI gets an index (pages, which elements each page draws, GPS) and then
one page at a time.  Parsed files are cached per path and mtime.
"""

from __future__ import annotations

import json
import shutil
from functools import lru_cache
from pathlib import Path
from typing import Any

from pydantic import BaseModel, Field

JsonDict = dict[str, Any]

DIAGRAM_FILE = "diagram.json"
DIAGRAM_FORMAT = "gtopt-diagram"


class DiagramError(ValueError):
    """Unreadable or foreign diagram file."""


class PageInfo(BaseModel):
    """One page of the index."""

    id: str
    name: str
    kind: str
    substation: str | None = None
    symbols: int = 0
    #: "<array>:<uid>" of every gtopt element the page draws
    elements: list[str] = Field(default_factory=list)


class DiagramIndex(BaseModel):
    """Everything but the drawings."""

    source: JsonDict | None = None
    coordinates: JsonDict | None = None
    pages: list[PageInfo]
    geo: JsonDict | None = None
    coverage: JsonDict | None = None


def side_car_candidates(case_dir: Path, names: list[str]) -> list[Path]:
    """``<stem>.diagram.json`` for each case file name (first match wins)."""
    out = []
    for name in names:
        stem = name
        for suffix in (".dyn.json", ".net.json", ".json"):
            if stem.endswith(suffix):
                stem = stem[: -len(suffix)]
                break
        out.append(case_dir / f"{stem}.diagram.json")
    return out


def copy_side_car(case_dir: Path, names: list[str], dest: Path) -> bool:
    """Copy the case's diagram (if any) to ``dest/diagram.json``."""
    for cand in side_car_candidates(case_dir, names):
        if cand.is_file() and not cand.is_symlink():
            shutil.copyfile(cand, dest / DIAGRAM_FILE)
            return True
    return False


@lru_cache(maxsize=4)
def _load(path: str, mtime_ns: int) -> JsonDict:
    del mtime_ns  # part of the cache key only
    try:
        data = json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, ValueError) as exc:
        raise DiagramError(f"{Path(path).name}: {exc}") from exc
    if not isinstance(data, dict) or data.get("format") != DIAGRAM_FORMAT:
        raise DiagramError(f"{Path(path).name} is not a {DIAGRAM_FORMAT} file")
    if not isinstance(data.get("pages"), list):
        raise DiagramError(f"{Path(path).name} has no pages")
    return data


def load_diagram(path: Path) -> JsonDict:
    """The parsed side-car (cached while the file is unchanged)."""
    return _load(str(path), path.stat().st_mtime_ns)


def _element_key(element: Any) -> str | None:
    if not isinstance(element, dict):
        return None
    array, uid = element.get("array"), element.get("uid")
    if not isinstance(array, str) or not isinstance(uid, int):
        return None
    return f"{array}:{uid}"


def diagram_index(path: Path) -> DiagramIndex:
    """Pages with the elements they draw, plus GPS and coverage."""
    data = load_diagram(path)
    pages = []
    for page in data["pages"]:
        symbols = page.get("symbols") or []
        keys = {_element_key(s.get("element")) for s in symbols}
        keys |= {_element_key(c.get("element")) for c in page.get("connectors") or []}
        pages.append(
            PageInfo(
                id=str(page.get("id")),
                name=str(page.get("name") or page.get("id")),
                kind=str(page.get("kind") or "network"),
                substation=page.get("substation"),
                symbols=len(symbols),
                elements=sorted(k for k in keys if k),
            )
        )
    return DiagramIndex(
        source=data.get("source"),
        coordinates=data.get("coordinates"),
        pages=pages,
        geo=data.get("geo"),
        coverage=data.get("coverage"),
    )


def diagram_page(path: Path, page_id: str) -> JsonDict:
    """One page with its symbols and connectors."""
    for page in load_diagram(path)["pages"]:
        if str(page.get("id")) == page_id:
            return dict(page)
    raise DiagramError(f"no page {page_id}")
