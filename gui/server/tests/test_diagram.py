# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Operator diagram side-car: copy on open, index, pages, export."""

# pylint: disable=missing-function-docstring,redefined-outer-name
from __future__ import annotations

import io
import json
import shutil
import zipfile
from pathlib import Path
from typing import Any

import pytest
from fastapi.testclient import TestClient

from stabgui.config import Settings
from stabgui.diagram import (
    DiagramError,
    diagram_index,
    diagram_page,
    load_diagram,
    side_car_candidates,
)
from stabgui.workspace import describe_case


def synthetic_diagram() -> dict[str, Any]:
    """Two pages over the Kundur buses B1 / B5 (synthetic, not operator data)."""
    bus = {"class": "bus", "array": "bus_array", "uid": 1, "name": "B1"}
    gen = {"class": "generator", "array": "generator_array", "uid": 1, "name": "G1"}
    tr = {"class": "transformer", "array": "line_array", "uid": 11, "name": "T1"}
    return {
        "format": "gtopt-diagram",
        "version": 1,
        "source": {"format": "synthetic"},
        "coordinates": {"y_axis": "down"},
        "pages": [
            {
                "id": "10",
                "name": "S/E UNO 20 kV",
                "kind": "substation",
                "substation": "S/E UNO",
                "extent": [0, 0, 100, 60],
                "symbols": [
                    {"id": "1", "symbol": "TermStrip", "x": 50, "y": 30, "rot": 0,
                     "w": 2, "h": 1, "element": bus},
                    {"id": "2", "symbol": "d_sym", "x": 50, "y": 10, "rot": 0,
                     "w": 1, "h": 1, "element": gen},
                    {"id": "3", "symbol": "__HGRAF__", "x": 0, "y": 0, "rot": 0,
                     "w": 1, "h": 1, "element": None},
                ],
                "connectors": [
                    {"id": "4", "points": [[50, 14], [50, 30]], "from": "2", "to": "1",
                     "element": gen},
                    {"id": "5", "points": [[60, 30], [60, 50]], "from": "1", "to": None,
                     "element": tr},
                ],
            },
            {"id": "20", "name": "Overview", "kind": "network", "symbols": [],
             "connectors": []},
        ],
        "geo": {"substations": [{"name": "S/E UNO", "lat": -33.4, "lon": -70.6,
                                 "buses": [1]}], "buses": []},
        "coverage": {"symbols": 3},
    }  # fmt: skip


@pytest.fixture
def case_with_diagram(settings: Settings, tmp_path: Path) -> Path:
    case = tmp_path / "k2a_diagram"
    shutil.copytree(settings.cases_root / "kundur_k2a", case)
    (case / "k2a.diagram.json").write_text(json.dumps(synthetic_diagram()))
    return case


def test_side_car_names(tmp_path: Path) -> None:
    names = ["a.dyn.json", "b.net.json", "c.json", "plain"]
    assert [p.name for p in side_car_candidates(tmp_path, names)] == [
        "a.diagram.json",
        "b.diagram.json",
        "c.diagram.json",
        "plain.diagram.json",
    ]


def test_index_and_pages(tmp_path: Path) -> None:
    path = tmp_path / "x.diagram.json"
    path.write_text(json.dumps(synthetic_diagram()))
    index = diagram_index(path)
    assert [p.id for p in index.pages] == ["10", "20"]
    first = index.pages[0]
    assert first.kind == "substation"
    assert first.substation == "S/E UNO"
    assert first.symbols == 3
    assert first.elements == ["bus_array:1", "generator_array:1", "line_array:11"]
    assert index.pages[1].elements == []
    assert index.geo and index.geo["substations"][0]["buses"] == [1]
    assert diagram_page(path, "10")["connectors"][1]["id"] == "5"
    with pytest.raises(DiagramError, match="no page"):
        diagram_page(path, "99")


@pytest.mark.parametrize(
    ("content", "message"),
    [
        ("{not json", "x.diagram.json"),
        ("[]", "not a gtopt-diagram"),
        (json.dumps({"format": "other", "pages": []}), "not a gtopt-diagram"),
        (json.dumps({"format": "gtopt-diagram"}), "no pages"),
    ],
)
def test_bad_files(tmp_path: Path, content: str, message: str) -> None:
    path = tmp_path / "x.diagram.json"
    path.write_text(content)
    with pytest.raises(DiagramError, match=message):
        load_diagram(path)


def test_api_open_index_page_export(
    client: TestClient, case_with_diagram: Path
) -> None:
    info = describe_case(case_with_diagram)
    assert info is not None and info.diagram
    assert info.networks == ["k2a.json"]
    ws = client.post("/api/workspaces", json={"path": str(case_with_diagram)})
    assert ws.status_code == 200, ws.text
    ws_id = ws.json()["id"]
    index = client.get(f"/api/workspaces/{ws_id}/diagram")
    assert index.status_code == 200
    assert index.json()["pages"][0]["name"] == "S/E UNO 20 kV"
    page = client.get(f"/api/workspaces/{ws_id}/diagram/pages/10")
    assert page.json()["symbols"][0]["symbol"] == "TermStrip"
    missing = client.get(f"/api/workspaces/{ws_id}/diagram/pages/99")
    assert missing.status_code == 404
    data = client.get(f"/api/workspaces/{ws_id}/export.zip").content
    with zipfile.ZipFile(io.BytesIO(data)) as zf:
        assert "k2a.diagram.json" in zf.namelist()


def test_api_without_diagram(client: TestClient, settings: Settings) -> None:
    ws = client.post(
        "/api/workspaces", json={"path": str(settings.cases_root / "kundur_k2a")}
    ).json()["id"]
    assert client.get(f"/api/workspaces/{ws}/diagram").status_code == 404
    assert client.get(f"/api/workspaces/{ws}/diagram/pages/1").status_code == 404
    assert client.get("/api/workspaces/nope/diagram").status_code == 404
