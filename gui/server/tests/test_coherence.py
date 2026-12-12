# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Coherence panel (§4.3): every row from gtopt's report, none from the GUI."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any

import pytest
from fastapi.testclient import TestClient

from stabgui.coherence import coherence, read_report
from stabgui.config import Settings
from stabgui.oppoints import PointError, PointStore

from .conftest import open_case


def _run(tmp_path: Path, point: str | None = None) -> dict[str, dict[str, Any]]:
    out = coherence(PointStore(tmp_path), point)
    return {r.id: r.model_dump() for r in out.rows}


def test_without_report(tmp_path: Path) -> None:
    """No report: every row says it needs gtopt's; an unknown point is an error."""
    rows = _run(tmp_path)
    assert list(rows) == [f"V{i}" for i in range(1, 8)]
    assert {r["status"] for r in rows.values()} == {"not_available"}
    assert {r["source"] for r in rows.values()} == {""}
    assert "gtopt's coherence report" in rows["V3"]["summary"]
    with pytest.raises(PointError):
        _run(tmp_path, "nope")


def _row(rule: str, severity: str = "error", **kw: str) -> dict[str, str]:
    return {"severity": severity, "family": "coherence", "rule": rule, **kw}


def test_gtopt_report_rows(tmp_path: Path) -> None:
    """gtopt's report (validation framework format) gives every row."""
    report = {
        "ok": False,
        "num_errors": 1,
        "num_warnings": 2,
        "diagnostics": [
            _row("V2.dc_link", "warning", message="DC link as injections"),
            _row("V7.registry", "warning", message="stale"),
            _row(
                "V1.zero_impedance",
                element_class="Line",
                uid="4",
                field="x",
                value="0",
                message="x is zero",
            ),
            _row("ranges.positive", message="not a coherence rule"),
            {
                "severity": "warning",
                "family": "V4",
                "rule": "dispatch_mismatch",
                "message": "check id in the family",
            },
            "junk",
        ],
    }
    store = PointStore(tmp_path)
    assert store.add("coherence_out.json", json.dumps(report).encode()) == []
    assert store.all() == []
    rows = _run(tmp_path)
    assert (rows["V1"]["source"], rows["V1"]["status"]) == ("gtopt", "critical")
    assert rows["V1"]["issues"][0]["field"] == "x"
    assert rows["V1"]["issues"][0]["element"] == "Line"
    assert rows["V2"]["status"] == "warning"
    # V3 and V5 ran without findings: good, from gtopt; V4 (in the family)
    assert {rows[c]["status"] for c in ("V3", "V5")} == {"good"}
    assert rows["V4"]["status"] == "warning"
    assert rows["V3"]["source"] == "gtopt" and rows["V3"]["summary"] == "passes"
    assert (rows["V6"]["source"], rows["V7"]["source"]) == ("", "gtopt")
    assert rows["V6"]["summary"] == "nothing reported by gtopt's validator"
    (tmp_path / "ops" / "coherence.json").write_text("[1]")
    assert read_report(tmp_path / "ops") is None
    (tmp_path / "ops" / "coherence.json").write_text('{"ok": true}')
    assert read_report(tmp_path / "ops") is None
    (tmp_path / "ops" / "coherence.json").write_text('{"ok": 3, "diagnostics": 1}')
    assert read_report(tmp_path / "ops") is None


def test_api(client: TestClient, settings: Settings) -> None:
    """The endpoint names the chosen point; bad ids are errors."""
    ws = open_case(client, settings, "kundur_k2a_lib")
    data = client.get(
        f"/api/workspaces/{ws}/coherence", params={"point": "example:s2-t1-b1"}
    ).json()
    assert data["point"] == "example:s2-t1-b1"
    assert data["report"] is None
    assert {r["status"] for r in data["rows"]} == {"not_available"}
    assert (
        client.get(
            f"/api/workspaces/{ws}/coherence", params={"point": "nope"}
        ).status_code
        == 400
    )
    assert client.get("/api/workspaces/nope/coherence").status_code == 404


def test_import_only_a_report(tmp_path: Path) -> None:
    """A gtopt output dir with only a coherence report imports."""
    src = tmp_path / "out"
    src.mkdir()
    (src / "coherence.json").write_text(json.dumps({"ok": True, "diagnostics": []}))
    store = PointStore(tmp_path / "ws")
    (tmp_path / "ws").mkdir()
    assert store.import_path(src) == 0
    report = read_report(store.dir)
    assert report is not None and report[1] == {f"V{i}": [] for i in range(1, 6)}


@pytest.mark.parametrize("bad", ["{", "[]"])
def test_bad_report_is_ignored(tmp_path: Path, bad: str) -> None:
    """A missing or malformed report gives None."""
    assert read_report(tmp_path) is None
    (tmp_path / "coherence.json").write_text(bad)
    assert read_report(tmp_path) is None
