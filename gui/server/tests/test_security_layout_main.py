# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Request guards, schematic layout, frontend serving and the launcher."""

# pylint: disable=missing-function-docstring,redefined-outer-name
from __future__ import annotations

from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest
from fastapi.testclient import TestClient
from gtopt_shared import gui_security as gsec

from stabgui import __main__ as launcher
from stabgui.app import create_app
from stabgui.config import Settings
from stabgui.layout import bus_positions, force_layout
from stabgui.schema import SchemaRegistry
from stabgui.security import COOKIE


def host_allowed(host: str | None, bind_host: str, extra: frozenset[str]) -> bool:
    """The middleware's call of the shared check."""
    return gsec.host_allowed(
        host, allowed_hosts=",".join(sorted(extra)), bind_host=bind_host
    )


def test_host_allowed() -> None:
    none: frozenset[str] = frozenset()
    assert host_allowed("127.0.0.1:8765", "127.0.0.1", none)
    assert host_allowed("[::1]:80", "127.0.0.1", none)
    assert host_allowed("localhost", "127.0.0.1", none)
    assert not host_allowed("evil.example", "127.0.0.1", none)
    assert not host_allowed(None, "127.0.0.1", none)
    assert not host_allowed("", "127.0.0.1", none)
    assert not host_allowed("[bad", "127.0.0.1", none)
    assert not host_allowed(":80", "127.0.0.1", none)
    assert host_allowed("10.0.0.5:8765", "10.0.0.5", none)
    assert not host_allowed("10.0.0.5", "0.0.0.0", none)
    assert host_allowed("gui.lan:8765", "0.0.0.0", frozenset({"gui.lan:8765"}))
    assert host_allowed("gui.lan", "0.0.0.0", frozenset({"gui.lan"}))


def test_guards(settings: Settings, registry: SchemaRegistry) -> None:
    app = create_app(settings, registry, token="s3cret-token")
    c = TestClient(app, base_url="http://127.0.0.1")
    assert c.get("/api/health").status_code == 401
    assert c.get("/").status_code == 401
    ok = c.get("/api/health", headers={"Authorization": "Bearer s3cret-token"})
    assert ok.status_code == 200
    assert ok.headers["cache-control"] == "no-store"
    assert "frame-ancestors 'none'" in ok.headers["content-security-policy"]
    login = c.get("/api/health?token=s3cret-token&x=1", follow_redirects=False)
    assert login.status_code == 303
    assert login.headers["location"] == "/api/health?x=1"
    assert COOKIE in login.cookies
    c.cookies.set(COOKIE, login.cookies[COOKIE])
    assert c.get("/api/health").status_code == 200
    # state change without the CSRF header
    assert c.post("/api/validate", json={}).status_code == 403
    r = c.post(
        "/api/validate",
        json={"network": {}, "dynamic": {}},
        headers={"X-GTOpt-GUI": "1"},
    )
    assert r.status_code == 200
    evil = TestClient(app, base_url="http://evil.example")
    assert evil.get("/api/health").status_code == 403
    open_app = create_app(settings, registry, token=None, csrf=False)
    c2 = TestClient(open_app, base_url="http://localhost")
    assert (
        c2.post("/api/validate", json={"network": {}, "dynamic": {}}).status_code == 200
    )


def test_layout() -> None:
    assert force_layout(0, []).shape == (0, 2)
    assert force_layout(1, []).tolist() == [[0.5, 0.5]]
    pos = force_layout(4, [(0, 1), (1, 2), (2, 3)])
    assert pos.min() >= 0.0 and pos.max() <= 1.0
    assert np.allclose(pos, force_layout(4, [(0, 1), (1, 2), (2, 3)]))  # stable
    net = {
        "bus_array": [{"uid": 1, "name": "a"}, {"uid": 2, "name": "b"}],
        "line_array": [
            {"uid": 1, "bus_a": 1, "bus_b": 2},
            {"uid": 2, "bus_a": 1, "bus_b": 9},
        ],
    }
    lay = bus_positions(net, {"buses": {"1": [0.25, 0.75], "7": [0, 0], "2": "x"}})
    assert lay["mode"] == "schematic" and lay["buses"]["1"] == [0.25, 0.75]
    geo = bus_positions(
        {"bus_array": [{"uid": 1, "longitude": -70.6, "latitude": -33.4}]}, None
    )
    assert geo == {"mode": "geo", "buses": {"1": [-70.6, -33.4]}}


def test_frontend_is_served(
    settings: Settings, registry: SchemaRegistry, tmp_path: Path
) -> None:
    dist = tmp_path / "dist"
    (dist / "assets").mkdir(parents=True)
    (dist / "index.html").write_text("<!doctype html><title>gui</title>")
    (dist / "assets" / "app.js").write_text("console.log(1)")
    (dist / "favicon.svg").write_text("<svg/>")
    app = create_app(replace(settings, web_dist=dist), registry)
    c = TestClient(app, base_url="http://127.0.0.1")
    assert "<title>gui" in c.get("/").text
    assert "<title>gui" in c.get("/workspace/abc").text  # SPA route
    assert c.get("/assets/app.js").text == "console.log(1)"
    assert c.get("/favicon.svg").text == "<svg/>"
    assert "<title>gui" in c.get("/../../etc/passwd").text


def test_launcher(
    monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    calls: list[dict[str, object]] = []
    monkeypatch.setattr(
        "stabgui.__main__.uvicorn.run", lambda app, **kw: calls.append(kw)
    )
    monkeypatch.setenv("GTOPT_GUI_AUTH", "off")
    assert launcher.main(["--host", "0.0.0.0", "--port", "9"]) == 2
    assert "refusing" in capsys.readouterr().err
    monkeypatch.setenv("GTOPT_GUI_AUTH", "auto")
    assert launcher.main(["--port", "8766"]) == 0
    assert calls[-1] == {"host": "127.0.0.1", "port": 8766, "log_level": "info"}
    monkeypatch.setenv("GTOPT_GUI_AUTH", "on")
    assert launcher.main([]) == 0
    assert "?token=" in capsys.readouterr().err
