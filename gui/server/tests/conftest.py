# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Fixtures: settings on a temporary workdir, the checkout's cases and engine."""

# pylint: disable=missing-function-docstring,redefined-outer-name
from __future__ import annotations

import hashlib
import os
import time
from collections.abc import Iterator
from dataclasses import replace
from pathlib import Path
from typing import Any

import pytest
from fastapi.testclient import TestClient

from stabgui.app import create_app
from stabgui.config import Settings, load_settings
from stabgui.fingerprint import GTOPT_ALGO, Fingerprinter
from stabgui.schema import JsonDict, SchemaRegistry, dumps, load_registry

GUI = {"X-GTOpt-GUI": "1"}


@pytest.fixture(scope="session")
def base_settings() -> Settings:
    """Settings of the checkout (engine from its build, if any; an explicit
    ``GTOPT_STAB_BIN`` names another build, e.g. an out-of-tree one)."""
    env = {"STABGUI_NICE": "10"}
    if engine := os.environ.get("GTOPT_STAB_BIN", "").strip():
        env["GTOPT_STAB_BIN"] = engine
    return load_settings(env)


@pytest.fixture
def settings(base_settings: Settings, tmp_path: Path) -> Settings:
    """Settings with a private workdir."""
    work = tmp_path / "work"
    return replace(
        base_settings,
        workdir=work.resolve(),
        roots=(
            base_settings.cases_root,
            base_settings.repo_root / "lib",
            work.resolve(),
            tmp_path.resolve(),
        ),
    )


@pytest.fixture(scope="session")
def registry(base_settings: Settings) -> SchemaRegistry:
    """The committed registry (no engine needed)."""
    return load_registry(None, base_settings.schema_file)


@pytest.fixture
def engine(settings: Settings) -> Path:
    """The engine binary, or skip."""
    if settings.engine is None:
        pytest.skip("gtopt_stab not built")
    return settings.engine


@pytest.fixture
def client(settings: Settings, registry: SchemaRegistry) -> Iterator[TestClient]:
    """API client with the CSRF header."""
    app = create_app(settings, registry)
    with TestClient(app, base_url="http://127.0.0.1", headers=GUI) as c:
        yield c


def need_case(settings: Settings, name: str) -> Path:
    """``cases/<name>``, or skip (an engine branch's case not merged here)."""
    path = settings.cases_root / name
    if not path.is_dir():
        pytest.skip(f"cases/{name} is not in this tree (engine branch)")
    return path


def open_case(client: TestClient, settings: Settings, name: str) -> str:
    """Open ``cases/<name>`` and return the workspace id."""
    r = client.post("/api/workspaces", json={"path": str(settings.cases_root / name)})
    assert r.status_code == 200, r.text
    return str(r.json()["id"])


def wait_run(client: TestClient, ws: str, run: str) -> dict[str, Any]:
    """Poll a run until it leaves queued/running."""
    for _ in range(3000):
        info: dict[str, Any] = client.get(f"/api/workspaces/{ws}/runs/{run}").json()
        if info["state"] not in ("queued", "running"):
            return info
        time.sleep(0.02)
    raise AssertionError("run did not finish")


def stand_in_fingerprint(network: JsonDict) -> str:
    """What the fake engine answers: a hash of the whole network document."""
    return f"{GTOPT_ALGO}:sha256:{hashlib.sha256(dumps(network).encode()).hexdigest()}"


@pytest.fixture(name="engine_fp")
def fixture_engine_fp(monkeypatch: pytest.MonkeyPatch) -> None:
    """An engine with --fingerprint (a stand-in; the real one: test_engine_parity)."""
    monkeypatch.setattr(Fingerprinter, "missing", property(lambda self: None))
    monkeypatch.setattr(
        Fingerprinter, "case", lambda self, network: stand_in_fingerprint(network)
    )


@pytest.fixture(name="no_engine_fp")
def fixture_no_engine_fp(monkeypatch: pytest.MonkeyPatch) -> None:
    """An engine without --fingerprint."""
    monkeypatch.setattr(
        Fingerprinter,
        "missing",
        property(lambda self: "gtopt_stab has no --fingerprint"),
    )
