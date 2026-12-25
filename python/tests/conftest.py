# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Fixtures: a fake engine script, helpers for synthetic run outputs."""

from __future__ import annotations

import importlib.util
import json
import os
import stat
import sys
from collections.abc import Callable
from pathlib import Path
from types import ModuleType
from typing import Any

import pytest
from gtopt_check_fingerprint._network import (
    branch_row_per_unit,
    bus_row_per_unit,
    canonical_row,
    network_hash,
)

REPO = Path(__file__).resolve().parents[2]
CASES = REPO / "cases"

#: A 2-bus network built with gtopt_check_fingerprint's row builder.
ROWS = [
    bus_row_per_unit(1, 0.0, 230.0, 100.0),
    bus_row_per_unit(2, 0.0, 230.0, 100.0),
    branch_row_per_unit(1, 1, 2, r=0.01, x=0.1, s_base_mva=100.0),
]
ROW_TEXT = [canonical_row(r) for r in ROWS]
ROW_HASH = network_hash(ROWS)

CLEAN_CHECK: dict[str, Any] = {
    "ok": True,
    "num_errors": 0,
    "num_warnings": 0,
    "diagnostics": [],
}


@pytest.fixture
def fake_engine(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> Callable[..., Path]:
    """Write a fake ``gtopt_dyn`` and point GTOPT_DYN_BIN at it."""

    def make(
        check: dict[str, Any] | None = None,
        check_rc: int = 0,
        fp_hash: str = ROW_HASH,
        raw: str | None = None,
        rc: int = 0,
    ) -> Path:
        fp = {"algorithm": "gtopt-network-v1", "network": fp_hash, "rows": ROW_TEXT}
        data = {
            "check": check if check is not None else CLEAN_CHECK,
            "fp": fp,
            "raw": raw,
            "rc": rc,
            "check_rc": check_rc,
        }
        spec = tmp_path / "engine.json"
        spec.write_text(json.dumps(data), encoding="utf-8")
        script = tmp_path / "gtopt_dyn"
        script.write_text(
            f"#!{sys.executable}\n"
            "import json, sys\n"
            f"d = json.load(open({str(spec)!r}))\n"
            "args = sys.argv[1:]\n"
            "if d['raw'] is not None:\n"
            "    print(d['raw']); sys.exit(d['rc'])\n"
            "if any(a.startswith('--check') for a in args):\n"
            "    print(json.dumps(d['check'])); sys.exit(d['check_rc'])\n"
            "if '--fingerprint' in args:\n"
            "    print(json.dumps(d['fp'])); sys.exit(d['rc'])\n"
            "sys.exit(9)\n",
            encoding="utf-8",
        )
        script.chmod(script.stat().st_mode | stat.S_IEXEC)
        monkeypatch.setenv("GTOPT_DYN_BIN", str(script))
        return script

    return make


@pytest.fixture
def no_engine(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> None:
    """No engine anywhere (an explicit path that does not exist)."""
    monkeypatch.setenv("GTOPT_DYN_BIN", str(tmp_path / "missing"))


def write_json(path: Path, data: object) -> Path:
    """Write *data* as JSON."""
    path.write_text(json.dumps(data), encoding="utf-8")
    return path


def real_engine() -> Path | None:
    """The engine for integration tests (an explicit GTOPT_DYN_BIN)."""
    p = os.environ.get("GTOPT_DYN_REAL_BIN", "")
    return Path(p) if p and Path(p).is_file() else None


def load_tool(name: str) -> ModuleType:
    """``tools/<name>.py`` of the checkout, imported as module *name*."""
    path = REPO / "tools" / f"{name}.py"
    spec = importlib.util.spec_from_file_location(name, path)
    assert spec is not None and spec.loader is not None
    mod = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = mod
    spec.loader.exec_module(mod)
    return mod
