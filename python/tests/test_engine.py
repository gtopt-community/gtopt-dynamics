# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Engine resolution: closed by default."""

# pylint: disable=missing-function-docstring
from __future__ import annotations

import logging
import stat
from pathlib import Path

import pytest

from gtopt_stability_checks._engine import build_candidates, find_engine


def _exe(path: Path) -> Path:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("#!/bin/sh\n", encoding="utf-8")
    path.chmod(path.stat().st_mode | stat.S_IEXEC)
    return path


def test_explicit_env(tmp_path: Path) -> None:
    exe = _exe(tmp_path / "x" / "gtopt_stab")
    assert find_engine({"GTOPT_STAB_BIN": str(exe)}, tmp_path) == exe
    assert find_engine({"GTOPT_STAB_BIN": str(tmp_path / "nope")}, tmp_path) is None


def test_checkout_build(tmp_path: Path) -> None:
    exe = _exe(tmp_path / "build-rel" / "standalone" / "gtopt_stab")
    assert exe in build_candidates(tmp_path)
    assert find_engine({}, tmp_path) == exe


def test_path_only_with_opt_in(
    tmp_path: Path, caplog: pytest.LogCaptureFixture, monkeypatch: pytest.MonkeyPatch
) -> None:
    exe = _exe(tmp_path / "bin" / "gtopt_stab")
    repo = tmp_path / "repo"
    repo.mkdir()
    monkeypatch.setenv("PATH", str(exe.parent))
    assert find_engine({}, repo) is None
    with caplog.at_level(logging.WARNING):
        found = find_engine({"GTOPT_ALLOW_PATH_TOOLS": "1"}, repo)
    assert found == exe
    assert "GTOPT_ALLOW_PATH_TOOLS" in caplog.text
    assert find_engine({"GTOPT_ALLOW_PATH_TOOLS": "0"}, repo) is None
    monkeypatch.setenv("PATH", str(tmp_path / "empty"))
    assert find_engine({"GTOPT_ALLOW_PATH_TOOLS": "1"}, repo) is None
