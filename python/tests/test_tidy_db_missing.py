# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""tools/tidy_db_missing.py: requested files absent from a compile DB."""

# pylint: disable=missing-function-docstring
from __future__ import annotations

import importlib.util
import json
import sys
from pathlib import Path
from types import ModuleType

import pytest

REPO = Path(__file__).resolve().parents[2]


def _load() -> ModuleType:
    path = REPO / "tools" / "tidy_db_missing.py"
    spec = importlib.util.spec_from_file_location("tidy_db_missing", path)
    assert spec is not None and spec.loader is not None
    mod = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = mod
    spec.loader.exec_module(mod)
    return mod


tdm = _load()


@pytest.fixture(name="db")
def db_fixture(tmp_path: Path) -> Path:
    """A DB with one absolute and one directory-relative entry."""
    src = tmp_path / "src"
    path = tmp_path / "compile_commands.json"
    entries = [
        {"directory": str(tmp_path / "b"), "file": str(src / "a.cpp"), "command": ""},
        {"directory": str(src), "file": "sub/../b.cpp", "arguments": []},
    ]
    path.write_text(json.dumps(entries), encoding="utf-8")
    return path


def test_all_present(db: Path) -> None:
    src = db.parent / "src"
    assert not tdm.missing(db, [str(src / "a.cpp"), str(src / "b.cpp")])


def test_missing_in_order_once(db: Path) -> None:
    src = db.parent / "src"
    want = [str(src / "new2.cpp"), str(src / "a.cpp"), str(src / "new1.cpp")]
    assert tdm.missing(db, [*want, str(src / "new2.cpp")]) == [
        str(src / "new2.cpp"),
        str(src / "new1.cpp"),
    ]


def test_main_prints_missing(db: Path, capsys: pytest.CaptureFixture[str]) -> None:
    src = db.parent / "src"
    assert tdm.main([str(db), str(src / "a.cpp"), str(src / "c.cpp")]) == 0
    assert capsys.readouterr().out.splitlines() == [str(src / "c.cpp")]
    assert tdm.main([str(db)]) == 0
    assert capsys.readouterr().out == ""


@pytest.mark.parametrize(
    "text",
    ["{not json", '{"file": "a.cpp"}', '[{"directory": "/x"}]', "[1]"],
)
def test_bad_db(tmp_path: Path, text: str, capsys: pytest.CaptureFixture[str]) -> None:
    path = tmp_path / "compile_commands.json"
    path.write_text(text, encoding="utf-8")
    assert tdm.main([str(path), "a.cpp"]) == 2
    assert "tidy_db_missing:" in capsys.readouterr().err


def test_no_db(tmp_path: Path) -> None:
    assert tdm.main([str(tmp_path / "none.json"), "a.cpp"]) == 2
