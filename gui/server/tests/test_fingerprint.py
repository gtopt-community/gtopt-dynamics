# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Network fingerprints: always the engine's, never a GUI hash."""

from __future__ import annotations

import json
import stat
from pathlib import Path
from typing import Any

import pytest

from stabgui.fingerprint import (
    GTOPT_ALGO,
    Fingerprinter,
    FingerprintError,
    algorithm_of,
    compare,
    normalize,
)

NET: dict[str, Any] = {"bus_array": [{"uid": 1, "name": "B1"}]}
HEX = "ab" * 32


def _engine(tmp_path: Path, body: str, flags: str = "--case --fingerprint") -> Path:
    """A fake gtopt_stab: ``--help`` lists ``flags``, else runs ``body``."""
    exe = tmp_path / "fake_stab"
    exe.write_text(
        f'#!/bin/sh\nif [ "$1" = "--help" ]; then echo "{flags}"; exit 0; fi\n{body}\n',
        encoding="utf-8",
    )
    exe.chmod(exe.stat().st_mode | stat.S_IXUSR)
    return exe


def test_normalize_and_compare() -> None:
    """Bare hex is gtopt's; unknown when either side is missing."""
    fp = normalize(HEX)
    assert fp == f"{GTOPT_ALGO}:sha256:{HEX}"
    assert algorithm_of(fp) == GTOPT_ALGO and algorithm_of("") == ""
    assert normalize("xxh3:1") == "xxh3:1"
    assert compare(fp, HEX) == "match"
    assert compare(fp, "cd" * 32) == "mismatch"
    assert compare(None, HEX) == "unknown"
    assert compare(fp, "") == "unknown"
    assert compare(fp, "xxh3:1") == "unknown"


def test_engine_fingerprint(tmp_path: Path) -> None:
    """The case's fingerprint is what gtopt_stab --fingerprint prints."""
    out = json.dumps({"algorithm": GTOPT_ALGO, "network": HEX})
    fpr = Fingerprinter(_engine(tmp_path, f"echo '{out}'"))
    assert fpr.missing is None
    assert fpr.case(NET) == f"{GTOPT_ALGO}:sha256:{HEX}"
    assert fpr.case_or_none(NET) == (f"{GTOPT_ALGO}:sha256:{HEX}", None)


def test_engine_errors(tmp_path: Path) -> None:
    """Load errors, garbage and engines without the flag are explicit."""
    err = json.dumps(
        {"ok": False, "errors": [{"message": "bad network", "family": "fingerprint"}]}
    )
    fpr = Fingerprinter(_engine(tmp_path, f"echo '{err}'; exit 1"))
    with pytest.raises(FingerprintError, match="bad network"):
        fpr.case({"bus_array": []})
    (tmp_path / "g").mkdir()
    garbage = Fingerprinter(_engine(tmp_path / "g", "echo not json"))
    assert garbage.case_or_none({"x": 1})[1] is not None
    (tmp_path / "o").mkdir()
    old = Fingerprinter(_engine(tmp_path / "o", "exit 0", flags="--case --check"))
    assert "no --fingerprint" in (old.missing or "")
    case, why = old.case_or_none(NET)
    assert case is None and "no --fingerprint" in (why or "")
    assert "not found" in (Fingerprinter(None).missing or "")
