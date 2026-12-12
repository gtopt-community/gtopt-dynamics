# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""gtopt_stability_check_input with a fake engine (and the real one)."""

# pylint: disable=missing-function-docstring
from __future__ import annotations

import json
from collections.abc import Callable
from pathlib import Path

import pytest
from conftest import CASES, ROW_HASH, real_engine, write_json

from gtopt_stability_checks import check_input

K2A = [str(CASES / "kundur_k2a" / "k2a.json")]
K2A_DYN = [str(CASES / "kundur_k2a" / "k2a.dyn.json")]


def _args(tmp_path: Path, *extra: str) -> list[str]:
    out = ["--no-color", "--json", str(tmp_path / "r.json")]
    for c in K2A:
        out += ["--case", c]
    for d in K2A_DYN:
        out += ["--dyn", d]
    return out + list(extra)


def test_clean_tier1_unchanged(
    tmp_path: Path, fake_engine: Callable[..., Path], capsys: pytest.CaptureFixture[str]
) -> None:
    tier1 = {
        "ok": True,
        "num_errors": 0,
        "num_warnings": 1,
        "diagnostics": [
            {
                "severity": "warning",
                "family": "machines",
                "rule": "suspect.ra",
                "message": "ra suspect",
            }
        ],
    }
    fake_engine(check=tier1)
    assert check_input.main(_args(tmp_path)) == 0
    doc = json.loads((tmp_path / "r.json").read_text(encoding="utf-8"))
    assert doc["tier1"] == tier1  # merged unchanged
    assert doc["ok"] is True
    assert "tier1: ra suspect" in capsys.readouterr().out


def test_tier1_error(tmp_path: Path, fake_engine: Callable[..., Path]) -> None:
    fake_engine(
        check={
            "ok": False,
            "num_errors": 1,
            "num_warnings": 0,
            "diagnostics": [{"severity": "error", "message": "bad"}],
        },
        check_rc=1,
    )
    assert check_input.main(_args(tmp_path)) == 1


@pytest.mark.usefixtures("no_engine")
def test_no_engine(tmp_path: Path) -> None:
    rep = check_input.run(_args(tmp_path))
    assert rep.exit_code() == 1
    assert any(
        f.check_id == "tier1" and "GTOPT_STAB_BIN" in f.message for f in rep.findings
    )


@pytest.mark.parametrize("raw,rc", [("not json", 0), ("{}", 3)])
def test_engine_broken(
    tmp_path: Path, fake_engine: Callable[..., Path], raw: str, rc: int
) -> None:
    fake_engine(raw=raw, rc=rc)
    rep = check_input.run(_args(tmp_path))
    assert rep.exit_code() == 1
    assert {f.check_id for f in rep.findings} >= {"tier1", "fingerprint"}


def test_fingerprint_rehash_mismatch(
    tmp_path: Path, fake_engine: Callable[..., Path]
) -> None:
    fake_engine(fp_hash="0" * 64)
    rep = check_input.run(_args(tmp_path, "--check", "fingerprint"))
    assert [f.check_id for f in rep.findings] == ["fingerprint"]
    assert "re-hashed" in rep.findings[0].message


def test_manifest(tmp_path: Path, fake_engine: Callable[..., Path]) -> None:
    fake_engine()
    good = write_json(
        tmp_path / "m.json",
        {"network_fingerprints": [{"stage_uid": 1, "network": f"sha256:{ROW_HASH}"}]},
    )
    rep = check_input.run(
        _args(tmp_path, "--check", "fingerprint", "--manifest", str(good))
    )
    assert not rep.findings
    two = write_json(
        tmp_path / "m2.json",
        {
            "network_fingerprints": [
                {"stage_uid": 1, "network": ROW_HASH},
                {"stage_uid": 2, "network": "ab"},
            ]
        },
    )
    rep = check_input.run(
        _args(tmp_path, "--check", "fingerprint", "--manifest", str(two))
    )
    assert "no network fingerprint" in rep.findings[0].message
    rep = check_input.run(
        _args(
            tmp_path, "--check", "fingerprint", "--manifest", str(two), "--stage", "2"
        )
    )
    assert "is not the network ab" in rep.findings[0].message
    assert rep.exit_code() == 1


def test_unit_rating_and_bands(
    tmp_path: Path, fake_engine: Callable[..., Path]
) -> None:
    fake_engine()
    net = write_json(
        tmp_path / "n.json",
        {
            "generator_array": [
                {"uid": 1, "name": "G1", "pgen": 900.0},
                {"uid": 2, "name": "G2"},
            ]
        },
    )
    dyn = write_json(
        tmp_path / "d.json",
        {
            "genrou_array": [
                {"uid": 1, "name": "m1", "generator": 1, "mbase": 500.0, "h": 50.0},
                {"uid": 2, "name": "m2", "generator": 2, "mbase": 500.0},
                {"uid": 3, "name": "m3", "generator": 1},
            ]
        },
    )
    rep = check_input.run(
        [
            "--no-color",
            "--case",
            str(net),
            "--dyn",
            str(dyn),
            "--check",
            "unit_rating",
            "--check",
            "param_bands",
        ]
    )
    msgs = {f.check_id: f.message for f in rep.findings}
    assert "900 MW above" in msgs["unit_rating"] and "500 MVA" in msgs["unit_rating"]
    assert "h = 50.0 s" in msgs["param_bands"]
    assert rep.exit_code() == 0  # warnings only


def test_bad_json(tmp_path: Path, fake_engine: Callable[..., Path]) -> None:
    fake_engine()
    bad = tmp_path / "bad.json"
    bad.write_text("{", encoding="utf-8")
    with pytest.raises(ValueError, match=r"bad\.json"):
        check_input.run(["--case", str(bad), "--dyn", K2A_DYN[0]])


@pytest.mark.skipif(real_engine() is None, reason="GTOPT_STAB_REAL_BIN not set")
def test_real_engine_kundur(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    engine = real_engine()
    assert engine is not None
    monkeypatch.setenv("GTOPT_STAB_BIN", str(engine))
    rep = check_input.run(_args(tmp_path))
    assert rep.tier1 is not None and rep.tier1["ok"] is True
    assert not [f for f in rep.findings if f.check_id == "fingerprint"]
