# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""gtopt_stability_check_output --profile cen: the engine's NTSyCS
verdicts (ntsycs_compliance), the missing-table path and the deprecated
``--voltage-check legacy`` convention."""

# pylint: disable=missing-function-docstring
from __future__ import annotations

import json
import os
import subprocess
from pathlib import Path
from typing import Any

import numpy as np
import pyarrow as pa
import pyarrow.csv as pacsv
import pyarrow.parquet as pq
import pytest
from conftest import CASES, real_engine, write_json
from gtopt_shared.checks import Severity

from gtopt_stability_checks import check_output
from gtopt_stability_checks._common import Report
from gtopt_stability_checks._io import find_ntsycs, read_ntsycs

#: (criterion, article, element, value, limit, margin, unit, verdict, t, detail)
Row = tuple[str, str, str, float, float, float, str, str, float, str]

PASSING: list[Row] = [
    ("voltage_min", "5-34", "B1", 0.82, 0.7, 0.12, "p.u.", "pass", 1.15, "x"),
    ("voltage_min", "5-34", "B2", 0.75, 0.7, 0.05, "p.u.", "pass", 1.15, "x"),
    ("voltage_low_time", "5-34", "B1", 0.0, 1.0, 1.0, "s", "pass", 0.0, ""),
    ("voltage_settling", "5-34", "B1", 0.5, 20.0, 19.5, "s", "pass", 1.5, ""),
    ("damping", "5-38/5-39", "T1", 26.3, 5.0, 21.3, "%", "pass", 2.2, "A1/A2"),
    ("rotor_angle", "5-43", "G4", 54.0, 120.0, 66.0, "deg", "pass", 1.7, "vs G2"),
    ("frequency_band", "3-10/5-37", "COI", 0.0, np.inf, np.inf, "s", "pass", 1, ""),
    ("frequency_min", "5-35", "COI", 49.9, 48.3, 1.6, "Hz", "pass", 3.0, ""),
]
COLUMNS = (
    "criterion",
    "article",
    "element",
    "value",
    "limit",
    "margin",
    "unit",
    "verdict",
    "t_s",
    "detail",
)


def _table(rows: list[Row]) -> pa.Table:
    cols: dict[str, list[Any]] = {
        c: [r[k] for r in rows] for k, c in enumerate(COLUMNS)
    }
    for c in ("value", "limit", "margin", "t_s"):
        cols[c] = [float(x) for x in cols[c]]
    return pa.table(cols)


def _write(dirpath: Path, rows: list[Row], fmt: str = "csv") -> Path:
    dirpath.mkdir(parents=True, exist_ok=True)
    path = dirpath / f"ntsycs_compliance.{fmt}"
    if fmt == "parquet":
        pq.write_table(_table(rows), path)
    else:
        pacsv.write_csv(_table(rows), path)
    return path


def _cen(*extra: str) -> Report:
    return check_output.run(["--profile", "cen", *extra])


def _ntsycs(rep: Report) -> list[tuple[str, str]]:
    return [
        (f.severity.value, f.message) for f in rep.findings if f.check_id == "ntsycs"
    ]


@pytest.mark.parametrize("fmt", ["csv", "parquet"])
def test_all_pass(tmp_path: Path, fmt: str) -> None:
    out = tmp_path / "n"
    _write(out, PASSING, fmt)
    rep = _cen("--ntsycs-out", str(out), "--json", str(tmp_path / "r.json"))
    found = _ntsycs(rep)
    assert [s for s, _ in found] == ["INFO"] * 7
    assert found[0][1] == (
        "voltage_min (Art. 5-34) pass, 2 element(s); least margin 'B2' 0.75 p.u. "
        "(limit 0.7 p.u., margin 0.05 p.u.) at t = 1.150 s: x"
    )
    assert "frequency_band (Art. 3-10/5-37) pass" in found[5][1]
    assert "limit inf s, margin inf s" in found[5][1]
    assert rep.exit_code() == 0
    doc = json.loads((tmp_path / "r.json").read_text(encoding="utf-8"))
    assert doc["context"]["voltage_check"] == "ntsycs"
    assert doc["context"]["ntsycs_table"].endswith(f"ntsycs_compliance.{fmt}")


def test_not_evaluated_is_not_a_pass(tmp_path: Path) -> None:
    rows = [r for r in PASSING if r[0] != "damping"]
    nan = float("nan")
    rows.append(
        (
            "damping",
            "5-38/5-39",
            "T1",
            nan,
            5.0,
            nan,
            "%",
            "not_evaluated",
            1.1,
            "no full oscillation cycle measured",
        )
    )
    out = tmp_path / "n"
    _write(out, rows)
    rep = _cen("--ntsycs-out", str(out))
    found = [(s, m) for s, m in _ntsycs(rep) if m.startswith("damping")]
    assert found == [
        (
            "CRITICAL",
            "damping (Art. 5-38/5-39) NOT EVALUATED, 1 of 1 element(s): 'T1': "
            "no full oscillation cycle measured",
        )
    ]
    assert rep.exit_code() != 0


def test_failures_and_severity(tmp_path: Path) -> None:
    rows = list(PASSING)
    rows += [
        (
            "voltage_low_time",
            "5-34",
            f"B{k}",
            2.0 + k,
            1.0,
            -1.0 - k,
            "s",
            "fail",
            1.1,
            "|V| < 0.80 p.u.",
        )
        for k in range(3, 11)
    ]
    rows.append(
        (
            "voltage_low_time",
            "5-34",
            "El Chacay 0.4 kV",
            23.9,
            1.0,
            -22.9,
            "s",
            "fail",
            1.1,
            "|V| < 0.80 p.u.; 0.7833 p.u. before the contingency (operating point)",
        )
    )
    rows.append(
        ("voltage_settling", "5-34", "B9", 25.0, 20.0, -5.0, "s", "fail", 1, "")
    )
    rows.append(("damping", "5-38/5-39", "T2", 3.0, 5.0, -2.0, "%", "fail", 2.0, ""))
    out = tmp_path / "n"
    path = _write(out, rows)
    rep = _cen("--ntsycs-out", str(path))  # the table itself, not the dir
    by_crit = {
        f.message.split(" ", 1)[0]: f for f in rep.findings if f.check_id == "ntsycs"
    }
    low = by_crit["voltage_low_time"]
    assert low.severity is Severity.CRITICAL
    assert low.message.startswith(
        "voltage_low_time (Art. 5-34) FAIL, 9 of 10 element(s); worst "
        "'El Chacay 0.4 kV' 23.9 s (limit 1 s, margin -22.9 s)"
    )
    assert "also 'B3', 'B4', 'B5', 'B6', 'B7' and 3 more" in low.message
    assert "operating-point issue" in low.action
    settle = by_crit["voltage_settling"]
    assert settle.severity is Severity.WARNING and settle.action == ""
    assert "1 of 2 element(s)" in settle.message and "also" not in settle.message
    assert by_crit["damping"].severity is Severity.CRITICAL
    assert by_crit["voltage_min"].severity is Severity.INFO
    assert rep.exit_code() == 1


def test_matches_the_table_summary(tmp_path: Path) -> None:
    rows = [
        *PASSING,
        ("rotor_angle", "5-43", "G1", 130.0, 120.0, -10.0, "deg", "fail", 2, ""),
    ]
    _write(tmp_path / "n", rows)
    rep = _cen("--ntsycs-out", str(tmp_path / "n"))
    fails = {m.split(" ", 1)[0] for s, m in _ntsycs(rep) if s != "INFO"}
    assert fails == {r[0] for r in rows if r[7] == "fail"}


def test_missing_table(tmp_path: Path) -> None:
    rep = _cen("--report", str(write_json(tmp_path / "r.json", {})))
    [(sev, msg)] = _ntsycs(rep)
    assert sev == "CRITICAL" and "no --ntsycs-out given" in msg
    act = next(f.action for f in rep.findings if f.check_id == "ntsycs")
    assert "--ntsycs 1 --ntsycs-out DIR" in act and "--voltage-check legacy" in act
    assert rep.exit_code() == 1
    empty = tmp_path / "empty"
    empty.mkdir()
    [(sev, msg)] = _ntsycs(_cen("--ntsycs-out", str(empty)))
    assert (
        sev == "CRITICAL" and f"no ntsycs_compliance.parquet / .csv in {empty}" in msg
    )


def test_unusable_table(tmp_path: Path) -> None:
    bad = tmp_path / "ntsycs_compliance.csv"
    pacsv.write_csv(pa.table({"criterion": ["x"]}), bad)
    [(sev, msg)] = _ntsycs(_cen("--ntsycs-out", str(bad)))
    assert sev == "CRITICAL" and "missing column(s) article" in msg
    odd = _write(tmp_path / "odd", [(*PASSING[0][:7], "maybe", 1.0, "")])
    [(sev, msg)] = _ntsycs(_cen("--ntsycs-out", str(odd)))
    assert sev == "CRITICAL" and "verdict 'maybe'" in msg
    junk = tmp_path / "junk" / "ntsycs_compliance.parquet"
    junk.parent.mkdir()
    junk.write_bytes(b"not parquet")
    [(sev, _)] = _ntsycs(_cen("--ntsycs-out", str(junk.parent)))
    assert sev == "CRITICAL"


def test_newer_format_wins(tmp_path: Path) -> None:
    out = tmp_path / "n"
    old = _write(out, [(*PASSING[0][:7], "fail", 1.0, "")])
    new = _write(out, PASSING, "parquet")
    os.utime(old, (1.0, 1.0))
    assert sorted(find_ntsycs(out)) == sorted([old, new])
    assert all(s == "INFO" for s, _ in _ntsycs(_cen("--ntsycs-out", str(out))))


def test_absent_criteria_and_nan(tmp_path: Path) -> None:
    rows: list[Row] = [
        ("damping", "5-38/5-39", "T1", np.nan, 5.0, np.nan, "%", "pass", np.nan, ""),
        ("voltage_min", "5-34", "B1", 0.8, 0.7, 0.1, "p.u.", "pass", 1.0, ""),
    ]
    _write(tmp_path / "n", rows)
    rep = _cen("--ntsycs-out", str(tmp_path / "n"))
    found = _ntsycs(rep)
    # not a number is not a pass, whatever the table says
    assert found[0][0] == "CRITICAL" and "damping" in found[0][1]
    assert "NOT EVALUATED" in found[0][1]
    assert found[1][0] == "INFO" and "voltage_min" in found[1][1]
    # nor is a criterion without rows
    absent = [m for _, m in found[2:]]
    assert len(absent) == 5 and all("NOT EVALUATED: no rows" in m for m in absent)
    assert absent[0].startswith("voltage_low_time")
    assert rep.exit_code() != 0
    parsed = read_ntsycs(tmp_path / "n" / "ntsycs_compliance.csv")
    assert np.isnan(parsed[0].margin) and parsed[1].verdict == "pass"


def test_null_cells_are_nan(tmp_path: Path) -> None:
    tab = _table(PASSING[:1]).set_column(
        3, "value", pa.array([None], type=pa.float64())
    )
    path = tmp_path / "ntsycs_compliance.parquet"
    pq.write_table(tab, path)
    assert np.isnan(read_ntsycs(path)[0].value)


def test_generic_ignores_the_table(tmp_path: Path) -> None:
    _write(tmp_path / "n", PASSING)
    rep = check_output.run(["--ntsycs-out", str(tmp_path / "n")])
    [(sev, msg)] = _ntsycs(rep)
    assert sev == "NOTE" and "--profile cen" in msg
    assert not _ntsycs(
        check_output.run(["--report", str(write_json(tmp_path / "r", {}))])
    )


def _traj(path: Path) -> Path:
    t = np.linspace(0.0, 3.0, 301)
    v = np.where((t >= 1.0) & (t < 2.5), 0.6, 1.0)
    cols = {
        "t": t,
        "B1.vr": v,
        "B1.vi": np.zeros_like(t),
        "G1.delta": np.zeros_like(t),
        "G1.dw": np.zeros_like(t),
    }
    pacsv.write_csv(pa.table(cols), path)
    return path


def _metrics(dirpath: Path) -> Path:
    dirpath.mkdir(exist_ok=True)
    pacsv.write_csv(
        pa.table(
            {
                "signal": ["G1.dw"],
                "nadir_hz": [48.0],
                "rocof_hz_s": [-2.5],
            }
        ),
        dirpath / "frequency_metrics.csv",
    )
    return dirpath


def test_engine_mode_skips_python_convention(tmp_path: Path) -> None:
    traj = _traj(tmp_path / "t.csv")
    prot = _metrics(tmp_path / "prot")
    _write(tmp_path / "n", PASSING)
    rep = _cen(
        "--trajectory",
        str(traj),
        "--protection-out",
        str(prot),
        "--ntsycs-out",
        str(tmp_path / "n"),
        "--t-clear",
        "1.1",
    )
    ids = {f.check_id for f in rep.findings}
    assert "voltage" not in ids
    freq = [f.message for f in rep.findings if f.check_id == "frequency"]
    assert len(freq) == 1 and "RoCoF -2.500 Hz/s" in freq[0]  # not in the engine


def test_legacy_convention(tmp_path: Path) -> None:
    traj = _traj(tmp_path / "t.csv")
    prot = _metrics(tmp_path / "prot")
    args = [
        "--trajectory",
        str(traj),
        "--protection-out",
        str(prot),
        "--t-clear",
        "1.1",
        "--voltage-check",
        "legacy",
    ]
    with pytest.warns(FutureWarning, match="--voltage-check legacy is deprecated"):
        rep = _cen(*args)
    msgs = [f.message for f in rep.findings]
    assert any("|V| = 0.600 p.u." in m and "Art. 5-34" in m for m in msgs)
    assert any("48.000 Hz below 48.30 Hz" in m for m in msgs)
    [(sev, msg)] = _ntsycs(rep)
    assert sev == "NOTE" and "deprecated" in msg
    assert rep.exit_code() == 1


def test_custom_table_without_engine_criterion(tmp_path: Path) -> None:
    table = write_json(
        tmp_path / "crit.json",
        {
            "profiles": {
                "v": {
                    "criteria": {
                        "v_below_080_max_s": {
                            "value": 1.0,
                            "threshold_pu": 0.8,
                            "severity": "CRITICAL",
                            "source": "test",
                        }
                    }
                }
            }
        },
    )
    rep = check_output.run(
        [
            "--trajectory",
            str(_traj(tmp_path / "t.csv")),
            "--criteria",
            str(table),
            "--profile",
            "v",
        ]
    )
    assert [f.check_id for f in rep.findings] == ["voltage"]


@pytest.mark.skipif(real_engine() is None, reason="GTOPT_STAB_REAL_BIN not set")
@pytest.mark.parametrize("fmt", ["csv", "parquet"])
def test_real_engine_kundur(tmp_path: Path, fmt: str) -> None:
    """The cen profile reports exactly the engine's per-criterion
    verdicts (its own ntsycs_summary table) on Kundur's two-area fault,
    once as run and once with tightened limits that fail three criteria."""
    engine = real_engine()
    assert engine is not None
    dyn = json.loads((CASES / "kundur_k2a" / "k2a.dyn.json").read_text("utf-8"))
    for name, opts in (
        ("asis", {"ntsycs": True}),
        (
            "tight",
            {
                "ntsycs": True,
                "ntsycs_zeta_min": 0.3,
                "ntsycs_v_min_pu": 0.85,
                "ntsycs_angle_max_deg": 40.0,
            },
        ),
    ):
        dyn["options"] = opts
        dyn_path = write_json(tmp_path / f"{name}.dyn.json", dyn)
        out = tmp_path / name
        run = subprocess.run(
            [
                str(engine),
                "--case",
                str(CASES / "kundur_k2a" / "k2a.json"),
                "--dyn",
                str(dyn_path),
                "--out",
                str(tmp_path / f"{name}.csv"),
                "--ntsycs-out",
                str(out),
                "--ntsycs-format",
                fmt,
            ],
            check=False,
            capture_output=True,
        )
        # 1: a criterion failed (the outputs are written)
        assert run.returncode == (0 if name == "asis" else 1), run.stderr
        summary = (
            pq.read_table(out / "ntsycs_summary.parquet")
            if fmt == "parquet"
            else (pacsv.read_csv(out / "ntsycs_summary.csv"))
        )
        expect = dict(
            zip(
                summary.column("criterion").to_pylist(),
                summary.column("verdict").to_pylist(),
                strict=True,
            )
        )
        rep = _cen("--ntsycs-out", str(out))
        got = {
            m.split(" ", 1)[0]: ("pass" if s == "INFO" else "fail")
            for s, m in _ntsycs(rep)
        }
        assert got == expect
        if name == "tight":
            assert {c for c, v in expect.items() if v == "fail"} == {
                "voltage_min",
                "damping",
                "rotor_angle",
            }
        assert rep.exit_code() == (0 if name == "asis" else 1)
