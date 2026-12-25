# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""gtopt_stability_check_output on synthetic run outputs."""

# pylint: disable=missing-function-docstring
from __future__ import annotations

import json
from pathlib import Path

import numpy as np
import pyarrow as pa
import pyarrow.csv as pacsv
import pyarrow.parquet as pq
import pytest
from conftest import write_json
from gtopt_shared.checks import Severity

from gtopt_stability_checks import check_output
from gtopt_stability_checks._common import Report
from gtopt_stability_checks._io import longest_run


def _traj(
    path: Path,
    *,
    t_end: float = 3.0,
    spread_deg: float = 30.0,
    dw_end: float = 0.0,
    vdip: float = 0.9,
    dip_s: tuple[float, float] = (1.0, 1.1),
    nan: bool = False,
) -> Path:
    t = np.linspace(0.0, t_end, round(t_end / 0.01) + 1)
    v = np.where((t >= dip_s[0]) & (t < dip_s[1]), vdip, 1.0)
    cols = {
        "t": t,
        "B1.vr": v,
        "B1.vi": np.zeros_like(t),
        "B2.vr": np.ones_like(t),
        "B2.vi": np.zeros_like(t),
        "G1.delta": np.zeros_like(t),
        "G1.dw": np.zeros_like(t),
        "G2.delta": np.radians(spread_deg) * (t / t_end),
        "G2.dw": dw_end * np.sin(2.0 * np.pi * t),
        "S1.x": np.zeros_like(t),
    }
    if nan:
        cols["S1.x"] = np.where(t > 1.0, np.nan, 0.0)
    pacsv.write_csv(pa.table(cols), path)
    return path


def _metrics(dirpath: Path, nadir: float, rocof: float) -> Path:
    dirpath.mkdir(exist_ok=True)
    tab = pa.table(
        {
            "signal": ["G1.dw"],
            "f0_hz": [50.0],
            "nadir_hz": [nadir],
            "t_nadir_s": [2.0],
            "zenith_hz": [50.0],
            "t_zenith_s": [0.0],
            "rocof_hz_s": [rocof],
            "t_rocof_s": [1.5],
            "f_qss_hz": [49.8],
        }
    )
    pacsv.write_csv(tab, dirpath / "frequency_metrics.csv")
    return dirpath


def _ids(rep: Report) -> list[tuple[str, str]]:
    return [(f.check_id, f.severity.value) for f in rep.findings]


def test_clean_generic(tmp_path: Path) -> None:
    traj = _traj(tmp_path / "t.csv")
    rep = check_output.run(
        ["--no-color", "--trajectory", str(traj), "--json", str(tmp_path / "r.json")]
    )
    assert not rep.findings
    doc = json.loads((tmp_path / "r.json").read_text(encoding="utf-8"))
    assert doc["ok"] is True and doc["context"]["profile"] == "generic"
    assert check_output.main(["--trajectory", str(traj)]) == 0


def test_parquet_trajectory(tmp_path: Path) -> None:
    traj = _traj(tmp_path / "t.csv", spread_deg=200.0, dw_end=0.01, nan=True)
    # typed as the engine writes it: float64, no nulls
    table = pacsv.read_csv(
        traj, convert_options=pacsv.ConvertOptions(null_values=[])
    ).cast(pa.schema([(n, pa.float64()) for n in pacsv.read_csv(traj).column_names]))
    pq.write_table(table, tmp_path / "t.parquet")
    csv_rep = check_output.run(["--trajectory", str(traj)])
    parquet_rep = check_output.run(["--trajectory", str(tmp_path / "t.parquet")])
    assert _ids(csv_rep) == _ids(parquet_rep)
    assert ("angle_separation", "CRITICAL") in _ids(parquet_rep)


def test_physical_checks(tmp_path: Path) -> None:
    traj = _traj(tmp_path / "t.csv", spread_deg=200.0, dw_end=0.01, nan=True)
    rep = check_output.run(["--trajectory", str(traj)])
    ids = _ids(rep)
    assert ("finite", "CRITICAL") in ids
    assert ("angle_separation", "CRITICAL") in ids
    assert ("settling", "WARNING") in ids
    settle = next(f for f in rep.findings if f.check_id == "settling")
    assert (
        "still moves 0.02 p.u. (1e+03 mHz)" in settle.message
        and "p.u." in settle.message
    )
    assert rep.exit_code() == 1


@pytest.mark.filterwarnings("ignore::FutureWarning")
def test_cen_profile(tmp_path: Path) -> None:
    traj = _traj(tmp_path / "t.csv", vdip=0.6, dip_s=(1.0, 2.5))
    mdir = _metrics(tmp_path / "prot", nadir=48.0, rocof=-2.5)
    rep = check_output.run(
        [
            "--trajectory",
            str(traj),
            "--protection-out",
            str(mdir),
            "--profile",
            "cen",
            "--t-clear",
            "1.1",
            "--voltage-check",
            "legacy",
        ]
    )
    msgs = [f.message for f in rep.findings]
    assert any("48.000 Hz below 48.30 Hz" in m and "Art. 5-35" in m for m in msgs)
    assert any("RoCoF -2.500 Hz/s" in m and "Art. 3-11" in m for m in msgs)
    assert any("|V| = 0.600 p.u." in m and "Art. 5-34" in m for m in msgs)
    assert any("below 0.8 p.u. for 1.4" in m for m in msgs)
    assert any("not checked: the run ends at 3 s" in m for m in msgs)
    assert rep.exit_code() == 1


@pytest.mark.filterwarnings("ignore::FutureWarning")
def test_cen_without_inputs(tmp_path: Path) -> None:
    traj = _traj(tmp_path / "t.csv")
    rep = check_output.run(
        ["--trajectory", str(traj), "--profile", "cen", "--voltage-check", "legacy"]
    )
    notes = [f.message for f in rep.findings if f.severity is Severity.NOTE]
    assert any("--protection-out" in m for m in notes)
    assert any("--t-clear" in m for m in notes)
    rep = check_output.run(
        [
            "--trajectory",
            str(traj),
            "--profile",
            "cen",
            "--protection-out",
            str(tmp_path / "none"),
        ]
    )
    assert any("frequency_metrics.csv" in f.message for f in rep.findings)


@pytest.mark.filterwarnings("ignore::FutureWarning")
def test_voltage_settle_band(tmp_path: Path) -> None:
    traj = _traj(tmp_path / "t.csv", t_end=25.0, vdip=0.85, dip_s=(1.0, 22.0))
    rep = check_output.run(
        [
            "--trajectory",
            str(traj),
            "--profile",
            "cen",
            "--t-clear",
            "1.1",
            "--check",
            "voltage",
            "--voltage-check",
            "legacy",
        ]
    )
    assert any("band +-10 %" in f.message for f in rep.findings)
    ok = _traj(tmp_path / "ok.csv", t_end=25.0)
    rep = check_output.run(
        [
            "--trajectory",
            str(ok),
            "--profile",
            "cen",
            "--t-clear",
            "1.1",
            "--check",
            "voltage",
            "--voltage-check",
            "legacy",
        ]
    )
    assert not rep.findings


def test_tripped_machine(tmp_path: Path) -> None:
    t = np.linspace(0.0, 10.0, 1001)
    drift = np.radians(90.0) * t  # the island drifts off nominal frequency
    frozen = np.minimum(drift, drift[100])  # G1 tripped at t = 1 s
    cols = {
        "t": t,
        "G1.delta": frozen,
        "G1.dw": np.where(t < 1.0, 0.01, 0.0),
        "G2.delta": drift,
        "G2.dw": np.full_like(t, 0.005),
        "G3.delta": drift + 0.1,
        "G3.dw": np.full_like(t, 0.005),
    }
    path = tmp_path / "trip.csv"
    pacsv.write_csv(pa.table(cols), path)
    rep = check_output.run(["--trajectory", str(path)])
    assert _ids(rep) == [("angle_separation", "INFO")]
    assert "'G1' out of service from t = 1.000 s" in rep.findings[0].message
    alone = tmp_path / "alone.csv"
    pacsv.write_csv(pa.table({k: cols[k] for k in ("t", "G1.delta", "G1.dw")}), alone)
    assert _ids(check_output.run(["--trajectory", str(alone)])) == [
        ("angle_separation", "INFO")
    ]


def test_trip_from_events(tmp_path: Path) -> None:
    t = np.linspace(0.0, 10.0, 1001)
    drift = np.radians(90.0) * t
    cols = {
        "t": t,
        "G1.delta": np.zeros_like(t),
        "G1.dw": np.zeros_like(t),
        "G2.delta": drift,
        "G2.dw": np.full_like(t, 0.005),
    }
    path = tmp_path / "trip.csv"
    pacsv.write_csv(pa.table(cols), path)
    prot = tmp_path / "prot"
    prot.mkdir()
    pacsv.write_csv(
        pa.table(
            {
                "t_s": [1.0, 1.0, 99.0],
                "device": ["trip_G1", "edac/s1", "trip_G2"],
                "stage": [-1, 1, -1],
                "action": ["trip_generator", "pickup", "trip_generator"],
                "target": ["G1", "edac", "G2"],
                "amount_mw": [700.0, 0.0, 1.0],
                "detail": ["", "f < 49.3", ""],
            }
        ),
        prot / "events.csv",
    )
    rep = check_output.run(["--trajectory", str(path), "--protection-out", str(prot)])
    assert _ids(rep) == [("angle_separation", "INFO")]
    assert "t = 1.000 s (tripped, events.csv)" in rep.findings[0].message
    without = check_output.run(["--trajectory", str(path)])
    assert ("angle_separation", "CRITICAL") in _ids(without)


def test_report_checks(tmp_path: Path) -> None:
    rep_json = write_json(
        tmp_path / "rep.json",
        {
            "limit_violations": [
                {"device": "e1", "model": "sexs", "count": 3, "max_overshoot": 0.012}
            ],
            "load_flow_tolerance": 1e-10,
            "load_flow_mismatch": 3e-11,
        },
    )
    rep = check_output.run(["--report", str(rep_json)])
    assert ("report", "WARNING") in _ids(rep) and ("report", "NOTE") in _ids(rep)
    assert "1.2 % of the limit" in rep.findings[0].message
    clean = write_json(tmp_path / "c.json", {"load_flow_tolerance": 1e-12})
    assert not check_output.run(["--report", str(clean)]).findings


def test_reference_costly(tmp_path: Path) -> None:
    traj = _traj(tmp_path / "t.csv")
    ref = _traj(tmp_path / "ref.csv", vdip=0.8)
    off = check_output.run(["--trajectory", str(traj), "--reference", str(ref)])
    assert not off.findings  # costly: off by default
    rep = check_output.run(
        [
            "--trajectory",
            str(traj),
            "--reference",
            str(ref),
            "--costly",
            "--check",
            "reference",
        ]
    )
    assert "B1.vr 0.1" in rep.findings[0].message
    same = check_output.run(
        [
            "--trajectory",
            str(traj),
            "--reference",
            str(traj),
            "--costly",
            "--check",
            "reference",
        ]
    )
    assert not same.findings
    other = tmp_path / "o.csv"
    pacsv.write_csv(pa.table({"t": [0.0, 1.0], "zz": [1.0, 2.0]}), other)
    rep = check_output.run(
        [
            "--trajectory",
            str(traj),
            "--reference",
            str(other),
            "--costly",
            "--check",
            "reference",
        ]
    )
    assert "no column" in rep.findings[0].message


def test_errors(tmp_path: Path) -> None:
    rep = check_output.run([])
    assert _ids(rep) == [("input", "CRITICAL")]
    with pytest.raises(SystemExit):
        check_output.run(["--profile", "nope", "--report", "x"])
    bad = tmp_path / "bad.csv"
    pacsv.write_csv(pa.table({"x": [1.0]}), bad)
    with pytest.raises(ValueError, match="no 't' column"):
        check_output.run(["--trajectory", str(bad)])


def test_custom_criteria_table(tmp_path: Path) -> None:
    table = write_json(
        tmp_path / "crit.json",
        {
            "profiles": {
                "strict": {
                    "criteria": {
                        "settle_dw_max_pu": {
                            "value": 1e-9,
                            "severity": "CRITICAL",
                            "source": "test",
                        }
                    }
                }
            }
        },
    )
    traj = _traj(tmp_path / "t.csv", dw_end=1e-6)
    rep = check_output.run(
        ["--trajectory", str(traj), "--criteria", str(table), "--profile", "strict"]
    )
    assert _ids(rep) == [("settling", "CRITICAL")]


def test_longest_run() -> None:
    t = np.array([0.0, 1.0, 2.0, 3.0, 4.0])
    assert longest_run(t, np.array([True, True, False, True, True])) == 1.0
    assert longest_run(t, np.array([False, True, True, True, False])) == 2.0
    assert longest_run(t, np.array([False, True, True, True, True])) == 3.0
    assert longest_run(t, np.zeros(5, dtype=bool)) == 0.0
