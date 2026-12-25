# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""OpenModelica backends (docker and OMPython faked), case merging,
the comparison's diff kinds and the error paths of the command lines."""

from __future__ import annotations

import json
import math
import stat
import subprocess
import sys
import types
from pathlib import Path
from typing import Any, ClassVar

import pytest

from gtopt_stability_openipsl import _case as _case_mod
from gtopt_stability_openipsl import _omc
from gtopt_stability_openipsl._case import CaseError, load_case, merge_documents
from gtopt_stability_openipsl._compare_model import (
    compare,
    from_json_value,
    to_json_value,
)
from gtopt_stability_openipsl._mo import Component, Model
from gtopt_stability_openipsl.cli import export_main, run_main

REPO = Path(__file__).resolve().parents[2]


def _job(tmp_path: Path) -> _omc.OmcJob:
    return _omc.OmcJob(
        model_file=tmp_path / "m.mo",
        model_name="m",
        work=tmp_path,
        openipsl=tmp_path,
        stop_time=1.0,
        intervals=10,
    )


def test_run_mos(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> None:
    calls: list[list[str]] = []

    def fake_run(cmd: list[str], **_: Any) -> subprocess.CompletedProcess[str]:
        calls.append(cmd)
        if cmd[-1] == "run_omc.mos":
            (tmp_path / "omc_res.csv").write_text("time\n0\n")
        return subprocess.CompletedProcess(cmd, 0)

    monkeypatch.setattr(_omc.subprocess, "run", fake_run)
    job = _job(tmp_path)
    assert job.variable_filter() == ".*"
    _omc.run_mos(job)
    assert [c[-1] for c in calls] == ["install_msl.mos", "run_omc.mos"]
    assert "$ docker run" in (tmp_path / "omc.log").read_text()
    # a failing simulation
    monkeypatch.setattr(
        _omc.subprocess, "run", lambda cmd, **_: subprocess.CompletedProcess(cmd, 3)
    )
    with pytest.raises(_omc.OmcError, match="exit 3"):
        _omc.run_mos(job)
    # a run that writes nothing
    (tmp_path / "omc_res.csv").unlink()
    monkeypatch.setattr(
        _omc.subprocess, "run", lambda cmd, **_: subprocess.CompletedProcess(cmd, 0)
    )
    with pytest.raises(_omc.OmcError, match=r"no omc_res\.csv"):
        _omc.run_mos(job)


class _FakeSession:
    sent: ClassVar[list[str]] = []

    def __init__(self, docker: str, dockerExtraArgs: list[str]) -> None:
        self.docker = docker
        self.args = dockerExtraArgs
        self.work = Path(dockerExtraArgs[dockerExtraArgs.index("-v") + 1].split(":")[0])

    def sendExpression(self, expr: str) -> Any:
        self.sent.append(expr)
        if expr.startswith("simulate"):
            (self.work / "omc_res.csv").write_text("time\n0\n")
        return not (expr.startswith("loadFile") and "bad" in expr)


def test_run_ompython(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> None:
    mod = types.ModuleType("OMPython")
    mod.OMCSessionDocker = _FakeSession  # type: ignore[attr-defined]
    monkeypatch.setitem(sys.modules, "OMPython", mod)
    _omc.run_ompython(_job(tmp_path))
    assert any(s.startswith("simulate(m") for s in _FakeSession.sent)
    assert _FakeSession.sent[-1] == "quit()"
    bad = _job(tmp_path)
    bad.model_file = tmp_path / "bad.mo"
    with pytest.raises(_omc.OmcError, match="failed"):
        _omc.run_ompython(bad)
    monkeypatch.setitem(sys.modules, "OMPython", types.ModuleType("OMPython"))
    with pytest.raises(_omc.OmcError, match="no docker session"):
        _omc.run_ompython(_job(tmp_path))


def test_merge_documents_uses_gtopt(monkeypatch: pytest.MonkeyPatch) -> None:
    class Rep:
        def __init__(self, ok: bool) -> None:
            self.ok = ok
            self.merged = {"bus_array": [1]}
            self.issues = [] if ok else [{"message": "uid clash"}]

    fake = types.ModuleType("gtopt_shared.merge_by_uid")
    fake.merge_documents = lambda docs: Rep(len(docs) == 2)  # type: ignore[attr-defined]
    monkeypatch.setitem(sys.modules, "gtopt_shared.merge_by_uid", fake)
    assert merge_documents([("a", {"x": 1})]) == {"x": 1}
    assert merge_documents([("a", {}), ("b", {})]) == {"bus_array": [1]}
    with pytest.raises(CaseError, match="uid clash"):
        merge_documents([("a", {}), ("b", {}), ("c", {})])


def test_load_case_errors(tmp_path: Path) -> None:
    bad = tmp_path / "bad.json"
    bad.write_text("[1]")
    with pytest.raises(CaseError, match="not a JSON object"):
        load_case([bad])
    broken = tmp_path / "broken.json"
    broken.write_text("{")
    with pytest.raises(CaseError):
        load_case([broken])
    nonet = tmp_path / "n.dyn.json"
    nonet.write_text(json.dumps({"protection_files": ["p.json"]}))
    with pytest.raises(CaseError, match="names no network"):
        load_case([nonet])


def test_json_values_round_trip() -> None:
    for v in (True, 1.5, 3, math.inf, -math.inf, complex(1, math.inf), [1.0, 2.0], "s"):
        assert from_json_value(to_json_value(v)) == v
    assert to_json_value(1e60) == "inf"
    assert from_json_value(to_json_value(object()))


def test_compare_diff_kinds() -> None:
    snap = {
        "components": {
            "b": {
                "cls": "OpenIPSL.Electrical.Buses.Bus",
                "explicit": {},
                "effective": {},
            },
            "x": {
                "cls": "K.A",
                "explicit": {"k": 1.0, "u": 2.0},
                "effective": {"k": 1.0},
            },
            "y": {"cls": "K.B", "explicit": {}, "effective": {}},
            "z": {"cls": "K.C", "explicit": {}, "effective": {}},
            "l": {
                "cls": "OpenIPSL.Electrical.Loads.PSSE.Load_variation",
                "explicit": {"d_P": 1.0},
                "effective": {},
            },
        },
        "connections": [["x.p", "b.p"], ["x.u", "y.y"]],
    }
    m = Model("m")
    m.add(Component("OpenIPSL.Electrical.Buses.Bus", "b"))
    m.add(Component("K.A", "x", {"k": 2.0, "P_0": 1e6}))
    m.add(Component("K.X", "z"))
    m.add(Component("K.D", "w"))
    m.add(Component("OpenIPSL.Electrical.Loads.PSSE.Load", "l"))
    m.connect("x.p", "w.p")
    kinds = {d.kind for d in compare(m, snap, {"K.A": {"P_0": 2e6}})}
    assert kinds == {
        "param",
        "pf",
        "missing",
        "class",
        "extra",
        "pins",
        "unverified",
        "driver",
    }


def test_export_cli_errors(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    ieee9 = REPO / "cases" / "ieee9_classical"
    # no load flow in the case and no --pf
    rc = export_main(
        [
            "--dyn",
            str(ieee9 / "ieee9.dyn.json"),
            "--case",
            str(ieee9 / "ieee9.json"),
            "-o",
            str(tmp_path),
        ]
    )
    assert rc == 2 and "vm / va_deg" in capsys.readouterr().err


FAKE = """#!{python}
import json, pathlib, sys
a = sys.argv
if "--protection-out" in a:
    d = pathlib.Path(a[a.index("--protection-out") + 1])
    (d / "events.csv").write_text(
        "t_s,device,stage,action,target,amount_mw,detail\\n1.5,uf,1,shed_load,D,10,\\n"
    )
    sys.exit(0)
rep = a[a.index("--report") + 1]
json.dump({report}, open(rep, "w"))
open(a[a.index("--out") + 1], "w").write("t,G.vm\\n0,1\\n2,1\\n")
"""


def test_run_cli_replays_protections(
    tmp_path: Path, capsys: pytest.CaptureFixture[str], monkeypatch: pytest.MonkeyPatch
) -> None:
    net = {
        "options": {"name": "p", "s_base": 100.0, "f_base": 50.0},
        "bus_array": [{"uid": 1, "name": "G", "type": "slack"}],
        "line_array": [],
        "generator_array": [{"uid": 1, "name": "G1", "bus": 1, "pgen": 20.0}],
        "demand_array": [{"uid": 1, "name": "D", "bus": 1, "p": 20.0, "q": 0.0}],
    }
    (tmp_path / "n.json").write_text(json.dumps(net))
    dyn = tmp_path / "d.dyn.json"
    dyn.write_text(
        json.dumps({"network": "n.json", "edac_array": [{"uid": 1, "name": "E"}]})
    )
    report = {
        "buses": [{"uid": 1, "vm": 1.0, "va_deg": 0.0}],
        "generators": [{"uid": 1, "p_mw": 20.0, "q_mvar": 0.0}],
    }
    eng = tmp_path / "eng"
    eng.write_text(FAKE.format(python=sys.executable, report=repr(report)))
    eng.chmod(eng.stat().st_mode | stat.S_IEXEC)
    omc = tmp_path / "omc.csv"
    omc.write_text("time,G.v\n0,1\n2,1\n")
    out = tmp_path / "run"
    base = ["--dyn", str(dyn), "-o", str(out), "--t-end", "2", "--gtopt-stab", str(eng)]
    # protections without a replay: unsupported
    assert run_main([*base, "--omc-csv", str(omc)]) == 2
    assert "protection" in capsys.readouterr().err
    assert run_main([*base, "--omc-csv", str(omc), "--replay-protections"]) == 0
    mo = next(out.glob("*.mo")).read_text()
    assert "D_shed1_breaker" in mo
    # the dry run stops before the switching log exists
    dry = tmp_path / "dry"
    assert (
        run_main([*base[:2], "-o", str(dry), "--dry-run", "--replay-protections"]) == 0
    )
    assert "--protection-out" in capsys.readouterr().out
    # the mos backend through a fake docker
    calls: list[list[str]] = []

    def fake_run(cmd: list[str], **kw: Any) -> subprocess.CompletedProcess[str]:
        if cmd[0] == "docker":
            calls.append(cmd)
            if cmd[-1] == "run_omc.mos":
                (out / "omc_res.csv").write_text("time,G.v\n0,1\n2,1\n")
            return subprocess.CompletedProcess(cmd, 0)
        return real_run(cmd, **kw)

    real_run = subprocess.run
    monkeypatch.setattr(subprocess, "run", fake_run)
    assert run_main([*base, "--replay-protections", "--backend", "mos"]) == 0
    assert calls and calls[-1][-1] == "run_omc.mos"


def test_dyn_layers_accumulate(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    """``--dyn a --dyn b`` merges both layers (a repeated flag used to keep
    only the last one)."""
    seen: list[list[str]] = []

    def fake_merge(docs: list[tuple[str, dict[str, Any]]]) -> dict[str, Any]:
        seen.append([n for n, _ in docs])
        out: dict[str, Any] = {}
        for _, d in docs:
            out.update(d)
        return out

    monkeypatch.setattr(_case_mod, "merge_documents", fake_merge)
    ieee9 = REPO / "cases" / "ieee9_classical"
    ev = tmp_path / "ev.json"
    ev.write_text(json.dumps({"event_array": []}))
    rc = export_main(
        [
            "--dyn",
            str(ieee9 / "ieee9.dyn.json"),
            "--dyn",
            str(ev),
            "--case",
            str(ieee9 / "ieee9.json"),
            "-o",
            str(tmp_path / "o"),
            "--dyn-only",
        ]
    )
    assert rc == 0, capsys.readouterr().err
    assert seen[0] == ["ieee9.dyn.json", "ev.json"]
