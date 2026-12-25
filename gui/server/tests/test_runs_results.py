# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Engine runs and results through the API (needs the built engine)."""

# pylint: disable=missing-function-docstring,redefined-outer-name,too-many-statements
from __future__ import annotations

import io
import json
import time
from pathlib import Path
from typing import Any

import numpy as np
import pyarrow as pa
import pyarrow.parquet as pq
import pytest
from fastapi.testclient import TestClient

from stabgui.config import Settings
from stabgui.results import (
    SeriesRef,
    compare,
    csv_text,
    export,
    read_reference,
    transform,
)
from stabgui.runs import (
    CSV_FILE,
    PARQUET_FILE,
    RunManager,
    RunOptions,
    ensure_parquet,
    read_log,
    read_status,
    status_progress,
    trajectory_path,
)
from stabgui.workspace import CaseError, WorkspaceStore

from .conftest import open_case, wait_run


def _run(client: TestClient, ws: str, **opts: object) -> dict[str, Any]:
    r = client.post(f"/api/workspaces/{ws}/runs", json=opts)
    assert r.status_code == 200, r.text
    return wait_run(client, ws, r.json()["id"])


def test_run_options_args() -> None:
    o = RunOptions(solver="cheb", t_end=2, rtol=1e-5, degree=10, window=0.02)
    args = o.args()
    assert args[:2] == ["--solver", "cheb"]
    assert "--lu" in args and args[args.index("--lu") + 1] == "builtin"
    assert "--degree" in args and "--atol" not in args
    with pytest.raises(ValueError):
        RunOptions(t_end=-1)


def test_run_with_sequence_data(
    client: TestClient, settings: Settings, engine: Path
) -> None:
    """An unbalanced fault runs with the case's ``*.sc.json`` (``--sc``)."""
    del engine
    ws = open_case(client, settings, "anderson_ieee9_unbalanced")
    full = client.get(f"/api/workspaces/{ws}").json()
    assert full["check"]["ok"], full["check"]
    info = _run(client, ws, t_end=1.2, dt=0.01)  # cleared at 1.083 s
    assert info["state"] == "finished", info
    at = info["command"].index("--sc")
    assert info["command"][at + 1] == "sequence/ieee9.sc.json"
    run_dir = settings.workdir / "workspaces" / ws / "runs" / info["id"]
    assert (run_dir / "sequence/ieee9.sc.json").read_text() == (
        settings.cases_root / "anderson_ieee9_unbalanced/ieee9.sc.json"
    ).read_text()


def test_kundur_run_and_results(  # pylint: disable=too-many-locals
    client: TestClient, settings: Settings, engine: Path
) -> None:
    del engine
    ws = open_case(client, settings, "kundur_k2a")
    info = _run(client, ws, solver="bdf", t_end=3, dt=0.01)
    assert info["state"] == "finished", info
    assert info["progress"] == 1.0
    assert "bdf:" in info["log"]
    rid = info["id"]
    runs = client.get(f"/api/workspaces/{ws}/runs").json()
    assert runs[0]["id"] == rid

    cols = client.get(f"/api/workspaces/{ws}/runs/{rid}/columns").json()
    by = {c["name"]: c for c in cols}
    assert by["G1.delta"]["kind"] == "machine" and by["G1.delta"]["unit"] == "rad"
    assert by["G1.avr.efd"]["kind"] == "exciter"
    assert by["G1.gov.pm"]["kind"] == "governor"
    assert by["G1.pss.vs"]["kind"] == "pss"
    assert by["B7.vm"]["derived"] and by["L7-8-1.p"]["unit"] == "MW"

    r = client.get(
        f"/api/workspaces/{ws}/runs/{rid}/trajectory",
        params={"columns": ["G1.delta", "B1.vm", "L5-6.p"], "max_points": 100},
    )
    assert r.headers["content-type"] == "application/vnd.apache.arrow.stream"
    table = pa.ipc.open_stream(r.content).read_all()
    assert table.column_names == ["t", "G1.delta", "B1.vm", "L5-6.p"]
    assert table.num_rows == 100
    # the fault at B1 (1.0-1.1 s) drags its voltage down
    t = table.column("t").to_numpy()
    vm = table.column("B1.vm").to_numpy()
    assert vm[(t > 1.02) & (t < 1.08)].max() < 0.2
    csv = client.get(
        f"/api/workspaces/{ws}/runs/{rid}/trajectory",
        params={"columns": ["G1.dw"], "fmt": "csv"},
    )
    assert csv.text.splitlines()[0] == '"t","G1.dw"'
    pqt = client.get(
        f"/api/workspaces/{ws}/runs/{rid}/trajectory",
        params={"columns": ["G1.dw"], "fmt": "parquet"},
    )
    assert pq.read_table(io.BytesIO(pqt.content)).num_rows == 301
    bad = client.get(
        f"/api/workspaces/{ws}/runs/{rid}/trajectory", params={"columns": ["nope"]}
    )
    assert bad.status_code == 400

    op = client.get(f"/api/workspaces/{ws}/runs/{rid}/operating-point").json()
    assert op["report"]["solver"] == "bdf"
    assert op["generators"][0]["p_mw"] == pytest.approx(700.0)
    line = next(x for x in op["lines"] if x["name"] == "L5-6")
    assert line["p_mw"] == pytest.approx(700.0, rel=1e-6)  # all of G1 flows on
    assert len(op["demands"]) == 2
    assert csv_text(op["buses"]).startswith("uid,name,type,vm,va_deg")
    assert csv_text([]) == ""

    cmp = client.post(
        f"/api/workspaces/{ws}/compare",
        json={
            "a": {"source": "run", "run": rid, "column": "G1.dw"},
            "b": {
                "source": "reference",
                "file": "powerfactory_k2a.csv",
                "column": "G1.speed",
                "offset": -1.0,
            },
        },
    ).json()
    assert cmp["samples"] == 301 and cmp["max_abs"] < 1e-3
    same = client.post(
        f"/api/workspaces/{ws}/compare",
        json={
            "a": {"source": "run", "run": rid, "column": "G1.delta"},
            "b": {"source": "run", "run": rid, "column": "G1.delta"},
            "max_points": 50,
        },
    ).json()
    assert same["max_abs"] == 0.0 and len(same["t"]) == 50
    for bad_req in (
        {
            "a": {"source": "run", "column": "G1.dw"},
            "b": {"source": "run", "column": "x"},
        },
        {
            "a": {"source": "reference", "column": "G1.speed"},
            "b": {"source": "run", "run": rid, "column": "G1.dw"},
        },
        {
            "a": {"source": "reference", "file": "powerfactory_k2a.csv", "column": "x"},
            "b": {"source": "run", "run": rid, "column": "G1.dw"},
        },
    ):
        assert (
            client.post(f"/api/workspaces/{ws}/compare", json=bad_req).status_code
            == 400
        )

    # a second run on another solver and the run listing / deletion
    trap = _run(client, ws, solver="trap", t_end=2, h=0.005)
    assert trap["state"] == "finished"
    assert client.delete(f"/api/workspaces/{ws}/runs/{trap['id']}").json()
    assert client.get(f"/api/workspaces/{ws}/runs/{trap['id']}").status_code == 404
    assert (
        client.get(f"/api/workspaces/{ws}/runs/{trap['id']}/columns").status_code == 404
    )
    assert (
        client.get(
            f"/api/workspaces/{ws}/runs/{trap['id']}/operating-point"
        ).status_code
        == 404
    )
    assert client.get("/api/workspaces/zzz/runs").status_code == 404


def test_run_blocked_by_input_check(
    client: TestClient, settings: Settings, engine: Path
) -> None:
    del engine
    ws = open_case(client, settings, "psd_omib")
    dyn = client.get(f"/api/workspaces/{ws}").json()["dynamic"]
    dyn["gencls_array"][0]["generator"] = 999
    client.put(f"/api/workspaces/{ws}/dynamic", json=dyn)
    r = client.post(f"/api/workspaces/{ws}/runs", json={"t_end": 1})
    assert r.status_code == 422
    assert r.json()["check"]["ok"] is False


def test_engine_failure_is_reported(
    client: TestClient, settings: Settings, engine: Path
) -> None:
    ws = open_case(client, settings, "psd_omib")
    net = client.get(f"/api/workspaces/{ws}").json()["network"]
    # the load flow cannot carry 500 p.u. over the lines
    net["generator_array"][1]["pgen"] = 50000.0
    client.put(f"/api/workspaces/{ws}/network", json=net)
    # the engine's --check runs the load flow: the API refuses the run
    r = client.post(f"/api/workspaces/{ws}/runs", json={"t_end": 1})
    assert r.status_code == 422, r.text
    check = r.json()["check"]
    assert check["ok"] is False
    assert any("converge" in i["message"] for i in check["issues"])
    # a run of the workspace without that gate: the engine's own failure
    ws_dir = WorkspaceStore(settings.workdir, settings.libraries, settings.roots).path(
        ws
    )
    mgr = RunManager(engine)
    info = mgr.start(ws, ws_dir, RunOptions(t_end=2))
    mgr.wait(info.id)
    final = RunManager.info(RunManager.run_dir(ws_dir, info.id))
    assert final.state == "failed"
    assert "converge" in (final.error or "")
    rid = info.id
    assert client.get(f"/api/workspaces/{ws}/runs/{rid}/columns").status_code == 404
    op = client.get(f"/api/workspaces/{ws}/runs/{rid}/operating-point").json()
    assert op["report"] is None and op["lines"] == []


def test_stop_checkpoint_kill(
    client: TestClient, settings: Settings, engine: Path
) -> None:
    del engine
    ws = open_case(client, settings, "kundur_k2a")
    rid = client.post(
        f"/api/workspaces/{ws}/runs", json={"t_end": 100000.0, "dt": 1.0}
    ).json()["id"]
    url = f"/api/workspaces/{ws}/runs/{rid}"
    for _ in range(500):
        if client.get(url).json()["state"] == "running":
            break
        time.sleep(0.02)
    assert client.post(f"{url}/signal", json={"action": "kill"}).status_code == 400
    # this engine does not announce SIGUSR1: checkpoint refused, run unharmed
    assert (
        client.post(f"{url}/signal", json={"action": "checkpoint"}).status_code == 409
    )
    assert client.get(url).json()["state"] == "running"
    assert client.delete(url).status_code == 409
    client.post(f"{url}/signal", json={"action": "stop"})
    info = wait_run(client, ws, rid)
    assert info["state"] == "stopped"
    # signalling a finished run is a no-op
    again = client.post(f"{url}/signal", json={"action": "stop"}).json()
    assert again["state"] == "stopped"
    assert (
        client.post(
            "/api/workspaces/zzz/runs/x/signal", json={"action": "stop"}
        ).status_code
        == 404
    )

    rid2 = client.post(
        f"/api/workspaces/{ws}/runs", json={"t_end": 100000.0, "dt": 1.0}
    ).json()["id"]
    url2 = f"/api/workspaces/{ws}/runs/{rid2}"
    for _ in range(500):
        if client.get(url2).json()["state"] == "running":
            break
        time.sleep(0.02)
    client.post(f"{url2}/signal", json={"action": "kill", "confirm": True})
    assert wait_run(client, ws, rid2)["state"] == "killed"


def test_manager_without_engine(tmp_path: Path) -> None:
    mgr = RunManager(None)
    assert mgr.out_file == CSV_FILE and not mgr.can_checkpoint
    with pytest.raises(CaseError, match="not found"):
        mgr.start("ws", tmp_path, RunOptions())
    mgr.wait("nothing")
    with pytest.raises(CaseError):
        RunManager.run_dir(tmp_path, "../x")
    with pytest.raises(CaseError):
        RunManager.run_dir(tmp_path, "missing")


def test_manager_engine_that_cannot_start(tmp_path: Path) -> None:
    ws = tmp_path / "ws"
    (ws / "runs").mkdir(parents=True)
    (ws / "network.json").write_text("{}")
    (ws / "dynamic.dyn.json").write_text("{}")
    mgr = RunManager(tmp_path / "no_such_engine", nice=5)
    info = mgr.start("ws", ws, RunOptions(t_end=1))
    assert info.command[:3] == ["nice", "-n", "5"]
    mgr.wait(info.id)
    final = RunManager.info(RunManager.run_dir(ws, info.id))
    assert final.state == "failed"  # sh: exec fails, exit 127


def test_engine_capabilities(tmp_path: Path) -> None:
    fake = tmp_path / "fake_engine"
    fake.write_text("#!/bin/sh\necho '--out FILE.parquet  SIGUSR1 checkpoint'\n")
    fake.chmod(0o755)
    mgr = RunManager(fake)
    assert mgr.out_file == PARQUET_FILE and mgr.can_checkpoint
    broken = tmp_path / "broken"
    broken.write_text("not executable")
    assert RunManager(broken).out_file == CSV_FILE


def test_status_document(tmp_path: Path) -> None:
    assert read_status(tmp_path) is None
    (tmp_path / "output").mkdir()
    path = tmp_path / "output" / "solver_status.json"
    path.write_text("{half")
    assert read_status(tmp_path) is None
    path.write_text("[]")
    assert read_status(tmp_path) is None
    path.write_text(json.dumps({"status": "running", "realtime": {"sim_time": 2.5}}))
    status = read_status(tmp_path)
    assert status is not None and status_progress(status, 10.0) == 0.25
    assert status_progress({"progress": 1.5}, 10.0) == 1.0
    assert status_progress({"status": "x"}, 10.0) is None


def test_trajectory_files(tmp_path: Path) -> None:
    assert trajectory_path(tmp_path) is None
    (tmp_path / CSV_FILE).write_text("t,x\n0,1\n1,2\n")
    assert trajectory_path(tmp_path) == tmp_path / CSV_FILE
    parquet = ensure_parquet(tmp_path)
    assert trajectory_path(tmp_path) == parquet
    assert ensure_parquet(tmp_path) == parquet
    text, off = read_log(tmp_path)
    assert text == "" and off == 0
    (tmp_path / "engine.log").write_text("hello\nworld\n")
    text, off = read_log(tmp_path, 6)
    assert text == "world\n" and off == 12


def test_reference_and_compare_helpers(settings: Settings) -> None:
    ref = read_reference(settings.cases_root / "psd_omib/reference/Test01_delta.csv")
    assert ref.column_names == ["t", "col1"]
    y = np.array([3.0, -3.0])
    assert transform(SeriesRef(column="x", unwrap=True), y)[1] == pytest.approx(
        -3.0 + 2 * np.pi
    )
    t = np.linspace(0, 1, 11)
    with pytest.raises(CaseError, match="overlap"):
        compare(t, t, t + 5, t, 10)
    res = compare(t, t, t, t + 0.5, 100)
    assert res.max_abs == pytest.approx(0.5) and res.samples == 11
    table = pa.table({"t": [0.0, 1.0]})
    assert export(table, "csv").startswith(b'"t"')
    with pytest.raises(CaseError, match="empty"):
        empty = settings.workdir / "empty.csv"
        settings.workdir.mkdir(parents=True, exist_ok=True)
        empty.write_text("")
        read_reference(empty)
