# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Protection records: library files, overrides, run outputs."""

from __future__ import annotations

import copy
import stat
from pathlib import Path
from typing import Any

import pyarrow as pa
import pyarrow.csv as pacsv
import pytest
from fastapi.testclient import TestClient

from stabgui.case_files import Layer, merge, split
from stabgui.config import Settings
from stabgui.protections import (
    OVERRIDE_KEY,
    PROTECTION_DIR,
    ProtectionEdit,
    has_protections,
    number_overrides,
    read_protection_results,
)
from stabgui.runs import REPORT_FILE, RunManager, read_phases
from stabgui.schema import engine_flags
from stabgui.workspace import DYNAMIC_FILE

from .conftest import need_case, open_case, wait_run

EDAC = {
    "uid": 1,
    "name": "EDAC_L1_s1",
    "scheme": "edac",
    "stage": 1,
    "demand": 1,
    "f_hz": 49.3,
    "delay": 0.1,
    "shed_fraction": 0.05,
}
INST = Layer(name="case.dyn.json", document="dynamic", kind="instance")
LIB = Layer(name="edac.json", document="dynamic", kind="library")
NET = Layer(name="net.json", document="network", kind="instance")


def _layers(overrides: list[Any] | None = None) -> list[tuple[Layer, Any]]:
    inst: dict[str, Any] = {"protection_files": ["edac.json"]}
    if overrides is not None:
        inst[OVERRIDE_KEY] = overrides
    return [
        (NET, {"bus_array": [{"uid": 1, "name": "b1"}]}),
        (INST, inst),
        (LIB, {"version": 1, "edac_array": [dict(EDAC)]}),
    ]


def _ov(**kw: Any) -> dict[str, Any]:
    return {"uid": 1, "array": "edac_array", "record": 1, "field": "f_hz", **kw}


def test_merge_applies_overrides() -> None:
    """An instance override changes the library value; provenance "override"."""
    m = merge(_layers([_ov(value=49.4, reason="study")]))
    assert m.dynamic["edac_array"][0]["f_hz"] == 49.4
    assert OVERRIDE_KEY not in m.dynamic
    origin = m.elements["dynamic:edac_array/1"]
    assert origin.file == "edac.json" and origin.kind == "library"
    assert origin.fields == {"f_hz": "override"}
    assert m.protection_overrides[0]["reason"] == "study"
    assert not m.issues
    assert has_protections(m.dynamic)
    assert not has_protections({"edac_array": []})


@pytest.mark.parametrize(
    ("ov", "text"),
    [
        (_ov(record=9, value=1.0), "no edac_array record with uid 9"),
        (_ov(array="bus_array", value=1.0), "no bus_array record"),
        (_ov(field="name", value=1.0), "'name' cannot be overridden"),
    ],
)
def test_merge_reports_bad_overrides(ov: dict[str, Any], text: str) -> None:
    """Dangling, foreign-array and non-numeric overrides are merge issues."""
    m = merge(_layers([ov, "not a record"]))
    assert [i.message for i in m.issues if text in i.message], m.issues
    assert m.dynamic["edac_array"][0]["f_hz"] == 49.3


def _split(
    layers: list[tuple[Layer, Any]],
    change: dict[str, Any],
    edits: list[ProtectionEdit] | None = None,
) -> dict[str, Any]:
    old = merge(layers)
    dyn = copy.deepcopy(old.dynamic)
    dyn["edac_array"][0].update(change)
    for k in [k for k, v in change.items() if v is None]:
        del dyn["edac_array"][0][k]
    new = split(
        layers,
        old,
        {"network": old.network, "dynamic": dyn},
        [],
        (),
        edits or [],
    )
    return {layer.name: data for layer, data in new}


def test_split_writes_overrides_to_the_instance() -> None:
    """Edited settings of a library record become instance overrides."""
    files = _split(_layers(), {"f_hz": 49.45, "delay": 0.2})
    assert files["edac.json"]["edac_array"] == [EDAC]
    assert files["edac.json"]["version"] == 1
    ovs = files["case.dyn.json"][OVERRIDE_KEY]
    assert [(o["uid"], o["field"], o["value"]) for o in ovs] == [
        (1, "delay", 0.2),
        (2, "f_hz", 49.45),
    ]
    # merged again: the same effective values
    m = merge([(NET, {}), (INST, files["case.dyn.json"]), (LIB, files["edac.json"])])
    assert m.dynamic["edac_array"][0]["f_hz"] == 49.45


def test_split_keeps_existing_overrides_and_drops_reverted() -> None:
    """An existing override keeps uid + reason; back to the library value drops it."""
    layers = _layers([_ov(uid=7, value=49.4, reason="study")])
    files = _split(layers, {"f_hz": 49.5})
    assert files["case.dyn.json"][OVERRIDE_KEY] == [
        _ov(uid=7, value=49.5, reason="study")
    ]
    files = _split(layers, {"f_hz": 49.3})
    assert OVERRIDE_KEY not in files["case.dyn.json"]


def test_split_structural_change_and_library_edit() -> None:
    """Non-setting changes and asked edits go to the library file."""
    files = _split(_layers(), {"name": "renamed", "scheme": None})
    rec = files["edac.json"]["edac_array"][0]
    assert rec["name"] == "renamed" and "scheme" not in rec
    assert OVERRIDE_KEY not in files["case.dyn.json"]
    edit = ProtectionEdit(array="edac_array", record=1, field="f_hz", value=49.6)
    files = _split(_layers(), {"f_hz": 49.6}, [edit])
    assert files["edac.json"]["edac_array"][0]["f_hz"] == 49.6
    assert OVERRIDE_KEY not in files["case.dyn.json"]
    # an edit of a record that is not in a library changes nothing
    bad = ProtectionEdit(array="edac_array", record=5, field="f_hz", value=1.0)
    files = _split(_layers(), {}, [bad])
    assert files["edac.json"]["edac_array"] == [EDAC]


def test_number_overrides() -> None:
    """New overrides get uids after the largest one."""
    out = number_overrides([{"field": "a"}, {"uid": 4, "field": "b"}])
    assert [(o["uid"], o["field"]) for o in out] == [(4, "b"), (5, "a")]


def test_kundur_edac_case_opens(client: TestClient, settings: Settings) -> None:
    """The demo case: shared network, library layer, override + library edit."""
    need_case(settings, "kundur_edac")
    ws = open_case(client, settings, "kundur_edac")
    w = client.get(f"/api/workspaces/{ws}").json()
    layers = {x["name"]: x["kind"] for x in w["case"]["layers"]}
    assert layers["edac.json"] == "library"
    assert layers["../kundur_k2a/k2a.json"] == "instance"
    net, dyn = w["network"], w["dynamic"]
    assert len(dyn["edac_array"]) == 8
    assert len(dyn["frequency_meter_array"]) == 2
    # override f_hz of stage 1 of L1 through the API, then edit the library
    dyn["edac_array"][0]["f_hz"] = 49.35
    r = client.put(f"/api/workspaces/{ws}/case", json={"network": net, "dynamic": dyn})
    assert r.status_code == 200, r.text
    assert r.json()["dynamic"]["edac_array"][0]["f_hz"] == 49.35
    origin = r.json()["case"]["elements"]["dynamic:edac_array/1"]
    assert origin["fields"] == {"f_hz": "override"}
    r = client.put(
        f"/api/workspaces/{ws}/case",
        json={
            "network": net,
            "dynamic": dyn,
            "protection_edits": [
                {"array": "edac_array", "record": 1, "field": "f_hz", "value": 49.35}
            ],
        },
    )
    assert r.status_code == 200, r.text
    assert r.json()["case"]["elements"]["dynamic:edac_array/1"]["fields"] == {}
    assert r.json()["dynamic"]["edac_array"][0]["f_hz"] == 49.35


@pytest.mark.parametrize(
    ("case", "network", "rows"),
    [
        ("kundur_edac", "../kundur_k2a/k2a.json", 8),
        ("ieee39_ufls", "../pf2gtopt_ieee39/IEEE_39.net.json", 95),
    ],
)
def test_protection_demos_open(
    client: TestClient, settings: Settings, case: str, network: str, rows: int
) -> None:
    """Both demos: the README's network, the library, a valid case."""
    need_case(settings, case)
    ws = open_case(client, settings, case)
    w = client.get(f"/api/workspaces/{ws}").json()
    assert w["meta"]["network_file"] == network
    assert any(x["kind"] == "library" for x in w["case"]["layers"])
    assert len(w["dynamic"]["edac_array"]) == rows
    errors = [i for i in w["check"]["issues"] if i["severity"] == "error"]
    assert not errors, errors


def _write_csv(path: Path, cols: dict[str, list[Any]]) -> None:
    pacsv.write_csv(pa.table(cols), path)


def test_read_protection_results(tmp_path: Path) -> None:
    """The three CSVs of --protection-out, an empty one included."""
    assert read_protection_results(tmp_path) is None
    d = tmp_path / PROTECTION_DIR
    d.mkdir()
    _write_csv(
        d / "events.csv",
        {
            "t_s": [1.0],
            "device": ["EDAC_L1_s1"],
            "stage": [1],
            "action": ["shed_load"],
            "target": ["L1"],
            "amount_mw": [48.35],
            "detail": [""],
        },
    )
    (d / "shed_by_stage.csv").write_text("", encoding="utf-8")
    res = read_protection_results(tmp_path)
    assert res is not None
    assert res.events[0]["action"] == "shed_load"
    assert res.shed_by_stage == [] and res.frequency_metrics == []


def _fake_engine(tmp_path: Path, help_text: str) -> Path:
    exe = tmp_path / "fake_stab"
    exe.write_text(f"#!/bin/sh\necho '{help_text}'\n", encoding="utf-8")
    exe.chmod(exe.stat().st_mode | stat.S_IXUSR)
    return exe


def test_protection_args(tmp_path: Path) -> None:
    """--protection-out only with protections and an engine that has it."""
    run_dir = tmp_path / "run"
    run_dir.mkdir()
    (run_dir / DYNAMIC_FILE).write_text(
        '{"edac_array": [{"uid": 1}], "event_array": '
        '[{"time": 2.5}, {"time": 1.0}, {"name": "x"}]}',
        encoding="utf-8",
    )
    new = RunManager(_fake_engine(tmp_path, "--protection-out DIR --t-event S"))
    args = new._protection_args(run_dir)  # pylint: disable=protected-access
    assert args == ["--protection-out", PROTECTION_DIR, "--t-event", "1.0"]
    old = RunManager(_fake_engine(tmp_path / "run", "--out FILE"))
    assert not old._protection_args(run_dir)  # pylint: disable=protected-access
    assert not RunManager(None)._protection_args(run_dir)  # pylint: disable=protected-access
    assert engine_flags(str(tmp_path / "missing")) == frozenset()


def test_run_writes_protection_outputs(
    client: TestClient, settings: Settings, engine: Path
) -> None:
    """A real run of kundur_edac sheds load and reports the meters."""
    if "--protection-out" not in engine_flags(str(engine)):
        pytest.skip("gtopt_stab has no --protection-out yet")
    need_case(settings, "kundur_edac")
    ws = open_case(client, settings, "kundur_edac")
    r = client.post(f"/api/workspaces/{ws}/runs", json={"t_end": 5.0})
    assert r.status_code == 200, r.text
    run = r.json()["id"]
    info = wait_run(client, ws, run)
    assert info["state"] == "finished", info.get("log")
    assert "--protection-out" in info["command"]
    res = client.get(f"/api/workspaces/{ws}/runs/{run}/protection").json()
    assert any(e["action"] == "shed_load" for e in res["events"])
    assert res["shed_by_stage"]
    assert any(m["signal"].endswith(".f") for m in res["frequency_metrics"])


def test_protection_404(client: TestClient, settings: Settings) -> None:
    """A run without protection outputs answers 404."""
    ws = open_case(client, settings, "kundur_k2a")
    r = client.get(f"/api/workspaces/{ws}/runs/nope/protection")
    assert r.status_code == 404


def test_read_phases(tmp_path: Path) -> None:
    """The engine's phase timings from report.json (newer engines only)."""
    assert read_phases(tmp_path) is None
    (tmp_path / REPORT_FILE).write_text(
        '{"phases": {"load_s": 0.01, "build_s": 0.2, "integrate_s": 3,'
        ' "write_s": 0.05, "other": 1, "bad": "x"}}',
        encoding="utf-8",
    )
    assert read_phases(tmp_path) == {
        "load_s": 0.01,
        "build_s": 0.2,
        "integrate_s": 3.0,
        "write_s": 0.05,
    }
    (tmp_path / REPORT_FILE).write_text('{"phases": {"x": 1}}', encoding="utf-8")
    assert read_phases(tmp_path) is None


def test_ieee39_hli_variant_opens(client: TestClient, settings: Settings) -> None:
    """The Li et al. 2020 inertia variant shares the network and library."""
    need_case(settings, "ieee39_ufls")
    r = client.post(
        "/api/workspaces",
        json={
            "path": str(settings.cases_root / "ieee39_ufls"),
            "dynamic": "ieee39_ufls_hli.dyn.json",
        },
    )
    assert r.status_code == 200, r.text
    w = client.get(f"/api/workspaces/{r.json()['id']}").json()
    assert w["meta"]["dynamic_file"] == "ieee39_ufls_hli.dyn.json"
    assert len(w["dynamic"]["edac_array"]) == 95
