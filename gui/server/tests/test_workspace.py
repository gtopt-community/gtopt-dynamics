# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Case discovery, workspaces, uploads and the API around them."""

# pylint: disable=missing-function-docstring,redefined-outer-name
from __future__ import annotations

import io
import json
import stat
import zipfile
from pathlib import Path

import pytest
from fastapi.testclient import TestClient

from stabgui.config import Settings, find_engine, is_within, load_settings
from stabgui.workspace import (
    CaseError,
    WorkspaceStore,
    describe_case,
    find_case_dir,
    list_cases,
    read_json,
    safe_extract_zip,
    upload_name,
)

from .conftest import open_case


def _zip(members: dict[str, bytes]) -> bytes:
    buf = io.BytesIO()
    with zipfile.ZipFile(buf, "w") as zf:
        for name, data in members.items():
            zf.writestr(name, data)
    return buf.getvalue()


def test_settings_from_env(tmp_path: Path) -> None:
    fake = tmp_path / "gtopt_dyn"
    fake.write_text("")
    s = load_settings(
        {
            "GTOPT_DYN_BIN": str(fake),
            "STABGUI_WORKDIR": str(tmp_path / "w"),
            "STABGUI_ROOTS": str(tmp_path / "extra"),
            "STABGUI_PORT": "9999",
            "GTOPT_GUI_ALLOWED_HOSTS": "gui.lan, other",
        }
    )
    assert s.engine == fake
    assert s.port == 9999
    assert (tmp_path / "extra").resolve() in s.roots
    assert s.allowed_hosts == frozenset({"gui.lan", "other"})
    assert s.cases_root.name == "cases"
    assert find_engine(tmp_path, {"GTOPT_DYN_BIN": str(tmp_path / "missing")}) is None
    # the install prefix (~/opt/gtopt-stability by default), after the build
    pre = {"GTOPT_STABILITY_PREFIX": str(tmp_path / "opt")}
    assert find_engine(tmp_path, pre) is None
    (tmp_path / "opt" / "bin").mkdir(parents=True)
    installed = tmp_path / "opt" / "bin" / "gtopt_dyn"
    installed.write_text("")
    assert find_engine(tmp_path, pre) == installed
    (tmp_path / "build-x" / "standalone").mkdir(parents=True)
    built = tmp_path / "build-x" / "standalone" / "gtopt_dyn"
    built.write_text("")
    assert find_engine(tmp_path, pre) == built
    assert is_within(tmp_path / "a" / ".." / "extra", (tmp_path.resolve(),))
    assert not is_within(Path("/etc"), (tmp_path.resolve(),))


def test_list_and_describe(settings: Settings) -> None:
    cases = {c.name: c for c in list_cases(settings.roots, settings.workdir)}
    assert {"kundur_k2a", "psd_omib", "psd_three_bus", "ieee9_classical"} <= set(cases)
    k2a = cases["kundur_k2a"]
    assert k2a.networks == ["k2a.json"]
    assert k2a.references == [
        "reference/k2a_golden_pre_kernel.csv",
        "reference/powerfactory_k2a.csv",
    ]
    assert k2a.readme and "Kundur" in k2a.readme
    assert len(cases["psd_three_bus"].dynamics) == 3
    assert describe_case(settings.cases_root) is None
    assert describe_case(settings.cases_root / "nope") is None
    assert not list_cases((settings.cases_root / "nope",))


def test_store_roundtrip(settings: Settings) -> None:
    store = WorkspaceStore(settings.workdir)
    meta = store.open_case(settings.cases_root / "psd_three_bus", None, "sexs.dyn.json")
    assert meta.name == "psd_three_bus/sexs"
    assert store.list_all()[0].id == meta.id
    net = store.read(meta.id, "network")
    net["bus_array"][0]["name"] = "renamed"
    store.write(meta.id, "network", net)
    assert store.read(meta.id, "network")["bus_array"][0]["name"] == "renamed"
    assert store.layout(meta.id) is None
    store.write_layout(meta.id, {"buses": {"1": [0.1, 0.2]}})
    assert store.layout(meta.id) == {"buses": {"1": [0.1, 0.2]}}
    assert store.references(meta.id) == [
        "SEXS_RESULTS.csv",
        "TEST_GENROU.csv",
        "TEST_GENROU_NO_SAT.csv",
        "sexs_golden_pre_kernel.csv",
    ]
    name = store.add_reference(meta.id, "C:\\data\\mine.csv", b"t,x\n0,1\n")
    assert name == "mine.csv"
    with pytest.raises(CaseError):
        store.add_reference(meta.id, "mine.txt", b"")
    with pytest.raises(CaseError):
        store.reference_path(meta.id, "nope.csv")
    with zipfile.ZipFile(io.BytesIO(store.export_zip(meta.id))) as zf:
        names = set(zf.namelist())
    assert names >= {
        "three_bus.json",
        "sexs.dyn.json",
        "reference/mine.csv",
    }
    out = settings.workdir / "saved"
    written = store.save_as(meta.id, out, settings.roots, overwrite=False)
    assert len(written) == 2
    with pytest.raises(CaseError, match="exists"):
        store.save_as(meta.id, out, settings.roots, overwrite=False)
    store.save_as(meta.id, out, settings.roots, overwrite=True)
    with pytest.raises(CaseError, match="outside"):
        store.save_as(meta.id, Path("/etc/x"), settings.roots, overwrite=True)
    with pytest.raises(CaseError):
        store.read(meta.id, "other")
    with pytest.raises(CaseError):
        store.open_case(settings.cases_root / "psd_omib", "nope.json", None)
    with pytest.raises(CaseError):
        store.open_case(settings.cases_root, None, None)
    store.delete(meta.id)
    with pytest.raises(CaseError):
        store.meta(meta.id)
    with pytest.raises(CaseError, match="bad workspace"):
        store.path("../x")


def test_side_car_without_network_takes_the_one_of_its_name(settings: Settings) -> None:
    """Bus and line uids of the two operating points differ."""
    store = WorkspaceStore(settings.workdir, settings.libraries, settings.roots)
    case = settings.cases_root / "stepss_nordic"
    for op in ("a", "b"):
        for part in ("", ".gov", ".ltc"):
            meta = store.open_case(case, None, f"nordic_{op}{part}.dyn.json")
            assert meta.network_file == f"nordic_{op}.net.json"


def test_sequence_data_is_not_a_network(settings: Settings) -> None:
    """``*.sc.json`` is the engine's ``--sc``: kept with the case, exported,
    saved, and never offered as a network; the network of another case is
    copied into the exported / saved case, never written back."""
    cases = settings.cases_root
    info = describe_case(cases / "anderson_ieee9_unbalanced")
    assert info is not None
    assert info.networks == ["../ieee9_classical/ieee9.json"]
    assert info.sequences == ["ieee9.sc.json"]
    smib = describe_case(cases / "smib_scr_regcc")
    assert smib is not None and smib.sequences == ["regcc.sc.json"]
    assert "regcc.sc.json" not in smib.networks

    store = WorkspaceStore(settings.workdir, roots=settings.roots)
    ws = store.open_case(Path(info.path), None, "ieee9_1ph_b7.dyn.json").id
    source = (Path(info.path) / "ieee9.sc.json").read_text()
    assert [p.name for p in store.sequences(ws)] == ["ieee9.sc.json"]
    assert store.sequences(ws)[0].read_text() == source
    classical = cases / "ieee9_classical" / "ieee9.json"
    before = classical.read_text()
    net = store.read(ws, "network")
    net["bus_array"][0]["name"] = "renamed"
    store.write(ws, "network", net)
    out = settings.workdir / "unbalanced"
    written = store.save_as(ws, out, settings.roots, overwrite=False)
    assert sorted(Path(w).name for w in written) == [
        "ieee9.json",
        "ieee9.sc.json",
        "ieee9_1ph_b7.dyn.json",
    ]
    assert read_json(out / "ieee9.json")["bus_array"][0]["name"] == "renamed"
    assert (out / "ieee9.sc.json").read_text() == source
    assert classical.read_text() == before
    (out / "ieee9.json").unlink()
    (out / "ieee9_1ph_b7.dyn.json").unlink()
    with pytest.raises(CaseError, match=r"ieee9\.sc\.json exists"):
        store.save_as(ws, out, settings.roots, overwrite=False)
    # the exported zip opens as a case with its sequence data
    again = store.open_upload({"case.zip": store.export_zip(ws)})
    assert again.network_file == "ieee9.json"
    assert [p.name for p in store.sequences(again.id)] == ["ieee9.sc.json"]


def test_a_side_car_uses_its_own_sequence_file(tmp_path: Path) -> None:
    """``<stem>.sc.json`` wins over the case's other sequence files."""
    for name in ("net.json", "a.dyn.json", "b.dyn.json", "a.sc.json", "z.sc.json"):
        (tmp_path / name).write_text("{}")
    store = WorkspaceStore(tmp_path / "work")
    a = store.open_case(tmp_path, None, "a.dyn.json").id
    b = store.open_case(tmp_path, None, "b.dyn.json").id
    assert [p.name for p in store.sequences(a)] == ["a.sc.json"]
    assert [p.name for p in store.sequences(b)] == ["a.sc.json", "z.sc.json"]


def test_uploads(settings: Settings) -> None:
    store = WorkspaceStore(settings.workdir)
    omib = settings.cases_root / "psd_omib"
    files = {p.name: p.read_bytes() for p in omib.glob("*.json")}
    assert store.open_upload(files).network_file == "omib.json"
    zipped = _zip({f"case/{k}": v for k, v in files.items()})
    assert store.open_upload({"case.zip": zipped}).dynamic_file == "omib.dyn.json"
    with pytest.raises(CaseError, match="no network"):
        store.open_upload({"only.dyn.json": files["omib.dyn.json"]})
    with pytest.raises(CaseError):
        store.open_upload({"..": b""})
    with pytest.raises(CaseError):
        upload_name(".hidden")


def test_zip_safety(tmp_path: Path) -> None:
    with pytest.raises(CaseError, match="not a zip"):
        safe_extract_zip(b"nope", tmp_path)
    buf = io.BytesIO()
    with zipfile.ZipFile(buf, "w") as zf:
        info = zipfile.ZipInfo("link")
        info.external_attr = (stat.S_IFLNK | 0o777) << 16
        zf.writestr(info, "/etc/passwd")
    with pytest.raises(CaseError, match="symbolic link"):
        safe_extract_zip(buf.getvalue(), tmp_path)
    # zipfile drops '..' and absolute parts: everything stays below dest
    safe_extract_zip(_zip({"../evil.json": b"{}", "/abs.json": b"{}"}), tmp_path / "d")
    assert all(is_within(p, (tmp_path / "d",)) for p in (tmp_path / "d").rglob("*"))
    with pytest.raises(CaseError, match="no network"):
        find_case_dir(tmp_path / "d")


def test_read_json_errors(tmp_path: Path) -> None:
    (tmp_path / "a.json").write_text("[1]")
    with pytest.raises(CaseError, match="not a JSON object"):
        read_json(tmp_path / "a.json")
    with pytest.raises(CaseError):
        read_json(tmp_path / "missing.json")


def test_api_workspaces(client: TestClient, settings: Settings) -> None:
    health = client.get("/api/health").json()
    assert health["schema_source"].endswith("registry.json")
    assert client.get("/api/schema").json()["format"] == "gtopt-stability-schema"
    js = client.get("/api/schema/dynamic").json()
    assert "$defs" in js
    names = [c["name"] for c in client.get("/api/cases").json()]
    assert "kundur_k2a" in names
    ws = open_case(client, settings, "kundur_k2a")
    assert client.get("/api/workspaces").json()[0]["id"] == ws
    full = client.get(f"/api/workspaces/{ws}").json()
    assert full["check"]["ok"] is True
    assert full["layout"]["mode"] == "schematic"
    assert set(full["layout"]["buses"]) == {str(i) for i in range(1, 12)}
    dyn = full["dynamic"]
    dyn["sexs_array"][0]["generator"] = 42
    saved = client.put(f"/api/workspaces/{ws}/dynamic", json=dyn).json()
    assert saved["ok"] is False
    assert saved["issues"][0]["path"] == "sexs_array/0/generator"
    v = client.post(
        "/api/validate", json={"network": full["network"], "dynamic": dyn}
    ).json()
    assert v["ok"] is False
    lay = client.put(
        f"/api/workspaces/{ws}/layout/positions", json={"buses": {"1": [0.5, 0.5]}}
    ).json()
    assert lay["buses"]["1"] == [0.5, 0.5]
    z = client.get(f"/api/workspaces/{ws}/export.zip")
    assert z.headers["content-type"] == "application/zip"
    target = settings.workdir / "out"
    r = client.post(f"/api/workspaces/{ws}/save-as", json={"path": str(target)})
    assert len(r.json()["written"]) == 2
    assert (
        client.post(f"/api/workspaces/{ws}/save-as", json={"path": "/etc"}).status_code
        == 400
    )
    ref = client.get(f"/api/workspaces/{ws}/references/powerfactory_k2a.csv").json()
    assert ref["columns"][:2] == ["t", "G1.phi"]
    assert client.get(f"/api/workspaces/{ws}/references/x.csv").status_code == 404
    up = client.post(
        f"/api/workspaces/{ws}/references",
        files={"file": ("mine.csv", b"0,1\n1,2\n", "text/csv")},
    ).json()
    assert up["columns"] == ["t", "col1"]
    bad = client.post(
        f"/api/workspaces/{ws}/references", files={"file": ("x.txt", b"", "text/plain")}
    )
    assert bad.status_code == 400
    assert client.put("/api/workspaces/zzz/dynamic", json={}).status_code == 400
    assert client.get("/api/workspaces/zzz").status_code == 404
    assert client.get("/api/workspaces/zzz/export.zip").status_code == 404
    assert client.delete(f"/api/workspaces/{ws}").json() == {"deleted": ws}
    assert client.delete(f"/api/workspaces/{ws}").status_code == 404
    assert (
        client.put(f"/api/workspaces/{ws}/layout/positions", json={}).status_code == 400
    )


def test_api_open_and_upload(client: TestClient, settings: Settings) -> None:
    assert client.post("/api/workspaces", json={"path": "/etc"}).status_code == 403
    r = client.post("/api/workspaces", json={"path": str(settings.workdir)})
    assert r.status_code == 400
    omib = settings.cases_root / "psd_omib"
    files = [
        ("files", (p.name, p.read_bytes(), "application/json"))
        for p in omib.glob("*.json")
    ]
    assert client.post("/api/workspaces/upload", files=files).status_code == 200
    bad = [("files", ("x.zip", b"junk", "application/zip"))]
    assert client.post("/api/workspaces/upload", files=bad).status_code == 400


def test_documents_are_pretty_json(settings: Settings) -> None:
    store = WorkspaceStore(settings.workdir)
    meta = store.open_case(settings.cases_root / "psd_omib")
    text = (store.path(meta.id) / "network.json").read_text()
    assert text.endswith("\n") and json.loads(text)["bus_array"]


def test_open_case_uses_the_network_named_by_the_side_car(tmp_path: Path) -> None:
    case = tmp_path / "cases" / "v2"
    case.mkdir(parents=True)
    (case / "a_planning.json").write_text(json.dumps({"options": {}}))
    (case / "b.net.json").write_text(
        json.dumps({"bus_array": [{"uid": 1, "name": "B1"}]})
    )
    (case / "b.dyn.json").write_text(
        json.dumps({"version": 2, "network": "b.net.json"})
    )
    store = WorkspaceStore(tmp_path / "ws")
    meta = store.open_case(case)
    assert meta.network_file == "b.net.json"
    with pytest.raises(CaseError):
        store.open_case(case, dynamic="../x.dyn.json")
