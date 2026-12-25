# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Multi-file cases: merge by uid, provenance, plant types, split."""

from __future__ import annotations

import io
import itertools
import json
import zipfile
from pathlib import Path
from typing import Any

import gtopt_shared
import pytest
from fastapi.testclient import TestClient

from stabgui.case_files import (
    Layer,
    LibraryEdit,
    canonical,
    classify,
    machine_base,
    merge,
    split,
)
from stabgui.config import Settings
from stabgui.workspace import CaseError, WorkspaceStore, describe_case

from .conftest import open_case

NET = Layer(name="network.json", document="network", kind="instance")
DYN = Layer(name="case.dyn.json", document="dynamic", kind="instance")
LIB = Layer(name="lib.json", document="dynamic", kind="library")
EVT = Layer(name="events.json", document="dynamic", kind="events")

NETWORK = {
    "options": {"s_base": 100, "f_base": 50},
    "bus_array": [{"uid": 1, "name": "B1"}],
    "generator_array": [
        {"uid": 1, "name": "G1", "bus": 1, "pgen": 700},
        {"uid": 2, "name": "G2", "bus": 1, "pgen": 100, "rated_power": 120},
    ],
}
TYPE = {
    "name": "t",
    "pf": 0.9,
    "devices": [
        {
            "role": "machine",
            "model": "gencls",
            "suffix": "gen",
            "values": {"h": 5.0, "xdp": 0.3},
        },
        {"role": "exciter", "model": "sexs", "suffix": "avr", "values": {"k": 100.0}},
    ],
}


def _layers(**over: Any) -> list[tuple[Layer, dict[str, Any]]]:
    dyn = {
        "plant_array": [
            {"uid": 1, "name": "G1", "generator": 1, "plant_type": "t"},
            {
                "uid": 2,
                "name": "G2",
                "generator": 2,
                "plant_type": "t",
                "overrides": {"exciter.k": 50.0},
            },
        ],
        "stab1_array": [{"uid": 1, "name": "G1.pss", "generator": 1}],
    }
    return [
        (NET, over.get("network", NETWORK)),
        (DYN, over.get("dynamic", dyn)),
        (LIB, over.get("library", {"plant_type_array": [TYPE]})),
        (
            EVT,
            over.get("events", {"event_array": [{"uid": 1, "name": "f", "time": 1.0}]}),
        ),
    ]


def test_classify_and_machine_base() -> None:
    """Kinds of dynamic files and the MVA base rule."""
    assert canonical({"b": [10.0, 0.5], "a": 1}) == canonical(
        {"a": 1.0, "b": [10, 0.5]}
    )
    assert classify({"plant_type_array": []}) == "library"
    assert classify({"event_array": []}) == "events"
    assert classify({"sexs_array": [], "event_array": []}) == "instance"
    assert classify({"options": {}}) == "instance"
    assert machine_base(700, 0.78) == 900
    assert machine_base(0, 0.9) == 10


def test_merge_expands_plant_types_with_provenance() -> None:
    """Plant instances expand into model elements; every element has an origin."""
    m = merge(_layers())
    assert not m.issues
    gencls = m.dynamic["gencls_array"]
    assert [(e["uid"], e["name"], e["mbase"], e["h"]) for e in gencls] == [
        (1, "G1.gen", 780.0, 5.0),
        (2, "G2.gen", 120.0, 5.0),
    ]
    assert [e["k"] for e in m.dynamic["sexs_array"]] == [100.0, 50.0]
    o = m.elements["dynamic:sexs_array/2"]
    assert (o.file, o.plant, o.plant_type, o.library, o.role) == (
        "case.dyn.json",
        2,
        "t",
        "lib.json",
        "exciter",
    )
    assert o.fields["k"] == "override" and o.fields["name"] == "derived"
    assert m.elements["dynamic:gencls_array/1"].fields["mbase"] == "derived"
    assert m.elements["dynamic:gencls_array/1"].fields["h"] == "type"
    assert m.elements["dynamic:stab1_array/1"].file == "case.dyn.json"
    assert m.elements["dynamic:event_array/1"].file == "events.json"
    assert m.elements["network:bus_array/1"].file == "network.json"
    assert m.fields["network:options.s_base"] == "network.json"
    assert "plant_array" not in m.dynamic and "plant_type_array" not in m.dynamic
    assert m.plant_types["t"]["library"] == "lib.json"
    assert [i["file"] for i in m.instances] == ["case.dyn.json"] * 2


def test_merge_problems() -> None:
    """Duplicates, unknown types and conflicts are errors naming the files."""
    dup_lib = (
        Layer(name="lib2.json", document="dynamic", kind="library"),
        {"plant_type_array": [{**TYPE, "pf": 0.8}]},
    )
    same_lib = (
        Layer(name="lib3.json", document="dynamic", kind="library"),
        {"plant_type_array": [TYPE, {"pf": 1}]},
    )
    ev2 = (
        Layer(name="ev2.json", document="dynamic", kind="events"),
        {
            "event_array": [
                {"uid": 1, "name": "f", "time": 1.0},
                {"uid": 1, "name": "f", "time": 2.0},
                {"uid": 3, "name": "f"},
            ]
        },
    )
    flat = _layers(
        dynamic={
            "plant_array": [
                {"uid": 1, "generator": 1, "plant_type": "nope"},
                {"uid": 1, "generator": 1, "plant_type": "t"},
                {"uid": 2, "generator": 9, "plant_type": "t"},
                {"uid": 3, "name": "G1", "generator": 1, "plant_type": "t"},
            ],
            "gencls_array": [{"uid": 7, "name": "x", "generator": 1}],
        }
    )
    bad = merge([*flat, dup_lib, same_lib, ev2])
    text = "\n".join(i.message for i in bad.issues)
    assert "unknown plant type 'nope'" in text
    assert "plant instance uid 1 repeats" in text
    assert "no generator uid 9" in text
    assert "explicit gencls and one from plant type 't'" in text
    assert (
        "plant type 't' is defined in lib.json and again, different, in lib2.json"
        in text
    )
    assert "a plant type has no name" in text
    assert (
        "event_array/uid 1 is defined in events.json and again, different, in ev2.json"
        in text
    )
    assert "name 'f' has uid 1 in events.json and uid 3 in ev2.json" in text
    # the identical repeat (same canonical content) is accepted
    assert text.count("event_array/uid 1") == 1
    assert all(i.severity == "error" for i in bad.issues)


def test_file_order_does_not_change_elements() -> None:
    """Permuting the files keeps every element (T5)."""
    base = _layers()
    ref = merge(base)
    for perm in itertools.permutations(base[1:]):
        m = merge([base[0], *perm])
        assert m.dynamic == ref.dynamic or sorted(
            json.dumps(v, sort_keys=True) for v in m.dynamic.values()
        ) == sorted(json.dumps(v, sort_keys=True) for v in ref.dynamic.values())
        assert not m.issues


def test_options_last_file_wins_with_provenance() -> None:
    """Non-array members: last file wins, field provenance."""
    more = (
        Layer(name="opts.json", document="network", kind="instance"),
        {"options": {"f_base": 60}, "title": "x"},
    )
    m = merge([*_layers(), more])
    assert m.network["options"] == {"s_base": 100, "f_base": 60}
    assert m.fields["network:options.f_base"] == "opts.json"
    assert m.fields["network:options.s_base"] == "network.json"
    assert m.fields["network:title"] == "opts.json"


def test_split_round_trip_and_routing() -> None:
    """Edits go back to their files; typed devices become overrides."""
    layers = _layers()
    old = merge(layers)
    net = json.loads(json.dumps(old.network))
    dyn = json.loads(json.dumps(old.dynamic))
    same = split(layers, old, {"network": net, "dynamic": dyn}, old.instances)
    assert [d for _, d in same] == [d for _, d in layers]
    # edit an expanded value (override), an explicit element, add an event and a PSS
    # the browser sends 5.0 as 5: not an override
    dyn["gencls_array"][1]["h"] = 5
    dyn["sexs_array"][0]["k"] = 150.0
    dyn["sexs_array"][1]["k"] = 100.0  # back to the type value: override goes away
    dyn["gencls_array"][0]["name"] = "G1.machine"
    dyn["gencls_array"][1]["mbase"] = 125.0
    del dyn["gencls_array"][0]["xdp"]
    dyn["stab1_array"][0]["k_t"] = 5.0
    dyn["event_array"].append({"uid": 2, "name": "g", "time": 2.0})
    dyn["stab1_array"].append({"uid": 2, "name": "G2.pss", "generator": 2})
    net["options"]["f_base"] = 60
    net["options"]["x"] = 1
    del net["options"]["s_base"]
    out = dict(
        (layer.name, d)
        for layer, d in split(
            layers, old, {"network": net, "dynamic": dyn}, old.instances
        )
    )
    plants = out["case.dyn.json"]["plant_array"]
    assert plants[0]["overrides"] == {
        "exciter.k": 150.0,
        "machine.name": "G1.machine",
        "machine.xdp": None,
    }
    assert plants[1]["overrides"] == {"machine.mbase": 125.0}
    assert out["case.dyn.json"]["stab1_array"][1]["name"] == "G2.pss"
    assert [e["uid"] for e in out["events.json"]["event_array"]] == [1, 2]
    assert out["network.json"]["options"] == {"f_base": 60, "x": 1}
    assert out["lib.json"] == {"plant_type_array": [TYPE]}
    again = merge(
        list(
            zip(
                [lay for lay, _ in layers],
                [out[lay.name] for lay, _ in layers],
                strict=True,
            )
        )
    )
    assert not again.issues
    assert again.dynamic["sexs_array"][0]["k"] == 150.0
    assert again.dynamic["gencls_array"][0]["name"] == "G1.machine"
    assert "xdp" not in again.dynamic["gencls_array"][0]


def test_split_removed_device_library_edit_and_new_instance() -> None:
    """A dropped device, a type edit and a new instance."""
    layers = _layers()
    old = merge(layers)
    dyn = json.loads(json.dumps(old.dynamic))
    dyn["sexs_array"] = [dyn["sexs_array"][1]]  # G1 loses its exciter
    edit = LibraryEdit(plant_type="t", role="machine", field="h", value=6.0)
    insts = [*old.instances, {"uid": 9, "generator": 3, "plant_type": "t"}]
    out = dict(
        (layer.name, d)
        for layer, d in split(
            layers,
            old,
            {"network": old.network, "dynamic": dyn},
            insts,
            [edit, LibraryEdit(plant_type="zz", role="x", field="y", value=1)],
        )
    )
    p = out["case.dyn.json"]["plant_array"]
    assert p[0]["overrides"]["exciter"] is None
    # the effective h is still the old type value: now an override
    # against the edited type
    assert p[0]["overrides"]["machine.h"] == 5.0
    assert out["lib.json"]["plant_type_array"][0]["devices"][0]["values"]["h"] == 6.0
    assert p[2] == {
        "uid": 9,
        "generator": 3,
        "plant_type": "t",
        "overrides": {"exciter": None, "machine": None},
    }


def test_store_opens_the_multi_file_kundur(settings: Settings) -> None:
    """kundur_k2a_lib merges into exactly kundur_k2a."""
    store = WorkspaceStore(settings.workdir, settings.libraries, settings.roots)
    lib_case = settings.cases_root / "kundur_k2a_lib"
    info = describe_case(lib_case)
    assert info is not None and info.networks == ["network.json"]
    meta = store.open_case(lib_case)
    layers = [s.layer for s, _ in store.layers(meta.id)]
    assert [(lay.name, lay.kind, lay.implicit) for lay in layers] == [
        ("network.json", "instance", False),
        ("kundur.dyn.json", "instance", False),
        ("../../lib/plant_types/typical.json", "library", False),
        ("events_fault_b1.json", "events", False),
        # the other default library, offered to every case (not part of it)
        ("../../lib/plant_types/sen_typical.json", "library", True),
    ]
    # merged, it is exactly the single-file Kundur case
    flat = json.loads((settings.cases_root / "kundur_k2a" / "k2a.dyn.json").read_text())
    dyn = store.read(meta.id, "dynamic")
    assert {k: v for k, v in dyn.items() if k not in ("network",)} == flat
    assert not store.case(meta.id).issues
    # a G3 inertia edit is an override in the instance file; the library is untouched
    dyn["sixth_array"][2]["h"] = 7.0
    store.write(meta.id, "dynamic", dyn)
    stored = {s.layer.name: d for s, d in store.layers(meta.id)}
    assert stored["kundur.dyn.json"]["plant_array"][2]["overrides"] == {
        "machine.h": 7.0
    }
    assert store.read(meta.id, "dynamic")["sixth_array"][2]["h"] == 7.0
    # export: the outside library goes under lib/ and the side-car follows
    with zipfile.ZipFile(io.BytesIO(store.export_zip(meta.id))) as zf:
        names = sorted(zf.namelist())
        side = json.loads(zf.read("kundur.dyn.json"))
    assert names == [
        "events_fault_b1.json",
        "kundur.dyn.json",
        "lib/typical.json",
        "network.json",
    ]
    assert side["files"] == ["lib/typical.json", "events_fault_b1.json"]


def test_annotation_arrays_are_not_merged_by_uid() -> None:
    """provenance_array repeats a uid across ``array``: concatenated, no issue."""
    prov = [
        {"array": "genrou_array", "uid": 1, "block": "GENROU"},
        {"array": "regca_array", "uid": 1, "block": "REGCA1"},
    ]
    unmapped = [{"block": "X", "uid": 3}, {"block": "Y", "uid": 3}]
    dyn: dict[str, Any] = {"provenance_array": prov, "unmapped_array": unmapped}
    out = merge([(NET, NETWORK), (DYN, dyn)])
    assert not out.issues
    assert out.dynamic["provenance_array"] == prov
    assert out.dynamic["unmapped_array"] == unmapped
    layers: list[tuple[Layer, dict[str, Any]]] = [(NET, NETWORK), (DYN, dyn)]
    eff = {"network": out.network, "dynamic": out.dynamic}
    files = {layer.name: d for layer, d in split(layers, out, eff, out.instances)}
    assert files["case.dyn.json"]["provenance_array"] == prov


def test_save_as_keeps_outside_libraries(settings: Settings, tmp_path: Path) -> None:
    """Save as writes the case files and names the shared library."""
    store = WorkspaceStore(settings.workdir, settings.libraries, settings.roots)
    meta = store.open_case(settings.cases_root / "kundur_k2a_lib")
    dest = tmp_path / "out"
    written = store.save_as(meta.id, dest, settings.roots, overwrite=False)
    assert sorted(Path(w).name for w in written) == [
        "events_fault_b1.json",
        "kundur.dyn.json",
        "network.json",
    ]
    side = json.loads((dest / "kundur.dyn.json").read_text())
    lib = (dest / side["files"][0]).resolve()
    assert lib == (settings.repo_root / "lib/plant_types/typical.json").resolve()
    reopened = WorkspaceStore(
        settings.workdir, settings.libraries, settings.roots
    ).open_case(dest)
    assert store.read(reopened.id, "dynamic") == store.read(meta.id, "dynamic")


def test_single_file_case_gets_the_default_library(settings: Settings) -> None:
    """Applying a library type to a flat case adds the library."""
    store = WorkspaceStore(settings.workdir, settings.libraries, settings.roots)
    meta = store.open_case(settings.cases_root / "kundur_k2a")
    layers = [s.layer for s, _ in store.layers(meta.id)]
    assert layers[-1].implicit and layers[-1].kind == "library"
    assert "steam_kundur" in store.case(meta.id).plant_types
    # G4 becomes a classical machine from the library: the library joins the case
    dyn = store.read(meta.id, "dynamic")
    for key in ("sixth_array", "sexs_array", "stab1_array", "tgov1_array"):
        dyn[key] = [e for e in dyn[key] if e["generator"] != 4]
    dyn["gencls_array"] = [
        {
            "uid": 1,
            "name": "G4.gen",
            "generator": 4,
            "mbase": 830.0,
            "h": 5.0,
            "d": 0.0,
            "xdp": 0.3,
            "swing": "power",
        }
    ]
    merged = store.save_case(
        meta.id,
        store.read(meta.id, "network"),
        dyn,
        [{"uid": 1, "name": "G4", "generator": 4, "plant_type": "classical"}],
    )
    assert not merged.issues
    stored = {s.layer.name: (s.layer, d) for s, d in store.layers(meta.id)}
    side = stored["k2a.dyn.json"][1]
    assert side["plant_array"] == [
        {"uid": 1, "name": "G4", "generator": 4, "plant_type": "classical"}
    ]
    assert side["files"] == ["../../lib/plant_types/typical.json"]
    assert not stored["../../lib/plant_types/typical.json"][0].implicit
    assert "gencls_array" not in side


def test_bad_layer_paths(settings: Settings, tmp_path: Path) -> None:
    """A layer outside the allowed roots is refused."""
    case = tmp_path / "c"
    case.mkdir()
    (case / "n.json").write_text(json.dumps({"bus_array": []}))
    (case / "c.dyn.json").write_text(json.dumps({"files": ["/etc/passwd"]}))
    store = WorkspaceStore(settings.workdir, (), settings.roots)
    with pytest.raises(CaseError, match="outside the allowed roots"):
        store.open_case(case)


def test_api_case_and_duplicate_problem(
    client: TestClient, settings: Settings, tmp_path: Path
) -> None:
    """The case API, a library edit, and a duplicate uid blocking runs."""
    ws = open_case(client, settings, "kundur_k2a_lib")
    data = client.get(f"/api/workspaces/{ws}").json()
    case = data["case"]
    assert [(lay["kind"], lay["implicit"]) for lay in case["layers"]] == [
        ("instance", False),
        ("instance", False),
        ("library", False),
        ("events", False),
        ("library", True),
    ]
    assert case["elements"]["dynamic:sexs_array/1"]["plant_type"] == "steam_kundur"
    assert "steam_kundur" in case["plant_types"] and len(case["instances"]) == 4
    dyn = data["dynamic"]
    # the GUI propagates a type edit to every plant of the type
    for e in dyn["sexs_array"]:
        e["k"] = 120.0
    r = client.put(
        f"/api/workspaces/{ws}/case",
        json={
            "network": data["network"],
            "dynamic": dyn,
            "library_edits": [
                {
                    "plant_type": "steam_kundur",
                    "role": "exciter",
                    "field": "k",
                    "value": 120.0,
                }
            ],
        },
    )
    assert r.status_code == 200, r.text
    r = r.json()
    assert r["check"]["ok"]
    assert (
        r["case"]["plant_types"]["steam_kundur"]["devices"][1]["values"]["k"] == 120.0
    )
    assert all(
        "overrides" not in i or "exciter.k" not in i["overrides"]
        for i in r["case"]["instances"]
    )
    # the library edit stayed in the workspace copy: the checkout's library is unchanged
    lib = json.loads((settings.repo_root / "lib/plant_types/typical.json").read_text())
    assert lib["plant_type_array"][0]["devices"][1]["values"]["k"] == 100.0
    # a duplicate uid with other content in a second file: a problem, and no run
    case_dir = tmp_path / "dup"
    case_dir.mkdir()
    src = settings.cases_root / "kundur_k2a_lib"
    for f in ("network.json", "events_fault_b1.json"):
        (case_dir / f).write_text((src / f).read_text())
    side = json.loads((src / "kundur.dyn.json").read_text())
    side["files"] = [
        str((settings.repo_root / "lib/plant_types/typical.json").resolve()),
        "events_fault_b1.json",
        "more_events.json",
    ]
    (case_dir / "kundur.dyn.json").write_text(json.dumps(side))
    (case_dir / "more_events.json").write_text(
        json.dumps(
            {
                "event_array": [
                    {
                        "uid": 1,
                        "name": "fault_B1",
                        "time": 2.0,
                        "type": "bus_fault",
                        "bus": 1,
                        "g": 1e6,
                    }
                ]
            }
        )
    )
    r2 = client.post("/api/workspaces", json={"path": str(case_dir)})
    assert r2.status_code == 200, r2.text
    ws2 = r2.json()["id"]
    issues = client.get(f"/api/workspaces/{ws2}").json()["check"]["issues"]
    assert any(
        "defined in events_fault_b1.json and again, different, in more_events.json"
        in i["message"]
        for i in issues
    )
    run = client.post(f"/api/workspaces/{ws2}/runs", json={"t_end": 1})
    assert run.status_code == 422
    bad = client.put("/api/workspaces/nope/case", json={"network": {}, "dynamic": {}})
    assert bad.status_code == 400


# gtopt's shared fixture (the checkout gtopt_shared is installed from)
MERGE_CASES = (
    Path(gtopt_shared.__file__).resolve().parents[2]
    / "test"
    / "fixtures"
    / "merge_by_uid"
)


def _merge_cases() -> list[Any]:
    data = json.loads((MERGE_CASES / "cases.json").read_text(encoding="utf-8"))
    return [pytest.param(c, id=c["name"]) for c in data["cases"]]


@pytest.mark.parametrize("case", _merge_cases())
def test_shared_merge_rule(case: dict[str, Any]) -> None:
    """The merge rule as data, shared with the engine's merge_by_uid."""
    net = Layer(name="n.json", document="network", kind="instance")
    layers = [(net, {})] + [
        (Layer(name=f"f{i}.json", document="dynamic", kind="instance"), f)
        for i, f in enumerate(case["files"])
    ]
    m = merge(layers)
    assert (not m.issues) == case["ok"], m.issues
    if case["ok"] and "count" in case:
        node: Any = m.dynamic
        for part in case["array"].split("."):
            node = node[part]
        assert len(node) == case["count"]


def test_sen_typical_library_is_complete() -> None:
    """Every device of lib/plant_types/sen_typical.json (the CEN SEN case,
    through pf2gtopt.controllers) is a known model with all its required
    parameters, and every type is flagged typical."""
    from gtopt_shared.dyn_schema import MODELS

    path = Path(__file__).parents[3] / "lib/plant_types/sen_typical.json"
    lib = json.loads(path.read_text(encoding="utf-8"))
    types = lib["plant_type_array"]
    assert {t["name"] for t in types} == {
        "sen_typ_thermal",
        "sen_typ_hydro",
        "sen_typ_ibr_pv",
        "sen_typ_ibr_wind",
        "sen_typ_ibr_bess",
    }
    for t in types:
        assert t.get("source") == "typical" and t.get("reference"), t["name"]
        for dev in t["devices"]:
            model = MODELS[dev["model"]]
            missing = set(model.required) - set(dev["values"]) - {"mbase"}
            assert not missing, (t["name"], dev["model"], sorted(missing))
            known = {*model.icons, *model.cons, *model.extra}
            assert set(dev["values"]) <= known, (t["name"], dev["model"])
    bess = next(t for t in types if t["name"] == "sen_typ_ibr_bess")
    reec = next(d for d in bess["devices"] if d["model"] == "reecb")
    assert reec["values"]["pmin"] == -1.0
