# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Registry, JSON Schema and validation."""

# pylint: disable=missing-function-docstring,redefined-outer-name
from __future__ import annotations

import importlib.util
import json
from pathlib import Path
from typing import Any

import jsonschema
import pytest

from stabgui.checks import FileOutputChecker, InputReport, SchemaInputChecker
from stabgui.config import Settings
from stabgui.schema import (
    Issue,
    SchemaField,
    SchemaRegistry,
    field_schema,
    json_schema,
    load_registry,
    registry_from_text,
    type_schema,
    validate,
)
from stabgui.workspace import WorkspaceStore, describe_case


def _case_docs(
    settings: Settings, only: str | None = None
) -> list[tuple[dict[str, Any], dict[str, Any]]]:
    """Merged (effective) documents of every case (or ``only``) and side-car."""
    store = WorkspaceStore(settings.workdir, settings.libraries, settings.roots)
    out = []
    for case in sorted(settings.cases_root.iterdir()):
        if only is not None and case.name != only:
            continue
        info = describe_case(case)
        for dyn in info.dynamics if info else []:
            meta = store.open_case(case, None, dyn)
            out.append((store.read(meta.id, "network"), store.read(meta.id, "dynamic")))
    return out


def test_registry_documents(registry: SchemaRegistry) -> None:
    assert registry.format == "gtopt-stability-schema"
    dyn = registry.document("dynamic")
    sexs = dyn.model("sexs_array")
    assert sexs is not None and sexs.role == "exciter" and sexs.attach == "generator"
    assert dyn.model("nope") is None
    with pytest.raises(KeyError):
        registry.document("nope")


def test_engine_registry_matches_committed(
    base_settings: Settings, registry: SchemaRegistry
) -> None:
    """The schema-sync check on the Python side (needs the engine)."""
    if base_settings.engine is None:
        pytest.skip("gtopt_dyn not built")
    live = load_registry(base_settings.engine, base_settings.schema_file)
    assert live.source.startswith("engine:")
    assert live.model_dump(exclude={"source"}) == registry.model_dump(
        exclude={"source"}
    ), "schema/registry.json is stale: gtopt_dyn --dump-schema > it"


def test_gui_fixtures_match_registry(base_settings: Settings) -> None:
    """The web tests' JSON Schema fixtures are the committed registry's."""
    tool = base_settings.repo_root / "tools" / "gen_gui_schema_fixtures.py"
    spec = importlib.util.spec_from_file_location("gen_gui_schema_fixtures", tool)
    assert spec is not None and spec.loader is not None
    gen = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(gen)
    fixtures = base_settings.repo_root / "gui/web/src/schema/__fixtures__"
    assert not gen.stale(fixtures, base_settings.schema_file), (
        "gui/web/src/schema/__fixtures__ is stale: "
        "python tools/gen_gui_schema_fixtures.py"
    )


def test_load_registry_falls_back(tmp_path: Path, base_settings: Settings) -> None:
    bad = tmp_path / "not_an_engine"
    bad.write_text("#!/bin/sh\necho garbage\n")
    bad.chmod(0o755)
    reg = load_registry(bad, base_settings.schema_file)
    assert reg.source == str(base_settings.schema_file)
    reg2 = registry_from_text(base_settings.schema_file.read_text(), "x")
    assert reg2.source == "x"


def test_field_defaults() -> None:
    assert SchemaField(name="u", type="integer", default_number=3.0).default() == 3
    assert SchemaField(name="s", type="string", default_string="a").default() == "a"
    assert SchemaField(name="b", type="boolean", default_bool=False).default() is False
    assert SchemaField(name="n", type="number").default() is None


def test_json_schema_shape(registry: SchemaRegistry) -> None:
    js = json_schema(registry.document("dynamic"))
    jsonschema.Draft202012Validator.check_schema(js)
    gencls = js["$defs"]["gencls"]
    assert gencls["x-role"] == "machine"
    assert gencls["properties"]["mbase"]["x-unit"] == "MVA"
    assert "mbase" not in gencls["required"]
    assert gencls["properties"]["swing"]["enum"] == [
        "pss_e",
        "torque",
        "power",
        "torque_terminal",
        "power_terminal",
    ]
    assert js["properties"]["gencls_array"]["type"] == "array"
    assert js["properties"]["options"] == {"$ref": "#/$defs/options"}
    ev = js["$defs"]["event"]["properties"]
    assert ev["bus"]["x-reference"] == "bus"
    assert ev["time"]["minimum"] == 0


def test_every_case_is_valid(settings: Settings, registry: SchemaRegistry) -> None:
    docs = _case_docs(settings)
    assert len(docs) >= 6
    for net, dyn in docs:
        assert not validate(registry, net, dyn)


def test_annotation_uids_may_repeat(
    settings: Settings, registry: SchemaRegistry
) -> None:
    net, dyn = _case_docs(settings, "kundur_k2a")[0]
    dyn = dict(
        dyn,
        provenance_array=[
            {"array": "gencls_array", "uid": 1},
            {"array": "sexs_array", "uid": 1},
        ],
    )
    assert not validate(registry, net, dyn)


def test_validation_errors(settings: Settings, registry: SchemaRegistry) -> None:
    net, dyn = _case_docs(settings, "kundur_k2a")[0]
    dyn = json.loads(json.dumps(dyn))
    dyn["sexs_array"][0]["k"] = "big"  # wrong type
    dyn["sexs_array"][1]["uid"] = dyn["sexs_array"][0]["uid"]  # repeated uid
    dyn["tgov1_array"][0]["generator"] = 99  # dangling reference
    dyn["event_array"][0]["type"] = "explode"  # not in the enum
    dyn["event_array"][0]["time"] = -1.0  # below the minimum
    dyn["stab1_array"].append(dict(dyn["stab1_array"][0], uid=77))  # 2nd PSS on G1
    dyn["bogus_array"] = []  # unknown member
    issues = validate(registry, net, dyn)
    paths = {(i.path, i.severity) for i in issues}
    assert ("sexs_array/0/k", "error") in paths
    assert ("sexs_array/1/uid", "error") in paths
    assert ("tgov1_array/0/generator", "error") in paths
    assert ("event_array/0/type", "error") in paths
    assert ("event_array/0/time", "error") in paths
    assert ("stab1_array/4/generator", "warning") in paths
    assert any("bogus_array" in i.path + i.message for i in issues)
    report = SchemaInputChecker(registry).check(net, dyn)
    assert not report.ok
    assert report.summary()["ok"] is False
    assert InputReport(checker="x", issues=[]).ok


def test_warning_only_is_ok() -> None:
    report = InputReport(
        checker="x",
        issues=[Issue(document="d", path="p", message="m", severity="warning")],
    )
    assert report.ok


def test_file_output_checker(tmp_path: Path) -> None:
    checker = FileOutputChecker()
    assert checker.check(tmp_path) is None
    path = tmp_path / FileOutputChecker.file_name
    path.write_text("{not json")
    assert checker.check(tmp_path) is None
    path.write_text("[1, 2]")
    assert checker.check(tmp_path) is None
    path.write_text(
        json.dumps(
            {
                "verdicts": [{"name": "stable", "value": True}],
                "issues": [
                    {
                        "element": "G1",
                        "field": "delta",
                        "value": 3.2,
                        "rule": "angle_spread",
                        "message": "too wide",
                    },
                    "junk",
                ],
            }
        )
    )
    report = checker.check(tmp_path)
    assert report is not None
    assert report.verdicts[0]["name"] == "stable"
    assert report.issues[0].path == "G1" and report.issues[0].rule == "angle_spread"


def test_container_types() -> None:
    assert type_schema("number") == {"type": "number"}
    assert type_schema("array<string>") == {
        "type": "array",
        "items": {"type": "string"},
    }
    assert type_schema("list<number>") == {"type": "array", "items": {"type": "number"}}
    assert type_schema("string_array") == {"type": "array", "items": {"type": "string"}}
    assert type_schema("map<number>") == {
        "type": "object",
        "additionalProperties": {"type": "number"},
    }
    assert type_schema("string_map")["additionalProperties"] == {"type": "string"}
    assert type_schema("unsupported") == {"x-unsupported": "unsupported"}
    assert type_schema("array<blob>") == {"x-unsupported": "array<blob>"}


def test_container_fields_validate() -> None:
    field = SchemaField(name="notes", type="array<string>", description="notes")
    schema = field_schema(field)
    assert schema["items"] == {"type": "string"}
    assert schema["description"] == "notes"
    jsonschema.validate(["a", "b"], schema)
    with pytest.raises(jsonschema.ValidationError):
        jsonschema.validate(["a", 1], schema)
    units = field_schema(SchemaField(name="units", type="map<string>"))
    jsonschema.validate({"G1": "why"}, units)
    any_value = field_schema(SchemaField(name="x", type="unsupported"))
    jsonschema.validate({"anything": [1, 2]}, any_value)


def test_block_graphs_pass_through(registry: SchemaRegistry) -> None:
    dyn = next(d for d in registry.documents if d.name == "dynamic")
    schema = json_schema(dyn)
    sexs = schema["$defs"]["sexs"]["x-blocks"]
    assert {b["type"] for b in sexs["blocks"]} == {
        "sum",
        "lead_lag",
        "lag",
        "min",
        "max",
    }
    assert sexs["outputs"][0]["sink"] == "machine.efd"
    assert "x-blocks" not in schema["$defs"]["event"]
