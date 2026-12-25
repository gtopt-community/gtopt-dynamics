# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Same verdict as the engine: the GUI's merge vs ``gtopt_dyn --check``.

The GUI merges a multi-file case itself (layers.py).  The engine loads
the same files the way gtopt does (arrays concatenated; only identical
repeats dropped) and judges them with its own rules.  For every fixture
the GUI's merge verdict and the engine's verdict on the concatenation
must agree, and the GUI's final verdict (which includes the engine's)
must equal the engine's.
"""

from __future__ import annotations

import json
import os
import subprocess
from pathlib import Path
from typing import Any

import pytest

from stabgui.case_files import Layer, merge
from stabgui.checks import EngineInputChecker, engine_issues
from stabgui.config import Settings
from stabgui.fingerprint import GTOPT_ALGO, Fingerprinter
from stabgui.schema import SchemaRegistry, validate
from stabgui.workspace import NETWORK_FILE, WorkspaceStore


@pytest.fixture(name="checker")
def fixture_checker(settings: Settings) -> EngineInputChecker:
    """The engine's checker, or skip when the build has no ``--check``."""
    if settings.engine is None:
        pytest.skip("gtopt_dyn not built")
    c = EngineInputChecker(settings.engine)
    if not c.available:
        pytest.skip("gtopt_dyn has no --check (older build)")
    return c


def _kundur_layers(settings: Settings) -> list[tuple[Layer, dict[str, Any]]]:
    case = settings.cases_root / "kundur_k2a_lib"
    lib = settings.repo_root / "lib" / "plant_types" / "typical.json"
    return [
        (
            Layer(name="network.json", document="network", kind="instance"),
            json.loads((case / "network.json").read_text()),
        ),
        (
            Layer(name="kundur.dyn.json", document="dynamic", kind="instance"),
            json.loads((case / "kundur.dyn.json").read_text()),
        ),
        (
            Layer(name="typical.json", document="dynamic", kind="library"),
            json.loads(lib.read_text()),
        ),
        (
            Layer(name="events_fault_b1.json", document="dynamic", kind="events"),
            json.loads((case / "events_fault_b1.json").read_text()),
        ),
    ]


def _extra(name: str, data: dict[str, Any]) -> tuple[Layer, dict[str, Any]]:
    return (Layer(name=name, document="dynamic", kind="instance"), data)


FAULT = {
    "uid": 1,
    "name": "fault_B1",
    "time": 1.0,
    "type": "bus_fault",
    "bus": 1,
    "g": 1e6,
}
AVR = {
    "uid": 9,
    "name": "G1.avr2",
    "generator": 1,
    "ta_tb": 0.2,
    "tb": 10.0,
    "k": 100.0,
    "te": 0.1,
    "emin": -3.0,
    "emax": 3.0,
}

#: name -> (extra layers, expected verdict: True = accepted)
FIXTURES: dict[str, tuple[list[tuple[Layer, dict[str, Any]]], bool]] = {
    "as shipped": ([], True),
    "identical repeat": ([_extra("again.json", {"event_array": [FAULT]})], True),
    "duplicate uid, other content": (
        [_extra("dup.json", {"event_array": [{**FAULT, "time": 2.0}]})],
        False,
    ),
    "device name on two uids": (
        [
            _extra(
                "dup_name.json",
                {"tgov1_array": [{"uid": 9, "name": "G1.gov", "generator": 1}]},
            )
        ],
        False,
    ),
    "explicit device and a typed one": (
        [_extra("avr.json", {"sexs_array": [AVR]})],
        False,
    ),
}


@pytest.mark.parametrize("name", list(FIXTURES))
def test_merge_verdict_equals_engine_verdict(
    name: str,
    settings: Settings,
    registry: SchemaRegistry,
    checker: EngineInputChecker,
) -> None:
    """GUI merge + schema accepts iff the engine accepts the concatenation."""
    extra, expected = FIXTURES[name]
    m = merge(_kundur_layers(settings) + extra)
    gui_ok = not m.issues and not validate(registry, m.network, m.dynamic)
    engine = checker.check(m.raw_network, m.raw_dynamic)
    engine_ok = not any(i.severity == "error" for i in engine.issues)
    assert (gui_ok, engine_ok) == (expected, expected), (
        [i.message for i in m.issues],
        [i.message for i in engine.issues],
    )


#: a generator without a machine model, a controller on such a generator
NO_MACHINE = {"ref.machine_model", "ref.dynamic_machine"}

#: |F(0, z0, 0)| of the cases that do not start at rest, by hand
DRIFTS = {
    # PSS/E's load limiter winds up: Kiload (Wfnl + Ldref / Kturb - fsr0),
    # fsr0 = Pm0 / Kturb + Wfnl (test_ggov1.cpp)
    "openipsl_ggov1.dyn.json": 0.67 * (1.0 - 0.4) / 1.5,
    # the battery discharges at P0 = 1.5 MW: T dSOC/dt = -P0
    "BESSPlant.dyn.json": 0.015,
    "BESSPlantSOCmin.dyn.json": 0.015,
}


def test_every_case_engine_accepts(
    settings: Settings, registry: SchemaRegistry, checker: EngineInputChecker
) -> None:
    """Every shipped case (merged) passes both, the multi-file one included.

    A side-car without any machine model is an overlay (the governor files of
    ``stepss_nordic``, given to the engine after their case's side-car
    as a repeated ``--dyn``): opened alone, the engine refuses it, naming
    the generators (and the controllers on them) without a model.

    ``DRIFTS`` start with one integrator moving, by their equations; the
    engine reports that rate and nothing else.
    """
    machines = {
        m.key
        for d in registry.documents
        if d.name == "dynamic"
        for m in d.models
        if m.role == "machine"
    }
    store = WorkspaceStore(settings.workdir, settings.libraries, settings.roots)
    overlays = 0
    drifts: set[str] = set()
    for case in sorted(p for p in settings.cases_root.iterdir() if p.is_dir()):
        for dyn in sorted(case.glob("*.dyn.json")):
            meta = store.open_case(case, None, dyn.name)
            m = store.case(meta.id)
            assert not m.issues, (case.name, dyn.name)
            assert not validate(registry, m.network, m.dynamic), (case.name, dyn.name)
            report = checker.check(
                m.raw_network, m.raw_dynamic, store.sequences(meta.id)
            )
            errors = [i for i in report.issues if i.severity == "error"]
            # the merged side-car: a multi-file case's machines come from
            # its library files
            if not machines & set(m.raw_dynamic):
                overlays += 1
                assert errors, (case.name, dyn.name)
                assert {i.rule for i in errors} <= NO_MACHINE, (
                    case.name,
                    dyn.name,
                    [i.message for i in errors],
                )
                continue
            drift = DRIFTS.get(dyn.name)
            if drift is not None:
                assert [i.rule for i in errors] == ["init.residual"], dyn.name
                assert float(errors[0].value or "nan") == pytest.approx(drift, rel=1e-3)
                drifts.add(dyn.name)
                continue
            assert not errors, (case.name, dyn.name, [i.message for i in errors])
    assert overlays > 0
    assert drifts == set(DRIFTS)


def test_engine_finds_what_the_schema_misses(
    settings: Settings, registry: SchemaRegistry, checker: EngineInputChecker
) -> None:
    """Physics rules live in the engine: X' > X is schema-valid, engine-invalid."""
    m = merge(_kundur_layers(settings))
    dyn = json.loads(json.dumps(m.dynamic))
    dyn["sixth_array"][0]["xdp"] = 5.0
    assert not validate(registry, m.network, dyn)
    issues = checker.check(m.network, dyn).issues
    hit = [i for i in issues if i.element == "sixth_array" and i.severity == "error"]
    assert hit and hit[0].path.startswith("sixth_array/0")
    assert "(gtopt_dyn)" in hit[0].message


def test_load_error_and_bad_report() -> None:
    """The framework report: a load error, located rows, junk."""
    load = {
        "ok": False,
        "num_errors": 1,
        "num_warnings": 0,
        "diagnostics": [
            {
                "severity": "error",
                "family": "load",
                "rule": "load.parse",
                "message": "bad JSON",
            }
        ],
    }
    issues = engine_issues(load, {}, {})
    assert issues[0].rule == "load.parse" and "bad JSON" in issues[0].message
    assert engine_issues([], {}, {})[0].message == "bad --check report"
    assert (
        engine_issues({"error": "old format"}, {}, {})[0].message
        == "bad --check report"
    )
    loc = engine_issues(
        {
            "ok": False,
            "diagnostics": [
                {
                    "severity": "error",
                    # registry family
                    "family": "network",
                    "element_class": "bus_array",
                    "uid": "2",
                    "field": "voltage",
                    "rule": "range.positive",
                    "message": "m",
                },
                {"severity": "warning", "rule": "r", "message": "m"},
                "junk",
            ],
        },
        {"bus_array": [{"uid": 1}, {"uid": 2}]},
        {},
    )
    assert [(i.document, i.path, i.severity) for i in loc] == [
        ("network", "bus_array/1/voltage", "error"),
        ("dynamic", "", "warning"),
    ]


def test_missing_engine_reports(tmp_path: Path) -> None:
    """A missing binary is not available, and a failed call is an issue."""
    c = EngineInputChecker(tmp_path / "nope")
    assert not c.available
    report = c.check({}, {})
    assert "gtopt_dyn --check failed" in report.issues[0].message


def _fingerprint_engine(settings: Settings, flag: str) -> Path:
    """The engine with ``flag`` and ``--fingerprint``, or skip.

    ``STABGUI_ENGINE_BIN`` overrides the configured engine (e.g. another build).
    """
    env = os.environ.get("STABGUI_ENGINE_BIN")
    engine = Path(env) if env else settings.engine
    if engine is None or not engine.is_file():
        pytest.skip("no gtopt_dyn (set STABGUI_ENGINE_BIN)")
    usage = subprocess.run(
        [str(engine), "--help"], capture_output=True, text=True, check=False
    )
    text = usage.stdout + usage.stderr
    if flag not in text or "--fingerprint" not in text:
        pytest.skip(f"{engine} has no {flag} --fingerprint yet")
    return engine


def _engine_json(engine: Path, *args: str) -> Any:
    out = subprocess.run(
        [str(engine), *args, "--fingerprint"],
        capture_output=True,
        text=True,
        check=True,
        timeout=120,  # admin probe, not a solve
    )
    return json.loads(out.stdout)


def test_fingerprint_equals_the_engines(settings: Settings) -> None:
    """The case fingerprint the GUI shows is the engine's on the case's own
    network file, for every shipped case (the GUI's effective document
    reaches the engine unchanged): ``gtopt_dyn --case NET --fingerprint``
    prints ``{"algorithm": "gtopt-network-v1", "network": "<hex>"}``."""
    engine = _fingerprint_engine(settings, "--case")
    store = WorkspaceStore(settings.workdir, settings.libraries, settings.roots)
    checked = 0
    for case in sorted(p for p in settings.cases_root.iterdir() if p.is_dir()):
        for dyn in sorted(case.glob("*.dyn.json")):
            meta = store.open_case(case, None, dyn.name)
            net_file = store.path(meta.id) / NETWORK_FILE
            gui = Fingerprinter(engine).case(store.case(meta.id).network)
            out = _engine_json(engine, "--case", str(net_file))
            assert out["algorithm"] == GTOPT_ALGO
            assert gui.rsplit(":", 1)[1] == out["network"], (case.name, dyn.name)
            checked += 1
    assert checked > 1


def test_example_points_carry_the_case_fingerprint(settings: Settings) -> None:
    """kundur_k2a_lib: two points of the shipped network, one of another."""
    engine = _fingerprint_engine(settings, "--case")
    case = settings.cases_root / "kundur_k2a_lib"
    want = _engine_json(engine, "--case", str(case / "network.json"))["network"]
    doc = json.loads((case / "operating_points" / "example.json").read_text())
    got = [p["fingerprint"]["network"] == want for p in doc["operating_points"]]
    assert got == [True, True, False]


def test_fingerprint_of_a_gtopt_case(settings: Settings, tmp_path: Path) -> None:
    """coh3, a gtopt planning loaded by the engine (bare ``--gtopt-case``;
    the operating-point variant waits for the coh3 op/ fixture): the
    engine's ``--rows``, hashed by gtopt's Python module (gtopt-scripts),
    give its hash."""
    engine = _fingerprint_engine(settings, "--gtopt-case")
    env = os.environ.get("STABGUI_COH3")
    coh3 = Path(env) if env else settings.cases_root / "gtopt_coh3" / "coh3.json"
    if not coh3.is_file():
        pytest.skip("no coh3 case (set STABGUI_COH3)")
    mod: Any = pytest.importorskip("gtopt_check_fingerprint._network")
    out = _engine_json(engine, "--gtopt-case", str(coh3), "--rows")
    assert out["algorithm"] == GTOPT_ALGO
    doc = tmp_path / "rows.json"
    doc.write_text(json.dumps(out), encoding="utf-8")
    # gtopt's own reader of the rows document (canonical row strings)
    rows = mod.load_network_rows(doc)
    assert len(rows.rows) == len(out["rows"]) == 7  # 3 buses, 3 lines, 1 DC link
    assert rows.network == rows.declared == out["network"]
