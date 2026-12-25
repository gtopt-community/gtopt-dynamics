# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Tests of tools.model_library and the kernel boxes of tools.draw_models:

- the transfer-function text of every kernel comes from its bindings;
- the split of a --dump-models document into one file per model keeps
  an existing layout and drops the empty optional members;
- the Graphviz placement puts every block, without overlaps, never
  moves a hand-tuned block, and the drawing passes the consistency
  check (one box per block, one wire per edge, only bindings shown);
- the consistency check catches a missing position, an overlap and a
  layout entry of no block;
- every committed library file loads, has a complete layout and passes
  the check; the committed catalog, pages and diagrams are current.
"""

from __future__ import annotations

import copy
import json
import shutil
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO))

from tools.draw_models import kernels  # noqa: E402
from tools.model_library import autolayout, check, docs, split  # noqa: E402
from tools.model_library.paths import FORMAT, MODELS  # noqa: E402

HAS_DOT = shutil.which("dot") is not None

#: The SEXS graph as --dump-models writes it (structure of the C++ table).
SEXS = {
    "model": "sexs",
    "reference": "PSS/E SEXS (simplified excitation system), PSS/E Model Library",
    "inputs": [
        {"id": "vt", "label": "|Vt|", "unit": "p.u.", "endpoint": "machine.vt"},
        {"id": "vref", "label": "Vref", "unit": "p.u.", "endpoint": "init"},
        {
            "id": "vs",
            "label": "Vs",
            "unit": "p.u.",
            "endpoint": "slot.pss.vs",
            "optional": True,
            "choices": [],
        },
    ],
    "outputs": [
        {
            "id": "efd",
            "label": "Efd",
            "unit": "p.u.",
            "endpoint": "machine.efd",
            "choices": [],
        },
    ],
    "blocks": [
        {"id": "sum", "kernel": "sum", "params": {}, "signs": "+-+"},
        {
            "id": "leadlag",
            "kernel": "lead_lag",
            "params": {"t2": "tb", "ratio": "ta_tb"},
            "state": "x1",
        },
        {
            "id": "exc",
            "kernel": "lag",
            "params": {"k": "k", "t": "te"},
            "limit": "nonwindup",
            "lim_min": "emin",
            "lim_max": "emax",
            "state": "efd",
        },
    ],
    "edges": [
        {"from": "vref", "to": "sum.in"},
        {"from": "vt", "to": "sum.in2"},
        {"from": "vs", "to": "sum.in3"},
        {"from": "sum.out", "to": "leadlag.in"},
        {"from": "leadlag.out", "to": "exc.in"},
        {"from": "exc.out", "to": "efd"},
    ],
    "instances": [],
    "param_overrides": [],
}


@pytest.mark.parametrize(
    ("block", "lines"),
    [
        ({"kernel": "lag", "params": {"k": "ka", "t": "ta"}}, ["ka", "1+s·ta"]),
        ({"kernel": "lag", "params": {"k": 1.0, "t": "ta"}}, ["1", "1+s·ta"]),
        (
            {"kernel": "lead_lag", "params": {"t1": "tc", "t2": "tb"}},
            ["1+s·tc", "1+s·tb"],
        ),
        (
            {"kernel": "lead_lag", "params": {"t2": "tb", "ratio": "ta_tb"}},
            ["1+s·ta_tb·tb", "1+s·tb"],
        ),
        ({"kernel": "washout", "params": {"k": "kf", "t": "tf"}}, ["kf·s", "1+s·tf"]),
        ({"kernel": "integrator", "params": {"k": "ki", "t": 1}}, ["ki", "s·1"]),
        ({"kernel": "pi", "params": {"kp": "kpr", "ki": "kir"}}, ["kpr + kir/s"]),
        ({"kernel": "gain", "params": {"k": "=1/ka"}}, ["1/ka"]),
        ({"kernel": "lag", "params": {"k": "=1/r", "t": "t1"}}, ["(1/r)", "1+s·t1"]),
        ({"kernel": "min_gate"}, ["LV", "min"]),
    ],
)
def test_transfer_text_comes_from_the_bindings(block, lines) -> None:
    assert kernels.transfer_lines(block) == lines


def test_param_text_forms() -> None:
    assert kernels.param_text("=vrmax/ka") == "vrmax/ka"
    assert kernels.param_text(1.0) == "1"
    assert kernels.param_text(-0.87) == "-0.87"
    assert kernels.param_text(1e9) == "1000000000"
    assert kernels.param_text("ka") == "ka"


def test_split_keeps_the_layout_and_drops_empty_members(tmp_path, monkeypatch):
    monkeypatch.setattr(
        "tools.model_library.split.model_file",
        lambda pkg, name: tmp_path / pkg / f"{name}.json",
    )
    dump = tmp_path / "dump.json"
    dump.write_text(json.dumps({"format": FORMAT, "model_array": [SEXS]}))
    (path,) = split.split(dump)
    assert path == tmp_path / "Controls" / "ES" / "sexs.json"
    model = split.read_model_file(path)
    assert "instances" not in model and "param_overrides" not in model
    assert "choices" not in model["inputs"][2]
    # a hand-made layout survives a re-export
    model["layout"] = {"blocks": [{"id": "sum", "x": 100, "y": 100}]}
    split.write_model_file(path, model)
    split.split(dump)
    assert split.read_model_file(path)["layout"]["blocks"][0]["x"] == 100


@pytest.mark.skipif(not HAS_DOT, reason="Graphviz dot not installed")
def test_autolayout_places_every_block_and_passes_the_check() -> None:
    model = split._clean(copy.deepcopy(SEXS))  # pylint: disable=protected-access
    assert autolayout.place(model)
    entries = {e["id"]: e for e in model["layout"]["blocks"]}
    assert set(entries) == {"sum", "leadlag", "exc"}
    # left to right along the signal path
    assert entries["sum"]["x"] < entries["leadlag"]["x"] < entries["exc"]["x"]
    assert check.problems(model) == []
    # a second run changes nothing; a hand-tuned block is never moved
    assert not autolayout.place(model)
    entries["exc"]["x"] = 999
    del entries["sum"]["x"]
    assert autolayout.place(model)
    assert entries["exc"]["x"] == 999


def test_check_catches_disagreements() -> None:
    model = split._clean(copy.deepcopy(SEXS))  # pylint: disable=protected-access
    model["layout"] = {
        "blocks": [
            {"id": "sum", "x": 100, "y": 100},
            {"id": "leadlag", "x": 110, "y": 100},  # overlaps sum
            {"id": "ghost", "x": 400, "y": 100},
        ]
    }
    found = "\n".join(check.problems(model))
    assert "block 'exc' has no layout position" in found
    assert "boxes 'leadlag' and 'sum' overlap" in found
    assert "layout entry 'ghost' names no block" in found


def test_the_drawing_shows_signs_tf_and_limits() -> None:
    model = split._clean(copy.deepcopy(SEXS))  # pylint: disable=protected-access
    model["layout"] = {
        "blocks": [
            {"id": "sum", "x": 120, "y": 100},
            {"id": "leadlag", "x": 200, "y": 94},
            {"id": "exc", "x": 330, "y": 94},
        ]
    }
    svg = check.render(model)
    assert svg.count('class="blk"') == 3
    assert "+\u2212+" in svg
    assert ">1+s·ta_tb·tb<" in svg
    assert ">emax<" in svg and ">emin<" in svg


LIBRARY_FILES = sorted(MODELS.rglob("*.json")) if MODELS.is_dir() else []


@pytest.mark.parametrize("path", LIBRARY_FILES, ids=lambda p: p.stem)
def test_library_file_is_complete_and_consistent(path: Path) -> None:
    model = split.read_model_file(path)
    assert model.get("reference"), "reference is mandatory"
    assert model["model"] == path.stem
    assert check.problems(model) == []


@pytest.mark.skipif(not LIBRARY_FILES, reason="no library files yet")
def test_generated_docs_are_current(tmp_path) -> None:
    docs.generate(docs=tmp_path / "docs", library=tmp_path / "lib")
    stale = []
    for new in sorted((tmp_path / "docs").rglob("*")):
        if new.is_file():
            old = docs.DOCS / new.relative_to(tmp_path / "docs")
            if not old.exists() or old.read_bytes() != new.read_bytes():
                stale.append(str(old))
    old_cat = docs.LIBRARY / "catalog.json"
    if old_cat.read_bytes() != (tmp_path / "lib" / "catalog.json").read_bytes():
        stale.append(str(old_cat))
    assert not stale, "run: python -m tools.model_library docs\n" + "\n".join(stale)
