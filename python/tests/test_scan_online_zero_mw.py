# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""tools/scan_online_zero_mw.py: the status.online_zero_mw rule over JSONs."""

# pylint: disable=missing-function-docstring
from __future__ import annotations

import json
from pathlib import Path
from typing import Any

from conftest import load_tool

REPO = Path(__file__).resolve().parents[2]

scan = load_tool("scan_online_zero_mw")


def _case() -> tuple[dict[str, Any], dict[str, Any]]:
    net = {
        "bus_array": [
            {"uid": 1, "name": "A", "type": "slack"},
            {"uid": 2, "name": "B", "type": "pv"},
        ],
        "generator_array": [
            {"uid": 1, "name": "G1", "bus": 1, "pgen": 0.0},  # slack: a guess
            {"uid": 2, "name": "G2", "bus": 2, "pgen": 0.0},
            {"uid": 3, "name": "G3", "bus": 2},  # pgen absent = 0
            {"uid": 4, "name": "G4", "bus": 2, "pgen": 0.0, "active": True},
            {"uid": 5, "name": "G5", "bus": 2, "pgen": 0.0, "active": False},
            {"uid": 6, "name": "G6", "bus": 2, "pgen": 10.0},
            {"uid": 7, "name": "SVC", "bus": 2, "pgen": 0.0},
            {"uid": 8, "name": "INF", "bus": 2, "pgen": 0.0},
            {"uid": 9, "name": "VSC", "bus": 2, "pgen": 0.0},
            {"uid": 10, "name": "NOMODEL", "bus": 2, "pgen": 0.0},
            {"uid": 11, "name": "G11", "bus": 2, "pgen": 0.0, "active": None},
        ],
    }
    dyn = {
        "genrou_array": [{"generator": g} for g in (1, 2, 3, 4, 5, 6, 9, 11)],
        "csvgn1_array": [{"generator": 7}],
        "gencls_array": [{"generator": 8, "h": 0.0}],
        "vsc_hvdc_array": [{"generator_a": 9, "generator_b": 6}],
    }
    return net, dyn


def test_rule() -> None:
    net, dyn = _case()
    # the validator's rule: rotating machine, pgen 0, not slack, not a
    # converter, not infinite, active unset (null = unset)
    assert [u["name"] for u in scan.flagged(net, dyn)] == ["G2", "G3", "G11"]
    # GENCLS with H = 0 but infinite_inertia keeps its states: it spins
    dyn["gencls_array"][0]["infinite_inertia"] = True
    assert "INF" in [u["name"] for u in scan.flagged(net, dyn)]


def test_scan_and_main(tmp_path: Path, capsys: Any) -> None:
    net, dyn = _case()
    (tmp_path / "n.json").write_text(json.dumps(net), encoding="utf-8")
    (tmp_path / "c.dyn.json").write_text(
        json.dumps({**dyn, "network": "n.json"}), encoding="utf-8"
    )
    (tmp_path / "events.json").write_text('{"event_array": []}', encoding="utf-8")
    (tmp_path / "broken.json").write_text("{", encoding="utf-8")
    (tmp_path / "dangling.dyn.json").write_text(
        '{"network": "missing.json"}', encoding="utf-8"
    )
    assert scan.main([str(tmp_path)]) == 1
    out = capsys.readouterr().out
    assert out.count("\n") == 3 and "G2 (uid 2, bus 2, genrou" in out
    empty = tmp_path / "empty"
    empty.mkdir()
    assert scan.main([str(empty)]) == 0


def test_every_shipped_case_is_clean() -> None:
    # 'every shipped case is clean' for this rule, over all of cases/
    hits = scan.scan([REPO / "cases"])
    assert not hits, [(str(d), u["name"]) for d, _, u in hits]
