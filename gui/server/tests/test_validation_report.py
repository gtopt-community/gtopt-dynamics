# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""The validation report of gtopt's framework (``validation_result_to_json``)."""

from __future__ import annotations

import json
from pathlib import Path

from stabgui.validation_report import parse_report
from stabgui.workspace import describe_case

#: byte-for-byte what ``validation_result_to_json`` writes (gtopt
#: ready/parallel-validators 7908c540d1, include/gtopt/json/json_validation.hpp:
#: member order of the daw contract) for the result of its round-trip test:
#: a bare legacy warning (every meta field empty) and one structured error
FRAMEWORK = (
    '{"ok":false,"num_errors":1,"num_warnings":1,"diagnostics":['
    '{"severity":"warning","family":"","rule":"","element_class":"","uid":"",'
    '"name":"","field":"","value":"","message":"odd \\"quoted\\" \\\\ text"},'
    '{"severity":"error","family":"ranges","rule":"","element_class":"","uid":"7",'
    '"name":"g7","field":"","value":"","message":"bad"}]}'
)


def test_framework_report() -> None:
    """gtopt's report parses; empty meta fields stay empty strings."""
    rep = parse_report(json.loads(FRAMEWORK))
    assert rep is not None
    assert not rep.ok and rep.num_errors == 1 and rep.num_warnings == 1
    warn, err = rep.diagnostics
    assert warn.severity == "warning" and warn.rule == "" and warn.uid == ""
    assert warn.message == 'odd "quoted" \\ text'
    assert (err.family, err.uid, err.name) == ("ranges", "7", "g7")
    empty = parse_report(
        {"ok": True, "num_errors": 0, "num_warnings": 0, "diagnostics": []}
    )
    assert empty is not None and empty.ok and not empty.diagnostics


def test_not_a_report() -> None:
    """Other JSON is not a report; stray rows are skipped."""
    assert parse_report([]) is None
    assert parse_report({"ok": True}) is None
    assert parse_report({"ok": "maybe", "diagnostics": []}) is None
    rep = parse_report({"ok": True, "diagnostics": ["x", {"message": "m"}]})
    assert rep is not None and [d.message for d in rep.diagnostics] == ["m"]


def test_readme_network_case(tmp_path: Path) -> None:
    """A side-car without its own network: the networks its README runs."""
    case = tmp_path / "c"
    case.mkdir()
    (case / "x.dyn.json").write_text("{}", encoding="utf-8")
    assert describe_case(case) is None
    (case / "README.md").write_text(
        "gtopt_stab --case ../n/net.json\n", encoding="utf-8"
    )
    assert describe_case(case) is None
    (tmp_path / "n").mkdir()
    (tmp_path / "n" / "net.json").write_text("{}", encoding="utf-8")
    info = describe_case(case)
    assert info is not None and info.networks == ["../n/net.json"]
