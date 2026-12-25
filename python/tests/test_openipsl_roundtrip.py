# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Round trip: exporting each hand-built ``cases/openipsl_*`` side-car
gives the hand-written OpenIPSL model (structural comparison against
the committed snapshots, ``gtopt_stability_openipsl._roundtrip``)."""

from __future__ import annotations

import json
import os
from pathlib import Path

import pytest

from gtopt_stability_openipsl._case import load_case
from gtopt_stability_openipsl._compare_model import compare
from gtopt_stability_openipsl._export import ExportOptions, build_model, plan_export
from gtopt_stability_openipsl._roundtrip import (
    CASES,
    PAIRS,
    SNAPSHOTS,
    Pair,
    pf_from_snapshot,
    write_snapshots,
)

#: Declared equivalences: (pair key or "*", component, parameter) -> reason.
EXCEPTIONS: dict[tuple[str, str, str], str] = {
    ("*", "constantLoad", "characteristic"): (
        "the low-voltage characteristic acts on the constant P / I shares; "
        "the cases' loads are pure constant impedance"
    ),
    ("*", "pwFault", "X"): (
        "gtopt cases give x = 1e-6 p.u. where OpenIPSL uses R = X = eps "
        "(both a bolted fault)"
    ),
    ("openipsl_psse__esdc1a", "eSDC1A", "K_E"): (
        "OpenIPSL computes K_E / V_RMAX / V_RMIN at initialisation when they "
        "are 0 (PSS/E rule); the side-car holds the computed values"
    ),
    ("openipsl_psse__esdc1a", "eSDC1A", "V_RMAX"): "see K_E",
    ("openipsl_psse__esdc1a", "eSDC1A", "V_RMIN"): "see K_E",
    ("openipsl_psse__ieeex1", "iEEEX1", "K_E"): "see eSDC1A K_E",
    ("openipsl_ggov1__openipsl_ggov1", "gGOV1", "Rselect"): (
        "R = 0: the droop feedback selector does not act"
    ),
    ("openipsl_repca1__PVPlant", "pV.RenewableController", "Trv"): (
        "gtopt's lags need T > 0: the side-car has 1e-4 s for OpenIPSL's 0"
    ),
    ("openipsl_repca1__PVPlantV", "pV.PlantController", "Vref"): (
        "Vcomp0 needs the full load flow (the fixture only has the start "
        "values of the devices); repc_vref is checked against these hand "
        "values in test_openipsl_export.py"
    ),
    ("openipsl_repca1__PVPlantVD", "pV.PlantController", "Vref"): "see PVPlantV",
}


def _ignore(pair: Pair) -> list[tuple[str, str]]:
    return [(c, p) for (k, c, p) in EXCEPTIONS if k in ("*", pair.key)]


def _load(name: str) -> dict:  # type: ignore[type-arg]
    return json.loads((SNAPSHOTS / name).read_text(encoding="utf-8"))


@pytest.mark.parametrize("pair", PAIRS, ids=[p.key for p in PAIRS])
def test_export_matches_hand_built(pair: Pair) -> None:
    snap = _load(f"{pair.key}.json")
    case = load_case([CASES / pair.case / pair.dyn])
    plan = plan_export(case, ExportOptions())
    assert not plan.issues, plan.issues
    res = build_model(plan, pf_from_snapshot(snap, case), ExportOptions())
    diffs = compare(res.model, snap, _load("class_defaults.json"), ignore=_ignore(pair))
    assert not diffs, "\n".join(map(str, diffs))


def test_every_exception_is_used() -> None:
    """A declared equivalence that no longer differs is stale."""
    used: set[tuple[str, str, str]] = set()
    defaults = _load("class_defaults.json")
    for pair in PAIRS:
        snap = _load(f"{pair.key}.json")
        case = load_case([CASES / pair.case / pair.dyn])
        res = build_model(
            plan_export(case, ExportOptions()),
            pf_from_snapshot(snap, case),
            ExportOptions(),
        )
        for d in compare(res.model, snap, defaults):
            comp, _, param = d.path.rpartition(".")
            for key in ((pair.key, comp, param), ("*", comp, param)):
                if key in EXCEPTIONS:
                    used.add(key)
    assert set(EXCEPTIONS) == used, set(EXCEPTIONS) - used


def test_snapshots_cover_every_pair() -> None:
    names = {p.name for p in SNAPSHOTS.glob("*.json")}
    assert {f"{p.key}.json" for p in PAIRS} <= names
    assert {"class_defaults.json", "class_params.json"} <= names


_OPENIPSL = Path(
    os.environ.get(
        "OPENIPSL_DIR", str(Path.home() / "data" / "fuentes" / "openipsl" / "OpenIPSL")
    )
)


@pytest.mark.skipif(
    not (_OPENIPSL / "OpenIPSL" / "package.mo").is_file(),
    reason="no OpenIPSL tree (OPENIPSL_DIR)",
)
def test_snapshots_are_current(tmp_path: Path) -> None:
    """The committed snapshots are what the OpenIPSL tree gives today."""
    for path in write_snapshots(_OPENIPSL, tmp_path):
        committed = SNAPSHOTS / path.name
        assert json.loads(path.read_text()) == json.loads(committed.read_text()), (
            path.name
        )
