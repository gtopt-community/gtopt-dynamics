# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Parameter bands: a data table, every band cited, warnings only."""

# pylint: disable=missing-function-docstring
from __future__ import annotations

import pytest
from gtopt_shared.checks import Severity

from gtopt_stability_checks._bands import check_bands, load_bands


def test_shipped_table_cited() -> None:
    bands = load_bands()
    assert bands
    for b in bands:
        assert b["source"] and b["unit"] in ("s", "p.u.", "-")
        assert b.get("status", "verified") in ("verified", "unverified")
        assert b["min"] < b["max"]


def test_inside_and_outside() -> None:
    bands = load_bands()
    good = {"genrou_array": [{"uid": 1, "name": "g", "h": 4.0, "xd": 1.8}]}
    assert not list(check_bands(good, bands))
    bad = {
        "genrou_array": [
            {
                "uid": 2,
                "name": "g2",
                "h": 40.0,
                "xd": "x",
                "xdp": True,
                "td0p": float("nan"),
            }
        ]
    }
    out = list(check_bands(bad, bands))
    fields = sorted(f.message.split("].")[1].split(" ")[0] for f in out)
    assert fields == ["h", "td0p"]
    assert all(f.severity is Severity.WARNING for f in out)
    h = next(f for f in out if "].h " in f.message)
    assert "40.0 s" in h.message and "IREP 2017, Fig. 10" in h.message


def test_unverified_band_is_info() -> None:
    out = list(check_bands({"genrou_array": [{"uid": 1, "xl": 0.5}]}, load_bands()))
    assert [f.severity for f in out] == [Severity.INFO]
    assert "(unverified band)" in out[0].message


def test_empty_arrays() -> None:
    assert not list(check_bands({"genrou_array": None}, load_bands()))


@pytest.mark.parametrize(
    "band",
    [
        {
            "models": ["genrou"],
            "field": "h",
            "min": 1,
            "max": 2,
            "unit": "s",
            "source": "",
        },
        {
            "models": ["genrou"],
            "field": "h",
            "min": 2,
            "max": 2,
            "unit": "s",
            "source": "x",
        },
    ],
)
def test_bad_table(band: dict[str, object]) -> None:
    with pytest.raises(ValueError):
        load_bands({"bands": [band]})
