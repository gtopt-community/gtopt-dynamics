# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Locations and the package / name tables of the model library."""

from __future__ import annotations

from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
LIBRARY = REPO / "library"
MODELS = LIBRARY / "models"
CATALOG = LIBRARY / "catalog.json"
DOCS = REPO / "docs" / "library"
REGISTRY = REPO / "schema" / "registry.json"
CASES = REPO / "cases"
TESTS = REPO / "test" / "source"

FORMAT = "gtopt-stab-models/1"

#: Library package of each registry role (OpenIPSL-style tree).
ROLE_PACKAGE: dict[str, str] = {
    "machine": "Machines",
    "exciter": "Controls/ES",
    "governor": "Controls/TG",
    "pss": "Controls/PSS",
    "oel": "Controls/Limiters",
    "uel": "Controls/Limiters",
    "scl": "Controls/Limiters",
    "converter": "Renewables/REGC",
    "converter_control": "Renewables/REEC",
    "plant_control": "Renewables/REPC",
    "facts": "FACTS",
    "hvdc": "HVDC",
    "load": "Loads",
    "discrete_control": "Branches",
    "protection": "Protections",
}

#: Roles that are not dynamic models (options, provenance, events, ...).
NON_MODEL_ROLES = {"options", "other", "event", "source"}

#: Model names of the industry tools where they differ from the
#: upper-case registry name (PSS/E; WECC for the IBR family).
PSSE_NAME: dict[str, str] = {
    "reeca": "REECA1",
    "reecb": "REECB1",
    "reecc": "REECCU1",
    "repca": "REPCA1",
    "regca": "REGCA1",
    "pss2a": "PSS2A / PSS2B",
}
WECC_NAME: dict[str, str] = {
    "reeca": "REEC_A",
    "reecb": "REEC_B",
    "reecc": "REEC_C",
    "reecd": "REEC_D",
    "repca": "REPC_A",
    "regca": "REGC_A",
    "regcb": "REGC_B",
    "regcc": "REGC_C",
    "regfma1": "REGFM_A1",
    "regfmb1": "REGFM_B1",
}


def package_of(role: str) -> str:
    """The library package of a registry role ("Other" if unknown)."""
    return ROLE_PACKAGE.get(role, "Other")


def model_file(package: str, name: str) -> Path:
    """Where the library file of a model lives."""
    return MODELS / package / f"{name}.json"


def psse_name(name: str) -> str:
    """The PSS/E (or customary) name of a registry model."""
    return PSSE_NAME.get(name, name.upper())
