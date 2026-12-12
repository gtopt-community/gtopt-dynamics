# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""gtopt's validation report (``validation_result_to_json``).

One format for every engine verdict the GUI reads: the shared
validation framework's JSON report (include/gtopt/validation/report.hpp
on gtopt)::

    {"ok": false, "num_errors": 1, "num_warnings": 0,
     "diagnostics": [{"severity": "error", "family": "ranges",
                      "rule": "", "element_class": "Generator",
                      "uid": "3", "name": "g3", "field": "pmax",
                      "value": "-1", "message": "..."}]}

``gtopt_stab --check`` writes the same shape (until validate_case is
ported to the framework), and so does gtopt's coherence validator
(rules ``V1.kvl_reclassified``, ``V2.dc_link``, ...).
"""

from __future__ import annotations

from typing import Any

from pydantic import BaseModel, ValidationError


class ReportRow(BaseModel):
    """One finding (``ValidationReportRow``)."""

    severity: str = "error"
    family: str = ""
    rule: str = ""
    element_class: str = ""
    uid: str = ""
    name: str = ""
    field: str = ""
    value: str = ""
    message: str = ""


class ValidationReport(BaseModel):
    """The report document (``ValidationReport``)."""

    ok: bool
    num_errors: int = 0
    num_warnings: int = 0
    diagnostics: list[ReportRow]


def parse_report(data: Any) -> ValidationReport | None:
    """The report, or None when ``data`` is not one."""
    if not isinstance(data, dict) or "diagnostics" not in data or "ok" not in data:
        return None
    rows = data.get("diagnostics")
    if isinstance(rows, list):
        # stray entries do not make the whole report unreadable
        data = {**data, "diagnostics": [r for r in rows if isinstance(r, dict)]}
    try:
        return ValidationReport.model_validate(data)
    except ValidationError:
        return None
