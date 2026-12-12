# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Coherence of the stability case with gtopt (docs/gtopt-integration.md §4.3).

Seven checks, V1-V7, all judged by gtopt's coherence validator: its
report (``ops/coherence.json``, the validation framework's JSON, imported
with the operating points) gives every row.  The GUI shows it and never
recomputes a check (docs/gtopt-integration-review.md); without a report
each row says what is needed.
"""

from __future__ import annotations

from pathlib import Path
from typing import Any, Literal

from pydantic import BaseModel, Field

from .oppoints import REPORT_FILE, RULE, PointStore
from .schema import Issue, read_json_object
from .validation_report import parse_report

Status = Literal["good", "warning", "critical", "not_available"]
CHECKS: tuple[tuple[str, str, str], ...] = (
    ("V1", "Network", "the same line parameters on both sides"),
    ("V2", "Topology", "the same buses, active lines, islands and slack"),
    ("V3", "Machines", "mbase = rated power, H = inertia, a model per unit"),
    ("V4", "Operating point", "P of units and demands = gtopt's solution"),
    ("V5", "Q and V", "v_set and Q limits = gtopt's"),
    ("V6", "Costs", "costs untouched on the stability path"),
    ("V7", "Schema", "the stability schema = gtopt's"),
)


class CoherenceRow(BaseModel):
    """One check."""

    id: str
    title: str
    what: str
    status: Status = "not_available"
    #: "gtopt" (its report) or "" (nothing yet)
    source: str = ""
    summary: str = ""
    issues: list[Issue] = Field(default_factory=list)


class Coherence(BaseModel):
    """The panel: every check, with where its verdict comes from."""

    point: str | None
    report: str | None
    rows: list[CoherenceRow]


def _worst(issues: list[Issue]) -> Status:
    sev = {i.severity for i in issues}
    if "error" in sev:
        return "critical"
    return "warning" if "warning" in sev else "good"


def _issue(row: str, message: str, severity: str = "error", **kw: Any) -> Issue:
    return Issue(
        document="coherence", path=row, message=message, severity=severity, **kw
    )


def read_report(ops_dir: Path) -> tuple[str, dict[str, list[Issue]]] | None:
    """gtopt's coherence report (``ops/coherence.json``) by check id.

    The validation framework's report (``validation_report``) of gtopt's
    coherence validator, whose rules name the check: ``V1.zero_impedance``,
    ``V2.dc_link``, ...  The validator runs V1-V5, so each of them is in
    the result (good without findings); V6 / V7 only with findings.
    """
    path = ops_dir / REPORT_FILE
    report = parse_report(read_json_object(path))
    if report is None:
        return None
    out: dict[str, list[Issue]] = {f"V{i}": [] for i in range(1, 6)}
    for d in report.diagnostics:
        # the check id is in the rule ("V1.zero_impedance"), else the family
        m = RULE.search(d.rule) or RULE.search(d.family)
        if m is None:
            continue
        out.setdefault(f"V{m.group(1)}", []).append(
            _issue(
                f"V{m.group(1)}",
                d.message,
                d.severity,
                element=d.element_class or None,
                field=d.field or None,
                value=d.value or None,
                rule=d.rule,
            )
        )
    return path.name, out


def coherence(points: PointStore, point_id: str | None) -> Coherence:
    """Every check, from gtopt's report (``not_available`` without one)."""
    if point_id:
        points.get(point_id)  # an unknown point is an error
    report = read_report(points.dir)
    rows = []
    for cid, title, what in CHECKS:
        if report is not None and cid in report[1]:
            issues = report[1][cid]
            rows.append(
                CoherenceRow(
                    id=cid,
                    title=title,
                    what=what,
                    status=_worst(issues),
                    source="gtopt",
                    summary=f"{len(issues)} finding(s)" if issues else "passes",
                    issues=issues,
                )
            )
        else:
            needs = (
                "gtopt's coherence report (import gtopt's output directory)"
                if report is None
                else "nothing reported by gtopt's validator"
            )
            rows.append(CoherenceRow(id=cid, title=title, what=what, summary=needs))
    return Coherence(point=point_id, report=report[0] if report else None, rows=rows)
