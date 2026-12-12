# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Shared pieces of the two check tools: data tables, findings, report."""

from __future__ import annotations

import argparse
import json
import sys
from dataclasses import dataclass, field
from importlib import resources
from pathlib import Path
from typing import Any

from gtopt_shared.checks import (
    CheckRegistry,
    Finding,
    Severity,
    count_by_severity,
    finding_line,
    json_report_text,
)

SEVERITIES = ("CRITICAL", "WARNING", "NOTE", "INFO")


def load_data(name: str) -> dict[str, Any]:
    """A JSON data table shipped with the package (``data/<name>``)."""
    text = resources.files(__package__).joinpath("data", name).read_text("utf-8")
    data: dict[str, Any] = json.loads(text)
    return data


def read_json(path: Path) -> Any:
    """A JSON document (``ValueError`` with the path on a parse error)."""
    try:
        with path.open(encoding="utf-8") as fh:
            return json.load(fh)
    except json.JSONDecodeError as exc:
        raise ValueError(f"{path}: {exc}") from exc


def finding(
    check_id: str, severity: Severity, message: str, action: str = ""
) -> Finding:
    """A :class:`Finding` (keyword-free shorthand)."""
    return Finding(check_id=check_id, severity=severity, message=message, action=action)


@dataclass
class Report:
    """What a tool prints and writes: tier-1 JSON (unchanged) + findings."""

    tool: str
    findings: list[Finding] = field(default_factory=list)
    tier1: dict[str, Any] | None = None
    context: dict[str, Any] = field(default_factory=dict)

    def counts(self) -> dict[str, int]:
        """Findings per severity."""
        counts: dict[str, int] = count_by_severity(
            self.findings, SEVERITIES, lambda f: str(f.severity.value)
        )
        return counts

    def tier1_errors(self) -> int:
        """Errors of the engine's tier-1 report (0 without one)."""
        if self.tier1 is None:
            return 0
        return int(self.tier1.get("num_errors", 0))

    def exit_code(self) -> int:
        """1 on a tier-1 error or a CRITICAL finding, else 0."""
        bad = self.tier1_errors() > 0 or self.counts()["CRITICAL"] > 0
        return 1 if bad else 0

    def to_json(self) -> dict[str, Any]:
        """The JSON report document."""
        return {
            "tool": self.tool,
            "ok": self.exit_code() == 0,
            "counts": self.counts(),
            "context": self.context,
            "tier1": self.tier1,
            "findings": [
                {
                    "check": f.check_id,
                    "severity": f.severity.value,
                    "message": f.message,
                    "action": f.action,
                }
                for f in self.findings
            ],
        }

    def print_text(self, *, use_color: bool) -> None:
        """Plain finding lines on stdout (tier 1 first)."""
        out = sys.stdout
        for d in (self.tier1 or {}).get("diagnostics", []):
            sev = "CRITICAL" if d.get("severity") == "error" else "WARNING"
            out.write(
                finding_line(sev, f"tier1: {d.get('message', '')}", use_color=use_color)
                + "\n"
            )
        for f in self.findings:
            out.write(
                finding_line(
                    f.severity.value, f"{f.check_id}: {f.message}", use_color=use_color
                )
                + "\n"
            )
        counts = self.counts()
        out.write(
            f"{self.tool}: tier1 errors {self.tier1_errors()}, "
            + ", ".join(f"{k.lower()} {v}" for k, v in counts.items())
            + "\n"
        )

    def finish(self, json_path: Path | None, *, no_color: bool) -> None:
        """Write the JSON report (when asked) and print the findings."""
        if json_path is not None:
            self.write(json_path)
        self.print_text(use_color=not no_color and sys.stdout.isatty())

    def write(self, path: Path) -> None:
        """Write the JSON report (2-space indent)."""
        path.write_text(json_report_text(self.to_json()), encoding="utf-8")


def run_registry(
    report: Report, registry: CheckRegistry, ctx: object, args: argparse.Namespace
) -> Report:
    """Run *registry* (``--check`` / ``--costly``), write and print *report*."""
    enabled = set(args.checks) if args.checks else None
    report.findings += registry.run(ctx, enabled, run_costly=args.costly)
    report.finish(args.json, no_color=args.no_color)
    return report
