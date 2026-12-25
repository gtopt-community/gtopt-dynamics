# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Input and output checks, behind one small interface.

Today the input check is the schema-based ``schema.validate`` and there
is no output check.  The engine's ``check-input`` / ``check-output``
validators (element / field / value / rule / message reports, plus
verdicts for the output) replace them here when they land: the routes
and the frontend only see ``InputChecker`` / ``OutputChecker``.
"""

from __future__ import annotations

import json
import subprocess
import tempfile
from collections.abc import Sequence
from pathlib import Path
from typing import Any, Protocol

from pydantic import BaseModel, Field

from .schema import (
    Issue,
    JsonDict,
    SchemaRegistry,
    engine_flags,
    read_json_object,
    validate,
)
from .validation_report import parse_report
from .verdicts import screen_cached


class InputReport(BaseModel):
    """Result of an input check: the run is blocked when ``ok`` is false."""

    checker: str
    issues: list[Issue] = Field(default_factory=list)

    @property
    def ok(self) -> bool:
        """No issue of severity ``error``."""
        return not any(i.severity == "error" for i in self.issues)

    def summary(self) -> dict[str, Any]:
        """JSON form with the ``ok`` flag."""
        return {
            "checker": self.checker,
            "ok": self.ok,
            "issues": [i.model_dump() for i in self.issues],
        }


class OutputReport(BaseModel):
    """Verdicts on a finished run (engine ``check-output``)."""

    checker: str
    verdicts: list[dict[str, Any]] = Field(default_factory=list)
    issues: list[Issue] = Field(default_factory=list)


class InputChecker(Protocol):
    """Checks a network case and its dynamic side-car."""

    def check(self, network: JsonDict, dynamic: JsonDict) -> InputReport:
        """Report of the two documents."""


class OutputChecker(Protocol):
    """Checks the results of a run directory."""

    def check(self, run_dir: Path) -> OutputReport | None:
        """Report, or None when no output check is available."""


class SchemaInputChecker:
    """Schema types, bounds, enums, references and uid uniqueness."""

    def __init__(self, registry: SchemaRegistry) -> None:
        self.registry = registry

    def check(self, network: JsonDict, dynamic: JsonDict) -> InputReport:
        """Run ``schema.validate``."""
        return InputReport(
            checker="schema", issues=validate(self.registry, network, dynamic)
        )


NETWORK_ARRAYS = ("bus_array", "line_array", "generator_array", "demand_array")
#: a validation probe of the engine (cheap: parse + tier-1 rules), not a solve
ENGINE_CHECK_TIMEOUT_S = 120


def engine_has_check(engine: str) -> bool:
    """Whether ``gtopt_dyn`` has ``--check`` (newer builds)."""
    return "--check" in engine_flags(engine)


class EngineInputChecker:
    """``gtopt_dyn --check``: the engine's own verdict on the documents.

    The GUI's merge and schema checks are a second implementation of the
    rules; running the engine on what it would load makes the GUI accept
    exactly what the engine accepts.
    """

    def __init__(self, engine: Path) -> None:
        self.engine = engine

    @property
    def available(self) -> bool:
        """The engine exists and knows ``--check``."""
        return self.engine.is_file() and engine_has_check(str(self.engine))

    def check(
        self,
        network: JsonDict,
        dynamic: JsonDict,
        sequences: Sequence[Path] = (),
    ) -> InputReport:
        """Run the engine on the two documents (written to a temp dir) and
        the case's sequence data files."""
        with tempfile.TemporaryDirectory(prefix="stabgui-check-") as tmp:
            net = Path(tmp) / "network.json"
            dyn = Path(tmp) / "dynamic.dyn.json"
            net.write_text(json.dumps(network), encoding="utf-8")
            dyn.write_text(json.dumps(dynamic), encoding="utf-8")
            try:
                res = subprocess.run(
                    [
                        str(self.engine),
                        "--case",
                        str(net),
                        "--dyn",
                        str(dyn),
                        *(a for f in sequences for a in ("--sc", str(f))),
                        "--check",
                    ],
                    capture_output=True,
                    text=True,
                    timeout=ENGINE_CHECK_TIMEOUT_S,
                    check=False,
                )
                data = json.loads(res.stdout)
            except (OSError, subprocess.SubprocessError, ValueError) as exc:
                msg = f"gtopt_dyn --check failed: {exc}"
                return InputReport(
                    checker="engine",
                    issues=[Issue(document="dynamic", path="", message=msg)],
                )
        return InputReport(
            checker="engine", issues=engine_issues(data, network, dynamic)
        )


def engine_issues(data: Any, network: JsonDict, dynamic: JsonDict) -> list[Issue]:
    """Issues of a ``--check`` report (gtopt's validation report format),
    located in the documents."""
    report = parse_report(data)
    if report is None:
        return [Issue(document="dynamic", path="", message="bad --check report")]
    out: list[Issue] = []
    for d in report.diagnostics:
        element = d.element_class
        document = "network" if element in NETWORK_ARRAYS else "dynamic"
        doc = network if document == "network" else dynamic
        index = next(
            (
                i
                for i, e in enumerate(doc.get(element) or [])
                if isinstance(e, dict) and d.uid and str(e.get("uid")) == d.uid
            ),
            None,
        )
        parts = [element] if element else []
        if index is not None:
            parts.append(str(index))
            if d.field:
                parts.append(d.field)
        out.append(
            Issue(
                document=document,
                path="/".join(parts),
                message=f"{d.message} [{d.rule}] (gtopt_dyn)",
                severity=d.severity,
                element=element or None,
                field=d.field or None,
                value=d.value or None,
                rule=d.rule or None,
            )
        )
    return out


class FileOutputChecker:
    """The engine's ``check_output.json`` in the run directory, if any.

    Until the engine's ``check-output`` lands there is none and the
    results view shows no verdict panel.
    """

    file_name = "check_output.json"

    def check(self, run_dir: Path) -> OutputReport | None:
        """Parse the report written next to the trajectory."""
        data = read_json_object(run_dir / self.file_name)
        if data is None:
            return None
        return OutputReport(
            checker="engine",
            verdicts=list(data.get("verdicts") or []),
            issues=[_issue(i) for i in data.get("issues") or [] if isinstance(i, dict)],
        )


def _issue(raw: dict[str, Any]) -> Issue:
    """An engine report entry (element / field / value / rule / message)."""
    return Issue(
        document=str(raw.get("document", "output")),
        path=str(raw.get("path") or raw.get("element") or ""),
        message=str(raw.get("message", "")),
        severity=str(raw.get("severity", "error")),
        element=raw.get("element"),
        field=raw.get("field"),
        value=raw.get("value"),
        rule=raw.get("rule"),
    )


class ScreeningOutputChecker:
    """The engine's verdicts (if any) followed by the GUI's screening.

    Screening (``verdicts.screen``) reads the trajectory, so it runs only
    for a run that has ended and is cached per trajectory version.
    """

    def __init__(self, registry: SchemaRegistry) -> None:
        self.registry = registry
        self.engine = FileOutputChecker()

    def check(self, run_dir: Path) -> OutputReport | None:
        """Engine report + screening; None when neither has anything."""
        engine = self.engine.check(run_dir)
        screening = screen_cached(run_dir, self.registry)
        if engine is None and not screening:
            return None
        verdicts = list(engine.verdicts) if engine else []
        verdicts += [v.model_dump() for v in screening or []]
        return OutputReport(
            checker="engine+screening" if engine else "screening",
            verdicts=verdicts,
            issues=list(engine.issues) if engine else [],
        )
