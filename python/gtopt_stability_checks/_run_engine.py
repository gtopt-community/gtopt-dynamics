# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Run ``gtopt_stab`` and read the JSON it prints."""

from __future__ import annotations

import json
import subprocess
from collections.abc import Sequence
from pathlib import Path
from typing import Any


class EngineError(RuntimeError):
    """The engine did not produce the expected JSON."""


def case_args(cases: Sequence[Path], dyns: Sequence[Path]) -> list[str]:
    """``--case F ... --dyn F ...`` (each repeated: merged by uid)."""
    args: list[str] = []
    for c in cases:
        args += ["--case", str(c)]
    for d in dyns:
        args += ["--dyn", str(d)]
    return args


def run_json(engine: Path, args: Sequence[str], ok_codes: Sequence[int] = (0,)) -> Any:
    """The JSON document ``engine args`` prints on stdout."""
    proc = subprocess.run(
        [str(engine), *args],
        capture_output=True,
        text=True,
        check=False,
    )
    if proc.returncode not in ok_codes:
        raise EngineError(
            f"{engine.name} {' '.join(args)}: exit {proc.returncode}: "
            f"{proc.stderr.strip()[-2000:]}"
        )
    try:
        return json.loads(proc.stdout)
    except json.JSONDecodeError as exc:
        raise EngineError(f"{engine.name}: no JSON on stdout ({exc})") from exc
