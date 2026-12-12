# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Network fingerprints, from the engine only.

gtopt's network fingerprint (``gtopt-network-v1``) is
computed by ``gtopt_stab --case NET --fingerprint`` (which builds the
rows the way gtopt does); the GUI never builds rows or hashes itself
(docs/gtopt-integration-review.md, DUP-2).  An engine without the flag
is an explicit "cannot verify", never a substitute hash.

gtopt's run manifest holds the bare hex of each stage's fingerprint;
``normalize`` turns it into ``gtopt-network-v1:sha256:<hex>``.
"""

from __future__ import annotations

import json
import re
import subprocess
import tempfile
from functools import lru_cache
from pathlib import Path
from typing import Literal

from .schema import JsonDict, dumps, engine_flags

GTOPT_ALGO = "gtopt-network-v1"
_HEX = re.compile(r"^[0-9a-f]{64}$")
#: an admin probe of the engine (parse + rows), not a solve
FINGERPRINT_TIMEOUT_S = 120

Match = Literal["match", "mismatch", "unknown"]


class FingerprintError(Exception):
    """The engine cannot give the case's fingerprint (the reason)."""


def normalize(fp: str) -> str:
    """A fingerprint as ``<algo>:sha256:<hex>`` (bare hex is gtopt's)."""
    fp = fp.strip()
    return f"{GTOPT_ALGO}:sha256:{fp}" if _HEX.match(fp) else fp


def algorithm_of(fp: str) -> str:
    """The algorithm part of a (normalized) fingerprint."""
    return normalize(fp).split(":", 1)[0] if fp else ""


@lru_cache(maxsize=64)
def _engine_fingerprint(engine: str, text: str) -> str:
    with tempfile.TemporaryDirectory(prefix="stabgui-fp-") as tmp:
        net = Path(tmp) / "network.json"
        net.write_text(text, encoding="utf-8")
        try:
            res = subprocess.run(
                [engine, "--case", str(net), "--fingerprint"],
                capture_output=True,
                text=True,
                timeout=FINGERPRINT_TIMEOUT_S,
                check=False,
            )
            out = json.loads(res.stdout)
        except (OSError, subprocess.SubprocessError, ValueError) as exc:
            raise FingerprintError(f"gtopt_stab --fingerprint failed: {exc}") from exc
    if res.returncode != 0 or not isinstance(out, dict) or "network" not in out:
        errors = out.get("errors") if isinstance(out, dict) else None
        msg = errors[0].get("message") if isinstance(errors, list) and errors else ""
        raise FingerprintError(f"gtopt_stab --fingerprint: {msg or res.stderr.strip()}")
    return f"{out.get('algorithm', GTOPT_ALGO)}:sha256:{out['network']}"


class Fingerprinter:
    """The case's fingerprint from ``gtopt_stab --fingerprint``."""

    def __init__(self, engine: Path | None) -> None:
        self.engine = engine

    @property
    def missing(self) -> str | None:
        """Why no fingerprint can be computed, or None."""
        if self.engine is None or not self.engine.is_file():
            return "gtopt_stab not found: build the checkout or set GTOPT_STAB_BIN"
        if "--fingerprint" not in engine_flags(str(self.engine)):
            return (
                f"{self.engine} has no --fingerprint "
                "(gtopt-dynamics feat/gtopt-case-loader)"
            )
        return None

    def case(self, network: JsonDict) -> str:
        """``gtopt-network-v1:sha256:<hex>`` of ``network``; FingerprintError."""
        why = self.missing
        if why is not None:
            raise FingerprintError(why)
        return _engine_fingerprint(str(self.engine), dumps(network))

    def case_or_none(self, network: JsonDict) -> tuple[str | None, str | None]:
        """(the case's fingerprint, None) or (None, why not)."""
        try:
            return self.case(network), None
        except FingerprintError as exc:
            return None, str(exc)


def compare(case_fp: str | None, point_fp: str) -> Match:
    """A point's fingerprint against the case's (``unknown``: either missing)."""
    fp = normalize(point_fp)
    if not fp or case_fp is None or algorithm_of(fp) != algorithm_of(case_fp):
        return "unknown"
    return "match" if fp == case_fp else "mismatch"
