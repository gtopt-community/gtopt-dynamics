# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""``gtopt_stability_check_input``: tier-1 engine validation + tier-2 checks.

Tier 1 is ``gtopt_dyn --check`` (its JSON report kept unchanged under
``tier1``).  Tier 2 (``gtopt_shared.checks`` registry):

- ``param_bands`` (cheap): machine data outside the typical bands of
  data/param_bands.json (WARNING, each band with its source);
- ``unit_rating`` (cheap): a unit's scheduled P [MW] above its machine
  base ``mbase`` [MVA] (WARNING);
- ``fingerprint`` (cheap): the network rows the engine hashes, re-hashed
  with gtopt_check_fingerprint's canonical rows (one builder, shared
  golden), and with ``--manifest``/``--stage`` compared with the network
  of a gtopt run (CRITICAL on a mismatch).
"""

from __future__ import annotations

import argparse
from collections.abc import Iterator, Sequence
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

from gtopt_check_fingerprint._network import (
    load_network_fingerprints,
    network_hash,
    parse_canonical_row,
)
from gtopt_shared.checks import CHEAP, CheckRegistry, CheckSpec, Finding, Severity

from gtopt_stability_checks._bands import check_bands, load_bands
from gtopt_stability_checks._common import Report, finding, read_json, run_registry
from gtopt_stability_checks._engine import ENGINE_ENV, find_engine
from gtopt_stability_checks._run_engine import EngineError, case_args, run_json

TOOL = "gtopt_stability_check_input"
#: Dynamic arrays with a machine base and a generator reference.
MACHINE_ARRAYS = (
    "gencls",
    "genrou",
    "gensal",
    "sixth",
    "regca",
    "regfma1",
    "regfmb1",
    "dvoc",
)


@dataclass
class InputCtx:
    """What the checks read: the parsed files and the engine."""

    cases: list[Path]
    dyns: list[Path]
    net_docs: list[dict[str, Any]] = field(default_factory=list)
    dyn_docs: list[dict[str, Any]] = field(default_factory=list)
    engine: Path | None = None
    manifest: Path | None = None
    stage: int | None = None


def _check_param_bands(ctx: InputCtx) -> Iterator[Finding]:
    bands = load_bands()
    for doc in ctx.dyn_docs:
        yield from check_bands(doc, bands)


def _check_unit_rating(ctx: InputCtx) -> Iterator[Finding]:
    pgen: dict[Any, tuple[str, float]] = {}
    for doc in ctx.net_docs:
        for g in doc.get("generator_array", []) or []:
            p = g.get("pgen")
            if isinstance(p, (int, float)):
                pgen[g.get("uid")] = (str(g.get("name", "")), float(p))
    for doc in ctx.dyn_docs:
        for arr in MACHINE_ARRAYS:
            for rec in doc.get(f"{arr}_array", []) or []:
                mbase = rec.get("mbase")
                gen = pgen.get(rec.get("generator"))
                if gen is None or not isinstance(mbase, (int, float)):
                    continue
                name, p = gen
                if abs(p) > mbase:
                    yield finding(
                        "unit_rating",
                        Severity.WARNING,
                        f"generator '{name}': scheduled P = {p:g} MW above the "
                        f"{arr} '{rec.get('name', '')}' base mbase = {mbase:g} MVA",
                        action="check mbase (MVA) and the dispatch (MW)",
                    )


def _strip_algo(text: str | None) -> str | None:
    return text.split(":", 1)[1] if text and ":" in text else text


def _check_fingerprint(ctx: InputCtx) -> Iterator[Finding]:
    if ctx.engine is None:
        return
    try:
        fp = run_json(
            ctx.engine, ["--fingerprint", "--rows", *case_args(ctx.cases, [])]
        )
    except EngineError as exc:
        yield finding("fingerprint", Severity.CRITICAL, str(exc))
        return
    rows = [parse_canonical_row(r) for r in fp.get("rows", [])]
    engine_hash = fp.get("network")
    if network_hash(rows) != engine_hash:
        yield finding(
            "fingerprint",
            Severity.CRITICAL,
            f"the engine's network hash {engine_hash} differs from the hash of "
            f"its own rows re-hashed by gtopt_check_fingerprint "
            f"({network_hash(rows)})",
            action="report it: the C++ and Python canonical rows diverged",
        )
    if ctx.manifest is None:
        return
    entries = load_network_fingerprints(ctx.manifest)
    if ctx.stage is not None:
        entry = entries.get(ctx.stage)
    else:
        entry = next(iter(entries.values()), None) if len(entries) == 1 else None
    if entry is None:
        yield finding(
            "fingerprint",
            Severity.CRITICAL,
            f"{ctx.manifest}: no network fingerprint for stage {ctx.stage} "
            f"(stages {sorted(entries)}; --stage selects one)",
        )
        return
    want = _strip_algo(entry.get("network"))
    if want != engine_hash:
        yield finding(
            "fingerprint",
            Severity.CRITICAL,
            f"network {engine_hash} is not the network {want} of stage "
            f"{entry.get('stage_uid')} in {ctx.manifest}",
            action="gtopt_check_fingerprint network diff shows the rows",
        )


def registry() -> CheckRegistry:
    """The tier-2 input checks, in output order."""
    return CheckRegistry(
        [
            CheckSpec(
                "param_bands",
                _check_param_bands,
                CHEAP,
                description="machine data vs typical bands (cited)",
            ),
            CheckSpec(
                "unit_rating",
                _check_unit_rating,
                CHEAP,
                description="scheduled P vs machine base",
            ),
            CheckSpec(
                "fingerprint",
                _check_fingerprint,
                CHEAP,
                description="network rows vs gtopt_check_fingerprint / manifest",
            ),
        ]
    )


def _parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(prog=TOOL, description=__doc__.split("\n", 1)[0])
    p.add_argument(
        "--case",
        action="append",
        type=Path,
        required=True,
        help="network JSON (repeat: merged by uid)",
    )
    p.add_argument(
        "--dyn",
        action="append",
        type=Path,
        required=True,
        help="dyn.json side-car (repeat: merged by uid)",
    )
    p.add_argument(
        "--structural",
        action="store_true",
        help="tier 1 without the load flow (--check=structural)",
    )
    p.add_argument(
        "--manifest",
        type=Path,
        help="gtopt_manifest.json of the run the case comes from",
    )
    p.add_argument("--stage", type=int, help="stage uid in --manifest")
    p.add_argument(
        "--check",
        action="append",
        dest="checks",
        help="run only these tier-2 checks (repeatable)",
    )
    p.add_argument("--costly", action="store_true", help="also the costly checks")
    p.add_argument("--json", type=Path, help="write the JSON report here")
    p.add_argument("--no-color", action="store_true")
    return p


def run(argv: Sequence[str] | None = None) -> Report:
    """Parse *argv*, run tier 1 and tier 2, return the report."""
    args = _parser().parse_args(argv)
    ctx = InputCtx(
        cases=list(args.case),
        dyns=list(args.dyn),
        manifest=args.manifest,
        stage=args.stage,
    )
    report = Report(
        tool=TOOL,
        context={
            "cases": [str(c) for c in ctx.cases],
            "dyns": [str(d) for d in ctx.dyns],
        },
    )
    for path in ctx.cases:
        ctx.net_docs.append(read_json(path))
    for path in ctx.dyns:
        ctx.dyn_docs.append(read_json(path))
    ctx.engine = find_engine()
    if ctx.engine is None:
        report.findings.append(
            finding(
                "tier1",
                Severity.CRITICAL,
                f"gtopt_dyn not found: build this checkout or set {ENGINE_ENV}",
            )
        )
    else:
        mode = "--check=structural" if args.structural else "--check"
        try:
            report.tier1 = run_json(
                ctx.engine, [mode, *case_args(ctx.cases, ctx.dyns)], ok_codes=(0, 1)
            )
        except EngineError as exc:
            report.findings.append(finding("tier1", Severity.CRITICAL, str(exc)))
    return run_registry(report, registry(), ctx, args)


def main(argv: Sequence[str] | None = None) -> int:
    """Console entry point: 0 clean, 1 on a tier-1 error or CRITICAL."""
    return run(argv).exit_code()


if __name__ == "__main__":
    raise SystemExit(main())
