# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Command lines: ``gtopt_stab_openipsl_export`` and ``gtopt_stab_openipsl_run``.

``gtopt_stab_openipsl_export``: a case to ``<out>/<name>.mo`` plus
``signals.json`` (gtopt column -> Modelica variable), ``exported.dyn.json``
and ``exported.net.json`` (what the reference ``gtopt_dyn`` run uses:
every replacement of ``--skip-unsupported`` mirrored) and
``export_report.json``.  Start values: ``--pf REPORT`` (``gtopt_dyn
--report``), else the operating point stored in the case.

``gtopt_stab_openipsl_run``: export, run ``gtopt_dyn`` on the exported
side-car, export the model with that load flow, simulate it in
OpenModelica (docker), compare: ``errors.csv`` / ``errors.md``.  Exit 0
when every compared signal is within its family's tolerance, 1 when one
is not, 2 on an error.
"""

from __future__ import annotations

import argparse
import json
import shlex
import subprocess
import sys
from collections.abc import Sequence
from pathlib import Path

from gtopt_stability_openipsl._case import CaseError, PowerFlow, load_case
from gtopt_stability_openipsl._export import (
    ExportOptions,
    ExportPlan,
    ExportResult,
    UnsupportedError,
    build_model,
    mapping_table,
    plan_export,
)
from gtopt_stability_openipsl._mo import render

DEFAULT_OPENIPSL = Path.home() / "data" / "fuentes" / "openipsl" / "OpenIPSL"


def _common(ap: argparse.ArgumentParser) -> None:
    ap.add_argument(
        "--dyn",
        type=Path,
        nargs="+",
        action="extend",
        required=True,
        help="dyn side-car layer(s), merged by uid in order (repeatable)",
    )
    ap.add_argument(
        "--case",
        type=Path,
        nargs="+",
        action="extend",
        default=[],
        help="network file(s) (default: the side-car's 'network')",
    )
    ap.add_argument("-o", "--out-dir", type=Path, required=True)
    ap.add_argument(
        "--skip-unsupported",
        action="store_true",
        help="replace unsupported elements by flagged constant injections / "
        "neutral inputs (listed in the .mo header and export_report.json) "
        "instead of failing",
    )
    ap.add_argument(
        "--replay-events",
        type=Path,
        help="protection switching log (gtopt_dyn --protection-out DIR/events.csv) "
        "replayed as timed events (the protections are dropped)",
    )
    ap.add_argument("--t-end", type=float, default=10.0, help="[s] (default 10)")
    ap.add_argument(
        "--intervals", type=int, default=0, help="output intervals (0: 5 ms)"
    )
    ap.add_argument(
        "--tolerance", type=float, default=1e-6, help="OpenModelica tolerance"
    )
    ap.add_argument("--model-name", default="", help="Modelica model name")


def _opts(args: argparse.Namespace) -> ExportOptions:
    return ExportOptions(
        skip_unsupported=args.skip_unsupported,
        replay_events=args.replay_events,
        t_end=args.t_end,
        intervals=args.intervals,
        tolerance=args.tolerance,
        model_name=args.model_name,
    )


def write_plan(plan: ExportPlan, out: Path) -> tuple[Path, Path]:
    """``exported.net.json`` / ``exported.dyn.json`` / ``export_report.json``."""
    out.mkdir(parents=True, exist_ok=True)
    net = out / "exported.net.json"
    net.write_text(json.dumps(plan.case.net, indent=1) + "\n", encoding="utf-8")
    dyn = dict(plan.dyn)
    dyn["network"] = net.name
    dyn_path = out / "exported.dyn.json"
    dyn_path.write_text(json.dumps(dyn, indent=1) + "\n", encoding="utf-8")
    (out / "export_report.json").write_text(
        json.dumps(plan.report(), indent=1) + "\n", encoding="utf-8"
    )
    return net, dyn_path


def write_model(res: ExportResult, out: Path) -> Path:
    """``<model>.mo`` and ``signals.json``."""
    out.mkdir(parents=True, exist_ok=True)
    mo = out / f"{res.model.name}.mo"
    mo.write_text(render(res.model), encoding="utf-8")
    switching = sorted({float(e["time"]) for e in res.plan.events})
    doc = {
        "case": res.plan.case.name,
        "model": res.model.name,
        "s_base_mva": res.plan.case.s_base,
        "f_base_hz": res.plan.case.f_base,
        "switching_times": switching,
        "signals": [s.as_dict() for s in res.signals],
        "renamed": [list(r) for r in res.names.renamed],
    }
    (out / "signals.json").write_text(
        json.dumps(doc, indent=1) + "\n", encoding="utf-8"
    )
    return mo


def export_main(argv: Sequence[str] | None = None) -> int:
    """``gtopt_stab_openipsl_export``."""
    if argv is None:
        argv = sys.argv[1:]
    if "--mapping-table" in argv:
        sys.stdout.write(mapping_table())
        return 0
    ap = argparse.ArgumentParser(
        prog="gtopt_stab_openipsl_export",
        description="A gtopt-dynamics case as one OpenIPSL Modelica model "
        "(--mapping-table: print the mapping tables).",
    )
    _common(ap)
    ap.add_argument("--pf", type=Path, help="gtopt_dyn --report file (start values)")
    ap.add_argument(
        "--dyn-only",
        action="store_true",
        help="write only exported.{net,dyn}.json and export_report.json",
    )
    args = ap.parse_args(argv)
    try:
        case = load_case(args.dyn, args.case)
        opts = _opts(args)
        plan = plan_export(case, opts)
        write_plan(plan, args.out_dir)
        if args.dyn_only:
            return 0
        pf = (
            PowerFlow.from_report(args.pf)
            if args.pf
            else PowerFlow.from_case(plan.case)
        )
        res = build_model(plan, pf, opts)
        mo = write_model(res, args.out_dir)
    except UnsupportedError as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2
    except (CaseError, KeyError, ValueError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2
    for i in plan.issues:
        print(
            f"REPLACED {i.kind} {i.element!r}: {i.reason} -> {i.action}",
            file=sys.stderr,
        )
    for w in plan.warnings:
        print(f"warning: {w}", file=sys.stderr)
    print(f"{mo} ({len(res.model.components)} components, {len(res.signals)} signals)")
    return 0


def _engine(explicit: Path | None) -> Path:
    if explicit is not None:
        return explicit
    from gtopt_stability_checks._engine import find_engine  # pylint: disable=import-outside-toplevel

    found = find_engine()
    if found is None:
        raise CaseError("no gtopt_dyn (set GTOPT_STAB_BIN or --gtopt-stab)")
    return found


def run_main(argv: Sequence[str] | None = None) -> int:
    # pylint: disable=too-many-locals,too-many-branches,too-many-statements
    """``gtopt_stab_openipsl_run``."""
    from gtopt_stability_openipsl import _omc  # pylint: disable=import-outside-toplevel
    from gtopt_stability_openipsl._traj import compare_files  # pylint: disable=import-outside-toplevel

    ap = argparse.ArgumentParser(
        prog="gtopt_stab_openipsl_run",
        description="Export a case, run gtopt_dyn and OpenModelica, compare.",
    )
    _common(ap)
    ap.add_argument(
        "--gtopt-stab",
        type=Path,
        help="engine binary (default: GTOPT_STAB_BIN / build)",
    )
    ap.add_argument(
        "--replay-protections",
        action="store_true",
        help="run gtopt_dyn once with the protections, replay their switching log",
    )
    ap.add_argument("--openipsl", type=Path, default=DEFAULT_OPENIPSL)
    ap.add_argument("--backend", choices=("ompython", "mos"), default="ompython")
    ap.add_argument("--image", default=_omc.IMAGE)
    ap.add_argument(
        "--omc-csv",
        type=Path,
        help="an existing OpenModelica result (skip the simulation)",
    )
    ap.add_argument(
        "--dry-run", action="store_true", help="print the docker commands only"
    )
    ap.add_argument(
        "--tol",
        action="append",
        default=[],
        metavar="FAMILY=VALUE",
        help="tolerance of a signal family (voltage, bus_angle, rotor_angle, "
        "speed, power, control)",
    )
    ap.add_argument(
        "--guard", type=float, default=1e-3, help="[s] excluded around switching"
    )
    args = ap.parse_args(argv)
    out: Path = args.out_dir
    tol = {}
    for t in args.tol:
        k, _, v = t.partition("=")
        tol[k] = float(v)
    try:
        case = load_case(args.dyn, args.case)
        opts = _opts(args)
        engine = (
            _engine(args.gtopt_stab)
            if not args.dry_run
            else (args.gtopt_stab or Path("gtopt_dyn"))
        )
        out.mkdir(parents=True, exist_ok=True)
        if args.replay_protections:
            pdir = out / "protections"
            cmd = [
                str(engine),
                *[x for f in case.net_files for x in ("--case", str(f))],
                *[x for f in args.dyn for x in ("--dyn", str(f))],
                "--t-end",
                str(args.t_end),
                "--out",
                str(pdir / "traj.csv"),
                "--protection-out",
                str(pdir),
            ]
            pdir.mkdir(parents=True, exist_ok=True)
            if args.dry_run:
                print(shlex.join(cmd))
            else:
                subprocess.run(cmd, check=True)
            opts.replay_events = pdir / "events.csv"
        if args.dry_run and opts.replay_events and not opts.replay_events.is_file():
            print("(dry run: the export needs the switching log; stopping here)")
            return 0
        plan = plan_export(case, opts)
        net, dyn = write_plan(plan, out)
        gcmd = [
            str(engine),
            "--case",
            str(net),
            "--dyn",
            str(dyn),
            "--t-end",
            str(args.t_end),
            "--rtol",
            "1e-7",
            "--atol",
            "1e-9",
            "--h-max",
            "0.005",
            "--out",
            str(out / "gtopt.csv"),
            "--out-signals",
            "standard",
            "--report",
            str(out / "report.json"),
        ]
        if args.dry_run:
            print(shlex.join(gcmd))
            pf = PowerFlow.from_case(plan.case) if _has_op(plan.case) else None
            if pf is None:
                print(
                    "(dry run: no load flow yet; the model is exported after gtopt_dyn)"
                )
                return 0
        else:
            with (out / "gtopt.log").open("w", encoding="utf-8") as fh:
                subprocess.run(gcmd, check=True, stdout=fh, stderr=subprocess.STDOUT)
            pf = PowerFlow.from_report(out / "report.json")
        res = build_model(plan, pf, opts)
        mo = write_model(res, out)
        omc_csv = args.omc_csv
        if omc_csv is None:
            job = _omc.OmcJob(
                model_file=mo,
                model_name=res.model.name,
                work=out,
                openipsl=args.openipsl,
                stop_time=args.t_end,
                intervals=args.intervals or max(1, round(args.t_end / 0.005)),
                tolerance=args.tolerance,
                variables=[s.modelica for s in res.signals],
                image=args.image,
            )
            if args.dry_run:
                for c in _omc.run_mos(job, dry_run=True):
                    print(shlex.join(c))
                return 0
            if args.backend == "mos":
                _omc.run_mos(job)
            else:
                _omc.run_ompython(job)
            omc_csv = job.result_csv
        cmp = compare_files(
            out / "signals.json",
            out / "gtopt.csv",
            omc_csv,
            out,
            tol=tol,
            guard=args.guard,
        )
    except UnsupportedError as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2
    except (
        CaseError,
        ValueError,
        KeyError,
        subprocess.CalledProcessError,
        _omc.OmcError,
    ) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2
    print((out / "errors.md").read_text(encoding="utf-8"))
    return 0 if cmp.passed else 1


def _has_op(case: object) -> bool:
    try:
        PowerFlow.from_case(case)  # type: ignore[arg-type]
    except CaseError:
        return False
    return True


if __name__ == "__main__":
    raise SystemExit(export_main())
