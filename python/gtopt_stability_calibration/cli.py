# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""``gtopt_stab_calibrate``: fit dynamic parameters to recorded events.

Subcommands:

* ``run SPEC.json --out-dir DIR`` -- the whole calibration
  (identifiability, Levenberg-Marquardt, held-out validation); writes
  ``report.md``, ``calibration.json``, ``events.csv``,
  ``parameters.csv`` and ``calibrated.dyn.json``;
* ``evaluate SPEC.json --out-dir DIR [--values FILE.json]`` -- the
  events at the typical (or given) values only, no fit;
* ``metrics RECORD.csv --t-event S`` -- nadir, RoCoF and quasi-steady
  state of a measured record.
"""

from __future__ import annotations

import argparse
import json
import logging
import sys
from collections.abc import Sequence
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

from gtopt_stability_calibration._calibrate import calibrate, evaluate_event
from gtopt_stability_calibration._engine import EngineSimulator
from gtopt_stability_calibration._output import write_outputs
from gtopt_stability_calibration._signals import event_metrics, read_measured
from gtopt_stability_calibration._spec import EventSpec, Weights, load_spec


def _run(args: argparse.Namespace) -> int:
    spec = load_spec(Path(args.spec))
    if args.workers is not None:
        spec.options.workers = args.workers
    out = Path(args.out_dir)
    sim = EngineSimulator(spec, out / "runs")
    base = json.loads(Path(spec.base_dyn).read_text(encoding="utf-8"))
    if spec.options.workers > 1:
        with ThreadPoolExecutor(spec.options.workers) as pool:
            res = calibrate(spec, sim, mapper=pool.map, progress=print)
    else:
        res = calibrate(spec, sim, progress=print)
    paths = write_outputs(res, out, base)
    for k, p in paths.items():
        print(f"{k}: {p}")
    return 0


def _evaluate(args: argparse.Namespace) -> int:
    spec = load_spec(Path(args.spec))
    out = Path(args.out_dir)
    sim = EngineSimulator(spec, out / "runs")
    vals = {p.name: p.typical for p in spec.parameters}
    if args.values:
        vals.update(json.loads(Path(args.values).read_text(encoding="utf-8")))
    rows = []
    for ev in spec.events:
        _, r = evaluate_event(sim, read_measured(ev), ev, vals)
        rows.append(
            {
                "event": r.name,
                "measured": r.measured.as_dict(),
                "simulated": r.simulated.as_dict(),
                "errors": r.errors,
                "cost": r.cost,
            }
        )
    out.mkdir(parents=True, exist_ok=True)
    (out / "evaluate.json").write_text(
        json.dumps({"values": vals, "events": rows}, indent=1) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(rows, indent=1))
    return 0


def _metrics(args: argparse.Namespace) -> int:
    w = Weights(rocof_window_s=args.rocof_window, qss_window_s=tuple(args.qss))
    ev = EventSpec(
        name="record",
        measured=Path(args.record),
        time_column=args.time_column,
        f_column=args.f_column,
        t_event_record=args.t_event,
        window_s=(-1.0, args.t_end),
        weights=w,
    )
    m = event_metrics(read_measured(ev), w, args.t_end)
    print(json.dumps(m.as_dict(), indent=1))
    return 0


def main(argv: Sequence[str] | None = None) -> int:
    """Entry point."""
    ap = argparse.ArgumentParser(prog="gtopt_stab_calibrate", description=__doc__)
    ap.add_argument("-v", "--verbose", action="store_true")
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("run", help="identify, fit, validate, write")
    r.add_argument("spec")
    r.add_argument("--out-dir", required=True)
    r.add_argument("--workers", type=int, default=None)
    r.set_defaults(func=_run)
    e = sub.add_parser("evaluate", help="the events at given values, no fit")
    e.add_argument("spec")
    e.add_argument("--out-dir", required=True)
    e.add_argument("--values", default=None, help="JSON {name: value}")
    e.set_defaults(func=_evaluate)
    m = sub.add_parser("metrics", help="metrics of a measured record")
    m.add_argument("record")
    m.add_argument("--t-event", type=float, required=True)
    m.add_argument("--t-end", type=float, default=20.0)
    m.add_argument("--time-column", default="t")
    m.add_argument("--f-column", default="f_hz")
    m.add_argument("--rocof-window", type=float, default=0.5)
    m.add_argument("--qss", type=float, nargs=2, default=(15.0, 20.0))
    m.set_defaults(func=_metrics)
    args = ap.parse_args(argv)
    logging.basicConfig(level=logging.DEBUG if args.verbose else logging.INFO)
    return int(args.func(args))


if __name__ == "__main__":
    sys.exit(main())
