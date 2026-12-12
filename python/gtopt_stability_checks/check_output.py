# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""``gtopt_stability_check_output``: checks of a finished run.

Reads the ``--out`` trajectory (CSV), the ``--report`` JSON and the
``--protection-out`` directory (``frequency_metrics.csv``: nadir and
RoCoF computed by the engine, not here).  Physical checks always run;
grid-code criteria come from a profile of data/criteria.json
(``generic``: none; ``--profile cen``: NTSyCS 2026, each criterion with
its article).  Every value is reported with its unit.

Checks (``gtopt_shared.checks`` registry): ``finite``, ``report``,
``angle_separation``, ``settling``, ``frequency``, ``voltage`` (cheap);
``reference`` (costly: the trajectory against a reference CSV).
"""

from __future__ import annotations

import argparse
from collections.abc import Iterator, Sequence
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np
from gtopt_shared.checks import (
    CHEAP,
    COSTLY,
    CheckRegistry,
    CheckSpec,
    Finding,
    Severity,
)

from gtopt_stability_checks._common import (
    Report,
    finding,
    load_data,
    read_json,
    run_registry,
)
from gtopt_stability_checks._io import (
    Table,
    buses,
    frozen_from,
    longest_run,
    machines,
    read_csv,
    read_trajectory,
    read_trips,
    vmag,
)

TOOL = "gtopt_stability_check_output"


@dataclass
class OutputCtx:
    """A run's outputs and the criteria to judge them."""

    criteria: dict[str, Any]
    traj: Table | None = None
    report: dict[str, Any] | None = None
    metrics: Table | None = None
    metric_signals: list[str] = field(default_factory=list)
    #: Unit name -> trip time [s], from --protection-out events.csv.
    trips: dict[str, float] = field(default_factory=dict)
    reference: Table | None = None
    ref_tol: float = 1e-3
    f_base_hz: float = 50.0
    t_event_s: float = 0.0
    t_clear_s: float | None = None


def _crit(ctx: OutputCtx, key: str) -> dict[str, Any] | None:
    value: dict[str, Any] | None = ctx.criteria.get(key)
    return value


def _sev(c: dict[str, Any]) -> Severity:
    return Severity(c.get("severity", "WARNING"))


def _check_finite(ctx: OutputCtx) -> Iterator[Finding]:
    if ctx.traj is None:
        return
    bad = [n for n, v in ctx.traj.columns.items() if not np.all(np.isfinite(v))]
    if bad:
        yield finding(
            "finite",
            Severity.CRITICAL,
            f"{len(bad)} trajectory column(s) hold NaN / inf values: "
            f"{', '.join(bad[:5])}{' ...' if len(bad) > 5 else ''}",
        )


def _check_report(ctx: OutputCtx) -> Iterator[Finding]:
    rep = ctx.report
    if rep is None:
        return
    for lv in rep.get("limit_violations", []) or []:
        yield finding(
            "report",
            Severity.WARNING,
            f"{lv.get('model', '')} '{lv.get('device', '')}': beyond a limit at "
            f"{lv.get('count', 0)} accepted step(s), max overshoot "
            f"{100.0 * float(lv.get('max_overshoot', 0.0)):.3g} % of the limit",
        )
    tol = rep.get("load_flow_tolerance")
    if isinstance(tol, (int, float)) and tol > 1e-12:
        yield finding(
            "report",
            Severity.NOTE,
            f"load flow met only the fallback tolerance {tol:g} p.u. "
            f"(mismatch {rep.get('load_flow_mismatch')} p.u.)",
        )


def _out_of_service(
    traj: Table, trips: dict[str, float], machine: str
) -> tuple[int | None, str]:
    """First sample of *machine* out of service: a trip in events.csv,
    else frozen states after they had moved."""
    t = traj.get("t")
    if machine in trips:
        k = int(np.searchsorted(t, trips[machine]))
        if k < len(t):
            return k, "tripped, events.csv"
    return frozen_from(traj, machine), "states frozen"


def _check_angle_separation(ctx: OutputCtx) -> Iterator[Finding]:
    c = _crit(ctx, "angle_separation_max_deg")
    if ctx.traj is None or c is None:
        return
    names = machines(ctx.traj)
    t = ctx.traj.get("t")
    if not names:
        return
    deltas = np.vstack([ctx.traj.get(f"{m}.delta") for m in names])
    for i, m in enumerate(names):
        k0, why = _out_of_service(ctx.traj, ctx.trips, m)
        if k0 is not None:
            deltas[i, k0:] = np.nan
            yield finding(
                "angle_separation",
                Severity.INFO,
                f"machine '{m}' out of service from t = {t[k0]:.3f} s ({why}): "
                f"left out of the angle spread from then on",
            )
    if len(names) < 2:
        return
    live = np.sum(np.isfinite(deltas), axis=0) >= 2
    hi = np.max(np.where(np.isfinite(deltas), deltas, -np.inf), axis=0)
    lo = np.min(np.where(np.isfinite(deltas), deltas, np.inf), axis=0)
    spread = np.where(live, np.degrees(hi - lo), 0.0)
    k = int(np.argmax(spread))
    if spread[k] > c["value"]:
        yield finding(
            "angle_separation",
            _sev(c),
            f"rotor angle spread {spread[k]:.1f} deg at t = {t[k]:.3f} s exceeds "
            f"{c['value']:g} deg: loss of synchronism ({c['source']})",
        )


def _check_settling(ctx: OutputCtx) -> Iterator[Finding]:
    c = _crit(ctx, "settle_dw_max_pu")
    if ctx.traj is None or c is None:
        return
    t = ctx.traj.get("t")
    window = float(c.get("window_s", 1.0))
    tail = t >= t[-1] - window
    for m in machines(ctx.traj):
        dw = ctx.traj.get(f"{m}.dw")[tail]
        swing = float(np.max(dw) - np.min(dw))
        if swing > c["value"]:
            yield finding(
                "settling",
                _sev(c),
                f"machine '{m}': dw still moves {swing:.3g} p.u. "
                f"({1e3 * swing * ctx.f_base_hz:.3g} mHz) over the last {window:g} s "
                f"(> {c['value']:g} p.u.): not settled at t_end = {t[-1]:g} s",
            )


def _check_frequency(ctx: OutputCtx) -> Iterator[Finding]:
    fmin = _crit(ctx, "f_min_hz")
    rmax = _crit(ctx, "rocof_max_hz_s")
    if fmin is None and rmax is None:
        return
    if ctx.metrics is None:
        yield finding(
            "frequency",
            Severity.NOTE,
            "frequency criteria not checked: no frequency_metrics.csv "
            "(run gtopt_stab with --protection-out DIR)",
        )
        return
    nadir = ctx.metrics.get("nadir_hz")
    rocof = ctx.metrics.get("rocof_hz_s")
    for k, sig in enumerate(ctx.metric_signals):
        if fmin is not None and nadir[k] < fmin["value"]:
            yield finding(
                "frequency",
                _sev(fmin),
                f"{sig}: nadir {nadir[k]:.3f} Hz below {fmin['value']:.2f} Hz "
                f"({fmin['source']})",
            )
        if rmax is not None and abs(rocof[k]) > rmax["value"]:
            yield finding(
                "frequency",
                _sev(rmax),
                f"{sig}: RoCoF {rocof[k]:.3f} Hz/s beyond {rmax['value']:g} Hz/s "
                f"(engine window: gtopt_stab --rocof-window, criterion window "
                f"{rmax.get('window_s')} s; {rmax['source']})",
            )


def _voltage_min_after_clear(
    ctx: OutputCtx, t: np.ndarray, vm: dict[str, np.ndarray]
) -> Iterator[Finding]:
    c = _crit(ctx, "v_min_after_clear_pu")
    if c is None:
        return
    if ctx.t_clear_s is None:
        yield finding(
            "voltage",
            Severity.NOTE,
            f"{c['value']:g} p.u. after clearing not checked: give --t-clear S",
        )
        return
    after = t >= ctx.t_clear_s + float(c.get("after_clear_s", 0.0))
    for bus, v in vm.items():
        if np.any(after) and float(np.min(v[after])) < c["value"]:
            k = int(np.argmin(np.where(after, v, np.inf)))
            yield finding(
                "voltage",
                _sev(c),
                f"bus '{bus}': |V| = {v[k]:.3f} p.u. at t = {t[k]:.3f} s, below "
                f"{c['value']:g} p.u. {1e3 * float(c.get('after_clear_s', 0.0)):g} ms "
                f"after clearing at {ctx.t_clear_s:g} s ({c['source']})",
            )


def _voltage_low_duration(
    ctx: OutputCtx, t: np.ndarray, vm: dict[str, np.ndarray]
) -> Iterator[Finding]:
    c = _crit(ctx, "v_below_080_max_s")
    if c is None:
        return
    thr = float(c.get("threshold_pu", 0.8))
    for bus, v in vm.items():
        dur = longest_run(t, v < thr)
        if dur > c["value"]:
            yield finding(
                "voltage",
                _sev(c),
                f"bus '{bus}': |V| below {thr:g} p.u. for {dur:.3f} s "
                f"(> {c['value']:g} s; {c['source']})",
            )


def _voltage_settle(
    ctx: OutputCtx, t: np.ndarray, vm: dict[str, np.ndarray]
) -> Iterator[Finding]:
    c = _crit(ctx, "v_settle_band")
    if c is None:
        return
    t_in = ctx.t_event_s + float(c["within_s"])
    if t[-1] <= t_in:
        yield finding(
            "voltage",
            Severity.NOTE,
            f"voltage settling band not checked: the run ends at {t[-1]:g} s, "
            f"before t_event + {c['within_s']:g} s = {t_in:g} s",
        )
        return
    late = t >= t_in
    for bus, v in vm.items():
        dev = float(np.max(np.abs(v[late] - v[-1])))
        if dev > c["value"] * abs(v[-1]):
            yield finding(
                "voltage",
                _sev(c),
                f"bus '{bus}': |V| still {dev:.3f} p.u. from its final "
                f"{v[-1]:.3f} p.u. after {t_in:g} s (band +-{100 * c['value']:g} %; "
                f"{c['source']})",
            )


def _check_voltage(ctx: OutputCtx) -> Iterator[Finding]:
    if ctx.traj is None:
        return
    t = ctx.traj.get("t")
    vm = {b: vmag(ctx.traj, b) for b in buses(ctx.traj)}
    yield from _voltage_min_after_clear(ctx, t, vm)
    yield from _voltage_low_duration(ctx, t, vm)
    yield from _voltage_settle(ctx, t, vm)


def _check_reference(ctx: OutputCtx) -> Iterator[Finding]:
    if ctx.traj is None or ctx.reference is None:
        return
    t = ctx.traj.get("t")
    tr = ctx.reference.get("t")
    common = [n for n in ctx.reference.names() if n != "t" and n in ctx.traj.columns]
    if not common:
        yield finding(
            "reference",
            Severity.WARNING,
            "the reference shares no column with the trajectory",
        )
        return
    worst: list[tuple[float, str]] = []
    for n in common:
        err = float(
            np.max(np.abs(np.interp(tr, t, ctx.traj.get(n)) - ctx.reference.get(n)))
        )
        worst.append((err, n))
    worst.sort(reverse=True)
    if worst[0][0] > ctx.ref_tol:
        bad = [f"{n} {e:.3g}" for e, n in worst if e > ctx.ref_tol]
        yield finding(
            "reference",
            Severity.WARNING,
            f"{len(bad)} of {len(common)} column(s) beyond {ctx.ref_tol:g} "
            f"(column units, max abs error): {', '.join(bad[:5])}",
        )


def registry() -> CheckRegistry:
    """The output checks, in output order."""
    return CheckRegistry(
        [
            CheckSpec("finite", _check_finite, CHEAP, description="no NaN / inf"),
            CheckSpec(
                "report",
                _check_report,
                CHEAP,
                description="limit invariant and load-flow tolerance of --report",
            ),
            CheckSpec(
                "angle_separation",
                _check_angle_separation,
                CHEAP,
                description="rotor angle spread (synchronism)",
            ),
            CheckSpec(
                "settling",
                _check_settling,
                CHEAP,
                description="speed still moving at t_end",
            ),
            CheckSpec(
                "frequency",
                _check_frequency,
                CHEAP,
                description="nadir / RoCoF from frequency_metrics.csv",
            ),
            CheckSpec(
                "voltage",
                _check_voltage,
                CHEAP,
                description="post-fault voltage criteria",
            ),
            CheckSpec(
                "reference",
                _check_reference,
                COSTLY,
                description="trajectory vs a reference CSV",
            ),
        ]
    )


def load_criteria(profile: str, table: Path | None = None) -> dict[str, Any]:
    """The criteria of *profile* (from *table*, default the shipped one)."""
    data = read_json(table) if table is not None else load_data("criteria.json")
    profiles = data["profiles"]
    if profile not in profiles:
        raise SystemExit(f"{TOOL}: unknown profile {profile!r} ({', '.join(profiles)})")
    crit: dict[str, Any] = profiles[profile]["criteria"]
    return crit


def _parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(prog=TOOL, description=__doc__.split("\n", 1)[0])
    p.add_argument("--trajectory", type=Path, help="gtopt_stab --out CSV")
    p.add_argument("--report", type=Path, help="gtopt_stab --report JSON")
    p.add_argument(
        "--protection-out",
        type=Path,
        help="gtopt_stab --protection-out DIR (frequency_metrics.csv)",
    )
    p.add_argument(
        "--profile", default="generic", help="criteria profile (generic | cen)"
    )
    p.add_argument(
        "--criteria", type=Path, help="a criteria table replacing the shipped one"
    )
    p.add_argument("--f-base", type=float, default=50.0, help="nominal frequency [Hz]")
    p.add_argument("--t-event", type=float, default=0.0, help="contingency start [s]")
    p.add_argument("--t-clear", type=float, help="fault clearing time [s]")
    p.add_argument(
        "--reference", type=Path, help="reference trajectory CSV (costly check)"
    )
    p.add_argument(
        "--ref-tol",
        type=float,
        default=1e-3,
        help="max abs error vs --reference, in each column's unit",
    )
    p.add_argument("--check", action="append", dest="checks")
    p.add_argument("--costly", action="store_true")
    p.add_argument("--json", type=Path)
    p.add_argument("--no-color", action="store_true")
    return p


def run(argv: Sequence[str] | None = None) -> Report:
    """Parse *argv*, run the checks, return the report."""
    args = _parser().parse_args(argv)
    ctx = OutputCtx(
        criteria=load_criteria(args.profile, args.criteria),
        f_base_hz=args.f_base,
        t_event_s=args.t_event,
        t_clear_s=args.t_clear,
        ref_tol=args.ref_tol,
    )
    if args.trajectory is not None:
        ctx.traj = read_trajectory(args.trajectory)
    if args.report is not None:
        ctx.report = read_json(args.report)
    if args.protection_out is not None:
        path = args.protection_out / "frequency_metrics.csv"
        if path.is_file():
            ctx.metrics, texts = read_csv(path, ("signal",))
            ctx.metric_signals = texts["signal"]
        events = args.protection_out / "events.csv"
        if events.is_file():
            ctx.trips = read_trips(events)
    if args.reference is not None:
        ctx.reference = read_trajectory(args.reference)
    report = Report(
        tool=TOOL,
        context={
            "profile": args.profile,
            "f_base_hz": args.f_base,
            "t_event_s": args.t_event,
            "t_clear_s": args.t_clear,
        },
    )
    if ctx.traj is None and ctx.report is None and ctx.metrics is None:
        report.findings.append(
            finding(
                "input",
                Severity.CRITICAL,
                "nothing to check: give --trajectory, --report or --protection-out",
            )
        )
    return run_registry(report, registry(), ctx, args)


def main(argv: Sequence[str] | None = None) -> int:
    """Console entry point: 0 clean, 1 on a CRITICAL finding."""
    return run(argv).exit_code()


if __name__ == "__main__":
    raise SystemExit(main())
