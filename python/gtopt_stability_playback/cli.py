# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""``gtopt_stab_playback``: recordings in, validation metrics out.

Subcommands:

* ``comtrade`` -- a COMTRADE record (instantaneous waveforms) to the
  playback series (``t, vm, va, f``) of the boundary bus and the measured
  response (``t, vm, va, f, im, p, q``) by positive-sequence phasors;
* ``pmu`` -- an archived PMU CSV export to the same two files;
* ``compare`` -- measured vs simulated signals (a ``gtopt_dyn --out``
  trajectory): timing alignment, error bands, peak / timing / final
  errors, overlay plots;
* ``frequency`` -- a system frequency event: nadir, RoCoF, quasi-steady
  state and trajectory errors of the simulated frequency.

The playback file feeds a ``playback_array`` record of the dynamic
side-car (``"file": ..., "t_offset": 0``): its time axis is the
simulation's.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from collections.abc import Sequence
from pathlib import Path

import numpy as np

from gtopt_stability_playback._align import estimate_lag
from gtopt_stability_playback._comtrade import (
    PhasorChannels,
    phasor_series,
    read_comtrade,
)
from gtopt_stability_playback._metrics import (
    BandSpec,
    compare_frequency,
    compare_signal,
)
from gtopt_stability_playback._pmu import PmuColumns, read_pmu_csv
from gtopt_stability_playback._report import plot_overlay, write_metrics
from gtopt_stability_playback._series import (
    FloatArray,
    Series,
    read_table,
    resample,
    write_table,
)

#: Columns of the playback series file.
PLAYBACK_COLUMNS = ("vm", "va", "f")


def _write_pair(s: Series, args: argparse.Namespace) -> None:
    if args.t0 is not None or args.t1 is not None:
        s = s.window(
            -math.inf if args.t0 is None else args.t0,
            math.inf if args.t1 is None else args.t1,
        )
    if args.dt:
        s = resample(s, args.dt)
    play = [c for c in PLAYBACK_COLUMNS if c in s.columns]
    write_table(args.playback, s, play)
    write_table(args.measured, s)
    print(
        f"playback: {args.playback} ({', '.join(play)}; {s.t.size} samples, "
        f"{s.t[0]:.4f}..{s.t[-1]:.4f} s)"
    )
    print(f"measured: {args.measured} ({', '.join(s.columns)})")


def _cmd_comtrade(args: argparse.Namespace) -> int:
    rec = read_comtrade(args.cfg, args.dat)
    ch = PhasorChannels(
        va=args.va, vb=args.vb, vc=args.vc, ia=args.ia, ib=args.ib, ic=args.ic
    )
    s = phasor_series(
        rec,
        ch,
        v_base=args.v_base,
        s_base=args.s_base,
        smooth_cycles=args.smooth_cycles,
    )
    shift = rec.trigger_time - args.pre if args.pre is not None else 0.0
    print(
        f"COMTRADE {args.cfg.name}: rev {rec.rev_year}, {rec.f_nominal} Hz, "
        f"{len(rec.analog)} analog channels, trigger at {rec.trigger_time:.4f} s"
    )
    _write_pair(s.shifted(-shift), args)
    return 0


def _cmd_pmu(args: argparse.Namespace) -> int:
    cols = PmuColumns(
        time=args.time_col,
        vm=args.vm_col,
        va=args.va_col,
        f=args.f_col,
        im=args.im_col,
        ia=args.ia_col,
        p=args.p_col,
        q=args.q_col,
    )
    s = read_pmu_csv(
        args.csv,
        cols,
        v_base=args.v_base,
        i_base=args.i_base,
        s_base=args.s_base,
        phases=args.phases,
        time_format=args.time_format,
    )
    shift = (args.event_time - args.pre) if args.event_time is not None else 0.0
    _write_pair(s.shifted(-shift), args)
    return 0


def _parse_signal(spec: str) -> tuple[str, str, float]:
    """``meas=sim[*scale]`` -> (meas, sim, scale)."""
    if "=" not in spec:
        raise ValueError(f"--signal {spec!r}: meas=sim[*scale]")
    meas, sim = spec.split("=", 1)
    scale = 1.0
    if "*" in sim:
        sim, sc = sim.split("*", 1)
        scale = float(sc)
    return meas.strip(), sim.strip(), scale


def _spec(args: argparse.Namespace) -> BandSpec:
    return BandSpec(
        abs_tol=args.abs_tol,
        rel_tol=args.rel_tol,
        min_inside=args.min_inside,
        t_event=args.t_event,
        transient=args.transient,
        final_window=args.final_window,
        exclude=[float(x) for x in args.exclude.split(",")] if args.exclude else [],
        exclude_halfwidth=args.exclude_halfwidth,
    )


def _lag(
    meas: Series,
    sim: Series,
    mcol: str,
    scol: str,
    scale: float,
    args: argparse.Namespace,
) -> float:
    if args.align == "none":
        return 0.0
    return estimate_lag(
        meas.t, meas.get(mcol), sim.t, scale * sim.get(scol), max_lag=args.max_lag
    )


def _write_compare(
    rows: list[dict[str, float | str | bool]],
    traces: dict[str, tuple[FloatArray, FloatArray, float]],
    grid: FloatArray,
    spec: BandSpec,
    args: argparse.Namespace,
) -> list[Path]:
    files = write_metrics(rows, args.out_dir)
    if args.plot:
        p = plot_overlay(
            args.out_dir / "compare.png",
            grid,
            traces,
            title=args.title,
            t_event=spec.t_event,
        )
        if p is not None:
            files.append(p)
    return files


def _print_rows(rows: list[dict[str, float | str | bool]]) -> None:
    for r in rows:
        print(
            f"{r['signal']}: max |err| {r['all_max_abs']:.4g}, rms "
            f"{r['all_rms']:.4g}, peak err {r['peak_err']:+.4g} "
            f"({100 * float(r['peak_err_rel']):+.1f} %), t_peak err "
            f"{r['t_peak_err_s']:+.3f} s, inside band ±{r['band']:.3g}: "
            f"{100 * float(r['inside_share']):.1f} % -> "
            f"{'PASS' if r['pass'] else 'FAIL'}"
        )


def _cmd_compare(args: argparse.Namespace) -> int:
    meas = read_table(args.measured)
    sim = read_table(args.simulated)
    signals = [_parse_signal(s) for s in args.signal]
    spec = _spec(args)
    m0, s0, k0 = (
        signals[0]
        if args.align_signal is None
        else next(x for x in signals if x[0] == args.align_signal)
    )
    lag = _lag(meas, sim, m0, s0, k0, args)
    simc = sim.shifted(-lag)  # the simulation on the recording's clock
    grid = meas.t[(meas.t >= simc.t[0]) & (meas.t <= simc.t[-1])]
    rows = []
    traces = {}
    for mcol, scol, scale in signals:
        ys = scale * np.interp(grid, simc.t, simc.get(scol))
        ym = np.interp(grid, meas.t, meas.get(mcol))
        row = compare_signal(mcol, grid, ym, ys, spec)
        row["simulated"] = scol
        row["scale"] = scale
        row["lag_s"] = lag
        rows.append(row)
        traces[mcol] = (ym, ys, float(row["band"]))
    files = _write_compare(rows, traces, grid, spec, args)
    _print_rows(rows)
    print(f"lag {lag:+.4f} s; wrote {', '.join(str(f) for f in files)}")
    return 0 if all(r["pass"] for r in rows) else 1


def _cmd_frequency(args: argparse.Namespace) -> int:
    meas = read_table(args.measured)
    sim = read_table(args.simulated)
    ys = sim.get(args.sim_col)
    if args.sim_kind == "pu_dev":  # machine speed deviation Δω
        ys = args.f_nominal * (1.0 + ys)
    elif args.sim_kind == "pu":  # bus frequency in p.u.
        ys = args.f_nominal * ys
    simf = Series(sim.t + args.sim_shift, {"f": ys})
    lag = 0.0
    if args.align == "xcorr":
        lag = estimate_lag(
            meas.t, meas.get(args.meas_col), simf.t, simf.get("f"), max_lag=args.max_lag
        )
        simf = simf.shifted(-lag)
    grid = meas.t[(meas.t >= simf.t[0]) & (meas.t <= simf.t[-1])]
    ym = np.interp(grid, meas.t, meas.get(args.meas_col))
    yf = np.interp(grid, simf.t, simf.get("f"))
    row: dict[str, float | str] = {"signal": args.meas_col, "lag_s": lag}
    row.update(
        compare_frequency(
            grid,
            ym,
            yf,
            t_event=args.t_event,
            rocof_window=args.rocof_window,
            qss_window=args.qss_window,
        )
    )
    files = write_metrics([row], args.out_dir, stem="frequency_metrics")
    if args.plot:
        p = plot_overlay(
            args.out_dir / "frequency.png",
            grid,
            {"f": (ym, yf, args.band_mhz * 1e-3)},
            title=args.title,
            units={"f": "Hz"},
            t_event=args.t_event,
        )
        if p is not None:
            files.append(p)
    print(json.dumps(row, indent=1))
    print(f"wrote {', '.join(str(f) for f in files)}")
    return 0


def _add_window(p: argparse.ArgumentParser) -> None:
    p.add_argument("--t0", type=float, help="first time kept [s]")
    p.add_argument("--t1", type=float, help="last time kept [s]")
    p.add_argument("--dt", type=float, help="resample to this step [s]")
    p.add_argument(
        "--playback",
        type=Path,
        required=True,
        help="playback series file (.csv / .parquet)",
    )
    p.add_argument(
        "--measured",
        type=Path,
        required=True,
        help="measured response file (.csv / .parquet)",
    )


def _add_bands(p: argparse.ArgumentParser) -> None:
    p.add_argument("--t-event", type=float, default=0.0, help="[s]")
    p.add_argument("--transient", type=float, default=5.0, help="[s]")
    p.add_argument("--final-window", type=float, default=1.0, help="[s]")
    p.add_argument("--abs-tol", type=float, default=0.02)
    p.add_argument("--rel-tol", type=float, default=0.10)
    p.add_argument("--min-inside", type=float, default=0.95)
    p.add_argument("--exclude", help="switching instants, comma separated [s]")
    p.add_argument("--exclude-halfwidth", type=float, default=0.02, help="[s]")


def build_parser() -> argparse.ArgumentParser:
    """The argument parser of ``gtopt_stab_playback``."""
    ap = argparse.ArgumentParser(
        prog="gtopt_stab_playback",
        description=(__doc__ or "").split("\n\n", maxsplit=1)[0],
    )
    sub = ap.add_subparsers(dest="cmd", required=True)
    _add_comtrade(sub)
    _add_pmu(sub)
    _add_compare(sub)
    _add_frequency(sub)
    return ap


def _add_comtrade(sub: argparse._SubParsersAction[argparse.ArgumentParser]) -> None:
    c = sub.add_parser("comtrade", help="COMTRADE record -> playback + measured")
    c.add_argument("cfg", type=Path)
    c.add_argument("--dat", type=Path)
    for ph in ("va", "vb", "vc", "ia", "ib", "ic"):
        c.add_argument(f"--{ph}", required=ph == "va", help=f"channel id of {ph}")
    c.add_argument(
        "--v-base",
        type=float,
        default=1.0,
        help="phase-to-neutral voltage base (channel units)",
    )
    c.add_argument(
        "--s-base", type=float, default=1.0, help="power base in the units of V·I"
    )
    c.add_argument("--smooth-cycles", type=int, default=1)
    c.add_argument(
        "--pre", type=float, help="put the trigger at this simulation time [s]"
    )
    _add_window(c)
    c.set_defaults(func=_cmd_comtrade)


def _add_pmu(sub: argparse._SubParsersAction[argparse.ArgumentParser]) -> None:
    m = sub.add_parser("pmu", help="PMU CSV export -> playback + measured")
    m.add_argument("csv", type=Path)
    m.add_argument("--time-col", default="Timestamp")
    m.add_argument("--time-format", help="strptime format of the time column")
    for col in ("vm", "va", "f", "im", "ia", "p", "q"):
        m.add_argument(f"--{col}-col")
    m.add_argument("--v-base", type=float, default=1.0)
    m.add_argument("--i-base", type=float, default=1.0)
    m.add_argument("--s-base", type=float, default=1.0)
    m.add_argument("--phases", type=int, default=3)
    m.add_argument(
        "--event-time", type=float, help="event time on the file's clock (with --pre)"
    )
    m.add_argument(
        "--pre", type=float, default=1.0, help="simulation time of the event [s]"
    )
    _add_window(m)
    m.set_defaults(func=_cmd_pmu)


def _add_compare(sub: argparse._SubParsersAction[argparse.ArgumentParser]) -> None:
    k = sub.add_parser("compare", help="measured vs simulated (bands)")
    k.add_argument("--measured", type=Path, required=True)
    k.add_argument(
        "--simulated", type=Path, required=True, help="gtopt_dyn --out trajectory"
    )
    k.add_argument(
        "--signal",
        action="append",
        required=True,
        help="meas=sim[*scale], e.g. p=poi.p*-1",
    )
    k.add_argument("--align", choices=("none", "xcorr"), default="none")
    k.add_argument("--align-signal", help="measured column of the alignment")
    k.add_argument("--max-lag", type=float, default=0.1, help="[s]")
    _add_bands(k)
    k.add_argument("--out-dir", type=Path, required=True)
    k.add_argument("--plot", action="store_true")
    k.add_argument("--title", default="playback validation")
    k.set_defaults(func=_cmd_compare)


def _add_frequency(sub: argparse._SubParsersAction[argparse.ArgumentParser]) -> None:
    f = sub.add_parser("frequency", help="system frequency event metrics")
    f.add_argument("--measured", type=Path, required=True)
    f.add_argument("--meas-col", default="f")
    f.add_argument("--simulated", type=Path, required=True)
    f.add_argument("--sim-col", required=True)
    f.add_argument("--sim-kind", choices=("hz", "pu", "pu_dev"), default="hz")
    f.add_argument(
        "--sim-shift",
        type=float,
        default=0.0,
        help="added to the simulation's time [s]",
    )
    f.add_argument("--f-nominal", type=float, default=50.0)
    f.add_argument("--t-event", type=float, required=True)
    f.add_argument("--rocof-window", type=float, default=0.5)
    f.add_argument("--qss-window", type=float, default=1.0)
    f.add_argument("--align", choices=("none", "xcorr"), default="none")
    f.add_argument("--max-lag", type=float, default=1.0)
    f.add_argument("--band-mhz", type=float, default=20.0)
    f.add_argument("--out-dir", type=Path, required=True)
    f.add_argument("--plot", action="store_true")
    f.add_argument("--title", default="frequency event")
    f.set_defaults(func=_cmd_frequency)


def main(argv: Sequence[str] | None = None) -> int:
    """Console entry point."""
    args = build_parser().parse_args(argv)
    try:
        return int(args.func(args))
    except (KeyError, ValueError) as exc:
        print(f"gtopt_stab_playback: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
