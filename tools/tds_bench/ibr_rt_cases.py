"""Timing of the IBR ride-through validation cases (gtopt vs Dynawo).

Runs each bundled case with gtopt_dyn (BIN) and, for the Dynawo WECC
PV voltage-source examples, the same example with the Dynawo v1.8.0
release (DYNAWO: its dynawo.sh, run from the release root because the
example's .par names its LHVRT table relative to it; the outputs go
into the example's outputs/), and prints the wall times [s].  Usage:
  python ibr_rt_cases.py BIN WORK [DYNAWO]
Only timing: the trajectory comparisons are in each case's README
(cases/dynawo_weccpv_vsource/compare.py, openipsl_reecc1).
"""

import subprocess
import sys
import time
from pathlib import Path

CASES = Path(__file__).resolve().parents[2] / "cases"
RUNS = [  # (name, network, dyn, t_end [s], Dynawo example or None)
    (
        "weccpv_vs2_regcb",
        "dynawo_weccpv_vsource/dynawo_weccpv_vsource.json",
        "dynawo_weccpv_vsource/vs2_regcb.dyn.json",
        20.0,
        "WECCPVVoltageSource2",
    ),
    (
        "weccpv_vs4_regcc",
        "dynawo_weccpv_vsource/dynawo_weccpv_vsource.json",
        "dynawo_weccpv_vsource/vs4_regcc.dyn.json",
        20.0,
        "WECCPVVoltageSource4",
    ),
    (
        "reecc1_socmin",
        "openipsl_reecc1/openipsl_reecc1.json",
        "openipsl_reecc1/BESSPlantSOCmin.dyn.json",
        5.0,
        None,
    ),
    (
        "at_ibr_fig2_outside",
        "at_ibr_fig2/at_ibr_fig2.json",
        "at_ibr_fig2/outside.dyn.json",
        3.0,
        None,
    ),
    (
        "smib_scr_1.5",
        "smib_scr_regcc/scr_1.5.json",
        "smib_scr_regcc/regcc.dyn.json",
        3.0,
        None,
    ),
]


def timed(cmd: list[str], cwd: Path) -> float:
    t0 = time.perf_counter()
    subprocess.run(cmd, cwd=cwd, check=True, capture_output=True)
    return time.perf_counter() - t0


def main() -> None:
    binary, work = sys.argv[1], Path(sys.argv[2])
    dynawo = Path(sys.argv[3]) if len(sys.argv) > 3 else None
    work.mkdir(parents=True, exist_ok=True)
    print(f"{'case':24} {'gtopt [s]':>10} {'dynawo [s]':>11}")
    for name, net, dyn, t_end, example in RUNS:
        g = timed(
            [
                binary,
                "--case",
                net,
                "--dyn",
                dyn,
                "--t-end",
                str(t_end),
                "--out",
                str(work / f"{name}.csv"),
            ],
            CASES,
        )
        d = float("nan")
        if dynawo is not None and example is not None:
            jobs = f"examples/DynaSwing/WECC/PV/{example}/WECCPVVSource.jobs"
            d = timed([str(dynawo), "jobs", jobs], dynawo.parent)
        print(f"{name:24} {g:10.3f} {d:11.3f}")


if __name__ == "__main__":
    main()
