#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Print the REECB1 PI windup figures of the OpenModelica results.

Usage: windup_check.py <WORK>, where <WORK> holds the REECB1*_res.csv files
of run_openmodelica.sh.  For each voltage-control test: the peak of the PIV
and PIQ integrator states (no limit applies to them), the PIV output (its
limiter), Iqcmd at 2.2 s (0.05 s after the clearing) and the peak of the
filtered terminal voltage.
"""

import csv
import sys
from pathlib import Path

PREFIX = "wind.RenewableController."
TESTS = ("REECB1VoltageControl", "REECB1VoltageControlP", "REECB1VoltageQControl")


def main() -> None:
    work = Path(sys.argv[1])
    for test in TESTS:
        with (work / f"{test}_res.csv").open(newline="", encoding="utf-8") as f:
            rows = list(csv.DictReader(f))

        def col(name: str, data: list[dict[str, str]] = rows) -> list[float]:
            return [float(r[name]) for r in data]

        t = col("time")
        x_piv = col(PREFIX + "integrator1.y")
        x_piq = col(PREFIX + "integrator.y")
        piv = col(PREFIX + "variableLimiter2.y")
        vf = col(PREFIX + "Vt_filt1.y")
        iq = col(PREFIX + "variableLimiter.y")
        k = max(range(len(t)), key=lambda i: x_piv[i])
        j = min(range(len(t)), key=lambda i: abs(t[i] - 2.2))
        v = max(range(len(t)), key=lambda i: vf[i])
        print(
            f"{test}: PIV state max {x_piv[k]:.3f} p.u. at {t[k]:.3f} s "
            f"(PIV output max {max(piv):.3f} p.u.), PIQ state "
            f"[{min(x_piq):.3f}, {max(x_piq):.3f}] p.u., Iqcmd at 2.2 s "
            f"{iq[j]:.3f} p.u., filtered Vt max {vf[v]:.3f} p.u. at {t[v]:.3f} s"
        )


if __name__ == "__main__":
    main()
