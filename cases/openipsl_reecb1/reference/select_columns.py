"""Select the compared columns of OpenModelica's REECB1 results.

Usage: python3 select_columns.py WORK_DIR OUT_DIR
Reads WORK_DIR/<test>_res.csv (run_openmodelica.sh) and writes
OUT_DIR/openipsl_<test>.csv with short column names, 9 significant
digits: the 1 ms grid of the run from 1.95 to 2.60 s (the fault and
the recovery), every 5 ms elsewhere (6 s).
"""

import csv
import sys
from pathlib import Path

TESTS = (
    "REECB1CurrentLimitP",
    "REECB1CurrentLimitQ",
    "REECB1CurrentLimitCircle",
    "REECB1VoltageDipInjection",
    "REECB1VoltageDipTiqHold",
    "REECB1VoltageControl",
    "REECB1VoltageControlP",
    "REECB1VoltageQControl",
)
C = "wind.RenewableController."
G = "wind.RenewableGenerator."
COLUMNS = {
    "t": "time",
    "vt": "GEN1.v",
    "angle": "GEN1.angle",
    "vfault": "FAULT.v",
    "vload": "LOAD.v",
    "pgen": G + "Pgen",
    "qgen": G + "Qgen",
    "ip": G + "integrator1.y",
    "iq_neg": G + "integrator.y",  # OpenIPSL's REGCA1 state is -Iq
    "ipcmd": C + "Ipcmd",
    "iqcmd": C + "Iqcmd",
    "dip": C + "Voltage_dip",
    "vfilt": C + "Vt_filt1.y",
    "pe_filt": C + "simpleLag1.state",
    "tiq_state": C + "integrator2.y",
    "pord": C + "integrator3.y",
    "piv": C + "variableLimiter2.y",
    "piq": C + "limiter2.y",
    "iqinj": C + "limiter.y",
    "iqmax": C + "ccl.Iqmax",
    "ipmax": C + "ccl.Ipmax",
}


def main() -> None:
    work, out = Path(sys.argv[1]), Path(sys.argv[2])
    for test in TESTS:
        with open(work / f"{test}_res.csv", newline="", encoding="utf-8") as f:
            rows = csv.reader(f)
            header = next(rows)
            idx = [header.index(src) for src in COLUMNS.values()]
            with open(
                out / f"openipsl_{test}.csv", "w", newline="", encoding="utf-8"
            ) as g:
                w = csv.writer(g, lineterminator="\n")
                w.writerow(COLUMNS.keys())
                for k, r in enumerate(rows):
                    if not (1950 <= k <= 2600 or k % 5 == 0):
                        continue
                    w.writerow(
                        [
                            ("1" if r[i] == "true" else "0")
                            if r[i] in ("true", "false")
                            else f"{float(r[i]):.9g}"
                            for i in idx
                        ]
                    )


if __name__ == "__main__":
    main()
