"""Select the compared columns of OpenModelica's REPCA1 results.

Usage: python3 select_columns.py WORK_DIR OUT_DIR
Reads WORK_DIR/<test>_res.csv (run_openmodelica.sh) and writes
OUT_DIR/openipsl_<test>.csv with short column names, 9 significant
digits: the 1 ms grid of the run from 1.95 to 2.60 s (the fault and
the recovery), every 5 ms elsewhere (5 s).
"""

import csv
import sys
from pathlib import Path

TESTS = ("PVPlant", "PVPlantQ", "PVPlantQP", "PVPlantV", "PVPlantVD",
         "PVPlantVref1")
P = "pV.PlantController."
C = "pV.RenewableController."
G = "pV.RenewableGenerator."
COLUMNS = {
    "t": "time",
    "vt": "GEN1.v",
    "vfault": "FAULT.v",
    "pbranch": P + "pbranch",
    "qbranch": P + "qbranch",
    "vf": P + "simpleLag3.state",
    "qf": P + "simpleLag2.state",
    "s2": P + "pI_No_Windup_notVariable.integral.y",
    "qext": P + "Qext",
    "pf": P + "simpleLag.state",
    "s5": P + "KIG.y",
    "pg": P + "simpleLag1.state",
    "pref": P + "Pref",
    "ipcmd": C + "Ipcmd",
    "iqcmd": C + "Iqcmd",
    "pgen": G + "Pgen",
    "qgen": G + "Qgen",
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
                    w.writerow([f"{float(r[i]):.9g}" for i in idx])


if __name__ == "__main__":
    main()
