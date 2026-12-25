"""Select the compared columns of OpenModelica's REECCU1 results.

Usage: python3 select_columns.py WORK_DIR OUT_DIR
Reads WORK_DIR/<test>_res.csv (run_openmodelica.sh) and writes
OUT_DIR/openipsl_<test>.csv with short column names, 9 significant
digits: every row (1 ms) up to 1 s (the SOC limit) and from 1.95 to
2.60 s (the fault), every 5 ms elsewhere (5 s).  `soc` is the limited
SOC (limiter1), `soc_raw` the integral of Pe/T (integrator1).
"""

import csv
import sys
from pathlib import Path

TESTS = ("BESSPlant", "BESSPlantSOCmin", "BESSPlantSOCminAsIs")
P = "bESS.PlantController."
C = "bESS.RenewableController."
G = "bESS.RenewableGenerator."
COLUMNS = {
    "t": "time",
    "vt": "GEN1.v",
    "vfault": "FAULT.v",
    "qext": P + "Qext",
    "pref": P + "Pref",
    "soc_raw": C + "integrator1.y",
    "soc": C + "limiter1.y",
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
                    if not (k <= 1000 or 1950 <= k <= 2600 or k % 5 == 0):
                        continue
                    w.writerow([f"{float(r[i]):.9g}" for i in idx])


if __name__ == "__main__":
    main()
