"""Select the reference columns of an OpenModelica result of the OpenIPSL
PSS/E tests (run_openmodelica.sh) into <name>.csv.zst.

usage: python -I extract_reference.py WORK NAME [NAME ...]

Columns: t, |V GEN1|, machine δ [rad], Δω [p.u.], EFD, PMECH, P, Q,
XADIFD, then the PSS output VOTHSG when the test has a stabiliser.  Rows
every 5 ms (2000 intervals of 10 s; event instants appear twice).
"""

import csv
import io
import re
import subprocess
import sys
from pathlib import Path

MACHINE = re.compile(r'^"(gEN[A-Z]+|machine)\.delta"$')


def extract(work: Path, name: str, out_dir: Path) -> None:
    src = work / f"{name}_res.csv"
    with src.open(newline="") as f:
        rows = csv.reader(f)
        header = next(rows)
        raw = [h.strip('"') for h in header]
        mach = next(
            h.split(".")[0]
            for h in raw
            if re.fullmatch(r"gEN[A-Z]+\.delta", h)
            and not h.startswith("gENCLS.")
        ) if name != "GENCLS" else "gENCLS1"
        pss = next(
            (h.split(".")[0] for h in raw if h.endswith(".VOTHSG")
             and h.split(".")[0].lower().startswith(("ieeest", "pss", "stab"))),
            None,
        )
        want = [
            ("t", "time"),
            ("v_gen1", "GEN1.v"),
            ("delta", f"{mach}.delta"),
            ("dw", f"{mach}.w"),
            ("efd", f"{mach}.EFD"),
            ("pm", f"{mach}.PMECH"),
            ("p", f"{mach}.P"),
            ("q", f"{mach}.Q"),
            ("xadifd", f"{mach}.XADIFD"),
        ]
        if pss:
            want.append(("vs", f"{pss}.VOTHSG"))
        want = [(k, v) for k, v in want if v in raw]
        idx = [raw.index(v) for _, v in want]
        buf = io.StringIO()
        w = csv.writer(buf, lineterminator="\n")
        w.writerow([k for k, _ in want])
        for r in rows:
            w.writerow([f"{float(r[i]):.10g}" for i in idx])
    dst = out_dir / f"{name.lower()}.csv.zst"
    dst.write_bytes(
        subprocess.run(
            ["zstd", "-19", "-q", "-c"],
            input=buf.getvalue().encode(),
            check=True,
            capture_output=True,
        ).stdout
    )
    print(f"{dst.name}: {[k for k, _ in want]} ({dst.stat().st_size} B)")


def main() -> None:
    work = Path(sys.argv[1])
    out_dir = Path(__file__).resolve().parent
    for name in sys.argv[2:]:
        extract(work, name, out_dir)


if __name__ == "__main__":
    main()
