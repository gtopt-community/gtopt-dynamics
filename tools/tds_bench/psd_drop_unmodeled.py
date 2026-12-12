"""Write a PSD-only copy of a PSS/E v32 raw without the generator records
that have no .dyr entry (PowerSystems 5.12 raises KeyError on them when
another machine at the same bus has one).  In WECC 240 all six are out of
service (STAT = 0), so the network model does not change.

usage: python -I psd_drop_unmodeled.py RAW DYR OUT_RAW
"""

import sys

raw, dyr, out = sys.argv[1:4]
have = set()
with open(dyr, encoding="latin-1") as f:
    for line in f:
        t = line.replace(",", " ").split()
        if len(t) > 2 and t[0].isdigit():
            have.add((int(t[0]), t[2].strip("'")))
lines = open(raw, encoding="latin-1", newline="").read().split("\n")
keep, section = [], None
for line in lines:
    up = line.upper()
    if line.strip().startswith("0") and "BEGIN" in up:
        section = up.split("BEGIN")[1].strip()
    elif section and section.startswith("GENERATOR"):
        f = line.split(",")
        if len(f) > 15 and (int(f[0]), f[1].strip().strip("'").strip()) not in have:
            print(f"drop bus {f[0].strip()} id {f[1].strip()} stat {f[14].strip()}")
            continue
    keep.append(line)
open(out, "w", encoding="latin-1", newline="").write("\n".join(keep))
