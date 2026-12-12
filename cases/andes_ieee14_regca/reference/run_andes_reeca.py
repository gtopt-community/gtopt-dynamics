"""ANDES reference: IEEE 14 + REGCA1 + REECA1 at bus 2, Pref step.

Pref0 of the REECA1 steps by +0.2 p.u. at 1 s (ANDES Alter on the
service Pref0); dPmax = 0.1 p.u./s limits the ramp.  Writes t, Pref,
pfilt (the rate-limited Pref), Pord, Ipcmd, Pe of the REGCA1 (system
base).  Usage: python run_andes_reeca.py ieee14_reeca.dyr OUT.csv
"""
import csv
import sys

import andes

andes.config_logger(stream_level=30)
ss = andes.load("ieee14.raw", addfile=sys.argv[1], setup=False,
                no_output=True, default_config=True)
ss.add("Alter", {"t": 1.0, "model": "REECA1", "dev": ss.REECA1.idx.v[0]
                 if ss.REECA1.n else 1, "src": "Pref0", "method": "+",
                 "amount": 0.2})
ss.setup()
ss.PFlow.run()
ss.TDS.config.tf = 5.0
ss.TDS.config.tstep = 0.001
ss.TDS.config.no_tqdm = 1
ss.TDS.run()
ts = ss.dae.ts
cols = {
    "pref": ss.REECA1.Pref,
    "pfilt": ss.REECA1.pfilt_y,
    "pord": ss.REECA1.s5_y,
    "ipcmd": ss.REGCA1.Ipcmd,
    "pe": ss.REGCA1.Pe,
}
with open(sys.argv[2], "w", newline="", encoding="utf-8") as fh:
    w = csv.writer(fh)
    w.writerow(["t", *cols])
    for i, t in enumerate(ts.t):
        row = [t]
        for v in cols.values():
            row.append((ts.x if v.v_code == "x" else ts.y)[i, v.a[0]])
        w.writerow(row)
print("andes", andes.__version__)
