"""ANDES reference: IEEE 14 + REGCA1 + REECA1 + REPCA1 at bus 2.

The REPCA1 (reference/ieee14_repca.dyr: plant Q control, P control,
line 2-3 measured at bus 2, regulated bus 2, Kp 1, Ki 2, Kpg 1, Kig 2,
no deadbands, no droop) steps its P reference (ANDES Alter on the
service Qline0, the Qref) by -0.05 p.u. at 1 s and its P reference
(Pline0, the Plant_pref) by +0.05 p.u. at 2 s, 4 s (no governors: the
P step accelerates the system, so the run stays short).  Writes t, the
line P and Q (filtered s4 / s1), Pext, Qext, the REECA1 Pref and Qref,
Pe and Qe of the REGCA1 (system base), |V2|.
With a third argument "b0" the measured line 2-3 has no charging
(b = 0 in both tools): ANDES computes the line current from r + jx only.
Usage: python run_andes_repca.py ieee14_repca.dyr OUT.csv [b0]
"""
import csv
import sys

import andes

andes.config_logger(stream_level=30)
ss = andes.load("ieee14.raw", addfile=sys.argv[1], setup=False,
                no_output=True, default_config=True)
dev = "REPCA1_1"
ss.add("Alter", {"t": 1.0, "model": "REPCA1", "dev": dev, "src": "Qline0",
                 "method": "+", "amount": -0.05})
ss.add("Alter", {"t": 2.0, "model": "REPCA1", "dev": dev, "src": "Pline0",
                 "method": "+", "amount": 0.05})
if len(sys.argv) > 3 and sys.argv[3] == "b0":
    for k, idx in enumerate(ss.Line.idx.v):
        if {ss.Line.bus1.v[k], ss.Line.bus2.v[k]} == {2, 3}:
            ss.Line.set("b", idx, 0.0, base="device")
ss.setup()
ss.PFlow.run()
ss.TDS.config.tf = 4.0
ss.TDS.config.tstep = 0.001
ss.TDS.config.no_tqdm = 1
ss.TDS.run()
ts = ss.dae.ts
cols = {
    "pline_f": ss.REPCA1.s4_y,
    "qline_f": ss.REPCA1.s1_y,
    "s2": ss.REPCA1.s2_y,
    "s5": ss.REPCA1.s5_y,
    "pext": ss.REPCA1.s6_y,
    "qext": ss.REPCA1.s3_y,
    "pref": ss.REECA1.Pref,
    "qref": ss.REECA1.Qref,
    "pe": ss.REGCA1.Pe,
    "qe": ss.REGCA1.Qe,
    "v2": ss.Bus.v,
}
with open(sys.argv[2], "w", newline="", encoding="utf-8") as fh:
    w = csv.writer(fh)
    w.writerow(["t", *cols])
    for i, t in enumerate(ts.t):
        row = [t]
        for name, v in cols.items():
            a = v.a[1] if name == "v2" else v.a[0]
            row.append((ts.x if v.v_code == "x" else ts.y)[i, a])
        w.writerow(row)
print("andes", andes.__version__)
print("Pline0", ss.REPCA1.Pline0.v, "Qline0", ss.REPCA1.Qline0.v,
      "line b", list(zip(ss.Line.idx.v, ss.Line.b.v)))
