"""ANDES reference run: IEEE 14 (GENROU, no controllers) + REGCA1 at bus 2."""
import csv
import sys

import andes

XF = float(sys.argv[1]) if len(sys.argv) > 1 else 0.05
andes.config_logger(stream_level=30)
ss = andes.load("ieee14.raw", addfile=sys.argv[2] if len(sys.argv) > 2 else "ieee14_regca.dyr", setup=False,
                no_output=True, default_config=True)
ss.add("Fault", {"bus": 2, "tf": 1.0, "tc": 1.15, "xf": XF, "rf": 0.0})
ss.setup()
ss.PFlow.run()
ss.TDS.config.tf = 3.0
ss.TDS.config.tstep = 0.001
ss.TDS.config.no_tqdm = 1
ss.TDS.run()
print("REGCA1 vars:", ss.REGCA1.states.keys(), list(ss.REGCA1.algebs.keys())[:30])
ts = ss.dae.ts
names_x = ss.dae.x_name
names_y = ss.dae.y_name
want = {}
for mdl, var in (("REGCA1", "S0_y"), ("REGCA1", "S1_y"), ("REGCA1", "S2_y"),
                 ("REGCA1", "Ipout"), ("REGCA1", "Iqout_x"), ("REGCA1", "Pe"),
                 ("REGCA1", "Qe"), ("REGCA1", "LVPL_y"), ("REGCA1", "LVG_y"),
                 ("REGCA1", "Ipcmd"),
                 ("REGCA1", "Iqcmd"), ("GENROU", "delta"), ("GENROU", "omega")):
    v = getattr(getattr(ss, mdl), var)
    idx = v.a
    for k, a in enumerate(idx):
        want[f"{mdl}.{var}.{k}"] = (v.v_code, a)
bus_v = ss.Bus.v.a
with open(sys.argv[3] if len(sys.argv) > 3 else f"andes_xf{XF}.csv", "w", newline="", encoding="utf-8") as fh:
    w = csv.writer(fh)
    cols = list(want) + [f"Bus.v.{b}" for b in ss.Bus.idx.v]
    w.writerow(["t"] + cols)
    for i, t in enumerate(ts.t):
        row = [t]
        for c in want:
            code, a = want[c]
            row.append((ts.x if code == "x" else ts.y)[i, a])
        row += [ts.y[i, a] for a in bus_v]
        w.writerow(row)
print("Vbus2 min", min(ts.y[:, ss.Bus.v.a[1]]))
