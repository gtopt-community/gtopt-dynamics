"""ANDES reference: IEEE 14 (GENROU only, constant Efd / Pm), every PQ
load an FLoad (P = P0 (V/V0)^ap f^bp, Q = Q0 (V/V0)^aq f^bq) with its
BusFreq (Tf = 1 ms lag, Tw washout), a 30 MW shunt switched on at bus 4
at 1.0 s.  Usage: run_andes_fload.py OUT.csv"""
import csv
import sys

import andes

AP, AQ, BP, BQ, TW = 1.3, 2.0, 1.5, 0.5, 0.02
andes.config_logger(stream_level=30)
ss = andes.load("ieee14.raw", addfile="ieee14_genrou.dyr", setup=False,
                no_output=True, default_config=True)
pq_bus = {}
for i, (idx, bus) in enumerate(zip(ss.PQ.idx.v, ss.PQ.bus.v)):
    pq_bus[idx] = bus
    ss.add("BusFreq", {"idx": f"BF_{i}", "bus": bus, "Tf": 0.001, "Tw": TW,
                       "fn": 60.0})
    ss.add("FLoad", {"pq": idx, "busf": f"BF_{i}", "kp": 100.0, "kq": 100.0,
                     "ap": AP, "aq": AQ, "bp": BP, "bq": BQ})
ss.add("Shunt", {"idx": "SH4", "bus": 4, "Sn": 100.0, "Vn": 69.0, "g": 0.3,
                 "b": 0.0, "u": 0})
ss.add("Toggle", {"model": "Shunt", "dev": "SH4", "t": 1.0})
ss.setup()
ss.PFlow.run()
ss.TDS.config.tf = 5.0
ss.TDS.config.tstep = 0.002
ss.TDS.config.no_tqdm = 1
ss.TDS.run()
ts = ss.dae.ts
cols = [("Bus.v", b, ss.Bus.v.a[k]) for k, b in enumerate(ss.Bus.idx.v)]
cols += [("BusFreq.f", ss.BusFreq.bus.v[k], ss.BusFreq.f.a[k])
         for k in range(len(ss.BusFreq.idx.v))]
gx = [("GENROU.omega", ss.GENROU.bus.v[k], ss.GENROU.omega.a[k])
      for k in range(len(ss.GENROU.idx.v))]
with open(sys.argv[1], "w", newline="", encoding="utf-8") as fh:
    w = csv.writer(fh)
    w.writerow(["t"] + [f"{n}.{b}" for n, b, _ in cols + gx])
    for i, t in enumerate(ts.t):
        w.writerow([f"{t:.6f}"]
                   + [f"{ts.y[i, a]:.8g}" for _, _, a in cols]
                   + [f"{ts.x[i, a]:.8g}" for _, _, a in gx])
print("f at bus 4 end:", ts.y[-1, ss.BusFreq.f.a[2]])
