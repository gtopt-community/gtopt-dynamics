"""ANDES reference: IEEE 14 (GENROU only, constant Efd / Pm), a Motor5
(double-cage induction motor, PSAT) at bus 4, fault at bus 4.
Usage: run_andes_motor.py T_CLEAR OUT.csv (prints the motor's PF P, Q)"""

import csv
import sys

import andes

T_CLEAR = float(sys.argv[1])
MOTOR = {
    "idx": "M4",
    "bus": 4,
    "Sn": 30.0,
    "Vn": 69.0,
    "fn": 60.0,
    "rs": 0.01,
    "xs": 0.1,
    "rr1": 0.01,
    "xr1": 0.15,
    "rr2": 0.05,
    "xr2": 0.06,
    "xm": 3.0,
    "Hm": 0.5,
    "c1": 0.15,
    "c2": 0.075,
    "c3": 0.075,
}
andes.config_logger(stream_level=30)
ss = andes.load(
    "ieee14.raw",
    addfile="ieee14_genrou.dyr",
    setup=False,
    no_output=True,
    default_config=True,
    config_option=["Runtime.sparselib=spsolve"],
)
ss.add("Motor5", MOTOR)
ss.add("Fault", {"bus": 4, "tf": 1.0, "tc": T_CLEAR, "xf": 0.1, "rf": 0.0})
ss.setup()
ss.PFlow.run()
print("motor PF P Q slip", ss.Motor5.p.v[0], ss.Motor5.q.v[0], ss.Motor5.slip.v[0])
ss.TDS.config.tf = 4.0
ss.TDS.config.tstep = 0.002
ss.TDS.config.no_tqdm = 1
ss.TDS.run()
ts = ss.dae.ts
m = ss.Motor5
with open(sys.argv[2], "w", newline="", encoding="utf-8") as fh:
    w = csv.writer(fh)
    w.writerow(["t", "v4", "slip", "p", "q", "te", "w1"])
    for i, t in enumerate(ts.t):
        w.writerow(
            [
                f"{t:.6f}",
                f"{ts.y[i, ss.Bus.v.a[3]]:.9g}",
                f"{ts.x[i, m.slip.a[0]]:.9g}",
                f"{ts.y[i, m.p.a[0]]:.9g}",
                f"{ts.y[i, m.q.a[0]]:.9g}",
                f"{ts.y[i, m.te.a[0]]:.9g}",
                f"{ts.x[i, ss.GENROU.omega.a[0]]:.9g}",
            ]
        )
print("slip end", ts.x[-1, m.slip.a[0]], "v4 end", ts.y[-1, ss.Bus.v.a[3]])
