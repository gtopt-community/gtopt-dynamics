"""GENROU initial rotor angle in ANDES 2.0 (no Q limits, as gtopt's LF).

usage: run_andes_init.py RAW DYR
"""

import sys

import andes
import numpy as np

andes.config_logger(stream_level=40)
ss = andes.load(
    sys.argv[1],
    addfile=sys.argv[2],
    setup=False,
    no_output=True,
    default_config=True,
    config_option=["PV.pv2pq=0"],
)
ss.setup()
ss.PFlow.run()
ss.TDS.init()
g = ss.GENROU
for i in range(g.n):
    b = ss.Bus.idx2uid(g.bus.v[i])
    d = np.degrees(g.delta.v[i])
    th = np.degrees(ss.Bus.a.v[b])
    print(
        f"GENROU bus {g.bus.v[i]}: delta {d:.4f} deg, theta_V {th:.4f} deg, "
        f"delta - theta_V {d - th:.4f} deg, V {ss.Bus.v.v[b]:.6f}"
    )
    for name in ("e1q", "e1d", "e2d", "e2q"):
        print(f"  {name} {getattr(g, name).v[i]:.6f}")
