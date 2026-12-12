"""ANDES timing harness: phases load / PF+init / TDS.run separately.

usage: [ANDES_PV2PQ=0|1] andes_bench.py RAW DYR FAULT_BUS(0=flat) METHOD TSTEP NUMBA TF [CSV]
prints one JSON line with the phase times (ms) and counters.
"""

import json
import os
import sys
import time

t_imp = time.perf_counter()
import andes

import_ms = (time.perf_counter() - t_imp) * 1e3
raw, dyr, bus, method, tstep, numba, tf = sys.argv[1:8]
csv = sys.argv[8] if len(sys.argv) > 8 else ""
andes.config_logger(stream_level=40)
# PV Q limits: match the gtopt-dynamics load flow of the comparison.  Its
# default keeps the raw's dispatch (no Q limits): ANDES_PV2PQ=0.  Set 1
# only when gtopt runs with Q limits (--lf-q-limits 1); otherwise a unit
# clamped at Qmin in ANDES looks like an initialisation difference
# (cases/psid_wecc240/README.md, 3731 'NH').
pv2pq = int(os.environ.get("ANDES_PV2PQ", "0"))
opts = [
    f"Runtime.numba={numba}",
    f"TDS.method={method}",
    f"TDS.tf={tf}",
    "TDS.no_tqdm=1",
    f"PV.pv2pq={pv2pq}",
]
if method in ("trapezoid", "backeuler"):
    opts += [f"TDS.tstep={tstep}", "TDS.fixt=1", "TDS.shrinkt=1"]
else:  # variable step: tstep is the initial step
    opts += [f"TDS.tstep={tstep}", "TDS.fixt=0", "TDS.reltol=1e-4", "TDS.abstol=1e-6"]
t0 = time.perf_counter()
ss = andes.load(
    raw,
    addfile=dyr,
    setup=False,
    no_output=True,
    default_config=True,
    config_option=opts,
)
if int(bus):
    ss.add("Fault", {"bus": int(bus), "tf": 1.0, "tc": 1.1, "rf": 0.0, "xf": 1e-4})
ss.setup()
load_ms = (time.perf_counter() - t0) * 1e3
t1 = time.perf_counter()
ss.PFlow.run()
pf_ms = (time.perf_counter() - t1) * 1e3
t2 = time.perf_counter()
ss.TDS.init()
init_ms = (time.perf_counter() - t2) * 1e3
t3 = time.perf_counter()
ok = ss.TDS.run()
run_ms = (time.perf_counter() - t3) * 1e3
nsteps = len(ss.dae.ts.t) if ss.dae.ts.t is not None else -1
res = {
    "tool": "andes",
    "version": andes.__version__,
    "raw": raw,
    "bus": int(bus),
    "method": method,
    "tstep": float(tstep),
    "numba": int(numba),
    "tf": float(tf),
    "ok": bool(ok),
    "import_ms": import_ms,
    "load_ms": load_ms,
    "pf_ms": pf_ms,
    "init_ms": init_ms,
    "run_ms": run_ms,
    "steps": nsteps,
    "n_x": int(ss.dae.n),
    "n_y": int(ss.dae.m),
    "t_end": float(ss.dae.t),
    "buses": int(ss.Bus.n),
    "sparselib": ss.runtime.sparselib,
    "pv2pq": pv2pq,
}
print("RESULT " + json.dumps(res), flush=True)
if csv:
    import numpy as np

    ss.dae.ts.unpack()
    t = np.asarray(ss.dae.ts.t)
    gen = ss.GENROU
    cols = {"t": t}
    for i in range(gen.n):
        cols[f"delta_{gen.bus.v[i]}_{i}"] = ss.dae.ts.x[:, gen.delta.a[i]]
        cols[f"omega_{gen.bus.v[i]}_{i}"] = ss.dae.ts.x[:, gen.omega.a[i]]
    vb = ss.Bus.v.a
    for i in range(ss.Bus.n):
        cols[f"v_{ss.Bus.idx.v[i]}"] = ss.dae.ts.y[:, vb[i]]
    import pandas as pd

    pd.DataFrame(cols).to_csv(csv, index=False)
