"""ANDES 2.0 reference of the OpenIPSL wave 1 exciters / governor on the
PSD 3-bus case (ThreeBusMulti.raw): bus 101 is ANDES' slack (no dynamic
model: an infinite bus, as the GENCLS H = 0 of gtopt / PSS/E), GENROU at
bus 102 (PSD's ThreeBus_ESAC1A machine), constant-impedance load at 103;
line 101-102 trips at 1 s; 20 s.  ANDES is run as an external tool,
never linked.

The dyr records are written in ANDES' own field order (andes/io/
psse-dyr.yaml), which for ESST1A and ESAC1A is not the PSS/E CON order;
the parameters are the OpenIPSL test sets (cases/openipsl_psse), the
same numbers the andes_<model>.dyn.json cases of gtopt-dynamics hold.

usage: python -I run_andes_wave1.py ThreeBusMulti.raw OUT_DIR
writes OUT_DIR/andes_<model>.csv: t, v102, delta [rad], omega [p.u.],
efd, pm.
"""

import csv
import json
import sys
import tempfile
from pathlib import Path

import andes

RAW, OUT = Path(sys.argv[1]), Path(sys.argv[2])
ONLY = set(sys.argv[3:])  # optional model names; empty: all
CASES = Path(__file__).resolve().parents[2] / "openipsl_psse"
GENROU = ("102 'GENROU' 1 8.0 0.03 0.4 0.05 6.175 0.05 1.8 1.7 0.3 0.55 "
          "0.25 0.2 0.1 0.8 /")
GENROU_NOSAT = GENROU.replace("0.1 0.8 /", "0.0 1.0 /")


def rec(case, arr):
    return json.loads((CASES / f"{case}.dyn.json").read_text())[arr][0]


def line(model, values):
    return f"102 '{model}' 1 " + " ".join(f"{v:.10g}" for v in values) + " /"


def exciters():
    p = rec("esst1a", "esst1a_array")
    yield "esst1a", "ESST1A", line("ESST1A", [
        1, 1, p["tr"], p["vimax"], p["vimin"], p["tb"], p["tc"], p["tb1"],
        p["tc1"], p["vamax"], p["vamin"], p["ka"], p["ta"], p["ilr"],
        p["klr"], p["vrmax"], p["vrmin"], p["kf"], p["tf"], p["kc"]])
    # VRMAX = 2.115 of the OpenIPSL test is below VR0 of this machine:
    # the IEEEX1 test limits (±3.9) in both tools
    p = dict(rec("esdc1a", "esdc1a_array"), vrmax=3.9, vrmin=-3.9)
    yield "esdc1a", "ESDC1A", line("ESDC1A", [
        p["tr"], p["ka"], p["ta"], p["tb"], p["tc"], p["vrmax"], p["vrmin"],
        p["ke"], p["te"], p["kf"], p["tf1"], 0, p["e1"], p["se1"], p["e2"],
        p["se2"]])
    p = rec("ieeex1", "ieeex1_array")
    yield "ieeex1", "IEEEX1", line("IEEEX1", [
        p["tr"], p["ka"], p["ta"], p["tb"], p["tc"], p["vrmax"], p["vrmin"],
        p["ke"], p["te"], p["kf"], p["tf"], 0, p["e1"], p["se1"], p["e2"],
        p["se2"]])
    # VR0 of this machine is above the OpenIPSL VRMAX = 3: ±10 in both tools
    p = dict(rec("esac1a", "esac1a_array"), vrmax=10.0, vrmin=-10.0)
    yield "esac1a", "ESAC1A", line("ESAC1A", [
        p["tr"], p["tb"], p["tc"], p["vamax"], p["vamin"], p["ka"], p["ta"],
        p["vrmax"], p["vrmin"], p["te"], p["e1"], p["se1"], p["e2"],
        p["se2"], p["kc"], p["kd"], p["ke"], p["kf"], p["tf"]])
    p = rec("exac1", "exac1_array")
    yield "exac1", "EXAC1", line("EXAC1", [
        p["tr"], p["tb"], p["tc"], p["ka"], p["ta"], p["vrmax"], p["vrmin"],
        p["te"], p["kf"], p["tf"], p["kc"], p["kd"], p["ke"], p["e1"],
        p["se1"], p["e2"], p["se2"]])
    p = rec("exac2", "exac2_array")
    yield "exac2", "EXAC2", line("EXAC2", [
        p["tr"], p["tb"], p["tc"], p["ka"], p["ta"], p["vamax"], p["vamin"],
        p["kb"], p["vrmax"], p["vrmin"], p["te"], p["kl"], p["kh"], p["kf"],
        p["tf"], p["kc"], p["kd"], p["ke"], p["vlr"], p["e1"], p["se1"],
        p["e2"], p["se2"]])
    p = rec("ac8b", "esac8b_array")
    yield "esac8b", "AC8B", line("AC8B", [
        p["tr"], p["kpr"], p["kir"], p["kdr"], p["tdr"], 99.0, -99.0,
        p["vrmax"], p["vrmin"], p["vfemax"], p["vemin"], p["ta"], p["ka"],
        p["te"], p["kc"], p["kd"], p["ke"], p["e1"], p["se1"], p["e2"],
        p["se2"]])


def run(name, records):
    with tempfile.NamedTemporaryFile("w", suffix=".dyr", delete=False) as f:
        f.write("\n".join(records) + "\n")
        dyr = f.name
    ss = andes.load(str(RAW), addfile=dyr, setup=False, no_output=True,
                    default_config=True)
    line_idx = next(i for i, b1, b2 in zip(ss.Line.idx.v, ss.Line.bus1.v,
                                           ss.Line.bus2.v)
                    if {b1, b2} == {101, 102})
    # ANDES 2.0 limiter "allow_adjust" assigns into a float upper limit
    # (TypeError in do_adjust_upper, ESDC1A): never adjust the limits
    for mdl in ss.models.values():
        if "allow_adjust" in mdl.config.as_dict():
            mdl.config.allow_adjust = 0
    ss.add("Toggle", {"model": "Line", "dev": line_idx, "t": 1.0})
    ss.setup()
    ss.PFlow.run()
    ss.TDS.config.tf = 20.0
    ss.TDS.config.tstep = 0.005
    ss.TDS.config.no_tqdm = 1
    ss.TDS.init()
    # ss.TDS.initialized stays true after "Initialization FAILED": check
    # the equation residuals at t = 0 instead
    resid = max(abs(float(v)) for v in [*ss.dae.f, *ss.dae.g] if v == v)
    if not ss.TDS.initialized or resid > 1e-6 or any(
            v != v for v in [*ss.dae.f, *ss.dae.g]):
        raise RuntimeError(f"ANDES TDS initialisation failed ({resid:.3g})")
    ss.TDS.run()
    ts = ss.dae.ts
    bus = ss.Bus.idx.v.index(102)
    series = {"v102": ("y", ss.Bus.v.a[bus]),
              "delta": ("x", ss.GENROU.delta.a[0]),
              "omega": ("x", ss.GENROU.omega.a[0]),
              "efd": (ss.GENROU.vf.v_code, ss.GENROU.vf.a[0]),
              "pm": (ss.GENROU.tm.v_code, ss.GENROU.tm.a[0])}
    with (OUT / f"andes_{name}.csv").open("w", newline="",
                                           encoding="utf-8") as fh:
        w = csv.writer(fh)
        w.writerow(["t", *series])
        for i, t in enumerate(ts.t):
            w.writerow([f"{t:.6f}", *(f"{(ts.x if c == 'x' else ts.y)[i, a]:.10g}"
                                       for c, a in series.values())])
    print(name, "ok", len(ts.t), flush=True)


andes.config_logger(stream_level=30)
OUT.mkdir(parents=True, exist_ok=True)
failed = []
for name, _model, rec_line in exciters():
    if ONLY and name not in ONLY:
        continue
    try:
        run(name, [GENROU, rec_line])
    except Exception as exc:  # noqa: BLE001  (report, go on)
        failed.append(name)
        print(name, "FAILED", type(exc).__name__, exc, flush=True)
# GAST of the PSS/E GAST_TEST (ThreeBus_GAST.dyr): the OpenIPSL set has
# AT = 0.9 below PM0 = 1.0 here, which has no steady state
p = json.loads((Path(__file__).resolve().parent.parent / "gast.dyn.json")
               .read_text())["gast_array"][0]
if not ONLY or "gast" in ONLY:
    run("gast", [GENROU_NOSAT,
               line("ESAC1A", [0.01, 0.1, 0.0, 7.0, -7.0, 200.0, 0.05, 10.0,
                               -10.0, 1.333, 0, 0, 0, 0, 0.0, 0.0, 1.0, 0.02,
                               0.8]),
               line("GAST", [p["r"], p["t1"], p["t2"], p["t3"], p["at"],
                             p["kt"], p["vmax"], p["vmin"], p["dturb"]])])
print("andes", andes.__version__, "failed:", failed)
