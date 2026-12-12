"""Markdown tables (median and min over warm repetitions) from the logs."""

import json
import re
import statistics as st
import sys
from collections import defaultdict


class _Phases:
    """The phase timers of gtopt_stab's line
    "phases [s]: load L, build+init B, integrate I, write W" (the same
    timers as the --report JSON "phases"), as milliseconds: group(1..4) =
    load, init, run, write [ms]."""

    def __init__(self, values):
        self._ms = [f"{1e3 * float(v):.3f}" for v in values]

    def group(self, i):
        return self._ms[i - 1]

    def __getitem__(self, i):
        return self.group(i)


def phases_ms(body):
    m = re.search(
        r"phases \[s\]: load ([\d.]+), build\+init ([\d.]+), "
        r"integrate ([\d.]+), write ([\d.]+)",
        body,
    )
    return _Phases(m.groups()) if m else None


R = sys.argv[1]  # results dir
CASES = ["kundur", "ieee14a", "wecc179", "wecc240", "cenp8"]
NAMES = {
    "kundur": "Kundur dos áreas",
    "ieee14a": "IEEE 14",
    "wecc179": "WECC 179",
    "wecc240": "WECC 240",
    "cenp8": "SEN (CENp8)",
}
rows = defaultdict(list)  # (case, ev, label) -> list of dict


def add(case, ev, label, **kw):
    rows[(case, ev, label)].append(kw)


for line in open(f"{R}/gtopt_final.log"):
    if not line.startswith("RUN "):
        continue
    kv = dict(re.findall(r"(\w+)=(\S+)", line.split("::")[0]))
    body = line.split("::", 1)[1]
    m = phases_ms(body)
    s = re.search(
        r"steps (\d+) \(rejected (\d+)/(\d+)\), Newton (\d+), jac (\d+), LU (\d+)", body
    )
    u = re.search(r"unknowns (\d+)", body)
    if not m:
        continue
    lab = {"bdf": "gtopt BDF", "trap": "gtopt trapecio", "cheb": "gtopt Chebyshev"}[
        kv["solver"]
    ]
    lab += "" if kv["co"] == "1" else " (sin proyección)"
    add(
        kv["case"],
        kv["ev"],
        lab,
        load=float(m[1]),
        init=float(m[2]),
        run=float(m[3]),
        steps=int(s[1]),
        newton=int(s[4]),
        lu=int(s[6]),
        n=int(u[1]),
        ok=True,
    )

for line in open(f"{R}/andes_main.log"):
    if not line.startswith("RUN ") or "RESULT" not in line:
        continue
    kv = dict(re.findall(r"(\w+)=(\S+)", line.split("::")[0]))
    if kv["warm"] == "0":
        continue
    d = json.loads(line.split("RESULT ", 1)[1].split("|")[0])
    lab = {"trapezoid": "ANDES trapecio", "qndf": "ANDES qndf"}[d["method"]]
    lab += " + numba" if d["numba"] else ""
    add(
        kv["case"],
        kv["ev"],
        lab,
        load=d["load_ms"],
        init=d["pf_ms"] + d["init_ms"],
        run=d["run_ms"],
        steps=d["steps"],
        newton=None,
        lu=None,
        n=d["n_x"] + d["n_y"],
        ok=d["ok"] and abs(d["t_end"] - 10) < 1e-6,
    )

import glob

for path in sorted(glob.glob(f"{R}/psd_*.log")):
    for line in open(path):
        if "RESULT" not in line:
            continue
        kv = dict(re.findall(r"(\w+)=(\S+)", line.split("::")[0]))
        d = json.loads(line.split("RESULT ", 1)[1])
        if d.get("rep", 1) == 1:
            continue  # JIT
        lab = {"ida": "PSD IDA", "trap": "PSD trapecio", "rodas": "PSD Rodas5P"}[
            d["solver"]
        ]
        add(
            kv["case"],
            kv["ev"],
            lab,
            load=d.get("load_ms"),
            init=d.get("build_ms"),
            run=d.get("run_ms"),
            steps=d.get("steps"),
            newton=d.get("f_evals"),
            lu=d.get("factorizations"),
            n=d.get("n_states"),
            ok=d.get("status") == "SIMULATION_FINALIZED",
        )


def fmt(x, nd=1):
    if x is None:
        return "—"
    if x >= 100:
        return f"{x:,.0f}".replace(",", " ")
    return f"{x:.{nd}f}"


for case in CASES:
    for ev in ("fault", "flat"):
        keys = [k for k in rows if k[0] == case and k[1] == ev]
        if not keys:
            continue
        evname = (
            "falla trifásica franca 1.0–1.1 s" if ev == "fault" else "corrida plana"
        )
        print(f"\n#### {NAMES[case]}, {evname}, 10 s\n")
        print(
            "| Herramienta / integrador | incógnitas | pasos | Newton / f-evals | LU | "
            "simulación ms (mediana) | mín ms | µs/paso | ms por s simulado | init ms | carga ms |"
        )
        print("|---|---|---|---|---|---|---|---|---|---|---|")
        order = sorted(keys, key=lambda k: (not k[2].startswith("gtopt"), k[2]))
        for k in order:
            r = rows[k]
            good = [x for x in r if x["ok"]]
            if not good:
                print(f"| {k[2]} | {r[0]['n']} | falla | | | | | | | | |")
                continue
            run = [x["run"] for x in good]
            mn = min(run)
            x = good[0]
            print(
                f"| {k[2]} | {x['n']} | {x['steps']} | {fmt(x['newton'], 0)} | {fmt(x['lu'], 0)} | "
                f"{fmt(st.median(run))} | {fmt(mn)} | {fmt(1e3 * mn / max(1, x['steps']))} | "
                f"{fmt(mn / 10)} | {fmt(st.median([y['init'] for y in good]))} | "
                f"{fmt(st.median([y['load'] for y in good]))} |"
            )
