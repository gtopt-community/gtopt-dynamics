"""Summaries (median / min over warm reps) of the gtopt, ANDES, PSD logs."""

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


def gtopt(path):
    rows = defaultdict(list)
    for line in open(path):
        if not line.startswith("RUN "):
            continue
        kv = dict(re.findall(r"(\w+)=(\S+)", line.split("::")[0]))
        body = line.split("::", 1)[1]
        m = phases_ms(body)
        s = re.search(
            r"steps (\d+) \(rejected (\d+)/(\d+)\), Newton (\d+), jac (\d+), LU (\d+)",
            body,
        )
        u = re.search(r"unknowns (\d+)", body)
        cpu = re.search(r"cpu_s ([\d.]+) ([\d.]+) maxrss_kb (\d+)", body)
        if not m:
            rows[
                (
                    kv["case"],
                    kv["ev"],
                    kv["solver"] + ("+proj" if kv.get("co", "1") == "1" else "-noproj"),
                )
            ].append({"fail": body[:200]})
            continue
        rows[
            (
                kv["case"],
                kv["ev"],
                kv["solver"] + ("+proj" if kv.get("co", "1") == "1" else "-noproj"),
            )
        ].append(
            dict(
                load=float(m[1]),
                init=float(m[2]),
                run=float(m[3]),
                write=float(m[4]),
                steps=int(s[1]),
                rej=int(s[2]) + int(s[3]),
                newton=int(s[4]),
                jac=int(s[5]),
                lu=int(s[6]),
                n=int(u[1]),
                cpu=float(cpu[1]) + float(cpu[2]) if cpu else None,
                rss=int(cpu[3]) if cpu else None,
                sysload=float(kv["load"]),
            )
        )
    return rows


def andes(path):
    rows = defaultdict(list)
    for line in open(path):
        if not line.startswith("RUN ") or "RESULT" not in line:
            continue
        kv = dict(re.findall(r"(\w+)=(\S+)", line.split("::")[0]))
        if kv["warm"] == "0":
            continue
        d = json.loads(line.split("RESULT ", 1)[1].split("|")[0])
        rows[
            (kv["case"], kv["ev"], f"{d['method']}{'+numba' if d['numba'] else ''}")
        ].append(
            dict(
                load=d["load_ms"],
                init=d["pf_ms"] + d["init_ms"],
                run=d["run_ms"],
                steps=d["steps"],
                ok=d["ok"],
                n=d["n_x"] + d["n_y"],
                sysload=float(kv["load"]),
            )
        )
    return rows


def show(rows):
    for k in sorted(rows):
        r = [x for x in rows[k] if "fail" not in x]
        if not r:
            print(k, "FAIL", rows[k][0])
            continue
        run = [x["run"] for x in r]
        init = [x["init"] for x in r]
        x = r[0]
        print(
            f"{k[0]:8s} {k[1]:5s} {k[2]:16s} n={x.get('n')} reps={len(r)} "
            f"run med {st.median(run):9.1f} min {min(run):9.1f} ms | init med {st.median(init):7.1f} | "
            f"steps {x.get('steps')} newton {x.get('newton')} lu {x.get('lu')} "
            f"us/step {1e3 * min(run) / max(1, x.get('steps') or 1):8.1f} | load {st.median([y['sysload'] for y in r]):.0f}"
        )


if __name__ == "__main__":
    kind, path = sys.argv[1:3]
    show({"gtopt": gtopt, "andes": andes}[kind](path))
