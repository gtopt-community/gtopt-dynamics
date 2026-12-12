"""Accuracy: relative rotor angle d(ta) - d(tb) of two machines, every
trajectory vs the gtopt tight reference, on the 10 ms grid 0..10 s."""

import glob
import os
import re
import sys

import numpy as np
import pandas as pd

A = os.path.join(
    os.environ.get("BENCH_DIR", os.path.expanduser("~/tmp/stab-bench")), "acc"
)
PAIRS = {}  # case -> (bus_a, bus_b) machine buses chosen automatically


def gtopt_delta(path, buses=None):
    head = pd.read_csv(path, nrows=0).columns
    cols = [c for c in head if c.endswith(".delta") and re.match(r"g\d+_", c)]
    use = ["t"] + cols
    df = pd.read_csv(path, usecols=use)
    out = {}
    for c in cols:
        bus = int(re.match(r"g(\d+)_", c)[1])
        out.setdefault(bus, []).append(c)
    single = {b: v[0] for b, v in out.items() if len(v) == 1}
    return df, single


def andes_delta(path):
    df = pd.read_csv(path)
    out = {}
    for c in df.columns:
        m = re.match(r"delta_(\d+)_\d+", c)
        if m:
            out.setdefault(int(m[1]), []).append(c)
    return df, {b: v[0] for b, v in out.items() if len(v) == 1}


def psd_delta(path):
    df = pd.read_csv(path)
    out = {}
    for c in df.columns:
        m = re.match(r"delta_generator-(\d+)-", c)
        if m:
            out.setdefault(int(m[1]), []).append(c)
    return df, {b: v[0] for b, v in out.items() if len(v) == 1}


grid = np.arange(0.0, 10.0 + 1e-9, 0.01)
for case in sys.argv[1:]:
    ref, rmap = gtopt_delta(f"{A}/{case}_gtopt_ref.csv")
    files = sorted(glob.glob(f"{A}/{case}_*.csv"))
    loaded = {}
    for f in files:
        tag = os.path.basename(f)[len(case) + 1 : -4]
        if tag.startswith("gtopt"):
            loaded[tag] = gtopt_delta(f)
        elif tag.startswith("andes"):
            loaded[tag] = andes_delta(f)
        elif tag.startswith("psd"):
            loaded[tag] = psd_delta(f)
    common = set(rmap)
    for _, m in loaded.values():
        common &= set(m)
    a, b = min(common), max(common)

    def rel(df, m, a=a, b=b):
        y = df[m[a]].to_numpy() - df[m[b]].to_numpy()
        return np.interp(grid, df["t"].to_numpy(), y)

    yr = rel(ref, rmap)
    print(
        f"{case}: delta({a}) - delta({b}); ref swing range "
        f"[{yr.min():.4f}, {yr.max():.4f}] rad"
    )
    ys = {}
    for tag, (df, m) in loaded.items():
        y = rel(df, m)
        ys[tag] = y
        e = np.abs(y - yr)
        ex = np.abs((y - y[0]) - (yr - yr[0]))  # excursion: t = 0 offset removed
        print(
            f"  {tag:16s} max {e.max():.2e} rad  mean {e.mean():.2e}  "
            f"t0 offset {y[0] - yr[0]:+.2e}  excursion max {ex.max():.2e}"
        )
    if "andes_trap" in ys and "psd_rodas" in ys:
        a_, p_ = ys["andes_trap"], ys["psd_rodas"]
        ex = np.abs((a_ - a_[0]) - (p_ - p_[0]))
        print(f"  ANDES trap vs PSD Rodas5P excursion max {ex.max():.2e}")
