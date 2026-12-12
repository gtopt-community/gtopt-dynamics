"""CEN accuracy: relative angle of two named machines vs the gtopt reference."""

import os
import sys

import numpy as np
import pandas as pd

A = os.path.join(
    os.environ.get("BENCH_DIR", os.path.expanduser("~/tmp/stab-bench")), "acc"
)
a, b = sys.argv[1], sys.argv[2]
grid = np.arange(0.0, 10.0 + 1e-9, 0.01)


def rel(tag):
    df = pd.read_csv(f"{A}/cenp8_{tag}.csv", usecols=["t", f"{a}.delta", f"{b}.delta"])
    y = df[f"{a}.delta"].to_numpy() - df[f"{b}.delta"].to_numpy()
    return np.interp(grid, df["t"].to_numpy(), y)


yr = rel("gtopt_ref")
print(f"cenp8: {a} - {b}; ref range [{yr.min():.4f}, {yr.max():.4f}] rad")
for tag in ("gtopt_bdf", "gtopt_trap", "gtopt_cheb"):
    print(f"  {tag:12s} max {np.abs(rel(tag) - yr).max():.2e} rad")
