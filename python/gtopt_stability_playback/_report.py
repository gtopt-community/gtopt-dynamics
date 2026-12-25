# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Write comparison metrics (CSV through pyarrow, JSON through json) and
the overlay plots (matplotlib, optional: absent, the plots are skipped
with a message)."""

from __future__ import annotations

import json
import logging
from collections.abc import Mapping, Sequence
from pathlib import Path
from typing import Any

import numpy as np
import pyarrow as pa
import pyarrow.csv as pacsv

from gtopt_stability_playback._series import FloatArray

logger = logging.getLogger(__name__)


def write_metrics(
    rows: Sequence[Mapping[str, Any]], directory: Path, stem: str = "metrics"
) -> list[Path]:
    """``<stem>.json`` (the rows) and ``<stem>.csv`` (one row each, the
    union of the keys) in *directory*."""
    directory.mkdir(parents=True, exist_ok=True)
    js = directory / f"{stem}.json"
    js.write_text(
        json.dumps(list(rows), indent=2, allow_nan=True) + "\n", encoding="utf-8"
    )
    keys: list[str] = []
    for r in rows:
        keys.extend(k for k in r if k not in keys)
    table = pa.table({k: [r.get(k) for r in rows] for k in keys})
    csv = directory / f"{stem}.csv"
    pacsv.write_csv(table, csv)
    return [js, csv]


def plot_overlay(
    path: Path,
    t: FloatArray,
    traces: Mapping[str, tuple[FloatArray, FloatArray, float]],
    *,
    title: str,
    units: Mapping[str, str] | None = None,
    t_event: float | None = None,
) -> Path | None:
    """One panel per signal: measured, simulated and the error band
    (±band around the measurement); *traces* maps a signal to (meas, sim,
    band).  None when matplotlib is not installed."""
    try:
        # pylint: disable=import-outside-toplevel
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        logger.warning("matplotlib not installed: %s not written", path)
        return None
    n = len(traces)
    fig, axes = plt.subplots(
        n, 1, figsize=(8.0, 2.4 * n + 0.6), sharex=True, squeeze=False
    )
    for ax, (name, (meas, sim, band)) in zip(axes[:, 0], traces.items(), strict=True):
        m = np.asarray(meas, dtype=float)
        ax.fill_between(
            t, m - band, m + band, color="0.85", lw=0, label=f"band ±{band:.3g}"
        )
        ax.plot(t, m, color="k", lw=1.2, label="measured")
        ax.plot(t, sim, color="tab:red", lw=1.0, ls="--", label="simulated")
        if t_event is not None:
            ax.axvline(t_event, color="0.5", lw=0.6, ls=":")
        unit = (units or {}).get(name, "")
        ax.set_ylabel(f"{name} [{unit}]" if unit else name)
        ax.grid(True, lw=0.3)
    axes[0, 0].legend(loc="best", fontsize=8)
    axes[-1, 0].set_xlabel("t [s]")
    fig.suptitle(title)
    fig.tight_layout()
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, dpi=130)
    plt.close(fig)
    return path
