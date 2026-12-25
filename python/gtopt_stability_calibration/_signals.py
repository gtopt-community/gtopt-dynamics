# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Frequency records, centre-of-inertia frequency, residuals and metrics.

Both traces are compared as deviations from their own value at the
event (``compare_frequency``'s convention: an offset of the record's
pre-event frequency does not enter the fit) on a common grid of
``tau = t - t_event``.  The metrics are those of
``gtopt_stability_playback.frequency_metrics`` (= the engine's
``frequency_metrics``): nadir, its time, RoCoF over a sliding window,
quasi-steady-state mean.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import numpy as np
import pyarrow.csv as pacsv
import pyarrow.parquet as pq

from gtopt_stability_calibration._spec import EventSpec, Weights
from gtopt_stability_playback._metrics import frequency_metrics
from gtopt_stability_playback._series import (
    FloatArray,
    table_to_series,
    uniform_grid,
)


@dataclass
class Trace:
    """A frequency trace on the event's relative time ``tau`` [s]."""

    tau: FloatArray
    f_hz: FloatArray

    def deviation(self, tq: FloatArray) -> FloatArray:
        """f(tau) - f(0) at *tq* (linear interpolation; NaN outside)."""
        f0 = float(np.interp(0.0, self.tau, self.f_hz))
        out: FloatArray = (
            np.interp(tq, self.tau, self.f_hz, left=np.nan, right=np.nan) - f0
        )
        return out


def read_measured(ev: EventSpec) -> Trace:
    """The event's record on ``tau = t - t_event_record``."""
    path = Path(ev.measured)
    table = pq.read_table(path) if path.suffix == ".parquet" else pacsv.read_csv(path)
    s = table_to_series(table, ev.time_column)
    return Trace(s.t - ev.t_event_record, s.get(ev.f_column))


def coi_frequency(
    t: FloatArray,
    dw: dict[str, FloatArray],
    weights: dict[str, float],
    f_nominal: float,
) -> FloatArray:
    """Centre-of-inertia frequency [Hz] of machine speed deviations
    ``dw`` [p.u.] weighted by ``H * mbase`` [MW s]."""
    names = [n for n in weights if n in dw]
    if not names:
        raise ValueError("no machine speed signal for the centre of inertia")
    w = np.array([weights[n] for n in names], dtype=float)
    stack = np.vstack([np.asarray(dw[n], dtype=float) for n in names])
    if stack.shape[1] != np.asarray(t).size:
        raise ValueError("speed signals and time differ in length")
    out: FloatArray = f_nominal * (1.0 + (w @ stack) / w.sum())
    return out


@dataclass
class EventMetrics:
    """Deviation metrics of one trace after the event (units in names)."""

    nadir_dev_hz: float
    t_nadir_s: float
    rocof_hz_s: float
    qss_dev_hz: float

    def as_dict(self) -> dict[str, float]:
        """The metrics by name."""
        return {
            "nadir_dev_hz": self.nadir_dev_hz,
            "t_nadir_s": self.t_nadir_s,
            "rocof_hz_s": self.rocof_hz_s,
            "qss_dev_hz": self.qss_dev_hz,
        }


def smooth(t: FloatArray, y: FloatArray, width_s: float) -> FloatArray:
    """Centred moving average over *width_s* (non-uniform samples: the
    mean of the samples within +-width/2; the ends use what exists)."""
    if width_s <= 0.0 or t.size < 3:
        return np.asarray(y, dtype=float)
    c = np.concatenate([[0.0], np.cumsum(y)])
    lo = np.searchsorted(t, t - 0.5 * width_s, side="left")
    hi = np.searchsorted(t, t + 0.5 * width_s, side="right")
    out: FloatArray = (c[hi] - c[lo]) / (hi - lo)
    return out


def event_metrics(tr: Trace, w: Weights, t_end: float) -> EventMetrics:
    """Metrics of *tr* over ``0 <= tau <= t_end``."""
    keep = (tr.tau >= -1e-9) & (tr.tau <= t_end + 1e-9)
    tau, f = tr.tau[keep], smooth(tr.tau, tr.f_hz, w.feature_smooth_s)[keep]
    if tau.size < 3:
        raise ValueError("fewer than 3 samples after the event")
    m = frequency_metrics(tau, f, t_event=0.0, rocof_window=w.rocof_window_s)
    f0 = m["f0_hz"]
    a, b = w.qss_window_s
    q = (tau >= a) & (tau <= b)
    qss = float(np.mean(f[q])) if np.any(q) else float(f[-1])
    return EventMetrics(
        nadir_dev_hz=m["nadir_hz"] - f0,
        t_nadir_s=m["t_nadir_s"],
        rocof_hz_s=m["rocof_hz_s"],
        qss_dev_hz=qss - f0,
    )


def residuals(
    meas: Trace, sim: Trace, ev: EventSpec
) -> tuple[FloatArray, dict[str, float]]:
    """The weighted residual vector (sim - meas) / sigma of one event and
    the unweighted errors (units in the names)."""
    w = ev.weights
    lo, hi = ev.window_s
    parts: list[FloatArray] = []
    errs: dict[str, float] = {}
    if w.traj_sigma_hz is not None:
        grid = uniform_grid(lo, hi, w.traj_dt_s)
        dm = meas.deviation(grid)
        ds = sim.deviation(grid)
        ok = np.isfinite(dm)
        if np.any(~np.isfinite(ds[ok])):
            raise ValueError(f"event {ev.name}: simulation shorter than the window")
        e = ds[ok] - dm[ok]
        # each sample counts 1/sqrt(n) so the trajectory weighs as one
        # feature per traj_sigma whatever the grid step
        parts.append(e / (w.traj_sigma_hz * np.sqrt(e.size)))
        errs["traj_rms_mhz"] = 1e3 * float(np.sqrt(np.mean(e * e)))
        errs["traj_max_mhz"] = 1e3 * float(np.max(np.abs(e)))
    mm = event_metrics(meas, w, hi)
    ms = event_metrics(sim, w, hi)
    for key, sig in (
        ("nadir_dev_hz", w.nadir_sigma_hz),
        ("t_nadir_s", w.t_nadir_sigma_s),
        ("rocof_hz_s", w.rocof_sigma_hz_s),
        ("qss_dev_hz", w.qss_sigma_hz),
    ):
        d = getattr(ms, key) - getattr(mm, key)
        errs[f"err_{key}"] = d
        if sig is not None:
            parts.append(np.array([d / sig]))
    r = np.concatenate(parts) if parts else np.zeros(0)
    return r, errs
