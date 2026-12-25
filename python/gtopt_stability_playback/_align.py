# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Timing alignment of a measured and a simulated trace.

Recordings carry their own clock (GPS-synchronised for PMUs, the
recorder's trigger for DFRs) and the simulation starts at t = 0, so the
two must be put on one axis before any error is computed.  MOD-026 /
MOD-027 practice aligns on the disturbance itself: the event onset
(first departure from the pre-disturbance value) or, for a playback, the
lag that best correlates the measured and simulated responses.  The lag
found is reported with the metrics, never silently applied.
"""

from __future__ import annotations

import numpy as np

from gtopt_stability_playback._series import FloatArray, uniform_grid


def onset_time(
    t: FloatArray,
    y: FloatArray,
    *,
    threshold: float,
    pre_window: float = 0.1,
) -> float:
    """First time |y - y_pre| > *threshold*, y_pre the mean of the first
    *pre_window* seconds; NaN when it never departs."""
    t = np.asarray(t, dtype=float)
    y = np.asarray(y, dtype=float)
    pre = y[t <= t[0] + pre_window]
    base = float(np.mean(pre)) if pre.size else float(y[0])
    idx = np.flatnonzero(np.abs(y - base) > threshold)
    return float(t[idx[0]]) if idx.size else float("nan")


def _overlap_correlation(a: FloatArray, b: FloatArray, k: int) -> float:
    """Pearson correlation of a[i] and b[i + k] over their overlap (a
    longer overlap must not win by its length); -1 when flat."""
    x, y = (a[: a.size - k], b[k:]) if k >= 0 else (a[-k:], b[: b.size + k])
    x = x - x.mean()
    y = y - y.mean()
    den = float(np.linalg.norm(x) * np.linalg.norm(y))
    return float(np.dot(x, y)) / den if den > 0.0 else -1.0


def _parabola_peak(corr: FloatArray, j: int) -> float:
    """Sub-sample offset of the peak of *corr* at index *j* (parabola
    through the three samples around it; 0 at the ends)."""
    if not 0 < j < corr.size - 1:
        return 0.0
    c0, c1, c2 = corr[j - 1], corr[j], corr[j + 1]
    den = c0 - 2.0 * c1 + c2
    return float(0.5 * (c0 - c2) / den) if den != 0.0 else 0.0


def estimate_lag(
    t_ref: FloatArray,
    y_ref: FloatArray,
    t_sig: FloatArray,
    y_sig: FloatArray,
    *,
    max_lag: float,
    dt: float | None = None,
) -> float:
    """The delay d of *sig* relative to *ref* (sig(t) ≈ ref(t - d)) within
    ±*max_lag*, by the correlation coefficient of the overlapping parts of
    the two traces on a common uniform grid, refined by a parabola through
    the correlation peak (sub-sample)."""
    t0 = max(float(t_ref[0]), float(t_sig[0]))
    t1 = min(float(t_ref[-1]), float(t_sig[-1]))
    if t1 <= t0:
        raise ValueError("the traces do not overlap")
    step = dt or float(min(np.median(np.diff(t_ref)), np.median(np.diff(t_sig))))
    grid = uniform_grid(t0, t1, step)
    a = np.interp(grid, t_ref, y_ref)
    b = np.interp(grid, t_sig, y_sig)
    if np.ptp(a) == 0.0 or np.ptp(b) == 0.0:
        return 0.0
    kmax = min(int(np.ceil(max_lag / step)), grid.size // 2)
    lags = np.arange(-kmax, kmax + 1)
    corr = np.array([_overlap_correlation(a, b, int(k)) for k in lags])
    j = int(np.argmax(corr))
    return (float(lags[j]) + _parabola_peak(corr, j)) * step
