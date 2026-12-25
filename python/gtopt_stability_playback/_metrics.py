# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Comparison metrics of a measured and a simulated response.

Model validation against a recorded disturbance (NERC MOD-026-1 /
MOD-027-1, the NERC reliability guideline on power plant model
verification with PMUs, the WECC model validation guideline) judges the
simulated P, Q (and V, f) against the recording by

* the error over the record (max, mean, RMS), split into the
  pre-disturbance, transient and post-disturbance windows;
* an error band around the measured trace: |sim - meas| <= max(abs_tol,
  rel_tol · excursion), with the excursion the largest departure of the
  measurement from its pre-disturbance value; the share of samples inside
  the band (switching instants excluded) is the verdict;
* the peak (largest departure) and its time, the final value (steady
  state after the event) and the initial offset.

System frequency events add the nadir, RoCoF over a sliding window and
the quasi-steady-state frequency, with the definitions of the engine's
``frequency_metrics`` (include/gtopt_stability/frequency_metrics.hpp).
Every value carries its unit in the key.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from gtopt_stability_playback._series import FloatArray


@dataclass
class BandSpec:
    """Error band and windows of one comparison."""

    abs_tol: float = 0.02  #: absolute band [unit of the signal]
    rel_tol: float = 0.10  #: share of the measured excursion
    min_inside: float = 0.95  #: share of samples that must be inside
    t_event: float = 0.0  #: disturbance instant [s]
    transient: float = 5.0  #: transient window after t_event [s]
    final_window: float = 1.0  #: steady state: the last seconds [s]
    #: instants of switching (fault on / off) excluded from the band test
    exclude: list[float] = field(default_factory=list)
    exclude_halfwidth: float = 0.02  #: [s] around each excluded instant


def _stats(err: FloatArray) -> dict[str, float]:
    if err.size == 0:
        return {"max_abs": float("nan"), "mean_abs": float("nan"), "rms": float("nan")}
    a = np.abs(err)
    return {
        "max_abs": float(a.max()),
        "mean_abs": float(a.mean()),
        "rms": float(np.sqrt(np.mean(err * err))),
    }


def _peak(t: FloatArray, y: FloatArray, base: float) -> tuple[float, float]:
    """The largest departure from *base* (signed) and its time."""
    d = y - base
    k = int(np.argmax(np.abs(d)))
    return float(d[k]), float(t[k])


def _window_stats(t: FloatArray, err: FloatArray, spec: BandSpec) -> dict[str, float]:
    """Error statistics over the record and its three windows."""
    windows = {
        "all": np.ones(t.size, dtype=bool),
        "pre": t < spec.t_event,
        "transient": (t >= spec.t_event) & (t <= spec.t_event + spec.transient),
        "post": t > spec.t_event + spec.transient,
    }
    return {
        f"{key}_{stat}": v
        for key, mask in windows.items()
        for stat, v in _stats(err[mask]).items()
    }


def _band_share(t: FloatArray, err: FloatArray, tol: float, spec: BandSpec) -> float:
    """Share of the judged samples (switching instants excluded) with
    |err| <= tol."""
    judged = np.ones(t.size, dtype=bool)
    for te in spec.exclude:
        judged &= np.abs(t - te) > spec.exclude_halfwidth
    inside = np.abs(err[judged]) <= tol
    return float(inside.mean()) if inside.size else float("nan")


def compare_signal(
    name: str,
    t: FloatArray,
    meas: FloatArray,
    sim: FloatArray,
    spec: BandSpec,
) -> dict[str, float | str | bool]:
    """Metrics of *sim* against *meas* on the common samples *t*."""
    t = np.asarray(t, dtype=float)
    meas = np.asarray(meas, dtype=float)
    sim = np.asarray(sim, dtype=float)
    ok = np.isfinite(meas) & np.isfinite(sim)
    t, meas, sim = t[ok], meas[ok], sim[ok]
    if t.size == 0:
        raise ValueError(f"{name}: no common samples")
    err = sim - meas
    pre = t < spec.t_event
    base = (
        (float(meas[pre].mean()), float(sim[pre].mean()))
        if pre.any()
        else (float(meas[0]), float(sim[0]))
    )
    after = t >= spec.t_event
    pk_m, tpk_m = _peak(t[after], meas[after], base[0]) if after.any() else (0, 0)
    pk_s, tpk_s = _peak(t[after], sim[after], base[1]) if after.any() else (0, 0)
    excursion = abs(pk_m)
    tol = max(spec.abs_tol, spec.rel_tol * excursion)
    share = _band_share(t, err, tol, spec)
    out: dict[str, float | str | bool] = {"signal": name, "samples": int(t.size)}
    out.update(_window_stats(t, err, spec))
    out.update(
        {
            "initial_offset": base[1] - base[0],
            "excursion_meas": excursion,
            "peak_meas": pk_m,
            "peak_sim": pk_s,
            "peak_err": pk_s - pk_m,
            "peak_err_rel": (pk_s - pk_m) / excursion if excursion > 0 else 0.0,
            "t_peak_meas_s": tpk_m,
            "t_peak_sim_s": tpk_s,
            "t_peak_err_s": tpk_s - tpk_m,
            "final_err": float(np.mean(err[t >= t[-1] - spec.final_window])),
            "band": tol,
            "inside_share": share,
            "pass": bool(share >= spec.min_inside),
        }
    )
    return out


# ---- system frequency events ---------------------------------------------


def frequency_metrics(
    t: FloatArray,
    f_hz: FloatArray,
    *,
    t_event: float,
    rocof_window: float = 0.5,
    qss_window: float = 1.0,
) -> dict[str, float]:
    """Nadir / zenith with their times, the extreme RoCoF over a sliding
    *rocof_window* (direction of the larger excursion; window start >=
    t_event) and the mean of the last *qss_window* seconds, as the engine's
    ``frequency_metrics``."""
    t = np.asarray(t, dtype=float)
    f = np.asarray(f_hz, dtype=float)
    after = t >= t_event
    ta, fa = t[after], f[after]
    if ta.size == 0:
        raise ValueError("no samples after the event")
    f0 = float(np.interp(t_event, t, f))
    kn = int(np.argmin(fa))
    kz = int(np.argmax(fa))
    # sliding window slope (f(t) - f(t - W))/W for t - W >= t_event
    ok = ta - rocof_window >= t_event - 1e-12
    slope = (fa[ok] - np.interp(ta[ok] - rocof_window, t, f)) / rocof_window
    down = f0 - fa[kn] >= fa[kz] - f0
    if slope.size:
        kr = int(np.argmin(slope) if down else np.argmax(slope))
        rocof, t_rocof = float(slope[kr]), float(ta[ok][kr])
    else:
        rocof, t_rocof = float("nan"), float("nan")
    qss = f[t >= t[-1] - qss_window]
    return {
        "f0_hz": f0,
        "nadir_hz": float(fa[kn]),
        "t_nadir_s": float(ta[kn]),
        "zenith_hz": float(fa[kz]),
        "t_zenith_s": float(ta[kz]),
        "rocof_hz_s": rocof,
        "t_rocof_s": t_rocof,
        "f_qss_hz": float(qss.mean()),
    }


def compare_frequency(
    t: FloatArray,
    meas_hz: FloatArray,
    sim_hz: FloatArray,
    *,
    t_event: float,
    rocof_window: float = 0.5,
    qss_window: float = 1.0,
) -> dict[str, float]:
    """Frequency metrics of both traces and their differences (sim -
    meas), plus the trajectory errors after the event [mHz]."""
    m = frequency_metrics(
        t, meas_hz, t_event=t_event, rocof_window=rocof_window, qss_window=qss_window
    )
    s = frequency_metrics(
        t, sim_hz, t_event=t_event, rocof_window=rocof_window, qss_window=qss_window
    )
    out: dict[str, float] = {}
    for k, v in m.items():
        out[f"meas_{k}"] = v
        out[f"sim_{k}"] = s[k]
    out["nadir_err_mhz"] = 1e3 * (s["nadir_hz"] - m["nadir_hz"])
    # deviations from each trace's own f0: a recorder's pre-event offset
    # is not a model error
    out["nadir_dev_err_mhz"] = 1e3 * (
        (s["nadir_hz"] - s["f0_hz"]) - (m["nadir_hz"] - m["f0_hz"])
    )
    out["t_nadir_err_s"] = s["t_nadir_s"] - m["t_nadir_s"]
    out["rocof_err_hz_s"] = s["rocof_hz_s"] - m["rocof_hz_s"]
    out["qss_dev_err_mhz"] = 1e3 * (
        (s["f_qss_hz"] - s["f0_hz"]) - (m["f_qss_hz"] - m["f0_hz"])
    )
    after = np.asarray(t) >= t_event
    dev_m = np.asarray(meas_hz)[after] - m["f0_hz"]
    dev_s = np.asarray(sim_hz)[after] - s["f0_hz"]
    err = 1e3 * (dev_s - dev_m)
    out["traj_max_abs_mhz"] = float(np.max(np.abs(err)))
    out["traj_rms_mhz"] = float(np.sqrt(np.mean(err * err)))
    return out
