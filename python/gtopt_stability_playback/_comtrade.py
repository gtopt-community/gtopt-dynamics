# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""COMTRADE (IEEE C37.111 1999 / 2013, ASCII / binary) recordings.

Parsing is the ``comtrade`` library's (python-comtrade, MIT): this module
never reads the ``.cfg`` / ``.dat`` text itself.  A disturbance recorder
stores instantaneous waveforms; the RMS simulator needs phasors, so the
three phases are turned into positive-sequence phasors by a one-cycle
sliding DFT on the nominal-frequency frame (the PMU convention of
C37.118: a phasor that rotates at the off-nominal frequency), then into
magnitude, angle, frequency (the angle's slope) and, with currents, P and
Q (S = 3·V1·conj(I1), phase-to-neutral RMS).
"""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path

import comtrade
import numpy as np

from gtopt_stability_playback._series import FloatArray, Series

#: The positive-sequence operator a = e^{j 2π/3}.
_A = np.exp(2j * np.pi / 3.0)


@dataclass
class Recording:
    """The analog channels of a COMTRADE record (primary values)."""

    t: FloatArray  #: [s] from the first sample
    analog: dict[str, FloatArray] = field(default_factory=dict)
    units: dict[str, str] = field(default_factory=dict)
    f_nominal: float = 50.0  #: line frequency of the .cfg [Hz]
    trigger_time: float = 0.0  #: [s] on ``t``
    rev_year: str = ""
    station: str = ""

    def channel(self, name: str) -> FloatArray:
        """Channel *name* (``KeyError`` naming the channels when absent)."""
        if name not in self.analog:
            raise KeyError(f"no channel {name!r} (have: {', '.join(self.analog)})")
        return self.analog[name]


def read_comtrade(
    cfg: Path,
    dat: Path | None = None,
    *,
    primary: bool = True,
    encoding: str = "utf-8",
) -> Recording:
    """Load *cfg* (+ *dat*, default the same stem) with python-comtrade;
    *primary*: the values in primary units (the channels' ratios), else as
    recorded; *encoding* of the text files (e.g. ``iso-8859-1``)."""
    rec = comtrade.Comtrade()
    rec.load(str(cfg), None if dat is None else str(dat), encoding=encoding)
    t = np.asarray(rec.time, dtype=float)
    values = rec.analog_primary if primary else rec.analog
    out = Recording(
        t=t - t[0],
        f_nominal=float(rec.frequency or 50.0),
        trigger_time=float(rec.trigger_time) - float(t[0]),
        rev_year=str(rec.rev_year),
        station=str(rec.station_name),
    )
    for k, name in enumerate(rec.analog_channel_ids):
        key = str(name).strip() or f"ch{k + 1}"
        while key in out.analog:  # duplicated ids stay apart
            key += "_"
        out.analog[key] = np.asarray(values[k], dtype=float)
        out.units[key] = str(rec.cfg.analog_channels[k].uu).strip()
    rec.close()
    return out


def sliding_phasor(
    t: FloatArray, x: FloatArray, f_nominal: float
) -> tuple[FloatArray, np.ndarray]:
    """One-cycle DFT phasors (RMS) of the waveform *x*, at the window
    centres: x = √2·|X|·cos(ω_n t + φ) gives X = |X|∠φ.  Needs a uniform
    sample rate of at least 8 samples per cycle."""
    dt = np.diff(t)
    # DAT time stamps are whole microseconds: 1 µs of jitter is uniform
    step = float(np.median(dt)) if dt.size else 0.0
    if dt.size == 0 or np.max(np.abs(dt - step)) > 0.01 * step + 1.01e-6:
        raise ValueError("the waveform must be uniformly sampled")
    t = t[0] + step * np.arange(t.size)
    n = round(1.0 / (f_nominal * step))
    if n < 8:
        raise ValueError(f"{n} samples per cycle (8 or more needed)")
    if x.size < n:
        raise ValueError("the recording is shorter than one cycle")
    w = 2.0 * np.pi * f_nominal
    prod = x * np.exp(-1j * w * t)
    csum = np.concatenate(([0.0], np.cumsum(prod)))
    window = csum[n:] - csum[:-n]
    phasor = (np.sqrt(2.0) / n) * window
    centre = t[n - 1 :] - 0.5 * (n - 1) * step
    return centre, phasor


def positive_sequence(
    a: np.ndarray, b: np.ndarray | None = None, c: np.ndarray | None = None
) -> np.ndarray:
    """(Xa + a·Xb + a²·Xc)/3; a single phase when *b* / *c* are absent."""
    if b is None or c is None:
        return a
    out: np.ndarray = (a + _A * b + _A * _A * c) / 3.0
    return out


def frequency_from_angle(
    t: FloatArray, phasor: np.ndarray, f_nominal: float, smooth: int = 1
) -> FloatArray:
    """f = f_n + dθ/dt / 2π of the phasor's unwrapped angle (central
    differences, then a moving average of *smooth* samples)."""
    theta = np.unwrap(np.angle(phasor))
    df = np.gradient(theta, t) / (2.0 * np.pi)
    if smooth > 1:
        kernel = np.ones(smooth) / smooth
        df = np.convolve(df, kernel, mode="same")
    out: FloatArray = f_nominal + df
    return out


@dataclass
class PhasorChannels:
    """Channel names of the three phases (b / c optional: one phase)."""

    va: str
    vb: str | None = None
    vc: str | None = None
    ia: str | None = None
    ib: str | None = None
    ic: str | None = None


def phasor_series(
    rec: Recording,
    ch: PhasorChannels,
    *,
    v_base: float = 1.0,
    s_base: float = 1.0,
    smooth_cycles: int = 1,
) -> Series:
    """Positive-sequence phasors of *rec* as a :class:`Series` on the
    window centres: ``vm`` (|V1| / v_base), ``va`` [deg], ``f`` [Hz], and
    with currents ``im`` [A primary], ``p``, ``q`` (3·V1·conj(I1) /
    s_base).  *v_base* is the phase-to-neutral base in the channel's units
    (e.g. kV_LL/√3), *s_base* the power base in the units of V·I (e.g. MVA
    with kV and kA)."""
    f_n = rec.f_nominal

    def ph(name: str | None) -> np.ndarray | None:
        if name is None:
            return None
        _, x = sliding_phasor(rec.t, rec.channel(name), f_n)
        return x

    tc, va = sliding_phasor(rec.t, rec.channel(ch.va), f_n)
    v1 = positive_sequence(va, ph(ch.vb), ph(ch.vc))
    n_cycle = round(1.0 / (f_n * float(np.median(np.diff(rec.t)))))
    cols: dict[str, FloatArray] = {
        "vm": np.abs(v1) / v_base,
        "va": np.rad2deg(np.unwrap(np.angle(v1))),
        "f": frequency_from_angle(tc, v1, f_n, smooth=smooth_cycles * n_cycle),
    }
    if ch.ia is not None:
        ia = ph(ch.ia)
        assert ia is not None
        i1 = positive_sequence(ia, ph(ch.ib), ph(ch.ic))
        nph = 3.0 if ch.ib is not None and ch.ic is not None else 1.0
        s = nph * v1 * np.conj(i1) / s_base
        cols["im"] = np.abs(i1)
        cols["p"] = s.real
        cols["q"] = s.imag
    return Series(tc, cols)
