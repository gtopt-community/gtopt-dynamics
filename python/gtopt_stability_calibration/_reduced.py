# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Reduced-order system frequency model (Anderson & Mirheydar 1990 form).

The model of Quiroz, Gonzalez, Chavez and Segundo (2022), Fig. 1:

    df/dt  = f0 / (2 K) * (Pm - dP)            K [MW s], dP [MW]
    Pm     = 1 / (1 + Ta s) * G(s) * (-KD df)  KD [MW/Hz]
    G(s)   = (1 + Tc s) / (1 + Tb s + Td s^2)

with a step of ``dP`` at t = 0.  It is the frequency response of one
GENCLS (H = K / mbase) with a TGOV1 whose lead-lag and lag are G(s)
(t2 = Tc, t1 + t3 = Tb, t1 t3 = Td) and 1/R = KD f0 / mbase, so it
cross-checks the engine's one-bus case.  Linear: solved exactly by the
eigen-decomposition of its state matrix (states: df, the two of G, Pm).

Used by the tests (a fast ``Simulator``) and by the literature case
(the published parameters evaluated outside the engine).
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass, field

import numpy as np

from gtopt_stability_calibration._signals import Trace
from gtopt_stability_calibration._spec import EventSpec
from gtopt_stability_playback._series import FloatArray


@dataclass
class ReducedParams:
    """Parameters of the reduced-order model."""

    k_mws: float  #: kinetic energy [MW s]
    kd_mw_hz: float  #: governor + load gain [MW/Hz]
    tb_s: float
    tc_s: float
    td_s2: float
    ta_s: float = 0.0
    f0_hz: float = 50.0


def state_space(p: ReducedParams, h: float = 1e-3) -> tuple[FloatArray, FloatArray]:
    """``x' = A x + b dP`` with x = (df, x1, x2, Pm); df is x[0]."""
    a = p.f0_hz / (2.0 * p.k_mws)
    kd = p.kd_mw_hz
    # a lag much faster than the dynamics is algebraic (Ta = 0.0002 s of
    # the paper only stiffens the system)
    ta = p.ta_s if p.ta_s >= 5.0 * h else 0.0
    # G(s) = (1 + Tc s)/(1 + Tb s + Td s^2): x1' = x2,
    # Td x2' = u - x1 - Tb x2, y = x1 + Tc x2, u = -KD df.  With Td = 0:
    # a lead-lag, Tb x1' = u - x1, y = (Tc/Tb) u + (1 - Tc/Tb) x1.
    m = np.zeros((4, 4))
    b = np.zeros(4)
    if p.td_s2 > 0.0:
        m[1, 2] = 1.0
        m[2, 0] = -kd / p.td_s2
        m[2, 1] = -1.0 / p.td_s2
        m[2, 2] = -p.tb_s / p.td_s2
        y = np.array([0.0, 1.0, p.tc_s, 0.0])
    elif p.tb_s > 0.0:
        m[1, 0] = -kd / p.tb_s
        m[1, 1] = -1.0 / p.tb_s
        r = p.tc_s / p.tb_s
        y = np.array([-r * kd, 1.0 - r, 0.0, 0.0])
        m[2, 2] = -1.0  # unused state, kept stable
    else:
        y = np.array([-kd, 0.0, 0.0, 0.0])
        m[1, 1] = m[2, 2] = -1.0
    if ta > 0.0:
        m[3] += y / ta
        m[3, 3] -= 1.0 / ta
        m[0, 3] = a
    else:
        m[3, 3] = -1.0  # unused
        m[0] += a * y
    b[0] = -a
    return m, b


def response(
    p: ReducedParams, d_p_mw: float, t: FloatArray, h: float = 1e-3
) -> FloatArray:
    """Frequency deviation [Hz] at the times *t* (>= 0) after a step of
    ``d_p_mw`` (a loss of generation is positive) at t = 0: the exact
    step response ``x(t) = V diag((exp(lam t) - 1)/lam) V^-1 b dP``."""
    m, b = state_space(p, h)
    lam, v = np.linalg.eig(m)
    c = np.linalg.solve(v, b * d_p_mw)
    tq = np.asarray(t, dtype=float)
    lt = np.outer(tq, lam)
    with np.errstate(divide="ignore", invalid="ignore"):
        phi = np.where(np.abs(lam) > 1e-12, np.expm1(lt) / lam, tq[:, None])
    x = (phi * c) @ v.T
    out: FloatArray = np.real(x[:, 0])
    return out


@dataclass
class ReducedSimulator:
    """``Simulator`` on the reduced model: parameter names map to
    ``ReducedParams`` fields; a ``scale`` parameter multiplies the base
    value.  ``events`` gives each event's MW step and pre-event frequency."""

    base: ReducedParams
    events: dict[str, tuple[float, float]]  #: name -> (dP [MW], f_pre [Hz])
    mapping: dict[str, str]  #: parameter name -> ReducedParams field
    modes: dict[str, str] = field(default_factory=dict)  #: name -> scale/set
    dt: float = 0.02
    runs: int = 0

    def simulate(self, values: Mapping[str, float], ev: EventSpec) -> Trace:
        """The trace of *ev* at *values*."""
        self.runs += 1
        kw = dict(self.base.__dict__)
        for name, fld in self.mapping.items():
            if name in values:
                v = float(values[name])
                kw[fld] = kw[fld] * v if self.modes.get(name, "scale") == "scale" else v
        p = ReducedParams(**kw)
        d_p, f_pre = self.events[ev.name]
        lo, hi = ev.window_s
        tau = np.arange(lo, hi + 1e-9, self.dt)
        dev = np.where(tau < 0.0, 0.0, response(p, d_p, np.maximum(tau, 0.0)))
        return Trace(tau, f_pre + dev)
