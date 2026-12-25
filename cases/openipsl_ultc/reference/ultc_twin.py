#!/usr/bin/env python3
"""Independent twin of OpenIPSL Tests.Branches.Generic.ULTC (steady start).

Not a reference: a third implementation (scipy) of the same equations, to
anticipate the OpenModelica reference and to size the effect of gtopt's
small transformer reactance.  Equations (OpenIPSL 46b137b):

- B1 infinite bus 1.05 p.u.; Line12_a X 0.65 || Line12_b X 0.40625 (open
  t1 = 20 s .. t2 = 200 s); ULTC B2 -> B3, V3 = m V2 (ideal, no
  impedance); Line34 X 0.8; load at B4.
- ULTC (Hiskens): timer x1' = 1 while |V3| is outside [1.04, 1.06] and
  m can move that way (m < m_max - step/2 below the band; above it the
  OpenIPSL lower-limit test y4 > 0 always holds); a step of 0.0125 when
  x1 reaches Ttap = 20 s, then x1 = 0.
- ExponentialRecovery: P0 = 0.4 p.u. (40 MW, S_b 100 MVA), Q0 = 0,
  Tp = 5 s, alpha_s = 0, alpha_t = 2; xp' = -xp/Tp + Ps - Pt,
  P = xp/Tp + Pt.  v_0 = the load-flow |V4| (steady start, ULTC_ss.mo).

Usage: ultc_twin.py [--xt X]   (X: series reactance of the transformer,
gtopt's representation; default 0 = ideal).  Prints the tap times and
|V3|, |V4|, P at a few instants.
"""

import sys

import numpy as np
from scipy.integrate import solve_ivp
from scipy.optimize import fsolve

V1 = 1.05
P0 = 0.4
TP = 5.0
VLO, VHI = 1.04, 1.06
M0, MSTEP, MMAX = 1.0375, 0.0125, 1.1
TTAP = 20.0
XT = float(sys.argv[sys.argv.index("--xt") + 1]) if "--xt" in sys.argv else 0.0


def x12(t):
    return 0.65 if 20.0 <= t < 200.0 else 1.0 / (1.0 / 0.65 + 1.0 / 0.40625)


def network(t, m, xp, v0, guess):
    """V2, V3, V4 at load state xp (P = xp/Tp + P0 (|V4|/v0)^2, Q = 0)."""

    def f(x):
        v2, v3, v4 = x[0] + 1j * x[1], x[2] + 1j * x[3], x[4] + 1j * x[5]
        i34 = (v3 - v4) / (0.8j)
        # ideal ratio V3 = m V2' with V2' behind XT (gtopt: tap side B3)
        v2p = v3 / m
        it = m * i34  # current from B2 into the transformer
        p_load = xp / TP + P0 * (abs(v4) / v0) ** 2
        r = [
            (v2 - V1) / (1j * x12(t)) + it,
            (v2 - v2p) - 1j * XT * it,
            i34 - np.conj(p_load / v4),
        ]
        return [z for c in r for z in (c.real, c.imag)]

    x = fsolve(f, guess, xtol=1e-13)
    res = max(abs(r) for r in f(x))
    if res > 1e-9:
        raise RuntimeError(f"no network solution at t = {t:.4f} s (residual {res:.1e})")
    return x


def mags(x):
    return abs(x[0] + 1j * x[1]), abs(x[2] + 1j * x[3]), abs(x[4] + 1j * x[5])


def main():
    guess = [1.0, 0.0, 1.0, 0.0, 1.0, -0.2]
    # load flow: constant P0 (xp = 0 and |V4| = v0 by construction)
    v0 = 1.0
    for _ in range(100):
        x0 = network(0.0, M0, 0.0, v0, guess)
        v0, guess = mags(x0)[2], x0
    print(
        f"load flow: |V2| {mags(x0)[0]:.6f} |V3| {mags(x0)[1]:.6f} "
        f"|V4| {v0:.6f} p.u. (v_0 of the load)"
    )
    state = {"x": x0}

    def solve(t, xp, m):
        x = network(t, m, xp, v0, state["x"])
        state["x"] = x
        return x, xp / TP + P0 * (mags(x)[2] / v0) ** 2

    t, xp, x1, m = 0.0, 0.0, 0.0, M0
    taps = []
    samples = {}
    t_end = 350.0
    breaks = [20.0, 200.0, t_end]
    while t < t_end - 1e-12:
        x, _ = solve(t, xp, m)
        v3 = mags(x)[1]
        below, above = v3 < VLO - 1e-12, v3 > VHI + 1e-12
        rate = 1.0 if ((below and m < MMAX - MSTEP / 2) or above) else 0.0
        t_next = min(b for b in breaks if b > t + 1e-12)

        def rhs(tt, y, m=m, rate=rate):
            xx, _ = solve(tt, y[0], m)
            v4 = mags(xx)[2]
            return [-y[0] / TP + P0 - P0 * (v4 / v0) ** 2, rate]

        def ev_timer(tt, y):
            return y[1] - TTAP

        def ev_lo(tt, y, m=m):
            return mags(solve(tt, y[0], m)[0])[1] - VLO

        def ev_hi(tt, y, m=m):
            return mags(solve(tt, y[0], m)[0])[1] - VHI

        for e in (ev_timer, ev_lo, ev_hi):
            e.terminal = True
        sol = solve_ivp(
            rhs,
            (t, t_next),
            [xp, x1],
            events=[ev_timer, ev_lo, ev_hi],
            rtol=1e-10,
            atol=1e-12,
            max_step=1.0,
            dense_output=True,
        )
        for ts in (19.0, 60.0, 120.0, 199.0, 260.0, 349.0):
            if t <= ts <= sol.t[-1]:
                xs, ps = solve(ts, sol.sol(ts)[0], m)
                samples[ts] = (*mags(xs), ps, m)
        t, xp, x1 = sol.t[-1], sol.y[0][-1], sol.y[1][-1]
        if sol.status == 1 and sol.t_events[0].size:
            d = MSTEP if below else -MSTEP
            m += d
            x1 = 0.0
            taps.append((t, m))
        elif sol.status == 1:
            t += 1e-9  # a band edge: re-evaluate the rate
    print(f"{len(taps)} tap steps:")
    for tt, mm in taps:
        print(f"  t = {tt:9.4f} s  m = {mm:.4f}")
    print("t [s]  |V2|  |V3|  |V4| [p.u.]  P [p.u.]  m")
    for ts, (a, b, c, p, mm) in sorted(samples.items()):
        print(f"{ts:6.1f} {a:.6f} {b:.6f} {c:.6f} {p:.6f} {mm:.4f}")


if __name__ == "__main__":
    main()
