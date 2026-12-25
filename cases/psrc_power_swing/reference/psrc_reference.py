#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Independent reference of the PSRC D6 Appendix B power-swing case.

IEEE PSRC WG D6, "Power Swing and Out-of-Step Considerations on
Transmission Lines", 2005, Appendix B (KCL-SEK): four 147 MVA units at
KCL behind Z-KCL feed SEK through two 230 kV lines; a three-phase fault
close to KCL on 2L299 is cleared by tripping 2L299.  This script solves
the same reduced system as cases/psrc_power_swing (classical machine,
swing form "power", D = 0, H on the system base) with scipy at tight
tolerances, independently of gtopt-dynamics, and prints:

- the power flow, E', delta0 and the electrical centre of the post-fault
  two-source system (PSRC eq. 5);
- the critical clearing time (bisection);
- for the stable and the unstable clearing time of the case files: the
  apparent impedance at KCL on 2L295 right after clearing, the closest
  approach (stable), the outer / inner rectangle entry times and the
  crossing of the R = 0 axis (unstable);
- the gtopt events these imply (PSB swing at outer entry + t_psb, OOS
  trip on the way in at the inner entry).

Usage: python3 psrc_reference.py [--json OUT]   (numbers in the README)
"""

import argparse
import json
import math
from pathlib import Path

import numpy as np
from scipy.integrate import solve_ivp

F_BASE = 60.0
W_B = 2.0 * math.pi * F_BASE
S_BASE = 100.0


def polar(mag, deg):
    return mag * complex(math.cos(math.radians(deg)), math.sin(math.radians(deg)))


# PSRC Appendix B data (100 MVA, 230 kV base: 529 ohm):
#   Z-SEK 0.014/87.4, Z-line 0.043/81.7, Z-KCL 0.340/86.3 per unit
#   (four units in parallel: /4), 570 MW from KCL.
# The values are read from the case files (the same rounded numbers
# gtopt reads); only the data are shared, not the code.
HERE = Path(__file__).resolve().parent.parent
_NET = json.loads((HERE / "psrc_kcl_sek.json").read_text(encoding="utf-8"))
_DYN = json.loads((HERE / "psrc_stable.dyn.json").read_text(encoding="utf-8"))
_LINES = {ln["name"]: complex(ln["r"], ln["x"]) for ln in _NET["line_array"]}
_GEN = next(g for g in _DYN["gencls_array"] if g["h"] > 0)
Z_SEK = _LINES["Z_SEK"]
Z_LINE = _LINES["2L295"]
assert _LINES["2L299"] == Z_LINE
Z_KCL = complex(_GEN["ra"], _GEN["xdp"])
P_GEN = _NET["generator_array"][0]["pgen"] / S_BASE
V_KCL = _NET["generator_array"][0]["v_set"]
V_SRC = _NET["generator_array"][1]["v_set"]
# H = 3.0 s on 147 MVA (assumed: PSRC does not give H) = 17.64 s on 100 MVA
H = _GEN["h"]
_EV = {e["type"]: e for e in _DYN["event_array"]}
Y_FAULT = 1.0 / complex(0.0, _EV["bus_fault"]["x"])
T_FAULT = _EV["bus_fault"]["time"]

# PSRC rectangles (not tilted: angle 90 deg), p.u.
OUTER = {"r": 0.05, "top": 0.025, "bottom": -0.04}
INNER = {"r": 0.02, "top": 0.017, "bottom": -0.02}
T_PSB = 2.0 / F_BASE  # 2 cycles


def power_flow():
    """KCL (PV), SEK (PQ, no load), SRC (slack 1.0/0)."""
    y_l = 1.0 / Z_LINE
    y_s = 1.0 / Z_SEK
    ybus = np.array(
        [
            [2 * y_l, -2 * y_l, 0],
            [-2 * y_l, 2 * y_l + y_s, -y_s],
            [0, -y_s, y_s],
        ],
        dtype=complex,
    )
    x = np.array([0.3, 1.0, 0.1])  # th_kcl, v_sek, th_sek

    def mismatch(x):
        v = np.array(
            [polar(V_KCL, 0) * np.exp(1j * x[0]), x[1] * np.exp(1j * x[2]), V_SRC]
        )
        s = v * np.conj(ybus @ v)
        return np.array([s[0].real - P_GEN, s[1].real, s[1].imag]), v

    for _ in range(50):
        f, v = mismatch(x)
        if np.max(np.abs(f)) < 1e-14:
            break
        jac = np.zeros((3, 3))
        for k in range(3):
            dx = np.zeros(3)
            dx[k] = 1e-7
            jac[:, k] = (mismatch(x + dx)[0] - f) / 1e-7
        x = x - np.linalg.solve(jac, f)
    _, v = mismatch(x)
    return v


def network_current(e, lines, fault):
    """Machine current for EMF e: KCL and SEK nodal solve."""
    y_s = 1.0 / Z_KCL
    y_l = lines / Z_LINE
    y_r = 1.0 / Z_SEK
    y = np.array(
        [[y_s + y_l + (Y_FAULT if fault else 0), -y_l], [-y_l, y_l + y_r]],
        dtype=complex,
    )
    inj = np.array([y_s * e, y_r * V_SRC], dtype=complex)
    v = np.linalg.solve(y, inj)
    i_gen = (e - v[0]) / Z_KCL
    return v, i_gen


def apparent_z(e):
    """Post-fault: one line, relay at KCL on 2L295 (PSRC eq. 2):
    Z = E_S (Z_S + Z_L + Z_R) / (E_S - E_R) - Z_S (vectorised)."""
    zt = Z_KCL + Z_LINE + Z_SEK
    return e * zt / (e - V_SRC) - Z_KCL


def region(z, reg):
    return abs(z.real) < reg["r"] and reg["bottom"] < z.imag < reg["top"]


class Case:
    def __init__(self):
        v = power_flow()
        self.v = v
        i_gen = np.conj(complex(P_GEN, 0) / v[0])
        # Q from the solved flow
        y_l = 1.0 / Z_LINE
        i_gen = 2 * y_l * (v[0] - v[1])
        self.e0 = v[0] + Z_KCL * i_gen
        self.emag = abs(self.e0)
        self.delta0 = math.atan2(self.e0.imag, self.e0.real)
        self.pm = (self.e0 * np.conj(i_gen)).real  # air-gap power

    def emf(self, delta):
        return self.emag * complex(math.cos(delta), math.sin(delta))

    def rhs(self, lines, fault):
        def f(_t, y):
            e = self.emf(y[0])
            _, i = network_current(e, lines, fault)
            te = (e * np.conj(i)).real
            return [W_B * y[1], (self.pm - te) / (2 * H)]

        return f

    def run(self, t_clear, t_end=3.0):
        """Fault at T_FAULT, cleared (and 2L299 tripped) at t_clear."""
        opts = {"rtol": 1e-11, "atol": 1e-13, "method": "DOP853", "max_step": 1e-3}
        y0 = [self.delta0, 0.0]
        s1 = solve_ivp(self.rhs(2, True), (T_FAULT, t_clear), y0, **opts)
        y1 = s1.y[:, -1]
        s2 = solve_ivp(
            self.rhs(1, False), (t_clear, t_end), y1, dense_output=True, **opts
        )
        return y1, s2

    def stable(self, t_clear):
        _, s2 = self.run(t_clear, t_end=4.0)
        return np.max(s2.y[0]) < math.pi + 0.5

    def cct(self):
        lo, hi = T_FAULT, T_FAULT + 1.0
        for _ in range(60):
            mid = 0.5 * (lo + hi)
            if self.stable(mid):
                lo = mid
            else:
                hi = mid
        return lo - T_FAULT

    def trace(self, t_clear, t_end=3.0, n=200001):
        y1, s2 = self.run(t_clear, t_end)
        t = np.linspace(t_clear, t_end, n)
        d = s2.sol(t)[0]
        z = apparent_z(self.emag * np.exp(1j * d))
        return t, d, z, y1, s2

    def refine(self, s2, t0, t1, g):
        """Crossing of g(Z(t)) = 0 in [t0, t1] (brentq on the dense output)."""
        from scipy.optimize import brentq

        def h(t):
            return g(apparent_z(self.emf(s2.sol(t)[0])))

        return brentq(h, t0, t1, xtol=1e-12)

    @staticmethod
    def first(t, mask):
        idx = np.argmax(mask)
        return float(t[idx]) if mask[idx] else None


def electrical_centre():
    zt = Z_KCL + Z_LINE + Z_SEK
    return zt / 2.0 - Z_KCL


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--json")
    args = ap.parse_args()
    c = Case()
    out = {
        "H_system_s": H,
        "pm_pu": c.pm,
        "E_pu": c.emag,
        "delta0_deg": math.degrees(c.delta0),
        "electrical_centre_pu": [electrical_centre().real, electrical_centre().imag],
        "z_load_post_pu": None,
    }
    cct = c.cct()
    out["cct_s"] = cct
    cyc = 1.0 / F_BASE
    # whole cycles on either side of the CCT with about one cycle of
    # margin each (the swing near the CCT itself is too sensitive)
    t_st = (math.floor(cct / cyc) - 0) * cyc
    t_un = t_st + 2 * cyc
    if cct - t_st < 0.5 * cyc:
        t_st -= cyc
    if t_un - cct < 0.5 * cyc:
        t_un += cyc
    out["t_clear_stable_s"] = t_st
    out["t_clear_unstable_s"] = t_un
    for tag, tc in (("stable", t_st), ("unstable", t_un)):
        t, d, z, y1, s2 = c.trace(T_FAULT + tc)
        inner = np.array([region(x, INNER) for x in z])
        outer = np.array([region(x, OUTER) for x in z])
        r = {
            "z_after_clear_pu": [z[0].real, z[0].imag],
            "delta_clear_deg": math.degrees(y1[0]),
            "t_outer_entry_s": Case.first(t, outer),
            "t_inner_entry_s": Case.first(t, inner),
            "max_delta_deg": math.degrees(np.max(d)),
        }
        # first swing: closest approach to the X axis before delta peaks
        kmax = int(np.argmax(d)) if tag == "stable" else len(d) - 1
        k = int(np.argmin(np.abs(z.real[: kmax + 1])))
        r["closest_r_first_swing_pu"] = [z[k].real, z[k].imag, float(t[k])]

        def edge(reg):
            def g(zz):
                return max(
                    abs(zz.real) - reg["r"],
                    zz.imag - reg["top"],
                    reg["bottom"] - zz.imag,
                )

            return g

        for key, reg in (("t_outer_entry_s", OUTER), ("t_inner_entry_s", INNER)):
            if r[key] is not None:
                tk = r[key]
                r[key] = c.refine(s2, tk - 2e-5, tk, edge(reg))
        if r["t_outer_entry_s"] is not None:
            r["psb_swing_s"] = r["t_outer_entry_s"] + T_PSB
            # exit of the outer rectangle after the entry
            after = t > r["t_outer_entry_s"]
            te = Case.first(t, after & ~outer)
            if te is not None:
                te = c.refine(s2, te - 2e-5, te, edge(OUTER))
            r["t_outer_exit_s"] = te
        if r["t_inner_entry_s"] is not None:
            r["travel_outer_to_inner_s"] = r["t_inner_entry_s"] - r["t_outer_entry_s"]
            # R = 0 crossing
            sgn = np.sign(z.real)
            kk = int(np.argmax(sgn[1:] != sgn[:-1]))
            t0 = c.refine(s2, float(t[kk]), float(t[kk + 1]), lambda zz: zz.real)
            z0 = apparent_z(c.emf(s2.sol(t0)[0]))
            r["r0_crossing_pu"] = [z0.real, z0.imag, t0]
        out[tag] = r
    zl = apparent_z(c.emf(c.delta0))  # not the post-fault equilibrium
    out["z_prefault_eq_one_line_pu"] = [zl.real, zl.imag]
    del out["z_load_post_pu"]
    text = json.dumps(out, indent=1)
    print(text)
    if args.json:
        with open(args.json, "w", encoding="utf-8") as fh:
            fh.write(text + "\n")


if __name__ == "__main__":
    main()
