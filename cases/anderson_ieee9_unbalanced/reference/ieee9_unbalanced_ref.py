# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Independent reference of the unbalanced faults of the A&F 9-bus case.

Anderson & Fouad 9-bus (cases/ieee9_classical) with classical machines,
constant-impedance loads and the sequence data of ieee9.sc.json:
negative sequence = the positive-sequence network (lines with charging,
loads at their load-flow admittance) with the machines' X2; zero sequence
= lines with Z0 = 3·Z1 (no charging) and the Δ–YN step-up transformers
as shunts at their HV bus.  Shares no code with gtopt-dynamics: dense
complex matrices (numpy), a Newton load flow, Kron reduction to the
internal machine nodes and RK4 of the swing equations (power form, D = 0).

Prints Z2, Z0 and Z_Δ at bus 7 and at the midpoint of line 5-7, and the
critical clearing time of each fault type at bus 7 cleared by opening
line 5-7 (fault at 1.0 s, loss of synchronism: |δi − δ1| > π within 3 s).

    python -I ieee9_unbalanced_ref.py CASE_DIR   (CASE_DIR: cases/)
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np

F_BASE = 60.0


def load(cases: Path):
    net = json.loads((cases / "ieee9_classical/ieee9.json").read_text())
    dyn = json.loads((cases / "ieee9_classical/ieee9.dyn.json").read_text())
    return net, dyn


def ybus(net, charging=True, skip=()):
    n = len(net["bus_array"])
    y = np.zeros((n, n), complex)
    for ln in net["line_array"]:
        if ln["uid"] in skip:
            continue
        a, b = ln["bus_a"] - 1, ln["bus_b"] - 1
        ys = 1.0 / complex(ln["r"], ln["x"])
        yc = 1j * ln.get("b", 0.0) / 2.0 if charging else 0.0
        y[a, a] += ys + yc
        y[b, b] += ys + yc
        y[a, b] -= ys
        y[b, a] -= ys
    return y


def load_flow(net):
    sb = net["options"]["s_base"]
    n = len(net["bus_array"])
    y = ybus(net)
    pv = {g["bus"] - 1: g for g in net["generator_array"]}
    slack = 0
    p = np.zeros(n)
    q = np.zeros(n)
    for g in net["generator_array"]:
        p[g["bus"] - 1] += g["pgen"] / sb
    for d in net["demand_array"]:
        p[d["bus"] - 1] -= d["p"] / sb
        q[d["bus"] - 1] -= d["q"] / sb
    vm = np.ones(n)
    va = np.zeros(n)
    for b, g in pv.items():
        vm[b] = g["v_set"]
    pvq = [b for b in range(n) if b != slack]
    pq = [b for b in range(n) if b not in pv]
    for _ in range(30):
        v = vm * np.exp(1j * va)
        s = v * np.conj(y @ v)
        mis = np.r_[p[pvq] - s.real[pvq], q[pq] - s.imag[pq]]
        if np.max(np.abs(mis)) < 1e-13:
            break
        # numerical Jacobian (small system)
        x0 = np.r_[va[pvq], vm[pq]]

        def f(x):
            va2, vm2 = va.copy(), vm.copy()
            va2[pvq] = x[: len(pvq)]
            vm2[pq] = x[len(pvq) :]
            v2 = vm2 * np.exp(1j * va2)
            s2 = v2 * np.conj(y @ v2)
            return np.r_[p[pvq] - s2.real[pvq], q[pq] - s2.imag[pq]]

        jac = np.zeros((len(x0), len(x0)))
        for k in range(len(x0)):
            dx = np.zeros(len(x0))
            dx[k] = 1e-7
            jac[:, k] = (f(x0 + dx) - f(x0 - dx)) / 2e-7
        x = x0 - np.linalg.solve(jac, f(x0))
        va[pvq] = x[: len(pvq)]
        vm[pq] = x[len(pvq) :]
    v = vm * np.exp(1j * va)
    return v, v * np.conj(y @ v)


def load_y(net, v):
    sb = net["options"]["s_base"]
    yl = np.zeros(len(v), complex)
    for d in net["demand_array"]:
        k = d["bus"] - 1
        yl[k] += np.conj(complex(d["p"], d["q"]) / sb) / abs(v[k]) ** 2
    return yl


def sequence_z(net, dyn, sc, v):
    """Z2 and Z0 bus impedance matrices."""
    n = len(net["bus_array"])
    y2 = ybus(net) + np.diag(load_y(net, v))
    for m in sc["sc_machine_array"]:
        g = next(x for x in net["generator_array"] if x["uid"] == m["generator"])
        z2 = complex(m.get("ra", 0.0), m["x2"]) * net["options"]["s_base"] / m["sn_mva"]
        y2[g["bus"] - 1, g["bus"] - 1] += 1.0 / z2
    y0 = np.zeros((n, n), complex)
    trafo = {t["line"]: t for t in sc["sc_transformer_array"]}
    for ln in net["line_array"]:
        a, b = ln["bus_a"] - 1, ln["bus_b"] - 1
        if ln["uid"] in trafo:
            # D (bus_a, generator side) – YN solidly earthed (bus_b): shunt
            y0[b, b] += 1.0 / complex(ln["r"], ln["x"])
            continue
        y = 1.0 / complex(3 * ln["r"], 3 * ln["x"])
        y0[a, a] += y
        y0[b, b] += y
        y0[a, b] -= y
        y0[b, a] -= y
    z0 = np.full((n, n), np.inf, complex)
    live = [k for k in range(n) if abs(y0[k, k]) > 0]
    z0[np.ix_(live, live)] = np.linalg.inv(y0[np.ix_(live, live)])
    return np.linalg.inv(y2), z0


def point_z(zb, a, b, alpha, zl):
    u = 1.0 - alpha
    return (
        u * u * zb[a, a]
        + alpha**2 * zb[b, b]
        + 2 * alpha * u * zb[a, b]
        + alpha * u * zl
    )


def fault_shunt(kind, z2, z0, zf=0.0):
    if kind == "3ph":
        return zf
    if kind == "2ph":
        return z2 + zf
    if kind == "1ph":
        return z2 + z0 + 3 * zf
    z0f = z0 + 3 * zf
    return z2 * z0f / (z2 + z0f)


class Kron:
    def __init__(self, net, dyn, v, s, y_fault, fault_bus=7, line_out=6):
        ng = 3
        n = len(net["bus_array"])
        xdp = [g["xdp"] for g in dyn["gencls_array"]]
        self.h = np.array([g["h"] for g in dyn["gencls_array"]])

        def make(fault, post):
            y = np.zeros((ng + n, ng + n), complex)
            y[ng:, ng:] = ybus(net, skip=(line_out,) if post else ()) + np.diag(
                load_y(net, v)
            )
            for g in range(ng):
                yx = 1.0 / (1j * xdp[g])
                y[g, g] += yx
                y[g + ng, g + ng] += yx
                y[g, g + ng] -= yx
                y[g + ng, g] -= yx
            if fault:
                y[ng + fault_bus - 1, ng + fault_bus - 1] += y_fault
            yy = y[:ng, :ng] - y[:ng, ng:] @ np.linalg.solve(y[ng:, ng:], y[ng:, :ng])
            return yy

        self.y = [make(False, False), make(True, False), make(False, True)]
        e = np.array([v[g] + 1j * xdp[g] * np.conj(s[g] / v[g]) for g in range(ng)])
        self.emag = np.abs(e)
        self.d0 = np.angle(e)
        i = np.conj(s[:ng] / v[:ng])
        self.pm = (e * np.conj(i)).real

    def stable(self, t_fault, t_clear, t_end=3.0, h=1e-4):
        wb = 2 * np.pi * F_BASE
        x = np.r_[self.d0, np.zeros(3)]

        def f(t, s):
            y = self.y[0] if t < t_fault else (self.y[1] if t < t_clear else self.y[2])
            e = self.emag * np.exp(1j * s[:3])
            pe = (e * np.conj(y @ e)).real
            return np.r_[wb * s[3:], (self.pm - pe) / (2 * self.h)]

        nsteps = round(t_end / h)
        for k in range(nsteps):
            t = k * h + 1e-12
            k1 = f(t, x)
            k2 = f(t + h / 2, x + h / 2 * k1)
            k3 = f(t + h / 2, x + h / 2 * k2)
            k4 = f(t + h - 2e-12, x + h * k3)
            x = x + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
            if np.max(np.abs(x[1:3] - x[0])) > np.pi:
                return False
        return True

    def cct(self, t_fault=1.0, tol=1e-4):
        lo, hi = 0.0, 1.5
        while hi - lo > tol:
            mid = 0.5 * (lo + hi)
            if self.stable(t_fault, t_fault + mid):
                lo = mid
            else:
                hi = mid
        return lo


def main() -> None:
    cases = Path(sys.argv[1] if len(sys.argv) > 1 else ".")
    net, dyn = load(cases)
    sc = json.loads((cases / "anderson_ieee9_unbalanced/ieee9.sc.json").read_text())
    v, s = load_flow(net)
    z2, z0 = sequence_z(net, dyn, sc, v)
    b7 = 6
    print(f"bus 7: Z2 = {z2[b7, b7]:.6f}  Z0 = {z0[b7, b7]:.6f}  [p.u., 100 MVA]")
    l57 = next(x for x in net["line_array"] if x["uid"] == 6)
    zl = complex(l57["r"], l57["x"])
    zp2 = point_z(z2, 4, 6, 0.5, zl)  # charging at the ends, as gtopt
    zp0 = point_z(z0, 4, 6, 0.5, 3 * zl)
    print(f"line 5-7 at 0.5: Z2 = {zp2:.6f}  Z0 = {zp0:.6f}")
    print("| fault | Z_Δ at B7 [p.u.] | CCT [ms] |")
    for kind in ("3ph", "2phg", "2ph", "1ph"):
        zd = fault_shunt(kind, z2[b7, b7], z0[b7, b7])
        y = 1e6 if kind == "3ph" else 1.0 / zd  # bolted: the engine's 1e6
        k = Kron(net, dyn, v, s, y)
        print(f"| {kind} | {zd:.5f} | {1000 * k.cct():.1f} |")


if __name__ == "__main__":
    main()
