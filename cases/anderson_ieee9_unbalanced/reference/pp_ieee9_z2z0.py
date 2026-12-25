# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""pandapower IEC 60909 sequence impedances of the A&F 9-bus (no loads).

The sequence networks of ieee9.sc.json built in pandapower 3.5 (BSD-3,
run outside gtopt): 230 kV lines with Z0 = 3·Z1, YNd step-up
transformers (HV star solidly earthed), each machine an equivalent
source of S''k = S_base/X2 at its terminal (minimum case: c = 1, no
K factors, conductors at 20 °C).  Prints Z1 = Z2 and Z0 at buses 4-9 in
p.u. on 100 MVA, and the same from a dense numpy Z-bus, so the IEC
network the engine starts from (before it adds the loads and line
charging of the RMS negative sequence) is checked against an external
tool.

    python -I pp_ieee9_z2z0.py CASES_DIR
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np
import pandapower as pp
from pandapower.shortcircuit import calc_sc

SB = 100.0
KV = 230.0
ZB = KV * KV / SB


def main() -> None:
    cases = Path(sys.argv[1] if len(sys.argv) > 1 else ".")
    net9 = json.loads((cases / "ieee9_classical/ieee9.json").read_text())
    dyn = json.loads((cases / "ieee9_classical/ieee9.dyn.json").read_text())
    xdp = {g["generator"]: g["xdp"] for g in dyn["gencls_array"]}
    gen_kv = {1: 16.5, 2: 18.0, 3: 13.8}
    net = pp.create_empty_network(sn_mva=SB, f_hz=60.0)
    bus = {}
    for b in net9["bus_array"]:
        u = b["uid"]
        bus[u] = pp.create_bus(net, vn_kv=gen_kv.get(u, KV), name=b["name"])
    for ln in net9["line_array"]:
        a, b = ln["bus_a"], ln["bus_b"]
        if ln["name"].startswith("T"):
            pp.create_transformer_from_parameters(
                net,
                hv_bus=bus[b],
                lv_bus=bus[a],
                sn_mva=SB,
                vn_hv_kv=KV,
                vn_lv_kv=gen_kv[a],
                vkr_percent=0.0,
                vk_percent=100 * ln["x"],
                pfe_kw=0.0,
                i0_percent=0.0,
                vector_group="YNd",
                vk0_percent=100 * ln["x"],
                vkr0_percent=0.0,
                mag0_percent=1e9,
                mag0_rx=0.0,
                si0_hv_partial=0.5,
            )
        else:
            pp.create_line_from_parameters(
                net,
                bus[a],
                bus[b],
                length_km=1.0,
                r_ohm_per_km=ln["r"] * ZB,
                x_ohm_per_km=ln["x"] * ZB,
                c_nf_per_km=0.0,
                max_i_ka=10.0,
                r0_ohm_per_km=3 * ln["r"] * ZB,
                x0_ohm_per_km=3 * ln["x"] * ZB,
                c0_nf_per_km=0.0,
                endtemp_degree=20.0,
            )
    for g, x in xdp.items():
        s = SB / x
        pp.create_ext_grid(
            net,
            bus[g],
            s_sc_max_mva=s,
            s_sc_min_mva=s,
            rx_max=1e-9,
            rx_min=1e-9,
            x0x_max=1.0,
            x0x_min=1.0,
            r0x0_max=0.0,
            r0x0_min=0.0,
        )
    calc_sc(net, fault="1ph", case="min", branch_results=False)
    res = net.res_bus_sc
    # dense numpy reference of the same IEC network
    n = len(net9["bus_array"])
    y1 = np.zeros((n, n), complex)
    y0 = np.zeros((n, n), complex)
    for ln in net9["line_array"]:
        a, b = ln["bus_a"] - 1, ln["bus_b"] - 1
        y = 1.0 / complex(ln["r"], ln["x"])
        y1[a, a] += y
        y1[b, b] += y
        y1[a, b] -= y
        y1[b, a] -= y
        if ln["name"].startswith("T"):
            y0[b, b] += y
        else:
            y3 = y / 3.0
            y0[a, a] += y3
            y0[b, b] += y3
            y0[a, b] -= y3
            y0[b, a] -= y3
    for g, x in xdp.items():
        y1[g - 1, g - 1] += 1.0 / complex(0.0, x)
    z1 = np.linalg.inv(y1)
    z0 = np.linalg.inv(y0[3:, 3:])
    print(
        "| bus | Z1=Z2 pandapower | Z1=Z2 numpy | Z0 pandapower | Z0 numpy | max dev [%] |"
    )
    print("|---|---|---|---|---|---|")
    for u in range(4, 10):
        r = res.loc[bus[u]]
        zp1 = complex(r["rk_ohm"], r["xk_ohm"]) / ZB
        zp0 = complex(r["rk0_ohm"], r["xk0_ohm"]) / ZB
        zn1 = z1[u - 1, u - 1]
        zn0 = z0[u - 4, u - 4]
        dev = 100 * max(abs(zp1 - zn1) / abs(zn1), abs(zp0 - zn0) / abs(zn0))
        print(f"| {u} | {zp1:.6f} | {zn1:.6f} | {zp0:.6f} | {zn0:.6f} | {dev:.4f} |")


if __name__ == "__main__":
    main()
