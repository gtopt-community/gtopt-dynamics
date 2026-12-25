# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""A pandapower network as a gtopt-dynamics case + short-circuit side-car.

Used only to validate ``gtopt_dyn --short-circuit`` against pandapower's
IEC 60909 implementation (BSD-3), which runs in its own uv venv and is
never linked or imported by gtopt-dynamics itself.

Conventions (docs/short-circuit.md): per unit on ``s_base`` and the bus
nominal voltage; a transformer is a ``StabLine`` from its HV bus
(``bus_a``, off-nominal ratio there) to its LV bus, its impedance on the
LV bus base; a three-winding transformer is a star point bus and three
such branches (terminal -> star) plus an ``sc_transformer3w`` record
with the pair reactances of the K_T factors.
"""

from __future__ import annotations

import math
from typing import Any

import numpy as np


def _f(v: Any, default: float = 0.0) -> float:
    try:
        x = float(v)
    except (TypeError, ValueError):
        return default
    return default if math.isnan(x) else x


def _winding(code: str) -> str:
    """'YN' -> 'YN', 'y' -> 'Y', 'd' -> 'D' (side letters of a group)."""
    return code.upper()


def _split_group(vg: str) -> list[str]:
    """'YNyd' -> ['YN', 'Y', 'D']."""
    out: list[str] = []
    i = 0
    while i < len(vg):
        c = vg[i]
        if c.isdigit():
            i += 1
            continue
        if c.lower() in "yzd":
            w = c.upper()
            if i + 1 < len(vg) and vg[i + 1].lower() == "n":
                w += "N"
                i += 1
            out.append(w)
        i += 1
    return out


def _tap_ratio(row: Any, side: str) -> float:
    """The rated ratio times the tap position factor of ``side``."""
    pos = _f(row.get("tap_pos"), 0.0)
    neu = _f(row.get("tap_neutral"), 0.0)
    step = _f(row.get("tap_step_percent"), 0.0)
    if row.get("tap_side") == side and step:
        return 1.0 + (pos - neu) * step / 100.0
    return 1.0


def convert(
    net: Any, sbase: float = 100.0, rated_taps: bool = True
) -> tuple[dict, dict, dict]:
    """(network case, sc side-car, maps) of pandapower ``net``.

    ``rated_taps``: transformers at their rated ratio (IEC 60909-0 main
    tap position, what pandapower's ``calc_sc`` does); False keeps the
    tap positions (the operating point, what gtopt_dyn computes with
    the ratio of the case).
    """
    tap = _tap_ratio if not rated_taps else (lambda _row, _side: 1.0)
    f_hz = _f(getattr(net, "f_hz", 50.0), 50.0)
    buses: list[dict] = []
    vn = {}
    for i, b in net.bus.iterrows():
        if not bool(b.get("in_service", True)):
            continue
        vn[i] = float(b.vn_kv)
        buses.append({"uid": int(i) + 1, "name": f"bus{i}", "voltage": float(b.vn_kv)})
    lines: list[dict] = []
    sc: dict[str, list] = {
        "sc_line_array": [],
        "sc_transformer_array": [],
        "sc_transformer3w_array": [],
        "sc_machine_array": [],
    }
    w = 2.0 * math.pi * f_hz
    # switches: a closed bus-bus switch is a zero-impedance tie (the
    # engine merges its buses); an open line / transformer switch takes
    # the element out
    open_el: set[tuple[str, int]] = set()
    sw = net.switch if "switch" in net and len(net.switch) else None
    if sw is not None:
        for i, s in sw.iterrows():
            closed = bool(s.closed)
            if s.et == "b" and closed and int(s.bus) in vn and int(s.element) in vn:
                lines.append(
                    {
                        "uid": 90000 + int(i),
                        "name": f"switch{i}",
                        "bus_a": int(s.bus) + 1,
                        "bus_b": int(s.element) + 1,
                        "r": 0.0,
                        "x": 0.0,
                    }
                )
            elif s.et in ("l", "t", "t3") and not closed:
                open_el.add((str(s.et), int(s.element)))
    for i, ln in net.line.iterrows():
        if not bool(ln.in_service) or ("l", int(i)) in open_el:
            continue
        a, b = int(ln.from_bus), int(ln.to_bus)
        par = _f(ln.get("parallel"), 1.0) or 1.0
        zb = vn[a] ** 2 / sbase
        L = float(ln.length_km)
        uid = 1 + int(i)
        lines.append(
            {
                "uid": uid,
                "name": f"line{i}",
                "bus_a": a + 1,
                "bus_b": b + 1,
                "r": float(ln.r_ohm_per_km) * L / par / zb,
                "x": float(ln.x_ohm_per_km) * L / par / zb,
                "b": w * _f(ln.get("c_nf_per_km")) * 1e-9 * L * par * zb,
            }
        )
        rec: dict[str, Any] = {"uid": uid, "name": f"line{i}", "line": uid}
        if "r0_ohm_per_km" in ln and not math.isnan(_f(ln.r0_ohm_per_km, math.nan)):
            rec["r0"] = float(ln.r0_ohm_per_km) * L / par / zb
            rec["x0"] = float(ln.x0_ohm_per_km) * L / par / zb
            rec["b0"] = w * _f(ln.get("c0_nf_per_km")) * 1e-9 * L * par * zb
        sc["sc_line_array"].append(rec)
    trafo_uid: dict[int, int] = {}
    for i, t in net.trafo.iterrows():
        if not bool(t.in_service) or ("t", int(i)) in open_el:
            continue
        hv, lv = int(t.hv_bus), int(t.lv_bus)
        par = _f(t.get("parallel"), 1.0) or 1.0
        vn_hv = float(t.vn_hv_kv) * tap(t, "hv")
        vn_lv = float(t.vn_lv_kv) * tap(t, "lv")
        sn = float(t.sn_mva)
        zb_rated = vn_lv**2 / sn  # [Ω] on the LV rated voltage
        zb_bus = vn[lv] ** 2 / sbase
        vk, vkr = float(t.vk_percent) / 100.0, float(t.vkr_percent) / 100.0
        vx = math.sqrt(max(vk * vk - vkr * vkr, 0.0))
        uid = 10000 + int(i)
        trafo_uid[int(i)] = uid
        lines.append(
            {
                "uid": uid,
                "name": f"trafo{i}",
                "bus_a": hv + 1,
                "bus_b": lv + 1,
                "r": vkr * zb_rated / zb_bus / par,
                "x": vx * zb_rated / zb_bus / par,
                "tap": (vn_hv / vn_lv) / (vn[hv] / vn[lv]),
            }
        )
        rec = {
            "uid": uid,
            "name": f"trafo{i}",
            "line": uid,
            "sn_mva": sn * par,
            "xt": float(
                np.sqrt(
                    max(
                        (float(t.vk_percent) / 100) ** 2
                        - (float(t.vkr_percent) / 100) ** 2,
                        0.0,
                    )
                )
            ),
            "vector_group": str(t.get("vector_group") or "Dyn"),
            "oltc": bool(t.get("oltc", False) is True),
        }
        vk0 = _f(t.get("vk0_percent"), math.nan)
        if not math.isnan(vk0):
            vkr0 = _f(t.get("vkr0_percent"), 0.0) / 100.0
            vk0 /= 100.0
            vx0 = math.sqrt(max(vk0 * vk0 - vkr0 * vkr0, 0.0))
            rec["r0"] = vkr0 * zb_rated / zb_bus / par
            rec["x0"] = vx0 * zb_rated / zb_bus / par
        xn = _f(t.get("xn_ohm"), 0.0)
        rn = _f(t.get("rn_ohm"), 0.0)
        if xn or rn:
            groups = _split_group(rec["vector_group"])
            side_hv = groups and groups[0] in ("YN", "ZN")
            zb_n = (vn[hv] if side_hv else vn[lv]) ** 2 / sbase
            key = "a" if side_hv else "b"
            rec[f"rn_{key}"] = rn / zb_n
            rec[f"xn_{key}"] = xn / zb_n
        pt = _f(t.get("pt_percent"), math.nan)
        if not math.isnan(pt):
            rec["pt"] = pt / 100.0
        sc["sc_transformer_array"].append(rec)
    # three-winding transformers: star point + three branches
    star_uid = 50000
    for i, t in net.trafo3w.iterrows() if "trafo3w" in net else []:
        if not bool(t.in_service):
            continue
        bh, bm, bl = int(t.hv_bus), int(t.mv_bus), int(t.lv_bus)
        star = star_uid + int(i)
        buses.append({"uid": star, "name": f"t3w{i}_star", "voltage": vn[bh]})
        sn = [float(t.sn_hv_mva), float(t.sn_mv_mva), float(t.sn_lv_mva)]
        vns = [
            float(t.vn_hv_kv) * tap(t, "hv"),
            float(t.vn_mv_kv) * tap(t, "mv"),
            float(t.vn_lv_kv) * tap(t, "lv"),
        ]

        def pair(
            vk_key: str, vkr_key: str, s_pair: float, t: Any = t, sn: list = sn
        ) -> complex:
            # pair impedance [p.u. on sn_hv, HV rated voltage]
            vk = float(t[vk_key]) / 100.0
            vkr = float(t[vkr_key]) / 100.0
            return complex(vkr, math.sqrt(max(vk * vk - vkr * vkr, 0.0))) * (
                sn[0] / s_pair
            )

        s_hm, s_ml, s_hl = min(sn[0], sn[1]), min(sn[1], sn[2]), min(sn[0], sn[2])
        z_hm = pair("vk_hv_percent", "vkr_hv_percent", s_hm)
        z_ml = pair("vk_mv_percent", "vkr_mv_percent", s_ml)
        z_hl = pair("vk_lv_percent", "vkr_lv_percent", s_hl)
        star_z = [
            0.5 * (z_hm + z_hl - z_ml),
            0.5 * (z_hm + z_ml - z_hl),
            0.5 * (z_ml + z_hl - z_hm),
        ]
        has0 = "vk0_hv_percent" in t and not math.isnan(_f(t.vk0_hv_percent, math.nan))
        if has0:
            z0_hm = pair("vk0_hv_percent", "vkr0_hv_percent", s_hm)
            z0_ml = pair("vk0_mv_percent", "vkr0_mv_percent", s_ml)
            z0_hl = pair("vk0_lv_percent", "vkr0_lv_percent", s_hl)
            star_z0 = [
                0.5 * (z0_hm + z0_hl - z0_ml),
                0.5 * (z0_hm + z0_ml - z0_hl),
                0.5 * (z0_ml + z0_hl - z0_hm),
            ]
        groups = _split_group(str(t.get("vector_group") or "YNyd"))
        zb_rated = vns[0] ** 2 / sn[0]
        zb_star = vn[bh] ** 2 / sbase
        uids = []
        for k, term in enumerate((bh, bm, bl)):
            uid = 20000 + 3 * int(i) + k
            uids.append(uid)
            z = star_z[k] * zb_rated / zb_star
            lines.append(
                {
                    "uid": uid,
                    "name": f"t3w{i}_{'hml'[k]}",
                    "bus_a": term + 1,
                    "bus_b": star,
                    "r": z.real,
                    "x": z.imag,
                    "tap": (vns[k] / vns[0]) / (vn[term] / vn[bh]),
                }
            )
            g = groups[k] if k < len(groups) else "D"
            vg = {"YN": "YNyn", "Y": "Yy", "D": "Dyn", "ZN": "ZNyn", "Z": "Zy"}[g]
            rec = {
                "uid": uid,
                "name": f"t3w{i}_{'hml'[k]}",
                "line": uid,
                "sn_mva": sn[k],
                "vector_group": vg,
            }
            if has0:
                z0 = star_z0[k] * zb_rated / zb_star
                rec["r0"] = z0.real
                rec["x0"] = z0.imag
            sc["sc_transformer_array"].append(rec)
        sc["sc_transformer3w_array"].append(
            {
                "uid": 1 + int(i),
                "name": f"t3w{i}",
                "line_a": uids[0],
                "line_b": uids[1],
                "line_c": uids[2],
                "x_ab": (z_hm * s_hm / sn[0]).imag,
                "x_ac": (z_hl * s_hl / sn[0]).imag,
                "x_bc": (z_ml * s_ml / sn[0]).imag,
            }
        )
    mid = 1
    for i, e in net.ext_grid.iterrows():
        if not bool(e.in_service):
            continue
        rec = {
            "uid": mid,
            "name": f"ext_grid{i}",
            "bus": int(e.bus) + 1,
            "kind": "network_feeder",
            "s_sc_max_mva": float(e.s_sc_max_mva),
            "rx": _f(e.get("rx_max"), 0.1),
        }
        if not math.isnan(_f(e.get("s_sc_min_mva"), math.nan)):
            rec["s_sc_min_mva"] = float(e.s_sc_min_mva)
        if not math.isnan(_f(e.get("x0x_max"), math.nan)):
            rec["x0x"] = float(e.x0x_max)
            rec["r0x0"] = _f(e.get("r0x0_max"), 0.1)
        sc["sc_machine_array"].append(rec)
        mid += 1
    for i, g in net.gen.iterrows():
        if not bool(g.in_service):
            continue
        sn = float(g.sn_mva)
        ur = _f(g.get("vn_kv"), vn[int(g.bus)]) or vn[int(g.bus)]
        rec = {
            "uid": mid,
            "name": f"gen{i}",
            "bus": int(g.bus) + 1,
            "kind": "synchronous",
            "sn_mva": sn,
            "un_kv": ur,
            "xdpp": float(g.xdss_pu),
            "ra": _f(g.get("rdss_ohm"), 0.0) * sn / ur**2,
            "cos_phi": float(g.cos_phi),
            "pg": _f(g.get("pg_percent"), 0.0) / 100.0,
        }
        pst = _f(g.get("power_station_trafo"), math.nan)
        if not math.isnan(pst):
            rec["unit_transformer"] = trafo_uid[int(pst)]
        sc["sc_machine_array"].append(rec)
        mid += 1
    for i, s in net.sgen.iterrows():
        if not bool(s.in_service):
            continue
        gt = str(s.get("generator_type") or "current_source")
        rec = {
            "uid": mid,
            "name": f"sgen{i}",
            "bus": int(s.bus) + 1,
            "sn_mva": float(s.sn_mva),
        }
        if gt == "async":
            rec.update(kind="asynchronous", lrc=float(s.lrc_pu), rx=float(s.rx))
        elif gt == "async_doubly_fed":
            i_r = float(s.sn_mva) / (math.sqrt(3) * vn[int(s.bus)])
            rec.update(
                kind="doubly_fed",
                k=float(s.max_ik_ka) / (math.sqrt(2) * i_r),
                kappa=float(s.kappa),
                rx=float(s.rx),
            )
        else:
            rec.update(kind="full_converter", k=_f(s.get("k"), 1.1))
        rec["p_rated_mw"] = _f(s.get("p_mw"), float(s.sn_mva))
        sc["sc_machine_array"].append(rec)
        mid += 1
    for i, m in net.motor.iterrows() if "motor" in net else []:
        if not bool(m.in_service):
            continue
        p = float(m.pn_mech_mw)
        s = p / (float(m.efficiency_n_percent) / 100.0 * float(m.cos_phi_n))
        sc["sc_machine_array"].append(
            {
                "uid": mid,
                "name": f"motor{i}",
                "bus": int(m.bus) + 1,
                "kind": "asynchronous",
                "sn_mva": s,
                "un_kv": float(m.vn_kv),
                "lrc": float(m.lrc_pu),
                "rx": float(m.rx),
                "p_rated_mw": p,
            }
        )
        mid += 1
    case = {
        "options": {"name": "pp", "s_base": sbase, "f_base": f_hz},
        "bus_array": buses,
        "line_array": lines,
    }
    maps = {"bus_uid": {int(i): int(i) + 1 for i in vn}}
    return case, sc, maps
