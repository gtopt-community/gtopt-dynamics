# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""gtopt_dyn --short-circuit against pandapower and the IEC TR 60909-4 values.

Run in a uv venv with pandapower (never a dependency of gtopt-dynamics):

    uv venv .venv && VIRTUAL_ENV=.venv uv pip install pandapower
    .venv/bin/python tools/sc_validate/compare_pp.py \
        --gtopt-stab <build>/standalone/gtopt_dyn \
        --pp-tests <pandapower source>/pandapower/test/shortcircuit \
        --out-dir DIR

Each network is converted by pp2stab.py, solved by both tools with the
same options, and compared bus by bus (Ik'', ip, Ib); the IEC TR
60909-4 reference values are those listed in pandapower's
test_iec60909_4.py (PowerFactory / the TR tables).  Writes one JSON with
every row and prints Markdown tables.
"""

from __future__ import annotations

import argparse
import copy
import importlib.util
import json
import math
import subprocess
import sys
import time
from pathlib import Path
from typing import Any

import numpy as np
import pandapower as pp
import pandapower.networks as pn
from pandapower.shortcircuit import calc_sc

sys.path.insert(0, str(Path(__file__).resolve().parent))
from pp2stab import convert


def run_stab(
    exe: str,
    net: Any,
    work: Path,
    fault: str,
    case: str,
    extra: list[str] | None = None,
) -> dict[int, dict]:
    nc, sc, _ = convert(net)
    work.mkdir(parents=True, exist_ok=True)
    (work / "net.json").write_text(json.dumps(nc, indent=1))
    (work / "net.sc.json").write_text(json.dumps(sc, indent=1))
    out = work / f"sc_{fault}_{case}.json"
    cmd = [
        exe,
        "--short-circuit",
        "--case",
        str(work / "net.json"),
        "--sc",
        str(work / "net.sc.json"),
        "--fault",
        fault,
        "--sc-case",
        case,
        "--tk",
        "0.1",
        "--out",
        str(out),
    ]
    cmd += extra or []
    t0 = time.perf_counter()
    r = subprocess.run(cmd, capture_output=True, text=True, check=False)
    dt = time.perf_counter() - t0
    if r.returncode != 0:
        raise RuntimeError(f"{' '.join(cmd)}\n{r.stdout}\n{r.stderr}")
    rep = json.loads(out.read_text())
    rows = {int(x["bus"]) - 1: x for x in rep["results"]}
    rows[-1] = {"seconds": dt, "warnings": rep["warnings"]}
    return rows


def run_pp(net: Any, fault: str, case: str, ib: bool = False) -> Any:
    n = copy.deepcopy(net)
    calc_sc(
        n,
        fault=fault,
        case=case,
        ip=True,
        ith=True,
        tk_s=0.1,
        kappa_method="C",
        branch_results=False,
    )
    return n.res_bus_sc


def table(
    title: str, buses: list[int], ours: dict, ref: dict[str, list], cols: list[str]
) -> tuple[str, list[dict]]:
    """Markdown table: per bus, ours vs every reference column."""
    head = (
        "| bus | Un [kV] | "
        + " | ".join(f"{c} ours | {c} ref | err %" for c in cols)
        + " |"
    )
    sep = "|" + "---|" * (2 + 3 * len(cols))
    lines = [f"\n**{title}**\n", head, sep]
    rows = []
    for k, b in enumerate(buses):
        o = ours[b]
        cells = [str(b), f"{o['un_kv']:.1f}"]
        row = {"bus": b}
        for c in cols:
            ov = o[{"Ik''": "ikss_ka", "ip": "ip_ka", "Ib": "ib_ka"}[c]]
            rv = ref[c][k] if k < len(ref[c]) else math.nan
            err = (ov - rv) / rv * 100 if rv else math.nan
            cells += [f"{ov:.4f}", f"{rv:.4f}", f"{err:+.3f}"]
            row[c] = {"ours": ov, "ref": rv, "err_pct": err}
        rows.append(row)
        lines.append("| " + " | ".join(cells) + " |")
    return "\n".join(lines), rows


def load_tr4(pp_tests: Path) -> Any:
    spec = importlib.util.spec_from_file_location(
        "tr4", pp_tests / "test_iec60909_4.py"
    )
    mod = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(mod)
    return mod


def with_sc_data(net: Any, s_sc: float = 10000.0) -> Any:
    """IEEE / example nets: the short-circuit data both tools need."""
    n = copy.deepcopy(net)
    for col, v in (
        ("s_sc_max_mva", s_sc),
        ("rx_max", 0.1),
        ("x0x_max", 1.0),
        ("r0x0_max", 0.1),
        ("s_sc_min_mva", s_sc / 2),
        ("rx_min", 0.1),
    ):
        if col not in n.ext_grid or n.ext_grid[col].isna().any():
            n.ext_grid[col] = v
    if len(n.gen):
        n.gen["sn_mva"] = np.maximum(
            n.gen.get("max_p_mw", n.gen.p_mw).fillna(n.gen.p_mw).abs() / 0.85, 10.0
        )
        n.gen["vn_kv"] = n.bus.vn_kv.loc[n.gen.bus].values
        n.gen["xdss_pu"] = 0.2
        # R''d = R_Gf: with rdss_ohm = 0 pandapower leaves the generator
        # shunt out of the f_c scaling of method C (kappa.py), an
        # artefact; with R''d = R_Gf both tools use the same model
        frac = np.where(
            n.gen["vn_kv"] <= 1.0, 0.15, np.where(n.gen["sn_mva"] >= 100.0, 0.05, 0.07)
        )
        n.gen["rdss_ohm"] = frac * 0.2 * n.gen["vn_kv"] ** 2 / n.gen["sn_mva"]
        n.gen["cos_phi"] = 0.85
        n.gen["pg_percent"] = 0.0
    if len(n.trafo):
        n.trafo["vector_group"] = n.trafo.get("vector_group", "Dyn")
        n.trafo["vector_group"] = (
            n.trafo["vector_group"].fillna("Dyn").str.replace(r"\d+", "", regex=True)
        )
        n.trafo["vk0_percent"] = n.trafo.vk_percent
        n.trafo["vkr0_percent"] = n.trafo.vkr_percent
        n.trafo["mag0_percent"] = 1e4
        n.trafo["mag0_rx"] = 0.0
        n.trafo["si0_hv_partial"] = 0.5
    if len(n.trafo3w):
        for col, v in (
            ("vector_group", "YNynd"),
            ("vk0_hv_percent", None),
            ("vk0_mv_percent", None),
            ("vk0_lv_percent", None),
        ):
            if v is None:
                n.trafo3w[col] = n.trafo3w[col.replace("0", "")]
            else:
                n.trafo3w[col] = v
        for side in ("hv", "mv", "lv"):
            n.trafo3w[f"vkr0_{side}_percent"] = n.trafo3w[f"vkr_{side}_percent"]
    if len(n.line):
        n.line["r0_ohm_per_km"] = 3 * n.line.r_ohm_per_km
        n.line["x0_ohm_per_km"] = 3 * n.line.x_ohm_per_km
        n.line["c0_nf_per_km"] = 0.0
        n.line["c_nf_per_km"] = 0.0
        n.line["endtemp_degree"] = 80.0
    if len(n.sgen):
        n.sgen["sn_mva"] = (
            n.sgen.get("sn_mva", n.sgen.p_mw).fillna(n.sgen.p_mw.abs()).clip(lower=0.1)
        )
        n.sgen["k"] = 1.2
        n.sgen["current_source"] = True
        n.sgen["generator_type"] = "current_source"
    for el in ("load", "shunt", "ward", "xward", "impedance", "storage", "dcline"):
        if el in n and len(n[el]):
            n[el] = n[el].iloc[0:0]
    return n


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--gtopt-stab", required=True)
    ap.add_argument("--pp-tests", required=True, type=Path)
    ap.add_argument("--out-dir", required=True, type=Path)
    a = ap.parse_args()
    exe = a.gtopt_stab
    out_md: list[str] = []
    out_json: dict[str, Any] = {"pandapower": pp.__version__}
    tr4 = load_tr4(a.pp_tests)

    # ---- tier 2a: IEC TR 60909-4 references (pandapower test values)
    ref_full_3ph = {
        "Ik''": [
            40.6447,
            31.7831,
            19.6730,
            16.2277,
            33.1894,
            37.5629,
            25.5895,
            13.5778,
            52.4438,
            80.5720,
        ],
        "ip": [100.5677, 80.6079, 45.8111, 36.8427, 83.4033, 98.1434, 51.6899, 36.9227],
        "Ib": [
            40.645,
            31.570,
            19.388,
            16.017,
            32.795,
            34.028,
            23.212,
            13.578,
            42.3867,
            68.4172,
        ],
    }
    net = tr4.iec_60909_4()
    ours = run_stab(exe, net, a.out_dir / "tr4", "3ph", "max", ["--tmin", "0.1"])
    md, rows = table(
        "IEC TR 60909-4 network, 3ph max (ref: TR 60909-4 / "
        "PowerFactory values of pandapower's test)",
        list(range(10)),
        ours,
        ref_full_3ph,
        ["Ik''", "ip", "Ib"],
    )
    out_md.append(md)
    out_json["tr4_3ph"] = rows
    ref_2ph = {
        "Ik''": [
            35.1994,
            27.5249,
            17.0373,
            14.0536,
            28.7429,
            32.5304,
            22.1611,
            11.7586,
            45.4177,
            69.7774,
        ],
        "ip": [
            87.0941,
            69.8085,
            39.6736,
            31.9067,
            72.2294,
            84.9946,
            44.7648,
            31.9760,
            118.0221,
            182.1389,
        ],
    }
    ours = run_stab(exe, net, a.out_dir / "tr4", "2ph", "max")
    md, rows = table(
        "IEC TR 60909-4 network, 2ph max",
        list(range(10)),
        ours,
        ref_2ph,
        ["Ik''", "ip"],
    )
    out_md.append(md)
    out_json["tr4_2ph"] = rows
    ref_1ph = {
        "Ik''": [24.6526, 15.9722, 10.4106, 9.0498, 17.0452],
        "ip": [60.9982, 40.5086, 24.2424, 20.5464, 42.8337],
    }
    ours = run_stab(exe, net, a.out_dir / "tr4", "1ph", "max")
    md, rows = table(
        "IEC TR 60909-4 network, 1ph max (ref: TR values listed "
        "in pandapower's skipped test)",
        list(range(5)),
        ours,
        ref_1ph,
        ["Ik''", "ip"],
    )
    out_md.append(md)
    out_json["tr4_1ph"] = rows
    netmin = tr4.iec_60909_4()
    netmin.line["endtemp_degree"] = 80.0
    netmin.ext_grid["s_sc_min_mva"] = netmin.ext_grid["s_sc_max_mva"] / 10
    netmin.ext_grid["rx_min"] = netmin.ext_grid["rx_max"]
    ours = run_stab(exe, netmin, a.out_dir / "tr4min", "3ph", "min")
    md, rows = table(
        "IEC TR 60909-4 network, 3ph min (S''kQ/10, 80 °C)",
        list(range(10)),
        ours,
        {
            "Ik''": [
                5.0257,
                12.0645,
                10.2108,
                9.3820,
                11.6761,
                27.7655,
                18.3930,
                10.9024,
                44.4310,
                67.8216,
            ]
        },
        ["Ik''"],
    )
    out_md.append(md)
    out_json["tr4_3ph_min"] = rows
    for name, fn, buses, ref in (
        (
            "small_with_gen",
            tr4.iec_60909_4_small,
            4,
            {
                "Ik''": [40.4754, 29.8334, 16.1684, 30.3573],
                "ip": [100.1164, 76.1134, 37.3576, 76.2689],
                "Ib": [40.4754, 29.7337, 15.9593, 30.2245],
            },
        ),
        (
            "small_gen_only",
            tr4.iec_60909_4_small_gen_only,
            2,
            {
                "Ik''": [1.9755, 39.5042],
                "ip": [5.2316, 104.1085],
                "Ib": [1.6071, 27.3470],
            },
        ),
        (
            "2gen",
            tr4.iec_60909_4_2gen,
            4,
            {
                "Ik''": [4.2821, 4.4280, 39.1090, 57.8129],
                "ip": [11.1157, 11.6306, 102.7821, 151.5569],
                "Ib": [3.6605, 3.7571, 28.3801, 45.3742],
            },
        ),
    ):
        ours = run_stab(exe, fn(), a.out_dir / name, "3ph", "max")
        md, rows = table(
            f"IEC TR 60909-4 '{name}', 3ph max",
            list(range(buses)),
            ours,
            ref,
            ["Ik''", "ip", "Ib"],
        )
        out_md.append(md)
        out_json[name] = rows

    # ---- tier 2b: pandapower on the same inputs ------------------------
    nets = {
        "ieee9": with_sc_data(pn.case9()),
        "ieee14": with_sc_data(pn.case14()),
        "example_simple": with_sc_data(pn.example_simple()),
        "example_multivoltage": with_sc_data(pn.example_multivoltage()),
    }
    summary = [
        "\n**pandapower on the same networks (max case)**\n",
        (
            "| network | fault | buses | max abs err Ik'' % | "
            "max abs err ip % | ours [s] |"
        ),
        "|---|---|---|---|---|---|",
    ]
    for name, n in nets.items():
        for fault in ("3ph", "2ph", "1ph"):
            try:
                res = run_pp(n, fault, "max")
            except Exception as e:  # noqa: BLE001  # pylint: disable=broad-except
                summary.append(
                    f"| {name} | {fault} | pandapower failed: "
                    f"{type(e).__name__}: {str(e)[:60]} | | | |"
                )
                continue
            ours = run_stab(exe, n, a.out_dir / name, fault, "max")
            buses = [b for b in res.index if b in ours and b >= 0]
            ek, ep, per_bus = [], [], []
            for b in buses:
                rv, ov = float(res.ikss_ka[b]), ours[b]["ikss_ka"]
                rp, op = float(res.ip_ka[b]), ours[b]["ip_ka"]
                if rv > 1e-6:
                    ek.append(abs(ov - rv) / rv * 100)
                if rp > 1e-6:
                    ep.append(abs(op - rp) / rp * 100)
                per_bus.append(
                    {
                        "bus": int(b),
                        "ikss_ours": ov,
                        "ikss_pp": rv,
                        "ip_ours": op,
                        "ip_pp": rp,
                    }
                )
            out_json[f"{name}_{fault}"] = per_bus
            summary.append(
                f"| {name} | {fault} | {len(buses)} | "
                f"{max(ek) if ek else math.nan:.4f} | "
                f"{max(ep) if ep else math.nan:.4f} | "
                f"{ours[-1]['seconds']:.3f} |"
            )
    out_md.append("\n".join(summary))
    a.out_dir.mkdir(parents=True, exist_ok=True)
    (a.out_dir / "comparison.json").write_text(json.dumps(out_json, indent=1))
    text = "\n".join(out_md)
    (a.out_dir / "comparison.md").write_text(text)
    print(text)
    return 0


if __name__ == "__main__":
    sys.exit(main())
