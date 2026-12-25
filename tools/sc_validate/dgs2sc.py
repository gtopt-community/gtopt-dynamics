# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""The short-circuit side-car (``<name>.sc.json``) of a PowerFactory DGS.

Runs gtopt's ``pf2gtopt`` pipeline (``--pf2gtopt-root`` = a checkout's
``scripts`` dir) to get the repaired network and its uids, writes the
gtopt-dynamics ``<name>.net.json`` and adds the IEC 60909 data of the
DGS types:

* lines: ``TypLne`` ``rline0 / xline0`` give the zero-sequence ratios
  ``r0 = r · rline0 / rline``, ``x0 = x · xline0 / xline`` (untyped
  lines: the 3·z default of the engine);
* 2-winding transformers: ``TypTr2`` ``strn``, ``uktr`` (x_T), the vector
  group ``tr2cn_h + tr2cn_l`` and ``uk0tr / ur0tr`` (zero-sequence ratio
  to the positive one); the DGS has no earthing data, so stars marked
  YN are solidly earthed;
* 3-winding transformers: the three star legs (``pf2gtopt`` order h, m,
  l) with their windings' groups against the star and an
  ``sc_transformer3w`` record (pair reactances ``uktr3_*``);
* ``ElmSym`` / ``TypSym``: ``xdss``, ``x2sy``, ``x0sy``, ``rstr``,
  ``sgn``, ``ugn``, ``cosn`` (isolated star: the unit transformer
  carries the zero sequence);
* ``ElmGenstat``: full converters (``sgn``, P = ``pmax``, k = 1.1
  default); ``ElmAsm`` / ``TypAsmo``: asynchronous, ``aiazn`` as the
  locked-rotor ratio, ``nppol`` / 2 pole pairs.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path
from typing import Any


def _ratio(num: float, den: float) -> float | None:
    if den == 0.0 or num == 0.0:
        return None
    return num / den


def _group(cn: str) -> str:
    cn = (cn or "").strip().upper()
    return cn if cn in ("YN", "Y", "D", "ZN", "Z") else "YN"


def build(dgs_path: Path, out: Path, name: str) -> dict[str, Any]:
    # pylint: disable=import-outside-toplevel,too-many-locals,too-many-statements
    from pf2gtopt.dgs_reader import read_dgs
    from pf2gtopt.gtopt_writer import build_planning
    from pf2gtopt.network import extract_network
    from pf2gtopt.pf2gtopt import convert_options, writer_options
    from pf2gtopt.repairs import RepairOptions, repair_network
    from pf2gtopt.stab_network import build_stab_network

    opts: dict[str, Any] = {"input": str(dgs_path)}
    dgs = read_dgs(dgs_path)
    net = extract_network(dgs, convert_options(opts), xnet_pmax=99999.0)
    repaired = repair_network(net, RepairOptions(island="main"))
    _planning, maps = build_planning(net, writer_options(opts, name))
    stab = build_stab_network(net, maps, name, repairs=repaired.records())
    case = stab.case
    out.mkdir(parents=True, exist_ok=True)
    (out / f"{name}.net.json").write_text(json.dumps(case, indent=1) + "\n")

    in_case_line = {ln["uid"]: ln for ln in case.get("line_array", [])}
    in_case_gen = {g["uid"] for g in case.get("generator_array", [])}
    sc: dict[str, Any] = {
        "sc_line_array": [],
        "sc_transformer_array": [],
        "sc_transformer3w_array": [],
        "sc_machine_array": [],
    }
    t3_legs: dict[str, list[Any]] = {}
    for br in net.branches:
        if br.uid not in in_case_line:
            continue
        obj = dgs.get(br.pf_id)
        if obj is None:
            continue
        typ = dgs.deref(obj, "typ_id")
        ln = in_case_line[br.uid]
        r, x = float(ln.get("r", 0.0)), float(ln.get("x", 0.0))
        if br.pf_class == "ElmLne" and typ is not None and typ.cls == "TypLne":
            rr = _ratio(typ.real("rline0", 0.0), typ.real("rline", 0.0))
            xr = _ratio(typ.real("xline0", 0.0), typ.real("xline", 0.0))
            if xr is None:
                continue
            sc["sc_line_array"].append(
                {
                    "uid": br.uid,
                    "name": br.name,
                    "line": br.uid,
                    "r0": r * (rr if rr is not None else 3.0),
                    "x0": x * xr,
                }
            )
        elif br.pf_class == "ElmTr2" and typ is not None and typ.cls == "TypTr2":
            sn = typ.real("strn", 0.0) * max(obj.integer("ntnum", 1), 1)
            rec: dict[str, Any] = {
                "uid": br.uid,
                "name": br.name,
                "line": br.uid,
                "sn_mva": sn,
                "xt": typ.real("uktr", 0.0) / 100.0,
                "vector_group": _group(typ.text("tr2cn_h"))
                + _group(typ.text("tr2cn_l")).lower(),
            }
            uk0, uk = typ.real("uk0tr", 0.0), typ.real("uktr", 0.0)
            if uk0 > 0.0 and uk > 0.0:
                rec["x0"] = x * uk0 / uk
                rec["r0"] = r * (uk0 / uk)
            sc["sc_transformer_array"].append(rec)
        elif br.pf_class == "ElmTr3":
            t3_legs.setdefault(br.pf_id, []).append(br)

    for pf_id, legs in t3_legs.items():
        obj = dgs.get(pf_id)
        typ = dgs.deref(obj, "typ_id") if obj is not None else None
        if typ is None or len(legs) != 3:
            continue
        w = ("h", "m", "l")
        sn = [typ.real(f"strn3_{s}", 0.0) for s in w]
        # star of the zero- and positive-sequence pair reactances
        uh = typ.real("utrn3_h", 1.0)

        def star(vals: list[float], s_ref: list[float], uh: float = uh) -> list[float]:
            hm, ml, lh = (
                v / 100.0 * uh * uh / max(s, 1.0) for v, s in zip(vals, s_ref)
            )
            return [0.5 * (hm + lh - ml), 0.5 * (hm + ml - lh), 0.5 * (ml + lh - hm)]

        s_ref = [min(sn[0], sn[1]), min(sn[1], sn[2]), min(sn[2], sn[0])]
        x1 = star([typ.real(f"uktr3_{s}", 0.0) for s in w], s_ref)
        x0 = star([typ.real(k, 0.0) for k in ("uk0hm", "uk0ml", "uk0hl")], s_ref)
        has0 = all(typ.real(k, 0.0) > 0.0 for k in ("uk0hm", "uk0ml", "uk0hl"))
        for k, br in enumerate(legs):
            ln = in_case_line[br.uid]
            conn = _group(typ.text(f"tr3cn_{w[k]}"))
            # leg h: terminal = bus_a, star = bus_b; legs m, l: star = bus_a
            star_side = {"YN": "yn", "Y": "y", "D": "yn", "ZN": "yn", "Z": "y"}
            vg = (
                conn + star_side[conn]
                if k == 0
                else ("YN" if conn in ("YN", "D", "ZN") else "Y") + conn.lower()
            )
            rec = {
                "uid": br.uid,
                "name": br.name,
                "line": br.uid,
                "sn_mva": sn[k] if sn[k] > 0 else None,
                "vector_group": vg,
            }
            if has0 and abs(x1[k]) > 1e-9:
                f0 = x0[k] / x1[k]
                rec["x0"] = float(ln.get("x", 0.0)) * f0
                rec["r0"] = float(ln.get("r", 0.0)) * abs(f0)
            sc["sc_transformer_array"].append(
                {k2: v for k2, v in rec.items() if v is not None}
            )
        sc["sc_transformer3w_array"].append(
            {
                "uid": legs[0].uid,
                "name": obj.name if obj is not None else pf_id,
                "line_a": legs[0].uid,
                "line_b": legs[1].uid,
                "line_c": legs[2].uid,
                "x_ab": typ.real("uktr3_h", 0.0) / 100.0,
                "x_bc": typ.real("uktr3_m", 0.0) / 100.0,
                "x_ac": typ.real("uktr3_l", 0.0) / 100.0,
            }
        )

    n_mach = 0
    for unit in net.units:
        if unit.uid not in in_case_gen:
            continue
        obj = dgs.get(unit.pf_id)
        if obj is None:
            continue
        n_mach += 1
        rec = {"uid": unit.uid, "name": unit.name, "generator": unit.uid}
        if unit.pf_class == "ElmSym":
            typ = dgs.deref(obj, "typ_id")
            if typ is None:
                continue
            ng = max(obj.integer("ngnum", 1), 1)
            xdss = typ.real("xdss", 0.0)
            rec.update(
                kind="synchronous",
                sn_mva=typ.real("sgn", 0.0) * ng,
                un_kv=typ.real("ugn", 0.0) or None,
                xdpp=xdss if xdss > 0.0 else None,
                ra=typ.real("rstr", 0.0) or None,
                x2=typ.real("x2sy", 0.0) or None,
                cos_phi=typ.real("cosn", 0.0) or None,
            )
        elif unit.pf_class == "ElmGenstat":
            ng = max(obj.integer("ngnum", 1), 1)
            rec.update(
                kind="full_converter",
                sn_mva=obj.real("sgn", 0.0) * ng or unit.sn_mva or None,
                p_rated_mw=max(unit.pmax, 0.0) or None,
            )
        elif unit.pf_class == "ElmAsm":
            typ = dgs.deref(obj, "typ_id")
            ng = max(obj.integer("ngnum", 1), 1)
            rec.update(
                kind="asynchronous",
                sn_mva=(typ.real("sgn", 0.0) if typ else 0.0) * ng or None,
                lrc=(typ.real("aiazn", 0.0) if typ else 0.0) or None,
                pole_pairs=max(int((typ.real("nppol", 4.0) if typ else 4.0) // 2), 1),
                p_rated_mw=max(unit.pmax, 0.0) or None,
            )
        else:
            continue
        if not rec.get("sn_mva"):
            continue
        sc["sc_machine_array"].append({k: v for k, v in rec.items() if v is not None})
    for key in ("sc_line_array", "sc_transformer_array", "sc_machine_array"):
        for i, rec in enumerate(sc[key], start=1):
            rec["uid"] = i
    for i, rec in enumerate(sc["sc_transformer3w_array"], start=1):
        rec["uid"] = i
    for rec in sc["sc_transformer_array"] + sc["sc_line_array"]:
        for k in ("r0", "x0"):
            if k in rec and not math.isfinite(rec[k]):
                del rec[k]
    # one WSCR / CSCR group of every converter plant
    sc["scr_group_array"] = [{"uid": 1, "name": "all_converters", "machines": []}]
    (out / f"{name}.sc.json").write_text(json.dumps(sc, indent=1) + "\n")
    bus_kv = {b["uid"]: b.get("voltage", 0.0) for b in case.get("bus_array", [])}
    return {
        "buses": len(case.get("bus_array", [])),
        "lines": len(case.get("line_array", [])),
        "machines": n_mach,
        "sc_machines": len(sc["sc_machine_array"]),
        "bus_kv": bus_kv,
    }


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("dgs", type=Path)
    ap.add_argument("-o", "--out", type=Path, required=True)
    ap.add_argument("--name", default="CEN")
    ap.add_argument("--pf2gtopt-root", type=Path, required=True)
    a = ap.parse_args(argv)
    sys.path.insert(0, str(a.pf2gtopt_root))
    info = build(a.dgs, a.out, a.name)
    info.pop("bus_kv")
    print(json.dumps(info))
    return 0


if __name__ == "__main__":
    sys.exit(main())
