#!/usr/bin/env python3
"""Nordic test system (IEEE PES TR-19 V6, STEPSS/RAMSES data) -> gtopt-dynamics.

Reads the RAMSES files lf_<OP>.dat / dyn_<OP>.dat of the STEPSS Nordic case
(https://github.com/SPS-L/stepss-IEEE-Nordic-Test-system, Apache-2.0)
and writes
nordic_<op>.net.json and nordic_<op>.dyn.json:

- network: buses (vm / va from LFRESV), lines (ohm, uS -> p.u. on 100 MVA),
  transformers (% on SNOM -> p.u., ideal 1:N/100 at the TO bus), PV units,
  loads at the 20 kV buses, shunts.
- machines: round rotor (X'q given) -> GENROE, salient -> GENSAE, the
  RAMSES saturation m, n -> S(1.0) = m, S(1.2) = m 1.2^n.
- AVR + exciter (V6 Fig. 6): SEXS, K = G, TA/TB, TB, TE, [L3, L4].
- PSS: IEEEST, Kp s/(1 + s Tw) ((1 + s T1)/(1 + s T2))^2, speed input,
  limits [DVMIN, DVMAX].
- OEL (V6 Fig. 6, take-over "error signal substitution"): OEL2C at the
  take-over (LV) gate of SEXS, configured to reproduce the V6 timer:
  inverse time (f = 0, r = 1): timer rate IFD - ILIM, release at -L1;
  fixed time (f = 1, r = 0): rate 1 above ILIM, release at -L1 = 20 s.
  After the release the reference drops to ILIM (KRD = -1000 p.u./s) and
  the gate passes ILIM - IFD (KPOEL = 1), as V6.  The V6 dead band
  (0 for IFD - ILIM in [-0.1, 0], -1 below) is approximated by the rate
  clip [-1, ...] (cooling only).
- loads: exponential, P ~ V^1, Q ~ V^2 (V6).
- governors: none in nordic_<op>.dyn.json (constant mechanical power);
  the V6 hydro governors (TOR HYDRO_GENERIC1 of the North and Equivalent
  units, V6 §2.7-2.8, Table 14) are a side-car nordic_<op>.gov.dyn.json
  with a hygov_array (see hygov_record for the mapping and what does not
  map exactly).
- LTCs (DCTL LTC2, V6 §2.10 / Table 15): a separate side-car
  nordic_<op>.ltc.dyn.json with the ltc_array, merged with
  `--dyn nordic_<op>.dyn.json --dyn nordic_<op>.ltc.dyn.json`; without
  it the ratios stay fixed (the OEL-only case of docs/limitadores-
  excitacion.md).  TRFO record: N [%] at the TO (transmission) bus, the
  distribution bus is FROM = gtopt's bus_b, so a higher ratio lowers the
  controlled voltage (direction -1, the default for bus_b);
  NMIN..NMAX [%] over NBPOS positions -> tap_min, tap_max, tap_step;
  TOL -> deadband, VSETPOINT -> v_set, DELAY1 / DELAY2 -> delay_first /
  delay_next (timer "reset", V6).

Usage: make_case.py <stepss src dir> <A|B|B_plus_NNN> <out dir> [--net-only]
  B_plus_NNN (V6 §4, the Central load increased by NNN MW): the network
  from lf_B_plus_NNN.dat, the dynamic data of B (nordic_b.dyn.json is
  reused, and so is nordic_b.ltc.dyn.json: same line uids; --net-only
  writes only the network).
"""

import json
import math
import sys
from pathlib import Path

S_BASE = 100.0
# synchronous condensers (V6 report §2.3: "g13 is a synchronous condenser"):
# online at P = 0, so `active = true` states it (validator rule
# status.online_zero_mw)
CONDENSERS = {"g13"}


# every OEL2C field (the contract requires them); overridden per unit
OEL2C_DEFAULTS = {
    "kscale": 1.0,
    "troel": 0.0,
    "kact": 1.0,
    "c1": 2.0,
    "k1": 1.0,
    "taoel": 0.0,
    "kdoel": 0.0,
    "tdoel": 0.0,
    "tc1oel": 0.0,
    "tb1oel": 0.0,
    "tc2oel": 0.0,
    "tb2oel": 0.0,
    "kfb": 0.0,
}


def records(path):
    """RAMSES records: lists of tokens up to ';', comments dropped."""
    out, cur = [], []
    for line in Path(path).read_text(encoding="latin-1").splitlines():
        s = line.strip()
        if not s or s[0] in "#!%":
            continue
        for tok in s.replace("' '", "_").replace(";", " ; ").split():
            if tok == ";":
                if cur:
                    out.append(cur)
                cur = []
            else:
                cur.append(tok)
    return out


def num(t):
    return None if t == "*" else float(t)


def build(src, op):
    lf = records(Path(src) / f"lf_{op}.dat")
    dyn = records(Path(src) / f"dyn_{op.split('_')[0]}.dat")
    buses, uid = {}, {}
    vres = {}
    for r in lf:
        if r[0] == "BUS":
            buses[r[1]] = {
                "vnom": float(r[2]),
                "pl": float(r[3]),
                "ql": float(r[4]),
                "bs": float(r[5]),
                "gs": float(r[6]) if len(r) > 6 else 0.0,
            }
        elif r[0] == "LFRESV":
            vres[r[1]] = (float(r[2]), float(r[3]))
    for i, name in enumerate(buses, start=1):
        uid[name] = i
    slack = next(r[1] for r in lf if r[0] == "SLACK")
    net = {
        "options": {"name": f"nordic_{op}", "s_base": S_BASE, "f_base": 50.0},
        "bus_array": [],
        "line_array": [],
        "generator_array": [],
        "demand_array": [],
    }
    for name, b in buses.items():
        v, a = vres[name]
        rec = {
            "uid": uid[name],
            "name": name,
            "voltage": b["vnom"],
            "vm": v,
            "va_deg": math.degrees(a),
        }
        if b["bs"]:
            rec["b_shunt"] = b["bs"]
        if b["gs"]:
            rec["g_shunt"] = b["gs"]
        net["bus_array"].append(rec)
        if b["pl"] or b["ql"]:
            net["demand_array"].append(
                {
                    "uid": len(net["demand_array"]) + 1,
                    "name": f"L{name}",
                    "bus": uid[name],
                    "p": b["pl"],
                    "q": b["ql"],
                }
            )
    lid = 0
    for r in lf:
        if r[0] == "LINE":
            if len(r) > 8 and float(r[8]) == 0.0:
                continue
            vn = buses[r[2]]["vnom"]
            zb = vn * vn / S_BASE
            lid += 1
            net["line_array"].append(
                {
                    "uid": lid,
                    "name": r[1],
                    "bus_a": uid[r[2]],
                    "bus_b": uid[r[3]],
                    "r": float(r[4]) / zb,
                    "x": float(r[5]) / zb,
                    "b": 2.0 * float(r[6]) * 1e-6 * zb,
                }
            )
        elif r[0] == "TRFO":
            # TRFO name from to ctrl R X B N SNOM ...: % on SNOM
            sn = float(r[9])
            lid += 1
            net["line_array"].append(
                {
                    "uid": lid,
                    "name": r[1],
                    # V6 Fig. 3: from - X - ideal 1:n - to; gtopt's tap is
                    # the ideal t:1 at bus_a: bus_a = to, t = n
                    "bus_a": uid[r[3]],
                    "bus_b": uid[r[2]],
                    "r": float(r[5]) / 100.0 * S_BASE / sn,
                    "x": float(r[6]) / 100.0 * S_BASE / sn,
                    "b": float(r[7]) / 100.0 * sn / S_BASE,
                    "tap": float(r[8]) / 100.0,
                }
            )
    gens = {}
    for r in lf:
        if r[0] == "GENER":
            g = {
                "uid": len(net["generator_array"]) + 1,
                "name": r[1],
            }
            if r[1] in CONDENSERS:
                g["active"] = True  # online at 0 MW on purpose
            g.update(bus=uid[r[2]], pgen=float(r[4]), v_set=float(r[6]))
            if r[1] == slack:
                next(b for b in net["bus_array"] if b["uid"] == uid[r[2]])["type"] = (
                    "slack"
                )
            net["generator_array"].append(g)
            gens[r[1]] = g
    dynd = {
        "version": 2,
        "network": f"nordic_{op.lower()}.net.json",
        "genroe_array": [],
        "gensae_array": [],
        "sexs_array": [],
        "ieeest_array": [],
        "oel2c_array": [],
        "exp_load_array": [],
        "event_array": [],
    }
    govs = []
    for r in dyn:
        if r[0] != "SYNC_MACH":
            continue
        name = r[1]
        g = gens[name]
        snom, h, d = float(r[7]), float(r[9]), float(r[10])
        k = r.index("XT")
        xl, xd, xdp, xdpp, xq, xqp, xqpp = (num(t) for t in r[k + 1 : k + 8])
        m, n, ra, td0p, td0pp, tq0p, tq0pp = (num(t) for t in r[k + 8 : k + 15])
        mach = {
            "uid": g["uid"],
            "name": name,
            "generator": g["uid"],
            "mbase": snom,
            "h": h,
            "d": d,
            "xd": xd,
            "xq": xq,
            "xdp": xdp,
            "xdpp": xdpp,
            "xl": xl,
            "td0p": td0p,
            "td0pp": td0pp,
            "tq0pp": tq0pp,
            "s10": m,
            "s12": m * 1.2**n,
            "ra": ra,
        }
        if "TOR" in r and r[r.index("TOR") + 1] == "HYDRO_GENERIC1":
            govs.append(hygov_record(r, g["uid"], name))
        if xqp is not None:
            mach.update({"xqp": xqp, "tq0p": tq0p})
            dynd["genroe_array"].append(mach)
        else:
            dynd["gensae_array"].append(mach)
        e = r.index("EXC")
        x = [float(t) for t in r[e + 2 : e + 16]]
        iflim, _d, f, _s, _k1, _k2, l1, l2, gg, ta, tb, te, l3, l4 = x
        p = [float(t) for t in r[e + 16 : e + 25]]
        _spin, kpss, tw, t1, t2, t3, t4, dvmin, dvmax = p
        dynd["sexs_array"].append(
            {
                "uid": g["uid"],
                "name": f"AVR_{name}",
                "generator": g["uid"],
                "ta_tb": ta / tb,
                "tb": tb,
                "k": gg,
                "te": te,
                "emin": l3,
                "emax": l4,
            }
        )
        if kpss:
            dynd["ieeest_array"].append(
                {
                    "uid": g["uid"],
                    "name": f"PSS_{name}",
                    "generator": g["uid"],
                    **{f"a{i}": 0.0 for i in range(1, 7)},
                    "ks": kpss / tw,
                    "t5": tw,
                    "t6": tw,
                    "t1": t1,
                    "t2": t2,
                    "t3": t3,
                    "t4": t4,
                    "lsmax": dvmax,
                    "lsmin": dvmin,
                }
            )
        fixed = f > 0.5
        dynd["oel2c_array"].append(
            OEL2C_DEFAULTS
            | {
                "uid": g["uid"],
                "name": f"OEL_{name}",
                "generator": g["uid"],
                "position": 2,
                "itfpu": iflim,
                "ilim": iflim,
                "iinst": iflim + 10.0,
                "c2": 1.0,
                "k2": 0.0 if fixed else iflim,
                "vinvmin": -1.0,
                "vinvmax": 99.0,
                "fixedrd": 1.0 if fixed else 0.0,
                "fixedru": -1.0 if fixed else 0.0,
                "tfcl": -l1,
                "tmin": 0.0,
                "tmax": -l1 + l2,
                "kzru": 1e-6,
                "krd": -1000.0,
                "kru": 1000.0,
                "kpoel": 1.0,
                "kioel": 0.0,
                "voelmax1": 99.0,
                "voelmin1": -99.0,
                "voelmax2": 99.0,
                "voelmin2": -99.0,
                "voelmax3": 99.0,
                "voelmin3": -99.0,
            }
        )
    for dem in net["demand_array"]:
        dynd["exp_load_array"].append(
            {
                "uid": dem["uid"],
                "name": f"EXP_{dem['name']}",
                "demand": dem["uid"],
                "np": 1.0,
                "nq": 2.0,
            }
        )
    # V6 contingency: fault at 4032 at 1.0 s, cleared at 1.1 s by opening
    # line 4032-4044
    line = next(x for x in net["line_array"] if x["name"] == "4032-4044")
    dynd["event_array"] = [
        {
            "uid": 1,
            "name": "fault_4032",
            "time": 1.0,
            "type": "bus_fault",
            "bus": uid["4032"],
            "x": 1e-6,
        },
        {
            "uid": 2,
            "name": "clear_4032",
            "time": 1.1,
            "type": "clear_fault",
            "bus": uid["4032"],
        },
        {
            "uid": 3,
            "name": "trip_4032-4044",
            "time": 1.1,
            "type": "line_trip",
            "line": line["uid"],
        },
    ]
    return net, dynd, ltc_records(dyn, net, uid), {"hygov_array": govs}


def hygov_record(r, gen_uid, name):
    """V6 hydro governor + turbine (TOR HYDRO_GENERIC1, §2.7-2.8) as HYGOV.

    V6 (Fig. 15): e = (1 - w)/SIGMA + Po - P/(1 + TP s), PI KP + KI/s ->
    gate reference, servomotor 1/TSM with |dz/dt| <= LIMZDOT and z in
    [0, 1] (non-windup); turbine (Fig. 14): TW q' = 1 - (q/z)^2,
    Pm = q (q/z)^2 on Pnom, Tm = Pm/w.  HYGOV: e = nref - dw - R c,
    1/(1 + Tf s), PI (1 + Tr s)/(r Tr s) -> c (rate VELM, [GMIN, GMAX]),
    servo 1/(1 + Tg s) -> g, the same lossless turbine.  sigma * e_V6 is
    HYGOV's error with R = SIGMA (gate ~ power on Pnom in steady state:
    q = g, H = 1), so r = SIGMA/KP and Tr = KP/KI; at = Pnom/SNOM puts Pm
    on the machine base.  Not exact: (1) the droop feeds back the gate
    reference c instead of the electrical power filtered by 1/(1 + TP s)
    (TP = 2 s), (2) VELM limits dc/dt, V6 limits dz/dt, (3) Tf = 0.05 s
    is added (V6 has no speed filter), (4) HYGOV gives Pm, V6 Tm = Pm/w.
    """
    snom, pnom = float(r[7]), float(r[8])
    k = r.index("TOR")
    sigma, tp, qv, kp, ki, tsm, limzdot, tw = (float(t) for t in r[k + 2 : k + 10])
    del tp, qv  # power-measurement lag and Qv: no HYGOV counterpart (doc)
    return {
        "uid": gen_uid,
        "name": f"GOV_{name}",
        "generator": gen_uid,
        "r_perm": sigma,
        "r_temp": sigma / kp,
        "tr": kp / ki,
        "tf": 0.05,
        "tg": tsm,
        "velm": limzdot,
        "gmax": 1.0,
        "gmin": 0.0,
        "tw": tw,
        "at": pnom / snom,
        "dturb": 0.0,
        "qnl": 0.0,
    }


def ltc_records(dyn, net, uid):
    """The DCTL LTC2 records (V6 Table 15) as an ltc_array."""
    line_uid = {x["name"]: x["uid"] for x in net["line_array"]}
    out = []
    for r in dyn:
        if r[0] != "DCTL" or r[1] != "LTC2":
            continue
        # DCTL LTC2 CTL TRFO BUS DIR NMIN NMAX NBPOS TOL VSET DELAY1 DELAY2
        name, trfo, bus = r[2], r[3], r[4]
        nmin, nmax, npos = float(r[6]), float(r[7]), int(r[8])
        out.append(
            {
                "uid": len(out) + 1,
                "name": f"LTC_{name}",
                "line": line_uid[trfo],
                "bus": uid[bus],
                "v_set": float(r[10]),
                "deadband": float(r[9]),
                "tap_min": nmin / 100.0,
                "tap_max": nmax / 100.0,
                "tap_step": (nmax - nmin) / 100.0 / (npos - 1),
                "delay_first": float(r[11]),
                "delay_next": float(r[12]),
                "timer": "reset",
            }
        )
    return {"ltc_array": out}


def main():
    src, op, out = sys.argv[1], sys.argv[2].upper(), Path(sys.argv[3])
    op = op.replace("_PLUS_", "_plus_")
    net_only = "--net-only" in sys.argv[4:]
    net, dynd, ltc, gov = build(src, op)
    out.mkdir(parents=True, exist_ok=True)
    stem = f"nordic_{op.lower()}"
    (out / f"{stem}.net.json").write_text(
        json.dumps(net, indent=1) + "\n", encoding="utf-8"
    )
    if not net_only:
        (out / f"{stem}.dyn.json").write_text(
            json.dumps(dynd, indent=1) + "\n", encoding="utf-8"
        )
        (out / f"{stem}.ltc.dyn.json").write_text(
            json.dumps(ltc, indent=1) + "\n", encoding="utf-8"
        )
        (out / f"{stem}.gov.dyn.json").write_text(
            json.dumps(gov, indent=1) + "\n", encoding="utf-8"
        )


if __name__ == "__main__":
    main()
