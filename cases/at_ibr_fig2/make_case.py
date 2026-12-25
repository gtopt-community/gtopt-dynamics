"""Write the AT IBR 2026 Figure 2 synthetic case (GFL ride-through).

AT IBR 2026 (CNE), Art. 4-1 b, Figure 2: the stay-connected zone of a
GFL IBR (T0 = 0, T1 = the NTSyCS Art. 5-40 clearing time, T2 = T1 +
20 ms, T3 = 1000 ms; 0 p.u. until T2, a ramp to 0.8 p.u. at T3, 0.8
p.u. after) and the over-voltage requirement (1.1 < V <= 1.2 p.u. for
at least 1 s).  T1 = 120 ms: a PCC at >= 200 kV (NTSyCS Art. 5-40 c).

- at_ibr_2026_gfl.prot.json: the protection library (data): the curve
  as one stage per 0.05 p.u. step (the upper corner of each step:
  never trips inside the zone, at most 54 ms late), the over-voltage
  stages (above 1.2 p.u. after one cycle, 20 ms), the frequency limits of a converter unit (NTSyCS Art. 3-10:
  stay connected 47.5 < f <= 51.5 Hz, beyond optional), |RoCoF| 2 Hz/s
  over 500 ms (NTSyCS Art. 3-10 c), the frequency stages delayed
  0.2 s (the angle jump of a fault makes a measured frequency spike) and the 25 deg phase jump
  (Art. 4-1 d).
- at_ibr_fig2.json: infinite source INF -- line X 0.25 -- PCC (220 kV)
  -- transformer X 0.1 -- LV (33 kV), REGC_B + REEC_D 80 MW (S 100).
- inside.dyn.json: a bolted fault at PCC cleared at T1 = 120 ms (inside
  the zone: REEC_D blocks the current below 0.1 p.u. -- momentary
  cessation -- and the plant stays connected).
- outside.dyn.json: the source at 0.5 p.u. for 1.2 s (|V(PCC)| between
  0.5 and 0.8 p.u., the plant's reactive current lifts it): outside the
  zone at the latest after t(0.8) = 1.0 s, so a stage trips the plant
  before the voltage returns.
Run from this directory: python make_case.py
"""

import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
T1, T3 = 0.120, 1.000  # [s]
T2 = T1 + 0.020


def t_of(v: float) -> float:
    """Allowed duration below v [p.u.] (Figure 2 ramp) [s]."""
    return T2 + ((T3 - T2) * v / 0.8)


LEVELS = [round(0.05 * k, 2) for k in range(1, 17)]
PROTECTION = {
    "ibr_protection_array": [
        {
            "uid": 1,
            "name": "rt_pv",
            "generator": 2,
            "bus": 2,
            "forming": "gfl",
            "uv_t": [round(t_of(v), 5) for v in LEVELS],
            "uv_v": LEVELS,
            "ov_t": [1.0, 0.02],
            "ov_v": [1.1, 1.2],
            "uf_t": [0.2],
            "uf_hz": [47.5],
            "of_t": [0.2],
            "of_hz": [51.5],
            "rocof_hz_s": 2.0,
            "rocof_delay": 0.5,
            "breaker_time": 0.0,
        }
    ]
}

NETWORK = {
    "options": {"name": "at_ibr_fig2", "s_base": 100, "f_base": 50},
    "bus_array": [
        {"uid": 1, "name": "INF", "type": "slack", "voltage": 220.0},
        {"uid": 2, "name": "PCC", "type": "pq", "voltage": 220.0},
        {"uid": 3, "name": "LV", "type": "pv", "voltage": 33.0},
    ],
    "line_array": [
        {"uid": 1, "name": "LINE", "bus_a": 2, "bus_b": 1, "r": 0.0, "x": 0.25},
        {"uid": 2, "name": "TR", "bus_a": 3, "bus_b": 2, "r": 0.0, "x": 0.1},
    ],
    "generator_array": [
        {"uid": 1, "name": "GINF", "bus": 1, "pgen": 0, "v_set": 1.0},
        {"uid": 2, "name": "PV", "bus": 3, "pgen": 80, "v_set": 1.02},
    ],
}

REGCB = {
    "uid": 1,
    "name": "PV",
    "generator": 2,
    "mbase": 100.0,
    "rrpwr": 10.0,
    "tg": 0.02,
    "tfltr": 0.02,
    "iqrmax": 999.0,
    "iqrmin": -999.0,
    "xe": 0.15,
    "re": 0.0,
    "te": 0.005,
    "rateflg": 0,
    "imax": 1.2,
}
REECD = {
    "uid": 1,
    "name": "REEC",
    "generator": 2,
    "pfflag": 0,
    "vflag": 1,
    "qflag": 0,
    "pqflag": 0,
    "vdip": 0.9,
    "vup": 1.1,
    "trv": 0.02,
    "dbd1": -0.05,
    "dbd2": 0.05,
    "kqv": 2.0,
    "iqh1": 1.1,
    "iql1": -1.1,
    "vref0": 0.0,
    "tp": 0.05,
    "qmax": 0.5,
    "qmin": -0.5,
    "vmax": 1.1,
    "vmin": 0.9,
    "kqp": 0.0,
    "kqi": 0.1,
    "kvp": 0.0,
    "kvi": 40.0,
    "vref1": 0.0,
    "tiq": 0.02,
    "dpmax": 99.0,
    "dpmin": -99.0,
    "pmax": 1.0,
    "pmin": 0.0,
    "imax": 1.2,
    "tpord": 0.02,
    "rc": 0.0,
    "xc": 0.0,
    "kc": 0.0,
    "tr1": 0.02,
    "ke": 0.0,
    # momentary cessation below 0.1 p.u., released 20 ms after recovery
    "vblkl": 0.1,
    "vblkh": 99.0,
    "tblkdelay": 0.02,
}

EVENTS = {
    "inside": [
        {
            "uid": 1,
            "name": "fault",
            "time": 0.5,
            "type": "bus_fault",
            "bus": 2,
            "x": 1e-4,
        },
        {"uid": 2, "name": "clear", "time": 0.5 + T1, "type": "clear_fault", "bus": 2},
    ],
    "outside": [
        {
            "uid": 1,
            "name": "dip",
            "time": 0.5,
            "type": "source_voltage",
            "bus": 1,
            "value": 0.5,
        },
        {
            "uid": 2,
            "name": "back",
            "time": 1.7,
            "type": "source_voltage",
            "bus": 1,
            "value": 1.0,
        },
    ],
}


def dyn_of(case: str) -> dict:
    return {
        "network": "at_ibr_fig2.json",
        "gencls_array": [
            {"uid": 1, "name": "INFS", "generator": 1, "h": 0.0, "xdp": 0.0001}
        ],
        "regcb_array": [REGCB],
        "reecd_array": [REECD],
        "event_array": EVENTS[case],
        "protection_files": ["at_ibr_2026_gfl.prot.json"],
    }


# Short-circuit side-car: the plant (100 MVA rating) with its POI at the
# 220 kV PCC (bus 2), where the protection measures; without it --scr
# takes the plant's 33 kV bus.
SC = {
    "sc_machine_array": [
        {
            "uid": 1,
            "name": "PV",
            "generator": 2,
            "kind": "full_converter",
            "sn_mva": 100.0,
            "p_rated_mw": 100.0,
            "poi": 2,
        }
    ]
}


def main() -> None:
    files = {
        "at_ibr_fig2.sc.json": SC,
        "at_ibr_2026_gfl.prot.json": PROTECTION,
        "at_ibr_fig2.json": NETWORK,
        **{f"{c}.dyn.json": dyn_of(c) for c in EVENTS},
    }
    for name, data in files.items():
        (HERE / name).write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
