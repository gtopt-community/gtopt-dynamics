# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Write the one-bus gtopt-dynamics equivalent of the reduced-order SFR
model of Quiroz et al. (2022): GENCLS (``swing: power``) + TGOV1.

Mapping (f0 = 50 Hz, machine base M):

* H = K / M                         (K [MW s] kinetic energy)
* r = M / (KD f0)                   (KD [MW/Hz] primary-response gain)
* t1 t3 = Td, t1 + t3 = Tb, t2 = Tc (G(s) = (1 + Tc s)/(1 + Tb s + Td s^2)
                                     = (1 + t2 s)/((1 + t1 s)(1 + t3 s)))

The lost unit (LOST, 345 MW) sits on its own bus behind x = 0.001 p.u.
and trips at 1.0 s; the load is constant power (the reduced model has no
separate load damping: KD includes it).

Usage: python make_engine_case.py K KD TB TC TD [OUT_DIR]
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path

F0_HZ = 50.0
MBASE_MVA = 10000.0
LOSS_MW = 345.0
DEMAND_MW = 7000.0
NOTE = (
    "one-bus equivalent of the Quiroz et al. 2022 reduced SFR model "
    "(doi:10.3390/en15093384), parameters identified by fit_reduced.py "
    "from the digitized Fig. 19 record"
)


def lags(tb_s: float, td_s2: float) -> tuple[float, float]:
    """t1 >= t3 with t1 t3 = Td and t1 + t3 = Tb (real roots needed)."""
    disc = tb_s * tb_s - 4.0 * td_s2
    if disc < 0.0:
        raise ValueError(f"Tb^2 < 4 Td ({tb_s} s, {td_s2} s^2): complex lags")
    root = math.sqrt(disc)
    return 0.5 * (tb_s + root), 0.5 * (tb_s - root)


def write(
    k_mws: float, kd_mw_hz: float, tb_s: float, tc_s: float, td_s2: float, out: Path
) -> tuple[Path, Path]:
    """Write OUT/sen_q22.json and OUT/sen_q22.dyn.json."""
    t1, t3 = lags(tb_s, td_s2)
    net = {
        "options": {
            "name": "quiroz2022_sen_345mw",
            "s_base": MBASE_MVA,
            "f_base": F0_HZ,
        },
        "bus_array": [
            {"uid": 1, "name": "SEN", "type": "slack"},
            {"uid": 2, "name": "LOST_POI"},
        ],
        "generator_array": [
            {
                "uid": 1,
                "name": "SEN_SYNC",
                "bus": 1,
                "pgen": DEMAND_MW - LOSS_MW,
                "v_set": 1.0,
            },
            {"uid": 2, "name": "LOST", "bus": 2, "pgen": LOSS_MW},
        ],
        "demand_array": [
            {"uid": 1, "name": "SEN_DEMAND", "bus": 1, "p": DEMAND_MW, "q": 0},
        ],
        "line_array": [
            {
                "uid": 1,
                "name": "LOST_LINK",
                "bus_a": 2,
                "bus_b": 1,
                "r": 0.0,
                "x": 0.001,
            },
        ],
    }
    dyn = {
        "version": 2,
        "network": "sen_q22.json",
        "options": {"unmodeled_generator": "constant_power"},
        "gencls_array": [
            {
                "uid": 1,
                "name": "SEN_SYNC.gencls",
                "generator": 1,
                "mbase": MBASE_MVA,
                "h": k_mws / MBASE_MVA,
                "d": 0.0,
                "xdp": 0.0005,
                "swing": "power",
            },
        ],
        "tgov1_array": [
            {
                "uid": 1,
                "name": "SEN_SYNC.response",
                "generator": 1,
                "r": MBASE_MVA / (kd_mw_hz * F0_HZ),
                "t1": t1,
                "vmax": 2.0,
                "vmin": 0.0,
                "t2": tc_s,
                "t3": t3,
                "dt": 0.0,
            },
        ],
        "exp_load_array": [
            {
                "uid": 1,
                "name": "SEN_DEMAND.exp",
                "demand": 1,
                "np": 0.0,
                "nq": 0.0,
                "kpf": 0.0,
            },
        ],
        "event_array": [
            {
                "uid": 1,
                "name": "LOST_trip",
                "time": 1.0,
                "type": "generator_trip",
                "generator": 2,
            },
        ],
        "provenance_array": [
            {"array": arr, "uid": 1, "notes": [NOTE]}
            for arr in ("gencls_array", "tgov1_array")
        ],
    }
    out.mkdir(parents=True, exist_ok=True)
    paths = (out / "sen_q22.json", out / "sen_q22.dyn.json")
    for path, doc in zip(paths, (net, dyn), strict=True):
        path.write_text(json.dumps(doc, indent=2) + "\n", encoding="utf-8")
    return paths


if __name__ == "__main__":
    vals = [float(x) for x in sys.argv[1:6]]
    write(*vals, Path(sys.argv[6] if len(sys.argv) > 6 else "."))
