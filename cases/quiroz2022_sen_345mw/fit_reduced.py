# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Literature case: identify the reduced-order SFR model of Quiroz et al.
(2022) from the digitized 345 MW SEN record and compare with the
published parameters.

Usage: python fit_reduced.py [OUT_DIR]   (needs python/ on PYTHONPATH)
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

from gtopt_stability_calibration._calibrate import calibrate, evaluate_event
from gtopt_stability_calibration._reduced import ReducedParams, ReducedSimulator
from gtopt_stability_calibration._signals import read_measured
from gtopt_stability_calibration._spec import load_spec

HERE = Path(__file__).resolve().parent
LOSS_MW = 345.0
F_PRE_HZ = 49.88
#: starting point of the fit (the "typical" values the factors multiply)
START = ReducedParams(k_mws=50e3, kd_mw_hz=1000.0, tb_s=5.0, tc_s=1.0, td_s2=1.0)
#: Quiroz 2022, Table 6 (KD = 182.912 MW/0.1 Hz)
PUBLISHED = ReducedParams(
    k_mws=114.68e3,
    kd_mw_hz=1829.12,
    tb_s=241.151,
    tc_s=47.773,
    td_s2=26.757,
    ta_s=0.0002,
)
MAPPING = {"K": "k_mws", "KD": "kd_mw_hz", "Tb": "tb_s", "Tc": "tc_s", "Td": "td_s2"}


def main(out: Path) -> dict[str, object]:
    """Fit, compare, write OUT/summary.json and the calibration outputs."""
    spec = load_spec(HERE / "reduced_spec.json")
    ev = spec.events[0]
    meas = read_measured(ev)

    def sim_at(base: ReducedParams) -> ReducedSimulator:
        return ReducedSimulator(
            base=base, events={ev.name: (LOSS_MW, F_PRE_HZ)}, mapping=MAPPING
        )

    rows = {}
    _, pub = evaluate_event(sim_at(PUBLISHED), meas, ev, {})
    res = calibrate(spec, sim_at(START), progress=print)
    fit = {p.name: p.value * getattr(START, MAPPING[p.name]) for p in res.parameters}
    for name, r in (("publicado", pub), ("ajuste gtopt", res.after[0])):
        rows[name] = {
            "traj_rms_mhz": r.errors["traj_rms_mhz"],
            "traj_max_mhz": r.errors["traj_max_mhz"],
            "nadir_hz": F_PRE_HZ + r.simulated.nadir_dev_hz,
            "t_nadir_s": r.simulated.t_nadir_s,
            "rocof_hz_s": r.simulated.rocof_hz_s,
            "qss_hz": F_PRE_HZ + r.simulated.qss_dev_hz,
        }
    m = res.after[0].measured
    rows["registro"] = {
        "nadir_hz": F_PRE_HZ + m.nadir_dev_hz,
        "t_nadir_s": m.t_nadir_s,
        "rocof_hz_s": m.rocof_hz_s,
        "qss_hz": F_PRE_HZ + m.qss_dev_hz,
    }
    ident = res.ident_final.as_dict() if res.ident_final else {}
    summary: dict[str, object] = {
        "fitted": fit,
        "ci95": {
            p.name: [c * getattr(START, MAPPING[p.name]) for c in p.ci95]
            for p in res.parameters
            if p.ci95 is not None
        },
        "published": {k: getattr(PUBLISHED, v) for k, v in MAPPING.items()},
        "metrics": rows,
        "identifiability": ident,
    }
    out.mkdir(parents=True, exist_ok=True)
    (out / "summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    print(json.dumps(summary, indent=2))
    return summary


if __name__ == "__main__":
    main(Path(sys.argv[1] if len(sys.argv) > 1 else "out"))
