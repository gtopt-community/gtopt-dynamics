"""Write the gtopt-dynamics inputs of the Dynawo WECC PV voltage-source
examples (Dynawo v1.8.0, MPL-2.0, examples/DynaSwing/WECC/PV/
WECCPVVoltageSource2 = REPC_A + REEC_B + REGC_B, WECCPVVoltageSource4 =
REPC_A + REEC_B + REGC_C) and, with --dynawo, the reference columns.

Network: infinite bus INF -- line X 0.3 -- HV (PCC) -- transformer
X 0.15 (Dynawo XMvHvPu) -- LV (the converter terminal; Dynawo
XLvTrPu = 0, ConverterLVControl).  Events: INF at 0.5 p.u. from 4 to
8 s, at 1.01 p.u. frequency (50.5 Hz) from 16 to 16.5 s.

Usage (from this directory):
  python make_case.py [--dynawo <release dir>]
"""

import argparse
import csv
import json
import math
from pathlib import Path

HERE = Path(__file__).resolve().parent
W_NOM = 2.0 * math.pi * 50.0  # rad/s (Dynawo SystemBase.fNom = 50 Hz)

NETWORK = {
    "options": {"name": "dynawo_weccpv_vsource", "s_base": 100, "f_base": 50},
    "bus_array": [
        {"uid": 1, "name": "INF", "type": "slack"},
        {"uid": 2, "name": "HV", "type": "pq"},
        {"uid": 3, "name": "LV", "type": "pv"},
    ],
    "line_array": [
        {"uid": 1, "name": "LINE", "bus_a": 2, "bus_b": 1, "r": 0.0, "x": 0.3},
        {"uid": 2, "name": "TR", "bus_a": 3, "bus_b": 2, "r": 0.0, "x": 0.15},
    ],
    "generator_array": [
        {"uid": 1, "name": "GINF", "bus": 1, "pgen": 0, "v_set": 1.0},
        # P0 = 0.7, Q0(PCC) = 0.2 p.u.: |V_LV| = 1.0708596 p.u.
        {"uid": 2, "name": "PV", "bus": 3, "pgen": 70, "v_set": 1.0708596},
    ],
}

EVENTS = [
    {
        "uid": 1,
        "name": "u_dip",
        "time": 4.0,
        "type": "source_voltage",
        "bus": 1,
        "value": 0.5,
    },
    {
        "uid": 2,
        "name": "u_back",
        "time": 8.0,
        "type": "source_voltage",
        "bus": 1,
        "value": 1.0,
    },
    {
        "uid": 3,
        "name": "f_up",
        "time": 16.0,
        "type": "source_frequency",
        "bus": 1,
        "value": 50.5,
    },
    {
        "uid": 4,
        "name": "f_back",
        "time": 16.5,
        "type": "source_frequency",
        "bus": 1,
        "value": 50.0,
    },
]

# photovoltaics_* of WECCPVVSource.par -> gtopt fields
REPCA = {
    "uid": 1,
    "name": "PPC",
    "generator": 2,
    "busr": 2,
    "line": 1,
    "vcflag": 0,
    "refflag": 1,
    "fflag": 1,
    "tfltr": 0.04,
    "kp": 0.1,
    "ki": 1.5,
    "tft": 1e-5,
    "tfv": 0.1,
    "vfrz": 0.0,
    "rc": 0.0,
    "xc": 0.0,
    "kc": 0.0,
    "emax": 999.0,
    "emin": -999.0,
    "dbd1": -0.01,
    "dbd2": 0.01,
    "qmax": 0.4,
    "qmin": -0.4,
    "kpg": 0.05,
    "kig": 2.36,
    "tp": 0.04,
    "fdbd1": -0.004,
    "fdbd2": 1.0,
    "femax": 999.0,
    "femin": -999.0,
    "pmax": 1.0,
    "pmin": 0.0,
    "tg": 0.1,
    "ddn": 20.0,
    "dup": 0.001,
    "vref": 0.0,
}
REECB = {
    "uid": 1,
    "name": "REEC",
    "generator": 2,
    "pfflag": 0,
    "vflag": 1,
    "qflag": 1,
    "pqflag": 0,
    "vdip": 0.9,
    "vup": 1.1,
    "trv": 0.02,
    "dbd1": -0.1,
    "dbd2": 0.1,
    "kqv": 2.0,
    "iqh1": 2.0,
    "iql1": -2.0,
    "vref0": 1.0,
    "tp": 0.04,
    "qmax": 0.4,
    "qmin": -0.4,
    "vmax": 1.1,
    "vmin": 0.9,
    "kqp": 1.0,
    "kqi": 0.5,
    "kvp": 1.0,
    "kvi": 1.0,
    "tiq": 0.02,
    "dpmax": 999.0,
    "dpmin": -999.0,
    "pmax": 1.0,
    "pmin": 0.0,
    "imax": 1.05,
    "tpord": 0.02,
}
# the PLL in rad/s per p.u. (EPRI): Dynawo's per-unit gains times w_nom
PLL = {
    "kppll": 3.0 * W_NOM,
    "kipll": 20.0 * W_NOM,
    "wmax": 0.5 * W_NOM,  # OmegaMaxPu 1.5
    "wmin": -0.5 * W_NOM,  # OmegaMinPu 0.5
}
REGC_COMMON = {
    "uid": 1,
    "name": "PV",
    "generator": 2,
    "mbase": 100.0,
    "rrpwr": 10.0,
    "tfltr": 0.02,
    "iqrmax": 20.0,
    "iqrmin": -20.0,
    "xe": 0.1,
    "re": 0.0,
    "te": 0.005,
    "rateflg": 0,
    # the current limit is REEC_B's (IMaxPu 1.05); Dynawo's REGC has none
    "imax": 99.0,
    "vdip": 0.01,
}
CASES = {
    "vs2_regcb": ("regcb_array", {**REGC_COMMON, "tg": 0.2, "frame": "pll", **PLL}),
    "vs4_regcc": ("regcc_array", {**REGC_COMMON, "kip": 3.0, "kii": 20.0, **PLL}),
}
EXAMPLE = {"vs2_regcb": "WECCPVVoltageSource2", "vs4_regcc": "WECCPVVoltageSource4"}
PREFIX = "WECCPVVSource_photovoltaics_"
COLUMNS = {
    "t": "time",
    "p_hv": PREFIX + "HvMeasurements_PPu",
    "q_hv": PREFIX + "HvMeasurements_QPu",
    "u_hv": PREFIX + "HvMeasurements_UPu",
    "p_lv": PREFIX + "LvMeasurements_PPu",
    "q_lv": PREFIX + "LvMeasurements_QPu",
    "u_lv": PREFIX + "LvMeasurements_UPu",
    "w_pll": PREFIX + "pll_omegaPLLPu",
}


def dyn_of(case: str) -> dict:
    array, regc = CASES[case]
    return {
        "network": "dynawo_weccpv_vsource.json",
        "gencls_array": [
            {"uid": 1, "name": "INFS", "generator": 1, "h": 0.0, "xdp": 0.0001}
        ],
        array: [regc],
        "reecb_array": [REECB],
        "repca_array": [REPCA],
        "event_array": EVENTS,
    }


def write_reference(dynawo: Path, case: str) -> None:
    src = (
        dynawo
        / "examples/DynaSwing/WECC/PV"
        / EXAMPLE[case]
        / "reference/outputs/curves/curves.csv"
    )
    with src.open(encoding="utf-8") as f:
        rows = list(csv.DictReader(f, delimiter=";"))
    with (HERE / "reference" / f"dynawo_{case}.csv").open(
        "w", encoding="utf-8", newline=""
    ) as f:
        w = csv.writer(f)
        w.writerow(COLUMNS)
        for r in rows:
            w.writerow([r[c] for c in COLUMNS.values()])


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--dynawo", type=Path, help="Dynawo v1.8.0 release dir")
    args = ap.parse_args()
    (HERE / "dynawo_weccpv_vsource.json").write_text(
        json.dumps(NETWORK, indent=2) + "\n", encoding="utf-8"
    )
    for case in CASES:
        (HERE / f"{case}.dyn.json").write_text(
            json.dumps(dyn_of(case), indent=2) + "\n", encoding="utf-8"
        )
        if args.dynawo:
            write_reference(args.dynawo, case)


if __name__ == "__main__":
    main()
