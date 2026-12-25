# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Aggregate identification on three recorded SEN events of June 2021
(Quiroz et al. 2022, 2023; records digitized from the papers).

Model: the reduced SFR model (K, KD, G(s) = (1 + Tc s)/(1 + Tb s + Td s^2)).
Inertia K depends on the dispatch of the day, so each event has its own
K; the primary-response dynamics (KD, Tb, Tc, Td) are shared: they are
what a group-level controller calibration can transfer to a case.

1. joint fit of E2 (263 MW) and E3 (345 MW);
2. leave-one-out: fit the shared parameters on one event, then predict
   the other with only its K fitted on the first 1.5 s (inertial phase);
3. E1 (387 MW, two-stage record) is held out: K from its first 1.5 s,
   the first 11 s predicted with the shared parameters.

Usage: python fit_events.py [OUT_DIR]   (python/ on PYTHONPATH)
"""

from __future__ import annotations

import dataclasses
import json
import sys
from collections.abc import Mapping
from pathlib import Path
from typing import Any

from gtopt_stability_calibration._calibrate import CalibrationResult, calibrate
from gtopt_stability_calibration._reduced import ReducedParams, ReducedSimulator
from gtopt_stability_calibration._signals import Trace
from gtopt_stability_calibration._spec import EventSpec, spec_from_dict

HERE = Path(__file__).resolve().parent
REF = HERE / "reference"
Q22 = HERE.parent / "quiroz2022_sen_345mw" / "reference"
START = ReducedParams(k_mws=50e3, kd_mw_hz=1000.0, tb_s=5.0, tc_s=1.0, td_s2=1.0)
SHARED = {"KD": "kd_mw_hz", "Tb": "tb_s", "Tc": "tc_s", "Td": "td_s2"}

#: name -> (record, time column, t_event [s of the record], loss [MW],
#: window [s], quasi-steady window [s], context)
EVENTS: dict[str, dict[str, Any]] = {
    "E1": {
        "measured": str(REF / "quiroz2023_event1_2021-06-09.csv"),
        "time_column": "t_s_of_day_local",
        "t_event_record": 65609.6,
        "loss_mw": 387.0,
        "window_s": [-1.0, 11.0],
        "qss": [9.0, 11.0],
        "context": {
            "date": "2021-06-09 18:13:30",
            "loss_mw": 387,
            "note": "two-stage record: second drop at +12 s",
        },
    },
    "E2": {
        "measured": str(REF / "quiroz2023_event2_2021-06-10.csv"),
        "time_column": "t_s_of_day_local",
        "t_event_record": 66762.9,
        "loss_mw": 263.0,
        "window_s": [-1.0, 20.0],
        "qss": [17.0, 20.0],
        "context": {
            "date": "2021-06-10 18:32:43 (figure; table: 18:43)",
            "loss_mw": 263,
        },
    },
    "E3": {
        "measured": str(Q22 / "quiroz2022_fig19_filtered.csv"),
        "time_column": "t",
        "t_event_record": 0.0,
        "loss_mw": 345.0,
        "window_s": [-1.0, 11.8],
        "qss": [10.0, 11.8],
        "context": {"date": "2021-06-25 15:15", "loss_mw": 345},
    },
}


class EventSimulator(ReducedSimulator):
    """K_<event> acts only on its event; the shared names on all."""

    def simulate(self, values: Mapping[str, float], ev: EventSpec) -> Trace:
        vals = {k: v for k, v in values.items() if not k.startswith("K_")}
        if f"K_{ev.name}" in values:
            vals["K"] = values[f"K_{ev.name}"]
        return super().simulate(vals, ev)


def _param(name: str, fld: str) -> dict[str, Any]:
    return {
        "name": name,
        "lower": 0.1,
        "upper": 10.0,
        "prior_sigma": 2.0,
        "unit": fld,
        "targets": [{"array": "reduced", "field": fld}],
    }


def _spec(
    fit: list[str],
    validate: list[str],
    k_only: bool,
    window: tuple[float, float] | None = None,
) -> Any:
    names = fit + validate
    params = [_param(f"K_{e}", "k_mws") for e in names]
    if not k_only:
        params += [_param(n, f) for n, f in SHARED.items()]
    events = []
    for e in names:
        d = EVENTS[e]
        events.append(
            {
                "name": e,
                "measured": d["measured"],
                "time_column": d["time_column"],
                "t_event_record": d["t_event_record"],
                "window_s": list(window or d["window_s"]),
                "role": "fit" if e in fit else "validate",
                "weights": {
                    "qss_window_s": d["qss"]
                    if window is None
                    else [window[1] - 0.5, window[1]],
                    "traj_sigma_hz": 0.005,
                },
                "context": d["context"],
            }
        )
    doc = {
        "name": "sen_2021_events",
        "source": "Quiroz 2022/2023 records",
        "case": [],
        "base_dyn": __file__,
        "parameters": params,
        "events": events,
        "options": {"regularization": 0.001, "max_iter": 60, "fd_step": 0.001},
    }
    return spec_from_dict(doc, HERE)


def _sim(base: ReducedParams) -> EventSimulator:
    return EventSimulator(
        base=base,
        events={k: (v["loss_mw"], 50.0) for k, v in EVENTS.items()},
        mapping={"K": "k_mws", **SHARED},
    )


def _values(res: CalibrationResult, base: ReducedParams) -> dict[str, float]:
    out = {}
    for p in res.parameters:
        fld = "k_mws" if p.name.startswith("K_") else SHARED[p.name]
        out[p.name] = p.value * getattr(base, fld)
    return out


def _errors(res: CalibrationResult) -> dict[str, dict[str, float]]:
    return {
        a.name: {
            "role": a.role,
            "traj_rms_mhz_before": b.errors["traj_rms_mhz"],
            "traj_rms_mhz_after": a.errors["traj_rms_mhz"],
            **{f"{k}_after": v for k, v in a.errors.items() if k.startswith("err_")},
            **{f"{k}_before": v for k, v in b.errors.items() if k.startswith("err_")},
            "measured": dataclasses.asdict(a.measured),
            "simulated_after": dataclasses.asdict(a.simulated),
        }
        for b, a in zip(res.before, res.after, strict=True)
    }


def _predict(shared_fit: dict[str, float], event: str) -> dict[str, Any]:
    """K of *event* from its first 1.5 s, then the full window predicted."""
    base = dataclasses.replace(START, **{SHARED[n]: shared_fit[n] for n in SHARED})
    k_res = calibrate(
        _spec([event], [], True, (-1.0, 1.5)), _sim(base), progress=lambda _m: None
    )
    k_val = _values(k_res, base)[f"K_{event}"]
    base_k = dataclasses.replace(base, k_mws=k_val)
    spec_ev = _spec([event], [], True)
    full = calibrate(
        dataclasses.replace(
            spec_ev,
            parameters=[dataclasses.replace(p, fixed=True) for p in spec_ev.parameters],
        ),
        _sim(base_k),
        progress=lambda _m: None,
    )
    return {"K_mws": k_val, "errors": _errors(full)[event]}


def main(out: Path) -> dict[str, Any]:
    """Run the three steps and write OUT/summary.json."""
    joint = calibrate(_spec(["E2", "E3"], [], False), _sim(START), progress=print)
    summary: dict[str, Any] = {
        "joint": {
            "values": _values(joint, START),
            "errors": _errors(joint),
            "ci95": {p.name: p.ci95 for p in joint.parameters},
            "identifiability": (
                joint.ident_final.as_dict() if joint.ident_final else None
            ),
        },
        "loo": {},
    }
    for fit_ev, held in (("E3", "E2"), ("E2", "E3")):
        r = calibrate(_spec([fit_ev], [], False), _sim(START), progress=print)
        vals = _values(r, START)
        summary["loo"][f"fit_{fit_ev}_predict_{held}"] = {
            "values": vals,
            "fit_errors": _errors(r)[fit_ev],
            "prediction": _predict(vals, held),
        }
    summary["E1_prediction"] = _predict(summary["joint"]["values"], "E1")
    out.mkdir(parents=True, exist_ok=True)
    (out / "summary.json").write_text(
        json.dumps(summary, indent=2, default=str), encoding="utf-8"
    )
    print(json.dumps(summary, indent=2, default=str))
    return summary


if __name__ == "__main__":
    main(Path(sys.argv[1] if len(sys.argv) > 1 else "out"))
