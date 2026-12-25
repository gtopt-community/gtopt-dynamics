# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Calibrated side-car, provenance and the report.

The calibrated side-car is the base side-car with the estimated
parameters applied.  Every record a calibrated parameter changed gets
its ``provenance_array`` entry updated (created when missing):

* ``fallback_source`` = ``calibrated(<fit events>): <spec source>``,
  followed by the previous source after ``; previously: ``;
* the calibrated fields leave ``fallback_params`` (they are no longer
  typical);
* one ``notes`` line per field: typical value, calibrated value, the
  95 % interval and the held-out events.

Parameters that stayed typical are listed in the report with the reason
(not estimable / fixed input); their records keep their provenance.
"""

from __future__ import annotations

import csv
import json
import math
from pathlib import Path
from typing import Any

from gtopt_stability_calibration._calibrate import CalibrationResult, EventResult
from gtopt_stability_calibration._engine import apply_parameters, target_records


def calibrated_tag(res: CalibrationResult) -> str:
    """``calibrated(<fit events>)``."""
    return "calibrated(" + ",".join(e.name for e in res.spec.events_with("fit")) + ")"


def calibrated_sidecar(  # pylint: disable=too-many-locals
    res: CalibrationResult, base: dict[str, Any]
) -> dict[str, Any]:
    """The base side-car with the estimated parameters and provenance."""
    est = [p for p in res.parameters if p.estimated]
    values = {p.name: p.value for p in est}
    params = [p for p in res.spec.parameters if p.name in values]
    doc = apply_parameters(base, params, values)
    prov = doc.setdefault("provenance_array", [])
    index = {(e.get("array"), e.get("uid")): e for e in prov}
    tag = calibrated_tag(res)
    held = [e.name for e in res.spec.events_with("validate")]
    src = f"{tag}: {res.spec.source}" if res.spec.source else tag
    by_name = {p.name: p for p in res.parameters}
    for sp in params:
        pr = by_name[sp.name]
        for t in sp.targets:
            for rec in target_records(base, t):
                key = (t.array, rec.get("uid"))
                ent = index.get(key)
                if ent is None:
                    ent = {"array": t.array, "uid": rec.get("uid")}
                    prov.append(ent)
                    index[key] = ent
                old = ent.get("fallback_source", "")
                if not str(old).startswith(tag):
                    ent["fallback_source"] = src + (
                        f"; previously: {old}" if old else ""
                    )
                fp = [f for f in ent.get("fallback_params", []) if f != t.field]
                if "fallback_params" in ent:
                    ent["fallback_params"] = fp
                new = next(
                    r for r in target_records(doc, t) if r.get("uid") == rec.get("uid")
                )[t.field]
                ci = (
                    f", 95 % [{_fmt(sp, pr.ci95[0], rec, t.field)}, "
                    f"{_fmt(sp, pr.ci95[1], rec, t.field)}]"
                    if pr.ci95
                    else ""
                )
                note = (
                    f"{t.field}: {float(rec[t.field]):.6g} -> {float(new):.6g}"
                    f" ({sp.name} = {pr.value:.4g}{ci}; held-out events: "
                    f"{', '.join(held) or 'none'})"
                )
                ent.setdefault("notes", []).append(note)
    return doc


def _fmt(sp: Any, v: float, rec: dict[str, Any], fieldname: str) -> str:
    if sp.mode == "scale":
        return f"{float(rec[fieldname]) * v / sp.typical:.6g}"
    return f"{v:.6g}"


def _row(e: EventResult) -> dict[str, Any]:
    m, s = e.measured, e.simulated
    return {
        "event": e.name,
        "role": e.role,
        "nadir_dev_meas_hz": m.nadir_dev_hz,
        "nadir_dev_sim_hz": s.nadir_dev_hz,
        "t_nadir_meas_s": m.t_nadir_s,
        "t_nadir_sim_s": s.t_nadir_s,
        "rocof_meas_hz_s": m.rocof_hz_s,
        "rocof_sim_hz_s": s.rocof_hz_s,
        "qss_dev_meas_hz": m.qss_dev_hz,
        "qss_dev_sim_hz": s.qss_dev_hz,
        "traj_rms_mhz": e.errors.get("traj_rms_mhz", math.nan),
        "traj_max_mhz": e.errors.get("traj_max_mhz", math.nan),
        "cost": e.cost,
    }


def write_outputs(
    res: CalibrationResult, out: Path, base: dict[str, Any] | None = None
) -> dict[str, Path]:
    """``calibration.json``, ``events.csv``, ``parameters.csv``,
    ``report.md`` and (with *base*) ``calibrated.dyn.json`` in *out*."""
    out.mkdir(parents=True, exist_ok=True)
    paths: dict[str, Path] = {}
    rows = [{"stage": "typical", **_row(e)} for e in res.before] + [
        {"stage": "calibrated", **_row(e)} for e in res.after
    ]
    paths["events"] = out / "events.csv"
    with paths["events"].open("w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    prow = [
        {
            "parameter": p.name,
            "group": p.group,
            "mode": p.mode,
            "unit": p.unit,
            "typical": p.typical,
            "calibrated": p.value,
            "estimated": p.estimated,
            "ci95_low": p.ci95[0] if p.ci95 else "",
            "ci95_high": p.ci95[1] if p.ci95 else "",
            "reason": p.reason,
        }
        for p in res.parameters
    ]
    paths["parameters"] = out / "parameters.csv"
    with paths["parameters"].open("w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=list(prow[0]))
        w.writeheader()
        w.writerows(prow)
    summary = {
        "name": res.spec.name,
        "tag": calibrated_tag(res),
        "source": res.spec.source,
        "parameters": prow,
        "events": rows,
        "identifiability_typical": res.ident_typical.as_dict(),
        "identifiability_final": res.ident_final.as_dict() if res.ident_final else None,
        "lm": None
        if res.lm is None
        else {
            "message": res.lm.message,
            "iterations": res.lm.iterations,
            "evaluations": res.lm.evaluations,
            "cost_history": res.lm.history,
        },
        "runs": res.runs,
        "notes": res.notes,
    }
    paths["json"] = out / "calibration.json"
    paths["json"].write_text(json.dumps(summary, indent=1) + "\n", encoding="utf-8")
    paths["report"] = out / "report.md"
    paths["report"].write_text(report_markdown(res), encoding="utf-8")
    if base is not None:
        paths["sidecar"] = out / "calibrated.dyn.json"
        paths["sidecar"].write_text(
            json.dumps(calibrated_sidecar(res, base), indent=1, ensure_ascii=False)
            + "\n",
            encoding="utf-8",
        )
    return paths


def report_markdown(res: CalibrationResult) -> str:
    """The report tables (Spanish headings, units on every value)."""
    held = ", ".join(e.name for e in res.spec.events_with("validate")) or "ninguno"
    lines = [
        f"# Calibración {res.spec.name}",
        "",
        f"Etiqueta: `{calibrated_tag(res)}`; eventos de validación (no "
        f"ajustados): {held}.",
        "",
        "## Parámetros",
        "",
        "| parámetro | grupo | típico | calibrado | IC 95 % | estado |",
        "|---|---|---:|---:|---|---|",
    ]
    for p in res.parameters:
        unit = f" {p.unit}" if p.unit else ""
        ci = f"[{p.ci95[0]:.4g}, {p.ci95[1]:.4g}]{unit}" if p.ci95 else "—"
        state = "estimado" if p.estimated else f"típico ({p.reason})"
        lines.append(
            f"| `{p.name}` | {p.group} | {p.typical:.4g}{unit} | "
            f"{p.value:.4g}{unit} | {ci} | {state} |"
        )
    lines += [
        "",
        "## Eventos: medido vs simulado",
        "",
        "Desviaciones respecto de la frecuencia de cada traza en el instante"
        " del evento.",
        "",
        "| evento | rol | etapa | Δnadir med / sim [Hz] | t nadir med / sim [s] |"
        " RoCoF med / sim [Hz/s] | Δf cuasi-est. med / sim [Hz] |"
        " RMS / máx trayectoria [mHz] |",
        "|---|---|---|---|---|---|---|---|",
    ]
    for stage, evs in (("típico", res.before), ("calibrado", res.after)):
        for e in evs:
            m, s = e.measured, e.simulated
            lines.append(
                f"| {e.name} | {e.role} | {stage} | {m.nadir_dev_hz:+.3f} / "
                f"{s.nadir_dev_hz:+.3f} | {m.t_nadir_s:.2f} / {s.t_nadir_s:.2f} | "
                f"{m.rocof_hz_s:+.3f} / {s.rocof_hz_s:+.3f} | "
                f"{m.qss_dev_hz:+.3f} / {s.qss_dev_hz:+.3f} | "
                f"{e.errors.get('traj_rms_mhz', math.nan):.1f} / "
                f"{e.errors.get('traj_max_mhz', math.nan):.1f} |"
            )
    it = res.ident_typical
    lines += [
        "",
        "## Identificabilidad (Brun et al. 2001)",
        "",
        f"En los valores típicos: número de condición de J {it.condition:.3g},"
        f" gamma del conjunto estimable {it.gamma:.3g}.",
        "",
        "| parámetro | δ_msqr | decisión |",
        "|---|---:|---|",
    ]
    for j, n in enumerate(it.names):
        dec = "estimable" if j in it.estimable else it.rejected.get(j, "")
        lines.append(f"| `{n}` | {it.importance[j]:.3g} | {dec} |")
    if res.ident_final is not None and res.ident_final.estimable:
        f = res.ident_final
        names = [f.names[i] for i in f.estimable]
        lines += [
            "",
            "Correlación de los estimados en el óptimo:",
            "",
            "| | " + " | ".join(f"`{n}`" for n in names) + " |",
            "|---|" + "---:|" * len(names),
        ]
        for i, n in enumerate(names):
            lines.append(
                f"| `{n}` | "
                + " | ".join(f"{f.correlation[i, k]:+.2f}" for k in range(len(names)))
                + " |"
            )
    if res.lm is not None:
        lines += [
            "",
            f"Optimizador: {res.lm.message}; {res.lm.iterations} iteraciones, "
            f"{res.lm.evaluations} evaluaciones, costo {res.lm.history[0]:.4g} → "
            f"{res.lm.cost:.4g}; {res.runs} corridas del motor.",
        ]
    lines += [""]
    lines += [f"- {n}" for n in res.notes]
    return "\n".join(lines) + "\n"
