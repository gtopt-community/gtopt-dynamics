# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""The calibration driver.

1. Every event at the typical values (the "before" errors).
2. Identifiability at the typical values on the fit events: the
   Jacobian of the weighted data residuals over every free parameter
   (and the fixed ones with ``probe_fixed``, reported only).  The
   parameters that are not estimable stay typical.
3. Levenberg-Marquardt on the estimable ones: data residuals of the fit
   events plus the priors ``sqrt(regularization) * z / sigma``.
4. Identifiability again at the optimum (standard errors, correlations).
5. Every event at the calibrated values (the "after" errors); the
   ``validate`` events never enter the fit (held out).
"""

from __future__ import annotations

import logging
from collections.abc import Callable, Mapping
from dataclasses import dataclass, field

import numpy as np

from gtopt_stability_calibration._engine import EngineError, Simulator
from gtopt_stability_calibration._identifiability import Identifiability, analyse
from gtopt_stability_calibration._lm import (
    LmResult,
    MapFn,
    jacobian,
    levenberg_marquardt,
)
from gtopt_stability_calibration._signals import (
    EventMetrics,
    Trace,
    event_metrics,
    read_measured,
    residuals,
)
from gtopt_stability_calibration._spec import CalibrationSpec, EventSpec, Parameter
from gtopt_stability_playback._series import FloatArray

log = logging.getLogger(__name__)


def _log_info(msg: str) -> None:
    log.info("%s", msg)


#: weighted residual of a failed run (each entry), keeps the length
FAILED_RESIDUAL = 1e3


@dataclass
class EventResult:
    """Errors and metrics of one event at one parameter vector."""

    name: str
    role: str
    errors: dict[str, float]
    measured: EventMetrics
    simulated: EventMetrics
    cost: float  #: 0.5 * ||weighted residual||^2


@dataclass
class ParameterResult:
    """A parameter's outcome."""

    name: str
    group: str
    unit: str
    mode: str
    typical: float
    value: float
    estimated: bool
    reason: str = ""  #: why it stayed typical
    ci95: tuple[float, float] | None = None  #: of the value


@dataclass
class CalibrationResult:
    """Everything the report and the calibrated file need."""

    spec: CalibrationSpec
    parameters: list[ParameterResult]
    before: list[EventResult]
    after: list[EventResult]
    ident_typical: Identifiability
    ident_final: Identifiability | None
    lm: LmResult | None
    runs: int = 0
    notes: list[str] = field(default_factory=list)

    @property
    def values(self) -> dict[str, float]:
        """The calibrated values by name."""
        return {p.name: p.value for p in self.parameters}


def _values(params: list[Parameter], idx: list[int], z: FloatArray) -> dict[str, float]:
    vals = {p.name: p.typical for p in params}
    for k, j in enumerate(idx):
        vals[params[j].name] = params[j].from_z(float(z[k]))
    return vals


def evaluate_event(
    sim: Simulator, meas: Trace, ev: EventSpec, values: Mapping[str, float]
) -> tuple[FloatArray, EventResult]:
    """Weighted residual and errors of one event at *values*."""
    s = sim.simulate(values, ev)
    r, errs = residuals(meas, s, ev)
    hi = ev.window_s[1]
    res = EventResult(
        name=ev.name,
        role=ev.role,
        errors=errs,
        measured=event_metrics(meas, ev.weights, hi),
        simulated=event_metrics(s, ev.weights, hi),
        cost=0.5 * float(r @ r),
    )
    return r, res


def calibrate(  # pylint: disable=too-many-locals,too-many-statements
    spec: CalibrationSpec,
    sim: Simulator,
    mapper: MapFn = map,
    progress: Callable[[str], None] | None = None,
) -> CalibrationResult:
    """Run the whole calibration (see the module docstring)."""
    say = progress or _log_info
    meas = {ev.name: read_measured(ev) for ev in spec.events}
    params = spec.parameters
    typical = {p.name: p.typical for p in params}
    fit_events = spec.events_with("fit")

    before = [evaluate_event(sim, meas[e.name], e, typical)[1] for e in spec.events]
    say("typical: " + ", ".join(f"{b.name} cost {b.cost:.4g}" for b in before))

    probe = [j for j, p in enumerate(params) if not p.fixed or spec.options.probe_fixed]
    n_len: dict[str, int] = {}

    def data_residual(vals: Mapping[str, float]) -> FloatArray:
        parts = []
        for e in fit_events:
            try:
                r, _ = evaluate_event(sim, meas[e.name], e, vals)
                n_len[e.name] = r.size
            except (EngineError, ValueError, OSError) as exc:
                say(f"run failed at {dict(vals)}: {exc}")
                r = np.full(n_len.get(e.name, 1), FAILED_RESIDUAL)
            parts.append(r)
        return np.concatenate(parts)

    def probe_fun(z: FloatArray) -> FloatArray:
        return data_residual(_values(params, probe, z))

    z0 = np.zeros(len(probe))
    lo = np.array([params[j].z_bounds[0] for j in probe])
    hi = np.array([params[j].z_bounds[1] for j in probe])
    r0 = probe_fun(z0)
    j0 = jacobian(probe_fun, z0, r0, spec.options.fd_step, lo, hi, mapper)
    names = [params[j].name for j in probe]
    ident0 = analyse(
        j0,
        names,
        None,
        min_ratio=spec.options.sensitivity_min_ratio,
        gamma_max=spec.options.collinearity_max,
    )
    est = [probe[k] for k in ident0.estimable if not params[probe[k]].fixed]
    say(f"estimable at the typical values: {[params[j].name for j in est]}")

    lm: LmResult | None = None
    ident1: Identifiability | None = None
    z_est = np.zeros(len(est))
    if est:
        sig = np.array([params[j].z_sigma for j in est])
        w_reg = np.sqrt(spec.options.regularization)

        def fun(z: FloatArray) -> FloatArray:
            d = data_residual(_values(params, est, z))
            return np.concatenate([d, w_reg * z / sig])

        lm = levenberg_marquardt(
            fun,
            np.zeros(len(est)),
            np.array([params[j].z_bounds[0] for j in est]),
            np.array([params[j].z_bounds[1] for j in est]),
            step=spec.options.fd_step,
            lambda0=spec.options.lambda0,
            max_iter=spec.options.max_iter,
            tol_cost=spec.options.tol_cost,
            tol_step=spec.options.tol_step,
            mapper=mapper,
        )
        z_est = lm.z
        say(f"LM: {lm.message}, cost {lm.history[0]:.4g} -> {lm.cost:.4g}")
        nd = lm.r.size - len(est)
        ident1 = analyse(
            lm.jac[:nd],
            [params[j].name for j in est],
            lm.r[:nd],
            min_ratio=spec.options.sensitivity_min_ratio,
            gamma_max=spec.options.collinearity_max,
            dof=sum(e.weights.n_terms() for e in fit_events),
        )

    final = _values(params, est, z_est)
    after = [evaluate_event(sim, meas[e.name], e, final)[1] for e in spec.events]

    presults = []
    for j, p in enumerate(params):
        if j in est:
            k = est.index(j)
            ci = None
            if ident1 is not None and k in ident1.estimable:
                se = ident1.std_error_z[ident1.estimable.index(k)]
                zc = float(z_est[k])
                ci = (p.from_z(zc - 1.96 * se), p.from_z(zc + 1.96 * se))
            presults.append(
                ParameterResult(
                    p.name,
                    p.group,
                    p.unit,
                    p.mode,
                    p.typical,
                    final[p.name],
                    True,
                    ci95=ci,
                )
            )
        else:
            if p.fixed:
                why = "fixed input"
            elif j in probe and probe.index(j) in ident0.rejected:
                why = ident0.rejected[probe.index(j)]
            else:
                why = "not estimable"
            presults.append(
                ParameterResult(
                    p.name, p.group, p.unit, p.mode, p.typical, p.typical, False, why
                )
            )
    runs = int(getattr(sim, "runs", 0))
    return CalibrationResult(
        spec=spec,
        parameters=presults,
        before=before,
        after=after,
        ident_typical=ident0,
        ident_final=ident1,
        lm=lm,
        runs=runs,
    )
