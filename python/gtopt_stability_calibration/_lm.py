# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Levenberg-Marquardt with box bounds and forward-difference Jacobians.

Minimises ``0.5 * ||r(z)||^2``.  The step solves
``(J^T J + lam * diag(J^T J)) dz = -J^T r`` (Marquardt's scaling) on the
free variables; a variable at a bound whose gradient pushes outward is
held (active set) and every trial point is projected on the box.  The
damping follows Nielsen (1999): on a successful step
``lam *= max(1/3, 1 - (2 rho - 1)^3)``, else ``lam *= nu, nu *= 2``.

The Jacobian columns are independent runs, so ``jacobian`` takes a map
function (serial, or an executor's ``map`` for parallel runs).
"""

from __future__ import annotations

from collections.abc import Callable, Iterable, Iterator
from dataclasses import dataclass, field

import numpy as np

from gtopt_stability_playback._series import FloatArray

Residual = Callable[[FloatArray], FloatArray]
MapFn = Callable[
    [Callable[[FloatArray], FloatArray], Iterable[FloatArray]], Iterator[FloatArray]
]


def jacobian(
    fun: Residual,
    z: FloatArray,
    r0: FloatArray,
    step: float,
    lower: FloatArray,
    upper: FloatArray,
    mapper: MapFn = map,
) -> FloatArray:
    """Forward differences of *fun* at *z* (backward at an upper bound)."""
    pts = []
    hs = []
    for j in range(z.size):
        h = step if z[j] + step <= upper[j] else -step
        if z[j] + h < lower[j]:  # the box is narrower than the step
            h = (
                upper[j] - z[j]
                if upper[j] - z[j] > z[j] - lower[j]
                else lower[j] - z[j]
            )
        zz = z.copy()
        zz[j] += h
        pts.append(zz)
        hs.append(h)
    cols = list(mapper(fun, pts))
    jac = np.empty((r0.size, z.size))
    for j, (c, h) in enumerate(zip(cols, hs, strict=True)):
        jac[:, j] = (c - r0) / h if h != 0.0 else 0.0
    return jac


@dataclass
class LmResult:
    """Outcome of a fit."""

    z: FloatArray
    cost: float  #: 0.5 * ||r||^2 at z
    r: FloatArray
    jac: FloatArray  #: at z
    iterations: int
    evaluations: int
    converged: bool
    message: str
    history: list[float] = field(default_factory=list)  #: cost per iteration


def levenberg_marquardt(  # pylint: disable=too-many-arguments,too-many-locals,too-many-statements
    fun: Residual,
    z0: FloatArray,
    lower: FloatArray,
    upper: FloatArray,
    *,
    step: float = 0.02,
    lambda0: float = 1e-2,
    max_iter: int = 25,
    tol_cost: float = 1e-6,
    tol_step: float = 1e-5,
    mapper: MapFn = map,
) -> LmResult:
    """Bounded Levenberg-Marquardt (see the module docstring)."""
    lo = np.asarray(lower, dtype=float)
    hi = np.asarray(upper, dtype=float)
    z = np.clip(np.asarray(z0, dtype=float), lo, hi)
    r = fun(z)
    cost = 0.5 * float(r @ r)
    evals = 1
    lam, nu = lambda0, 2.0
    hist = [cost]
    jac = jacobian(fun, z, r, step, lo, hi, mapper)
    evals += z.size
    msg = "max_iter"
    converged = False
    it = 0
    for it in range(1, max_iter + 1):  # noqa: B007 (read after the loop)
        g = jac.T @ r
        # active set: at a bound with the descent direction outward
        free = ~(((z <= lo) & (g > 0.0)) | ((z >= hi) & (g < 0.0)))
        if not np.any(free):
            msg, converged = "all variables at active bounds", True
            break
        jf = jac[:, free]
        a = jf.T @ jf
        d = np.diag(a).copy()
        d[d <= 0.0] = 1.0
        accepted = False
        while lam < 1e12:
            try:
                dzf = np.linalg.solve(a + lam * np.diag(d), -g[free])
            except np.linalg.LinAlgError:
                lam *= nu
                nu *= 2.0
                continue
            dz = np.zeros_like(z)
            dz[free] = dzf
            zt = np.clip(z + dz, lo, hi)
            dz = zt - z
            rt = fun(zt)
            evals += 1
            ct = 0.5 * float(rt @ rt)
            pred = -(g @ dz) - 0.5 * float(dz @ (jac.T @ (jac @ dz)))
            rho = (cost - ct) / pred if pred > 0.0 else -1.0
            if ct < cost and rho > 0.0:
                lam *= max(1.0 / 3.0, 1.0 - (2.0 * rho - 1.0) ** 3)
                nu = 2.0
                accepted = True
                break
            lam *= nu
            nu *= 2.0
            if float(np.linalg.norm(dz)) < tol_step:
                break
        if not accepted:
            msg, converged = "no decrease (local minimum)", True
            break
        rel = (cost - ct) / max(cost, 1e-300)
        z, r, cost = zt, rt, ct
        hist.append(cost)
        jac = jacobian(fun, z, r, step, lo, hi, mapper)
        evals += z.size
        if rel < tol_cost:
            msg, converged = "relative cost decrease below tol_cost", True
            break
        if float(np.linalg.norm(dz)) < tol_step:
            msg, converged = "step below tol_step", True
            break
    return LmResult(
        z=z,
        cost=cost,
        r=r,
        jac=jac,
        iterations=it,
        evaluations=evals,
        converged=converged,
        message=msg,
        history=hist,
    )
