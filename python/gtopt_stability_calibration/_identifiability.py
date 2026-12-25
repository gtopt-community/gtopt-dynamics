# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Practical identifiability of the parameters from the data's Jacobian.

The columns of ``J`` (weighted residuals over the optimiser variables
z, so already dimensionless: a residual is an error over its sigma, a
z step is a relative change for ``scale`` parameters) are the scaled
sensitivities of Brun, Reichert and Kuensch (2001), "Practical
identifiability analysis of large environmental simulation models",
Water Resources Research 37(4):1015-1030, doi:10.1029/2000WR900350:

* importance ``delta_msqr_j = ||J_j|| / sqrt(n)`` (RMS sensitivity);
* collinearity index of a subset K, ``gamma_K = 1 / sqrt(min eig(S^T
  S))`` with S the columns of K normalised to unit length: 1 for
  orthogonal sensitivities, infinite for linearly dependent ones;
  gamma = 10 means a 10 % change of one parameter can be compensated to
  within 1/10 of its effect by the others (Brun's usual threshold
  10..15).

Selection: parameters by decreasing importance; one whose importance is
below ``min_ratio`` of the largest, or that would push the subset's
gamma above ``gamma_max``, is not estimable and stays at its typical
value.  Also reported: singular values / condition number of J, and the
correlation matrix and standard errors of the estimable set from
``(J^T J)^-1`` scaled by the residual variance.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from gtopt_stability_playback._series import FloatArray


def collinearity_index(jac: FloatArray, cols: list[int]) -> float:
    """Brun's gamma of the columns *cols* of *jac*."""
    if not cols:
        return 1.0
    s = jac[:, cols]
    norms = np.linalg.norm(s, axis=0)
    if np.any(norms == 0.0):
        return float("inf")
    s = s / norms
    ev = np.linalg.eigvalsh(s.T @ s)
    lam = float(ev[0])
    return float("inf") if lam <= 1e-300 else 1.0 / np.sqrt(lam)


@dataclass
class Identifiability:
    """Result of the analysis (indices are columns of the Jacobian)."""

    names: list[str]
    importance: list[float]  #: delta_msqr per parameter
    estimable: list[int]
    rejected: dict[int, str]  #: index -> reason
    gamma: float  #: collinearity index of the estimable set
    singular_values: list[float]
    condition: float
    correlation: FloatArray  #: of the estimable set (its order)
    std_error_z: list[float]  #: of the estimable set, z units

    def as_dict(self) -> dict[str, object]:
        """A JSON-ready summary."""
        return {
            "names": self.names,
            "importance": self.importance,
            "estimable": [self.names[i] for i in self.estimable],
            "rejected": {self.names[i]: why for i, why in self.rejected.items()},
            "gamma": self.gamma,
            "singular_values": self.singular_values,
            "condition": self.condition,
            "correlation": self.correlation.tolist(),
            "std_error_z": self.std_error_z,
        }


def analyse(  # pylint: disable=too-many-locals
    jac: FloatArray,
    names: list[str],
    residual: FloatArray | None = None,
    *,
    min_ratio: float = 0.05,
    gamma_max: float = 10.0,
    dof: int | None = None,
) -> Identifiability:
    """Identifiability of the columns of *jac* (see the module docstring).

    The covariance is ``s2 (J^T J)^-1`` with ``s2 = max(1, r.r / dof)``:
    the sigmas of the spec are taken as right unless the fit is worse
    (then they are inflated).  *dof* defaults to rows - estimable; pass
    the number of independent terms when rows are correlated samples
    (a trajectory weighted as one term)."""
    n, p = jac.shape
    if p != len(names):
        raise ValueError("one name per Jacobian column")
    imp = [float(np.linalg.norm(jac[:, j]) / np.sqrt(max(n, 1))) for j in range(p)]
    top = max(imp) if imp else 0.0
    order = sorted(range(p), key=lambda j: -imp[j])
    chosen: list[int] = []
    rejected: dict[int, str] = {}
    for j in order:
        if top == 0.0 or imp[j] < min_ratio * top:
            rejected[j] = (
                f"low sensitivity: delta_msqr {imp[j]:.3g} < {min_ratio:g} x {top:.3g}"
            )
            continue
        g = collinearity_index(jac, [*chosen, j])
        if g > gamma_max:
            rejected[j] = f"collinear with {[names[k] for k in chosen]}: gamma {g:.3g}"
            continue
        chosen.append(j)
    chosen.sort()
    sv = np.linalg.svd(jac, compute_uv=False) if p else np.zeros(0)
    cond = float(sv[0] / sv[-1]) if sv.size and sv[-1] > 0.0 else float("inf")
    corr = np.zeros((len(chosen), len(chosen)))
    se: list[float] = []
    if chosen:
        js = jac[:, chosen]
        dofs = max((n if dof is None else dof) - len(chosen), 1)
        s2 = (
            max(1.0, float(residual @ residual) / dofs) if residual is not None else 1.0
        )
        cov = s2 * np.linalg.pinv(js.T @ js)
        sd = np.sqrt(np.maximum(np.diag(cov), 0.0))
        se = [float(x) for x in sd]
        with np.errstate(invalid="ignore", divide="ignore"):
            corr = cov / np.outer(sd, sd)
        corr = np.nan_to_num(corr)
    return Identifiability(
        names=list(names),
        importance=imp,
        estimable=chosen,
        rejected=rejected,
        gamma=collinearity_index(jac, chosen),
        singular_values=[float(x) for x in sv],
        condition=cond,
        correlation=corr,
        std_error_z=se,
    )
