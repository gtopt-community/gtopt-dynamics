# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Model calibration (parameter identification) against recorded events.

Weighted least squares on measured frequency records (trajectory of the
deviation from the pre-event value plus the nadir, its time, the RoCoF
and the quasi-steady-state frequency), Levenberg-Marquardt with bounds
and Tikhonov regularisation toward the typical values, sensitivities by
finite differences of engine runs (the oracle's scheme: perturb, re-run,
difference), and a practical identifiability analysis (Brun et al.,
2001) that leaves the parameters the data cannot fix at their typical
values.  The method follows RaPId (Vanfretti et al., SoftwareX 2016):
a simulator in the loop, an objective on measured signals, an optimiser
outside; no code of RaPId is used.

Modules: ``_spec`` (the JSON calibration spec), ``_signals`` (measured
and simulated frequency, residuals and metrics), ``_engine``
(``gtopt_dyn`` runs on a modified copy of the dynamic side-car),
``_lm`` (the optimiser), ``_identifiability``, ``_calibrate`` (the
driver), ``_output`` (calibrated parameter file and report) and ``cli``.
"""

from gtopt_stability_calibration._spec import (
    CalibrationSpec,
    EventSpec,
    Parameter,
    Target,
    load_spec,
)

__all__ = ["CalibrationSpec", "EventSpec", "Parameter", "Target", "load_spec"]
