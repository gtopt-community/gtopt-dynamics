# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Tier-2 checks of gtopt-dynamics cases and runs.

``gtopt_stability_check_input`` runs the engine's tier-1 validation
(``gtopt_stab --check``, its JSON kept unchanged) and adds the Python-only
input checks; ``gtopt_stability_check_output`` checks a finished run
(trajectory, ``--report``, ``--protection-out``) against physical checks
and the acceptance criteria of a profile.  Both are built on
``gtopt_shared.checks`` (Finding, CheckRegistry, JSON report).
"""

__all__: list[str] = []
