# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Where the ``gtopt_stab`` engine comes from (closed by default).

``GTOPT_STAB_BIN`` when set, else a build of this checkout
(``build*/standalone/gtopt_stab``).  ``PATH`` is searched only with
gtopt's opt-in (``GTOPT_ALLOW_PATH_TOOLS=1``, gtopt #798), with a
warning, through ``gtopt_shared.gtopt_binary``.
"""

from __future__ import annotations

import logging
import os
import shutil
from collections.abc import Mapping
from pathlib import Path

from gtopt_shared import gtopt_binary

ENGINE_NAME = "gtopt_stab"
ENGINE_ENV = "GTOPT_STAB_BIN"
#: Checkout root of gtopt-dynamics (python/gtopt_stability_checks/..).
REPO_ROOT = Path(__file__).resolve().parents[2]

log = logging.getLogger(__name__)


def build_candidates(repo_root: Path) -> list[Path]:
    """Engine builds of the checkout, ``build/`` first."""
    out = [repo_root / "build" / "standalone" / ENGINE_NAME]
    out += sorted(repo_root.glob(f"build*/standalone/{ENGINE_NAME}"))
    return out


def find_engine(
    env: Mapping[str, str] | None = None, repo_root: Path = REPO_ROOT
) -> Path | None:
    """The engine binary, or ``None`` (see the module docstring)."""
    env = os.environ if env is None else env
    explicit = env.get(ENGINE_ENV, "").strip()
    if explicit:
        path = Path(explicit).expanduser()
        return path if path.is_file() else None
    for path in build_candidates(repo_root):
        if path.is_file() and os.access(path, os.X_OK):
            return path
    if gtopt_binary.path_lookup_allowed(env):
        found = shutil.which(ENGINE_NAME)
        if found:
            log.warning(
                "%s from PATH (%s): %s opt-in, not a build of this checkout",
                ENGINE_NAME,
                found,
                gtopt_binary.ALLOW_PATH_ENV,
            )
            return Path(found)
    return None
