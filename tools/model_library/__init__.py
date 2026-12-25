# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""model_library: the gtopt-dynamics model library.

    python -m tools.model_library split DUMP.json     # gtopt_dyn --dump-models
    python -m tools.model_library layout [--force]    # Graphviz placement
    python -m tools.model_library check               # layout vs graph
    python -m tools.model_library docs                # catalog + pages + SVGs

The library is ``library/models/<Package>/<model>.json``: one
gtopt-stab-models/1 file per model, the block graph exported from the
C++ tables (never retyped) plus its ``layout`` graphics layer.  Every
derived artefact (``library/catalog.json``, ``docs/library/``) is
generated from those files, the schema registry and the case corpus.
"""

from __future__ import annotations

from .paths import REPO

__all__ = ["REPO"]
