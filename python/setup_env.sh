#!/usr/bin/env bash
# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
# venv of the tier-2 checks: this package plus gtopt's scripts/
# (gtopt_shared, gtopt_check_fingerprint) from the gtopt checkout of the
# C++ build (GTOPT_SOURCE_DIR: the gtopt.lock worktree), never from PyPI
# or site-packages (closed by default, gtopt #798).
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
gtopt=${GTOPT_SOURCE_DIR:-}
[[ -n $gtopt && -f $gtopt/scripts/gtopt_shared/checks/__init__.py ]] || {
  echo "set GTOPT_SOURCE_DIR to the gtopt checkout of gtopt.lock" >&2
  exit 2
}
cd "$here"
[[ -x .venv/bin/python ]] || uv venv -q -p 3.13 .venv
uv pip install -q -p .venv/bin/python -e "$gtopt/scripts" -e ".[dev]"
.venv/bin/python -c 'import gtopt_shared.checks, gtopt_check_fingerprint._network'
echo "checks venv ready: $here/.venv (gtopt: $gtopt)"
