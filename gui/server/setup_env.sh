#!/usr/bin/env bash
# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
# Backend venv: this package plus gtopt's gtopt_shared (scripts/) and the
# guiservice security helpers.  gtopt is resolved by the same rule as the
# C++ build (CMakeLists.txt, gtopt.lock), with no default checkout path:
#   1. GTOPT_SOURCE_DIR=<checkout>: that checkout (a warning, or an error
#      with GTOPT_STABILITY_STRICT_LOCK=1, when its HEAD is not the
#      locked commit);
#   2. otherwise the gtopt.lock commit, fetched from the lock's url
#      (GTOPT_GIT_URL overrides it) into
#      ${XDG_CACHE_HOME:-~/.cache}/gtopt-stability/gtopt-<sha>.
# guiservice is a source tree (not a wheel): a .pth file puts the gtopt
# root on the venv's path, so the fetched tree is kept.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
repo=$(cd "$here/../.." && pwd)
lock=$repo/gtopt.lock

lock_sha=
lock_url=
if [[ -f $lock ]]; then
  while read -r key value _; do
    case $key in
      sha) lock_sha=$value ;;
      url) lock_url=$value ;;
    esac
  done < <(grep -E '^[a-z_]+ ' "$lock")
  [[ $lock_sha =~ ^[0-9a-f]{40}$ && -n $lock_url ]] || {
    echo "gtopt.lock: needs 'sha <40 hex>' and 'url <git url>'" >&2
    exit 2
  }
fi

gtopt=${GTOPT_SOURCE_DIR:-}
if [[ -n $gtopt ]]; then
  [[ -f $gtopt/include/gtopt/sparse_lu.hpp ]] || {
    echo "GTOPT_SOURCE_DIR=$gtopt is not a gtopt checkout" >&2
    exit 2
  }
  gtopt=$(cd "$gtopt" && pwd)
  if [[ -n $lock_sha ]]; then
    head=$(git -C "$gtopt" rev-parse HEAD 2>/dev/null || true)
    if [[ $head != "$lock_sha" ]]; then
      msg="gtopt checkout $gtopt is at '$head', gtopt.lock pins $lock_sha"
      if [[ ${GTOPT_STABILITY_STRICT_LOCK:-0} == 1 ]]; then
        echo "error: $msg" >&2
        exit 2
      fi
      echo "warning: $msg" >&2
    fi
  fi
else
  [[ -n $lock_sha ]] || {
    echo "no gtopt.lock in $repo: set GTOPT_SOURCE_DIR=<gtopt checkout>" >&2
    exit 2
  }
  url=${GTOPT_GIT_URL:-$lock_url}
  gtopt=${XDG_CACHE_HOME:-$HOME/.cache}/gtopt-stability/gtopt-$lock_sha
  if [[ $(git -C "$gtopt" rev-parse HEAD 2>/dev/null || true) != "$lock_sha" ]]; then
    rm -rf "$gtopt.part"
    mkdir -p "$gtopt.part"
    git -C "$gtopt.part" init -q
    git -C "$gtopt.part" remote add origin "$url"
    git -C "$gtopt.part" fetch -q --depth 1 origin "$lock_sha" \
      || git -C "$gtopt.part" fetch -q origin
    git -C "$gtopt.part" checkout -q --detach "$lock_sha"
    rm -rf "$gtopt"
    mv "$gtopt.part" "$gtopt"
  fi
fi

[[ -f $gtopt/guiservice/_security.py ]] || {
  echo "gtopt at $gtopt has no guiservice/_security.py" >&2
  exit 2
}
cd "$here"
[[ -x .venv/bin/python ]] || uv venv -q -p 3.13 .venv
uv pip install -q -p .venv/bin/python -e "$gtopt/scripts" -e ".[dev]"
site=$(.venv/bin/python -c 'import sysconfig; print(sysconfig.get_paths()["purelib"])')
echo "$gtopt" >"$site/gtopt_guiservice_root.pth"
.venv/bin/python -c 'import gtopt_shared.output_reader, guiservice._security'
echo "backend venv ready: $here/.venv (gtopt: $gtopt)"
