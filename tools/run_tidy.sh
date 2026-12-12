#!/usr/bin/env bash
# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
# clang-tidy (gtopt's configuration, copied in .clang-tidy) on the
# project's *.cpp files.  Uses a configure-only clang compile DB in
# ./build-tidy (created on first use; --configure recreates it).
#
#   tools/run_tidy.sh                 # changed *.cpp vs HEAD (+ untracked)
#   tools/run_tidy.sh --all           # every project *.cpp
#   tools/run_tidy.sh FILE.cpp ...    # explicit files
#   tools/run_tidy.sh --no-analyzer   # skip clang-analyzer-* (~2/3 of
#                                     # the CPU, as gtopt's PR runs)
#   tools/run_tidy.sh --base REV      # *.cpp changed since REV
#
# Environment: GTOPT_SOURCE_DIR (gtopt checkout; unset: the gtopt.lock
# commit is fetched), TIDY_JOBS (default 4).  rc 1 on any warning; rc 2
# when a requested file is not in the compile DB (after one cmake re-run)
# or run-clang-tidy checked fewer files than requested.
set -euo pipefail
root=$(cd "$(dirname "$0")/.." && pwd)
db="$root/build-tidy"
gtopt_args=()
[[ -n ${GTOPT_SOURCE_DIR:-} ]] && gtopt_args=(-DGTOPT_SOURCE_DIR="$GTOPT_SOURCE_DIR")
jobs=${TIDY_JOBS:-4}
tidy=""
for v in 23 22 21; do
  if command -v "run-clang-tidy-$v" >/dev/null; then
    tidy=$v
    break
  fi
done
[[ -n $tidy ]] || { echo "run-clang-tidy-N not found" >&2; exit 2; }

files=()
mode=changed
base=HEAD
checks=()
args=("$@")
for ((k = 0; k < ${#args[@]}; ++k)); do
  a=${args[k]}
  case $a in
    --all) mode=all ;;
    --configure) rm -rf "$db" ;;
    --no-analyzer) checks=(-checks='-clang-analyzer-*') ;;
    --base) base=${args[++k]} ;;
    *) files+=("$(realpath "$a")") ;;
  esac
done
if [[ ! -f $db/compile_commands.json ]]; then
  cmake -S "$root/all" -B "$db" -G Ninja -DCMAKE_BUILD_TYPE=CIFast \
    -DCMAKE_C_COMPILER="clang-$tidy" -DCMAKE_CXX_COMPILER="clang++-$tidy" \
    -DCMAKE_EXPORT_COMPILE_COMMANDS=ON "${gtopt_args[@]}" \
    >"$db.configure.log" 2>&1 || { tail -20 "$db.configure.log"; exit 2; }
fi
if [[ ${#files[@]} -eq 0 ]]; then
  if [[ $mode == all ]]; then
    mapfile -t files < <(cd "$root" && git ls-files -co --exclude-standard \
      'source/*.cpp' 'source/**/*.cpp' 'test/source/*.cpp' \
      'standalone/source/*.cpp' | sed "s|^|$root/|")
  else
    mapfile -t files < <(cd "$root" && { git diff --name-only --diff-filter=d "$base";
      git ls-files -o --exclude-standard; } | grep -E '\.cpp$' | sort -u |
      sed "s|^|$root/|")
  fi
fi
[[ ${#files[@]} -gt 0 ]] || { echo "no *.cpp to check"; exit 0; }

# run-clang-tidy silently skips a file the compile DB has no entry for
# (a stale DB once made a clean run check 7 of 20 files).  New test files
# come in through CONFIGURE_DEPENDS globs: re-run cmake on the DB once,
# then refuse to run with any file still missing.
db_missing() {
  python3 "$root/tools/tidy_db_missing.py" "$db/compile_commands.json" "${files[@]}"
}
missing_out=$(db_missing) || exit 2
if [[ -n $missing_out ]]; then
  echo "run_tidy: $(wc -l <<<"$missing_out") file(s) not in the tidy DB;" \
    "re-running cmake on $db"
  cmake -S "$root/all" -B "$db" "${gtopt_args[@]}" >>"$db.configure.log" 2>&1 ||
    { tail -20 "$db.configure.log"; exit 2; }
  missing_out=$(db_missing) || exit 2
fi
if [[ -n $missing_out ]]; then
  while read -r f; do
    echo "run_tidy: not in the compile DB: $f" >&2
  done <<<"$missing_out"
  echo "run_tidy: fix the DB (tools/run_tidy.sh --configure) or the file list" >&2
  exit 2
fi

# run-clang-tidy takes the files as regexes; anchor each absolute path.
# shellcheck disable=SC2016  # sed's $ anchors, not shell expansions
regex=$(printf '%s\n' "${files[@]}" |
  sed 's/[.[\*^$()+?{|]/\\&/g; s/^/^/; s/$/$/' | paste -sd'|' -)
echo "clang-tidy-$tidy on ${#files[@]} file(s)"
rc=0
"run-clang-tidy-$tidy" -quiet -p "$db" -j "$jobs" -header-filter='' \
  -warnings-as-errors='*' -clang-tidy-binary "clang-tidy-$tidy" "${checks[@]}" \
  "$regex" >"$db/tidy.raw.log" 2>&1 || rc=$?
grep -v "^Suppressed\|^Use -header-filter\|warnings generated" "$db/tidy.raw.log" \
  | tee "$db/tidy.log" || true
checked=$(sed -n 's/^Running clang-tidy in [0-9]* threads for \([0-9]*\) files out of.*/\1/p' \
  "$db/tidy.raw.log")
echo "run_tidy: checked ${checked:-0} of ${#files[@]} files"
[[ ${checked:-0} == "${#files[@]}" ]] || exit 2
[[ $rc == 0 ]] || exit 1
! grep -qE "(warning|error):" "$db/tidy.log"
