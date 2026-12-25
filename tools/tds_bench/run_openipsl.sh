#!/bin/bash
# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
# OpenIPSL cross-check of whole systems: export each case below with
# gtopt_stab_openipsl_run, simulate it in OpenModelica (docker
# openmodelica/openmodelica:v1.27.1-minimal) and compare with gtopt_dyn
# signal by signal (errors.csv / errors.md per case).  Accuracy, not
# timing: the OMC wall time is in each case's omc.log.
#
#   GTOPT_STAB_BIN=<build>/standalone/gtopt_dyn \
#   OPENIPSL_DIR=<OpenIPSL checkout> \
#   tools/tds_bench/run_openipsl.sh [OUT_DIR] [--dry-run]
#
# --dry-run prints the commands only.
# Runs the mos backend (docker CLI only, no OMPython needed).
ulimit -c unlimited
set -uo pipefail
here=$(cd "$(dirname "$0")/../.." && pwd)
out=${BENCH_DIR:-$PWD/bench}/openipsl
dry=()
for a in "$@"; do
  case $a in
    --dry-run) dry=(--dry-run) ;;
    *) out=$a ;;
  esac
done
: "${GTOPT_STAB_BIN:?set GTOPT_STAB_BIN to the gtopt_dyn under test}"
oipsl=${OPENIPSL_DIR:?set OPENIPSL_DIR to an OpenIPSL checkout}
c=$here/cases
mkdir -p "$out"
rc=0
run() {  # name, then the run arguments
  local name=$1
  shift
  echo "== $name $(date -Is)"
  (cd "$here/python" && python -c \
    'import sys; from gtopt_stability_openipsl.cli import run_main; sys.exit(run_main())' \
    --gtopt-stab "$GTOPT_STAB_BIN" --openipsl "$oipsl" --backend mos \
    -o "$out/$name" "${dry[@]}" "$@")
  local r=$?
  echo "== $name rc=$r"
  # 1 = some signal out of tolerance (the table says which), 2 = error
  ((r == 2)) && rc=2
  ((r == 1 && rc == 0)) && rc=1
}
run ieee9_classical --dyn "$c/ieee9_classical/ieee9.dyn.json" \
  --case "$c/ieee9_classical/ieee9.json" --t-end 3
run kundur_k2a_wave1 --dyn "$c/kundur_k2a/k2a_wave1.dyn.json" \
  --case "$c/kundur_k2a/k2a.json" --t-end 5 --skip-unsupported
run kundur_k2a --dyn "$c/kundur_k2a/k2a.dyn.json" \
  --case "$c/kundur_k2a/k2a.json" --t-end 5 --skip-unsupported
run ieee39_ufls --dyn "$c/ieee39_ufls/ieee39_ufls.dyn.json" --t-end 8 \
  --skip-unsupported --replay-protections
echo "results in $out (errors.md per case)"
exit $rc
