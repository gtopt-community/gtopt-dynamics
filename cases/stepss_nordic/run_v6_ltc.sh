#!/bin/bash
# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
# Nordic V6 long-term runs with the LTC side-car, with and without the
# V6 hydro governors (nordic_<op>.gov.dyn.json): A to 600 s, B+350 and
# B+375 to 1000 s, one process at a time.  Then analyze_v6.py per run.
#   run_v6_ltc.sh BIN OUT_DIR [gov|nogov|both]   (default both)
set -uo pipefail
bin=${1:?usage: run_v6_ltc.sh BIN OUT_DIR [gov|nogov|both]}
out=${2:?usage: run_v6_ltc.sh BIN OUT_DIR [gov|nogov|both]}
which=${3:-both}
here=$(cd "$(dirname "$0")" && pwd)
ulimit -c unlimited
mkdir -p "$out"
modes=(gov nogov)
[[ $which != both ]] && modes=("$which")
# tag  network  dyn-op  t_end [s]
runs=("a nordic_a.net.json a 600"
      "b350 nordic_b_plus_350.net.json b 1000"
      "b375 nordic_b_plus_375.net.json b 1000")
for m in "${modes[@]}"; do
  for r in "${runs[@]}"; do
    read -r tag net op tend <<<"$r"
    dyns=(--dyn "nordic_$op.dyn.json" --dyn "nordic_$op.ltc.dyn.json")
    [[ $m == gov ]] && dyns+=(--dyn "nordic_$op.gov.dyn.json")
    name="$tag.$m"
    (cd "$here" && /usr/bin/time -f "wall %e s" "$bin" --case "$net" \
       "${dyns[@]}" --t-end "$tend" --long-term 1 --dt 1 \
       --out "$out/$name.csv" --protection-out "$out/$name.prot") \
      >"$out/$name.log" 2>&1
    echo "$name rc=$? $(grep -E '^bdf:' "$out/$name.log")"
    python3 "$here/analyze_v6.py" "$out/$name.csv" "$out/$name.prot/events.csv" \
      "$out/$name.log" "$tend" >"$out/$name.summary.txt" 2>&1
    cat "$out/$name.summary.txt"
  done
done
