#!/usr/bin/env bash
# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
# Bit-identity check of engine changes: runs the bundled case pairs below
# with --solver bdf and trap and writes one trajectory CSV per run, then
# (with --compare BASE_DIR) compares every CSV byte for byte with a run of
# a base commit.  The set is 15 (network, dyn) pairs x 2 solvers = 30
# trajectories; kundur_edac and ieee39_ufls reuse another case's network,
# so they count as pairs here.  Every agent uses this one list.
#
#   tools/bitident_cases.sh BIN OUT_DIR [--compare BASE_DIR]
#
# BIN: a gtopt_stab binary (with its runtime environment set);
# exit 1 when a run fails or (with --compare) any CSV differs.
set -uo pipefail
bin=${1:?usage: bitident_cases.sh BIN OUT_DIR [--compare BASE_DIR]}
out=${2:?usage: bitident_cases.sh BIN OUT_DIR [--compare BASE_DIR]}
base=""
[[ ${3:-} == --compare ]] && base=${4:?--compare needs BASE_DIR}
cases_dir=$(cd "$(dirname "$0")/../cases" && pwd)
ulimit -c unlimited
mkdir -p "$out"
rc=0
i=0
# network  dyn  t_end [s]
while read -r net dyn tend; do
  [[ -z $net || $net == \#* ]] && continue
  i=$((i + 1))
  for s in bdf trap; do
    if ! (cd "$cases_dir" && "$bin" --case "$net" --dyn "$dyn" --t-end "$tend" \
          --solver "$s" --out "$out/c$i.$s.csv" > "$out/c$i.$s.log" 2>&1); then
      echo "FAIL c$i $s $dyn (log $out/c$i.$s.log)"
      rc=1
    fi
  done
done <<'CASES'
andes_ieee14_fload/ieee14_fload.json andes_ieee14_fload/ieee14_fload.dyn.json 3.0
andes_ieee14_motor/ieee14_motor.json andes_ieee14_motor/ieee14_motor.dyn.json 3.0
andes_ieee14_regca/ieee14_regca.json andes_ieee14_regca/ieee14_regca.dyn.json 3.0
andes_wecc179/wecc179.net.json andes_wecc179/wecc179.dyn.json 2.0
ieee9_classical/ieee9.json ieee9_classical/ieee9.dyn.json 3.0
kundur_k2a/k2a.json kundur_k2a/k2a.dyn.json 5.0
kundur_k2a/k2a.json kundur_edac/k2a_edac.dyn.json 8.0
pf2gtopt_ieee39/IEEE_39.net.json pf2gtopt_ieee39/IEEE_39.dyn.json 3.0
pf2gtopt_ieee39/IEEE_39.net.json ieee39_ufls/ieee39_ufls.dyn.json 8.0
pf2gtopt_wscc9/nine_bus_avr_pss.net.json pf2gtopt_wscc9/nine_bus_avr_pss.dyn.json 3.0
psd_omib/omib.json psd_omib/omib.dyn.json 3.0
psd_three_bus/three_bus.json psd_three_bus/genrou.dyn.json 3.0
psd_three_bus/three_bus.json psd_three_bus/sexs.dyn.json 3.0
psse_csvgn1/psse_csvgn1.json psse_csvgn1/psse_csvgn1.dyn.json 3.0
psid_wecc240/wecc240.net.json psid_wecc240/wecc240_ufls.dyn.json 3.0
CASES
echo "ran $i pairs x 2 solvers into $out"
if [[ -n $base ]]; then
  n=0
  d=0
  for f in "$base"/c*.csv; do
    n=$((n + 1))
    if ! cmp -s "$f" "$out/$(basename "$f")"; then
      d=$((d + 1))
      echo "DIFF $(basename "$f")"
    fi
  done
  echo "compared $n trajectories, $d differ"
  ((d == 0)) || rc=1
fi
exit $rc
