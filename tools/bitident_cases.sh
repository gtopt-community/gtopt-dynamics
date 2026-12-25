#!/usr/bin/env bash
# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
# Bit-identity check of engine changes: runs the bundled case pairs below
# with --solver bdf and trap and writes one trajectory CSV per run, then
# (with --compare BASE_DIR) compares every CSV byte for byte with a run of
# a base commit.  The set is 26 (network, dyn) pairs x 2 solvers = 52
# trajectories; kundur_edac, kundur_sps, ieee39_ufls and the
# unbalanced-fault cases (with their --sc sequence data) reuse another
# case's network, so they count as pairs here.  --compare checks the
# base's CSVs: use the same list for both runs.
#
#   tools/bitident_cases.sh BIN OUT_DIR [--compare BASE_DIR]
#
# BIN: a gtopt_dyn binary (with its runtime environment set);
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
# network  dyn  t_end [s]  [sequence data (--sc) of unbalanced faults]
while read -r net dyn tend sc; do
  [[ -z $net || $net == \#* ]] && continue
  i=$((i + 1))
  extra=()
  [[ -n ${sc:-} ]] && extra=(--sc "$sc")
  for s in bdf trap; do
    if ! (cd "$cases_dir" && "$bin" --case "$net" --dyn "$dyn" --t-end "$tend" \
          "${extra[@]}" --solver "$s" --out "$out/c$i.$s.csv" \
          > "$out/c$i.$s.log" 2>&1); then
      echo "FAIL c$i $s $dyn (log $out/c$i.$s.log)"
      rc=1
    fi
  done
done <<'CASES'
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
at_ibr_fig2/at_ibr_fig2.json at_ibr_fig2/inside.dyn.json 2.0
at_ibr_fig2/at_ibr_fig2.json at_ibr_fig2/outside.dyn.json 3.0
dynawo_weccpv_vsource/dynawo_weccpv_vsource.json dynawo_weccpv_vsource/vs2_regcb.dyn.json 20.0
dynawo_weccpv_vsource/dynawo_weccpv_vsource.json dynawo_weccpv_vsource/vs4_regcc.dyn.json 20.0
openipsl_reecc1/openipsl_reecc1.json openipsl_reecc1/BESSPlantSOCmin.dyn.json 5.0
smib_scr_regcc/scr_1.5.json smib_scr_regcc/regcc.dyn.json 3.0
kundur_k2a/k2a.json kundur_sps/k2a_sps.dyn.json 3.0
ieee9_classical/ieee9.json anderson_ieee9_unbalanced/ieee9_1ph_b7.dyn.json 3.0 anderson_ieee9_unbalanced/ieee9.sc.json
ieee9_classical/ieee9.json anderson_ieee9_unbalanced/ieee9_1ph_l57.dyn.json 3.0 anderson_ieee9_unbalanced/ieee9.sc.json
kundur_k2a/k2a.json kundur_unbalanced/k2a_1ft_spr.dyn.json 5.0 kundur_unbalanced/k2a.sc.json
kundur_k2a/k2a.json kundur_unbalanced/k2a_1ft_spr_fail.dyn.json 5.0 kundur_unbalanced/k2a.sc.json
psrc_power_swing/psrc_kcl_sek.json psrc_power_swing/psrc_stable.dyn.json 2.5
psrc_power_swing/psrc_kcl_sek.json psrc_power_swing/psrc_unstable.dyn.json 1.6
openipsl_ultc/openipsl_ultc.json openipsl_ultc/ultc.dyn.json 60.0
ieee39_reduced_projection/ieee39_load105_projected.net.json pf2gtopt_ieee39/IEEE_39.dyn.json 3.0
quiroz2022_sen_345mw/sen_q22.json quiroz2022_sen_345mw/sen_q22.dyn.json 6.0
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
