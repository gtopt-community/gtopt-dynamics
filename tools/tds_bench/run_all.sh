#!/bin/bash
# all timing passes, sequential on the same core (37)
T=$(dirname "$0")
echo "run_all pid $$ start $(date -Is)" > ${BENCH_DIR:-$HOME/tmp/stab-bench}/results/run_all.pid
TAG=final REPS=9 bash $T/run_gtopt_final.sh
bash $T/run_andes.sh
bash $T/run_dynawo.sh
bash $T/run_psd.sh
echo "run_all end $(date -Is)" >> ${BENCH_DIR:-$HOME/tmp/stab-bench}/results/run_all.pid
