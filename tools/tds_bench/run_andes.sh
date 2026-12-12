#!/bin/bash
# ANDES timing runs on the bench host, pinned to core $CORE; first rep per config
# is a warm-up (numba compile / code cache) and is tagged warm=0.
R=${BENCH_DIR:-$HOME/tmp/stab-bench}; cd $R
CORE=${CORE:-37}; REPS=${REPS:-5}; TAG=${TAG:-main}
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMBA_NUM_THREADS=1
OUT=$R/results/andes_$TAG.log; mkdir -p results; : > $OUT
raw() { case $1 in kundur) echo kundur.raw;; ieee14a) echo ieee14.raw;; wecc179) echo wecc.raw;; wecc240) echo wecc240.raw;; esac; }
fbus() { case $1 in kundur) echo 7;; ieee14a) echo 9;; wecc179) echo 47;; wecc240) echo 4005;; esac; }
echo "host $(hostname) core $CORE $(date -Is) load $(cut -d' ' -f1-3 /proc/loadavg)" >> $OUT
for cfg in "trapezoid 0" "trapezoid 1" "qndf 1"; do
  set -- $cfg; m=$1; nb=$2
  for c in ${CASES:-kundur ieee14a wecc179 wecc240}; do
    for ev in flat fault; do
      b=0; [ $ev = fault ] && b=$(fbus $c)
      for rep in $(seq 0 $REPS); do
        o=$( { /usr/bin/time -f "cpu_s %U %S maxrss_kb %M" taskset -c $CORE andes-venv/bin/python -I tools/andes_bench.py cases/$c/$(raw $c) cases/$c/h.dyr $b $m 0.008333333333333333 $nb 10; } 2>&1 | grep -E "RESULT|cpu_s" | tr '\n' '|')
        echo "RUN case=$c ev=$ev warm=$([ $rep = 0 ] && echo 0 || echo 1) load=$(cut -d' ' -f1 /proc/loadavg) :: $o" >> $OUT
      done
    done
  done
done
echo "done $(date -Is) load $(cut -d' ' -f1-3 /proc/loadavg)" >> $OUT
