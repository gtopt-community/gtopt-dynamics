#!/bin/bash
# gtopt-dynamics timing runs, pinned to core $CORE, REPS reps,
# round-robin over configurations.  Output: results/gtopt_<tag>.log
ulimit -c unlimited
source ~/tmp/tanda7-check/nsv002_cmake_args.sh
B=${GTOPT_STAB:-$HOME/tmp/stab-bench-rel/standalone/gtopt_stab}
R=${BENCH_DIR:-$HOME/tmp/stab-bench}
CORE=${CORE:-37}; REPS=${REPS:-7}; TAG=${TAG:-main}
CASES=${CASES:-"kundur ieee14a wecc179 wecc240 cenp8"}
mkdir -p $R/results; OUT=$R/results/gtopt_$TAG.log; : > $OUT
net() { case $1 in cenp8) echo CEN_dgs_v2.net.json;; *) echo $1.net.json;; esac; }
half() { case $1 in cenp8) echo 0.01;; *) echo 0.008333333333333333;; esac; }
echo "host $(hostname) core $CORE $(date -Is) load $(cut -d' ' -f1-3 /proc/loadavg)" >> $OUT
for rep in $(seq 1 $REPS); do
  for c in $CASES; do
    for ev in flat fault; do
      for s in bdf trap cheb; do for co in 1 0; do
        extra=""; [ $s = trap ] && extra="--h $(half $c)"
        [ $s = cheb ] && extra="--cheb-linear schur"
        cd $R/cases/$c
        o=$( { /usr/bin/time -f "cpu_s %U %S maxrss_kb %M" taskset -c $CORE $B --case $(net $c) --dyn $ev.dyn.json --solver $s --t-end 10 --consistent-output $co $extra; } 2>&1 )
        echo "RUN rep=$rep case=$c ev=$ev solver=$s co=$co load=$(cut -d' ' -f1 /proc/loadavg) :: $(echo "$o" | tr '\n' '|')" >> $OUT
      done; done
    done
  done
done
echo "done $(date -Is) load $(cut -d' ' -f1-3 /proc/loadavg)" >> $OUT
