#!/bin/bash
# Dynawo 1.8.0 bundled DynaSwing examples: wall time of the launcher with
# stopTime 0 (build + init) and 10 s; integration ~ difference.
ulimit -c unlimited
R=${BENCH_DIR:-$HOME/tmp/stab-bench}; D=$R/dynawo/dynawo/dynawo.sh; CORE=${CORE:-37}; REPS=${REPS:-5}
OUT=$R/results/dynawo_main.log; : > $OUT
echo "host $(hostname) core $CORE $(date -Is) load $(cut -d' ' -f1-3 /proc/loadavg)" >> $OUT
for e in IEEE14_Fault IEEE57_Fault Kundur_Example13 WSCC9_Fault; do
  cd $R/dynawo-work/$e
  for rep in $(seq 0 $REPS); do
    for tf in 0 10; do
      rm -rf outputs
      s=$(date +%s.%N); taskset -c $CORE $D jobs bench_t$tf.jobs > /dev/null 2>&1; rc=$?; e2=$(date +%s.%N)
      it=$(grep "number of time iterations" outputs/logs/dynawo.log 2>/dev/null | tail -1 | awk '{print $NF}')
      nv=$(grep "number of continuous variables" outputs/logs/dynawo.log 2>/dev/null | tail -1 | awk '{print $NF}')
      echo "RUN case=$e rep=$rep tf=$tf rc=$rc wall_ms=$(echo "($e2-$s)*1000" | bc) steps=$it nvar=$nv load=$(cut -d' ' -f1 /proc/loadavg)" >> $OUT
    done
  done
  grep -E "number of (residual|Jacobian) evaluations|nonlinear iterations" outputs/logs/dynawo.log | tail -3 | sed "s/^/STAT $e /" >> $OUT
done
echo "done $(date -Is)" >> $OUT
