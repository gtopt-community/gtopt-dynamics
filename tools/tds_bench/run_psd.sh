#!/bin/bash
# PowerSimulationsDynamics.jl timing, core $CORE; rep 1 of each process = JIT
R=${BENCH_DIR:-$HOME/tmp/stab-bench}; cd $R
J=$HOME/.julia/juliaup/julia-1.11.9+0.x64.linux.gnu/bin/julia
CORE=${CORE:-37}; REPS=${REPS:-6}; TAG=${TAG:-main}
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
OUT=$R/results/psd_$TAG.log; : > $OUT
raw() { case $1 in kundur) echo kundur.raw;; ieee14a) echo ieee14.raw;; wecc179) echo wecc.raw;; wecc240) echo wecc240_psd.raw;; esac; }
fbus() { case $1 in kundur) echo 7;; ieee14a) echo 9;; wecc179) echo 47;; wecc240) echo 4005;; esac; }
echo "host $(hostname) core $CORE $(date -Is) load $(cut -d' ' -f1-3 /proc/loadavg) julia $($J --version)" >> $OUT
for c in ${CASES:-kundur ieee14a wecc179 wecc240}; do
  for ev in flat fault; do
    b=0; [ $ev = fault ] && b=$(fbus $c)
    for s in ${SOLVERS:-ida,trap,rodas}; do
      csv=""; [ $ev = fault ] && csv=$R/acc/${c}_psd_SOLVER.csv
      { /usr/bin/time -f "cpu_s %U %S maxrss_kb %M" taskset -c $CORE $J -t 1 --project=psd-env tools/psd_bench.jl cases/$c/$(raw $c) cases/$c/h.dyr $b $s 10 $REPS $csv; } 2>&1 \
        | grep -E "^RESULT|cpu_s|ERROR|Error" | sed "s/^/case=$c ev=$ev load=$(cut -d' ' -f1 /proc/loadavg) :: /" >> $OUT
    done
  done
done
echo "done $(date -Is) load $(cut -d' ' -f1-3 /proc/loadavg)" >> $OUT
