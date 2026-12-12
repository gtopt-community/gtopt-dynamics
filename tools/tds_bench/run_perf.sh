#!/bin/bash
# perf profiles of the two largest cases (fault, bdf + trap), core $CORE
ulimit -c unlimited
source ~/tmp/tanda7-check/nsv002_cmake_args.sh
B=${GTOPT_STAB:-$HOME/tmp/stab-bench-rel/standalone/gtopt_stab}
R=${BENCH_DIR:-$HOME/tmp/stab-bench}; P=$R/perf; mkdir -p $P; W=$HOME/tmp/stab-bench-perf; mkdir -p $W
CORE=${CORE:-36}
for c in wecc240 cenp8; do
  cd $R/cases/$c
  n=$c.net.json; [ $c = cenp8 ] && n=CEN_dgs_v2.net.json
  h=0.008333333333333333; [ $c = cenp8 ] && h=0.01
  for s in bdf trap; do
    ex=""; [ $s = trap ] && ex="--h $h"
    perf record -q -F 4999 -g -o $W/${c}_$s.data taskset -c $CORE $B --case $n --dyn fault.dyn.json --solver $s $ex > $P/${c}_$s.run.log 2>&1
    perf report -q -i $W/${c}_$s.data --no-children --sort symbol --stdio -g none --percent-limit 0.3 2>/dev/null | head -80 > $P/${c}_$s.self.txt
    perf report -q -i $W/${c}_$s.data --children --sort symbol --stdio -g none --percent-limit 1 2>/dev/null | head -120 > $P/${c}_$s.children.txt
  done
done
echo PERF DONE
