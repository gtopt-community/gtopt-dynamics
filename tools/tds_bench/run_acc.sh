#!/bin/bash
# trajectories for the accuracy comparison (fault event, 10 s)
ulimit -c unlimited
source ~/tmp/tanda7-check/nsv002_cmake_args.sh
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
B=${GTOPT_STAB:-$HOME/tmp/stab-bench-rel/standalone/gtopt_stab}
R=${BENCH_DIR:-$HOME/tmp/stab-bench}; A=$R/acc; mkdir -p $A
raw() { case $1 in kundur) echo kundur.raw;; ieee14a) echo ieee14.raw;; wecc179) echo wecc.raw;; wecc240) echo wecc240.raw;; esac; }
fbus() { case $1 in kundur) echo 7;; ieee14a) echo 9;; wecc179) echo 47;; wecc240) echo 4005;; cenp8) echo 2240;; esac; }
for c in ${CASES:-kundur ieee14a wecc179 wecc240 cenp8}; do
  cd $R/cases/$c
  n=$c.net.json; [ $c = cenp8 ] && n=CEN_dgs_v2.net.json
  h=0.008333333333333333; [ $c = cenp8 ] && h=0.01
  cols=$(head -c 0 /dev/null)
  $B --case $n --dyn fault.dyn.json --solver bdf --rtol 1e-8 --atol 1e-10 --h-max 0.005 --out $A/${c}_gtopt_ref.csv > $A/${c}_gtopt_ref.log 2>&1
  $B --case $n --dyn fault.dyn.json --solver bdf --out $A/${c}_gtopt_bdf.csv > $A/${c}_gtopt_bdf.log 2>&1
  $B --case $n --dyn fault.dyn.json --solver trap --h $h --out $A/${c}_gtopt_trap.csv > $A/${c}_gtopt_trap.log 2>&1
  $B --case $n --dyn fault.dyn.json --solver cheb --out $A/${c}_gtopt_cheb.csv > $A/${c}_gtopt_cheb.log 2>&1
  [ $c = cenp8 ] && continue
  cd $R
  andes-venv/bin/python -I tools/andes_bench.py cases/$c/$(raw $c) cases/$c/h.dyr $(fbus $c) trapezoid $h 0 10 $A/${c}_andes_trap.csv > $A/${c}_andes_trap.log 2>&1
  andes-venv/bin/python -I tools/andes_bench.py cases/$c/$(raw $c) cases/$c/h.dyr $(fbus $c) qndf $h 0 10 $A/${c}_andes_qndf.csv > $A/${c}_andes_qndf.log 2>&1
done
echo ACC DONE
