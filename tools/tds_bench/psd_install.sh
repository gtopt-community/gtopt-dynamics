#!/bin/bash
# Install PowerSimulationsDynamics.jl in a dedicated Julia project
J=$HOME/.julia/juliaup/julia-1.11.9+0.x64.linux.gnu/bin/julia
export JULIA_NUM_PRECOMPILE_TASKS=8
cd "${BENCH_DIR:-$HOME/tmp/stab-bench}"
$J --project=psd-env -e 'using Pkg; Pkg.add(["PowerSimulationsDynamics","PowerSystems","Sundials","OrdinaryDiffEq","PowerNetworkMatrices","JSON3"]); Pkg.precompile(); Pkg.status()' > psd_install.log 2>&1
echo "EXIT $?" >> psd_install.log
