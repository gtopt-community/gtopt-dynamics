# PIDGOV reference trajectories from PowerSimulationsDynamics.jl (its
# test_case58 setup: ThreeBusMulti, constant-impedance load, trip of line
# 101-102 at t = 1 s).  Usage:
#   julia --project=<PSD env> run_psd.jl ThreeBusMulti.raw <dyr> <out.csv>
using PowerSimulationsDynamics, PowerSystems, Sundials, Logging, DelimitedFiles
const PSID = PowerSimulationsDynamics
const PSY = PowerSystems
raw, dyr, out = ARGS[1:3]
Logging.disable_logging(Logging.Warn)
sys = System(raw, dyr; runchecks = false)
for l in get_components(PSY.StandardLoad, sys)
    transform_load_to_constant_impedance(l)
end
sim = Simulation!(ResidualModel, sys, mktempdir(), (0.0, 20.0),
                  BranchTrip(1.0, Line, "BUS 1-BUS 2-i_1"))
println("status ", sim.status)
@assert execute!(sim, IDA(); dtmax = 0.005, saveat = 0.005) ==
        PSID.SIMULATION_FINALIZED
res = read_results(sim)
t, v = get_voltage_magnitude_series(res, 102)
_, delta = get_state_series(res, ("generator-102-1", :δ))
_, w = get_state_series(res, ("generator-102-1", :ω))
_, vf = get_field_voltage_series(res, "generator-102-1")
_, tm = get_mechanical_torque_series(res, "generator-102-1")
_, gate = get_state_series(res, ("generator-102-1", :x_g6))
_, p = get_activepower_series(res, "generator-102-1")
open(out, "w") do io
    writedlm(io, ["t" "v102" "delta" "w" "efd" "tm" "gate" "pgen"], ',')
    writedlm(io, hcat(t, v, delta, w, vf, tm, gate, p), ',')
end
