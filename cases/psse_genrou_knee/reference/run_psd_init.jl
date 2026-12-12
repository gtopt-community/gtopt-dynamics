# GENROU initial rotor angle of the SMIB reproducer in PSD.
using PowerSimulationsDynamics, PowerSystems, Logging
const PSID = PowerSimulationsDynamics
const PSY = PowerSystems
raw, dyr = ARGS[1:2]
Logging.disable_logging(Logging.Warn)
sys = System(raw, dyr; runchecks = false)
for b in get_components(PSY.ACBus, sys)
    PSY.get_bustype(b) == PSY.ACBusTypes.SLACK && PSY.set_bustype!(b, PSY.ACBusTypes.REF)
end
sim = Simulation(ResidualModel, sys, mktempdir(), (0.0, 1.0))
println("status ", sim.status)
ic = read_initial_conditions(sim)
for (k, v) in ic
    occursin("102", k) || continue
    println(k)
    for (n, x) in v
        println("  ", n, " = ", x)
    end
end
for b in get_components(PSY.ACBus, sys)
    println("bus ", get_number(b), " V ", get_magnitude(b), " angle_deg ", rad2deg(get_angle(b)))
end
