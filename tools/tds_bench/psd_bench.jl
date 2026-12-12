# PowerSimulationsDynamics.jl timing harness.
# usage: julia --project=psd-env psd_bench.jl RAW DYR FAULT_BUS(0=flat) SOLVER TF REPS [CSV]
#   SOLVER: ida | trap (Trapezoid, fixed dt = 1/(2 f)) | rodas (Rodas5P adaptive)
# Phases per repetition: load (System from raw+dyr), build (Simulation:
# PF + initialisation), run (execute! only).  Repetition 1 includes JIT.
using PowerSimulationsDynamics, PowerSystems, Sundials, OrdinaryDiffEq
using SparseArrays, Logging, JSON3, DelimitedFiles
const PSID = PowerSimulationsDynamics
const PSY = PowerSystems
import PowerNetworkMatrices as PNM
import Pkg
raw, dyr, busstr, solvers, tfs, repss = ARGS[1:6]
csv = length(ARGS) >= 7 ? ARGS[7] : ""
fault_bus = parse(Int, busstr); tf = parse(Float64, tfs); reps = parse(Int, repss)
fbase = 60.0
vers = Dict(string(p.name) => string(p.version) for p in values(Pkg.dependencies())
            if p.name in ("PowerSimulationsDynamics", "PowerSystems", "Sundials",
                          "OrdinaryDiffEq", "PowerNetworkMatrices"))
Logging.disable_logging(Logging.Warn)
for solver in split(solvers, ","), rep in 1:reps
    t0 = time_ns()
    sys = System(raw, dyr; runchecks = false)
    # PowerSystems 5.12 marks area swing buses (raw area data) as SLACK;
    # PowerFlows 0.16.4 only knows REF/PV/PQ (KeyError): they are PV buses
    for b in get_components(PSY.ACBus, sys)
        PSY.get_bustype(b) == PSY.ACBusTypes.SLACK &&
            PSY.set_bustype!(b, PSY.ACBusTypes.PV)
    end
    for l in get_components(PSY.StandardLoad, sys)
        transform_load_to_constant_impedance(l)
    end
    load_ms = (time_ns() - t0) / 1e6
    perts = PSID.Perturbation[]
    if fault_bus > 0
        Y = PNM.Ybus(sys; include_constant_impedance_loads = false)
        Y0 = SparseMatrixCSC{ComplexF32, Int}(Y[:, :])
        Yf = copy(Y0)
        i = Y.lookup[1][fault_bus]
        Yf[i, i] += ComplexF32(1 / (1e-4im))
        push!(perts, NetworkSwitch(1.0, Yf))
        push!(perts, NetworkSwitch(1.1, Y0))
    end
    model = solver == "ida" ? ResidualModel : MassMatrixModel
    t1 = time_ns()
    sim = Simulation(model, sys, mktempdir(), (0.0, tf), perts;
                     console_level = Logging.Error, file_level = Logging.Error)
    build_ms = (time_ns() - t1) / 1e6
    t2 = time_ns()
    st = if solver == "ida"
        execute!(sim, IDA(); reltol = 1e-4, abstol = 1e-6, saveat = 0.01, enable_progress_bar = false)
    elseif solver == "ida_dt"
        execute!(sim, IDA(); reltol = 1e-4, abstol = 1e-6, dtmax = 0.01, saveat = 0.01, enable_progress_bar = false)
    elseif solver == "ida6"
        execute!(sim, IDA(); reltol = 1e-6, abstol = 1e-8, saveat = 0.01, enable_progress_bar = false)
    elseif solver == "trap"
        execute!(sim, Trapezoid(); dt = 1 / (2 * fbase), adaptive = false,
                 saveat = 0.01, enable_progress_bar = false)
    else
        execute!(sim, Rodas5P(); reltol = 1e-4, abstol = 1e-6, saveat = 0.01, enable_progress_bar = false)
    end
    run_ms = (time_ns() - t2) / 1e6
    res = read_results(sim)
    if res === nothing
        println("RESULT ", JSON3.write(Dict("tool" => "psd", "solver" => solver,
            "rep" => rep, "raw" => raw, "bus" => fault_bus,
            "status" => string(sim.status), "load_ms" => load_ms,
            "build_ms" => build_ms, "run_ms" => run_ms)))
        flush(stdout)
        continue
    end
    sol = res.solution
    out = Dict("tool" => "psd", "versions" => vers, "raw" => raw, "bus" => fault_bus,
               "solver" => solver, "tf" => tf, "rep" => rep,
               "status" => string(st), "load_ms" => load_ms, "build_ms" => build_ms,
               "run_ms" => run_ms, "n_states" => length(sol.u[1]),
               "steps" => sol.stats.naccept, "f_evals" => sol.stats.nf,
               "jac_evals" => sol.stats.njacs, "factorizations" => sol.stats.nw,
               "buses" => length(collect(get_components(PSY.ACBus, sys))),
               "time_log" => res.time_log)
    println("RESULT ", JSON3.write(out))
    flush(stdout)
    if rep == reps && csv != "" && string(st) == "SIMULATION_FINALIZED"
        gens = sort([PSY.get_name(g) for g in get_components(PSY.DynamicGenerator, sys)])
        ts = get_state_series(res, (gens[1], :δ))[1]
        cols = Any[ts]
        hdr = ["t"]
        for g in gens
            push!(cols, get_state_series(res, (g, :δ))[2]); push!(hdr, "delta_" * g)
        end
        writedlm(replace(csv, "SOLVER" => solver), vcat(permutedims(hdr), hcat(cols...)), ',')
    end
end
