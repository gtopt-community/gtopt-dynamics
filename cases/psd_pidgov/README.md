# PIDGOV hydro governor vs PowerSimulationsDynamics.jl (psd-only)

The PIDGOV test of PowerSimulationsDynamics.jl (PSD,
<https://github.com/NREL-Sienna/PowerSimulationsDynamics.jl>, BSD-3-Clause,
commit 03acde980e): `test/test_case58_pidgov.jl` with
`test/benchmarks/psse/PIDGOV/{ThreeBusMulti.raw,
ThreeBus_PIDGOV_GateFlag.dyr, ThreeBus_PIDGOV_PowerFlag.dyr}`, copied
here unchanged.  PSD ships no PSS/E results for PIDGOV (its comparison
is commented out, "TODO: Get PSSE CSV files"), so the reference is
PSD's own simulation: registry label `psd-only`.

- bus 101: GENCLS H = 0 behind x = 1e-5 (infinite bus), 1.05 p.u.
- bus 102: GENROU (no saturation) + SEXS + PIDGOV, 70 MW at 1.02 p.u.
- bus 103: 200 MW + j30 Mvar at constant impedance.
- line 101-102 trips at 1 s; 20 s.
- PIDGOV: Rperm 0.05, Treg 0.01, Kp 5, Ki 1, Kd 0.1, Ta 0.5, Tb 0.99,
  Dturb 0.001, gate curve (0.1, 0), (0.7, 0.3), (0.9, 0.5), (1, 0.9),
  Gmax 1, Gmin 0.05, Atw 1, Tw 0.6, Velmax/Velmin ±0.04;
  `feedback_flag` 1 (gate, `psd_pidgov.dyn.json`) and 0 (power, the
  test sets it).

`reference/psd_pidgov_{gate,power}.csv`: t, |V102|, δ [rad], ω, EFD, τm,
gate, Pgen every 5 ms from `reference/run_psd.jl` (PSD with Sundials
IDA, dtmax 5 ms, ResidualModel):

    julia --project=<PSD env> run_psd.jl ThreeBusMulti.raw \
        ThreeBus_PIDGOV_GateFlag.dyr psd_pidgov_gate.csv

Known differences: PSD's PIDGOV outputs the torque τm = Pm/ω and its
power feedback is the electrical torque; gtopt-dynamics's machines take
the power Pm, and the power feedback is Pe (the test compares Pm/ω with
τm).

Gate feedback: |V102| differs by up to 1.2e-4 p.u. in the first 0.2 s
after the trip, while τm and the gate agree to 1e-7.  A smooth check
separates the event from the model: the same system with no trip and a
0.05 p.u. P_ref step at 1 s (PSD `ControlReferenceChange`) gives |V102|
4.7e-10, δ 3.6e-9 rad, ω 5.0e-11, τm 6.2e-9, gate 1.0e-9.  The model
matches; the trip-time |V| gap belongs to how the two solvers restart
at the switching (PSD's IDA with tighter tolerances, 1e-10, fails with
"Unstable" on this case, so the reference could not be tightened).

## Licence of the data

The data derived from PowerSimulationsDynamics.jl
(<https://github.com/NREL-Sienna/PowerSimulationsDynamics.jl>),
BSD-3-Clause, Copyright (c) 2020, 2023 Alliance for Sustainable Energy,
LLC and The Regents of the University of California, stay under that
licence:
[`LICENSE-PowerSimulationsDynamics`](LICENSE-PowerSimulationsDynamics).
