# GENROU initialisation below the saturation knee (WECC 240 unit 3731 'NH')

Machine-infinite bus with exactly the GENROU of WECC 240 unit 3731 'NH'
(`240busWECC_2018_PSS.dyr`, PowerSimulationsDynamics.jl test data):
T'do 6, T''do 0.5, T'qo 1, T''qo 0.05 s, H 2.79 s, Xd 1.4, Xq 1.35,
X'd 0.3, X'q 0.6, X''d 0.2, Xl 0.1, S(1.0) = 0.03, S(1.2) = 0.4,
400 MVA, at its WECC 240 operating point: P = 222 MW, Q = -188.883 Mvar
(strongly under-excited), |V| = 0.99905 p.u.  Bus 101 is an infinite bus
(GENCLS, H = 0); line x = 0.1 p.u., |V101| chosen so the load flow gives
that Q at bus 102.

|psi''| = 0.911 is below the PSS/E quadratic knee A = 0.933 (from S(1.0)
and S(1.2)), so PSS/E saturation is exactly zero and the rotor angle is
the unsaturated phasor angle(V + j Xq I).

| Tool | delta - theta_V |
|---|---|
| gtopt-dynamics | 64.2981 deg |
| ANDES 2.0.0 (`PV.pv2pq = 0`) | 64.2981 deg |
| angle(V + j Xq I) | 64.2981 deg |
| PowerSimulationsDynamics 0.16 | 64.116 deg |
| PowerSimulationsDynamics, S(1.0) = S(1.2) = 0 | 64.2981 deg |

PSD's quadratic saturation Se = B (x - A)^2 / x has no knee (it is not
zero below A), hence its 0.18 deg.  The other states agree too (e'q
0.521951, e'd 0.500115, psi_kd 0.462835, psi_kq 0.833525).

Why it is here: in the WECC 240 comparison against ANDES this unit
showed a 14.9 deg offset at t = 0.  It was the benchmark's
`PV.pv2pq = 1` (the raw's Q is below the unit's Qmin -1.21, ANDES
clamped it), not the machine initialisation; see
`cases/psid_wecc240/README.md`.  `test_genrou_knee.cpp` pins the angle,
the zero saturation below the knee, and that saturation above the knee
moves it.

Reproduce (reference/): `run_andes_init.py smib3731.raw smib3731.dyr`
(ANDES 2.0.0), `julia --project=<PSD env> run_psd_init.jl smib3731.raw
smib3731.dyr` (PowerSimulationsDynamics).
