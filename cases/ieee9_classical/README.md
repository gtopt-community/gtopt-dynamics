English | [Español](README.es.md)

# IEEE 9-bus (WSCC), classical model

Data from P. M. Anderson and A. A. Fouad, *Power System Control and
Stability*, 2nd ed., IEEE Press/Wiley, 2003, Example 2.6 (also in
Sauer & Pai, *Power System Dynamics and Stability*, 1998).  GENCLS
machines (power form of the swing equation, D = 0), constant-impedance
loads.  Event: three-phase fault at B7 at t = 1 s (g = 1e4 p.u.),
cleared at t = 1.083 s by opening line 5-7.

There are no trajectories published in an open format: the reference is
an independent integrator (Kron reduction to the internal nodes + RK4
with a 1e-4 s step) in `test/source/test_validation.cpp`.
