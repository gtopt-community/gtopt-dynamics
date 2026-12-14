English | [Español](README.es.md)

# IEEE 14-bus with a double-cage induction motor (ANDES reference)

Validation case of `cim5_array` against
[ANDES](https://github.com/CURENT/andes) 2.0.0 (GPL-3.0; H. Cui, F. Li,
K. Tomsovic, IEEE Trans. Power Systems 36(2), 2021,
doi:10.1109/TPWRS.2020.3017019), model `Motor5` (PSAT double-cage motor,
F. Milano, *Power System Modelling and Scripting*, Springer 2010,
ch. 15).

- Network, machines and loads: those of the `andes_ieee14_fload` case
  without the exponential loads (GENROU with constant Efd and Pm, `swing:
  "power"`; constant-impedance PQ loads).
- Motor at bus 4: Sn = 30 MVA, rs 0.01, xs 0.1, rr1 0.01, xr1 0.15,
  rr2 0.05, xr2 0.06, xm 3, Hm 0.5 s; torque c1 = 0.15, c2 = c3 = 0.075
  on the system base (ANDES uses c2·s² instead of c3·s²: with c2 = c3 it
  gives the polynomial in ω).  In ANDES the motor enters the power flow;
  its P, Q (30.147 MW, 17.944 Mvar) is here the demand `m4`, and
  gtopt-dynamics finds the same slip (0.011762) without a compensating
  shunt.
- Event: fault x = 0.1 p.u. at bus 4 from 1.0 s, cleared at 1.1 s (the
  motor recovers) or at 1.4 s (it stalls: s ≈ 0.28 and |V4| ≈ 0.54;
  ANDES stops the simulation at 1.576 s due to its angle-separation
  criterion).

Reproduce (ANDES 2.0.0; `Runtime.sparselib=spsolve`: the ANDES KLU fails
in the power flow with the motor):

```bash
cd reference
python run_andes_motor.py 1.1 andes_motor_1.1.csv   # + ieee14.raw de ANDES
python run_andes_motor.py 1.4 andes_motor_1.4.csv
```

`reference/andes_motor5_fault_b4_clear{1.1,1.4}.csv`: t, |V4|, slip, P,
Q and Te of the motor (system base), speed of GENROU 1, every 4 ms.
