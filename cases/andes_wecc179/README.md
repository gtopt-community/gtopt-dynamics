# WECC 179 bolted fault vs ANDES 2.0

WECC 179-bus system as shipped with ANDES
(<https://github.com/CURENT/andes/tree/master/andes/cases/wecc>,
`wecc.raw`, `wecc_full.dyr`), 29 GENROU machines; the controls of
`wecc_full.dyr` are dropped in all tools (`reference/wecc179_genrou.dyr`
is the harmonised dyr ANDES reads).  The 13 `inj*_BL` negative loads of
the raw are fixed injections at constant impedance
(`options.unmodeled_generator`), as ANDES and PSD treat them; ordinary
loads are constant impedance in all three tools.

Event: bolted three-phase fault at bus 47 (230 kV), r = 0, x = 1e-4
p.u., from 1.0 s to 1.1 s, no line opened; 10 s.

Swing form: `options.swing = "power"` (ANDES GENROU: M ω' = τm − τe −
D(ω − 1), τm constant).  With the PSS/E form (gtopt's default) the
relative rotor angles drift 45 mrad from ANDES by 10 s, because the
common-mode frequency rises ~1e-3 p.u. after the fault; ANDES and
PowerSimulationsDynamics 0.16.2 agree with each other within 0.9 mrad.

| gtopt-dynamics swing | max abs(error) of δ3 − δk, k in 35, 102, 161 |
|---|---|
| `power` | 0.3 mrad (0–10 s) |
| `pss_e` | 45 mrad (0–10 s) |

`reference/andes_wecc179_fault_b47.csv`: ANDES 2.0.0, fixed-step
trapezoid at half a cycle (`fixt=1`, `PV.pv2pq=0`, PQ loads to constant
impedance, the default), interpolated to a 10 ms grid: t, δ of the
machines at buses 3, 35, 102 and 161 [rad], ω at bus 3 [p.u.].
Reproduce with `reference/run_andes_wecc179.py wecc.raw
wecc179_genrou.dyr 47 trapezoid 0.008333333333333333 0 10 out.csv`
(a timing harness from the TDS benchmark, docs/benchmarks/tds-timing.md).
`PV.pv2pq` follows the gtopt-dynamics load flow of the comparison
(`ANDES_PV2PQ`, default 0: no Q limits, the raw's dispatch); here no
unit reaches a Q limit, and the references with 0 and 1 agree within
5e-9.

## With the 29 IEEEG1 governors

`wecc179_ieeeg1.dyn.json` adds the 29 IEEEG1 of `wecc_full.dyr` (still
no exciters or PSS; `reference/wecc179_ieeeg1.dyr` is what ANDES reads),
same fault.  `reference/andes_wecc179_ieeeg1_fault_b47.csv` is the ANDES
2.0.0 result in the same format (`run_andes_wecc179.py ...
wecc179_ieeeg1.dyr ...`, interpolated to 10 ms).  The governors pull
the speed back (ω3 at 10 s: 0.99948 p.u. against 1.00151 without them).

ANDES 2.0 converts the IEEEG1 gain K and PMAX/PMIN to the system base
but not the valve rate limits UO/UC, so its limits act as UO/UC system
p.u./s; PSS/E (and gtopt-dynamics) apply them in machine p.u./s.  The
machine bases here are 220 to 20000 MVA, and the rate limits bind
after the fault, so the two conventions give different results:

| gtopt-dynamics UO/UC | max abs(error) δ3 − δk | max abs(error) Δω3 |
|---|---|---|
| PSS/E (machine base) | 0.14 rad | 7.5e-4 p.u. |
| ANDES (× 100/mbase) | 3.3e-4 rad | 1.4e-6 p.u. |

`test_ieeeg1.cpp` ("IEEEG1: WECC 179 bolted fault vs ANDES 2.0") runs
both and requires the ANDES convention to match.
