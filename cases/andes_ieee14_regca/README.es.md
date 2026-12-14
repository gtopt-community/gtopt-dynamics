[English](README.md) | Español

# IEEE 14 barras con un REGC_A (referencia ANDES)

Caso de validación de `regca_array` (WECC REGC_A, PSS/E REGCA1) contra
[ANDES](https://github.com/CURENT/andes) 2.0.0 (GPL-3.0; H. Cui, F. Li,
K. Tomsovic, "Hybrid Symbolic-Numeric Framework for Power System
Modeling and Analysis", IEEE Trans. Power Systems 36(2), 2021,
doi:10.1109/TPWRS.2020.3017019).

- Red: `andes/cases/ieee14/ieee14.raw` (IEEE 14 barras, PSS/E rev 32)
  convertida con `psse2gtopt --dyr`.
- Dinámica (`reference/ieee14_regca.dyr`): los GENROU de `ieee14.dyr` en
  las barras 1, 3, 6 y 8, sin excitatrices ni gobernadores (Efd y Pm
  constantes); la unidad de la barra 2 es un REGCA1 con los datos WECC
  por defecto (EPRI 3002006525, tabla 2-1) y comandos Ipcmd / Iqcmd
  constantes (sin REEC).
- Cargas PQ de impedancia constante (ANDES `PQ.pq2z = 1`, el modelo por
  omisión de gtopt-dynamics sin `zip_load_array`).
- Consignas de tensión: las `VS` del RAW (1.03 / 1.03 / 1.01 / 1.03 /
  1.03).  El flujo de carga de ANDES no aplica los límites de Q; el RAW
  resuelto tiene la barra 2 en Qmax (|V| = 1.0197), por eso se fija
  `v_set` de g2_1 en 1.03 como en ANDES.
- Evento: falla en la barra 2 con x = 0.05 p.u. entre 1.0 y 1.15 s.

Diferencia de convención: ANDES limita el lado derecho de
`Tg·dIp/dt = Ipcmd − Ip` con `Rrpwr` (`LagAntiWindupRate`, igual en Iq
con `Iqrmax` / `Iqrmin`), es decir dIp/dt ≤ Rrpwr/Tg; la especificación
WECC (y gtopt-dynamics por omisión) limita dIp/dt ≤ Rrpwr [p.u./s].
Con Rrpwr = 10 la recuperación de Ip en ANDES no queda limitada
(≈ 18 p.u./s, la del retardo libre).  El caso usa los datos verdaderos
(Rrpwr = 10) con `rate_convention: "andes"` en el registro `regca`, que
reproduce la convención de ANDES sin editar datos.

Reproducir (ANDES 2.0.0 en un venv, con `ieee14.raw` de ANDES):

```bash
cd reference
python run_andes.py 0.05 ieee14_regca.dyr andes_xf0.05.csv
```

`reference/andes_regca1_fault_b2.csv`: t, |V2|, Ip, Iq, Vf, Pe, Qe
(Pe / Qe en la base del sistema, 100 MVA = mbase), cada 2 ms más las
muestras de los eventos.

Fuentes del modelo: WECC REMTF, *WECC Second Generation Wind Turbine
Models* (2014); EPRI 3002006525, *Model User Guide for Generic Renewable
Energy System Models* (2015).

## REEC_A: Pref ramp (dPmax)

`ieee14_reeca_ramp.dyn.json` / `ieee14_reeca_ramp_andes.dyn.json`: the
same IEEE 14 with a REECA1 on the bus-2 REGCA1 (`reference/
ieee14_reeca.dyr`: flags 0, Kqv 0, Vmax/Vmin 2.0/0.0 and VDL tables at
1.6 so that ANDES initialises; dPmax/dPmin ±0.1 p.u./s, Tpord 0.04 s);
Pref +0.2 p.u. at 1 s (ANDES `Alter` on `REECA1.Pref0`, gtopt
`reference_change` ref `pref`), 5 s.

```bash
cd reference
python run_andes_reeca.py ieee14_reeca.dyr andes_reeca_pref_ramp.csv
```

`reference/andes_reeca_pref_ramp.csv`: t, Pref, pfilt (the rate-limited
Pref), Pord, Ipcmd, Pe (ANDES 2.0.0).  ANDES limits tpfilt·dPref/dt
(LagRate), so Pref reaches 0.6 in ~0.05 s; with `rate_convention:
"andes"` gtopt's ramp slope is 5.000000 p.u./s (ANDES 4.99993), the
filtered Pref matches to 2.0e-9 p.u. outside the 40 ms ramp, and within
it to 2.5e-4 p.u. (Pord 1.3e-4 p.u.): ANDES (implicit trapezoidal,
0.1 ms then 1 ms steps) applies the Alter half a 0.1 ms step late, 5
p.u./s × 5e-5 s.  The
default `"wecc"` ramps Pref at 0.1 p.u./s from 1 to 3 s (within 7.4e-4
p.u. of the hand ramp, the tpfilt lag at the end), Pord lagging by
Tpord·0.1 = 0.004 p.u.

## REPC_A: Qref and Plant_pref steps

`ieee14_repca_andes.dyn.json`: the REEC_A case above plus a REPCA1 on
the bus-2 unit (`reference/ieee14_repca.dyr`): Q control (RefFlag 0),
P control (Fflag 1), line 2-3 measured at bus 2, regulated bus 2,
Kp 1, Ki 2, Kpg 1, Kig 2, Tp 0.05 s, Tg 0.1 s, no deadbands and no
droop.  Qref −0.05 p.u. at 1 s and Plant_pref +0.05 p.u. at 2 s (ANDES
`Alter` on the services `REPCA1.Qline0` / `Pline0`, gtopt
`reference_change` with `ref` = `ref` / `plant_pref`), 4 s.
`ieee14_regca_b0.json` + `ieee14_repca_andes_b0.dyn.json`: the same with
b = 0 on line 2-3 in both tools.

```bash
cd reference
python run_andes_repca.py ieee14_repca.dyr andes_repca.csv
python run_andes_repca.py ieee14_repca.dyr andes_repca_b0.csv b0
```

`reference/andes_repca*.csv` (every 2 ms): t, the filtered line P and Q
(s4, s1), the PI outputs s2 / s5, Pext, Qext, the REECA1 Pref / Qref,
the REGCA1 Pe / Qe and |V2| [p.u., system base = mbase = 100 MVA].
ANDES's Pext / Qext are increments over the REEC's initial Pref0 /
Qref0; gtopt's REPC outputs are the absolute Pref / Qext, compared as
deviations from t = 0.

Max |gtopt − ANDES| [p.u.], tight tolerance (`test_repca.cpp`):

| Case | Window | Pline | Qline | Pext | Qext |
|---|---|---|---|---|---|
| b = 0 | Q step, 1-2 s | 8.8e-5 | 7.9e-5 | 1.5e-4 | 8.1e-5 |
| b = 0 | P step, 2-4 s | 5.0e-4 | 3.0e-4 | 1.6e-3 | 8.2e-4 |
| IEEE 14 | Q step, 1-2 s | 9.0e-5 | 6.0e-4 | 1.4e-4 | 1.3e-3 |

- ANDES computes the line current from r + jx only (no charging, no
  taps).  With the IEEE 14 line 2-3 (b = 0.0438 p.u.) its Qline is
  gtopt's plus b/2·V² = 0.023234 p.u. at t = 0 (both tools agree on
  this offset to 1e-6), and the Q loop integrates the change of that
  term as V2 moves.  The b = 0 variant removes it.
- No unit has a governor: the P step accelerates the whole system (the
  GENROU speeds drift ~0.4 % by 4 s), and the two tools' machine models
  part slowly under that drift, so the P window is a loose check.  The
  REPC itself is checked closely by the OpenIPSL cases
  (`../openipsl_repca1`).
- ANDES's REPCA1 uses `PITrackAW` (ks = 2) for both PIs and holds the
  Q PI input (`VarHold`) under Vfrz; neither limit nor freeze acts here.
