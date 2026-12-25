# REEC_C (BESS) vs OpenIPSL (openipsl-unverified)

OpenIPSL (<https://github.com/OpenIPSL/OpenIPSL>, BSD-3-Clause, commit
46b137b) prueba REECCU1 sólo en
`Tests.Renewable.PSSE.BESSPlant`: REGCA1 + REECCU1 + REPCA1
(`Electrical.Renewables.PSSE.BESS`, QFunctionality 4: control de Q de
planta) en la SMIB de `Tests.BaseClasses.SMIBRenewable` a 60 Hz, la red
de `../openipsl_repca1`.  OpenIPSL no marca `REECCU1` como
`VerifiedModel`: la entrada `reecc` del registro queda sin etiqueta
hasta la comparación.  Especificación: EPRI 3002027129 (2023) Fig. 4-7.

- Red (`openipsl_reecc1.json`): la de `../openipsl_repca1` (GEN1 =
  BESS 1,5 MW, |V| = 1 p.u.; falla en FAULT R = X = 0,5 p.u., de 2,00 a
  2,15 s; S_b = M_b = 100 MVA).
- `<Test>.dyn.json` (de `make_cases.py`): REGCA1 con los valores del
  test (Tg 0,017 s, Brkpt 0,1, lvpnt1 0,2, lvpnt0 0,05, Iqrmax/min ±99,
  Lvplsw), REECCU1 del test (Kqv 15, Iqh1/Iql1 ±0,75, Qmax/min ±0,75,
  Kqi 1, Kvi 1, Tiq 0,017 s, Pmin −0,667, Imax 1,11, Tpord 0,017 s,
  VDL de corriente reactiva Vq = 0/0,2/0,5/1 p.u.) y REPCA1 (Kp = 2).
  Zerox = 0,05 p.u. en vez del 0,5 por omisión de OpenIPSL: el test
  pone Brkpt = 0,1 bajo Zerox = 0,5, y gtopt exige zerox < brkpt
  (`range.order`).  Con Brkpt < Zerox, `LVPL.mo` de OpenIPSL es un
  escalón (0 bajo 0,5 p.u., Lvpl1 sobre).
- La referencia usa los mismos datos: `reference/REECC1_Z.mo` define
  `REECC1_Z.BESSPlant` (el BESSPlant de OpenIPSL con
  `RenewableGenerator(Zerox=0.05)` explícito) y las variantes SOC
  extienden ese modelo; `run_openmodelica.mos` simula
  `REECC1_Z.BESSPlant`, no el test de OpenIPSL sin modificar.  Con el
  Zerox = 0,5 por omisión los dos lados serían modelos distintos, iguales
  sólo mientras Vt > 0,5 p.u.
- `compare.py TEST OUT.csv` lista cada muestra con Vt < 0,5 p.u. en
  cualquiera de los dos lados y sale con código 1 (ahí Zerox importa:
  revisar que ambos usen 0,05); con la falla somera R = X = 0,5 p.u. no
  debería haber ninguna.
- `reference/REECC1_Z.mo`: las variantes.

| Test | T [s] | SOCini | Nota |
|---|---|---|---|
| BESSPlant | 999 | 0,5 | el test tal cual (el SOC no se mueve) |
| BESSPlantSOCmin | 0,1 | 0,3 | descarga a P0 = 0,015 p.u.: dSOC/dt = −0,15 /s, SOCmin = 0,2 en ≈ 0,667 s → Ipmax = 0; OpenIPSL con `integrator1(y_start=0)` |
| BESSPlantSOCminAsIs | 0,1 | 0,3 | sólo OpenIPSL: su `y_start = p00` parte el SOC en SOCini − p00 = 0,285 (SOCmin ≈ 0,1 s antes) |

La diferencia del arranque del SOC viene de `REECCU1.mo` (46b137b):
su `integrator1` se declara con `y_start = p00`, así que en t = 0 el SOC
es SOCini − p00 y no SOCini.

## Reproducir

```bash
python make_cases.py
OPENIPSL=<checkout> WORK=<scratch> reference/run_openmodelica.sh
python reference/select_columns.py <WORK> reference
gtopt_dyn --case openipsl_reecc1.json --dyn BESSPlantSOCmin.dyn.json \
  --t-end 5 --dt 0.001 --out out.csv \
  --out-signals GEN1.vm,FAULT.vm,RenewableController.soc
python compare.py BESSPlantSOCmin out.csv   # rc 1: Vt < 0,5 p.u.
```

## Resultados

Los resultados no están publicados aquí.  `compare.py` da máx |gtopt −
OpenIPSL| [p.u.] de Vt, SOC, Ipcmd, Iqcmd, Pgen y Qgen en 5 s, fuera de
±2 ms de los eventos.

## Licence of the data

The data derived from OpenIPSL (<https://github.com/OpenIPSL/OpenIPSL>),
BSD-3-Clause, Copyright (c) 2016-2026 Luigi Vanfretti, ALSETLab
(formerly SmarTS Lab) and contributors, stay under that licence:
[`LICENSE-OpenIPSL`](LICENSE-OpenIPSL).
