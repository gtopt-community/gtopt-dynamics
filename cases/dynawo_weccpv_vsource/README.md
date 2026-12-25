# REGC_B / REGC_C (planta FV WECC con fuente de tensión) vs Dynawo 1.8.0

Referencia: Dynawo v1.8.0 (RTE, MPL-2.0), binario
`Dynawo_Linux_v1.8.0.zip` (<https://github.com/dynawo/dynawo/releases/tag/v1.8.0>).  Ejemplos:

| Caso gtopt | Ejemplo Dynawo | Modelo Dynawo | Cadena WECC |
|---|---|---|---|
| `vs2_regcb.dyn.json` | `examples/DynaSwing/WECC/PV/WECCPVVoltageSource2` | `PhotovoltaicsWeccVoltageSource2` | REPC_A + REEC_B + REGC_B |
| `vs4_regcc.dyn.json` | `examples/DynaSwing/WECC/PV/WECCPVVoltageSource4` | `PhotovoltaicsWeccVoltageSource4` | REPC_A + REEC_B + REGC_C |

Curvas de referencia: `reference/outputs/curves/curves.csv` de cada
ejemplo (SHA-256 `24a8542c…27addf` y `ffa22432…cc3c`), reducidas por
`make_case.py --dynawo <release>` a `reference/dynawo_<caso>.csv`
(t [s]; P, Q, U en el lado AT y BT [p.u. de 100 MVA]; ω del PLL [p.u.]).
Especificación de los modelos: EPRI 3002027129, *Model User Guide for
Generic Renewable Energy System Models* (2023), Fig. 4-2 (REGC_B) y
4-3 (REGC_C).

## Red y eventos

Barra infinita INF — línea X = 0,3 p.u. — HV (PCC) — transformador
X = 0,15 p.u. (`XMvHvPu`) — LV (terminal del convertidor;
`XLvTrPu` = 0, `ConverterLVControl`).  Flujo inicial: P = 0,7 p.u.,
Q(PCC) = 0,2 p.u., |V(HV)| = 1,03714 p.u. ∠ 0,20389 rad, que da
|V(LV)| = 1,07086 p.u. y Q(LV) = 0,27391 p.u. (igual que
`LvMeasurements` de Dynawo en t = 0).  Eventos de la barra infinita:
tensión 0,5 p.u. de 4 a 8 s (`source_voltage`), frecuencia 1,01 p.u.
= 50,5 Hz de 16 a 16,5 s (`source_frequency`).  20 s.

## Parámetros (`photovoltaics_*` del `.par` → gtopt)

- REGC_B/C: `XSourcePu` 0,1 → `xe`, `RSourcePu` 0 → `re`, `tE` 0,005 s,
  `tG` 0,2 s (VS2; REGC_C no tiene Tg), `RrpwrPu` 10, `IqrMax/Min` ±20,
  `tFilterGC` 0,02 s → `tfltr`, `RateFlag` false → `rateflg` 0.  REGC_C:
  `Kip` 3, `Kii` 20.
- PLL: Dynawo usa ganancias en p.u. de ω (ω_PLL = 1 + Kp·vq + Ki∫vq,
  θ' = ω_nom·(ω_PLL − ω_ref)); gtopt (EPRI) en rad/s:
  `kppll` = 3·ω_nom = 942,48 rad/s/p.u., `kipll` = 20·ω_nom =
  6 283,19 rad/s²/p.u., `wmax/wmin` = ±0,5·ω_nom = ±157,08 rad/s
  (`OmegaMaxPu` 1,5 / `OmegaMinPu` 0,5), ω_nom = 2π·50 rad/s.  REGC_B con
  `frame` = `pll` (el REGCb de Dynawo usa el ángulo del PLL).
- El límite de corriente es el del REEC_B (`IMaxPu` 1,05); el REGC de
  Dynawo no tiene otro, así que `imax` = 99 p.u.
- REEC_B: `Kqv` 2, `Iqh1/Iql1` ±2, `Kqp` 1, `Kqi` 0,5, `Kvp` 1, `Kvi` 1,
  `QMax/Min` ±0,4, `VMax/Min` 1,1/0,9, `VDip/VUp` 0,9/1,1, `Dbd1/Dbd2`
  ±0,1, `VRef0` 1, `tRv` 0,02 s, `tIq` 0,02 s, `tP` 0,04 s, `tPord`
  0,02 s, `PQFlag` false (prioridad Q) → `pqflag` 0.
- REPC_A: `PPCLocal` (mide en HV: `busr` = HV, `line` = la línea HV–INF
  en su extremo HV), `RefFlag` 1, `VCompFlag` false → `vcflag` 0
  (Kc = 0), `FreqFlag` 1, `Kp` 0,1, `Ki` 1,5, `Kpg` 0,05, `Kig` 2,36,
  `tFilterPC` 0,04 s, `tFt` 1e-5 s, `tFv` 0,1 s, `tLag` 0,1 s → `tg`,
  `tp` 0,04 s, `DbdPu` 0,01 → [−0,01, 0,01], `FDbd1/FDbd2` 0,004/1 →
  `fdbd1` −0,004 p.u., `fdbd2` 1 p.u., `DDn` 20, `DUp` 0,001.
- No modelado: la protección LHVRT del ejemplo (`lhvrt`, U < 0,5 p.u.):
  en la referencia no dispara (P de 0,52 p.u. entre 4 y 8 s).

## Reproducir

```bash
python make_case.py --dynawo <dynawo release>
gtopt_dyn --case dynawo_weccpv_vsource.json --dyn vs2_regcb.dyn.json \
  --t-end 20 --out vs2.csv
python compare.py vs2_regcb vs2.csv
```

## Resultados

`compare.py` imprime máx |gtopt − Dynawo| [p.u.] fuera de ±2 ms de los
eventos; la tabla no está publicada aquí.  Valores de referencia
de Dynawo (VS2 / VS4): durante el hueco (5–8 s) P(HV) = 0,5207 /
0,5207 p.u., Q(HV) = 0,3977 / 0,3980 p.u., U(HV) = 0,6240 /
0,6241 p.u.; a 20 s P = 0,7004 / 0,7000 p.u., Q = 0,2328 / 0,2347 p.u.,
U = 1,0464 / 1,0469 p.u.

## Licence of the data

The data derived from Dynawo (<https://github.com/dynawo/dynawo>),
MPL-2.0, Copyright (c) RTE (<http://www.rte-france.com>), stay under
that licence: [`LICENSE-MPL-2.0`](LICENSE-MPL-2.0).
