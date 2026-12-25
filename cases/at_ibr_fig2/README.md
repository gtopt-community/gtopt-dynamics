# Zona de no desconexión de una IBR GFL (AT IBR 2026, Figura 2)

Caso sintético de la protección de *ride-through* de IBR
(`ibr_protection_array`, `docs/protections.md`).  Fuente: Comisión
Nacional de Energía, *Anexo Técnico: Exigencias mínimas para IBR*
(2026), Art. 4-1 b, Figura 2 (GFL; la Figura 1 de las GFM, Art. 3-1,
es la misma curva), Art. 4-1 d (salto de fase 25°), Art. 3-8 (GFM,
30°); NTSyCS (2026) Art. 5-40 c (despeje ≤ 120 ms en ≥ 200 kV) y
Art. 3-10 (frecuencia y RoCoF de unidades basadas en convertidores).
La curva se escribió desde los números del texto; el documento no se
copia aquí.

## La curva como dato

`at_ibr_2026_gfl.prot.json` (biblioteca de protecciones; la usan los
`dyn.json` por `protection_files`): T0 = 0, T1 = 120 ms, T2 = T1 +
20 ms = 140 ms, T3 = 1000 ms; la tensión permitida es 0 p.u. hasta T2,
una rampa hasta 0,8 p.u. en T3 y 0,8 p.u. después.  La duración
permitida bajo v es t(v) = T2 + (T3 − T2)·v/0,8 [s].  Cada punto
(t_k, v_k) es una etapa de tiempo definido "|V| < v_k durante más de
t_k"; con v_k = 0,05·k p.u. (k = 1…16) en la esquina superior de cada
escalón, la protección nunca dispara dentro de la zona y dispara a lo
más un escalón tarde (≤ 54 ms).  Además: sobretensión 1,1 < V ≤ 1,2 p.u.
durante 1 s (y > 1,2 p.u. tras 20 ms), frecuencia < 47,5 Hz o
> 51,5 Hz durante 0,2 s, |RoCoF| > 2 Hz/s durante 0,5 s y salto de fase
> 25° (supervisado: sólo con |V| > 0,5 p.u.).

El cese momentáneo (corriente cero, sin desconexión, recuperación) no
es la protección sino el control: REEC_D `vblkl` = 0,1 p.u.,
`tblkdelay` = 20 ms.

## Red y eventos

INF (fuente ideal) — línea X = 0,25 p.u. — PCC (220 kV) — transformador
X = 0,1 p.u. — LV (33 kV), REGC_B + REEC_D, 80 MW en 100 MVA.  La
protección mide el PCC (lado de mayor tensión, como pide el Art. 4-1 b).

| Caso | Evento | Esperado |
|---|---|---|
| `inside.dyn.json` | falla franca en PCC de 0,5 s a 0,62 s (T1) | dentro de la zona: bloqueo de corriente (cese momentáneo) y sin disparo |
| `outside.dyn.json` | INF a 0,5 p.u. de 0,5 s a 1,7 s | fuera de la zona antes de 1,0 s (t(0,8)): disparo de PV |

Las pruebas exactas de los tiempos (fuente medida en la barra ideal,
p. ej. 0,32 p.u. por 0,6 s → disparo a 0,1 + 0,51625 s) están en
`test/source/test_ibr_protection.cpp`.

## Robustez de red: SCR y ESCR

**ESCR: convención CIGRE**:
ESCR = (S''k(POI) − Q_sh)/P_r, con Q_sh los shunts / filtros del POI a
tensión nominal (`b_shunt` [MVAr a 1 p.u.]) y P_r la potencia NOMINAL
de la planta (100 MVA de `mbase`, no los 80 MW despachados); el texto
del AT IBR 2026 Art. 4-8, S''k/(P_r + K), sólo con `--escr-mode
at_ibr_2026`; el MIESCR multi-infeed de CIGRE (TB 364) se informa al
lado (`docs/short-circuit.md`).  `at_ibr_fig2.sc.json` fija el POI de
la planta en el PCC de 220 kV (uid 2, donde mide la protección):
`gtopt_dyn --short-circuit --case at_ibr_fig2.json --dyn
inside.dyn.json --sc at_ibr_fig2.sc.json --scr` da S''k = 100/|5e-6 +
j(1e-4 + 0,25)| = 399,840063895 MVA, Q_sh = 0, K = 0: SCR = ESCR =
MIESCR = 3,99840063895 ≈ 4,0 (cumple; fijado en
`test/source/test_short_circuit.cpp`, "ESCR of cases/at_ibr_fig2
pinned").  Sin el side-car el POI es la barra LV de 33 kV, detrás del
transformador: S''k = 285,63 MVA y SCR = ESCR = 2,856 (el valor que se
informaba antes).

## Resultados

Este archivo no trae una tabla de resultados; los tiempos y los valores
de SCR / ESCR los fijan las pruebas citadas arriba.
