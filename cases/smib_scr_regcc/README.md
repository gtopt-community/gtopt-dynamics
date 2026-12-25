# Barrido de red débil: REGC_C en una SMIB con SCR de 3 a 1,5

Una planta GFL de 100 MVA (REGC_C con lazos internos de corriente y
PLL, EPRI 3002027129 (2023) Fig. 4-3; REEC_D, Fig. 4-8) con 80 MW tras
un transformador X = 0,1 p.u., en un POI de 220 kV alimentado desde una
fuente ideal por una línea X_g.  SCR = S''k(POI)/P con S''k =
S_base/X_g, P = 100 MW: X_g = 1/SCR [p.u. en 100 MVA].

| Archivo | SCR | X_g [p.u.] | S''k(POI) [MVA] | |V(LV)| inicial [p.u.] |
|---|---|---|---|---|
| `scr_3.0.json` | 3,0 | 0,3333 | 300 | 1,0140 |
| `scr_2.5.json` | 2,5 | 0,4 | 250 | 1,0163 |
| `scr_2.0.json` | 2,0 | 0,5 | 200 | 1,0198 |
| `scr_1.5.json` | 1,5 | 0,6667 | 150 | 1,0262 |

|V(POI)| = 1 p.u. en el flujo inicial.  Evento (`regcc.dyn.json`): falla
trifásica en el POI, X_f = 0,05 p.u., de 0,5 a 0,65 s.

El AT IBR 2026 (CNE) Art. 4-8 exige SCR ≥ 3 y ESCR ≥ 1,5 en el POI de
una IBR GFL; `gtopt_dyn --short-circuit --case scr_2.0.json --dyn
regcc.dyn.json --sc regcc.sc.json --scr` informa SCR, Q_sh, K, ESCR y
MIESCR por POI y advierte bajo esos límites (umbrales `--scr-min` /
`--escr-min`) que el modelo RMS de secuencia positiva no es confiable y
recomienda un estudio EMT.  `regcc.sc.json` (side-car de cortocircuito)
fija el POI de la planta en la barra de 220 kV (uid 2) con P_r =
100 MW; sin él el reporte mide en la barra LV de 33 kV, detrás del
transformador (S''k = 166,64 MVA, ESCR 1,666 en `scr_2.0.json`, el valor
que se informaba antes de agregar el side-car).

**ESCR: convención CIGRE**, la de omisión:

    ESCR = (S''k(POI) − Q_sh) / P_r

con Q_sh la potencia reactiva de los shunts / filtros del POI a tensión
nominal (`b_shunt` de la barra [MVAr a 1 p.u.], capacitiva > 0) y P_r
la potencia NOMINAL de la planta (`p_rated_mw`, si no `sn_mva`, si no
el `mbase` del modelo dinámico), nunca la P despachada.  El texto del
AT, S''k/(P_r + K) con el factor de interacción K de las otras IBR,
sólo con `--escr-mode at_ibr_2026`.  Junto al ESCR se informa el MIESCR
multi-infeed de CIGRE (TB 364, WG B4.41, 2008): (S''k − Q_sh)/(P_r +
Σ_j MIIF_ij·P_j), `docs/short-circuit.md`.  Este caso es una sola
planta (K = 0) sin filtros (Q_sh = 0): ESCR = MIESCR = SCR.

Valor fijado por `test/source/test_short_circuit.cpp` ("ESCR of
cases/smib_scr_regcc pinned", tolerancia relativa 1e-9) en
`scr_2.0.json` con `regcc.sc.json`: Z_th(POI) = 5e-6 + j(1e-4 + 0,5)
p.u. (X'd de la fuente GENCLS 1e-4 p.u., R = 0,05·X'd), S''k =
100/|Z_th| = 199,960007988 MVA, P_r = 100 MW (no los 80 MW
despachados): ESCR = (199,960007988 − 0)/100 = 1,99960007988 ≈ 2,0, el
SCR de diseño del archivo.  Con 20 MVAr de filtros en el POI: ESCR =
(199,960007988 − 20)/100 = 1,79960007988 (texto AT: 1,99960007988).
Sin side-car (barra LV): 100/|5e-6 + j0,6001|/100 = 1,66638893512.

## Resultados

Este archivo no trae una tabla de resultados.  Para cada SCR se informan S''k y SCR del reporte de cortocircuito (esperado: los de
la tabla, con c = 1) y, de la simulación, el amortiguamiento y el
tiempo de establecimiento de P y |V(POI)| tras el despeje [s].
