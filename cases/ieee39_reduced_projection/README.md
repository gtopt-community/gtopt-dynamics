# IEEE 39 barras: red reducida → despacho → red completa proyectada

Caso de validación de la proyección reducida → completa (el despacho
de una red reducida llevado a la red completa).  Prueba: `test/source/test_network_projection.cpp`
("projection IEEE 39 -> 18 buses").

## Fuente

- Red completa: `cases/pf2gtopt_ieee39/IEEE_39.net.json`, la exportación
  DGS del sistema New England de 39 barras de DIgSILENT (VeraGrid,
  MPL-2.0; ver el README de ese caso).  Datos de red originales: T. Athay,
  R. Podmore, S. Virmani, "A Practical Method for the Direct Analysis of
  Transient Stability", IEEE Trans. PAS-98(2):573–584, 1979,
  doi:10.1109/TPAS.1979.319407.
- Red reducida: `ieee39_r18.net.json` y el mapa
  `ieee39_r18.network_map.json`, escritos por `make_case.py` con el
  equivalente de corredor de gtopt (`gtopt_reduce_network.aggregate_lines`:
  reactancia en paralelo, R que conserva las pérdidas a plena carga).
- Referencia independiente: `reference.py` (Newton–Raphson polar en
  numpy, modelo π de MATPOWER; no comparte código con el C++) escribe
  `reference.csv`, `reference_summary.csv` y
  `ieee39_load105_projected.net.json`.

Los archivos `*.net.json`, `*.network_map.json` y `reference*.csv` se
derivan de `IEEE_39.net.json` y quedan bajo MPL-2.0, como ese caso.

```bash
python3 -P make_case.py --gtopt-scripts <checkout de gtopt>/scripts
python3 -P reference.py
```

## Reducción

Partición fija de 39 → 18 barras: 9 grupos de AT (representante entre
paréntesis) más las 9 barras de generación 30–38, que quedan solas.

| Grupo | Barras completas |
|---|---|
| (39) | 1, 9, 39 |
| (2) | 2, 3, 25 |
| (6) | 4, 5, 6, 7, 8 |
| (10) | 10, 11, 12, 13 |
| (14) | 14, 15 |
| (16) | 16, 17, 18, 21, 24 |
| (19) | 19, 20 |
| (22) | 22, 23 |
| (26) | 26, 27, 28, 29 |

- 46 ramas → 21 corredores (uids 101–121) y 25 ramas internas que se
  descartan, como hace el reductor.
- Un corredor de un solo miembro conserva el tap y la carga de su
  miembro: es el mismo elemento.  El corredor 115 (16–22) tiene dos
  miembros, 21–22 y 23–24; el segundo va en sentido contrario al
  corredor.  El corredor 106 (2–39) también va en contra de su miembro
  1–2.
- Unidades y demandas conservan su uid, como en `gtopt_reduce_network`
  (solo cambia la barra), así que el mapa de unidades es uno a uno.

## Puntos de operación

El "despacho" es el flujo AC de la red reducida.  La P de las unidades
la fija el punto; la slack G 02 (barra 31, como en el informe de
DIgSILENT; ver el README de `pf2gtopt_ieee39`) cierra el balance.

| Punto | Definición |
|---|---|
| `base` | P de base del caso completo |
| `load105` | demandas (P y Q) y unidades × 1,05 |
| `g10_off` | `base` con G 10 (barra 30, 250 MW) fuera de servicio: commitment (no la slack) |

## Resultados

Los números son de `reference.py`.  La prueba C++ exige que gtopt-dynamics
los reproduzca con |Δ| < 1e-6 MW por corredor, 1e-8 p.u. en |V| y 1e-5°.

**Ida y vuelta.**
- Con el punto `base`, la red completa proyectada reproduce el flujo AC
  del caso completo original: max |ΔV| = 0 p.u. en la referencia
  (prueba C++: < 1e-9 p.u.).
- El balance por barra reducida (Σ P generada y Σ P de demanda,
  reducida contra proyectada) es exacto (< 1e-9 MW) en los tres puntos.

Así, la proyección no agrega error propio.  Lo que sigue mide **la
reducción**, y es lo que el informe de la proyección debe hacer visible.

| Punto | Error máx. de corredor [MW] (corredor) | RMS [MW] | Error máx. [%] (\|P_red\| ≥ 1 MW) | max \|Δ\|V\|\| [p.u.] | max \|Δθ\| [°] (ref. barra slack) | Pérdidas red. / compl. [MW] | Redespacho de la slack [MW] |
|---|---|---|---|---|---|---|---|
| `base` | 130,81 (108) | 47,99 | 425,1 (110) | 0,0267 | 6,64 | 29,47 / 46,25 | +16,79 |
| `load105` | 137,62 (108) | 50,55 | 422,1 (110) | 0,0254 | 6,95 | 32,62 / 51,31 | +18,69 |
| `g10_off` | 194,23 (108) | 64,08 | 1 097,1 (103) | 0,0252 | 4,51 | 28,96 / 47,09 | +18,13 |

Corredores del punto `base` (P en el extremo `bus_a` del corredor):

| Corredor | Miembros | P reducida [MW] | Σ P completa [MW] | Error [MW] | Error [%] |
|---|---|---|---|---|---|
| 101 (2–6) | 1 | 174,46 | 91,99 | −82,47 | 47,3 |
| 102 (2–16) | 1 | −47,91 | −51,37 | −3,47 | 7,2 |
| 103 (2–26) | 1 | 17,36 | 71,26 | +53,90 | 310,4 |
| 104 (2–30) | 1 | −250,00 | −250,00 | 0,00 | 0,0 |
| 105 (2–37) | 1 | −538,29 | −538,34 | −0,05 | 0,0 |
| 106 (2–39) | 1 | 98,37 | 124,60 | +26,22 | 26,7 |
| 107 (6–10) | 1 | −451,54 | −362,92 | +88,62 | 19,6 |
| 108 (6–14) | 1 | −139,13 | −269,94 | −130,81 | 94,0 |
| 109 (6–31) | 1 | −497,37 | −514,15 | −16,79 | 3,4 |
| 110 (6–39) | 1 | 6,07 | −19,73 | −25,79 | 425,1 |
| 111 (10–14) | 1 | 189,53 | 277,74 | +88,21 | 46,5 |
| 112 (10–32) | 1 | −650,00 | −650,00 | 0,00 | 0,0 |
| 113 (14–16) | 1 | −270,07 | −313,47 | −43,40 | 16,1 |
| 114 (16–19) | 1 | −500,37 | −500,18 | +0,19 | 0,0 |
| 115 (16–22) | 2 | −955,89 | −955,69 | +0,19 | 0,0 |
| 116 (16–26) | 1 | 67,73 | 18,87 | −48,86 | 72,1 |
| 117 (19–33) | 1 | −628,75 | −629,02 | −0,27 | 0,0 |
| 118 (19–34) | 1 | −503,47 | −503,08 | +0,39 | 0,1 |
| 119 (22–35) | 1 | −650,00 | −650,00 | 0,00 | 0,0 |
| 120 (22–36) | 1 | −558,56 | −558,56 | 0,00 | 0,0 |
| 121 (26–38) | 1 | −824,50 | −824,76 | −0,26 | 0,0 |

**Lectura.**
- Los corredores radiales (las unidades de generación y el corte 16–19 /
  16–22 hacia el sur) coinciden a menos de 0,4 MW.  Ahí el flujo lo fija
  la inyección, no la impedancia.
- Los corredores del anillo de AT (101, 103, 106–108, 110, 111, 113,
  116) yerran entre 25 y 131 MW.  El equivalente en paralelo descarta las impedancias
  internas de cada grupo (25 ramas), y eso redistribuye el flujo dentro
  del anillo.  Es el error de un equivalente por agregación de
  corredores.  Un equivalente de Ward o REI lo reduciría; queda fuera de
  este caso.
- Las pérdidas de la red reducida son un 36 % menores (29,5 contra
  46,3 MW).  La slack de la red completa absorbe +16,8 MW.  El informe lo
  da en `slack_redispatch_mw`.
- Conclusión: el despacho de la red
  reducida no debe tomarse como flujo de la red completa.  El informe
  dice dónde y cuánto se separan, por corredor y en MW.

## Dependencia de la slack

Al pasar la slack de G 01 (barra 39) a G 02 (barra 31) el error máximo
de corredor del punto `base` subió de 77,6 MW (corredor 103) a 130,8 MW
(corredor 108).  `slack_decomposition.py` separa las dos fuentes, con el
Newton de `reference.py` y las dos ubicaciones de la slack:

- (i) **la reducción**: F_dist − R, la red completa proyectada con la
  diferencia de pérdidas repartida pro rata de la P programada (regla
  `pro_rata` de `project_and_solve`) contra la red reducida, con el
  mismo despacho;
- (ii) **el reparto del desbalance**: F_single − F_dist, toda la
  diferencia (+16,8 MW) en una sola slack (regla `single`);
- total = (i) + (ii), lo que da `reference.csv`;
- DC: el error de la reducción en DC sin pérdidas (las mismas inyecciones
  en las dos redes; la slack solo equilibra las pérdidas que se quitan).

Ubicaciones: `s39` (slack G 01, G 02 en su 0 MW de marcador: la
  elección anterior del caso, G 01 cierra 1 527 MW), `s31` (slack G 02, G 01 en
1 000 MW: el caso actual) y `s39_same` (slack G 01, G 02 programada en
la P que le da `s31`: el mismo despacho, solo se mueve la slack).

| Ubicación | Punto | (i) máx [MW] (corr.) | (ii) máx [MW] (corr.) | Total máx [MW] (corr.) | DC máx [MW] (corr.) | G 01 / G 02 [MW] |
|---|---|---|---|---|---|---|
| s39 | base | 75,36 (103) | 6,66 (106) | 77,57 (103) | 66,45 (103) | 1 526,7 / 0 |
| s39 | load105 | 79,12 (103) | 7,44 (106) | 81,59 (103) | 69,78 (103) | 1 606,1 / 0 |
| s39 | g10_off | 94,43 (108) | 6,28 (106) | 92,68 (108) | 92,49 (108) | 1 780,0 / 0 |
| s31 | base | 132,11 (108) | 15,37 (109) | 130,81 (108) | 124,54 (108) | 1 000 / 523,4 |
| s31 | load105 | 139,06 (108) | 17,10 (109) | 137,62 (108) | 130,76 (108) | 1 050 / 552,3 |
| s31 | g10_off | 195,66 (108) | 15,86 (109) | 194,23 (108) | 188,92 (108) | 1 000 / 774,2 |
| s39_same | base | 132,11 (108) | 7,26 (106) | 130,32 (108) | 128,44 (108) | 1 016,7 / 506,6 |
| s39_same | load105 | 138,83 (108) | 8,08 (106) | 136,85 (108) | 134,87 (108) | 1 070,2 / 531,9 |
| s39_same | g10_off | 162,13 (108) | 6,53 (106) | 160,40 (108) | 159,67 (108) | 1 265,9 / 506,6 |

Corredores del punto `base` [MW] (P en el extremo `bus_a`):

| Corredor | s39 (i) | s39 (ii) | s39 total | s31 (i) | s31 (ii) | s31 total | s39_same (ii) | s39_same total |
|---|---|---|---|---|---|---|---|---|
| 101 (2–6) | −54,77 | −0,94 | −55,71 | −77,25 | −5,21 | −82,47 | −0,59 | −77,85 |
| 102 (2–16) | −52,65 | +3,30 | −49,35 | −6,03 | +2,57 | −3,47 | +3,40 | −2,64 |
| 103 (2–26) | +75,36 | +2,21 | +77,57 | +52,92 | +0,98 | +53,90 | +2,36 | +55,27 |
| 106 (2–39) | +27,79 | −6,66 | +21,13 | +26,65 | −0,43 | +26,22 | −7,26 | +19,40 |
| 107 (6–10) | +39,48 | +3,08 | +42,55 | +83,02 | +5,60 | +88,62 | +2,91 | +85,94 |
| 108 (6–14) | −64,09 | +1,72 | −62,37 | −132,11 | +1,30 | −130,81 | +1,79 | −130,32 |
| 109 (6–31) | 0,00 | 0,00 | 0,00 | −1,42 | −15,37 | −16,79 | +1,42 | 0,00 |
| 110 (6–39) | −30,55 | −5,71 | −36,27 | −29,02 | +3,22 | −25,79 | −6,68 | −35,70 |
| 111 (10–14) | +40,52 | +1,31 | +41,83 | +84,40 | +3,81 | +88,21 | +1,11 | +85,51 |
| 113 (14–16) | −24,01 | +3,03 | −20,97 | −48,49 | +5,09 | −43,40 | +2,90 | −45,59 |
| 116 (16–26) | −72,03 | +0,03 | −72,00 | −50,13 | +1,27 | −48,86 | −0,10 | −50,23 |
| radiales (104, 105, 112, 114, 115, 117–121) | −0,7 a −3,2 | +0,7 a +3,3 | ≤ 0,4 | −0,7 a −3,2 | +0,7 a +3,3 | ≤ 0,4 | +0,7 a +3,3 | ≤ 0,4 |

(i) de `s39_same` es igual a (i) de `s31`: con `pro_rata` las dos
ubicaciones dan el mismo flujo completo (diferencia 0 MW por corredor);
con `single` difieren hasta 16,8 MW (corredor 109, el enlace de la
barra 31).  En los radiales (unidades) `pro_rata` deja de 0,7 a 3,3 MW
de error: es la parte del desbalance que toma cada unidad.

**Lectura.**
- Domina (i).  El salto de 77,6 a 130,8 MW no es de la slack: es otro
  punto de operación (≈ 523 MW pasan de G 01, barra 39, a G 02, barra
  31, porque G 02 tenía 0 MW de marcador).  Con el mismo despacho, la
  slack en la 39 da 130,3 MW y en la 31 130,8 MW.
- El error de la reducción depende del punto de operación: en DC sin
  pérdidas es exactamente (C·PTDF_completa − PTDF_red·A)·p, lineal en
  las inyecciones p y sin slack.  Por KCL de grupo (las dos redes la
  cumplen igual), vive solo en los 4 flujos de lazo del anillo reducido
  (10 corredores en malla entre 7 grupos); los radiales dan 0 en DC.
- (ii) es menor (≤ 17 MW) pero es lo único que depende de dónde está la
  slack con el despacho fijo.  `slack_distribution = pro_rata` lo quita.
- `ptdf_fit_probe.py` ajusta las 21 reactancias de corredor (DC) a los
  flujos completos: ajustadas al punto `s31 base` el error en ese punto
  baja de 124,5 a 0,006 MW, pero en `s39 base` sube a 108,7 MW; un solo
  ajuste a los seis puntos deja 15–52 MW.  Desfases DC en los
  corredores calibrados en `s31 base` (el error DC vive en los lazos, y
  los desfases los cubren) lo anulan en ese punto (0,000 MW) pero dejan
  32–64 MW en los demás (27–44 MW sobre el ajuste conjunto).  Un
  equivalente fijo por
  agregación no sirve para todos los puntos: la corrección es un
  equivalente por punto de operación (PTDF o REI), que es un cambio del
  reductor.

```bash
python3 -I slack_decomposition.py   # slack_decomposition*.csv
python3 -I ptdf_fit_probe.py        # ptdf_fit_probe.csv
```

## Banco de pruebas

- `ieee39_load105_projected.net.json` (la red completa proyectada del
  punto `load105`) con `pf2gtopt_ieee39/IEEE_39.dyn.json` está en
  `tools/bitident_cases.sh`.  Es una trayectoria plana de 3 s que
  arranca del punto proyectado.  La prueba C++ comprueba que la proyección
  de gtopt-dynamics escribe esta misma red: P por unidad con |Δ| < 1e-6
  MW, y P y Q de cada demanda.
- OpenIPSL no tiene un modelo ni una prueba de reducción ni de
  proyección de red, así que no hay caso `openipsl_*` para esta función.

## Licence of the data

The data derived from VeraGrid (<https://github.com/SanPen/VeraGrid>,
commit 85ba867f), MPL-2.0, the VeraGrid authors, stay under that
licence: [`LICENSE-MPL-2.0`](LICENSE-MPL-2.0).
