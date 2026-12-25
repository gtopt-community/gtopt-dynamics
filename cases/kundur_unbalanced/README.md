# Kundur dos áreas: falla monofásica y reconexión monopolar / tripolar

Red, máquinas y controles de [`../kundur_k2a`](../kundur_k2a/README.md)
(P. Kundur, *Power System Stability and Control*, McGraw-Hill, 1994,
ej. 12.6; datos de TOPS, validados contra PowerFactory), con fallas
desbalanceadas y apertura monopolar
([`docs/fallas-desbalanceadas.md`](../../docs/fallas-desbalanceadas.md)).
Es el caso de validación de la apertura monopolar: severidad 2
de la NTSyCS (falla monofásica, apertura de la fase y reconexión
monofásica exitosa) frente a la reconexión tripolar.

## Datos de secuencia (`k2a.sc.json`, supuestos)

Kundur no publica datos de secuencia para este sistema; se usan los
valores típicos, escritos en el side-car:

- G1–G4: X2 = X''d = 0,25 p.u. en 900 MVA, R = 0, sin puesta a tierra
  (detrás del triángulo del transformador elevador);
- T1–T4: grupo Dyn (triángulo del lado del generador = `bus_a`, estrella
  de 230 kV sólidamente a tierra), Z0 = Z1;
- líneas de 230 kV: Z0 = 3·Z1, sin carga capacitiva de secuencia cero.

## Casos (`make_cases.py`)

Falla en el circuito 1 de la línea 7-8 (`line` 3, 220 km), al 5 % desde
la barra 7, en t = 1 s; despeje a los 100 ms; tiempo muerto 0,8 s.

| archivo | secuencia |
|---|---|
| `k2a_1ft_spr.dyn.json` | 1F-T; `pole_open` + extinción (`clear_fault`) a 1,1 s; `pole_close` a 1,9 s |
| `k2a_1ft_3pr.dyn.json` | 1F-T; `line_trip` + `clear_fault` a 1,1 s; `line_close` a 1,9 s |
| `k2a_1ft_spr_fail.dyn.json` | 1F-T; `pole_open` a 1,1 s; `pole_close` contra la falla a 1,9 s; `line_trip` + `clear_fault` definitivos a 2,0 s |
| `k2a_<tipo>_trip.dyn.json` | falla 3ph / 2phg / 2ph / 1ph despejada con el disparo tripolar del circuito (sin reconexión): CCT |

## Reproducir

```bash
python make_cases.py
gtopt_dyn --case ../kundur_k2a/k2a.json --dyn k2a_1ft_spr.dyn.json \
  --sc k2a.sc.json --t-end 10 --out spr.csv
python -I cct_sweep.py --gtopt-stab <build>/standalone/gtopt_dyn
```

## Resultados

RelWithDebInfo, g++-15, BDF, 10 s.  δ13 = δ(G1) − δ(G3)
(área 1 contra área 2); antes de la falla δ13(0) = 0,453 rad.

| caso | mín. δ13 [rad] | máx. δ13 [rad] | excursión máx. \|δ13 − δ13(0)\| [rad] | δ13 a 10 s [rad] |
|---|---|---|---|---|
| reconexión monopolar exitosa (`k2a_1ft_spr`) | 0,306 | 0,698 (1,81 s) | **0,245** | 0,454 |
| reconexión tripolar exitosa (`k2a_1ft_3pr`) | 0,130 | 0,963 (1,98 s) | **0,510** | 0,454 |
| monopolar contra falla + disparo (`k2a_1ft_spr_fail`) | 0,453 | 0,833 (2,83 s) | **0,380** | 0,749 |

Los tres son estables.  La monopolar oscila la mitad que la tripolar
(0,245 contra 0,510 rad): en el tiempo muerto el circuito sigue
transmitiendo por dos fases, con la impedancia serie del polo abierto
Z₂'‖Z₀' en vez de la apertura.  La reconexión contra falla llega a 1,9 s,
cerca del pico del primer vaivén (δ13 = 0,693 rad); la falla y el disparo
definitivo empujan el ángulo hasta 0,833 rad y lo dejan oscilando en
torno a un equilibrio nuevo (0,749 rad: un circuito menos).  Por eso la
prueba usa la excursión máxima desde δ13(0) y no el rango pico a pico:
el rango de la reconexión fallida (0,833 − 0,453 = 0,380 rad) sale menor
que el de la exitosa (0,698 − 0,306 = 0,392 rad), porque la exitosa vuelve
al equilibrio original y su vaivén de retorno baja de δ13(0).

Tiempo crítico de despeje (CCT) por tipo de falla, despeje tripolar del
circuito sin reconexión (`cct_sweep.py`, bisección a 1 ms, criterio
|δ1 − δ3| > π en 6 s):

| falla | Z_Δ en el punto | CCT gtopt [ms] | respecto de 3ph |
|---|---|---|---|
| 3ph | 0 | 214,8 | 1,00 |
| 2phg (2F-T) | Z₂ ∥ Z₀ | 344,7 | 1,60 |
| 2ph (2F) | Z₂ | 449,2 | 2,09 |
| 1ph (1F-T) | Z₂ + Z₀ | 989,3 | 4,61 |

Diferencias: 2F-T +129,9 ms, 2F +234,4 ms y 1F-T +774,5 ms sobre la
trifásica.  El orden 3ph < 2F-T < 2F < 1F-T es el esperado (cuanto mayor
Z_Δ, más potencia transmite la red fallada).  No hay un CCT publicado de
fallas desbalanceadas en este sistema para contrastarlo: la referencia
independiente de estas fórmulas es la del caso IEEE 9
([`../anderson_ieee9_unbalanced`](../anderson_ieee9_unbalanced/README.md)),
donde gtopt coincide con el RK4.

## Contraste con otras herramientas

No se encontró una referencia publicada (trayectorias o CCT) de fallas
desbalanceadas ni reconexión monopolar sobre Kundur dos áreas: el
ejemplo del libro es la falla trifásica.  ANDES y OpenIPSL no modelan
fallas desbalanceadas ni polos abiertos (sólo un shunt trifásico en
barra).  PSS/E (`dist_scmu_fault`, `dist_spcb_fault`) y PowerFactory RMS
sí; un contraste con PowerFactory sobre `powerfactory_model.pfd` de TOPS
queda abierto (necesita licencia).

## Licence of the data

The data derived from TOPS (<https://github.com/hallvar-h/TOPS>), MIT,
Copyright (c) 2022-present Hallvar Haugdal, stay under that licence:
[`LICENSE-TOPS`](LICENSE-TOPS).
