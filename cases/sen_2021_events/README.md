# SEN, junio de 2021: identificación agregada sobre tres eventos medidos

Paso A de la calibración del SEN (`docs/calibracion.md` §7): con los
únicos registros públicos de frecuencia del SEN que se encontraron, se
identifica el modelo reducido de respuesta en frecuencia (K, KD, Tb, Tc,
Td; ver `../quiroz2022_sen_345mw/README.md`) y se prueba si la dinámica
de la respuesta primaria es transferible entre eventos.

## Registros

| evento | fecha y hora local | pérdida | fuente | archivo |
|---|---|---|---|---|
| E1 | 2021-06-09 ~18:13:30 | 387 MW | Quiroz 2023, Fig. 3a | `reference/quiroz2023_event1_2021-06-09.csv` |
| E2 | 2021-06-10 18:32:43 (figura; la Tabla 2 dice 18:43) | 263 MW | Quiroz 2023, Fig. 3b | `reference/quiroz2023_event2_2021-06-10.csv` |
| E3 | 2021-06-25 15:15 | 345 MW | Quiroz 2022, Fig. 19 | `../quiroz2022_sen_345mw/reference/quiroz2022_fig19_filtered.csv` |

> J. Quiroz, R. Perez, H. Chávez, C. Fuentes, M. Díaz, J. Rodriguez,
> "Frequency and Inertial Response Analysis of Loads in the Chilean
> Power System", *Processes* 11(9) 2612, 2023. doi:10.3390/pr11092612.
> Licencia CC BY 4.0.

E1 y E2 se extrajeron de los trazos vectoriales del PDF (pág. 4) con
`digitize_fig3.py` (pymupdf): columnas `t_s_of_day_local` [s del día,
hora local] y `f_hz` [Hz]. Ejes ajustados a las marcas: residuo ≤ 0.002
s y ≤ 0.014 mHz; resolución del trazo 3.94 mHz/pt vertical, 0.586 /
0.465 s/pt horizontal. Redistribuidos bajo CC BY 4.0 con la atribución
de arriba.

Inconsistencias del artículo: la Tabla 2 da nadir 49.85 Hz para E2, la
figura ~49.71 Hz (se usa la figura); la hora de E2 difiere entre tabla y
figura. E1 es un registro en dos etapas (caída lenta, pico y segunda
caída 12 s después): sólo validación, ventana de 11 s.

Instantes del evento (inicio de la caída, pendiente máxima de 0.5 s
sobre el registro suavizado 0.2 s): E1 65609.6 s (18:13:29.6), E2
66762.9 s (18:32:42.9), E3 t = 0 de la figura.

## Resultado (`fit_events.py`, 2026-12-09)

`PYTHONPATH=../../python python fit_events.py out/` (2 s). K es propio
de cada evento (depende del despacho del día); KD, Tb, Tc, Td son
compartidos (lo que una calibración por grupo puede transferir).

Ajustes por evento:

| | K | KD | Tb | Tc | error de trayectoria RMS |
|---|---|---|---|---|---|
| E3 solo | 39.9 GW·s | 1466 MW/Hz | 3.93 s | 0.70 s | 3.6 mHz |
| E2 solo | 72.4 GW·s | 1140 MW/Hz | 6.41 s | 1.33 s | 6.3 mHz |

Td no es identificable en ninguno (colineal con Tb y Tc): queda en 1 s².

Ajuste conjunto E2 + E3 (dinámica compartida): K_E2 73.8 GW·s, K_E3
43.4 GW·s, KD 1233 MW/Hz, Tb 2.87 s; Tc rechazado por baja
sensibilidad (δ_msqr 0.30 < 0.05 × 6.82) y queda en el valor inicial.

| evento | rol | RMS trayectoria antes → después | error de nadir | error de instante del nadir | error de RoCoF | error cuasi estacionaria |
|---|---|---|---|---|---|---|
| E2 | ajuste | 47.3 → 62.5 mHz | +74 mHz | −2.0 s | +0.028 Hz/s | +11 mHz |
| E3 | ajuste | 189.2 → 35.6 mHz | −38 mHz | +0.23 s | +0.026 Hz/s | −33 mHz |

Validación cruzada (dinámica ajustada en un evento; en el otro sólo K
con el primer 1.5 s, el resto predicho):

| ajuste → predicción | K predicho | RMS trayectoria | error de nadir | error de instante | error de RoCoF | error cuasi estacionaria |
|---|---|---|---|---|---|---|
| E3 → E2 | 71.3 GW·s | 86.9 mHz | +94 mHz | −2.3 s | +0.026 Hz/s | +49 mHz |
| E2 → E3 | 40.5 GW·s | 169.8 mHz | −131 mHz | +1.5 s | +0.017 Hz/s | −157 mHz |
| conjunto → E1 (11 s) | 158 GW·s | 22.8 mHz | −22 mHz | +3.6 s | +0.020 Hz/s | −45 mHz |

Lectura:

- Cada evento se reproduce dentro del error de digitalización con su
  propio modelo, pero **la dinámica de la respuesta primaria no se
  transfiere**: E2 (18:32) tiene el nadir a 7.8 s y E3 (15:15) a 3.8 s;
  con parámetros compartidos el error de nadir es 40–130 mHz. La
  respuesta depende del despacho (qué unidades tienen reserva), no sólo
  de los parámetros por tecnología: una calibración por grupo necesita
  el despacho de cada evento.
- E1 (K de su primer 1.5 s: 158 GW·s) confirma que su primera etapa es
  una caída lenta, no un escalón: no sirve para ajustar.
- El RoCoF inicial y K se identifican bien (± 0.03 Hz/s); los errores
  grandes están en el instante del nadir y la recuperación.
