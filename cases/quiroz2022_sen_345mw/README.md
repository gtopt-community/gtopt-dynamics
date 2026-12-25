# SEN, 25-jun-2021 15:15: desconexión de 345 MW (Quiroz et al. 2022)

Caso de literatura de la calibración (`docs/calibracion.md`): se
identifica el modelo reducido de respuesta en frecuencia del artículo
desde su propio registro y se compara con los parámetros publicados.

> J. Quiroz, L. Gonzalez, H. Chavez, F. Segundo, "Data-Driven, Web-Based
> Parameter Identification for a Reduced-Order Model of the Chilean Power
> System", *Energies* 15(9) 3384, 2022. doi:10.3390/en15093384.
> Licencia CC BY 4.0.

## Registro

`reference/quiroz2022_fig19_filtered.csv` (registro PMU filtrado) y
`reference/quiroz2022_fig19_simulated.csv` (curva simulada de los
autores): digitalizados de la Fig. 19 del artículo (raster de la pág.
13, `pdfimages -png`) con `digitize_fig19.py`. Columnas `t` [s] y
`f_hz` [Hz]. Redistribuidos bajo CC BY 4.0 con la atribución de arriba;
la digitalización es una obra derivada.

Error de digitalización: ejes ajustados a 11 + 39 líneas de grilla con
residuo 0.98 mHz y 0.009 s; resolución 1.44 mHz/px y 0.0125 s/px; el
grosor del trazo (~2 px) da ±3 mHz. Los primeros 0.2 s las dos curvas
se superponen (trazo gris) y se toman iguales.

La ventana graficada empieza en 49.88 Hz con la frecuencia ya cayendo
(−0.22 Hz/s): el instante real de la desconexión no está en la figura.
Como la curva simulada de los autores, el ajuste toma t = 0 como
instante del evento.

## Modelo

Modelo reducido de la Fig. 1 del artículo, con la entrada de potencia
ΔP = 345 MW:

  Δf' = f0 / (2K) · (ΔPm − ΔP),  ΔPm = −KD · G(s) · Δf,
  G(s) = (1 + Tc s) / (1 + Tb s + Td s²)

(Ta = 0.0002 s del artículo es algebraico). El equivalente en el motor
es una barra con GENCLS (`swing: power`) + TGOV1
(`make_engine_case.py`): H = K / mbase, r = mbase / (KD · f0),
t2 = Tc, t1 + t3 = Tb, t1 · t3 = Td; carga de potencia constante.

## Resultado (`fit_reduced.py`, 2026-12-09)

`PYTHONPATH=../../python python fit_reduced.py out/` (4 s).
Identificación: LM acotado sobre la trayectoria (σ 5 mHz), nadir,
instante del nadir, RoCoF 0.5 s y frecuencia cuasi estacionaria
(10–11.8 s), partiendo de K 50 GW·s, KD 1000 MW/Hz, Tb 5 s, Tc 1 s,
Td 1 s².

| parámetro | publicado (Tabla 6) | identificado | IC 95 % |
|---|---|---|---|
| K | 114.68 GW·s | 39.94 GW·s | 35.2–45.3 GW·s |
| KD | 1829.12 MW/Hz | 1466.3 MW/Hz | 1361–1579 MW/Hz |
| Tb | 241.151 s | 3.93 s | 2.88–5.36 s |
| Tc | 47.773 s | 0.70 s | 0.32–1.53 s |
| Td | 26.757 s² | 1.0 s² (no identificable: colineal con Tb y Tc; queda en el valor inicial) | — |

| métrica | registro | parámetros publicados | identificados |
|---|---|---|---|
| nadir | 49.450 Hz a 3.77 s | 49.320 Hz a 11.78 s (sin nadir en la ventana) | 49.450 Hz a 3.68 s |
| RoCoF (0.5 s) | −0.223 Hz/s | −0.074 Hz/s | −0.209 Hz/s |
| frecuencia 10–11.8 s | 49.699 Hz | 49.344 Hz | 49.701 Hz |
| error de trayectoria (RMS / máx) | | 220 / 384 mHz | 3.6 / 13.6 mHz |

Identificabilidad en el óptimo: condición de J 34, γ 9.1 (< 10),
correlación Tb–Tc 0.97; δ_msqr: KD 6.7, Tb 3.7, K 3.5, Tc 1.3.

Lectura:

- Los parámetros publicados **no reproducen la curva simulada del
  propio artículo** (mínimo 49.438 Hz a 3.62 s en la Fig. 19): con ellos
  el modelo cae sin nadir durante toda la ventana. K = 114.68 GW·s
  reproduce el RoCoF de −0.075 Hz/s que informa el artículo
  (345 · 50 / (2 · 114680)), pero el registro graficado cae a −0.22
  Hz/s. Probable inconsistencia de unidades o de tabla en el artículo
  (Tb, Tc, Td parecen escalados ×50–60); no se pudo resolver con el
  texto.
- La identificación reproduce el registro con 3.6 mHz RMS, del orden
  del error de digitalización; el nadir y la frecuencia cuasi
  estacionaria quedan a < 2 mHz y el instante del nadir a 0.1 s.
- K identificado (40 GW·s) está por debajo de la inercia de 2022 que
  informa el artículo (63–91 GW·s, Tabla 7) porque la ventana empieza a
  mitad de la caída: el RoCoF inicial real fue menor que el de t = 0.

## Motor

`sen_q22.json` / `sen_q22.dyn.json`: equivalente de una barra con los
valores identificados (`python make_engine_case.py 39939.06 1466.256
3.930676 0.696105 1.0 .`), disparo de LOST (345 MW) a 1.0 s.

```bash
ulimit -c unlimited
gtopt_dyn --case sen_q22.json --dyn sen_q22.dyn.json --solver bdf \
  --t-end 13.8 --dt 0.02 --out traj.csv
gtopt_stab_playback frequency --measured reference/quiroz2022_fig19_filtered.csv \
  --simulated traj.csv --sim-col SEN_SYNC.dw --sim-kind pu_dev \
  --sim-shift -1.0 --t-event 0.0 --rocof-window 0.5 --qss-window 1.8 --out-dir out
```

El contraste entre el motor y el modelo reducido no está publicado aquí.
