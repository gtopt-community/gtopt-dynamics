# Validación contra eventos medidos

Cómo se valida un modelo de gtopt-dynamics contra un registro real
(PMU, registrador de fallas, frecuencia del sistema), en el estilo de
NERC MOD-026-1 / MOD-027-1 y de las guías WECC: reproducción
("play-in") de la tensión medida en la frontera de una planta,
comparación de P, Q e I con bandas de error, y reproducción de un evento
de sistema (desconexión de generación) con nadir, RoCoF y frecuencia
cuasi estacionaria.

## 1. Fuente de reproducción (`playback_array`)

Un registro `Playback` (`include/gtopt_stability/playback.hpp`) toma el
lugar del modelo de máquina de un generador frontera: su barra pasa a
ser una fuente ideal cuya tensión sigue la serie medida. Es el enfoque
PLAYINGEN de PSS/E y el del archivo de mediciones de PowerFactory,
construido sobre la fila de barra infinita ya existente de `NetworkDae`
(V − E = 0), con E(t) variable:

| campo | significado |
|---|---|
| `generator` | generador frontera (su barra es la de la fuente) |
| `time`, `vm`, `va`, `f` | series en línea; o `file` (CSV / Parquet vía Arrow) con `time_column`, `vm_column`, `va_column`, `f_column` |
| `angle_unit` | `deg` (defecto) o `rad` |
| `magnitude` | `relative` (defecto): \|E\| = \|V_lf\| · vm / vm(0); `offset`: \|E\| = \|V_lf\| + vm − vm(0) |
| `v_base`, `f_nominal` | bases de `vm` y `f` (por defecto p.u. y la frecuencia del sistema) |
| `t_offset` | tiempo del registro que corresponde a t = 0 de la simulación |
| `max_step` | paso máximo del integrador mientras la fuente está activa (p. ej. el paso del registro) |

- E(0) = V del flujo de potencia: el punto inicial es exactamente el del
  flujo, la reproducción sólo impone las variaciones registradas.
- Con `va` el ángulo se interpola linealmente; con sólo `f`, el ángulo
  es la integral de 2π(f − f_n) (trapecio en las muestras, cuadrática
  entre ellas: exacta para f lineal por tramos). Antes de la primera
  muestra y después de la última se mantienen los valores (con `f` el
  ángulo sigue girando).
- Un archivo y series en línea a la vez es un error; las columnas
  nombradas deben existir; los nulos son error. El archivo se lee al
  cargar el caso (`load_dynamic_system`, `load_dynamic_files`), con la
  ruta relativa al JSON.
- Señales derivadas en la trayectoria: `<pb>.p`, `<pb>.q`, `<pb>.i`
  (convención generador, p.u. del sistema): la corriente que la fuente
  entrega, S = V · conj(I_src), con I_src el balance de corrientes de los
  dispositivos en las filas KCL de la barra (`DaeProblem::phi_devices`).
- Validación (`validate_case`, familia `playback`): generador existente,
  una sola fuente ideal por barra, series consistentes (tiempos finitos y
  estrictamente crecientes, largos iguales, vm > 0, unidades válidas) y
  marco de referencia síncrono.

## 2. Lectura de registros (Python, `gtopt_stab_playback`)

Paquete `python/gtopt_stability_playback`, todo vía bibliotecas:

- **COMTRADE** IEEE C37.111-1999/2013 (cfg + dat, ASCII y binario):
  biblioteca `comtrade` 0.3.2 (MIT,
  <https://github.com/dparrini/python-comtrade>). Fasores con DFT
  deslizante de un ciclo (√2/N), secuencia positiva, frecuencia por la
  pendiente del ángulo, S = 3 · V1 · conj(I1). El paso de muestreo se
  toma por la mediana (tolera la fluctuación de µs de los dat ASCII) y
  se reinterpola a una grilla uniforme.
- **PMU C37.118 archivado en CSV** (exportes openPDC / openHistorian,
  conjuntos de datos): pyarrow CSV; tiempo ISO 8601, número de segundos
  o un formato `strptime` (con `%f` final para fracciones); nombres
  repetidos reciben `.1`, `.2` (exportes de dos líneas); P y Q del fasor
  si el archivo no las trae.
- **Series**: CSV y Parquet (zstd) por pyarrow; nunca CSV a mano.

```bash
gtopt_stab_playback comtrade evento.cfg --va VA --vb VB --vc VC \
  --ia IA --ib IB --ic IC --v-base 76210 --s-base 1e6 --pre 1.0 \
  --dt 0.001 --playback pb.parquet --measured meas.parquet
gtopt_stab_playback pmu registro.csv --time-format "%d/%m/%Y %H:%M:%S.%f" \
  --vm-col VA:Magnitude --va-col VA:Angle --f-col Frequency \
  --im-col IA:Magnitude --ia-col IA:Angle --v-base 76210 --s-base 1e6 \
  --event-time 227 --pre 5 --t1 60 --playback pb.parquet --measured meas.parquet
gtopt_stab_playback compare --measured meas.parquet --simulated traj.parquet \
  --signal p=POI.p --signal q=POI.q --align xcorr --t-event 1.0 \
  --exclude 1.0,1.12 --out-dir out --plot
gtopt_stab_playback frequency --measured f.csv --simulated traj.parquet \
  --sim-col GB_SYNC.dw --sim-kind pu_dev --t-event 34.3 --out-dir out --plot
```

`compare` y `frequency` escriben `metrics.json` / `metrics.csv` (y un
PNG con matplotlib si está instalado); `compare` termina con código 1 si
alguna señal no pasa su banda.

## 3. Métricas

**Alineación temporal**: `estimate_lag` busca el retardo d (sig(t) ≈
ref(t − d)) dentro de ±`max_lag` por el coeficiente de correlación de
Pearson de las partes superpuestas en una grilla común (una correlación
por desfase, no el producto escalar, que favorece los desfases cortos),
refinado con una parábola por el máximo. `onset_time` da el inicio del
evento (primera salida de la banda pre-evento).

**Respuesta de planta** (`compare_signal`), por señal:

- error máximo, medio y RMS sobre todo el registro y en las ventanas
  pre-evento, transitoria (`transient`, 5 s por defecto) y post-evento;
- desviación inicial, pico (mayor apartamiento del valor pre-evento) y
  su instante, error de pico absoluto y relativo a la excursión medida,
  error final (media del último `final_window`);
- banda: |sim − meas| ≤ max(`abs_tol`, `rel_tol` · excursión), por
  defecto 0.02 p.u. y 10 %; pasa si al menos `min_inside` (95 %) de las
  muestras está dentro, excluyendo ±`exclude_halfwidth` alrededor de los
  instantes de maniobra (`exclude`).

Ni MOD-026-1/027-1 ni las guías NERC/WECC fijan una banda numérica
(aceptación cualitativa: forma, magnitud y tasa de la respuesta,
tiempos, valores inicial y final). Lo que sí fijan y se usa como
criterio de entrada:

- MOD-027-1, Adjunto 1, nota 1: eventos de frecuencia con desviación de
  nadir ≥ 0.05 Hz (Este) / ≥ 0.10 Hz (ERCOT, Oeste);
- WECC (2020), Anexo A: ≥ 20 muestras/s y registro ≥ 30 s; eventos de
  tensión > 2 %, de reactivos > 10 % de la potencia nominal, de
  frecuencia > 0.05 Hz.

Las bandas por defecto son una elección de gtopt-dynamics y se
reportan siempre junto con los errores, para que el usuario aplique la
suya.

**Evento de sistema** (`frequency_metrics` en C++ y en Python, mismas
definiciones): nadir y su instante, RoCoF como la mayor pendiente media
sobre una ventana deslizante (`rocof_window`), frecuencia cuasi
estacionaria como la media de una ventana (`qss_window`) tras el nadir.
`compare_frequency` mide las desviaciones de cada traza respecto de su
propio f(0) (así un error de frecuencia inicial no contamina el nadir),
y da errores de nadir [mHz], de su instante [s], de RoCoF [Hz/s], de
cuasi estacionaria [mHz] y el error máximo / RMS de la trayectoria
[mHz].

## 4. Validación en tres niveles

### 4.1 Unitarios

C++ (`test/source/test_playback.cpp`):

- interpolación de la forma de onda, `t_offset`, valores mantenidos en
  los extremos, modo `offset` y radianes, integral de la rampa de
  frecuencia, `va` sobre `f`, una sola muestra;
- todos los errores de `playback_problem`;
- lectura Arrow de CSV y Parquet (`load_playback_file`,
  `load_dynamic_system`, `load_dynamic_files`);
- reglas de `validate_case`;
- registro constante contra la barra infinita GENCLS (h = 0): misma
  trayectoria a 1e-12;
- **reproducción sintética autoconsistente**: el sistema completo
  (barra infinita – B1 con falla de 1.00 s a 1.12 s – B2 – planta
  GENROU + SEXS + TGOV1 en B3) se simula y se registra V2(t) cada 1 ms;
  la planta sola, alimentada con ese registro en B2, debe reproducir P y
  Q en B2. Resultados (oscilación de P de 0.58 p.u., fuera de ±3
  muestras de las maniobras):

  | paso del registro | max \|ΔV\| en las muestras | max \|ΔP\| | max \|ΔQ\| |
  |---|---|---|---|
  | 4 ms | 1.9e-12 p.u. | 7.6e-3 p.u. | 1.05e-2 p.u. |
  | 2 ms | 3.6e-12 p.u. | 4.3e-3 p.u. | 6.2e-3 p.u. |
  | 1 ms | 4.6e-12 p.u. | 2.3e-3 p.u. | 3.3e-3 p.u. |

  La tensión se reproduce a precisión de máquina; P y Q convergen con
  orden uno en el paso del registro (la interpolación lineal reparte
  cada maniobra en una muestra y la dinámica de la planta arrastra ese
  error). A 1 ms el error es 0.4 % de la oscilación, muy dentro de la
  banda por defecto (0.02 p.u. o 10 %). La prueba exige el orden de
  convergencia (cada mitad del paso al menos ×0.6) y los valores a 1 ms.
- un registro constante reproduce la barra infinita fija: la misma
  trayectoria a 1e-12, y P de la fuente = −P de la planta en t = 0.

Python (`python/tests/test_playback_tools.py`, 21 pruebas): COMTRADE
sintético en las cinco combinaciones de revisión y formato, archivos de
muestra estándar de dos bibliotecas, fasores, PMU CSV, alineación,
métricas, reporte y CLI. Cobertura de ramas 97 %.

### 4.2 Literatura

No se encontró un caso publicado de reproducción de una planta con su
registro PMU medido disponible sin registro de usuario (ver §5). El
nivel de literatura usa el evento de sistema de §4.3, cuyos parámetros
son los del informe del operador, y queda abierto el cruce con el modelo
PLBVFU1 de ANDES (fuente detrás de una reactancia con filtros de
0.2 s, no una fuente ideal).

### 4.3 Evento real: GB, 1 de julio de 2019 (NEMO, 1000 MW)

Caso `cases/gb_nemo_2019` (barra única agregada; parámetros del informe
técnico de ESO, Tabla 4, p. 23: demanda 28 GW, inercia 201 GVA·s,
respuesta comprometida 1087 MW; ver el README del caso). Frecuencia
medida: NESO Data Portal, 1 muestra/s, NESO Open Data Licence. Sin
ajuste al registro.

Resultados (`test_event_replay.cpp`, ventana de 15 s tras el disparo;
desviaciones respecto de la frecuencia de cada traza en el instante del
disparo):

| métrica | medido | simulado | error |
|---|---|---|---|
| RoCoF (ventana 1 s) | −0.118 Hz/s | −0.119 Hz/s | −0.001 Hz/s |
| desviación de nadir | −0.346 Hz | −0.437 Hz | −91 mHz |
| instante del nadir tras el disparo | 5.7 s | 7.5 s | +1.8 s |
| desviación cuasi estacionaria | −0.276 Hz | −0.385 Hz | −109 mHz |
| error de trayectoria | | | máx 116 mHz, RMS 89 mHz |

Con `gtopt_stab_playback frequency` sobre 30 s tras el disparo (figura
en `out/frequency.png`, comando en el README del caso): nadir 49.620 Hz
medido / 49.563 Hz simulado (−57 mHz), RoCoF −0.118 / −0.108 Hz/s en la
grilla de 1 s, cuasi estacionaria −139 mHz.

Lectura: la inercia (201 GVA·s) y la pérdida (1000 MW) del informe
fijan el RoCoF inicial, y el modelo lo reproduce al 1 %. La respuesta
agregada (1087 MW comprometidos a 0.5 Hz, retardo de 3 s, amortiguamiento
de carga 2 %/Hz) es una suposición sin ajustar: el sistema real respondió
más y antes (nadir 91 mHz más alto, recuperación sostenida hacia 49.77
Hz por respuesta adicional y secundaria no modeladas). La prueba
exige RoCoF ±15 % y errores de nadir y cuasi estacionaria < 120 mHz;
son cotas fijadas antes de la primera corrida, no ajustadas a ella.

### 4.4 SEN

El CEN publica informes de falla (EAF, PDF / xlsx) pero no series de
frecuencia ni registros PMU descargables; la reproducción de un evento
del SEN queda a la espera de esos datos (§5).

Calibración (2026-12-09, [`calibracion.md`](calibracion.md)): tres
eventos de junio de 2021 (387, 263 y 345 MW) con registro de frecuencia
publicado como figura en Quiroz et al. 2022/2023 (CC BY 4.0),
digitalizados en `cases/quiroz2022_sen_345mw` y `cases/sen_2021_events`.
Con el modelo reducido identificado por evento la trayectoria queda a
3.6–6.3 mHz RMS; con dinámica compartida entre eventos, a 36–63 mHz, y
en validación cruzada el nadir se yerra en 94–131 mHz. Los eventos de
2025–2026 siguen sin series públicas.

## 5. Datos

Datos públicos útiles para esta validación.  Ninguno se copia aquí salvo
lo que se indica; cada uno se cita y se baja de su fuente.

| fuente | contenido | licencia |
|---|---|---|
| NESO, evento del 09-08-2019 | frecuencia GB 1 s (jul. y ago. 2019); un extracto está en `cases/gb_nemo_2019` | NESO Open Data Licence |
| Zenodo 8343635 | PMU reales de Chipre (KIOS), 50 fps, una caída de frecuencia y un hueco de tensión | CC BY 4.0 |
| python-comtrade, drewsilcock/comtrade | archivos COMTRADE de muestra; copiados en `python/tests/data/comtrade/` con sus licencias | MIT |
| ENTSO-E | informes de las separaciones de 2021 (sólo gráficos) | uso con cita |
| CEN | estudios de falla (EAF) | publicación del CEN |
| NERC, WECC | MOD-026/027 y guías | públicos |
| IEEE DataPort `qy4r-3w17` | PMU del IEEE 39 barras (RTDS), 10 PMUs | CC BY 4.0 |
| IEEE DataPort `8b0q-f408` | eventos de frecuencia reales de sincrofasores | CC BY 4.0 |
| IEEE DataPort `df0e-ys18` | fasores PMU de una oscilación de baja frecuencia y de una falla bifásica | CC BY 4.0 |
