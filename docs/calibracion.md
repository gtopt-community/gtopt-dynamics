# Calibración de parámetros contra eventos medidos

`gtopt_stab_calibrate` (paquete `python/gtopt_stability_calibration`)
ajusta parámetros de los modelos dinámicos de un caso a registros reales
de frecuencia: los valores típicos de los controladores se reemplazan por
valores identificados, con su incertidumbre y su procedencia. El método
es el de RaPId (identificación con el simulador en el lazo; sólo el
concepto, no su código) con el análisis de identificabilidad de Brun,
Reichert y Künsch (2001).

## 1. Qué se ajusta

Un **parámetro** de calibración actúa sobre uno o más campos del
side-car dinámico (`dyn.json`), agrupados por tecnología:

| modo | variable del optimizador | ejemplo |
|---|---|---|
| `scale` (omisión) | z = ln(v / típico): factor multiplicativo, cotas como razones | `hygov_array.tw` de todas las unidades hidráulicas × 1.4 |
| `set` | z = (v − típico) / escala | `tgov1_array.r` de la unidad 12 = 0.06 |

Cada parámetro tiene cotas, un `prior_sigma` (regularización de
Tikhonov hacia el valor típico: residuo √reg · z / σ) y puede ser
`fixed` (entrada documentada, no se ajusta pero sí se mide su
sensibilidad). Los objetivos (`targets`) eligen el arreglo, el campo y
opcionalmente `uids` o `generators`.

Las **cargas** del SEN (TypLod exponencial: exponente
de P 1.3 en 4659 MW, 0.18 en 1943 MW, 0 en 2504 MW) son una entrada
fija: no se ajustan salvo que el análisis de identificabilidad muestre
que el registro las determina.

## 2. Función objetivo

Por evento, con la convención de `gtopt_stab_playback`: desviaciones de
cada traza respecto de su propio valor en el instante del evento, y la
frecuencia simulada como frecuencia del centro de inercia
(f0 · (1 + Σ H·mbase·Δω / Σ H·mbase), sin las unidades disparadas):

| término | residuo | σ por omisión |
|---|---|---|
| trayectoria | Δf_sim − Δf_med en una grilla de 0.1 s, cada muestra con peso 1/√n (la trayectoria pesa como un término) | 10 mHz |
| nadir | desviación mínima | 10 mHz |
| instante del nadir | | 0.5 s |
| RoCoF | pendiente mínima en ventana de 0.5 s | 0.02 Hz/s |
| cuasi estacionaria | media en la ventana `qss_window_s` | 10 mHz |

Las métricas puntuales se calculan sobre un promedio móvil centrado de
0.2 s (`feature_smooth_s`): el extremo de pendientes deslizantes sobre
un registro ruidoso está sesgado hacia el ruido.

Mínimos cuadrados ponderados resueltos con **Levenberg–Marquardt
acotado** (escalamiento de Marquardt, amortiguamiento de Nielsen,
conjunto activo en las cotas). El jacobiano es por diferencias hacia
adelante con corridas del motor (el patrón de sensibilidades del
oráculo; no hay motor de gradientes nuevo), en paralelo con
`--workers`.

## 3. Identificabilidad

En los valores típicos, antes de ajustar, y en el óptimo:

- importancia δ_msqr de cada parámetro (norma RMS de su columna del
  jacobiano ponderado); bajo `sensitivity_min_ratio` × el máximo
  (0.05) el parámetro queda típico ("low sensitivity");
- índice de colinealidad γ (Brun 2001) del conjunto, agregando
  parámetros por importancia: si γ supera `collinearity_max` (10) el
  parámetro queda típico ("collinear with …");
- número de condición de J, correlaciones e intervalos de 95 % de
  s²(JᵀJ)⁻¹, con s² = max(1, rᵀr / gl) y gl = número de términos
  independientes de los eventos de ajuste.

Los parámetros no identificables conservan su valor típico y el informe
dice por qué.

## 4. Uso

```bash
gtopt_stab_calibrate metrics registro.csv --t-event 65610.3 --t-end 20 --qss 15 20
gtopt_stab_calibrate evaluate spec.json --out-dir antes/     # sólo valores típicos
gtopt_stab_calibrate run spec.json --out-dir calib/ --workers 6
```

`run` escribe `calibrated.dyn.json` (el side-car base con los valores
estimados; cada registro tocado lleva en `provenance_array`
`fallback_source: "calibrated(<eventos>): <fuente>; previously: …"`,
el campo sale de `fallback_params` y una nota con típico → calibrado,
intervalo de 95 % y eventos de validación), `parameters.csv`,
`events.csv` (nadir, instante, RoCoF y cuasi estacionaria medidos y
simulados antes y después), `calibration.json` y `report.md`.

El spec (JSON) declara `case` (red), `base_dyn`, `parameters`, `events`
(registro, columna de tiempo y frecuencia, `t_event_record`,
`window_s`, side-cars del disparo en `dyn_extra`, `role`
`fit`/`validate`, pesos, y opcionalmente su propio `case`/`base_dyn`),
`engine` (binario, `nice`, `dt`, argumentos) y `options`. El motor se
corre con `--t-event` y `--protection-out`; el driver verifica en
`events.csv` de protecciones que la unidad disparada es la del side-car
del evento (protege del error de índice de `generator_trip` con
convertidores antes de máquinas síncronas).

## 5. Validación

Tres niveles:

1. **Unitarios** (`python/tests/test_calibration.py`): identificación
   inversa de parámetros conocidos desde registros sintéticos con ruido
   de 2 mHz (K y KD dentro del 3 %), un parámetro sin efecto y uno
   colineal rechazados, un evento de validación que mejora; LM con
   cotas; identificabilidad; envoltorio del motor con un corredor falso
   (verificación del disparo, caché); salidas y CLI. Cobertura de rama
   95 %.
2. **Literatura**: `cases/quiroz2022_sen_345mw` (§6).
3. **SEN**: §7.

## 6. Caso de literatura: SEN, 25-jun-2021, 345 MW (Quiroz 2022)

Caso `cases/quiroz2022_sen_345mw` (detalle en su README). Registro PMU
filtrado de la Fig. 19 de Quiroz et al. 2022 (Energies 15(9) 3384,
CC BY 4.0), digitalizado (residuo de grilla 0.98 mHz, 1.44 mHz/px).
Modelo reducido del artículo (K, KD, G(s) = (1 + Tc s)/(1 + Tb s + Td
s²)); ΔP = 345 MW.

| | publicado | identificado (IC 95 %) |
|---|---|---|
| K | 114.68 GW·s | 39.9 GW·s (35.2–45.3) |
| KD | 1829 MW/Hz | 1466 MW/Hz (1361–1579) |
| Tb | 241.2 s | 3.93 s (2.88–5.36) |
| Tc | 47.8 s | 0.70 s (0.32–1.53) |
| Td | 26.8 s² | no identificable (colineal con Tb, Tc) |
| nadir (registro 49.450 Hz a 3.77 s) | 49.320 Hz al final de la ventana | 49.450 Hz a 3.68 s |
| RoCoF 0.5 s (registro −0.223 Hz/s) | −0.074 Hz/s | −0.209 Hz/s |
| RMS / máx de trayectoria | 220 / 384 mHz | 3.6 / 13.6 mHz |

Los parámetros de la Tabla 6 del artículo no reproducen su propia curva
simulada (su K da el RoCoF de −0.075 Hz/s que informa el texto, pero el
registro cae a −0.22 Hz/s); la identificación sí reproduce el registro,
con un error del orden del de digitalización. Condición de J 34,
γ 9.1.

## 7. Aplicación al SEN

No hay series de frecuencia públicas de los eventos recientes del SEN:
los datos abiertos del CEN dan hora, unidad y MW, pero no el registro.
Los únicos registros con datos son tres eventos de junio de 2021
publicados como figuras en artículos CC BY 4.0
(`cases/quiroz2022_sen_345mw`, `cases/sen_2021_events`).

Identificación agregada por evento (`cases/sen_2021_events`): cada
evento se reproduce con su propio modelo reducido (RMS 3.6 y 6.3 mHz),
pero la dinámica de la respuesta primaria no se transfiere entre
eventos: con KD, Tb, Tc compartidos el error de nadir es 74 mHz (E2) y
−38 mHz (E3), y en validación cruzada 94 y −131 mHz con el instante del
nadir errado en 1.5–2.3 s.  La inercia identificada es 72 GW·s (E2) y
40 GW·s (E3).  La respuesta primaria depende del despacho de cada
instante, así que una calibración por grupos de unidades necesita el
registro y el despacho del mismo evento.  Por eso **no se entrega un
side-car calibrado del SEN**.

## 8. Lo que falta

- Contraste del equivalente de una barra en el motor contra el modelo
  reducido (`cases/quiroz2022_sen_345mw`).
- Ajuste en el proceso (`StabilityEnv` con setter de parámetros) para
  evitar relanzar el binario en cada diferencia finita.
