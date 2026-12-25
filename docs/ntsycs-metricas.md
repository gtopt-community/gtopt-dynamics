# Métricas de cumplimiento NTSyCS

`gtopt_dyn --ntsycs 1` (o `options.ntsycs: true` en el side-car)
evalúa, al terminar la simulación temporal, los criterios con que el
CEN fija los límites de transmisión por estabilidad transitoria,
permanente, de tensión y de frecuencia, y da por cada uno un veredicto
(pasa / falla / sin evaluar) con su margen. Es un post-proceso de la trayectoria RMS:
no cambia la simulación. Apagado por defecto, de modo que las corridas
existentes no cambian.

Código: `include/gtopt_stability/ntsycs_metrics.hpp`,
`source/ntsycs_metrics.cpp`; pruebas en
`test/source/test_ntsycs_metrics.cpp` (unitarias),
`test/source/test_ntsycs_e2e.cpp` (Kundur, IEEE 9) y
`test/source/test_pf2gtopt_e2e.cpp` (IEEE 39).

Fuente: CNE, *Norma Técnica de Seguridad y Calidad de Servicio*, enero
2026, Res. Ex. 45,
<https://www.cne.cl/wp-content/uploads/2026/02/2026.01.28_NTSyCS_RES45.pdf>.
En el PDF los títulos de los
artículos no se extraen como texto; la numeración se fijó por las
referencias cruzadas del propio texto ("Artículo 5-31" en el 5-32,
"desde el Artículo 5-34 al Artículo 5-39" en el 5-43, "Artículo 5-40"
para los tiempos de despeje, "Artículo 5-43" a "5-46" en el Título
5-7).

## 1. Criterios

| criterio (`criterion`) | qué mide | umbral por omisión | artículo |
|---|---|---|---|
| `voltage_min` | mínimo de \|V\| de cada barra desde 50 ms después del despeje | ≥ 0,70 p.u. | 5-34 |
| `voltage_low_time` | intervalo continuo más largo con \|V\| < 0,80 p.u. después del despeje | ≤ 1 s | 5-34 |
| `voltage_settling` | tiempo, desde la contingencia, hasta entrar sin volver a salir a ±10 % del valor final | ≤ 20 s | 5-34 |
| `damping` | ζ de la P de la línea más cargada cercana a la contingencia, fórmula A1/A2 | ≥ 5 % | 5-38 / 5-39 |
| `rotor_angle` | excursión máxima del ángulo de cada máquina respecto del eje inercial | ≤ 120° | 5-43 |
| `frequency_band` | tiempo en cada banda de la tabla del Art. 3-10 | tiempo mínimo de operación de la tabla | 3-10 / 5-37 |
| `frequency_min` | nadir y tiempo bajo 48,30 Hz | 0 s bajo 48,30 Hz | 5-35 |

Margen: `valor − límite` (cotas inferiores) o `límite − valor` (cotas
superiores); ≥ 0 cumple.

Veredicto (`Verdict`, el mismo tipo del oráculo): `pass`, `fail` o
`not_evaluated`.  Un criterio que la corrida no mide queda sin evaluar y
nunca cuenta como cumplido: valor NaN o infinito, sin muestras después
de la contingencia, ningún ciclo de oscilación medible, ninguna máquina
síncrona.  Cada criterio tiene siempre al menos una fila (elemento `-`
si no hubo nada que medir).  El conjunto pasa solo si todas las filas
pasan; una sola falla basta para fallar.

### 1.1 Tensión (Art. 5-34)

Texto: "la tensión no deberá descender transitoriamente por debajo de
0,70 por unidad luego de 50 [ms] de despejada la contingencia, en
ninguna barra del ST [...]. La tensión tampoco podrá permanecer por
debajo de 0,80 por unidad, por un tiempo superior a 1 segundo. La
magnitud de la tensión en todas las barras del SI deberá converger a su
valor final, ingresando dentro de una banda de tolerancia de ±10% en
torno al mismo, en un tiempo no superior a 20 segundos, medido desde el
instante de ocurrencia de la contingencia."

- Mínimo: sobre la trayectoria (interpolación lineal en t_despeje +
  50 ms y las muestras siguientes).
- Bajo 0,80 p.u.: se mide desde el despeje (el párrafo sigue al de los
  50 ms "luego de despejada"); los cruces se interpolan. Si la barra
  ya estaba bajo 0,80 p.u. antes de la contingencia, el detalle lo dice
  ("operating point") y el registro trae una nota: es un problema del
  punto de operación, no de la recuperación, pero el veredicto no se
  cambia.
- Valor final: el promedio del último `v_final_window_s` = 1 s de la
  corrida. Si la corrida termina antes de t_contingencia + 20 s el
  detalle y las notas lo dicen (la ventana de la norma no está
  cubierta).  Una barra que sigue fuera de la banda en esa última ventana
  falla ("not settled") si la corrida cubre los 20 s; si no, queda sin
  evaluar.  Lo mismo el tiempo bajo 0,80 p.u. si la barra sigue ahí al
  final sin haber llegado al límite.
- Barras: todas las energizadas al final; `ntsycs_bus_kv_min` limita a
  las de tensión nominal ≥ ese valor (el "ST"; una barra sin `voltage`
  se incluye). Las barras desenergizadas se omiten con una nota.

### 1.2 Amortiguamiento (Arts. 5-38 y 5-39)

Texto: "El factor de amortiguamiento (ζ) [...] medido sobre las
oscilaciones de potencia activa en la línea de transmisión que
transporta mayor potencia y cuya localización sea la más cercana al
lugar de ocurrencia de la contingencia, deberá tener un valor mínimo del
5%." y "La determinación del factor ζ se realizará a través de la
medición de los máximos de la onda de potencia activa [...]
correspondientes a dos semiciclos consecutivos de igual signo [...]
designados como A1 y A2":

    R_A = A2 / A1,   ζ = − ln R_A / (2π √(1 + (ln R_A)² / 4π²)) · 100

Para una sinusoide amortiguada e^(−σt) cos(ω_d t), R_A = e^(−σT) y la
fórmula da exactamente ζ = σ/√(σ² + ω_d²) (prueba unitaria).

Implementación (`damping_from_peaks`):

1. P de la línea en su extremo `bus_a` (`NetworkDae::branch_end`, el
   mismo cálculo de las protecciones), en MW.
2. Extremos locales desde el despeje, refinados por la parábola de las
   tres muestras; extremos seguidos del mismo tipo se funden; los
   vaivenes menores que `damping_noise` = 2 % del mayor se descartan.
3. A1 y A2: la mitad del vaivén pico-valle de un ciclo y el del ciclo
   siguiente (un período después). Es el mismo R_A que los máximos
   medidos desde el eje, sin conocer el eje de equilibrio post-falla
   (exacto para una sinusoide amortiguada sobre un valor constante).
4. "En el caso que las oscilaciones iniciales tengan una forma
   irregular [...] el factor de amortiguamiento se calculará cuando la
   forma de onda presente un comportamiento oscilatorio amortiguado,
   posterior al comportamiento irregular": un ciclo es regular cuando
   sus dos períodos desplazados medio ciclo difieren ≤ 25 % y los tres
   vaivenes decaen en forma geométrica (±30 %). El veredicto usa el
   primer par regular; el detalle informa los pares medidos, los
   ciclos irregulares saltados y el ζ mínimo de todos los pares.
5. Sin un par medible (vaivén < `damping_min_swing_mw` = 0,1 MW) la
   fila queda `not_evaluated`, con valor NaN y una nota: no se midió
   ningún amortiguamiento (`--ntsycs-line` elige otra línea).

Línea: la de `ntsycs_damping_line` (CLI `--ntsycs-line UID`); si no,
entre las líneas en servicio al final con un extremo a menos de
`ntsycs_damping_hops` (1) barras de la contingencia (barras de falla,
extremos de la línea abierta, barra del generador disparado), la de
mayor |P| media después del despeje; el radio crece hasta encontrar
una.

La descomposición de señales irregulares que la norma admite (Prony,
matrix pencil) no está implementada; el cruce con `--small-signal`
(sección 3) cubre ese uso.

### 1.3 Ángulo del rotor (Art. 5-43)

Texto: "verificar que la excursión del ángulo del rotor en la primera
oscilación de la unidad generadora más exigida no supere los 120º
eléctricos medidos respecto del eje inercial del SI [...] se usará la
máquina que presente el ángulo más cercano a la posición del eje
inercial determinado en el flujo de potencia inicial [...] y cuya
energía cinética H × S [s], sea relevante."

- Eje inercial: δ_COI(t) = Σ H_i S_i δ_i / Σ H_i S_i sobre las máquinas
  en servicio en cada muestra (un disparo, del registro de eventos, la
  saca desde su instante).
- `ntsycs_angle_reference = machine` (por omisión, la regla de la
  norma): la máquina representativa es la más cercana a δ_COI(0) entre
  las de H·S ≥ `angle_ref_min_hs_share` = 10 % del mayor H·S; cada otra
  máquina da una fila con máx |δ_i − δ_ref| desde la contingencia.
- `coi`: contra δ_COI mismo. El detalle de cada fila trae siempre el
  máximo contra el COI.
- Se toma el máximo de toda la corrida, no sólo de la primera
  oscilación: más conservador, y una pérdida de sincronismo en la
  segunda oscilación también falla.

### 1.4 Frecuencia (Arts. 3-10, 5-37 y 5-35)

Art. 5-37: "las variaciones de frecuencia fuera de la banda de
operación en Régimen Permanente [...] no excedan los tiempos máximos de
funcionamiento en cada nivel de frecuencia exigibles al conjunto de
unidades generadoras [...] indicadas en el Artículo 3-10."

Tabla del Art. 3-10 (pp. 39-40), a 50 Hz:

| banda (Hz) | hidro | termo | convertidor | almacenamiento |
|---|---|---|---|---|
| (49,0, 51,0] | permanente | permanente | permanente | permanente |
| (48,0, 49,0] y (51,0, 51,5] | 90 min | 90 min | 90 min | 90 min |
| (47,5, 48,0] | 30 min | 30 min | 30 min | 30 min |
| (47,0, 47,5] | 5 s | desc. opcional | desc. opcional | desc. opcional |
| (51,5, 52,0] | 90 s | 5 s | desc. opcional | desc. opcional |
| (52,0, 52,5] | 15 s | desc. opcional | desc. forzada | desc. forzada |
| (52,5, 53,0] | 5 s | desc. forzada | desc. forzada | desc. forzada |

"Desconexión opcional / forzada" = 0 s; fuera de 47–53 Hz no hay tiempo
de operación. `ntsycs_f_technology` elige la columna; `all` (por
omisión) toma la menor de las cuatro (todas las unidades siguen
conectadas). Las bandas escalan con `f_base / 50` (casos a 60 Hz).

- Señal: la velocidad del COI (frecuencia del sistema, ponderada por
  H·S); `ntsycs_f_signals = all` agrega cada medidor y cada velocidad
  de máquina.
- Tiempo en banda: acumulado desde la contingencia, exacto para una
  trayectoria lineal a trozos.
- Art. 5-35: "la frecuencia mínima admitida en instalaciones del ST de
  tensión igual o superior a 200 [kV] será igual a 48,30 [Hz],
  aceptándose un descenso transitorio [...] durante un tiempo inferior
  a los 200 [ms] en ST de tensión inferior a 200 [kV]": nadir y tiempo
  bajo 48,30 Hz; `ntsycs_f_min_max_s` (0 s, el ST ≥ 200 kV) es el
  tiempo aceptado.

### 1.5 Instantes

Contingencia: el primer evento del side-car (salvo `reference_change`).
Despeje: el último `clear_fault`; si no hay, el último `line_trip`
posterior a la primera falla; si tampoco, la contingencia.
`ntsycs_t_contingency` / `ntsycs_t_clear` (CLI `--ntsycs-t-contingency`,
`--ntsycs-t-clear`) los fijan.

## 2. Opciones

Side-car, `options` (todas opcionales; sin valor, el de la norma):

| opción | por omisión | artículo |
|---|---|---|
| `ntsycs` | false | — |
| `ntsycs_v_min_pu`, `ntsycs_v_min_delay_s` | 0,70 p.u., 0,050 s | 5-34 |
| `ntsycs_v_low_pu`, `ntsycs_v_low_max_s` | 0,80 p.u., 1 s | 5-34 |
| `ntsycs_v_band`, `ntsycs_v_settle_s` | 0,10, 20 s | 5-34 |
| `ntsycs_bus_kv_min` | 0 kV (todas) | 5-34 ("barras del ST") |
| `ntsycs_zeta_min` | 0,05 (fracción) | 5-38 |
| `ntsycs_damping_line`, `ntsycs_damping_hops` | automática, 1 | 5-38 |
| `ntsycs_angle_max_deg`, `ntsycs_angle_reference` | 120°, `machine` | 5-43 |
| `ntsycs_f_technology`, `ntsycs_f_signals` | `all`, `coi` | 3-10 / 5-37 |
| `ntsycs_f_min_hz`, `ntsycs_f_min_max_s` | 48,30 Hz, 0 s | 5-35 |
| `ntsycs_t_contingency`, `ntsycs_t_clear` | de los eventos | — |

`gtopt_dyn --check` valida rangos y valores (`enum.ntsycs_*`).

CLI (sobre el side-car):

```
--ntsycs 0|1             activa / desactiva
--ntsycs-out DIR         además escribe las tablas en DIR (implica --ntsycs 1)
--ntsycs-format NAME     csv (por omisión) | parquet (zstd, con Arrow)
--ntsycs-line UID        línea del amortiguamiento
--ntsycs-t-contingency S --ntsycs-t-clear S
```

## 3. Salida

- Registro (spdlog): una línea por criterio con el peor elemento, su
  valor, límite, margen y la cantidad de elementos que fallan; las notas
  como advertencias; al final `NTSyCS verdict: pass | fail |
  not_evaluated`. En stdout `ntsycs verdict pass|fail|not_evaluated: N
  rows, M failed, K not evaluated`.
- Código de salida: 0 solo si el veredicto es `pass`; si no, 1 (con
  todas las salidas escritas) y la misma línea en stderr.
- `ntsycs_compliance.csv|.parquet`: una fila por criterio y elemento
  (barra, línea, máquina o señal): `criterion, article, element, value,
  limit, margin, unit, verdict, t_s, detail`.
- `ntsycs_summary.csv|.parquet`: la peor fila de cada criterio (una que
  falla, si no una sin evaluar, si no la de menor margen).

Ambas con el escritor CSV (Arrow) y el Parquet atómico de gtopt
(`write_table`, el mismo de `--ss-out`).

## 4. Validación

| métrica | caso | referencia | resultado | tolerancia |
|---|---|---|---|---|
| fórmula A1/A2 | sinusoides amortiguadas, ζ 1–40 % | ζ exacto | error < 1e-12 | 1e-12 |
| estimador A1/A2 | f 0,3/0,6/1,2 Hz, ζ 2–20 %, 3 fases, dt 10 ms | ζ exacto | error relativo < 0,2 % | 0,2 % |
| tensión | trazas sintéticas en 0,699/0,701 p.u., 0,99/1,01 s, 19,9/20,1 s | valor de construcción | exacto (1e-6) | 1e-6 |
| bandas de frecuencia | rampas, 4,9/5,1 s a 51,8 Hz | construcción | 1e-3 relativo | 1e-3 |
| COI | 4 máquinas a mano, disparo | cálculo a mano | exacto | — |
| ζ (Kundur 2 áreas, falla pequeña 0,1 p.u. en B1, línea L8-9-1) | modo inter-área de `--small-signal`: 19,34 % a 0,469 Hz | primer par 20,66 %, ζ mín. de los pares 19,14 %, 0,465 Hz | 1,5 puntos (primer par), 0,5 puntos (mín.), 2 % en f |
| ζ (Kundur, falla franca del caso) | — | 16,6 % (gran señal: límites de excitación) | > 10 % |
| ángulo vs COI (IEEE 39, falla franca barra 16, 100 y 250 ms) | RK4 de Kron independiente | error máx. 0,0015° / 0,0088° (73° / 873°) | 0,5° |
| tiempo crítico (IEEE 9, falla en B7, abre L5-7) | RK4 de Kron independiente con los datos de Anderson-Fouad | motor 162 ms, Kron 162 ms; despeje de 5 ciclos (83 ms): 63,47° vs 63,47° | ±1 ms |

Notas:

- Kundur: en régimen lineal los pares posteriores coinciden con el modo
  inter-área en 0,2 puntos; el primer par queda ~1 punto arriba porque
  los modos locales (ζ ≈ 31 %, 1 Hz) aún no se extinguen en el primer
  período. Con la falla franca del caso los límites de los SEXS se
  activan y la estimación (16,6 %) mide la respuesta no lineal, que la
  linealización no ve: por eso el cruce se hace con una falla pequeña.
- IEEE 9: Anderson y Fouad (ej. 2.6) publican el despeje de 5 ciclos
  (0,083 s, estable) pero no un tiempo crítico; la referencia del tiempo
  crítico es el integrador de Kron con sus datos
  (`test/source/ieee9_kron.hpp`, compartido con `test_validation.cpp`).
  El criterio de inestabilidad es máx |δ − δ_COI| > 180°. A 162 ms la
  primera oscilación llega a 107° respecto del COI y a 163 ms diverge:
  aquí el límite de 120° del Art. 5-43 coincide con el tiempo crítico.
- Red de 3932 barras con 119 máquinas **sin controles** (falla trifásica
  de 1,0 a 1,1 s sin abrir líneas, 25 s; los datos no se distribuyen).
  Con todas las barras falla `voltage_low_time` en dos barras de baja
  tensión que ya estaban bajo 0,80 p.u. antes de la falla: es el punto
  de operación, no la recuperación. Con `ntsycs_bus_kv_min = 200` todo
  pasa.

## 5. Limitaciones

- La P de una línea se calcula con su estado al final de la corrida: una
  línea abierta y luego cerrada aparece con P = 0 en todo el tramo.
- El COI es uno para todo el sistema; con islas, cada isla debería
  tener el suyo.
- La descomposición de oscilaciones irregulares (Prony / matrix pencil)
  que admite el Art. 5-39 no está.
- `gtopt_stability_check_output --profile cen` (Python, nivel 2) lee
  `ntsycs_compliance` y reporta estos veredictos; sin la tabla falla y
  pide `--ntsycs 1`. La convención anterior de Python queda solo tras
  `--voltage-check legacy`, obsoleta (`docs/input-validation.es.md`).
