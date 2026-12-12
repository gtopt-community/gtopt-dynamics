# Protecciones, esquemas de defensa y conmutación dinámica

Estado: rama `feat/protections`.  Este documento describe la conmutación
de topología durante la simulación, los relés de frecuencia y tensión,
las protecciones de generador, los esquemas EDAC / EDAG / ERAG, las
salidas (registro de eventos y métricas de frecuencia) y su validación.

## 1. Conmutación dinámica de topología (`switching.hpp`)

`TopologyManager` es el dueño del estado conmutable de una simulación:
estado de ramas (a través de `NetworkDae`), conexión de generadores,
desprendimiento de carga e islas eléctricas.  Los eventos programados y
los relés publican `SwitchAction`; el integrador las aplica en el
instante del evento, re-inicializa las variables algebraicas de forma
consistente (`reinit_algebraic`) y reinicia el paso.

| Acción | Efecto |
|---|---|
| `open_branch` / `close_branch` | la rama estampa ceros / su π |
| `trip_generator` | la máquina se desconecta: su inyección desaparece y sus estados quedan congelados |
| `reduce_generation` | la potencia mecánica que llega al rotor se multiplica por (1 − fracción) (ERAG, *fast valving*) |
| `shed_load` | se desconecta la fracción indicada de la carga **inicial** (P y Q, todas las componentes ZIP) |
| `reconnect_load` | se reconecta toda la carga desprendida |

**Patrón fijo, LU reutilizado.**  Nada cambia el patrón del jacobiano:
una rama abierta estampa ceros, un equipo desconectado emite ceros y
sus incógnitas quedan congeladas (`DaeProblem::set_device_active`), y
una barra desenergizada reemplaza sus dos filas por V = 0
(`DaeProblem::freeze_var`).  El análisis simbólico del LU propio de
gtopt se hace una sola vez; cada conmutación solo refactoriza.  La
prueba `switching: the LU keeps its symbolic analysis across switches`
lo verifica (`analyzes() == 1`).

**Filas congeladas.**  Una incógnita congelada tiene la fila
z_i − v_i = 0 (algebraica) o z_i' = 0 (diferencial), cualquiera sea lo
que escriban los equipos.  Sin nada congelado ni desconectado, cada
evaluación es idéntica bit a bit a la topología fija (los factores de
escala nuevos valen 1 y multiplican exactamente).

**Islas.**  Después de cada conmutación las barras se agrupan por las
ramas activas (union-find, O(ramas)).  Una isla con alguna máquina
conectada o fuente ideal está energizada y sigue simulando: los fasores
de la red giran a la frecuencia nominal, de modo que una isla separada
no necesita referencia angular propia (δ de cada máquina se mide contra
el marco de frecuencia nominal y Δω contra la velocidad nominal).  Una
isla sin fuente queda desenergizada: tensiones congeladas en 0, todos sus
equipos fuera, su carga se informa como perdida y la isla se marca en el
registro (`island_deenergised`): es un resultado, nunca una falla del
integrador.  Al cerrar una rama sobre una isla desenergizada, la isla se
re-energiza: sus barras parten de la tensión del extremo que cierra y
sus equipos vuelven (los medidores de frecuencia se re-inicializan).

**Desbalance.**  Cuando una separación crea islas energizadas nuevas, el
registro anota por isla Σ Pm de sus máquinas, la carga a las tensiones
previas a la conmutación y la diferencia [MW] (sin pérdidas).

## 2. Medición de frecuencia (`FrequencyMeterDae`)

Frecuencia de barra a partir del ángulo de la tensión (lavado de
constante T_f, como BUSFREQ de PSS/E o ElmPhi de PowerFactory), y RoCoF
sobre una ventana T_r:

    θ = atan2(Vi, Vr),  d = wrap(θ − x) ∈ [−π, π]
    T_f x' = d,          f = 1 + d / (T_f ω_b)            [p.u.]
    T_r y' = f − y,      rocof = f_b (f − y) / T_r         [Hz/s]

El lavado (estado x) no es del medidor: es el dispositivo compartido
`BusFrequencyDae` de (barra, T_f), el mismo que leen las fuentes `bus.f`
/ `bus.df` de los diagramas de bloques y las cargas exponenciales (un
solo estado por barra y T_f, conmutado y reiniciado con su barra).  El
medidor guarda solo lo del relé: f, el retardo y del RoCoF y rocof.  Para una rampa de frecuencia a·t el RoCoF converge
exactamente a `a` con el retardo de una ventana de largo T_r
(realización de primer orden de la pendiente promedio sobre la
ventana).  Valores por defecto: T_f = 0.02 s, T_r = 0.2 s.  Columnas de
la trayectoria: `<medidor>.f` [p.u.] y `<medidor>.rocof` [Hz/s]; el
medidor por defecto de la barra B se llama `fm_B`.

Un salto del ángulo de barra en una conmutación produce un pico de la
frecuencia medida (lo mismo que ve un relé real basado en el ángulo);
el retardo intencional de los escalones lo filtra.

## 3. Relés (`RelayDae`)

Cada relé tiene uno o más escalones.  Un escalón tiene condiciones
`medida < umbral` (o `>`) unidas por Y.  Cada condición continua es una
función raíz g = ±(medida − umbral), de modo que su cruce lo ubica el
buscador de raíces del integrador (Illinois sobre el interpolante del
paso, tolerancia de tiempo 1e-10·max(1, t) s); los temporizadores son
raíces g = t − t_límite y se ubican exactamente.

    reposo --todas se cumplen--> arranque --retardo--> disparo --interruptor--> operado
       ^                           | (alguna deja de cumplirse: reposición)
       +---------------------------+

- Una señal que cruza y vuelve antes del retardo repone el escalón sin
  disparo.
- Diferencial de arranque/reposición (frecuencia): un escalón arrancado
  se repone sólo cuando la frecuencia vuelve más allá del umbral en
  `f_dropout_hz` (por registro; por defecto
  `options.relay_f_dropout_hz`, y si falta 0: reposición en el umbral,
  el comportamiento anterior).  Mientras la condición se cumple, su
  función raíz es g = ±(medida − (umbral ± diferencial)).  Un caso que
  modela relés reales da su valor de reposición; los casos de
  literatura usan la semántica de su referencia (IEEE 39 / Li et al.
  2020: 0 explícito).
- Un escalón que ya dispara o actuó deja de vigilar sus condiciones
  (funciones raíz constantes): la frecuencia que sigue oscilando en el
  umbral después de la desconexión ya no detiene al integrador en cada
  cruce (IEEE 39 con EDAC: ~27 cruces por escalón operado).  El informe
  `--report` lista los cruces por dispositivo y raíz (`root_events`).
  La lógica del relé no cambia (esos cruces ya se ignoraban); sólo
  cambia la secuencia de pasos.  `options.relay_watch_operated: true`
  restituye el comportamiento anterior.
- Un mismo cruce nunca se cuenta dos veces.  La raíz se ubica sobre el
  interpolante del paso; el reinicio proyecta las algebraicas y vuelve
  a orden 1, y la función raíz puede volver a cruzar cero por ~1e-10 Hz
  dentro de ~1e-8 s.  Sin protección eso producía arranque y reposición
  espurios en el mismo instante (36 pares por corrida en IEEE 39; uno
  retrasó 0,46 s un disparo del escalón 2).  Regla de IDA: tras un
  reinicio, una función raíz a menos de `root_rearm_tol` × escala
  (escala = max(1, |umbral|); defecto 1e-7, es decir 5,9 µHz a 59,3
  Hz) queda enmascarada con el signo del lado lejano del cruce, hasta
  que sale de esa banda.  Si sale por el otro lado es un cruce real (se
  ubica en el borde de la banda): una reposición 0,33 ms después del
  arranque sigue ocurriendo.  `--root-rearm-tol 0` restituye el
  comportamiento anterior; `--report` cuenta los pares duplicados
  (`root_duplicates`, y `duplicates` por raíz en `root_events`;
  `--log-level debug` nombra cada uno).  Una raíz que su dispositivo
  redefine al cambiar de modo (la condición de liberación de un
  limitador) nunca se enmascara: un contador de generación por raíz
  la libera al instante.  Lo que el contador sigue viendo son esos
  limitadores que se fijan y se liberan de inmediato (AVR y
  gobernadores sin impulso neto), no cruces repetidos.
- Retardo 0 e interruptor 0: actúa en el instante del cruce.
- Cada escalón dispara una sola vez.
- Raíces simultáneas: cuando varias funciones raíz cambian de signo en
  el mismo instante (relés con el mismo umbral sobre un medidor), el
  integrador las informa todas (`RootHit::also`).  Sin esto, la segunda
  quedaría del otro lado sin cruce visible y su relé no se repondría.
  La opción `SimulationOptions::simultaneous_roots` (por defecto `true`)
  vuelve al comportamiento anterior.
- Un salto de la medida en un evento (sin cruce visible a través del
  reinicio) lo detecta `update_modes`, que cada re-inicialización llama,
  con una banda muerta de 1e-4·max(1, |umbral|) (5 mHz a 50 Hz, menor
  que la precisión de un relé) para que la re-inicialización tras una
  raíz no deshaga el cruce.
- Tiempo inverso (relé de tensión, `curve: "inverse"`): un acumulador
  diferencial integra 1/T(M), T(M) = tms·k/(M^α − 1), M = V/V_pu
  (sobretensión) o V_pu/V (subtensión); dispara al llegar a 1
  (reposición instantánea).

Medidas disponibles: frecuencia de barra [Hz], RoCoF [Hz/s], |V| de
barra [p.u.], velocidad de máquina [Hz], ángulo de carga
|wrap(δ − θ_terminal)| [grados], Efd [p.u.], |P| de una línea en su
extremo `bus_a` [MW] y el estado abierto de una línea (discreto).

## 4. Datos de entrada (`*.dyn.json`, `protection.hpp`)

Registros planos (un elemento por escalón o fila de tabla); todas las
referencias son uid del planning de gtopt (los mismos del caso de red).

| Arreglo | Registro | Uso |
|---|---|---|
| `frequency_meter_array` | `bus`, `tf`, `t_rocof` | medidor de frecuencia/RoCoF (opcional) |
| `frequency_relay_array` | `bus` o `generator`, `f_hz`, `f_dropout_hz`, `mode`, `rocof_hz_s`, `delay`, `breaker_time`, acciones | escalón de sub/sobrefrecuencia y/o df/dt |
| `voltage_relay_array` | `bus`, `v_pu`, `mode`, `curve`, `tms`, `k`, `alpha`, `delay`, `breaker_time`, acciones | sub/sobretensión, tiempo definido o inverso |
| `generator_protection_array` | `generator`, `over_speed_hz`, `under_speed_hz`, `pole_slip_deg`, `efd_max`, `efd_min`, `delay`, `breaker_time` | disparo del generador |
| `edac_array` | `scheme`, `stage`, `demand` o `bus`, `meter_bus`, `f_hz`, `f_dropout_hz`, `rocof_hz_s`, `delay`, `breaker_time`, `shed_fraction` | fila de tabla EDAC |
| `edag_array` | `mode` (`trip` EDAG / `reduce` ERAG), `trigger` (`frequency`, `line_flow`, `line_open`), `bus`, `f_hz`, `f_dropout_hz`, `f_mode`, `rocof_hz_s`, `line`, `p_mw`, `delay`, `breaker_time`, `generators`, `fraction` | desconexión o reducción de generación |
| `protection_override_array` | `array`, `record`, `field`, `value`, `reason` | cambio explícito de un valor (solo en el archivo de instancia) |

Acciones de los relés: `shed_demand` (+ `shed_fraction`),
`trip_generator`, `open_line`.  Unidades: Hz, Hz/s, p.u., grados, s, MW;
fracciones en (0, 1].  Un umbral de RoCoF negativo opera con frecuencia
cayendo (df/dt ≤ umbral), uno positivo con frecuencia subiendo.

Eventos programados nuevos (`event_array`): `generator_trip`
(`generator`), `generation_reduce` (`generator`, `fraction`),
`load_shed` (`demand`, `fraction`, por defecto 1), `load_reconnect`
(`demand`), `reference_change` (`generator`, `ref` vref | pref | ref | plant_pref,
`value`,
`mode` absolute | delta; docs/dyn-json.md).

### Biblioteca de protecciones

Los ajustes de los esquemas pueden vivir en archivos separados
(`ProtectionLibrary`: los seis arreglos de la tabla) listados en
`protection_files` del side-car (rutas relativas al side-car), para que
gtopt lea el mismo archivo (diseño óptimo de EDAC,
docs/gtopt-integration.md §7.6).  Regla de combinación (§4.1):

- una sola definición por uid y arreglo;
- un uid definido otra vez (side-car u otra biblioteca) es un error
  salvo que ambos registros sean idénticos en forma canónica (su
  serialización daw_json_link): el orden de los archivos nunca cambia un
  valor;
- un valor solo cambia con un `protection_override` explícito del
  side-car, aplicado después de la combinación;
- el archivo de origen de cada registro y cada override (valor anterior,
  nuevo, archivo, motivo) quedan en `provenance_array`.

### Validación (familia `protections` de `validate_case`)

Errores: uid colgante (`ref.bus|line|generator|demand`), uid repetido,
rango (`range.protection`: retardos ≥ 0, fracciones en (0, 1], ángulo de
deslizamiento en (0, 180) grados, umbrales de frecuencia > 0, RoCoF ≠ 0),
enumeraciones, condición faltante, medida faltante o inválida (RoCoF
sobre la velocidad de una máquina, generador sin modelo de máquina) y la
suma de fracciones EDAC de una demanda > 1 (`edac.total_share`).  Aviso:
relé sin acción (`protection.no_action`).

## 5. Salidas

`gtopt_stab --protection-out DIR` escribe con el escritor CSV de gtopt
(Arrow):

- `events.csv`: t [s], equipo, escalón, acción (`pickup`, `reset`,
  `trip`, `operate`, `shed_load`, `trip_generator`, `open_branch`,
  `island`, `island_deenergised`, ...), elemento, MW (desprendidos,
  disparados o perdidos; flujo de la rama al abrir) y detalle;
- `shed_by_stage.csv`: MW desprendidos por escalón, primer y último
  instante, número de operaciones;
- `frequency_metrics.csv`, una fila por señal de frecuencia (cada
  medidor `<m>.f` y cada velocidad de máquina): f0, nadir y su instante,
  cenit, RoCoF extremo sobre una ventana deslizante (por defecto 0.5 s,
  `--rocof-window`) y su instante, frecuencia cuasi-estacionaria (media
  del último segundo) y tiempo bajo cada umbral (49.5, 49.0, 48.5, 48.0
  Hz) desde `--t-event`.

## 6. Pruebas

| Nivel | Archivo | Qué verifica |
|---|---|---|
| unitario | `test_switching_topology.cpp` | admitancia tras conmutar = red construida sin la rama; LU sin nuevo análisis; anillo abierto dos veces → dos islas; isla sin fuente congelada y marcada; reconexión; disparo de generador y desprendimiento |
| unitario | `test_protection_relays.cpp` | arranque, retardo e interruptor con tiempos exactos; señal que vuelve antes del retardo (sin disparo); retardo cero; dos escalones; tiempo inverso contra cuadratura |
| unitario | `test_protection_schema.cpp` | biblioteca (una definición por uid, overrides explícitos, procedencia); reglas del validador; métricas sobre una traza analítica |
| unitario | `test_bus_frequency.cpp` | wrap exacto en ±π, ±3π y a pocos ulp; gradiente del ángulo; lavado a través del corte ±π |
| e2e | `test_protection_kundur.cpp` | Kundur dos áreas: disparo de G1, el pico de medición no dispara, escalones de gradiente y de frecuencia desprenden con tiempos exactos, la frecuencia se asienta más alta que sin EDAC; separación en dos áreas vivas y luego una muerta |
| mayor | `test_protection_ieee39.cpp` | IEEE 39 con el EDAC de [7] en las 19 cargas y el disparo de G 09: escalones en orden, desprendido entre 830 MW y 830 MW + un escalón, nadir; sin EDAC la frecuencia baja de 58 Hz |

## 7. Contexto normativo (valores de referencia)

Valores verificados en las fuentes primarias (copias en
`~/data/fuentes/<fuente>/` con `SOURCES.txt`, consultadas 2026-12-06):

- **NTSyCS** [1]: EDAC por subfrecuencia de al menos 30 % de la
  demanda, por escalones crecientes con la severidad (art. 5-11);
  medición en 6 ciclos o menos y actuación total, interruptor incluido,
  en 200 ms o menos; el Coordinador puede exigir medición de RoCoF
  (art. 5-12); EDAC por subtensión de al menos 20 %, medición en 120 ms y
  retardo ajustable de 0 a 1 s (arts. 5-13, 5-14); las unidades deben
  soportar RoCoF de hasta 2 Hz/s medido en 500 ms (art. 3-11 c);
  frecuencia mínima de 48,30 Hz en la red de 200 kV o más tras una
  contingencia simple (Título 5-6).
- **Estudio EDAC 2025 del CEN** [2, Tabla 1-1]: escalones de 48,9 /
  48,7 / 48,5 / 48,3 Hz con 2 / 3 / 4 / 6 % de la demanda, y dos
  escalones de −0,6 Hz/s supervisados a 49,0 y 48,8 Hz con 5 % cada
  uno (25 % neto).  El estudio no publica los retardos por escalón ni
  la ventana del RoCoF; repite el límite de 200 ms del art. 5-12.  Los
  esquemas de contingencia extrema usan −0,9 / −1,8 / −2,2 Hz/s
  habilitados a 49,5 Hz [3, Tabla 5-16].  Estas tablas se escriben
  directamente como filas `edac_array` (un registro por escalón y
  demanda, `rocof_hz_s` con `f_hz` de supervisión).
- **Bolivia** [4]: banda normal 49,75–50,25 Hz, desviación máxima
  900 mHz, rango excepcional 47,5–52 Hz.  No hay una tabla pública de
  escalones del EDAC del CNDC.
- **NERC PRC-006-5** [5]: diseño para desbalances de hasta 25 %; curva
  de desempeño de subfrecuencia de 58,0 Hz hasta 2 s y 59,3 Hz después
  de 60 s.
- **Ventana del RoCoF** [6]: ENTSO-E recomienda 180–240 ms para
  protección y 500–1000 ms para evaluación de área; el NC RfG/DCC usa
  500 ms.  Por eso el valor por defecto de `--rocof-window` en las
  métricas es 0,5 s, mientras el medidor de los relés usa T_r = 0,2 s.

## 8. Estudio IEEE 39 barras (`cases/ieee39_ufls`)

Red y máquinas de `cases/pf2gtopt_ieee39` (GENCLS, H y X'd de Athay et
al. 1979 según Pai 1989; G 01 es el equivalente del resto del sistema,
H = 500 s en 100 MVA).  Cada unidad tiene un TGOV1 (estatismo 5 % sobre
su potencia nominal) **sin reserva rodante** (`vmax` = despacho), el
caso de 0 % de reserva de Li et al. [7].  Esquema convencional por
escalones de [7, Sec. V-A, Tabla I] sobre las 19 cargas: 59,5 / 59,3 /
59,1 / 58,9 Hz, 7 % de la carga cada uno, retardo 0,3 s, y el escalón
lento 5 (2,5 % a 59,5 Hz tras 10 s).  Evento: disparo de G 09 (barra
38, 830 MW, el "generador 38" de [7]).  `make_case.py` regenera el caso.

**Referencia digitalizada.**  [7] informa sus resultados solo en
figuras.  `li2020/digitize_fig12.py` digitaliza la curva por escalones
de 830 MW de su Fig. 12 (frecuencia COI, sin reserva; manuscrito
aceptado, p. 7).  La imagen raster se extrae con `pdfimages`, los ejes
se calibran con las marcas de la propia figura y la curva se sigue
píxel a píxel (resolución 0,036 s y 0,007 Hz).  Los puntos quedan en
`li2020/fig12_830mw_stage.csv` (369 puntos); la imagen no se
redistribuye.  `li2020/compare.py` calcula la frecuencia COI propia
(Σ H_i Δω_i / Σ H_i sin la unidad disparada) y escribe
`li2020/comparison.csv`.

**Variante de inercia.**  La pendiente inicial de su curva es
−0,957 Hz/s (de 1,056 a 1,556 s).  Con los H de Athay es −0,32 Hz/s:
su modelo tiene Σ H·S ≈ 26 000 MW·s, frente a 78 270 MW·s aquí.  La
variante `ieee39_ufls_hli.dyn.json` escala todos los H por 0,3324 para
igualar esa pendiente.  Es una calibración declarada, no un dato.

Resultados (BDF, tolerancias por defecto; errores = gtopt_stab − [7]):

| | [7] Fig. 12 | H de Athay | error | H × 0,3324 | error |
|---|---|---|---|---|---|
| nadir COI | 59,16 Hz | 59,24 Hz | +0,08 Hz | 59,17 Hz | +0,008 Hz |
| instante del nadir | 2,06 s | 11,59 s | +9,5 s | 2,53 s | +0,47 s |
| f a 20 s (fin de la figura) | 60,00 Hz | 59,46 Hz | −0,54 Hz | 59,77 Hz | −0,23 Hz |
| f a 60 s | — | 60,00 Hz | — | 60,01 Hz | — |
| error RMS en [1, 20] s | | | 0,61 Hz | | 0,57 Hz |
| error máximo en [1, 20] s | | | 0,77 Hz | | 0,83 Hz |
| desprendido escalón 1 | no informado | 426,8 MW (19 cargas) | | 426,8 MW | |
| desprendido escalón 2 | no informado | 426,8 MW (19) | | 426,8 MW | |
| desprendido escalón 5 | no informado | 152,4 MW (19) | | 152,4 MW | |
| total | no informado | 1006,0 MW | | 1006,0 MW | |

Estos valores coinciden (±0,002 Hz) con los anteriores a los cambios
de 2026-12-07.  Una versión intermedia daba con H × 0,3324 el nadir a
3,49 s y f(20 s) 60,06 Hz (RMS 0,43 Hz): el escalón 2 de la carga 28
recibió un arranque y, 2e-11 s después, una reposición espuria (el
mismo cruce detectado dos veces tras el reinicio), disparó 0,46 s
tarde y dejó actuar al escalón 3 de la carga 20.  Con la regla de
re-armado de raíces (abajo) ese error desaparece; el mejor ajuste de
aquella versión era un artefacto.  La reposición en el umbral (la
semántica de [7], `relay_f_dropout_hz` 0) sigue siendo sensible a la
secuencia de eventos: una perturbación de 1e-10 p.u. del punto inicial
mueve el nadir 0,7 mHz.  Con un diferencial de 0,02 Hz no lo mueve
(< 0,1 mHz).

Sin EDAC (H de Athay) la frecuencia sigue cayendo: 55,5 Hz a los 60 s.

Lectura:

- Con la inercia igualada, el nadir coincide con [7] dentro de la
  resolución de la digitalización (+0,006 Hz), con 0,47 s de retraso.
- Después del nadir las curvas se separan.  En [7] la frecuencia vuelve
  a 60 Hz en unos 8 s.  Aquí queda plana en 59,18 Hz hasta que el
  escalón 5 actúa (11,8 s), y llega a 60 Hz solo a los 60 s.
- La causa es de modelo, no de esquema.  Los escalones 1 y 2 suman
  854 MW, más que los 830 MW perdidos, pero las máquinas GENCLS tienen
  E' constante (sin AVR).  Sin AVR las tensiones quedan bajas y la carga
  de impedancia constante (∝ V²) se equilibra con la generación a esa
  frecuencia.  [7] usa GENROU con IEEET1, que restablece la tensión, y
  cargas con dependencia de la frecuencia, así que su excedente lleva la
  frecuencia a 60 Hz.
- [7] no da los MW por escalón.  Aquí los cuatro escalones actúan
  completos o no actúan: el 3 y el 4 no actúan.
- El error que queda sale de los datos de las máquinas (GENCLS sin AVR
  ni gobernador IEEEG1) y no del motor de protecciones: los tiempos de
  arranque, retardo y disparo se verifican aparte con tolerancia 1e-9 s
  (`test_protection_relays.cpp`).
- NERC PRC-006-5 [5] exige ≥ 59,3 Hz a los 60 s.  El caso lo cumple
  (60,00 Hz).

## 9. Tiempos de cómputo

Build RelWithDebInfo (g++-15, `-O2 -g`), una hebra, LU propio.
Mediana de 3 corridas de `gtopt_stab`.  Las fases son las que imprime
`phases [s]` y escribe `--report` (objeto `phases`: `load_s`, `build_s`,
`integrate_s`, `write_s`).  "Integrar" es `Simulation::run`, que incluye
la conmutación, el re-inicio tras cada evento y la proyección de
salida.

| Caso | Simulado | Incógnitas | Pasos | Raíces | Lectura | Armado + inicio | Integrar | Escritura |
|---|---|---|---|---|---|---|---|---|
| Kundur + EDAC (`kundur_edac`) | 20 s | 90 | 1036 | 105 | 0,004 s | 0,001 s | 0,075 s | 0,050 s |
| IEEE 39 + EDAC (`ieee39_ufls`) | 60 s | 204 | 4037 | 655 | 0,009 s | 0,001 s | 0,615 s | 0,415 s |
| IEEE 39 + EDAC, H × 0,3324 | 60 s | 204 | 6026 | 864 | 0,012 s | 0,001 s | 0,661 s | 0,423 s |
| IEEE 39 sin EDAC | 60 s | 204 | 1202 | 11 | 0,006 s | 0,001 s | 0,240 s | 0,213 s |

El EDAC agrega 4 incógnitas por medidor de barra (19 medidores en
IEEE 39) y una raíz por condición y temporizador.  Con el EDAC hay
3,4 veces más pasos: cada operación de escalón reinicia el integrador
con un paso pequeño (57 operaciones y 146 arranques).  La "escritura"
es el CSV de la trayectoria y las tres tablas de protecciones.

## 10. Limitaciones

- Una isla energizada sigue en el marco de frecuencia nominal común; no
  hay referencia angular por isla (no hace falta para fasores, pero los
  ángulos absolutos de islas separadas derivan).
- El desbalance que se registra al separar islas no incluye pérdidas.
- El salto del ángulo de barra en una conmutación produce un pico en la
  frecuencia medida (como en un relé real basado en el ángulo).  La
  métrica `rocof_hz_s` toma la dirección de la excursión mayor para no
  informar la recuperación de ese pico.  Aun así, el nadir de un
  medidor puede ser ese pico; para el nadir del sistema use una
  velocidad de máquina.
- La reconexión de carga (`load_reconnect`) repone toda la carga
  desprendida, no un escalón.
- El tiempo inverso solo existe en los relés de tensión.  La medida de
  flujo de línea usa |P| en el extremo `bus_a`.
- La comparación IEEE 39 con [7] usa su figura digitalizada (±0,007 Hz)
  y una calibración de inercia declarada; los modelos de máquina
  difieren (GENCLS sin AVR aquí).
- IEEE C37.117, C37.106 y C37.102 son de pago: sus valores no se
  citan.

## 11. Referencias

1. CNE, *Norma Técnica de Seguridad y Calidad de Servicio*, versión
   enero 2026, Res. Ex. 45,
   <https://www.cne.cl/wp-content/uploads/2026/02/2026.01.28_NTSyCS_RES45.pdf>.
2. Coordinador Eléctrico Nacional, *Estudio de Esquema de Desconexión
   Automática de Carga — Informe Final*, julio 2025,
   <https://www.coordinador.cl/wp-content/uploads/2025/07/Estudio-EDAC-2025_Informe-Final.pdf>.
3. Coordinador Eléctrico Nacional, *Informe de Servicios Complementarios
   2026 (definitivo)*, 23-12-2025,
   <https://www.coordinador.cl/wp-content/uploads/2025/12/2025.12.23-Informe_SSCC_2026-Definitivo.pdf>.
4. AETN, Res. 337/2026, NOp 00 *Condiciones de Desempeño Mínimo*, Tabla 1,
   <https://www.cndc.bo/wp-content/uploads/marco-legal/normas/AETN_337_2026%20NOp00%20-%20Anexo.pdf>.
5. NERC, *PRC-006-5 Automatic Underfrequency Load Shedding*, Attachment 1,
   <https://www.nerc.com/pa/Stand/Reliability%20Standards/PRC-006-5.pdf>.
6. ENTSO-E RG-CE SPD, *Frequency Measurement Requirements and Usage*,
   Final v7, 29-01-2018, Tabla 1,
   <https://eepublicdownloads.entsoe.eu/clean-documents/SOC%20documents/Regional_Groups_Continental_Europe/2018/TF_Freq_Meas_v7.pdf>.
7. C. Li et al., "Continuous Under-Frequency Load Shedding Scheme for
   Power System Adaptive Frequency Control", *IEEE Trans. Power
   Systems* 35(2), 2020, doi:10.1109/TPWRS.2019.2943150 (manuscrito
   aceptado: <https://www.osti.gov/servlets/purl/1823370>).
