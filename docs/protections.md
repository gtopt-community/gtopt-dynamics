English | [Español](protections.es.md)

# Protections, defence schemes and dynamic switching

This document describes topology
switching during the simulation, frequency and voltage relays, generator
protections, the EDAC / EDAG / ERAG schemes, the outputs (event log and
frequency metrics) and their validation.

## 1. Dynamic topology switching (`switching.hpp`)

`TopologyManager` owns the switchable state of a simulation: branch
status (through `NetworkDae`), generator connection, load shedding and
electrical islands.  Scheduled events and relays publish `SwitchAction`;
the integrator applies them at the event instant, consistently
re-initializes the algebraic variables (`reinit_algebraic`) and restarts
the step.

| Action | Effect |
|---|---|
| `open_branch` / `close_branch` | the branch stamps zeros / its π |
| `trip_generator` | the machine is disconnected: its injection disappears and its states are frozen |
| `reduce_generation` | the mechanical power reaching the rotor is multiplied by (1 − fraction) (ERAG, *fast valving*) |
| `shed_load` | the given fraction of the **initial** load is disconnected (P and Q, all ZIP components) |
| `reconnect_load` | all the shed load is reconnected |

**Fixed pattern, reused LU.**  Nothing changes the Jacobian pattern: an
open branch stamps zeros, a disconnected device emits zeros and its
unknowns are frozen (`DaeProblem::set_device_active`), and a
de-energized bus replaces its two rows with V = 0
(`DaeProblem::freeze_var`).  The symbolic analysis of gtopt's own LU is
done only once; each switching only refactorizes.  The test
`switching: the LU keeps its symbolic analysis across switches` checks
it (`analyzes() == 1`).

**Frozen rows.**  A frozen unknown has the row z_i − v_i = 0
(algebraic) or z_i' = 0 (differential), whatever the devices write.
With nothing frozen or disconnected, every evaluation is bit-for-bit
identical to the fixed topology (the new scale factors equal 1 and
multiply exactly).

**Islands.**  After each switching the buses are grouped by the active
branches (union-find, O(branches)).  An island with some connected
machine or ideal source is energized and keeps simulating: the network
phasors rotate at nominal frequency, so a separated island needs no
angular reference of its own (δ of each machine is measured against the
nominal-frequency frame and Δω against nominal speed).  An island
without a source is de-energized: voltages frozen at 0, all its devices
out, its load is reported as lost and the island is flagged in the log
(`island_deenergised`): it is a result, never an integrator failure.
When a branch closes onto a de-energized island, the island is
re-energized: its buses start from the voltage of the closing end and
its devices come back (the frequency meters are re-initialized).

**Imbalance.**  When a separation creates new energized islands, the
log records per island Σ Pm of its machines, the load at the
pre-switching voltages and the difference [MW] (without losses).

## 2. Frequency measurement (`FrequencyMeterDae`)

Bus frequency from the voltage angle (washout with time constant T_f,
like PSS/E BUSFREQ or PowerFactory ElmPhi), and RoCoF over a window
T_r:

    θ = atan2(Vi, Vr),  d = wrap(θ − x) ∈ [−π, π]
    T_f x' = d,          f = 1 + d / (T_f ω_b)            [p.u.]
    T_r y' = f − y,      rocof = f_b (f − y) / T_r         [Hz/s]

The washout (state x) does not belong to the meter: it is the shared
device `BusFrequencyDae` of (bus, T_f), the same one read by the
`bus.f` / `bus.df` sources of the block diagrams and by exponential
loads (a single state per bus and T_f, switched and restarted with its
bus).  The meter keeps only what the relay needs: f, the RoCoF lag y
and rocof.  For a frequency ramp a·t the RoCoF converges exactly to `a`
with the delay of one window of length T_r (first-order realization of
the average slope over the window).  Default values: T_f = 0.02 s,
T_r = 0.2 s.  Trajectory columns: `<medidor>.f` [p.u.] and
`<medidor>.rocof` [Hz/s]; the default meter of bus B is named `fm_B`.

A jump of the bus angle at a switching produces a spike in the measured
frequency (the same one a real angle-based relay sees); the intentional
time delay of the stages filters it out.

## 3. Relays (`RelayDae`)

Each relay has one or more stages.  A stage has conditions
`measurement < threshold` (or `>`) joined by AND.  Each continuous
condition is a root function g = ±(measurement − threshold), so its
crossing is located by the integrator's root finder (Illinois on the
step interpolant, time tolerance 1e-10·max(1, t) s); the timers are
roots g = t − t_limit and are located exactly.

    idle --all conditions hold--> pickup --time delay--> trip --breaker--> operated
       ^                          | (one stops holding: reset)
       +--------------------------+

- Una señal que cruza y vuelve antes del retardo repone el escalón sin
  disparo.
- Histéresis de arranque/reposición: un escalón arrancado se repone
  sólo cuando la medida vuelve más allá del umbral en su diferencial de
  reposición (ver «Histéresis de arranque/reposición» abajo; por
  defecto 0,02 Hz, 0,10 Hz/s y razones 1,05 / 0,95).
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
  limitador) no se enmascara con su signo viejo: un contador de
  generación por raíz lo detecta.  Pero si el dispositivo declara el
  lado en que su modo actual se sostiene (`root_hold_sign`: recortes,
  límites no-windup, compuertas máx/mín y selectores de los diagramas
  de bloques), la raíz dentro de la banda se enmascara con ese signo,
  redefinida o no y aun en un 0 exacto (`root_hold`, defecto; `--root-hold
  0` restituye el comportamiento anterior).  Así una función raíz
  idénticamente nula no castañetea: en el OEL2C inactivo la PI queda en
  VOELMAX3 y las entradas de los recortes v2 y v1 (mismo límite, aguas
  abajo) quedan exactamente en su cota; antes disparaban ~55 mil
  cruces por ruido de redondeo en una corrida de 5 s.  Del mismo modo,
  al releer los modos en el reinicio (`update_modes`) un modo cuya
  magnitud de decisión queda dentro de esa banda conserva la decisión
  tomada (`mode_hold`, defecto; `--mode-hold 0` restituye el
  comportamiento anterior): la proyección consistente puede devolver el
  punto ~1e-10 al lado cercano de la superficie, y releer el signo ahí
  liberaba el recorte 'inv' del OEL2C recién enganchado, con su entrada
  bajo VINVMIN; Newton oscilaba en el quiebre del recorte hasta h_min
  (SEXS, t = 7,04 s).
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

Available measurements: bus frequency [Hz], RoCoF [Hz/s], bus |V|
[p.u.], machine speed [Hz], load angle |wrap(δ − θ_terminal)|
[degrees], Efd [p.u.], |P| of a line at its `bus_a` end [MW] and the
open state of a line (discrete).

### Histéresis de arranque/reposición (banda de reposición)

Un relé real no se repone en su valor de arranque: tiene un valor de
reposición (*dropout*, *reset*) separado del arranque por un
diferencial (frecuencia, RoCoF) o por una razón de reposición (tensión:
valor de reposición / valor de arranque, IEC 60255-127 [10]).  Sin esa
banda, una medida que ronda el umbral arranca y repone el escalón una y
otra vez: en `cases/ieee39_ufls` los medidores que quedan en 59,5 /
59,3 Hz producían ~300 eventos de arranque/reposición por corrida, y
los tiempos de operación dependían de los instantes exactos de cada
cruce (el escalón 1 de Load 26 pasó de 3,590 a 3,892 s tras un cambio
mínimo del modelo de carga; ángulos rotóricos distintos en 0,019 rad
aun con rtol 1e-8).  Es una corrección, no un ajuste: la reposición en
el umbral no es el comportamiento de ningún relé.

Mientras una condición se cumple, su función raíz es la forma
sostenida g = ±(medida − (umbral ± diferencial)): la reposición es un
cruce propio que el integrador ubica (no el cambio de signo de la raíz
de arranque).  En el arranque la g sostenida parte en −diferencial y en
la reposición la g en reposo parte en +diferencial: ningún cambio de
modo deja la raíz cerca de cero, de modo que el enmascarado
`root_hold` / `mode_hold` no interviene y no hay castañeteo a través de
la lógica de modos.  Una raíz con diferencial ≠ 0 se declara
discontinua en el cambio de modo (`root_continuous` falso); con
diferencial 0 queda la raíz única y continua de antes.

Temporizador: en tiempo definido sigue corriendo mientras la medida
está dentro de la banda y se reinicia en la reposición (reposición
instantánea: tiempo de reposición 0, el ajuste de fábrica de [11]).
Tiempo inverso (tensión): el integral de 1/T(M) queda retenido dentro
de la banda (M ≤ 1, tasa 0) y se reinicia en el siguiente arranque.

Valores por defecto (`models/protection_dae.hpp`), con su fuente:

| Escalón | Campo del registro | Opción global | Defecto | Fuente |
|---|---|---|---|---|
| frecuencia (UF/OF: `frequency_relay_array`, `edac_array`, `edag_array`, velocidad de `generator_protection_array`, condición `frequency` de un esquema) | `f_dropout_hz` (`dropout`) | `relay_f_dropout_hz` | 0,02 Hz | SIPROTEC Compact 7RW80: dirección 5415A «DO differential», de fábrica [13]; SIPROTEC 5: recomendado [11] |
| RoCoF (`rocof_hz_s` de los mismos y condición `rocof`) | `rocof_dropout_hz_s` (`dropout`) | `relay_rocof_dropout_hz_s` | 0,10 Hz/s | SIPROTEC 5, df/dt: diferencial de reposición recomendado y de fábrica [11] |
| subtensión (`voltage_relay_array` `under`, condición `voltage` `under`) | `reset_ratio` (`dropout` en p.u.) | `relay_uv_reset_ratio` | 1,05 | SIPROTEC 5: 105 % cuando el parámetro de razón no está disponible [11] |
| sobretensión (`over`) | `reset_ratio` | `relay_ov_reset_ratio` | 0,95 | SIPROTEC 5: 95 % [11] |

- Frecuencia: IEC 60255-181:2019 §5.8 [12] pide que el fabricante
  declare la histéresis de reposición, sin valor normativo.  El
  defecto 0,02 Hz es el valor de fábrica del fabricante: SIPROTEC
  Compact 7RW80, dirección 5415A «DO differential», rango 0,02–1,00 Hz,
  defecto 0,02 Hz (§2.3.3, p. 49; §2.3.2, p. 48: «puede quedar» salvo
  oscilaciones frecuentes de la frecuencia) [13]; SIPROTEC 5 recomienda
  los mismos 20 mHz [11].  PSS/E
  (LDSHBL) y PowerFactory (RelFrq) no fijan un diferencial genérico.
- Tensión: el diferencial es |v_pu·(razón − 1)| (0,04 p.u. en una
  subtensión de 0,8 p.u.).  Razón ≥ 1 en subtensión, en (0, 1] en
  sobretensión (validador: `range.protection` en el registro,
  `range.reset_ratio` en las opciones).
- Precedencia: el campo del registro, luego la opción global, luego el
  defecto.  Una condición de esquema (`scheme_condition_array`) usa su
  `dropout` (en la unidad de la medida) o, si falta, el defecto de su
  tipo (frecuencia, RoCoF, tensión); las de flujo, ángulo y estado de
  línea, 0.
- Sin banda por defecto: las curvas de *ride-through* de IBR (§3d; la
  zona de permanencia de IEEE 2800 / AT IBR se define sobre la medida
  misma y una banda dispararía dentro de ella), el deslizamiento de
  polos, los límites de Efd, las zonas de impedancia y los PSB.
- `options.relay_reset_band: false` (CLI `--relay-reset-band 0`)
  restituye la reposición en el umbral: los defectos pasan a 0 / razón
  1, el comportamiento anterior, idéntico bit a bit; un campo o una
  opción explícitos siguen valiendo.
- `--report` cuenta `relay_pickups` y `relay_resets` (los `pickup` /
  `reset` del registro de conmutación): un `relay_resets` grande es
  castañeteo.

## 3b. Protecciones de impedancia: distancia (21), oscilación de potencia (68/78) y teleprotección (85)

Motivación: en el apagón del 25-feb-2025 la apertura de la línea 2x500
kV Nueva Maitencillo – Nueva Pan de Azúcar (~1 800 MW) produjo ~1 s de
oscilaciones de potencia en el sistema de 220 kV paralelo, que abrió
"por detección de dichas oscilaciones a través de sus protecciones de
impedancia o por operación de sus esquemas de aceleración por
teleprotección" [8, p. 2]; la NTSyCS pide que la herramienta de
simulación identifique los relés que podrían operar ante oscilaciones
de potencia [1, Cap. 6].  Todo es RMS: fasores de secuencia positiva.

### Impedancia aparente

En el extremo del relé (barra `bus` de la línea, por defecto `bus_a`):

    Z = V / I      [p.u. del sistema]

con V la tensión de la barra e I la corriente que entra a la línea por
ese extremo (modelo π, incluida la carga capacitiva: lo que mide un TC
en el paño).  La evaluación de V e I es la de `NetworkDae::branch_end`,
la misma de la medida de flujo de línea.  Sin corriente (línea abierta,
barra desenergizada) no hay impedancia: el punto queda "infinitamente
lejos" (fuera de toda zona).  Un relé real filtra los fasores en
~1 ciclo; aquí la medida es instantánea sobre el fasor RMS.

Unidades de los ajustes (`unit`): `pu` (base del sistema, por defecto),
`ohm` (ohm primarios; Z_base = kV²/S_base con el `voltage` de la barra
del relé) o `line` (múltiplos de |r + jx| de la línea: `reach: 0.8` es
el 80 % de la línea).  `angle_deg` (ángulo característico y de los
blindajes) vale por defecto el ángulo de la impedancia de la línea.

### Zonas (`distance_relay_array`, 21)

Cada registro es una zona (escalón) en un extremo de línea:

- `mho`: círculo que pasa por `reach`∠θ y por −`offset`∠θ (θ =
  `angle_deg`; `offset` 0: mho direccional que pasa por el origen);
- `quadrilateral`: recta de reactancia X = `x_reach`, blindaje derecho
  paralelo a θ que corta el eje R en `r_reach`, izquierdo en
  −`r_reach_left` (por defecto `r_reach`) y recta direccional
  `dir_deg` (15° por defecto) bajo el eje R;
- `direction: "reverse"` evalúa la región en −Z (zona hacia atrás).

La condición de la zona es una función raíz con signo g(Z) < 0 adentro,
continua y normalizada por el tamaño de la región (radio del mho, mayor
alcance del cuadrilátero), de modo que las tolerancias de raíz no
dependen de la unidad.  La zona es un `RelayDae` de un escalón: los
mismos estados (reposo → arranque → disparo → operado), el mismo
retardo (`delay`, el tiempo de zona), `breaker_time`, el mismo
registro y la misma ubicación de cruces (Illinois) que los relés de
frecuencia y tensión (§3).  El número de zona es el escalón del
registro.  Acción: abre `open_line` (por defecto la línea protegida;
como todas las aperturas del motor, la línea completa).  `monitor:
true` sólo registra (arranque, disparo, operado) y no abre nada: es el
modo para responder a la NTSyCS "qué relés verían la oscilación".

Si la zona nombra un elemento `power_swing`, su señal de bloqueo es una
segunda condición (discreta) del escalón: mientras bloquea, la zona no
arranca, y una zona arrancada se repone.

### Bloqueo por oscilación (68/PSB) y disparo por pérdida de sincronismo (78/OOS)

`power_swing_array`: dos regiones concéntricas en el mismo extremo
(`shape`, las dos características de IEEE PSRC D6 [9, §4.1]):

- `blinders` (por defecto): blindajes paralelos a θ que cortan el eje R
  en ±`r_outer` y ±`r_inner` y, si se dan, límites de reactancia
  `x_outer_bottom` < X < `x_outer` (ídem interior; el fondo por defecto
  es −`x_outer`, es decir |X| < `x_outer`).  Con θ = 90° y fondos
  propios son los rectángulos concéntricos del ejemplo del Apéndice B
  de [9] (TX y BX distintos);
- `mho`: círculos mho concéntricos que pasan por `r_outer`∠θ y
  −`offset_outer`∠θ (interior: `r_inner`, `offset_inner`, con
  `offset_inner` ≤ `offset_outer`).

Funciones raíz: g de la región exterior, g de la interior, el
temporizador del paso entre características (ΔZ/Δt) y el temporizador
de disparo.

    fuera --entra a la exterior--> banda --t_psb--> oscilación (bloquea)
      |                              |
      +--entra a ambas a la vez--> falla <--entra a la interior antes de t_psb

- **Detección (Δt entre blindajes).**  Al entrar Z en la región exterior
  parte un temporizador; si sigue entre los blindajes después de
  `t_psb` (0,03 s por defecto) es una oscilación: una falla salta
  adentro de la región interior de inmediato (o la cruza en menos de
  `t_psb`).  Si Z sale de la región interior (falla despejada) y queda
  entre los blindajes, el temporizador vuelve a partir.
- **Bloqueo.**  Con `block` (por defecto `true`) la señal se activa al
  detectar la oscilación y se libera cuando Z sale de la región
  exterior o al vencer `t_unblock` (sin límite por defecto).
- **OOS.**  `oos_trip: "way_in"` dispara cuando una oscilación detectada
  entra a la región interior; `"way_out"` cuando una oscilación que
  cruzó la región interior sale de la exterior por el lado opuesto al
  de entrada (un deslizamiento de polos completo, `slip`); `"none"`
  (por defecto) sólo bloquea.  Luego `delay` y `breaker_time`; acción
  `open_line` (por defecto la línea).  Dispara una sola vez, pero cuenta
  los deslizamientos.

Registro: `swing` y `block` (con Z en p.u. y en ohm), `inner`, `slip`,
`unblock`, `fault`, y `pickup` / `trip` / `operate` del OOS.

Caso de literatura: `cases/psrc_power_swing` reproduce el ejemplo
KCL–SEK del Apéndice B de [9] (rectángulos concéntricos, temporizador
de 2 ciclos, disparo a la entrada).  Con H supuesta (el informe no la
da) el TCC del modelo es 0,1499 s; despejando en 8 ciclos la oscilación
entra al rectángulo exterior (bloqueo a 1,3585 s), gira en R = 0,048
p.u. (PSRC: 0,04) y sale sin disparo; en 10 ciclos entra al interior
0,133 s después del exterior (PSRC: ≈ 0,29 s) y el 78 dispara a
1,3739 s.  Los tiempos se comparan con una integración independiente
en scipy (README del caso) y la Z de cada paso con la fórmula de dos
fuentes de [9, ec. 2].

### Teleprotección (`teleprotection_array`, 85)

Une una zona local (`local_zone`, típicamente la zona 2 sobrealcanzante)
con una zona del otro extremo de la misma línea (`remote_zone`) a
través de un canal de tiempo `channel_time` (0,02 s por defecto):

- `pott` (disparo transferido permisivo por sobrealcance): el extremo
  remoto envía mientras su zona está arrancada; dispara cuando la zona
  local está arrancada y la señal llegó: t = max(t_local, t_remoto +
  t_canal) + `delay`.  Si la zona remota se repone, el permiso cae
  (sin retardo de canal en la caída);
- `acceleration` (aceleración de zona): el remoto envía cuando su zona
  dispara (zona 1); la señal recibida queda retenida y dispara la zona
  local arrancada sin esperar su propio retardo.

Las zonas cambian de estado sólo en raíces y eventos, y cada reinicio
llama `update_modes` de todos los equipos en orden de inserción
(oscilación, zonas, teleprotección): la teleprotección lee los estados
de las zonas en el mismo instante en que cambian, y el canal es un
temporizador exacto.

### Salida de impedancia

Con `--protection-out DIR`, `impedance.csv` lleva la trayectoria de Z
de cada extremo con elementos de impedancia (t, `línea@barra`, los
elementos, R y X en p.u. y en ohm primarios), muestreada al paso de
salida.

## 3c. Esquemas de protección especial (`special_protection_array`)

Esquemas de protección especial / sistemas de protección multiárea
(NTSyCS Título 5-6 [1]; los "automatismos" del 25F [8]) como lógica
general sobre el mismo `RelayDae`: un esquema es un dispositivo cuyos
escalones son los grupos O, cada uno con sus condiciones Y.  Tres
arreglos planos (uno por fila, como el EDAC):

- `special_protection_array`: `delay` (arranque → disparo),
  `channel_time` (disparo → envío de las acciones), `breaker_time`,
  `arm_mode`, `one_shot` (por defecto `true`: el primer grupo que
  dispara termina el esquema), `monitor`;
- `scheme_condition_array`: `scheme`, `role` (`trigger` | `arm`),
  `group` (Y dentro del grupo, O entre grupos), `kind`:
  `frequency` [Hz] y `rocof` [Hz/s] en `bus` (el medidor de la barra),
  `voltage` |V| [p.u.], `line_flow` [MW] en el extremo `bus` de `line`
  (por defecto bus_a; |P| o, con `signed_flow`, P con signo entrando a
  la línea), `line_open` / `line_closed` (estado), `angle_difference`
  θ(`bus`) − θ(`bus_b`) [grados] en (−180, 180]; `mode` `over` (por
  defecto) | `under`, `value`, `dropout` (diferencial de reposición en
  la unidad de la medida);
- `scheme_action_array`: `scheme`, `kind` `trip_generator` (EDAG),
  `reduce_generation` (ERAG, `fraction` de Pm), `shed_load` (EDAC,
  `fraction` de la carga inicial), `open_line`, `block_reclose`
  (bloqueo de reconexión), `elements` (uid de generadores, demandas o
  líneas) y `delay` propio.

Cada acción llega `channel_time` + su `delay` después del disparo y
actúa `breaker_time` después: un mismo esquema puede desconectar
generación al instante y desprender carga 100 ms después.  El registro
dice `operate` en cada llegada.

Armado por estado operativo: con `arm_mode: "initial"` (por defecto)
las condiciones `arm` se leen en el punto de operación previo a la
perturbación (como el operador arma un automatismo según el despacho);
un esquema no armado queda fuera y el registro dice `disarmed` con el
valor de cada condición (`armed` si se arma).  Con `"continuous"` las
condiciones de armado se agregan a cada grupo: el esquema actúa sólo
mientras sigue armado.

Bloqueo de reconexión: la acción marca la línea; un cierre posterior
(evento `line_close` o un reconectador) se rechaza y queda en el
registro como `close_blocked`.

El EDAG/ERAG de `edag_array` es el caso de una condición y una acción:
se construye con el mismo código de condiciones y acciones (mismos
tiempos que el esquema equivalente, prueba de equivalencia), sin un
mecanismo paralelo.  Caso de referencia: `cases/kundur_sps` (EDAG
armado por la apertura de un circuito L7-8 más el flujo del paralelo,
EDAC escalonado y bloqueo de reconexión).

## 3d. Protección de *ride-through* de IBR (`ibr_protection_array`)

Dispara el generador de una IBR cuando la magnitud medida en `bus` (por
omisión, la barra del generador; el AT IBR pide medir en el lado de
mayor tensión del Punto de Conexión) sale de la zona de no
desconexión.  Fuentes: AT IBR 2026 (CNE) Art. 4-1 b (Fig. 2, GFL) y
Art. 3-1 (Fig. 1, GFM), Art. 4-1 d y 3-8 (salto de fase), NTSyCS
Art. 3-10 (frecuencia y RoCoF) y Art. 5-40 (tiempos de despeje);
IEEE 2800-2022 §7.

- **Curvas como dato**: `uv` (subtensión), `ov` (sobretensión), `uf` /
  `of` (sub/sobrefrecuencia).  Cada punto (t_k, x_k) es una etapa de
  tiempo definido del `RelayDae`: "más allá de x_k de forma continua
  durante más de t_k [s]" (una etapa se repone si la magnitud vuelve).
  Para una rampa como la de la Fig. 2, listar la esquina superior de cada
  escalón (el nivel más alto del escalón con la duración permitida a ese
  nivel) nunca dispara dentro de la zona y dispara a lo más un escalón
  tarde.  Tensión en p.u. (|V| de la barra), frecuencia en Hz (el
  medidor de barra de §2).
- **RoCoF**: |df/dt| > `rocof_hz_s` [Hz/s] durante `rocof_delay` [s]
  (dos etapas, subida y bajada).
- **Salto de fase**: |wrap(θ − x)| [°] > `phase_jump_deg`, con x el
  estado del lavado de ángulo compartido de la barra (`phase_jump_tf`,
  0,02 s): un escalón de ángulo Δ da Δ al instante y decae con tf; una
  deriva de frecuencia Δf da 360·Δf·tf [°] (0,5 Hz → 3,6°).  Por
  omisión 25° (`forming` = `gfl`, Art. 4-1 d) o 30° (`gfm`, Art. 3-8);
  ≤ 0 lo desactiva.  Supervisado: sólo con |V| > `phase_jump_vmin`
  (0,5 p.u.), porque el ángulo de una tensión colapsada es ruido.
- **Cese momentáneo ≠ disparo**: la corriente cero sin desconexión y su
  recuperación son del control del convertidor (REEC_D `vblkl` /
  `vblkh` / `tblkdelay`, `docs/model-blocks.md`), no de este relé.
- Dato de ejemplo: `cases/at_ibr_fig2/at_ibr_2026_gfl.prot.json` (Fig. 2
  con T1 = 120 ms, 1,1–1,2 p.u. por 1 s, 47,5/51,5 Hz, 2 Hz/s en
  500 ms, 25°).  Pruebas: `test/source/test_ibr_protection.cpp`.

## 4. Datos de entrada (`*.dyn.json`, `protection.hpp`)

Flat records (one element per stage or table row); all references are
gtopt planning uids (the same ones as in the network case).

| Array | Record | Use |
|---|---|---|
| `frequency_meter_array` | `bus`, `tf`, `t_rocof` | medidor de frecuencia/RoCoF (opcional) |
| `frequency_relay_array` | `bus` o `generator`, `f_hz`, `f_dropout_hz`, `mode`, `rocof_hz_s`, `rocof_dropout_hz_s`, `delay`, `breaker_time`, acciones | escalón de sub/sobrefrecuencia y/o df/dt |
| `voltage_relay_array` | `bus`, `v_pu`, `mode`, `reset_ratio`, `curve`, `tms`, `k`, `alpha`, `delay`, `breaker_time`, acciones | sub/sobretensión, tiempo definido o inverso |
| `generator_protection_array` | `generator`, `over_speed_hz`, `under_speed_hz`, `f_dropout_hz`, `pole_slip_deg`, `efd_max`, `efd_min`, `delay`, `breaker_time` | disparo del generador |
| `ibr_protection_array` | `generator`, `bus`, `forming` (`gfl` / `gfm`), curvas `uv_t`/`uv_v`, `ov_t`/`ov_v`, `uf_t`/`uf_hz`, `of_t`/`of_hz`, `rocof_hz_s`, `rocof_delay`, `phase_jump_deg`, `phase_jump_tf`, `phase_jump_vmin`, `breaker_time` | *ride-through* de una IBR (§3d): dispara el generador |
| `edac_array` | `scheme`, `stage`, `demand` o `bus`, `meter_bus`, `f_hz`, `f_dropout_hz`, `rocof_hz_s`, `rocof_dropout_hz_s`, `delay`, `breaker_time`, `shed_fraction` | fila de tabla EDAC |
| `edag_array` | `mode` (`trip` EDAG / `reduce` ERAG), `trigger` (`frequency`, `line_flow`, `line_open`), `bus`, `f_hz`, `f_dropout_hz`, `f_mode`, `rocof_hz_s`, `rocof_dropout_hz_s`, `line`, `p_mw`, `delay`, `breaker_time`, `generators`, `fraction` | desconexión o reducción de generación |
| `distance_relay_array` | `line`, `bus`, `zone`, `shape`, `direction`, `unit`, `reach`, `offset`, `angle_deg`, `x_reach`, `r_reach`, `r_reach_left`, `dir_deg`, `power_swing`, `delay`, `breaker_time`, `open_line`, `monitor` | zona de distancia (§3b) |
| `power_swing_array` | `line`, `bus`, `unit`, `shape`, `r_outer`, `r_inner`, `x_outer`, `x_inner`, `x_outer_bottom`, `x_inner_bottom`, `offset_outer`, `offset_inner`, `angle_deg`, `t_psb`, `t_unblock`, `block`, `oos_trip`, `delay`, `breaker_time`, `open_line`, `monitor` | PSB (68) y OOS (78) |
| `teleprotection_array` | `scheme`, `local_zone`, `remote_zone`, `channel_time`, `delay`, `breaker_time`, `open_line`, `monitor` | POTT y aceleración (85) |
| `special_protection_array` | `arm_mode`, `delay`, `channel_time`, `breaker_time`, `one_shot`, `monitor` | esquema de protección especial (§3c) |
| `scheme_condition_array` | `scheme`, `role`, `group`, `kind`, `bus`, `bus_b`, `line`, `mode`, `value`, `dropout`, `signed_flow` | condición de un esquema |
| `scheme_action_array` | `scheme`, `kind`, `elements`, `fraction`, `delay` | acción de un esquema |
| `protection_override_array` | `array`, `record`, `field`, `value`, `reason` | cambio explícito de un valor (solo en el archivo de instancia) |

Relay actions: `shed_demand` (+ `shed_fraction`), `trip_generator`,
`open_line`.  Units: Hz, Hz/s, p.u., degrees, s, MW; fractions in
(0, 1].  A negative RoCoF threshold operates with falling frequency
(df/dt ≤ threshold), a positive one with rising frequency.

New scheduled events (`event_array`): `generator_trip`
(`generator`), `generation_reduce` (`generator`, `fraction`, required),
`load_shed` (`demand`, `fraction`, default 1), `load_reconnect`
(`demand`), `reference_change` (`generator`, `ref` vref | pref | ref |
plant_pref, `value`, `mode` absolute | delta; docs/dyn-json.md).

### Protection library

The scheme settings can live in separate files (`ProtectionLibrary`:
the twelve arrays of the table) listed in `protection_files` of the
side-car (paths relative to the side-car), so that gtopt reads the same
file (optimal EDAC design).  Merge rule:

- a single definition per uid and array;
- a uid defined again (side-car or another library) is an error unless
  both records are identical in canonical form (their daw_json_link
  serialization): the order of the files never changes a value;
- a value only changes with an explicit `protection_override` of the
  side-car, applied after the merge;
- the source file of each record and each override (previous value,
  new value, file, reason) are kept in `provenance_array`.

### Validation (`protections` family of `validate_case`)

Errores: uid colgante (`ref.bus|line|generator|demand`), uid repetido,
rango (`range.protection`: retardos ≥ 0, fracciones en (0, 1], ángulo de
deslizamiento en (0, 180) grados, umbrales de frecuencia > 0, RoCoF ≠ 0),
enumeraciones, condición faltante, medida faltante o inválida (RoCoF
sobre la velocidad de una máquina, generador sin modelo de máquina) y la
suma de fracciones EDAC de una demanda > 1 (`edac.total_share`).  Aviso:
relé sin acción (`protection.no_action`).  Impedancia:
extremo que no es de la línea (`protection.relay_end`), unidad `ohm` sin
kV en la barra (`protection.kv`), línea sin impedancia serie, mho sin
`reach` o cuadrilátero sin `x_reach`/`r_reach`, `r_inner` ≥ `r_outer`
(`range.order`), ángulos fuera de (0, 180)°, `power_swing` inexistente
(`ref.power_swing`) o de otro extremo (`protection.same_end`), zonas
de teleprotección inexistentes (`ref.distance_relay`) o en la misma
barra (`protection.teleprotection_ends`).  Un circuito modelado como
tramos en serie (estructuras intermedias, p. ej. PCO–NPA en el SEN)
tiene sus extremos en líneas distintas: se acepta con una advertencia
(`protection.teleprotection_lines`).

## 5. Outputs

`gtopt_dyn --protection-out DIR` writes with gtopt's CSV writer
(Arrow):

- `events.csv`: t [s], device, stage, action (`pickup`, `reset`,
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
  Hz) desde `--t-event`;
- `impedance.csv`: Z aparente de cada extremo con relés de impedancia
  (§3b).

## 6. Tests

| Level | File | What it checks |
|---|---|---|
| unitario | `test_switching_topology.cpp` | admitancia tras conmutar = red construida sin la rama; LU sin nuevo análisis; anillo abierto dos veces → dos islas; isla sin fuente congelada y marcada; reconexión; disparo de generador y desprendimiento |
| unitario | `test_protection_relays.cpp` | arranque, retardo e interruptor con tiempos exactos; señal que vuelve antes del retardo (sin disparo); retardo cero; dos escalones; tiempo inverso contra cuadratura; banda de reposición de cada tipo (UF, OF, UV, OV, RoCoF de bajada y de subida): excursión dentro de la banda sin reposición, más allá con reposición en el instante analítico, banda 0 = dos arranques y dos reposiciones; la banda mantiene corriendo el temporizador |
| unitario | `test_protection_schema.cpp` | biblioteca (una definición por uid, overrides explícitos, procedencia); reglas del validador; métricas sobre una traza analítica; banda de reposición: defectos, precedencia registro > opción > defecto en cada tipo de relé construido, `relay_reset_band: false` = diferencial exactamente 0 en toda condición |
| unitario | `test_bus_frequency.cpp` | wrap exacto en ±π, ±3π y a pocos ulp; gradiente del ángulo; lavado a través del corte ±π |
| e2e | `test_protection_kundur.cpp` | Kundur dos áreas: disparo de G1, el pico de medición no dispara, escalones de gradiente y de frecuencia desprenden con tiempos exactos, la frecuencia se asienta más alta que sin EDAC; separación en dos áreas vivas y luego una muerta |
| mayor | `test_protection_ieee39.cpp` | IEEE 39 con el EDAC de [7] en las 19 cargas y el disparo de G 09: escalones en orden, desprendido entre 830 MW y 830 MW + un escalón, nadir; sin EDAC la frecuencia baja de 58 Hz; castañeteo: tras el pico del disparo ningún escalón arranca dos veces, ≤ 38 reposiciones, menos de la mitad de los eventos de la banda 0, y banda 0 = el antiguo `relay_f_dropout_hz: 0` bit a bit |
| unitario | `test_protection_distance.cpp` | características (mho con offset, cuadrilateral, blinders, reversa) en puntos dentro, sobre y fuera del borde; zona sobre una trayectoria Z(t) prescrita: arranque en el cruce analítico (1e-6 s) y disparo tras el retardo (1e-9 s); PSB: trayectoria lenta bloquea, rápida (20 ms < `t_psb`) dispara, salto en un evento = falla, desbloqueo por `t_unblock`; OOS a la entrada y a la salida, oscilación estable sin disparo, dos deslizamientos; POTT y aceleración con el tiempo de canal, sin disparo si el permisivo cae antes |
| unitario | `test_protection_distance.cpp` (PSB) | rectángulo con fondo propio (bordes superior e inferior), oscilación bajo el eje R decidida por los fondos, mho concéntricos: oscilación, falla rápida y OOS a la entrada con tiempos analíticos |
| mayor | `test_protection_psrc_swing.cpp` | ejemplo KCL–SEK de IEEE PSRC D6 App. B (`cases/psrc_power_swing`): oscilación estable bloqueada y liberada sin disparo, inestable con disparo a la entrada; tiempos contra una integración independiente en scipy (0,5 ms) y Z de cada paso contra la fórmula de dos fuentes (1e-6) |
| e2e | `test_protection_sps.cpp` | esquemas de protección especial en Kundur: EDAG por apertura + flujo con dos acciones a tiempos distintos (canal, retardo propio, interruptor; 1e-9 s), armado inicial y continuo, O de grupos Y con `one_shot`, diferencia angular, bloqueo de reconexión, equivalencia EDAG/ERAG ↔ esquema, JSON y reglas del validador; `cases/kundur_sps` |

## 7. Regulatory context (reference values)

Values verified in the primary sources (consulted 2026-12-06):

- **NTSyCS** [1]: under-frequency EDAC of at least 30 % of the demand,
  in stages increasing with severity (art. 5-11); measurement in 6
  cycles or less and total operation, breaker included, in 200 ms or
  less; the Coordinador may require RoCoF measurement (art. 5-12);
  under-voltage EDAC of at least 20 %, measurement in 120 ms and
  adjustable time delay from 0 to 1 s (arts. 5-13, 5-14); units must
  withstand RoCoF of up to 2 Hz/s measured over 500 ms (art. 3-11 c);
  minimum frequency of 48.30 Hz in the 200 kV or higher network after a
  single contingency (Title 5-6).
- **CEN 2025 EDAC study** [2, Table 1-1]: stages at 48.9 / 48.7 / 48.5
  / 48.3 Hz with 2 / 3 / 4 / 6 % of the demand, and two stages of
  −0.6 Hz/s supervised at 49.0 and 48.8 Hz with 5 % each (25 % net).
  The study does not publish the per-stage time delays or the RoCoF
  window; it repeats the 200 ms limit of art. 5-12.  The extreme
  contingency schemes use −0.9 / −1.8 / −2.2 Hz/s enabled at 49.5 Hz
  [3, Table 5-16].  These tables are written directly as `edac_array`
  rows (one record per stage and demand, `rocof_hz_s` with a
  supervision `f_hz`).
- **Bolivia** [4]: normal band 49.75–50.25 Hz, maximum deviation
  900 mHz, exceptional range 47.5–52 Hz.  There is no public table of
  the CNDC EDAC stages.
- **NERC PRC-006-5** [5]: design for imbalances of up to 25 %;
  under-frequency performance curve of 58.0 Hz up to 2 s and 59.3 Hz
  after 60 s.
- **RoCoF window** [6]: ENTSO-E recommends 180–240 ms for protection
  and 500–1000 ms for area assessment; the NC RfG/DCC uses 500 ms.
  That is why the default value of `--rocof-window` in the metrics is
  0.5 s, while the relays' meter uses T_r = 0.2 s.

## 8. IEEE 39-bus study (`cases/ieee39_ufls`)

Network and machines from `cases/pf2gtopt_ieee39` (GENCLS, H and X'd
from Athay et al. 1979 as given by Pai 1989; G 01 is the equivalent of
the rest of the system, H = 500 s on 100 MVA).  Each unit has a TGOV1
(5 % droop on its rated power) **without spinning reserve** (`vmax` =
dispatch), the 0 % reserve case of Li et al. [7].  Conventional
stage-based scheme of [7, Sec. V-A, Table I] on the 19 loads: 59.5 /
59.3 / 59.1 / 58.9 Hz, 7 % of the load each, time delay 0.3 s, and the
slow stage 5 (2.5 % at 59.5 Hz after 10 s).  Event: trip of G 09 (bus
38, 830 MW, the "generator 38" of [7]).  `make_case.py` regenerates the
case.

**Reference.**  [7] reports its results only in figures.  The values
below were read from the 830 MW stage-based curve of its Fig. 12 (COI
frequency, no reserve; accepted manuscript, p. 7); neither the figure
nor the digitized curve is distributed here.  Our COI frequency is
Σ H_i Δω_i / Σ H_i without the tripped unit.

**Inertia variant.**  The initial slope of their curve is −0.957 Hz/s
(from 1.056 to 1.556 s).  With Athay's H it is −0.32 Hz/s: their model
has Σ H·S ≈ 26 000 MW·s, against 78 270 MW·s here.  The variant
`ieee39_ufls_hli.dyn.json` scales all H by 0.3324 to match that slope.
It is a declared calibration, not a datum.

Resultados (BDF, tolerancias por defecto; errores = gtopt_dyn − [7]).
**Estos valores son de la reposición en el umbral** (`relay_f_dropout_hz:
0`, hoy `--relay-reset-band 0`), no de la banda por defecto (0,02 Hz):

| | [7] Fig. 12 | Athay's H | error | H × 0.3324 | error |
|---|---|---|---|---|---|
| nadir COI | 59,16 Hz | 59,24 Hz | +0,08 Hz | 59,16 Hz | −0,005 Hz |
| instante del nadir | 2,06 s | 13,12 s | +11,1 s | 2,56 s | +0,50 s |
| f a 20 s (fin de la figura) | 60,00 Hz | 59,47 Hz | −0,54 Hz | 59,79 Hz | −0,21 Hz |
| f a 60 s | — | 59,97 Hz | — | 60,01 Hz | — |
| error RMS en [1, 20] s | | | 0,61 Hz | | 0,56 Hz |
| error máximo en [1, 20] s | | | 0,77 Hz | | 0,83 Hz |
| desprendido escalón 1 | no informado | 426,8 MW (19 cargas) | | 426,8 MW | |
| desprendido escalón 2 | no informado | 426,8 MW (19) | | 426,8 MW | |
| desprendido escalón 3 | no informado | — | | 9,7 MW (carga 26) | |
| desprendido escalón 5 | no informado | 152,4 MW (19) | | 152,4 MW | |
| total | no informado | 1006,0 MW | | 1015,8 MW | |

Desde 2026-12-09 la slack del caso base es `G 02` (barra 31), como en
el informe de DIgSILENT (`cases/pf2gtopt_ieee39/README.md`): `G 01`
pasa de 1526,74 a 1000 MW y `G 02` de 0 a 523,35 MW, y el TGOV1 de
cada unidad tiene `vmax` en ese despacho.  Con la slack anterior
(barra 39) la tabla daba: nadir 59,24 Hz a 11,59 s y f(60 s) 60,00 Hz
con H de Athay; 59,17 Hz a 2,53 s, sin escalón 3, con H × 0,3324.

Esos valores (slack anterior) coincidían (±0,002 Hz) con los anteriores
a los cambios de 2026-12-07.  Una versión intermedia daba con H × 0,3324 el nadir a
3,49 s y f(20 s) 60,06 Hz (RMS 0,43 Hz): el escalón 2 de la carga 28
recibió un arranque y, 2e-11 s después, una reposición espuria (el
mismo cruce detectado dos veces tras el reinicio), disparó 0,46 s
tarde y dejó actuar al escalón 3 de la carga 20.  Con la regla de
re-armado de raíces (abajo) ese error desaparece; el mejor ajuste de
aquella versión era un artefacto.  La reposición en el umbral
(`relay_f_dropout_hz` 0, sin banda) es sensible a la
secuencia de eventos: una perturbación de 1e-10 p.u. del punto inicial
mueve el nadir 0,7 mHz.  Con un diferencial de 0,02 Hz no lo mueve
(< 0,1 mHz).

Without EDAC (Athay's H) the frequency keeps falling: 55.5 Hz at 60 s.

Reading:

- With the matched inertia, the nadir matches [7] within the
  digitization resolution (+0.006 Hz), with a 0.47 s delay.
- After the nadir the curves separate.  In [7] the frequency returns to
  60 Hz in about 8 s.  Here it stays flat at 59.18 Hz until stage 5
  operates (11.8 s), and reaches 60 Hz only at 60 s.
- The cause lies in the model, not in the scheme.  Stages 1 and 2 add
  up to 854 MW, more than the 830 MW lost, but the GENCLS machines have
  constant E' (no AVR).  Without AVR the voltages stay low and the
  constant-impedance load (∝ V²) balances with the generation at that
  frequency.  [7] uses GENROU with IEEET1, which restores the voltage,
  and frequency-dependent loads, so their surplus brings the frequency
  to 60 Hz.
- [7] does not give the MW per stage.  Here the four stages either
  operate completely or do not operate: stages 3 and 4 do not operate.
- The remaining error comes from the machine data (GENCLS without AVR
  or IEEEG1 governor) and not from the protection engine: the pickup,
  time delay and trip times are verified separately with a tolerance
  of 1e-9 s (`test_protection_relays.cpp`).
- NERC PRC-006-5 [5] requires ≥ 59.3 Hz at 60 s.  The case complies
  (60.00 Hz).

## 9. Computation times

RelWithDebInfo build (g++-15, `-O2 -g`), one thread, own LU.
Median of 3 runs of `gtopt_dyn`.  The phases are those printed by
`phases [s]` and written by `--report` (object `phases`: `load_s`,
`build_s`, `integrate_s`, `write_s`).  "Integrate" is
`Simulation::run`, which includes switching, the restart after each
event and the output projection.

| Case | Simulated | Unknowns | Steps | Roots | Load | Build + init | Integrate | Write |
|---|---|---|---|---|---|---|---|---|
| Kundur + EDAC (`kundur_edac`) | 20 s | 90 | 1036 | 105 | 0.004 s | 0.001 s | 0.075 s | 0.050 s |
| IEEE 39 + EDAC (`ieee39_ufls`) | 60 s | 204 | 4037 | 655 | 0.009 s | 0.001 s | 0.615 s | 0.415 s |
| IEEE 39 + EDAC, H × 0.3324 | 60 s | 204 | 6026 | 864 | 0.012 s | 0.001 s | 0.661 s | 0.423 s |
| IEEE 39 without EDAC | 60 s | 204 | 1202 | 11 | 0.006 s | 0.001 s | 0.240 s | 0.213 s |

The EDAC adds 4 unknowns per bus meter (19 meters in IEEE 39) and one
root per condition and timer.  With the EDAC there are 3.4 times more
steps: each stage operation restarts the integrator with a small step
(57 operations and 146 pickups).  The "write" is the trajectory CSV and
the three protection tables.

## 10. Limitations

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
- Protecciones de impedancia: la medida es el fasor RMS instantáneo
  V/I (sin filtro ni ventana de Fourier); un salto de Z en un evento
  se ve en el reinicio, no como un cruce continuo.
- El PSB de dos blinders no puede detectar una oscilación cuya
  impedancia queda ya dentro de la región interior en el instante del
  despeje (p. ej. falla en la barra 29 del IEEE 39): lo clasifica como
  falla y la zona dispara.  Es la limitación conocida del método de
  dos blinders, no un error de simulación.
- No hay desbloqueo por falla durante una oscilación (detección de
  falla simétrica en oscilación, IEEE PSRC D6); sí por `t_unblock`.
- Esquemas de protección especial: las condiciones son instantáneas
  sobre el fasor (sin filtro de medición; el retardo del esquema y el
  canal modelan la detección); la diferencia angular se mide entre
  barras de una misma referencia (válida también entre islas, pero el
  ángulo de islas separadas deriva, ver arriba).  El bloqueo de
  reconexión rechaza cierres de la línea completa; no hay aún
  reconectador automático que lo consulte, sólo eventos
  `line_close`.
- La caída del permisivo de teleprotección es instantánea en el
  receptor (solo el envío tiene `channel_time`).
- La acción por defecto abre la línea completa (ambos extremos), no un
  interruptor de un extremo.
- Un salto de Z en un evento que cruza al lado opuesto se cuenta como
  deslizamiento si el lugar ya pasó por la región interior.

## 11. References

1. CNE, *Norma Técnica de Seguridad y Calidad de Servicio*, version
   January 2026, Res. Ex. 45,
   <https://www.cne.cl/wp-content/uploads/2026/02/2026.01.28_NTSyCS_RES45.pdf>.
2. Coordinador Eléctrico Nacional, *Estudio de Esquema de Desconexión
   Automática de Carga — Informe Final*, July 2025,
   <https://www.coordinador.cl/wp-content/uploads/2025/07/Estudio-EDAC-2025_Informe-Final.pdf>.
3. Coordinador Eléctrico Nacional, *Informe de Servicios Complementarios
   2026 (definitivo)*, 23-12-2025,
   <https://www.coordinador.cl/wp-content/uploads/2025/12/2025.12.23-Informe_SSCC_2026-Definitivo.pdf>.
4. AETN, Res. 337/2026, NOp 00 *Condiciones de Desempeño Mínimo*, Table 1,
   <https://www.cndc.bo/wp-content/uploads/marco-legal/normas/AETN_337_2026%20NOp00%20-%20Anexo.pdf>.
5. NERC, *PRC-006-5 Automatic Underfrequency Load Shedding*, Attachment 1,
   <https://www.nerc.com/pa/Stand/Reliability%20Standards/PRC-006-5.pdf>.
6. ENTSO-E RG-CE SPD, *Frequency Measurement Requirements and Usage*,
   Final v7, 29-01-2018, Table 1,
   <https://eepublicdownloads.entsoe.eu/clean-documents/SOC%20documents/Regional_Groups_Continental_Europe/2018/TF_Freq_Meas_v7.pdf>.
7. C. Li et al., "Continuous Under-Frequency Load Shedding Scheme for
   Power System Adaptive Frequency Control", *IEEE Trans. Power
   Systems* 35(2), 2020, doi:10.1109/TPWRS.2019.2943150 (manuscrito
   aceptado: <https://www.osti.gov/servlets/purl/1823370>).
8. Coordinador Eléctrico Nacional, *Estudio para análisis de falla EAF
   089/2025 "Desconexión forzada de la línea 2x500 kV Nueva Maitencillo
   - Nueva Pan de Azúcar"*, emitido 18-03-2025 (falla del 25-02-2025),
   <https://www.coordinador.cl/wp-content/uploads/2025/03/EAF-089-2025.pdf>.
9. IEEE PSRC WG D6, *Power Swing and Out-of-Step Considerations on
   Transmission Lines*, informe del Power System Relaying Committee,
   19-07-2005, <https://pes-psrc.org/kb/report/080.pdf>.
10. IEC 60255-127:2010, *Measuring relays and protection equipment —
    Part 127: Functional requirements for over/under voltage
    protection* (razón de reposición = valor de reposición / valor de
    arranque).
11. Siemens, *SIPROTEC 5 Overcurrent Protection 7SJ82/7SJ85, Manual*,
    C53000-G5040-C017-8, ed. 07.2017: protección de frecuencia
    (diferencial de reposición recomendado 20 mHz), df/dt (diferencial
    de reposición 0,10 Hz/s, rango 0,02–0,99 Hz/s), protección de
    tensión (razón de reposición 105 % en subtensión y 95 % en
    sobretensión cuando el parámetro no está disponible).
12. IEC 60255-181:2019, *Measuring relays and protection equipment —
    Part 181: Functional requirements for frequency protection*, §4.4.2
    (característica de reposición), §5.8 (histéresis y razón de
    reposición, declaradas por el fabricante), §6.2.2 (ensayo).
13. Siemens, *SIPROTEC Compact Voltage and Frequency Protection 7RW80
    V4.6, Manual*, C53000-G1140-C233-4, ed. 07.2018: §2.3.2 «Setting
    Notes», p. 48, y §2.3.3 «Settings», p. 49, dirección 5415A «DO
    differential», 0,02–1,00 Hz, defecto 0,02 Hz; §2.6 (df/dt con
    diferencial fijo de 0,1 Hz/s),
    <https://cache.industry.siemens.com/dl/files/624/109742624/att_959437/v1/7RW80_Manual_A4_V040300_us.pdf>
    (consultado 2026-12-09).
