# Fallas desbalanceadas y apertura monopolar (RMS de secuencia positiva)

El motor
RMS sigue resolviendo sólo la red de **secuencia positiva**; una falla
desbalanceada y un polo abierto entran en ella como impedancias
equivalentes calculadas con las redes de **secuencia negativa y cero**
del cálculo de cortocircuito ([`short-circuit.md`](short-circuit.md),
IEC 60909).  Es la técnica de PSS/E (`dist_scmu_fault`,
`dist_spcb_fault`) y de la simulación RMS de PowerFactory.

Código: `Simulation::apply_unbalanced_event` y `Simulation::Unbalanced`
(`source/simulation.cpp`), `split_branch_blocks`
(`source/models/network_dae.cpp`),
`ShortCircuitModel::open_pole_impedance` y `build_sequence_networks`
con cargas (`source/short_circuit.cpp`).  Pruebas:
`test/source/test_unbalanced_faults.cpp`.  Casos:
[`cases/anderson_ieee9_unbalanced`](../cases/anderson_ieee9_unbalanced/README.md),
[`cases/kundur_unbalanced`](../cases/kundur_unbalanced/README.md).

## Uso

```bash
gtopt_dyn --case NET.json --dyn NET.dyn.json --sc NET.sc.json [--sc-loads on|off]
```

`--sc` (repetible) es el side-car de secuencias de
[`short-circuit.md`](short-circuit.md) (`sc_line_array` con r0/x0,
`sc_transformer_array` con el grupo de conexión, `sc_machine_array` con
X2, X0 y puesta a tierra).  Sin `--sc` valen los defaults del cálculo de
cortocircuito (línea Z0 = 3·Z1, máquinas con X''d del registro dinámico,
X2 = X''d, sin tierra), con una advertencia por cada uno.  En C++:
`BuildOptions::unbalanced` (`sequence_data`, `loads_in_negative_sequence`,
`enabled`).  Las redes de secuencia se arman sólo si algún evento las
necesita (o con `enabled`, para eventos extra de una contingencia).

### Eventos

| evento | campos | efecto |
|---|---|---|
| `bus_fault` + `fault_type` | `bus`, `fault_type` (`3ph`, `1ph`, `2ph`, `2phg`; también `LG`, `SLG`, `LL`, `LLG`), `r`, `x` = impedancia de falla Z_F [p.u.] (por omisión 0) | shunt 1/Z_Δ en la barra; `clear_fault` con `bus` lo quita |
| `line_fault` | `line`, `fraction` = punto desde `bus_a` (0,5), `fault_type` (3ph por omisión), `r`, `x` | la rama se parte en el punto mientras dura la falla |
| `clear_fault` + `line` | `line` | despeja la falla de la línea |
| `pole_open` | `line` | un polo abierto en ambos extremos: impedancia serie del polo abierto |
| `pole_close` | `line` | reconexión monopolar (contra la falla si no se despejó) |
| `line_trip` / `line_close` | `line` | apertura / reconexión tripolar (ya existían) |

`bus_fault` sin `fault_type` sigue siendo el evento clásico (shunt
`g + jb` o `1/(r + jx)`, franca 1e6 p.u.), sin cambios.  Con
`fault_type` los campos `g`, `b` son un error (`event.admittance`): la
impedancia de falla va en `r + jx`, y `r = x = 0` es una falla franca.

Ejemplo (severidad 2 de la NTSyCS: falla monofásica, apertura de la fase
y reconexión monofásica exitosa):

```json
{"event_array": [
  {"uid": 1, "name": "1FT", "time": 1.0, "type": "line_fault", "line": 3,
   "fraction": 0.05, "fault_type": "1ph"},
  {"uid": 2, "name": "abre", "time": 1.1, "type": "pole_open", "line": 3},
  {"uid": 3, "name": "extingue", "time": 1.1, "type": "clear_fault", "line": 3},
  {"uid": 4, "name": "reconecta", "time": 1.9, "type": "pole_close", "line": 3}
]}
```

Reconexión contra falla: se omite el `clear_fault` del tiempo muerto; al
`pole_close` la falla vuelve, y un `line_trip` + `clear_fault` posterior
es el disparo definitivo.  Igual con la reconexión tripolar: una falla no
despejada de una línea abierta (`line_trip`) reaparece con `line_close`.

## Método

### Falla desbalanceada

Con Z₂ y Z₀ las impedancias de Thévenin de las redes negativa y cero en
el punto de falla y Z_F la impedancia de falla, la red de secuencia
positiva ve entre el punto y tierra el shunt (conexión clásica de las
redes de secuencia; Anderson, *Analysis of Faulted Power Systems*,
cap. 3; Kundur §13; `fault_shunt_impedance`):

| falla | Z_Δ |
|---|---|
| 3ph (trifásica) | Z_F |
| 2ph (bifásica aislada, 2F) | Z₂ + Z_F |
| 1ph (monofásica a tierra, 1F-T) | Z₂ + Z₀ + 3·Z_F |
| 2phg (bifásica a tierra, 2F-T) | Z₂ ∥ (Z₀ + 3·Z_F) |

Sin camino de secuencia cero en el punto, Z₀ = ∞: una 1F-T no produce
falla y una 2F-T es una 2F.  Un punto sin fuente no produce falla
(advertencia).

**Redes de secuencia.**  Son las de `build_sequence_networks` (las del
cálculo IEC 60909 con c = 1, sin factores de corrección ni fuentes IBR),
factorizadas con el LU propio de gtopt; se construyen al primer evento
que las necesita y se reconstruyen si cambió el estado de alguna rama
(un disparo anterior).  Para el RMS la red **negativa** es la red pasiva
de secuencia positiva: además de las máquinas con su X2 lleva las cargas
y los shunts de barra con su admitancia del flujo de carga
(y = S*/|V|²) y la carga capacitiva b/2 de las líneas energizadas
(`ScOptions::y2_shunt_by_bus`; `--sc-loads off` vuelve a la red IEC, sin
ellas).  La red **cero** es la de IEC: líneas con Z0, transformadores
según grupo de conexión y puesta a tierra, máquinas de estrella a tierra;
las cargas no tienen camino a tierra.  Los convertidores (`full_converter`)
no inyectan secuencia negativa (bloqueados), como el default de PSS/E y
PowerFactory para IBR sin control de secuencia negativa.

**Falla a lo largo de la línea.**  Z₂ y Z₀ del punto α salen de
`sequence_impedance_on_line` (sin nodo nuevo:
Z_pp = (1−α)²Z_aa + α²Z_bb + 2α(1−α)Z_ab + α(1−α)z).  En la red DAE la
rama se parte en α mientras dura la falla, también sin nodo: con
z_a = α·z, z_b = (1−α)·z y el shunt y_p = 1/Z_Δ en el punto, la
reducción de Kron del punto da el cuadripolo

```
D    = z_a + z_b + z_a·z_b·y_p
Y'ff = (1 + z_b·y_p)/D,  Y'ft = Y'tf = −1/D,  Y'tt = (1 + z_a·y_p)/D
```

en el lado serie del tap, al que se suman la carga b/2 en cada extremo y
el tap/desfase t (Y_ff = (Y'ff + jb/2)/|t|², Y_ft = Y'ft/t*,
Y_tf = Y'ft/t).  Con y_p = 0 son exactamente los bloques π de la rama.
El patrón del jacobiano no cambia (la rama siempre estampa sus cuatro
bloques), así que el análisis simbólico del LU se reutiliza.  La carga
capacitiva queda en los extremos (no se reparte en el punto), la misma
aproximación del cálculo de cortocircuito.  Las protecciones que leen la
rama (`branch_end`) ven la corriente correcta en cada extremo.

### Polo abierto

Un polo abierto en ambos extremos de la línea (ecuaciones de conductor
abierto: I_a = 0, ΔV_b = ΔV_c = 0) equivale en la red positiva a una
impedancia serie en la línea (Anderson, cap. 5, "open conductors"):

```
un polo:   Z_open = Z₂'·Z₀'/(Z₂' + Z₀')
dos polos: Z_open = Z₂' + Z₀'
```

con Zₖ' la impedancia de la secuencia k vista a través de la abertura:
la propia z_k de la línea más el resto de la red entre sus extremos.  Con
Z_th,k = Z_aa + Z_bb − 2·Z_ab de la red con la línea, el resto es
z·Z_th/(z − Z_th) (la línea en paralelo con el resto da Z_th), y

```
Zₖ' = z_k² / (z_k − Z_th,k)
```

Si la línea es el único camino entre sus extremos Zₖ' = ∞; sin camino
de secuencia cero en la línea Z₀' = ∞ (un polo: Z_open = Z₂').  En la red
DAE la rama queda con z + Z_open en serie (`split_branch_blocks` con
`z_extra`), la carga en los extremos.  `pole_close` devuelve la rama a
su π.  Una falla de la línea se supone en el polo abierto: mientras el
polo está abierto la falla queda aislada; si no se despejó, reaparece
al reconectar.  El evento de dos polos abiertos no está expuesto
(`open_pole_impedance(line, 2)` sí).

### Lo que no se modela

- El par de frenado de secuencia negativa de las máquinas (I₂²·R₂) ni
  sus corrientes de secuencia negativa en la salida: el par eléctrico es
  el de secuencia positiva (como PSS/E por omisión).
- Corrientes y tensiones por fase en la salida (V₂ = −Z₂·I₂,
  V₀ = −Z₀·I₀ se pueden derivar de I₁ y Z_Δ en post-proceso).
- El arco secundario durante el tiempo muerto y la lógica automática de
  un reconectador (los instantes se dan en los eventos).
- Acoplamiento mutuo de secuencia cero entre circuitos paralelos.

## Validación

| nivel | prueba | referencia | resultado |
|---|---|---|---|
| 1 | `split_branch_blocks` vs la red partida explícita (3 nodos, tap 0,97, desfase, y_p de 0 a 1e6, z_extra) | complemento de Schur denso (extremo fusionado si un tramo es nulo) | igualdad a 1e-10 relativo |
| 1 | `open_pole_impedance` (1 y 2 polos) en un sistema de dos fuentes con dos circuitos | fórmula a mano | 1e-9 p.u. |
| 1 | la red positiva con z + Z_open vs la solución por fases (abc, 6 nodos) con la fase a abierta | componentes simétricas | V₁ igual a 1e-10 p.u. |
| 2 | `line_fault` en α = 0,3 vs `bus_fault` en un nodo explícito (3ph, 1ph, 2phg) | el mismo motor con la red partida | Δδ < 1e-5 rad |
| 2 | `pole_open` + `pole_close` devuelve la rama a su π; polo abierto menos severo que el disparo tripolar | — | — |
| 3 | IEEE 9 A&F: Z₂/Z₀ de la red IEC | pandapower 3.5.4 (IEC 60909, caso mínimo, c = 1) | 0,0000 % en las barras 4–9 |
| 3 | IEEE 9 A&F: 1F-T, 2F-T, 2F en B7 despejadas a 1,083 s abriendo 5-7 | Z-bus denso + Kron + RK4 independiente | Δδ ≤ 4,7e-5 rad (umbral 5e-3 rad); CCT igual al RK4 (161,9 / 233,6 ms; 2F y 1F-T > 1,5 s) |
| 3 | IEEE 9 A&F: CCT por tipo de falla | ídem (bisección) | ±1 % (prueba `heavy`) |
| 3 | Kundur 2 áreas: 1F-T con reconexión monopolar, tripolar y contra falla | estabilidad y excursión máx. de δ13 | 0,245 (monopolar) < 0,510 (tripolar) rad; contra falla 0,380 rad y equilibrio nuevo; CCT 214,8 / 344,7 / 449,2 / 989,3 ms (3ph / 2F-T / 2F / 1F-T) |

Números de referencia (IEEE 9, B7, p.u. en 100 MVA): Z₂ = 0,013958 +
j0,091777 (con cargas y carga de líneas; IEC sin ellas: 0,003833 +
j0,092775, igual a pandapower), Z₀ = 0,001048 + j0,052775.  CCT del
integrador de referencia: ver el README del caso.

No hay en la literatura abierta trayectorias publicadas de fallas
desbalanceadas sobre el IEEE 9 de Anderson-Fouad (el ejemplo del libro
es la trifásica en B7; los datos del caso no traen X₂ ni X₀ de las
máquinas ni el grupo de conexión de los transformadores): la
referencia es un integrador independiente con los mismos supuestos de
secuencia, escritos en el side-car.  OpenIPSL no tiene fallas
desbalanceadas ni apertura monopolar (su `PwFault` es un shunt trifásico;
el paquete `ThreePhase` es de redes de distribución estáticas), ANDES
tampoco (`Fault` es un shunt): no hay caso `openipsl_*` posible más allá
de un `PwFault` con R + jX = Z_Δ, que sólo repetiría la validación del
shunt en barra ya cubierta por los casos OpenIPSL existentes.
