# Cambiadores de tomas, shunts conmutables y cargas restaurativas

Los controles
discretos de tensión y la restauración de carga que gobiernan la
estabilidad de tensión de largo plazo (decenas de segundos a minutos), y
un modo de simulación para esa escala.  Código:
`include/gtopt_stability/models/discrete_control_dae.hpp`,
`source/models/discrete_control_dae.cpp`, `ExpRecoveryLoadDae` en
`models/load_dae.hpp`.  Pruebas: `test/source/test_ltc_shunts.cpp`.
Casos: `cases/openipsl_ultc`, `cases/stepss_nordic`
(`nordic_<op>.ltc.dyn.json`).

**gtopt no cambia.**  El `tap` de una rama del caso de red (y el
`tap_ratio` del LP de gtopt) sigue siendo fijo: el cambiador es un
dispositivo del lado de estabilidad, en `dyn.json`, que apunta al **uid
de la rama**.  Sin `ltc_array`, `switched_shunt_array` ni
`exp_recovery_load_array` toda simulación da las trayectorias de antes.

## Controlador de banda común

LTC y shunts comparten un controlador (`VoltageBand`): |V| de la barra
controlada contra la banda [v_lo, v_hi], un lado (bajo / dentro / sobre)
y un temporizador.  Cada transición se ubica con funciones raíz, de modo
que el paso ocurre en el instante exacto y el integrador reinicia de
forma consistente tras el salto de admitancia:

| Raíz | Función | Uso |
|---|---|---|
| g0 | \|V\| − v_hi | borde superior |
| g1 | \|V\| − v_lo | borde inferior |
| g2 | t − t_paso | temporizador (−1 si no cuenta) |
| g3 | \|V\| − v_block | bloqueo del LTC (+1 sin él) |

Un salto de |V| sin cruce (una maniobra, un paso) lo detecta
`update_modes` en la reinicialización, con histéresis `k_band_eps`
= 1e-7 p.u.

Temporizadores (`timer`):

- `"reset"` (por omisión; RAMSES LTC2, informe Nordic V6): al salir de
  la banda en t0 se arma el primer retardo τ1 (`delay_first`), paso en
  t0 + τ1; luego τ2 (`delay_next`, por omisión τ1) entre pasos mientras
  siga fuera.  Volver a la banda, o saltar al otro lado, reinicia τ1.
- `"integrate"` (Hiskens; OpenIPSL `Branches.Generic.ULTC`): acumula el
  tiempo fuera de la banda, se detiene dentro de ella (o bloqueado) y
  sólo un paso lo pone a cero.

Un dispositivo en su límite en la dirección pedida no cuenta (OpenIPSL),
ni un LTC con |V| < `v_block`.

## LTC (`ltc_array`)

| Campo | Unidad | Significado |
|---|---|---|
| `line` | uid | rama del caso de red (transformador con `tap`) |
| `bus` | uid | barra controlada; por omisión `bus_b` de la rama |
| `v_set`, `deadband` | p.u. | banda [v_set − deadband, v_set + deadband] |
| `tap_min`, `tap_max`, `tap_step` | p.u. de razón | límites y paso de la razón |
| `delay_first`, `delay_next` | s | τ1 y τ2 |
| `direction` | ±1 | signo de d\|V\|/dt de la barra controlada; por omisión −1 si la barra es `bus_b`, +1 si es `bus_a` (otra barra: obligatorio) |
| `timer` | — | `reset` \| `integrate` |
| `v_block` | p.u. | bloqueo bajo esta tensión (0: nunca) |

La razón está en `bus_a` (convención MATPOWER: V_a/t es la tensión
interna).  Con la barra controlada en `bus_b` subir t baja su tensión: un
paso hacia arriba de |V| es t − `tap_step`.  La razón inicial es el
`tap` de la rama (debe estar en [tap_min, tap_max]: regla
`ltc.initial_tap`).  Cada LTC expone la incógnita algebraica
`<nombre>.tap` (la razón, en la trayectoria) y anota cada paso en el
registro de eventos (`tap_up` / `tap_down`, también en `events.csv` con
`--protection-out`).  La red guarda las razones en su `EventState`:
`Simulation::reset` las restaura.

Evento de consigna: `reference_change` con `line` (la rama del LTC) en
lugar de `generator`, `ref: "vref"`, `mode` `absolute` o `delta`; mueve
la banda entera (V6 §5.1: −0.05 p.u. en t = 100 s).

## Shunts conmutables (`switched_shunt_array`)

| Campo | Unidad | Significado |
|---|---|---|
| `bus` | uid | barra del banco |
| `controlled_bus` | uid | barra medida (por omisión `bus`) |
| `b_step` | MVAr a 1 p.u. | por paso; > 0 condensador (MSC), < 0 reactor (MSR) |
| `steps` | — | pasos del banco |
| `steps_on` | — | pasos en servicio en el flujo de carga: **ya incluidos** en el `b_shunt` de la barra (regla `switched_shunt.steps_on`) |
| `v_low`, `v_high` | p.u. | banda |
| `delay_first`, `delay_next`, `timer` | s, — | como el LTC |

Bajo la banda entra un paso de condensador o sale uno de reactor; sobre
ella, al revés.  Incógnita `<nombre>.steps` (pasos en servicio); eventos
`shunt_in` / `shunt_out`.

## Carga restaurativa (`exp_recovery_load_array`)

Karlsson y Hill (IEEE Trans. Power Syst. 9(1), 1994,
doi:[10.1109/59.317548](https://doi.org/10.1109/59.317548)); PSAT
Exload, OpenIPSL `Loads.PSAT.ExponentialRecovery`:

  x_p' = −x_p/T_p + P_s(V) − P_t(V),   P = x_p/T_p + P_t(V),
  P_s = P0 (V/V0)^α_s,   P_t = P0 (V/V0)^α_t

y lo mismo para Q con `tq`, `beta_s`, `beta_t`.  V0 y P0, Q0 salen del
flujo de carga (x_p = x_q = 0: equilibrio).  Tras un escalón de V la
potencia vuelve con constante T_p desde la transitoria P_t a la
estacionaria P_s: P(t) = P_s − (P_s − P_t)·e^(−t/T_p).  Bajo `vlow`
(0.7 p.u.) la carga pasa a impedancia constante (como `exp_load`).  Una
demanda tiene un solo modelo de carga (regla `unique.load_model`).

## Flujo de carga con tomas en su consigna (`--ltc-load-flow 1`)

Por omisión las tomas son las del caso, fijas: si una tensión
controlada está fuera de su banda, el LTC empieza a contar en t = 0.  Con
`BuildOptions::ltc_load_flow` (CLI `--ltc-load-flow 1`) un lazo externo
discreto mueve un paso por ronda cada LTC fuera de banda (con arranque en
caliente) hasta que ninguno se mueve o queda en su límite
(`ltc_load_flow_case`), y la simulación parte de esas tomas en
equilibrio.  Cada LTC movido deja un aviso ("LTC load flow: '<nombre>'
tap 1.0000 -> 0.9500 (-5 steps), |V| … p.u."); LTC acoplados con bandas
demasiado estrechas que no convergen en 100 rondas son un error.
`rebind` no aplica la opción.

## Modo de largo plazo (`--long-term 1`)

Simulaciones de minutos: `set_long_term` fija el integrador BDF con paso
máximo `k_long_term_h_max` = 1 s (un `--h-max` explícito manda).  Los
eventos discretos (pasos de toma y de shunt, OEL, maniobras) ya están
ubicados por raíces, así que el paso largo entre eventos no los
desplaza.  El modo cuasi-estacionario (QSS: máquinas en equilibrio,
sólo la dinámica lenta) **no** está hecho: requiere tratar la referencia
de frecuencia y el reparto de potencia sin las ecuaciones de oscilación;
queda abierto.

## Coordinación con los limitadores de excitación

Los OEL ([`limitadores-excitacion.md`](limitadores-excitacion.md))
actúan en la misma escala (temporizadores de 10–60 s).  En el Nordic A
de V6 los LTC empiezan a actuar en t ≈ 35 s, la restauración de la
carga de distribución sube las corrientes de campo y los siete OEL actúan
en el orden g12, g14, g7, g11, g6, g15, g16, hasta el colapso en
< 3 min.  Sin LTC (`nordic_a.dyn.json` solo) gtopt reproduce los dos
primeros OEL y no colapsa; con `nordic_a.ltc.dyn.json` agregado entran
los 22 LTC2 de V6 (Table 15: banda 1 ± 0.01 p.u., razón 0.88–1.20 en 33
posiciones, τ1 = 29–31 s, τ2 = 8–12 s, temporizador `reset`).

```bash
gtopt_dyn --case stepss_nordic/nordic_a.net.json \
  --dyn stepss_nordic/nordic_a.dyn.json --dyn stepss_nordic/nordic_a.ltc.dyn.json \
  --t-end 200 --long-term 1 --out nordic_a_ltc.csv --protection-out nordic_a_ltc
```

## Adjuntar LTC y shunts a un caso existente

Los datos van en un archivo lateral, sin tocar el caso:
`<caso>.ltc.dyn.json` con `ltc_array` / `switched_shunt_array` que
apuntan a los uid de rama y de barra del caso de red, y se suma con un
segundo `--dyn` (fusión por uid, [`case-files`](dyn-json.md)).  El uid
de rama es el del transformador en el caso de estabilidad (el mismo
del planning de gtopt); la barra controlada es la
de baja tensión del transformador (por omisión `bus_b`; si en el caso es
`bus_a`, dar `bus`, y `direction` sale sola).  Los bancos ya conectados
en el caso base van en `steps_on` y siguen en el `b_shunt` de la
barra.  `validate_case` revisa referencias, límites, la toma inicial y
el riesgo de oscilación (`ltc.hunting`: banda más estrecha que medio
paso).

## Validación

| Caso | Referencia | Estado |
|---|---|---|
| Red de 3 barras (`test_ltc_shunts.cpp`) | flujo de carga independiente (scipy): instantes de paso exactos, \|V\| a 2e-4 p.u. | prueba unitaria |
| `cases/openipsl_ultc` | OpenIPSL `Tests.Branches.Generic.ULTC` en OpenModelica; gemelo scipy (`reference/ultc_twin.py`): 5 pasos arriba a 40–120 s, 5 abajo a 220–300 s | gemelo en la prueba; sin resultados de OpenModelica publicados |
| `cases/stepss_nordic` + `nordic_<op>.ltc.dyn.json` | informe V6: tomas desde ~35 s, orden de los OEL, colapso < 3 min (A); margen 350 MW (`nordic_b_plus_350` estable, `nordic_b_plus_375` inestable a ~800 s) | primera toma 31.95 s; los siete OEL en el orden de V6 (g12 24 s … g16 127 s); colapso de A ≈ 305 s (\|V1041\| < 0.7 p.u. a 229 s), más tarde que V6; B+350 estable y B+375 **estable** (V6: inestable): margen de gtopt > 375 MW.  Detalle en el README del caso |
