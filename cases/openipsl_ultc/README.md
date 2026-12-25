# Cambiador de tomas bajo carga (ULTC) y carga restaurativa vs OpenIPSL (openipsl-unverified)

El caso de prueba `OpenIPSL.Tests.Branches.Generic.ULTC` de OpenIPSL
(<https://github.com/OpenIPSL/OpenIPSL>, BSD-3-Clause, checkout 46b137b):
un cambiador de tomas discreto con el modelo de Hiskens
(`Electrical.Branches.Generic.ULTC`, documentación de M. A. A. Murad en
`OpenIPSL/Resources/docs/ULTC/ultc.pdf`) alimenta una carga de
recuperación exponencial (`Electrical.Loads.PSAT.ExponentialRecovery`,
Karlsson y Hill, *IEEE Trans. Power Syst.* 9(1), 1994,
doi:[10.1109/59.317548](https://doi.org/10.1109/59.317548)).  OpenIPSL no
marca ninguno de los dos modelos como `VerifiedModel`; por eso la entrada
`exp_recovery_load` del registro lleva la etiqueta `openipsl-unverified`.

Es el caso de referencia de los cambiadores de tomas
(`docs/ltc-shunts.md`).

## El caso

- Red (`openipsl_ultc.json`, 50 Hz, S_b = 100 MVA): barra infinita B1 a
  1.05 p.u.; Line12_a (X = 0.65 p.u.) y Line12_b (X = 0.40625 p.u.) en
  paralelo hasta B2; el ULTC de B2 a B3; Line34 (X = 0.8 p.u.); la carga
  en B4, 40 MW, Q = 0.
- Dinámica (`ultc.dyn.json`): la barra infinita como GENCLS con h = 0;
  el ULTC como `ltc_array` sobre la rama 3; la carga como
  `exp_recovery_load_array` (Tp = Tq = 5 s, α_s = β_s = 0,
  α_t = β_t = 2); Line12_b se abre en t = 20 s y se cierra en
  t = 200 s.  Horizonte: 350 s.
- Correspondencia del ULTC: OpenIPSL impone V3 = m·V2 (ideal).  La rama
  de gtopt tiene la razón en `bus_a` (V_a/t es la tensión interna), por
  eso `bus_a` = B3, `bus_b` = B2 y `tap` = m: V2 = V3/m.  Una rama
  necesita impedancia serie: x = 1e-4 p.u., que desplaza |V| en ~1e-4
  p.u. (`reference/ultc_twin.py --xt 1e-4`).  La barra controlada B3 es
  `bus_a`: subir la razón sube |V3| (`direction` +1, el valor por omisión
  para `bus_a`).
- Datos del ULTC: m0 = 1.0375, Ttap = 20 s, banda [1.04, 1.06] p.u.
  (`v_set` 1.05, `deadband` 0.01), m en [0.9, 1.1], paso 0.0125.  El
  temporizador de Hiskens integra el tiempo fuera de la banda, se detiene
  dentro de ella y sólo se reinicia con un paso: `timer: "integrate"`.
  En su límite el cambiador no cuenta.
- Única modificación al caso de OpenIPSL (`reference/ULTC_ss.mo`): la carga
  usa `v_0` = 1.0023575 p.u., su tensión del flujo de carga, en lugar del
  valor por omisión 1 p.u.  Con `xp(start = 0)` y v_0 = 1 el caso
  publicado no parte en equilibrio (P parte en 0.4019 p.u. y se recupera
  a 0.4 p.u. con Tp = 5 s); gtopt-dynamics inicializa siempre en el
  equilibrio del flujo de carga.  `run_openmodelica.mos` corre ambas
  versiones.

## Reproducir

```bash
python make_cases.py                     # las entradas de gtopt
OPENIPSL=<checkout> WORK=<scratch> reference/run_openmodelica.sh
gtopt_dyn --case openipsl_ultc.json --dyn ultc.dyn.json --t-end 350 \
  --long-term 1 --out-signals B3.vm,B4.vm,ultc.tap,load.xp --out gtopt.csv
python reference/compare.py reference/openipsl_ULTC_ss.csv gtopt.csv
python reference/ultc_twin.py            # gemelo independiente (scipy)
```

`run_openmodelica.sh` usa OpenModelica 1.27.1 (imagen docker
`openmodelica/openmodelica:v1.27.1-minimal`) con la MSL 4
(`install_msl.mos`), tolerancia 1e-8, salida cada 10 ms.

## Resultados

### Gemelo independiente (`reference/ultc_twin.py`)

Las mismas ecuaciones en scipy (solve_ivp con eventos), sin gtopt ni
OpenModelica: sirve para anticipar la referencia y medir el efecto de la
reactancia del transformador.  Flujo de carga: |V2| = 1.013946,
|V3| = 1.051969, |V4| = 1.002358 p.u.

| Paso | t [s] | m |
|---|---|---|
| 1 | 40.000 | 1.0500 |
| 2 | 60.000 | 1.0625 |
| 3 | 80.000 | 1.0750 |
| 4 | 100.000 | 1.0875 |
| 5 | 120.000 | 1.1000 (límite) |
| 6 | 220.000 | 1.0875 |
| 7 | 240.000 | 1.0750 |
| 8 | 260.000 | 1.0625 |
| 9 | 280.000 | 1.0500 |
| 10 | 300.000 | 1.0375 |

| t [s] | \|V3\| [p.u.] | \|V4\| [p.u.] | P [p.u.] | m |
|---|---|---|---|---|
| 19 | 1.051969 | 1.002358 | 0.400000 | 1.0375 |
| 60 (antes del paso) | 0.914731 | 0.831092 | 0.396976 | 1.0500 |
| 120 (antes del paso) | 0.969881 | 0.901671 | 0.402702 | 1.0875 |
| 199 | 0.994796 | 0.933909 | 0.400046 | 1.1000 |
| 260 (antes del paso) | 1.093204 | 1.049984 | 0.399451 | 1.0750 |
| 349 | 1.051972 | 1.002363 | 0.399989 | 1.0375 |

Lectura: tras la apertura (20 s) |V3| cae a ~0.91 p.u.; la potencia
máxima transferible con m = 1.0375 es ~0.396 p.u. < 0.4 p.u., así que sin
el ULTC la carga, al recuperarse, llevaría la red a su nariz.  El ULTC
sube un paso cada 20 s hasta su límite 1.1 (120 s) y |V3| queda bajo la
banda (0.995 p.u. a 199 s).  Al recerrar (200 s) |V3| salta sobre la banda
y el ULTC baja cinco pasos hasta volver a m0 (300 s).  Con x = 1e-4 p.u.
(la representación de gtopt) los instantes no cambian y |V| baja
≤ 1.4e-4 p.u.

### gtopt vs OpenIPSL

Los resultados no están publicados aquí: la comparación la hace
`reference/compare.py` sobre una corrida de OpenModelica
(`reference/run_openmodelica.sh`) y una de gtopt_dyn (máximo de
|gtopt − OpenIPSL| en |V3|, |V4| [p.u.], m y P [p.u.], fuera de ±0.05 s de
cada paso y maniobra).

## Defecto de OpenIPSL encontrado (borrador de issue, no publicado)

*"Generic.ULTC: the lower tap limit test lets m go one step below m_min"*.
En `Electrical/Branches/Generic/ULTC.mo`:

```modelica
y6 - m + m_max - m_step / 2 = 0;   // y6 = m - m_max + m_step/2
y4 - m + m_min - m_step / 2 = 0;   // y4 = m - m_min + m_step/2
...
if y6 < 0 and vm < vlow then y7 = 1;      // m < m_max - step/2: can go up
elseif y4 > 0 and vm > vhigh then y7 = 1; // m > m_min - step/2 (!)
```

El límite superior bloquea correctamente (en m = m_max, y6 = m_step/2 > 0).
El inferior no es su simétrico: en m = m_min, y4 = m_step/2 > 0, de modo
que con |V| sobre la banda el temporizador sigue contando y el siguiente
paso deja m = m_min − m_step (0.8875 con los datos del ejemplo).  La
corrección simétrica es `y4 = m - m_min - m_step / 2` (puede bajar si
m > m_min + step/2).  El caso de prueba no lo ejercita (m nunca baja de
m0).  gtopt-dynamics no reproduce el defecto: un paso que sale de
[tap_min, tap_max] no se arma.

## Licence of the data

The data derived from OpenIPSL (<https://github.com/OpenIPSL/OpenIPSL>),
BSD-3-Clause, Copyright (c) 2016-2026 Luigi Vanfretti, ALSETLab
(formerly SmarTS Lab) and contributors, stay under that licence:
[`LICENSE-OpenIPSL`](LICENSE-OpenIPSL).
