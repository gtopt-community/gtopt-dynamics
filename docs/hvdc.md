# Enlace VSC-HVDC (`vsc_hvdc_array`)

Modelo RMS promediado de un enlace VSC-HVDC de dos terminales
(`source/models/hvdc_dae.cpp`, `VscHvdcDae`), pensado para estudios de
estabilidad transitoria del SEN con el enlace Kimal–Lo Aguirre (±600 kV,
3000 MW, ~1350 km).  Un solo dispositivo DAE lleva las dos estaciones
conversoras y el circuito DC (están acopladas por la tensión DC); su
Jacobiano es exacto (números duales de modo directo, la misma plantilla
que el residuo).

## Fuentes

- **RTE / Dynawo `HvdcVsc`** (MPL-2.0,
  <https://github.com/dynawo/dynawo>, `Dynawo/Electrical/HVDC/HvdcVsc`):
  la estructura de control (PLL, control de P con rampa y PI, control de
  tensión DC con compensación de caída en la línea, control de tensión AC
  con estatismo λ, límites de Q por diagrama P-Q y U-Q, corriente
  reactiva de falla, cálculo de límites con las prioridades de RTE,
  controlador ΔP de banda de tensión DC, línea DC con capacitores en los
  extremos).  RTE lo validó contra Eurostag (`nrt/data/HVDC`); es la
  referencia de la prueba de literatura (`cases/dynawo_hvdc_vsc`).
- **CIGRE TB 604** (WG B4.57, *Guide for the Development of Models for
  HVDC Converters in a HVDC Grid*, 2014): modelo promediado (nivel RMS),
  lazo interno de corriente de primer orden, lazos externos P / Vdc / Q /
  Vac, limitación de corriente con prioridad d o q, circuito DC π / RL.
- **WECC generic VSC-HVDC** y **PSS/E VSCDCT** (lazos de P o Vdc en un
  extremo y Q o Vac en cada uno, límites de corriente del convertidor):
  la elección de modos y la prioridad de corriente configurable.
- ANDES (GPL) solo tiene un VSC estático (`VSCShunt`), sin dinámica: no
  sirve de referencia y no se enlaza.

## Convenciones

Cada extremo k ∈ {a, b} es un generador del flujo de carga
(`generator_a`, `generator_b`).  Convención generador, base del
convertidor `sbase` (por omisión la del sistema):
I = (sn/sb)(id − j iq) e^{jθ}, S = U(id + j iq); iq > 0 es capacitivo.
El extremo `p_end` controla P; el otro, la tensión DC.  Variables
`<nombre>.a.*` / `<nombre>.b.*`: `theta`, `xi` (PLL), `id`, `iq`, `p`,
`q`, `um`, `qm` (medidas), `us`, `qs` (rampas de referencia), `xu`
(integrador AC), `xq` (atraso Q → iq), `udc`; y `pm`, `ps`, `xp`, `xdp`,
`xv`, `il`, `pod_w`, `pod_l` del enlace.

## Ecuaciones

**PLL** (`kp_pll` > 0): vq = Vi cos θ − Vr sin θ, θ' = ω_b(kp vq + ξ),
ξ' = ki vq; sin PLL, alineación ideal con la tensión del borne.

**Lazo interno**: `t_id` id' = id_ref − id, `t_iq` iq' = iq_ref − iq
(T = 0: algebraico).

**Límites de corriente** (`priority`): `d` — ip_max = `ipmax`,
iq_max = √(In² − id²); `q` — iq_max = In, ip_max = min(`ipmax`,
√(In² − iq²)); `rte` — las reglas de Dynawo `LimitsCalculation`: sin
falla, ip_max = `ipmax` e iq_max = √(In² − id²); con corriente
reactiva de falla en un extremo, iq_max = In y ip_max = √(In² −
max(iq_a², iq_b²)) en el extremo de P.

**Extremo de P**: Pm' = (P − Pm)/`t_mp`; Pref con rampa `dpref_max`
(filtro de pendiente acotada, `t_slew`); P_ord = clip(Pref, `pmin`,
`pmax`) − `k_f`·dz(Δf, `f_db`) + POD + ΔP; id_ref = PI(`kp_p`, `ki_p`)
de (P_ord − Pm) acotado a ±ip_max con antiwindup por retrocálculo
(Dynawo `PIAntiWindup`).  POD: `k_pod`(Δf_a − Δf_b) por un lavado
`tw_pod` y un adelanto-atraso `t1_pod`/`t2_pod`, acotado a ±`pod_max`;
Δf de los medidores de frecuencia de barra (`tf_meter`).  ΔP
(`kp_dp` > 0): PI de la salida de la tensión DC del extremo de P de la
banda [`udc_min`, `udc_max`]; con `priority` = `rte`, activo solo
cuando el extremo de Vdc tiene ip_max < In − `ip_deadband` (como
Dynawo); con `d` / `q`, solo mientras la tensión AC del extremo de Vdc
está bajo la banda de iq_mod (`k_iqmod` ≠ 0), porque su ip_max no
cambia con la falla.

**Extremo de Vdc**: Vdc_ref' = clip(Vdc_ref + clip(`r_comp`·(−id)·U/
Vdc_ref, −`comp_max`, 0), `vdcref_min`, `vdcref_max`) (compensación de
la caída de la línea: con `r_comp` = `r_dc` regula la tensión del
otro extremo); id_ref = −PI(`kp_dc`, `ki_dc`) de (Vdc_ref' − Udc).

**Canal reactivo** (cada extremo, `mode_a`/`mode_b`): modo `v`:
Q_ord = PI(`kp_ac`, `ki_ac`) de (Uref − Um − λ Qm), Uref con rampa
`duref_max`; modo `q`: Q_ord = Qref con rampa `dqref_max`.  Límites
clip(Q_ord, `qmin`, `qmax`) y del diagrama U-Q (`qmax`·rampa de 0 a 1
bajo `u_qmax` + `du_q`; `qmin`·rampa sobre `u_qmin`); `t_q` xq' =
Q_lim/clip(Um, 0.1, 2) − xq; iq_ref = clip(xq + iq_mod, ±iq_max).
Corriente de falla: iq_mod = `k_iqmod`·In·(clip(Um, `u_iqmod_low`,
`u_iqmod_high`) − Um); mientras eleva la tensión el integrador AC se
congela.

**Circuito DC** (p.u. de la base del convertidor y la tensión DC
nominal): `c_dc_a` Ua' = −il − Pa/Ua, `c_dc_b` Ub' = il − Pb/Ub,
acotadas a ±`dc_imbalance_max` (Dynawo); `l_dc` il' = Ua − Ub −
`r_dc`·il (`l_dc` = 0: il = (Ua − Ub)/`r_dc`).  C en segundos (C·Z_base),
L en segundos (L/Z_base).

## Inicialización

Desde el flujo de carga: id = P/U, iq = Q/U, θ = arg V en cada
extremo; Udc del extremo de Vdc = Vdc_ref con su compensación; il del
balance de ese extremo; Udc del extremo de P por el balance DC.  Si
`r_dc` falta se deduce de las pérdidas del flujo de carga
(Pa + Pb = −r il²); si está dado y no coincide con ellas, la
construcción falla con las cifras en MW.  Integradores: xp = id_P, xv
= −id_Vdc, xq = iq − iq_mod, xu = Q_lim, Uref = U0 + λ Q0, Qref = Q0.
Un punto sobre un límite de corriente, de Q o de P es un error.

## Eventos y referencias

- `hvdc_block` (`generator` = cualquiera de los dos extremos,
  `fraction`): 1 (por omisión) bloquea el bipolo (corrientes a 0,
  integradores congelados; los capacitores DC siguen descargándose por
  la línea), 0.5 un polo (In e `ipmax` × 0.5), 0 desbloquea.
- `reference_change` con `generator` = un extremo: `pref`, `vdc_ref`,
  `vref_a`, `vref_b`, `qref_a`, `qref_b` [p.u. de la base del
  convertidor].

## Validación

`test/source/test_hvdc.cpp`: punto de equilibrio en el flujo de carga,
Jacobiano contra diferencias finitas en cuatro configuraciones y dentro
de los límites, neutralidad de la rotación común, escalones de Pref y
de Vdc_ref (equilibrio final contra el balance DC analítico), falla AC
en el inversor (|i| ≤ In con las tres prioridades y recuperación),
bloqueo del bipolo contra la respuesta RLC analítica, bloqueo parcial,
y el caso de Dynawo `cases/dynawo_hvdc_vsc` (errores de P, Q, id, iq,
Udc por ventana entre eventos: ver su README).

Diferencias conocidas con Dynawo: el bloqueo por subtensión
(`UBlockUnderVPu`, apagado en el caso de prueba) y la rampa de
recuperación tras un bloqueo (`SlopeRPFault`) no se modelan.

# Enlace LCC-HVDC (`lcc_hvdc_array`)

Modelo cuasi-estacionario de un enlace LCC (tiristores) de dos
terminales (`source/models/lcc_hvdc_dae.cpp`, `LccHvdcDae`), con la
estructura de PSS/E CDC4T / CDC6T y las ecuaciones de Kundur, *Power
System Stability and Control* (1994), cap. 10.  El enlace Kimal–Lo
Aguirre es LCC (CIGRE Electra 322, 2022).

## Ecuaciones (p.u. de la potencia `sbase` y de la tensión DC nominal)

- Convertidores: V_dr = `vd0_r` U_r cos α − `dx_r` I_d, V_di = `vd0_i`
  U_i cos γ − `dx_i` I_d (`vd0` = 3√2/π · N · E_LL / V_d,base con el tap
  de operación, `dx` = (3/π) X_c / Z_base).
- Línea DC: `l_dc` I_d' = V_dr − V_di − `r_dc` I_d.
- Lado AC: P = V_d I_d; |S| = `vd0` U I_d (cos φ ≈ V_d/(`vd0` U)); el
  convertidor absorbe Q = √(S² − P²); filtros `b_filter` U² (sin dar: los
  que cierran la Q del flujo de carga).
- Rectificador: control de corriente, cos α = PI(`kp_r`, `ki_r`) de
  (I_o − I_dm) en [cos `alpha_max`, cos `alpha_min`].
- Inversor: ángulo de extinción `gamma_min`; toma el control de
  corriente con el margen `margin` cuando el rectificador llega a
  `alpha_min`: cos γ = cos `gamma_min` − PI(`kp_i`, `ki_i`) de (I_o −
  `margin` − I_dm), el PI en [0, cos `gamma_min` − cos `gamma_max`].
- Antienrollamiento de ambos PI por retrocálculo, x' = `ki` e + (`ki`/`kp`)
  (y − y_sin_límite): en un límite el integrador sigue al valor del
  límite y el PI lo deja apenas el error cambia de signo.
- Orden: I_o = min(P_ref/V_dm, VDCOL(V_dm)) (`mode` = `power`) o P_ref
  (`current`); VDCOL lineal entre (`vdcol_v_low`, `vdcol_i_low`) y
  (`vdcol_v_high`, `i_max`).
- Falla de conmutación (evento simplificado): U_i < `u_cf` inicia una
  falla de al menos `t_cf`: V_di = 0 y el inversor no entrega P (toda su
  corriente es reactiva) hasta que U_i vuelve sobre `u_cf`.
- `hvdc_block`: fraction 1 lleva I_d a 0 (10 ms); 0.5 escala la orden de
  corriente (un polo).  Los filtros de los polos bloqueados salen con
  ellos (b escalado por 1 − fraction).
- Válvulas: I_d no se invierte.  Si llega a 0 con V_dr − V_di < 0 las
  válvulas se apagan (I_d decae a 0 en 10 ms) y se reencienden cuando
  V_dr − V_di vuelve a ser positiva.

Sintonía: la planta de cada PI es el integrador de la línea,
`vd0` U / (`l_dc` s), con cruce ω_c ≈ `kp` `vd0` U / `l_dc`.  El cero del PI
(`ki`/`kp`) debe quedar bajo ω_c (del orden de ω_c/3): con `kp` 0.5,
`ki` 50 y `l_dc` 0.05 el cero (100 rad/s) queda sobre el cruce (13 rad/s)
y rectificador e inversor entran en un ciclo límite durante una caída de
tensión; `kp` 1.5, `ki` 20 lo amortiguan.

Inicialización desde el flujo de carga: el inversor en γ_min fija I_d
(raíz baja de `dx_i` I² − `vd0_i` U_i cos γ_min I + P_i = 0), V_dr =
−P_r/I_d, `r_dc` de las pérdidas (o verificado), cos α del rectificador
(error si α queda fuera de [α_min, α_max]: ajustar `vd0_r`, el tap),
filtros de la Q.

Validación: las ecuaciones del convertidor contra la forma cerrada de
Kundur (punto de operación exacto), Jacobiano contra diferencias
finitas, toma del control de corriente por el inversor ante una caída
de tensión en el rectificador (I_d = I_o − margen en régimen), VDCOL y
falla de conmutación ante una falla en el inversor, bloqueo.  Sin
trayectoria publicada de referencia todavía (etiqueta de validación
vacía).
