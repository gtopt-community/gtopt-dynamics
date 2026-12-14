[English](dyn-json.md) | Español

# Side-car `*.dyn.json` — esquema versión 2

Contrato único entre gtopt-dynamics (contratos daw_json_link en
`include/gtopt_stability/json/json_dynamic.hpp`, la referencia) y los
importadores de gtopt (`pf2gtopt` desde DGS, `psse2gtopt` desde
`.raw`/`.dyr`; espejo Python en `scripts/gtopt_shared/dyn_schema.py`).
El análisis es estricto (`StrictParsePolicy`, mapeo exacto): un miembro
desconocido o mal escrito es un error, nunca se ignora.

## Reglas

- Un arreglo por modelo (`<modelo>_array`), un registro por equipo.
- Cada registro apunta por `uid` al elemento estático que anima:
  `generator` (máquinas, excitatrices, reguladores, PSS) o `demand`
  (cargas ZIP) del caso de red y del planning de gtopt.
- Nombres de parámetro = nombres PSS/E en minúsculas, en el **orden de
  los CON** del manual de modelos de PSS/E (el `.dyr` se mapea 1:1, ida
  y vuelta).  Las ICON enteras (`ics`, `ib`, `uel`, `m`, `n`, ...) van
  como enteros.  Un CON que en PSS/E es un cociente se llama `a_b`
  (`ta_tb` = TA/TB de SEXS; `k_t`, `t1_t3`, `t2_t4` de STAB1).
- Unidades: reactancias y resistencias en p.u. de la base de la máquina
  `mbase` [MVA] (por defecto la base del sistema); constantes de tiempo
  en s; H en s (MW·s/MVA en `mbase`); D en p.u.; ángulos en grados
  (`thetap`); límites en p.u.; potencias de gobernadores en p.u. de
  `mbase`.  Tasas (`velm`) en p.u./s.
- Opcionales (`null` u omitidos) toman el valor por defecto PSS/E que
  documenta `dynamic.hpp` (límites ±99 = sin límite, ganancias 0).

## Miembros de primer nivel

| Miembro | Tipo | Contenido |
|---|---|---|
| `version` | entero | 2 (ausente = 1, los casos F0) |
| `source` | objeto | `format` ("PowerFactory DGS", "PSS/E dyr"), `version`, `file` |
| `planning` | texto | planning de gtopt con los mismos uid |
| `network` | texto | caso de red de estabilidad (`NetworkCase`) |
| `options` | objeto | `frequency_reference` ("synchronous" / "coi"), `unmodeled_generator` |
| `<modelo>_array` | arreglos | ver tabla |
| `event_array` | arreglo | perturbaciones programadas |
| `provenance_array` | arreglo | origen de cada registro: `array`, `uid`, `block`, `frame`, `notes`, `fallback_params`, `fallback_source` |
| `unmapped_array` | arreglo | modelos de la fuente no convertidos: `block`, `frame`, `reason`, `count`, `units` (informativo) |
| `network_repair_array` | arreglo | reparaciones de datos del caso de red: `element` (line/bus/generator/demand), `uid`, `name`, `kind` (`z_floor`, `outside_island`, `missing_impedance_tie`, ...), `detail` (informativo; ninguna reparación es silenciosa) |

`options.unmodeled_generator`: un generador sin máquina (salvo la
barra libre, que es barra infinita) es un error (`"error"`, por
defecto) o una inyección fija en su valor de flujo de carga
(`"constant_power"`, `"constant_current"`, `"constant_impedance"`).
Los importadores escriben la política elegida y la lista de unidades
afectadas queda en su reporte.

Una inyección `constant_power` fija P **y** Q: la unidad, que en el
flujo de carga regulaba tensión (PV), no da soporte de tensión en la
simulación.  Con máquinas sin AVR el punto de operación puede ser
estáticamente inestable: en el SEN del CEN (65 % de la generación sin
modelo) la matriz de estado tiene un autovalor real +1,28 1/s (modo
casi rígido acoplado a |V|), que desaparece con `constant_current` o
`constant_impedance`.  `validate_case` avisa
(`share.unmodeled_constant_power`) cuando las unidades sin modelo
superan el 20 % de los MW programados con `constant_power`; mientras no
existan modelos de inversor (REGC_A) para ellas conviene
`constant_current`.  El modo angular común sigue neutro (autovalor 0)
con cualquier política: lo fija `test_rotation_invariance.cpp` para
todo dispositivo.

`fallback_params` lista los parámetros que **no** vienen de la fuente
primaria (DGS / dyr) sino de `fallback_source` (ficha de Infotécnica
del CEN, literatura): quedan marcados, nunca mezclados en silencio.

## Modelos

| Arreglo | Modelo PSS/E | Parámetros (orden CON) |
|---|---|---|
| `gencls_array` | GENCLS | `h d` (+ `mbase ra xdp swing`) |
| `genrou_array` | GENROU | `td0p td0pp tq0p tq0pp h d xd xq xdp xqp xdpp xl s10 s12` (+ `mbase ra swing`) |
| `gensal_array` | GENSAL | `td0p td0pp tq0pp h d xd xq xdp xdpp xl s10 s12` (+ `mbase ra swing`) |
| `sixth_array` | (TOPS / PowerFactory 6º orden) | `h d xd xq xdp xqp xdpp td0p tq0p td0pp tq0pp` |
| `regca_array` | REGCA1 (WECC REGC_A) | ICON `lvplsw`; `tg rrpwr brkpt zerox lvpl1 volim lvpnt1 lvpnt0 iolim tfltr khv iqrmax iqrmin accel` (+ `mbase`) |
| `reeca_array` | REECA1 (WECC REEC_A) | ICON `pfflag vflag qflag pflag pqflag`; `vdip vup trv dbd1 dbd2 kqv iqh1 iql1 vref0 iqfrz thld thld2 tp qmax qmin vmax vmin kqp kqi kvp kvi vref1 tiq dpmax dpmin pmax pmin imax tpord vq1..vq4 iq1..iq4 vp1..vp4 ip1..ip4` (+ `tpfilt t_track exit_hyst rate_convention`) |
| `reecb_array` | REECB1 (WECC REEC_B) | ICON `pfflag vflag qflag pqflag`; `vdip vup trv dbd1 dbd2 kqv iqh1 iql1 vref0 tp qmax qmin vmax vmin kqp kqi kvp kvi tiq dpmax dpmin pmax pmin imax tpord` (+ `tpfilt t_track exit_hyst rate_convention`) |
| `repca_array` | REPCA1 (WECC REPC_A) | `generator`, `reec` [uids], `share` equal / init, `busr`, `line`, `line_end`; ICON `vcflag refflag fflag`; `tfltr kp ki tft tfv vfrz rc xc kc emax emin dbd1 dbd2 qmax qmin kpg kig tp fdbd1 fdbd2 femax femin pmax pmin tg ddn dup vref` (+ `tf_meter t_track exit_hyst`) |
| `sexs_array` | SEXS | `ta_tb tb k te emin emax` |
| `ieeet1_array` | IEEET1 | `tr ka ta vrmax vrmin ke te kf tf switch e1 se1 e2 se2`; o `sat_a sat_b` (SE = A·e^(B·Efd), `avr_IEEET1S` de PowerFactory) |
| `esst1a_array` | ESST1A | ICON `uel vos`; `tr vimax vimin tc tb tc1 tb1 ka ta vamax vamin vrmax vrmin kc kf tf klr ilr` |
| `esst4b_array` | ESST4B | `tr kpr kir vrmax vrmin ta kpm kim vmmax vmmin kg kp ki vbmax kc xl thetap` |
| `esac7b_array` | ESAC7B | `tr kpr kir kdr tdr vrmax vrmin kpa kia vamax vamin kp kl te kc kd ke kf1 kf2 kf3 tf3 vemin vfemax e1 se1 e2 se2` |
| `tgov1_array` | TGOV1 | `r t1 vmax vmin t2 t3 dt` |
| `hygov_array` | HYGOV | `r_perm r_temp tr tf tg velm gmax gmin tw at dturb qnl` (R y r de PSS/E) |
| `ggov1_array` | GGOV1 | ICON `rselect flag`; `r tpelec maxerr minerr kpgov kigov kdgov tdgov vmax vmin tact kturb wfnl tb tc teng tfload kpload kiload ldref dm ropen rclose kimw aset ka ta trate db tsa tsb rup rdown delt`; opción `load_limiter` (`pss_e` \| `nonwindup`) |
| `pidgov_array` | PIDGOV | ICON `feedback_flag` (0 Pe, 1 compuerta); `rperm treg kp ki kd ta tb dturb g0 g1 p1 g2 p2 p3 gmax gmin atw tw velmax velmin` |
| `ieeeg1_array` | IEEEG1 | ICON `ibus2 im2`; `k t1 t2 t3 uo uc pmax pmin t4 k1 k2 t5 k3 k4 t6 k5 k6 t7 k7 k8` |
| `tgov5_array` | TGOV5 | `k t1 t2 t3 uo uc vmax vmin t4 k1 k2 t5 k3 k4 t6 k5 k6 t7 k7 k8 k9 k10 k11 k12 k13 k14 rmax rmin lmax lmin c1 c2 c3 b cb ki ti tr tr1 cmax cmin td tf tw tmw kl kmw dpe` (CON de PSS/E, base de máquina) |
| `stab1_array` | STAB1 | `k_t t t1_t3 t3 t2_t4 t4 hlim` |
| `ieeest_array` | IEEEST | ICON `ics ib`; `a1 … a6 t1 … t6 ks lsmax lsmin vcu vcl` |
| `pss1a_array` | PSS1A | ICON `ics ib`; `a1 a2 t1 … t6 ks vstmax vstmin vcu vcl` |
| `pss2a_array` | PSS2A, PSS2B | ICON `ics1 ib1 ics2 ib2 m n`; `tw1 tw2 t6 tw3 tw4 t7 ks2 ks3 t8 t9 ks1 t1 t2 t3 t4 vstmax vstmin`; PSS2B: `t10 t11 vsi1max vsi1min vsi2max vsi2min` |
| `zip_load_array` | — | `demand pz pi pp qz qi qp` |
| `exp_load_array` | — (PowerFactory carga general, PSAT/ANDES FLoad) | `demand np nq`; opcionales `kpf kqf frequency_form tf vlow` |
| `csvgn1_array` | CSVGN1 (compensador estático, SVC) | `generator k t1 t2 t3 t4 t5 rmin vmax vmin cbase`; opcional `mbase` (Mvar del reactor; por omisión la base del sistema) |
| `cim5_array` | CIM5 (PSAT/ANDES Motor5, Motor3) | `demand ra xa xm r1 x1 h`; opcionales `it r2 x2 mbase pmult d c1 c2 c3` (sin modelar, aviso: `e1 se1 e2 se2 vi ti tb tnom`) |

**IEEEG1** (regulador de turbina de vapor IEEE tipo 1 de PSS/E,
dispositivo propio): adelanto-atraso `k`·(1 + `t2` s)/(1 + `t1` s) de
Δω, servo de válvula 1/`t3` con límites de tasa `uc`/`uo` y de posición
`pmin`/`pmax` (sin windup), cuatro atrasos `t4`…`t7` en cascada (T = 0:
pasa la entrada) y Pm = `k1` y4 + `k3` y5 + `k5` y6 + `k7` y7.  La
segunda máquina (`ibus2`, `im2`) no se modela: `k2`/`k4`/`k6`/`k8` se
descartan con un aviso.  Inicialización: válvula x0 = Pm0/(`k1` + `k3` +
`k5` + `k7`), Pref = x0.  ANDES normaliza los K por su suma total
(K1…K8); coincide con PSS/E cuando esa suma es 1 (así en WECC 179).
ANDES 2.0 lleva `k`, `pmax` y `pmin` a la base del sistema pero no los
límites de tasa `uo`/`uc`, que quedan en p.u./s del sistema (en PSS/E,
de la máquina).  Con esa convención emulada (`uo`, `uc` × S_base/`mbase`)
el caso WECC 179 con sus 29 IEEEG1 coincide con ANDES en 3.3e-4 rad
(ángulos relativos) y 1.4e-6 p.u. (Δω); con la de PSS/E difiere en
0.14 rad (`cases/andes_wecc179`).

**HYGOV** (regulador de turbina hidráulica de PSS/E; misma estructura
que el HYGOV de OpenIPSL, verificado contra PSS/E): e = nref − Δω − R·c,
filtro `tf`, PI (1 + `tr`·s)/(`r_temp`·`tr`·s) cuya tasa limita `velm`
y cuya salida c (compuerta deseada) acotan `gmin`/`gmax` (sin windup),
servo `tg` → apertura g, columna de agua `tw`·q' = 1 − (q/g)², y
Pm = `at`·(q/g)²·(q − `qnl`) − `dturb`·Δω·g en p.u. de `mbase`.  Se
inicializa desde Pm0 con h = 1: q0 = g0 = c0 = Pm0/`at` + `qnl`,
nref = R·c0.  Estados `<nombre>.x`, `.c`, `.g`, `.q` y la salida `.pm`.
Validado contra los resultados de PSS/E del test 31 de
PowerSimulationsDynamics (`cases/psse_hygov`).  ANDES 2.0 (`HYGOV`)
difiere: su integrador tiene ganancia 1 en vez de 1/(r·Tr); en WECC 240
(`cases/psid_wecc240`, 25 HYGOV) el efecto del HYGOV sobre los ángulos
difiere de ANDES en 0.57° como máximo.

**IEEEST** (estabilizador IEEE de PSS/E, declarado como grafo de bloques):
entrada según `ics` (1 velocidad, 2 desviación de frecuencia de la barra
—el medidor compartido, filtro 0.02 s—, 3 potencia eléctrica, 4 potencia
acelerante, 5 tensión del borne; 6, dV/dt, no se modela; `ib` remoto
tampoco), filtro (1 + `a5` s + `a6` s²)/((1 + `a1` s + `a2` s²)(1 + `a3`
s + `a4` s²)) en dos bicuadráticas, adelanto-atraso (1 + `t1` s)(1 + `t3`
s)/((1 + `t2` s)(1 + `t4` s)), lavado `ks`·`t5` s/(1 + `t6` s), límites
`lsmin`/`lsmax` y corte a 0 cuando VCT > `vcu` o VCT < `vcl` (0: sin
corte).  La salida entra a la VS del excitador.  El validador exige
funciones de transferencia propias.  Validado contra PSS/E (test 30 de
PowerSimulationsDynamics, con y sin filtro; `cases/psse_ieeest`).  ANDES 2.0
difiere cuando `a4` = 0: anula toda la segunda bicuadrática (y = u),
numerador 1 + `a5` s + `a6` s² incluido; con los datos de WECC 240
(`a3` = `a4` = 0, `a5`, `a6` ≠ 0) eso lleva la diferencia de ángulos a
18° (2.4° con `a5` = `a6` = 0 en ambos; `cases/psid_wecc240`).

**ESST4B** (excitatriz estática IEEE 421.5 ST4B de PSS/E, grafo de
bloques): filtro `tr` de |Vt|, PI `kpr` + `kir`/s acotado a
[`vrmin`, `vrmax`] (sin windup, 421.5 §E.7), atraso `ta`, lazo interno PI
`kpm` + `kim`/s sobre (salida del atraso − `kg`·Efd) acotado a
[`vmmin`, `vmmax`], y Efd = VM·VB con VB = min(VE·FEX(IN), `vbmax`),
fuente compuesta VE = |`kp`·e^(j·`thetap`)·Vt + j(`ki` + `kp`·e^(j·`thetap`)·`xl`)·It|
(Vt de la red, It en base de la máquina; `thetap` en grados) e
IN = `kc`·IFD/VE.  FEX es la función de carga del rectificador de IEEE
421.5-2016 (bloque `rectifier_fex`: 1 para IN ≤ 0, 0 desde IN ≥ 1 con un
aviso una vez por dispositivo).  No se modelan la compuerta de valor
bajo del OEL ni la entrada VUEL (sin modelos OEL/UEL aún).  Necesita
una máquina con corriente de campo (GENROU, GENSAL, sexto orden; no
GENCLS).  Validado contra el ESST4B de OpenIPSL (`PSSE.ES.ESST4B`,
verificado contra PSS/E) en su SMIB de prueba, simulado con
OpenModelica 1.27.1 (`cases/openipsl_esst4b`).  ANDES 2.0 (`ESST4B`)
difiere: VE es un servicio sin derivada en el jacobiano, agrega un
límite `VGMAX` al lazo `kg` y omite la compuerta OEL.

**PSS2A / PSS2B** (estabilizador de doble entrada IEEE 421.5, grafo de
bloques; un PSS2B es un registro de `pss2a_array` con sus campos
`t10 t11 vsi1max vsi1min vsi2max vsi2min`): entradas según `ics1` /
`ics2` (códigos de IEEEST; `ib1`/`ib2` remotos no), límites de entrada
del PSS2B, dos lavados sT/(1 + sT) por entrada (T = 0: se omiten),
1/(1 + s`t6`) en la entrada 1 y `ks2`/(1 + s`t7`) en la 2; filtro de
seguimiento de rampa [(1 + s`t8`)/(1 + s`t9`)^`m`]^`n` (`m`·`n` ≤ 8, en
cuatro secciones de segundo orden) sobre entrada 1 + `ks3`·entrada 2,
menos la entrada 2, `ks1`, adelantos-atrasos `t1`/`t2`, `t3`/`t4` y
(PSS2B) `t10`/`t11`, límites `vstmin`/`vstmax`.  Validado contra los
resultados de PSS/E de los tests 52 (PSS2A) y 53 (PSS2B) de
PowerSimulationsDynamics (`cases/psse_pss2a`).  PSD difiere con
`t7` = 0: reemplaza todo el bloque `ks2`/(1 + s`t7`) por 1 (su
convención de bypass); aquí, como en el PSS2B de OpenIPSL verificado
contra PSS/E, un atraso con T = 0 es la ganancia `ks2`.

**GENROU / GENSAL sin amortiguadores**: X'' = X' con T'' = 999 (o
cualquier T'' > T') es la convención de PSS/E para "sin devanado
amortiguador"; el estado del amortiguador queda desacoplado exactamente
(sus pesos (X' − X'')/(X' − Xl)² y (X'' − Xl)/(X' − Xl) valen 0 y 1), y
`--check` da un aviso `degenerate.damper` en vez del error `range.order`.

**GGOV1** (regulador-turbina general de GE, PSS/E GGOV1; grafo de
bloques): estatismo `r` sobre Pe filtrada (`rselect` 1), la salida FSR
(−1) o la carrera de válvula (−2), o isócrono (0); PI de velocidad
(FSRN), limitador de carga por temperatura de escape (FSRT), limitador
de aceleración (FSRA), compuerta de mínimo, válvula con límites de
velocidad `ropen`/`rclose` y posición `vmin`/`vmax`, turbina
`kturb`·(Wf − `wfnl`), adelanto-atraso `tc`/`tb`, `dm`·ω.  Dos
diferencias documentadas con PSS/E: (1) PSS/E calcula FSRA = FSR(paso
anterior) + `ka`·`delt`·(`aset` − dω/dt), una forma discreta; aquí FSR
del paso anterior es FSR atrasada `delt` s, de modo que con el limitador
activo FSR' = `ka`(`aset` − dω/dt) (la forma continua de GE PSLF), a
O(`delt`) de PSS/E (la forma de OpenIPSL es un lazo algebraico sin
solución cuando el limitador actúa); (2) `load_limiter` = `pss_e` (por
omisión) deja que el integrador del limitador de carga se sature hacia
arriba como en PSS/E y OpenIPSL (FSRT queda en 1 mientras no actúa);
`nonwindup` usa el PI no saturable de IEEE 421.5.  Opciones modeladas según
el censo SEN (51 unidades GGOV1 en Infotécnica, solo 4 con documento de
parámetros): `trate` > 0 (2 de las 4: TER Cardones U1 154.95 MW, TER
Los Guindos U2 165 MW; potencia de turbina en MW, `machine.mbase`),
`kimw` ≠ 0 (1 de 4: Los Guindos U2, 0.002; lazo de MW con Pmwset =
Pe0, requiere `r` > 0) y `kdgov` ≠ 0 (derivativo `kdgov`·s/(1 +
s·`tdgov`); 0 en las 4, pero la inicialización derivativa ya existe).
Sin modelar (error de `--check`, nunca un cambio silencioso): `teng` >
0 y `dm` < 0 — valen 0 en las 4 unidades documentadas, es decir "sin
evidencia SEN", no "no se usan" (47 de 51 unidades no tienen documento);
`rup`/`rdown` se ignoran (aviso; tampoco los usa OpenIPSL).  El
limitador de aceleración (FSRA) no está validado contra ninguna
referencia (la prueba de OpenIPSL no lo activa).  Validado contra OpenIPSL `PSSE.TG.GGOV1` (verificado
contra PSS/E) con `teng` = 0 (`cases/openipsl_ggov1`).

**ESAC7B** (IEEE 421.5-2016 AC7B; grafo): PID de tensión (KPR +
KIR/s + KDR·s/(1 + s·TDR), PI no saturable más derivativo, recortado a
[VRMIN, VRMAX]) → − KF1·EFD − KF2·VFE → PI (KPA, KIA) no saturable
[VAMIN, VAMAX] → × KP·VT, con piso −KL·VFE (como OpenIPSL) →
excitatriz rotativa TE·VE' = I − (KE + SE(VE))·VE − KD·IFD con VE en
[VEMIN, (VFEMAX − KD·IFD)/(KE + SE(VE))] (límite variable exacto) → EFD
= VE·FEX(KC·IFD/VE); realimentación KF3·s/(1 + s·TF3) de VFE.
Diferencia documentada: el PID de OpenIPSL reinicia su integrador en el
límite; aquí es el PI no saturable de 421.5.  Comparado con OpenIPSL
`PSSE.ES.AC7B` (no marcado verificado; `cases/openipsl_esac7b`).

**PIDGOV** (PSS/E PIDGOV; grafo): Rperm·(Pref − Pe o compuerta) por
1/(1 + s·Treg), menos Δω → PI (Kp, Ki) y Kd·s/(1 + s·Ta) → lags Ta →
servo de compuerta (x − g)/Tb con velocidad [Velmin, Velmax] y posición
no saturable [Gmin, Gmax] → curva compuerta-potencia de 3 tramos (G0,
0), (G1, P1), (G2, P2), (1, P3) → columna de agua (1 − s·Tz)/(1 +
s·Tz/2), Tz = Atw·Tw → Pm − Dturb·Δω.  Comparado solo con
PowerSimulationsDynamics.jl (prueba 58: PSD no publica resultados de
PSS/E para PIDGOV; `cases/psd_pidgov`).  PSD entrega el torque Pm/ω.

**IEEEG1** (PSS/E IEEEG1): K(1 + s·T2)/(1 + s·T1) de Δω, servo 1/T3
con velocidad [UC, UO] y posición no saturable [PMIN, PMAX], lags T4…T7,
Pm = K1·y4 + K3·y5 + K5·y6 + K7·y7.  Dos implementaciones con las mismas
ecuaciones: la escrita a mano (`options.ieeeg1_engine` = `native`, por
omisión) y su grafo (`graph`), iguales en las trayectorias de WECC 179
(`test_ieeeg1.cpp`).

**TGOV5** (PSS/E TGOV5, IEEE PES-TR1 2013 Fig. 2-10; grafo): la turbina
de IEEEG1 con el caudal de vapor ms = lag T4 de x·PT; caldera CB·PD' =
combustible − ms, PT = PD − ms²·(C1 − K9·PD); control coordinado: Desired
MW = Pref − B·Δω, Po = integrador K14 con velocidad [RMIN, RMAX] y
límites [LMIN, LMAX] de Desired MW − (C2 + K12·PSP·Po)·banda(PE) −
KMW·Pe/(1 + s·TMW) − KL·Po; presión PSP = K13·Pref + C3, PE = PSP − PT
(banda muerta ±ΔPE solo hacia la corrección coordinada); controlador de
presión KI(1 + s·TI)(1 + s·TR)/(s(1 + s·TR1)) = (1 + s·TR)/(1 + s·TR1)
y luego la PI no saturable KI·TI + KI/s en [CMIN, CMAX]; combustible
(control + K11·Desired MW + K10·ms)·e^(−s·TD)/((1 + s·TF)(1 + s·TW)).
Pref = "MW demand" (el `reference_change` con `ref` = `pref` lo mueve).
Diferencias y supuestos:

- **retardo TD**: Padé 2/2 (1 − s·TD/2 + s²·TD²/12)/(1 + s·TD/2 +
  s²·TD²/12), exacto en ganancia, fase buena hasta ω·TD ≈ 3; TD = 0 lo
  anula exactamente (orden 0, sin términos s²·0).  Aviso si TD > 1/5 de
  la ventana simulada.  Un retardo exacto sería un núcleo del motor
  (futuro).  En la CTA (TD = 5 s, TF = 140 s) la dinámica del
  combustible está bajo 1/(2π·TF) ≈ 1 mHz: ω·TD ≈ 0,03.
- **Δf** de la polarización B es la Δω de la máquina.
- **régimen permanente**: se cierra por la caldera (PT0 = PSP0, la PI
  de presión en reposo); lo resuelve el Newton de régimen del motor de
  grafos.  Con K13·KL ≠ 0, PT0 es raíz de PT² − (C3 + K13·KMW·Pe0)·PT −
  K13·KL·ms0 = 0: con K13·KL > 0 hay exactamente una raíz positiva
  (producto de raíces −K13·KL·ms0 < 0); K13·KL < 0 se rechaza (dos
  raíces positivas posibles); LMIN ≥ 0 asegura Po0 > 0, es decir PT0 >
  0 (Po0 = ms0/PT0).  KI > 0 y K14 > 0 son obligatorios (sin ellos PT0
  o Po0 quedan indeterminados); TR > 0 exige TR1 > 0.
- **segunda salida** (K2, K4, K6, K8, eje de baja presión): no
  soportada (aviso, esa potencia se descarta), como en IEEEG1.

### Etiquetas de validación

Cada modelo del registro (`schema/registry.json`, campo `validation`)
dice contra qué se validó:

| etiqueta | significado | modelos |
|---|---|---|
| `pss_e-verified` | trayectorias de PSS/E (resultados que publica PowerSimulationsDynamics) | GENCLS, GENROU, SEXS, CSVGN1, HYGOV, IEEEST, PSS2A/PSS2B |
| `openipsl-verified` | modelo de OpenIPSL marcado `VerifiedModel` (verificado contra PSS/E), corrido en OpenModelica | ESST4B, GGOV1 |
| `openipsl-unverified` | modelo de OpenIPSL sin esa marca | ESAC7B |
| `psd-only` | solo la simulación de PowerSimulationsDynamics (sin resultados de PSS/E) | PIDGOV |
| `andes` | ANDES 2.0 | REGC_A, IEEEG1, EXP_LOAD, CIM5 |
| `reduction-only` | solo la reducción exacta a otro modelo validado (sin comparación con gráficos publicados) | TGOV5 (reducción a IEEEG1; la comparación con los gráficos de la CTA, pendiente: `cases/cen_cta_tgov5`) |
| (vacía) | aún sin referencia externa | GENSAL, SIXTH, IEEET1, TGOV1, STAB1, … |

**Evento `reference_change`**: mueve la referencia de un controlador de
`generator`: `ref` = `vref` (la del excitador) o `pref` (la del
regulador de velocidad: Pref de TGOV1 / IEEEG1, nref de HYGOV; la de
un REEC sin control de planta), `ref` (Vref o Qref de un REPC_A, según
`refflag`) o `plant_pref` (Plant_pref de un REPC_A), `value`
nuevo (`mode` = `absolute`, por omisión) o un escalón sobre el actual
(`mode` = `delta`) [p.u.].  Sirve a dispositivos de grafo y propios; un
generador sin controlador con esa referencia es un error de
construcción (`--check` lo informa), nunca un evento que no hace nada.

**REGC_A** (interfaz convertidor-red de las ERNC, WECC REMTF 2014;
EPRI 3002006525, 2015): fuente de corriente controlada, sin máquina ni
PLL (la corriente se alinea con la tensión del borne, como en el modelo
fasorial de la WECC).  Estados `<gen>.ip`, `<gen>.iq` (retardo `tg`, con
límites de rampa `rrpwr` hacia arriba en Ip e `iqrmin`/`iqrmax` en Iq) y
`<gen>.vf` (filtro `tfltr` de la LVPL).  Salidas: Ip·G(|V|) (G = 0 bajo
`lvpnt0`, lineal hasta 1 en `lvpnt1`) e Iq − `khv`·max(|V| − `volim`, 0)
acotada por `iolim`; S = |V|·(Ip + jIq) en p.u. de `mbase` (Iq > 0
inyecta reactivo).  LVPL (`lvplsw` = 1): límite superior sin windup del
estado Ip (como en PSS/E y ANDES), 0 bajo `zerox`, lineal hasta `lvpl1`
en `brkpt`, sin límite sobre `brkpt`; en el límite Ip lo sigue y lo
abandona cuando el retardo libre queda bajo él o el límite sube más
rápido que `rrpwr`.  `rrpwr`, `iqrmax` e `iqrmin` limitan dI/dt en p.u./s
(especificación WECC, `rate_convention: "wecc"`, por omisión); con
`"andes"` limitan Tg·dI/dt como ANDES REGCA1 (ver
`cases/andes_ieee14_regca/README.md`).  `options.converter_rate_convention`
fija el valor por omisión del caso; el del registro prevalece.
Cada quiebre es un modo con su cruce por cero (10 raíces, sin
histéresis).  Validado contra ANDES 2.0.0 (IEEE 14, falla en la barra
del convertidor): error máximo 2e-3 p.u. en |V|, Ip y Vf.  Sin controlador eléctrico (REEC_A/B) los comandos
quedan en su valor inicial; `accel` (factor de la solución de red de
PSS/E) se acepta y se ignora (aviso).  Un generador con REGC_A no admite
excitador ni gobernador.

**REEC_A** (control eléctrico de un REGC_A, WECC REMTF 2014; EPRI
3002006525): `generator` del convertidor; flags 0/1 (pflag = 1 no
soportado); Vref0 = 0 = la Vf inicial.  `tpfilt` (0.02 s) filtra Pref con
el límite de rampa dPmin/dPmax; `rate_convention` "wecc" (por omisión,
dPref/dt) o "andes" (tpfilt·dPref/dt, como ANDES).  `t_track` (3e-5 s; 1e-6 s para estudios a tolerancia estricta):
seguimiento de los límites de las PI (docs/model-blocks.md, `pi_vl`).
Thld/Thld2/Iqfrz se aceptan con aviso (`options.reec_thld: "error"` los
rechaza).  Validado contra OpenIPSL (`cases/openipsl_reeca1/README.md`,
`openipsl-unverified`).

**REEC_B** (`reecb_array`, PSS/E REECB1): REEC_A sin VDL1/VDL2, Vref1,
Thld/Thld2/Iqfrz ni pflag; Iqinj se suma siempre (también fuera de la
caída).  Un solo control eléctrico (REEC_A o REEC_B) por convertidor.
Validado contra OpenIPSL REECB1 (`cases/openipsl_reecb1/README.md`,
`openipsl-unverified`).

**REPC_A** (`repca_array`, PSS/E REPCA1): control de planta de uno o
varios REEC_A / REEC_B (`reec`; vacío = los del propio generador; un
REEC con dos REPC es un error, en otra isla un aviso).  Mide V y la
frecuencia de `busr` (por omisión la barra del generador) y la potencia
y la corriente de la línea `line` en su extremo `line_end` (por omisión
`bus_a`); `busr` ≠ `line_end` avisa (`topology.measurement`).  Banderas
`vcflag` (1: compensación de caída rc + j·xc; 0: estatismo kc),
`refflag` (1: control de V; 0: de Q), `fflag` (1: control de P y
frecuencia).  `vref` = 0 (por omisión) resuelve Vref al inicializar; un
valor ≠ 0 debe quedar dentro de la banda muerta [dbd1, dbd2] de la
tensión compensada inicial (si no, error de inicialización).
`reference_change` con `ref` = `ref` (Vref o Qref) o `plant_pref`.
Validado contra OpenIPSL (`cases/openipsl_repca1/README.md`) y ANDES
(`cases/andes_ieee14_regca/README.md`), `openipsl-unverified`;
diferencias en docs/model-blocks.md.

**Carga exponencial** (`exp_load_array`; IEEE Task Force on Load
Representation, IEEE Trans. PWRS 10(3), 1995): P = P0 (V/V0)^`np`·F(`kpf`,
Δf), Q = Q0 (V/V0)^`nq`·F(`kqf`, Δf), con F = 1 + k·Δf
(`frequency_form: "linear"`, por omisión, PowerFactory) o (1 + Δf)^k
(`"power"`, PSAT/ANDES).  Δf es la desviación de frecuencia de la barra
(washout del ángulo, `tf` = 0.02 s, la fórmula de `bus_frequency.hpp`;
solo si `kpf` o `kqf` ≠ 0), leída del medidor compartido de la barra
(ver abajo).  Bajo `vlow`
(0.7) la carga es impedancia constante (su valor en `vlow`; el cambio es
una raíz).  Reemplaza el modelo de la demanda: una demanda tiene a lo
sumo un `zip_load` o un `exp_load`.  Validada contra ANDES 2.0.0 FLoad
(`cases/andes_ieee14_fload`).

**Compensador estático** (`csvgn1_array`, PSS/E CSVGN1): banco de
condensadores `cbase` [Mvar] en paralelo con un reactor controlado por
tiristores de `mbase` [Mvar], sobre el generador del flujo de carga (P =
0) que sostiene la tensión de la barra.  u = K(|V| − Vref); adelanto-
atraso (1 + sT1)(1 + sT2)/((1 + sT3)(1 + sT4)) con su salida acotada a
[`vmin`, `vmax`] (los estados siguen integrando); retardo de tiristores
1/(1 + sT5) acotado sin windup a [`rmin`/`mbase`, 1]; B = (`cbase` − R ·
`mbase`)/S_base e inyección −j·B·V (Q = B·|V|²).  Se inicializa desde la
Q del flujo de carga (R0, Vref = |V0| − R0/K).  Validado contra los
resultados PSS/E de la prueba 49 de PowerSimulationsDynamics
(`cases/psse_csvgn1`).

**Motor de inducción** (`cim5_array`, PSS/E CIM5; PSAT/ANDES Motor5,
doble jaula, o Motor3 sin `r2`): toma la potencia activa de la demanda,
en el marco de la red (estados `<demanda>.e1.re/.im`, `.e2.re/.im`,
`.slip`), V = E'' + (ra + j x'')·I, con las ecuaciones de jaula de
PSAT/ANDES y 2H·s' = Tm − Te.  Par de carga Tm = T0·ω^`d`·(`c1` + `c2`ω
+ `c3`ω²), normalizado a Te en el deslizamiento inicial (PSS/E usa `d`;
PSAT/ANDES `c1..c3`, en ANDES con `c2 = c3`, porque su código usa c2·s²).
El deslizamiento inicial lleva la P del flujo de carga a la |V| del
flujo de carga (bajo el deslizamiento crítico; si no existe, error); la
diferencia de Q queda como un shunt constante (como PSS/E).  `mbase`
ausente o 0: `pmult`·MW.  Una falla larga lo frena (s → 1, sin
disparo: `vi ti tb` no se modelan).  Rotor bloqueado: si el par de carga
sigue > 0 en reposo (`d` = 0, `c1` > 0), el rotor queda detenido en ω =
0 (s' = 0) mientras Te < Tm(0+) y se libera cuando Te lo alcanza (dos
raíces de cruce por cero; sin oscilación numérica en s = 1).  Validado
contra ANDES Motor5 (`cases/andes_ieee14_motor`, recuperación y
frenado; |V|, deslizamiento y velocidades de máquina dentro de 1e-4).

Código de señal de entrada de los PSS (`ics`, PSS/E): 1 desviación de
velocidad, 3 potencia eléctrica, 4 potencia acelerante; 2, 5 y 6 aún no.

**Frecuencia de barra** (fuentes de los diagramas de bloques):
`bus.f` = 1 + Δf y `bus.df` = Δf [p.u.], ambas con `param` = la
constante del washout T_f.  Δf = wrap(θ − x)/(T_f ω_b), T_f x' =
wrap(θ − x), θ = atan2(Vi, Vr) (FRQDET de PSS/E, BusFreq de ANDES).  Un
solo dispositivo `bus_frequency` por (barra, T_f[, T_w]), creado al
primer uso y compartido por todos los que leen esa medición (bloques,
cargas exponenciales); su estado es `bus_f.<barra>.tf<T_f>.theta` (y
`….df` con el retardo opcional T_w).  Una entrada de PSS por frecuencia
(ICON 2) en un diagrama de bloques lee `bus.df`.  Los medidores de las protecciones
(`frequency_meter_array`) son dispositivos propios (agregan ROCOF), con la
misma fórmula de `bus_frequency.hpp`.

**Barra medida** (fuentes `bus.*`): `bus.v` = |V|, `bus.vr` / `bus.vi` =
las incógnitas de la barra y `bus.f` / `bus.df` miden por omisión la
barra del dispositivo ligado.  Con `SignalDecl::bus` = un campo del
registro (p. ej. `busr` de un control de planta) miden la barra de ese
uid (0: la propia); un uid que no es barra del caso es un error que nombra
la entrada.  El jacobiano lleva las derivadas respecto de las incógnitas
de esa barra (`test_block_bus_scope.cpp`).

**Base del sistema** (fuente `system.sbase`): la MVA base del sistema
(`options.s_base` de la red), constante como `machine.mbase` /
`converter.mbase`; con ellas un grafo pasa las medidas `bus.*` /
`branch.*` (base del sistema) a la base de su equipo.

**Rama medida** (fuentes `branch.*`): `branch.p` / `branch.q` = P / Q que
entran a la línea por un extremo y `branch.ir` / `branch.ii` = la
corriente que entra por él [p.u., base del sistema], con `SignalDecl::
branch` = un campo con el uid de la línea y `SignalDecl::bus` = la barra
del extremo (vacío o 0: el extremo `bus_a`).  Modelo π con tap y desfase
de gtopt (`acpf::branch_blocks`); una línea abierta da 0.  El jacobiano
lleva las derivadas respecto de las dos barras extremas
(`test_block_branch_scope.cpp`).  Uid desconocido o una barra que no es
extremo de la línea: error que nombra la entrada.

**Control de planta** (ranuras `init_fallback`): una entrada `slot.*` con
`init_fallback` (Pref / Qext de un REEC) es una entrada `init` mientras
ningún productor la maneja, como hoy.  Un productor (rol
`plant_control`, p. ej. REPC_A) la toma si el registro del productor
nombra al consumidor (`GraphDecl::fanout`: uids; vacío: los del mismo
generador); entonces el consumidor resuelve igual su valor al
inicializar y el productor se inicializa a ese valor.  Reparto
(`share`): "equal" (por omisión, la copia por unidad de PSS/E: todos
leen la salida; si sus valores difieren es un error de inicialización
que los nombra) o "init" (el consumidor k lee salida · v_k / media(v), el
productor parte de la media).  Dos productores sobre la misma entrada:
error de construcción que nombra a ambos (`test_block_fanout.cpp`).
Las entradas `pref` y `qext` de REEC_A y REEC_B son ranuras
`slot.plant_control.pref` / `slot.plant_control.qext` con
`init_fallback`: sin REPC se resuelven al inicializar y aceptan
`reference_change` como antes (bit a bit igual).

**Barra infinita: dos significados de H = 0.**  En gtopt-dynamics un
GENCLS con `h = 0` es una barra infinita en el terminal: la tensión de
la barra queda en su valor del flujo de carga y `xdp` no se usa.  En
PSS/E, GENCLS con H = 0 es una f.e.m. de módulo y ángulo constantes
(inercia infinita) detrás de ZSORCE (`ra` + j`xdp`), así que la tensión
del terminal sí se mueve con la corriente.  Para ese significado:
`"infinite_inertia": true` (Δω ≡ 0, δ fijo, `h` no se usa).  Los
importadores de PSS/E lo fijan para H = 0, y el validador avisa
(`semantics.infinite_bus`) cuando un `h = 0` trae una impedancia de
fuente.  En `cases/psse_csvgn1` usar la barra infinita en el terminal
deja un error de 8.6e-3 p.u. frente a PSS/E; con la f.e.m. detrás de
ZSORCE, 1.9e-6.

## Comparación con otros simuladores

La ecuación de oscilación (`swing` de cada máquina) difiere entre
herramientas, y una comparación de trayectorias de frecuencia debe usar
en gtopt-dynamics la misma forma que la herramienta de referencia:

| Forma `swing` | Ecuación | Herramienta |
|---------------|----------|-------------|
| `pss_e` (por omisión) | 2H Δω' = (Pm − D·Δω)/(1+Δω) − Te | PSS/E (GENCLS/GENROU/GENSAL) |
| `torque` | 2H Δω' = Pm/(1+Δω) − Pe − D·Δω | PowerFactory RMS, TOPS |
| `power` | 2H Δω' = Pm − Pe − D·Δω | ANDES 2.0 (GENROU: M ω' = τm − τe, τm constante, τe = Pe), PSAT |

Las tres coinciden mientras la frecuencia se mantiene cerca de la
nominal; con una caída de frecuencia sostenida se separan en el orden de
Δω·Pm: en el caso `andes_ieee14_fload` (−1.8 % a 5 s) la forma `pss_e`
da velocidades 1.6e-3 p.u. distintas de ANDES y la forma `power`
coincide en 6e-7.  En WECC 179 (falla de 0.1 s, 29 GENROU sin
controles) la frecuencia común sube ~1e-3 p.u. tras la falla y la forma
`pss_e` se aleja 45 mrad de ANDES y PSD (que coinciden entre sí en 0.9
mrad); con `power` queda a 0.3 mrad (`cases/andes_wecc179`).  Para no
editar cada registro, `options.swing` fija la forma por omisión de todas
las máquinas del caso (el `swing` propio de un registro manda).  Otras
convenciones a igualar: el límite de rampa de
REGC_A (`rate_convention`), el modelo de la medición de frecuencia de
barra (ANDES `BusFreq` agrega un retardo `Tf` antes del washout) y la
representación de las cargas (ANDES convierte las PQ a impedancia
constante, `PQ.pq2z = 1`).

## Decisiones (diciembre 2026)

- **SEXS**: `ta_tb` = TA/TB (el CON de PSS/E).  La nota de diseño
  (`state-of-the-art.es.md` §5.3) decía `tb_ta`: era una errata.  `pf2gtopt`
  convierte un `Ta` de PowerFactory en `ta_tb = Ta/Tb` y lo anota en
  `provenance_array`.
- **STAB1**: pasa a los CON de PSS/E (`k_t`, `t1_t3`, `t2_t4`); el
  caso Kundur se migró.
- **GENROU / GENSAL**: PSS/E supone X''q = X''d; un `xqpp` distinto en
  la fuente se informa en `notes`, no se escribe.
- Forma etiquetada (`sync_machine_array` + `model`, `exciter_array` +
  `params`) del primer `pf2gtopt`: descartada en favor de un arreglo por
  modelo (contratos planos, `.dyr` 1:1).
