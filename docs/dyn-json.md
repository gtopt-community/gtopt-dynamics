English | [Español](dyn-json.es.md)

# Side-car `*.dyn.json` — schema version 2

Single contract between gtopt-dynamics (daw_json_link contracts in
`include/gtopt_stability/json/json_dynamic.hpp`, the reference) and the gtopt
importers (`pf2gtopt` from DGS, `psse2gtopt` from `.raw`/`.dyr`; Python
mirror in `scripts/gtopt_shared/dyn_schema.py`). Parsing is strict
(`StrictParsePolicy`, exact mapping): an unknown or misspelled member is an
error, never ignored.

## Rules

- One array per model (`<model>_array`), one record per device.
- Each record points by `uid` to the static element it animates:
  `generator` (machines, exciters, governors, PSS) or `demand` (ZIP loads)
  of the gtopt network case and planning.
- Parameter names = PSS/E names in lowercase, in the **CON order** of the
  PSS/E model library manual (the `.dyr` maps 1:1, round trip).  The
  integer ICONs (`ics`, `ib`, `uel`, `m`, `n`, ...) are written as
  integers.  A CON that is a ratio in PSS/E is named `a_b` (`ta_tb` = TA/TB
  of SEXS; `k_t`, `t1_t3`, `t2_t4` of STAB1).
- Units: reactances and resistances in p.u. on the machine base `mbase`
  [MVA] (by default the system base); time constants in s; H in s
  (MW·s/MVA on `mbase`); D in p.u.; angles in degrees (`thetap`); limits in
  p.u.; governor powers in p.u. of `mbase`.  Rates (`velm`) in p.u./s.
- Optional members (`null` or omitted) take the PSS/E default value
  documented in `dynamic.hpp` (limits ±99 = no limit, gains 0).

## Top-level members

| Member | Type | Content |
|---|---|---|
| `version` | entero | 2 (ausente = 1, los casos F0) |
| `source` | objeto | `format` ("PowerFactory DGS", "PSS/E dyr"), `version`, `file` |
| `planning` | texto | planning de gtopt con los mismos uid |
| `network` | texto | caso de red de estabilidad (`NetworkCase`) |
| `options` | objeto | `frequency_reference` ("synchronous" / "coi"), `unmodeled_generator`, `ntsycs*` (métricas de cumplimiento NTSyCS, `docs/ntsycs-metricas.md`) |
| `<modelo>_array` | arreglos | ver tabla |
| `event_array` | arreglo | perturbaciones programadas |
| `protection_files`, `<protección>_array`, `protection_override_array` | arreglos | relés, EDAC/EDAG, protecciones de impedancia (21, 68/78, 85) y esquemas de protección especial (`special_protection_array` + `scheme_condition_array` + `scheme_action_array`, registros planos que nombran el esquema): docs/protections.md §3–§4 |
| `provenance_array` | arreglo | origen de cada registro: `array`, `uid`, `block`, `frame`, `notes`, `fallback_params`, `fallback_source` |
| `unmapped_array` | arreglo | modelos de la fuente no convertidos: `block`, `frame`, `reason`, `count`, `units` (informativo) |
| `network_repair_array` | arreglo | reparaciones de datos del caso de red: `element` (line/bus/generator/demand), `uid`, `name`, `kind` (`z_floor`, `outside_island`, `missing_impedance_tie`, ...), `detail` (informativo; ninguna reparación es silenciosa) |

`options.unmodeled_generator`: a generator without a machine (except the
slack bus, which is an infinite bus) is an error (`"error"`, the default)
or a fixed injection at its power-flow value (`"constant_power"`,
`"constant_current"`, `"constant_impedance"`).  The importers write the
chosen policy and the list of affected units goes into their report.

A `constant_power` injection fixes P **and** Q: the unit, which regulated
voltage in the power flow (PV), gives no voltage support in the
simulation.  With machines without AVR the operating point can be
statically unstable: in the CEN's SEN (65 % of the generation without a
model) the state matrix has a real eigenvalue +1.28 1/s (a nearly rigid
mode coupled to |V|), which disappears with `constant_current` or
`constant_impedance`.  `validate_case` warns
(`share.unmodeled_constant_power`) when the unmodeled units exceed 20 % of
the scheduled MW with `constant_power`; as long as there are no inverter
models (REGC_A) for them, `constant_current` is advisable.  The common
angular mode stays neutral (eigenvalue 0) under any policy: this is pinned
by `test_rotation_invariance.cpp` for every device.

`fallback_params` lists the parameters that do **not** come from the
primary source (DGS / dyr) but from `fallback_source` (CEN Infotécnica
data sheet, literature): they are flagged, never silently mixed in.

## Models

| Array | PSS/E model | Parameters (CON order) |
|---|---|---|
| `gencls_array` | GENCLS | `h d` (+ `mbase ra xdp swing`) |
| `genrou_array` | GENROU | `td0p td0pp tq0p tq0pp h d xd xq xdp xqp xdpp xl s10 s12` (+ `mbase ra swing`) |
| `gensal_array` | GENSAL | `td0p td0pp tq0pp h d xd xq xdp xdpp xl s10 s12` (+ `mbase ra swing`) |
| `sixth_array` | (TOPS / PowerFactory 6th order) | `h d xd xq xdp xqp xdpp td0p tq0p td0pp tq0pp` |
| `regca_array` | REGCA1 (WECC REGC_A) | ICON `lvplsw`; `tg rrpwr brkpt zerox lvpl1 volim lvpnt1 lvpnt0 iolim tfltr khv iqrmax iqrmin accel` (+ `mbase`) |
| `regcb_array` | WECC REGC_B (EPRI 3002027129 Fig. 4-2) | `rrpwr tg tfltr iqrmax iqrmin xe re te imax` (+ `mbase rateflg dqflag frame` `terminal`/`pll`, `kppll kipll wmax wmin vdip`) |
| `regcc_array` | WECC REGC_C (EPRI 3002027129 Fig. 4-3) | `rrpwr tfltr iqrmax iqrmin xe re te imax kip kii kppll kipll wmax wmin vdip` (+ `mbase rateflg dqflag t_track`) |
| `regfma1_array` | REGFMA1 (WECC REGFM_A1, GFM con droop) | ICON `qvflag vflag`; `re xl mp mq tpf tqf tvf emax emin kpv kiv pmax pmin kppmax kipmax qmax qmin kpqmax kiqmax imax` (+ `mbase current_limiter t_track`) |
| `regfmb1_array` | REGFM_B1 (WECC, GFM máquina síncrona virtual) | ICON `omegaflag vdrpflag qvflag pqflag fflag esflag`; `re xl mq kpv kiv mp dwmax dwmin kppll kipll dwpllmax dwpllmin tp h d1 d2 wd imaxss kf ki imaxf tpf tqf tvf tif ke vpllfrz` (+ `mbase t_track`) |
| `dvoc_array` | dVOC (oscilador virtual despachable) | `re xl eta alpha kappa imax` (+ `mbase current_limiter`) |
| `reeca_array` | REECA1 (WECC REEC_A) | ICON `pfflag vflag qflag pflag pqflag`; `vdip vup trv dbd1 dbd2 kqv iqh1 iql1 vref0 iqfrz thld thld2 tp qmax qmin vmax vmin kqp kqi kvp kvi vref1 tiq dpmax dpmin pmax pmin imax tpord vq1..vq4 iq1..iq4 vp1..vp4 ip1..ip4` (+ `tpfilt t_track exit_hyst rate_convention`) |
| `reecb_array` | REECB1 (WECC REEC_B) | ICON `pfflag vflag qflag pqflag`; `vdip vup trv dbd1 dbd2 kqv iqh1 iql1 vref0 tp qmax qmin vmax vmin kqp kqi kvp kvi tiq dpmax dpmin pmax pmin imax tpord` (+ `tpfilt t_track exit_hyst rate_convention`) |
| `reecc_array` | WECC REEC_C (BESS, EPRI 3002027129 Fig. 4-7) | los campos de `reeca_array` sin `pflag iqfrz thld thld2`, más `t socini socmax socmin` |
| `reecd_array` | WECC REEC_D (EPRI 3002027129 Fig. 4-8; con REGC_B/C) | los de `reeca_array` sin VDL de 4 puntos, más `vcmpflag rc xc kc tr1 ke vblkl vblkh tblkdelay baseload`, VDL de 10 puntos `vq iq vp ip` (arreglos) |
| `repca_array` | REPCA1 (WECC REPC_A) | `generator`, `reec` [uids], `share` equal / init, `busr`, `line`, `line_end`; ICON `vcflag refflag fflag`; `tfltr kp ki tft tfv vfrz rc xc kc emax emin dbd1 dbd2 qmax qmin kpg kig tp fdbd1 fdbd2 femax femin pmax pmin tg ddn dup vref` (+ `tf_meter t_track exit_hyst`) |
| `sexs_array` | SEXS | `ta_tb tb k te emin emax` |
| `ieeet1_array` | IEEET1 | `tr ka ta vrmax vrmin ke te kf tf switch e1 se1 e2 se2`; or `sat_a sat_b` (SE = A·e^(B·Efd), PowerFactory's `avr_IEEET1S`) |
| `esst1a_array` | ESST1A | ICON `uel vos`; `tr vimax vimin tc tb tc1 tb1 ka ta vamax vamin vrmax vrmin kc kf tf klr ilr` |
| `esst4b_array` | ESST4B | `tr kpr kir vrmax vrmin ta kpm kim vmmax vmmin kg kp ki vbmax kc xl thetap` |
| `esac7b_array` | ESAC7B | `tr kpr kir kdr tdr vrmax vrmin kpa kia vamax vamin kp kl te kc kd ke kf1 kf2 kf3 tf3 vemin vfemax e1 se1 e2 se2` |
| `esac8b_array` | ESAC8B | `tr kpr kir kdr tdr vpidmax vpidmin ka ta vrmax vrmin te kc kd ke e1 se1 e2 se2 vfemax vemin` (opcionales `vpidmax vpidmin kc kd vfemax vemin`: forma PSS/E 2005 sin ellos) |
| `esdc1a_array` | ESDC1A | `tr ka ta tb tc vrmax vrmin ke te kf tf1 switch e1 se1 e2 se2` (KE y VRMAX explícitos, ≠ 0) |
| `esac1a_array` | ESAC1A | `tr tb tc ka ta vamax vamin te kf tf kc kd ke e1 se1 e2 se2 vrmax vrmin` |
| `exac1_array` | EXAC1 | `tr tb tc ka ta vrmax vrmin te kf tf kc kd ke e1 se1 e2 se2` |
| `exac2_array` | EXAC2 | `tr tb tc ka ta vamax vamin kb vrmax vrmin te kl kh kf tf kc kd ke vlr e1 se1 e2 se2` |
| `scrx_array` | SCRX | `ta_tb tb k te emin emax`; ICON `cswitch` (0 alimentada de barra, 1 independiente), `rc_rfd` |
| `tgov1_array` | TGOV1 | `r t1 vmax vmin t2 t3 dt` |
| `gast_array` | GAST | `r t1 t2 t3 at kt vmax vmin dturb` |
| `hygov_array` | HYGOV | `r_perm r_temp tr tf tg velm gmax gmin tw at dturb qnl` (R y r de PSS/E) |
| `ggov1_array` | GGOV1 | ICON `rselect flag`; `r tpelec maxerr minerr kpgov kigov kdgov tdgov vmax vmin tact kturb wfnl tb tc teng tfload kpload kiload ldref dm ropen rclose kimw aset ka ta trate db tsa tsb rup rdown delt`; opción `load_limiter` (`pss_e` \| `nonwindup`) |
| `pidgov_array` | PIDGOV | ICON `feedback_flag` (0 Pe, 1 compuerta); `rperm treg kp ki kd ta tb dturb g0 g1 p1 g2 p2 p3 gmax gmin atw tw velmax velmin` |
| `ieeeg3_array` | IEEEG3 | `tg tp uo uc pmax pmin sigma delta tr tw a11 a13 a21 a23` (CON de PSS/E en orden; σ, δ como `sigma`, `delta`) |
| `ieeeg1_array` | IEEEG1 | ICON `ibus2 im2`; `k t1 t2 t3 uo uc pmax pmin t4 k1 k2 t5 k3 k4 t6 k5 k6 t7 k7 k8` |
| `tgov5_array` | TGOV5 | `k t1 t2 t3 uo uc vmax vmin t4 k1 k2 t5 k3 k4 t6 k5 k6 t7 k7 k8 k9 k10 k11 k12 k13 k14 rmax rmin lmax lmin c1 c2 c3 b cb ki ti tr tr1 cmax cmin td tf tw tmw kl kmw dpe` (PSS/E CONs, machine base) |
| `stab1_array` | STAB1 | `k_t t t1_t3 t3 t2_t4 t4 hlim` |
| `ieeest_array` | IEEEST | ICON `ics ib`; `a1 … a6 t1 … t6 ks lsmax lsmin vcu vcl` |
| `pss1a_array` | PSS1A | ICON `ics ib`; `a1 a2 t1 … t6 ks vstmax vstmin vcu vcl` |
| `pss2a_array` | PSS2A, PSS2B | ICON `ics1 ib1 ics2 ib2 m n`; `tw1 tw2 t6 tw3 tw4 t7 ks2 ks3 t8 t9 ks1 t1 t2 t3 t4 vstmax vstmin`; PSS2B: `t10 t11 vsi1max vsi1min vsi2max vsi2min` |
| `zip_load_array` | — (PSS/E carga ZIP, PQBRAK) | `demand pz pi pp qz qi qp`; opcional `pq_break` (`hard` \| `smooth`) |
| `exp_load_array` | — (PowerFactory carga general, PSAT/ANDES FLoad) | `demand np nq`; opcionales `kpf kqf frequency_form tf vlow vhigh` |
| `exp_recovery_load_array` | — (PSAT Exload, OpenIPSL ExponentialRecovery; Karlsson-Hill) | `demand tp tq alpha_s alpha_t beta_s beta_t`; opcional `vlow` (0.7) |
| `ltc_array` | cambiador de tomas bajo carga (RAMSES LTC2, OpenIPSL Generic.ULTC) | `line v_set deadband tap_min tap_max tap_step delay_first`; opcionales `bus` (controlada; por omisión `bus_b`) `delay_next direction timer v_block` ([ltc-shunts.md](ltc-shunts.md)) |
| `switched_shunt_array` | condensador / reactor conmutable (MSC / MSR) | `bus b_step steps v_low v_high delay_first`; opcionales `controlled_bus steps_on delay_next timer` ([ltc-shunts.md](ltc-shunts.md)) |
| `cmpldw_array` | CMPLDW (WECC, carga compuesta) | `demand`; nombres de PSLF: `mva bss rfdr xfdr fb xxf tfixhs tfixls ltc tmin tmax step vmin vmax tdel ttap rcmp xcmp fma fmb fmc fmd fel pfel vd1 vd2 frcel pfs p1e p1c p2e p2c pfrq q1e q1c q2e q2c qfrq` + motores A/B/C (`mtpa lfma rsa lsa lpa lppa tpoa tppoa ha etrqa vtr1a ttr1a ftr1a vrc1a trc1a vtr2a ttr2a ftr2a vrc2a trc2a`, ídem `b`, `c`) + motor D (`mtpd lfmd comppf vstall rstall xstall tstall frst vrst trst fuvr vtr1d ttr1d vtr2d ttr2d vc1off vc2off vc1on vc2on tth th1t th2t tv`) (+ `tf_meter t_track`) |
| `oel2c_array` | OEL2C (IEEE 421.5-2016) | `generator`, `position` (1 suma, 2 compuerta LV); `kscale troel kact itfpu iinst ilim c1 k1 c2 k2 vinvmax vinvmin fixedru fixedrd tfcl tmax tmin kfb krd kru kzru taoel kpoel kioel kdoel tdoel voelmax1 voelmin1 voelmax2 voelmin2 voelmax3 voelmin3 tc1oel tb1oel tc2oel tb2oel` (opcional `sw1`; `ireset` sin modelar) |
| `uel1_array` | UEL1 (IEEE 421.5-2016) | `generator`, `position` (1 suma, 2 compuerta HV); `kuc kur vucmax vurmax kul kui vuimax vuimin tu1 tu2 tu3 tu4` (`kuf` sin modelar) |
| `uel2c_array` | UEL2C (IEEE 421.5-2016) | `generator`, `position`; `tuv vbias k1 k2 tup tuq tqref p1..p7 q1..q7` (2 a 7 puntos) `sw1 kfix tadj xq kul kui vuimax vuimin tu1..tu4 vuelmax1 vuelmin1 vuelmax2 vuelmin2` (`kuf`, `kfb` sin modelar) |
| `scl1c_array` | SCL1C (IEEE 421.5-2016) | `generator` (solo punto de suma); `isclim k iqmin vscldb sw1 sw2 tdscl tinv tit tqscl kpoex kioex kpuex kiuex vsclmax vsclmin` |
| `csvgn1_array` | CSVGN1 (compensador estático, SVC) | `generator k t1 t2 t3 t4 t5 rmin vmax vmin cbase`; opcional `mbase` (Mvar del reactor; por omisión la base del sistema) |
| `vsc_hvdc_array` | enlace VSC-HVDC de dos terminales (Dynawo HvdcVsc, CIGRE TB 604) | `generator_a generator_b c_dc_a c_dc_b in kp_p ki_p kp_dc ki_dc kp_ac ki_ac`; opcionales `p_end sbase r_dc l_dc vdc_ref ipmax priority` y el resto en [hvdc.md](hvdc.md) |
| `lcc_hvdc_array` | enlace LCC-HVDC de dos terminales (PSS/E CDC4T / CDC6T, Kundur cap. 10) | `generator_r generator_i l_dc kp_r ki_r kp_i ki_i`; opcionales `sbase r_dc vd0_r vd0_i dx_r dx_i alpha_min alpha_max gamma_min gamma_max margin mode` VDCOL, falla de conmutación y filtros en [hvdc.md](hvdc.md) |
| `playback_array` | fuente de reproducción (PSS/E PLAYINGEN, archivo de medición de PowerFactory) | `generator` y la serie: en línea `time` + `vm` / `va` / `f`, o `file` (CSV / Parquet, columnas `time_column vm_column va_column f_column`, por omisión `t vm va f`); opcionales `angle_unit v_base f_nominal magnitude t_offset max_step` (docs/validacion-eventos.md) |
| `cim5_array` | CIM5 (PSAT/ANDES Motor5, Motor3) | `demand ra xa xm r1 x1 h`; opcionales `it r2 x2 mbase pmult d c1 c2 c3` (sin modelar, aviso: `e1 se1 e2 se2 vi ti tb tnom`) |

**Limitadores de excitación** (`oel2c_array`, `uel1_array`, `uel2c_array`,
`scl1c_array`; IEEE 421.5-2016, grafos de bloques): se enganchan a la
excitatriz del `generator` (una por rol y máquina; sin excitatriz es un
error `ref.exciter`).  `position` = 1 suma la salida al error del AVR,
2 la lleva a la compuerta HV (UEL) / LV (OEL) de la excitatriz.  Un caso
sin limitadores da exactamente las trayectorias de antes.  Ecuaciones,
acoplamiento por excitatriz y validación en
[`limitadores-excitacion.md`](limitadores-excitacion.md).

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
0.14 rad.

**HYGOV** (PSS/E hydro turbine governor; same structure as OpenIPSL's
HYGOV, verified against PSS/E): e = nref − Δω − R·c, filter `tf`, PI
(1 + `tr`·s)/(`r_temp`·`tr`·s) whose rate is limited by `velm` and whose
output c (desired gate) is bounded by `gmin`/`gmax` (non-windup), servo
`tg` → gate opening g, water column `tw`·q' = 1 − (q/g)², and
Pm = `at`·(q/g)²·(q − `qnl`) − `dturb`·Δω·g in p.u. of `mbase`.  It is
initialized from Pm0 with h = 1: q0 = g0 = c0 = Pm0/`at` + `qnl`,
nref = R·c0.  States `<name>.x`, `.c`, `.g`, `.q` and the output `.pm`.
Validated against the PSS/E results of test 31 of
PowerSimulationsDynamics (`cases/psse_hygov`).  ANDES 2.0 (`HYGOV`)
differs: its integrator has gain 1 instead of 1/(r·Tr); in WECC 240
(25 HYGOV) the effect of HYGOV on the angles differs
from ANDES by at most 0.57°.

**IEEEST** (PSS/E IEEE stabilizer, declared as a block graph): input
according to `ics` (1 speed, 2 bus frequency deviation —the shared meter,
0.02 s filter—, 3 electrical power, 4 accelerating power, 5 terminal
voltage; 6, dV/dt, is not modeled; nor is remote `ib`), filter (1 + `a5`
s + `a6` s²)/((1 + `a1` s + `a2` s²)(1 + `a3` s + `a4` s²)) as two
biquads, lead-lag (1 + `t1` s)(1 + `t3` s)/((1 + `t2` s)(1 + `t4` s)),
washout `ks`·`t5` s/(1 + `t6` s), limits `lsmin`/`lsmax` and cutoff to 0
when VCT > `vcu` or VCT < `vcl` (0: no cutoff).  The output enters the
exciter's VS.  The validator requires proper transfer functions.
Validated against PSS/E (test 30 of PowerSimulationsDynamics, with and
without filter; `cases/psse_ieeest`).  ANDES 2.0 differs when `a4` = 0: it
cancels the whole second biquad (y = u), numerator 1 + `a5` s + `a6` s²
included; with the WECC 240 data (`a3` = `a4` = 0, `a5`, `a6` ≠ 0) this
brings the angle difference to 18° (2.4° with `a5` = `a6` = 0 in both).

**ESST4B** (excitatriz estática IEEE 421.5 ST4B de PSS/E, grafo de
bloques): filtro `tr` de |Vt|, PI `kpr` + `kir`/s acotado a
[`vrmin`, `vrmax`] (sin windup, 421.5 §E.7), atraso `ta`, lazo interno PI
`kpm` + `kim`/s sobre (salida del atraso − `kg`·Efd) acotado a
[`vmmin`, `vmmax`], y Efd = VM·VB con VB = min(VE·FEX(IN), `vbmax`),
fuente compuesta VE = |`kp`·e^(j·`thetap`)·Vt + j(`ki` + `kp`·e^(j·`thetap`)·`xl`)·It|
(Vt de la red, It en base de la máquina; `thetap` en grados) e
IN = `kc`·IFD/VE.  FEX es la función de carga del rectificador de IEEE
421.5-2016 (bloque `rectifier_fex`: 1 para IN ≤ 0, 0 desde IN ≥ 1 con un
aviso una vez por dispositivo).  La compuerta LV del OEL va tras el PI
interno (VM) y VUEL / VOEL de punto de suma entran al sumador de error
([`limitadores-excitacion.md`](limitadores-excitacion.md)).  Necesita
una máquina con corriente de campo (GENROU, GENSAL, sexto orden; no
GENCLS).  Validado contra el ESST4B de OpenIPSL (`PSSE.ES.ESST4B`,
verificado contra PSS/E) en su SMIB de prueba, simulado con
OpenModelica 1.27.1 (`cases/openipsl_esst4b`).  ANDES 2.0 (`ESST4B`)
difiere: VE es un servicio sin derivada en el jacobiano, agrega un
límite `VGMAX` al lazo `kg` y omite la compuerta OEL.

**PSS2A / PSS2B** (IEEE 421.5 dual-input stabilizer, block graph; a PSS2B
is a `pss2a_array` record with its fields
`t10 t11 vsi1max vsi1min vsi2max vsi2min`): inputs according to `ics1` /
`ics2` (IEEEST codes; remote `ib1`/`ib2` not supported), PSS2B input
limits, two washouts sT/(1 + sT) per input (T = 0: omitted), 1/(1 + s`t6`)
on input 1 and `ks2`/(1 + s`t7`) on input 2; ramp-tracking filter
[(1 + s`t8`)/(1 + s`t9`)^`m`]^`n` (`m`·`n` ≤ 8, in four second-order
sections) on input 1 + `ks3`·input 2, minus input 2, `ks1`, lead-lags
`t1`/`t2`, `t3`/`t4` and (PSS2B) `t10`/`t11`, limits `vstmin`/`vstmax`.
Validated against the PSS/E results of tests 52 (PSS2A) and 53 (PSS2B) of
PowerSimulationsDynamics (`cases/psse_pss2a`).  PSD differs with
`t7` = 0: it replaces the whole `ks2`/(1 + s`t7`) block with 1 (its bypass
convention); here, as in OpenIPSL's PSS2B verified against PSS/E, a lag
with T = 0 is the gain `ks2`.

**GENROU / GENSAL without dampers**: X'' = X' with T'' = 999 (or any
T'' > T') is the PSS/E convention for "no damper winding"; the damper
state is decoupled exactly (its weights (X' − X'')/(X' − Xl)² and
(X'' − Xl)/(X' − Xl) are 0 and 1), and `--check` gives a
`degenerate.damper` warning instead of the `range.order` error.

**GGOV1** (GE general governor-turbine, PSS/E GGOV1; block graph): droop
`r` on filtered Pe (`rselect` 1), the FSR output (−1) or the valve stroke
(−2), or isochronous (0); speed PI (FSRN), exhaust-temperature load
limiter (FSRT), acceleration limiter (FSRA), minimum gate, valve with rate
limits `ropen`/`rclose` and position limits `vmin`/`vmax`, turbine
`kturb`·(Wf − `wfnl`), lead-lag `tc`/`tb`, `dm`·ω.  Two documented
differences from PSS/E: (1) PSS/E computes FSRA = FSR(previous step) +
`ka`·`delt`·(`aset` − dω/dt), a discrete form; here the previous-step FSR
is FSR delayed by `delt` s, so that with the limiter active
FSR' = `ka`(`aset` − dω/dt) (the continuous form of GE PSLF), within
O(`delt`) of PSS/E (the OpenIPSL form is an algebraic loop with no
solution when the limiter acts); (2) `load_limiter` = `pss_e` (the
default) lets the load-limiter integrator saturate upwards as in PSS/E
and OpenIPSL (FSRT stays at 1 while it does not act); `nonwindup` uses
the IEEE 421.5 non-windup PI.  Options modeled according to the SEN
census (51 GGOV1 units in Infotécnica, only 4 with a parameter document):
`trate` > 0 (2 of the 4: TER Cardones U1 154.95 MW, TER Los Guindos U2
165 MW; turbine power in MW, `machine.mbase`), `kimw` ≠ 0 (1 of 4: Los
Guindos U2, 0.002; MW loop with Pmwset = Pe0, requires `r` > 0) and
`kdgov` ≠ 0 (derivative `kdgov`·s/(1 + s·`tdgov`); 0 in all 4, but the
derivative initialization already exists).  Not modeled (a `--check`
error, never a silent change): `teng` > 0 and `dm` < 0 — they are 0 in
the 4 documented units, i.e. "no SEN evidence", not "not used" (47 of 51
units have no document); `rup`/`rdown` are ignored (warning; OpenIPSL
does not use them either).  The acceleration limiter (FSRA) is not
validated against any reference (the OpenIPSL test does not activate
it).  Validated against OpenIPSL `PSSE.TG.GGOV1` (verified against PSS/E)
with `teng` = 0 (`cases/openipsl_ggov1`).

**ESAC7B** (IEEE 421.5-2016 AC7B; graph): voltage PID (KPR + KIR/s +
KDR·s/(1 + s·TDR), non-windup PI plus derivative, clipped to
[VRMIN, VRMAX]) → − KF1·EFD − KF2·VFE → non-windup PI (KPA, KIA)
[VAMIN, VAMAX] → × KP·VT, with floor −KL·VFE (as OpenIPSL) → rotating
exciter TE·VE' = I − (KE + SE(VE))·VE − KD·IFD with VE in
[VEMIN, (VFEMAX − KD·IFD)/(KE + SE(VE))] (exact variable limit) → EFD
= VE·FEX(KC·IFD/VE); feedback KF3·s/(1 + s·TF3) of VFE.  Documented
difference: OpenIPSL's PID resets its integrator at the limit; here it is
the 421.5 non-windup PI.  Compared with OpenIPSL `PSSE.ES.AC7B` (not
marked verified; `cases/openipsl_esac7b`).

**OpenIPSL ola 1** (grafos; detalle y errores en
[`openipsl-coverage.md`](openipsl-coverage.md), casos
`cases/openipsl_psse`):

- **ESST1A** (IEEE 421.5 ST1A): retardo TR → Vref − Vc + VOTHSG (VOS = 1)
  − KF·s/(1 + s·TF)·VF → recorte [VIMIN, VIMAX] → adelantos-atrasos (TC,
  TB), (TC1, TB1) → KA/(1 + s·TA) sin windup [VAMIN, VAMAX] → VF = VA +
  VOTHSG (VOS = 2) − KLR·max(0, IFD − ILR) → EFD = recorte(VF, VT·VRMIN,
  VT·VRMAX − KC·IFD).  UEL (`uel` 1 suma, 2 compuerta tras VI, 3 tras
  VF) y OEL (compuerta LV tras VF): ver
  [`limitadores-excitacion.md`](limitadores-excitacion.md); sin
  limitador las compuertas quedan abiertas.
- **ESAC8B** (IEEE 421.5-2016 AC8B): PID [VPIDMIN, VPIDMAX] → KA/(1 +
  s·TA) [VRMIN, VRMAX] → excitatriz rotativa con VE en [VEMIN, (VFEMAX −
  KD·IFD)/(KE + SE(VE))] → EFD = VE·FEX(KC·IFD/VE).
- **ESDC1A** (IEEE 421.5 DC1A): KA/(1 + s·TA) sin windup [VRMIN, VRMAX] →
  excitatriz CC TE·EFD' = VR − (KE + SE(EFD))·EFD, EFD ≥ 0;
  realimentación KF·s/(1 + s·TF1) de EFD.  KE = 0 / VRMAX = 0 (valores
  que PSS/E calcula al inicializar) se rechazan: darlos explícitos.
- **ESAC1A / EXAC1 / EXAC2** (AC1A, AC1 y AC2 de IEEE): KA/(1 + s·TA)
  [VAMIN, VAMAX] (AC1A, AC2) o [VRMIN, VRMAX] (AC1) → (AC2: mín(VA −
  KH·VFE, KL·(VLR − VFE))·KB) → recorte [VRMIN, VRMAX] → excitatriz
  rotativa TE·VE' = VR − VFE, VFE = (KE + SE(VE))·VE + KD·IFD, VE ≥ 0 →
  EFD = VE·FEX(KC·IFD/VE); realimentación KF·s/(1 + s·TF) de VFE.
- **SCRX**: adelanto-atraso TA/TB → K/(1 + s·TE) sin windup [EMIN, EMAX]
  → × VT (CSWITCH = 0) → con IFD < 0 y `rc_rfd` > 0 (crowbar), EFD =
  −rc/rfd·IFD; con `rc_rfd` = 0 la excitatriz admite corriente de campo
  negativa y EFD sigue al regulador (el SCRX de OpenIPSL da 0 ahí).
- **GAST**: compuerta LV de Pref − Δω/R y del límite de carga AT +
  KT·(AT − x3) → 1/(1 + s·T1) sin windup [VMIN, VMAX] → 1/(1 + s·T2) →
  Pm = x2 − DTURB·Δω; x3 = 1/(1 + s·T3) de x2.
- **PSS1A** (IEEE 421.5 PSS1A): el grafo de IEEEST con A3..A6 = 0.

**PIDGOV** (PSS/E PIDGOV; grafo): Rperm·(Pref − Pe o compuerta) por
1/(1 + s·Treg), menos Δω → PI (Kp, Ki) y Kd·s/(1 + s·Ta) → lags Ta →
servo de compuerta (x − g)/Tb con velocidad [Velmin, Velmax] y posición
no saturable [Gmin, Gmax] → curva compuerta-potencia de 3 tramos (G0,
0), (G1, P1), (G2, P2), (1, P3) → columna de agua (1 − s·Tz)/(1 +
s·Tz/2), Tz = Atw·Tw → Pm − Dturb·Δω.  Comparado solo con
PowerSimulationsDynamics.jl (prueba 58: PSD no publica resultados de
PSS/E para PIDGOV; `cases/psd_pidgov`).  PSD entrega el torque Pm/ω.

**IEEEG3** (PSS/E IEEEG3; grafo): el regulador mecánico-hidráulico del
informe del comité IEEE de 1973 ("Dynamic models for steam and hydro
turbines in power system studies", IEEE Trans. PAS-92, pp. 1904-1915)
tal como lo dibuja la Model Library de PSS/E.  Pref − Δω − (σ·g +
δ·TR·s/(1 + s·TR)·g) → servo piloto 1/(TG·(1 + s·TP)), cuya salida (la
velocidad de compuerta) es no saturable en [UC, UO] → compuerta g = 1/s
no saturable en [PMIN, PMAX] → columna de agua a23·(1 + (a11 −
a13·a21/a23)·s·TW)/(1 + a11·s·TW) → PMECH.  Estados: `servo`, `gate`,
`xd` (estatismo transitorio), `xw` (columna de agua), y `pm`.  Régimen:
g0 = Pm0/a23, Pref = σ·g0; ganancia estática a23/σ.  La columna de agua
es la turbina linealizada del informe (q = a11·h + a13·g, P = a21·h +
a23·g, h = −TW·s·q); la turbina ideal sin pérdidas (a11 0.5, a13 1, a21
1.5, a23 1) da (1 − s·TW)/(1 + s·TW/2), y con a13·a21/a11 > a23 PMECH
cae al abrir la compuerta (fase no mínima).  σ = 0 (isócrono) se
acepta; σ = δ = 0 no (sin realimentación).  OpenIPSL no tiene IEEEG3:
validado contra la función de transferencia analítica (etiqueta
`analytic`, `test_ieeeg3.cpp`).  Ejemplo (Kundur G4 hidráulica,
`cases/kundur_k2a/k2a_hydro_ieeeg3.dyn.json`):

```json
"ieeeg3_array": [
  {"uid": 1, "name": "G4.gov", "generator": 4,
   "tg": 0.05, "tp": 0.04, "uo": 0.1, "uc": -0.1,
   "pmax": 1.0, "pmin": 0.0, "sigma": 0.05, "delta": 0.3,
   "tr": 5.0, "tw": 1.0,
   "a11": 0.5, "a13": 1.0, "a21": 1.5, "a23": 1.0}
]
```

**IEEEG1** (PSS/E IEEEG1): K(1 + s·T2)/(1 + s·T1) de Δω, servo 1/T3
con velocidad [UC, UO] y posición no saturable [PMIN, PMAX], lags T4…T7,
Pm = K1·y4 + K3·y5 + K5·y6 + K7·y7.  Dos implementaciones con las mismas
ecuaciones: la escrita a mano (`options.ieeeg1_engine` = `native`, por
omisión) y su grafo (`graph`), iguales en las trayectorias de WECC 179
(`test_ieeeg1.cpp`).

**TGOV5** (PSS/E TGOV5, IEEE PES-TR1 2013 Fig. 2-10; graph): the IEEEG1
turbine with steam flow ms = lag T4 of x·PT; boiler CB·PD' =
fuel − ms, PT = PD − ms²·(C1 − K9·PD); coordinated control: Desired
MW = Pref − B·Δω, Po = integrator K14 with rate [RMIN, RMAX] and limits
[LMIN, LMAX] of Desired MW − (C2 + K12·PSP·Po)·band(PE) −
KMW·Pe/(1 + s·TMW) − KL·Po; pressure PSP = K13·Pref + C3, PE = PSP − PT
(deadband ±ΔPE only towards the coordinated correction); pressure
controller KI(1 + s·TI)(1 + s·TR)/(s(1 + s·TR1)) = (1 + s·TR)/(1 + s·TR1)
followed by the non-windup PI KI·TI + KI/s in [CMIN, CMAX]; fuel
(control + K11·Desired MW + K10·ms)·e^(−s·TD)/((1 + s·TF)(1 + s·TW)).
Pref = "MW demand" (a `reference_change` with `ref` = `pref` moves it).
Differences and assumptions:

- **delay TD**: Padé 2/2 (1 − s·TD/2 + s²·TD²/12)/(1 + s·TD/2 +
  s²·TD²/12), exact in gain, good phase up to ω·TD ≈ 3; TD = 0 cancels it
  exactly (order 0, no s²·0 terms).  Warning if TD > 1/5 of the simulated
  window.  An exact delay would be an engine core feature (future).  In
  the CTA (TD = 5 s, TF = 140 s) the fuel dynamics are below
  1/(2π·TF) ≈ 1 mHz: ω·TD ≈ 0.03.
- **Δf** of the bias B is the machine's Δω.
- **steady state**: it is closed by the boiler (PT0 = PSP0, the pressure
  PI at rest); it is solved by the graph engine's steady-state Newton.
  With K13·KL ≠ 0, PT0 is a root of PT² − (C3 + K13·KMW·Pe0)·PT −
  K13·KL·ms0 = 0: with K13·KL > 0 there is exactly one positive root
  (product of roots −K13·KL·ms0 < 0); K13·KL < 0 is rejected (two
  possible positive roots); LMIN ≥ 0 ensures Po0 > 0, i.e. PT0 > 0
  (Po0 = ms0/PT0).  KI > 0 and K14 > 0 are mandatory (without them PT0 or
  Po0 are undetermined); TR > 0 requires TR1 > 0.
- **second output** (K2, K4, K6, K8, low-pressure shaft): not supported
  (warning, that power is discarded), as in IEEEG1.

### Validation labels

Each model in the registry (`schema/registry.json`, field `validation`)
states what it was validated against:

| label | meaning | models |
|---|---|---|
| `pss_e-verified` | trayectorias de PSS/E (resultados que publica PowerSimulationsDynamics) | GENCLS, GENROU, SEXS, CSVGN1, HYGOV, IEEEST, PSS2A/PSS2B; REGFM_A1 (resultados de PSS/E 36.4 publicados por PNNL, y además OpenIPSL) |
| `openipsl-verified` | modelo de OpenIPSL marcado `VerifiedModel` (verificado contra PSS/E), corrido en OpenModelica | ESST4B, GGOV1, GENROE, GENSAE, ESST1A, ESDC1A, ESAC1A, EXAC1, EXAC2, SCRX, GAST |
| `openipsl-unverified` | modelo de OpenIPSL sin esa marca (PSS1A: la prueba IEEEST con A3..A6 = 0) | ESAC7B, ESAC8B, PSS1A |
| `psd-only` | solo la simulación de PowerSimulationsDynamics (sin resultados de PSS/E) | PIDGOV |
| `andes` | ANDES 2.0 | REGC_A, IEEEG1, EXP_LOAD, CIM5 |
| `dynawo` | trayectorias de Dynawo (RTE), cuyo modelo RTE validó contra Eurostag | VSC_HVDC |
| `analytic` | la función de transferencia analítica (respuesta al escalón con límites inactivos, ganancia estática, fase no mínima) y las pruebas de límites; sin trayectorias de referencia publicadas | IEEEG3 |
| `reduction-only` | solo la reducción exacta a otro modelo validado (sin comparación con gráficos publicados) | TGOV5 (reducción a IEEEG1; sin comparación con los gráficos de la CTA: `cases/cen_cta_tgov5`) |
| (vacía) | aún sin referencia externa | GENSAL, SIXTH, IEEET1, TGOV1, STAB1, REGFM_B1, dVOC, CMPLDW, REGC_B, REGC_C, REEC_C, REEC_D (casos `dynawo_weccpv_vsource` y `openipsl_reecc1` preparados; la etiqueta cuando se corran), … |

**Evento `reference_change`**: mueve la referencia de un controlador de
`generator`: `ref` = `vref` (la del excitador) o `pref` (la del
regulador de velocidad: Pref de TGOV1 / IEEEG1 / IEEEG3, nref de HYGOV; la de
un REEC sin control de planta), `ref` (Vref o Qref de un REPC_A, según
`refflag`) o `plant_pref` (Plant_pref de un REPC_A), `value`
nuevo (`mode` = `absolute`, por omisión) o un escalón sobre el actual
(`mode` = `delta`) [p.u.].  Sirve a dispositivos de grafo y propios; un
generador sin controlador con esa referencia es un error de
construcción (`--check` lo informa), nunca un evento que no hace nada.

**Rampas de referencia**: un `reference_change` con `duration` > 0 [s]
lleva la referencia en línea recta desde su valor en `time` hasta
`value` en `duration` segundos (los convertidores formadores de red:
`pref`, `vref`, `qref`); un controlador sin rampas la rechaza (error
en la corrida), nunca la convierte en escalón.

**Eventos de la fuente ideal** (barra infinita: GENCLS con `h` = 0):
`source_voltage` lleva su |V| a `value` [p.u.] (ángulo igual),
`source_frequency` la hace girar a `value` [Hz] desde `time` (el ángulo
avanza 2π·(f − f_base)·(t − time), continuo) y `source_phase` salta su
ángulo en `value` [grados].  Son las pruebas de reproducción de las
especificaciones GFM (PNNL, NREL); en otra barra son un error.

**Convertidores formadores de red (GFM)**: `regfma1_array`
(WECC REGFM_A1: W. Du, Y. Liu, F. K. Tuffner, R. Huang, Z. Huang,
"Model Specification of Droop-Controlled Grid-Forming Inverters
(REGFM_A1)", PNNL, 2021; W. Du et al., IEEE Trans. Power Delivery
39(3):1736-1748, 2024), `regfmb1_array` (WECC REGFM_B1: W. Du,
S. Achilles, D. Ramasubramanian et al., NREL/TP-5D00-90260,
UNIFI-2024-6-1, 2024, doi:10.2172/2376832) y `dvoc_array` (dVOC:
Colombino et al., IEEE TAC 64(11), 2019; Lu, Dhople, Johnson, IEEE
TPEL 37(9), 2022) son una fuente de tensión E∠δ detrás de `re` +
j·`xl` (p.u. de `mbase`) en la barra del generador, en el marco
síncrono de la red, con un limitador de corriente entre el mando del
control y la fuente: `clamp` (PSS/E REGFMA1, REGFM_B1 ec. 13: |I| =
Imax con el ángulo de la corriente sin límite), `virtual_resistor`
(Du 2024: una resistencia en serie tal que |re + R_e + j·xl| = |E −
V|/Imax) o `none`.  Reemplazan la máquina del generador (no llevan
REEC / REPC).  REGFM_A1: δ' = ω0·(mp·(Pref − Pf) + límites P) con los
limitadores PI de sobrecarga de P y Q, droop Q-V y PI de |V| (`vflag`)
dentro de [`emin`, `emax`].  REGFM_B1: ecuación de oscilación 2H·Δωm' =
Pref + droop − P − D1·(Δωm − ΔωPLL) − D2·washout, δIT' = ω0·(Δωm −
ΔωPLL) dentro de ±δmax = asin(`xl`·Imaxss) movidos por el lazo de
limitación de corriente activa (fig. 6, `ki`, `ke`, `esflag`), PLL con
congelamiento bajo `vpllfrz`, Emin / Emax de las ec. 10-11 con la
prioridad P/Q (`pqflag`, `kf`), filtros `tpf tqf tvf tif`.  dVOC (forma
polar de Dynawo): E' = η·E·[cos κ·(P*/v*² − P/E²) − sin κ·(Q/E² −
Q*/v*²)] + η·α·(1 − E²/v*²)·E, ωb·Δω = η·[cos κ·(Q/E² − Q*/v*²) + sin
κ·(P*/v*² − P/E²)]; con κ = π/2 es un droop P-f con mp = η/(ωb·v*²).
Los integradores con límite son x' = clip(k·u, (lo − x)/tt, (hi −
x)/tt), tt = `t_track` (1e-5 s).  Salidas en la trayectoria: `<gen>.p`,
`.q`, `.i` (|I|), `.w` (desviación de velocidad) y `.e` (|E|), en p.u.
de `mbase`.  Validación: `cases/pnnl_regfma1` (los siete casos de PNNL
contra PSS/E 36.4, y los mismos más las variantes con resistencia
virtual y sin limitador contra OpenIPSL en OpenModelica 1.27.1; errores
máximos en `cases/pnnl_regfma1/README.md`) y `test_gfm.cpp`.

**REGC_A** (interfaz convertidor-red de las ERNC, WECC REMTF 2014;
EPRI 3002006525, 2015): fuente de corriente controlada, sin máquina ni
PLL (la corriente se alinea con la tensión del borne, como en el modelo
fasorial de la WECC).  Estados `<gen>.ip`, `<gen>.iq` (retardo `tg`, con
límites de rampa `rrpwr` hacia arriba en Ip; en Iq `iqrmax` hacia arriba
sólo si Qgen0 > 0, `iqrmin` hacia abajo sólo si Qgen0 < 0) y
`<gen>.vf` (filtro `tfltr` de la LVPL).  Salidas: Ip·G(|V|) (G = 0 bajo
`lvpnt0`, lineal hasta 1 en `lvpnt1`) e Iq − `khv`·max(|V| − `volim`, 0)
acotada por `iolim`; S = |V|·(Ip + jIq) en p.u. de `mbase` (Iq > 0
inyecta reactivo).  LVPL (`lvplsw` = 1): límite superior sin windup del
estado Ip (como en PSS/E y ANDES), 0 bajo `zerox`, lineal hasta `lvpl1`
en `brkpt`, sin límite sobre `brkpt`; en el límite Ip lo sigue y lo
abandona cuando el retardo libre queda bajo él o el límite sube más
rápido que `rrpwr`.  `rrpwr`, `iqrmax` e `iqrmin` limitan dI/dt en p.u./s
(especificación WECC, `rate_convention: "wecc"`, por omisión); con
`"andes"` limitan Tg·dI/dt como ANDES REGCA1.  `options.converter_rate_convention`
sets the case default; the record's value prevails.  Each breakpoint is a
mode with its zero crossing (10 roots, no hysteresis).  Validated against
ANDES 2.0.0 (IEEE 14, fault at the converter bus): maximum error 2e-3 p.u.
in |V|, Ip and Vf.  Without an electrical controller (REEC_A/B) the
commands stay at their initial value; `accel` (PSS/E network solution
factor) is accepted and ignored (warning).  A generator with REGC_A
admits no exciter or governor.

**REEC_A** (electrical control of a REGC_A, WECC REMTF 2014; EPRI
3002006525): `generator` of the converter; flags 0/1 (pflag = 1 not
supported); Vref0 = 0 = the initial Vf.  `tpfilt` (0.02 s) filters Pref
with the dPmin/dPmax ramp limit; `rate_convention` "wecc" (the default,
dPref/dt) or "andes" (tpfilt·dPref/dt, as ANDES).  `t_track` (3e-5 s;
1e-6 s for strict-tolerance studies): tracking of the PI limits
(docs/model-blocks.md, `pi_vl`).  Thld/Thld2/Iqfrz are accepted with a
warning (`options.reec_thld: "error"` rejects them).  Validated against
OpenIPSL (`cases/openipsl_reeca1/README.md`, `openipsl-unverified`).

**REEC_B** (`reecb_array`, PSS/E REECB1): REEC_A without VDL1/VDL2,
Vref1, Thld/Thld2/Iqfrz or pflag; Iqinj is always added (also outside the
dip).  Only one electrical control (REEC_A or REEC_B) per converter.
Validated against OpenIPSL REECB1 (`cases/openipsl_reecb1/README.md`,
`openipsl-unverified`).

**REPC_A** (`repca_array`, PSS/E REPCA1): plant control of one or several
REEC_A / REEC_B (`reec`; empty = those of the generator itself; a REEC
with two REPCs is an error, in another island a warning).  It measures V
and the frequency of `busr` (by default the generator's bus) and the
power and current of the line `line` at its end `line_end` (by default
`bus_a`); `busr` ≠ `line_end` warns (`topology.measurement`).  Flags
`vcflag` (1: line drop compensation rc + j·xc; 0: droop kc), `refflag`
(1: V control; 0: Q control), `fflag` (1: P and frequency control).
`vref` = 0 (the default) resolves Vref at initialization; a value ≠ 0
must lie within the deadband [dbd1, dbd2] of the initial compensated
voltage (otherwise, an initialization error).  `reference_change` with
`ref` = `ref` (Vref or Qref) or `plant_pref`.  Validated against OpenIPSL
(`cases/openipsl_repca1/README.md`) and ANDES
(IEEE 14), `openipsl-unverified`;
differences in docs/model-blocks.md.

**Carga compuesta CMPLDW** (`cmpldw_array`; WECC MVWG, "WECC Composite
Load Model (CMPLDW) Specifications", 2015, y "WECC Dynamic Composite
Load Model (CMPLDW) Specifications", 2012; D. Kosterev et al., "Load
modeling in power system studies: WECC progress update", IEEE PES GM
2008; parámetros típicos de Q. Huang et al., arXiv:1708.00939,
apéndice): la demanda (P, Q del flujo de carga en la barra de
subestación) se reemplaza por un transformador de subestación con
compensación `bss` y tap fijo (LTC: el tap que lleva la barra de baja
a [`vmin`, `vmax`] se ajusta en la inicialización; durante la
simulación queda fijo, aviso `ignored.ltc_run`), un alimentador
`rfdr` + j`xfdr` con capacitores `fb` en el lado de la carga, y en la
barra de carga los motores trifásicos A, B, C (5º orden, CIM5 con
`ls lp lpp tpo tppo`, par Tm = T0·ω^`etrq`, dos etapas de relé de
subtensión `vtr1 ttr1 ftr1`, `vtr2 ttr2 ftr2`), el motor D monofásico de aire acondicionado
(curvas de desempeño de la especificación 2015 con sus coeficientes
fijos: sobre 0.86 p.u. P = P0, Q = Q'0 + 6·(V − 0.86)²; entre Vbrk y
0.86, P = P0 + 12·(0.86 − V)^3.2, Q = Q'0 + 11·(0.86 − V)^2.5; atascado
o bajo Vbrk, impedancia `rstall` + j`xstall`; atasco bajo `vstall` tras
`tstall` s, rearranque de
la fracción `frst` sobre `vrst` tras `trst` s, relé de subtensión
`vtr1d ttr1d vtr2d ttr2d` de la fracción `fuvr`, contactores entre
`vc2off`..`vc1off` (desconexión) y `vc1on`..`vc2on` (reconexión), y
protección térmica θ' = (|I|²·`rstall` − θ)/`tth` que desconecta entre
`th1t` y `th2t`), la carga electrónica (`fel`: cae linealmente entre
`vd1` y `vd2`, la fracción `frcel` se reconecta) y la carga estática ZIP
(`p1e`/`p1c`... con dependencia de frecuencia `pfreq qfreq`; bajo 0.5
p.u. es impedancia constante).  Los nodos internos (barra de baja y de
carga) son variables algebraicas del propio dispositivo; los
temporizadores de los relés son estados que avanzan a 1 s/s mientras se
cumple la condición, y su disparo es una raíz que fija el pestillo.  La
frecuencia (solo si `fmd` > 0 o `pfreq`/`qfreq` ≠ 0) se lee del medidor
compartido de la barra (`tf_meter`, 0.02 s).  Salidas: `<demanda>.p`,
`.q` (en la barra de subestación, p.u. de la base del sistema), `.vls`,
`.vld` (tensiones de baja y de carga), `.pd`, `.qd` (motor D) y los
estados `.ma.s`, `.md.vm`, `.md.tha`, `.el.vmin`.  No modelados (con
aviso): el LTC en simulación, la reconexión de los motores trifásicos
tras su relé (`ignored.reconnect`) y el atasco de tiempo inverso.
Validación: no hay resultados numéricos públicos de PSLF / PSS/E del
CMPLDW; `test_cmpldw.cpp` verifica cada componente contra su ecuación
(inicialización, curvas del motor D, umbrales de atasco y rearranque,
relés, contactores, protección térmica, la carga electrónica) y el
jacobiano por diferencias finitas; `cases/cmpldw_twobus` reproduce
cualitativamente la recuperación lenta de tensión (FIDVR) por atasco
del motor D.

**Carga ZIP** (`zip_load_array`): fracciones de impedancia, corriente y
potencia constantes de P y Q (cada trío suma 1).  Bajo `vlow` = 0.7
p.u. (PQBRAK de PSS/E) las fracciones de corriente constante pasan a
impedancia constante; las de potencia constante según `pq_break`:

- `"hard"` (por omisión): impedancia constante de inmediato, P = P0
  (|V|/vlow)²: I(V) es continua pero su derivada salta en vlow, sin raíz
  ni modo.  Dos ramas de solución algebraica cuya raíz queda en la otra
  región forman un pliegue no suave (cases/kundur_edac/collapse).
- `"smooth"`: la curva C¹ de PSS/E para la potencia constante bajo
  PQBRAK, en la forma de OpenIPSL (`Electrical.Loads.PSSE.Load`,
  `characteristic = 1`): P = P0·k(|V|/vlow), k(x) = 1 − 2(x − 1)² en
  [0.5, 1) y 2x² bajo 0.5 (impedancia constante); k y su derivada son
  continuas en 0.5 y 1.  PSS/E la llama elíptica sin publicar la
  fórmula; OpenIPSL la reproduce con estas dos parábolas.  Jacobiano
  analítico.

**Carga exponencial** (`exp_load_array`; IEEE Task Force on Load
Representation, IEEE Trans. PWRS 10(3), 1995): P = P0 (V/V0)^`np`·F(`kpf`,
Δf), Q = Q0 (V/V0)^`nq`·F(`kqf`, Δf), con F = 1 + k·Δf
(`frequency_form: "linear"`, por omisión, PowerFactory) o (1 + Δf)^k
(`"power"`, PSAT/ANDES).  Δf es la desviación de frecuencia de la barra
(washout del ángulo, `tf` = 0.02 s, la fórmula de `bus_frequency.hpp`;
solo si `kpf` o `kqf` ≠ 0), leída del medidor compartido de la barra
(ver abajo).  Bajo `vlow`
(0.7) la carga es impedancia constante (su valor en `vlow`; el cambio es
una raíz).  Con `vhigh` (opcional, > `vlow`; sin él no hay tramo
superior ni raíz) también sobre `vhigh`: impedancia constante con su
valor en `vhigh`, P = P(vhigh)·(V/vhigh)², otra raíz.  Es la banda
[udmin, udmax] de la carga general de PowerFactory.  El cambio es duro
en ambos umbrales: P y Q son continuas, su derivada en V salta.
`pq_break: smooth` de la carga ZIP no se aplica aquí: su curva C¹
(OpenIPSL PSSE.Load) está definida solo para la parte de potencia
constante bajo `vlow`.  Reemplaza el modelo de la demanda: una demanda tiene a lo
sumo un `zip_load` o un `exp_load`.  Validada contra ANDES 2.0.0 FLoad
(IEEE 14).

**Static var compensator** (`csvgn1_array`, PSS/E CSVGN1): capacitor bank
`cbase` [Mvar] in parallel with a thyristor-controlled reactor of `mbase`
[Mvar], on the power-flow generator (P = 0) that holds the bus voltage.
u = K(|V| − Vref); lead-lag (1 + sT1)(1 + sT2)/((1 + sT3)(1 + sT4)) with
its output bounded to [`vmin`, `vmax`] (the states keep integrating);
thyristor delay 1/(1 + sT5) bounded non-windup to [`rmin`/`mbase`, 1];
B = (`cbase` − R · `mbase`)/S_base and injection −j·B·V (Q = B·|V|²).  It
is initialized from the power-flow Q (R0, Vref = |V0| − R0/K).  Validated
against the PSS/E results of test 49 of PowerSimulationsDynamics
(`cases/psse_csvgn1`).

**Enlace VSC-HVDC** (`vsc_hvdc_array`): las dos estaciones conversoras
(sobre los generadores `generator_a`, `generator_b` del flujo de carga)
y el circuito DC en un solo dispositivo; un extremo controla P, el otro
la tensión DC; cada uno Q o |V|; PLL, límites de corriente con
prioridad d, q o la de RTE, corriente reactiva de falla, estatismo de
frecuencia y POD.  Se inicializa desde el flujo de carga (`r_dc` sin
dar: de sus pérdidas).  Evento `hvdc_block` (`fraction` 1 bipolo, 0.5
un polo, 0 desbloqueo); referencias `pref`, `vdc_ref`, `vref_a/b`,
`qref_a/b`.  Ecuaciones, fuentes y validación: [hvdc.md](hvdc.md)
(`cases/dynawo_hvdc_vsc`, contra Dynawo y Eurostag).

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
contra ANDES Motor5 (IEEE 14, recuperación y
frenado; |V|, deslizamiento y velocidades de máquina dentro de 1e-4).

PSS input signal code (`ics`, PSS/E): 1 speed deviation, 3 electrical
power, 4 accelerating power; 2, 5 and 6 not yet.

**Bus frequency** (block-diagram sources): `bus.f` = 1 + Δf and `bus.df`
= Δf [p.u.], both with `param` = the washout constant T_f.
Δf = wrap(θ − x)/(T_f ω_b), T_f x' = wrap(θ − x), θ = atan2(Vi, Vr)
(PSS/E FRQDET, ANDES BusFreq).  A single `bus_frequency` device per (bus,
T_f[, T_w]), created on first use and shared by everything that reads that
measurement (blocks, exponential loads); its state is
`bus_f.<barra>.tf<T_f>.theta` (and `….df` with the optional delay T_w).  A
PSS frequency input (ICON 2) in a block diagram reads `bus.df`.  The
protection meters (`frequency_meter_array`) are native devices (they add
ROCOF), with the same formula from `bus_frequency.hpp`.

**Measured bus** (`bus.*` sources): `bus.v` = |V|, `bus.vr` / `bus.vi` =
the bus unknowns, and `bus.f` / `bus.df` measure by default the bus of the
linked device.  With `SignalDecl::bus` = a record field (e.g. `busr` of a
plant control) they measure the bus with that uid (0: its own); a uid that
is not a bus of the case is an error that names the input.  The Jacobian
carries the derivatives with respect to that bus's unknowns
(`test_block_bus_scope.cpp`).

**System base** (source `system.sbase`): the system MVA base
(`options.s_base` of the network), constant like `machine.mbase` /
`converter.mbase`; with them a graph converts the `bus.*` / `branch.*`
measurements (system base) to the base of its device.

**Measured branch** (`branch.*` sources): `branch.p` / `branch.q` = P / Q
entering the line at one end and `branch.ir` / `branch.ii` = the current
entering through it [p.u., system base], with `SignalDecl::
branch` = a field with the line's uid and `SignalDecl::bus` = the bus at
that end (empty or 0: the `bus_a` end).  gtopt π model with tap and phase
shift (`acpf::branch_blocks`); an open line gives 0.  The Jacobian carries
the derivatives with respect to the two end buses
(`test_block_branch_scope.cpp`).  Unknown uid or a bus that is not an end
of the line: an error that names the input.

**Plant control** (`init_fallback` slots): a `slot.*` input with
`init_fallback` (Pref / Qext of a REEC) is an `init` input as long as no
producer drives it, as today.  A producer (role `plant_control`, e.g.
REPC_A) takes it if the producer's record names the consumer
(`GraphDecl::fanout`: uids; empty: those of the same generator); then the
consumer still resolves its value at initialization and the producer is
initialized to that value.  Sharing (`share`): "equal" (the default, the
PSS/E per-unit copy: all read the output; if their values differ it is an
initialization error that names them) or "init" (consumer k reads
output · v_k / mean(v), the producer starts from the mean).  Two
producers on the same input: a build error that names both
(`test_block_fanout.cpp`).  The `pref` and `qext` inputs of REEC_A and
REEC_B are `slot.plant_control.pref` / `slot.plant_control.qext` slots
with `init_fallback`: without a REPC they are resolved at initialization
and accept `reference_change` as before (bit-for-bit identical).

**Infinite bus: two meanings of H = 0.**  In gtopt-dynamics a GENCLS with
`h = 0` is an infinite bus at the terminal: the bus voltage stays at its
power-flow value and `xdp` is not used.  In PSS/E, GENCLS with H = 0 is a
constant-magnitude, constant-angle EMF (infinite inertia) behind ZSORCE
(`ra` + j`xdp`), so the terminal voltage does move with the current.  For
that meaning: `"infinite_inertia": true` (Δω ≡ 0, δ fixed, `h` not used).
The PSS/E importers set it for H = 0, and the validator warns
(`semantics.infinite_bus`) when an `h = 0` comes with a source impedance.
In `cases/psse_csvgn1` using the infinite bus at the terminal leaves an
error of 8.6e-3 p.u. against PSS/E; with the EMF behind ZSORCE, 1.9e-6.

## Comparison with other simulators

The swing equation (`swing` of each machine) differs between tools, and a
comparison of frequency trajectories must use in gtopt-dynamics the same
form as the reference tool:

| `swing` form | Equation | Tool |
|---------------|----------|-------------|
| `pss_e` (por omisión) | 2H Δω' = (Pm − D·Δω)/(1+Δω) − Te | PSS/E (GENCLS/GENROU/GENSAL) |
| `torque` | 2H Δω' = Pm/(1+Δω) − Te − D·Δω | PowerFactory RMS, TOPS |
| `power` | 2H Δω' = Pm − Te − D·Δω | ANDES 2.0 (GENCLS/GENROU: M ω' = τm − τe, τm constante, τe = ψd·iq − ψq·id), PSAT |
| `torque_terminal` | 2H Δω' = Pm/(1+Δω) − Pe − D·Δω | la forma `torque` anterior al 2026-12-08 |
| `power_terminal` | 2H Δω' = Pm − Pe − D·Δω | la forma `power` anterior al 2026-12-08 |

Te = Pe + Ra·|I|² es la potencia de entrehierro: la pérdida en el
cobre del estator frena el rotor, como en PSS/E y ANDES, y Pm0 = Te0.
Las formas `*_terminal` usan la potencia en bornes Pe (Pm0 = Pe0); sólo
difieren de `torque` / `power` con Ra > 0.  En IEEE 39 con los datos de
ANDES (Ra hasta 0.0615 p.u. en la unidad de la barra 35) la forma
`power_terminal` separa la impedancia aparente de ANDES en 6e-2 p.u.
tras una falla de 0.15 s en la barra 26; con `power` la diferencia baja
al nivel de Ra = 0.

The three agree as long as the frequency stays close to nominal; with a
sustained frequency drop they separate on the order of Δω·Pm: in the
IEEE 14 case of ANDES (−1.8 % at 5 s) the `pss_e` form gives speeds
1.6e-3 p.u. different from ANDES and the `power` form agrees within 6e-7.
In WECC 179 (0.1 s fault, 29 GENROU without controls) the common frequency
rises ~1e-3 p.u. after the fault and the `pss_e` form drifts 45 mrad away
from ANDES and PSD (which agree with each other within 0.9 mrad); with
`power` it stays within 0.3 mrad.  To avoid
editing each record, `options.swing` sets the default form for all
machines of the case (a record's own `swing` takes precedence).  Other
conventions to match: the REGC_A ramp limit (`rate_convention`), the bus
frequency measurement model (ANDES `BusFreq` adds a delay `Tf` before the
washout) and the representation of loads (ANDES converts PQ loads to
constant impedance, `PQ.pq2z = 1`).

## Decisions (December 2026)

- **SEXS**: `ta_tb` = TA/TB (el CON de PSS/E).  La nota de diseño
  (`state-of-the-art.md` §5.3) decía `tb_ta`: era una errata.  `pf2gtopt`
  convierte un `Ta` de PowerFactory en `ta_tb = Ta/Tb` y lo anota en
  `provenance_array`.
- **STAB1**: pasa a los CON de PSS/E (`k_t`, `t1_t3`, `t2_t4`); el
  caso Kundur se migró.
- **GENROU / GENSAL**: PSS/E supone X''q = X''d; un `xqpp` distinto en
  la fuente se informa en `notes`, no se escribe.
- Forma etiquetada (`sync_machine_array` + `model`, `exciter_array` +
  `params`) del primer `pf2gtopt`: descartada en favor de un arreglo por
  modelo (contratos planos, `.dyr` 1:1).

## Limitaciones conocidas

- **Una superposición solo agrega.**  Varios `*.dyn.json` (`--dyn`
  repetido en `gtopt_dyn`, la lista de archivos del oráculo) se
  combinan por `uid` (`merge_case_file_set`, `source/case_files.cpp`):
  los arreglos se concatenan y un registro con el mismo `uid` se
  fusiona.  Una superposición no puede quitar una entrada de un
  arreglo, por ejemplo un `protection_files` del archivo base (para
  correr sin EDAC).  Alternativa: un archivo de caso propio sin esa
  entrada (`cases/kundur_edac/k2a_trip.dyn.json` = `k2a_edac.dyn.json`
  sin `protection_files`).  Es una limitación del diseño actual.
