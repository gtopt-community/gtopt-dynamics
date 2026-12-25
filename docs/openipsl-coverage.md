# Cobertura de los modelos de OpenIPSL

Estado de cada modelo de OpenIPSL ([OpenIPSL/OpenIPSL](https://github.com/OpenIPSL/OpenIPSL),
BSD-3-Clause, commit `46b137b` del 2026-12-04) en gtopt-dynamics:
`validated` (implementado y comparado con la prueba de OpenIPSL del modelo,
error máximo abajo), `implemented` (implementado, validado contra otra
referencia o aún sin prueba de OpenIPSL), `missing`,
`n/a` (no es un modelo dinámico por sí mismo).  Las ecuaciones se
reimplementan desde los `.mo` y la documentación de PSS/E / IEEE 421.5 con
atribución; nunca se copia código.

**Referencia**: cada prueba de OpenIPSL (`OpenIPSL.Tests.Machines.PSSE.*`,
`OpenIPSL.Tests.Controls.PSSE.*`) extiende `Tests.BaseClasses.SMIB`:
la unidad en GEN1 (40 MW), GENCLS H = 0 detrás de X'd 0.2 en GEN2, falla
franca en la barra FAULT de 2.00 a 2.15 s, 10 s.  Se simula con
OpenModelica 1.27.1 (docker `openmodelica/openmodelica:v1.27.1-minimal`,
MSL 4.0.0, tolerancia 1e-9) con la carga a impedancia constante
(`cases/openipsl_psse/reference/<NOMBRE>_Z.mo`).  gtopt-dynamics corre
`cases/openipsl_psse/<caso>.dyn.json` (rtol 1e-7, atol 1e-9, h_max 5 ms,
salida cada 1 ms) y el error máximo por señal se mide en los instantes de
la referencia, fuera de los de conmutación (±1 ms).  Unidades: |V| y Δω en p.u., δ en rad (sin el desfase inicial),
EFD y PMECH en p.u. de máquina.  Pruebas: `test_openipsl_machines.cpp`,
`test_openipsl_controls.cpp`.

**Olas**: (1) modelos PSS/E con más MW en el SEN; (2) resto de PSS/E;
(3) renovables, eólica, BESS; (4) IEEE_CIGRE y PSAT; (5) GFM.


## Machines.PSSE

| Modelo | Arreglo gtopt | Estado | Verificado en OpenIPSL | Prueba OpenIPSL | Error máx. |V| / δ / Δω / EFD o PMECH | Ola | Nota |
|---|---|---|---|---|---|---|---|
| GENCLS | `gencls_array` | validated | sí | `Machines.PSSE.GENCLS` | — | 1 |  |
| GENROU | `genrou_array` | validated | sí | `Machines.PSSE.GENROU` | 2.6e-06 / 1.9e-06 / 3.1e-08 / — | 1 |  |
| GENROE | `genroe_array` | validated | sí | `Machines.PSSE.GENROE` | 2.6e-06 / 1.9e-06 / 3.1e-08 / — | 1 | saturación exponencial |
| GENSAL | `gensal_array` | validated | sí | `Machines.PSSE.GENSAL` | 2.4e-06 / 2.8e-06 / 4.5e-08 / — | 1 |  |
| GENSAE | `gensae_array` | validated | sí | `Machines.PSSE.GENSAE` | 2.4e-06 / 2.8e-06 / 4.3e-08 / — | 1 | saturación exponencial del flujo de entrehierro en ambos ejes; PSS/E (PSD) 1.5e-3° |
| GENTPJ | — | missing | sí | `Machines.PSSE.GENTPJ` | — | 2 |  |
| CIM5 | `cim5_array` | implemented | no | — | — | 2 | validado contra ANDES |
| CIM6 | — | missing | no | — | — | 2 |  |
| Plant | — | n/a | no | — | — | - | contenedor de máquina + controles |

## Controls.PSSE.ES (excitatrices)

| Modelo | Arreglo gtopt | Estado | Verificado en OpenIPSL | Prueba OpenIPSL | Error máx. |V| / δ / Δω / EFD o PMECH | Ola | Nota |
|---|---|---|---|---|---|---|---|
| ESST4B | `esst4b_array` | validated | sí | `Controls.PSSE.ES.ESST4B` | 2.4e-06 / 1.6e-06 / 3.3e-08 / 1.1e-05 | 1 | cases/openipsl_esst4b |
| ESAC7B (AC7B) | `esac7b_array` | validated | no | `Controls.PSSE.ES.AC7B` | 1.9e-04 / 4.1e-04 / 1.2e-06 / 1.7e-03 | 1 | cases/openipsl_esac7b |
| ESST1A | `esst1a_array` | validated | sí | `Controls.PSSE.ES.ESST1A` | 5.0e-06 / 2.1e-06 / 3.1e-08 / 2.7e-03 | 1 | UEL/OEL abiertos en la prueba |
| ESAC8B (AC8B) | `esac8b_array` | validated | no | `Controls.PSSE.ES.AC8B` | 3.0e-06 / 2.3e-06 / 4.5e-08 / 5.8e-06 | 1 |  |
| ESDC1A | `esdc1a_array` | validated | sí | `Controls.PSSE.ES.ESDC1A` | 5.4e-06 / 3.1e-06 / 5.4e-08 / 5.2e-06 | 1 | KE/VRMAX explícitos (ver nota) |
| ESAC1A | `esac1a_array` | validated | sí | `Controls.PSSE.ES.ESAC1A` | 6.0e-06 / 3.1e-06 / 5.3e-08 / 4.9e-06 | 1 |  |
| EXAC1 | `exac1_array` | validated | sí | `Controls.PSSE.ES.EXAC1` | 2.6e-06 / 3.1e-06 / 4.7e-08 / 1.2e-05 | 1 |  |
| EXAC2 | `exac2_array` | validated | sí | `Controls.PSSE.ES.EXAC2` | 2.6e-06 / 2.9e-06 / 4.4e-08 / 6.6e-06 | 1 |  |
| SCRX | `scrx_array` | validated | sí | `Controls.PSSE.ES.SCRX` | 2.7e-06 / 2.8e-06 / 5.4e-08 / 3.8e-05 | 1 |  |
| SEXS | `sexs_array` | validated | sí | `Controls.PSSE.ES.SEXS` | 2.6e-06 / 3.0e-06 / 5.5e-08 / 3.6e-05 | 1 |  |
| IEEET1 | `ieeet1_array` | validated | sí | `Controls.PSSE.ES.IEEET1` | 5.6e-06 / 3.3e-06 / 5.3e-08 / 5.7e-06 | 1 |  |
| ESAC2A | — | missing | sí | `Controls.PSSE.ES.ESAC2A` | — | 2 |  |
| ESDC2A | — | missing | sí | `Controls.PSSE.ES.ESDC2A` | — | 2 |  |
| ESDC4B (DC4B) | `esdc4b_array` | validated | no | `Controls.PSSE.ES.DC4B` | 8.3e-05 / 2.8e-04 / 2.8e-06 / 3.1e-03 | 1 | solo VRMIN = 0 |
| IEEEX1 | `ieeex1_array` | validated | no | `Controls.PSSE.ES.IEEEX1` | 2.6e-06 / 1.9e-06 / 4.2e-08 / 5.9e-06 | 1 | KE explícito (ver nota) |
| IEEET2 | — | missing | sí | `Controls.PSSE.ES.IEEET2` | — | 2 |  |
| ESST2A | — | missing | no | — | — | 2 | sin prueba en OpenIPSL |
| EXST1 | — | missing | no | `Controls.PSSE.ES.EXST1` | — | 2 |  |
| EXBAS | — | missing | no | `Controls.PSSE.ES.EXBAS` | — | 2 |  |
| EXNI | — | missing | no | `Controls.PSSE.ES.EXNI` | — | 2 |  |
| ST5B | — | missing | no | `Controls.PSSE.ES.ST5B` | — | 2 |  |
| URST5T | — | missing | no | `Controls.PSSE.ES.URST5T` | — | 2 |  |
| ESURRY | — | missing | sí | `Controls.PSSE.ES.ESURRY` | — | 2 | OpenModelica: la simulación falla (ver defectos) |
| ConstantExcitation | — | n/a | no | — | — | - | EFD constante: máquina sin excitatriz |

## Controls.PSSE.TG (gobernadores)

| Modelo | Arreglo gtopt | Estado | Verificado en OpenIPSL | Prueba OpenIPSL | Error máx. |V| / δ / Δω / EFD o PMECH | Ola | Nota |
|---|---|---|---|---|---|---|---|
| TGOV1 | `tgov1_array` | validated | sí | `Controls.PSSE.TG.TGOV1` | 2.6e-06 / 1.9e-06 / 3.1e-08 / 9.2e-08 | 1 |  |
| HYGOV | `hygov_array` | validated | sí | `Controls.PSSE.TG.HYGOV` | 2.4e-06 / 2.8e-06 / 5.7e-08 / 1.0e-07 | 1 |  |
| IEEEG1 | `ieeeg1_array` | validated | sí | `Controls.PSSE.TG.IEEEG1` | 4.3e-06 / 3.5e-06 / 5.3e-08 / 3.7e-07 | 1 |  |
| GGOV1 | `ggov1_array` | validated | sí | `Controls.PSSE.TG.GGOV1` | 2.4e-06 / 1.7e-06 / 3.8e-08 / 8.3e-07 | 1 | cases/openipsl_ggov1 |
| GAST | `gast_array` | validated | sí | `Controls.PSSE.TG.GAST` | 4.3e-06 / 3.6e-06 / 6.2e-08 / 3.7e-07 | 1 |  |
| GGOV1DU | — | missing | sí | `Controls.PSSE.TG.GGOV1DU` | — | 2 |  |
| IEEEG2 | — | missing | no | `Controls.PSSE.TG.IEEEG2` | — | 2 |  |
| IEESGO | — | missing | sí | `Controls.PSSE.TG.IEESGO` | — | 2 |  |
| WEHGOV | — | missing | no | `Controls.PSSE.TG.WEHGOV` | — | 2 | 60 MW SEN |
| WPIDHY | — | missing | sí | `Controls.PSSE.TG.WPIDHY` | — | 2 |  |
| WSIEG1 | — | missing | no | `Controls.PSSE.TG.WSIEG1` | — | 2 |  |
| DEGOV | — | missing | no | — | — | 2 | sin prueba en OpenIPSL |
| ConstantPower | — | n/a | no | — | — | - | Pm constante: máquina sin gobernador |

## Controls.PSSE.PSS

| Modelo | Arreglo gtopt | Estado | Verificado en OpenIPSL | Prueba OpenIPSL | Error máx. |V| / δ / Δω / EFD o PMECH | Ola | Nota |
|---|---|---|---|---|---|---|---|
| IEEEST | `ieeest_array` | validated | no | `Controls.PSSE.PSS.IEEEST` | 5.0e-06 / 1.7e-06 / 3.1e-08 / 2.7e-03 | 1 |  |
| PSS2A | `pss2a_array` | implemented | no | `Controls.PSSE.PSS.PSS2A` | — | 1 | OpenModelica: inicialización falla (ver defectos); validado contra PSD/PSS/E |
| PSS2B | `pss2a_array` | validated | sí | `Controls.PSSE.PSS.PSS2B` | 9.7e-06 / 2.2e-06 / 3.1e-08 / 3.1e-03 | 1 | pss2a_array con opciones PSS2B |
| PSS1A | `pss1a_array` | validated | no | `IEEEST con A3..A6 = 0` | 4.9e-06 / 3.4e-06 / 4.7e-08 / 2.7e-03 | 1 | OpenIPSL no tiene PSS1A |
| IEE2ST | — | missing | no | — | — | 2 |  |
| STAB2A | — | missing | no | — | — | 2 |  |
| STAB3 | — | missing | no | — | — | 2 | 326 MW SEN |
| STABNI | — | missing | no | — | — | 2 |  |
| STBSVC | — | missing | no | — | — | 2 |  |
| DisabledPSS | — | n/a | no | — | — | - | sin PSS |

## Controls.PSSE (otros)

| Modelo | Arreglo gtopt | Estado | Verificado en OpenIPSL | Prueba OpenIPSL | Error máx. |V| / δ / Δω / EFD o PMECH | Ola | Nota |
|---|---|---|---|---|---|---|---|
| COMP.IEEEVC | — | missing | no | — | — | 2 | compensador de corriente |
| OEL.OEL | — | missing | no | — | — | 2 | gtopt tiene OEL2C/UEL1/UEL2C/SCL1C de IEEE 421.5-2016 (`docs/limitadores-excitacion.md`), sin equivalente en OpenIPSL |
| UEL.MNLEX2 | — | missing | no | — | — | 2 |  |

## Banks / Loads / Branches PSSE

| Modelo | Arreglo gtopt | Estado | Verificado en OpenIPSL | Prueba OpenIPSL | Error máx. |V| / δ / Δω / EFD o PMECH | Ola | Nota |
|---|---|---|---|---|---|---|---|
| CSVGN1 | `csvgn1_array` | implemented | sí | — | — | 1 | validado contra PSD/PSS/E |
| SVC | — | missing | no | — | — | 2 |  |
| Shunt | — | implemented | no | — | — | - | red estática |
| Load (ZIP) | `zip_load_array` | implemented | no | — | — | - |  |
| TwoWindingTransformer | — | implemented | no | — | — | - | red estática |
| Branches.Generic.ULTC | `ltc_array` | implemented | no | `Tests.Branches.Generic.ULTC` | sin resultado publicado | 4 | cases/openipsl_ultc; temporizador `integrate` |

## Renewables.PSSE, Wind.PSSE (ola 3)

| Modelo | Arreglo gtopt | Estado | Verificado en OpenIPSL | Prueba OpenIPSL | Error máx. |V| / δ / Δω / EFD o PMECH | Ola | Nota |
|---|---|---|---|---|---|---|---|
| REGCA1 | `regca_array` | implemented | no | — | — | 3 | validado contra ANDES |
| REECA1 | `reeca_array` | implemented | no | — | — | 3 | cases/openipsl_reeca1 |
| REECB1 | `reecb_array` | implemented | no | — | — | 3 | cases/openipsl_reecb1 |
| REPCA1 | `repca_array` | implemented | no | — | — | 3 | cases/openipsl_repca1 |
| REECCU1 | — | missing | no | — | — | 3 |  |
| WTDTA1 | — | missing | no | — | — | 3 |  |
| BESS / PV / Wind (plantas) | — | missing | no | — | — | 3 |  |
| WT3G1 / WT3E1 | — | missing | no | — | — | 3 | 170 MW SEN (WT3) |
| WT4G1 / WT4E1 | — | missing | sí | — | — | 3 | 129 MW SEN (WT41) |

## IEEE_CIGRE, PSAT, CGMES (ola 4)

| Modelo | Arreglo gtopt | Estado | Verificado en OpenIPSL | Prueba OpenIPSL | Error máx. |V| / δ / Δω / EFD o PMECH | Ola | Nota |
|---|---|---|---|---|---|---|---|
| IEEE_CIGRE.SCRX9 | — | missing | no | — | — | 4 |  |
| PSAT AVR/TG/PSS/OEL | — | missing | no | — | — | 4 | 14 modelos |
| PSAT máquinas Order2..6, motores | — | missing | no | — | — | 4 |  |
| PSAT ExponentialRecovery (Exload) | `exp_recovery_load_array` | implemented | no | `Tests.Branches.Generic.ULTC` | sin resultado publicado | 4 | cases/openipsl_ultc |
| PSAT otras cargas, FACTS (STATCOM, TCSC) | — | missing | no | — | — | 4 |  |
| CGMES ExcSEXS, GovHydroIEEE0 | — | missing | no | — | — | 4 |  |
| Solar.PowerFactory, Wind.GE, Wind.PSAT | — | missing | no | — | — | 4 |  |

## GFM (ola 5)

| Modelo | Arreglo gtopt | Estado | Verificado en OpenIPSL | Prueba OpenIPSL | Error máx. |V| / δ / Δω / EFD o PMECH | Ola | Nota |
|---|---|---|---|---|---|---|---|
| GFCs.GFMs (50 modelos) | — | missing | no | — | — | 5 | gtopt-dynamics tiene REGFM_A1, REGFM_B1 y dVOC propios |
| IEEE_CIGRE.GFM | — | missing | no | — | — | 5 | gtopt-dynamics tiene REGFM_A1, REGFM_B1 y dVOC propios |
| WECC CMPLDW (carga compuesta) | `cmpldw_array` | implemented | no | — | — | - | no está en OpenIPSL; `cases/cmpldw_twobus` |

## Segunda referencia: PSS/E (PowerSimulationsDynamics.jl) y ANDES 2.0

Red de 3 barras `ThreeBusMulti` (salida de la línea 101-102 en t = 1 s,
20 s; `cases/psse_psd_wave1/`, `test_psse_psd_wave1.cpp`).  Trazas de
PSS/E de las pruebas de PowerSimulationsDynamics.jl (BSD-3); ANDES 2.0
corrido aparte (GPL-3, nunca enlazado).  δ máximo en grados (PSS/E) o
rad (ANDES).

| Modelo | PSS/E δ | PSS/E |V102| | ANDES |V102| / δ / Δω / EFD |
|---|---|---|---|
| GENROE | 4.5e-3° (alta saturación 4.4e-3°) | — | — |
| GENSAE | 1.5e-3° | — | — |
| ESAC1A | 1.7e-2° (con saturación 1.1e-2°) | 1.8e-4 | difiere (ANDES cae a EFD 0.57 tras la salida) |
| GAST | 1.8e-2° | — | difiere (ANDES vs PSS/E: 8.1°) |
| ESST1A | — | — | 2.2e-5 / 7.6e-4 / 1.4e-5 / 2.0e-2 |
| IEEEX1 | — | — | 1.7e-5 / 6.0e-4 / 8.5e-6 / 3.1e-4 |
| EXAC1 | — | — | 2.7e-4 / 2.7e-3 / 2.8e-5 / 6.1e-2 |
| ESAC8B | — | — | 1.1e-3 / 5.8e-3 / 3.4e-5 / 5.5e-2 |
| ESDC1A | — | — | difiere (ANDES deriva a |V102| = 0.85) |
| EXAC2 | — | — | ANDES no inicializa |

Las diferencias con ANDES en ESAC1A, ESDC1A y GAST son del lado de ANDES:
gtopt-dynamics coincide con OpenIPSL (≤ 6e-6) y, para ESAC1A y GAST, con
la traza de PSS/E (`cases/psse_psd_wave1/reference/README.md`).

## Notas

- **ESDC1A, KE = 0 / VRMAX = 0**: PSS/E (y OpenIPSL,
  `calculate_dc_exciter_params`) calcula VRMAX = SE2·E2 (si KE ≤ 0),
  VRMIN = −VRMAX y KE = VRMAX/(10·EFD0) − SE(EFD0) en la inicialización.
  gtopt-dynamics exige KE y VRMAX explícitos (la validación rechaza 0,
  regla `model.unsupported`); el caso usa los valores que calcula OpenIPSL
  (VRMAX = 2.115, VRMIN = −2.115, KE = 0.14776).
- **IEEET1, KE = 0**: en PSS/E un KE = 0 significa «calcularlo en la
  inicialización» (la misma convención de ESDC1A/IEEEX1); en PowerFactory
  es un 0 literal.  gtopt-dynamics lo toma literal y la validación lo
  marca con el aviso `model.convention`: para un caso .dyr hay que dar el
  KE que calcula PSS/E.
- **ESST1A**: la prueba de OpenIPSL deja las compuertas HV/LV abiertas
  (VUEL = −∞, VOEL = +∞), como gtopt sin limitadores en el caso.  Con
  `oel2c_array` / `uel1_array` / `uel2c_array` las compuertas toman la
  salida del limitador (`docs/limitadores-excitacion.md`).
- **GENSAE**: la versión anterior era GENSAL con saturación exponencial
  de e'q (error 1.1e-2 rad contra OpenIPSL, 0.22° contra PSS/E).  PSS/E
  GENSAE satura el flujo de entrehierro |ψ''| en ambos ejes (XadIfd =
  e'q + Se·ψ''d + …; T''q0 ψ''q' = … − Se·(Xq − Xl)/(Xd − Xl)·ψ''q), como
  OpenIPSL y PowerSimulationsDynamics.jl; corregido en la ola 1.
- **IEEEST, A5 / A6 negativos**: la validación exigía A5, A6 ≥ 0; la
  prueba IEEEST de OpenIPSL (PSS/E) usa A5 = −85.78 (cero en el
  semiplano derecho).  El numerador puede tener cualquier signo; corregido.
- **ESAC1A / EXAC1, Jacobiano con VE en su límite**: con VE forzado a
  VEMAX = 1e3 la diferencia centrada de paso fijo h = 1e-6 difería del
  Jacobiano analítico en 1e-5..8e-5 relativo (filas que leen VFE por la
  realimentación de tasa, de magnitud ~4e6): era redondeo de la
  diferencia finita (~eps·|phi|/h), no un error del Jacobiano.
  Corregido en el verificador: `check_fd` barre el paso por entrada
  (1e-4..1e-7) con la misma tolerancia 1e-5.
- **PSS1A**: OpenIPSL no lo tiene; se valida contra su prueba IEEEST con
  A3..A6 = 0 (`reference/PSS1A_Z.mo`), que es PSS1A (IEEE 421.5-2016 §9.1).

## Exportador de casos a OpenIPSL

`python/gtopt_stability_openipsl` escribe
un caso de gtopt-dynamics (red + side-car `dyn`) como **un solo `.mo`
autocontenido** de OpenIPSL, lo simula en OpenModelica y compara las
trayectorias con las de `gtopt_dyn`, señal por señal.  Es el camino
preferido para validar sistemas completos; los `run_openmodelica.sh` de
`cases/openipsl_*/reference/` siguen funcionando igual (modelos escritos
a mano, un modelo por prueba).

```bash
# sólo exportar (valores de partida del flujo de gtopt_dyn --report)
gtopt_stab_openipsl_export --dyn caso.dyn.json [--dyn eventos.json] \
  [--case red.json] --pf report.json -o salida/ [--skip-unsupported]
# exportar + gtopt_dyn + OpenModelica (docker) + tabla de errores
gtopt_stab_openipsl_run --dyn caso.dyn.json --t-end 10 -o salida/ \
  [--backend ompython|mos] [--replay-protections] [--tol voltage=1e-3]
tools/tds_bench/run_openipsl.sh [OUT] [--dry-run]   # los casos del corpus
```

- **Red**: `Buses.Bus` (v_0 y ángulo del flujo), `Branches.PwLine`
  (B total / 2 por extremo), transformador con toma o desfase como
  `Branches.PSSE.TwoWindingTransformer` + shunt de la carga de línea
  del lado `bus_b` (convención MATPOWER: toma en `bus_a`), shunts de
  barra `Banks.PSSE.Shunt`, impedancia nula según
  `options.zero_impedance` (`floor` → X = 1e-9 p.u., `open` → fuera).
- **Generadores sin máquina**: carga negativa `Loads.PSSE.Load` con la
  política `unmodeled_generator` del caso (P, I o Z constante); el
  slack sin máquina es `Sources.InfiniteBus`.
- **Eventos**: `bus_fault`/`clear_fault` y `load_step` → `Faults.PwFault`
  (t1, t2); `line_trip`/`line_close` → t1/t2 de `PwLine`, o
  `Breaker` en serie (transformadores, varias conmutaciones);
  `generator_trip` → `Breaker` en el terminal; `load_shed` /
  `load_reconnect` → la fracción como carga aparte detrás de un
  `Breaker` (t_o, t_rc).  `reference_change`, `source_*`,
  `generation_reduce`, cerrar una rama inactiva y disparar la barra
  infinita no tienen equivalente.
- **Generadores fuera de servicio** (`active: false`): la misma regla
  del motor (`out_of_service.hpp`): el exportador los quita con todo
  registro dinámico que los nombre (máquina, controles, eventos, enlace
  HVDC), y una barra `pv` / `slack` que ninguna unidad sostiene (`v_set`)
  pasa a `pq`; el modelo es el del caso sin la unidad (sin máquina
  exportada) y `export_report.json` lo anota en `aligned`.  El disparo
  en t = 0 que gtopt_dyn registra para esas unidades se omite al
  reproducir el registro de conmutaciones.
- **Protecciones**: no tienen equivalente; `--replay-protections`
  corre `gtopt_dyn --protection-out`, lee su registro de conmutaciones
  (`events.csv`) y lo reproduce como eventos (uid ≥ 900000).
- **No soportado**: el exportador falla con la **lista completa**
  (elemento, motivo).  `--skip-unsupported` reemplaza cada uno por una
  inyección constante marcada (máquinas) o una entrada neutra
  (controles) y escribe el mismo cambio en `exported.dyn.json`, que es
  el side-car con que corre la referencia de gtopt_dyn: las dos
  simulaciones ven el mismo sistema.  Nada se omite en silencio
  (`export_report.json` lista lo reemplazado y lo alineado, p. ej. el
  `swing` de cada máquina, que se fija al de OpenIPSL).
- **Señales** (`signals.json`): los nombres de `--out-signals standard`
  (`<barra>.vm`, `.va`; `<gen>.delta`, `.dw`, `.pe`, `.qe`; `<control>.efd`,
  `.pm`, `.vs`) ↔ variables de OpenIPSL.  Tabla de errores
  (`errors.csv`, `errors.md`): error máximo absoluto con unidades, RMS,
  instante del máximo y aprobado/fallado por familia: tensión 5e-3 p.u.,
  ángulo de barra 0.5°, ángulo del rotor 1e-2 rad (sin el desfase
  inicial), velocidad 2e-4 p.u., potencia 2e-2 p.u. (base del sistema),
  control 2e-2 p.u.; fuera de ±1 ms de cada conmutación (`--guard`).
- **OpenModelica**: docker `openmodelica/openmodelica:v1.27.1-minimal`,
  MSL 4.0.0 (instalada una vez en `<salida>/home`), por OMPython (extra
  `[omc]`) o por un script `.mos` (`--backend mos`, sólo la CLI de
  docker).  Sin código GPL: el parser de Modelica (`_moparse.py`) y el
  generador son propios.

### Ida y vuelta con los casos hechos a mano

`tests/test_openipsl_roundtrip.py` exporta cada side-car de
`cases/openipsl_*` (46 pares: 22 PSS/E, ESAC7B, ESST4B, GGOV1, 8 REECA1,
8 REECB1, REPCA1 PVPlant / Q / QP / V / VD) y compara el modelo con el
`.mo` escrito a mano, aplanado: clases, parámetros efectivos (con los
valores por defecto de la clase), conexiones (conjuntos de pines) y
fuentes de cada entrada.  Las instantáneas aplanadas están en
`python/tests/data/openipsl_flat/` (se regeneran con
`python -m gtopt_stability_openipsl._roundtrip` y un árbol de OpenIPSL;
la prueba `test_snapshots_are_current` lo verifica con `OPENIPSL_DIR`).
Diferencias declaradas, cada una con su motivo:

| caso | componente.parámetro | motivo |
|---|---|---|
| todos | `constantLoad.characteristic` | actúa sobre las partes P / I constantes; las cargas de los casos son Z constante |
| todos | `pwFault.X` | los casos usan x = 1e-6 p.u.; OpenIPSL R = X = eps (ambos falla franca) |
| esdc1a, ieeex1 | `K_E`, `V_RMAX`, `V_RMIN` | OpenIPSL los calcula en la inicialización cuando son 0; el side-car trae esos valores |
| ggov1 | `Rselect` | con R = 0 el selector de estatismo no actúa |
| repca1 PVPlant | `RenewableController.Trv` | los retardos de gtopt exigen T > 0 (1e-4 s por el 0 de OpenIPSL) |
| repca1 PVPlantV / VD | `PlantController.Vref` | Vcomp0 necesita el flujo completo; `repc_vref` se prueba contra los valores a mano (1.000104158047792 y 0.9988668639717238 p.u.) |

### Casos del corpus: qué se exporta

| caso | resultado | detalle |
|---|---|---|
| `ieee9_classical` | completo | 3 GENCLS, falla en la barra 7 despejada en 83 ms con apertura de la línea 5-7 |
| `kundur_k2a` (`k2a_wave1.dyn.json`) | con `--skip-unsupported` | 3 STAB1 → entrada VOTHSG neutra (OpenIPSL no tiene STAB1) |
| `kundur_k2a` (`k2a.dyn.json`) | con `--skip-unsupported` | 4 SIXTH → inyección constante (OpenIPSL no tiene un sexto orden PSS/E; el `Order6` de PSAT es otro modelo), con sus SEXS / TGOV1 / STAB1: sólo prueba la red |
| `kundur_k2a_lib` | no directo | `files` / `plant_array` (plantillas): pasar las capas como `--dyn` |
| `ieee39_ufls` | con `--skip-unsupported --replay-protections` | 10 TGOV1 sobre GENCLS → fuera (GENCLS de OpenIPSL no tiene entrada PMECH); los 95 escalones EDAC (`ufls.json`) se reproducen desde su registro de conmutaciones |

### Tabla de correspondencia (generada: `gtopt_stab_openipsl_export --mapping-table`)

| side-car | OpenIPSL | parámetros (OpenIPSL ← side-car) | entradas |
|---|---|---|---|
| `genrou_array` | `Machines.PSSE.GENROU` | `Tpd0`←`td0p`, `Tppd0`←`td0pp`, `Tpq0`←`tq0p`, `Tppq0`←`tq0pp`, `H`←`h`, `D`←`d`, `Xd`←`xd`, `Xq`←`xq`, `Xpd`←`xdp`, `Xpq`←`xqp`, `Xppd`←`xdpp`, `Xppq`←`xdpp`, `Xl`←`xl`, `S10`←`s10`, `S12`←`s12`, `R_a`←`ra` | PMECH, EFD |
| `genroe_array` | `Machines.PSSE.GENROE` | `Tpd0`←`td0p`, `Tppd0`←`td0pp`, `Tpq0`←`tq0p`, `Tppq0`←`tq0pp`, `H`←`h`, `D`←`d`, `Xd`←`xd`, `Xq`←`xq`, `Xpd`←`xdp`, `Xpq`←`xqp`, `Xppd`←`xdpp`, `Xppq`←`xdpp`, `Xl`←`xl`, `S10`←`s10`, `S12`←`s12`, `R_a`←`ra` | PMECH, EFD |
| `gensal_array` | `Machines.PSSE.GENSAL` | `Tpd0`←`td0p`, `Tppd0`←`td0pp`, `Tppq0`←`tq0pp`, `H`←`h`, `D`←`d`, `Xd`←`xd`, `Xq`←`xq`, `Xpd`←`xdp`, `Xppd`←`xdpp`, `Xppq`←`xdpp`, `Xl`←`xl`, `S10`←`s10`, `S12`←`s12`, `R_a`←`ra` | PMECH, EFD |
| `gensae_array` | `Machines.PSSE.GENSAE` | `Tpd0`←`td0p`, `Tppd0`←`td0pp`, `Tppq0`←`tq0pp`, `H`←`h`, `D`←`d`, `Xd`←`xd`, `Xq`←`xq`, `Xpd`←`xdp`, `Xppd`←`xdpp`, `Xppq`←`xdpp`, `Xl`←`xl`, `S10`←`s10`, `S12`←`s12`, `R_a`←`ra` | PMECH, EFD |
| `sexs_array` | `Controls.PSSE.ES.SEXS` | `T_AT_B`←`ta_tb`, `T_B`←`tb`, `K`←`k`, `T_E`←`te`, `E_MIN`←`emin`, `E_MAX`←`emax` | ECOMP←ETERM, XADIFD←XADIFD, EFD0←EFD0, VOEL←const:0, VUEL←const:0, VOTHSG←pss |
| `ieeet1_array` | `Controls.PSSE.ES.IEEET1` | `T_R`←`tr`, `K_A`←`ka`, `T_A`←`ta`, `V_RMAX`←`vrmax`, `V_RMIN`←`vrmin`, `K_E`←`ke`, `T_E`←`te`, `K_F`←`kf`, `T_F`←`tf`, `E_1`←`e1`, `S_EE_1`←`se1`, `E_2`←`e2`, `S_EE_2`←`se2` | ECOMP←ETERM, XADIFD←XADIFD, EFD0←EFD0, VOEL←const:0, VUEL←const:0, VOTHSG←pss |
| `esst1a_array` | `Controls.PSSE.ES.ESST1A` | `T_R`←`tr`, `V_IMAX`←`vimax`, `V_IMIN`←`vimin`, `T_C`←`tc`, `T_B`←`tb`, `T_C1`←`tc1`, `T_B1`←`tb1`, `K_A`←`ka`, `T_A`←`ta`, `V_AMAX`←`vamax`, `V_AMIN`←`vamin`, `V_RMAX`←`vrmax`, `V_RMIN`←`vrmin`, `K_C`←`kc`, `K_F`←`kf`, `T_F`←`tf`, `K_LR`←`klr`, `I_LR`←`ilr` | ECOMP←ETERM, VT←ETERM, XADIFD←XADIFD, EFD0←EFD0, VOEL←const:inf, VUEL←const:0, VUEL2←const:-inf, VUEL3←const:-inf, VOTHSG←pss, VOTHSG2←const:0 |
| `esst4b_array` | `Controls.PSSE.ES.ESST4B` | `T_R`←`tr`, `K_PR`←`kpr`, `K_IR`←`kir`, `V_RMAX`←`vrmax`, `V_RMIN`←`vrmin`, `T_A`←`ta`, `K_PM`←`kpm`, `K_IM`←`kim`, `V_MMAX`←`vmmax`, `V_MMIN`←`vmmin`, `K_G`←`kg`, `K_P`←`kp`, `K_I`←`ki`, `V_BMAX`←`vbmax`, `K_C`←`kc`, `X_L`←`xl`, `THETAP`←`thetap` | ECOMP←ETERM, XADIFD←XADIFD, EFD0←EFD0, VOEL←const:inf, VUEL←const:0, VOTHSG←pss |
| `esac7b_array` | `Controls.PSSE.ES.AC7B` | `T_R`←`tr`, `K_PR`←`kpr`, `K_IR`←`kir`, `K_DR`←`kdr`, `T_DR`←`tdr`, `V_RMIN`←`vrmin`, `V_RMAX`←`vrmax`, `K_PA`←`kpa`, `K_IA`←`kia`, `VA_MIN`←`vamin`, `VA_MAX`←`vamax`, `K_P`←`kp`, `K_L`←`kl`, `T_E`←`te`, `K_C`←`kc`, `K_D`←`kd`, `K_E`←`ke`, `K_F1`←`kf1`, `K_F2`←`kf2`, `K_F3`←`kf3`, `T_F3`←`tf3`, `VE_MIN`←`vemin`, `VFE_MAX`←`vfemax`, `E_1`←`e1`, `S_EE_1`←`se1`, `E_2`←`e2`, `S_EE_2`←`se2` | ECOMP←ETERM, XADIFD←XADIFD, EFD0←EFD0, VOEL←const:0, VUEL←const:0, VOTHSG←pss, VT←ETERM |
| `esac8b_array` | `Controls.PSSE.ES.AC8B` | `T_R`←`tr`, `K_PR`←`kpr`, `K_IR`←`kir`, `K_DR`←`kdr`, `T_DR`←`tdr`, `VPID_MAX`←`vpidmax`, `VPID_MIN`←`vpidmin`, `K_A`←`ka`, `T_A`←`ta`, `V_RMAX`←`vrmax`, `V_RMIN`←`vrmin`, `T_E`←`te`, `K_C`←`kc`, `K_D`←`kd`, `K_E`←`ke`, `E_1`←`e1`, `S_EE_1`←`se1`, `E_2`←`e2`, `S_EE_2`←`se2`, `VFE_MAX`←`vfemax`, `VE_MIN`←`vemin` | ECOMP←ETERM, XADIFD←XADIFD, EFD0←EFD0, VOEL←const:0, VUEL←const:0, VOTHSG←pss |
| `esdc1a_array` | `Controls.PSSE.ES.ESDC1A` | `T_R`←`tr`, `K_A`←`ka`, `T_A`←`ta`, `T_B`←`tb`, `T_C`←`tc`, `V_RMAX`←`vrmax`, `V_RMIN`←`vrmin`, `K_E`←`ke`, `T_E`←`te`, `K_F`←`kf`, `T_F1`←`tf1`, `E_1`←`e1`, `S_EE_1`←`se1`, `E_2`←`e2`, `S_EE_2`←`se2` | ECOMP←ETERM, XADIFD←XADIFD, EFD0←EFD0, VOEL←const:0, VUEL←const:-inf, VOTHSG←pss |
| `ieeex1_array` | `Controls.PSSE.ES.IEEEX1` | `T_R`←`tr`, `K_A`←`ka`, `T_A`←`ta`, `T_B`←`tb`, `T_C`←`tc`, `V_RMAX`←`vrmax`, `V_RMIN`←`vrmin`, `K_E`←`ke`, `T_E`←`te`, `K_F`←`kf`, `T_F`←`tf`, `E_1`←`e1`, `S_EE_1`←`se1`, `E_2`←`e2`, `S_EE_2`←`se2` | ECOMP←ETERM, XADIFD←XADIFD, EFD0←EFD0, VOEL←const:0, VUEL←const:0, VOTHSG←pss |
| `esdc4b_array` | `Controls.PSSE.ES.DC4B` | `T_R`←`tr`, `K_PR`←`kpr`, `K_IR`←`kir`, `K_DR`←`kdr`, `T_DR`←`tdr`, `V_RMAX`←`vrmax`, `V_RMIN`←`vrmin`, `K_A`←`ka`, `T_A`←`ta`, `K_E`←`ke`, `T_E`←`te`, `K_F`←`kf`, `T_F`←`tf`, `E_1`←`e1`, `S_EE_1`←`se1`, `E_2`←`e2`, `S_EE_2`←`se2`, `UEL`←1, `OEL`←1 | ECOMP←ETERM, XADIFD←XADIFD, EFD0←EFD0, VOEL←const:0, VUEL←const:0, VOTHSG←pss, VT←ETERM |
| `esac1a_array` | `Controls.PSSE.ES.ESAC1A` | `T_R`←`tr`, `T_B`←`tb`, `T_C`←`tc`, `K_A`←`ka`, `T_A`←`ta`, `V_AMAX`←`vamax`, `V_AMIN`←`vamin`, `T_E`←`te`, `K_F`←`kf`, `T_F`←`tf`, `K_C`←`kc`, `K_D`←`kd`, `K_E`←`ke`, `E_1`←`e1`, `S_EE_1`←`se1`, `E_2`←`e2`, `S_EE_2`←`se2`, `V_RMAX`←`vrmax`, `V_RMIN`←`vrmin` | ECOMP←ETERM, XADIFD←XADIFD, EFD0←EFD0, VOEL←const:inf, VUEL←const:-inf, VOTHSG←pss |
| `exac1_array` | `Controls.PSSE.ES.EXAC1` | `T_R`←`tr`, `T_B`←`tb`, `T_C`←`tc`, `K_A`←`ka`, `T_A`←`ta`, `V_RMAX`←`vrmax`, `V_RMIN`←`vrmin`, `T_E`←`te`, `K_F`←`kf`, `T_F`←`tf`, `K_C`←`kc`, `K_D`←`kd`, `K_E`←`ke`, `E_1`←`e1`, `S_EE_1`←`se1`, `E_2`←`e2`, `S_EE_2`←`se2` | ECOMP←ETERM, XADIFD←XADIFD, EFD0←EFD0, VOEL←const:0, VUEL←const:0, VOTHSG←pss |
| `exac2_array` | `Controls.PSSE.ES.EXAC2` | `T_R`←`tr`, `T_B`←`tb`, `T_C`←`tc`, `K_A`←`ka`, `T_A`←`ta`, `V_AMAX`←`vamax`, `V_AMIN`←`vamin`, `K_B`←`kb`, `V_RMAX`←`vrmax`, `V_RMIN`←`vrmin`, `T_E`←`te`, `K_L`←`kl`, `K_H`←`kh`, `K_F`←`kf`, `T_F`←`tf`, `K_C`←`kc`, `K_D`←`kd`, `K_E`←`ke`, `V_LR`←`vlr`, `E_1`←`e1`, `S_EE_1`←`se1`, `E_2`←`e2`, `S_EE_2`←`se2` | ECOMP←ETERM, XADIFD←XADIFD, EFD0←EFD0, VOEL←const:0, VUEL←const:0, VOTHSG←pss |
| `scrx_array` | `Controls.PSSE.ES.SCRX` | `T_AT_B`←`ta_tb`, `T_B`←`tb`, `K`←`k`, `T_E`←`te`, `E_MIN`←`emin`, `E_MAX`←`emax`, `C_SWITCH`←`cswitch`, `r_cr_fd`←`rc_rfd` | ECOMP←ETERM, XADIFD←XADIFD, EFD0←EFD0, VOEL←const:0, VUEL←const:0, VOTHSG←pss |
| `tgov1_array` | `Controls.PSSE.TG.TGOV1` | `R`←`r`, `D_t`←`dt`, `T_1`←`t1`, `T_2`←`t2`, `T_3`←`t3`, `V_MAX`←`vmax`, `V_MIN`←`vmin` | SPEED←SPEED, PMECH0←PMECH0 |
| `gast_array` | `Controls.PSSE.TG.GAST` | `R`←`r`, `T_1`←`t1`, `T_2`←`t2`, `T_3`←`t3`, `AT`←`at`, `K_T`←`kt`, `V_MAX`←`vmax`, `V_MIN`←`vmin`, `D_turb`←`dturb` | SPEED←SPEED, PMECH0←PMECH0 |
| `hygov_array` | `Controls.PSSE.TG.HYGOV` | `R`←`r_perm`, `r`←`r_temp`, `T_r`←`tr`, `T_f`←`tf`, `T_g`←`tg`, `VELM`←`velm`, `G_MAX`←`gmax`, `G_MIN`←`gmin`, `T_w`←`tw`, `A_t`←`at`, `D_turb`←`dturb`, `q_NL`←`qnl` | SPEED←SPEED, PMECH0←PMECH0 |
| `ggov1_array` | `Controls.PSSE.TG.GGOV1` | `Rselect`←`rselect`, `Flag`←`flag`, `R`←`r`, `T_pelec`←`tpelec`, `maxerr`←`maxerr`, `minerr`←`minerr`, `Kpgov`←`kpgov`, `Kigov`←`kigov`, `Kdgov`←`kdgov`, `Tdgov`←`tdgov`, `Vmax`←`vmax`, `Vmin`←`vmin`, `Tact`←`tact`, `Kturb`←`kturb`, `Wfnl`←`wfnl`, `Tb`←`tb`, `Tc`←`tc`, `Teng`←`teng`, `Tfload`←`tfload`, `Kpload`←`kpload`, `Kiload`←`kiload`, `Ldref`←`ldref`, `Dm`←`dm`, `Ropen`←`ropen`, `Rclose`←`rclose`, `Kimw`←`kimw`, `Aset`←`aset`, `Ka`←`ka`, `Ta`←`ta`, `Trate`←`trate`, `db`←`db`, `Tsa`←`tsa`, `Tsb`←`tsb`, `Rup`←`rup`, `Rdown`←`rdown`, `DELT`←`delt` | SPEED←SPEED, PELEC←PELEC |
| `ieeeg1_array` | `Controls.PSSE.TG.IEEEG1` | `K`←`k`, `T_1`←`t1`, `T_2`←`t2`, `T_3`←`t3`, `U_o`←`uo`, `U_c`←`uc`, `P_MAX`←`pmax`, `P_MIN`←`pmin`, `T_4`←`t4`, `K_1`←`k1`, `K_2`←`k2`, `T_5`←`t5`, `K_3`←`k3`, `K_4`←`k4`, `T_6`←`t6`, `K_5`←`k5`, `K_6`←`k6`, `T_7`←`t7`, `K_7`←`k7`, `K_8`←`k8` | SPEED_HP←SPEED |
| `ieeest_array` | `Controls.PSSE.PSS.IEEEST` | `A_1`←`a1`, `A_2`←`a2`, `A_3`←`a3`, `A_4`←`a4`, `A_5`←`a5`, `A_6`←`a6`, `T_1`←`t1`, `T_2`←`t2`, `T_3`←`t3`, `T_4`←`t4`, `T_5`←`t5`, `T_6`←`t6`, `K_S`←`ks`, `L_SMAX`←`lsmax`, `L_SMIN`←`lsmin`, `V_CU`←`vcu`, `V_CL`←`vcl` | V_S←sig:1, V_CT←ETERM |
| `pss1a_array` | `Controls.PSSE.PSS.IEEEST` | `A_1`←`a1`, `A_2`←`a2`, `A_3`←0.0, `A_4`←0.0, `A_5`←0.0, `A_6`←0.0, `T_1`←`t1`, `T_2`←`t2`, `T_3`←`t3`, `T_4`←`t4`, `T_5`←`t5`, `T_6`←`t6`, `K_S`←`ks`, `L_SMAX`←`vstmax`, `L_SMIN`←`vstmin`, `V_CU`←`vcu`, `V_CL`←`vcl` | V_S←sig:1, V_CT←ETERM |
| `pss2a_array` | `Controls.PSSE.PSS.PSS2A` | `T_w1`←`tw1`, `T_w2`←`tw2`, `T_6`←`t6`, `T_w3`←`tw3`, `T_w4`←`tw4`, `T_7`←`t7`, `K_S2`←`ks2`, `K_S3`←`ks3`, `T_8`←`t8`, `T_9`←`t9`, `K_S1`←`ks1`, `T_1`←`t1`, `T_2`←`t2`, `T_3`←`t3`, `T_4`←`t4`, `V_STMAX`←`vstmax`, `V_STMIN`←`vstmin`, `M`←`m`, `N`←`n` | V_S1←sig:1, V_S2←sig:3 |
| `regca_array` | `Renewables.PSSE.InverterInterface.REGCA1` | `Lvplsw`←`lvplsw`, `Tg`←`tg`, `rrpwr`←`rrpwr`, `Brkpt`←`brkpt`, `Zerox`←`zerox`, `Lvpl1`←`lvpl1`, `Volim`←`volim`, `lvpnt1`←`lvpnt1`, `lvpnt0`←`lvpnt0`, `Iolim`←`iolim`, `Tfltr`←`tfltr`, `Khv`←`khv`, `Iqrmax`←`iqrmax`, `Iqrmin`←`iqrmin` |  |
| `reeca_array` | `Renewables.PSSE.ElectricalController.REECA1` | `pqflag`←`pqflag`, `Vdip`←`vdip`, `Vup`←`vup`, `Trv`←`trv`, `dbd1`←`dbd1`, `dbd2`←`dbd2`, `Kqv`←`kqv`, `Iqh1`←`iqh1`, `Iql1`←`iql1`, `vref0`←`vref0`, `Iqfrz`←`iqfrz`, `Thld`←`thld`, `Tp`←`tp`, `Qmax`←`qmax`, `Qmin`←`qmin`, `Vmax`←`vmax`, `Vmin`←`vmin`, `Kqp`←`kqp`, `Kqi`←`kqi`, `Kvp`←`kvp`, `Kvi`←`kvi`, `Vbias`←`vref1`, `Tiq`←`tiq`, `dPmax`←`dpmax`, `dPmin`←`dpmin`, `Pmax`←`pmax`, `Pmin`←`pmin`, `Imax`←`imax`, `Tpord`←`tpord`, `Vq1`←`vq1`, `Iq1`←`iq1`, `Vq2`←`vq2`, `Iq2`←`iq2`, `Vq3`←`vq3`, `Iq3`←`iq3`, `Vq4`←`vq4`, `Iq4`←`iq4`, `Vp1`←`vp1`, `Ip1`←`ip1`, `Vp2`←`vp2`, `Ip2`←`ip2`, `Vp3`←`vp3`, `Ip3`←`ip3`, `Vp4`←`vp4`, `Ip4`←`ip4` |  |
| `reecb_array` | `Renewables.PSSE.ElectricalController.REECB1` | `pqflag`←`pqflag`, `Vdip`←`vdip`, `Vup`←`vup`, `Trv`←`trv`, `dbd1`←`dbd1`, `dbd2`←`dbd2`, `Kqv`←`kqv`, `Iqh1`←`iqh1`, `Iql1`←`iql1`, `vref0`←`vref0`, `Tp`←`tp`, `Qmax`←`qmax`, `Qmin`←`qmin`, `Vmax`←`vmax`, `Vmin`←`vmin`, `Kqp`←`kqp`, `Kqi`←`kqi`, `Kvp`←`kvp`, `Kvi`←`kvi`, `Tiq`←`tiq`, `dPmax`←`dpmax`, `dPmin`←`dpmin`, `Pmax`←`pmax`, `Pmin`←`pmin`, `Imax`←`imax`, `Tpord`←`tpord` |  |
| `repca_array` | `Renewables.PSSE.PlantController.REPCA1` | `vcflag`←`vcflag`, `Tfltr`←`tfltr`, `Kp`←`kp`, `Ki`←`ki`, `Tft`←`tft`, `Tfv`←`tfv`, `Vfrz`←`vfrz`, `Rc`←`rc`, `Xc`←`xc`, `Kc`←`kc`, `emax`←`emax`, `emin`←`emin`, `dbd1`←`dbd1`, `dbd2`←`dbd2`, `Qmax`←`qmax`, `Qmin`←`qmin`, `Kpg`←`kpg`, `Kig`←`kig`, `Tp`←`tp`, `fdbd1`←`fdbd1`, `fdbd2`←`fdbd2`, `femax`←`femax`, `femin`←`femin`, `Pmax`←`pmax`, `Pmin`←`pmin`, `Tg`←`tg`, `Ddn`←`ddn`, `Dup`←`dup` | FREQ←fn, branch_ir/ii←PwCurrent, regulate_vr/vi←PwVoltage |
| `zip_load_array` | `Loads.PSSE.Load` | `a`←(`pi`, `qi`), `b`←(`pz`, `qz`), P_0/Q_0/v_0/angle_0←flujo | |
| `exp_load_array` | `Loads.PSAT.VoltageDependent` | `alphap`←`np`, `alphaq`←`nq`, P_0/Q_0/v_0/angle_0←flujo (`kpf`/`kqf` no soportados) | |

| sin equivalente | motivo |
|---|---|
| `sixth_array` | no OpenIPSL PSS/E sixth-order model (PSAT Order6 differs) |
| `stab1_array` | OpenIPSL has no STAB1 |
| `regfma1_array` | grid-forming converter (no OpenIPSL PSS/E model) |
| `regfmb1_array` | grid-forming converter (no OpenIPSL PSS/E model) |
| `dvoc_array` | grid-forming converter (no OpenIPSL PSS/E model) |
| `vsc_hvdc_array` | HVDC link (not exported) |
| `lcc_hvdc_array` | HVDC link (not exported) |
| `playback_array` | playback source (not exported) |
| `oel2c_array` | excitation limiter (no OpenIPSL equivalent) |
| `uel1_array` | excitation limiter (no OpenIPSL equivalent) |
| `uel2c_array` | excitation limiter (no OpenIPSL equivalent) |
| `scl1c_array` | excitation limiter (no OpenIPSL equivalent) |
| `pidgov_array` | OpenIPSL has no PIDGOV |
| `ieeeg3_array` | OpenIPSL has no IEEEG3 |
| `tgov5_array` | OpenIPSL has no TGOV5 |
| `cim5_array` | induction motor (OpenIPSL CIM5 not mapped) |
| `cmpldw_array` | composite load (not in OpenIPSL) |
| `plant_array` | plant templates are expanded by the importers, not here |
| `files` | included files: pass them as --dyn layers (gtopt merge by uid) |

## Defectos de OpenIPSL encontrados

Ver `cases/openipsl_psse/README.md` (texto de los issues propuestos; no
publicados).  `Generic.ULTC` (límite inferior de toma que deja bajar un paso
bajo `m_min`): `cases/openipsl_ultc/README.md`.


`Controls.PSSE.ES.SCRX` (`NonElectrical.Logical.NegCurLogic`) da EFD = 0
con XADIFD < 0 cuando rc/rfd = 0.  En PSS/E ese valor declara una
excitatriz que admite corriente de campo negativa (ayuda de PowerWorld,
*Exciter SCRX*: «Equal 0 for exciter negative field capability»;
PowerSimulationsDynamics.jl, comparado con PSS/E, usa EFD = EX): gtopt
sigue a PSS/E.  Las trazas de referencia de OpenIPSL no llegan a IFD < 0.
