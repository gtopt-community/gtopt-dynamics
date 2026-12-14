[English](model-blocks.md) | Español

# Modelos F5 como grafos de bloques estándar

Declaración de cada modelo pendiente como grafo de bloques para la
interfaz `ModelKind` + `BlockDiagramDae` (feat/review-refactor).  Nombres
de parámetro = `docs/dyn-json.md` (CON de PSS/E en minúsculas).
Referencias: IEEE Std 421.5-2016 (excitatrices y PSS), PSS/E Model
Library (HYGOV, IEEEG1, IEEEST), WECC "Solar PV Power Plant Dynamic
Modeling Guide" (2014) y "WECC Second Generation Wind Turbine Models"
(2014) para REGC_A, REEC_A, REPC_A.

Notación: `Lag(K,T)` = K/(1+sT); `LeadLag(Tc,Tb)` = (1+sTc)/(1+sTb);
`Washout(K,T)` = sK/(1+sT); `NWLag` = lag con límites sin windup
(421.5 §E.5); `Int` = integrador; `Clamp` = límite de salida (windup);
`→` arista.  T = 0 en un lag/lead-lag = bloque algebraico (bypass).

## Bloques que faltan en el vocabulario aprobado

| Bloque | Uso | Por qué no basta lo existente |
|---|---|---|
| `MaxGate` / `MinGate` (HV/LV gate) | ESST1A (UEL/OEL, VOS), ESST4B (VM vs VG·Vref) | selección por máx/mín de dos señales, raíz en el cruce |
| `Product` / `Divide` / `Sqrt` (función algebraica) | ESST1A/ESST4B (VT·VRMAX, VB·VM), HYGOV (q/g, h = (q/g)²), REGC (P/V) | no lineal algebraico de 2 entradas |
| `VarClamp` (límites como entradas) | ESST1A Efd ∈ [VT·VRMIN, VT·VRMAX − KC·IFD]; REGC límites Ipmax/Iqmax de REEC | `OutputClamp` tiene límites constantes |
| `RateLimiter` | REGC_A (rrpwr, Iqrmax/Iqrmin), REPC_A | límite de dI/dt de una señal |
| `RateLimitedIntegrator` (vel. + posición sin windup) | IEEEG1 (UO, UC, PMAX, PMIN), HYGOV (VELM, GMAX, GMIN) | integrador cuya entrada se limita (velocidad) y salida sin windup |
| `NWPI` (PI con límites sin windup) | ESST4B (KPR+KIR/s, KPM+KIM/s), REEC/REPC | la forma PI non-windup de 421.5 §E.7 no es `NonWindupLag` |
| `exciter_field_vl` (excitatriz rotativa con límite variable) | ESAC7B, ESAC8B (VE ≤ (VFEMAX − KD·IFD)/(KE + SE(VE)), VE ≥ VEMIN) | `exciter_field` con límites sin windup: el superior es una señal (2.ª entrada, recortada a [`lim_min`, `lim_max`]); en un límite VE = límite exacto (ecuación algebraica, cambio de modo por raíz; se libera por el signo de la derivada que tendría VE libre); si la señal cae bajo VEMIN gana VEMIN (aviso una vez) |
| `init_state` / `init_from` (BlockDecl) | GGOV1 (integrador del limitador de carga fuera del camino de inicialización) | estado inicial de un integrador / PI que la compuerta no elige en t = 0: un valor, o la salida inicial de otro bloque más ese valor |
| entrada `const` con `param` | GGOV1 (Wfnl, Ldref, Aset, 1) | constante: un campo o un número (sin `param`: 0) |
| `saturation` (SE de la excitatriz) | ESAC7B (VFE = (KE + SE(VE))·VE + KD·IFD) | SE(x) genérico: cuadrática por (E1, SE1), (E2, SE2) (IEEE 421.5 / PSS/E) o exponencial `sat_a`·e^(`sat_b`·x); antes solo existía dentro de `exciter_field` |
| `rectifier_efd` (EFD = VE·FEX(IN), IN = c/VE) | ESAC7B (c = KC·IFD); ESAC8B y los AC1A-type lo reusarán | 2 entradas (VE, c); inicialización hacia atrás en forma cerrada por tramo (como `invFEX` de OpenIPSL) con verificación del tramo; EFD0 ≤ 0 con c > 0, o sin tramo consistente (IN ≥ 1), es un error de inicialización que nombra el equipo |
| entrada `machine.mbase` | GGOV1 (Trate: escala MW de turbina ↔ base de máquina) | MVA base de la máquina como constante |
| entrada `system.sbase` | REPC_A (las medidas `bus.*` / `branch.*` en base del sistema a la base de su convertidor, × sbase/mbase) | MVA base del sistema (`options.s_base`) como constante |
| `GraphDecl::init_finish` (paso final de la inicialización) | REPC_A (un Vref ≠ 0 dentro de la banda muerta del resuelto) | función opcional del registro y de una vista del punto inicial (`GraphInitView`: salidas de bloques y entradas `init` por id), llamada después del régimen permanente (hacia atrás/adelante o Newton); puede verificar el registro contra ese punto (error de inicialización que nombra el equipo) y mover una entrada `init` declarada (endpoint `"init"`; nunca un estado, una salida de bloque, una medida ni una ranura manejada).  Después se evalúa el residuo del equipo: sobre 1e-10 es un error de inicialización que nombra el grafo y el paso (nunca un arranque fuera de régimen en silencio).  Preferir la inicialización hacia atrás: usarlo sólo para una regla que el régimen permanente no puede expresar (`test_block_init_finish.cpp`) |
| rama derivativa en la inicialización | PID de PIDGOV, Kdgov de GGOV1 | un washout (o washout_ff, tras ganancias) vale 0 en régimen: en una suma se trata como rama conocida en cero y se resuelve hacia adelante después del camino principal |
| varias ramas lineales en una suma (inicialización) | IEEEG1 y TGOV5 (Pm = K1·y4 + K3·y5 + K5·y6 + K7·y7, todas desde la misma cadena de lags) | si todas las entradas de una suma que llevan a una entrada de inicialización son cadenas lineales en régimen (ganancia, `gain_inv`, lag, lead-lag, limitador) desde un mismo bloque R: G = Σ ± ganancia de cada cadena, sumadas en el orden de los puertos de la suma; R se resuelve hacia atrás con objetivo/G y las cadenas hacia adelante; un limitador de la cadena debe quedar inactivo (si no, error) |
| Newton de régimen permanente (inicialización de respaldo) | TGOV5 (el régimen se cierra por la caldera: PT0 = PSP0) | solo donde la inicialización hacia atrás falla: incógnitas = las del grafo + sus entradas `init`; ecuaciones = sus filas con z' = 0 y los modos en su valor inicial + Pm/Efd = valor de la máquina; inicio = lo que resolvió el paso hacia atrás/adelante, si no 1 p.u. (la entrada `init` parte del valor de máquina de la salida que le corresponde); Jacobiano por diferencias; todo límite inactivo en la solución y ningún modo cambia (si no, error); un mensaje `info` por equipo con iteraciones y residuo |
| `limit_overshoot` de los bloques nuevos | `exciter_field_vl`, `pi`, `rectifier_fex`, `rectifier_efd` | VE contra [VEMIN, clip(in2)] (el límite variable); la PI contra su salida kp·in + x (el integrador puede estar fuera de los límites con la salida libre); FEX (y EFD/VE) en [0, 1] |
| `LeadLag2` (2º orden) | IEEEST (1+A5s+A6s²)/((1+A1s+A2s²)(1+A3s+A4s²)) | evita descomponer polinomios (A2, A4 pueden dar raíces complejas) |
| `Deadband` | REEC_A (dbd1, dbd2), REPC_A (dbd), IEEEG1 opcional | discontinuo, raíces en ±db; con lo = hi (sin banda, p.ej. dbd1 = dbd2 = 0) out = in − lo sin modos ni raíces (las dos raíces coincidirían en un punto y el modo podía quedar en 0 con la entrada fuera) |
| `Piecewise` (tabla lineal) | ESST4B/ESST1A F_EX(I_N) (421.5 §D.3), REGC LVPL, REEC VDL1/VDL2 | función no lineal tabulada / por tramos |
| `Switch` (selector por flag o condición) | PSS (VCU/VCL corte), REEC (Pflag, Qflag, PQflag), REGC (Lvplsw) | conmutación discreta con raíz |
| `FreezeIntegrator` | REEC_A / REPC_A (congelar estados durante Vdip) | integrador con modo congelado |
| `pi_vl` (PI sin windup, límites como señales, congelable) | REEC_A/B (PIQ: kqp, kqi en [vmin, vmax]; PIV: kvp, kvi en [Iqmin, Iqmax]), congelados durante Vdip | la PI de 421.5 §E.7 de `pi` (recorte de la salida kp·in + x y retención del integrador) con el límite inferior en in2, el superior en in3 (señales, como `var_clamp`) y la congelación en in4 (in4 > `thr`, 0.5 por omisión: x' = 0); 4 raíces; la salida sigue libre (sólo se congela el estado), como PSS/E. Retenido en un límite, el estado lo sigue con la constante `t_track` (3e-5 s por omisión): x' = min(ki·in, max(0, (hi − v)/t_track)) en el superior (simétrico en el inferior), v = kp·in + x, de modo que la salida desliza por el límite cuando kp·in decrece (el deslizamiento de Filippov de la PI sin windup, x = hi − kp·in); sale del límite cuando el seguimiento superaría la tasa libre (raíz hi − v = ki·in·t_track) o cuando ki·in cambia de signo; una actualización de modos (en cualquier evento) mantiene la retención mientras v esté dentro de esa holgura, igual que la raíz.  `exit_hyst` h (0 por omisión, el comportamiento anterior): la salida del seguimiento ocurre a (1 + h)·ki·|in|·t_track dentro del límite y el reingreso sigue en el límite, una brecha de h·ki·|in|·t_track contra el castañeteo de las dos raíces en un deslizamiento rígido (x' = ki·in igual que libre en esa franja; la salida queda en el límite hasta salir, desviación ≤ (1 + h)·ki·|in|·t_track). Es la retención discreta de PSS/E con t_track → 0; OpenIPSL (`PIwithVariableLimiter`) en cambio reduce la tasa hacia afuera a cero en una banda T_aw·|ki·in| más allá del límite (T_aw = 1e-4 s; la salida queda sobre el límite) y ANDES usa PITrackAW. `t_track = 0`: sólo la retención por eventos (comportamiento anterior; con kp > 0 y la entrada decreciendo en el límite, el reingreso se pierde y el estado se integra más allá) |
| `lag_freeze` (lag congelable) | REEC_A/B (Tiq de Qext/V, Pord con Pmin/Pmax) | T x' = k·in − x salvo con in2 > `thr` (x' = 0); límites sin windup estáticos opcionales (`NonWindup`); la tasa dPmin/dPmax de Pref va en un `rate_limiter` delante |
| `sqrt` con `eps` (raíz con histéresis en cero) | REEC_A/B: el círculo √(Imax² − I²) de ambas prioridades (`eps` = 1e-12 p.u.²) | out = √max(in, 0) con `eps` = 0 (por omisión, sin raíces, idéntico al anterior); con `eps` > 0 out = 0 (modo 0, sin dependencia de in) hasta que in sube sobre `eps` (raíz; la salida salta de 0 a √eps) y √in (modo 1) hasta que in baja de eps/2 (raíz; salto de √(eps/2) a 0). Desviación del modelo ≤ √eps (1e-6 p.u.), sólo mientras in < eps. Motivo: con el mando prioritario sobre Imax el argumento es 0 salvo redondeo (±1 ulp ≈ 2e-16, el Newton resuelve Iqcmd hasta el último bit) y √ lo amplifica a ~1e-8 p.u. en una incógnita algebraica: con atol 1e-9 el Newton no converge y el paso cae a h_min (OpenIPSL REECA1 CurrentLimitQ a 2.0475 s); al salir del círculo el argumento crece como t − t0 y √ da una derivada no acotada. La salida en eps/2 (y no en 0) porque el argumento vuelve exactamente a 0 cuando el mando se recorta de nuevo, sin cruce que detectar |
| `Fex` | rectificador 421.5 (F_EX = f(KC·IFD/VE)) | caso particular de `Piecewise` con 3 tramos analíticos; puede ser `Piecewise` |

Las entradas de máquina (VT, IT, IFD, ω, Pe, Pm) son puertos del modelo
de máquina; los ICON de PSS (`ics`) eligen la señal de entrada.

### Qué falta además de los bloques (interfaz 90d8ffc)

Revisado contra `block_graph.hpp` / `block_diagram_dae.cpp` de
feat/review-refactor 82df6b1: ningún modelo F5 pendiente se declara
completo con los kernels actuales (sum, gain, gain_inv, lag, lead_lag,
washout, exciter_field, limiter).  Además del vocabulario de la tabla:

| Falta | Kernel / endpoint | Modelos |
|---|---|---|
| Integrador puro (x' = k·in, con límites sin windup) | kernel `integrator` | HYGOV (turbina q), IEEEG1, REEC/REPC (PI) |
| Pe, Pacc = Pm − Pe | endpoint `machine.pe`, `machine.pm` como fuente | IEEEST/PSS1A (`ics` 3, 4), PSS2A (`ics2` = Pe) |
| IFD (corriente de campo) | endpoint `machine.ifd` | ESST1A (klr, kc), ESST4B (kc) |
| IT fasorial (Vt, It complejos) | endpoints `machine.vt_re/im`, `machine.it_re/im` | ESST4B (VE), REPC_A (Q medida) |
| Frecuencia de barra | endpoint `bus.f` | IEEEST/PSS1A `ics` 2, PSS2A, REPC_A |
| Selección de entrada por ICON | `Switch` o elección en la declaración | IEEEST, PSS1A, PSS2A |

### Fuentes de señal: máquina y convertidor (`signal_source.hpp`)

Un endpoint es `<ámbito>.<señal>`; el ámbito nombra un `SignalSource`,
el dispositivo al que se ata el grafo según `GraphDecl::target`
(`"machine"` por omisión; `"converter"` para REEC, rol
`converter_control`).  Un grafo sólo usa endpoints de su objetivo (lo
verifica `graph_ok` en compilación).

| Ámbito | Fuentes | Sumideros |
|---|---|---|
| `machine` | `vt`, `vt_re`, `vt_im`, `dw`, `pe`, `pm`, `pacc`, `ifd`, `it_re`, `it_im`, `qe`, `id`, `iq` | `efd`, `pm` |
| `converter` (REGC_A) | `vt`, `vt_re`, `vt_im`, `vf`, `ip`, `iq`, `ip_out`, `iq_out`, `pe`, `qe` | `ipcmd`, `iqcmd` |

Todas en p.u. de la base de la máquina / convertidor (`mbase`).  Un
sumidero admite un solo conductor (un segundo grafo sobre el mismo
`converter.iqcmd` es error de construcción).  El ámbito es todo lo que
precede al último punto, así que medidas remotas (REPC_A: P/Q de la
rama del punto de conexión, V/f de una barra remota) entran después como
`branch.<uid>.p` / `bus.<uid>.v` sin cambiar la interfaz: otro
`SignalSource` por ámbito.  El reparto de una consigna de planta a
varios convertidores usa señales de slot (una salida, cualquier número
de entradas); agrupar por planta en vez de por generador llega con
REPC_A.

Con sólo los kernels actuales, IEEEST/PSS1A con `ics` = 1 y filtro
`LeadLag2` degenerado (a1..a6 = 0) cabrían, pero un `GraphDecl` debe
cubrir todos los datos válidos del modelo: se espera el vocabulario en
vez de declarar casos particulares.

## Excitatrices

### ESST1A (421.5 §7.1)
- Entrada: `Lag(1,tr)` de VT → Vc.
- `Sum`: Vref − Vc + VS(PSS, si `vos`=1) [+ VUEL si `uel`=1] − VF.
- `Clamp(vimin, vimax)` → `LeadLag(tc,tb)` → `LeadLag(tc1,tb1)`.
- `NWLag(ka, ta; vamin, vamax)` → VA.
- `MaxGate`(VA, VUEL) si `uel`=2 (UEL en compuerta HV); `vos`=2 suma VS
  después del regulador.
- `Sum`: − klr·max(0, IFD − ilr) (`Product` + `MaxGate` con 0).
- `VarClamp`: Efd ∈ [VT·vrmin, VT·vrmax − kc·IFD] (`Product`).
- Realimentación: `Washout(kf, tf)` de Efd → VF.

### ESST4B (421.5 §7.4) — implementado (`esst4b_graph`)
- `Lag(1,tr)` de VT → Vc; `Sum` Vref − Vc + VS.
- `pi(kpr, kir; vrmin, vrmax)` → `Lag(1, ta)` (sin límites, como el
  `VA` de OpenIPSL) → VA.
- `Sum` VA − kg·Efd → `pi(kpm, kim; vmmin, vmmax)` → VM.
- VE = |kp·e^(jθp)·VT + j(ki + kp·e^(jθp)·xl)·IT|: ocho `gain`, dos
  `sum`, dos `product` y `sqrt` sobre `machine.vt_re/im`,
  `machine.it_re/im`.
- I_N = kc·IFD/VE (`divide`) → `rectifier_fex`(I_N) → VB = VE·FEX,
  `limiter(·, vbmax)`.
- Efd = VB·VM (`product`), a una `sum` con estado (rompe el lazo
  algebraico de kg·Efd).

### IEEET1 / SEXS (ya implementados, para el mismo vocabulario)
- SEXS: `LeadLag(ta_tb·tb, tb)` → `NWLag(k, te; emin, emax)`.
- IEEET1: `Lag(1,tr)`, `NWLag(ka, ta; vrmin, vrmax)`, `Int` de excitatriz
  con `Saturation` (cuadrática o exponencial), `Washout(kf, tf)`.

## Gobernadores

### HYGOV (PSS/E)
- `Sum`: e = nref − Δω − r_perm·c.
- `Lag(1, tf)` → regulador de caída transitoria
  (1 + s·tr)/(r_temp·tr·s) = `Gain(1/r_temp)` + `RateLimitedIntegrator`
  (1/(r_temp·tr); velocidad `velm`, posición `gmin`, `gmax`) → c.
- `Lag(1, tg)` de c → g (posición de compuerta).
- Turbina: h = (q/g)² (`Divide`, `Product`); `Int`: dq/dt = (1 − h)/tw.
- Pm = at·h·(q − qnl) − dturb·g·Δω (`Product`, `Sum`).

### IEEEG1 (PSS/E)
- Δω → `LeadLag(t2, t1)`·k → `Sum` con Pref.
- `Gain(1/t3)` → `RateLimitedIntegrator(uc, uo; pmin, pmax)` → posición
  de válvula.
- 4 etapas `Lag(1, t4)`, `Lag(1, t5)`, `Lag(1, t6)`, `Lag(1, t7)` en
  cascada; Pm_HP = Σ k1,k3,k5,k7 · salida de etapa, Pm_LP = Σ k2,k4,k6,k8
  (`Gain` + `Sum`); `ibus2`/`im2` = segunda máquina (cross-compound).

## Estabilizadores

### IEEEST (PSS/E)
- Señal (`ics`: 1 ω, 3 Pe, 4 Pacc, ...) → `LeadLag2`(a1..a6) →
  `LeadLag(t1,t2)` → `LeadLag(t3,t4)` → `Washout(ks·t5, t6)` →
  `Clamp(lsmin, lsmax)` → `Switch` VCU/VCL: VS = 0 si VT ∉ [vcl, vcu]
  (vcu/vcl = 0 → sin corte).

### PSS1A (421.5 §9.1)
- Señal → `Lag2`(a1, a2) = 1/(1+a1 s+a2 s²) (`LeadLag2` con numerador 1)
  → `LeadLag(t1,t2)` → `LeadLag(t3,t4)` → `Washout(ks·t5, t6)` →
  `Clamp(vstmin, vstmax)` → `Switch` VCU/VCL.

### PSS2A (421.5 §9.2)
- Entrada 1 (`ics1`): `Washout(1, tw1)` → `Washout(1, tw2)` →
  `Lag(1, t6)`.
- Entrada 2 (`ics2`): `Washout(1, tw3)` → `Washout(1, tw4)` →
  `Lag(ks2, t7)`.
- `Sum`(entrada 1 + ks3·entrada 2) → filtro rampa:
  [`LeadLag(t8, t9)` seguido de (m−1) × `Lag(1, t9)`] repetido n veces
  (sólo bloques existentes) → `Sum` − entrada 2 → `Gain(ks1)` →
  `LeadLag(t1,t2)` → `LeadLag(t3,t4)` → `Clamp(vstmin, vstmax)`.

## WECC IBR (2ª generación)

### REGC_A (convertidor)
- Ip_cmd → `RateLimiter(rrpwr)` (sólo al subir, recuperación) →
  `Lag(1, tg)` → Ip; LVPL: `Piecewise`(Vt; zerox, brkpt, lvpl1) →
  `VarClamp` sobre Ip_cmd (si `lvplsw`).
- Iq_cmd → `RateLimiter(iqrmax, iqrmin)` → `Lag(1, tg)` → Iq.
- Baja tensión: `Piecewise`(Vt; lvpnt0, lvpnt1) multiplica Ip (`Product`).
- Alta tensión: corriente reactiva adicional `Gain(khv)·max(0, Vt − volim)`
  (`MaxGate` con 0).
- Vt `Lag(1, tfltr)` → V filtrada; inyección de corriente a la red
  (puerto de corriente, no máquina síncrona).

### REEC_A (control eléctrico) — implementado (`reeca_graph`, `openipsl-unverified`)
Grafo de 53 bloques sobre la interfaz del convertidor (`converter.vt/pe/qe`
→ `converter.ipcmd/iqcmd`), según la estructura de OpenIPSL
`Electrical.Renewables.PSSE.ElectricalController.REECA1`; validado contra
los ocho tests SMIB de OpenIPSL (`cases/openipsl_reeca1/README.md`: hasta
1e-8 p.u. con tolerancia estricta sin control de tensión; el control de
tensión converge a OpenIPSL cuando `t_track` → 0).  Detalles propios:
- PIQ y PIV son `pi_vl` con `t_track` = `reeca.t_track` (3e-5 s por
  omisión; 0 = retención por eventos) y `exit_hyst` = `reeca.exit_hyst`
  (0 por omisión).  Con exit_hyst = 1 y t_track = 1e-6 s, tolerancia por
  omisión: VoltageControl 744 pasos / 49 raíces (3478 / 1808 sin
  histéresis), VoltageQControl 979 / 66 (2693 / 1096), VoltageControlP
  2810 / 1054 (3831 / 2049: la salida de seguimiento de la PIV sobre un
  Iqmax que sube tras el despeje; exit_hyst = 3 lo quita, 817 / 60, pero
  VoltageQControl empeora a 2.2e-3 p.u.; rtol 1e-7 también, 52 raíces;
  `cases/openipsl_reeca1/README.md`; `--log-level trace` registra cada
  cruce de un grafo de bloques: bloque, raíz local, t y modos previos);
  Vt 5.9e-4 / 2.4e-3 / 8.5e-4
  p.u., no mejor que 3e-5 s sin histéresis (2.1e-4 / 2.4e-3 / 2.2e-4).
  Con exit_hyst = 1 a 3e-5 s: 2.1e-4 / 2.4e-3 / 1.9e-4 p.u., 780 / 733 /
  935 pasos; no cambia la elección del valor por omisión.
- Vref0 = 0 elige la Vf inicial al construir el grafo (ganancia constante
  `vref0 == 0`, sin conmutación en ejecución); 0 < Vref0 < 0.5 avisa.
- dPmin/dPmax: `rate_convention` "wecc" (por omisión: dPref/dt, WECC REMTF
  2014, EPRI 3002006525, PSS/E) o "andes" (tpfilt·dPref/dt, `LagRate` de
  ANDES REECA1); OpenIPSL limita (Psel − Pord) antes de 1/Tpord (no
  reproducido).  Filtro `tpfilt` 0.02 s por omisión.
- Círculo √(Imax² − I²) con `sqrt` `eps` = 1e-12 p.u.² en ambas
  prioridades (ver la fila de `sqrt` con `eps`).
- Thld/Thld2/Iqfrz: aviso (OpenIPSL no los modela); `options.reec_thld:
  error` los rechaza.  pflag = 1 (velocidad) no está soportado.
- Por qué `t_track` = 3e-5 s por omisión: la salida de la PI queda
  dentro del límite a lo más t_track·ki·|in|, así que con tolerancia
  estricta el error frente a la retención discreta de PSS/E (y frente a
  OpenIPSL, cuya salida queda sobre el límite) es lineal en t_track.  Con
  la tolerancia por omisión (la de los usuarios) manda en cambio el error
  de integración: el peor caso (VoltageControlP, por el círculo de
  prioridad P) queda en 2.4e-3 p.u. entre 3e-4 y 1e-6 s, y los otros
  dos ensayos quedan en 1.7e-4..5.2e-4 p.u. entre 3e-5 y 1e-6 s.  Con
  1e-6 s el deslizamiento es rígido: la salida del límite (raíz de
  seguimiento frente a tasa libre) entra y sale una y otra vez
  (VoltageControl 1808 raíces y 3478 pasos frente a 49 y 736 con 3e-5 s),
  sin más pasos rechazados.  3e-5 s tiene el menor peor caso por ensayo
  con la tolerancia por omisión (Vt 2.1e-4 / 2.4e-3 / 2.2e-4 p.u. frente
  a 1.7e-4 / 2.4e-3 / 5.2e-4 con 1e-5 s) con el mismo costo (736 / 768 /
  944 pasos, 49 / 54 / 65 raíces; 747 / 805 / 940 y 49 / 60 / 64 con
  1e-5 s).  Con tolerancia estricta 3e-5 s queda en 1.5e-4..2.1e-4 p.u.
  (lineal en t_track).
  Recomendación: 1e-6 s en estudios a tolerancia estricta (`--rtol 1e-8
  --atol 1e-9`).  Las cifras son posteriores a la corrección de la
  retención en las actualizaciones de modo (un evento de otro bloque
  soltaba el límite; antes 1e-6 s daba 5.5e-3 p.u. con la tolerancia por
  omisión).  Error
  máximo de Vt / Iq frente a OpenIPSL [p.u.] en los ensayos de control de
  tensión de `cases/openipsl_reeca1`:

  | t_track [s] | tolerancia | VoltageControl | VoltageControlP | VoltageQControl |
  |---|---|---|---|---|
  | 1e-3 | omisión | 5.5e-3 / 1.1e-2 | 5.0e-3 / 1.0e-2 | 4.9e-3 / 1.0e-2 |
  | 3e-4 | omisión | 1.7e-3 / 3.5e-3 | 2.4e-3 / 4.4e-3 | 1.9e-3 / 3.8e-3 |
  | 1e-4 | omisión | 5.4e-4 / 1.1e-3 | 2.4e-3 / 4.4e-3 | 6.6e-4 / 1.3e-3 |
  | 3e-5 | omisión | 2.1e-4 / 4.2e-4 | 2.4e-3 / 4.4e-3 | 2.2e-4 / 4.4e-4 |
  | 1e-5 | omisión | 1.7e-4 / 2.4e-4 | 2.4e-3 / 4.4e-3 | 5.2e-4 / 1.1e-3 |
  | 1e-6 | omisión | 1.7e-4 / 2.7e-4 | 2.4e-3 / 4.4e-3 | 2.7e-4 / 5.4e-4 |
  | 1e-3 | estricta | 5.5e-3 / 1.1e-2 | 5.4e-3 / 1.1e-2 | 4.9e-3 / 1.0e-2 |
  | 1e-4 | estricta | 5.6e-4 / 1.2e-3 | 5.0e-4 / 1.0e-3 | 6.7e-4 / 1.4e-3 |
  | 3e-5 | estricta | 1.8e-4 / 3.6e-4 | 1.5e-4 / 3.1e-4 | 2.1e-4 / 4.3e-4 |
  | 1e-5 | estricta | 6.4e-5 / 1.3e-4 | 5.3e-5 / 1.1e-4 | 9.8e-5 / 2.0e-4 |
  | 1e-6 | estricta | 1.2e-5 / 2.5e-5 | 7.6e-6 / 1.5e-5 | 7.1e-5 / 1.4e-4 |

  El piso de VoltageQControl (7.1e-5 p.u. a 1e-6 s) es el T_aw = 1e-4 s
  del antiwindup de OpenIPSL, no de gtopt: con T_aw = 1e-6 s en las dos
  PI de OpenIPSL queda en 7.3e-6 p.u. (VoltageControl 6.2e-6,
  VoltageControlP 5.0e-6; `cases/openipsl_reeca1/README.md`).

  Los otros cinco ensayos (límites de corriente, inyección en la caída)
  no cambian entre 1e-4 y 1e-5 s (`cases/openipsl_reeca1/README.md`,
  con el valor por omisión 3e-5 s).

Bloques de diseño (vocabulario original):
- Vt `Lag(1, trv)`; `Switch` Vdip (Vt < vdip o > vup → congela,
  `FreezeIntegrator` en los PI).
- Q: `Switch`(pfflag: Q fijo o fp), `Clamp(qmin, qmax)`, `Sum` − Qgen →
  `NWPI(kqp, kqi; vmin, vmax)` (vflag) → `NWPI(kvp, kvi; iqmin, iqmax)`;
  `Switch`(qflag) entre lazos.
- Inyección de dip: `Deadband(dbd1, dbd2)` de (Vref0 − V) → `Gain(kqv)` →
  `Clamp(iqll, iqhl)` → Iqinj (`Switch` durante Vdip, `thld` retención).
- P: Pref `Lag(1, tpord)` con `RateLimiter(dpmin, dpmax)` y
  `Clamp(pmin, pmax)`; `Divide` por V → Ip_cmd.
- Límite de corriente: `Piecewise` VDL1/VDL2 → Iqmax/Ipmax con
  prioridad `pqflag` (`Function` √(Imax² − I²)) → `VarClamp`.

### REEC_B (control eléctrico) — implementado (`reecb_graph`, `openipsl-unverified`)
Grafo de 45 bloques: el de REEC_A con las diferencias de REEC_B (WECC
REMTF 2014; PSS/E REECB1; los REECB1 de OpenIPSL, ANDES y
PowerSimulationsDynamics):
- sin VDL1/VDL2: prioridad Q Iqmax = Imax, Ipmax = √(Imax² − Iqcmd²);
  prioridad P Ipmax = Imax, Iqmax = √(Imax² − Ipcmd²) (`sqrt` `eps` =
  1e-12 p.u.²);
- sin Vref1: Vsel = vflag ? PIQ : PFsel (la referencia de Q usada como
  referencia de tensión, como el V_oc = Q_ext − V_t,flt de
  PowerSimulationsDynamics);
- Iqinj = clip(Kqv·db(Vref0 − Vf), Iql1, Iqh1) se suma siempre (sin el
  conmutador de la caída ni Thld/Iqfrz); la caída sigue congelando PIQ,
  PIV, el lag Tiq y Pord;
- sin PFLAG; `t_track`, `tpfilt` y `rate_convention` como REEC_A.

Validación (`cases/openipsl_reecb1/README.md`): REGCA1 + REECB1 (el `PV`
de OpenIPSL) en la red de los ensayos REECA1 de OpenIPSL con sus ocho
juegos de datos.  Con tolerancia estricta CurrentLimitP/Q/Circle y
VoltageDipTiqHold coinciden con OpenIPSL hasta 1.4e-7 p.u. (Vt) y
1.3e-6 p.u. (Ipcmd).  Diferencias con OpenIPSL REECB1, documentadas y no
reproducidas:
- PIQ y PIV de OpenIPSL son integrador + limitador de salida (con
  windup): en VoltageControl el estado de PIV llega a 6.3 p.u., Iqcmd
  queda en Imax hasta 0.1 s después del despeje y Vt sube a 1.507 p.u.
  (REECB1 no tiene antiwindup; REECA1 usa `PIwithVariableLimiter` /
  `PIwithNoVariableLimiter`, cuyo antiwindup OpenIPSL rehízo en #467 /
  #476; borrador de reporte sin publicar en
  `cases/openipsl_reecb1/reference/upstream_reecb1_windup.md`).
  gtopt usa la PI sin windup de PSS/E; en los tres ensayos de control de
  tensión REEC_B coincide con REEC_A hasta 1e-7 p.u. (`test_reecb.cpp`),
  y REEC_A con el REECA1 corregido de OpenIPSL.
- Con vflag = 0 OpenIPSL usa Vref0 como referencia de tensión (ANDES usa
  0, PSID y WECC la referencia de Q); gtopt sigue a WECC.
- VoltageDipInjection (Vref0 = 1.05 ≠ V0): OpenIPSL no parte en régimen
  permanente (el lag Tiq parte en Iqcmd0 − Iqinj0 con entrada
  Qext/V = Iqcmd0, deriva 8.8e-3 p.u. de Iqcmd en 6 s); gtopt inicializa
  Qext para el régimen permanente.
- ANDES REECB1 integra en PIV la referencia Vsel sin restar Vf; no se
  sigue.

### REPC_A (control de planta) — implementado (`repca_graph`, `openipsl-unverified`)
Grafo de 44 bloques (WECC REMTF 2014; PSS/E REPCA1; el REPCA1 de
OpenIPSL `Electrical.Renewables.PSSE.PlantController.REPCA1`, el de ANDES
2.0.0 `andes/models/renewable/repca1.py`).  Rol `plant_control`: sus
salidas `pref` / `qext` son las ranuras `slot.converter_control.pref` /
`qext`, que manejan las entradas `pref` / `qext` de los REEC_A / REEC_B
listados en `reec` (por omisión, los del propio generador).
- Medidas (base del sistema, pasadas a la del convertidor con
  k = sbase/mbase, entrada `system.sbase`): V de `busr`, la corriente
  y la potencia S = V·I* de la línea `line` en su extremo `line_end`
  (`branch.*`), la frecuencia `bus.f` de `busr` con el medidor de
  `tf_meter` = 0.02 s (el mismo medidor de barra de IEEEST / PSS1A
  `ics` 2, compartido por barra y constante).
- Q / V: Vcomp = |V − (rc + j·xc)·I| (`vcflag` 1) o V + kc·Q
  (`vcflag` 0) → `lag` tfltr; Qbranch → `lag` tfltr; `refflag` elige
  ref − Vf o ref − Qf (`select_switch`) → `deadband` dbd1/dbd2 →
  `limiter` emin/emax → `pi_vl` (kp, ki; qmin, qmax; congelado mientras
  V(busr) < vfrz) → `lead_lag` (tft, tfv) → Qext.
- P: Plant_pref − `lag` tp de Pbranch + ddn·min(db(1 − f), 0) +
  dup·max(db(1 − f), 0) (`deadband` fdbd1/fdbd2) → `limiter` femin/femax
  → `pi_vl` (kpg, kig; pmin, pmax) → `lag` tg → Pref si `fflag` = 1;
  con `fflag` = 0, Pref = Plant_pref (el PI queda con entrada 0).
- Inicialización hacia atrás desde los REEC: las entradas `init` son
  `ref` (Vref o Qref según `refflag`) y `plant_pref`; `share` "equal"
  (copia por unidad de PSS/E) o "init" (reparto por los valores
  iniciales, `test_block_fanout.cpp`).
- `vref`: 0 (por omisión) = Vref resuelto al inicializar (PSS/E).  Un
  `vref` ≠ 0 lo comprueba el paso `init_finish`: si |vref − Vcomp0| cae
  fuera de [dbd1, dbd2] es un error de inicialización que nombra el
  REPC, vref y Vcomp0 [p.u.]; dentro, Vref := vref (régimen permanente
  porque la banda muerta anula el error).  Los escalones de consigna
  son `reference_change` con `ref` = `ref` o `plant_pref`.

Validación (`cases/openipsl_repca1/README.md`,
`cases/andes_ieee14_regca/README.md`, `test_repca.cpp`):
- OpenIPSL `Tests.Renewable.PSSE.PVPlant` (REGCA1 + REECB1 + REPCA1) y
  variantes de control Q, Q + P, V con compensación de caída y V con
  estatismo: con tolerancia estricta hasta 2.1e-7 p.u. en Vt, 9.6e-8
  p.u. en Qext, 1.0e-7 p.u. en Pref y 5.6e-6 p.u. en Ipcmd.
- ANDES IEEE 14 (REPC en la barra 2, línea 2-3 medida): escalón de Qref
  y de Plant_pref; con la línea sin carga capacitiva en ambas
  herramientas el lazo Q coincide hasta 8.1e-5 p.u. (Qext).

Diferencias, documentadas y no reproducidas:
- OpenIPSL calcula Pbranch / Qbranch como V(busr)·I(línea)* (la tensión
  regulada por una corriente medida en otro punto); gtopt usa S en el
  extremo `line_end` (una potencia física).  Coinciden si busr =
  line_end; si no, la validación avisa (`topology.measurement`).
- OpenIPSL declara `Vref0` pero no lo usa: el modo V parte con
  Vref = v_0 (la tensión del flujo de carga), no con Vcomp0, así que con
  compensación de caída o estatismo no parte en régimen permanente
  (PVPlant: 1.04e-4 p.u. de diferencia).  gtopt resuelve Vref = Vcomp0
  o rechaza un `vref` fuera de la banda muerta.
- OpenIPSL alimenta la frecuencia como un parámetro (fn constante en el
  ensayo); gtopt la mide (`bus.f`, `tf_meter`).  Las variantes con
  fflag ponen Ddn = 0 en ambas herramientas.
- El PI de P de OpenIPSL es integrador + limitador Pmin/Pmax a la
  salida (con windup); gtopt usa el PI sin windup (`pi_vl`, como el de
  Q).  Sólo difiere con Pmin/Pmax activos.
- REECB1 de OpenIPSL trae Trv = 0 (sin filtro); gtopt exige trv > 0:
  las variantes usan Trv = 0.02 s y el PVPlant original se compara con
  trv = 1e-4 s (6.7e-5 p.u. en Iqcmd).
- ANDES: Pext / Qext son incrementos sobre el Pref0 / Qref0 del REEC;
  la corriente de la línea sale de r + jx (sin carga capacitiva ni
  taps: su Qline es la de gtopt más b/2·V², 0.0232 p.u. en la línea 2-3
  del IEEE 14); PI con `PITrackAW` (ks = 2); Vfrz retiene la entrada del
  PI (`VarHold`); PLflag; valores por omisión distintos de OpenIPSL.
