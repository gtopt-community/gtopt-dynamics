# Limitadores de excitación (IEEE 421.5-2016): OEL2C, UEL1, UEL2C, SCL1C

Cuatro limitadores de la norma IEEE 421.5-2016 como grafos
de bloques (`source/models/controller_graphs.cpp`), con su punto de
suma y sus compuertas de toma de control (HV/LV) en las trece
excitatrices del registro.  Un limitador actúa solo si el caso lo
declara: sin `oel2c_array` / `uel1_array` / `uel2c_array` /
`scl1c_array` las trayectorias no cambian (prueba "every exciter,
inactive = unchanged", 11 excitatrices × 2 posiciones, diferencia 0).

## Modelos

| Arreglo | Modelo | Rol | Posición | Referencia de las ecuaciones |
|---|---|---|---|---|
| `oel2c_array` | OEL2C (limitador de sobreexcitación, corriente de campo) | `oel` | 1 suma, 2 compuerta LV | IEEE 421.5-2016 OEL2C; Dynawo `Oel2c` (RTE, MPL-2.0) |
| `uel1_array` | UEL1 (subexcitación, característica circular) | `uel` | 1 suma, 2 compuerta HV | IEEE 421.5-2016 UEL1; Dynawo `Uel1` |
| `uel2c_array` | UEL2C (subexcitación, tabla Q = F(P)) | `uel` | 1 suma, 2 compuerta HV | IEEE 421.5-2016 UEL2C; Dynawo `Uel2c` |
| `scl1c_array` | SCL1C (limitador de corriente de estator) | `scl` | 1 suma (única) | IEEE 421.5-2016 SCL1C; Dynawo `Scl1c` |

Las ecuaciones de Dynawo (MPL-2.0) se leyeron como implementación de
referencia; nada de Dynawo se enlaza ni se copia.

**OEL1B no se implementa.**  Su acoplamiento de salida a la excitatriz
no está definido públicamente y no hay implementación de referencia
abierta; OEL2C cubre la función (tiempo inverso, rampa de la
referencia, PID, posición de suma o de compuerta).

### OEL2C

- Medición: IFD de la máquina (base de máquina, Xad·Ifd) → `Lag(1, troel)`
  → `kact` → IS = I/`itfpu`·`kscale`.
- Calentamiento: `k1`·(IS^`c1` − 1) para el enfriamiento y `k2`·(IS^`c2`
  − 1) para el calentamiento, recortado a [`vinvmin`, `vinvmax`], más la
  parte fija `fixedru` / `fixedrd` (temporizador de tiempo fijo), sobre
  el integrador del temporizador `tint` ∈ [`tmin`, `tmax`] (con
  realimentación `kfb`).  La referencia pasa de `iinst` (instantánea) a
  `ilim` cuando el temporizador llega a `tfcl`, con las tasas `krd` /
  `kru` / `kzru`.
- Error IREF − I → PID (`kpoel`, `kioel`, `kdoel`, `tdoel`) sin windup
  [`voelmin3`, `voelmax3`] → dos adelanto-atraso (`tc1oel`/`tb1oel`,
  `tc2oel`/`tb2oel`) con sus límites → VOEL.
- `ireset` (reposición de la referencia) no se modela: si viene en el
  caso, error `model.unsupported`.

Con `k2` = 1, `c2` = 2 y `tfcl` = 33.75 s el temporizador integra la
curva de sobrecarga de campo de IEEE C50.13, t = 33.75/(IS² − 1).

### UEL1

VUC = |`kuc`·Vt − j·It| (centro) y VUR = `kur`·|Vt| (radio), cada uno
recortado a `vucmax` / `vurmax`; error VUC − VUR → PI (`kul`, `kui`) sin
windup [`vuimin`, `vuimax`] → dos adelanto-atraso (`tu1`..`tu4`) →
VUEL.  La entrada del estabilizador (`kuf`·VF) no se modela: `kuf` ≠ 0
es un error `model.unsupported`.

### UEL2C

VB = Vt filtrado (`tuv`) con piso `vbias`; P/VB^`k1` filtrado (`tup`) →
tabla lineal por tramos F(P) de 2 a 7 puntos (`p1..p7`, `q1..q7`, P
creciente) → Qref = F·VB^`k2` filtrado (`tqref`); Q filtrado (`tuq`);
error Qref − Q por `kfix` (`sw1` = 1) o por el factor de ajuste
(Vt²/`xq` + Q)/|S| filtrado con `tadj` (`sw1` = 0) → PI (`kul`, `kui`)
sin windup → dos adelanto-atraso con límites (`vuelmax1/min1`,
`vuelmax2/min2`) → VUEL.  `kuf` y `kfb` (realimentación VFB de ST7C) no
se modelan.

### SCL1C

|It| filtrado (`tit`) elevado a `k` frente a `isclim`; Q (o la
corriente reactiva, `sw1` = 1) filtrada (`tqscl`); activación por tiempo
fijo `tdscl` (`sw2` = 0) o tiempo inverso con `tinv` (`sw2` = 1); dos PI
sin windup, sobreexcitado (`kpoex`, `kioex`) y subexcitado (`kpuex`,
`kiuex`), en [`vsclmin`, `vsclmax`]; VSCL = VSCLUEL − VSCLOEL (solo punto
de suma).  Con `sw1` = 0 el PI integra Q mientras |It| > `isclim` y
retiene su salida cuando la corriente vuelve al límite.

## Acoplamiento con las excitatrices

Cada limitador entrega dos salidas, ya multiplexadas por su `position`:

- `voel` / `vuel` (punto de suma): la salida del limitador si `position`
  = 1, 0 si no.  SCL1C solo tiene `vscl`.
- `voel_g` / `vuel_g` (compuerta): la salida si `position` = 2; si no
  +10⁴ (OEL, compuerta LV abierta) o −10⁴ (UEL, compuerta HV abierta).

Cada excitatriz recibe cinco entradas opcionales de ranura
(`slot.oel.*`, `slot.uel.*`, `slot.scl.*`); vacías valen 0 (suma) o
±10⁴ (compuertas), así que sin limitador el grafo es el mismo de antes:

| Excitatriz | Punto de suma (VOEL, VUEL, VSCL) | Compuertas HV (UEL) y LV (OEL) después de |
|---|---|---|
| SEXS, IEEET1 | sumador de error `sum` | `sum` |
| IEEEX1, EXAC1, EXAC2, SCRX, ESAC8B, ESAC7B | `verr` | `verr` |
| ESDC4B | `verr` | `vpid` (salida del PID) |
| ESDC1A | `verr` | `ll` (adelanto-atraso) |
| ESAC1A | `verr` | `va` (regulador) |
| ESST4B | `err` | `pim` (PI interno, VM) |
| ESST1A | `verr` (VUEL si `uel` = 1) | VUEL: tras `vi` (`uel` = 2) o tras `vf` (`uel` = 3); VOEL: tras `vf` |

En la ESST1A la posición de la UEL la fija el `uel` de la excitatriz
(1 suma; 2, 3 compuerta); un `position` que no concuerda es un error
`ref.position`.

## JSON, validación, inicialización

- Contratos en `include/gtopt_stability/json/json_dynamic.hpp`; campos
  `Real` obligatorios, `OptReal` / `OptInt` opcionales.  Registro de
  esquema regenerado (`gtopt_dyn --dump-schema` → `schema/registry.json`).
- `validate_case`: `generator` debe existir y tener excitatriz
  (`ref.exciter`); a lo más un limitador por rol y máquina
  (`unique.limiter`); `position` ∈ {1, 2} (SCL1C: 1) (`enum.position`);
  ganancias y constantes de tiempo finitas / positivas / no negativas,
  límites ordenados; tabla F(P) de UEL2C con 2..7 puntos y P creciente
  (`table.points`); campos sin modelar (`ireset`, `kuf`, `kfb`) con
  `model.unsupported`.
- Inicialización: los limitadores se registran antes que las
  excitatrices; la excitatriz lee la salida inicial del limitador ya
  inicializado (punto de suma: 0 si el limitador está inactivo en t =
  0).  Los integradores sin windup que arrancan en un límite fijan su
  modo antes de calcular el residuo inicial (< 1e-10 en todas las
  pruebas).
- Jacobiano analítico contra diferencias finitas en cada modo (prueba
  "flat start and Jacobian"); los PI de SCL1C se apartan del codo del
  recorte antes de la comparación.

## Validación

### Nivel 1: unitario

`test/source/test_excitation_limiters.cpp`: registro y grafos; reglas de
validación; arranque plano y jacobiano; limitador inactivo = trayectoria
idéntica en las 11 excitatrices con caso SMIB de OpenIPSL (SEXS, IEEET1,
IEEEX1, ESDC1A, ESDC4B, ESAC1A, ESAC8B, EXAC1, EXAC2, SCRX, ESST1A) y
ambas posiciones; cada excitatriz lleva la corriente de campo a ILIM con
la OEL2C en ambas posiciones.  ESST4B y ESAC7B tienen el acoplamiento
pero no entran en esa lista (sus casos SMIB son distintos); su grafo pasa
por las mismas pruebas de registro y de esquema.

**Sin verificar contra referencias externas**: no se corrieron OpenIPSL
(no tiene OEL2C / UEL1 / UEL2C / SCL1C), ANDES ni Dynawo con conjuntos de
parámetros comunes.  La comparación de ecuaciones con Dynawo fue por
lectura, sin una repetición numérica.

### Nivel 2: SMIB (GENROU + SEXS de OpenIPSL)

Escalón de Vref en t = 1 s; OEL2C con `k2` = 1, `c2` = 2, `tfcl` =
33.75 s, `itfpu` = 1.01·IFD0: el tiempo de actuación se compara con la
integral exacta del modelo sobre la IS simulada y con la curva C50.13 en
la meseta de IS (la subida de IFD, ~1 s, explica la diferencia):

| ΔVref | IS meseta | t C50.13 [s] | t gtopt [s] | error vs integral | error vs C50.13 |
|---|---|---|---|---|---|
| 0.04 | 1.1348 | 117.27 | 117.28 | 4.5e-05 | 8.4e-05 |

(la prueba imprime la tabla completa para ΔVref = 0.04, 0.06, 0.09,
0.13; tolerancias: 30 ms contra la integral, 5 % + 1 s contra C50.13).

Estado estacionario de cada limitador (60 a 80 s): OEL2C deja IFD en
ILIM (±0.2 %); UEL1 deja VUC = VUR (±1e-3); UEL2C deja Q en Qref = −0.05
p.u. (±0.1 %); SCL1C deja |It| en ISCLIM (±0.1 %) tras su retardo fijo.

Ganancias: con la SEXS (K = 100) un PI rápido (0.5, 2) entra en ciclo
límite contra el lazo del AVR, sobre todo en la compuerta; las pruebas
usan (0.1, 0.1) y, en la compuerta, un rango de salida ±0.1 (el
integrador parte del mínimo y debe superar el error del AVR para tomar
el control).  Es un ajuste de parámetros, no del modelo.

### Nivel 3: Nordic (STEPSS, IEEE PES TR-87)

`cases/stepss_nordic` (ver su README): puntos de operación A y B
convertidos de los datos RAMSES; falla en 4032 en t = 1 s despejada
abriendo 4032-4044 en 1.1 s.  Los resultados de esta sección son **sin
LTCs** (sólo `nordic_<op>.dyn.json`), por lo que el colapso de largo
plazo del punto A (< 3 min en V6 y en Dynawo, que ocurre en t ≈ 175 s)
**no se reproduce**: en V6 y en Dynawo el colapso lo empuja la
restauración de carga de los LTCs desde t ≈ 32-35 s.

Con LTCs ([ltc-shunts.md](ltc-shunts.md)) el caso trae además los 22
LTC2 de V6 en un archivo aparte, `nordic_<op>.ltc.dyn.json`, que se suma
con un segundo `--dyn`; los OEL y los LTC actúan en la misma escala de
tiempo (decenas de segundos) y la prueba "Nordic A with LTCs" de
`test_ltc_shunts.cpp` imprime el orden de actuación de los OEL, los
instantes de toma y el instante de colapso.  Con LTCs los siete OEL de
V6 actúan en su orden (g12 24 s, g14 52 s, g7 63 s, g11 64 s, g6 99 s,
g15 118 s, g16 127 s) y el punto A colapsa, pero hacia los 305 s en vez
de < 180 s; detalle en el README del caso.

Lo que sí se reproduce:

- Flujo de carga contra los resultados de V6: |ΔV| máx. 7.9e-6 (A) y
  1.2e-5 (B).
- Punto A, equilibrio de corto plazo (t = 20 s) contra la curva de
  referencia de Dynawo (DynaWaltz Nordic, mismo evento):

  | Barra | Dynawo | gtopt | diferencia |
  |---|---|---|---|
  | 1041 | 0.9889 | 0.9927 | +3.8e-03 |
  | 4044 | 1.0081 | 1.0108 | +2.7e-03 |
  | 1044 | 0.9776 | 0.9805 | +2.9e-03 |
  | 4042 | 1.0083 | 1.0101 | +1.8e-03 |
  | 4041 | 1.0167 | 1.0175 | +7.6e-04 |
  | 4043 | 1.0089 | 1.0118 | +2.9e-03 |

  (Dynawo usa una falla de 0.025 + j0.025 p.u., gtopt una franca; los
  modelos de máquina y carga son los de cada herramienta.)
- OEL de g12 (tiempo fijo, 20 s): IFD supera su límite 1.8991 en la
  falla; el temporizador ±1 s/s rehecho sobre la IFD simulada llega a 20
  s en t = 22.3 s y gtopt actúa en t = 22.2 s (resolución de salida 0.1
  s).  OEL de g14 (tiempo inverso, ∫(IFD − 3.0618) dt = 18): esperado
  57.37 s, gtopt 57.4 s.  Son los dos primeros limitados de V6 (orden
  V6: g12, g14, g7, g11, g6, g15, g16); los otros cinco solo se limitan
  cuando los LTCs empujan la carga.
- Punto A en 200 s: tensiones casi planas tras los dos limitados (1041:
  0.993 a 20 s → 0.979 a 200 s), sin colapso.  Punto B en 200 s:
  estable y sin ningún OEL en acción, como en V6 (punto seguro).
