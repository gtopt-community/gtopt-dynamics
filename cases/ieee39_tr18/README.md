# IEEE 39 barras del IEEE PES TR-18 (caso base MATLAB)

Reproducción del sistema de 10 máquinas y 39 barras ("New England
reducido") del benchmark de pequeña señal del IEEE PES Task Force on
Benchmark Systems for Stability Controls, en su implementación de
referencia MATLAB:

- I. Hiskens, *IEEE 10-generator, 39-bus system*, reporte de estudio
  MATLAB del Task Force, 19-11-2013 (datos, modelos, flujo de carga,
  valores propios y simulación).
- IEEE PES TR-18, *Benchmark Systems for Small-Signal Stability Analysis
  and Control* (agosto 2015), y el artículo compañero: C. Cañizares et
  al., "Benchmark models for the analysis and control of small-signal
  oscillatory dynamics in power systems", IEEE Trans. Power Syst. 32(1),
  2017, doi:10.1109/TPWRS.2016.2561263 (§IV-D: el sistema se validó con
  los valores propios de MATLAB y PacDyn; nueve modos electromecánicos).
- Sitio original del Task Force: `http://www.sel.eesc.usp.br/ieee/`
  (`IEEE39/data/base/`: `Ared`, `Aeig`, `x0`, `y0`, `time`, `x`, `y`),
  hoy fuera de línea; copia del Internet Archive.

Los archivos del Task Force **no tienen licencia**: se usan sólo como
referencia y **no** están en este repositorio.  Aquí van únicamente los
parámetros de las tablas del reporte (los datos IEEE 39 de Athay et al.
1979), el generador del caso y el script de comparación; la prueba C++
fija sólo los nueve valores propios electromecánicos.

## Archivos

| Archivo | Contenido |
|---|---|
| `make_case.py` | genera los tres JSON desde las tablas 1–8 del reporte (`python3 make_case.py`) |
| `ieee39_tr18.net.json` | red: 39 barras, 34 líneas + 12 transformadores, 10 unidades, 19 cargas |
| `ieee39_tr18.dyn.json` | máquinas, AVR, PSS y cargas; sin eventos (análisis modal) |
| `ieee39_tr18_fault.dyn.json` | lo mismo con la falla de la §4 del reporte |
| `compare.py` | comparación contra los archivos del Task Force (`--ref DIR`) |

## Modelo del reporte y su correspondencia

| Elemento | TR-18 (MATLAB) | gtopt-dynamics | Exacto |
|---|---|---|---|
| Máquinas | dos ejes (4º orden; Sauer–Pai pp. 101–103): E'q, E'd, δ, ω; Ra = 0, sin saturación, D = 0 | `sixth_array` con T''d0 = T''q0 = 1e-5 s y X''d = X''q = min(X'd, X'q) | límite T'' → 0 (ver abajo) |
| Oscilación | ω̇ = (Tm − Te − Dω)/M, Tm constante, Te = ψd iq − ψq id, ω en rad/s | `swing: "power"` (2H Δω̇ = Pm − Te), d = 0 | sí |
| Inercia | M = 2H/(120π), H en base 100 MVA (tabla 1) | `h`, `mbase` = 100 | sí |
| Unidad 10 | T'q0 = 0 cambiado a 0,1 s por el reporte (§1.1.2) | `tq0p` = 0,1 | sí |
| AVR | estática `smp_lim`: transductor 1/(1+sTR), adelanto-atraso (1+sTC)/(1+sTB), KA/(1+sTA) con Efd ∈ [−5, 5] no-windup; TR 0,01, TC 1, TB 10, KA 200, TA 0,015 | `esst1a_array`: TR, TC, TB, KA, TA; VAMAX/VAMIN = ±5; TC1 = TB1 sin dar (sin segundo adelanto-atraso); KC = KF = 0; VRMAX/VRMIN = ±99 | sí (zona lineal y límite de Efd) |
| PSS | `conv`: K·ω (ω en rad/s), lavado sTW/(1+sTW), dos adelanto-atrasos, salida ±0,2, sumada al error de tensión | `pss1a_array`: ICS 1 (Δω en p.u.), KS = K·120π (tabla 4), T5 = T6 = TW = 10, T1–T4, VSTMAX/MIN ±0,2, A1 = A2 = 0, VOS 1 del ESST1A | sí |
| Cargas | potencia constante para el flujo, impedancia constante después (α = β = 2) | demandas del flujo + `zip_load_array` pz = qz = 1 | sí |
| Flujo | barra 31 (G02) slack, |V| = 0,982, ángulo 0; PV en 30, 32–39 | `type: "slack"` en la barra 31; `v_set` de la tabla 8 | sí |
| Gobernadores | ninguno (Tm constante) | ninguno | sí |

Datos tomados de las tablas del reporte; dos notas:

- **Carga de la barra 24**: las tablas 6 y 8 dan Q = −0,920 p.u. (−92
  MVAr), la tabla 9 y el `y0` de MATLAB −0,922 (el valor de
  `case39`).  Se usa −0,922: con −0,920 el flujo difería en 2,4e-5 p.u.
  de |V| y 5e-4 p.u. de Q de generación; con −0,922 la diferencia queda
  en 1e-7.
- **Falla** (§4): trifásica en la barra 16 de 0,5 a 0,7 s con
  "impedancia 0,001 p.u."; la trayectoria de referencia da V/I = j0,001
  en la barra 16 durante la falla, así que es una reactancia (`x` =
  0,001).

### Máquinas: dos ejes con el modelo de sexto orden

gtopt-dynamics no tiene un modelo de dos ejes propio y su sexto orden
(`Sixth`, Anderson–Fouad / TOPS) exige T''d0, T''q0 > 0.  Con
X''d = X''q = X'' ≤ min(X'd, X'q) sus ecuaciones subtransitorias son

    T''d0 e''q' = e'q − e''q − (X'd − X'') id
    T''q0 e''d' = e'd − e''d + (X'q − X'') iq

y el estator ve e'' detrás de X''.  Con T'' → 0 esas dos ecuaciones son
algebraicas, e''q = e'q − (X'd − X'') id y e''d = e'd + (X'q − X'') iq,
y el estator ve e'q − X'd id en el eje d y e'd + X'q iq en el eje q: el
modelo de dos ejes exactamente (Ra = 0, sin X_l ni saturación, igual que
el reporte).  La unidad 10 tiene X'q = 0,008 < X'd = 0,031, por eso
X'' = min(X'd, X'q).

El error es lineal en T'' (modos electromecánicos, máximo sobre los
nueve):

| T'' [s] | máx \|Δf\| | máx \|Δζ\| |
|---|---|---|
| 1e-3 | 0,47 % | 0,45 p.p. |
| 1e-4 | 0,042 % | 0,052 p.p. |
| **1e-5 (el caso)** | **0,0041 %** | **0,0052 p.p.** |

Los dos estados extra por máquina quedan en λ ≈ −1/T'' (−1e5 1/s), sin
participación en los modos de interés.  Un modelo de dos ejes nativo (o
aceptar T'' = 0 en `Sixth` como estado algebraico) quitaría esta
aproximación; queda como posible mejora, no hace falta para validar.

### Estados

MATLAB tiene 209 estados, de los cuales 109 son constantes (P, Q de
cada carga, VREF, los límites de Efd y del PSS y la P de la slack; filas
nulas de `Ared`, valor propio 0): quedan 100 dinámicos (4 por máquina,
Vf, Efd y xi por AVR, xW, xP, xQ por PSS).  gtopt-dynamics tiene 130:
esos 100 más los 20 subtransitorios rápidos y el estado del lazo de
realimentación del ESST1A (KF = 0, TF = 1: λ = −1, desacoplado).  El
modo de rotación (δ común) da un valor propio 0 en ambos.

## Reproducir

```bash
ulimit -c unlimited
B=build/standalone/gtopt_dyn        # o el binario del batch
cd cases/ieee39_tr18
$B --case ieee39_tr18.net.json --dyn ieee39_tr18.dyn.json --check
$B --case ieee39_tr18.net.json --dyn ieee39_tr18.dyn.json \
   --small-signal 1 --ss-method dense --ss-out ss
$B --case ieee39_tr18.net.json --dyn ieee39_tr18.dyn.json \
   --t-end 0.02 --out init.csv --report lf.json
$B --case ieee39_tr18.net.json --dyn ieee39_tr18_fault.dyn.json \
   --t-end 10 --out traj.csv \
   --out-signals "$(for g in 01 02 03 04 05 06 07 08 09 10; do printf "G$g.delta,G$g.dw,"; done | sed 's/,$//')"
python3 -I compare.py --ref <dir con Ared.csv, Aeig.csv, x0.csv, y0.csv, time.csv, x.mat> \
   --ss ss --init init.csv --report lf.json --traj traj.csv --out-dir cmp
```

`compare.py` lee los CSV del Task Force con `csv`/numpy y `x.mat` (la
trayectoria) con scipy; no ejecuta nada del directorio de referencia.
Empareja los modos uno a uno por **forma modal** (vector de
participación de δ y ω por máquina, coseno), no por orden.

Prueba C++: `test/source/test_ieee39_tr18.cpp` (`--check` sin errores ni
avisos para los dos side-cars; los nueve modos electromecánicos a 0,1 %
en frecuencia y 0,1 p.p. en amortiguamiento, uno a uno y con la unidad
dominante; el modo excitatriz-PSS de la tabla 10, índice 57).

## Resultados (2026-12-09)

El binario de estas corridas no traía aún el arreglo del
adelanto-atraso T1 = T2 = 0 (abajo), así que las corridas usaron TC1 = TB1 =
1 s, un adelanto-atraso identidad (1 + s)/(1 + s) con el mismo
comportamiento entrada-salida (polo y cero cancelados en −1).

### Modos electromecánicos (emparejados por forma modal)

| Unidad(es) | f TR-18 [Hz] | f gtopt [Hz] | Δf [%] | ζ TR-18 [%] | ζ gtopt [%] | Δζ [p.p.] |
|---|---|---|---|---|---|---|
| G8 | 1,68163 | 1,68167 | +0,0027 | 23,487 | 23,485 | −0,0019 |
| G4 | 1,59608 | 1,59612 | +0,0024 | 18,136 | 18,135 | −0,0015 |
| G7 + G6 | 1,37996 | 1,38000 | +0,0023 | 28,351 | 28,352 | +0,0016 |
| G3 | 1,36082 | 1,36085 | +0,0022 | 18,190 | 18,189 | −0,0013 |
| G10 + G9 | 1,18393 | 1,18398 | +0,0041 | 24,289 | 24,294 | +0,0052 |
| G2 | 1,13129 | 1,13131 | +0,0018 | 18,148 | 18,147 | −0,0006 |
| G9 + G10 | 1,12701 | 1,12701 | +0,0005 | 25,196 | 25,192 | −0,0042 |
| G5 | 1,00555 | 1,00556 | +0,0016 | 23,435 | 23,435 | +0,0001 |
| G1 (contra el resto) | 0,58604 | 0,58604 | +0,0004 | 13,417 | 13,417 | +0,0003 |

Coseno de forma modal 1,00000 (a 6 cifras) en los nueve.  La tabla 10
del reporte
lista ocho de estos (índices 27–41) y el índice 57 (−2,9563 ± j2,5076,
0,399 Hz, ζ 76 %), un modo de excitatriz y PSS de G9/G3: gtopt da
−2,9561 ± j2,5076.  El modo de G1 (0,586 Hz, ζ 13,4 %, índice 49 de
`Aeig`), el menos amortiguado, no está en la tabla 10.  Los 27 modos
oscilatorios de `Ared` (también los de AVR y PSS) coinciden con
\|Δλ\| ≤ 1,5e-3 1/s.  Como dato, PacDyn (reporte PacDyn/ANATEM del Task
Force) difiere de MATLAB hasta 0,020 1/s en el modo G9.

### Flujo de carga y estado inicial (contra `y0`, `x0`)

| Magnitud | máx \|Δ\| |
|---|---|
| \|V\| de barra | 4,7e-8 p.u. |
| ángulo de barra | 5,4e-7° |
| P, Q de generación | 3,0e-7 / 6,4e-8 p.u. |
| E'q, E'd, δ | 5,1e-8 / 5,4e-9 p.u. / 4,3e-8 rad |
| Efd | 4,6e-8 p.u. |

### Falla en la barra 16 (contra la trayectoria `x` de MATLAB)

δk − δ1 y Δω, gtopt (BDF adaptativo) interpolado en los 677 instantes de
la referencia, 0–10 s:

| Unidad | máx \|Δ(δ−δ1)\| [rad] | máx \|Δω\| ref [p.u.] | máx \|ΔΔω\| [p.u.] |
|---|---|---|---|
| G2 | 0,0037 | 0,0113 | 5,0e-5 |
| G3 | 0,0031 | 0,0097 | 3,9e-5 |
| G4 | 0,0049 | 0,0183 | 6,8e-5 |
| G5 | 0,0079 | 0,0214 | 7,5e-5 |
| G6 | 0,0032 | 0,0177 | 2,6e-5 |
| G7 | 0,0032 | 0,0177 | 2,7e-5 |
| G8 | 0,0025 | 0,0103 | 2,7e-5 |
| G9 | 0,0027 | 0,0115 | 2,9e-5 |
| G10 | 0,0019 | 0,0128 | 2,0e-5 |

δk − δ1 se aleja hasta 2,5 rad de su valor inicial (G5; 3,6 rad en
valor absoluto) y los límites del PSS (±0,2) actúan: la diferencia
máxima es 0,3 % de esa excursión y 0,35 % del pico de Δω.  No depende de
la tolerancia de gtopt (rtol 1e-8, atol 1e-10 da la misma diferencia):
se atribuye a la integración trapezoidal de 20 ms de MATLAB.  El trapecio de paso fijo de gtopt
(`--solver trap`) se aleja más (0,46 rad con h = 20 ms, 0,09 rad con h
= 5 ms; con T'' = 1e-5 y h = 20 ms no converge el Newton en 0,51 s): el
paso fijo sin ubicar los cambios de límite y un método no L-estable
frente a estados de −1e5 1/s; MATLAB acortó el paso en los eventos (su
vector de tiempo tiene subpasos en 0,50–0,52 s).

### Matriz A

`compare.py` compara el bloque de máquinas de A (E'q, E'd, δ, ω de las
10 unidades, 1 600 entradas) contra `Ared`, con los estados
subtransitorios eliminados por perturbación singular y ω escalada a
rad/s.  Necesita `ss/state_matrix.csv`, que escribe `--ss-out`.  El
mapeo de los estados de AVR y PSS no es uno a uno (las variables
internas de los adelanto-atrasos de ESST1A/PSS1A no son las xi, xP, xQ
del reporte); por eso sólo se compara el bloque de máquinas.

## Hallazgo: adelanto-atraso con T1 = T2 = 0

La primera corrida (TC1 = TB1 sin dar en el ESST1A, el valor por
defecto de PSS/E) falló: simulación con "pivot below the tolerance ...
G01.avr.va" y análisis modal con `dgeevx: info -4` ("illegal value"),
mientras `--check` pasaba (residuo inicial 1,8e-13).  Causa: el núcleo
`lead_lag` de los grafos de bloques calculaba a = T1/T2 = 0/0 = NaN; el
residuo inicial usaba `std::max`, que ignora el NaN.  Arreglo (T2 = 0 → ganancia 1; residuo no finito = ∞;
entrada no finita de A = error con los estados; ESST1A valida TC/TB y
TC1/TB1 como adelanto-atraso propio), con prueba
`test_lead_lag_bypass.cpp`.  Sin ese arreglo `ieee39_tr18.dyn.json` no
corre.
